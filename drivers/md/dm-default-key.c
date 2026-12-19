// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2024 Google LLC
 *
 * Android default-key device-mapper target.
 */

#include <linux/bio.h>
#include <linux/blk-crypto.h>
#include <linux/device-mapper.h>
#include <linux/hex.h>
#include <linux/module.h>
#include <linux/string.h>

#define DM_MSG_PREFIX	"default-key"

/*
 * A bio that carries an encryption context but wasn't marked with
 * BIO_SKIP_DM_DEFAULT_KEY indicates a marking gap in the layer above.  Such a
 * bio already uses a valid fscrypt key, so passing it through does not leak
 * plaintext; that keeps /data usable while the marking is being validated.
 *
 * This is a development aid: boot with dm_default_key.fail_open=0 (or write 0
 * to /sys/module/dm_default_key/parameters/fail_open) to restore the strict
 * WARN + DM_MAPIO_KILL behavior.  Flip the default to false once the
 * BIO_SKIP_DM_DEFAULT_KEY marking has been validated on real hardware.
 */
static bool default_key_fail_open = true;
module_param_named(fail_open, default_key_fail_open, bool, 0644);
MODULE_PARM_DESC(fail_open,
		 "Pass through unmarked crypto-context bios instead of failing them (default: true)");

/* Limit the number of stack traces dumped for unmarked bios. */
static atomic_t default_key_unmarked = ATOMIC_INIT(0);

static const struct dm_default_key_cipher {
	const char *name;
	enum blk_crypto_mode_num mode_num;
	unsigned int key_size;
} dm_default_key_ciphers[] = {
	{
		.name = "aes-xts-plain64",
		.mode_num = BLK_ENCRYPTION_MODE_AES_256_XTS,
		.key_size = 64,
	},
	{
		.name = "xchacha12,aes-adiantum-plain64",
		.mode_num = BLK_ENCRYPTION_MODE_ADIANTUM,
		.key_size = 32,
	},
};

struct default_key_ctx {
	struct dm_dev *dev;
	sector_t start;
	const char *cipher_string;
	u64 iv_offset;
	unsigned int sector_size;
	unsigned int sector_bits;
	struct blk_crypto_key key;
	enum blk_crypto_key_type key_type;
	u64 max_dun;
};

static const struct dm_default_key_cipher *
default_key_lookup_cipher(const char *cipher_string)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(dm_default_key_ciphers); i++) {
		if (!strcmp(cipher_string, dm_default_key_ciphers[i].name))
			return &dm_default_key_ciphers[i];
	}
	return NULL;
}

static void default_key_dtr(struct dm_target *ti)
{
	struct default_key_ctx *ctx = ti->private;

	if (ctx->dev) {
		if (ctx->key.size)
			blk_crypto_evict_key(ctx->dev->bdev, &ctx->key);
		dm_put_device(ti, ctx->dev);
	}
	kfree_sensitive(ctx->cipher_string);
	kfree_sensitive(ctx);
}

static bool default_key_is_decimal(const char *str)
{
	if (!*str)
		return false;
	while (*str) {
		if (*str < '0' || *str > '9')
			return false;
		str++;
	}
	return true;
}

static int default_key_ctr_optional(struct dm_target *ti,
				    unsigned int argc, char **argv)
{
	struct default_key_ctx *ctx = ti->private;
	struct dm_arg_set as;
	static const struct dm_arg _args[] = {
		{0, 4, "Invalid number of feature args"},
	};
	unsigned int opt_params;
	const char *opt_string;
	bool iv_large_sectors = false;
	char dummy;
	int err;

	as.argc = argc;
	as.argv = argv;

	err = dm_read_arg_group(_args, &as, &opt_params, &ti->error);
	if (err)
		return err;

	while (opt_params--) {
		opt_string = dm_shift_arg(&as);
		if (!opt_string) {
			ti->error = "Not enough feature arguments";
			return -EINVAL;
		}
		if (!strcmp(opt_string, "allow_discards")) {
			ti->num_discard_bios = 1;
		} else if (!strcmp(opt_string, "iv_large_sectors")) {
			iv_large_sectors = true;
		} else if (!strcmp(opt_string, "wrappedkey_v0")) {
			ctx->key_type = BLK_CRYPTO_KEY_TYPE_HW_WRAPPED;
		} else if (!strcmp(opt_string, "set_dun")) {
			/* Legacy option; the DUN is always derived from the sector. */
		} else if (sscanf(opt_string, "sector_size:%u%c",
				  &ctx->sector_size, &dummy) == 1) {
			if (ctx->sector_size < SECTOR_SIZE ||
			    ctx->sector_size > 4096 ||
			    !is_power_of_2(ctx->sector_size)) {
				ti->error = "Invalid sector_size";
				return -EINVAL;
			}
		} else {
			ti->error = "Invalid feature arguments";
			return -EINVAL;
		}
	}

	if (ctx->sector_size != SECTOR_SIZE && !iv_large_sectors) {
		ti->error = "iv_large_sectors must be specified";
		return -EINVAL;
	}

	return 0;
}

/*
 * Table formats accepted:
 *
 *   <cipher> <key> <iv_offset> <dev_path> <start> [<num_features> <feature>...]
 *   <cipher> <key> <dev_path> <start> [<num_features> <feature>...]
 *
 * The first format is the current one emitted by vold.  The second matches
 * older vold versions that omitted the iv_offset argument.
 */
static int default_key_ctr(struct dm_target *ti, unsigned int argc, char **argv)
{
	struct default_key_ctx *ctx;
	const struct dm_default_key_cipher *cipher;
	u8 key_bytes[BLK_CRYPTO_MAX_ANY_KEY_SIZE];
	unsigned int key_size;
	unsigned int opt_index;
	unsigned long long tmpll;
	unsigned int dun_bytes;
	const char *dev_path;
	char dummy;
	int err;

	if (argc < 4) {
		ti->error = "Not enough arguments";
		return -EINVAL;
	}

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		ti->error = "Out of memory";
		return -ENOMEM;
	}
	ctx->key_type = BLK_CRYPTO_KEY_TYPE_RAW;
	ti->private = ctx;

	ctx->cipher_string = kstrdup(argv[0], GFP_KERNEL);
	if (!ctx->cipher_string) {
		ti->error = "Out of memory";
		err = -ENOMEM;
		goto bad;
	}
	cipher = default_key_lookup_cipher(ctx->cipher_string);
	if (!cipher) {
		ti->error = "Unsupported cipher";
		err = -EINVAL;
		goto bad;
	}

	if (argc >= 5 && default_key_is_decimal(argv[2])) {
		if (sscanf(argv[2], "%llu%c", &ctx->iv_offset, &dummy) != 1) {
			ti->error = "Invalid iv_offset sector";
			err = -EINVAL;
			goto bad;
		}
		dev_path = argv[3];
		if (sscanf(argv[4], "%llu%c", &tmpll, &dummy) != 1 ||
		    tmpll != (sector_t)tmpll) {
			ti->error = "Invalid start sector";
			err = -EINVAL;
			goto bad;
		}
		ctx->start = tmpll;
		opt_index = 5;
	} else {
		dev_path = argv[2];
		if (sscanf(argv[3], "%llu%c", &tmpll, &dummy) != 1 ||
		    tmpll != (sector_t)tmpll) {
			ti->error = "Invalid start sector";
			err = -EINVAL;
			goto bad;
		}
		ctx->start = tmpll;
		opt_index = 4;
	}

	key_size = strlen(argv[1]);
	if (!key_size || key_size % 2 ||
	    key_size > 2 * BLK_CRYPTO_MAX_ANY_KEY_SIZE) {
		ti->error = "Invalid key size";
		err = -EINVAL;
		goto bad;
	}
	key_size >>= 1;
	if (hex2bin(key_bytes, argv[1], key_size)) {
		ti->error = "Invalid key";
		err = -EINVAL;
		goto bad;
	}

	err = dm_get_device(ti, dev_path, dm_table_get_mode(ti->table),
			    &ctx->dev);
	if (err) {
		ti->error = "Device lookup failed";
		goto bad;
	}

	ctx->sector_size = SECTOR_SIZE;
	if (opt_index < argc) {
		err = default_key_ctr_optional(ti, argc - opt_index,
					       &argv[opt_index]);
		if (err)
			goto bad;
	}

	ctx->sector_bits = ilog2(ctx->sector_size);
	if (ti->len & ((ctx->sector_size >> SECTOR_SHIFT) - 1)) {
		ti->error = "Device size is not a multiple of sector_size";
		err = -EINVAL;
		goto bad;
	}
	if (ctx->iv_offset & ((ctx->sector_size >> SECTOR_SHIFT) - 1)) {
		ti->error = "Wrong alignment of iv_offset sector";
		err = -EINVAL;
		goto bad;
	}

	ctx->max_dun = (ctx->iv_offset + ti->len - 1) >>
		       (ctx->sector_bits - SECTOR_SHIFT);
	dun_bytes = DIV_ROUND_UP(fls64(ctx->max_dun), 8);

	err = blk_crypto_init_key(&ctx->key, key_bytes, key_size,
				  ctx->key_type, cipher->mode_num,
				  dun_bytes, ctx->sector_size,
				  BLK_CRYPTO_CFG_ALLOW_HW);
	if (err) {
		ti->error = "Error initializing blk-crypto key";
		goto bad;
	}

	err = blk_crypto_start_using_key(ctx->dev->bdev, &ctx->key);
	if (err) {
		ti->error = "Error starting to use blk-crypto";
		goto bad;
	}

	ti->num_flush_bios = 1;
	err = 0;
	goto out;

bad:
	default_key_dtr(ti);
out:
	memzero_explicit(key_bytes, sizeof(key_bytes));
	return err;
}

static int default_key_map(struct dm_target *ti, struct bio *bio)
{
	const struct default_key_ctx *ctx = ti->private;
	sector_t sector_in_target;
	u64 dun[BLK_CRYPTO_DUN_ARRAY_SIZE] = {};

	bio_set_dev(bio, ctx->dev->bdev);

	if (bio_sectors(bio) == 0)
		return DM_MAPIO_REMAPPED;

	sector_in_target = dm_target_offset(ti, bio->bi_iter.bi_sector);
	bio->bi_iter.bi_sector = ctx->start + sector_in_target;

	/*
	 * Bios that must bypass dm-default-key are marked explicitly: fscrypt
	 * file-contents bios (which carry their own inline-encryption key) and
	 * raw F2FS garbage-collection/cache bios (which copy on-disk ciphertext
	 * or plaintext verbatim).  Non-data bios (e.g. DISCARD) also skip.
	 * Everything else -- F2FS metadata and unencrypted file contents --
	 * gets the metadata-encryption key below.
	 */
	if (bio_flagged(bio, BIO_SKIP_DM_DEFAULT_KEY) || !bio_has_data(bio))
		return DM_MAPIO_REMAPPED;

	/*
	 * Else, dm-default-key needs to set this bio's encryption context.
	 * It must not already have one.
	 *
	 * A bio that already has one but wasn't marked to skip this target is
	 * a marking gap.  Log it (bounded stack traces identify the caller)
	 * and either pass it through or fail it, depending on fail_open.
	 */
	if (bio_has_crypt_ctx(bio)) {
		if (atomic_inc_return(&default_key_unmarked) <= 16) {
			DMWARN("bio has crypt ctx without skip flag (op=%u sector=%llu size=%u fail_open=%d)",
			       (unsigned int)bio_op(bio),
			       (unsigned long long)sector_in_target,
			       bio->bi_iter.bi_size, default_key_fail_open);
			dump_stack();
		}
		if (default_key_fail_open)
			return DM_MAPIO_REMAPPED;
		return DM_MAPIO_KILL;
	}

	dun[0] = ctx->iv_offset + sector_in_target;
	if (dun[0] & ((ctx->sector_size >> SECTOR_SHIFT) - 1))
		return DM_MAPIO_KILL;
	dun[0] >>= ctx->sector_bits - SECTOR_SHIFT;

	if (WARN_ON_ONCE(dun[0] > ctx->max_dun))
		return DM_MAPIO_KILL;

	bio_crypt_set_ctx(bio, &ctx->key, dun, GFP_NOIO);

	if (__blk_crypto_submit_bio(bio))
		return DM_MAPIO_REMAPPED;
	return DM_MAPIO_SUBMITTED;
}

static void default_key_status(struct dm_target *ti, status_type_t type,
			       unsigned int status_flags, char *result,
			       unsigned int maxlen)
{
	const struct default_key_ctx *ctx = ti->private;
	unsigned int sz = 0;
	unsigned int num_feature_args = 0;

	switch (type) {
	case STATUSTYPE_INFO:
	case STATUSTYPE_IMA:
		result[0] = '\0';
		break;

	case STATUSTYPE_TABLE:
		DMEMIT("%s %*phN %llu %s %llu",
		       ctx->cipher_string, ctx->key.size, ctx->key.bytes,
		       ctx->iv_offset, ctx->dev->name,
		       (unsigned long long)ctx->start);

		if (ti->num_discard_bios)
			num_feature_args++;
		if (ctx->sector_size != SECTOR_SIZE)
			num_feature_args += 2;
		if (ctx->key_type == BLK_CRYPTO_KEY_TYPE_HW_WRAPPED)
			num_feature_args++;

		if (num_feature_args) {
			DMEMIT(" %u", num_feature_args);
			if (ti->num_discard_bios)
				DMEMIT(" allow_discards");
			if (ctx->sector_size != SECTOR_SIZE)
				DMEMIT(" sector_size:%u iv_large_sectors",
				       ctx->sector_size);
			if (ctx->key_type == BLK_CRYPTO_KEY_TYPE_HW_WRAPPED)
				DMEMIT(" wrappedkey_v0");
		}
		break;
	}
}

static int default_key_prepare_ioctl(struct dm_target *ti,
				     struct block_device **bdev, unsigned int cmd,
				     unsigned long arg, bool *forward)
{
	const struct default_key_ctx *ctx = ti->private;
	const struct dm_dev *dev = ctx->dev;

	*bdev = dev->bdev;

	return ctx->start != 0 || ti->len != bdev_nr_sectors(dev->bdev);
}

static int default_key_iterate_devices(struct dm_target *ti,
				       iterate_devices_callout_fn fn,
				       void *data)
{
	const struct default_key_ctx *ctx = ti->private;

	return fn(ti, ctx->dev, ctx->start, ti->len, data);
}

#ifdef CONFIG_BLK_DEV_ZONED
static int default_key_report_zones(struct dm_target *ti,
				    struct dm_report_zones_args *args,
				    unsigned int nr_zones)
{
	const struct default_key_ctx *ctx = ti->private;

	return dm_report_zones(ctx->dev->bdev, ctx->start,
			ctx->start + dm_target_offset(ti, args->next_sector),
			args, nr_zones);
}
#else
#define default_key_report_zones NULL
#endif

static void default_key_io_hints(struct dm_target *ti,
				 struct queue_limits *limits)
{
	const struct default_key_ctx *ctx = ti->private;
	const unsigned int sector_size = ctx->sector_size;

	limits->logical_block_size =
		max_t(unsigned int, limits->logical_block_size, sector_size);
	limits->physical_block_size =
		max_t(unsigned int, limits->physical_block_size, sector_size);
	limits->io_min = max_t(unsigned int, limits->io_min, sector_size);
	limits->dma_alignment = limits->logical_block_size - 1;
}

static struct target_type default_key_target = {
	.name			= "default-key",
	.version		= {1, 0, 0},
	.features		= DM_TARGET_ZONED_HM | DM_TARGET_PASSES_CRYPTO,
	.module			= THIS_MODULE,
	.ctr			= default_key_ctr,
	.dtr			= default_key_dtr,
	.map			= default_key_map,
	.status			= default_key_status,
	.prepare_ioctl		= default_key_prepare_ioctl,
	.iterate_devices	= default_key_iterate_devices,
	.report_zones		= default_key_report_zones,
	.io_hints		= default_key_io_hints,
};

module_dm(default_key);

MODULE_DESCRIPTION("Android default-key device-mapper target");
MODULE_LICENSE("GPL");
