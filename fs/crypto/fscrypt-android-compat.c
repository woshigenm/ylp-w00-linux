// SPDX-License-Identifier: GPL-2.0
/*
 * Legacy Android FBE compatibility helpers for fscrypt.
 */

#include <linux/bio.h>
#include <linux/kconfig.h>
#include <linux/string.h>

#include "fscrypt_private.h"
#include "fscrypt-android-compat.h"

/*
 * Android's struct fscrypt_add_key_arg stores the hardware-wrapped key flag
 * in the final u32 before the raw key, which in mainline's struct layout is
 * the last element of __reserved[].
 */
#define FSCRYPT_ANDROID_ADD_KEY_FLAG_HW_WRAPPED	0x00000001

int fscrypt_android_compat_validate_add_key_reserved(const struct fscrypt_add_key_arg *arg)
{
	/* The final reserved word is Android's legacy __flags field. */
	if (memchr_inv(arg->__reserved, 0,
		       sizeof(arg->__reserved) - sizeof(arg->__reserved[0])))
		return -EINVAL;
	return 0;
}

int fscrypt_android_compat_parse_add_key_arg(struct fscrypt_add_key_arg *arg,
					     struct fscrypt_master_key_secret *secret)
{
	u32 legacy_flags = arg->__reserved[ARRAY_SIZE(arg->__reserved) - 1];

	if (!legacy_flags)
		return 0;
	if (legacy_flags & ~FSCRYPT_ANDROID_ADD_KEY_FLAG_HW_WRAPPED)
		return -EINVAL;
	if (arg->flags & FSCRYPT_ADD_KEY_FLAG_HW_WRAPPED)
		return -EINVAL;
	arg->flags |= FSCRYPT_ADD_KEY_FLAG_HW_WRAPPED;
	secret->android_compat.legacy_hw_wrapped = true;
	return 0;
}

bool fscrypt_android_compat_uses_raw_keyid_ctx(const struct fscrypt_master_key_secret *secret)
{
	return secret->android_compat.legacy_hw_wrapped;
}

void fscrypt_android_compat_mark_bio_skip_dm_default_key(struct bio *bio)
{
	if (IS_ENABLED(CONFIG_DM_DEFAULT_KEY))
		bio_set_flag(bio, BIO_SKIP_DM_DEFAULT_KEY);
}
