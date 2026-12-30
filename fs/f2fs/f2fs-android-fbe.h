/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Android FBE metadata-encryption (dm-default-key) integration helpers for
 * f2fs.
 *
 * dm-default-key encrypts all underlying blocks with a metadata key unless a
 * bio is explicitly marked with BIO_SKIP_DM_DEFAULT_KEY.  fscrypt file-contents
 * bios carry their own inline-encryption key, and f2fs GC/cache bios that copy
 * on-disk ciphertext or plaintext verbatim must bypass the metadata layer too.
 * Isolate those skip/merge decisions from the generic f2fs I/O paths.
 */

#ifndef _F2FS_ANDROID_FBE_H
#define _F2FS_ANDROID_FBE_H

#include <linux/bio.h>
#include <linux/fscrypt.h>
#include <linux/kconfig.h>

#include "f2fs.h"

static inline bool
f2fs_android_fbe_should_skip_dm_default_key(struct f2fs_io_info *fio)
{
	if (!IS_ENABLED(CONFIG_DM_DEFAULT_KEY))
		return false;
	if (!fio || fio->type != DATA || !fio->folio)
		return false;
	return fscrypt_needs_contents_encryption(fio_inode(fio));
}

static inline bool
f2fs_android_fbe_dm_default_key_mergeable(struct bio *bio,
					  struct f2fs_io_info *fio)
{
	if (!IS_ENABLED(CONFIG_DM_DEFAULT_KEY))
		return true;
	return bio_flagged(bio, BIO_SKIP_DM_DEFAULT_KEY) ==
	       f2fs_android_fbe_should_skip_dm_default_key(fio);
}

static inline void
f2fs_android_fbe_mark_raw_bio(struct bio *bio, const struct inode *inode)
{
	if (!IS_ENABLED(CONFIG_DM_DEFAULT_KEY))
		return;
	if (fscrypt_needs_contents_encryption(inode))
		bio_set_flag(bio, BIO_SKIP_DM_DEFAULT_KEY);
}

/*
 * Cache reads/writes carrying data blocks need a crypt context setup so the
 * raw-bio path above can mark them to bypass dm-default-key.
 */
static inline bool
f2fs_android_fbe_is_data_cache_bio(const struct f2fs_io_info *fio)
{
	if (!IS_ENABLED(CONFIG_DM_DEFAULT_KEY))
		return false;
	return fio->type == DATA && fio->folio;
}

#endif /* !_F2FS_ANDROID_FBE_H */
