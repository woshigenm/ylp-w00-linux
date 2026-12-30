/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Legacy Android FBE compatibility helpers for fscrypt.
 *
 * Android's fscrypt userspace ABI differs from mainline in the placement of
 * the hardware-wrapped key flag in struct fscrypt_add_key_arg and in the KDF
 * context used for the key identifier of hardware-wrapped keys added through
 * that legacy ABI.  Keep that compatibility layer isolated from the generic
 * fscrypt keyring code.
 */

#ifndef _FSCRYPT_ANDROID_COMPAT_H
#define _FSCRYPT_ANDROID_COMPAT_H

#include <linux/types.h>

struct bio;
struct fscrypt_add_key_arg;
struct fscrypt_master_key_secret;

/*
 * Compatibility state tracked for keys added through the legacy Android
 * fscrypt_add_key_arg layout.
 */
struct fscrypt_android_compat_key {
	bool legacy_hw_wrapped;
};

int fscrypt_android_compat_validate_add_key_reserved(const struct fscrypt_add_key_arg *arg);
int fscrypt_android_compat_parse_add_key_arg(struct fscrypt_add_key_arg *arg,
					     struct fscrypt_master_key_secret *secret);
bool fscrypt_android_compat_uses_raw_keyid_ctx(const struct fscrypt_master_key_secret *secret);
void fscrypt_android_compat_mark_bio_skip_dm_default_key(struct bio *bio);

#endif /* !_FSCRYPT_ANDROID_COMPAT_H */
