/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Android/YLP-W00 FunctionFS no_disconnect continuity quirk.
 *
 * When adbd/hdbd/MtpService reopen ep0 after a host reset, keep a still
 * bound no_disconnect FunctionFS instance attached to its configfs gadget.
 * This helper only holds the policy/state transitions for that opt-in
 * mount mode; common FunctionFS bind/unbind and endpoint lifetime paths
 * stay in f_fs.c.
 */
#ifndef _F_FS_QUIRK_H
#define _F_FS_QUIRK_H

#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/spinlock.h>

#include "u_fs.h"

static inline bool ffs_quirk_keep_bound(struct ffs_data *ffs)
{
	return ffs->no_disconnect && test_bit(FFS_FL_BOUND, &ffs->flags);
}

static inline bool ffs_quirk_keep_descs(struct ffs_data *ffs)
{
	return ffs_quirk_keep_bound(ffs) && ffs->raw_descs_data;
}

static inline void ffs_quirk_clear_pending(struct ffs_data *ffs)
{
	ffs->pending_func = NULL;
	ffs->enable_pending = false;
}

static inline void ffs_quirk_set_pending(struct ffs_data *ffs,
					 struct ffs_function *func)
{
	ffs->pending_func = func;
	ffs->enable_pending = true;
}

static inline void ffs_quirk_unbind(struct ffs_data *ffs,
				    struct ffs_function *func)
{
	if (ffs->pending_func == func)
		ffs_quirk_clear_pending(ffs);
}

/*
 * Called with ffs->eps_lock held when the daemon closes ep0 on a
 * no_disconnect instance.  Detach the active function so the common code
 * can disable its endpoints, and remember it for re-enable if still bound.
 */
static inline struct ffs_function *
ffs_quirk_closed_suspend(struct ffs_data *ffs)
{
	struct ffs_function *func = NULL;

	ffs->state = FFS_DEACTIVATED;
	if (ffs->func) {
		func = ffs->func;
		ffs->func = NULL;
		if (test_bit(FFS_FL_BOUND, &ffs->flags))
			ffs_quirk_set_pending(ffs, func);
	}

	return func;
}

static inline void ffs_quirk_restore_desc_ready(struct ffs_data *ffs)
{
	struct ffs_dev *ffs_obj;

	if (!ffs_quirk_keep_bound(ffs) || !ffs->raw_descs_data ||
	    !ffs->private_data)
		return;

	ffs_obj = ffs->private_data;
	ffs_dev_lock();
	if (ffs_obj->ffs_data == ffs)
		ffs_obj->desc_ready = true;
	ffs_dev_unlock();
}

/*
 * Reset only the per-connection FunctionFS state when a no_disconnect
 * instance that is still bound to a configfs gadget reopens ep0.
 * Descriptors, strings, endpoint map and FFS_FL_BOUND must stay intact
 * because the bound usb_function still points at them; tearing down the
 * gadget here would disconnect every function (including adb) whenever a
 * host bus reset makes adbd/hdbd reopen their FunctionFS files.
 */
static inline void ffs_quirk_resume_deactivated(struct ffs_data *ffs)
{
	struct ffs_dev *ffs_obj = ffs->private_data;

	if (ffs_obj) {
		ffs_dev_lock();
		ffs_obj->desc_ready = false;
		ffs_dev_unlock();
	}

	spin_lock_irq(&ffs->eps_lock);
	ffs->ev.count = 0;
	ffs->state = FFS_READ_DESCRIPTORS;
	ffs->setup_state = FFS_NO_SETUP;
	ffs->flags &= ~BIT(FFS_FL_CALL_CLOSED_CALLBACK);
	spin_unlock_irq(&ffs->eps_lock);
}

#endif /* _F_FS_QUIRK_H */
