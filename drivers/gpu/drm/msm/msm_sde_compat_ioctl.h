/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Vendor SDE DRM userspace ioctl compatibility hooks for YLP-W00.
 *
 * The vendor ioctl numbers and structures live in the board-specific
 * <drm/msm_ylp_w00_drm.h> uapi header so the common msm uapi stays identical
 * to upstream.  When CONFIG_DRM_MSM_SDE_COMPAT is disabled the hooks compile
 * out and the common driver only exposes the upstream ioctl table.
 */

#ifndef __MSM_SDE_COMPAT_IOCTL_H__
#define __MSM_SDE_COMPAT_IOCTL_H__

#include <linux/errno.h>
#include <linux/types.h>

struct drm_device;
struct drm_file;
struct file;

#ifdef CONFIG_DRM_MSM_SDE_COMPAT
#include <drm/msm_ylp_w00_drm.h>

int msm_sde_compat_ioctl_noop(struct drm_device *dev, void *data,
			      struct drm_file *file);
int msm_sde_compat_ioctl_rmfb2(struct drm_device *dev, void *data,
			       struct drm_file *file);
long msm_sde_compat_ioctl(struct file *filp, unsigned int cmd,
			  unsigned long arg);
#else
static inline long msm_sde_compat_ioctl(struct file *filp, unsigned int cmd,
					unsigned long arg)
{
	return -ENOIOCTLCMD;
}
#endif

#endif /* __MSM_SDE_COMPAT_IOCTL_H__ */
