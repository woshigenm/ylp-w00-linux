// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vendor SDE DRM userspace ioctl compatibility layer for YLP-W00.
 */

#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/pid.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_ioctl.h>

#include "msm_sde_compat_ioctl.h"
#include "msm_ylp_w00.h"

int msm_sde_compat_ioctl_noop(struct drm_device *dev, void *data,
			      struct drm_file *file)
{
	return 0;
}

static int msm_sde_compat_closefb(struct drm_framebuffer *fb,
				  struct drm_file *file)
{
	struct drm_framebuffer *iter;
	bool found = false;

	mutex_lock(&file->fbs_lock);
	list_for_each_entry(iter, &file->fbs, filp_head) {
		if (iter == fb) {
			found = true;
			break;
		}
	}
	if (!found) {
		mutex_unlock(&file->fbs_lock);
		return -ENOENT;
	}

	list_del_init(&fb->filp_head);
	mutex_unlock(&file->fbs_lock);

	/* Drop the reference held by the file's fbs list. */
	drm_framebuffer_put(fb);

	return 0;
}

int msm_sde_compat_ioctl_rmfb2(struct drm_device *dev, void *data,
			       struct drm_file *file)
{
	struct drm_framebuffer *fb;
	u32 fb_id;
	int ret;

	if (!data)
		return -EINVAL;
	fb_id = *(u32 *)data;
	if (!fb_id)
		return -EINVAL;

	if (!drm_core_check_feature(dev, DRIVER_MODESET))
		return -EOPNOTSUPP;

	/*
	 * SDM releases framebuffers as soon as they are superseded, while the
	 * active planes may still reference them.  Drop the file reference and
	 * let the plane reference free the buffer after the next flip; forcing
	 * an atomic removal here disables active planes and makes concurrent
	 * commits fail with -EINVAL.
	 */
	fb = drm_framebuffer_lookup(dev, file, fb_id);
	if (!fb)
		return -ENOENT;

	ret = msm_sde_compat_closefb(fb, file);
	drm_framebuffer_put(fb);

	return ret;
}

static int msm_sde_compat_get_pid(struct drm_device *dev, void *data,
				  struct drm_file *file)
{
	struct drm_msm_get_pid *args = data;
	u32 pid = task_tgid_nr(current);

	args->crtc_pid[0] = pid;
	args->crtc_pid[1] = pid;
	args->hidl_pid = pid;
	return 0;
}

/*
 * DRM_IOCTL_MSM_GET_PID encodes nr 0xa1, which is outside the driver ioctl
 * range and collides with the core MODE_GETCRTC ioctl (same type/nr,
 * different size/direction).  The vendor SDM userspace calls the exact
 * 0x800c64a1 command, so intercept it before drm_ioctl() routes it to the
 * core table.  It is only implemented on YLP-W00; reject it elsewhere rather
 * than letting it reach MODE_GETCRTC.
 */
static long msm_sde_compat_get_pid_user(struct file *filp, unsigned long arg)
{
	struct drm_msm_get_pid args;
	int ret;

	if (!msm_is_ylp_w00())
		return -ENOTTY;

	if (copy_from_user(&args, (void __user *)arg, sizeof(args)))
		return -EFAULT;
	ret = drm_ioctl_kernel(filp, msm_sde_compat_get_pid, &args,
			       DRM_RENDER_ALLOW);
	if (ret)
		return ret;
	if (copy_to_user((void __user *)arg, &args, sizeof(args)))
		return -EFAULT;

	return 0;
}

long msm_sde_compat_ioctl(struct file *filp, unsigned int cmd,
			  unsigned long arg)
{
	if (cmd != DRM_IOCTL_MSM_GET_PID)
		return -ENOIOCTLCMD;

	return msm_sde_compat_get_pid_user(filp, arg);
}
