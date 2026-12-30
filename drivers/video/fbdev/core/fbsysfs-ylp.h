/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef _FB_SYSFS_YLP_H
#define _FB_SYSFS_YLP_H

#include <linux/device.h>
#include <linux/sysfs.h>
#include <linux/soc/qcom/ylp-w00-quirks.h>

/*
 * Board-specific fbdev attributes for Honor YLP-W00.
 *
 * Honor's hwdisplay AIDL service reads panel refresh capabilities and panel
 * index from these vendor sysfs nodes on the framebuffer device.  They are
 * only registered on YLP-W00 machines.
 */
extern const struct attribute_group fb_device_ylp_group;

static inline bool fb_device_ylp_attrs_enabled(void)
{
	return ylp_w00_machine();
}

#endif /* _FB_SYSFS_YLP_H */
