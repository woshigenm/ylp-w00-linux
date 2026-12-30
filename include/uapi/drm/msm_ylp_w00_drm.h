/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Honor YLP-W00 vendor SDE DRM userspace compatibility ioctls.
 *
 * The stock Qualcomm SDM/HWC stack issues these commands and expects
 * no-op/successful handling for the display path implemented by mainline
 * msm/dpu.  Numbers and layouts match the vendor sde_drm.h definitions.
 */

#ifndef __MSM_YLP_W00_DRM_H__
#define __MSM_YLP_W00_DRM_H__

#include <linux/types.h>
#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

struct drm_msm_event_req {
	__u32 object_id;
	__u32 object_type;
	__u32 event;
	__u64 client_context;
	__u32 index;
};

struct drm_msm_power_ctrl {
	__u32 enable;
	__u32 flags;
};

struct drm_msm_display_hint {
	__u64 data;
	__u32 hint_flags;
};

struct drm_msm_display_early_ept {
	__u64 ept_ns;
	__u64 frame_interval;
	__u32 connector_id;
	__u32 flags;
};

#define DRM_MSM_REGISTER_EVENT         0x41
#define DRM_MSM_DEREGISTER_EVENT       0x42
#define DRM_MSM_RMFB2                  0x43
#define DRM_MSM_POWER_CTRL             0x44
#define DRM_MSM_DISPLAY_HINT           0x45
#define DRM_MSM_EARLY_EPT              0x46
#define DRM_MSM_GET_PID                0x61

struct drm_msm_get_pid {
	__u32 crtc_pid[2];
	__u32 hidl_pid;
};

#define DRM_IOCTL_MSM_REGISTER_EVENT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_MSM_REGISTER_EVENT, \
		struct drm_msm_event_req)
#define DRM_IOCTL_MSM_DEREGISTER_EVENT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_MSM_DEREGISTER_EVENT, \
		struct drm_msm_event_req)
#define DRM_IOCTL_MSM_RMFB2 \
	DRM_IOW(DRM_COMMAND_BASE + DRM_MSM_RMFB2, unsigned int)
#define DRM_IOCTL_MSM_POWER_CTRL \
	DRM_IOW(DRM_COMMAND_BASE + DRM_MSM_POWER_CTRL, \
		struct drm_msm_power_ctrl)
#define DRM_IOCTL_MSM_DISPLAY_HINT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_MSM_DISPLAY_HINT, \
		struct drm_msm_display_hint)
#define DRM_IOCTL_MSM_EARLY_EPT \
	DRM_IOW(DRM_COMMAND_BASE + DRM_MSM_EARLY_EPT, \
		struct drm_msm_display_early_ept)
#define DRM_IOCTL_MSM_GET_PID \
	DRM_IOR(DRM_COMMAND_BASE + DRM_MSM_GET_PID, \
		struct drm_msm_get_pid)

#if defined(__cplusplus)
}
#endif

#endif /* __MSM_YLP_W00_DRM_H__ */
