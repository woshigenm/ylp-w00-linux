/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Board layer helpers and conditional display quirk decisions for
 * Honor YLP-W00.
 */
#ifndef __MSM_YLP_W00_H__
#define __MSM_YLP_W00_H__

#include <linux/types.h>

struct drm_display_mode;
struct msm_dsi_phy_cfg;

/*
 * Shared DRM core code calls these narrow helpers instead of embedding the
 * machine compatible string or board-specific mode data.  Generic display
 * mechanisms stay in the common layer.
 */
bool msm_is_ylp_w00(void);

bool msm_ylp_w00_dsi_host_quirk(u32 major);
bool msm_ylp_w00_dsi_phy_quirk(const struct msm_dsi_phy_cfg *cfg,
			       const struct msm_dsi_phy_cfg *kaanapali_cfg);
bool msm_ylp_w00_dsc_rc_444(u32 dsc_minor);
bool msm_ylp_w00_dpu_keep_vid_dsc(u32 core_major_ver);

int msm_ylp_w00_panel_set_mode(const struct drm_display_mode *mode);
int msm_ylp_w00_panel_set_mode_cmd(const struct drm_display_mode *mode);

struct msm_ylp_w00_mode {
	const char *name;
	unsigned int clock;
};

const char *msm_ylp_w00_panel_name(void);
const struct msm_ylp_w00_mode *msm_ylp_w00_modes(unsigned int *count);

#endif /* __MSM_YLP_W00_H__ */
