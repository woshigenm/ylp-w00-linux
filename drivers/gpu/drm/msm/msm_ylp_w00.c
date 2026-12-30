// SPDX-License-Identifier: GPL-2.0-only
/*
 * Board layer helpers and conditional display quirk decisions for
 * Honor YLP-W00.
 */

#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/types.h>
#include <linux/ylp-panel.h>

#include "dsi/dsi_cfg.h"
#include "msm_ylp_w00.h"

#define YLP_W00_MACHINE_COMPATIBLE	"honor,ylp-w00"

bool msm_is_ylp_w00(void)
{
	return of_machine_is_compatible(YLP_W00_MACHINE_COMPATIBLE);
}

bool msm_ylp_w00_dsi_host_quirk(u32 major)
{
	return major == MSM_DSI_VER_MAJOR_6G && msm_is_ylp_w00();
}

bool msm_ylp_w00_dsi_phy_quirk(const struct msm_dsi_phy_cfg *cfg,
			       const struct msm_dsi_phy_cfg *kaanapali_cfg)
{
	return cfg == kaanapali_cfg && msm_is_ylp_w00();
}

bool msm_ylp_w00_dsc_rc_444(u32 dsc_minor)
{
	return dsc_minor >= 2 && msm_is_ylp_w00();
}

bool msm_ylp_w00_dpu_keep_vid_dsc(u32 core_major_ver)
{
	return core_major_ver >= 13 && msm_is_ylp_w00();
}

int msm_ylp_w00_panel_set_mode(const struct drm_display_mode *mode)
{
	return ylp_panel_set_mode(mode);
}

int msm_ylp_w00_panel_set_mode_cmd(const struct drm_display_mode *mode)
{
	return ylp_panel_set_mode_cmd(mode);
}

const char *msm_ylp_w00_panel_name(void)
{
	return "ylp-w00";
}

/*
 * Keep this order in sync with panel-ylp-w00's mode table: the sde_drm
 * userspace parser consumes one mode_info block per connector mode in list
 * order.
 */
static const struct msm_ylp_w00_mode ylp_w00_modes[] = {
	{ "3200x2136x120vid", 998523 },
	{ "3200x2136x165vid", 1200295 },
	{ "3200x2136x144vid", 1102730 },
	{ "3200x2136x90vid", 852294 },
	{ "3200x2136x60vid", 998750 },
	{ "3200x2136x48vid", 1102898 },
	{ "3200x2136x30vid", 852164 },
};

const struct msm_ylp_w00_mode *msm_ylp_w00_modes(unsigned int *count)
{
	*count = ARRAY_SIZE(ylp_w00_modes);
	return ylp_w00_modes;
}
