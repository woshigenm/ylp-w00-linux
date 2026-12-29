/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_YLP_PANEL_H
#define _LINUX_YLP_PANEL_H

#include <linux/kconfig.h>

struct drm_display_mode;

#if IS_ENABLED(CONFIG_DRM_PANEL_YLP_W00)
int ylp_panel_set_mode(const struct drm_display_mode *mode);
int ylp_panel_set_mode_cmd(const struct drm_display_mode *mode);
#else
static inline int ylp_panel_set_mode(const struct drm_display_mode *mode)
{
	return 0;
}

static inline int ylp_panel_set_mode_cmd(const struct drm_display_mode *mode)
{
	return 0;
}
#endif

#endif /* _LINUX_YLP_PANEL_H */
