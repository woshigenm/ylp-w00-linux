/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Minimal SDE DRM userspace ABI compatibility layer for mainline msm/dpu.
 *
 * The stock Qualcomm SDM/HWC userspace (libsdedrm) expects a number of
 * vendor SDE DRM properties which do not exist in the upstream msm DRM
 * driver.  This layer exposes inert properties with the expected names and
 * types so SDM can initialise, while the standard DRM atomic properties are
 * still used to drive the mainline DPU hardware.
 */

#ifndef __MSM_SDE_COMPAT_H__
#define __MSM_SDE_COMPAT_H__

#include <linux/types.h>

struct drm_device;
struct drm_connector;
struct drm_connector_state;
struct drm_crtc;
struct drm_crtc_state;
struct drm_plane;
struct drm_plane_state;
struct drm_property;

int msm_sde_compat_init_plane(struct drm_plane *plane,
			      const u32 *formats, unsigned int num_formats,
			      bool is_vig, bool is_cursor, int pipe_idx);
int msm_sde_compat_init_crtc(struct drm_crtc *crtc);
int msm_sde_compat_init_connector(struct drm_connector *connector);

int msm_sde_compat_plane_set_property(struct drm_plane *plane,
				      struct drm_plane_state *state,
				      struct drm_property *property,
				      uint64_t val);
int msm_sde_compat_plane_get_property(struct drm_plane *plane,
				      const struct drm_plane_state *state,
				      struct drm_property *property,
				      uint64_t *val);
int msm_sde_compat_crtc_set_property(struct drm_crtc *crtc,
				     struct drm_crtc_state *state,
				     struct drm_property *property,
				     uint64_t val);
int msm_sde_compat_crtc_get_property(struct drm_crtc *crtc,
				     const struct drm_crtc_state *state,
				     struct drm_property *property,
				     uint64_t *val);
int msm_sde_compat_connector_set_property(struct drm_connector *connector,
					  struct drm_connector_state *state,
					  struct drm_property *property,
					  uint64_t val);
int msm_sde_compat_connector_get_property(struct drm_connector *connector,
					  const struct drm_connector_state *state,
					  struct drm_property *property,
					  uint64_t *val);
void msm_sde_compat_prepare_fence(struct drm_device *dev);
void msm_sde_compat_abort_fence(struct drm_device *dev);
void msm_sde_compat_signal_fences(struct drm_device *dev);
void msm_sde_compat_flush_fences(struct drm_device *dev);

#endif /* __MSM_SDE_COMPAT_H__ */
