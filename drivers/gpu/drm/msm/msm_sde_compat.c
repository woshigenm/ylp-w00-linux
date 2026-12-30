// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal SDE DRM userspace ABI compatibility layer for mainline msm/dpu.
 */

#include <linux/device.h>
#include <linux/dma-fence.h>
#include <linux/file.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/sync_file.h>
#include <linux/types.h>
#include <linux/uaccess.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_mode_object.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_property.h>

#include "disp/dpu1/dpu_crtc.h"
#include "msm_drv.h"
#include "msm_sde_compat.h"
#include "msm_ylp_w00.h"

#define MSM_SDE_FENCE_OFFSET_MAX	1

struct msm_sde_compat_conn {
	struct drm_connector *connector;
	struct drm_connector_funcs funcs;
	struct list_head node;
};

struct msm_sde_compat_conn_state {
	struct drm_connector_state base;
	u32 retire_fence_offset;
};

#define to_msm_sde_compat_conn_state(ptr) \
	container_of(ptr, struct msm_sde_compat_conn_state, base)

struct msm_sde_compat_crtc {
	struct drm_crtc *crtc;
	struct drm_crtc_funcs funcs;
	struct list_head node;
};

/*
 * Wrap the DPU CRTC state with the SDE compat property value so the vendor
 * compatibility field stays out of struct dpu_crtc_state.
 */
struct msm_sde_compat_crtc_state {
	struct dpu_crtc_state dpu;
	u32 output_fence_offset;
};

#define to_msm_sde_compat_crtc_state(ptr) \
	container_of(ptr, struct msm_sde_compat_crtc_state, dpu.base)

struct msm_sde_compat {
	struct drm_device *dev;

	/* plane properties */
	struct drm_property *plane_capabilities;
	struct drm_property *plane_input_fence;
	struct drm_property *plane_excl_rect;
	struct drm_property *plane_h_decimate;
	struct drm_property *plane_v_decimate;
	struct drm_property *plane_src_config;
	struct drm_property *plane_fb_translation;
	struct drm_property *plane_blend_op;
	struct drm_property *plane_scaler_v2;
	struct drm_property *plane_lut_ed;
	struct drm_property *plane_lut_cir;
	struct drm_property *plane_lut_sep;
	struct drm_property *plane_csc_v1;

	/* crtc properties */
	struct drm_property *crtc_capabilities;
	struct drm_property *crtc_input_fence_timeout;
	struct drm_property *crtc_fence_error_handle_flag;
	struct drm_property *crtc_roi_v1;
	struct drm_property *crtc_dim_layer_v1;
	struct drm_property *crtc_core_clk;
	struct drm_property *crtc_core_ab;
	struct drm_property *crtc_core_ib;
	struct drm_property *crtc_llcc_ab;
	struct drm_property *crtc_llcc_ib;
	struct drm_property *crtc_dram_ab;
	struct drm_property *crtc_dram_ib;
	struct drm_property *crtc_rot_prefill_bw;
	struct drm_property *crtc_rot_clk;
	struct drm_property *crtc_security_level;
	struct drm_property *crtc_idle_time;
	struct drm_property *crtc_output_fence_offset;
	struct drm_property *crtc_output_fence;
	struct drm_property *crtc_cache_state;

	/* connector properties */
	struct drm_property *conn_capabilities;
	struct drm_property *conn_mode_properties;
	struct drm_property *conn_lp;
	struct drm_property *conn_retire_fence;
	struct drm_property *conn_retire_fence_offset;
	struct drm_property *conn_dst_x;
	struct drm_property *conn_dst_y;
	struct drm_property *conn_dst_w;
	struct drm_property *conn_dst_h;
	struct drm_property *conn_fb_id;
	struct drm_property *conn_autorefresh;
	struct drm_property *conn_hdr_metadata;
	struct drm_property *conn_topology_control;
	struct drm_property *conn_fb_translation;
	struct drm_property *conn_roi_v1;
	struct drm_property *conn_dimming_bl_lut;
	struct drm_property *conn_dimming_dyn_ctrl;
	struct drm_property *conn_dimming_min_bl;
	struct drm_property *conn_bl_scale;
	struct drm_property *conn_sv_bl_scale;
	struct drm_property *conn_brightness;

	struct list_head crtcs;
	struct list_head conns;

	struct list_head pending_fences;
	spinlock_t pending_lock;
	u32 fence_commit_count;
	u32 fence_done_count;
};

struct msm_sde_soft_fence {
	struct dma_fence base;
	spinlock_t lock;
	struct list_head node;
	u32 commit_id;
	u32 trigger;
};

static atomic64_t msm_sde_fence_context = ATOMIC64_INIT(0);

static const char *msm_sde_soft_fence_get_driver_name(struct dma_fence *fence)
{
	return "msm_sde_compat";
}

static const char *msm_sde_soft_fence_get_timeline_name(struct dma_fence *fence)
{
	return "sde_sw_fence";
}

static bool msm_sde_soft_fence_enable_signaling(struct dma_fence *fence)
{
	return true;
}

static void msm_sde_soft_fence_release(struct dma_fence *fence)
{
	struct msm_sde_soft_fence *sf = container_of(fence,
						     struct msm_sde_soft_fence,
						     base);

	kfree(sf);
}

static const struct dma_fence_ops msm_sde_soft_fence_ops = {
	.get_driver_name = msm_sde_soft_fence_get_driver_name,
	.get_timeline_name = msm_sde_soft_fence_get_timeline_name,
	.enable_signaling = msm_sde_soft_fence_enable_signaling,
	.release = msm_sde_soft_fence_release,
};

static int msm_sde_compat_install_fence(struct drm_device *dev, u64 user_ptr,
					u32 offset)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_sde_compat *c = priv ? priv->sde_compat : NULL;
	struct msm_sde_soft_fence *sf;
	struct sync_file *sync_file;
	s64 prev;
	int fd, ret;

	if (!user_ptr)
		return 0;
	if (!c)
		return -EINVAL;
	if (copy_from_user(&prev, (void __user *)(uintptr_t)user_ptr, sizeof(prev)))
		return -EFAULT;
	if (prev != -1)
		return 0;

	sf = kzalloc(sizeof(*sf), GFP_KERNEL);
	if (!sf)
		return -ENOMEM;
	spin_lock_init(&sf->lock);
	dma_fence_init(&sf->base, &msm_sde_soft_fence_ops, &sf->lock,
		       atomic64_inc_return(&msm_sde_fence_context), 1, 0);

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		ret = fd;
		goto err_put;
	}

	sync_file = sync_file_create(&sf->base);
	if (!sync_file) {
		ret = -ENOMEM;
		goto err_fd;
	}

	prev = fd;
	if (copy_to_user((void __user *)(uintptr_t)user_ptr, &prev, sizeof(prev))) {
		ret = -EFAULT;
		fput(sync_file->file);
		goto err_fd;
	}
	fd_install(fd, sync_file->file);

	spin_lock(&c->pending_lock);
	sf->commit_id = c->fence_commit_count + 1;
	sf->trigger = c->fence_commit_count + offset;
	list_add_tail(&sf->node, &c->pending_fences);
	spin_unlock(&c->pending_lock);

	return 0;

err_fd:
	put_unused_fd(fd);
err_put:
	dma_fence_signal(&sf->base);
	dma_fence_put(&sf->base);
	return ret;
}

static void msm_sde_compat_signal_list(struct list_head *local, int error)
{
	struct msm_sde_soft_fence *sf, *tmp;

	list_for_each_entry_safe(sf, tmp, local, node) {
		list_del_init(&sf->node);
		if (error)
			dma_fence_set_error(&sf->base, error);
		dma_fence_signal(&sf->base);
		dma_fence_put(&sf->base);
	}
}

static void msm_sde_compat_collect_fences(struct msm_sde_compat *c,
					  struct list_head *local, u32 done)
{
	struct msm_sde_soft_fence *sf, *tmp;

	lockdep_assert_held(&c->pending_lock);

	list_for_each_entry_safe(sf, tmp, &c->pending_fences, node) {
		if ((s32)(sf->trigger - done) <= 0) {
			list_del_init(&sf->node);
			list_add_tail(&sf->node, local);
		}
	}
}

/*
 * Match the stock SDE fence timeline: fences created during an atomic commit
 * are bound to a commit sequence number at creation time and only signal once
 * that commit and its offset have completed.  SDM submits the next atomic
 * request before the previous commit finishes, so a list-based "defer one
 * completed commit" scheme can release a fence too early.
 */
void msm_sde_compat_prepare_fence(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_sde_compat *c = priv ? priv->sde_compat : NULL;

	if (!c)
		return;

	spin_lock(&c->pending_lock);
	c->fence_commit_count++;
	spin_unlock(&c->pending_lock);
}

void msm_sde_compat_abort_fence(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_sde_compat *c = priv ? priv->sde_compat : NULL;
	struct msm_sde_soft_fence *sf, *tmp;
	LIST_HEAD(local);
	u32 aborted;

	if (!c)
		return;

	spin_lock(&c->pending_lock);
	aborted = c->fence_commit_count;
	if (c->fence_commit_count > c->fence_done_count)
		c->fence_commit_count--;
	list_for_each_entry_safe(sf, tmp, &c->pending_fences, node) {
		if (sf->commit_id == aborted) {
			list_del_init(&sf->node);
			list_add_tail(&sf->node, &local);
		}
	}
	spin_unlock(&c->pending_lock);

	msm_sde_compat_signal_list(&local, -ECANCELED);
}

void msm_sde_compat_signal_fences(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_sde_compat *c = priv ? priv->sde_compat : NULL;
	LIST_HEAD(local);

	if (!c)
		return;

	spin_lock(&c->pending_lock);
	if (c->fence_done_count < c->fence_commit_count)
		c->fence_done_count++;
	msm_sde_compat_collect_fences(c, &local, c->fence_done_count);
	spin_unlock(&c->pending_lock);

	msm_sde_compat_signal_list(&local, 0);
}

void msm_sde_compat_flush_fences(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_sde_compat *c = priv ? priv->sde_compat : NULL;
	LIST_HEAD(local);

	if (!c)
		return;

	spin_lock(&c->pending_lock);
	if (c->fence_done_count < c->fence_commit_count)
		c->fence_done_count = c->fence_commit_count;
	msm_sde_compat_collect_fences(c, &local, c->fence_done_count);
	spin_unlock(&c->pending_lock);

	msm_sde_compat_signal_list(&local, 0);
}

static void msm_sde_compat_cleanup(void *data)
{
	struct msm_sde_compat *c = data;
	LIST_HEAD(local);

	spin_lock(&c->pending_lock);
	list_splice_init(&c->pending_fences, &local);
	spin_unlock(&c->pending_lock);

	msm_sde_compat_signal_list(&local, 0);
}

static struct msm_sde_compat *msm_sde_compat_get(struct drm_device *dev)
{
	struct msm_drm_private *priv = dev->dev_private;
	struct msm_sde_compat *c;

	if (!priv)
		return NULL;

	if (priv->sde_compat)
		return priv->sde_compat;

	c = devm_kzalloc(dev->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return NULL;

	c->dev = dev;
	INIT_LIST_HEAD(&c->crtcs);
	INIT_LIST_HEAD(&c->conns);
	INIT_LIST_HEAD(&c->pending_fences);
	spin_lock_init(&c->pending_lock);

	if (devm_add_action_or_reset(dev->dev, msm_sde_compat_cleanup, c))
		return NULL;

	priv->sde_compat = c;
	return c;
}

static struct drm_property *sde_alloc_range(struct drm_device *dev,
					    const char *name, u64 min, u64 max)
{
	return drm_property_create_range(dev, 0, name, min, max);
}

static struct drm_property *sde_alloc_blob_prop(struct drm_device *dev,
						const char *name)
{
	return drm_property_create(dev,
				   DRM_MODE_PROP_BLOB | DRM_MODE_PROP_IMMUTABLE,
				   name, 0);
}

static struct drm_property *sde_alloc_writable_blob_prop(struct drm_device *dev,
							  const char *name)
{
	return drm_property_create(dev, DRM_MODE_PROP_BLOB, name, 0);
}

static struct drm_property_blob *sde_create_text_blob(struct drm_device *dev,
						      const char *text)
{
	size_t len = strlen(text) + 1; /* include trailing NUL like sde_kms_info */

	return drm_property_create_blob(dev, len, text);
}

/*
 * Build the plane "capabilities" text blob consumed by sde_drm::DRMPlane.
 * Format tokens are the 4CC characters used by DRM, optionally followed by
 * "/5/1" for the QCOM compressed (UBWC) modifier (vendor=5, value=1).
 */
static bool sde_format_is_ubwc_capable(u32 fmt)
{
	switch (fmt) {
	case DRM_FORMAT_ABGR8888:
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB2101010:
	case DRM_FORMAT_XRGB2101010:
	case DRM_FORMAT_BGR565:
	case DRM_FORMAT_NV12:
	case DRM_FORMAT_P010:
		return true;
	default:
		return false;
	}
}

static int sde_build_plane_capabilities(struct drm_device *dev,
					const u32 *formats,
					unsigned int num_formats,
					bool is_vig, bool is_cursor,
					int pipe_idx,
					struct drm_property_blob **out)
{
	char *fmt_buf, *buf;
	size_t fmt_len = 0, fmt_cap = 2048;
	size_t cap = 4096;
	unsigned int i;
	int ret = 0;

	fmt_buf = kzalloc(fmt_cap, GFP_KERNEL);
	if (!fmt_buf)
		return -ENOMEM;
	buf = kzalloc(cap, GFP_KERNEL);
	if (!buf) {
		kfree(fmt_buf);
		return -ENOMEM;
	}

	for (i = 0; i < num_formats; i++) {
		u32 fmt = formats[i];
		char fcc[5];
		int n;

		if (!fmt)
			continue;

		fcc[0] = fmt & 0xff;
		fcc[1] = (fmt >> 8) & 0xff;
		fcc[2] = (fmt >> 16) & 0xff;
		fcc[3] = (fmt >> 24) & 0xff;
		fcc[4] = '\0';

		n = scnprintf(fmt_buf + fmt_len, fmt_cap - fmt_len, "%s%s",
			      fmt_len ? " " : "", fcc);
		fmt_len += n;
		if (sde_format_is_ubwc_capable(fmt)) {
			n = scnprintf(fmt_buf + fmt_len, fmt_cap - fmt_len,
				      " %s/5/1", fcc);
			fmt_len += n;
		}
		if (fmt_len > fmt_cap - 32)
			break;
	}

	scnprintf(buf, cap,
			"pixel_formats=%s\n"
			"max_linewidth=%u\n"
			"max_upscale=%u\n"
			"max_downscale=%u\n"
			"max_horizontal_deci=%u\n"
			"max_vertical_deci=%u\n"
			"max_per_pipe_bw=%llu\n"
			"max_per_pipe_bw_high=%llu\n"
			"scaler_step_ver=%u\n"
			"pipe_idx=%d\n",
			fmt_buf,
			is_cursor ? 512U : 5120U /* qcom,sde-sspp-linewidth = <0x1400> */,
			is_vig ? 20U : 1U, is_vig ? 4U : 1U, 0U, 0U,
			4500000000ULL, 7100000000ULL,
			12293U /* qcom,sde-qseed-scalar-version = <0x3005> */,
			pipe_idx);

	*out = sde_create_text_blob(dev, buf);
	ret = IS_ERR(*out) ? PTR_ERR(*out) : 0;

	kfree(buf);
	kfree(fmt_buf);
	return ret;
}

static int sde_build_crtc_capabilities(struct drm_device *dev,
				       struct drm_property_blob **out)
{
	static const char caps[] =
		"hw_version=3489660928\n"
		"max_linewidth=2560\n"
		"max_blendstages=11\n"
		"qseed_type=qseed3lite\n"
		"smart_dma_rev=smart_dma_v2p5\n"
		"has_src_split=1\n"
		"has_hdr=0\n"
		"has_uidle=0\n"
		"skip_inline_rot_threshold=0\n"
		"core_ib_ff=1.0\n"
		"core_clk_ff=1.0\n"
		"dest_scale_prefill_lines=0\n"
		"undersized_prefill_lines=0\n"
		"macrotile_prefill_lines=4\n"
		"yuv_nv12_prefill_lines=8\n"
		"linear_prefill_lines=1\n"
		"downscaling_prefill_lines=1\n"
		"xtra_prefill_lines=2\n"
		"amortizable_threshold=25\n"
		"min_prefill_lines=0\n"
		"num_mnoc_ports=2\n"
		"axi_bus_width=32\n"
		"sec_ui_blendstage=0\n"
		"use_baselayer_for_stage=0\n"
		"dest_scaler_count=0\n"
		"max_dest_scale_up=0\n"
		"max_dest_scaler_input_width=0\n"
		"max_dest_scaler_output_width=0\n"
		"max_bandwidth_low=21400000000\n"
		"max_bandwidth_high=30200000000\n"
		"max_mdp_clk=650000000\n"
		"dspp_count=0\n"
		"demura_count=0\n"
		"dsc_block_count=0\n";

	*out = sde_create_text_blob(dev, caps);
	return IS_ERR(*out) ? PTR_ERR(*out) : 0;
}

static int sde_build_connector_capabilities(struct drm_device *dev,
					    struct drm_property_blob **out)
{
	static const char * const fmt_tokens[] = {
		"AR24", "AB24", "BA24", "XR24", "XB24", "BX24",
		"AR30", "AB30", "XR30", "XB30",
		"RG24", "BG24", "RG16", "BG16",
		"NV12", "NV21", "NV16", "NV61", "YUYV", "UYVY", "VYUY", "YVYU",
		"AR24/5/1", "AB24/5/1", "XR24/5/1", "XB24/5/1",
		"AR30/5/1", "XR30/5/1", "BG16/5/1", "NV12/5/1", "P010/5/1",
	};
	char *buf;
	size_t len = 0;
	unsigned int i;
	int ret;

	buf = kzalloc(2048, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	len = scnprintf(buf, 2048,
			"display type=primary\n"
			"panel name=%s\n"
			"panel mode=video\n"
			"dfps support=false\n"
			"qsync support=false\n"
			"dyn bitclk support=false\n"
			"panel orientation=none\n"
			"maxlinewidth=3200\n"
			"max os brightness=2047\n"
			"max panel backlight=4095\n"
			"backlight type=wled\n"
			"pixel_formats=",
			msm_ylp_w00_panel_name());
	for (i = 0; i < ARRAY_SIZE(fmt_tokens); i++)
		len += scnprintf(buf + len, 2048 - len, "%s%s",
				 i ? " " : "", fmt_tokens[i]);
	scnprintf(buf + len, 2048 - len, "\n");

	*out = sde_create_text_blob(dev, buf);
	ret = IS_ERR(*out) ? PTR_ERR(*out) : 0;
	kfree(buf);
	return ret;
}

static int sde_build_mode_properties(struct drm_device *dev,
				     struct drm_property_blob **out)
{
	/*
	 * The board data helper keeps the mode list order in sync with
	 * panel-ylp-w00's mode table: the sde_drm userspace parser consumes
	 * one mode_info block per connector mode in list order.
	 */
	const struct msm_ylp_w00_mode *modes;
	unsigned int num_modes;
	unsigned int allowed;
	size_t len = 0, cap = 4096;
	char *buf;
	unsigned int i;
	int ret;

	buf = kzalloc(cap, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	modes = msm_ylp_w00_modes(&num_modes);
	allowed = (1U << num_modes) - 1;

	for (i = 0; i < num_modes; i++) {
		len += scnprintf(buf + len, cap - len,
			"mode_name=%s\n"
			"submode_idx=0\n"
			"panel_mode_capabilities=1\n"
			"dsc_mode=0\n"
			"topology=sde_dualpipe\n"
			"bit_clk_rate=%llu\n"
			"qsync_min_fps=0\n"
			"mdp_transfer_time_us=0\n"
			"has_cwb_crop=0\n"
			"has_dedicated_cwb_support=0\n"
			"allowed_mode_switch=%u\n"
			"preferred_submode_idx=0\n",
			modes[i].name,
			(unsigned long long)modes[i].clock * 1000,
			allowed);
	}

	*out = sde_create_text_blob(dev, buf);
	ret = IS_ERR(*out) ? PTR_ERR(*out) : 0;
	kfree(buf);
	return ret;
}

static int msm_sde_compat_ensure_props(struct drm_device *dev)
{
	struct msm_sde_compat *c = msm_sde_compat_get(dev);
	static const struct drm_prop_enum_list blend_op[] = {
		{ 0, "not_defined" },
		{ 1, "opaque" },
		{ 2, "premultiplied" },
		{ 3, "coverage" },
		{ 4, "skip_blending" },
	};
	static const struct drm_prop_enum_list fb_translation[] = {
		{ 0, "non_sec" },
		{ 1, "sec" },
		{ 2, "non_sec_direct_translation" },
		{ 3, "sec_direct_translation" },
	};
	static const struct drm_prop_enum_list security_level[] = {
		{ 0, "sec_and_non_sec" },
		{ 1, "sec_only" },
	};
	static const struct drm_prop_enum_list cache_state[] = {
		{ 0, "cache_state_disabled" },
		{ 1, "cache_state_enabled" },
	};
	static const struct drm_prop_enum_list fence_error_handle_flag[] = {
		{ 0, "fence_error_handle_disable" },
		{ 1, "fence_error_handle_enable" },
	};
	static const struct drm_prop_enum_list power_mode[] = {
		{ 0, "ON" },
		{ 1, "LP1" },
		{ 2, "LP2" },
		{ 5, "OFF" },
	};
	u64 umax = U64_MAX;

	if (!c)
		return -ENOMEM;
	if (c->plane_capabilities)
		return 0;

	/* ----- plane properties ----- */
	c->plane_capabilities = sde_alloc_blob_prop(dev, "capabilities");
	c->plane_input_fence = sde_alloc_range(dev, "input_fence", 0, umax);
	c->plane_excl_rect = sde_alloc_range(dev, "excl_rect_v1", 0, umax);
	c->plane_h_decimate = sde_alloc_range(dev, "h_decimate", 0, U32_MAX);
	c->plane_v_decimate = sde_alloc_range(dev, "v_decimate", 0, U32_MAX);
	c->plane_src_config = sde_alloc_range(dev, "src_config", 0, U32_MAX);
	c->plane_fb_translation = drm_property_create_enum(dev, 0,
			"fb_translation_mode", fb_translation,
			ARRAY_SIZE(fb_translation));
	c->plane_blend_op = drm_property_create_enum(dev, 0, "blend_op",
			blend_op, ARRAY_SIZE(blend_op));
	c->plane_scaler_v2 = sde_alloc_range(dev, "scaler_v2", 0, umax);
	c->plane_lut_ed = sde_alloc_writable_blob_prop(dev, "lut_ed");
	c->plane_lut_cir = sde_alloc_writable_blob_prop(dev, "lut_cir");
	c->plane_lut_sep = sde_alloc_writable_blob_prop(dev, "lut_sep");
	c->plane_csc_v1 = sde_alloc_range(dev, "csc_v1", 0, umax);

	/* ----- crtc properties ----- */
	c->crtc_capabilities = sde_alloc_blob_prop(dev, "capabilities");
	c->crtc_input_fence_timeout = sde_alloc_range(dev, "input_fence_timeout",
						      0, U32_MAX);
	c->crtc_fence_error_handle_flag = drm_property_create_enum(dev, 0,
			"fence_error_handle_flag", fence_error_handle_flag,
			ARRAY_SIZE(fence_error_handle_flag));
	c->crtc_roi_v1 = sde_alloc_range(dev, "sde_drm_roi_v1", 0, umax);
	c->crtc_dim_layer_v1 = sde_alloc_range(dev, "dim_layer_v1", 0, umax);
	c->crtc_core_clk = sde_alloc_range(dev, "core_clk", 0, umax);
	c->crtc_core_ab = sde_alloc_range(dev, "core_ab", 0, umax);
	c->crtc_core_ib = sde_alloc_range(dev, "core_ib", 0, umax);
	c->crtc_llcc_ab = sde_alloc_range(dev, "llcc_ab", 0, umax);
	c->crtc_llcc_ib = sde_alloc_range(dev, "llcc_ib", 0, umax);
	c->crtc_dram_ab = sde_alloc_range(dev, "dram_ab", 0, umax);
	c->crtc_dram_ib = sde_alloc_range(dev, "dram_ib", 0, umax);
	c->crtc_rot_prefill_bw = sde_alloc_range(dev, "rot_prefill_bw", 0, umax);
	c->crtc_rot_clk = sde_alloc_range(dev, "rot_clk", 0, umax);
	c->crtc_security_level = drm_property_create_enum(dev, 0,
			"security_level", security_level,
			ARRAY_SIZE(security_level));
	c->crtc_idle_time = sde_alloc_range(dev, "idle_time", 0, U32_MAX);
	c->crtc_output_fence_offset = sde_alloc_range(dev, "output_fence_offset", 0,
						      MSM_SDE_FENCE_OFFSET_MAX);
	c->crtc_output_fence = sde_alloc_range(dev, "output_fence", 0, umax);
	c->crtc_cache_state = drm_property_create_enum(dev, 0, "cache_state",
			cache_state, ARRAY_SIZE(cache_state));

	/* ----- connector properties ----- */
	c->conn_capabilities = sde_alloc_blob_prop(dev, "capabilities");
	c->conn_mode_properties = sde_alloc_blob_prop(dev, "mode_properties");
	c->conn_lp = drm_property_create_enum(dev, 0, "LP", power_mode,
			ARRAY_SIZE(power_mode));
	c->conn_retire_fence = sde_alloc_range(dev, "RETIRE_FENCE", 0, umax);
	c->conn_retire_fence_offset = sde_alloc_range(dev, "RETIRE_FENCE_OFFSET", 0,
						      MSM_SDE_FENCE_OFFSET_MAX);
	c->conn_dst_x = sde_alloc_range(dev, "DST_X", 0, U32_MAX);
	c->conn_dst_y = sde_alloc_range(dev, "DST_Y", 0, U32_MAX);
	c->conn_dst_w = sde_alloc_range(dev, "DST_W", 0, U32_MAX);
	c->conn_dst_h = sde_alloc_range(dev, "DST_H", 0, U32_MAX);
	c->conn_fb_id = sde_alloc_range(dev, "FB_ID", 0, U32_MAX);
	c->conn_autorefresh = sde_alloc_range(dev, "autorefresh", 0, U32_MAX);
	c->conn_hdr_metadata = sde_alloc_range(dev, "hdr_metadata", 0, umax);
	c->conn_topology_control = sde_alloc_range(dev, "topology_control", 0, U32_MAX);
	c->conn_fb_translation = drm_property_create_enum(dev, 0,
			"fb_translation_mode", fb_translation,
			ARRAY_SIZE(fb_translation));
	c->conn_roi_v1 = sde_alloc_range(dev, "sde_drm_roi_v1", 0, umax);
	c->conn_dimming_bl_lut = sde_alloc_writable_blob_prop(dev,
			"dimming_bl_lut");
	c->conn_dimming_dyn_ctrl = sde_alloc_range(dev, "dimming_dyn_ctrl",
						   0, umax);
	c->conn_dimming_min_bl = sde_alloc_range(dev, "dimming_min_bl",
						 0, 4095);
	c->conn_bl_scale = sde_alloc_range(dev, "bl_scale", 0, U32_MAX);
	c->conn_sv_bl_scale = sde_alloc_range(dev, "sv_bl_scale", 0,
					      U32_MAX);
	c->conn_brightness = sde_alloc_range(dev, "brightness", 0, 4095);

	if (!c->plane_capabilities || !c->plane_input_fence ||
	    !c->plane_excl_rect || !c->plane_h_decimate ||
	    !c->plane_v_decimate || !c->plane_src_config ||
	    !c->plane_fb_translation || !c->plane_blend_op ||
	    !c->plane_scaler_v2 || !c->plane_lut_ed ||
	    !c->plane_lut_cir || !c->plane_lut_sep ||
	    !c->plane_csc_v1 ||
	    !c->crtc_capabilities || !c->crtc_input_fence_timeout ||
	    !c->crtc_fence_error_handle_flag || !c->crtc_roi_v1 ||
	    !c->crtc_dim_layer_v1 || !c->crtc_core_clk ||
	    !c->crtc_core_ab || !c->crtc_core_ib ||
	    !c->crtc_llcc_ab || !c->crtc_llcc_ib ||
	    !c->crtc_dram_ab || !c->crtc_dram_ib ||
	    !c->crtc_rot_prefill_bw || !c->crtc_rot_clk ||
	    !c->crtc_security_level || !c->crtc_idle_time ||
	    !c->crtc_output_fence_offset || !c->crtc_output_fence ||
	    !c->crtc_cache_state ||
	    !c->conn_capabilities || !c->conn_mode_properties ||
	    !c->conn_lp || !c->conn_retire_fence ||
	    !c->conn_retire_fence_offset || !c->conn_dst_x ||
	    !c->conn_dst_y || !c->conn_dst_w || !c->conn_dst_h ||
	    !c->conn_fb_id || !c->conn_autorefresh ||
	    !c->conn_hdr_metadata || !c->conn_topology_control ||
	    !c->conn_fb_translation || !c->conn_roi_v1 ||
	    !c->conn_dimming_bl_lut || !c->conn_dimming_dyn_ctrl ||
	    !c->conn_dimming_min_bl || !c->conn_bl_scale ||
	    !c->conn_sv_bl_scale || !c->conn_brightness)
		return -ENOMEM;

	return 0;
}

int msm_sde_compat_init_plane(struct drm_plane *plane,
			      const u32 *formats, unsigned int num_formats,
			      bool is_vig, bool is_cursor, int pipe_idx)
{
	struct drm_device *dev = plane->dev;
	struct msm_sde_compat *c;
	struct drm_property_blob *blob;
	int ret;

	if (!dev || !plane)
		return -EINVAL;

	if (!msm_is_ylp_w00())
		return 0;

	ret = msm_sde_compat_ensure_props(dev);
	if (ret)
		return ret;
	c = msm_sde_compat_get(dev);

	ret = sde_build_plane_capabilities(dev, formats, num_formats,
					   is_vig, is_cursor, pipe_idx, &blob);
	if (ret)
		return ret;

	drm_object_attach_property(&plane->base, c->plane_capabilities,
				   blob->base.id);
	drm_object_attach_property(&plane->base, c->plane_input_fence, 0);
	drm_object_attach_property(&plane->base, c->plane_excl_rect, 0);
	drm_object_attach_property(&plane->base, c->plane_h_decimate, 0);
	drm_object_attach_property(&plane->base, c->plane_v_decimate, 0);
	drm_object_attach_property(&plane->base, c->plane_src_config, 0);
	drm_object_attach_property(&plane->base, c->plane_fb_translation, 0);
	drm_object_attach_property(&plane->base, c->plane_blend_op, 0);

	if (is_vig && !is_cursor) {
		drm_object_attach_property(&plane->base, c->plane_scaler_v2, 0);
		drm_object_attach_property(&plane->base, c->plane_lut_ed, 0);
		drm_object_attach_property(&plane->base, c->plane_lut_cir, 0);
		drm_object_attach_property(&plane->base, c->plane_lut_sep, 0);
		drm_object_attach_property(&plane->base, c->plane_csc_v1, 0);
	}

	DRM_DEBUG_KMS("sde-compat: plane %s type=%d vig=%d cursor=%d pipe_idx=%d formats=%u\n",
		 plane->name, plane->type, is_vig, is_cursor, pipe_idx,
		 num_formats);
	return 0;
}

static int msm_sde_compat_crtc_set_property(struct drm_crtc *crtc,
					   struct drm_crtc_state *state,
					   struct drm_property *property,
					   uint64_t val);
static int msm_sde_compat_crtc_get_property(struct drm_crtc *crtc,
					   const struct drm_crtc_state *state,
					   struct drm_property *property,
					   uint64_t *val);

static struct drm_crtc_state *
msm_sde_compat_crtc_create_state(struct drm_crtc *crtc)
{
	struct msm_sde_compat_crtc_state *cstate;

	cstate = kzalloc(sizeof(*cstate), GFP_KERNEL);
	if (!cstate)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_crtc_state_init(&cstate->dpu.base, crtc);

	return &cstate->dpu.base;
}

static struct drm_crtc_state *
msm_sde_compat_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct msm_sde_compat_crtc_state *cstate, *old_cstate;

	if (WARN_ON(!crtc->state))
		return NULL;

	old_cstate = to_msm_sde_compat_crtc_state(crtc->state);
	cstate = kmemdup(old_cstate, sizeof(*old_cstate), GFP_KERNEL);
	if (!cstate)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &cstate->dpu.base);

	return &cstate->dpu.base;
}

static void
msm_sde_compat_crtc_destroy_state(struct drm_crtc *crtc,
				  struct drm_crtc_state *state)
{
	__drm_atomic_helper_crtc_destroy_state(state);
	kfree(to_msm_sde_compat_crtc_state(state));
}

int msm_sde_compat_init_crtc(struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;
	struct msm_sde_compat *c;
	struct msm_sde_compat_crtc *cc;
	struct drm_property_blob *blob;
	int ret;

	if (!dev || !crtc)
		return -EINVAL;

	if (!msm_is_ylp_w00())
		return 0;

	ret = msm_sde_compat_ensure_props(dev);
	if (ret)
		return ret;
	c = msm_sde_compat_get(dev);

	ret = sde_build_crtc_capabilities(dev, &blob);
	if (ret)
		return ret;

	cc = devm_kzalloc(dev->dev, sizeof(*cc), GFP_KERNEL);
	if (!cc) {
		ret = -ENOMEM;
		goto err_put_blob;
	}

	cc->crtc = crtc;
	if (crtc->funcs)
		cc->funcs = *crtc->funcs;

	if (crtc->state) {
		struct drm_crtc_state *old_state = crtc->state;
		struct drm_crtc_state *new_state;

		new_state = msm_sde_compat_crtc_create_state(crtc);
		if (IS_ERR(new_state)) {
			ret = PTR_ERR(new_state);
			goto err_put_blob;
		}

		__drm_atomic_helper_crtc_duplicate_state(crtc, new_state);
		crtc->state = new_state;
		if (cc->funcs.atomic_destroy_state)
			cc->funcs.atomic_destroy_state(crtc, old_state);
		else
			kfree(old_state);
	}

	cc->funcs.atomic_create_state = msm_sde_compat_crtc_create_state;
	cc->funcs.atomic_duplicate_state = msm_sde_compat_crtc_duplicate_state;
	cc->funcs.atomic_destroy_state = msm_sde_compat_crtc_destroy_state;
	cc->funcs.atomic_set_property = msm_sde_compat_crtc_set_property;
	cc->funcs.atomic_get_property = msm_sde_compat_crtc_get_property;
	crtc->funcs = &cc->funcs;
	list_add_tail(&cc->node, &c->crtcs);

	drm_object_attach_property(&crtc->base, c->crtc_capabilities,
				   blob->base.id);
	drm_object_attach_property(&crtc->base, c->crtc_input_fence_timeout, 0);
	drm_object_attach_property(&crtc->base,
				   c->crtc_fence_error_handle_flag, 0);
	drm_object_attach_property(&crtc->base, c->crtc_roi_v1, 0);
	drm_object_attach_property(&crtc->base, c->crtc_dim_layer_v1, 0);
	drm_object_attach_property(&crtc->base, c->crtc_core_clk, 0);
	drm_object_attach_property(&crtc->base, c->crtc_core_ab, 0);
	drm_object_attach_property(&crtc->base, c->crtc_core_ib, 0);
	drm_object_attach_property(&crtc->base, c->crtc_llcc_ab, 0);
	drm_object_attach_property(&crtc->base, c->crtc_llcc_ib, 0);
	drm_object_attach_property(&crtc->base, c->crtc_dram_ab, 0);
	drm_object_attach_property(&crtc->base, c->crtc_dram_ib, 0);
	drm_object_attach_property(&crtc->base, c->crtc_rot_prefill_bw, 0);
	drm_object_attach_property(&crtc->base, c->crtc_rot_clk, 0);
	drm_object_attach_property(&crtc->base, c->crtc_security_level, 0);
	drm_object_attach_property(&crtc->base, c->crtc_idle_time, 0);
	drm_object_attach_property(&crtc->base, c->crtc_output_fence_offset, 0);
	drm_object_attach_property(&crtc->base, c->crtc_output_fence, 0);
	drm_object_attach_property(&crtc->base, c->crtc_cache_state, 0);

	DRM_DEBUG_KMS("sde-compat: crtc %s\n", crtc->name);
	return 0;

err_put_blob:
	drm_property_blob_put(blob);
	return ret;
}

static int msm_sde_compat_connector_set_prop(struct drm_connector *connector,
					     struct drm_connector_state *state,
					     struct drm_property *property,
					     uint64_t val)
{
	struct msm_sde_compat_conn_state *cstate =
		to_msm_sde_compat_conn_state(state);
	struct drm_device *dev = connector->dev;
	struct msm_sde_compat *c = msm_sde_compat_get(dev);

	if (!c)
		return -EINVAL;

	if (property == c->conn_capabilities ||
	    property == c->conn_mode_properties)
		return 0;

	if (property == c->conn_lp)
		return 0;

	if (property == c->conn_retire_fence) {
		/*
		 * Stock _sde_connector_set_prop_retire_fence() adds the
		 * SDM-supplied offset (1 for unified GPU draw) plus one to
		 * account for the timeline increment during prepare_commit.
		 */
		return msm_sde_compat_install_fence(dev, val,
						    cstate->retire_fence_offset + 1);
	}

	if (property == c->conn_retire_fence_offset) {
		if (val > MSM_SDE_FENCE_OFFSET_MAX)
			return -EINVAL;
		cstate->retire_fence_offset = val;
		return 0;
	}

	if (property == c->conn_dst_x || property == c->conn_dst_y ||
	    property == c->conn_dst_w || property == c->conn_dst_h ||
	    property == c->conn_fb_id || property == c->conn_autorefresh ||
	    property == c->conn_hdr_metadata ||
	    property == c->conn_topology_control ||
	    property == c->conn_fb_translation ||
	    property == c->conn_roi_v1 ||
	    property == c->conn_dimming_bl_lut ||
	    property == c->conn_dimming_dyn_ctrl ||
	    property == c->conn_dimming_min_bl ||
	    property == c->conn_bl_scale ||
	    property == c->conn_sv_bl_scale ||
	    property == c->conn_brightness)
		return 0;

	return -EINVAL;
}

static int msm_sde_compat_connector_get_prop(struct drm_connector *connector,
					     const struct drm_connector_state *state,
					     struct drm_property *property,
					     uint64_t *val)
{
	const struct msm_sde_compat_conn_state *cstate =
		to_msm_sde_compat_conn_state(state);
	struct drm_device *dev = connector->dev;
	struct msm_sde_compat *c = msm_sde_compat_get(dev);

	if (!c)
		return -EINVAL;

	if (property == c->conn_retire_fence)
		*val = ~0ULL;
	else if (property == c->conn_retire_fence_offset)
		*val = cstate->retire_fence_offset;
	else
		*val = 0;

	if (property == c->conn_lp || property == c->conn_retire_fence ||
	    property == c->conn_retire_fence_offset ||
	    property == c->conn_dst_x || property == c->conn_dst_y ||
	    property == c->conn_dst_w || property == c->conn_dst_h ||
	    property == c->conn_fb_id || property == c->conn_autorefresh ||
	    property == c->conn_hdr_metadata ||
	    property == c->conn_topology_control ||
	    property == c->conn_fb_translation ||
	    property == c->conn_roi_v1 ||
	    property == c->conn_dimming_bl_lut ||
	    property == c->conn_dimming_dyn_ctrl ||
	    property == c->conn_dimming_min_bl ||
	    property == c->conn_bl_scale ||
	    property == c->conn_sv_bl_scale ||
	    property == c->conn_brightness)
		return 0;

	return -EINVAL;
}

static struct drm_connector_state *
msm_sde_compat_connector_create_state(struct drm_connector *connector)
{
	struct msm_sde_compat_conn_state *state;

	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_connector_state_init(&state->base, connector);

	return &state->base;
}

static struct drm_connector_state *
msm_sde_compat_connector_duplicate_state(struct drm_connector *connector)
{
	const struct msm_sde_compat_conn_state *old_state;
	struct msm_sde_compat_conn_state *state;

	if (WARN_ON(!connector->state))
		return NULL;

	old_state = to_msm_sde_compat_conn_state(connector->state);
	state = kmalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;

	__drm_atomic_helper_connector_duplicate_state(connector, &state->base);
	state->retire_fence_offset = old_state->retire_fence_offset;

	return &state->base;
}

static void
msm_sde_compat_connector_destroy_state(struct drm_connector *connector,
				       struct drm_connector_state *state)
{
	__drm_atomic_helper_connector_destroy_state(state);
	kfree(to_msm_sde_compat_conn_state(state));
}

int msm_sde_compat_init_connector(struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;
	struct msm_sde_compat *c;
	struct msm_sde_compat_conn *cc;
	struct drm_property_blob *caps_blob, *mode_blob;
	int ret;

	if (!dev || !connector)
		return -EINVAL;

	if (!msm_is_ylp_w00())
		return 0;

	ret = msm_sde_compat_ensure_props(dev);
	if (ret)
		return ret;
	c = msm_sde_compat_get(dev);
	if (!c)
		return -ENOMEM;

	ret = sde_build_connector_capabilities(dev, &caps_blob);
	if (ret)
		return ret;
	ret = sde_build_mode_properties(dev, &mode_blob);
	if (ret)
		goto err_put_caps;

	cc = devm_kzalloc(dev->dev, sizeof(*cc), GFP_KERNEL);
	if (!cc) {
		ret = -ENOMEM;
		goto err_put_mode;
	}

	cc->connector = connector;
	if (connector->funcs)
		cc->funcs = *connector->funcs;

	if (connector->state) {
		struct drm_connector_state *old_state = connector->state;
		struct drm_connector_state *new_state;

		new_state = msm_sde_compat_connector_create_state(connector);
		if (IS_ERR(new_state)) {
			ret = PTR_ERR(new_state);
			goto err_put_mode;
		}

		__drm_atomic_helper_connector_duplicate_state(connector, new_state);
		connector->state = new_state;
		if (cc->funcs.atomic_destroy_state)
			cc->funcs.atomic_destroy_state(connector, old_state);
		else
			kfree(old_state);
	}

	cc->funcs.atomic_create_state = msm_sde_compat_connector_create_state;
	cc->funcs.atomic_duplicate_state = msm_sde_compat_connector_duplicate_state;
	cc->funcs.atomic_destroy_state = msm_sde_compat_connector_destroy_state;
	cc->funcs.atomic_set_property = msm_sde_compat_connector_set_prop;
	cc->funcs.atomic_get_property = msm_sde_compat_connector_get_prop;
	connector->funcs = &cc->funcs;
	list_add_tail(&cc->node, &c->conns);

	drm_object_attach_property(&connector->base, c->conn_capabilities,
				   caps_blob->base.id);
	drm_object_attach_property(&connector->base, c->conn_mode_properties,
				   mode_blob->base.id);
	drm_object_attach_property(&connector->base, c->conn_lp, 0);
	drm_object_attach_property(&connector->base, c->conn_retire_fence, 0);
	drm_object_attach_property(&connector->base,
				   c->conn_retire_fence_offset, 0);
	drm_object_attach_property(&connector->base, c->conn_dst_x, 0);
	drm_object_attach_property(&connector->base, c->conn_dst_y, 0);
	drm_object_attach_property(&connector->base, c->conn_dst_w, 0);
	drm_object_attach_property(&connector->base, c->conn_dst_h, 0);
	drm_object_attach_property(&connector->base, c->conn_fb_id, 0);
	drm_object_attach_property(&connector->base, c->conn_autorefresh, 0);
	drm_object_attach_property(&connector->base, c->conn_hdr_metadata, 0);
	drm_object_attach_property(&connector->base,
				   c->conn_topology_control, 0);
	drm_object_attach_property(&connector->base,
				   c->conn_fb_translation, 0);
	drm_object_attach_property(&connector->base, c->conn_roi_v1, 0);
	drm_object_attach_property(&connector->base,
				   c->conn_dimming_bl_lut, 0);
	drm_object_attach_property(&connector->base,
				   c->conn_dimming_dyn_ctrl, 0);
	drm_object_attach_property(&connector->base,
				   c->conn_dimming_min_bl, 0);
	drm_object_attach_property(&connector->base, c->conn_bl_scale, 0);
	drm_object_attach_property(&connector->base,
				   c->conn_sv_bl_scale, 0);
	drm_object_attach_property(&connector->base, c->conn_brightness, 0);

	DRM_DEBUG_KMS("sde-compat: connector %s type=%d\n",
		 connector->name, connector->connector_type);
	return 0;

err_put_mode:
	drm_property_blob_put(mode_blob);
err_put_caps:
	drm_property_blob_put(caps_blob);
	return ret;
}

int msm_sde_compat_plane_set_property(struct drm_plane *plane,
				      struct drm_plane_state *state,
				      struct drm_property *property,
				      uint64_t val)
{
	struct drm_device *dev = plane->dev;
	struct msm_sde_compat *c = msm_sde_compat_get(dev);

	if (!c)
		return -EINVAL;

	if (property == c->plane_blend_op) {
		/*
		 * SDE blend_op: 0 undefined, 1 opaque, 2 premultiplied,
		 * 3 coverage, 4 skip_blending.
		 * Mainline DRM: 0 premultiplied, 1 coverage, 2 pixel_none.
		 */
		switch (val) {
		case 1:
		case 4:
			state->pixel_blend_mode = DRM_MODE_BLEND_PIXEL_NONE;
			break;
		case 2:
			state->pixel_blend_mode = DRM_MODE_BLEND_PREMULTI;
			break;
		case 3:
			state->pixel_blend_mode = DRM_MODE_BLEND_COVERAGE;
			break;
		default:
			break;
		}
		return 0;
	}

	if (property == c->plane_input_fence) {
		struct dma_fence *fence;

		if ((s64)val == -1) {
			dma_fence_put(state->fence);
			state->fence = NULL;
			return 0;
		}
		if (state->fence)
			return -EINVAL;
		fence = sync_file_get_fence((int)val);
		if (!fence)
			return -EINVAL;
		state->fence = fence;
		return 0;
	}

	if (property == c->plane_excl_rect ||
	    property == c->plane_h_decimate ||
	    property == c->plane_v_decimate ||
	    property == c->plane_src_config ||
	    property == c->plane_fb_translation ||
	    property == c->plane_scaler_v2 ||
	    property == c->plane_lut_ed ||
	    property == c->plane_lut_cir ||
	    property == c->plane_lut_sep ||
	    property == c->plane_csc_v1)
		return 0;

	return -EINVAL;
}

int msm_sde_compat_plane_get_property(struct drm_plane *plane,
				      const struct drm_plane_state *state,
				      struct drm_property *property,
				      uint64_t *val)
{
	struct drm_device *dev = plane->dev;
	struct msm_sde_compat *c = msm_sde_compat_get(dev);

	if (!c)
		return -EINVAL;

	if (property == c->plane_input_fence ||
	    property == c->plane_excl_rect ||
	    property == c->plane_h_decimate ||
	    property == c->plane_v_decimate ||
	    property == c->plane_src_config ||
	    property == c->plane_fb_translation ||
	    property == c->plane_blend_op ||
	    property == c->plane_scaler_v2 ||
	    property == c->plane_lut_ed ||
	    property == c->plane_lut_cir ||
	    property == c->plane_lut_sep ||
	    property == c->plane_csc_v1) {
		*val = 0;
		return 0;
	}

	return -EINVAL;
}

static int msm_sde_compat_crtc_set_property(struct drm_crtc *crtc,
					   struct drm_crtc_state *state,
					   struct drm_property *property,
					   uint64_t val)
{
	struct msm_sde_compat_crtc_state *cstate =
		to_msm_sde_compat_crtc_state(state);
	struct drm_device *dev = crtc->dev;
	struct msm_sde_compat *c = msm_sde_compat_get(dev);

	if (!c)
		return -EINVAL;

	if (property == c->crtc_output_fence) {
		/*
		 * Stock _sde_crtc_get_output_fence() adds one for video mode
		 * (release fence signals after the next frame update) and one
		 * for the timeline increment during prepare_commit.
		 */
		return msm_sde_compat_install_fence(dev, val,
						    cstate->output_fence_offset + 2);
	}

	if (property == c->crtc_output_fence_offset) {
		if (val > MSM_SDE_FENCE_OFFSET_MAX)
			return -EINVAL;
		cstate->output_fence_offset = val;
		return 0;
	}

	if (property == c->crtc_input_fence_timeout ||
	    property == c->crtc_fence_error_handle_flag ||
	    property == c->crtc_roi_v1 ||
	    property == c->crtc_dim_layer_v1 ||
	    property == c->crtc_core_clk ||
	    property == c->crtc_core_ab ||
	    property == c->crtc_core_ib ||
	    property == c->crtc_llcc_ab ||
	    property == c->crtc_llcc_ib ||
	    property == c->crtc_dram_ab ||
	    property == c->crtc_dram_ib ||
	    property == c->crtc_rot_prefill_bw ||
	    property == c->crtc_rot_clk ||
	    property == c->crtc_security_level ||
	    property == c->crtc_idle_time ||
	    property == c->crtc_cache_state)
		return 0;

	return -EINVAL;
}

static int msm_sde_compat_crtc_get_property(struct drm_crtc *crtc,
					   const struct drm_crtc_state *state,
					   struct drm_property *property,
					   uint64_t *val)
{
	const struct msm_sde_compat_crtc_state *cstate =
		to_msm_sde_compat_crtc_state(state);
	struct drm_device *dev = crtc->dev;
	struct msm_sde_compat *c = msm_sde_compat_get(dev);

	if (!c)
		return -EINVAL;

	if (property == c->crtc_output_fence_offset) {
		*val = cstate->output_fence_offset;
		return 0;
	}

	if (property == c->crtc_input_fence_timeout ||
	    property == c->crtc_fence_error_handle_flag ||
	    property == c->crtc_roi_v1 ||
	    property == c->crtc_dim_layer_v1 ||
	    property == c->crtc_core_clk ||
	    property == c->crtc_core_ab ||
	    property == c->crtc_core_ib ||
	    property == c->crtc_llcc_ab ||
	    property == c->crtc_llcc_ib ||
	    property == c->crtc_dram_ab ||
	    property == c->crtc_dram_ib ||
	    property == c->crtc_rot_prefill_bw ||
	    property == c->crtc_rot_clk ||
	    property == c->crtc_security_level ||
	    property == c->crtc_idle_time ||
	    property == c->crtc_output_fence ||
	    property == c->crtc_cache_state) {
		*val = 0;
		return 0;
	}

	return -EINVAL;
}
