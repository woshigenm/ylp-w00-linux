// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 woshigenm <woshigenm@gmail.com>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/ylp-panel-notify.h>
#include <linux/ylp-panel.h>
#include <linux/regulator/consumer.h>
#include <linux/rt4539-backlight.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include "panel-ylp-w00-cmds.h"

struct ylp_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi[2];
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vsp_gpio;
	struct gpio_desc *vsn_gpio;
	struct regulator_bulk_data *supplies;
	bool first_prepare_done;
	bool enabled;
	unsigned int target_fps;
	u8 cmd_group;
};

static struct ylp_panel *ylp_panel_ctx;

static const struct regulator_bulk_data ylp_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vdd" },
	{ .supply = "vci" },
	{ .supply = "tvdd" },
};

static BLOCKING_NOTIFIER_HEAD(ylp_panel_power_chain);

int ylp_panel_register_power_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&ylp_panel_power_chain, nb);
}
EXPORT_SYMBOL_GPL(ylp_panel_register_power_notifier);

int ylp_panel_unregister_power_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&ylp_panel_power_chain, nb);
}
EXPORT_SYMBOL_GPL(ylp_panel_unregister_power_notifier);

static void ylp_panel_notify_power(bool on)
{
	blocking_notifier_call_chain(&ylp_panel_power_chain,
				     on ? YLP_PANEL_POWER_ON : YLP_PANEL_POWER_OFF,
				     NULL);
}

static inline struct ylp_panel *to_ylp_panel(struct drm_panel *panel)
{
	return container_of(panel, struct ylp_panel, panel);
}

static inline struct mipi_dsi_device *ylp_primary_dsi(struct ylp_panel *ctx)
{
	/* Commands are synchronized by DSI1 in bonded dual-DSI mode. */
	return ctx->dsi[1];
}

static int ylp_send_cmd_table(struct mipi_dsi_device *dsi,
			      const u8 *data, size_t len)
{
	size_t off = 0;

	while (off + 7 <= len) {
		u8 type = data[off];
		u8 wait = data[off + 4];
		u16 plen = (data[off + 5] << 8) | data[off + 6];
		const u8 *payload = &data[off + 7];
		int ret;

		if (off + 7 + plen > len)
			return -EINVAL;

		switch (type) {
		case MIPI_DSI_DCS_LONG_WRITE:
		case MIPI_DSI_DCS_SHORT_WRITE:
		case MIPI_DSI_DCS_SHORT_WRITE_PARAM:
			break;
		default:
			dev_err(&dsi->dev, "unsupported command type 0x%02x\n",
				type);
			return -EINVAL;
		}

		ret = mipi_dsi_dcs_write_buffer(dsi, payload, plen);
		if (ret < 0) {
			dev_err(&dsi->dev, "cmd idx %zu type 0x%02x failed: %d\n",
				off, type, ret);
			return ret;
		}

		if (wait)
			msleep(wait);

		off += 7 + plen;
	}

	return off == len ? 0 : -EINVAL;
}

static void ylp_panel_reset(struct ylp_panel *ctx)
{
	/* Active-low reset: raw sequence 1 (10 ms), 0 (2 ms), 1 (5 ms). */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 10100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(2000, 2100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 5100);
}

static int ylp_panel_prepare(struct drm_panel *panel)
{
	struct ylp_panel *ctx = to_ylp_panel(panel);
	struct mipi_dsi_device *dsi = ylp_primary_dsi(ctx);
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ylp_supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(panel->dev, "failed to enable supplies: %d\n", ret);
		return ret;
	}

	usleep_range(5000, 5100);

	if (ctx->vsp_gpio) {
		gpiod_set_value_cansleep(ctx->vsp_gpio, 1);
		msleep(10);
	}
	if (ctx->vsn_gpio) {
		gpiod_set_value_cansleep(ctx->vsn_gpio, 1);
		msleep(10);
	}

	/*
	 * The bootloader/KBL may leave the DDIC in a warm display-on state.
	 * Replay the stock display-off/sleep-in sequence before the first
	 * hardware reset, as the OnePlus 15 panel driver does for the same
	 * class of warm-DDIC failure; ignore errors on a cold/sleeping panel.
	 */
	if (!ctx->first_prepare_done) {
		ctx->first_prepare_done = true;
		ret = ylp_send_cmd_table(dsi, ylp_off_cmd, sizeof(ylp_off_cmd));
		if (ret < 0)
			dev_warn(panel->dev,
				 "first-prepare power-down failed: %d\n", ret);
	}

	ylp_panel_reset(ctx);

	/*
	 * Stock dsi_panel_enable() only sends the on-command (with static PPS)
	 * and then the dynamic PPS before enabling the video engine; it does
	 * not send set-120fps during panel enable.
	 */
	ret = ylp_send_cmd_table(dsi, ylp_on_cmd, sizeof(ylp_on_cmd));
	if (ret < 0) {
		dev_err(panel->dev, "failed to send on commands: %d\n", ret);
		goto err_out;
	}

	/* Stock sends the dynamic PPS after the panel on-command sequence. */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	ret = mipi_dsi_picture_parameter_set(dsi, &pps);
	if (ret < 0) {
		dev_err(panel->dev, "failed to send PPS: %d\n", ret);
		goto err_out;
	}

	rt4539_reinit();

	ylp_panel_notify_power(true);
	dev_dbg(panel->dev, "ylp panel prepare done\n");
	return 0;

err_out:
	if (ctx->vsp_gpio)
		gpiod_set_value_cansleep(ctx->vsp_gpio, 0);
	if (ctx->vsn_gpio)
		gpiod_set_value_cansleep(ctx->vsn_gpio, 0);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ylp_supplies), ctx->supplies);
	return ret;
}

static int ylp_panel_unprepare(struct drm_panel *panel)
{
	struct ylp_panel *ctx = to_ylp_panel(panel);
	struct mipi_dsi_device *dsi = ylp_primary_dsi(ctx);
	int ret;

	WRITE_ONCE(ctx->enabled, false);
	ylp_panel_notify_power(false);
	ret = ylp_send_cmd_table(dsi, ylp_off_cmd, sizeof(ylp_off_cmd));
	if (ret < 0)
		dev_err(panel->dev, "failed to send off commands: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	if (ctx->vsp_gpio)
		gpiod_set_value_cansleep(ctx->vsp_gpio, 0);
	if (ctx->vsn_gpio)
		gpiod_set_value_cansleep(ctx->vsn_gpio, 0);
	msleep(2);

	regulator_bulk_disable(ARRAY_SIZE(ylp_supplies), ctx->supplies);

	return 0;
}

/*
 * Stock timing lists from qcom,mdss_dsi_170_570_13p25_cphy_video_ver_000.
 * Horizontal porches are already doubled for the dual-DSI full-width mode.
 * Keep this order in sync with msm_sde_compat's mode_properties blob.
 */
#define YLP_MODE(_name, _fps, _hfp, _hbp, _hsync, _vfp, _vbp, _vsync) \
	{ \
		.clock = ((3200 + (_hfp) + (_hbp) + (_hsync)) * \
			  (2136 + (_vfp) + (_vbp) + (_vsync)) * (_fps)) / 1000, \
		.hdisplay = 3200, \
		.hsync_start = 3200 + (_hfp), \
		.hsync_end = 3200 + (_hfp) + (_hsync), \
		.htotal = 3200 + (_hfp) + (_hsync) + (_hbp), \
		.vdisplay = 2136, \
		.vsync_start = 2136 + (_vfp), \
		.vsync_end = 2136 + (_vfp) + (_vsync), \
		.vtotal = 2136 + (_vfp) + (_vsync) + (_vbp), \
		.type = DRM_MODE_TYPE_DRIVER, \
		.width_mm = 278, \
		.height_mm = 187, \
		.name = _name, \
	}

static const struct drm_display_mode ylp_modes[] = {
	YLP_MODE("3200x2136x120vid", 120, 44, 488, 40, 43, 25, 2),
	YLP_MODE("3200x2136x165vid", 165, 48, 52, 40, 15, 25, 2),
	YLP_MODE("3200x2136x144vid", 144, 44, 232, 40, 15, 25, 2),
	YLP_MODE("3200x2136x90vid", 90, 52, 1056, 40, 15, 25, 2),
	YLP_MODE("3200x2136x60vid", 60, 44, 488, 40, 2250, 25, 2),
	YLP_MODE("3200x2136x48vid", 48, 44, 232, 40, 4372, 25, 2),
	YLP_MODE("3200x2136x30vid", 30, 52, 1056, 40, 4370, 25, 2),
};

static const unsigned int ylp_mode_fps[] = {
	120, 165, 144, 90, 60, 48, 30,
};

static unsigned int ylp_mode_fps_from_mode(const struct drm_display_mode *mode)
{
	unsigned int i;

	if (!mode)
		return 0;

	for (i = 0; i < ARRAY_SIZE(ylp_modes); i++) {
		if (mode->clock == ylp_modes[i].clock &&
		    mode->htotal == ylp_modes[i].htotal &&
		    mode->vtotal == ylp_modes[i].vtotal)
			return ylp_mode_fps[i];
	}
	return 0;
}

static u8 ylp_fps_cmd_group(unsigned int fps)
{
	switch (fps) {
	case 165:
		return 0x30;
	case 144:
	case 48:
		return 0x10;
	case 90:
	case 30:
		return 0x20;
	default:
		return 0x00;
	}
}

static int ylp_send_fps_cmd(struct mipi_dsi_device *dsi, unsigned int fps);
static int ylp_send_cmd_table_batch(struct mipi_dsi_device *dsi,
				    const u8 *data, size_t len)
{
	size_t off = 0;

	while (off + 7 <= len) {
		u8 type = data[off];
		u8 wait = data[off + 4];
		u16 plen = (data[off + 5] << 8) | data[off + 6];
		const u8 *payload = &data[off + 7];
		bool first = (off == 0);
		bool last = (off + 7 + plen == len);
		u16 flags = MIPI_DSI_MSG_BATCH_COMMAND;
		int ret;

		if (off + 7 + plen > len)
			return -EINVAL;

		switch (type) {
		case MIPI_DSI_DCS_LONG_WRITE:
		case MIPI_DSI_DCS_SHORT_WRITE:
		case MIPI_DSI_DCS_SHORT_WRITE_PARAM:
			break;
		default:
			dev_err(&dsi->dev, "unsupported batch command type 0x%02x\n",
				type);
			return -EINVAL;
		}

		if (first)
			flags |= MIPI_DSI_MSG_BATCH_START;
		if (last)
			flags |= MIPI_DSI_MSG_BATCH_END;

		ret = mipi_dsi_dcs_write_buffer_flags(dsi, payload, plen,
						      flags);
		if (ret < 0) {
			dev_err(&dsi->dev, "batch cmd idx %zu type 0x%02x failed: %d\n",
				off, type, ret);
			return ret;
		}

		if (wait)
			msleep(wait);

		off += 7 + plen;
	}

	return off == len ? 0 : -EINVAL;
}

int ylp_panel_set_mode(const struct drm_display_mode *mode)
{
	struct ylp_panel *ctx = READ_ONCE(ylp_panel_ctx);
	unsigned int fps;

	if (!ctx || !mode)
		return -ENODEV;

	fps = ylp_mode_fps_from_mode(mode);
	if (!fps)
		return -EINVAL;

	WRITE_ONCE(ctx->target_fps, fps);
	dev_info(ctx->panel.dev, "mode %s -> %uHz\n", mode->name, fps);
	return 0;
}
EXPORT_SYMBOL_GPL(ylp_panel_set_mode);

/*
 * Live mode switch: queue the DDIC timing-group command after the DSI
 * timing shadow update.  The DSI host schedules the batched command DMA in
 * the vertical front porch, matching stock DFPS ordering.  Same-group
 * switches (120<->60, 144<->48, 90<->30) share the 0x1b value and need no
 * command.
 */
int ylp_panel_set_mode_cmd(const struct drm_display_mode *mode)
{
	struct ylp_panel *ctx = READ_ONCE(ylp_panel_ctx);
	unsigned int fps;
	u8 group;
	int ret;

	if (!ctx || !mode)
		return -ENODEV;

	fps = ylp_mode_fps_from_mode(mode);
	if (!fps)
		return -EINVAL;

	if (!READ_ONCE(ctx->enabled))
		return 0;

	group = ylp_fps_cmd_group(fps);
	if (group == READ_ONCE(ctx->cmd_group))
		return 0;

	ret = ylp_send_fps_cmd(ylp_primary_dsi(ctx), fps);
	if (ret < 0) {
		dev_err(ctx->panel.dev, "failed to send %ufps command: %d\n",
			fps, ret);
		return ret;
	}

	WRITE_ONCE(ctx->cmd_group, group);
	WRITE_ONCE(ctx->target_fps, fps);
	dev_info(ctx->panel.dev, "sent %ufps command (live)\n", fps);
	return 0;
}
EXPORT_SYMBOL_GPL(ylp_panel_set_mode_cmd);

static int ylp_panel_get_modes(struct drm_panel *panel,
			       struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	unsigned int i;
	int count;

	count = drm_connector_helper_get_modes_fixed(connector, &ylp_modes[0]);
	if (count <= 0)
		return count;

	for (i = 1; i < ARRAY_SIZE(ylp_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &ylp_modes[i]);
		if (!mode)
			break;
		drm_mode_probed_add(connector, mode);
		count++;
	}

	return count;
}

static int ylp_send_fps_cmd(struct mipi_dsi_device *dsi, unsigned int fps)
{
	const u8 *cmd;
	size_t len;
	u32 mode_flags;
	int ret;

	switch (fps) {
	case 120:
		cmd = ylp_set_120fps_cmd;
		len = sizeof(ylp_set_120fps_cmd);
		break;
	case 165:
		cmd = ylp_set_165fps_cmd;
		len = sizeof(ylp_set_165fps_cmd);
		break;
	case 144:
		cmd = ylp_set_144fps_cmd;
		len = sizeof(ylp_set_144fps_cmd);
		break;
	case 90:
		cmd = ylp_set_90fps_cmd;
		len = sizeof(ylp_set_90fps_cmd);
		break;
	case 60:
		cmd = ylp_set_60fps_cmd;
		len = sizeof(ylp_set_60fps_cmd);
		break;
	case 48:
		cmd = ylp_set_48fps_cmd;
		len = sizeof(ylp_set_48fps_cmd);
		break;
	case 30:
		cmd = ylp_set_30fps_cmd;
		len = sizeof(ylp_set_30fps_cmd);
		break;
	default:
		return -EINVAL;
	}

	/* Stock marks these commands dsi_hs_mode; keep the rest in LP. */
	mode_flags = dsi->mode_flags;
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = ylp_send_cmd_table_batch(dsi, cmd, len);
	dsi->mode_flags = mode_flags;

	return ret;
}

static int ylp_panel_enable(struct drm_panel *panel)
{
	struct ylp_panel *ctx = to_ylp_panel(panel);
	struct mipi_dsi_device *dsi = ylp_primary_dsi(ctx);
	unsigned int fps = READ_ONCE(ctx->target_fps);
	int ret;

	ret = ylp_send_fps_cmd(dsi, fps);
	if (ret < 0)
		dev_err(panel->dev, "failed to send %ufps command: %d\n",
			fps, ret);
	else
		dev_info(panel->dev, "sent %ufps command\n", fps);

	WRITE_ONCE(ctx->cmd_group, ylp_fps_cmd_group(fps));
	WRITE_ONCE(ctx->enabled, true);

	return 0;
}

static const struct drm_panel_funcs ylp_panel_funcs = {
	.prepare = ylp_panel_prepare,
	.enable = ylp_panel_enable,
	.unprepare = ylp_panel_unprepare,
	.get_modes = ylp_panel_get_modes,
};

static int ylp_panel_probe(struct mipi_dsi_device *dsi)
{
	struct mipi_dsi_device_info dsi_info = { "ylp-w00-secondary", 0, NULL };
	struct mipi_dsi_host *dsi1_host;
	struct device *dev = &dsi->dev;
	struct device_node *dsi1;
	struct ylp_panel *ctx;
	int ret, i;

	ctx = devm_drm_panel_alloc(dev, struct ylp_panel, panel,
				   &ylp_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(ylp_supplies),
					    ylp_supplies, &ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->vsp_gpio = devm_gpiod_get_optional(dev, "vsp", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->vsp_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vsp_gpio),
				     "failed to get vsp-gpios\n");

	ctx->vsn_gpio = devm_gpiod_get_optional(dev, "vsn", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->vsn_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->vsn_gpio),
				     "failed to get vsn-gpios\n");

	dsi1 = of_graph_get_remote_node(dev->of_node, 1, -1);
	if (!dsi1)
		return dev_err_probe(dev, -ENODEV,
				     "failed to get secondary DSI node\n");

	dsi1_host = of_find_mipi_dsi_host_by_node(dsi1);
	of_node_put(dsi1);
	if (!dsi1_host)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "failed to find secondary DSI host\n");

	ctx->dsi[1] = devm_mipi_dsi_device_register_full(dev, dsi1_host,
							 &dsi_info);
	if (IS_ERR(ctx->dsi[1]))
		return dev_err_probe(dev, PTR_ERR(ctx->dsi[1]),
				     "failed to register secondary DSI device\n");

	ctx->dsi[0] = dsi;
	ctx->target_fps = 120;
	mipi_dsi_set_drvdata(dsi, ctx);
	mipi_dsi_set_drvdata(ctx->dsi[1], ctx);

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 2;
	ctx->dsc.slice_height = 8;
	ctx->dsc.slice_width = 800;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get backlight\n");

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to add panel\n");


	for (i = 0; i < ARRAY_SIZE(ctx->dsi); i++) {
		ctx->dsi[i]->lanes = 3;
		ctx->dsi[i]->format = MIPI_DSI_FMT_RGB888;
		ctx->dsi[i]->mode_flags = MIPI_DSI_MODE_VIDEO |
					  MIPI_DSI_MODE_VIDEO_BURST |
					  MIPI_DSI_MODE_LPM |
					  MIPI_DSI_CLOCK_NON_CONTINUOUS |
					  MIPI_DSI_MODE_NO_EOT_PACKET |
					  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;
		ctx->dsi[i]->dsc = &ctx->dsc;
		ret = devm_mipi_dsi_attach(dev, ctx->dsi[i]);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "failed to attach DSI %d\n", i);
	}

	WRITE_ONCE(ylp_panel_ctx, ctx);
	return 0;
}

static const struct of_device_id ylp_panel_of_match[] = {
	{ .compatible = "honor,ylp-w00-panel" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ylp_panel_of_match);

static struct mipi_dsi_driver ylp_panel_driver = {
	.probe = ylp_panel_probe,
	.driver = {
		.name = "panel-ylp-w00",
		.of_match_table = ylp_panel_of_match,
	},
};
module_mipi_dsi_driver(ylp_panel_driver);

MODULE_DESCRIPTION("DRM driver for the YLP-W00 dual-DSI C-PHY DSC panel");
MODULE_LICENSE("GPL");
