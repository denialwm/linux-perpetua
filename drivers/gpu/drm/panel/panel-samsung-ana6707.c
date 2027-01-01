// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 Marijn Suijten <marijn.suijten@somainline.org>
 *
 * Based on the following Sony downstream DTS command sequences:
 * - Xperia 1 III (sagami pdx215): https://github.com/sonyxperiadev/kernel-copyleft-dts/blob/61.2.A.0.xxx/somc/dsi-panel-ana6707_amb650yl01-uhd-pvt.dtsi
 * - Xperia 1 IV (nagara pdx223): https://github.com/sonyxperiadev/kernel-copyleft-dts/blob/64.1.A.0.xxx/display-devicetree/display/dsi-panel-ana6707_amb650yl01-uhd-pdx223.dtsi
 * - Xperia 1 V (yodo pdx234): https://github.com/sonyxperiadev/kernel-copyleft-dts/blob/67.0.A.1.xxx/display-devicetree/display/dsi-panel-ana6707_amb650yl01-uhd.dtsi
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>

#define WRITE_CONTROL_DISPLAY_BACKLIGHT BIT(5)

static const struct regulator_bulk_data samsung_ana6707_supplies[] = {
	{ .supply = "vddio", /* 1.8 V */ },
	{ .supply = "vddr" },
	{ .supply = "vci", /* 3.0 V */ },
	{ .supply = "ts-vddh" },
	{ .supply = "ts-io" },
};

struct samsung_ana6707 {
	struct drm_panel panel;
	struct drm_connector *connector;
	struct mipi_dsi_device *dsi[2];
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio, *touch_reset;
	bool active;
	bool clean_sleep;
	ktime_t asleep_at;
};

static inline struct samsung_ana6707 *
to_samsung_ana6707(struct drm_panel *panel)
{
	return container_of(panel, struct samsung_ana6707, panel);
}

/* Firmware owns the panel rails. Only take over a live panel. */
static int samsung_ana6707_check_power(struct samsung_ana6707 *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi[0];
	u8 mode;
	int ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_get_power_mode(dsi, &mode);
	if (ret)
		return ret;

	return mode == 0x9c ? 0 : -EIO;
}

static int samsung_ana6707_reset(struct samsung_ana6707 *ctx)
{
	int ret;

	ret = gpiod_direction_output(ctx->touch_reset, 0);
	if (ret)
		return ret;
	usleep_range(1000, 1100);
	ret = gpiod_direction_output(ctx->reset_gpio, 0);
	if (!ret)
		usleep_range(10000, 10400);
	return ret;
}

struct ana6707_mode {
	struct drm_display_mode mode;
	u8 refresh_cmd[3];
};

/*
 * Both native modes use the same 1.191 Gbit/s per lane. With DSC the
 * active width is 548 RGB888 link pixels. Model the command transfer
 * budget as blanking so that both modes use the panel's link rate.
 * Doubling the compressed line total at 60 Hz keeps the byte clock
 * unchanged without overriding the shared DSI host clock calculation.
 */
static const struct ana6707_mode ana6707_modes[] = {
	{
		.mode = {
			DRM_MODE("1644x3840", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
				 649560, 1644, 1644, 1644, 2820, 0, 3840, 3840, 3840, 3840, 0, 0),
		},
		.refresh_cmd = { 0x60, 0x00, 0xc0 },
	}, {
		.mode = {
			DRM_MODE("1644x3840", DRM_MODE_TYPE_DRIVER,
				 902013, 1644, 1644, 1644, 1958, 0, 3840, 3840, 3840, 3840, 0, 0),
		},
		.refresh_cmd = { 0x60, 0x00, 0x00 },
	},
};

/* Select the refresh command on each full modeset. */
static const struct ana6707_mode *samsung_ana6707_current_mode(struct samsung_ana6707 *ctx)
{
	struct drm_connector *connector = READ_ONCE(ctx->connector);
	const struct drm_display_mode *mode;
	unsigned int i;

	if (!connector || !connector->state || !connector->state->crtc ||
	    !connector->state->crtc->state) {
		dev_err(ctx->panel.dev, "Missing CRTC state during panel preparation\n");
		return NULL;
	}

	mode = &connector->state->crtc->state->mode;
	for (i = 0; i < ARRAY_SIZE(ana6707_modes); i++) {
		const struct ana6707_mode *entry = &ana6707_modes[i];

		if (mode->clock == entry->mode.clock && drm_mode_equal(mode, &entry->mode))
			return entry;
	}

	dev_err(ctx->panel.dev, "Unsupported panel mode " DRM_MODE_FMT "\n",
		DRM_MODE_ARG(mode));
	return NULL;
}

static int samsung_ana6707_program(struct samsung_ana6707 *ctx,
				   const struct ana6707_mode *timing)
{
	const u16 hdisplay = timing->mode.hdisplay;
	const u16 vdisplay = timing->mode.vdisplay;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };

	ctx->dsi[0]->mode_flags |= MIPI_DSI_MODE_LPM;
	ctx->dsi[1]->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 15);
	mipi_dsi_compression_mode_multi(&dsi_ctx, true);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x44);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x00, 0xa0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xed, 0x46, 0xff, 0x0e, 0x90);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0xa4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, timing->refresh_cmd, sizeof(timing->refresh_cmd));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, hdisplay - 1);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, vdisplay - 1);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x09, 0x78);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_set_tear_scanline_multi(&dsi_ctx, 0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     WRITE_CONTROL_DISPLAY_BACKLIGHT | BIT(3));

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x92, 0x27, 0x25);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd7, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_msleep(&dsi_ctx, 110);

	return dsi_ctx.accum_err;
}

static int samsung_ana6707_prepare(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };
	struct drm_dsc_picture_parameter_set pps;
	const struct ana6707_mode *mode;
	bool waking = ctx->clean_sleep;
	int ret;

	mode = samsung_ana6707_current_mode(ctx);
	if (!mode)
		return -EINVAL;

	if (waking) {
		s64 elapsed = ktime_ms_delta(ktime_get_boottime(), ctx->asleep_at);

		ctx->clean_sleep = false;
		if (elapsed < 100)
			msleep(100 - elapsed);
		usleep_range(10000, 10400);
	} else {
		msleep(180);
		ret = samsung_ana6707_check_power(ctx);
		if (ret)
			return ret;
		msleep(150);
	}

	ret = samsung_ana6707_reset(ctx);
	if (ret)
		goto fail;

	if (!waking)
		msleep(120);

	ret = samsung_ana6707_program(ctx, mode);
	if (ret)
		goto fail;

	if (!waking)
		msleep(120);

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	if (!waking)
		mipi_dsi_msleep(&dsi_ctx, 28);

	ret = dsi_ctx.accum_err;
	if (!ret)
		return 0;

fail:
	gpiod_direction_output(ctx->reset_gpio, 1);
	gpiod_direction_output(ctx->touch_reset, 1);
	return ret;
}

static int samsung_ana6707_enable(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };
	int ret;

	if (!panel->prepared)
		return -EIO;

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 35);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	ret = samsung_ana6707_check_power(ctx);
	if (ret) {
		mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
		return ret;
	}

	ctx->active = true;
	return 0;
}

static int samsung_ana6707_disable(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };

	ctx->active = false;
	ctx->dsi[0]->mode_flags &= ~MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	ctx->clean_sleep = !dsi_ctx.accum_err;

	return dsi_ctx.accum_err;
}

static int samsung_ana6707_unprepare(struct drm_panel *panel)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi[0] };
	int ret, ts_ret;

	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	ctx->dsi[0]->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ctx->dsi[1]->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = gpiod_direction_output(ctx->reset_gpio, 1);
	ts_ret = gpiod_direction_output(ctx->touch_reset, 1);
	if (ret || ts_ret || dsi_ctx.accum_err)
		ctx->clean_sleep = false;
	ctx->asleep_at = ktime_get_boottime();

	return dsi_ctx.accum_err ?: ret ?: ts_ret;
}

static int samsung_ana6707_get_modes(struct drm_panel *panel,
				     struct drm_connector *connector)
{
	struct samsung_ana6707 *ctx = to_samsung_ana6707(panel);
	unsigned int i;

	WRITE_ONCE(ctx->connector, connector);
	connector->display_info.width_mm = 65;
	connector->display_info.height_mm = 152;

	for (i = 0; i < ARRAY_SIZE(ana6707_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &ana6707_modes[i].mode);
		if (!mode)
			break;

		drm_mode_probed_add(connector, mode);
	}

	return i;
}

static const struct drm_panel_funcs samsung_ana6707_panel_funcs = {
	.prepare = samsung_ana6707_prepare,
	.enable = samsung_ana6707_enable,
	.disable = samsung_ana6707_disable,
	.unprepare = samsung_ana6707_unprepare,
	.get_modes = samsung_ana6707_get_modes,
};

static int samsung_ana6707_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct samsung_ana6707 *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);

	if (!ctx->active)
		return 0;
	return mipi_dsi_dcs_set_display_brightness_large(dsi, min_t(u16, brightness, 0x101));
}

static const struct backlight_ops samsung_ana6707_bl_ops = {
	.update_status = samsung_ana6707_bl_update_status,
};

static int samsung_ana6707_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 0x101,
		.max_brightness = 0x101,
	};
	const struct mipi_dsi_device_info info = { .type = "ANA6707", .channel = 0 };
	const u16 hdisplay = ana6707_modes[0].mode.hdisplay;
	struct mipi_dsi_host *dsi_sec_host;
	struct samsung_ana6707 *ctx;
	struct device *dev = &dsi->dev;
	struct device_node *dsi_sec;
	int ret, i;

	ctx = devm_drm_panel_alloc(dev, struct samsung_ana6707, panel,
				   &samsung_ana6707_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(
		dev,
		ARRAY_SIZE(samsung_ana6707_supplies),
		samsung_ana6707_supplies,
		&ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->touch_reset = devm_gpiod_get(dev, "touch-reset", GPIOD_ASIS);
	if (IS_ERR(ctx->touch_reset))
		return dev_err_probe(dev, PTR_ERR(ctx->touch_reset), "touch-reset unavailable\n");

	dsi_sec = of_graph_get_remote_node(dsi->dev.of_node, 1, -1);
	if (!dsi_sec)
		return dev_err_probe(dev, -ENODEV,
				     "Cannot find secondary DSI OF node\n");


	dsi_sec_host = of_find_mipi_dsi_host_by_node(dsi_sec);
	of_node_put(dsi_sec);
	if (!dsi_sec_host)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "Cannot get secondary DSI host\n");

	ctx->dsi[1] = devm_mipi_dsi_device_register_full(dev, dsi_sec_host, &info);
	if (IS_ERR(ctx->dsi[1]))
		return dev_err_probe(dev, PTR_ERR(ctx->dsi[1]),
				     "Cannot register secondary DSI device\n");

	mipi_dsi_set_drvdata(ctx->dsi[1], ctx);

	ctx->dsi[0] = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = devm_backlight_device_register(
		dev, dev_name(dev), dev, dsi,
		&samsung_ana6707_bl_ops,
		&props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;

	ctx->dsc.slice_height = 32;
	/* One slice per encoder */
	ctx->dsc.slice_count = 1;
	ctx->dsc.slice_width = hdisplay / 2; /* 2 encoders */
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;

	for (i = ARRAY_SIZE(ctx->dsi) - 1; i >= 0; i--) {
		/* This panel only supports DSC; unconditionally enable it */
		ctx->dsi[i]->dsc = &ctx->dsc;

		ctx->dsi[i]->lanes = 4;
		ctx->dsi[i]->format = MIPI_DSI_FMT_RGB888;
		ctx->dsi[i]->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

		ret = devm_mipi_dsi_attach(dev, ctx->dsi[i]);
		if (ret < 0) {
			return dev_err_probe(dev, ret,
					     "Failed to attach to DSI%d\n", i);
		}
	}

	return 0;
}

static const struct of_device_id samsung_ana6707_of_match[] = {
	{ .compatible = "sony,pdx234-ana6707" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, samsung_ana6707_of_match);

static struct mipi_dsi_driver samsung_ana6707_driver = {
	.probe = samsung_ana6707_probe,
	.driver = {
		.name = "panel-samsung-ana6707",
		.of_match_table = samsung_ana6707_of_match,
	},
};
module_mipi_dsi_driver(samsung_ana6707_driver);

MODULE_AUTHOR("Marijn Suijten <marijn.suijten@somainline.org>");
MODULE_DESCRIPTION("DRM panel driver for Samsung ANA6707 Display-Driver-IC panels");
MODULE_LICENSE("GPL");
