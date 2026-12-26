// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6E3HC2 AMOLED panel of the Google Pixel 5 (redfin).
 *
 * 1080x2340 command-mode DSI panel with DSC 1.1, 8 bits per component and
 * 8 bits per pixel in two 540x65 slices. The reset sequence, supplies,
 * timings and init commands come from Google's redbull tree:
 * dsi-panel-s6e3hc2-dvt-dsc-1080p-cmd.dtsi (the DVT variant named by the
 * bootloader's msm_drm.dsi_display0 argument) and lito-redfin-display.dtsi.
 *
 * The panel runs at the stock 90 Hz timing (timing@1), with the stock DVT
 * brightness mapping and HBM mode: normal brightness spans panel levels
 * 4-0x3ff for user levels 1-730, and user levels 731-1023 enable HBM at
 * panel brightness 0x3ff. Range changes update the write-control register
 * (DCS 0x53) as stock does; the panel keeps its init-time 8-frame dimming.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

struct s6e3hc2_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	/* Protects backlight updates and the HBM range state. */
	struct mutex bl_lock;
	int hbm_range;
	struct mutex state_lock;
	struct delayed_work display_on_work;
	bool enabled;
	bool display_on_sent;
};

#define S6E3HC2_BL_MIN			4
#define S6E3HC2_BL_MAX			0x3ff
#define S6E3HC2_HBM_THRESHOLD		731
#define S6E3HC2_RANGE_NORMAL		0
#define S6E3HC2_RANGE_HIGH		1

#define S6E3HC2_WRCTRL_DIMMING		BIT(3)
#define S6E3HC2_WRCTRL_FRAME_RATE_90	BIT(4)
#define S6E3HC2_WRCTRL_BCTRL		BIT(5)
#define S6E3HC2_WRCTRL_HBM		(BIT(7) | BIT(6))

static inline
struct s6e3hc2_panel *to_s6e3hc2_panel(struct drm_panel *panel)
{
	return container_of(panel, struct s6e3hc2_panel, panel);
}

static const struct regulator_bulk_data s6e3hc2_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vci" },
};

static void s6e3hc2_panel_reset(struct s6e3hc2_panel *ctx)
{
	/* qcom,mdss-dsi-reset-sequence = <1 10>, <0 1>, <1 5>; active low. */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
}

static int s6e3hc2_panel_prepare(struct drm_panel *panel)
{
	struct s6e3hc2_panel *ctx = to_s6e3hc2_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(s6e3hc2_supplies), ctx->supplies);
	if (ret)
		return ret;

	s6e3hc2_panel_reset(ctx);
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	/* qcom,mdss-dsi-on-command up to display on. */
	mipi_dsi_compression_mode_multi(&dsi_ctx, true);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	ctx->hbm_range = -1;

	/* write ctl 90 Hz (stock timing@1) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x38);
	/* TE on */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);

	/* Set dimming frames to 8 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x05, 0xb1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x08);

	/* Dither IP on */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x86, 0xeb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xeb, 0x01);

	/* TSP HSYNC enable */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x07, 0xb9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x11, 0x03);

	/* Low level uniformity setting */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x97, 0x02, 0x60);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);

	if (dsi_ctx.accum_err) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(s6e3hc2_supplies),
				       ctx->supplies);
		return dsi_ctx.accum_err;
	}

	return 0;
}

static void s6e3hc2_panel_display_on_work(struct work_struct *work)
{
	struct s6e3hc2_panel *ctx = container_of(work,
						 struct s6e3hc2_panel,
						 display_on_work.work);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mutex_lock(&ctx->state_lock);
	if (!ctx->enabled || ctx->display_on_sent) {
		mutex_unlock(&ctx->state_lock);
		return;
	}

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev,
			"failed to turn display on: %d\n", dsi_ctx.accum_err);
	else
		ctx->display_on_sent = true;
	mutex_unlock(&ctx->state_lock);
}

static int s6e3hc2_panel_enable(struct drm_panel *panel)
{
	struct s6e3hc2_panel *ctx = to_s6e3hc2_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;

	/*
	 * The first flush of a modeset runs after panel_enable() in the MSM
	 * commit tail, so turning the display on here would light the GRAM
	 * before the first frame lands. The vendor sends PPS after the panel
	 * enable; send it first and let the delayed work turn the display on
	 * once the first command-mode frame has reached the panel.
	 */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	mutex_lock(&ctx->state_lock);
	ctx->enabled = true;
	ctx->display_on_sent = false;
	mutex_unlock(&ctx->state_lock);
	schedule_delayed_work(&ctx->display_on_work, msecs_to_jiffies(100));

	return 0;
}

static int s6e3hc2_panel_disable(struct drm_panel *panel)
{
	struct s6e3hc2_panel *ctx = to_s6e3hc2_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mutex_lock(&ctx->state_lock);
	ctx->enabled = false;
	ctx->display_on_sent = false;
	mutex_unlock(&ctx->state_lock);
	cancel_delayed_work_sync(&ctx->display_on_work);

	/* qcom,mdss-dsi-off-command */
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int s6e3hc2_panel_unprepare(struct drm_panel *panel)
{
	struct s6e3hc2_panel *ctx = to_s6e3hc2_panel(panel);

	regulator_bulk_disable(ARRAY_SIZE(s6e3hc2_supplies), ctx->supplies);

	return 0;
}

/*
 * The 90 Hz timing@1 of the DVT panel node: h porch 32/12/16,
 * v porch 12/4/16; 1080x2340, 63x137 mm.
 */
static const struct drm_display_mode s6e3hc2_panel_mode = {
	.clock = (1080 + 32 + 12 + 16) * (2340 + 12 + 4 + 16) * 90 / 1000,

	.hdisplay = 1080,
	.hsync_start = 1080 + 32,
	.hsync_end = 1080 + 32 + 12,
	.htotal = 1080 + 32 + 12 + 16,

	.vdisplay = 2340,
	.vsync_start = 2340 + 12,
	.vsync_end = 2340 + 12 + 4,
	.vtotal = 2340 + 12 + 4 + 16,

	.width_mm = 63,
	.height_mm = 137,

	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int s6e3hc2_panel_get_modes(struct drm_panel *panel,
				   struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector,
						    &s6e3hc2_panel_mode);
}

static const struct drm_panel_funcs s6e3hc2_panel_funcs = {
	.prepare = s6e3hc2_panel_prepare,
	.enable = s6e3hc2_panel_enable,
	.disable = s6e3hc2_panel_disable,
	.unprepare = s6e3hc2_panel_unprepare,
	.get_modes = s6e3hc2_panel_get_modes,
};

static int s6e3hc2_panel_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct s6e3hc2_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int brightness, range, err;
	u32 level;
	u8 wctrl;

	if (!ctx->panel.prepared)
		return 0;

	brightness = backlight_get_brightness(bl);
	range = brightness >= S6E3HC2_HBM_THRESHOLD ? S6E3HC2_RANGE_HIGH :
							       S6E3HC2_RANGE_NORMAL;

	mutex_lock(&ctx->bl_lock);

	if (range != ctx->hbm_range) {
		struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

		dsi->mode_flags |= MIPI_DSI_MODE_LPM;

		wctrl = S6E3HC2_WRCTRL_BCTRL |
			S6E3HC2_WRCTRL_DIMMING |
			S6E3HC2_WRCTRL_FRAME_RATE_90;
		if (range == S6E3HC2_RANGE_HIGH)
			wctrl |= S6E3HC2_WRCTRL_HBM;

		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x53, wctrl);
		err = dsi_ctx.accum_err;
		if (err)
			goto out;

		ctx->hbm_range = range;
	}

	if (brightness <= 0) {
		level = 0;
	} else if (range == S6E3HC2_RANGE_HIGH) {
		level = S6E3HC2_BL_MAX;
	} else {
		level = S6E3HC2_BL_MIN +
			DIV_ROUND_CLOSEST((brightness - 1) *
					  (S6E3HC2_BL_MAX - S6E3HC2_BL_MIN),
					  S6E3HC2_HBM_THRESHOLD - 2);
	}

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	err = mipi_dsi_dcs_set_display_brightness_large(dsi, level);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

out:
	mutex_unlock(&ctx->bl_lock);
	return err;
}

static const struct backlight_ops s6e3hc2_panel_bl_ops = {
	.update_status = s6e3hc2_panel_bl_update_status,
};

static int s6e3hc2_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_PLATFORM,
		.brightness = 512,
		.max_brightness = 1023,
	};
	struct s6e3hc2_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct s6e3hc2_panel, panel,
				   &s6e3hc2_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev,
					    ARRAY_SIZE(s6e3hc2_supplies),
					    s6e3hc2_supplies,
					    &ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	mutex_init(&ctx->bl_lock);
	mutex_init(&ctx->state_lock);
	INIT_DELAYED_WORK(&ctx->display_on_work,
			  s6e3hc2_panel_display_on_work);
	ctx->hbm_range = -1;

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	/* qcom,mdss-dsc-*: version 0x11, block prediction, 8 bpp. */
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 65;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = devm_backlight_device_register(dev,
							      dev_name(dev),
							      dev, dsi,
							      &s6e3hc2_panel_bl_ops,
							      &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err(dev, "failed to attach to DSI host: %d\n", ret);
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	return 0;
}

static void s6e3hc2_panel_remove(struct mipi_dsi_device *dsi)
{
	struct s6e3hc2_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	mutex_lock(&ctx->state_lock);
	ctx->enabled = false;
	mutex_unlock(&ctx->state_lock);
	cancel_delayed_work_sync(&ctx->display_on_work);

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id s6e3hc2_panel_of_match[] = {
	{ .compatible = "samsung,s6e3hc2" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s6e3hc2_panel_of_match);

static struct mipi_dsi_driver s6e3hc2_panel_driver = {
	.probe = s6e3hc2_panel_probe,
	.remove = s6e3hc2_panel_remove,
	.driver = {
		.name = "panel-samsung-s6e3hc2",
		.of_match_table = s6e3hc2_panel_of_match,
	},
};
module_mipi_dsi_driver(s6e3hc2_panel_driver);

MODULE_DESCRIPTION("DRM driver for the Samsung S6E3HC2 panel of the Google Pixel 5");
MODULE_LICENSE("GPL");
