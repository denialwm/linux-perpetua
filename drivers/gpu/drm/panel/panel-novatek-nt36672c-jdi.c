// SPDX-License-Identifier: GPL-2.0-only
/*
 * Novatek NT36672C DSI panel with a JDI 1080x2400 LCD, as used in the
 * Realme 6 Pro (RMX2061). The link is DSI C-PHY with three trios.
 *
 * Init sequence and timings from the downstream panel description
 * dsi-panel-nt36672c-jdi-fhd-plus-video.dtsi. The backlight is driven by the
 * PMIC WLED, not by DCS.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct nt36672c_jdi {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *vddio;
	struct gpio_desc *reset_gpio;

	struct delayed_work esd_work;
	bool prepared;		/* panel prepared, ESD polling allowed */
	bool esd_active;	/* at least one good status read this session */
	u8 esd_err_count;
	u8 esd_reinits;
};

static inline struct nt36672c_jdi *to_nt36672c_jdi(struct drm_panel *panel)
{
	return container_of(panel, struct nt36672c_jdi, panel);
}

static void nt36672c_jdi_reset(struct nt36672c_jdi *ctx)
{
	/* Downstream reset sequence: high 10 ms, low 3 ms, high */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static int nt36672c_jdi_on(struct nt36672c_jdi *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	/* Touch controller power ("pre-on" commands downstream) */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0xc0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x48, 0x1f);
	mipi_dsi_msleep(&dsi_ctx, 10);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0xc0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x4b, 0x0e);

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb0, 0x10);
	/* VESA DSC off; the panel runs uncompressed over C-PHY */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc0, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xc2, 0x1b, 0xa0);

	/* 0x20 = 90 Hz porch setting, 0x21 = 60 Hz; downstream sends 0x20 */
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x25);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x18, 0x20);

	/* Touch scan rate for 60 Hz */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x27, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x28, 0x0a);

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0xf0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x5a, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xa0, 0x08);

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0xd0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x09, 0xad);

	/* Full PWM duty; brightness itself comes from the WLED */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x24);

	/* CABC PWM configuration */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0b, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0c, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0d, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x11, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x12, 0x95);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x15, 0x68);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x16, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x70, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x71, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x11);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x52);

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x24);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xe3, 0x02);

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0xd0);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x53, 0x22);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x54, 0x02);

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x23);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x07, 0x20);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x08, 0x07);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x09, 0x04);

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 70);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 30);

	return dsi_ctx.accum_err;
}

static int nt36672c_jdi_off(struct nt36672c_jdi *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

/*
 * Vendor-style ESD status check, mirroring the downstream panel config
 * (qcom,esd-check-enabled): periodic DCS read of register 0x0A in LP mode
 * (LPM is part of mode_flags since the on() sequence), expected value 0x9C
 * (power mode normal, display on), up to 3 errors before recovery. Recovery
 * re-initializes the panel in place (reset + init sequence) while the DSI
 * pipeline keeps streaming, like the downstream ESD recovery for a panel
 * that is still alive. Safety valves: if the panel never answers status
 * reads this session the check disables itself instead of reinit-looping.
 */
#define NT36672C_JDI_ESD_REG		0x0a
#define NT36672C_JDI_ESD_OK		0x9c
#define NT36672C_JDI_ESD_MAX_ERR		3
#define NT36672C_JDI_ESD_INTERVAL_MS	5000
#define NT36672C_JDI_ESD_MAX_REINITS	2

static void nt36672c_jdi_esd_work(struct work_struct *work)
{
	struct nt36672c_jdi *ctx =
		container_of(work, struct nt36672c_jdi, esd_work.work);
	struct device *dev = &ctx->dsi->dev;
	u8 status = 0;
	int ret;

	if (!ctx->prepared)
		return;

	ret = mipi_dsi_dcs_read(ctx->dsi, NT36672C_JDI_ESD_REG, &status, 1);

	if (ret == 1 && status == NT36672C_JDI_ESD_OK) {
		if (!ctx->esd_active) {
			ctx->esd_active = true;
			dev_info(dev, "ESD status check active (read 0x%02x)\n",
				 status);
		}
		ctx->esd_err_count = 0;
	} else {
		if (ret != 1)
			dev_warn(dev, "ESD status read failed: %d (err %u/%u)\n",
				 ret, ctx->esd_err_count + 1,
				 NT36672C_JDI_ESD_MAX_ERR);
		else
			dev_warn(dev, "ESD status 0x%02x != 0x%02x (err %u/%u)\n",
				 status, NT36672C_JDI_ESD_OK,
				 ctx->esd_err_count + 1,
				 NT36672C_JDI_ESD_MAX_ERR);

		if (++ctx->esd_err_count >= NT36672C_JDI_ESD_MAX_ERR) {
			ctx->esd_err_count = 0;

			if (!ctx->esd_active) {
				dev_err(dev,
					"panel never answered ESD status reads, disabling check for this session\n");
				return;
			}

			if (++ctx->esd_reinits > NT36672C_JDI_ESD_MAX_REINITS) {
				dev_err(dev,
					"ESD recovery repeated without success, disabling check for this session\n");
				return;
			}

			dev_err(dev, "ESD error threshold, re-initializing panel\n");
			nt36672c_jdi_reset(ctx);
			ret = nt36672c_jdi_on(ctx);
			if (ret < 0)
				dev_err(dev, "panel re-init failed: %d\n", ret);
		}
	}

	if (ctx->prepared)
		schedule_delayed_work(&ctx->esd_work,
				      msecs_to_jiffies(NT36672C_JDI_ESD_INTERVAL_MS));
}

static int nt36672c_jdi_prepare(struct drm_panel *panel)
{
	struct nt36672c_jdi *ctx = to_nt36672c_jdi(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = regulator_enable(ctx->vddio);
	if (ret < 0) {
		dev_err(dev, "Failed to enable vddio: %d\n", ret);
		return ret;
	}

	nt36672c_jdi_reset(ctx);

	ret = nt36672c_jdi_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_disable(ctx->vddio);
		return ret;
	}

	ctx->prepared = true;
	ctx->esd_active = false;
	ctx->esd_err_count = 0;
	ctx->esd_reinits = 0;
	schedule_delayed_work(&ctx->esd_work,
			      msecs_to_jiffies(NT36672C_JDI_ESD_INTERVAL_MS));

	return 0;
}

static int nt36672c_jdi_unprepare(struct drm_panel *panel)
{
	struct nt36672c_jdi *ctx = to_nt36672c_jdi(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ctx->prepared = false;
	cancel_delayed_work_sync(&ctx->esd_work);

	ret = nt36672c_jdi_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->vddio);

	/* propagate the off-sequence error instead of swallowing it */
	return ret;
}

/*
 * 60 Hz base mode. The panel does dynamic FPS by changing only the vertical
 * front porch (downstream "dfps_immediate_porch_mode_vfp"), keeping the pixel
 * clock constant: 90 Hz -> vfp 54, 45 Hz -> vfp 2528.
 * The 45 Hz mode has never been tested on hardware - treat as
 * experimental until a dose-response run says otherwise.
 */
#define NT36672C_JDI_HTOTAL	(1080 + 202 + 12 + 56)
#define NT36672C_JDI_VBP	10
#define NT36672C_JDI_VSW	10
#define NT36672C_JDI_PCLK	(NT36672C_JDI_HTOTAL * (2400 + 1291 + 10 + 10) * 60 / 1000)

static const struct drm_display_mode nt36672c_jdi_modes[] = {
	{
		.clock = NT36672C_JDI_PCLK,
		.hdisplay = 1080,
		.hsync_start = 1080 + 202,
		.hsync_end = 1080 + 202 + 12,
		.htotal = NT36672C_JDI_HTOTAL,
		.vdisplay = 2400,
		.vsync_start = 2400 + 1291,
		.vsync_end = 2400 + 1291 + NT36672C_JDI_VSW,
		.vtotal = 2400 + 1291 + NT36672C_JDI_VSW + NT36672C_JDI_VBP,
		.width_mm = 69,
		.height_mm = 152,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	{ /* 90 Hz: vfp = 1291 + 3711 * (60 - 90) / 90 = 54 */
		.clock = NT36672C_JDI_PCLK,
		.hdisplay = 1080,
		.hsync_start = 1080 + 202,
		.hsync_end = 1080 + 202 + 12,
		.htotal = NT36672C_JDI_HTOTAL,
		.vdisplay = 2400,
		.vsync_start = 2400 + 54,
		.vsync_end = 2400 + 54 + NT36672C_JDI_VSW,
		.vtotal = 2400 + 54 + NT36672C_JDI_VSW + NT36672C_JDI_VBP,
		.width_mm = 69,
		.height_mm = 152,
		.type = DRM_MODE_TYPE_DRIVER,
	},
	{ /* 45 Hz: vfp = 1291 + 3711 * (60 - 45) / 45 = 2528 */
		.clock = NT36672C_JDI_PCLK,
		.hdisplay = 1080,
		.hsync_start = 1080 + 202,
		.hsync_end = 1080 + 202 + 12,
		.htotal = NT36672C_JDI_HTOTAL,
		.vdisplay = 2400,
		.vsync_start = 2400 + 2528,
		.vsync_end = 2400 + 2528 + NT36672C_JDI_VSW,
		.vtotal = 2400 + 2528 + NT36672C_JDI_VSW + NT36672C_JDI_VBP,
		.width_mm = 69,
		.height_mm = 152,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static int nt36672c_jdi_get_modes(struct drm_panel *panel,
				  struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	int i, num = 0;

	for (i = 0; i < ARRAY_SIZE(nt36672c_jdi_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &nt36672c_jdi_modes[i]);
		if (!mode)
			continue;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		num++;
	}

	connector->display_info.width_mm = nt36672c_jdi_modes[0].width_mm;
	connector->display_info.height_mm = nt36672c_jdi_modes[0].height_mm;

	return num;
}

static const struct drm_panel_funcs nt36672c_jdi_panel_funcs = {
	.prepare = nt36672c_jdi_prepare,
	.unprepare = nt36672c_jdi_unprepare,
	.get_modes = nt36672c_jdi_get_modes,
};

static int nt36672c_jdi_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt36672c_jdi *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct nt36672c_jdi, panel,
				   &nt36672c_jdi_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio),
				     "Failed to get vddio regulator\n");

	/* The bootloader leaves the panel running; keep it out of reset */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	INIT_DELAYED_WORK(&ctx->esd_work, nt36672c_jdi_esd_work);
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 3;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/*
	 * NOTE: VIDEO_BURST + NON_CONTINUOUS clock is unvalidated against
	 * the downstream driver capture (burst fills porches with data;
	 * DFPS modes only change VFP). Works live at 90 Hz - do not
	 * change these flags without re-capturing downstream behavior.
	 */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to attach to DSI host: %d\n", ret);
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	return 0;
}

static void nt36672c_jdi_remove(struct mipi_dsi_device *dsi)
{
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	/* panel teardown via devm action */
}

static const struct of_device_id nt36672c_jdi_of_match[] = {
	{ .compatible = "jdi,nt36672c" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nt36672c_jdi_of_match);

static struct mipi_dsi_driver nt36672c_jdi_driver = {
	.probe = nt36672c_jdi_probe,
	.remove = nt36672c_jdi_remove,
	.driver = {
		.name = "panel-novatek-nt36672c-jdi",
		.of_match_table = nt36672c_jdi_of_match,
	},
};
module_mipi_dsi_driver(nt36672c_jdi_driver);

MODULE_DESCRIPTION("DRM driver for the NT36672C JDI panel of the Realme 6 Pro");
MODULE_LICENSE("GPL");
