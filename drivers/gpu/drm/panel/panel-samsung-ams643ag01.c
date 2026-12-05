// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung AMS643AG01 1080x2400 AMOLED command-mode DSI panel
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/fp_illumination.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#define AMS643AG01_MAX_BRIGHTNESS	2047
#define AMS643AG01_DEFAULT_BRIGHTNESS	1023

/*
 * Always-on display, set by the compositor while its lock screen shows the
 * always-on picture. Blanking then switches the panel into 60 Hz AOD mode
 * instead of turning it off: it keeps showing the last frame from its own
 * GRAM while the host rests, and an unblank keeps AOD mode while ambient
 * stays set so the host can update the clock without flashing full brightness.
 * Clearing it leaves AOD mode, at once on a lit panel or on the next unblank.
 */
static bool ambient;
static int ams643ag01_set_ambient(const char *val,
				  const struct kernel_param *kp);
static const struct kernel_param_ops ams643ag01_ambient_ops = {
	.set = ams643ag01_set_ambient,
	.get = param_get_bool,
};
module_param_cb(ambient, &ams643ag01_ambient_ops, &ambient, 0644);
MODULE_PARM_DESC(ambient, "Blank into AOD mode, keeping the last frame lit");

static bool ambient_high;
module_param(ambient_high, bool, 0644);
MODULE_PARM_DESC(ambient_high, "Use 50 nit AOD high mode instead of 10 nit low mode");

struct ams643ag01_fp;

struct ams643ag01 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct ams643ag01_fp *fp;
	struct mutex lock;
	bool slept;
	bool retained;
	bool enabled;
	bool idle;
};

#include "panel-samsung-ams643ag01-fp.h"

/* The one panel, for the ambient parameter. */
static struct ams643ag01 *ams643ag01_panel;

static inline struct ams643ag01 *to_ams643ag01(struct drm_panel *panel)
{
	return container_of(panel, struct ams643ag01, panel);
}

static int ams643ag01_idle_on(struct ams643ag01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/* AOD runs at 60 Hz; switch frequency first as stock does. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_msleep(&dsi_ctx, 34);

	/* Stock lcm_aod_low_mode (10 nit, 0x25) or high mode (50 nit, 0x24). */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x01);
	if (READ_ONCE(ambient_high))
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0x24);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0x25);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x1d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	return dsi_ctx.accum_err;
}

static int ams643ag01_idle_off(struct ams643ag01 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 brightness = min_t(u32, ctx->panel.backlight->props.brightness,
			       AMS643AG01_MAX_BRIGHTNESS);
	const u8 bl_cmd[3] = {
		MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
		brightness >> 8,
		brightness & 0xff,
	};

	/* Stock lcm_aod_to_normal. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x11, 0x0c, 0x50, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Restore 90 Hz and normal brightness. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_usleep_range(&dsi_ctx, 3000, 4000);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));

	return dsi_ctx.accum_err;
}

static int ams643ag01_set_ambient(const char *val,
				  const struct kernel_param *kp)
{
	struct ams643ag01 *ctx = READ_ONCE(ams643ag01_panel);
	bool on;
	int ret;

	ret = kstrtobool(val, &on);
	if (ret)
		return ret;
	WRITE_ONCE(ambient, on);
	if (on || !ctx)
		return 0;

	mutex_lock(&ctx->lock);
	if (ctx->enabled && ctx->idle) {
		ret = ams643ag01_idle_off(ctx);
		if (!ret) {
			ctx->idle = false;
			ams643ag01_fp_panel(ctx->fp, true);
		}
	}
	mutex_unlock(&ctx->lock);

	return ret;
}

static const struct drm_display_mode ams643ag01_mode = {
	.clock = 243734,
	.hdisplay = 1080,
	.hsync_start = 1080 + 8,
	.hsync_end = 1080 + 8 + 24,
	.htotal = 1080 + 8 + 24 + 8,
	.vdisplay = 2400,
	.vsync_start = 2400 + 8,
	.vsync_end = 2400 + 8 + 4,
	.vtotal = 2400 + 8 + 4 + 6,
	.width_mm = 67,
	.height_mm = 149,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int ams643ag01_prepare(struct drm_panel *panel)
{
	struct ams643ag01 *ctx = to_ams643ag01(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mutex_lock(&ctx->lock);
	if (ctx->retained) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	if (ctx->slept) {
		mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
		mipi_dsi_msleep(&dsi_ctx, 120);
		mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx,
					       MIPI_DSI_DCS_TEAR_MODE_VBLANK);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_SET_TEAR_SCANLINE,
					     0x09, 0x60);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x27, 0xf2);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
		mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
		mipi_dsi_msleep(&dsi_ctx, 20);
	}

	/* Switch panel to 90 Hz refresh rate */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_usleep_range(&dsi_ctx, 3000, 4000);

	if (!dsi_ctx.accum_err) {
		ctx->slept = false;
		ctx->idle = false;
	}
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static int ams643ag01_enable(struct drm_panel *panel)
{
	struct ams643ag01 *ctx = to_ams643ag01(panel);
	int ret;

	mutex_lock(&ctx->lock);
	/* While ambient stays set the host only woke to draw. */
	if (ctx->retained) {
		ctx->retained = false;
		if (ctx->idle && !READ_ONCE(ambient)) {
			ret = ams643ag01_idle_off(ctx);
			if (ret)
				dev_err(&ctx->dsi->dev,
					"failed to leave AOD mode: %d\n", ret);
			else
				ctx->idle = false;
		}
	}
	ctx->enabled = true;
	ams643ag01_fp_panel(ctx->fp, !ctx->idle);
	mutex_unlock(&ctx->lock);

	return 0;
}

static int ams643ag01_disable(struct drm_panel *panel)
{
	struct ams643ag01 *ctx = to_ams643ag01(panel);
	int ret;

	mutex_lock(&ctx->lock);
	ams643ag01_fp_panel(ctx->fp, false);
	ctx->enabled = false;
	if (!READ_ONCE(ambient) || system_state > SYSTEM_RUNNING) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	if (!ctx->idle) {
		ret = ams643ag01_idle_on(ctx);
		if (ret) {
			dev_err(&ctx->dsi->dev,
				"failed to enter AOD mode: %d\n", ret);
			mutex_unlock(&ctx->lock);
			return 0;
		}
		ctx->idle = true;
	}
	ctx->retained = true;
	mutex_unlock(&ctx->lock);

	return 0;
}

static int ams643ag01_unprepare(struct drm_panel *panel)
{
	struct ams643ag01 *ctx = to_ams643ag01(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mutex_lock(&ctx->lock);
	if (ctx->retained) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 110);

	if (!dsi_ctx.accum_err) {
		ctx->slept = true;
		ctx->idle = false;
	}
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static int ams643ag01_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &ams643ag01_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = ams643ag01_mode.width_mm;
	connector->display_info.height_mm = ams643ag01_mode.height_mm;

	return 1;
}

static const struct drm_panel_funcs ams643ag01_panel_funcs = {
	.prepare = ams643ag01_prepare,
	.enable = ams643ag01_enable,
	.disable = ams643ag01_disable,
	.unprepare = ams643ag01_unprepare,
	.get_modes = ams643ag01_get_modes,
};

static int ams643ag01_bl_update_status(struct backlight_device *bl)
{
	struct ams643ag01 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 brightness = backlight_get_brightness(bl);
	const u8 bl_cmd[3] = {
		MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
		brightness >> 8,
		brightness & 0xff,
	};

	if (!ctx->panel.prepared)
		return 0;

	mutex_lock(&ctx->lock);
	if (ctx->idle || (READ_ONCE(ambient) && backlight_is_blank(bl))) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	mutex_lock(&ctx->fp->lock);
	if (!ctx->fp->active) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0x20);
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd,
						sizeof(bl_cmd));
	}
	mutex_unlock(&ctx->fp->lock);
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static const struct backlight_ops ams643ag01_bl_ops = {
	.update_status = ams643ag01_bl_update_status,
};

static void ams643ag01_clear_panel(void *data)
{
	WRITE_ONCE(ams643ag01_panel, NULL);
}

static int ams643ag01_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties bl_props = {
		.type = BACKLIGHT_RAW,
		.brightness = AMS643AG01_DEFAULT_BRIGHTNESS,
		.max_brightness = AMS643AG01_MAX_BRIGHTNESS,
	};
	struct ams643ag01 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ams643ag01, panel,
				   &ams643ag01_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mutex_init(&ctx->lock);
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* Before the backlight: its writes take the illumination lock. */
	ret = ams643ag01_fp_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register fingerprint illumination\n");

	ctx->panel.backlight = devm_backlight_device_register(dev,
							      dev_name(dev),
							      dev, ctx,
							      &ams643ag01_bl_ops,
							      &bl_props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register backlight\n");

	WRITE_ONCE(ams643ag01_panel, ctx);
	ret = devm_add_action_or_reset(dev, ams643ag01_clear_panel, NULL);
	if (ret)
		return ret;

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	return devm_mipi_dsi_attach(dev, dsi);
}

static const struct of_device_id ams643ag01_of_match[] = {
	{ .compatible = "samsung,ams643ag01" },
	{ }
};
MODULE_DEVICE_TABLE(of, ams643ag01_of_match);

static struct mipi_dsi_driver ams643ag01_driver = {
	.probe = ams643ag01_probe,
	.driver = {
		.name = "panel-samsung-ams643ag01",
		.of_match_table = ams643ag01_of_match,
	},
};
module_mipi_dsi_driver(ams643ag01_driver);

MODULE_DESCRIPTION("Samsung AMS643AG01 AMOLED DSI panel driver");
MODULE_LICENSE("GPL");
