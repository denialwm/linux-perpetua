// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6E3HC3 1440x3216 60/90/120 Hz DSC 1.2 command-mode AMOLED panel
 * driver for the Realme GT2 Pro (oplus21631_samsung_1440_3216_dsc_cmd_t0).
 *
 * Init, off, LTPO timing-switch (60/90/120 Hz), and AOD sequences match the
 * vendor timing@wqhd_sdc_{60,90,120} tables.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/fp_illumination.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/*
 * Vendor brightness range: 0..2047 is normal mode (WRCTRLD 0x28); 2048..4095
 * engages sunlight global HBM (WRCTRLD 0xe0, stock hbm-enter-switch-command).
 */
#define S6E3HC3_BRIGHTNESS_DEFAULT	1024
#define S6E3HC3_BRIGHTNESS_NORMAL_MAX	2047
#define S6E3HC3_BRIGHTNESS_MAX		4095

/*
 * Default to fixed 120 Hz active refresh while lit so frames do not drop to
 * 24 Hz without userspace ADFR touch-exit hints (stock floor is 24 Hz; still
 * configurable via the adfr_min_fps sysfs attribute).
 */
#define S6E3HC3_ADFR_MIN_FPS_DEFAULT	120

static const struct regulator_bulk_data s6e3hc3_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vci" },
	{ .supply = "avdd" },
};

struct s6e3hc3_fp;

struct s6e3hc3 {
	struct drm_panel panel;
	struct drm_connector *connector;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	/* Serialises panel state, fp_active and DSI writes; inner to fp->lock. */
	struct mutex lock;
	struct delayed_work fp_timeout;
	struct s6e3hc3_fp *fp;
	unsigned int rate_hz;
	unsigned int want_hz;
	unsigned int adfr_min_fps;
	u8 power_mode;
	u32 cold_wakes;
	u32 retained_wakes;
	bool ambient;
	bool ambient_high;
	bool panel_on;
	bool hbm_active;
	bool fp_active;
	bool in_aod;
	bool retained;
	bool shutting_down;
};

static int s6e3hc3_aod_exit_locked(struct s6e3hc3 *ctx);
static int s6e3hc3_follow_rate_locked(struct s6e3hc3 *ctx);
static int s6e3hc3_apply_adfr_locked(struct s6e3hc3 *ctx);

#include "panel-samsung-s6e3hc3-fp.h"

static inline struct s6e3hc3 *to_s6e3hc3(struct drm_panel *panel)
{
	return container_of(panel, struct s6e3hc3, panel);
}

static unsigned int s6e3hc3_valid_hz(int hz)
{
	switch (hz) {
	case 60:
	case 90:
	case 120:
		return hz;
	default:
		return 0;
	}
}

static unsigned int s6e3hc3_requested_hz(struct s6e3hc3 *ctx)
{
	struct drm_connector *connector = ctx->connector;
	unsigned int hz;

	if (ctx->want_hz)
		return ctx->want_hz;

	if (connector && connector->state && connector->state->crtc) {
		hz = s6e3hc3_valid_hz(drm_mode_vrefresh(&connector->state->crtc->state->mode));
		if (hz)
			return hz;
	}

	return 120;
}

static void s6e3hc3_reset(struct s6e3hc3 *ctx)
{
	/* Vendor qcom,mdss-dsi-reset-sequence = <1 10 0 5 1 10> (active-low). */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static void s6e3hc3_send_pps(struct s6e3hc3 *ctx,
			     struct mipi_dsi_multi_context *dsi_ctx)
{
	struct drm_dsc_picture_parameter_set pps;
	u8 buf[90];

	/* Samsung S6E3HC3 expects 0x9e + 89-byte PPS (88-byte payload + 0x00). */
	buf[0] = 0x9e;
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	memcpy(&buf[1], &pps, 89);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, buf, sizeof(buf));
}

/*
 * Stock timing@wqhd_oplus_120 qcom,mdss-dsi-qsync-min-fps-{0..9}-command:
 * frame skip count = (120 / min_fps) - 1 written to 0xbd offset 0x14.
 */
static int s6e3hc3_adfr_skip_code(unsigned int min_fps)
{
	switch (min_fps) {
	case 0:
	case 120:
		return 0x00;
	case 60:
		return 0x01;
	case 40:
		return 0x02;
	case 30:
		return 0x03;
	case 24:
		return 0x04;
	case 20:
		return 0x05;
	case 15:
		return 0x07;
	case 12:
		return 0x09;
	case 10:
		return 0x0b;
	case 8:
		return 0x0e;
	case 6:
		return 0x13;
	default:
		return -EINVAL;
	}
}

static bool s6e3hc3_power_mode_ready(u8 status)
{
	/* Stock qcom,mdss-dsi-panel-status-value = 0x9d / 0x9f. */
	return (status & 0x9c) == 0x9c;
}

static int s6e3hc3_apply_adfr_locked(struct s6e3hc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long mode_flags;
	int skip;
	u8 cmd[2];

	lockdep_assert_held(&ctx->lock);

	if (!ctx->panel_on || ctx->in_aod || ctx->rate_hz != 120)
		return 0;

	skip = ctx->fp_active ? 0x00 : s6e3hc3_adfr_skip_code(ctx->adfr_min_fps);
	if (skip < 0)
		skip = 0x00;

	cmd[0] = 0xbd;
	cmd[1] = skip;

	mode_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x14, 0xbd);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, cmd, sizeof(cmd));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	ctx->dsi->mode_flags = mode_flags;

	return dsi_ctx.accum_err;
}

/*
 * Vendor TE1/TE2 dividers and LTPO scan/frequency blocks from
 * timing@wqhd_sdc_{60,90,120}. Shared between cold init and live switching.
 */
static void s6e3hc3_write_te_and_rate(struct s6e3hc3 *ctx,
				      struct mipi_dsi_multi_context *dsi_ctx,
				      unsigned int hz, bool cold_init)
{
	u8 te_div = hz == 60 ? 0x05 : hz == 90 ? 0x03 : 0x02;
	u8 te_cmd[2] = { 0xb9, te_div };
	int skip = (hz == 120 && !ctx->fp_active) ?
		   s6e3hc3_adfr_skip_code(ctx->adfr_min_fps) : 0x00;
	u8 skip_cmd[2] = { 0xbd, hz == 60 ? 0x01 : (skip > 0 ? skip : 0x00) };

	/* TE1 */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x22, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0xa1, 0xb1);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x3a, 0xb9);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, te_cmd, sizeof(te_cmd));
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x26, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* TE2 */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x24, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x21);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x38, 0xb9);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, te_cmd, sizeof(te_cmd));
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x2a, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);

	if (cold_init)
		mipi_dsi_msleep(dsi_ctx, 121);

	/* LTPO scan / frequency / ADFR block */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x16, 0xf2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x1b, 0x50);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x08, 0xcb);
	if (hz == 90) {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xcb, 0xa4);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x21, 0x82);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0x09);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x10, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x00);
	} else {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xcb, 0x24);
		if (hz == 60)
			mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0x01);
		else
			mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0x00);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x23, 0x02);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x10, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x00);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x16, 0xbd);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x77);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x14, 0xbd);
		mipi_dsi_dcs_write_buffer_multi(dsi_ctx, skip_cmd,
						sizeof(skip_cmd));
	}
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
}

static int s6e3hc3_send_rate_locked(struct s6e3hc3 *ctx, unsigned int hz)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long mode_flags;

	lockdep_assert_held(&ctx->lock);

	mode_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/* Stock qcom,mdss-dsi-adfr-pre-switch-command. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x14, 0xbd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* Stock qcom,mdss-dsi-timing-switch-command [05..13]. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x02, 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	s6e3hc3_write_te_and_rate(ctx, &dsi_ctx, hz, false);

	ctx->dsi->mode_flags = mode_flags;

	if (!dsi_ctx.accum_err)
		ctx->rate_hz = hz;

	return dsi_ctx.accum_err;
}

static int s6e3hc3_follow_rate_locked(struct s6e3hc3 *ctx)
{
	lockdep_assert_held(&ctx->lock);

	if (!ctx->want_hz || ctx->want_hz == ctx->rate_hz ||
	    !ctx->panel_on || ctx->in_aod || ctx->fp_active)
		return 0;

	return s6e3hc3_send_rate_locked(ctx, ctx->want_hz);
}

static int s6e3hc3_aod_ulp_set_locked(struct s6e3hc3 *ctx, bool ulp)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long mode_flags;

	lockdep_assert_held(&ctx->lock);

	mode_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/*
	 * Stock qcom,mdss-dsi-ultra-low-power-aod-{on,off}-command:
	 * 0x60=0x05 drops AOD self-refresh to 1 Hz; 0x60=0x00 returns to 30 Hz
	 * (with 36 ms settle) for updating GRAM or leaving AOD.
	 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x01, 0x60);
	if (ulp)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x05);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	if (!ulp)
		mipi_dsi_msleep(&dsi_ctx, 36);

	ctx->dsi->mode_flags = mode_flags;

	return dsi_ctx.accum_err;
}

static int s6e3hc3_aod_enter_locked(struct s6e3hc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long mode_flags;
	unsigned int wait_ms = ctx->rate_hz == 90 ? 12 : 9;

	lockdep_assert_held(&ctx->lock);

	mode_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/*
	 * Stock qcom,mdss-dsi-lp1-command + aod-{low,high}-mode-command +
	 * ultra-low-power-aod-on-command, then DISPLAY_ON to hold the last
	 * GRAM frame in 1 Hz AOD while the host powers down.
	 */
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, wait_ms);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (ctx->ambient_high) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0x24);
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0x27);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x03, 0x55, 0x65);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x14, 0x40);
	}
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x01, 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	ctx->dsi->mode_flags = mode_flags;

	if (!dsi_ctx.accum_err)
		ctx->in_aod = true;

	return dsi_ctx.accum_err;
}

static int s6e3hc3_aod_exit_locked(struct s6e3hc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned long mode_flags;
	unsigned int wait_ms = ctx->rate_hz == 90 ? 12 : 9;
	unsigned int target_hz;
	u16 brightness;
	u8 bl_cmd[3];
	int ret;

	lockdep_assert_held(&ctx->lock);

	ret = s6e3hc3_aod_ulp_set_locked(ctx, false);
	if (ret)
		return ret;

	brightness = ctx->panel.backlight ?
		     min_t(u32, backlight_get_brightness(ctx->panel.backlight),
			   S6E3HC3_BRIGHTNESS_MAX) : S6E3HC3_BRIGHTNESS_DEFAULT;
	bl_cmd[0] = MIPI_DCS_SET_DISPLAY_BRIGHTNESS;
	bl_cmd[1] = brightness >> 8;
	bl_cmd[2] = brightness & 0xff;

	mode_flags = ctx->dsi->mode_flags;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/*
	 * Stock qcom,mdss-dsi-nolp-command, restoring the backlight's active
	 * DBV level instead of 0x0000 to avoid a dark frame on wake.
	 */
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, wait_ms);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (brightness > S6E3HC3_BRIGHTNESS_NORMAL_MAX)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0xe0);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     0x28);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, bl_cmd, sizeof(bl_cmd));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_msleep(&dsi_ctx, wait_ms);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	ctx->dsi->mode_flags = mode_flags;

	if (dsi_ctx.accum_err)
		return dsi_ctx.accum_err;

	ctx->in_aod = false;
	ctx->hbm_active = brightness > S6E3HC3_BRIGHTNESS_NORMAL_MAX;
	target_hz = ctx->want_hz ?: (ctx->rate_hz ?: 120);
	return s6e3hc3_send_rate_locked(ctx, target_hz);
}

static int s6e3hc3_on(struct s6e3hc3 *ctx, unsigned int hz)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	/* [00..02] PPS, compression enable, sleep out. */
	s6e3hc3_send_pps(ctx, &dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x01);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 6000, 7000);

	/* [03..35] TE1, TE2, 121 ms sleep-out settle, and LTPO scan/rate. */
	s6e3hc3_write_te_and_rate(ctx, &dsi_ctx, hz, true);

	/* [36..38] */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x00, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* [39..42] TE enable (vblank mode). */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* [43..44] Native WQHD 1440x3216 window. */
	mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, 1439);
	mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, 3215);

	/* [45..47] Disable FHD scaler for native WQHD output. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc3, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* [48..52] */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x2b, 0xf6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf6, 0x60, 0x63, 0x69);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* [53..56] */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x46, 0xf4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* [57..60] */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x18, 0xb1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* [61..66] */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x0d, 0x63);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x0c, 0x63);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* [67..68] Brightness control / smooth dimming enable. */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);

	/* [69..71] */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* [72..77] */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x52, 0x1f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1f, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x54, 0x1f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1f, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	return dsi_ctx.accum_err;
}

static int s6e3hc3_prepare(struct drm_panel *panel)
{
	struct s6e3hc3 *ctx = to_s6e3hc3(panel);
	struct device *dev = &ctx->dsi->dev;
	unsigned int hz;
	int ret;

	mutex_lock(&ctx->lock);
	if (ctx->retained) {
		panel->followers_suppressed = ctx->in_aod && ctx->ambient;
		mutex_unlock(&ctx->lock);
		return 0;
	}
	panel->followers_suppressed = false;

	ret = regulator_bulk_enable(ARRAY_SIZE(s6e3hc3_supplies),
				    ctx->supplies);
	if (ret) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		mutex_unlock(&ctx->lock);
		return ret;
	}

	s6e3hc3_reset(ctx);

	hz = s6e3hc3_requested_hz(ctx);
	ret = s6e3hc3_on(ctx, hz);
	if (ret) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(s6e3hc3_supplies),
				       ctx->supplies);
		mutex_unlock(&ctx->lock);
		return ret;
	}

	ctx->rate_hz = hz;
	ctx->in_aod = false;
	ctx->hbm_active = false;
	mutex_unlock(&ctx->lock);

	return 0;
}

static void s6e3hc3_check_power_mode_locked(struct s6e3hc3 *ctx)
{
	unsigned long mode_flags = ctx->dsi->mode_flags;
	u8 status = 0;
	int ret;

	lockdep_assert_held(&ctx->lock);

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &status);
	ctx->dsi->mode_flags = mode_flags;

	if (ret) {
		dev_warn(&ctx->dsi->dev,
			 "ESD power-mode read (0x0a) failed: %d\n", ret);
		return;
	}

	ctx->power_mode = status;
	if (!s6e3hc3_power_mode_ready(status))
		dev_warn(&ctx->dsi->dev,
			 "unexpected panel power mode 0x%02x (expected 0x9d/0x9f)\n",
			 status);
}

static int s6e3hc3_enable(struct drm_panel *panel)
{
	struct s6e3hc3 *ctx = to_s6e3hc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret = 0;

	mutex_lock(&ctx->lock);
	if (ctx->retained) {
		ctx->retained = false;
		if (ctx->in_aod && ctx->ambient) {
			/*
			 * Host woke only to redraw the AOD clock/picture:
			 * leave 1 Hz ULP AOD to 30 Hz AOD for GRAM updates
			 * without flashing normal brightness or waking touch.
			 */
			ret = s6e3hc3_aod_ulp_set_locked(ctx, false);
			panel->followers_suppressed = true;
		} else if (ctx->in_aod) {
			ret = s6e3hc3_aod_exit_locked(ctx);
			panel->followers_suppressed = false;
		} else {
			mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
			ret = dsi_ctx.accum_err;
			panel->followers_suppressed = false;
		}
		if (!ret) {
			ctx->panel_on = true;
			ctx->retained_wakes++;
			if (!ctx->in_aod)
				s6e3hc3_check_power_mode_locked(ctx);
		} else {
			dev_err(&ctx->dsi->dev,
				"Failed to wake retained panel: %d\n", ret);
		}
		mutex_unlock(&ctx->lock);
		return ret;
	}

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	if (!dsi_ctx.accum_err) {
		ctx->panel_on = true;
		ctx->cold_wakes++;
		s6e3hc3_follow_rate_locked(ctx);
		s6e3hc3_check_power_mode_locked(ctx);
	}
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static int s6e3hc3_disable(struct drm_panel *panel)
{
	struct s6e3hc3 *ctx = to_s6e3hc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	mutex_lock(&ctx->lock);
	s6e3hc3_fp_off_locked(ctx);
	cancel_delayed_work(&ctx->fp_timeout);
	ctx->fp_active = false;
	ctx->panel_on = false;

	if (ctx->ambient && !ctx->shutting_down &&
	    system_state <= SYSTEM_RUNNING) {
		if (ctx->in_aod)
			ret = s6e3hc3_aod_ulp_set_locked(ctx, true);
		else
			ret = s6e3hc3_aod_enter_locked(ctx);
		if (!ret) {
			ctx->retained = true;
			mutex_unlock(&ctx->lock);
			return 0;
		}
		dev_warn(&ctx->dsi->dev,
			 "Failed to enter AOD (%d); blanking normally\n", ret);
	}

	ctx->retained = false;
	ctx->in_aod = false;
	ctx->hbm_active = false;
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 21);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 101);
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

static int s6e3hc3_unprepare(struct drm_panel *panel)
{
	struct s6e3hc3 *ctx = to_s6e3hc3(panel);

	mutex_lock(&ctx->lock);
	if (ctx->retained && !ctx->shutting_down &&
	    system_state <= SYSTEM_RUNNING) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	ctx->retained = false;
	ctx->in_aod = false;
	ctx->hbm_active = false;
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(s6e3hc3_supplies), ctx->supplies);
	mutex_unlock(&ctx->lock);

	return 0;
}

/*
 * All three rates share the 120 Hz link clock and horizontal timing so DPU1
 * command mode switches between 60/90/120 Hz via set_refresh() without a
 * modeset; vertical blanking alone paces each mode (vtotal 3240/4320/6480).
 */
#define S6E3HC3_HTOTAL		(1440 + 88 + 8 + 57)
#define S6E3HC3_VTOTAL_120	(3216 + 8 + 8 + 8)
#define S6E3HC3_CLOCK		(S6E3HC3_HTOTAL * S6E3HC3_VTOTAL_120 * 120 / 1000)
#define S6E3HC3_VTOTAL(_fps)						\
	((S6E3HC3_CLOCK * 1000 + S6E3HC3_HTOTAL * (_fps) / 2) /		\
	 (S6E3HC3_HTOTAL * (_fps)))

#define S6E3HC3_MODE(_fps, _flags) {					\
	.clock = S6E3HC3_CLOCK,						\
	.hdisplay = 1440,						\
	.hsync_start = 1440 + 88,					\
	.hsync_end = 1440 + 88 + 8,					\
	.htotal = S6E3HC3_HTOTAL,					\
	.vdisplay = 3216,						\
	.vsync_start = S6E3HC3_VTOTAL(_fps) - 16,			\
	.vsync_end = S6E3HC3_VTOTAL(_fps) - 8,				\
	.vtotal = S6E3HC3_VTOTAL(_fps),					\
	.width_mm = 70,							\
	.height_mm = 156,						\
	.type = DRM_MODE_TYPE_DRIVER | (_flags),			\
}

static const struct drm_display_mode s6e3hc3_modes[] = {
	S6E3HC3_MODE(120, DRM_MODE_TYPE_PREFERRED),
	S6E3HC3_MODE(90, 0),
	S6E3HC3_MODE(60, 0),
};

static int s6e3hc3_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct s6e3hc3 *ctx = to_s6e3hc3(panel);
	struct drm_display_mode *mode;
	unsigned int i;

	ctx->connector = connector;

	for (i = 0; i < ARRAY_SIZE(s6e3hc3_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &s6e3hc3_modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = s6e3hc3_modes[0].width_mm;
	connector->display_info.height_mm = s6e3hc3_modes[0].height_mm;

	return ARRAY_SIZE(s6e3hc3_modes);
}

static int s6e3hc3_set_refresh(struct drm_panel *panel,
			       const struct drm_display_mode *mode)
{
	struct s6e3hc3 *ctx = to_s6e3hc3(panel);
	unsigned int hz = s6e3hc3_valid_hz(drm_mode_vrefresh(mode));
	int ret;

	if (!hz)
		return -EINVAL;

	mutex_lock(&ctx->lock);
	ctx->want_hz = hz;
	ret = s6e3hc3_follow_rate_locked(ctx);
	mutex_unlock(&ctx->lock);

	return ret;
}

static bool s6e3hc3_can_set_refresh(struct drm_panel *panel,
				    const struct drm_display_mode *old,
				    const struct drm_display_mode *new)
{
	return s6e3hc3_valid_hz(drm_mode_vrefresh(old)) &&
	       s6e3hc3_valid_hz(drm_mode_vrefresh(new));
}

static const struct drm_panel_funcs s6e3hc3_panel_funcs = {
	.prepare = s6e3hc3_prepare,
	.unprepare = s6e3hc3_unprepare,
	.enable = s6e3hc3_enable,
	.disable = s6e3hc3_disable,
	.get_modes = s6e3hc3_get_modes,
	.set_refresh = s6e3hc3_set_refresh,
	.can_set_refresh = s6e3hc3_can_set_refresh,
};

static int s6e3hc3_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct s6e3hc3 *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	unsigned long mode_flags;
	int ret;

	mutex_lock(&ctx->lock);
	if (!ctx->panel_on) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	/*
	 * Preserve AOD mode across minute redraws and avoid flashing DBV=0
	 * during an ambient blank; exiting AOD restores this level.
	 */
	if (ctx->in_aod || (ctx->ambient && backlight_is_blank(bl))) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	if (ctx->fp_active) {
		if (backlight_is_blank(bl) || !brightness)
			s6e3hc3_fp_off_locked(ctx);
		mutex_unlock(&ctx->lock);
		return 0;
	}

	mode_flags = dsi->mode_flags;
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	if (brightness > S6E3HC3_BRIGHTNESS_NORMAL_MAX && !ctx->hbm_active) {
		/* Stock qcom,mdss-dsi-hbm-enter-switch-command WRCTRLD=0xe0. */
		ret = mipi_dsi_dcs_write(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					 (u8[]){ 0xe0 }, 1);
		if (ret < 0)
			goto out_restore;
		ctx->hbm_active = true;
	} else if (brightness <= S6E3HC3_BRIGHTNESS_NORMAL_MAX && ctx->hbm_active) {
		/* Leave sunlight HBM back to normal smooth dimming (0x28). */
		ret = mipi_dsi_dcs_write(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					 (u8[]){ 0x28 }, 1);
		if (ret < 0)
			goto out_restore;
		ctx->hbm_active = false;
	}
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
out_restore:
	dsi->mode_flags = mode_flags;
	mutex_unlock(&ctx->lock);

	return ret < 0 ? ret : 0;
}

static ssize_t adfr_min_fps_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct s6e3hc3 *ctx = dev_get_drvdata(dev);
	unsigned int min_fps;

	mutex_lock(&ctx->lock);
	min_fps = ctx->adfr_min_fps;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", min_fps);
}

static ssize_t adfr_min_fps_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct s6e3hc3 *ctx = dev_get_drvdata(dev);
	unsigned int min_fps;
	int ret;

	ret = kstrtouint(buf, 0, &min_fps);
	if (ret)
		return ret;
	if (s6e3hc3_adfr_skip_code(min_fps) < 0)
		return -EINVAL;

	mutex_lock(&ctx->lock);
	ctx->adfr_min_fps = min_fps;
	ret = s6e3hc3_apply_adfr_locked(ctx);
	mutex_unlock(&ctx->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(adfr_min_fps);

static ssize_t panel_status_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct s6e3hc3 *ctx = dev_get_drvdata(dev);
	ssize_t count;

	mutex_lock(&ctx->lock);
	count = sysfs_emit(buf,
			   "panel_on=%u retained=%u in_aod=%u hbm=%u fp=%u rate_hz=%u adfr_min_fps=%u power_mode=%02x cold_wakes=%u retained_wakes=%u\n",
			   ctx->panel_on, ctx->retained, ctx->in_aod,
			   ctx->hbm_active, ctx->fp_active, ctx->rate_hz,
			   ctx->adfr_min_fps, ctx->power_mode, ctx->cold_wakes,
			   ctx->retained_wakes);
	mutex_unlock(&ctx->lock);

	return count;
}
static DEVICE_ATTR_RO(panel_status);

static ssize_t ambient_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct s6e3hc3 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool on;

	mutex_lock(&ctx->lock);
	on = ctx->ambient;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", on);
}

static ssize_t ambient_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct s6e3hc3 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ctx->ambient = on;
	if (!on && ctx->panel_on && ctx->in_aod)
		ret = s6e3hc3_aod_exit_locked(ctx);
	mutex_unlock(&ctx->lock);

	if (!on)
		drm_panel_wake_followers(&ctx->panel);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(ambient);

static ssize_t ambient_high_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct s6e3hc3 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool high;

	mutex_lock(&ctx->lock);
	high = ctx->ambient_high;
	mutex_unlock(&ctx->lock);

	return sysfs_emit(buf, "%u\n", high);
}

static ssize_t ambient_high_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct s6e3hc3 *ctx = mipi_dsi_get_drvdata(to_mipi_dsi_device(dev));
	bool high;
	int ret;

	ret = kstrtobool(buf, &high);
	if (ret)
		return ret;

	mutex_lock(&ctx->lock);
	ctx->ambient_high = high;
	mutex_unlock(&ctx->lock);

	return count;
}
static DEVICE_ATTR_RW(ambient_high);

static struct attribute *s6e3hc3_attrs[] = {
	&dev_attr_ambient.attr,
	&dev_attr_ambient_high.attr,
	&dev_attr_adfr_min_fps.attr,
	&dev_attr_panel_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(s6e3hc3);

static const struct backlight_ops s6e3hc3_bl_ops = {
	.update_status = s6e3hc3_bl_update_status,
};

static struct backlight_device *s6e3hc3_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = S6E3HC3_BRIGHTNESS_DEFAULT,
		.max_brightness = S6E3HC3_BRIGHTNESS_MAX,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &s6e3hc3_bl_ops, &props);
}

static void s6e3hc3_shutdown(struct mipi_dsi_device *dsi)
{
	struct s6e3hc3 *ctx = mipi_dsi_get_drvdata(dsi);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	mutex_lock(&ctx->lock);
	ctx->shutting_down = true;
	if (ctx->retained) {
		ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
		mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
		mipi_dsi_msleep(&dsi_ctx, 21);
		mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
		mipi_dsi_msleep(&dsi_ctx, 101);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(s6e3hc3_supplies),
				       ctx->supplies);
		ctx->retained = false;
		ctx->in_aod = false;
		ctx->panel_on = false;
	}
	mutex_unlock(&ctx->lock);
}

static int s6e3hc3_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct s6e3hc3 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct s6e3hc3, panel,
				   &s6e3hc3_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(s6e3hc3_supplies),
					    s6e3hc3_supplies, &ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	/* Leave ABL splash undisturbed until the first DRM modeset. */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	ctx->adfr_min_fps = S6E3HC3_ADFR_MIN_FPS_DEFAULT;
	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;
	INIT_DELAYED_WORK(&ctx->fp_timeout, s6e3hc3_fp_timeout);
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB101010;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = s6e3hc3_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	/* After the backlight: devm LIFO tears down fp before backlight/DSI. */
	ret = s6e3hc3_fp_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register fingerprint illumination\n");

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 2;
	ctx->dsc.slice_height = 24;
	ctx->dsc.slice_width = 720;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 10;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");

	return 0;
}

static const struct of_device_id s6e3hc3_of_match[] = {
	{ .compatible = "samsung,s6e3hc3" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s6e3hc3_of_match);

static struct mipi_dsi_driver s6e3hc3_driver = {
	.probe = s6e3hc3_probe,
	.shutdown = s6e3hc3_shutdown,
	.driver = {
		.name = "panel-samsung-s6e3hc3",
		.of_match_table = s6e3hc3_of_match,
		.dev_groups = s6e3hc3_groups,
	},
};
module_mipi_dsi_driver(s6e3hc3_driver);

MODULE_DESCRIPTION("DRM driver for the Samsung S6E3HC3 1440x3216 DSC command mode AMOLED panel");
MODULE_LICENSE("GPL");
