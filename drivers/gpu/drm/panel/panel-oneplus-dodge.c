// SPDX-License-Identifier: GPL-2.0-only
/*
 * OnePlus 13 (dodge / PJZ110) AA569_P_3_A0019 DSC command mode panel driver.
 *
 * Init/off sequences derived from the AA569_P_3_A0019 panel descriptor
 * (150 commands, dropping only [040] vendor DSC PPS blob -> 149 commands)
 * and factory display timing parameters.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct panel_aa569_dsc_rate {
	struct drm_display_mode mode;
	u8 reg60;	/* page 00 reg 0x60: 0x00=120/60 Hz, 0x07=90 Hz */
	u8 page2d_reg;	/* page 2d reg: 0x83=120/60 Hz, 0x8a=90 Hz */
	u8 rate_arg;	/* page 2d reg[0] and reg 0xf2: 0x00=120/90 Hz, 0x01=60 Hz */
};

/*
 * All modes share the exact same horizontal timing and pinned 587136 kHz pixel
 * clock (1.36224 GHz/lane DSI bit clock across 120/90/60 Hz modes),
 * scaling only vtotal (3200=120 Hz, 4267=90 Hz, 6400=60 Hz).
 * For 90 Hz, pinning clock=587136 avoids 1529*4267*90/1000=587181 while
 * DIV_ROUND_CLOSEST(587136000, 1529 * 4267) == 90.
 */
#define AA569_MODE(_vtotal, _type) {					\
	.clock = 587136,						\
	.hdisplay = 1440,						\
	.hsync_start = 1440 + 31,					\
	.hsync_end = 1440 + 31 + 8,					\
	.htotal = 1440 + 31 + 8 + 50,					\
	.vdisplay = 3168,						\
	.vsync_start = (_vtotal) - 12 - 4,				\
	.vsync_end = (_vtotal) - 12,					\
	.vtotal = (_vtotal),						\
	.width_mm = 71,							\
	.height_mm = 158,						\
	.type = (_type),						\
}

static const struct panel_aa569_dsc_rate panel_aa569_dsc_rates[] = {
	{ AA569_MODE(3200, DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED), 0x00, 0x83, 0x00 },
	{ AA569_MODE(4267, DRM_MODE_TYPE_DRIVER), 0x07, 0x8a, 0x00 },
	{ AA569_MODE(6400, DRM_MODE_TYPE_DRIVER), 0x00, 0x83, 0x01 },
};

struct panel_aa569_dsc {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct drm_dsc_config dsc;
	struct regulator *vddio;
	struct regulator *vddr;
	struct regulator *vci;
	struct gpio_desc *reset_gpio;
};

static inline
struct panel_aa569_dsc *to_panel_aa569_dsc(struct drm_panel *panel)
{
	return container_of_const(panel, struct panel_aa569_dsc, panel);
}

static int panel_aa569_dsc_power_on(struct panel_aa569_dsc *ctx)
{
	int ret;

	/* 1 ms -> vddio -> 3 ms -> vddr (gpio1) -> 3 ms -> vci -> 10 ms */
	usleep_range(1000, 2000);

	ret = regulator_enable(ctx->vddio);
	if (ret < 0)
		return ret;

	usleep_range(3000, 4000);

	ret = regulator_enable(ctx->vddr);
	if (ret < 0)
		goto err_disable_vddio;

	usleep_range(3000, 4000);

	ret = regulator_enable(ctx->vci);
	if (ret < 0)
		goto err_disable_vddr;

	usleep_range(10000, 11000);

	return 0;

err_disable_vddr:
	regulator_disable(ctx->vddr);
err_disable_vddio:
	regulator_disable(ctx->vddio);
	return ret;
}

static void panel_aa569_dsc_power_off(struct panel_aa569_dsc *ctx)
{
	/* 1 ms -> vci -> 3 ms -> vddr (gpio1) -> 3 ms -> vddio -> 1 ms */
	usleep_range(1000, 2000);
	regulator_disable(ctx->vci);
	usleep_range(3000, 4000);
	regulator_disable(ctx->vddr);
	usleep_range(3000, 4000);
	regulator_disable(ctx->vddio);
	usleep_range(1000, 2000);
}

static void panel_aa569_dsc_reset(struct panel_aa569_dsc *ctx)
{
	/* 10 ms deassert -> 5 ms assert -> 30 ms deassert */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(30);
}

static const struct panel_aa569_dsc_rate *
panel_aa569_dsc_get_rate(struct panel_aa569_dsc *ctx)
{
	const struct drm_connector_state *conn_state;
	const struct drm_display_mode *mode;
	unsigned int i;

	if (!ctx->connector)
		return &panel_aa569_dsc_rates[0];

	conn_state = ctx->connector->state;
	if (!conn_state || !conn_state->crtc || !conn_state->crtc->state)
		return &panel_aa569_dsc_rates[0];

	mode = &conn_state->crtc->state->mode;
	for (i = 0; i < ARRAY_SIZE(panel_aa569_dsc_rates); i++)
		if (drm_mode_match(mode, &panel_aa569_dsc_rates[i].mode,
				   DRM_MODE_MATCH_TIMINGS | DRM_MODE_MATCH_CLOCK))
			return &panel_aa569_dsc_rates[i];

	return &panel_aa569_dsc_rates[0];
}

/* 120 Hz, 90 Hz, and 60 Hz timing-switch sequence */
static void panel_aa569_dsc_rate_multi(struct mipi_dsi_multi_context *dsi_ctx,
				       const struct panel_aa569_dsc_rate *rate)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0x60, rate->reg60);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x5a, 0xa5, 0x2d);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, rate->page2d_reg, rate->rate_arg, 0x00);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0xf2, rate->rate_arg);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x5a, 0xa5, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x01, 0x80, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
}

static int panel_aa569_dsc_on(struct panel_aa569_dsc *ctx,
			      const struct drm_dsc_picture_parameter_set *pps,
			      const struct panel_aa569_dsc_rate *rate)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 pps_reg[100] = { 0x81 };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x31);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbe, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd3, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd4, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf5, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf6, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x21);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x1f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8f,
				     0x03, 0x08, 0x50, 0x0e, 0x01, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x02, 0x0e, 0x00, 0x00, 0x08, 0x02, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9e, 0x77);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf9, 0x5c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x85, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe2,
				     0x0a, 0x0a, 0x0a, 0x1a, 0x1a, 0x1a, 0x1a, 0x1a,
				     0x0a, 0x0a, 0x0a, 0x04, 0x27, 0x12, 0x23, 0x09,
				     0x46, 0x45);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8e, 0x10, 0x82, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x88, 0xc0, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x91, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8b, 0xa0, 0x21);
	/*
	 * Program the dynamically packed PPS (matching the DPU encoder and
	 * the later 0x0A PPS packet) into page 0x07 reg 0x81.
	 */
	memcpy(&pps_reg[6], pps, 94);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, pps_reg, sizeof(pps_reg));
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5e, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
	panel_aa569_dsc_rate_multi(&dsi_ctx, rate);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x84, 0x01, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x98, 0x99, 0xaa, 0x99);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x99,
				     0x88, 0x00, 0x00, 0x88, 0x00, 0x00, 0x88, 0x00,
				     0x00, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa3, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd8, 0x01, 0x0c, 0x11, 0x10, 0x32, 0x19, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdc,
				     0x84, 0x94, 0xbb, 0x00, 0x20, 0xc4, 0xa1, 0xcc,
				     0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdd, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xde, 0xf1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x80);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x02, 0x00, 0x5f, 0x21, 0x00, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xed, 0x05, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x97, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x98, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x99, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9a, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa0, 0x00, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa1, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa6, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xad, 0x00, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xae, 0x02, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x98, 0x66);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x4f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x53);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x63);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf9,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfa,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
				     0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x53);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x49);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd9, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xda, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdb, 0xfc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x07, 0x1a, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8a, 0xf6, 0x17, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x8f, 0x12, 0x3a, 0x33);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x06, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0x09, 0x1a, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb3, 0x30, 0x38, 0x31);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x06, 0x08, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc9, 0x08, 0x0d, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca, 0x03, 0x06, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd7, 0x2f, 0x34, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x5b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x01, 0x02, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x05, 0x09, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x02, 0x0c, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x93, 0x00, 0x01, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x94, 0x05, 0x06, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x01, 0x02, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0x09, 0x0c, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa7, 0xfd, 0x0f, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0x02, 0x07, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb8, 0x05, 0x07, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc8, 0x01, 0x02, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc9, 0x05, 0x07, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xca, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xcb, 0x02, 0x09, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdb, 0x00, 0x04, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdc, 0x00, 0x06, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x5c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x01, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x00, 0x03, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x83, 0x01, 0x08, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x93, 0xff, 0x01, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x94, 0xff, 0x06, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa4, 0x01, 0x02, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xa5, 0x01, 0x03, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb7, 0xff, 0x01, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb8, 0xff, 0x06, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int panel_aa569_dsc_off(struct panel_aa569_dsc *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/* AA569_P_3_A0019 power-off sequence */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x5a, 0xa5, 0x00);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int panel_aa569_dsc_prepare(struct drm_panel *panel)
{
	struct panel_aa569_dsc *ctx = to_panel_aa569_dsc(panel);
	struct device *dev = &ctx->dsi->dev;
	const struct panel_aa569_dsc_rate *rate = panel_aa569_dsc_get_rate(ctx);
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	ret = panel_aa569_dsc_power_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}

	panel_aa569_dsc_reset(ctx);

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);

	ret = panel_aa569_dsc_on(ctx, &pps, rate);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		goto err_power_off;
	}

	ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
	if (ret < 0) {
		dev_err(dev, "failed to transmit PPS: %d\n", ret);
		goto err_power_off;
	}

	ret = mipi_dsi_compression_mode(ctx->dsi, true);
	if (ret < 0) {
		dev_err(dev, "failed to enable compression mode: %d\n", ret);
		goto err_power_off;
	}

	msleep(28);

	return 0;

err_power_off:
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	panel_aa569_dsc_power_off(ctx);
	return ret;
}

static int panel_aa569_dsc_unprepare(struct drm_panel *panel)
{
	struct panel_aa569_dsc *ctx = to_panel_aa569_dsc(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = panel_aa569_dsc_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	panel_aa569_dsc_power_off(ctx);

	return 0;
}

static int panel_aa569_dsc_get_modes(struct drm_panel *panel,
				     struct drm_connector *connector)
{
	struct panel_aa569_dsc *ctx = to_panel_aa569_dsc(panel);
	struct drm_display_mode *mode;
	unsigned int i;

	ctx->connector = connector;

	for (i = 0; i < ARRAY_SIZE(panel_aa569_dsc_rates); i++) {
		mode = drm_mode_duplicate(connector->dev,
					  &panel_aa569_dsc_rates[i].mode);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = 71;
	connector->display_info.height_mm = 158;

	return ARRAY_SIZE(panel_aa569_dsc_rates);
}

static const struct drm_panel_funcs panel_aa569_dsc_panel_funcs = {
	.prepare = panel_aa569_dsc_prepare,
	.unprepare = panel_aa569_dsc_unprepare,
	.get_modes = panel_aa569_dsc_get_modes,
};

#define AA569_BL_MAX_LEVEL	1000
#define AA569_BL_DEFAULT_LEVEL	650
#define AA569_BL_NORMAL_MAX_DBV	3515	/* normal-max DBV (0xdbb) */
#define AA569_BL_LUT_STEP	40

/* 26-pt gamma-2.2 LUT: 0->0, k*40->1+round(3514*(k*40/1000)^2.2). */
static const u16 panel_aa569_bl_lut[AA569_BL_MAX_LEVEL / AA569_BL_LUT_STEP + 1] = {
	   0,    4,   15,   34,   63,  103,  153,  215,  288,
	 372,  469,  578,  700,  835,  982, 1143, 1317, 1505,
	1707, 1922, 2152, 2396, 2654, 2926, 3213, 3515,
};

static u16 panel_aa569_dsc_bl_to_dbv(u16 level)
{
	unsigned int idx, rem;
	u32 lo, hi, dbv;

	if (!level)
		return 0;
	if (level >= AA569_BL_MAX_LEVEL)
		return AA569_BL_NORMAL_MAX_DBV;

	idx = level / AA569_BL_LUT_STEP;
	rem = level % AA569_BL_LUT_STEP;
	lo = panel_aa569_bl_lut[idx];
	hi = panel_aa569_bl_lut[idx + 1];
	dbv = lo + (hi - lo) * rem / AA569_BL_LUT_STEP;

	return clamp_val(dbv, 1, AA569_BL_NORMAL_MAX_DBV);
}

static int panel_aa569_dsc_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct panel_aa569_dsc *ctx = mipi_dsi_get_drvdata(dsi);
	u16 dbv = panel_aa569_dsc_bl_to_dbv(backlight_get_brightness(bl));
	int ret;

	if (!ctx->panel.prepared)
		return 0;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, dbv);

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return ret;
}

static const struct backlight_ops panel_aa569_dsc_bl_ops = {
	.update_status = panel_aa569_dsc_bl_update_status,
};

static struct backlight_device *
panel_aa569_dsc_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
		.brightness = AA569_BL_DEFAULT_LEVEL,
		.max_brightness = AA569_BL_MAX_LEVEL,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &panel_aa569_dsc_bl_ops, &props);
}

static int panel_aa569_dsc_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct panel_aa569_dsc *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct panel_aa569_dsc, panel,
				   &panel_aa569_dsc_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio),
				     "Failed to get vddio regulator\n");

	ctx->vddr = devm_regulator_get(dev, "vddr");
	if (IS_ERR(ctx->vddr))
		return dev_err_probe(dev, PTR_ERR(ctx->vddr),
				     "Failed to get vddr regulator\n");

	ctx->vci = devm_regulator_get(dev, "vci");
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci),
				     "Failed to get vci regulator\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB101010;
	dsi->mode_flags = MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = panel_aa569_dsc_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	dsi->dsc = &ctx->dsc;

	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 2;
	ctx->dsc.slice_height = 22;
	ctx->dsc.slice_width = 720;
	WARN_ON(1440 % ctx->dsc.slice_width);
	ctx->dsc.slice_count = 1440 / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 10;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.convert_rgb = true;
	ctx->dsc.block_pred_enable = true;

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void panel_aa569_dsc_remove(struct mipi_dsi_device *dsi)
{
	struct panel_aa569_dsc *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id panel_aa569_dsc_of_match[] = {
	{ .compatible = "oneplus,dodge-aa569-dsc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, panel_aa569_dsc_of_match);

static struct mipi_dsi_driver panel_aa569_dsc_driver = {
	.probe = panel_aa569_dsc_probe,
	.remove = panel_aa569_dsc_remove,
	.driver = {
		.name = "panel-oneplus-dodge",
		.of_match_table = panel_aa569_dsc_of_match,
	},
};
module_mipi_dsi_driver(panel_aa569_dsc_driver);

MODULE_AUTHOR("xmogdemaybe <233852207+xmogdemaybe@users.noreply.github.com>");
MODULE_DESCRIPTION("DRM driver for OnePlus 13 AA569 P 3 A0019 DSC cmd panel");
MODULE_LICENSE("GPL");
