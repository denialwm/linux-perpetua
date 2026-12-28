// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi MIX Flip 2 (bixi) 42 02 0a AMOLED DSI command mode panels
 *
 * Covers both the 6.86" 1224x2912 inner foldable panel (prim, 4 lanes) and
 * the 4.01" 1208x1392 outer cover panel (sec, 2 lanes). Sequences are taken
 * from the stock Xiaomi device tree (bixi-v-oss / HyperOS OS4.0.4.0).
 */

#include <linux/backlight.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_edid.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <video/mipi_display.h>

#define BIXI_MIN_DBV		14
#define BIXI_MAX_BRIGHTNESS	16383
#define BIXI_DEFAULT_BRIGHTNESS	8192
/* Bounded attempts for the panel init/PPS sequence (power, DCS, PPS). */
#define BIXI_PANEL_INIT_ATTEMPTS	3

/* Delay (ms) before enabling backlight so the first clean frame reaches GRAM. */
#define BIXI_BL_DELAY_MS		450

enum bixi_panel_variant {
	BIXI_PANEL_PRIM,
	BIXI_PANEL_SEC,
	BIXI_PANEL_MAX,
};

struct bixi_panel_desc {
	enum bixi_panel_variant variant;
	const struct drm_display_mode *modes;
	unsigned int num_modes;
	const u8 *edid;
	size_t edid_len;
	const u8 *init_head;
	size_t init_head_len;
	const u8 *init_120;
	size_t init_120_len;
	const u8 *init_90;
	size_t init_90_len;
	const u8 *init_60;
	size_t init_60_len;
	const u8 *init_tail;
	size_t init_tail_len;
	const u8 *off_cmds;
	size_t off_cmds_len;
	u8 lanes;
	u16 width_mm;
	u16 height_mm;
	u16 slice_width;
	u16 slice_height;
	u16 slice_count;
	u8 dsc_minor;
	bool bl_lp_mode;
};

struct bixi_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_connector *connector;
	struct drm_dsc_config dsc;
	const struct bixi_panel_desc *desc;
	struct regulator *vddio;
	struct regulator *vddd;
	struct regulator *vci;
	struct gpio_desc *reset_gpio;
	struct delayed_work bl_work;
	/* Serializes DCS transfers and dcs_ready across panel lifecycle and debugfs */
	struct mutex dcs_lock;
	bool dcs_ready;
	u32 seq;
	u8 dcs_reg;
	u8 dcs_count;
	/* True once the first post-ABL cold power-off/on cycle has run. */
	bool boot_power_cycled;
	/* True once the post-first-frame backlight window has opened. */
	bool bl_ready;
};

static inline struct bixi_panel *to_bixi_panel(struct drm_panel *panel)
{
	return container_of(panel, struct bixi_panel, panel);
}

static const u8 bixi_prim_init_head[] = {
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0xdf,
	6, 0xb2, 0x00, 0x00, 0x00, 0x0f, 0x00,
	2, 0x6f, 0x02,
	2, 0xb2, 0x3f,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x2b,
	21, 0xb2, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x3f,
	21, 0xb2, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x53,
	21, 0xb2, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x67,
	11, 0xb2, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x34,
	21, 0xb3, 0x00, 0x0e, 0x00, 0x0f, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x48,
	21, 0xb3, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x5c,
	21, 0xb3, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x70,
	9, 0xb3, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x1c,
	17, 0xba, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x04, 0x01, 0x01,
		0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0x2c,
	17, 0xba, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x01, 0x01,
		0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0x3c,
	17, 0xba, 0x01, 0x01, 0x01, 0x01, 0x00, 0x03, 0x03, 0x00, 0x01, 0x01,
		0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0x4c,
	17, 0xba, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x0b, 0x00, 0x01, 0x01,
		0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0x5c,
	17, 0xba, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
		0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	2, 0x6f, 0x6c,
	9, 0xba, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0x74,
	17, 0xba, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x07, 0x0b, 0x77, 0xef,
		0x00, 0x01, 0x02, 0x05, 0x08, 0x0b,
	2, 0x6f, 0x84,
	17, 0xba, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
		0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	2, 0x6f, 0x94,
	17, 0xba, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0xa4,
	17, 0xba, 0x01, 0x01, 0x06, 0x01, 0x01, 0x01, 0x06, 0x00, 0x00, 0x01,
		0x14, 0x00, 0x00, 0x00, 0x16, 0x00,
	2, 0x6f, 0xb4,
	5, 0xba, 0x00, 0x55, 0x02, 0xc0,
	2, 0x6f, 0xb8,
	9, 0xba, 0x00, 0x00, 0x00, 0x00, 0x00, 0x11, 0x11, 0x01,
	2, 0x6f, 0xc0,
	9, 0xba, 0x00, 0x00, 0x00, 0x00, 0x00, 0x11, 0x11, 0x01,
	2, 0x6f, 0x6e,
	3, 0xd1, 0x03, 0x0c,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	3, 0xbe, 0x47, 0x45,
	2, 0x6f, 0x05,
	2, 0xbe, 0x28,
	2, 0x6f, 0x19,
	5, 0xbe, 0x10, 0x91, 0x00, 0xab,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x03,
	4, 0xc8, 0x01, 0x17, 0x50,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x22,
	2, 0xfe, 0x00,
	2, 0x55, 0x04,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x0b,
	2, 0xfd, 0x04,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x13,
	2, 0xf9, 0x00,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x2a,
	2, 0xf4, 0x08,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x15,
	3, 0xf8, 0x01, 0x8d,
	2, 0x6f, 0x16,
	3, 0xf4, 0x02, 0x74,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x47,
	2, 0xf2, 0x20,
	2, 0x6f, 0x05,
	2, 0xf8, 0x59,
	2, 0x6f, 0x21,
	2, 0xf8, 0x59,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x05,
	3, 0xfe, 0x3c, 0x3c,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x0a,
	6, 0xf6, 0x70, 0x70, 0x70, 0x70, 0x70,
	2, 0x17, 0x30,
	5, 0x2a, 0x00, 0x00, 0x04, 0xc7,
	5, 0x2b, 0x00, 0x00, 0x0b, 0x5f,
	2, 0x90, 0x03,
	2, 0x6f, 0x01,
	2, 0x90, 0x43,
	19, 0x91, 0xab, 0xa8, 0x00, 0x20, 0xc2, 0x00, 0x02, 0x32, 0x03, 0x47,
		0x00, 0x08, 0x03, 0x19, 0x02, 0xce, 0x10, 0xf0,
	2, 0x6f, 0x06,
	2, 0x6d, 0x00,
};

static const u8 bixi_prim_init_tail[] = {
	2, 0x2f, 0x30,
	2, 0x5f, 0x00,
	2, 0x35, 0x00,
	3, 0x51, 0x00, 0x00,
	2, 0x53, 0x20,
	2, 0x26, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0xd9,
	2, 0xba, 0x00,
	2, 0x5a, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	42, 0xc3, 0xdd, 0x06, 0x20, 0x11, 0xff, 0x00, 0x06, 0x20, 0x11, 0xff,
		0x00, 0x06, 0x29, 0x1f, 0x06, 0x51, 0x19, 0x06, 0x29, 0x1f,
		0x06, 0x51, 0x19, 0x06, 0x29, 0x1f, 0x06, 0x51, 0x19, 0x06,
		0x29, 0x1f, 0x06, 0x51, 0x19, 0x06, 0x29, 0x1f, 0x06, 0x51,
		0x19,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08,
	3, 0xc2, 0x22, 0x80,
	5, 0x67, 0x80, 0x40, 0x80, 0x80,
	2, 0xe0, 0x01,
	2, 0xe8, 0x11,
};

static const u8 bixi_prim_off_cmds[] = {
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x05,
	8, 0xbb, 0x56, 0x55, 0x55, 0x55, 0xa5, 0x3f, 0xdc,
	2, 0x6f, 0x23,
	8, 0xbb, 0x56, 0x55, 0x55, 0x55, 0xa5, 0x3f, 0xdc,
	2, 0x6f, 0x00,
	8, 0xc0, 0x56, 0x55, 0x55, 0x55, 0xa5, 0x3f, 0xdc,
	2, 0x6f, 0x1e,
	8, 0xc0, 0x56, 0x55, 0x55, 0x55, 0xa5, 0x3f, 0xdc,
};

static const u8 bixi_sec_init_head[] = {
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0xdf,
	6, 0xb2, 0x00, 0x00, 0x00, 0x0f, 0x00,
	2, 0x6f, 0x02,
	2, 0xb2, 0x3f,
	2, 0x6f, 0x2b,
	21, 0xb2, 0x00, 0x00, 0x00, 0x00, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x3f,
	21, 0xb2, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x53,
	21, 0xb2, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x67,
	11, 0xb2, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x34,
	21, 0xb3, 0x00, 0x0e, 0x00, 0x0f, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x48,
	21, 0xb3, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x5c,
	21, 0xb3, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
		0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	2, 0x6f, 0x70,
	9, 0xb3, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff, 0x3f, 0xff,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0xb0, 0x00,
	2, 0x6f, 0x17,
	11, 0xb0, 0x32, 0xac, 0x36, 0x00, 0x39, 0x55, 0x3c, 0xaa, 0x3f, 0xff,
	2, 0x6f, 0x25,
	13, 0xb0, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80,
		0x00, 0x80,
	2, 0x6f, 0x55,
	7, 0xb0, 0x00, 0x00, 0x10, 0x1e, 0x2b, 0x3b,
	2, 0x6f, 0x6f,
	7, 0xb0, 0x02, 0x5c, 0x04, 0xb8, 0x02, 0x5c,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08,
	2, 0xe0, 0x21,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08,
	2, 0xc2, 0x33,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04,
	2, 0xbb, 0xf3,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	3, 0xbe, 0x47, 0x45,
	2, 0x6f, 0x05,
	2, 0xbe, 0x28,
	2, 0x6f, 0x19,
	5, 0xbe, 0x10, 0x91, 0x00, 0xab,
	2, 0x6f, 0x0d,
	2, 0xd8, 0x42,
	2, 0x55, 0x04,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x47,
	2, 0xf2, 0x20,
	2, 0x6f, 0x05,
	2, 0xf8, 0x59,
	2, 0x6f, 0x21,
	2, 0xf8, 0x59,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x13,
	2, 0xf9, 0x00,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x2a,
	2, 0xf4, 0x08,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x82,
	2, 0x6f, 0x09,
	2, 0xf2, 0xff,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x06,
	3, 0xc5, 0x0a, 0x0a,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0xe5, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0xa2,
	6, 0xe7, 0xff, 0xff, 0xff, 0xff, 0xff,
	2, 0x6f, 0x01,
	2, 0xe7, 0x24,
	2, 0x6f, 0x02,
	2, 0xe7, 0x20,
	2, 0x6f, 0x07,
	2, 0xe7, 0x24,
	2, 0x6f, 0x0c,
	2, 0xe7, 0x18,
	2, 0x6f, 0x11,
	2, 0xe7, 0x0c,
	2, 0x6f, 0xb6,
	9, 0xe2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0xbe,
	17, 0xe2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0xce,
	9, 0xe2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0xd6,
	17, 0xe2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x02,
	2, 0xbe, 0x13,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x0a,
	6, 0xf6, 0x70, 0x70, 0x70, 0x70, 0x70,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x16,
	3, 0xf4, 0x02, 0x74,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x32,
	2, 0xf9, 0x00,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x0d,
	2, 0xfb, 0x80,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x05,
	3, 0xfe, 0x3c, 0x3c,
	2, 0x6f, 0x02,
	2, 0xf9, 0x04,
	2, 0x6f, 0x0c,
	2, 0xfd, 0x08,
	2, 0x6f, 0x10,
	2, 0xfb, 0x40,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x15,
	3, 0xf8, 0x01, 0x8d,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x80,
	2, 0x6f, 0x42,
	2, 0xf4, 0x00,
	2, 0x6f, 0x49,
	2, 0xf2, 0x10,
	2, 0x17, 0x30,
	2, 0x16, 0x01,
	5, 0x2a, 0x00, 0x00, 0x04, 0xb7,
	5, 0x2b, 0x00, 0x00, 0x05, 0x6f,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0xd9,
	2, 0xba, 0x04,
};

static const u8 bixi_sec_init_120[] = {
	2, 0x5a, 0x00,
	2, 0x6f, 0x03,
	3, 0x35, 0x00, 0x00,
	2, 0x2f, 0x00,
	2, 0x5f, 0x00,
	2, 0x35, 0x00,
	3, 0x51, 0x00, 0x00,
	2, 0x53, 0x20,
	3, 0x90, 0x03, 0x43,
	19, 0x91, 0xab, 0xa8, 0x00, 0x0c, 0xc2, 0x00, 0x02, 0x2f, 0x01, 0x30,
		0x00, 0x08, 0x08, 0xbb, 0x07, 0x8e, 0x10, 0xf0,
	2, 0x6f, 0x06,
	2, 0x6d, 0x04,
	2, 0x26, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	42, 0xc3, 0xdd, 0x06, 0x20, 0x13, 0xff, 0x00, 0x06, 0x20, 0x13, 0xff,
		0x00, 0x06, 0x2a, 0x22, 0x06, 0x41, 0x1b, 0x06, 0x2a, 0x22,
		0x06, 0x41, 0x1b, 0x06, 0x2a, 0x22, 0x06, 0x41, 0x1b, 0x06,
		0x2a, 0x22, 0x06, 0x41, 0x1b, 0x06, 0x2a, 0x22, 0x06, 0x41,
		0x1b,
};

static const u8 bixi_sec_init_60[] = {
	4, 0x8c, 0x02, 0x00, 0x11,
	2, 0x5a, 0x00,
	2, 0x2f, 0x30,
	2, 0x5a, 0x00,
	2, 0x6f, 0x03,
	3, 0x35, 0x00, 0x01,
	2, 0x6d, 0x00,
	2, 0x5f, 0x00,
	2, 0x35, 0x00,
	3, 0x51, 0x00, 0x00,
	2, 0x53, 0x20,
	3, 0x90, 0x03, 0x43,
	19, 0x91, 0xab, 0xa8, 0x00, 0x0c, 0xc2, 0x00, 0x02, 0x2f, 0x01, 0x30,
		0x00, 0x08, 0x08, 0xbb, 0x07, 0x8e, 0x10, 0xf0,
	2, 0x6f, 0x06,
	2, 0x6d, 0x04,
	2, 0x26, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	42, 0xc3, 0xdd, 0x06, 0x20, 0x13, 0xff, 0x00, 0x06, 0x20, 0x13, 0xff,
		0x00, 0x06, 0x2a, 0x22, 0x06, 0x41, 0x1b, 0x06, 0x2a, 0x22,
		0x06, 0x41, 0x1b, 0x06, 0x2a, 0x22, 0x06, 0x41, 0x1b, 0x06,
		0x2a, 0x22, 0x06, 0x41, 0x1b, 0x06, 0x2a, 0x22, 0x06, 0x41,
		0x1b,
};

static const u8 bixi_sec_off_cmds[] = {
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x05,
	7, 0xbb, 0x56, 0x55, 0x55, 0x55, 0xa5, 0x3f,
	2, 0x6f, 0x0b,
	24, 0xbb, 0xe6, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c,
		0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0xd8, 0xd8, 0x00, 0x00,
		0x5e, 0x5e, 0xe0,
	2, 0x6f, 0x23,
	7, 0xbb, 0x56, 0x55, 0x55, 0x55, 0xa5, 0x3f,
	2, 0x6f, 0x29,
	24, 0xbb, 0xe6, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c,
		0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0x9c, 0xd8, 0xd8, 0x00, 0x00,
		0x5e, 0x5e, 0xe0,
};

static void bixi_panel_send(struct mipi_dsi_multi_context *dsi_ctx,
			    const u8 *table, size_t size)
{
	size_t i;

	for (i = 0; i < size; i += 1 + table[i])
		mipi_dsi_dcs_write_buffer_multi(dsi_ctx, &table[i + 1], table[i]);
}

/* Enter LP mode and return the previous mode so the caller can restore it. */
static bool bixi_panel_lpm_enter(struct bixi_panel *ctx)
{
	bool was_lpm = !!(ctx->dsi->mode_flags & MIPI_DSI_MODE_LPM);

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	return was_lpm;
}

static void bixi_panel_lpm_exit(struct bixi_panel *ctx)
{
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
}

static void bixi_panel_lpm_restore(struct bixi_panel *ctx, bool was_lpm)
{
	if (was_lpm)
		ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	else
		bixi_panel_lpm_exit(ctx);
}

static int bixi_panel_vrefresh(struct bixi_panel *ctx)
{
	const struct drm_connector_state *conn_state;
	const struct drm_display_mode *mode;

	if (!ctx->connector)
		return 120;

	conn_state = ctx->connector->state;
	if (!conn_state || !conn_state->crtc || !conn_state->crtc->state)
		return 120;

	mode = &conn_state->crtc->state->mode;
	return drm_mode_vrefresh(mode);
}

static int bixi_panel_power_on(struct bixi_panel *ctx)
{
	int ret;

	ret = regulator_enable(ctx->vddio);
	if (ret)
		return ret;

	ret = regulator_enable(ctx->vddd);
	if (ret)
		goto err_vddio;
	usleep_range(1000, 1500);

	ret = regulator_enable(ctx->vci);
	if (ret)
		goto err_vddd;
	usleep_range(10000, 11000);

	/* Reset pulse (widened from stock 1/1/10 ms to avoid cold/warm -110 DMA timeouts). */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 12000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(40);

	return 0;

err_vddd:
	regulator_disable(ctx->vddd);
err_vddio:
	regulator_disable(ctx->vddio);
	return ret;
}

static void bixi_panel_power_off(struct bixi_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->vci);
	usleep_range(1000, 1500);
	regulator_disable(ctx->vddd);
	usleep_range(1000, 1500);
	regulator_disable(ctx->vddio);
	msleep(50);
}

/*
 * ABL can leave panel supplies powered after the splash: vreg_panel_vddd and
 * vreg_panel_sec_vddio are marked regulator-boot-on, while RPMh LDOs report
 * cached vreg->enabled == -EINVAL until first enabled. Take a balanced
 * consumer reference on each rail and run bixi_panel_power_off() once before
 * the first power-on so the DDIC always cold-starts instead of receiving only
 * a reset pulse while rails stay up.
 */
static void bixi_panel_cold_cycle_once(struct bixi_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	if (ctx->boot_power_cycled)
		return;
	ctx->boot_power_cycled = true;

	dev_dbg(dev, "cold power-cycling panel after bootloader handoff seq=%u\n",
		 ctx->seq);

	ret = regulator_enable(ctx->vddio);
	if (ret) {
		dev_warn(dev, "cold cycle vddio enable failed: %d\n", ret);
		return;
	}
	ret = regulator_enable(ctx->vddd);
	if (ret) {
		dev_warn(dev, "cold cycle vddd enable failed: %d\n", ret);
		regulator_disable(ctx->vddio);
		return;
	}
	ret = regulator_enable(ctx->vci);
	if (ret) {
		dev_warn(dev, "cold cycle vci enable failed: %d\n", ret);
		regulator_disable(ctx->vddd);
		regulator_disable(ctx->vddio);
		return;
	}

	bixi_panel_power_off(ctx);
}

static int bixi_panel_on(struct bixi_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	const struct bixi_panel_desc *desc = ctx->desc;
	int vrefresh = bixi_panel_vrefresh(ctx);

	bixi_panel_send(&dsi_ctx, desc->init_head, desc->init_head_len);
	if (vrefresh <= 65)
		bixi_panel_send(&dsi_ctx, desc->init_60, desc->init_60_len);
	else if (vrefresh <= 95 && desc->init_90)
		bixi_panel_send(&dsi_ctx, desc->init_90, desc->init_90_len);
	else
		bixi_panel_send(&dsi_ctx, desc->init_120, desc->init_120_len);

	if (desc->init_tail)
		bixi_panel_send(&dsi_ctx, desc->init_tail, desc->init_tail_len);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static ssize_t bixi_panel_dsi_transfer(struct bixi_panel *ctx, struct mipi_dsi_msg *msg)
{
	const struct mipi_dsi_host_ops *ops = ctx->dsi->host->ops;

	if (!ops || !ops->transfer)
		return -EOPNOTSUPP;

	return ops->transfer(ctx->dsi->host, msg);
}

/*
 * Write DCS 0x51 as a long write.  The stock panel sequences write 0x51 as a
 * DCS long write (0x39), and the cover panel takes it in LP mode.  A short
 * 0x15 write of the two brightness bytes is silently ignored by that panel,
 * leaving its DBV at the zero written during init and the screen dark.
 *
 * The LPM choice is per message, so this does not modify the shared
 * dsi->mode_flags (which would race with other callers of the DSI host).
 */
static u16 bixi_panel_level_to_dbv(u16 level)
{
	u64 num;
	const u32 den = (u32)BIXI_MAX_BRIGHTNESS * (u32)BIXI_MAX_BRIGHTNESS;

	if (!level)
		return 0;
	if (level >= BIXI_MAX_BRIGHTNESS)
		return BIXI_MAX_BRIGHTNESS;

	/*
	 * Map the perceptual 0..16383 backlight level onto the panel's linear
	 * 14-bit DBV range [14..16383] (2..3200 nit) via a quadratic curve so
	 * dark-room low levels reach the stock 2-3.5 nit floor smoothly and
	 * mid-slider values match normal 100-600 nit indoor use.
	 */
	num = (u64)level * level * (BIXI_MAX_BRIGHTNESS - BIXI_MIN_DBV);
	return BIXI_MIN_DBV + div_u64(num + den / 2, den);
}

static int bixi_panel_write_brightness(struct bixi_panel *ctx, u16 brightness, bool lpm)
{
	u16 dbv = bixi_panel_level_to_dbv(brightness);
	u8 buf[3] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, dbv >> 8, dbv & 0xff };
	struct mipi_dsi_msg msg = {
		.channel = ctx->dsi->channel,
		.type = MIPI_DSI_DCS_LONG_WRITE,
		.flags = lpm ? MIPI_DSI_MSG_USE_LPM : 0,
		.tx_len = sizeof(buf),
		.tx_buf = buf,
	};
	ssize_t ret;

	ret = bixi_panel_dsi_transfer(ctx, &msg);
	return ret < 0 ? ret : 0;
}

static int bixi_panel_set_brightness(struct bixi_panel *ctx, u16 brightness)
{
	return bixi_panel_write_brightness(ctx, brightness, ctx->desc->bl_lp_mode);
}

static int bixi_panel_prepare_once(struct bixi_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	bixi_panel_cold_cycle_once(ctx);

	ret = bixi_panel_power_on(ctx);
	if (ret)
		return ret;

	bixi_panel_lpm_enter(ctx);

	ret = bixi_panel_on(ctx);
	if (ret)
		goto err_power;

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
	if (ret)
		goto err_power;
	/*
	 * The vendor init sequence carries decoder writes (0x91) that do not
	 * match the stream; the PPS above replaces them right after Exit Sleep
	 * and before Display On so the decoder latches the real DSC parameters
	 * before the panel turns on or receives its first frame.
	 */
	msleep(30);

	/*
	 * Explicitly latch DBV = 0 before Display On so neither panel can
	 * briefly illuminate uninitialised GRAM on wake/unfold before the
	 * first clean frame is committed (stock delay_until_first_frame).
	 */
	ret = bixi_panel_write_brightness(ctx, 0, true);
	if (ret)
		goto err_power;

	ret = mipi_dsi_dcs_set_display_on(ctx->dsi);
	if (ret)
		goto err_power;

	dev_dbg(dev, "prepare done seq=%u (bl deferred until first frame)\n",
		ctx->seq);

	bixi_panel_lpm_exit(ctx);

	return 0;

err_power:
	/* Always leave the link in HS mode and the panel powered down on failure. */
	bixi_panel_lpm_exit(ctx);
	bixi_panel_power_off(ctx);
	return ret;
}

static int bixi_panel_prepare(struct drm_panel *panel)
{
	struct bixi_panel *ctx = to_bixi_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	int attempt, ret;

	WRITE_ONCE(ctx->bl_ready, false);
	ctx->seq++;
	dev_dbg(dev, "prepare enter seq=%u\n", ctx->seq);

	for (attempt = 1; attempt <= BIXI_PANEL_INIT_ATTEMPTS; attempt++) {
		ret = bixi_panel_prepare_once(ctx);
		if (!ret) {
			mutex_lock(&ctx->dcs_lock);
			ctx->dcs_ready = true;
			mutex_unlock(&ctx->dcs_lock);
			return 0;
		}

		dev_warn(dev, "panel init attempt %d/%d failed: %d\n",
			 attempt, BIXI_PANEL_INIT_ATTEMPTS, ret);
		/*
		 * Keep the existing off window: power_off() already sleeps 50 ms
		 * after discharging the rails, and the old single retry waited
		 * another 50 ms before powering back on.
		 */
		if (attempt < BIXI_PANEL_INIT_ATTEMPTS)
			msleep(50);
	}

	dev_err(dev, "failed to initialise panel after %d attempts: %d\n",
		BIXI_PANEL_INIT_ATTEMPTS, ret);
	return ret;
}

static void bixi_panel_bl_work(struct work_struct *work)
{
	struct bixi_panel *ctx = container_of(to_delayed_work(work),
					      struct bixi_panel, bl_work);
	struct backlight_device *bl = ctx->panel.backlight;
	int ret;

	if (!ctx->panel.prepared || !ctx->panel.enabled || !bl)
		return;

	/*
	 * Stock o8_42_02_0a sets qcom,bl-update-flag = delay_until_first_frame.
	 * Delegate to backlight_update_status() so bl->update_lock serializes
	 * against sysfs updates and respects an explicit brightness of 0.
	 * Avoid LP-mode BTA reads on wake: they interrupt active HS DSC commits.
	 */
	WRITE_ONCE(ctx->bl_ready, true);
	ret = backlight_update_status(bl);
	dev_dbg(&ctx->dsi->dev, "bl delayed seq=%u ret=%d\n", ctx->seq, ret);
}

static int bixi_panel_enable(struct drm_panel *panel)
{
	struct bixi_panel *ctx = to_bixi_panel(panel);

	/*
	 * drm_panel_prepare() is void and leaves panel->prepared false when
	 * the panel failed to initialise.  Do not send DCS writes or enable
	 * the backlight in that state; returning an error also makes
	 * drm_panel_enable() skip backlight_enable().
	 */
	if (!ctx->panel.prepared) {
		dev_err(&ctx->dsi->dev, "enable seq=%u refused: panel not prepared\n",
			ctx->seq);
		return -EIO;
	}

	/*
	 * Match stock qcom,bl-update-flag = "delay_until_first_frame": keep
	 * DBV at 0 during atomic_enable and defer enabling the backlight for
	 * BIXI_BL_DELAY_MS so the first clean frame reaches GRAM without flicker.
	 */
	WRITE_ONCE(ctx->bl_ready, false);
	if (ctx->panel.backlight) {
		mod_delayed_work(system_dfl_wq, &ctx->bl_work,
				 msecs_to_jiffies(BIXI_BL_DELAY_MS));
		dev_dbg(&ctx->dsi->dev, "enable seq=%u (bl delay=%ums)\n",
			ctx->seq, BIXI_BL_DELAY_MS);
	}
	return 0;
}

static int bixi_panel_disable(struct drm_panel *panel)
{
	struct bixi_panel *ctx = to_bixi_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	bool was_lpm;

	WRITE_ONCE(ctx->bl_ready, false);
	cancel_delayed_work_sync(&ctx->bl_work);
	WRITE_ONCE(ctx->bl_ready, false);
	mutex_lock(&ctx->dcs_lock);
	ctx->dcs_ready = false;
	/* Stock o8_42_02_0a prim/sec off-command-state is dsi_lp_mode. */
	was_lpm = bixi_panel_lpm_enter(ctx);
	dev_dbg(&ctx->dsi->dev, "disable enter seq=%u\n", ctx->seq);
	bixi_panel_send(&dsi_ctx, ctx->desc->off_cmds, ctx->desc->off_cmds_len);
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	/* Restore the caller's link mode instead of leaking LPM into the next enable. */
	bixi_panel_lpm_restore(ctx, was_lpm);
	mutex_unlock(&ctx->dcs_lock);
	dev_dbg(&ctx->dsi->dev, "disable exit seq=%u err=%d\n", ctx->seq, dsi_ctx.accum_err);

	/*
	 * drm_panel_disable() keeps panel->enabled set when ->disable() returns
	 * an error, which makes the next drm_panel_enable() a no-op.  The panel
	 * is powered down by unprepare anyway, so log the failure and report
	 * success to keep the core lifecycle state consistent.
	 */
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "disable seq=%u off commands failed: %d\n",
			ctx->seq, dsi_ctx.accum_err);
	return 0;
}

static int bixi_panel_unprepare(struct drm_panel *panel)
{
	struct bixi_panel *ctx = to_bixi_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	bool was_lpm;

	WRITE_ONCE(ctx->bl_ready, false);
	cancel_delayed_work_sync(&ctx->bl_work);
	mutex_lock(&ctx->dcs_lock);
	ctx->dcs_ready = false;
	was_lpm = bixi_panel_lpm_enter(ctx);
	dev_dbg(&ctx->dsi->dev, "unprepare enter seq=%u\n", ctx->seq);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "failed to enter sleep mode: %d\n",
			dsi_ctx.accum_err);

	bixi_panel_lpm_restore(ctx, was_lpm);
	mutex_unlock(&ctx->dcs_lock);
	bixi_panel_power_off(ctx);
	dev_dbg(&ctx->dsi->dev, "unprepare exit seq=%u\n", ctx->seq);
	return 0;
}

#define BIXI_PRIM_HTOTAL (1224 + 42 + 16 + 16)
#define BIXI_PRIM_VTOTAL_120 (2912 + 73 + 4 + 63)
#define BIXI_PRIM_VTOTAL_90 ((4 * BIXI_PRIM_VTOTAL_120 + 1) / 3)

static const struct drm_display_mode bixi_prim_modes[] = {
	{
		.clock = BIXI_PRIM_HTOTAL * BIXI_PRIM_VTOTAL_120 * 120 / 1000,
		.hdisplay = 1224,
		.hsync_start = 1224 + 42,
		.hsync_end = 1224 + 42 + 16,
		.htotal = BIXI_PRIM_HTOTAL,
		.vdisplay = 2912,
		.vsync_start = 2912 + 73,
		.vsync_end = 2912 + 73 + 4,
		.vtotal = BIXI_PRIM_VTOTAL_120,
		.width_mm = 68,
		.height_mm = 161,
		.type = DRM_MODE_TYPE_DRIVER,
	},
	{
		.clock = BIXI_PRIM_HTOTAL * BIXI_PRIM_VTOTAL_120 * 120 / 1000,
		.hdisplay = 1224,
		.hsync_start = 1224 + 42,
		.hsync_end = 1224 + 42 + 16,
		.htotal = BIXI_PRIM_HTOTAL,
		.vdisplay = 2912,
		.vsync_start = BIXI_PRIM_VTOTAL_90 - 4 - 63,
		.vsync_end = BIXI_PRIM_VTOTAL_90 - 63,
		.vtotal = BIXI_PRIM_VTOTAL_90,
		.width_mm = 68,
		.height_mm = 161,
		.type = DRM_MODE_TYPE_DRIVER,
	},
	{
		.clock = BIXI_PRIM_HTOTAL * BIXI_PRIM_VTOTAL_120 * 120 / 1000,
		.hdisplay = 1224,
		.hsync_start = 1224 + 42,
		.hsync_end = 1224 + 42 + 16,
		.htotal = BIXI_PRIM_HTOTAL,
		.vdisplay = 2912,
		.vsync_start = 2 * BIXI_PRIM_VTOTAL_120 - 4 - 63,
		.vsync_end = 2 * BIXI_PRIM_VTOTAL_120 - 63,
		.vtotal = 2 * BIXI_PRIM_VTOTAL_120,
		.width_mm = 68,
		.height_mm = 161,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

#define BIXI_SEC_HTOTAL (1208 + 14 + 8 + 8)
#define BIXI_SEC_VTOTAL_120 (1392 + 32 + 2 + 310)

static const struct drm_display_mode bixi_sec_modes[] = {
	{
		.clock = BIXI_SEC_HTOTAL * BIXI_SEC_VTOTAL_120 * 120 / 1000,
		.hdisplay = 1208,
		.hsync_start = 1208 + 14,
		.hsync_end = 1208 + 14 + 8,
		.htotal = BIXI_SEC_HTOTAL,
		.vdisplay = 1392,
		.vsync_start = 1392 + 32,
		.vsync_end = 1392 + 32 + 2,
		.vtotal = BIXI_SEC_VTOTAL_120,
		.width_mm = 67,
		.height_mm = 77,
		.type = DRM_MODE_TYPE_DRIVER,
	},
	{
		.clock = BIXI_SEC_HTOTAL * BIXI_SEC_VTOTAL_120 * 120 / 1000,
		.hdisplay = 1208,
		.hsync_start = 1208 + 14,
		.hsync_end = 1208 + 14 + 8,
		.htotal = BIXI_SEC_HTOTAL,
		.vdisplay = 1392,
		.vsync_start = 2 * BIXI_SEC_VTOTAL_120 - 2 - 310,
		.vsync_end = 2 * BIXI_SEC_VTOTAL_120 - 310,
		.vtotal = 2 * BIXI_SEC_VTOTAL_120,
		.width_mm = 67,
		.height_mm = 77,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static const u8 bixi_prim_rate_120[] = { 2, 0x6d, 0x00 };
static const u8 bixi_prim_rate_90[] = { 2, 0x6d, 0x0a };
static const u8 bixi_prim_rate_60[] = { 2, 0x6d, 0x01 };

/*
 * Standard 128-byte VESA EDID 1.4 descriptors carrying measured native OLED
 * chromaticities (R 0.681/0.318, G 0.234/0.724, B 0.139/0.044, W 0.302/0.314)
 * and stable per-panel identities (XMI/BIXI-PRIM/1, XMI/BIXI-SEC/2) without
 * DTDs, so DRM exposes connector EDID for gamut correction and ICC profiles
 * while leaving all DSI timings driven strictly by bixi_{prim,sec}_modes.
 */
static const u8 bixi_prim_edid[128] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
	0x61, 0xa9, 0x01, 0x08, 0x01, 0x00, 0x00, 0x00,
	0x17, 0x23, 0x01, 0x04, 0xb0, 0x07, 0x10, 0x78,
	0x00, 0xa1, 0x9a, 0xae, 0x51, 0x3c, 0xb9, 0x23,
	0x0b, 0x4d, 0x50, 0x00, 0x00, 0x00, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00,
	0x00, 0xfc, 0x00, 0x42, 0x49, 0x58, 0x49, 0x2d,
	0x50, 0x52, 0x49, 0x4d, 0x0a, 0x20, 0x20, 0x20,
	0x00, 0x00, 0x00, 0xff, 0x00, 0x31, 0x0a, 0x20,
	0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20,
	0x20, 0x20, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xb9,
};

static const u8 bixi_sec_edid[128] = {
	0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00,
	0x61, 0xa9, 0x02, 0x08, 0x02, 0x00, 0x00, 0x00,
	0x17, 0x23, 0x01, 0x04, 0xb0, 0x07, 0x08, 0x78,
	0x00, 0xa1, 0x9a, 0xae, 0x51, 0x3c, 0xb9, 0x23,
	0x0b, 0x4d, 0x50, 0x00, 0x00, 0x00, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
	0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00,
	0x00, 0xfc, 0x00, 0x42, 0x49, 0x58, 0x49, 0x2d,
	0x53, 0x45, 0x43, 0x0a, 0x20, 0x20, 0x20, 0x20,
	0x00, 0x00, 0x00, 0xff, 0x00, 0x32, 0x0a, 0x20,
	0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20, 0x20,
	0x20, 0x20, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfb,
};

static const struct bixi_panel_desc bixi_prim_desc = {
	.variant = BIXI_PANEL_PRIM,
	.modes = bixi_prim_modes,
	.num_modes = ARRAY_SIZE(bixi_prim_modes),
	.edid = bixi_prim_edid,
	.edid_len = sizeof(bixi_prim_edid),
	.init_head = bixi_prim_init_head,
	.init_head_len = sizeof(bixi_prim_init_head),
	.init_120 = bixi_prim_rate_120,
	.init_120_len = sizeof(bixi_prim_rate_120),
	.init_90 = bixi_prim_rate_90,
	.init_90_len = sizeof(bixi_prim_rate_90),
	.init_60 = bixi_prim_rate_60,
	.init_60_len = sizeof(bixi_prim_rate_60),
	.init_tail = bixi_prim_init_tail,
	.init_tail_len = sizeof(bixi_prim_init_tail),
	.off_cmds = bixi_prim_off_cmds,
	.off_cmds_len = sizeof(bixi_prim_off_cmds),
	.lanes = 4,
	.width_mm = 68,
	.height_mm = 161,
	.slice_width = 612,
	.slice_height = 32,
	.slice_count = 2,
	.dsc_minor = 1,
};

static const struct bixi_panel_desc bixi_sec_desc = {
	.variant = BIXI_PANEL_SEC,
	.modes = bixi_sec_modes,
	.num_modes = ARRAY_SIZE(bixi_sec_modes),
	.edid = bixi_sec_edid,
	.edid_len = sizeof(bixi_sec_edid),
	.init_head = bixi_sec_init_head,
	.init_head_len = sizeof(bixi_sec_init_head),
	.init_120 = bixi_sec_init_120,
	.init_120_len = sizeof(bixi_sec_init_120),
	.init_60 = bixi_sec_init_60,
	.init_60_len = sizeof(bixi_sec_init_60),
	.off_cmds = bixi_sec_off_cmds,
	.off_cmds_len = sizeof(bixi_sec_off_cmds),
	.lanes = 2,
	.width_mm = 67,
	.height_mm = 77,
	.slice_width = 604,
	.slice_height = 12,
	.slice_count = 2,
	/*
	 * The cover panel follows the stock DSC 1.2 rate-control set.  Its
	 * 12-line slices still select first_line_bpg_offset=12, so only the
	 * RC parameters change from the inner panel's 1.1 set.
	 */
	.dsc_minor = 2,
	/* Stock o8_42_02_0a_sec sets qcom,bl-dsc-cmd-state = "dsi_lp_mode". */
	.bl_lp_mode = true,
};

static int bixi_panel_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct bixi_panel *ctx = to_bixi_panel(panel);
	struct drm_display_mode *mode;
	unsigned int i;

	ctx->connector = connector;

	if (ctx->desc->edid && ctx->desc->edid_len) {
		const struct drm_edid *drm_edid;

		drm_edid = drm_edid_alloc(ctx->desc->edid, ctx->desc->edid_len);
		if (drm_edid) {
			drm_edid_connector_update(connector, drm_edid);
			drm_edid_free(drm_edid);
		}
	}

	for (i = 0; i < ctx->desc->num_modes; i++) {
		mode = drm_mode_duplicate(connector->dev, &ctx->desc->modes[i]);
		if (!mode)
			return -ENOMEM;

		if (i == 0)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = ctx->desc->width_mm;
	connector->display_info.height_mm = ctx->desc->height_mm;

	return ctx->desc->num_modes;
}

static ssize_t bixi_panel_dcs_write(struct file *file, const char __user *ubuf,
				    size_t len, loff_t *ppos)
{
	struct bixi_panel *ctx = file->private_data;
	unsigned int reg, count;
	char buf[64], *p, *tok;
	u8 data[16];
	ssize_t ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (buf[0] == 'w') {
		count = 0;
		p = buf + 1;
		while ((tok = strsep(&p, " \t\n")) != NULL) {
			if (!*tok)
				continue;
			if (count == ARRAY_SIZE(data) || kstrtou8(tok, 16, &data[count]))
				return -EINVAL;
			count++;
		}
		if (!count)
			return -EINVAL;

		mutex_lock(&ctx->dcs_lock);
		if (!ctx->dcs_ready)
			ret = -EIO;
		else
			ret = mipi_dsi_dcs_write_buffer(ctx->dsi, data, count);
		mutex_unlock(&ctx->dcs_lock);
		return ret < 0 ? ret : len;
	}

	if (sscanf(buf, "%x %u", &reg, &count) != 2 || reg > 0xff ||
	    !count || count > 16)
		return -EINVAL;

	mutex_lock(&ctx->dcs_lock);
	ctx->dcs_reg = reg;
	ctx->dcs_count = count;
	mutex_unlock(&ctx->dcs_lock);
	return len;
}

static ssize_t bixi_panel_dcs_read(struct file *file, char __user *ubuf,
				   size_t len, loff_t *ppos)
{
	struct bixi_panel *ctx = file->private_data;
	char out[16 * 3 + 1];
	u8 data[16];
	ssize_t ret;
	int i, n = 0;

	if (*ppos)
		return 0;

	mutex_lock(&ctx->dcs_lock);
	if (!ctx->dcs_ready)
		ret = -EIO;
	else
		ret = mipi_dsi_dcs_read(ctx->dsi, ctx->dcs_reg, data,
					ctx->dcs_count);
	mutex_unlock(&ctx->dcs_lock);
	if (ret < 0)
		return ret;

	for (i = 0; i < ret; i++)
		n += scnprintf(out + n, sizeof(out) - n, "%02x%c", data[i],
			       i + 1 < ret ? ' ' : '\n');

	return simple_read_from_buffer(ubuf, len, ppos, out, n);
}

static const struct file_operations bixi_panel_dcs_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = bixi_panel_dcs_read,
	.write = bixi_panel_dcs_write,
};

static void bixi_panel_debugfs_init(struct drm_panel *panel, struct dentry *root)
{
	struct bixi_panel *ctx = to_bixi_panel(panel);

	ctx->dcs_reg = MIPI_DCS_GET_POWER_MODE;
	ctx->dcs_count = 1;
	debugfs_create_file("dcs", 0600, root, ctx, &bixi_panel_dcs_fops);
}

static const struct drm_panel_funcs bixi_panel_funcs = {
	.prepare = bixi_panel_prepare,
	.enable = bixi_panel_enable,
	.disable = bixi_panel_disable,
	.unprepare = bixi_panel_unprepare,
	.get_modes = bixi_panel_get_modes,
	.debugfs_init = bixi_panel_debugfs_init,
};

static int bixi_panel_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct bixi_panel *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	if (!ctx->panel.prepared)
		return 0;
	if (!READ_ONCE(ctx->bl_ready) && brightness > 0) {
		dev_dbg(&dsi->dev, "bl update=%u deferred until first frame\n",
			brightness);
		return 0;
	}

	dev_dbg(&dsi->dev, "bl update=%u (prop=%u power=%u prepared=%d)\n",
		brightness, bl->props.brightness, bl->props.power,
		ctx->panel.prepared);

	ret = bixi_panel_set_brightness(ctx, brightness);
	if (ret < 0)
		dev_err(&dsi->dev, "bl update=%u failed: %d\n", brightness, ret);

	return ret;
}

static const struct backlight_ops bixi_panel_bl_ops = {
	.update_status = bixi_panel_bl_update_status,
};

static struct backlight_device *
bixi_panel_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
		.brightness = BIXI_DEFAULT_BRIGHTNESS,
		.max_brightness = BIXI_MAX_BRIGHTNESS,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &bixi_panel_bl_ops, &props);
}

static void bixi_panel_cancel_bl_work(void *data)
{
	struct bixi_panel *ctx = data;

	WRITE_ONCE(ctx->bl_ready, false);
	cancel_delayed_work_sync(&ctx->bl_work);
}

static int bixi_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct bixi_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct bixi_panel, panel,
				   &bixi_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->desc = of_device_get_match_data(dev);
	if (!ctx->desc || ctx->desc->variant >= BIXI_PANEL_MAX)
		return -ENODEV;

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio), "failed to get vddio\n");
	ctx->vddd = devm_regulator_get(dev, "vddd");
	if (IS_ERR(ctx->vddd))
		return dev_err_probe(dev, PTR_ERR(ctx->vddd), "failed to get vddd\n");
	ctx->vci = devm_regulator_get(dev, "vci");
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci), "failed to get vci\n");

	/*
	 * Request the reset line as an output, deasserted (active low).
	 * GPIOD_ASIS leaves the direction to the bootloader; after a forced
	 * reboot or a warm resume the pin can be left as an input, so the
	 * reset pulses in power_on never reach the panel and its first DCS
	 * commands time out (-110).
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = ctx->desc->lanes;
	dsi->format = MIPI_DSI_FMT_RGB101010;
	dsi->mode_flags = MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	mutex_init(&ctx->dcs_lock);
	INIT_DELAYED_WORK(&ctx->bl_work, bixi_panel_bl_work);
	ret = devm_add_action_or_reset(dev, bixi_panel_cancel_bl_work, ctx);
	if (ret)
		return ret;

	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = bixi_panel_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to create backlight\n");

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	/*
	 * Stock DT lists DSC 1.2 for both panels.  The inner panel's 0x91
	 * vendor PPS matches DSC 1.1 (first_line_bpg_offset=12, nfl=0x0319/
	 * slice=0x02ce), and 1.2 there selects first_line_bpg_offset=14
	 * (nfl=0x039d), which shows magenta striped decode corruption.  The
	 * outer panel's 12-line slices keep first_line_bpg_offset=12 under
	 * 1.2 (nfl=0x08bb/slice=0x078e), and its decoder needs the 1.2 RC
	 * parameter set; 1.1 leaves it with magenta stripes.
	 */
	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = ctx->desc->dsc_minor;
	ctx->dsc.slice_height = ctx->desc->slice_height;
	ctx->dsc.slice_width = ctx->desc->slice_width;
	ctx->dsc.slice_count = ctx->desc->slice_count;
	ctx->dsc.bits_per_component = 10;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");

	return 0;
}

static const struct of_device_id bixi_panel_of_match[] = {
	{ .compatible = "xiaomi,bixi-prim-42-02-0a", .data = &bixi_prim_desc },
	{ .compatible = "xiaomi,bixi-sec-42-02-0a", .data = &bixi_sec_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, bixi_panel_of_match);

static struct mipi_dsi_driver bixi_panel_driver = {
	.probe = bixi_panel_probe,
	.driver = {
		.name = "panel-xiaomi-bixi",
		.of_match_table = bixi_panel_of_match,
	},
};
module_mipi_dsi_driver(bixi_panel_driver);

MODULE_AUTHOR("Akenari <72849881+Akenari011@users.noreply.github.com>");
MODULE_DESCRIPTION("Panel driver for Xiaomi MIX Flip 2 inner and cover AMOLED panels");
MODULE_LICENSE("GPL");
