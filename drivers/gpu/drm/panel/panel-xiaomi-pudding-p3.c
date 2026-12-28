// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi's P3 42 02 0a AMOLED DSI panel in the Xiaomi 17 (pudding):
 * 1220x2656, video mode, DSC at 10 bits per component, on a Novatek
 * controller.
 *
 * The tables are the vendor's power-on and power-off sequences for its
 * first 120 Hz timing, command for command except where noted; each entry
 * is the payload length followed by the DCS payload. The vendor sends
 * exit-sleep and display-on between them.
 */

#include <linux/backlight.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

/* The vendor's normal range; levels above it are its high brightness mode. */
#define PUDDING_P3_BRIGHTNESS_MAX	0x17fe
/* Near the vendor's power-on level, and the same in either byte order. */
#define PUDDING_P3_BRIGHTNESS_DEFAULT	0x0404

/*
 * Always-on display, set by the compositor while its lock screen shows the
 * always-on picture. Blanking then sends the vendor's Video Hybrid Mode
 * sticky-still command so the panel latches the incoming video frame into
 * its internal GRAM and keeps self-refreshing it (stepping down via its
 * init tables to 1 Hz) after the host stops the video stream and powers
 * the DSI link down. A minute-tick unblank exits sticky-still before video
 * resumes so the panel scans the new frame, while keeping touch followers
 * suppressed in their screen-off state; blanking again latches the updated
 * frame back into GRAM. Clearing ambient ends the always-on session (at
 * once on a lit panel, or at the next wake) and wakes followers. Backlight
 * blanking writes are ignored while entering or holding ambient mode so
 * the faded AOD brightness stays undisturbed.
 */
static bool ambient;
static int pudding_p3_set_ambient(const char *val, const struct kernel_param *kp);
static const struct kernel_param_ops pudding_p3_ambient_ops = {
	.set = pudding_p3_set_ambient,
	.get = param_get_bool,
};
module_param_cb(ambient, &pudding_p3_ambient_ops, &ambient, 0644);
MODULE_PARM_DESC(ambient, "Blank into self-refresh, keeping the last frame lit");

/*
 * Sticky-still takes effect at a frame boundary and copies the incoming
 * video frame into DDIC GRAM: keep frames streaming this long before the
 * encoder stops (150 ms covers 4+ frames even when VRR/AVR is at 30 Hz).
 */
static uint idle_settle_ms = 150;
module_param(idle_settle_ms, uint, 0644);
MODULE_PARM_DESC(idle_settle_ms, "Frames kept coming after sticky-still on, in ms");

struct pudding_p3 {
	struct drm_panel panel;
	const struct drm_edid *drm_edid;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pmic_reset_gpio;
	struct regulator *vddio;
	struct regulator *vddd;
	struct regulator *vci;
	/* Guards the state below against the ambient parameter and backlight. */
	struct mutex lock;
	/* Kept powered across blank; lit; AOD session; DDIC in sticky-still; shutdown. */
	bool retained, enabled, idle, still, shutting_down;
	/* The DCS read the debugfs "dcs" file makes. */
	u8 dcs_reg;
	u8 dcs_count;
};

/* The one panel, for the ambient parameter. */
static struct pudding_p3 *pudding_p3_panel;

static inline struct pudding_p3 *to_pudding_p3(struct drm_panel *panel)
{
	return container_of(panel, struct pudding_p3, panel);
}

/* Up to exit-sleep. */
static const u8 pudding_p3_init[] = {
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08,
	2, 0xbf, 0x21,
	2, 0x6f, 0xb7,
	2, 0xbf, 0x11,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x49,
	6, 0xb9, 0x01, 0x22, 0x00, 0xee, 0xee,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	5, 0xb2, 0x00, 0x00, 0xff, 0x03,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x23,
	4, 0xd9, 0xcb, 0x49, 0x13,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x21,
	9, 0xb2, 0x00, 0x28, 0x00, 0x28, 0x00, 0x3c, 0x00, 0x28,
	2, 0x6f, 0x75,
	9, 0xb2, 0x00, 0x28, 0x00, 0x28, 0x00, 0x3c, 0x00, 0x28,
	2, 0x6f, 0x71,
	3, 0xb2, 0x00, 0x28,
	2, 0x6f, 0x51,
	2, 0xd5, 0x02,
	2, 0x6f, 0x54,
	2, 0xd5, 0x1f,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x16,
	5, 0xc6, 0x87, 0x22, 0x2c, 0x2c,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0xc7, 0x44,
	2, 0x6f, 0x31,
	3, 0xc0, 0x00, 0x20,
	2, 0x6f, 0x06,
	3, 0xc7, 0x60, 0x60,
	2, 0x6f, 0x08,
	3, 0xc7, 0x66, 0x26,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04,
	2, 0xc0, 0x20,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x20,
	2, 0xb2, 0x03,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0xf0,
	2, 0xc0, 0xf1,
	2, 0x6f, 0xf1,
	3, 0xc0, 0x12, 0x12,
	2, 0x6f, 0xf4,
	3, 0xc0, 0x12, 0x12,
	2, 0x6f, 0x01,
	4, 0xce, 0x00, 0x00, 0x00,
	2, 0x6f, 0x94,
	4, 0xe2, 0x00, 0x11, 0x00,
	2, 0x6f, 0x24,
	19, 0xe5, 0x42, 0x8c, 0x94, 0x90, 0x92, 0x07, 0x42, 0x8c, 0x94, 0x90, 0x92,
		0x07, 0x42, 0x8c, 0x94, 0x90, 0x92, 0x07,
	2, 0x6f, 0xa7,
	2, 0xe7, 0xc0,
	2, 0x6f, 0xda,
	3, 0xe7, 0x00, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0xe3,
	24, 0xe5, 0xff, 0xff, 0xff, 0xff, 0x9b, 0x9b, 0x61, 0x61, 0x4d, 0x4d, 0x3a,
		0x3a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x78,
	24, 0xb0, 0x11, 0x00, 0x2a, 0x00, 0xc2, 0x01, 0xda, 0x03, 0x7c, 0x05, 0xb1,
		0x08, 0x80, 0x0b, 0xee, 0x0f, 0xff, 0x05, 0x55, 0x05, 0x56, 0x05, 0x55,
	2, 0x6f, 0x6f,
	7, 0xb0, 0x02, 0x62, 0x04, 0xc4, 0x02, 0x62,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08,
	23, 0xc1, 0x9c, 0xff, 0xcc, 0xff, 0xff, 0xcc, 0xff, 0xff, 0xcc, 0xff, 0xff,
		0xdc, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0x7f, 0xff, 0x0e, 0xff,
	2, 0x6f, 0x1d,
	7, 0xc1, 0x00, 0xff, 0xff, 0x4f, 0x00, 0xff,
	2, 0x6f, 0x23,
	21, 0xc1, 0x0c, 0xff, 0xcc, 0xff, 0xff, 0xcc, 0xff, 0xff, 0xcc, 0xff, 0xff,
		0xdc, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xcf, 0x7f, 0x67,
	2, 0x6f, 0x37,
	21, 0xc1, 0x0c, 0xff, 0xcc, 0xff, 0xff, 0xcc, 0xff, 0xff, 0xcc, 0xff, 0xff,
		0xdc, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0x7f, 0xff,
	2, 0x6f, 0x4b,
	21, 0xc1, 0x0c, 0xff, 0xcc, 0xff, 0xff, 0xcc, 0xff, 0xff, 0xcc, 0xff, 0xff,
		0xdc, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xcf, 0x7f, 0x67,
	45, 0xba, 0x00, 0x07, 0x00, 0x26, 0x00, 0x26, 0x00, 0x64, 0x00, 0x64, 0x00,
		0xac, 0x00, 0xac, 0x01, 0x26, 0x01, 0x26, 0x02, 0x5f, 0x02, 0x5f, 0x02,
		0x60, 0x02, 0x60, 0x07, 0xfb, 0x07, 0xfb, 0x17, 0xfe, 0x17, 0xfe, 0x1f,
		0xff, 0x1f, 0xff, 0x34, 0xbc, 0x34, 0xbc, 0x3f, 0xfe,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	3, 0xbe, 0x47, 0x45,
	2, 0x6f, 0x05,
	2, 0xbe, 0x00,
	2, 0x6f, 0x19,
	5, 0xbe, 0x10, 0x0a, 0x00, 0x9c,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x03,
	2, 0xc7, 0xc7,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x0f,
	2, 0xfd, 0x80,
	5, 0x2a, 0x00, 0x00, 0x04, 0xc3,
	5, 0x2b, 0x00, 0x00, 0x0a, 0x5f,
	2, 0x90, 0x03,
	2, 0x6f, 0x01,
	2, 0x90, 0x43,
	19, 0x91, 0x89, 0x28, 0x00, 0x10, 0xc2, 0x00, 0x02, 0x32, 0x01, 0x9c, 0x00,
		0x08, 0x06, 0x67, 0x05, 0x92, 0x10, 0xe0,
	2, 0x2f, 0x30,
	2, 0x6d, 0x00,
	2, 0x35, 0x00,
	3, 0x51, 0x00, 0x00,
	2, 0x6f, 0x04,
	3, 0x51, 0x00, 0x00,
	2, 0x53, 0x20,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x02,
	2, 0xb2, 0x0f,
	4, 0x8c, 0x00, 0x00, 0x10,
	3, 0x5a, 0x00, 0x00,
	2, 0x2f, 0x30,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x03,
	2, 0x6f, 0x09,
	7, 0xde, 0x10, 0x34, 0x25, 0x30, 0x14, 0x25,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x07,
	/*
	 * The vendor has the display controller pack pixels for the pentile
	 * layout and sends them as DSC 4:2:2 (b0 0x84 0x44 0x00 0x00 0x40,
	 * c0 left at 0x87). The panel takes plain RGB with the values of
	 * Qualcomm's NT37802 reference instead, and keeps the vendor's b1.
	 */
	6, 0xb0, 0x84, 0x40, 0x00, 0x00, 0x00,
	2, 0xc0, 0x86,
	7, 0xb1, 0x18, 0x08, 0x00, 0x08, 0x18, 0x00,
	19, 0x91, 0xab, 0xf0, 0x00, 0x10, 0xc1, 0x00, 0x01, 0xcb, 0x00, 0x73, 0x00,
		0x33, 0x06, 0x67, 0x1f, 0xb0, 0x11, 0x40,
	2, 0x18, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x02,
	3, 0xbe, 0x4f, 0x4a,
	2, 0x6f, 0x0a,
	2, 0xbe, 0x02,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x17,
	2, 0xb8, 0x07,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x02,
	2, 0xcc, 0x10,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x0f,
	2, 0xf5, 0x0e,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04,
	2, 0xca, 0x01,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04,
	2, 0x6f, 0x06,
	2, 0xb5, 0x00,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x0d,
	2, 0xfd, 0x40,
	7, 0x51, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	6, 0xa3, 0x84, 0x02, 0x5f, 0x02, 0x5f,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	55, 0xc3, 0x00, 0x00, 0x00, 0x00, 0xea, 0x00, 0x00, 0x00, 0x00, 0xea, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x11, 0x00, 0xaa, 0x02, 0xaa, 0x02, 0x00,
	36, 0xea, 0x11, 0x02, 0x3c, 0x00, 0x0d, 0x0b, 0x0a, 0x01, 0x7c, 0x00, 0x00,
		0x11, 0x02, 0x3c, 0x00, 0x0d, 0x0b, 0x0a, 0x01, 0xa7, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x01, 0x7c, 0x01, 0xa7, 0x00, 0x0c, 0x00, 0x00, 0x40,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x03,
	2, 0x6f, 0x1d,
	2, 0xc6, 0x0c,
	2, 0x6f, 0x2c,
	7, 0xc6, 0xaa, 0xb4, 0xaa, 0xb4, 0xaa, 0xb4,
};

/* Between exit-sleep and display-on. */
static const u8 pudding_p3_awake[] = {
	19, 0xa3, 0x84, 0x02, 0x5f, 0x02, 0x5f, 0x02, 0x04, 0xb5, 0x02, 0x03, 0x00,
		0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0x12,
	14, 0xa3, 0x01, 0x00, 0x9d, 0x00, 0x00, 0xaa, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00,
	2, 0x6f, 0x53,
	14, 0xa3, 0x02, 0x04, 0xb5, 0x02, 0x03, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00,
	2, 0x6f, 0x60,
	14, 0xa3, 0x01, 0x00, 0x9d, 0x00, 0x00, 0xaa, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00,
};

/* After display-on. */
static const u8 pudding_p3_lit[] = {
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x05,
	2, 0xbe, 0x08,
	4, 0x8d, 0x00, 0x20, 0x00,
	2, 0x6f, 0x8a,
	2, 0x44, 0x19,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	3, 0xbe, 0x47, 0x45,
	2, 0x6f, 0x14,
	4, 0x35, 0x6a, 0x77, 0xe0,
	2, 0x6f, 0x17,
	4, 0x35, 0x6a, 0x77, 0xe0,
	2, 0x6f, 0x1a,
	4, 0x35, 0x6a, 0x77, 0xe0,
	2, 0x6f, 0x1d,
	4, 0x35, 0x6a, 0x77, 0xe0,
	2, 0x6f, 0x26,
	3, 0x44, 0x00, 0x78,
	2, 0x6f, 0x28,
	3, 0x44, 0x00, 0x78,
	2, 0x6f, 0x42,
	3, 0x44, 0x00, 0x78,
	2, 0x6f, 0x64,
	3, 0x44, 0x00, 0x78,
	2, 0x6f, 0x2a,
	2, 0x44, 0x1a,
	2, 0x6f, 0x2b,
	3, 0x44, 0x0a, 0xb0,
	2, 0x6f, 0x02,
	2, 0x35, 0x18,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x04,
	2, 0xba, 0x00,
	2, 0x6f, 0x0c,
	2, 0x35, 0x00,
	2, 0x71, 0x01,
	2, 0x18, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x03,
	2, 0x6f, 0x06,
	/*
	 * The vendor writes 0x01 here, which makes the panel wait for the
	 * display controller's esync pulse; without it the panel stays dark.
	 * 0x00 keeps the panel on its own timing.
	 */
	2, 0xba, 0x00,
	4, 0x2f, 0x30, 0x05, 0x30,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x35,
	2, 0xb1, 0x10,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0xdd,
	2, 0xba, 0x80,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08,
	2, 0x6f, 0x02,
	2, 0xe0, 0x81,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0xe2,
	2, 0xba, 0x08,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x00,
	2, 0xfb, 0x10,
	5, 0xff, 0xaa, 0x55, 0xa5, 0x81,
	2, 0x6f, 0x1c,
	2, 0xfb, 0x10,
	2, 0x6f, 0x2d,
	8, 0x44, 0x00, 0x1a, 0x00, 0x1a, 0x1a, 0x15, 0x60,
	2, 0x6f, 0x3b,
	8, 0x44, 0x00, 0x1a, 0x00, 0x1a, 0x1a, 0x15, 0x60,
	2, 0x6f, 0x69,
	2, 0x44, 0x02,
	2, 0x6f, 0x2b,
	3, 0x44, 0x0a, 0xb0,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x0e,
	2, 0xc0, 0x00,
	2, 0x6f, 0xde,
	2, 0xba, 0x00,
	2, 0x6f, 0x04,
	2, 0x35, 0x01,
	2, 0x6f, 0x14,
	2, 0x35, 0x6a,
	3, 0x44, 0x0a, 0x60,
	2, 0x8c, 0x02,
	2, 0x6d, 0x0b,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0xb8,
	9, 0xba, 0x10, 0x10, 0x00, 0x00, 0x00, 0x01, 0x20, 0x21,
	2, 0x6f, 0xc0,
	9, 0xba, 0x10, 0x10, 0x00, 0x00, 0x00, 0x01, 0x20, 0x21,
	2, 0x6f, 0x5a,
	9, 0xd1, 0x10, 0x10, 0x00, 0x00, 0x00, 0x01, 0x20, 0x21,
	2, 0x6f, 0x31,
	2, 0xc0, 0x00,
	44, 0xa9, 0x01, 0x00, 0x2f, 0x00, 0x00, 0x30, 0x02, 0x01, 0xb9, 0x2c, 0x2c,
		0x21, 0x02, 0x01, 0xb9, 0x30, 0x30, 0xf0, 0x01, 0x00, 0xa2, 0x00, 0x14,
		0x05, 0x02, 0x01, 0xb9, 0x2c, 0x2c, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x02, 0x01, 0xb9, 0x30, 0x30, 0x26,
	19, 0xa3, 0x84, 0x02, 0x5f, 0x02, 0x5f, 0x02, 0x04, 0xb5, 0x02, 0x03, 0x00,
		0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0x12,
	14, 0xa3, 0x01, 0x00, 0x9d, 0x00, 0x00, 0xaa, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00,
	2, 0x6f, 0x53,
	14, 0xa3, 0x02, 0x04, 0xb5, 0x02, 0x03, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00,
	2, 0x6f, 0x60,
	14, 0xa3, 0x01, 0x00, 0x9d, 0x00, 0x00, 0xaa, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08,
	17, 0xb6, 0x09, 0xd7, 0x09, 0xd7, 0x09, 0xd7, 0x09, 0xd7, 0x09, 0xd7, 0x09,
		0xd7, 0x09, 0xd7, 0x09, 0xd7,
	2, 0x6f, 0x10,
	17, 0xb6, 0x09, 0xd7, 0x09, 0xd7, 0x09, 0xd7, 0x09, 0xd7, 0x0e, 0x27, 0x0e,
		0x27, 0x0e, 0x27, 0x0e, 0x27,
	2, 0x6f, 0x20,
	15, 0xb6, 0x0e, 0x27, 0x0e, 0x27, 0x0e, 0x27, 0x0e, 0x27, 0x0f, 0xff, 0x0f,
		0xff, 0x0f, 0xff,
	17, 0xb7, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
		0x00, 0x00, 0x00, 0x00, 0x00,
	2, 0x6f, 0x10,
	17, 0xb7, 0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x08, 0x00, 0x08, 0x00, 0x08,
		0x00, 0x08, 0x00, 0x08, 0x00,
	2, 0x6f, 0x20,
	15, 0xb7, 0x07, 0x78, 0x07, 0x78, 0x07, 0x78, 0x07, 0x78, 0x07, 0x78, 0x07,
		0x78, 0x08, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x0e,
	5, 0xb8, 0xd8, 0x87, 0xd8, 0x88,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x05,
	2, 0x6f, 0x03,
	2, 0xe1, 0x02,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08,
	2, 0x6f, 0x0e,
	15, 0xe1, 0x01, 0x02, 0x03, 0x04, 0x04, 0x04, 0x04, 0x04, 0x06, 0x08, 0x0d,
		0x0f, 0x13, 0x18,
	15, 0xe2, 0x0c, 0x18, 0x20, 0x36, 0x33, 0x30, 0x30, 0x35, 0x2a, 0x25, 0x20,
		0x1a, 0x10, 0x09,
	2, 0x6f, 0x0e,
	15, 0xe2, 0x06, 0x0c, 0x11, 0x2a, 0x2a, 0x2a, 0x2a, 0x20, 0x1a, 0x15, 0x10,
		0x0f, 0x0a, 0x09,
	2, 0x6f, 0x1c,
	15, 0xe2, 0x06, 0x0c, 0x11, 0x12, 0x12, 0x13, 0x17, 0x17, 0x13, 0x10, 0x0d,
		0x0b, 0x09, 0x08,
	2, 0x6f, 0x2a,
	15, 0xe2, 0x03, 0x06, 0x0a, 0x0d, 0x0c, 0x0b, 0x0d, 0x0d, 0x0c, 0x0a, 0x09,
		0x09, 0x08, 0x07,
	2, 0x6f, 0x38,
	15, 0xe2, 0x02, 0x04, 0x06, 0x08, 0x07, 0x08, 0x09, 0x09, 0x0a, 0x09, 0x0a,
		0x09, 0x08, 0x07,
	2, 0x6f, 0x46,
	15, 0xe2, 0x01, 0x02, 0x03, 0x05, 0x04, 0x06, 0x04, 0x04, 0x07, 0x09, 0x0c,
		0x0f, 0x11, 0x16,
	2, 0x6f, 0x54,
	15, 0xe2, 0x01, 0x02, 0x03, 0x05, 0x04, 0x06, 0x05, 0x05, 0x07, 0x0a, 0x0c,
		0x0f, 0x12, 0x17,
	2, 0x6f, 0x62,
	15, 0xe2, 0x01, 0x02, 0x02, 0x03, 0x04, 0x05, 0x04, 0x04, 0x07, 0x0a, 0x0d,
		0x10, 0x11, 0x16,
	2, 0x6f, 0x1b,
	7, 0xeb, 0x34, 0xe0, 0x00, 0x05, 0x00, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04,
	2, 0x6f, 0x02,
	3, 0xb5, 0x00, 0x03,
	2, 0x9d, 0xaa,
};

/* Before display-off and enter-sleep. */
static const u8 pudding_p3_leave[] = {
	2, 0x18, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00,
	2, 0x6f, 0x05,
	2, 0xbe, 0x00,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01,
	2, 0x6f, 0x09,
	7, 0xba, 0xff, 0xff, 0xff, 0xff, 0xff, 0x3f,
	2, 0x6f, 0x0f,
	24, 0xba, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3,
		0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3,
	2, 0x6f, 0x27,
	7, 0xba, 0xff, 0xff, 0xff, 0xff, 0xff, 0x3f,
	2, 0x6f, 0x2d,
	24, 0xba, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3,
		0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3,
	6, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x03,
	2, 0x6f, 0x05,
	2, 0xba, 0x00,
};

/*
 * Vendor Video Hybrid Mode (VHM) sticky-still commands from
 * qcom,mdss_dsi_p3_42_02_0a_mp_dsc_vhm_pmic_b. The 0xa9 batch writes:
 *   - CMD1 0x18[0]:        0x01 enable GRAM self-refresh / 0x00 live video
 *   - CMD2 P0 0xd1[6e..6f]: 0x3f 0xf0 still / 0xff 0xff live
 *   - CMD2 P0 0xbe[02]:     0x60 still / 0x47 live
 *   - CMD1 0x44[69]:        0x02 still / 0x00 live
 */
static const u8 pudding_p3_sticky_still_en[] = {
	0xa9,
	0x01, 0x00, 0x18, 0x00, 0x00, 0x01,
	0x02, 0x00, 0xd1, 0x6e, 0x6f, 0x3f, 0xf0,
	0x02, 0x00, 0xbe, 0x02, 0x02, 0x60,
	0x01, 0x00, 0x44, 0x69, 0x69, 0x02,
};

static const u8 pudding_p3_sticky_still_disable[] = {
	0xa9,
	0x01, 0x00, 0x18, 0x00, 0x00, 0x00,
	0x02, 0x00, 0xd1, 0x6e, 0x6f, 0xff, 0xff,
	0x02, 0x00, 0xbe, 0x02, 0x02, 0x47,
	0x01, 0x00, 0x44, 0x69, 0x69, 0x00,
};

static void pudding_p3_send(struct mipi_dsi_multi_context *dsi_ctx,
			    const u8 *table, size_t size)
{
	size_t i;

	for (i = 0; i < size; i += 1 + table[i])
		mipi_dsi_dcs_write_buffer_multi(dsi_ctx, &table[i + 1], table[i]);
}

static int pudding_p3_sticky_still(struct pudding_p3 *ctx, bool enable)
{
	const u8 *cmd = enable ? pudding_p3_sticky_still_en :
				 pudding_p3_sticky_still_disable;
	size_t len = enable ? sizeof(pudding_p3_sticky_still_en) :
			      sizeof(pudding_p3_sticky_still_disable);
	ssize_t ret;

	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, cmd, len);
	return ret < 0 ? ret : 0;
}

static int pudding_p3_set_ambient(const char *val, const struct kernel_param *kp)
{
	struct pudding_p3 *ctx = READ_ONCE(pudding_p3_panel);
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
		if (ctx->still) {
			ret = pudding_p3_sticky_still(ctx, false);
			if (ret < 0)
				dev_err(&ctx->dsi->dev, "failed to leave sticky-still: %d\n",
					ret);
			else
				ctx->still = false;
		}
		ctx->idle = false;
		if (!ret && ctx->panel.backlight &&
		    !backlight_is_blank(ctx->panel.backlight)) {
			u16 level = clamp_t(int, ctx->panel.backlight->props.brightness,
					    0, PUDDING_P3_BRIGHTNESS_MAX);

			ret = mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, level);
		}
	}
	mutex_unlock(&ctx->lock);

	/* Lit in normal mode, or dark: touch goes back to its own state. */
	drm_panel_wake_followers(&ctx->panel);
	return ret;
}

static int pudding_p3_power_on(struct pudding_p3 *ctx)
{
	int ret;

	/* Vendor order and settle times: vddio, vddd, then vci. */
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
	usleep_range(8000, 8500);

	/*
	 * The OLED power chip of this panel variant starts from its reset,
	 * also the first time, when the bootloader has left it running.
	 */
	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 0);
	usleep_range(10000, 11000);

	/* Vendor reset: high 1 ms, low 1 ms, high 10 ms. */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;

err_vddd:
	regulator_disable(ctx->vddd);
err_vddio:
	regulator_disable(ctx->vddio);
	return ret;
}

static void pudding_p3_power_off(struct pudding_p3 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	regulator_disable(ctx->vci);
	usleep_range(3000, 3500);
	regulator_disable(ctx->vddd);
	usleep_range(3000, 3500);
	regulator_disable(ctx->vddio);
}

static int pudding_p3_on(struct pudding_p3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	pudding_p3_send(&dsi_ctx, pudding_p3_init, sizeof(pudding_p3_init));
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	pudding_p3_send(&dsi_ctx, pudding_p3_awake, sizeof(pudding_p3_awake));
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	pudding_p3_send(&dsi_ctx, pudding_p3_lit, sizeof(pudding_p3_lit));

	return dsi_ctx.accum_err;
}

static int pudding_p3_off(struct pudding_p3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	pudding_p3_send(&dsi_ctx, pudding_p3_leave, sizeof(pudding_p3_leave));
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 30);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int pudding_p3_prepare(struct drm_panel *panel)
{
	struct pudding_p3 *ctx = to_pudding_p3(panel);
	struct device *dev = &ctx->dsi->dev;
	struct drm_dsc_picture_parameter_set pps;
	u8 mode;
	int ret;

	mutex_lock(&ctx->lock);
	if (ctx->retained) {
		if (ctx->still) {
			/*
			 * Exit sticky-still in low-power mode before the
			 * encoder starts video, matching the vendor's VHM
			 * wake sequence so the very first frame is scanned
			 * live (including single-frame AOD minute ticks).
			 */
			ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
			ret = pudding_p3_sticky_still(ctx, false);
			ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
			if (ret < 0) {
				dev_warn(dev, "retained panel did not leave still (%d); restarting\n",
					 ret);
				ctx->retained = false;
				ctx->idle = false;
				ctx->still = false;
				pudding_p3_power_off(ctx);
				goto cold;
			}
			ctx->still = false;
		}
		/* Only a redraw of the always-on picture: touch stays off. */
		panel->followers_suppressed = ctx->idle && READ_ONCE(ambient);
		mutex_unlock(&ctx->lock);
		return 0;
	}

cold:
	panel->followers_suppressed = false;
	ret = pudding_p3_power_on(ctx);
	if (ret)
		goto unlock;

	/* The vendor sends the power-on sequence in low-power mode. */
	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	ret = pudding_p3_on(ctx);
	if (ret < 0) {
		dev_err(dev, "failed to initialise panel: %d\n", ret);
		goto err;
	}

	/*
	 * As downstream does, the PPS follows the power-on sequence: its
	 * decoder writes (0x91) do not match the stream, and the PPS
	 * replaces them.
	 */
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	ret = mipi_dsi_picture_parameter_set(ctx->dsi, &pps);
	if (ret < 0) {
		dev_err(dev, "failed to send PPS: %d\n", ret);
		goto err;
	}

	ret = mipi_dsi_dcs_get_power_mode(ctx->dsi, &mode);
	if (ret < 0)
		dev_warn(dev, "failed to read power mode: %d\n", ret);
	else
		dev_info(dev, "power mode 0x%02x\n", mode);

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ctx->idle = false;
	ctx->still = false;
	mutex_unlock(&ctx->lock);
	return 0;

err:
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	pudding_p3_power_off(ctx);
unlock:
	mutex_unlock(&ctx->lock);
	return ret;
}

static int pudding_p3_enable(struct drm_panel *panel)
{
	struct pudding_p3 *ctx = to_pudding_p3(panel);

	mutex_lock(&ctx->lock);
	/* While ambient stays set the host only woke to redraw AOD. */
	if (ctx->retained) {
		ctx->retained = false;
		if (ctx->idle && !READ_ONCE(ambient))
			ctx->idle = false;
	}
	ctx->enabled = true;
	panel->followers_suppressed = ctx->idle && READ_ONCE(ambient);
	mutex_unlock(&ctx->lock);
	return 0;
}

static int pudding_p3_disable(struct drm_panel *panel)
{
	struct pudding_p3 *ctx = to_pudding_p3(panel);
	bool entering;
	int ret;

	mutex_lock(&ctx->lock);
	ctx->enabled = false;
	/* Shutting down turns the panel off. */
	if (!READ_ONCE(ambient) || ctx->shutting_down ||
	    system_state > SYSTEM_RUNNING) {
		ctx->retained = false;
		ctx->idle = false;
		if (ctx->still) {
			/* Vendor pre-off: clear sticky-still and let a frame pass. */
			ret = pudding_p3_sticky_still(ctx, false);
			if (ret < 0)
				dev_warn(&ctx->dsi->dev, "failed to clear still before off: %d\n",
					 ret);
			ctx->still = false;
			usleep_range(8000, 9000);
		}
		goto unlock;
	}

	entering = !ctx->idle;
	if (!ctx->still) {
		/* Sent in high-speed mode while video is streaming. */
		ret = pudding_p3_sticky_still(ctx, true);
		if (ret < 0) {
			dev_err(&ctx->dsi->dev, "failed to enter sticky-still: %d\n", ret);
			ctx->retained = false;
			ctx->idle = false;
			goto unlock;
		}
		ctx->still = true;
	}
	ctx->idle = true;
	ctx->retained = true;
	/*
	 * The encoder stops the video only after this returns; keep frames
	 * streaming long enough for the DDIC to latch the current picture
	 * into GRAM, both on initial entry and on each minute redraw.
	 */
	msleep(READ_ONCE(idle_settle_ms));
	if (entering)
		dev_info(&ctx->dsi->dev, "blank into self-refresh at 0x%04x\n",
			 ctx->panel.backlight ? ctx->panel.backlight->props.brightness : 0);
unlock:
	mutex_unlock(&ctx->lock);
	return 0;
}

static int pudding_p3_unprepare(struct drm_panel *panel)
{
	struct pudding_p3 *ctx = to_pudding_p3(panel);
	int ret;

	mutex_lock(&ctx->lock);
	if (ctx->retained) {
		mutex_unlock(&ctx->lock);
		return 0;
	}
	ctx->idle = false;
	ctx->still = false;
	mutex_unlock(&ctx->lock);

	/* The vendor sends the power-off sequence in high-speed mode. */
	ret = pudding_p3_off(ctx);
	if (ret < 0)
		dev_err(&ctx->dsi->dev, "failed to power down panel: %d\n", ret);

	pudding_p3_power_off(ctx);
	return 0;
}

#define PUDDING_P3_HACTIVE	1220
#define PUDDING_P3_HFP		62
#define PUDDING_P3_HSW		16
#define PUDDING_P3_HBP		80
#define PUDDING_P3_HTOTAL	(PUDDING_P3_HACTIVE + PUDDING_P3_HFP + \
				 PUDDING_P3_HSW + PUDDING_P3_HBP) /* 1378 */

#define PUDDING_P3_VACTIVE	2656
#define PUDDING_P3_VFP_120	53
#define PUDDING_P3_VSW		2
#define PUDDING_P3_VBP		25
#define PUDDING_P3_VTOTAL_120	(PUDDING_P3_VACTIVE + PUDDING_P3_VFP_120 + \
				 PUDDING_P3_VSW + PUDDING_P3_VBP) /* 2736 */

#define PUDDING_P3_CLOCK_KHZ	(PUDDING_P3_HTOTAL * PUDDING_P3_VTOTAL_120 * 120 / 1000)
#define PUDDING_P3_WIDTH_MM	67
#define PUDDING_P3_HEIGHT_MM	147
#define PUDDING_P3_VRR_MIN_HZ	30
#define PUDDING_P3_VRR_MAX_HZ	120

#define PUDDING_P3_MODE(vfp_lines, mode_type) { \
	.clock = PUDDING_P3_CLOCK_KHZ, \
	.hdisplay = PUDDING_P3_HACTIVE, \
	.hsync_start = PUDDING_P3_HACTIVE + PUDDING_P3_HFP, \
	.hsync_end = PUDDING_P3_HACTIVE + PUDDING_P3_HFP + PUDDING_P3_HSW, \
	.htotal = PUDDING_P3_HTOTAL, \
	.vdisplay = PUDDING_P3_VACTIVE, \
	.vsync_start = PUDDING_P3_VACTIVE + (vfp_lines), \
	.vsync_end = PUDDING_P3_VACTIVE + (vfp_lines) + PUDDING_P3_VSW, \
	.vtotal = PUDDING_P3_VACTIVE + (vfp_lines) + PUDDING_P3_VSW + PUDDING_P3_VBP, \
	.width_mm = PUDDING_P3_WIDTH_MM, \
	.height_mm = PUDDING_P3_HEIGHT_MM, \
	.type = (mode_type), \
}

/*
 * Lower refresh rates keep the vendor's 120 Hz horizontal timings and pixel
 * clock and stretch the vertical front porch so the DSI host can retime the
 * video stream between frames without a modeset and DPU HW AVR can step down
 * to 30 Hz when idle.
 */
static const struct drm_display_mode pudding_p3_modes[] = {
	/* 120 Hz: vtotal = 2736 (1x) */
	PUDDING_P3_MODE(53, DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED),
	/* 60 Hz: vtotal = 5472 (2x) */
	PUDDING_P3_MODE(2789, DRM_MODE_TYPE_DRIVER),
	/* 48 Hz: vtotal = 6840 (2.5x, 2:2 cadence for 24 fps content) */
	PUDDING_P3_MODE(4157, DRM_MODE_TYPE_DRIVER),
	/* 30 Hz: vtotal = 10944 (4x, matches stock QSync floor) */
	PUDDING_P3_MODE(8261, DRM_MODE_TYPE_DRIVER),
};

static void pudding_p3_free_edid(void *data)
{
	drm_edid_free(data);
}

static const struct drm_edid *pudding_p3_build_edid(void)
{
	static const char name[] = "P3-pudding\n  ";
	u8 raw[EDID_LENGTH] = { 0 };
	unsigned int i;
	u8 sum = 0;

	/* Standard EDID 1.4 header */
	raw[1] = 0xff;
	raw[2] = 0xff;
	raw[3] = 0xff;
	raw[4] = 0xff;
	raw[5] = 0xff;
	raw[6] = 0xff;

	/* Manufacturer "XMI" ((24 << 10) | (13 << 5) | 9 = 0x61a9) */
	raw[8] = 0x61;
	raw[9] = 0xa9;
	raw[10] = 0x01;
	raw[11] = 0x00;
	raw[17] = 36; /* 1990 + 36 = 2026 */
	raw[18] = 1;  /* EDID 1.4 */
	raw[19] = 4;

	/*
	 * Digital 10-bpc display, physical size in cm, gamma 2.2, preferred
	 * timing and continuous frequency. Leave chromaticity bytes 25..34
	 * zero so userspace preserves its default color calibration.
	 */
	raw[20] = DRM_EDID_INPUT_DIGITAL | DRM_EDID_DIGITAL_DEPTH_10;
	raw[21] = DIV_ROUND_CLOSEST(PUDDING_P3_WIDTH_MM, 10);
	raw[22] = DIV_ROUND_CLOSEST(PUDDING_P3_HEIGHT_MM, 10);
	raw[23] = 120;
	raw[24] = DRM_EDID_FEATURE_PREFERRED_TIMING |
		  DRM_EDID_FEATURE_CONTINUOUS_FREQ;

	/* Unused Standard Timings entries */
	memset(&raw[38], 0x01, 16);

	/* Descriptor 0: Display Range Limits (0xFD), range limits only */
	raw[57] = EDID_DETAIL_MONITOR_RANGE;
	raw[59] = PUDDING_P3_VRR_MIN_HZ;
	raw[60] = PUDDING_P3_VRR_MAX_HZ;
	raw[61] = 30;
	raw[62] = 255;
	raw[63] = 255;
	raw[64] = DRM_EDID_RANGE_LIMITS_ONLY_FLAG;
	raw[65] = 0x0a;
	memset(&raw[66], ' ', 6);

	/* Descriptor 1: Display Product Name (0xFC) */
	raw[75] = EDID_DETAIL_MONITOR_NAME;
	BUILD_BUG_ON(sizeof(name) - 1 != 13);
	memcpy(&raw[77], name, 13);

	/* Descriptors 2 & 3: Dummy descriptors (0x10) */
	raw[93] = 0x10;
	raw[111] = 0x10;

	for (i = 0; i < EDID_LENGTH - 1; i++)
		sum += raw[i];
	raw[EDID_LENGTH - 1] = (u8)(256 - sum);

	return drm_edid_alloc(raw, sizeof(raw));
}

static int pudding_p3_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct pudding_p3 *ctx = to_pudding_p3(panel);
	struct drm_display_mode *mode;
	unsigned int i;
	int count = 0;

	if (ctx->drm_edid)
		drm_edid_connector_update(connector, ctx->drm_edid);

	for (i = 0; i < ARRAY_SIZE(pudding_p3_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &pudding_p3_modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}

	connector->display_info.width_mm = PUDDING_P3_WIDTH_MM;
	connector->display_info.height_mm = PUDDING_P3_HEIGHT_MM;
	connector->display_info.bpc = 10;
	connector->display_info.monitor_range.min_vfreq = PUDDING_P3_VRR_MIN_HZ;
	connector->display_info.monitor_range.max_vfreq = PUDDING_P3_VRR_MAX_HZ;
	drm_connector_set_vrr_capable_property(connector, true);

	return count;
}

/* The link's new vertical porches are the switch; the panel needs no DCS. */
static int pudding_p3_set_refresh(struct drm_panel *panel,
				  const struct drm_display_mode *mode)
{
	return 0;
}

static bool pudding_p3_can_set_refresh(struct drm_panel *panel,
				       const struct drm_display_mode *old_mode,
				       const struct drm_display_mode *new_mode)
{
	return true;
}

/*
 * Writing "<register> <count>", the register in hex, picks a DCS read of up
 * to 16 bytes; reading the file makes it and prints the bytes in hex.
 * Writing "w" and up to 16 hex bytes sends them as a DCS write.
 */
static ssize_t pudding_p3_dcs_write(struct file *file, const char __user *ubuf,
				    size_t len, loff_t *ppos)
{
	struct pudding_p3 *ctx = file->private_data;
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
		while ((tok = strsep(&p, " \n")) != NULL) {
			if (!*tok)
				continue;
			if (count == ARRAY_SIZE(data) || kstrtou8(tok, 16, &data[count]))
				return -EINVAL;
			count++;
		}
		if (!count)
			return -EINVAL;

		ret = mipi_dsi_dcs_write_buffer(ctx->dsi, data, count);
		return ret < 0 ? ret : len;
	}

	if (sscanf(buf, "%x %u", &reg, &count) != 2 || reg > 0xff ||
	    !count || count > 16)
		return -EINVAL;

	ctx->dcs_reg = reg;
	ctx->dcs_count = count;
	return len;
}

static ssize_t pudding_p3_dcs_read(struct file *file, char __user *ubuf,
				   size_t len, loff_t *ppos)
{
	struct pudding_p3 *ctx = file->private_data;
	char out[16 * 3 + 1];
	u8 data[16];
	ssize_t ret;
	int i, n = 0;

	if (*ppos)
		return 0;

	ret = mipi_dsi_dcs_read(ctx->dsi, ctx->dcs_reg, data, ctx->dcs_count);
	if (ret < 0)
		return ret;

	for (i = 0; i < ret; i++)
		n += scnprintf(out + n, sizeof(out) - n, "%02x%c", data[i],
			       i + 1 < ret ? ' ' : '\n');

	return simple_read_from_buffer(ubuf, len, ppos, out, n);
}

static const struct file_operations pudding_p3_dcs_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = pudding_p3_dcs_read,
	.write = pudding_p3_dcs_write,
};

static void pudding_p3_debugfs_init(struct drm_panel *panel, struct dentry *root)
{
	struct pudding_p3 *ctx = to_pudding_p3(panel);

	ctx->dcs_reg = MIPI_DCS_GET_POWER_MODE;
	ctx->dcs_count = 1;
	debugfs_create_file("dcs", 0600, root, ctx, &pudding_p3_dcs_fops);
}

static const struct drm_panel_funcs pudding_p3_panel_funcs = {
	.prepare = pudding_p3_prepare,
	.enable = pudding_p3_enable,
	.disable = pudding_p3_disable,
	.unprepare = pudding_p3_unprepare,
	.get_modes = pudding_p3_get_modes,
	.set_refresh = pudding_p3_set_refresh,
	.can_set_refresh = pudding_p3_can_set_refresh,
	.debugfs_init = pudding_p3_debugfs_init,
};

static int pudding_p3_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct pudding_p3 *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	/* The link is down while the panel is off; enabling it sends this. */
	if (!ctx->panel.prepared)
		return 0;

	/*
	 * Keep the faded AOD brightness undisturbed while entering or holding
	 * ambient mode; leaving ambient mode restores the backlight's level.
	 */
	mutex_lock(&ctx->lock);
	if (!ctx->enabled || ctx->idle ||
	    (READ_ONCE(ambient) && backlight_is_blank(bl))) {
		mutex_unlock(&ctx->lock);
		return 0;
	}

	/* Sent in high-speed mode, big-endian, as the vendor does. */
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	mutex_unlock(&ctx->lock);
	return ret;
}

static const struct backlight_ops pudding_p3_bl_ops = {
	.update_status = pudding_p3_bl_update_status,
};

static struct backlight_device *
pudding_p3_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = PUDDING_P3_BRIGHTNESS_DEFAULT,
		.max_brightness = PUDDING_P3_BRIGHTNESS_MAX,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &pudding_p3_bl_ops, &props);
}

static int pudding_p3_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct pudding_p3 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct pudding_p3, panel,
				   &pudding_p3_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(ctx->vddio))
		return dev_err_probe(dev, PTR_ERR(ctx->vddio), "failed to get vddio\n");
	ctx->vddd = devm_regulator_get(dev, "vddd");
	if (IS_ERR(ctx->vddd))
		return dev_err_probe(dev, PTR_ERR(ctx->vddd), "failed to get vddd\n");
	ctx->vci = devm_regulator_get(dev, "vci");
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci), "failed to get vci\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	/* Left running until the first power-on restarts it. */
	ctx->pmic_reset_gpio = devm_gpiod_get(dev, "pmic-reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->pmic_reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->pmic_reset_gpio),
				     "failed to get pmic-reset-gpios\n");

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB101010;
	/* Burst with EoT packets; both DSC slices of a line in one packet. */
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;

	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = pudding_p3_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to create backlight\n");

	ctx->drm_edid = pudding_p3_build_edid();
	if (!ctx->drm_edid)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, pudding_p3_free_edid,
				       (void *)ctx->drm_edid);
	if (ret)
		return ret;

	drm_panel_add(&ctx->panel);

	/*
	 * The vendor states DSC 1.2; 1.1, as on the Moto, avoids the slice
	 * errors mainline 1.2 showed on the Pad 4.
	 */
	dsi->dsc = &ctx->dsc;
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 16;
	ctx->dsc.slice_width = 610;
	ctx->dsc.slice_count = 1220 / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 10;
	ctx->dsc.bits_per_pixel = 8 << 4; /* 4 fractional bits */
	ctx->dsc.block_pred_enable = true;

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	WRITE_ONCE(pudding_p3_panel, ctx);
	return 0;
}

static void pudding_p3_shutdown(struct mipi_dsi_device *dsi)
{
	struct pudding_p3 *ctx = mipi_dsi_get_drvdata(dsi);

	mutex_lock(&ctx->lock);
	ctx->shutting_down = true;
	if (ctx->retained) {
		ctx->retained = false;
		ctx->idle = false;
		ctx->still = false;
		pudding_p3_power_off(ctx);
	}
	mutex_unlock(&ctx->lock);
}

static void pudding_p3_remove(struct mipi_dsi_device *dsi)
{
	struct pudding_p3 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	WRITE_ONCE(pudding_p3_panel, NULL);
	pudding_p3_shutdown(dsi);

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id pudding_p3_of_match[] = {
	{ .compatible = "xiaomi,pudding-p3-42-02-0a" },
	{}
};
MODULE_DEVICE_TABLE(of, pudding_p3_of_match);

static struct mipi_dsi_driver pudding_p3_driver = {
	.probe = pudding_p3_probe,
	.remove = pudding_p3_remove,
	.shutdown = pudding_p3_shutdown,
	.driver = {
		.name = "panel-xiaomi-pudding-p3",
		.of_match_table = pudding_p3_of_match,
	},
};
module_mipi_dsi_driver(pudding_p3_driver);

MODULE_AUTHOR("Doctor Logix <doctor.logix@gmail.com>");
MODULE_DESCRIPTION("Panel driver for the Xiaomi 17's P3 42 02 0a AMOLED panel");
MODULE_LICENSE("GPL");
