// SPDX-License-Identifier: GPL-2.0
/*
 * GalaxyCore GC13A0 13 MP raw Bayer image sensor driver (4-lane MIPI D-PHY).
 * Register settings are from the Lenovo Idea Tab Pro (TB373FU) stock module.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define GC13A0_MCLK_FREQ_24MHZ		(24 * HZ_PER_MHZ)
#define GC13A0_LINK_FREQ_600MHZ		600000000ULL
#define GC13A0_PIXEL_RATE		568800000ULL
#define GC13A0_DATA_LANES		4

#define GC13A0_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC13A0_CHIP_ID			0x13a0

#define GC13A0_REG_MODE_SELECT		CCI_REG8(0x0100)
#define GC13A0_MODE_STANDBY		0x00
#define GC13A0_MODE_STREAMING		0x01

#define GC13A0_REG_EXPOSURE		CCI_REG16(0x0202)
#define GC13A0_EXPOSURE_MIN		4
#define GC13A0_EXPOSURE_STEP		2
#define GC13A0_EXPOSURE_MARGIN		16
#define GC13A0_EXPOSURE_DEFAULT		0x03d0

/* Linear analog gain: 1024 is 1x, up to 16384 (16x) */
#define GC13A0_REG_AGAIN		CCI_REG16(0x0204)
#define GC13A0_AGAIN_MIN		1024
#define GC13A0_AGAIN_MAX		16384
#define GC13A0_AGAIN_STEP		1
#define GC13A0_AGAIN_DEFAULT		1024

#define GC13A0_REG_VTS			CCI_REG16(0x0340)
#define GC13A0_VTS_MAX			0xfffe

#define GC13A0_REG_TEST_PATTERN		CCI_REG8(0x008c)
#define GC13A0_REG_TEST_PATTERN_MODE	CCI_REG8(0x008d)

#define GC13A0_NATIVE_WIDTH		4208
#define GC13A0_NATIVE_HEIGHT		3120

#define to_gc13a0(_sd)			container_of(_sd, struct gc13a0, sd)

static const s64 gc13a0_link_freq_menu[] = {
	GC13A0_LINK_FREQ_600MHZ,
};

static const char * const gc13a0_test_pattern_menu[] = {
	"Disabled",
	"Color Bar",
};

enum {
	GC13A0_SUPPLY_DOVDD,
	GC13A0_SUPPLY_DVDD,
	GC13A0_SUPPLY_AVDD,
	GC13A0_NUM_SUPPLIES,
};

static const char * const gc13a0_supply_names[] = {
	[GC13A0_SUPPLY_DOVDD] = "dovdd",
	[GC13A0_SUPPLY_DVDD] = "dvdd",
	[GC13A0_SUPPLY_AVDD] = "avdd",
};

struct gc13a0_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct gc13a0_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	struct v4l2_rect crop;
	const struct gc13a0_reg_list reg_list;
};

struct gc13a0 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[GC13A0_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct gc13a0_mode *mode;
};

static const struct cci_reg_sequence gc13a0_init_regs[] = {
	{ CCI_REG8(0x031c), 0x20 },
	{ CCI_REG8(0x0337), 0x05 },
	{ CCI_REG8(0x0335), 0x01 },
	{ CCI_REG8(0x0253), 0x04 },
	{ CCI_REG8(0x0254), 0x84 },
	{ CCI_REG8(0x0336), 0x7d },
	{ CCI_REG8(0x0321), 0x10 },
	{ CCI_REG8(0x031a), 0x00 },
	{ CCI_REG8(0x0315), 0xd7 },
	{ CCI_REG8(0x0c0d), 0x34 },
	{ CCI_REG8(0x0c0c), 0x4f },
	{ CCI_REG8(0x0c0e), 0x20 },
	{ CCI_REG8(0x0314), 0x11 },
	{ CCI_REG8(0x03a2), 0x0f },
	{ CCI_REG8(0x0334), 0x40 },
	{ CCI_REG8(0x0c0d), 0xb4 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0c08), 0x18 },
	{ CCI_REG8(0x0059), 0x11 },
	{ CCI_REG8(0x0057), 0x08 },
	{ CCI_REG8(0x0084), 0x30 },
	{ CCI_REG8(0x0087), 0x51 },
	{ CCI_REG8(0x05a0), 0x02 },
	{ CCI_REG8(0x0074), 0x0b },
	{ CCI_REG8(0x0218), 0x00 },
	{ CCI_REG8(0x0241), 0x88 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x00a1), 0x0d },
	{ CCI_REG8(0x0c17), 0x12 },
	{ CCI_REG8(0x0c16), 0x24 },
	{ CCI_REG8(0x0c15), 0x04 },
	{ CCI_REG8(0x0c57), 0x12 },
	{ CCI_REG8(0x0c56), 0x24 },
	{ CCI_REG8(0x0c55), 0x04 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x04 },
	{ CCI_REG8(0x0348), 0x10 },
	{ CCI_REG8(0x0349), 0x80 },
	{ CCI_REG8(0x034a), 0x0c },
	{ CCI_REG8(0x034b), 0x40 },
	{ CCI_REG8(0x0244), 0x17 },
	{ CCI_REG8(0x0245), 0x17 },
	{ CCI_REG8(0x0202), 0x0b },
	{ CCI_REG8(0x0203), 0x64 },
	{ CCI_REG8(0x0342), 0x07 },
	{ CCI_REG8(0x0343), 0x9e },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0xa0 },
	{ CCI_REG8(0x0210), 0x53 },
	{ CCI_REG8(0x0225), 0x04 },
	{ CCI_REG8(0x0226), 0x00 },
	{ CCI_REG8(0x0227), 0x30 },
	{ CCI_REG8(0x0219), 0x05 },
	{ CCI_REG8(0x0e0a), 0x01 },
	{ CCI_REG8(0x0e0b), 0x01 },
	{ CCI_REG8(0x0220), 0x08 },
	{ CCI_REG8(0x0e22), 0x04 },
	{ CCI_REG8(0x0e23), 0x08 },
	{ CCI_REG8(0x0e01), 0x64 },
	{ CCI_REG8(0x0e15), 0x58 },
	{ CCI_REG8(0x0e16), 0x84 },
	{ CCI_REG8(0x0e0c), 0x38 },
	{ CCI_REG8(0x0e28), 0x38 },
	{ CCI_REG8(0x0e49), 0x6a },
	{ CCI_REG8(0x0e18), 0x68 },
	{ CCI_REG8(0x0e17), 0x66 },
	{ CCI_REG8(0x0e1a), 0x48 },
	{ CCI_REG8(0x0e19), 0x46 },
	{ CCI_REG8(0x0e2b), 0x64 },
	{ CCI_REG8(0x0e35), 0x80 },
	{ CCI_REG8(0x0e36), 0x06 },
	{ CCI_REG8(0x0e33), 0x4c },
	{ CCI_REG8(0x025c), 0x40 },
	{ CCI_REG8(0x0e37), 0x30 },
	{ CCI_REG8(0x0e38), 0x30 },
	{ CCI_REG8(0x0c47), 0x3e },
	{ CCI_REG8(0x02b8), 0x04 },
	{ CCI_REG8(0x02b5), 0x74 },
	{ CCI_REG8(0x02b6), 0x87 },
	{ CCI_REG8(0x0e4f), 0x00 },
	{ CCI_REG8(0x0e44), 0x00 },
	{ CCI_REG8(0x0e42), 0x0f },
	{ CCI_REG8(0x0e43), 0x80 },
	{ CCI_REG8(0x0c41), 0x0b },
	{ CCI_REG8(0x0c45), 0x9f },
	{ CCI_REG8(0x0c46), 0xfd },
	{ CCI_REG8(0x0c09), 0x24 },
	{ CCI_REG8(0x0c07), 0x14 },
	{ CCI_REG8(0x0c05), 0xff },
	{ CCI_REG8(0x02b7), 0x09 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0360), 0x01 },
	{ CCI_REG8(0x0360), 0x00 },
	{ CCI_REG8(0x0316), 0x01 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0313), 0x00 },
	{ CCI_REG8(0x0a53), 0x04 },
	{ CCI_REG8(0x0a65), 0x05 },
	{ CCI_REG8(0x0a68), 0x11 },
	{ CCI_REG8(0x0a58), 0x00 },
	{ CCI_REG8(0x0a4f), 0x00 },
	{ CCI_REG8(0x00a4), 0x00 },
	{ CCI_REG8(0x00a5), 0x01 },
	{ CCI_REG8(0x00a2), 0x00 },
	{ CCI_REG8(0x00a3), 0x00 },
	{ CCI_REG8(0x00ab), 0x00 },
	{ CCI_REG8(0x00ac), 0x00 },
	{ CCI_REG8(0x00a7), 0x0c },
	{ CCI_REG8(0x00a8), 0x40 },
	{ CCI_REG8(0x00a9), 0x10 },
	{ CCI_REG8(0x00aa), 0x80 },
	{ CCI_REG8(0x0a8a), 0x00 },
	{ CCI_REG8(0x0a8b), 0xe0 },
	{ CCI_REG8(0x0a8c), 0x1b },
	{ CCI_REG8(0x0a8d), 0xf0 },
	{ CCI_REG8(0x0a90), 0x0a },
	{ CCI_REG8(0x0a91), 0x19 },
	{ CCI_REG8(0x0a92), 0xf8 },
	{ CCI_REG8(0x0a71), 0x52 },
	{ CCI_REG8(0x0a72), 0x22 },
	{ CCI_REG8(0x0a73), 0x64 },
	{ CCI_REG8(0x0a75), 0x41 },
	{ CCI_REG8(0x0a70), 0x07 },
	{ CCI_REG8(0x0313), 0x80 },
	{ CCI_REG8(0x0311), 0xb0 },
	{ CCI_REG8(0x02db), 0x01 },
	{ CCI_REG8(0x0b00), 0x0f },
	{ CCI_REG8(0x0b01), 0xa2 },
	{ CCI_REG8(0x0b02), 0x03 },
	{ CCI_REG8(0x0b03), 0x07 },
	{ CCI_REG8(0x0b04), 0x11 },
	{ CCI_REG8(0x0b05), 0x14 },
	{ CCI_REG8(0x0b06), 0x03 },
	{ CCI_REG8(0x0b07), 0x07 },
	{ CCI_REG8(0x0b08), 0xb4 },
	{ CCI_REG8(0x0b09), 0x0d },
	{ CCI_REG8(0x0b0a), 0x0c },
	{ CCI_REG8(0x0b0b), 0x07 },
	{ CCI_REG8(0x0b0c), 0x40 },
	{ CCI_REG8(0x0b0d), 0x34 },
	{ CCI_REG8(0x0b0e), 0x03 },
	{ CCI_REG8(0x0b0f), 0x07 },
	{ CCI_REG8(0x0b10), 0x80 },
	{ CCI_REG8(0x0b11), 0x1c },
	{ CCI_REG8(0x0b12), 0x03 },
	{ CCI_REG8(0x0b13), 0x07 },
	{ CCI_REG8(0x0b14), 0x10 },
	{ CCI_REG8(0x0b15), 0xfe },
	{ CCI_REG8(0x0b16), 0x03 },
	{ CCI_REG8(0x0b17), 0x07 },
	{ CCI_REG8(0x0b18), 0x00 },
	{ CCI_REG8(0x0b19), 0xfe },
	{ CCI_REG8(0x0b1a), 0x03 },
	{ CCI_REG8(0x0b1b), 0x07 },
	{ CCI_REG8(0x0b1c), 0x9f },
	{ CCI_REG8(0x0b1d), 0x1c },
	{ CCI_REG8(0x0b1e), 0x03 },
	{ CCI_REG8(0x0b1f), 0x07 },
	{ CCI_REG8(0x0b20), 0x00 },
	{ CCI_REG8(0x0b21), 0xfe },
	{ CCI_REG8(0x0b22), 0x03 },
	{ CCI_REG8(0x0b23), 0x07 },
	{ CCI_REG8(0x0b24), 0x00 },
	{ CCI_REG8(0x0b25), 0xfe },
	{ CCI_REG8(0x0b26), 0x03 },
	{ CCI_REG8(0x0b27), 0x07 },
	{ CCI_REG8(0x0b28), 0x80 },
	{ CCI_REG8(0x0b29), 0x1c },
	{ CCI_REG8(0x0b2a), 0x03 },
	{ CCI_REG8(0x0b2b), 0x07 },
	{ CCI_REG8(0x0b2c), 0x10 },
	{ CCI_REG8(0x0b2d), 0xfe },
	{ CCI_REG8(0x0b2e), 0x03 },
	{ CCI_REG8(0x0b2f), 0x07 },
	{ CCI_REG8(0x0b30), 0x00 },
	{ CCI_REG8(0x0b31), 0xfe },
	{ CCI_REG8(0x0b32), 0x03 },
	{ CCI_REG8(0x0b33), 0x07 },
	{ CCI_REG8(0x0b34), 0x9f },
	{ CCI_REG8(0x0b35), 0x1c },
	{ CCI_REG8(0x0b36), 0x03 },
	{ CCI_REG8(0x0b37), 0x07 },
	{ CCI_REG8(0x0b38), 0x44 },
	{ CCI_REG8(0x0b39), 0x80 },
	{ CCI_REG8(0x0b3a), 0x01 },
	{ CCI_REG8(0x0b3b), 0x07 },
	{ CCI_REG8(0x0b3c), 0x99 },
	{ CCI_REG8(0x0b3d), 0x02 },
	{ CCI_REG8(0x0b3e), 0x01 },
	{ CCI_REG8(0x0b3f), 0x07 },
	{ CCI_REG8(0x0b40), 0xd9 },
	{ CCI_REG8(0x0b41), 0x02 },
	{ CCI_REG8(0x0b42), 0x01 },
	{ CCI_REG8(0x0b43), 0x07 },
	{ CCI_REG8(0x0b44), 0x00 },
	{ CCI_REG8(0x0b45), 0xfe },
	{ CCI_REG8(0x0b46), 0x03 },
	{ CCI_REG8(0x0b47), 0x07 },
	{ CCI_REG8(0x0b48), 0x06 },
	{ CCI_REG8(0x0b49), 0x14 },
	{ CCI_REG8(0x0b4a), 0x03 },
	{ CCI_REG8(0x0b4b), 0x07 },
	{ CCI_REG8(0x0b4c), 0x34 },
	{ CCI_REG8(0x0b4d), 0x0d },
	{ CCI_REG8(0x0b4e), 0x0c },
	{ CCI_REG8(0x0b4f), 0x07 },
	{ CCI_REG8(0x0b50), 0x00 },
	{ CCI_REG8(0x0b51), 0x34 },
	{ CCI_REG8(0x0b52), 0x03 },
	{ CCI_REG8(0x0b53), 0x07 },
	{ CCI_REG8(0x0b54), 0xe0 },
	{ CCI_REG8(0x0b55), 0x1c },
	{ CCI_REG8(0x0b56), 0x03 },
	{ CCI_REG8(0x0b57), 0x07 },
	{ CCI_REG8(0x0b58), 0x04 },
	{ CCI_REG8(0x0b59), 0x80 },
	{ CCI_REG8(0x0b5a), 0x01 },
	{ CCI_REG8(0x0b5b), 0x07 },
	{ CCI_REG8(0x0b5c), 0x07 },
	{ CCI_REG8(0x0b5d), 0xa2 },
	{ CCI_REG8(0x0b5e), 0x03 },
	{ CCI_REG8(0x0b5f), 0x07 },
	{ CCI_REG8(0x0aab), 0x09 },
	{ CCI_REG8(0x0aa8), 0xb0 },
	{ CCI_REG8(0x0264), 0x00 },
	{ CCI_REG8(0x0265), 0x04 },
	{ CCI_REG8(0x0266), 0x1c },
	{ CCI_REG8(0x0267), 0x80 },
	{ CCI_REG8(0x0aa9), 0x10 },
	{ CCI_REG8(0x0aaa), 0x18 },
	{ CCI_REG8(0x05a0), 0x82 },
	{ CCI_REG8(0x05ac), 0x00 },
	{ CCI_REG8(0x05ad), 0x01 },
	{ CCI_REG8(0x05ae), 0x00 },
	{ CCI_REG8(0x059a), 0x00 },
	{ CCI_REG8(0x059b), 0x00 },
	{ CCI_REG8(0x059c), 0x01 },
	{ CCI_REG8(0x0597), 0x0d },
	{ CCI_REG8(0x0598), 0x00 },
	{ CCI_REG8(0x05ab), 0x09 },
	{ CCI_REG8(0x05a4), 0x01 },
	{ CCI_REG8(0x05a3), 0x05 },
	{ CCI_REG8(0x0800), 0x0b },
	{ CCI_REG8(0x0801), 0x16 },
	{ CCI_REG8(0x0802), 0x2c },
	{ CCI_REG8(0x0803), 0x3e },
	{ CCI_REG8(0x0804), 0x0e },
	{ CCI_REG8(0x0805), 0x33 },
	{ CCI_REG8(0x0806), 0x31 },
	{ CCI_REG8(0x0807), 0x25 },
	{ CCI_REG8(0x0808), 0x1b },
	{ CCI_REG8(0x0809), 0x14 },
	{ CCI_REG8(0x080a), 0x10 },
	{ CCI_REG8(0x080b), 0x00 },
	{ CCI_REG8(0x080c), 0x00 },
	{ CCI_REG8(0x080d), 0x01 },
	{ CCI_REG8(0x080e), 0x00 },
	{ CCI_REG8(0x080f), 0x01 },
	{ CCI_REG8(0x0810), 0x00 },
	{ CCI_REG8(0x0811), 0x00 },
	{ CCI_REG8(0x0812), 0x02 },
	{ CCI_REG8(0x0813), 0x01 },
	{ CCI_REG8(0x0814), 0x6b },
	{ CCI_REG8(0x0815), 0x00 },
	{ CCI_REG8(0x0816), 0x03 },
	{ CCI_REG8(0x0817), 0x01 },
	{ CCI_REG8(0x0818), 0xfa },
	{ CCI_REG8(0x0819), 0x00 },
	{ CCI_REG8(0x081a), 0x04 },
	{ CCI_REG8(0x081b), 0x02 },
	{ CCI_REG8(0x081c), 0xd2 },
	{ CCI_REG8(0x081d), 0x00 },
	{ CCI_REG8(0x081e), 0x05 },
	{ CCI_REG8(0x081f), 0x03 },
	{ CCI_REG8(0x0820), 0xf1 },
	{ CCI_REG8(0x0821), 0x00 },
	{ CCI_REG8(0x0822), 0x06 },
	{ CCI_REG8(0x0823), 0x05 },
	{ CCI_REG8(0x0824), 0x8a },
	{ CCI_REG8(0x0825), 0x09 },
	{ CCI_REG8(0x0826), 0x36 },
	{ CCI_REG8(0x0827), 0x07 },
	{ CCI_REG8(0x0828), 0xe4 },
	{ CCI_REG8(0x0829), 0x10 },
	{ CCI_REG8(0x082a), 0x06 },
	{ CCI_REG8(0x082b), 0x0b },
	{ CCI_REG8(0x082c), 0x10 },
	{ CCI_REG8(0x082d), 0x14 },
	{ CCI_REG8(0x082e), 0xa6 },
	{ CCI_REG8(0x082f), 0x0f },
	{ CCI_REG8(0x0830), 0x80 },
	{ CCI_REG8(0x0831), 0x17 },
	{ CCI_REG8(0x0832), 0xf6 },
	{ CCI_REG8(0x05ac), 0x01 },
	{ CCI_REG8(0x05a0), 0xc2 },
	{ CCI_REG8(0x0207), 0xc4 },
	{ CCI_REG8(0x0089), 0x03 },
	{ CCI_REG8(0x0080), 0xd8 },
	{ CCI_REG8(0x009a), 0x00 },
	{ CCI_REG8(0x0040), 0x22 },
	{ CCI_REG8(0x0047), 0xf0 },
	{ CCI_REG8(0x0048), 0x0f },
	{ CCI_REG8(0x004b), 0x0f },
	{ CCI_REG8(0x004c), 0x00 },
	{ CCI_REG8(0x0046), 0x0a },
	{ CCI_REG8(0x0041), 0x20 },
	{ CCI_REG8(0x0043), 0x50 },
	{ CCI_REG8(0x0044), 0x00 },
	{ CCI_REG8(0x005b), 0x02 },
	{ CCI_REG8(0x0082), 0x00 },
	{ CCI_REG8(0x009b), 0x40 },
	{ CCI_REG8(0x0208), 0x01 },
	{ CCI_REG8(0x0209), 0x5a },
	{ CCI_REG8(0x0204), 0x04 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x0096), 0x81 },
	{ CCI_REG8(0x0097), 0x08 },
	{ CCI_REG8(0x0098), 0x87 },
	{ CCI_REG8(0x00c0), 0x00 },
	{ CCI_REG8(0x00c1), 0x80 },
	{ CCI_REG8(0x00c2), 0x11 },
	{ CCI_REG8(0x0460), 0x04 },
	{ CCI_REG8(0x0462), 0x08 },
	{ CCI_REG8(0x0464), 0x0a },
	{ CCI_REG8(0x0466), 0x0a },
	{ CCI_REG8(0x0468), 0x12 },
	{ CCI_REG8(0x046a), 0x12 },
	{ CCI_REG8(0x046c), 0x10 },
	{ CCI_REG8(0x046e), 0x0c },
	{ CCI_REG8(0x0461), 0x03 },
	{ CCI_REG8(0x0463), 0x03 },
	{ CCI_REG8(0x0465), 0x03 },
	{ CCI_REG8(0x0467), 0x03 },
	{ CCI_REG8(0x0469), 0x04 },
	{ CCI_REG8(0x046b), 0x04 },
	{ CCI_REG8(0x046d), 0x04 },
	{ CCI_REG8(0x046f), 0x04 },
	{ CCI_REG8(0x0470), 0x04 },
	{ CCI_REG8(0x0472), 0x10 },
	{ CCI_REG8(0x0474), 0x38 },
	{ CCI_REG8(0x0476), 0x38 },
	{ CCI_REG8(0x0478), 0x20 },
	{ CCI_REG8(0x047a), 0x30 },
	{ CCI_REG8(0x047c), 0x38 },
	{ CCI_REG8(0x047e), 0x60 },
	{ CCI_REG8(0x0471), 0x05 },
	{ CCI_REG8(0x0473), 0x05 },
	{ CCI_REG8(0x0475), 0x05 },
	{ CCI_REG8(0x0477), 0x05 },
	{ CCI_REG8(0x0479), 0x04 },
	{ CCI_REG8(0x047b), 0x04 },
	{ CCI_REG8(0x047d), 0x04 },
	{ CCI_REG8(0x047f), 0x04 },
	{ CCI_REG8(0x0351), 0x00 },
	{ CCI_REG8(0x0352), 0x08 },
	{ CCI_REG8(0x0353), 0x00 },
	{ CCI_REG8(0x0354), 0x08 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x70 },
	{ CCI_REG8(0x034e), 0x0c },
	{ CCI_REG8(0x034f), 0x30 },
	{ CCI_REG8(0x00e6), 0x11 },
	{ CCI_REG8(0x00e0), 0x20 },
	{ CCI_REG8(0x00e1), 0x10 },
	{ CCI_REG8(0x00e2), 0x20 },
	{ CCI_REG8(0x00e3), 0x0c },
	{ CCI_REG8(0x00e4), 0x30 },
	{ CCI_REG8(0x00e5), 0x08 },
	{ CCI_REG8(0x00a0), 0x11 },
	{ CCI_REG8(0x00c3), 0x00 },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0115), 0x30 },
	{ CCI_REG8(0x0180), 0x44 },
	{ CCI_REG8(0x0181), 0xf0 },
	{ CCI_REG8(0x0184), 0x5d },
	{ CCI_REG8(0x0185), 0x40 },
	{ CCI_REG8(0x00a4), 0x80 },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x0316), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
	{ CCI_REG8(0x0084), 0x10 },
	{ CCI_REG8(0x0102), 0x09 },
	{ CCI_REG8(0x0103), 0x04 },
	{ CCI_REG8(0x011b), 0x12 },
	{ CCI_REG8(0x011c), 0x12 },
};

static const struct cci_reg_sequence gc13a0_mode_4208x3120_regs[] = {
	{ CCI_REG8(0x031c), 0x20 },
	{ CCI_REG8(0x0337), 0x05 },
	{ CCI_REG8(0x0335), 0x01 },
	{ CCI_REG8(0x0253), 0x04 },
	{ CCI_REG8(0x0254), 0x84 },
	{ CCI_REG8(0x0336), 0x7d },
	{ CCI_REG8(0x0321), 0x10 },
	{ CCI_REG8(0x031a), 0x00 },
	{ CCI_REG8(0x0315), 0xd7 },
	{ CCI_REG8(0x0c0d), 0x34 },
	{ CCI_REG8(0x0c0c), 0x4f },
	{ CCI_REG8(0x0c0e), 0x20 },
	{ CCI_REG8(0x0314), 0x11 },
	{ CCI_REG8(0x03a2), 0x0f },
	{ CCI_REG8(0x0334), 0x40 },
	{ CCI_REG8(0x0c0d), 0xb4 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0218), 0x00 },
	{ CCI_REG8(0x0241), 0x88 },
	{ CCI_REG8(0x0c17), 0x12 },
	{ CCI_REG8(0x0c16), 0x24 },
	{ CCI_REG8(0x0c15), 0x04 },
	{ CCI_REG8(0x0c57), 0x12 },
	{ CCI_REG8(0x0c56), 0x24 },
	{ CCI_REG8(0x0c55), 0x04 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x04 },
	{ CCI_REG8(0x0348), 0x10 },
	{ CCI_REG8(0x0349), 0x80 },
	{ CCI_REG8(0x034a), 0x0c },
	{ CCI_REG8(0x034b), 0x40 },
	{ CCI_REG8(0x0202), 0x0b },
	{ CCI_REG8(0x0203), 0x64 },
	{ CCI_REG8(0x0342), 0x07 },
	{ CCI_REG8(0x0343), 0x9e },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0xa0 },
	{ CCI_REG8(0x0210), 0x53 },
	{ CCI_REG8(0x0225), 0x04 },
	{ CCI_REG8(0x0226), 0x00 },
	{ CCI_REG8(0x0227), 0x30 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x00a2), 0x00 },
	{ CCI_REG8(0x00a3), 0x00 },
	{ CCI_REG8(0x00ab), 0x00 },
	{ CCI_REG8(0x00ac), 0x00 },
	{ CCI_REG8(0x0089), 0x03 },
	{ CCI_REG8(0x0080), 0xd8 },
	{ CCI_REG8(0x004f), 0x0a },
	{ CCI_REG8(0x0050), 0x40 },
	{ CCI_REG8(0x0051), 0x20 },
	{ CCI_REG8(0x0052), 0x18 },
	{ CCI_REG8(0x0204), 0x04 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x00c0), 0x00 },
	{ CCI_REG8(0x0351), 0x00 },
	{ CCI_REG8(0x0352), 0x08 },
	{ CCI_REG8(0x0353), 0x00 },
	{ CCI_REG8(0x0354), 0x08 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x70 },
	{ CCI_REG8(0x034e), 0x0c },
	{ CCI_REG8(0x034f), 0x30 },
	{ CCI_REG8(0x0316), 0x01 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a70), 0x11 },
	{ CCI_REG8(0x0313), 0x80 },
	{ CCI_REG8(0x00e6), 0x11 },
	{ CCI_REG8(0x00e0), 0x20 },
	{ CCI_REG8(0x00e1), 0x10 },
	{ CCI_REG8(0x00e2), 0x20 },
	{ CCI_REG8(0x00e3), 0x0c },
	{ CCI_REG8(0x00e4), 0x30 },
	{ CCI_REG8(0x00e5), 0x08 },
	{ CCI_REG8(0x00a0), 0x11 },
	{ CCI_REG8(0x00c3), 0x00 },
	{ CCI_REG8(0x0121), 0x0e },
	{ CCI_REG8(0x0122), 0x0c },
	{ CCI_REG8(0x0123), 0x28 },
	{ CCI_REG8(0x0124), 0x02 },
	{ CCI_REG8(0x0125), 0x10 },
	{ CCI_REG8(0x0126), 0x0d },
	{ CCI_REG8(0x0129), 0x0c },
	{ CCI_REG8(0x012a), 0x12 },
	{ CCI_REG8(0x012b), 0x0e },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x0316), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
	{ CCI_REG8(0x0084), 0x10 },
	{ CCI_REG8(0x0102), 0x09 },
};

static const struct cci_reg_sequence gc13a0_mode_4208x2368_regs[] = {
	{ CCI_REG8(0x031c), 0x20 },
	{ CCI_REG8(0x0337), 0x05 },
	{ CCI_REG8(0x0335), 0x01 },
	{ CCI_REG8(0x0253), 0x04 },
	{ CCI_REG8(0x0254), 0x84 },
	{ CCI_REG8(0x0336), 0x7d },
	{ CCI_REG8(0x0321), 0x10 },
	{ CCI_REG8(0x031a), 0x00 },
	{ CCI_REG8(0x0315), 0xd7 },
	{ CCI_REG8(0x0c0d), 0x34 },
	{ CCI_REG8(0x0c0c), 0x4f },
	{ CCI_REG8(0x0c0e), 0x20 },
	{ CCI_REG8(0x0314), 0x11 },
	{ CCI_REG8(0x03a2), 0x0f },
	{ CCI_REG8(0x0334), 0x40 },
	{ CCI_REG8(0x0c0d), 0xb4 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0218), 0x00 },
	{ CCI_REG8(0x0241), 0x88 },
	{ CCI_REG8(0x0c17), 0x12 },
	{ CCI_REG8(0x0c16), 0x24 },
	{ CCI_REG8(0x0c15), 0x04 },
	{ CCI_REG8(0x0c57), 0x12 },
	{ CCI_REG8(0x0c56), 0x24 },
	{ CCI_REG8(0x0c55), 0x04 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x04 },
	{ CCI_REG8(0x0348), 0x10 },
	{ CCI_REG8(0x0349), 0x80 },
	{ CCI_REG8(0x034a), 0x0c },
	{ CCI_REG8(0x034b), 0x40 },
	{ CCI_REG8(0x0202), 0x0b },
	{ CCI_REG8(0x0203), 0x64 },
	{ CCI_REG8(0x0342), 0x07 },
	{ CCI_REG8(0x0343), 0x9e },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0xa0 },
	{ CCI_REG8(0x0210), 0x53 },
	{ CCI_REG8(0x0225), 0x04 },
	{ CCI_REG8(0x0226), 0x00 },
	{ CCI_REG8(0x0227), 0x30 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x80 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x00a2), 0x00 },
	{ CCI_REG8(0x00a3), 0x00 },
	{ CCI_REG8(0x00ab), 0x00 },
	{ CCI_REG8(0x00ac), 0x00 },
	{ CCI_REG8(0x0089), 0x03 },
	{ CCI_REG8(0x0080), 0xd8 },
	{ CCI_REG8(0x004f), 0x0a },
	{ CCI_REG8(0x0050), 0x40 },
	{ CCI_REG8(0x0051), 0x20 },
	{ CCI_REG8(0x0052), 0x18 },
	{ CCI_REG8(0x0204), 0x04 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x00c0), 0x00 },
	{ CCI_REG8(0x0351), 0x01 },
	{ CCI_REG8(0x0352), 0x80 },
	{ CCI_REG8(0x0353), 0x00 },
	{ CCI_REG8(0x0354), 0x08 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x70 },
	{ CCI_REG8(0x034e), 0x09 },
	{ CCI_REG8(0x034f), 0x40 },
	{ CCI_REG8(0x0316), 0x01 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a70), 0x11 },
	{ CCI_REG8(0x0313), 0x80 },
	{ CCI_REG8(0x00e6), 0x11 },
	{ CCI_REG8(0x00e0), 0x20 },
	{ CCI_REG8(0x00e1), 0x10 },
	{ CCI_REG8(0x00e2), 0x20 },
	{ CCI_REG8(0x00e3), 0x0c },
	{ CCI_REG8(0x00e4), 0x30 },
	{ CCI_REG8(0x00e5), 0x08 },
	{ CCI_REG8(0x00a0), 0x11 },
	{ CCI_REG8(0x00c3), 0x00 },
	{ CCI_REG8(0x0121), 0x0e },
	{ CCI_REG8(0x0122), 0x0c },
	{ CCI_REG8(0x0123), 0x28 },
	{ CCI_REG8(0x0124), 0x02 },
	{ CCI_REG8(0x0125), 0x10 },
	{ CCI_REG8(0x0126), 0x0d },
	{ CCI_REG8(0x0129), 0x0c },
	{ CCI_REG8(0x012a), 0x12 },
	{ CCI_REG8(0x012b), 0x0e },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x0316), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
	{ CCI_REG8(0x0084), 0x10 },
	{ CCI_REG8(0x0102), 0x09 },
};

static const struct gc13a0_mode gc13a0_supported_modes[] = {
	{
		.width = 4208,
		.height = 3120,
		.hts = 5850,
		.vts = 3232,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 4208,
			.height = 3120,
		},
		.reg_list = {
			.regs = gc13a0_mode_4208x3120_regs,
			.num_regs = ARRAY_SIZE(gc13a0_mode_4208x3120_regs),
		},
	},
	{
		.width = 4208,
		.height = 2368,
		.hts = 5850,
		.vts = 3232,
		.crop = {
			.left = 0,
			.top = 376,
			.width = 4208,
			.height = 2368,
		},
		.reg_list = {
			.regs = gc13a0_mode_4208x2368_regs,
			.num_regs = ARRAY_SIZE(gc13a0_mode_4208x2368_regs),
		},
	},
};

static int gc13a0_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc13a0 *gc13a0 = container_of(ctrl->handler, struct gc13a0,
					     ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = gc13a0->mode->height + ctrl->val -
			  GC13A0_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(gc13a0->exposure,
					 gc13a0->exposure->minimum, max,
					 gc13a0->exposure->step,
					 min_t(s64, gc13a0->exposure->val, max));
	}

	if (!pm_runtime_get_if_in_use(gc13a0->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc13a0->regmap, GC13A0_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(gc13a0->regmap, GC13A0_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc13a0->regmap, GC13A0_REG_VTS,
			  (gc13a0->mode->height + ctrl->val) & ~1U, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		if (ctrl->val) {
			cci_write(gc13a0->regmap, GC13A0_REG_TEST_PATTERN,
				  0x01, &ret);
			cci_write(gc13a0->regmap, GC13A0_REG_TEST_PATTERN_MODE,
				  0x00, &ret);
		} else {
			cci_write(gc13a0->regmap, GC13A0_REG_TEST_PATTERN,
				  0x00, &ret);
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(gc13a0->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc13a0_ctrl_ops = {
	.s_ctrl = gc13a0_set_ctrl,
};

static int gc13a0_init_controls(struct gc13a0 *gc13a0)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &gc13a0->ctrl_handler;
	const struct gc13a0_mode *mode = gc13a0->mode;
	struct v4l2_fwnode_device_properties props;
	s64 hblank, vblank, exposure_max;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 9);

	gc13a0->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &gc13a0_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(gc13a0_link_freq_menu) - 1,
						   0, gc13a0_link_freq_menu);
	if (gc13a0->link_freq)
		gc13a0->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc13a0->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &gc13a0_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       GC13A0_PIXEL_RATE,
					       GC13A0_PIXEL_RATE, 1,
					       GC13A0_PIXEL_RATE);

	hblank = mode->hts - mode->width;
	gc13a0->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &gc13a0_ctrl_ops,
					   V4L2_CID_HBLANK, hblank, hblank, 1,
					   hblank);
	if (gc13a0->hblank)
		gc13a0->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	gc13a0->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &gc13a0_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   GC13A0_VTS_MAX - mode->height, 2,
					   vblank);

	exposure_max = mode->vts - GC13A0_EXPOSURE_MARGIN;
	gc13a0->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &gc13a0_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC13A0_EXPOSURE_MIN, exposure_max,
					     GC13A0_EXPOSURE_STEP,
					     min_t(s64, GC13A0_EXPOSURE_DEFAULT,
						   exposure_max));

	v4l2_ctrl_new_std(ctrl_hdlr, &gc13a0_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC13A0_AGAIN_MIN, GC13A0_AGAIN_MAX,
			  GC13A0_AGAIN_STEP, GC13A0_AGAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &gc13a0_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(gc13a0_test_pattern_menu) - 1,
				     0, 0, gc13a0_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(gc13a0->dev, &props);
	if (ret)
		goto err_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &gc13a0_ctrl_ops,
					      &props);
	if (ret)
		goto err_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto err_free_hdlr;
	}

	gc13a0->sd.ctrl_handler = ctrl_hdlr;
	return 0;

err_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	return ret;
}

static void gc13a0_update_blanking(struct gc13a0 *gc13a0)
{
	const struct gc13a0_mode *mode = gc13a0->mode;
	s64 hblank = mode->hts - mode->width;
	s64 vblank = mode->vts - mode->height;

	__v4l2_ctrl_modify_range(gc13a0->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(gc13a0->vblank, vblank,
				 GC13A0_VTS_MAX - mode->height, 2, vblank);
	__v4l2_ctrl_s_ctrl(gc13a0->vblank, vblank);
}

static int gc13a0_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc13a0 *gc13a0 = to_gc13a0(sd);
	const struct gc13a0_reg_list *reg_list = &gc13a0->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(gc13a0->dev);
	if (ret < 0)
		return ret;

	cci_multi_reg_write(gc13a0->regmap, gc13a0_init_regs,
			    ARRAY_SIZE(gc13a0_init_regs), &ret);
	cci_multi_reg_write(gc13a0->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(gc13a0->sd.ctrl_handler);
	if (ret)
		goto err_rpm_put;

	cci_write(gc13a0->regmap, GC13A0_REG_MODE_SELECT,
		  GC13A0_MODE_STREAMING, &ret);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	dev_err(gc13a0->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(gc13a0->dev);
	return ret;
}

static int gc13a0_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc13a0 *gc13a0 = to_gc13a0(sd);
	int ret = 0;

	cci_write(gc13a0->regmap, GC13A0_REG_MODE_SELECT,
		  GC13A0_MODE_STANDBY, &ret);
	if (ret)
		dev_err(gc13a0->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(gc13a0->dev);
	return ret;
}

static void gc13a0_update_pad_format(const struct gc13a0_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc13a0_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct gc13a0 *gc13a0 = to_gc13a0(sd);
	const struct gc13a0_mode *mode;

	mode = v4l2_find_nearest_size(gc13a0_supported_modes,
				      ARRAY_SIZE(gc13a0_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	gc13a0_update_pad_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && gc13a0->mode != mode) {
		gc13a0->mode = mode;
		gc13a0_update_blanking(gc13a0);
	}

	return 0;
}

static int gc13a0_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int gc13a0_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(gc13a0_supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = gc13a0_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = gc13a0_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;
	return 0;
}

static int gc13a0_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	struct gc13a0 *gc13a0 = to_gc13a0(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = gc13a0->mode->crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = GC13A0_NATIVE_WIDTH;
		sel->r.height = GC13A0_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gc13a0_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct gc13a0 *gc13a0 = to_gc13a0(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = gc13a0->mode->width,
			.height = gc13a0->mode->height,
		},
	};

	gc13a0_set_pad_format(sd, NULL, state, &fmt);
	return 0;
}

static const struct v4l2_subdev_video_ops gc13a0_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc13a0_pad_ops = {
	.set_fmt = gc13a0_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = gc13a0_get_selection,
	.enum_mbus_code = gc13a0_enum_mbus_code,
	.enum_frame_size = gc13a0_enum_frame_size,
	.enable_streams = gc13a0_enable_streams,
	.disable_streams = gc13a0_disable_streams,
};

static const struct v4l2_subdev_ops gc13a0_subdev_ops = {
	.video = &gc13a0_video_ops,
	.pad = &gc13a0_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc13a0_internal_ops = {
	.init_state = gc13a0_init_state,
};

static const struct media_entity_operations gc13a0_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int gc13a0_identify_sensor(struct gc13a0 *gc13a0)
{
	u64 val;
	int ret;

	ret = cci_read(gc13a0->regmap, GC13A0_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(gc13a0->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != GC13A0_CHIP_ID) {
		dev_err(gc13a0->dev, "chip id mismatch: expected 0x%x, got 0x%llx\n",
			GC13A0_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int gc13a0_check_hwcfg(struct gc13a0 *gc13a0)
{
	struct fwnode_handle *fwnode = dev_fwnode(gc13a0->dev), *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	unsigned long freq_bitmap;
	int ret;

	if (!fwnode)
		return -ENODEV;

	ep = fwnode_graph_get_next_endpoint(fwnode, NULL);
	if (!ep)
		return -EINVAL;

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != GC13A0_DATA_LANES) {
		dev_err(gc13a0->dev, "invalid number of lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(gc13a0->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       gc13a0_link_freq_menu,
				       ARRAY_SIZE(gc13a0_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int gc13a0_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc13a0 *gc13a0 = to_gc13a0(sd);
	int ret;

	gpiod_set_value_cansleep(gc13a0->reset_gpio, 1);

	ret = clk_prepare_enable(gc13a0->mclk);
	if (ret)
		return ret;

	usleep_range(5000, 5500);

	ret = regulator_enable(gc13a0->supplies[GC13A0_SUPPLY_DOVDD].consumer);
	if (ret)
		goto disable_mclk;
	usleep_range(5000, 5500);

	ret = regulator_enable(gc13a0->supplies[GC13A0_SUPPLY_DVDD].consumer);
	if (ret)
		goto disable_dovdd;
	usleep_range(5000, 5500);

	ret = regulator_enable(gc13a0->supplies[GC13A0_SUPPLY_AVDD].consumer);
	if (ret)
		goto disable_dvdd;
	usleep_range(5000, 5500);

	gpiod_set_value_cansleep(gc13a0->reset_gpio, 0);
	usleep_range(5000, 5500);

	return 0;

disable_dvdd:
	regulator_disable(gc13a0->supplies[GC13A0_SUPPLY_DVDD].consumer);
disable_dovdd:
	regulator_disable(gc13a0->supplies[GC13A0_SUPPLY_DOVDD].consumer);
disable_mclk:
	clk_disable_unprepare(gc13a0->mclk);
	return ret;
}

static int gc13a0_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc13a0 *gc13a0 = to_gc13a0(sd);

	gpiod_set_value_cansleep(gc13a0->reset_gpio, 1);
	usleep_range(1000, 1500);
	regulator_disable(gc13a0->supplies[GC13A0_SUPPLY_AVDD].consumer);
	regulator_disable(gc13a0->supplies[GC13A0_SUPPLY_DVDD].consumer);
	regulator_disable(gc13a0->supplies[GC13A0_SUPPLY_DOVDD].consumer);
	clk_disable_unprepare(gc13a0->mclk);

	return 0;
}

static int gc13a0_probe(struct i2c_client *client)
{
	struct gc13a0 *gc13a0;
	unsigned long freq;
	unsigned int i;
	int ret;

	gc13a0 = devm_kzalloc(&client->dev, sizeof(*gc13a0), GFP_KERNEL);
	if (!gc13a0)
		return -ENOMEM;

	gc13a0->dev = &client->dev;
	v4l2_i2c_subdev_init(&gc13a0->sd, client, &gc13a0_subdev_ops);

	gc13a0->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gc13a0->regmap))
		return dev_err_probe(gc13a0->dev, PTR_ERR(gc13a0->regmap),
				     "failed to init CCI\n");

	gc13a0->mclk = devm_v4l2_sensor_clk_get(gc13a0->dev, NULL);
	if (IS_ERR(gc13a0->mclk))
		return dev_err_probe(gc13a0->dev, PTR_ERR(gc13a0->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(gc13a0->mclk);
	if (freq != GC13A0_MCLK_FREQ_24MHZ)
		return dev_err_probe(gc13a0->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = gc13a0_check_hwcfg(gc13a0);
	if (ret)
		return dev_err_probe(gc13a0->dev, ret,
				     "failed to check HW configuration\n");

	gc13a0->reset_gpio = devm_gpiod_get(gc13a0->dev, "reset",
					    GPIOD_OUT_HIGH);
	if (IS_ERR(gc13a0->reset_gpio))
		return dev_err_probe(gc13a0->dev, PTR_ERR(gc13a0->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < GC13A0_NUM_SUPPLIES; i++)
		gc13a0->supplies[i].supply = gc13a0_supply_names[i];

	ret = devm_regulator_bulk_get(gc13a0->dev, GC13A0_NUM_SUPPLIES,
				      gc13a0->supplies);
	if (ret)
		return dev_err_probe(gc13a0->dev, ret,
				     "failed to get supply regulators\n");

	ret = gc13a0_power_on(gc13a0->dev);
	if (ret)
		return ret;

	ret = gc13a0_identify_sensor(gc13a0);
	if (ret)
		goto power_off;

	gc13a0->mode = &gc13a0_supported_modes[0];
	ret = gc13a0_init_controls(gc13a0);
	if (ret)
		goto power_off;

	gc13a0->sd.state_lock = gc13a0->ctrl_handler.lock;
	gc13a0->sd.internal_ops = &gc13a0_internal_ops;
	gc13a0->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc13a0->sd.entity.ops = &gc13a0_subdev_entity_ops;
	gc13a0->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc13a0->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc13a0->sd.entity, 1, &gc13a0->pad);
	if (ret)
		goto err_free_ctrl_handler;

	ret = v4l2_subdev_init_finalize(&gc13a0->sd);
	if (ret < 0)
		goto err_media_cleanup;

	pm_runtime_set_active(gc13a0->dev);
	pm_runtime_enable(gc13a0->dev);

	ret = v4l2_async_register_subdev_sensor(&gc13a0->sd);
	if (ret < 0)
		goto err_subdev_cleanup;

	pm_runtime_set_autosuspend_delay(gc13a0->dev, 1000);
	pm_runtime_use_autosuspend(gc13a0->dev);
	pm_runtime_idle(gc13a0->dev);

	return 0;

err_subdev_cleanup:
	v4l2_subdev_cleanup(&gc13a0->sd);
	pm_runtime_disable(gc13a0->dev);
	pm_runtime_set_suspended(gc13a0->dev);
err_media_cleanup:
	media_entity_cleanup(&gc13a0->sd.entity);
err_free_ctrl_handler:
	v4l2_ctrl_handler_free(gc13a0->sd.ctrl_handler);
power_off:
	gc13a0_power_off(gc13a0->dev);
	return ret;
}

static void gc13a0_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc13a0 *gc13a0 = to_gc13a0(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(gc13a0->dev);

	if (!pm_runtime_status_suspended(gc13a0->dev)) {
		gc13a0_power_off(gc13a0->dev);
		pm_runtime_set_suspended(gc13a0->dev);
	}
}

static const struct dev_pm_ops gc13a0_pm_ops = {
	SET_RUNTIME_PM_OPS(gc13a0_power_off, gc13a0_power_on, NULL)
};

static const struct of_device_id gc13a0_of_match[] = {
	{ .compatible = "galaxycore,gc13a0" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc13a0_of_match);

static struct i2c_driver gc13a0_i2c_driver = {
	.driver = {
		.name = "gc13a0",
		.pm = &gc13a0_pm_ops,
		.of_match_table = gc13a0_of_match,
	},
	.probe = gc13a0_probe,
	.remove = gc13a0_remove,
};
module_i2c_driver(gc13a0_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC13A0 image sensor driver");
MODULE_LICENSE("GPL");
