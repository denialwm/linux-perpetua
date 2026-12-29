// SPDX-License-Identifier: GPL-2.0
/*
 * GalaxyCore GC8054 8 megapixel raw sensor
 *
 * Register settings of the Realme 6 Pro's module, taken from its camera
 * sensor module data; control registers as in the MediaTek imgsensor driver
 * in Realme's kernel sources (gc8054_mipi_raw, GPL-2.0).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define GC8054_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC8054_CHIP_ID			0x8054

#define GC8054_REG_STREAM		CCI_REG8(0x0102)
#define GC8054_STREAM_ON		0x09
#define GC8054_REG_EXPOSURE		CCI_REG16(0x0202)
#define GC8054_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define GC8054_REG_FRAME_LENGTH		CCI_REG16(0x0340)

#define GC8054_EXT_CLK			24000000
#define GC8054_PIXEL_RATE		264960000LL
#define GC8054_VTS_MAX			0xfffe
#define GC8054_EXPOSURE_MIN		4
#define GC8054_EXPOSURE_MARGIN		16

/* 0x400 is 1x */
#define GC8054_GAIN_MIN			0x400
#define GC8054_GAIN_MAX			0x4000
#define GC8054_GAIN_DEF			0xc00	/* 3x */

/* The digital core runs at 1.2 V on a rail shared with a 1.05 V sensor */
#define GC8054_VDIG_UV			1200000

static const char * const gc8054_supply_names[] = {
	"vio",
	"vana",
	"vdig",
};

enum { GC8054_VIO, GC8054_VANA, GC8054_VDIG };

static const s64 gc8054_link_freqs[] = {
	662500000,	/* 3264x2448: 265 MP/s over two lanes */
	175200000,	/* 1632x1224: 70.08 MP/s */
};

static const struct cci_reg_sequence gc8054_init_regs[] = {
	{ CCI_REG8(0x031c), 0x60 },
	{ CCI_REG8(0x0320), 0xbb },
	{ CCI_REG8(0x0337), 0x05 },
	{ CCI_REG8(0x0335), 0x51 },
	{ CCI_REG8(0x0336), 0x8a },
	{ CCI_REG8(0x031a), 0x00 },
	{ CCI_REG8(0x0321), 0x10 },
	{ CCI_REG8(0x0327), 0x05 },
	{ CCI_REG8(0x0325), 0x41 },
	{ CCI_REG8(0x0326), 0x54 },
	{ CCI_REG8(0x0314), 0x01 },
	{ CCI_REG8(0x0315), 0xe9 },
	{ CCI_REG8(0x0317), 0x00 },
	{ CCI_REG8(0x0115), 0x10 },
	{ CCI_REG8(0x0180), 0x67 },
	{ CCI_REG8(0x0334), 0xc0 },
	{ CCI_REG8(0x0324), 0x44 },
	{ CCI_REG8(0x031c), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0288), 0x03 },
	{ CCI_REG8(0x0084), 0x30 },
	{ CCI_REG8(0x0265), 0x00 },
	{ CCI_REG8(0x04e0), 0x01 },
	{ CCI_REG8(0x0100), 0x01 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0342), 0x05 },
	{ CCI_REG8(0x0343), 0x20 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x06 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x04 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xd0 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x9c },
	{ CCI_REG8(0x0257), 0x06 },
	{ CCI_REG8(0x0290), 0x00 },
	{ CCI_REG8(0x0291), 0x00 },
	{ CCI_REG8(0x0292), 0x28 },
	{ CCI_REG8(0x0295), 0x10 },
	{ CCI_REG8(0x0213), 0x12 },
	{ CCI_REG8(0x02a9), 0x18 },
	{ CCI_REG8(0x0221), 0x22 },
	{ CCI_REG8(0x028b), 0x18 },
	{ CCI_REG8(0x028c), 0x18 },
	{ CCI_REG8(0x0229), 0x64 },
	{ CCI_REG8(0x024b), 0x16 },
	{ CCI_REG8(0x0255), 0x21 },
	{ CCI_REG8(0x0280), 0x38 },
	{ CCI_REG8(0x0500), 0x18 },
	{ CCI_REG8(0x0501), 0xd0 },
	{ CCI_REG8(0x0502), 0x15 },
	{ CCI_REG8(0x0211), 0x02 },
	{ CCI_REG8(0x0216), 0x06 },
	{ CCI_REG8(0x0219), 0x08 },
	{ CCI_REG8(0x021a), 0x04 },
	{ CCI_REG8(0x021f), 0x10 },
	{ CCI_REG8(0x0224), 0x00 },
	{ CCI_REG8(0x0234), 0x00 },
	{ CCI_REG8(0x0220), 0x15 },
	{ CCI_REG8(0x024a), 0x02 },
	{ CCI_REG8(0x0281), 0x30 },
	{ CCI_REG8(0x028f), 0x01 },
	{ CCI_REG8(0x0390), 0x6f },
	{ CCI_REG8(0x0392), 0x5c },
	{ CCI_REG8(0x0394), 0x20 },
	{ CCI_REG8(0x039a), 0x90 },
	{ CCI_REG8(0x0506), 0x19 },
	{ CCI_REG8(0x0514), 0x00 },
	{ CCI_REG8(0x0515), 0x1c },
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
	{ CCI_REG8(0x0317), 0x08 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0313), 0x00 },
	{ CCI_REG8(0x0a54), 0x04 },
	{ CCI_REG8(0x0a65), 0x05 },
	{ CCI_REG8(0x0a68), 0x11 },
	{ CCI_REG8(0x0a59), 0x00 },
	{ CCI_REG8(0x00be), 0x00 },
	{ CCI_REG8(0x00a9), 0x01 },
	{ CCI_REG8(0x00d7), 0xd0 },
	{ CCI_REG8(0x00d8), 0x0c },
	{ CCI_REG8(0x009c), 0x09 },
	{ CCI_REG8(0x009d), 0x9c },
	{ CCI_REG8(0x009e), 0x0c },
	{ CCI_REG8(0x009f), 0xd0 },
	{ CCI_REG8(0x0a82), 0x00 },
	{ CCI_REG8(0x0a83), 0x88 },
	{ CCI_REG8(0x0a84), 0x10 },
	{ CCI_REG8(0x0a85), 0x10 },
	{ CCI_REG8(0x0a88), 0x0a },
	{ CCI_REG8(0x0a89), 0x0d },
	{ CCI_REG8(0x0a8a), 0x20 },
	{ CCI_REG8(0x0a71), 0x52 },
	{ CCI_REG8(0x0a72), 0x12 },
	{ CCI_REG8(0x0a73), 0x60 },
	{ CCI_REG8(0x0a75), 0x41 },
	{ CCI_REG8(0x0a70), 0x07 },
	{ CCI_REG8(0x0313), 0x80 },
	{ CCI_REG8(0x0080), 0xd0 },
	{ CCI_REG8(0x0087), 0x53 },
	{ CCI_REG8(0x0089), 0x03 },
	{ CCI_REG8(0x0096), 0x82 },
	{ CCI_REG8(0x0040), 0x22 },
	{ CCI_REG8(0x0041), 0x20 },
	{ CCI_REG8(0x0043), 0x05 },
	{ CCI_REG8(0x0044), 0x00 },
	{ CCI_REG8(0x0046), 0x08 },
	{ CCI_REG8(0x0048), 0x01 },
	{ CCI_REG8(0x0049), 0xf0 },
	{ CCI_REG8(0x004a), 0x0f },
	{ CCI_REG8(0x004c), 0x0f },
	{ CCI_REG8(0x004d), 0x00 },
	{ CCI_REG8(0x0414), 0x80 },
	{ CCI_REG8(0x0415), 0x80 },
	{ CCI_REG8(0x0416), 0x80 },
	{ CCI_REG8(0x0417), 0x80 },
	{ CCI_REG8(0x009a), 0x40 },
	{ CCI_REG8(0x00c0), 0x80 },
	{ CCI_REG8(0x00c1), 0x80 },
	{ CCI_REG8(0x00c2), 0x02 },
	{ CCI_REG8(0x0470), 0x04 },
	{ CCI_REG8(0x0471), 0x1c },
	{ CCI_REG8(0x0472), 0x14 },
	{ CCI_REG8(0x0473), 0x12 },
	{ CCI_REG8(0x0474), 0x1a },
	{ CCI_REG8(0x0475), 0x1a },
	{ CCI_REG8(0x0476), 0x18 },
	{ CCI_REG8(0x0477), 0x16 },
	{ CCI_REG8(0x0480), 0x03 },
	{ CCI_REG8(0x0481), 0x03 },
	{ CCI_REG8(0x0482), 0x03 },
	{ CCI_REG8(0x0483), 0x03 },
	{ CCI_REG8(0x0484), 0x04 },
	{ CCI_REG8(0x0485), 0x04 },
	{ CCI_REG8(0x0486), 0x04 },
	{ CCI_REG8(0x0487), 0x04 },
	{ CCI_REG8(0x0478), 0x04 },
	{ CCI_REG8(0x0479), 0x10 },
	{ CCI_REG8(0x047a), 0x26 },
	{ CCI_REG8(0x047b), 0x38 },
	{ CCI_REG8(0x047c), 0x10 },
	{ CCI_REG8(0x047d), 0x20 },
	{ CCI_REG8(0x047e), 0x30 },
	{ CCI_REG8(0x047f), 0x60 },
	{ CCI_REG8(0x0488), 0x04 },
	{ CCI_REG8(0x0489), 0x04 },
	{ CCI_REG8(0x048a), 0x04 },
	{ CCI_REG8(0x048b), 0x04 },
	{ CCI_REG8(0x048c), 0x03 },
	{ CCI_REG8(0x048d), 0x03 },
	{ CCI_REG8(0x048e), 0x03 },
	{ CCI_REG8(0x048f), 0x03 },
};

static const struct cci_reg_sequence gc8054_3264x2448_regs[] = {
	{ CCI_REG8(0x031c), 0x60 },
	{ CCI_REG8(0x0320), 0xbb },
	{ CCI_REG8(0x0337), 0x05 },
	{ CCI_REG8(0x0335), 0x51 },
	{ CCI_REG8(0x0336), 0x8a },
	{ CCI_REG8(0x031a), 0x00 },
	{ CCI_REG8(0x0321), 0x10 },
	{ CCI_REG8(0x0327), 0x05 },
	{ CCI_REG8(0x0325), 0x41 },
	{ CCI_REG8(0x0326), 0x54 },
	{ CCI_REG8(0x0314), 0x01 },
	{ CCI_REG8(0x0315), 0xe9 },
	{ CCI_REG8(0x0317), 0x00 },
	{ CCI_REG8(0x0115), 0x10 },
	{ CCI_REG8(0x0180), 0x67 },
	{ CCI_REG8(0x0334), 0xc0 },
	{ CCI_REG8(0x0324), 0x44 },
	{ CCI_REG8(0x031c), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0202), 0x09 },
	{ CCI_REG8(0x0203), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xe4 },
	{ CCI_REG8(0x0342), 0x05 },
	{ CCI_REG8(0x0343), 0x20 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x06 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x04 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xd0 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x9c },
	{ CCI_REG8(0x0291), 0x00 },
	{ CCI_REG8(0x0292), 0x28 },
	{ CCI_REG8(0x0213), 0x12 },
	{ CCI_REG8(0x02a9), 0x18 },
	{ CCI_REG8(0x0221), 0x22 },
	{ CCI_REG8(0x028b), 0x18 },
	{ CCI_REG8(0x028c), 0x18 },
	{ CCI_REG8(0x0229), 0x64 },
	{ CCI_REG8(0x024b), 0x16 },
	{ CCI_REG8(0x0255), 0x21 },
	{ CCI_REG8(0x0280), 0x38 },
	{ CCI_REG8(0x021f), 0x10 },
	{ CCI_REG8(0x0224), 0x00 },
	{ CCI_REG8(0x0234), 0x00 },
	{ CCI_REG8(0x024a), 0x02 },
	{ CCI_REG8(0x039a), 0x90 },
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
	{ CCI_REG8(0x00d3), 0x00 },
	{ CCI_REG8(0x00d4), 0x00 },
	{ CCI_REG8(0x00d5), 0x00 },
	{ CCI_REG8(0x00d6), 0x00 },
	{ CCI_REG8(0x05a0), 0x83 },
	{ CCI_REG8(0x05a3), 0x06 },
	{ CCI_REG8(0x05a4), 0x04 },
	{ CCI_REG8(0x0597), 0x27 },
	{ CCI_REG8(0x059a), 0x00 },
	{ CCI_REG8(0x059b), 0x00 },
	{ CCI_REG8(0x059c), 0x01 },
	{ CCI_REG8(0x05ab), 0x09 },
	{ CCI_REG8(0x05ae), 0x00 },
	{ CCI_REG8(0x05af), 0x00 },
	{ CCI_REG8(0x05ac), 0x00 },
	{ CCI_REG8(0x05ad), 0x01 },
	{ CCI_REG8(0x05b1), 0x03 },
	{ CCI_REG8(0x05b1), 0x04 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x0c },
	{ CCI_REG8(0x05b1), 0x1c },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x12 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x06 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x14 },
	{ CCI_REG8(0x05b1), 0x18 },
	{ CCI_REG8(0x05b1), 0x18 },
	{ CCI_REG8(0x05b1), 0x19 },
	{ CCI_REG8(0x05b1), 0x40 },
	{ CCI_REG8(0x05b1), 0x14 },
	{ CCI_REG8(0x05b1), 0x38 },
	{ CCI_REG8(0x05b1), 0x29 },
	{ CCI_REG8(0x05b1), 0x40 },
	{ CCI_REG8(0x05b1), 0x08 },
	{ CCI_REG8(0x05b1), 0x38 },
	{ CCI_REG8(0x05b1), 0x29 },
	{ CCI_REG8(0x05b1), 0x40 },
	{ CCI_REG8(0x05b1), 0x08 },
	{ CCI_REG8(0x05b1), 0x38 },
	{ CCI_REG8(0x05b1), 0x29 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x08 },
	{ CCI_REG8(0x05b1), 0x68 },
	{ CCI_REG8(0x05b1), 0x41 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x08 },
	{ CCI_REG8(0x05b1), 0x88 },
	{ CCI_REG8(0x05b1), 0x51 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x01 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x01 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x01 },
	{ CCI_REG8(0x05b1), 0x94 },
	{ CCI_REG8(0x05b1), 0x03 },
	{ CCI_REG8(0x05b1), 0x01 },
	{ CCI_REG8(0x05b1), 0x02 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x02 },
	{ CCI_REG8(0x05b1), 0x02 },
	{ CCI_REG8(0x05b1), 0xd9 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x03 },
	{ CCI_REG8(0x05b1), 0x03 },
	{ CCI_REG8(0x05b1), 0xf8 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x04 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x9e },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x07 },
	{ CCI_REG8(0x05b1), 0xf0 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x0c },
	{ CCI_REG8(0x05b1), 0x0b },
	{ CCI_REG8(0x05b1), 0x3d },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x0d },
	{ CCI_REG8(0x05b1), 0x0f },
	{ CCI_REG8(0x05b1), 0xc6 },
	{ CCI_REG8(0x05b1), 0x09 },
	{ CCI_REG8(0x05b1), 0x6d },
	{ CCI_REG8(0x05ac), 0x01 },
	{ CCI_REG8(0x029f), 0xc4 },
	{ CCI_REG8(0x05a0), 0xc3 },
	{ CCI_REG8(0x02b0), 0x6d },
	{ CCI_REG8(0x0206), 0xc0 },
	{ CCI_REG8(0x02b3), 0x00 },
	{ CCI_REG8(0x02b4), 0x00 },
	{ CCI_REG8(0x0204), 0x04 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x0099), 0x00 },
	{ CCI_REG8(0x0351), 0x00 },
	{ CCI_REG8(0x0352), 0x06 },
	{ CCI_REG8(0x0353), 0x00 },
	{ CCI_REG8(0x0354), 0x08 },
	{ CCI_REG8(0x034c), 0x0c },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x09 },
	{ CCI_REG8(0x034f), 0x90 },
	{ CCI_REG8(0x0108), 0x08 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0181), 0x30 },
	{ CCI_REG8(0x0185), 0x01 },
	{ CCI_REG8(0x0186), 0x5f },
	{ CCI_REG8(0x0188), 0x00 },
	{ CCI_REG8(0x0121), 0x0b },
	{ CCI_REG8(0x0122), 0x0d },
	{ CCI_REG8(0x0123), 0x2f },
	{ CCI_REG8(0x0124), 0x01 },
	{ CCI_REG8(0x0125), 0x12 },
	{ CCI_REG8(0x0126), 0x05 },
	{ CCI_REG8(0x0129), 0x0c },
	{ CCI_REG8(0x012a), 0x13 },
	{ CCI_REG8(0x012b), 0x0f },
	{ CCI_REG8(0x0a70), 0x11 },
	{ CCI_REG8(0x0313), 0x80 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x00be), 0x01 },
	{ CCI_REG8(0x0317), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
	{ CCI_REG8(0x0084), 0x10 },
};

static const struct cci_reg_sequence gc8054_1632x1224_regs[] = {
	{ CCI_REG8(0x031c), 0x60 },
	{ CCI_REG8(0x0320), 0xbb },
	{ CCI_REG8(0x0337), 0x05 },
	{ CCI_REG8(0x0335), 0x59 },
	{ CCI_REG8(0x0336), 0x92 },
	{ CCI_REG8(0x031a), 0x01 },
	{ CCI_REG8(0x0321), 0x10 },
	{ CCI_REG8(0x0327), 0x05 },
	{ CCI_REG8(0x0325), 0x43 },
	{ CCI_REG8(0x0326), 0x54 },
	{ CCI_REG8(0x0314), 0x01 },
	{ CCI_REG8(0x0315), 0xe4 },
	{ CCI_REG8(0x0317), 0x00 },
	{ CCI_REG8(0x0115), 0x10 },
	{ CCI_REG8(0x0180), 0x67 },
	{ CCI_REG8(0x0334), 0xc0 },
	{ CCI_REG8(0x0324), 0x44 },
	{ CCI_REG8(0x031c), 0x00 },
	{ CCI_REG8(0x031c), 0x9f },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0x80 },
	{ CCI_REG8(0x0340), 0x04 },
	{ CCI_REG8(0x0341), 0xf2 },
	{ CCI_REG8(0x0342), 0x05 },
	{ CCI_REG8(0x0343), 0x20 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x06 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x04 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xd0 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x9c },
	{ CCI_REG8(0x0291), 0x00 },
	{ CCI_REG8(0x0292), 0x28 },
	{ CCI_REG8(0x0213), 0x14 },
	{ CCI_REG8(0x02a9), 0x18 },
	{ CCI_REG8(0x0221), 0x22 },
	{ CCI_REG8(0x028b), 0x18 },
	{ CCI_REG8(0x028c), 0x18 },
	{ CCI_REG8(0x0229), 0x64 },
	{ CCI_REG8(0x024b), 0x16 },
	{ CCI_REG8(0x0255), 0x21 },
	{ CCI_REG8(0x0280), 0x38 },
	{ CCI_REG8(0x021f), 0x18 },
	{ CCI_REG8(0x0224), 0x41 },
	{ CCI_REG8(0x0234), 0x20 },
	{ CCI_REG8(0x024a), 0x04 },
	{ CCI_REG8(0x039a), 0xc0 },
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
	{ CCI_REG8(0x00d3), 0x00 },
	{ CCI_REG8(0x00d4), 0x00 },
	{ CCI_REG8(0x00d5), 0x00 },
	{ CCI_REG8(0x00d6), 0x00 },
	{ CCI_REG8(0x05a0), 0x83 },
	{ CCI_REG8(0x05a3), 0x06 },
	{ CCI_REG8(0x05a4), 0x04 },
	{ CCI_REG8(0x0597), 0x27 },
	{ CCI_REG8(0x059a), 0x00 },
	{ CCI_REG8(0x059b), 0x00 },
	{ CCI_REG8(0x059c), 0x01 },
	{ CCI_REG8(0x05ab), 0x09 },
	{ CCI_REG8(0x05ae), 0x00 },
	{ CCI_REG8(0x05af), 0x00 },
	{ CCI_REG8(0x05ac), 0x00 },
	{ CCI_REG8(0x05ad), 0x01 },
	{ CCI_REG8(0x05b1), 0x03 },
	{ CCI_REG8(0x05b1), 0x04 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x0c },
	{ CCI_REG8(0x05b1), 0x1c },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x12 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x06 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x14 },
	{ CCI_REG8(0x05b1), 0x1c },
	{ CCI_REG8(0x05b1), 0x18 },
	{ CCI_REG8(0x05b1), 0x19 },
	{ CCI_REG8(0x05b1), 0x40 },
	{ CCI_REG8(0x05b1), 0x18 },
	{ CCI_REG8(0x05b1), 0x38 },
	{ CCI_REG8(0x05b1), 0x29 },
	{ CCI_REG8(0x05b1), 0x40 },
	{ CCI_REG8(0x05b1), 0x08 },
	{ CCI_REG8(0x05b1), 0x38 },
	{ CCI_REG8(0x05b1), 0x29 },
	{ CCI_REG8(0x05b1), 0x40 },
	{ CCI_REG8(0x05b1), 0x08 },
	{ CCI_REG8(0x05b1), 0x38 },
	{ CCI_REG8(0x05b1), 0x29 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x08 },
	{ CCI_REG8(0x05b1), 0x68 },
	{ CCI_REG8(0x05b1), 0x41 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x08 },
	{ CCI_REG8(0x05b1), 0x88 },
	{ CCI_REG8(0x05b1), 0x51 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x01 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x01 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x01 },
	{ CCI_REG8(0x05b1), 0x94 },
	{ CCI_REG8(0x05b1), 0x03 },
	{ CCI_REG8(0x05b1), 0x01 },
	{ CCI_REG8(0x05b1), 0x02 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x02 },
	{ CCI_REG8(0x05b1), 0x02 },
	{ CCI_REG8(0x05b1), 0xd9 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x03 },
	{ CCI_REG8(0x05b1), 0x03 },
	{ CCI_REG8(0x05b1), 0xf8 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x04 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x9e },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x05 },
	{ CCI_REG8(0x05b1), 0x07 },
	{ CCI_REG8(0x05b1), 0xf0 },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x0c },
	{ CCI_REG8(0x05b1), 0x0b },
	{ CCI_REG8(0x05b1), 0x3d },
	{ CCI_REG8(0x05b1), 0x00 },
	{ CCI_REG8(0x05b1), 0x0d },
	{ CCI_REG8(0x05b1), 0x0f },
	{ CCI_REG8(0x05b1), 0xc6 },
	{ CCI_REG8(0x05b1), 0x09 },
	{ CCI_REG8(0x05b1), 0x6d },
	{ CCI_REG8(0x05ac), 0x01 },
	{ CCI_REG8(0x029f), 0xc4 },
	{ CCI_REG8(0x05a0), 0xc3 },
	{ CCI_REG8(0x02b0), 0x6d },
	{ CCI_REG8(0x0206), 0xc0 },
	{ CCI_REG8(0x02b3), 0x00 },
	{ CCI_REG8(0x02b4), 0x00 },
	{ CCI_REG8(0x0204), 0x04 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x0099), 0x00 },
	{ CCI_REG8(0x0351), 0x00 },
	{ CCI_REG8(0x0352), 0x04 },
	{ CCI_REG8(0x0353), 0x00 },
	{ CCI_REG8(0x0354), 0x04 },
	{ CCI_REG8(0x034c), 0x06 },
	{ CCI_REG8(0x034d), 0x60 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0xc8 },
	{ CCI_REG8(0x0108), 0x08 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0181), 0x30 },
	{ CCI_REG8(0x0185), 0x01 },
	{ CCI_REG8(0x0188), 0x00 },
	{ CCI_REG8(0x0121), 0x02 },
	{ CCI_REG8(0x0122), 0x03 },
	{ CCI_REG8(0x0123), 0x09 },
	{ CCI_REG8(0x0124), 0x00 },
	{ CCI_REG8(0x0125), 0x08 },
	{ CCI_REG8(0x0126), 0x05 },
	{ CCI_REG8(0x0129), 0x03 },
	{ CCI_REG8(0x012a), 0x03 },
	{ CCI_REG8(0x012b), 0x05 },
	{ CCI_REG8(0x0a70), 0x11 },
	{ CCI_REG8(0x0313), 0x80 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0aff), 0x10 },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x00be), 0x01 },
	{ CCI_REG8(0x0317), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
	{ CCI_REG8(0x0084), 0x10 },
};

struct gc8054_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	unsigned int link_freq_index;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

static const struct gc8054_mode gc8054_modes[] = {
	{
		.width = 3264,
		.height = 2448,
		.hts = 5248,
		.vts = 2532,
		.link_freq_index = 0,
		.regs = gc8054_3264x2448_regs,
		.num_regs = ARRAY_SIZE(gc8054_3264x2448_regs),
	},
	{
		.width = 1632,
		.height = 1224,
		.hts = 5248,
		.vts = 1266,
		.link_freq_index = 1,
		.regs = gc8054_1632x1224_regs,
		.num_regs = ARRAY_SIZE(gc8054_1632x1224_regs),
	},
};

struct gc8054 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc8054_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct gc8054_mode *mode;
};

static inline struct gc8054 *to_gc8054(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc8054, sd);
}

static int gc8054_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc8054 *sensor = container_of(ctrl->handler, struct gc8054, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = sensor->mode->height + ctrl->val - GC8054_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure, sensor->exposure->minimum,
					 max, 1, min(sensor->exposure->default_value, max));
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, GC8054_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, GC8054_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, GC8054_REG_FRAME_LENGTH,
			  (sensor->mode->height + ctrl->val) & 0xfffe, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc8054_ctrl_ops = {
	.s_ctrl = gc8054_set_ctrl,
};

static void gc8054_update_mode_ctrls(struct gc8054 *sensor)
{
	const struct gc8054_mode *mode = sensor->mode;
	int hblank = mode->hts - mode->width;
	int vblank = mode->vts - mode->height;

	__v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	__v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(sensor->vblank, vblank,
				 GC8054_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
}

static int gc8054_init_ctrls(struct gc8054 *sensor)
{
	const struct gc8054_mode *mode = sensor->mode;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	int hblank = mode->hts - mode->width;
	int vblank = mode->vts - mode->height;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 9);

	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(gc8054_link_freqs) - 1,
						   mode->link_freq_index,
						   gc8054_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC8054_PIXEL_RATE,
			  GC8054_PIXEL_RATE, 1, GC8054_PIXEL_RATE);

	sensor->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(hdl, &gc8054_ctrl_ops, V4L2_CID_VBLANK,
					   vblank, GC8054_VTS_MAX - mode->height,
					   1, vblank);

	sensor->exposure = v4l2_ctrl_new_std(hdl, &gc8054_ctrl_ops,
					     V4L2_CID_EXPOSURE, GC8054_EXPOSURE_MIN,
					     mode->vts - GC8054_EXPOSURE_MARGIN, 1,
					     mode->vts - GC8054_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc8054_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC8054_GAIN_MIN, GC8054_GAIN_MAX, 1, GC8054_GAIN_DEF);

	v4l2_ctrl_new_fwnode_properties(hdl, &gc8054_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

static void gc8054_fill_format(const struct gc8054_mode *mode,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc8054_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	gc8054_fill_format(&gc8054_modes[0], v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static int gc8054_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;

	return 0;
}

static int gc8054_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(gc8054_modes) ||
	    fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = fse->max_width = gc8054_modes[fse->index].width;
	fse->min_height = fse->max_height = gc8054_modes[fse->index].height;

	return 0;
}

static int gc8054_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct gc8054 *sensor = to_gc8054(sd);
	const struct gc8054_mode *mode;

	mode = v4l2_find_nearest_size(gc8054_modes, ARRAY_SIZE(gc8054_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);
	gc8054_fill_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		sensor->mode = mode;
		gc8054_update_mode_ctrls(sensor);
	}

	return 0;
}

static int gc8054_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = 3264;
		sel->r.height = 2448;
		return 0;
	}

	return -EINVAL;
}

static int gc8054_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc8054 *sensor = to_gc8054(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	cci_multi_reg_write(sensor->regmap, gc8054_init_regs,
			    ARRAY_SIZE(gc8054_init_regs), &ret);
	cci_multi_reg_write(sensor->regmap, sensor->mode->regs,
			    sensor->mode->num_regs, &ret);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sensor->regmap, GC8054_REG_STREAM, GC8054_STREAM_ON, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put(sensor->dev);
	return ret;
}

static int gc8054_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc8054 *sensor = to_gc8054(sd);
	int ret;

	ret = cci_write(sensor->regmap, GC8054_REG_STREAM, 0x00, NULL);
	pm_runtime_put_sync(sensor->dev);

	return ret;
}

static const struct v4l2_subdev_video_ops gc8054_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc8054_pad_ops = {
	.enum_mbus_code = gc8054_enum_mbus_code,
	.enum_frame_size = gc8054_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc8054_set_fmt,
	.get_selection = gc8054_get_selection,
	.enable_streams = gc8054_enable_streams,
	.disable_streams = gc8054_disable_streams,
};

static const struct v4l2_subdev_ops gc8054_subdev_ops = {
	.video = &gc8054_video_ops,
	.pad = &gc8054_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc8054_internal_ops = {
	.init_state = gc8054_init_state,
};

static int gc8054_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc8054 *sensor = to_gc8054(sd);
	unsigned int tries;
	int ret;

	/*
	 * The digital rail is shared with a sensor that runs it at 1.05 V.
	 * Wait for one that briefly holds it, e.g. while probing.
	 */
	for (tries = 0; tries < 50; tries++) {
		ret = regulator_set_voltage(sensor->supplies[GC8054_VDIG].consumer,
					    GC8054_VDIG_UV, GC8054_VDIG_UV);
		if (ret != -EINVAL)
			break;
		msleep(20);
	}
	if (ret)
		return ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	if (ret) {
		/* Release the vreg_l2p voltage vote so the rail is not stranded */
		regulator_set_voltage(sensor->supplies[GC8054_VDIG].consumer, 0, INT_MAX);
		return ret;
	}

	ret = clk_prepare_enable(sensor->clk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
		regulator_set_voltage(sensor->supplies[GC8054_VDIG].consumer, 0, INT_MAX);
		return ret;
	}

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(sensor->powerdown_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(5000, 6000);

	return 0;
}

static int gc8054_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc8054 *sensor = to_gc8054(sd);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	gpiod_set_value_cansleep(sensor->powerdown_gpio, 1);
	clk_disable_unprepare(sensor->clk);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	/* Let the other users of the digital rail pick their voltage */
	regulator_set_voltage(sensor->supplies[GC8054_VDIG].consumer, 0, INT_MAX);

	return 0;
}

static int gc8054_check_endpoint(struct gc8054 *sensor)
{
	struct v4l2_fwnode_endpoint bus_cfg = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	unsigned long freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!ep)
		return dev_err_probe(sensor->dev, -EPROBE_DEFER, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 2) {
		ret = dev_err_probe(sensor->dev, -EINVAL, "only two data lanes are supported\n");
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(sensor->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       gc8054_link_freqs, ARRAY_SIZE(gc8054_link_freqs),
				       &freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int gc8054_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc8054 *sensor;
	unsigned int i;
	u64 id;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	sensor->mode = &gc8054_modes[0];

	ret = gc8054_check_endpoint(sensor);
	if (ret)
		return ret;

	sensor->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(dev, PTR_ERR(sensor->clk), "no clock\n");
	if (clk_get_rate(sensor->clk) != GC8054_EXT_CLK)
		dev_warn(dev, "settings are for a %d Hz clock, not %lu\n",
			 GC8054_EXT_CLK, clk_get_rate(sensor->clk));

	sensor->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return PTR_ERR(sensor->reset_gpio);

	sensor->powerdown_gpio = devm_gpiod_get_optional(dev, "powerdown", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->powerdown_gpio))
		return PTR_ERR(sensor->powerdown_gpio);

	for (i = 0; i < ARRAY_SIZE(gc8054_supply_names); i++)
		sensor->supplies[i].supply = gc8054_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies), sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc8054_subdev_ops);
	sensor->sd.internal_ops = &gc8054_internal_ops;

	ret = gc8054_power_on(dev);
	if (ret)
		return ret;

	ret = cci_read(sensor->regmap, GC8054_REG_CHIP_ID, &id, NULL);
	/* Power down right away: other sensors share the digital rail */
	gc8054_power_off(dev);
	if (ret || id != GC8054_CHIP_ID)
		return dev_err_probe(dev, ret ?: -ENODEV, "chip id %#llx, expected %#x\n",
				     id, GC8054_CHIP_ID);

	ret = gc8054_init_ctrls(sensor);
	if (ret)
		return ret;

	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_entity;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
	return ret;
}

static void gc8054_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc8054 *sensor = to_gc8054(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		gc8054_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc8054_pm_ops, gc8054_power_off,
				 gc8054_power_on, NULL);

static const struct of_device_id gc8054_of_match[] = {
	{ .compatible = "galaxycore,gc8054" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc8054_of_match);

static struct i2c_driver gc8054_driver = {
	.driver = {
		.name = "gc8054",
		.of_match_table = gc8054_of_match,
		.pm = pm_ptr(&gc8054_pm_ops),
	},
	.probe = gc8054_probe,
	.remove = gc8054_remove,
};
module_i2c_driver(gc8054_driver);

MODULE_DESCRIPTION("GalaxyCore GC8054 camera sensor driver");
MODULE_LICENSE("GPL");
