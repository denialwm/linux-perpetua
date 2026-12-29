// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX789 / IMX766 image sensor driver
 *
 * Register settings come from the OnePlus 9 Pro camera module data
 * (com.qti.sensormodule.lemonadep.{semco_imx789,sunny_imx766}.bin).
 * Both sensors talk MIPI C-PHY over three trios.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX789_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX789_MODE_STANDBY		0x00
#define IMX789_MODE_STREAMING		0x01

#define IMX789_REG_CHIP_ID		CCI_REG16(0x0016)

#define IMX789_REG_FLL			CCI_REG16(0x0340)
#define IMX789_FLL_MAX			0xffff

#define IMX789_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX789_EXPOSURE_MIN		8
#define IMX789_EXPOSURE_MARGIN		48

/* Sony gain code: gain = 1024 / (1024 - code), 16x at 960, 64x at 1008 */
#define IMX789_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX789_ANA_GAIN_MAX		960
#define IMX766_ANA_GAIN_MAX		1008

#define IMX789_REG_DIG_GAIN_GLOBAL	CCI_REG16(0x020e)
#define IMX789_DGTL_GAIN_MIN		0x0100
#define IMX789_DGTL_GAIN_MAX		0x0fff
#define IMX789_DGTL_GAIN_DEFAULT	0x0100

#define IMX789_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX789_REG_ORIENTATION		CCI_REG8(0x0101)

/* Quad sensitivity correction table loaded from EEPROM for 50 MP remosaic */
#define IMX766_REG_QSC			CCI_REG8(0xc800)
#define IMX766_QSC_SIZE			3072

#define IMX789_EXT_CLK			19200000

static const char * const imx789_supply_names[] = {
	"vio",
	"vana",
	"vana1",
	"vdig",
};

struct imx789_mode {
	u32 width;
	u32 height;
	u32 fll;
	u32 llp;
	struct v4l2_rect crop;
	unsigned int link_freq_index;
	u64 pixel_rate;
	bool remosaic;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx789_chip {
	const char *name;
	u16 id;
	const struct cci_reg_sequence *init_regs;
	unsigned int num_init_regs;
	const struct imx789_mode *modes;
	unsigned int num_modes;
	/* C-PHY: reported as half the symbol rate */
	const s64 *link_freqs;
	unsigned int num_link_freqs;
	u32 native_width;
	u32 native_height;
};

struct imx789 {
	struct device *dev;
	const struct imx789_chip *chip;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *clk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx789_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *analogue_gain;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	unsigned long link_freq_bitmap;
	u8 *qsc;
};

#define to_imx789(_sd) container_of(_sd, struct imx789, sd)

static const struct cci_reg_sequence imx789_init_regs[] = {
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x33f0), 0x09 },
	{ CCI_REG8(0x33f1), 0x05 },
	{ CCI_REG8(0x0111), 0x03 },
	{ CCI_REG8(0x3068), 0x00 },
	{ CCI_REG8(0x3069), 0x31 },
	{ CCI_REG8(0x306a), 0x00 },
	{ CCI_REG8(0x306b), 0x31 },
	{ CCI_REG8(0x306c), 0x00 },
	{ CCI_REG8(0x306d), 0x31 },
	{ CCI_REG8(0x306e), 0x00 },
	{ CCI_REG8(0x306f), 0x31 },
	{ CCI_REG8(0x3072), 0x00 },
	{ CCI_REG8(0x3073), 0x31 },
	{ CCI_REG8(0x3470), 0x10 },
	{ CCI_REG8(0x3471), 0xff },
	{ CCI_REG8(0x38f6), 0x00 },
	{ CCI_REG8(0x38f7), 0xe6 },
	{ CCI_REG8(0x38f8), 0x00 },
	{ CCI_REG8(0x38f9), 0xe6 },
	{ CCI_REG8(0x38fa), 0x00 },
	{ CCI_REG8(0x38fb), 0xcd },
	{ CCI_REG8(0x38fc), 0x00 },
	{ CCI_REG8(0x38fd), 0xcd },
	{ CCI_REG8(0x4327), 0x10 },
	{ CCI_REG8(0x4a58), 0x01 },
	{ CCI_REG8(0x5c33), 0x14 },
	{ CCI_REG8(0x5c3e), 0x14 },
	{ CCI_REG8(0x5c46), 0x11 },
	{ CCI_REG8(0x5c47), 0x11 },
	{ CCI_REG8(0x5c48), 0x14 },
	{ CCI_REG8(0x5d04), 0x00 },
	{ CCI_REG8(0x5d05), 0xec },
	{ CCI_REG8(0x5d0c), 0x07 },
	{ CCI_REG8(0x5d0d), 0xeb },
	{ CCI_REG8(0x5d22), 0x07 },
	{ CCI_REG8(0x5d23), 0x80 },
	{ CCI_REG8(0x5d2c), 0x07 },
	{ CCI_REG8(0x5d2d), 0xcd },
	{ CCI_REG8(0x5d32), 0x07 },
	{ CCI_REG8(0x5d33), 0x58 },
	{ CCI_REG8(0x5d34), 0x07 },
	{ CCI_REG8(0x5d35), 0xa8 },
	{ CCI_REG8(0x5d3c), 0x07 },
	{ CCI_REG8(0x5d3d), 0xb9 },
	{ CCI_REG8(0x5d42), 0x07 },
	{ CCI_REG8(0x5d43), 0x50 },
	{ CCI_REG8(0x5d48), 0x07 },
	{ CCI_REG8(0x5d49), 0xaf },
	{ CCI_REG8(0x5d4e), 0x07 },
	{ CCI_REG8(0x5d4f), 0x14 },
	{ CCI_REG8(0x5d54), 0x04 },
	{ CCI_REG8(0x5d55), 0x32 },
	{ CCI_REG8(0x5d58), 0x06 },
	{ CCI_REG8(0x5d59), 0x3e },
	{ CCI_REG8(0x5d5a), 0x04 },
	{ CCI_REG8(0x5d5b), 0x00 },
	{ CCI_REG8(0x5d5c), 0x05 },
	{ CCI_REG8(0x5d5d), 0x9b },
	{ CCI_REG8(0x5d5e), 0x04 },
	{ CCI_REG8(0x5d5f), 0x00 },
	{ CCI_REG8(0x5d60), 0x05 },
	{ CCI_REG8(0x5d61), 0x72 },
	{ CCI_REG8(0x5d62), 0x08 },
	{ CCI_REG8(0x5d66), 0x02 },
	{ CCI_REG8(0x5d68), 0x02 },
	{ CCI_REG8(0x5d6a), 0x02 },
	{ CCI_REG8(0x5d6b), 0x0a },
	{ CCI_REG8(0x5d6d), 0x01 },
	{ CCI_REG8(0x5d6f), 0x02 },
	{ CCI_REG8(0x5d72), 0x02 },
	{ CCI_REG8(0x5d76), 0x01 },
	{ CCI_REG8(0x5d78), 0x02 },
	{ CCI_REG8(0x5d7c), 0x02 },
	{ CCI_REG8(0x5d7d), 0x08 },
	{ CCI_REG8(0x5d7f), 0x02 },
	{ CCI_REG8(0x5d81), 0x02 },
	{ CCI_REG8(0x5d83), 0x02 },
	{ CCI_REG8(0x5d85), 0x04 },
	{ CCI_REG8(0x5d86), 0x08 },
	{ CCI_REG8(0x5d88), 0x02 },
	{ CCI_REG8(0x5d8a), 0x02 },
	{ CCI_REG8(0x5d8d), 0x04 },
	{ CCI_REG8(0x5d8f), 0x04 },
	{ CCI_REG8(0x5d91), 0x04 },
	{ CCI_REG8(0x5d93), 0x04 },
	{ CCI_REG8(0x5d95), 0x02 },
	{ CCI_REG8(0x5d97), 0x04 },
	{ CCI_REG8(0x5d98), 0x0c },
	{ CCI_REG8(0x5d9a), 0x07 },
	{ CCI_REG8(0x5d9c), 0x08 },
	{ CCI_REG8(0x5d9e), 0x06 },
	{ CCI_REG8(0x5da0), 0x08 },
	{ CCI_REG8(0x5da1), 0x0c },
	{ CCI_REG8(0x5da3), 0x08 },
	{ CCI_REG8(0x5da5), 0x08 },
	{ CCI_REG8(0x5da8), 0x06 },
	{ CCI_REG8(0x5daa), 0x05 },
	{ CCI_REG8(0x5dac), 0x06 },
	{ CCI_REG8(0x5dae), 0x08 },
	{ CCI_REG8(0x5db0), 0x05 },
	{ CCI_REG8(0x5db2), 0x06 },
	{ CCI_REG8(0x5db5), 0x0c },
	{ CCI_REG8(0x5db7), 0x0c },
	{ CCI_REG8(0x5db9), 0x08 },
	{ CCI_REG8(0x5dbb), 0x0b },
	{ CCI_REG8(0x5dbc), 0x0a },
	{ CCI_REG8(0x5dbe), 0x0e },
	{ CCI_REG8(0x5dc0), 0x09 },
	{ CCI_REG8(0x5dc3), 0x0a },
	{ CCI_REG8(0x5dc5), 0x09 },
	{ CCI_REG8(0x5dc7), 0x08 },
	{ CCI_REG8(0x5dc9), 0x0b },
	{ CCI_REG8(0x5dcb), 0x09 },
	{ CCI_REG8(0x5dcd), 0x0a },
	{ CCI_REG8(0x5dce), 0x0d },
	{ CCI_REG8(0x5dcf), 0x0d },
	{ CCI_REG8(0x5dd0), 0x0a },
	{ CCI_REG8(0x5dd1), 0x0c },
	{ CCI_REG8(0x5dd2), 0x10 },
	{ CCI_REG8(0x5dd3), 0x0c },
	{ CCI_REG8(0x5dd6), 0x0a },
	{ CCI_REG8(0x5dd8), 0x09 },
	{ CCI_REG8(0x5dda), 0x09 },
	{ CCI_REG8(0x5ddc), 0x0b },
	{ CCI_REG8(0x5dde), 0x0a },
	{ CCI_REG8(0x5de0), 0x0a },
	{ CCI_REG8(0x5de1), 0x1b },
	{ CCI_REG8(0x5de2), 0x1b },
	{ CCI_REG8(0x5de3), 0x15 },
	{ CCI_REG8(0x5de4), 0x16 },
	{ CCI_REG8(0x5de5), 0x15 },
	{ CCI_REG8(0x5de6), 0x17 },
	{ CCI_REG8(0x5de9), 0x20 },
	{ CCI_REG8(0x5deb), 0x1f },
	{ CCI_REG8(0x5ded), 0x20 },
	{ CCI_REG8(0x5def), 0x20 },
	{ CCI_REG8(0x5df1), 0x20 },
	{ CCI_REG8(0x5df3), 0x20 },
	{ CCI_REG8(0x5df4), 0x35 },
	{ CCI_REG8(0x5df5), 0x35 },
	{ CCI_REG8(0x5df6), 0x33 },
	{ CCI_REG8(0x5df7), 0x39 },
	{ CCI_REG8(0x5df8), 0x36 },
	{ CCI_REG8(0x5df9), 0x35 },
	{ CCI_REG8(0x5dfa), 0x5e },
	{ CCI_REG8(0x5dfb), 0x5f },
	{ CCI_REG8(0x5dfc), 0x5e },
	{ CCI_REG8(0x5dfd), 0x5f },
	{ CCI_REG8(0x5dfe), 0x55 },
	{ CCI_REG8(0x5dff), 0x52 },
	{ CCI_REG8(0x5e00), 0x50 },
	{ CCI_REG8(0x5e02), 0x27 },
	{ CCI_REG8(0x5e04), 0x29 },
	{ CCI_REG8(0x5e06), 0x22 },
	{ CCI_REG8(0x5e08), 0x22 },
	{ CCI_REG8(0x5e09), 0x41 },
	{ CCI_REG8(0x5e0b), 0x23 },
	{ CCI_REG8(0x5e0d), 0x1f },
	{ CCI_REG8(0x5e10), 0x14 },
	{ CCI_REG8(0x5e12), 0x16 },
	{ CCI_REG8(0x5e14), 0x10 },
	{ CCI_REG8(0x5e16), 0x14 },
	{ CCI_REG8(0x5e18), 0x11 },
	{ CCI_REG8(0x5e1a), 0x0e },
	{ CCI_REG8(0x5e1b), 0x52 },
	{ CCI_REG8(0x5e1d), 0x24 },
	{ CCI_REG8(0x5e1f), 0x25 },
	{ CCI_REG8(0x5e21), 0x1f },
	{ CCI_REG8(0x5e23), 0x23 },
	{ CCI_REG8(0x5e24), 0x42 },
	{ CCI_REG8(0x5e26), 0x23 },
	{ CCI_REG8(0x5e28), 0x22 },
	{ CCI_REG8(0x5e2b), 0x14 },
	{ CCI_REG8(0x5e2d), 0x15 },
	{ CCI_REG8(0x5e2f), 0x10 },
	{ CCI_REG8(0x5e31), 0x15 },
	{ CCI_REG8(0x5e33), 0x10 },
	{ CCI_REG8(0x5e35), 0x0a },
	{ CCI_REG8(0x5e36), 0x7f },
	{ CCI_REG8(0x5e38), 0x4d },
	{ CCI_REG8(0x5e3a), 0x51 },
	{ CCI_REG8(0x5e3c), 0x41 },
	{ CCI_REG8(0x5e3e), 0x48 },
	{ CCI_REG8(0x5e3f), 0x62 },
	{ CCI_REG8(0x5e41), 0x4e },
	{ CCI_REG8(0x5e43), 0x4c },
	{ CCI_REG8(0x5e46), 0x2a },
	{ CCI_REG8(0x5e48), 0x2a },
	{ CCI_REG8(0x5e4a), 0x26 },
	{ CCI_REG8(0x5e4c), 0x2b },
	{ CCI_REG8(0x5e4e), 0x2c },
	{ CCI_REG8(0x5e50), 0x28 },
	{ CCI_REG8(0x5e51), 0x7f },
	{ CCI_REG8(0x5e53), 0x6f },
	{ CCI_REG8(0x5e55), 0x7f },
	{ CCI_REG8(0x5e57), 0x63 },
	{ CCI_REG8(0x5e59), 0x6f },
	{ CCI_REG8(0x5e5a), 0x67 },
	{ CCI_REG8(0x5e5c), 0x7f },
	{ CCI_REG8(0x5e5e), 0x7f },
	{ CCI_REG8(0x5e61), 0x44 },
	{ CCI_REG8(0x5e63), 0x44 },
	{ CCI_REG8(0x5e65), 0x3d },
	{ CCI_REG8(0x5e67), 0x44 },
	{ CCI_REG8(0x5e69), 0x40 },
	{ CCI_REG8(0x5e6b), 0x3d },
	{ CCI_REG8(0x5e6c), 0x7f },
	{ CCI_REG8(0x5e6d), 0x7f },
	{ CCI_REG8(0x5e6e), 0x6a },
	{ CCI_REG8(0x5e6f), 0x77 },
	{ CCI_REG8(0x5e70), 0x7f },
	{ CCI_REG8(0x5e71), 0x72 },
	{ CCI_REG8(0x5e74), 0x44 },
	{ CCI_REG8(0x5e76), 0x44 },
	{ CCI_REG8(0x5e78), 0x3e },
	{ CCI_REG8(0x5e7a), 0x47 },
	{ CCI_REG8(0x5e7c), 0x40 },
	{ CCI_REG8(0x5e7e), 0x3f },
	{ CCI_REG8(0x5e7f), 0x7f },
	{ CCI_REG8(0x5e80), 0x7f },
	{ CCI_REG8(0x5e81), 0x7f },
	{ CCI_REG8(0x5e82), 0x7f },
	{ CCI_REG8(0x5e83), 0x7f },
	{ CCI_REG8(0x5e84), 0x7f },
	{ CCI_REG8(0x5e87), 0x57 },
	{ CCI_REG8(0x5e89), 0x57 },
	{ CCI_REG8(0x5e8b), 0x4e },
	{ CCI_REG8(0x5e8d), 0x5b },
	{ CCI_REG8(0x5e8f), 0x57 },
	{ CCI_REG8(0x5e91), 0x5a },
	{ CCI_REG8(0x5e92), 0x7f },
	{ CCI_REG8(0x5e93), 0x7d },
	{ CCI_REG8(0x5e94), 0x7f },
	{ CCI_REG8(0x5e95), 0x7f },
	{ CCI_REG8(0x5e96), 0x7f },
	{ CCI_REG8(0x5e97), 0x7f },
	{ CCI_REG8(0x5e98), 0x7f },
	{ CCI_REG8(0x5e99), 0x7f },
	{ CCI_REG8(0x5e9a), 0x7f },
	{ CCI_REG8(0x5e9b), 0x7f },
	{ CCI_REG8(0x5e9c), 0x7f },
	{ CCI_REG8(0x5e9d), 0x7f },
	{ CCI_REG8(0x60cf), 0x08 },
	{ CCI_REG8(0x60e6), 0x04 },
	{ CCI_REG8(0x61d6), 0x46 },
	{ CCI_REG8(0x61d8), 0x28 },
	{ CCI_REG8(0x61da), 0x2d },
	{ CCI_REG8(0x61dc), 0x1e },
	{ CCI_REG8(0x61de), 0x19 },
	{ CCI_REG8(0x61df), 0x5a },
	{ CCI_REG8(0x61e1), 0x05 },
	{ CCI_REG8(0x61e3), 0x05 },
	{ CCI_REG8(0x61e6), 0x32 },
	{ CCI_REG8(0x61e8), 0x32 },
	{ CCI_REG8(0x61ea), 0x1e },
	{ CCI_REG8(0x61ec), 0x19 },
	{ CCI_REG8(0x61ee), 0x05 },
	{ CCI_REG8(0x61f0), 0x05 },
	{ CCI_REG8(0x61f1), 0x46 },
	{ CCI_REG8(0x61f3), 0x3c },
	{ CCI_REG8(0x61f5), 0x41 },
	{ CCI_REG8(0x61f7), 0x50 },
	{ CCI_REG8(0x61f9), 0x3c },
	{ CCI_REG8(0x61fa), 0x5a },
	{ CCI_REG8(0x61fc), 0x0f },
	{ CCI_REG8(0x61fe), 0x0f },
	{ CCI_REG8(0x6201), 0x46 },
	{ CCI_REG8(0x6203), 0x46 },
	{ CCI_REG8(0x6205), 0x50 },
	{ CCI_REG8(0x6207), 0x3c },
	{ CCI_REG8(0x6209), 0x0f },
	{ CCI_REG8(0x620b), 0x0f },
	{ CCI_REG8(0x64a8), 0x09 },
	{ CCI_REG8(0x64aa), 0x09 },
	{ CCI_REG8(0x64c0), 0x09 },
	{ CCI_REG8(0x64c1), 0x09 },
	{ CCI_REG8(0x66d0), 0x20 },
	{ CCI_REG8(0x66d2), 0x20 },
	{ CCI_REG8(0x66d4), 0x21 },
	{ CCI_REG8(0x66d6), 0x20 },
	{ CCI_REG8(0x66d8), 0x22 },
	{ CCI_REG8(0x66d9), 0x21 },
	{ CCI_REG8(0x66db), 0x13 },
	{ CCI_REG8(0x66dd), 0x13 },
	{ CCI_REG8(0x66e0), 0x0e },
	{ CCI_REG8(0x66e2), 0x0f },
	{ CCI_REG8(0x66e4), 0x13 },
	{ CCI_REG8(0x66e6), 0x16 },
	{ CCI_REG8(0x66e8), 0x0c },
	{ CCI_REG8(0x66ea), 0x0c },
	{ CCI_REG8(0x66eb), 0x21 },
	{ CCI_REG8(0x66ed), 0x1f },
	{ CCI_REG8(0x66ef), 0x21 },
	{ CCI_REG8(0x66f1), 0x22 },
	{ CCI_REG8(0x66f3), 0x22 },
	{ CCI_REG8(0x66f6), 0x19 },
	{ CCI_REG8(0x66f8), 0x19 },
	{ CCI_REG8(0x66fb), 0x17 },
	{ CCI_REG8(0x66fd), 0x16 },
	{ CCI_REG8(0x66ff), 0x1a },
	{ CCI_REG8(0x6701), 0x1a },
	{ CCI_REG8(0x6703), 0x13 },
	{ CCI_REG8(0x6705), 0x14 },
	{ CCI_REG8(0x6706), 0x20 },
	{ CCI_REG8(0x6708), 0x1a },
	{ CCI_REG8(0x670a), 0x1e },
	{ CCI_REG8(0x670c), 0x20 },
	{ CCI_REG8(0x670e), 0x21 },
	{ CCI_REG8(0x670f), 0x23 },
	{ CCI_REG8(0x6711), 0x1f },
	{ CCI_REG8(0x6713), 0x1f },
	{ CCI_REG8(0x6716), 0x1e },
	{ CCI_REG8(0x6718), 0x1e },
	{ CCI_REG8(0x671a), 0x20 },
	{ CCI_REG8(0x671c), 0x21 },
	{ CCI_REG8(0x671e), 0x1c },
	{ CCI_REG8(0x6720), 0x1b },
	{ CCI_REG8(0x6723), 0x1a },
	{ CCI_REG8(0x6725), 0x23 },
	{ CCI_REG8(0x672c), 0x23 },
	{ CCI_REG8(0x6739), 0x23 },
	{ CCI_REG8(0x673b), 0x23 },
	{ CCI_REG8(0x673e), 0x21 },
	{ CCI_REG8(0x6767), 0x1e },
	{ CCI_REG8(0x6769), 0x17 },
	{ CCI_REG8(0x676f), 0x1f },
	{ CCI_REG8(0x6771), 0x1a },
	{ CCI_REG8(0x6782), 0x21 },
	{ CCI_REG8(0x6784), 0x1f },
	{ CCI_REG8(0x678c), 0x21 },
	{ CCI_REG8(0x6850), 0x02 },
	{ CCI_REG8(0x6851), 0x02 },
	{ CCI_REG8(0x6853), 0x02 },
	{ CCI_REG8(0x6855), 0x02 },
	{ CCI_REG8(0x6857), 0x02 },
	{ CCI_REG8(0x6858), 0x02 },
	{ CCI_REG8(0x6859), 0x02 },
	{ CCI_REG8(0x685b), 0x02 },
	{ CCI_REG8(0x685d), 0x02 },
	{ CCI_REG8(0x685f), 0x02 },
	{ CCI_REG8(0x6860), 0x02 },
	{ CCI_REG8(0x6861), 0x02 },
	{ CCI_REG8(0x6863), 0x02 },
	{ CCI_REG8(0x6865), 0x02 },
	{ CCI_REG8(0x6867), 0x02 },
	{ CCI_REG8(0x6868), 0x02 },
	{ CCI_REG8(0x6869), 0x02 },
	{ CCI_REG8(0x686b), 0x02 },
	{ CCI_REG8(0x686d), 0x02 },
	{ CCI_REG8(0x686f), 0x02 },
	{ CCI_REG8(0x6870), 0x02 },
	{ CCI_REG8(0x6871), 0x02 },
	{ CCI_REG8(0x6873), 0x02 },
	{ CCI_REG8(0x6875), 0x02 },
	{ CCI_REG8(0x6876), 0x02 },
	{ CCI_REG8(0x6877), 0x02 },
	{ CCI_REG8(0x6879), 0x02 },
	{ CCI_REG8(0x687b), 0x02 },
	{ CCI_REG8(0x687c), 0x02 },
	{ CCI_REG8(0x687d), 0x02 },
	{ CCI_REG8(0x7d62), 0x01 },
	{ CCI_REG8(0x7d63), 0x00 },
	{ CCI_REG8(0x9002), 0x0a },
	{ CCI_REG8(0x9004), 0x02 },
	{ CCI_REG8(0x9200), 0x7c },
	{ CCI_REG8(0x9201), 0xe0 },
	{ CCI_REG8(0x9202), 0x30 },
	{ CCI_REG8(0x9203), 0xe2 },
	{ CCI_REG8(0x9204), 0x30 },
	{ CCI_REG8(0x9205), 0xe3 },
	{ CCI_REG8(0x9206), 0x30 },
	{ CCI_REG8(0x9207), 0xe4 },
	{ CCI_REG8(0x9208), 0x30 },
	{ CCI_REG8(0x9209), 0xe5 },
	{ CCI_REG8(0x920a), 0xb0 },
	{ CCI_REG8(0x920b), 0xf0 },
	{ CCI_REG8(0x920c), 0xb0 },
	{ CCI_REG8(0x920d), 0xf1 },
	{ CCI_REG8(0x920e), 0xb0 },
	{ CCI_REG8(0x920f), 0xf9 },
	{ CCI_REG8(0x9210), 0xb0 },
	{ CCI_REG8(0x9211), 0xfa },
	{ CCI_REG8(0x9212), 0xb0 },
	{ CCI_REG8(0x9213), 0xf5 },
	{ CCI_REG8(0x9214), 0x59 },
	{ CCI_REG8(0x9215), 0xbd },
	{ CCI_REG8(0x9216), 0x40 },
	{ CCI_REG8(0x9217), 0x1a },
	{ CCI_REG8(0xb010), 0x03 },
	{ CCI_REG8(0xb137), 0xc0 },
	{ CCI_REG8(0xb194), 0x06 },
	{ CCI_REG8(0xbcaf), 0x01 },
	{ CCI_REG8(0x32d9), 0x01 },
	{ CCI_REG8(0x3533), 0x10 },
	{ CCI_REG8(0xa201), 0x0a },
	{ CCI_REG8(0xa202), 0x0a },
	{ CCI_REG8(0xa208), 0x02 },
	{ CCI_REG8(0xa249), 0x0a },
	{ CCI_REG8(0xa24a), 0x0a },
	{ CCI_REG8(0xa250), 0x02 },
	{ CCI_REG8(0xa291), 0x0a },
	{ CCI_REG8(0xa292), 0x0a },
	{ CCI_REG8(0xa298), 0x02 },
	{ CCI_REG8(0xad13), 0x20 },
	{ CCI_REG8(0xad15), 0x20 },
	{ CCI_REG8(0xad2e), 0x01 },
	{ CCI_REG8(0xad30), 0x01 },
	{ CCI_REG8(0xad32), 0x01 },
	{ CCI_REG8(0xbbb4), 0x00 },
	{ CCI_REG8(0xbbb5), 0x00 },
	{ CCI_REG8(0xbbb6), 0x00 },
	{ CCI_REG8(0xe1a9), 0x30 },
	{ CCI_REG8(0xe1ab), 0x30 },
	{ CCI_REG8(0xe1ad), 0x30 },
	{ CCI_REG8(0xe810), 0x03 },
	{ CCI_REG8(0xe811), 0xd4 },
	{ CCI_REG8(0xec96), 0x00 },
	{ CCI_REG8(0xec98), 0x00 },
	{ CCI_REG8(0xec99), 0x00 },
	{ CCI_REG8(0xec9e), 0x00 },
	{ CCI_REG8(0xec9f), 0x00 },
	{ CCI_REG8(0xeca0), 0x00 },
	{ CCI_REG8(0xeca8), 0x03 },
	{ CCI_REG8(0xeca9), 0xff },
	{ CCI_REG8(0xecaa), 0x03 },
	{ CCI_REG8(0xecab), 0xff },
	{ CCI_REG8(0xecac), 0x03 },
	{ CCI_REG8(0xecad), 0xff },
	{ CCI_REG8(0xecae), 0x00 },
	{ CCI_REG8(0xecaf), 0x00 },
	{ CCI_REG8(0xecb0), 0x00 },
	{ CCI_REG8(0xecb1), 0x00 },
	{ CCI_REG8(0xecb2), 0x00 },
	{ CCI_REG8(0xecb3), 0x00 },
	{ CCI_REG8(0xecb4), 0x00 },
	{ CCI_REG8(0xecb5), 0x00 },
	{ CCI_REG8(0xecb6), 0x00 },
	{ CCI_REG8(0xecb7), 0x00 },
	{ CCI_REG8(0xecb8), 0x00 },
	{ CCI_REG8(0xecb9), 0x00 },
	{ CCI_REG8(0xecba), 0x03 },
	{ CCI_REG8(0xecbb), 0xff },
	{ CCI_REG8(0xecbc), 0x03 },
	{ CCI_REG8(0xecbd), 0xff },
	{ CCI_REG8(0xecbe), 0x03 },
	{ CCI_REG8(0xecbf), 0xff },
	{ CCI_REG8(0xecc0), 0x03 },
	{ CCI_REG8(0xecc1), 0xff },
	{ CCI_REG8(0xecc2), 0x03 },
	{ CCI_REG8(0xecc3), 0xff },
	{ CCI_REG8(0xecc4), 0x03 },
	{ CCI_REG8(0xecc5), 0xff },
	{ CCI_REG8(0xecc6), 0x00 },
	{ CCI_REG8(0xee07), 0xc8 },
	{ CCI_REG8(0xee09), 0xc8 },
	{ CCI_REG8(0xee0b), 0xc8 },
	{ CCI_REG8(0xee12), 0x01 },
	{ CCI_REG8(0xee13), 0x2c },
	{ CCI_REG8(0xee14), 0x01 },
	{ CCI_REG8(0xee15), 0x2c },
	{ CCI_REG8(0xee16), 0x01 },
	{ CCI_REG8(0xee17), 0x2c },
	{ CCI_REG8(0x0106), 0x01 },
	{ CCI_REG8(0x3075), 0x30 },
	{ CCI_REG8(0x3071), 0x30 },
	{ CCI_REG8(0x3069), 0x30 },
	{ CCI_REG8(0x306b), 0x30 },
	{ CCI_REG8(0x306d), 0x30 },
	{ CCI_REG8(0x306f), 0x30 },
	{ CCI_REG8(0x3073), 0x30 },
	{ CCI_REG8(0x9004), 0x03 },
	{ CCI_REG8(0x9218), 0x86 },
	{ CCI_REG8(0x9219), 0x55 },
	{ CCI_REG8(0xb147), 0x40 },
};

/* 4000x3008, 2x2 binned, 30 fps */
static const struct cci_reg_sequence imx789_mode_4000x3008_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0342), 0x49 },
	{ CCI_REG8(0x0343), 0xc0 },
	{ CCI_REG8(0x0340), 0x0c },
	{ CCI_REG8(0x0341), 0x48 },
	{ CCI_REG8(0x0344), 0x01 },
	{ CCI_REG8(0x0345), 0x60 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x20 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x17 },
	{ CCI_REG8(0x034b), 0x7f },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3005), 0x02 },
	{ CCI_REG8(0x3108), 0x0a },
	{ CCI_REG8(0x3120), 0x04 },
	{ CCI_REG8(0x3121), 0x01 },
	{ CCI_REG8(0x3200), 0x41 },
	{ CCI_REG8(0x3201), 0x41 },
	{ CCI_REG8(0x32d5), 0x00 },
	{ CCI_REG8(0x350c), 0x00 },
	{ CCI_REG8(0x350d), 0x00 },
	{ CCI_REG8(0x3845), 0x01 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f },
	{ CCI_REG8(0x040d), 0xa0 },
	{ CCI_REG8(0x040e), 0x0b },
	{ CCI_REG8(0x040f), 0xc0 },
	{ CCI_REG8(0x034c), 0x0f },
	{ CCI_REG8(0x034d), 0xa0 },
	{ CCI_REG8(0x034e), 0x0b },
	{ CCI_REG8(0x034f), 0xc0 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xae },
	{ CCI_REG8(0x030b), 0x04 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x90 },
	{ CCI_REG8(0x30e8), 0x01 },
	{ CCI_REG8(0x3110), 0x01 },
	{ CCI_REG8(0x3111), 0xc4 },
	{ CCI_REG8(0x3114), 0x01 },
	{ CCI_REG8(0x3115), 0xc4 },
	{ CCI_REG8(0x3118), 0x01 },
	{ CCI_REG8(0x3119), 0xc4 },
	{ CCI_REG8(0x319c), 0x01 },
	{ CCI_REG8(0x3800), 0x01 },
	{ CCI_REG8(0x3801), 0x0f },
	{ CCI_REG8(0x3802), 0xa0 },
	{ CCI_REG8(0x3803), 0x02 },
	{ CCI_REG8(0x3804), 0xf0 },
	{ CCI_REG8(0x3805), 0x00 },
	{ CCI_REG8(0x3806), 0x00 },
	{ CCI_REG8(0x3807), 0x01 },
	{ CCI_REG8(0x3808), 0x02 },
	{ CCI_REG8(0x3809), 0x01 },
	{ CCI_REG8(0x380a), 0x01 },
	{ CCI_REG8(0x380b), 0x01 },
	{ CCI_REG8(0x38a0), 0x00 },
	{ CCI_REG8(0x38a1), 0x00 },
	{ CCI_REG8(0x38a4), 0x00 },
	{ CCI_REG8(0x38a5), 0x00 },
	{ CCI_REG8(0x38a6), 0x00 },
	{ CCI_REG8(0x38a7), 0x00 },
	{ CCI_REG8(0x38aa), 0x00 },
	{ CCI_REG8(0x38ab), 0x00 },
	{ CCI_REG8(0x38b8), 0x00 },
	{ CCI_REG8(0x38b9), 0x00 },
	{ CCI_REG8(0x38bc), 0x00 },
	{ CCI_REG8(0x38bd), 0x00 },
	{ CCI_REG8(0x38be), 0x00 },
	{ CCI_REG8(0x38bf), 0x00 },
	{ CCI_REG8(0x7cc6), 0x01 },
	{ CCI_REG8(0x7cc7), 0x19 },
	{ CCI_REG8(0x8655), 0x01 },
	{ CCI_REG8(0xb147), 0x00 },
	{ CCI_REG8(0x0202), 0x0c },
	{ CCI_REG8(0x0203), 0x18 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x313a), 0x01 },
	{ CCI_REG8(0x313b), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x313c), 0x00 },
	{ CCI_REG8(0x313d), 0x00 },
	{ CCI_REG8(0x313e), 0x01 },
	{ CCI_REG8(0x313f), 0x00 },
	{ CCI_REG8(0x3100), 0x00 },
	{ CCI_REG8(0x30b5), 0x00 },
	{ CCI_REG8(0x30b6), 0x00 },
	{ CCI_REG8(0x30b9), 0x00 },
	{ CCI_REG8(0x3070), 0x00 },
	{ CCI_REG8(0x3071), 0x30 },
	{ CCI_REG8(0x30b7), 0x00 },
	{ CCI_REG8(0x30b8), 0x00 },
	{ CCI_REG8(0x30ba), 0x00 },
	{ CCI_REG8(0x30bc), 0x01 },
	{ CCI_REG8(0x3078), 0x00 },
	{ CCI_REG8(0x3079), 0x30 },
	{ CCI_REG8(0x307a), 0x00 },
	{ CCI_REG8(0x307b), 0x30 },
	{ CCI_REG8(0x30b3), 0x00 },
	{ CCI_REG8(0x3474), 0x00 },
	{ CCI_REG8(0x3475), 0x00 },
	{ CCI_REG8(0x3076), 0x00 },
	{ CCI_REG8(0x3077), 0x30 },
	{ CCI_REG8(0x33d0), 0x00 },
	{ CCI_REG8(0x33d1), 0x00 },
	{ CCI_REG8(0x33d4), 0x01 },
	{ CCI_REG8(0x33dc), 0x0a },
	{ CCI_REG8(0x33dd), 0x0a },
	{ CCI_REG8(0x33de), 0x0a },
	{ CCI_REG8(0x33df), 0x0a },
	{ CCI_REG8(0x3080), 0x01 },
	{ CCI_REG8(0x3082), 0x01 },
	{ CCI_REG8(0x3084), 0x01 },
	{ CCI_REG8(0x3086), 0x01 },
	{ CCI_REG8(0x3088), 0x01 },
	{ CCI_REG8(0x3089), 0x30 },
	{ CCI_REG8(0x308a), 0x01 },
	{ CCI_REG8(0x308b), 0x30 },
	{ CCI_REG8(0x308c), 0x01 },
	{ CCI_REG8(0x308d), 0x30 },
	{ CCI_REG8(0x3090), 0x02 },
	{ CCI_REG8(0x3092), 0x02 },
	{ CCI_REG8(0x3094), 0x02 },
	{ CCI_REG8(0x3096), 0x02 },
	{ CCI_REG8(0x3098), 0x02 },
	{ CCI_REG8(0x3099), 0x30 },
	{ CCI_REG8(0x309a), 0x02 },
	{ CCI_REG8(0x309b), 0x30 },
	{ CCI_REG8(0x309c), 0x02 },
	{ CCI_REG8(0x309d), 0x30 },
	{ CCI_REG8(0x3905), 0x2b },
	{ CCI_REG8(0x3906), 0x00 },
	{ CCI_REG8(0x3907), 0x12 },
	{ CCI_REG8(0x3909), 0x2b },
	{ CCI_REG8(0x390a), 0x01 },
	{ CCI_REG8(0x390b), 0x12 },
	{ CCI_REG8(0x390d), 0x2b },
	{ CCI_REG8(0x390e), 0x02 },
	{ CCI_REG8(0x390f), 0x12 },
	{ CCI_REG8(0x3911), 0x00 },
	{ CCI_REG8(0x30e8), 0x00 },
	{ CCI_REG8(0xb147), 0x40 },
	{ CCI_REG8(0x32d6), 0x00 },
	{ CCI_REG8(0x380c), 0x00 },
};

/*
 * The stock 240 fps 4x4 binned mode (full width, 16:9), run off the
 * 4000x3008 mode's PLLs so the C-PHY rate stays the same; 30 fps.
 */
static const struct cci_reg_sequence imx789_mode_2176x1224_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0342), 0x28 },
	{ CCI_REG8(0x0343), 0x30 },
	{ CCI_REG8(0x0340), 0x2c },
	{ CCI_REG8(0x0341), 0x74 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x02 },
	{ CCI_REG8(0x0347), 0x20 },
	{ CCI_REG8(0x0348), 0x21 },
	{ CCI_REG8(0x0349), 0xff },
	{ CCI_REG8(0x034a), 0x15 },
	{ CCI_REG8(0x034b), 0x3f },
	{ CCI_REG8(0x0220), 0x62 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x44 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x3005), 0x02 },
	{ CCI_REG8(0x3108), 0x0a },
	{ CCI_REG8(0x3120), 0x04 },
	{ CCI_REG8(0x3121), 0x00 },
	{ CCI_REG8(0x3200), 0x43 },
	{ CCI_REG8(0x3201), 0x43 },
	{ CCI_REG8(0x32d5), 0x00 },
	{ CCI_REG8(0x350c), 0x00 },
	{ CCI_REG8(0x350d), 0x00 },
	{ CCI_REG8(0x3845), 0x00 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x08 },
	{ CCI_REG8(0x040d), 0x80 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0xc8 },
	{ CCI_REG8(0x034c), 0x08 },
	{ CCI_REG8(0x034d), 0x80 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0xc8 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x57 },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0xc7 },
	{ CCI_REG8(0x30e8), 0x01 },
	{ CCI_REG8(0x3110), 0x01 },
	{ CCI_REG8(0x3111), 0xc4 },
	{ CCI_REG8(0x3114), 0x01 },
	{ CCI_REG8(0x3115), 0xc4 },
	{ CCI_REG8(0x3118), 0x00 },
	{ CCI_REG8(0x3119), 0x00 },
	{ CCI_REG8(0x319c), 0x01 },
	{ CCI_REG8(0x3800), 0x01 },
	{ CCI_REG8(0x3801), 0x08 },
	{ CCI_REG8(0x3802), 0x80 },
	{ CCI_REG8(0x3803), 0x01 },
	{ CCI_REG8(0x3804), 0x32 },
	{ CCI_REG8(0x3805), 0x00 },
	{ CCI_REG8(0x3806), 0x00 },
	{ CCI_REG8(0x3807), 0x01 },
	{ CCI_REG8(0x3808), 0x02 },
	{ CCI_REG8(0x3809), 0x01 },
	{ CCI_REG8(0x380a), 0x01 },
	{ CCI_REG8(0x380b), 0x01 },
	{ CCI_REG8(0x38a0), 0x00 },
	{ CCI_REG8(0x38a1), 0x00 },
	{ CCI_REG8(0x38a4), 0x00 },
	{ CCI_REG8(0x38a5), 0x00 },
	{ CCI_REG8(0x38a6), 0x00 },
	{ CCI_REG8(0x38a7), 0x00 },
	{ CCI_REG8(0x38aa), 0x00 },
	{ CCI_REG8(0x38ab), 0x00 },
	{ CCI_REG8(0x38b8), 0x00 },
	{ CCI_REG8(0x38b9), 0x00 },
	{ CCI_REG8(0x38bc), 0x00 },
	{ CCI_REG8(0x38bd), 0x00 },
	{ CCI_REG8(0x38be), 0x00 },
	{ CCI_REG8(0x38bf), 0x00 },
	{ CCI_REG8(0x7cc6), 0x01 },
	{ CCI_REG8(0x7cc7), 0x02 },
	{ CCI_REG8(0x8655), 0x01 },
	{ CCI_REG8(0xb147), 0x00 },
	{ CCI_REG8(0x0202), 0x05 },
	{ CCI_REG8(0x0203), 0x5c },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x313a), 0x01 },
	{ CCI_REG8(0x313b), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x313c), 0x00 },
	{ CCI_REG8(0x313d), 0x00 },
	{ CCI_REG8(0x313e), 0x01 },
	{ CCI_REG8(0x313f), 0x00 },
	{ CCI_REG8(0x3100), 0x00 },
	{ CCI_REG8(0x30b5), 0x00 },
	{ CCI_REG8(0x30b6), 0x00 },
	{ CCI_REG8(0x30b9), 0x00 },
	{ CCI_REG8(0x3070), 0x00 },
	{ CCI_REG8(0x3071), 0x30 },
	{ CCI_REG8(0x30b7), 0x00 },
	{ CCI_REG8(0x30b8), 0x00 },
	{ CCI_REG8(0x30ba), 0x00 },
	{ CCI_REG8(0x30bc), 0x01 },
	{ CCI_REG8(0x3078), 0x00 },
	{ CCI_REG8(0x3079), 0x30 },
	{ CCI_REG8(0x307a), 0x00 },
	{ CCI_REG8(0x307b), 0x30 },
	{ CCI_REG8(0x30b3), 0x00 },
	{ CCI_REG8(0x3474), 0x00 },
	{ CCI_REG8(0x3475), 0x00 },
	{ CCI_REG8(0x3076), 0x00 },
	{ CCI_REG8(0x3077), 0x30 },
	{ CCI_REG8(0x33d0), 0x00 },
	{ CCI_REG8(0x33d1), 0x00 },
	{ CCI_REG8(0x33d4), 0x01 },
	{ CCI_REG8(0x33dc), 0x0a },
	{ CCI_REG8(0x33dd), 0x0a },
	{ CCI_REG8(0x33de), 0x0a },
	{ CCI_REG8(0x33df), 0x0a },
	{ CCI_REG8(0x3080), 0x01 },
	{ CCI_REG8(0x3082), 0x01 },
	{ CCI_REG8(0x3084), 0x01 },
	{ CCI_REG8(0x3086), 0x01 },
	{ CCI_REG8(0x3088), 0x01 },
	{ CCI_REG8(0x3089), 0x30 },
	{ CCI_REG8(0x308a), 0x01 },
	{ CCI_REG8(0x308b), 0x30 },
	{ CCI_REG8(0x308c), 0x01 },
	{ CCI_REG8(0x308d), 0x30 },
	{ CCI_REG8(0x3090), 0x02 },
	{ CCI_REG8(0x3092), 0x02 },
	{ CCI_REG8(0x3094), 0x02 },
	{ CCI_REG8(0x3096), 0x02 },
	{ CCI_REG8(0x3098), 0x02 },
	{ CCI_REG8(0x3099), 0x30 },
	{ CCI_REG8(0x309a), 0x02 },
	{ CCI_REG8(0x309b), 0x30 },
	{ CCI_REG8(0x309c), 0x02 },
	{ CCI_REG8(0x309d), 0x30 },
	{ CCI_REG8(0x3905), 0x2b },
	{ CCI_REG8(0x3906), 0x00 },
	{ CCI_REG8(0x3907), 0x12 },
	{ CCI_REG8(0x3909), 0x2b },
	{ CCI_REG8(0x390a), 0x01 },
	{ CCI_REG8(0x390b), 0x12 },
	{ CCI_REG8(0x390d), 0x2b },
	{ CCI_REG8(0x390e), 0x02 },
	{ CCI_REG8(0x390f), 0x12 },
	{ CCI_REG8(0x3911), 0x00 },
	{ CCI_REG8(0xb147), 0x40 },
	{ CCI_REG8(0x32d6), 0x00 },
	{ CCI_REG8(0x380c), 0x00 },
};

static const s64 imx789_link_freqs[] = {
	480000000,	/* 19.2 MHz / 2 * 400 / 4 = 960 Msps */
	1092000000,	/* 19.2 MHz / 2 * 455 / 2 = 2184 Msps */
};

static const struct imx789_mode imx789_modes[] = {
	{
		.width = 4000,
		.height = 3008,
		.fll = 3144,
		.llp = 18880,
		.crop = {
			.left = 352,
			.top = 0,
			.width = 8000,
			.height = 6016,
		},
		/* VT PLL: 19.2 MHz / 3 * 174 / 5, eight pixels per clock */
		.pixel_rate = 1781760000,
		.link_freq_index = 0,
		.regs = imx789_mode_4000x3008_regs,
		.num_regs = ARRAY_SIZE(imx789_mode_4000x3008_regs),
	},
	{
		.width = 2176,
		.height = 1224,
		.fll = 11380,
		.llp = 10288,
		.crop = {
			.left = 0,
			.top = 544,
			.width = 8704,
			.height = 4896,
		},
		/* VT PLL: 19.2 MHz / 3 * 343 / 5, eight pixels per clock */
		.pixel_rate = 3512320000,
		.link_freq_index = 1,
		.regs = imx789_mode_2176x1224_regs,
		.num_regs = ARRAY_SIZE(imx789_mode_2176x1224_regs),
	},
};

static const struct imx789_chip imx789_chip = {
	.name = "imx789",
	.id = 0x0789,
	.init_regs = imx789_init_regs,
	.num_init_regs = ARRAY_SIZE(imx789_init_regs),
	.modes = imx789_modes,
	.num_modes = ARRAY_SIZE(imx789_modes),
	.link_freqs = imx789_link_freqs,
	.num_link_freqs = ARRAY_SIZE(imx789_link_freqs),
	.native_width = 8704,
	.native_height = 6016,
};

static const struct cci_reg_sequence imx766_init_regs[] = {
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x33f0), 0x02 },
	{ CCI_REG8(0x33f1), 0x02 },
	{ CCI_REG8(0x0111), 0x03 },
	{ CCI_REG8(0x30cb), 0x01 },
	{ CCI_REG8(0x33d3), 0x01 },
	{ CCI_REG8(0x544a), 0xff },
	{ CCI_REG8(0x544b), 0xff },
	{ CCI_REG8(0x544e), 0x00 },
	{ CCI_REG8(0x544f), 0xa5 },
	{ CCI_REG8(0x5452), 0xff },
	{ CCI_REG8(0x5453), 0xff },
	{ CCI_REG8(0x5456), 0x00 },
	{ CCI_REG8(0x5457), 0xa5 },
	{ CCI_REG8(0x545a), 0xff },
	{ CCI_REG8(0x545b), 0xff },
	{ CCI_REG8(0x545e), 0x00 },
	{ CCI_REG8(0x545f), 0xa5 },
	{ CCI_REG8(0x5496), 0x00 },
	{ CCI_REG8(0x5497), 0xa2 },
	{ CCI_REG8(0x5902), 0x0e },
	{ CCI_REG8(0x5a50), 0x04 },
	{ CCI_REG8(0x5a51), 0x04 },
	{ CCI_REG8(0x5b98), 0x00 },
	{ CCI_REG8(0x5c49), 0x0d },
	{ CCI_REG8(0x5c57), 0x0a },
	{ CCI_REG8(0x5d60), 0x08 },
	{ CCI_REG8(0x5d61), 0x08 },
	{ CCI_REG8(0x5d62), 0x08 },
	{ CCI_REG8(0x5d63), 0x08 },
	{ CCI_REG8(0x5d64), 0x08 },
	{ CCI_REG8(0x5d67), 0x08 },
	{ CCI_REG8(0x5d6c), 0x08 },
	{ CCI_REG8(0x5d6e), 0x08 },
	{ CCI_REG8(0x5d71), 0x08 },
	{ CCI_REG8(0x5d8e), 0x14 },
	{ CCI_REG8(0x5dc0), 0x06 },
	{ CCI_REG8(0x5dc1), 0x06 },
	{ CCI_REG8(0x5dc2), 0x06 },
	{ CCI_REG8(0x5dc3), 0x06 },
	{ CCI_REG8(0x5dc4), 0x06 },
	{ CCI_REG8(0x5dc7), 0x06 },
	{ CCI_REG8(0x5dcc), 0x06 },
	{ CCI_REG8(0x5dce), 0x06 },
	{ CCI_REG8(0x5dd1), 0x06 },
	{ CCI_REG8(0x60c2), 0x4a },
	{ CCI_REG8(0x60c4), 0x4a },
	{ CCI_REG8(0x60c6), 0x4a },
	{ CCI_REG8(0x60c8), 0x4a },
	{ CCI_REG8(0x60cb), 0x4a },
	{ CCI_REG8(0x60d2), 0x4a },
	{ CCI_REG8(0x60d4), 0x4a },
	{ CCI_REG8(0x60d6), 0x4a },
	{ CCI_REG8(0x60d8), 0x4a },
	{ CCI_REG8(0x60db), 0x4a },
	{ CCI_REG8(0x62f9), 0x14 },
	{ CCI_REG8(0x6305), 0x13 },
	{ CCI_REG8(0x6307), 0x13 },
	{ CCI_REG8(0x630a), 0x13 },
	{ CCI_REG8(0x632f), 0x2e },
	{ CCI_REG8(0x6333), 0x2e },
	{ CCI_REG8(0x6339), 0x2e },
	{ CCI_REG8(0x6343), 0x2e },
	{ CCI_REG8(0x6347), 0x2e },
	{ CCI_REG8(0x634d), 0x2e },
	{ CCI_REG8(0x638f), 0x95 },
	{ CCI_REG8(0x6393), 0x95 },
	{ CCI_REG8(0x6399), 0x95 },
	{ CCI_REG8(0x63a3), 0x95 },
	{ CCI_REG8(0x63a7), 0x95 },
	{ CCI_REG8(0x63ad), 0x95 },
	{ CCI_REG8(0xbd22), 0x00 },
	{ CCI_REG8(0xbd23), 0x00 },
	{ CCI_REG8(0xbd24), 0x00 },
	{ CCI_REG8(0xbd25), 0x00 },
	{ CCI_REG8(0xbd26), 0x00 },
	{ CCI_REG8(0xbd27), 0x00 },
	{ CCI_REG8(0xbd28), 0x00 },
	{ CCI_REG8(0xbd29), 0x00 },
	{ CCI_REG8(0xbd2a), 0x00 },
	{ CCI_REG8(0xbd2b), 0x00 },
	{ CCI_REG8(0xbd2c), 0x03 },
	{ CCI_REG8(0xbd2d), 0x27 },
	{ CCI_REG8(0xbd38), 0x00 },
	{ CCI_REG8(0xbd39), 0x00 },
	{ CCI_REG8(0xbd3a), 0x00 },
	{ CCI_REG8(0xbd3b), 0x00 },
	{ CCI_REG8(0xbd3c), 0x03 },
	{ CCI_REG8(0xbd3d), 0x27 },
	{ CCI_REG8(0xbe0f), 0x03 },
	{ CCI_REG8(0x7931), 0x00 },
	{ CCI_REG8(0xecc6), 0x00 },
	{ CCI_REG8(0xbe0f), 0x02 },
	{ CCI_REG8(0x7931), 0x00 },
	{ CCI_REG8(0xa307), 0x30 },
	{ CCI_REG8(0xa309), 0x30 },
	{ CCI_REG8(0xa30b), 0x30 },
	{ CCI_REG8(0xa406), 0x03 },
	{ CCI_REG8(0xa407), 0x48 },
	{ CCI_REG8(0xa408), 0x03 },
	{ CCI_REG8(0xa409), 0x48 },
	{ CCI_REG8(0xa40a), 0x03 },
	{ CCI_REG8(0xa40b), 0x48 },
	{ CCI_REG8(0x0106), 0x01 },
};

/*
 * Full RMX3301 QTech IMX766 global init sequence (com.qti.sensormodule.
 * qtech_imx766_main.bin), including the 0x1f04/0x33f2 mode-timing banks
 * and 0xec12..0xec1b full-resolution window required for 1x1 50 MP and
 * 4x4 240 fps readout. Selected on ferrari / QSC-equipped modules so
 * OnePlus 9 Pro (lemonade) keeps its original 105-register init table.
 */
static const struct cci_reg_sequence imx766_qtech_init_regs[] = {
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x33f0), 0x06 },
	{ CCI_REG8(0x33f1), 0x08 },
	{ CCI_REG8(0x0111), 0x03 },
	{ CCI_REG8(0x33d3), 0x01 },
	{ CCI_REG8(0x3892), 0x01 },
	{ CCI_REG8(0x4c14), 0x00 },
	{ CCI_REG8(0x4c15), 0x07 },
	{ CCI_REG8(0x4c16), 0x00 },
	{ CCI_REG8(0x4c17), 0x1b },
	{ CCI_REG8(0x4c1a), 0x00 },
	{ CCI_REG8(0x4c1b), 0x03 },
	{ CCI_REG8(0x4c1c), 0x00 },
	{ CCI_REG8(0x4c1d), 0x00 },
	{ CCI_REG8(0x4c1e), 0x00 },
	{ CCI_REG8(0x4c1f), 0x02 },
	{ CCI_REG8(0x4c20), 0x00 },
	{ CCI_REG8(0x4c21), 0x5f },
	{ CCI_REG8(0x4c26), 0x00 },
	{ CCI_REG8(0x4c27), 0x43 },
	{ CCI_REG8(0x4c28), 0x00 },
	{ CCI_REG8(0x4c29), 0x09 },
	{ CCI_REG8(0x4c2a), 0x00 },
	{ CCI_REG8(0x4c2b), 0x4a },
	{ CCI_REG8(0x4c2c), 0x00 },
	{ CCI_REG8(0x4c2d), 0x00 },
	{ CCI_REG8(0x4c2e), 0x00 },
	{ CCI_REG8(0x4c2f), 0x02 },
	{ CCI_REG8(0x4c30), 0x00 },
	{ CCI_REG8(0x4c31), 0xc6 },
	{ CCI_REG8(0x4c3e), 0x00 },
	{ CCI_REG8(0x4c3f), 0x55 },
	{ CCI_REG8(0x4c52), 0x00 },
	{ CCI_REG8(0x4c53), 0x97 },
	{ CCI_REG8(0x4cb4), 0x00 },
	{ CCI_REG8(0x4cb5), 0x55 },
	{ CCI_REG8(0x4cc8), 0x00 },
	{ CCI_REG8(0x4cc9), 0x97 },
	{ CCI_REG8(0x4d04), 0x00 },
	{ CCI_REG8(0x4d05), 0x4f },
	{ CCI_REG8(0x4d74), 0x00 },
	{ CCI_REG8(0x4d75), 0x55 },
	{ CCI_REG8(0x4f06), 0x00 },
	{ CCI_REG8(0x4f07), 0x5f },
	{ CCI_REG8(0x4f48), 0x00 },
	{ CCI_REG8(0x4f49), 0xc6 },
	{ CCI_REG8(0x544a), 0xff },
	{ CCI_REG8(0x544b), 0xff },
	{ CCI_REG8(0x544e), 0x01 },
	{ CCI_REG8(0x544f), 0xbd },
	{ CCI_REG8(0x5452), 0xff },
	{ CCI_REG8(0x5453), 0xff },
	{ CCI_REG8(0x5456), 0x00 },
	{ CCI_REG8(0x5457), 0xa5 },
	{ CCI_REG8(0x545a), 0xff },
	{ CCI_REG8(0x545b), 0xff },
	{ CCI_REG8(0x545e), 0x00 },
	{ CCI_REG8(0x545f), 0xa5 },
	{ CCI_REG8(0x5496), 0x00 },
	{ CCI_REG8(0x5497), 0xa2 },
	{ CCI_REG8(0x54f6), 0x01 },
	{ CCI_REG8(0x54f7), 0x55 },
	{ CCI_REG8(0x54f8), 0x01 },
	{ CCI_REG8(0x54f9), 0x61 },
	{ CCI_REG8(0x5670), 0x00 },
	{ CCI_REG8(0x5671), 0x85 },
	{ CCI_REG8(0x5672), 0x01 },
	{ CCI_REG8(0x5673), 0x77 },
	{ CCI_REG8(0x5674), 0x01 },
	{ CCI_REG8(0x5675), 0x2f },
	{ CCI_REG8(0x5676), 0x02 },
	{ CCI_REG8(0x5677), 0x55 },
	{ CCI_REG8(0x5678), 0x00 },
	{ CCI_REG8(0x5679), 0x85 },
	{ CCI_REG8(0x567a), 0x01 },
	{ CCI_REG8(0x567b), 0x77 },
	{ CCI_REG8(0x567c), 0x01 },
	{ CCI_REG8(0x567d), 0x2f },
	{ CCI_REG8(0x567e), 0x02 },
	{ CCI_REG8(0x567f), 0x55 },
	{ CCI_REG8(0x5680), 0x00 },
	{ CCI_REG8(0x5681), 0x85 },
	{ CCI_REG8(0x5682), 0x01 },
	{ CCI_REG8(0x5683), 0x77 },
	{ CCI_REG8(0x5684), 0x01 },
	{ CCI_REG8(0x5685), 0x2f },
	{ CCI_REG8(0x5686), 0x02 },
	{ CCI_REG8(0x5687), 0x55 },
	{ CCI_REG8(0x5688), 0x00 },
	{ CCI_REG8(0x5689), 0x85 },
	{ CCI_REG8(0x568a), 0x01 },
	{ CCI_REG8(0x568b), 0x77 },
	{ CCI_REG8(0x568c), 0x01 },
	{ CCI_REG8(0x568d), 0x2f },
	{ CCI_REG8(0x568e), 0x02 },
	{ CCI_REG8(0x568f), 0x55 },
	{ CCI_REG8(0x5690), 0x01 },
	{ CCI_REG8(0x5691), 0x7a },
	{ CCI_REG8(0x5692), 0x02 },
	{ CCI_REG8(0x5693), 0x6c },
	{ CCI_REG8(0x5694), 0x01 },
	{ CCI_REG8(0x5695), 0x35 },
	{ CCI_REG8(0x5696), 0x02 },
	{ CCI_REG8(0x5697), 0x5b },
	{ CCI_REG8(0x5698), 0x01 },
	{ CCI_REG8(0x5699), 0x7a },
	{ CCI_REG8(0x569a), 0x02 },
	{ CCI_REG8(0x569b), 0x6c },
	{ CCI_REG8(0x569c), 0x01 },
	{ CCI_REG8(0x569d), 0x35 },
	{ CCI_REG8(0x569e), 0x02 },
	{ CCI_REG8(0x569f), 0x5b },
	{ CCI_REG8(0x56a0), 0x01 },
	{ CCI_REG8(0x56a1), 0x7a },
	{ CCI_REG8(0x56a2), 0x02 },
	{ CCI_REG8(0x56a3), 0x6c },
	{ CCI_REG8(0x56a4), 0x01 },
	{ CCI_REG8(0x56a5), 0x35 },
	{ CCI_REG8(0x56a6), 0x02 },
	{ CCI_REG8(0x56a7), 0x5b },
	{ CCI_REG8(0x56a8), 0x01 },
	{ CCI_REG8(0x56a9), 0x80 },
	{ CCI_REG8(0x56aa), 0x02 },
	{ CCI_REG8(0x56ab), 0x72 },
	{ CCI_REG8(0x56ac), 0x01 },
	{ CCI_REG8(0x56ad), 0x2f },
	{ CCI_REG8(0x56ae), 0x02 },
	{ CCI_REG8(0x56af), 0x55 },
	{ CCI_REG8(0x5902), 0x0e },
	{ CCI_REG8(0x5a50), 0x04 },
	{ CCI_REG8(0x5a51), 0x04 },
	{ CCI_REG8(0x5a69), 0x01 },
	{ CCI_REG8(0x5c49), 0x0d },
	{ CCI_REG8(0x5d60), 0x08 },
	{ CCI_REG8(0x5d61), 0x08 },
	{ CCI_REG8(0x5d62), 0x08 },
	{ CCI_REG8(0x5d63), 0x08 },
	{ CCI_REG8(0x5d64), 0x08 },
	{ CCI_REG8(0x5d67), 0x08 },
	{ CCI_REG8(0x5d6c), 0x08 },
	{ CCI_REG8(0x5d6e), 0x08 },
	{ CCI_REG8(0x5d71), 0x08 },
	{ CCI_REG8(0x5d8e), 0x14 },
	{ CCI_REG8(0x5d90), 0x03 },
	{ CCI_REG8(0x5d91), 0x0a },
	{ CCI_REG8(0x5d92), 0x1f },
	{ CCI_REG8(0x5d93), 0x05 },
	{ CCI_REG8(0x5d97), 0x1f },
	{ CCI_REG8(0x5d9a), 0x06 },
	{ CCI_REG8(0x5d9c), 0x1f },
	{ CCI_REG8(0x5da1), 0x1f },
	{ CCI_REG8(0x5da6), 0x1f },
	{ CCI_REG8(0x5da8), 0x1f },
	{ CCI_REG8(0x5dab), 0x1f },
	{ CCI_REG8(0x5dc0), 0x06 },
	{ CCI_REG8(0x5dc1), 0x06 },
	{ CCI_REG8(0x5dc2), 0x07 },
	{ CCI_REG8(0x5dc3), 0x06 },
	{ CCI_REG8(0x5dc4), 0x07 },
	{ CCI_REG8(0x5dc7), 0x07 },
	{ CCI_REG8(0x5dcc), 0x07 },
	{ CCI_REG8(0x5dce), 0x07 },
	{ CCI_REG8(0x5dd1), 0x07 },
	{ CCI_REG8(0x5e3e), 0x00 },
	{ CCI_REG8(0x5e3f), 0x00 },
	{ CCI_REG8(0x5e41), 0x00 },
	{ CCI_REG8(0x5e48), 0x00 },
	{ CCI_REG8(0x5e49), 0x00 },
	{ CCI_REG8(0x5e4a), 0x00 },
	{ CCI_REG8(0x5e4c), 0x00 },
	{ CCI_REG8(0x5e4d), 0x00 },
	{ CCI_REG8(0x5e4e), 0x00 },
	{ CCI_REG8(0x6026), 0x03 },
	{ CCI_REG8(0x6028), 0x03 },
	{ CCI_REG8(0x602a), 0x03 },
	{ CCI_REG8(0x602c), 0x03 },
	{ CCI_REG8(0x602f), 0x03 },
	{ CCI_REG8(0x6036), 0x03 },
	{ CCI_REG8(0x6038), 0x03 },
	{ CCI_REG8(0x603a), 0x03 },
	{ CCI_REG8(0x603c), 0x03 },
	{ CCI_REG8(0x603f), 0x03 },
	{ CCI_REG8(0x6074), 0x19 },
	{ CCI_REG8(0x6076), 0x19 },
	{ CCI_REG8(0x6078), 0x19 },
	{ CCI_REG8(0x607a), 0x19 },
	{ CCI_REG8(0x607d), 0x19 },
	{ CCI_REG8(0x6084), 0x32 },
	{ CCI_REG8(0x6086), 0x32 },
	{ CCI_REG8(0x6088), 0x32 },
	{ CCI_REG8(0x608a), 0x32 },
	{ CCI_REG8(0x608d), 0x32 },
	{ CCI_REG8(0x60c2), 0x4a },
	{ CCI_REG8(0x60c4), 0x4a },
	{ CCI_REG8(0x60cb), 0x4a },
	{ CCI_REG8(0x60d2), 0x4a },
	{ CCI_REG8(0x60d4), 0x4a },
	{ CCI_REG8(0x60db), 0x4a },
	{ CCI_REG8(0x62f9), 0x14 },
	{ CCI_REG8(0x6305), 0x13 },
	{ CCI_REG8(0x6307), 0x13 },
	{ CCI_REG8(0x630a), 0x13 },
	{ CCI_REG8(0x630d), 0x0d },
	{ CCI_REG8(0x6317), 0x0d },
	{ CCI_REG8(0x632f), 0x2e },
	{ CCI_REG8(0x6333), 0x2e },
	{ CCI_REG8(0x6339), 0x2e },
	{ CCI_REG8(0x6343), 0x2e },
	{ CCI_REG8(0x6347), 0x2e },
	{ CCI_REG8(0x634d), 0x2e },
	{ CCI_REG8(0x6352), 0x00 },
	{ CCI_REG8(0x6353), 0x5f },
	{ CCI_REG8(0x6366), 0x00 },
	{ CCI_REG8(0x6367), 0x5f },
	{ CCI_REG8(0x638f), 0x95 },
	{ CCI_REG8(0x6393), 0x95 },
	{ CCI_REG8(0x6399), 0x95 },
	{ CCI_REG8(0x63a3), 0x95 },
	{ CCI_REG8(0x63a7), 0x95 },
	{ CCI_REG8(0x63ad), 0x95 },
	{ CCI_REG8(0x63b2), 0x00 },
	{ CCI_REG8(0x63b3), 0xc6 },
	{ CCI_REG8(0x63c6), 0x00 },
	{ CCI_REG8(0x63c7), 0xc6 },
	{ CCI_REG8(0x8bdb), 0x02 },
	{ CCI_REG8(0x8bde), 0x02 },
	{ CCI_REG8(0x8be1), 0x2d },
	{ CCI_REG8(0x8be4), 0x00 },
	{ CCI_REG8(0x8be5), 0x00 },
	{ CCI_REG8(0x8be6), 0x01 },
	{ CCI_REG8(0x9002), 0x14 },
	{ CCI_REG8(0x9200), 0xb5 },
	{ CCI_REG8(0x9201), 0x9e },
	{ CCI_REG8(0x9202), 0xb5 },
	{ CCI_REG8(0x9203), 0x42 },
	{ CCI_REG8(0x9204), 0xb5 },
	{ CCI_REG8(0x9205), 0x43 },
	{ CCI_REG8(0x9206), 0xbd },
	{ CCI_REG8(0x9207), 0x20 },
	{ CCI_REG8(0x9208), 0xbd },
	{ CCI_REG8(0x9209), 0x22 },
	{ CCI_REG8(0x920a), 0xbd },
	{ CCI_REG8(0x920b), 0x23 },
	{ CCI_REG8(0xb5d7), 0x10 },
	{ CCI_REG8(0xbd24), 0x00 },
	{ CCI_REG8(0xbd25), 0x00 },
	{ CCI_REG8(0xbd26), 0x00 },
	{ CCI_REG8(0xbd27), 0x00 },
	{ CCI_REG8(0xbd28), 0x00 },
	{ CCI_REG8(0xbd29), 0x00 },
	{ CCI_REG8(0xbd2a), 0x00 },
	{ CCI_REG8(0xbd2b), 0x00 },
	{ CCI_REG8(0xbd2c), 0x32 },
	{ CCI_REG8(0xbd2d), 0x70 },
	{ CCI_REG8(0xbd2e), 0x25 },
	{ CCI_REG8(0xbd2f), 0x30 },
	{ CCI_REG8(0xbd30), 0x3b },
	{ CCI_REG8(0xbd31), 0xe0 },
	{ CCI_REG8(0xbd32), 0x69 },
	{ CCI_REG8(0xbd33), 0x40 },
	{ CCI_REG8(0xbd34), 0x25 },
	{ CCI_REG8(0xbd35), 0x90 },
	{ CCI_REG8(0xbd36), 0x58 },
	{ CCI_REG8(0xbd37), 0x00 },
	{ CCI_REG8(0xbd38), 0x00 },
	{ CCI_REG8(0xbd39), 0x00 },
	{ CCI_REG8(0xbd3a), 0x00 },
	{ CCI_REG8(0xbd3b), 0x00 },
	{ CCI_REG8(0xbd3c), 0x32 },
	{ CCI_REG8(0xbd3d), 0x70 },
	{ CCI_REG8(0xbd3e), 0x25 },
	{ CCI_REG8(0xbd3f), 0x90 },
	{ CCI_REG8(0xbd40), 0x58 },
	{ CCI_REG8(0xbd41), 0x00 },
	{ CCI_REG8(0x793b), 0x01 },
	{ CCI_REG8(0xacc6), 0x00 },
	{ CCI_REG8(0xacf5), 0x00 },
	{ CCI_REG8(0x793b), 0x00 },
	{ CCI_REG8(0x1f04), 0xb3 },
	{ CCI_REG8(0x1f05), 0x01 },
	{ CCI_REG8(0x1f06), 0x07 },
	{ CCI_REG8(0x1f07), 0x66 },
	{ CCI_REG8(0x1f08), 0x01 },
	{ CCI_REG8(0x4d18), 0x00 },
	{ CCI_REG8(0x4d19), 0x9d },
	{ CCI_REG8(0x4d88), 0x00 },
	{ CCI_REG8(0x4d89), 0x97 },
	{ CCI_REG8(0x5c57), 0x0a },
	{ CCI_REG8(0x5d94), 0x1f },
	{ CCI_REG8(0x5d9e), 0x1f },
	{ CCI_REG8(0x5e50), 0x23 },
	{ CCI_REG8(0x5e51), 0x20 },
	{ CCI_REG8(0x5e52), 0x07 },
	{ CCI_REG8(0x5e53), 0x20 },
	{ CCI_REG8(0x5e54), 0x07 },
	{ CCI_REG8(0x5e55), 0x27 },
	{ CCI_REG8(0x5e56), 0x0b },
	{ CCI_REG8(0x5e57), 0x24 },
	{ CCI_REG8(0x5e58), 0x0b },
	{ CCI_REG8(0x5e60), 0x24 },
	{ CCI_REG8(0x5e61), 0x24 },
	{ CCI_REG8(0x5e62), 0x1b },
	{ CCI_REG8(0x5e63), 0x23 },
	{ CCI_REG8(0x5e64), 0x1b },
	{ CCI_REG8(0x5e65), 0x28 },
	{ CCI_REG8(0x5e66), 0x22 },
	{ CCI_REG8(0x5e67), 0x28 },
	{ CCI_REG8(0x5e68), 0x23 },
	{ CCI_REG8(0x5e70), 0x25 },
	{ CCI_REG8(0x5e71), 0x24 },
	{ CCI_REG8(0x5e72), 0x20 },
	{ CCI_REG8(0x5e73), 0x24 },
	{ CCI_REG8(0x5e74), 0x20 },
	{ CCI_REG8(0x5e75), 0x28 },
	{ CCI_REG8(0x5e76), 0x27 },
	{ CCI_REG8(0x5e77), 0x29 },
	{ CCI_REG8(0x5e78), 0x24 },
	{ CCI_REG8(0x5e80), 0x25 },
	{ CCI_REG8(0x5e81), 0x25 },
	{ CCI_REG8(0x5e82), 0x24 },
	{ CCI_REG8(0x5e83), 0x25 },
	{ CCI_REG8(0x5e84), 0x23 },
	{ CCI_REG8(0x5e85), 0x2a },
	{ CCI_REG8(0x5e86), 0x28 },
	{ CCI_REG8(0x5e87), 0x2a },
	{ CCI_REG8(0x5e88), 0x28 },
	{ CCI_REG8(0x5e90), 0x24 },
	{ CCI_REG8(0x5e91), 0x24 },
	{ CCI_REG8(0x5e92), 0x28 },
	{ CCI_REG8(0x5e93), 0x29 },
	{ CCI_REG8(0x5e97), 0x25 },
	{ CCI_REG8(0x5e98), 0x25 },
	{ CCI_REG8(0x5e99), 0x2a },
	{ CCI_REG8(0x5e9a), 0x2a },
	{ CCI_REG8(0x5e9e), 0x3a },
	{ CCI_REG8(0x5e9f), 0x3f },
	{ CCI_REG8(0x5ea0), 0x17 },
	{ CCI_REG8(0x5ea1), 0x3f },
	{ CCI_REG8(0x5ea2), 0x17 },
	{ CCI_REG8(0x5ea3), 0x32 },
	{ CCI_REG8(0x5ea4), 0x10 },
	{ CCI_REG8(0x5ea5), 0x33 },
	{ CCI_REG8(0x5ea6), 0x10 },
	{ CCI_REG8(0x5eae), 0x3d },
	{ CCI_REG8(0x5eaf), 0x48 },
	{ CCI_REG8(0x5eb0), 0x3b },
	{ CCI_REG8(0x5eb1), 0x45 },
	{ CCI_REG8(0x5eb2), 0x37 },
	{ CCI_REG8(0x5eb3), 0x3a },
	{ CCI_REG8(0x5eb4), 0x31 },
	{ CCI_REG8(0x5eb5), 0x3a },
	{ CCI_REG8(0x5eb6), 0x31 },
	{ CCI_REG8(0x5ebe), 0x40 },
	{ CCI_REG8(0x5ebf), 0x48 },
	{ CCI_REG8(0x5ec0), 0x3f },
	{ CCI_REG8(0x5ec1), 0x45 },
	{ CCI_REG8(0x5ec2), 0x3f },
	{ CCI_REG8(0x5ec3), 0x3a },
	{ CCI_REG8(0x5ec4), 0x32 },
	{ CCI_REG8(0x5ec5), 0x3a },
	{ CCI_REG8(0x5ec6), 0x33 },
	{ CCI_REG8(0x5ece), 0x4b },
	{ CCI_REG8(0x5ecf), 0x4a },
	{ CCI_REG8(0x5ed0), 0x48 },
	{ CCI_REG8(0x5ed1), 0x4c },
	{ CCI_REG8(0x5ed2), 0x45 },
	{ CCI_REG8(0x5ed3), 0x3f },
	{ CCI_REG8(0x5ed4), 0x3a },
	{ CCI_REG8(0x5ed5), 0x3f },
	{ CCI_REG8(0x5ed6), 0x3a },
	{ CCI_REG8(0x5ede), 0x48 },
	{ CCI_REG8(0x5edf), 0x45 },
	{ CCI_REG8(0x5ee0), 0x3a },
	{ CCI_REG8(0x5ee1), 0x3a },
	{ CCI_REG8(0x5ee5), 0x4a },
	{ CCI_REG8(0x5ee6), 0x4c },
	{ CCI_REG8(0x5ee7), 0x3f },
	{ CCI_REG8(0x5ee8), 0x3f },
	{ CCI_REG8(0x5eec), 0x06 },
	{ CCI_REG8(0x5eed), 0x06 },
	{ CCI_REG8(0x5eee), 0x02 },
	{ CCI_REG8(0x5eef), 0x06 },
	{ CCI_REG8(0x5ef0), 0x01 },
	{ CCI_REG8(0x5ef1), 0x09 },
	{ CCI_REG8(0x5ef2), 0x05 },
	{ CCI_REG8(0x5ef3), 0x06 },
	{ CCI_REG8(0x5ef4), 0x04 },
	{ CCI_REG8(0x5efc), 0x07 },
	{ CCI_REG8(0x5efd), 0x09 },
	{ CCI_REG8(0x5efe), 0x05 },
	{ CCI_REG8(0x5eff), 0x08 },
	{ CCI_REG8(0x5f00), 0x04 },
	{ CCI_REG8(0x5f01), 0x09 },
	{ CCI_REG8(0x5f02), 0x05 },
	{ CCI_REG8(0x5f03), 0x09 },
	{ CCI_REG8(0x5f04), 0x04 },
	{ CCI_REG8(0x5f0c), 0x08 },
	{ CCI_REG8(0x5f0d), 0x09 },
	{ CCI_REG8(0x5f0e), 0x06 },
	{ CCI_REG8(0x5f0f), 0x09 },
	{ CCI_REG8(0x5f10), 0x06 },
	{ CCI_REG8(0x5f11), 0x09 },
	{ CCI_REG8(0x5f12), 0x09 },
	{ CCI_REG8(0x5f13), 0x09 },
	{ CCI_REG8(0x5f14), 0x06 },
	{ CCI_REG8(0x5f1c), 0x09 },
	{ CCI_REG8(0x5f1d), 0x09 },
	{ CCI_REG8(0x5f1e), 0x09 },
	{ CCI_REG8(0x5f1f), 0x09 },
	{ CCI_REG8(0x5f20), 0x08 },
	{ CCI_REG8(0x5f21), 0x09 },
	{ CCI_REG8(0x5f22), 0x09 },
	{ CCI_REG8(0x5f23), 0x09 },
	{ CCI_REG8(0x5f24), 0x09 },
	{ CCI_REG8(0x5f2c), 0x09 },
	{ CCI_REG8(0x5f2d), 0x09 },
	{ CCI_REG8(0x5f2e), 0x09 },
	{ CCI_REG8(0x5f2f), 0x09 },
	{ CCI_REG8(0x5f33), 0x09 },
	{ CCI_REG8(0x5f34), 0x09 },
	{ CCI_REG8(0x5f35), 0x09 },
	{ CCI_REG8(0x5f36), 0x09 },
	{ CCI_REG8(0x5f3a), 0x01 },
	{ CCI_REG8(0x5f3d), 0x07 },
	{ CCI_REG8(0x5f3f), 0x01 },
	{ CCI_REG8(0x5f4b), 0x01 },
	{ CCI_REG8(0x5f4d), 0x04 },
	{ CCI_REG8(0x5f4f), 0x02 },
	{ CCI_REG8(0x5f51), 0x02 },
	{ CCI_REG8(0x5f5a), 0x02 },
	{ CCI_REG8(0x5f5b), 0x01 },
	{ CCI_REG8(0x5f5d), 0x03 },
	{ CCI_REG8(0x5f5e), 0x07 },
	{ CCI_REG8(0x5f5f), 0x01 },
	{ CCI_REG8(0x5f60), 0x01 },
	{ CCI_REG8(0x5f61), 0x01 },
	{ CCI_REG8(0x5f6a), 0x01 },
	{ CCI_REG8(0x5f6c), 0x01 },
	{ CCI_REG8(0x5f6d), 0x01 },
	{ CCI_REG8(0x5f6e), 0x04 },
	{ CCI_REG8(0x5f70), 0x02 },
	{ CCI_REG8(0x5f72), 0x02 },
	{ CCI_REG8(0x5f7a), 0x01 },
	{ CCI_REG8(0x5f7b), 0x03 },
	{ CCI_REG8(0x5f7c), 0x01 },
	{ CCI_REG8(0x5f7d), 0x01 },
	{ CCI_REG8(0x5f82), 0x01 },
	{ CCI_REG8(0x60c6), 0x4a },
	{ CCI_REG8(0x60c8), 0x4a },
	{ CCI_REG8(0x60d6), 0x4a },
	{ CCI_REG8(0x60d8), 0x4a },
	{ CCI_REG8(0x62e4), 0x33 },
	{ CCI_REG8(0x62e9), 0x33 },
	{ CCI_REG8(0x62ee), 0x1c },
	{ CCI_REG8(0x62ef), 0x33 },
	{ CCI_REG8(0x62f3), 0x33 },
	{ CCI_REG8(0x62f6), 0x1c },
	{ CCI_REG8(0x33f2), 0x01 },
	{ CCI_REG8(0x1f04), 0xa3 },
	{ CCI_REG8(0x1f05), 0x01 },
	{ CCI_REG8(0x406e), 0x00 },
	{ CCI_REG8(0x406f), 0x08 },
	{ CCI_REG8(0x4d08), 0x00 },
	{ CCI_REG8(0x4d09), 0x2c },
	{ CCI_REG8(0x4d0e), 0x00 },
	{ CCI_REG8(0x4d0f), 0x64 },
	{ CCI_REG8(0x4d18), 0x00 },
	{ CCI_REG8(0x4d19), 0xb1 },
	{ CCI_REG8(0x4d1e), 0x00 },
	{ CCI_REG8(0x4d1f), 0xcb },
	{ CCI_REG8(0x4d3a), 0x00 },
	{ CCI_REG8(0x4d3b), 0x91 },
	{ CCI_REG8(0x4d40), 0x00 },
	{ CCI_REG8(0x4d41), 0x64 },
	{ CCI_REG8(0x4d4c), 0x00 },
	{ CCI_REG8(0x4d4d), 0xe8 },
	{ CCI_REG8(0x4d52), 0x00 },
	{ CCI_REG8(0x4d53), 0xcb },
	{ CCI_REG8(0x4d78), 0x00 },
	{ CCI_REG8(0x4d79), 0x2c },
	{ CCI_REG8(0x4d7e), 0x00 },
	{ CCI_REG8(0x4d7f), 0x64 },
	{ CCI_REG8(0x4d88), 0x00 },
	{ CCI_REG8(0x4d89), 0xab },
	{ CCI_REG8(0x4d8e), 0x00 },
	{ CCI_REG8(0x4d8f), 0xcb },
	{ CCI_REG8(0x4da6), 0x00 },
	{ CCI_REG8(0x4da7), 0xe7 },
	{ CCI_REG8(0x4dac), 0x00 },
	{ CCI_REG8(0x4dad), 0xcb },
	{ CCI_REG8(0x5b98), 0x00 },
	{ CCI_REG8(0x5c52), 0x05 },
	{ CCI_REG8(0x5c57), 0x09 },
	{ CCI_REG8(0x5d94), 0x0a },
	{ CCI_REG8(0x5d9e), 0x0a },
	{ CCI_REG8(0x5e50), 0x22 },
	{ CCI_REG8(0x5e51), 0x22 },
	{ CCI_REG8(0x5e52), 0x07 },
	{ CCI_REG8(0x5e53), 0x20 },
	{ CCI_REG8(0x5e54), 0x06 },
	{ CCI_REG8(0x5e55), 0x23 },
	{ CCI_REG8(0x5e56), 0x0a },
	{ CCI_REG8(0x5e57), 0x23 },
	{ CCI_REG8(0x5e58), 0x0a },
	{ CCI_REG8(0x5e60), 0x25 },
	{ CCI_REG8(0x5e61), 0x29 },
	{ CCI_REG8(0x5e62), 0x1c },
	{ CCI_REG8(0x5e63), 0x26 },
	{ CCI_REG8(0x5e64), 0x1c },
	{ CCI_REG8(0x5e65), 0x2d },
	{ CCI_REG8(0x5e66), 0x1e },
	{ CCI_REG8(0x5e67), 0x2a },
	{ CCI_REG8(0x5e68), 0x1e },
	{ CCI_REG8(0x5e70), 0x26 },
	{ CCI_REG8(0x5e71), 0x26 },
	{ CCI_REG8(0x5e72), 0x22 },
	{ CCI_REG8(0x5e73), 0x23 },
	{ CCI_REG8(0x5e74), 0x20 },
	{ CCI_REG8(0x5e75), 0x28 },
	{ CCI_REG8(0x5e76), 0x23 },
	{ CCI_REG8(0x5e77), 0x28 },
	{ CCI_REG8(0x5e78), 0x23 },
	{ CCI_REG8(0x5e80), 0x28 },
	{ CCI_REG8(0x5e81), 0x28 },
	{ CCI_REG8(0x5e82), 0x29 },
	{ CCI_REG8(0x5e83), 0x27 },
	{ CCI_REG8(0x5e84), 0x26 },
	{ CCI_REG8(0x5e85), 0x2a },
	{ CCI_REG8(0x5e86), 0x2d },
	{ CCI_REG8(0x5e87), 0x2a },
	{ CCI_REG8(0x5e88), 0x2a },
	{ CCI_REG8(0x5e90), 0x26 },
	{ CCI_REG8(0x5e91), 0x23 },
	{ CCI_REG8(0x5e92), 0x28 },
	{ CCI_REG8(0x5e93), 0x28 },
	{ CCI_REG8(0x5e97), 0x2f },
	{ CCI_REG8(0x5e98), 0x2e },
	{ CCI_REG8(0x5e99), 0x32 },
	{ CCI_REG8(0x5e9a), 0x32 },
	{ CCI_REG8(0x5e9e), 0x50 },
	{ CCI_REG8(0x5e9f), 0x50 },
	{ CCI_REG8(0x5ea0), 0x1e },
	{ CCI_REG8(0x5ea1), 0x50 },
	{ CCI_REG8(0x5ea2), 0x1d },
	{ CCI_REG8(0x5ea3), 0x3e },
	{ CCI_REG8(0x5ea4), 0x14 },
	{ CCI_REG8(0x5ea5), 0x3e },
	{ CCI_REG8(0x5ea6), 0x14 },
	{ CCI_REG8(0x5eae), 0x58 },
	{ CCI_REG8(0x5eaf), 0x5e },
	{ CCI_REG8(0x5eb0), 0x4b },
	{ CCI_REG8(0x5eb1), 0x5a },
	{ CCI_REG8(0x5eb2), 0x4b },
	{ CCI_REG8(0x5eb3), 0x4c },
	{ CCI_REG8(0x5eb4), 0x3a },
	{ CCI_REG8(0x5eb5), 0x4c },
	{ CCI_REG8(0x5eb6), 0x38 },
	{ CCI_REG8(0x5ebe), 0x56 },
	{ CCI_REG8(0x5ebf), 0x57 },
	{ CCI_REG8(0x5ec0), 0x50 },
	{ CCI_REG8(0x5ec1), 0x55 },
	{ CCI_REG8(0x5ec2), 0x50 },
	{ CCI_REG8(0x5ec3), 0x46 },
	{ CCI_REG8(0x5ec4), 0x3e },
	{ CCI_REG8(0x5ec5), 0x46 },
	{ CCI_REG8(0x5ec6), 0x3e },
	{ CCI_REG8(0x5ece), 0x5a },
	{ CCI_REG8(0x5ecf), 0x5f },
	{ CCI_REG8(0x5ed0), 0x5e },
	{ CCI_REG8(0x5ed1), 0x5a },
	{ CCI_REG8(0x5ed2), 0x5a },
	{ CCI_REG8(0x5ed3), 0x50 },
	{ CCI_REG8(0x5ed4), 0x4c },
	{ CCI_REG8(0x5ed5), 0x50 },
	{ CCI_REG8(0x5ed6), 0x4c },
	{ CCI_REG8(0x5ede), 0x57 },
	{ CCI_REG8(0x5edf), 0x55 },
	{ CCI_REG8(0x5ee0), 0x46 },
	{ CCI_REG8(0x5ee1), 0x46 },
	{ CCI_REG8(0x5ee5), 0x73 },
	{ CCI_REG8(0x5ee6), 0x6e },
	{ CCI_REG8(0x5ee7), 0x5f },
	{ CCI_REG8(0x5ee8), 0x5a },
	{ CCI_REG8(0x5eec), 0x0a },
	{ CCI_REG8(0x5eed), 0x0a },
	{ CCI_REG8(0x5eee), 0x0f },
	{ CCI_REG8(0x5eef), 0x0a },
	{ CCI_REG8(0x5ef0), 0x0e },
	{ CCI_REG8(0x5ef1), 0x08 },
	{ CCI_REG8(0x5ef2), 0x0c },
	{ CCI_REG8(0x5ef3), 0x0c },
	{ CCI_REG8(0x5ef4), 0x0f },
	{ CCI_REG8(0x5efc), 0x0a },
	{ CCI_REG8(0x5efd), 0x0a },
	{ CCI_REG8(0x5efe), 0x14 },
	{ CCI_REG8(0x5eff), 0x0a },
	{ CCI_REG8(0x5f00), 0x14 },
	{ CCI_REG8(0x5f01), 0x0a },
	{ CCI_REG8(0x5f02), 0x14 },
	{ CCI_REG8(0x5f03), 0x0a },
	{ CCI_REG8(0x5f04), 0x19 },
	{ CCI_REG8(0x5f0c), 0x0a },
	{ CCI_REG8(0x5f0d), 0x0a },
	{ CCI_REG8(0x5f0e), 0x0a },
	{ CCI_REG8(0x5f0f), 0x05 },
	{ CCI_REG8(0x5f10), 0x0a },
	{ CCI_REG8(0x5f11), 0x06 },
	{ CCI_REG8(0x5f12), 0x08 },
	{ CCI_REG8(0x5f13), 0x0a },
	{ CCI_REG8(0x5f14), 0x0c },
	{ CCI_REG8(0x5f1c), 0x0a },
	{ CCI_REG8(0x5f1d), 0x0a },
	{ CCI_REG8(0x5f1e), 0x0a },
	{ CCI_REG8(0x5f1f), 0x0a },
	{ CCI_REG8(0x5f20), 0x0a },
	{ CCI_REG8(0x5f21), 0x0a },
	{ CCI_REG8(0x5f22), 0x0a },
	{ CCI_REG8(0x5f23), 0x0a },
	{ CCI_REG8(0x5f24), 0x0a },
	{ CCI_REG8(0x5f2c), 0x0a },
	{ CCI_REG8(0x5f2d), 0x05 },
	{ CCI_REG8(0x5f2e), 0x06 },
	{ CCI_REG8(0x5f2f), 0x0a },
	{ CCI_REG8(0x5f33), 0x0a },
	{ CCI_REG8(0x5f34), 0x0a },
	{ CCI_REG8(0x5f35), 0x0a },
	{ CCI_REG8(0x5f36), 0x0a },
	{ CCI_REG8(0x5f3a), 0x00 },
	{ CCI_REG8(0x5f3d), 0x02 },
	{ CCI_REG8(0x5f3f), 0x0a },
	{ CCI_REG8(0x5f4a), 0x0a },
	{ CCI_REG8(0x5f4b), 0x0a },
	{ CCI_REG8(0x5f4d), 0x0f },
	{ CCI_REG8(0x5f4f), 0x00 },
	{ CCI_REG8(0x5f51), 0x00 },
	{ CCI_REG8(0x5f5a), 0x00 },
	{ CCI_REG8(0x5f5b), 0x00 },
	{ CCI_REG8(0x5f5d), 0x0a },
	{ CCI_REG8(0x5f5e), 0x02 },
	{ CCI_REG8(0x5f5f), 0x0a },
	{ CCI_REG8(0x5f60), 0x0a },
	{ CCI_REG8(0x5f61), 0x00 },
	{ CCI_REG8(0x5f6a), 0x00 },
	{ CCI_REG8(0x5f6c), 0x0a },
	{ CCI_REG8(0x5f6d), 0x06 },
	{ CCI_REG8(0x5f6e), 0x0f },
	{ CCI_REG8(0x5f70), 0x00 },
	{ CCI_REG8(0x5f72), 0x00 },
	{ CCI_REG8(0x5f7a), 0x00 },
	{ CCI_REG8(0x5f7b), 0x0a },
	{ CCI_REG8(0x5f7c), 0x0a },
	{ CCI_REG8(0x5f7d), 0x00 },
	{ CCI_REG8(0x5f82), 0x06 },
	{ CCI_REG8(0x60c6), 0x36 },
	{ CCI_REG8(0x60c8), 0x36 },
	{ CCI_REG8(0x60d6), 0x36 },
	{ CCI_REG8(0x60d8), 0x36 },
	{ CCI_REG8(0x62df), 0x56 },
	{ CCI_REG8(0x62e0), 0x52 },
	{ CCI_REG8(0x62e4), 0x38 },
	{ CCI_REG8(0x62e5), 0x51 },
	{ CCI_REG8(0x62e9), 0x35 },
	{ CCI_REG8(0x62ea), 0x54 },
	{ CCI_REG8(0x62ee), 0x1d },
	{ CCI_REG8(0x62ef), 0x38 },
	{ CCI_REG8(0x62f3), 0x33 },
	{ CCI_REG8(0x62f6), 0x26 },
	{ CCI_REG8(0x6412), 0x1e },
	{ CCI_REG8(0x6413), 0x1e },
	{ CCI_REG8(0x6414), 0x1e },
	{ CCI_REG8(0x6415), 0x1e },
	{ CCI_REG8(0x6416), 0x1e },
	{ CCI_REG8(0x6417), 0x1e },
	{ CCI_REG8(0x6418), 0x1e },
	{ CCI_REG8(0x641a), 0x1e },
	{ CCI_REG8(0x641b), 0x1e },
	{ CCI_REG8(0x641c), 0x1e },
	{ CCI_REG8(0x641d), 0x1e },
	{ CCI_REG8(0x641e), 0x1e },
	{ CCI_REG8(0x641f), 0x1e },
	{ CCI_REG8(0x6420), 0x1e },
	{ CCI_REG8(0x6421), 0x1e },
	{ CCI_REG8(0x6422), 0x1e },
	{ CCI_REG8(0x6424), 0x1e },
	{ CCI_REG8(0x6425), 0x1e },
	{ CCI_REG8(0x6426), 0x1e },
	{ CCI_REG8(0x6427), 0x1e },
	{ CCI_REG8(0x6428), 0x1e },
	{ CCI_REG8(0x6429), 0x1e },
	{ CCI_REG8(0x642a), 0x1e },
	{ CCI_REG8(0x642b), 0x1e },
	{ CCI_REG8(0x642c), 0x1e },
	{ CCI_REG8(0x642e), 0x1e },
	{ CCI_REG8(0x642f), 0x1e },
	{ CCI_REG8(0x6430), 0x1e },
	{ CCI_REG8(0x6431), 0x1e },
	{ CCI_REG8(0x6432), 0x1e },
	{ CCI_REG8(0x6433), 0x1e },
	{ CCI_REG8(0x6434), 0x1e },
	{ CCI_REG8(0x6435), 0x1e },
	{ CCI_REG8(0x6436), 0x1e },
	{ CCI_REG8(0x6438), 0x1e },
	{ CCI_REG8(0x6439), 0x1e },
	{ CCI_REG8(0x643a), 0x1e },
	{ CCI_REG8(0x643b), 0x1e },
	{ CCI_REG8(0x643d), 0x1e },
	{ CCI_REG8(0x643e), 0x1e },
	{ CCI_REG8(0x643f), 0x1e },
	{ CCI_REG8(0x6441), 0x1e },
	{ CCI_REG8(0x33f2), 0x02 },
	{ CCI_REG8(0x1f08), 0x00 },
	{ CCI_REG8(0xa307), 0x30 },
	{ CCI_REG8(0xa309), 0x30 },
	{ CCI_REG8(0xa30b), 0x30 },
	{ CCI_REG8(0xa406), 0x03 },
	{ CCI_REG8(0xa407), 0x48 },
	{ CCI_REG8(0xa408), 0x03 },
	{ CCI_REG8(0xa409), 0x48 },
	{ CCI_REG8(0xa40a), 0x03 },
	{ CCI_REG8(0xa40b), 0x48 },
	{ CCI_REG8(0x825b), 0x01 },
	{ CCI_REG8(0xec12), 0x01 },
	{ CCI_REG8(0xec14), 0x3f },
	{ CCI_REG8(0xec15), 0x00 },
	{ CCI_REG8(0xec16), 0x20 },
	{ CCI_REG8(0xec17), 0x00 },
	{ CCI_REG8(0xec18), 0x1f },
	{ CCI_REG8(0xec19), 0xff },
	{ CCI_REG8(0xec1a), 0x00 },
	{ CCI_REG8(0xec1b), 0x00 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0106), 0x01 },
	{ CCI_REG8(0x305c), 0x00 },
};

/* 4096x3072, 2x2 binned, 30 fps */
static const struct cci_reg_sequence imx766_mode_4096x3072_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0342), 0x3d },
	{ CCI_REG8(0x0343), 0x00 },
	{ CCI_REG8(0x0340), 0x0d },
	{ CCI_REG8(0x0341), 0x7c },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0xff },
	{ CCI_REG8(0x034a), 0x17 },
	{ CCI_REG8(0x034b), 0xff },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3005), 0x02 },
	{ CCI_REG8(0x3120), 0x04 },
	{ CCI_REG8(0x3121), 0x01 },
	{ CCI_REG8(0x3200), 0x41 },
	{ CCI_REG8(0x3201), 0x41 },
	{ CCI_REG8(0x32d6), 0x00 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x10 },
	{ CCI_REG8(0x040d), 0x00 },
	{ CCI_REG8(0x040e), 0x0c },
	{ CCI_REG8(0x040f), 0x00 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x00 },
	{ CCI_REG8(0x034e), 0x0c },
	{ CCI_REG8(0x034f), 0x00 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x3c },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xe0 },
	{ CCI_REG8(0x30cc), 0x10 },
	{ CCI_REG8(0x30cd), 0x00 },
	{ CCI_REG8(0x30ce), 0x03 },
	{ CCI_REG8(0x30cf), 0x00 },
	{ CCI_REG8(0x319c), 0x01 },
	{ CCI_REG8(0xb542), 0x01 },
	{ CCI_REG8(0xb543), 0x02 },
	{ CCI_REG8(0xb59e), 0x01 },
	{ CCI_REG8(0x0202), 0x0d },
	{ CCI_REG8(0x0203), 0x4c },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x313a), 0x01 },
	{ CCI_REG8(0x313b), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x313c), 0x00 },
	{ CCI_REG8(0x313d), 0x00 },
	{ CCI_REG8(0x313e), 0x01 },
	{ CCI_REG8(0x313f), 0x00 },
	{ CCI_REG8(0x0860), 0x01 },
	{ CCI_REG8(0x0861), 0x2d },
	{ CCI_REG8(0x0862), 0x01 },
	{ CCI_REG8(0x0863), 0x2d },
	{ CCI_REG8(0x30b4), 0x01 },
	{ CCI_REG8(0x3066), 0x00 },
	{ CCI_REG8(0x3067), 0x30 },
	{ CCI_REG8(0x3068), 0x00 },
	{ CCI_REG8(0x3069), 0x30 },
	{ CCI_REG8(0x33d0), 0x00 },
	{ CCI_REG8(0x33d1), 0x00 },
	{ CCI_REG8(0x33d4), 0x01 },
	{ CCI_REG8(0x33dc), 0x0a },
	{ CCI_REG8(0x33dd), 0x0a },
	{ CCI_REG8(0x33de), 0x0a },
	{ CCI_REG8(0x33df), 0x0a },
	{ CCI_REG8(0x3070), 0x01 },
	{ CCI_REG8(0x3077), 0x01 },
	{ CCI_REG8(0x3078), 0x30 },
	{ CCI_REG8(0x3079), 0x01 },
	{ CCI_REG8(0x307a), 0x30 },
	{ CCI_REG8(0x307b), 0x01 },
	{ CCI_REG8(0x3080), 0x02 },
	{ CCI_REG8(0x3087), 0x02 },
	{ CCI_REG8(0x3088), 0x30 },
	{ CCI_REG8(0x3089), 0x02 },
	{ CCI_REG8(0x308a), 0x30 },
	{ CCI_REG8(0x308b), 0x02 },
	{ CCI_REG8(0x3901), 0x2b },
	{ CCI_REG8(0x3902), 0x00 },
	{ CCI_REG8(0x3903), 0x12 },
	{ CCI_REG8(0x3905), 0x2b },
	{ CCI_REG8(0x3906), 0x01 },
	{ CCI_REG8(0x3907), 0x12 },
	{ CCI_REG8(0x3909), 0x2b },
	{ CCI_REG8(0x390a), 0x02 },
	{ CCI_REG8(0x390b), 0x12 },
	{ CCI_REG8(0x3911), 0x00 },
	{ CCI_REG8(0x30cb), 0x00 },
};

/* 4096x2304, 2x2 binned, 16:9, 60 fps (RMX3301 stock mode 4) */
static const struct cci_reg_sequence imx766_mode_4096x2304_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0342), 0x3d },
	{ CCI_REG8(0x0343), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0x64 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x03 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0xff },
	{ CCI_REG8(0x034a), 0x14 },
	{ CCI_REG8(0x034b), 0xff },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3005), 0x02 },
	{ CCI_REG8(0x3120), 0x04 },
	{ CCI_REG8(0x3121), 0x01 },
	{ CCI_REG8(0x3200), 0x41 },
	{ CCI_REG8(0x3201), 0x41 },
	{ CCI_REG8(0x32d6), 0x00 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x10 },
	{ CCI_REG8(0x040d), 0x00 },
	{ CCI_REG8(0x040e), 0x09 },
	{ CCI_REG8(0x040f), 0x00 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x00 },
	{ CCI_REG8(0x034e), 0x09 },
	{ CCI_REG8(0x034f), 0x00 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xdc },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x05 },
	{ CCI_REG8(0x30cb), 0x00 },
	{ CCI_REG8(0x30cc), 0x10 },
	{ CCI_REG8(0x30cd), 0x00 },
	{ CCI_REG8(0x30ce), 0x03 },
	{ CCI_REG8(0x30cf), 0x00 },
	{ CCI_REG8(0x319c), 0x01 },
	{ CCI_REG8(0x0202), 0x09 },
	{ CCI_REG8(0x0203), 0x34 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x313a), 0x01 },
	{ CCI_REG8(0x313b), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x313c), 0x00 },
	{ CCI_REG8(0x313d), 0x00 },
	{ CCI_REG8(0x313e), 0x01 },
	{ CCI_REG8(0x313f), 0x00 },
	{ CCI_REG8(0x30b4), 0x01 },
	{ CCI_REG8(0x3066), 0x00 },
	{ CCI_REG8(0x3067), 0x30 },
	{ CCI_REG8(0x3068), 0x00 },
	{ CCI_REG8(0x3069), 0x30 },
	{ CCI_REG8(0x33d0), 0x00 },
	{ CCI_REG8(0x33d1), 0x00 },
	{ CCI_REG8(0x33d4), 0x01 },
	{ CCI_REG8(0x33dc), 0x0a },
	{ CCI_REG8(0x33dd), 0x0a },
	{ CCI_REG8(0x33de), 0x0a },
	{ CCI_REG8(0x33df), 0x0a },
	{ CCI_REG8(0x3070), 0x01 },
	{ CCI_REG8(0x3077), 0x01 },
	{ CCI_REG8(0x3078), 0x30 },
	{ CCI_REG8(0x3079), 0x01 },
	{ CCI_REG8(0x307a), 0x30 },
	{ CCI_REG8(0x307b), 0x01 },
	{ CCI_REG8(0x3080), 0x02 },
	{ CCI_REG8(0x3087), 0x02 },
	{ CCI_REG8(0x3088), 0x30 },
	{ CCI_REG8(0x3089), 0x02 },
	{ CCI_REG8(0x308a), 0x30 },
	{ CCI_REG8(0x308b), 0x02 },
	{ CCI_REG8(0x3901), 0x2b },
	{ CCI_REG8(0x3902), 0x00 },
	{ CCI_REG8(0x3903), 0x12 },
	{ CCI_REG8(0x3905), 0x2b },
	{ CCI_REG8(0x3906), 0x01 },
	{ CCI_REG8(0x3907), 0x12 },
	{ CCI_REG8(0x3909), 0x2b },
	{ CCI_REG8(0x390a), 0x02 },
	{ CCI_REG8(0x390b), 0x12 },
	{ CCI_REG8(0x3911), 0x00 },
};

/* 1920x1088, 4x4 binned, 16:9, up to 240 fps (RMX3301 stock mode 7) */
static const struct cci_reg_sequence imx766_mode_1920x1088_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0342), 0x15 },
	{ CCI_REG8(0x0343), 0xc0 },
	{ CCI_REG8(0x0340), 0x08 },
	{ CCI_REG8(0x0341), 0x80 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x03 },
	{ CCI_REG8(0x0347), 0x80 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0xff },
	{ CCI_REG8(0x034a), 0x14 },
	{ CCI_REG8(0x034b), 0x7f },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x44 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3005), 0x00 },
	{ CCI_REG8(0x3120), 0x00 },
	{ CCI_REG8(0x3121), 0x00 },
	{ CCI_REG8(0x3200), 0x43 },
	{ CCI_REG8(0x3201), 0x43 },
	{ CCI_REG8(0x32d6), 0x00 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x40 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0x80 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x40 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0x80 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x40 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x1c },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xe0 },
	{ CCI_REG8(0x30cb), 0x01 },
	{ CCI_REG8(0x30cc), 0x00 },
	{ CCI_REG8(0x30cd), 0x00 },
	{ CCI_REG8(0x30ce), 0x00 },
	{ CCI_REG8(0x30cf), 0x00 },
	{ CCI_REG8(0x319c), 0x00 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x04 },
	{ CCI_REG8(0x3847), 0x03 },
	{ CCI_REG8(0x38b0), 0x00 },
	{ CCI_REG8(0x38b1), 0x00 },
	{ CCI_REG8(0x38b2), 0x00 },
	{ CCI_REG8(0x38b3), 0x00 },
	{ CCI_REG8(0x38c4), 0x00 },
	{ CCI_REG8(0x38c5), 0x00 },
	{ CCI_REG8(0x38e0), 0x00 },
	{ CCI_REG8(0x38e1), 0x00 },
	{ CCI_REG8(0x8be4), 0x00 },
	{ CCI_REG8(0x8be5), 0x00 },
	{ CCI_REG8(0x3890), 0x00 },
	{ CCI_REG8(0x3891), 0x00 },
	{ CCI_REG8(0x3894), 0x00 },
	{ CCI_REG8(0x3895), 0x00 },
	{ CCI_REG8(0x4c3a), 0x02 },
	{ CCI_REG8(0x4c3b), 0xd2 },
	{ CCI_REG8(0x4c68), 0x04 },
	{ CCI_REG8(0x4c69), 0x7e },
	{ CCI_REG8(0x4cf8), 0x07 },
	{ CCI_REG8(0x4cf9), 0x9e },
	{ CCI_REG8(0x4db8), 0x08 },
	{ CCI_REG8(0x4db9), 0x98 },
	{ CCI_REG8(0x0202), 0x08 },
	{ CCI_REG8(0x0203), 0x50 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x313a), 0x01 },
	{ CCI_REG8(0x313b), 0xf4 },
	{ CCI_REG8(0x3803), 0x00 },
	{ CCI_REG8(0x3804), 0x17 },
	{ CCI_REG8(0x3805), 0xc0 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x313c), 0x00 },
	{ CCI_REG8(0x313d), 0x00 },
	{ CCI_REG8(0x313e), 0x01 },
	{ CCI_REG8(0x313f), 0x00 },
	{ CCI_REG8(0x0860), 0x01 },
	{ CCI_REG8(0x0861), 0x2d },
	{ CCI_REG8(0x0862), 0x01 },
	{ CCI_REG8(0x0863), 0x2d },
	{ CCI_REG8(0x30b4), 0x00 },
	{ CCI_REG8(0x3066), 0x00 },
	{ CCI_REG8(0x3067), 0x30 },
	{ CCI_REG8(0x3068), 0x00 },
	{ CCI_REG8(0x3069), 0x30 },
	{ CCI_REG8(0x33d0), 0x00 },
	{ CCI_REG8(0x33d1), 0x00 },
	{ CCI_REG8(0x33d4), 0x01 },
	{ CCI_REG8(0x33dc), 0x0a },
	{ CCI_REG8(0x33dd), 0x0a },
	{ CCI_REG8(0x33de), 0x0a },
	{ CCI_REG8(0x33df), 0x0a },
	{ CCI_REG8(0x3070), 0x01 },
	{ CCI_REG8(0x3077), 0x01 },
	{ CCI_REG8(0x3078), 0x30 },
	{ CCI_REG8(0x3079), 0x01 },
	{ CCI_REG8(0x307a), 0x30 },
	{ CCI_REG8(0x307b), 0x01 },
	{ CCI_REG8(0x3080), 0x02 },
	{ CCI_REG8(0x3087), 0x02 },
	{ CCI_REG8(0x3088), 0x30 },
	{ CCI_REG8(0x3089), 0x02 },
	{ CCI_REG8(0x308a), 0x30 },
	{ CCI_REG8(0x308b), 0x02 },
	{ CCI_REG8(0x3901), 0x2b },
	{ CCI_REG8(0x3902), 0x00 },
	{ CCI_REG8(0x3903), 0x12 },
	{ CCI_REG8(0x3905), 0x2b },
	{ CCI_REG8(0x3906), 0x01 },
	{ CCI_REG8(0x3907), 0x12 },
	{ CCI_REG8(0x3909), 0x2b },
	{ CCI_REG8(0x390a), 0x02 },
	{ CCI_REG8(0x390b), 0x12 },
	{ CCI_REG8(0x3911), 0x00 },
	{ CCI_REG8(0x0110), 0x00 },
	{ CCI_REG8(0xec12), 0x00 },
};

/* 8192x6144, full-res 50 MP Quad-Bayer, 24 fps (RMX3301 stock mode 0) */
static const struct cci_reg_sequence imx766_mode_8192x6144_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0342), 0x2d },
	{ CCI_REG8(0x0343), 0x20 },
	{ CCI_REG8(0x0340), 0x18 },
	{ CCI_REG8(0x0341), 0xaa },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0xff },
	{ CCI_REG8(0x034a), 0x17 },
	{ CCI_REG8(0x034b), 0xff },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x3005), 0x00 },
	{ CCI_REG8(0x3120), 0x00 },
	{ CCI_REG8(0x3121), 0x01 },
	{ CCI_REG8(0x3200), 0x00 },
	{ CCI_REG8(0x3201), 0x00 },
	{ CCI_REG8(0x32d6), 0x01 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x20 },
	{ CCI_REG8(0x040d), 0x00 },
	{ CCI_REG8(0x040e), 0x18 },
	{ CCI_REG8(0x040f), 0x00 },
	{ CCI_REG8(0x034c), 0x20 },
	{ CCI_REG8(0x034d), 0x00 },
	{ CCI_REG8(0x034e), 0x18 },
	{ CCI_REG8(0x034f), 0x00 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x56 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x08 },
	{ CCI_REG8(0x30cb), 0x00 },
	{ CCI_REG8(0x30cc), 0x10 },
	{ CCI_REG8(0x30cd), 0x00 },
	{ CCI_REG8(0x30ce), 0x03 },
	{ CCI_REG8(0x30cf), 0x00 },
	{ CCI_REG8(0x319c), 0x00 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x04 },
	{ CCI_REG8(0x3847), 0x00 },
	{ CCI_REG8(0x38b0), 0x00 },
	{ CCI_REG8(0x38b1), 0x00 },
	{ CCI_REG8(0x38b2), 0x00 },
	{ CCI_REG8(0x38b3), 0x00 },
	{ CCI_REG8(0x38c4), 0x02 },
	{ CCI_REG8(0x38c5), 0x26 },
	{ CCI_REG8(0x38e0), 0x00 },
	{ CCI_REG8(0x38e1), 0x00 },
	{ CCI_REG8(0x8be4), 0x00 },
	{ CCI_REG8(0x8be5), 0x00 },
	{ CCI_REG8(0x3890), 0x00 },
	{ CCI_REG8(0x3891), 0x00 },
	{ CCI_REG8(0x3894), 0x00 },
	{ CCI_REG8(0x3895), 0x00 },
	{ CCI_REG8(0x4c3a), 0x02 },
	{ CCI_REG8(0x4c3b), 0xd2 },
	{ CCI_REG8(0x4c68), 0x04 },
	{ CCI_REG8(0x4c69), 0x7e },
	{ CCI_REG8(0x4cf8), 0x07 },
	{ CCI_REG8(0x4cf9), 0x9e },
	{ CCI_REG8(0x4db8), 0x08 },
	{ CCI_REG8(0x4db9), 0x98 },
	{ CCI_REG8(0x0202), 0x18 },
	{ CCI_REG8(0x0203), 0x7a },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x313a), 0x01 },
	{ CCI_REG8(0x313b), 0xf4 },
	{ CCI_REG8(0x3803), 0x01 },
	{ CCI_REG8(0x3804), 0x16 },
	{ CCI_REG8(0x3805), 0xb0 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x313c), 0x00 },
	{ CCI_REG8(0x313d), 0x00 },
	{ CCI_REG8(0x313e), 0x01 },
	{ CCI_REG8(0x313f), 0x00 },
	{ CCI_REG8(0x30b4), 0x01 },
	{ CCI_REG8(0x3066), 0x00 },
	{ CCI_REG8(0x3067), 0x30 },
	{ CCI_REG8(0x3068), 0x00 },
	{ CCI_REG8(0x3069), 0x30 },
	{ CCI_REG8(0x33d0), 0x00 },
	{ CCI_REG8(0x33d1), 0x00 },
	{ CCI_REG8(0x33d4), 0x01 },
	{ CCI_REG8(0x33dc), 0x0a },
	{ CCI_REG8(0x33dd), 0x0a },
	{ CCI_REG8(0x33de), 0x0a },
	{ CCI_REG8(0x33df), 0x0a },
	{ CCI_REG8(0x3070), 0x01 },
	{ CCI_REG8(0x3077), 0x01 },
	{ CCI_REG8(0x3078), 0x30 },
	{ CCI_REG8(0x3079), 0x01 },
	{ CCI_REG8(0x307a), 0x30 },
	{ CCI_REG8(0x307b), 0x01 },
	{ CCI_REG8(0x3080), 0x02 },
	{ CCI_REG8(0x3087), 0x02 },
	{ CCI_REG8(0x3088), 0x30 },
	{ CCI_REG8(0x3089), 0x02 },
	{ CCI_REG8(0x308a), 0x30 },
	{ CCI_REG8(0x308b), 0x02 },
	{ CCI_REG8(0x3901), 0x2b },
	{ CCI_REG8(0x3902), 0x00 },
	{ CCI_REG8(0x3903), 0x12 },
	{ CCI_REG8(0x3905), 0x2b },
	{ CCI_REG8(0x3906), 0x01 },
	{ CCI_REG8(0x3907), 0x12 },
	{ CCI_REG8(0x3909), 0x2b },
	{ CCI_REG8(0x390a), 0x02 },
	{ CCI_REG8(0x390b), 0x12 },
	{ CCI_REG8(0x3911), 0x00 },
	{ CCI_REG8(0x0110), 0x00 },
	{ CCI_REG8(0xec12), 0x01 },
};

/*
 * Stock RMX3301 QTech IMX766 Mode[13]: 4096x3072@30 fps 1:1 remosaic
 * 2x lossless in-sensor center crop (2048, 1536, 4096, 3072) out of
 * 8192x6144. Selected via VIDIOC_SUBDEV_S_SELECTION (V4L2_SEL_TGT_CROP).
 */
static const struct cci_reg_sequence imx766_mode_4096x3072_crop_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x02 },
	{ CCI_REG8(0x0342), 0x2d },
	{ CCI_REG8(0x0343), 0x20 },
	{ CCI_REG8(0x0340), 0x13 },
	{ CCI_REG8(0x0341), 0x28 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x06 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0xff },
	{ CCI_REG8(0x034a), 0x11 },
	{ CCI_REG8(0x034b), 0xff },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x3005), 0x00 },
	{ CCI_REG8(0x3120), 0x00 },
	{ CCI_REG8(0x3121), 0x01 },
	{ CCI_REG8(0x3200), 0x00 },
	{ CCI_REG8(0x3201), 0x00 },
	{ CCI_REG8(0x32d6), 0x01 },
	{ CCI_REG8(0x0408), 0x08 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x10 },
	{ CCI_REG8(0x040d), 0x00 },
	{ CCI_REG8(0x040e), 0x0c },
	{ CCI_REG8(0x040f), 0x00 },
	{ CCI_REG8(0x034c), 0x10 },
	{ CCI_REG8(0x034d), 0x00 },
	{ CCI_REG8(0x034e), 0x0c },
	{ CCI_REG8(0x034f), 0x00 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xa6 },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x27 },
	{ CCI_REG8(0x30cb), 0x00 },
	{ CCI_REG8(0x30cc), 0x10 },
	{ CCI_REG8(0x30cd), 0x00 },
	{ CCI_REG8(0x30ce), 0x03 },
	{ CCI_REG8(0x30cf), 0x00 },
	{ CCI_REG8(0x319c), 0x00 },
	{ CCI_REG8(0x3800), 0x00 },
	{ CCI_REG8(0x3801), 0x00 },
	{ CCI_REG8(0x3802), 0x04 },
	{ CCI_REG8(0x3847), 0x00 },
	{ CCI_REG8(0x38b0), 0x00 },
	{ CCI_REG8(0x38b1), 0x00 },
	{ CCI_REG8(0x38b2), 0x00 },
	{ CCI_REG8(0x38b3), 0x00 },
	{ CCI_REG8(0x38c4), 0x02 },
	{ CCI_REG8(0x38c5), 0x26 },
	{ CCI_REG8(0x38e0), 0x00 },
	{ CCI_REG8(0x38e1), 0x00 },
	{ CCI_REG8(0x8be4), 0x00 },
	{ CCI_REG8(0x8be5), 0x00 },
	{ CCI_REG8(0x3890), 0x00 },
	{ CCI_REG8(0x3891), 0x00 },
	{ CCI_REG8(0x3894), 0x00 },
	{ CCI_REG8(0x3895), 0x00 },
	{ CCI_REG8(0x4c3a), 0x02 },
	{ CCI_REG8(0x4c3b), 0xd2 },
	{ CCI_REG8(0x4c68), 0x04 },
	{ CCI_REG8(0x4c69), 0x7e },
	{ CCI_REG8(0x4cf8), 0x07 },
	{ CCI_REG8(0x4cf9), 0x9e },
	{ CCI_REG8(0x4db8), 0x08 },
	{ CCI_REG8(0x4db9), 0x98 },
	{ CCI_REG8(0x0202), 0x12 },
	{ CCI_REG8(0x0203), 0xf8 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x313a), 0x01 },
	{ CCI_REG8(0x313b), 0xf4 },
	{ CCI_REG8(0x3803), 0x01 },
	{ CCI_REG8(0x3804), 0x16 },
	{ CCI_REG8(0x3805), 0xb0 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
	{ CCI_REG8(0x313c), 0x00 },
	{ CCI_REG8(0x313d), 0x00 },
	{ CCI_REG8(0x313e), 0x01 },
	{ CCI_REG8(0x313f), 0x00 },
	{ CCI_REG8(0x30b4), 0x01 },
	{ CCI_REG8(0x3066), 0x00 },
	{ CCI_REG8(0x3067), 0x30 },
	{ CCI_REG8(0x3068), 0x00 },
	{ CCI_REG8(0x3069), 0x30 },
	{ CCI_REG8(0x33d0), 0x00 },
	{ CCI_REG8(0x33d1), 0x00 },
	{ CCI_REG8(0x33d4), 0x01 },
	{ CCI_REG8(0x33dc), 0x0a },
	{ CCI_REG8(0x33dd), 0x0a },
	{ CCI_REG8(0x33de), 0x0a },
	{ CCI_REG8(0x33df), 0x0a },
	{ CCI_REG8(0x3070), 0x01 },
	{ CCI_REG8(0x3077), 0x01 },
	{ CCI_REG8(0x3078), 0x30 },
	{ CCI_REG8(0x3079), 0x01 },
	{ CCI_REG8(0x307a), 0x30 },
	{ CCI_REG8(0x307b), 0x01 },
	{ CCI_REG8(0x3080), 0x02 },
	{ CCI_REG8(0x3087), 0x02 },
	{ CCI_REG8(0x3088), 0x30 },
	{ CCI_REG8(0x3089), 0x02 },
	{ CCI_REG8(0x308a), 0x30 },
	{ CCI_REG8(0x308b), 0x02 },
	{ CCI_REG8(0x3901), 0x2b },
	{ CCI_REG8(0x3902), 0x00 },
	{ CCI_REG8(0x3903), 0x12 },
	{ CCI_REG8(0x3905), 0x2b },
	{ CCI_REG8(0x3906), 0x01 },
	{ CCI_REG8(0x3907), 0x12 },
	{ CCI_REG8(0x3909), 0x2b },
	{ CCI_REG8(0x390a), 0x02 },
	{ CCI_REG8(0x390b), 0x12 },
	{ CCI_REG8(0x3911), 0x00 },
	{ CCI_REG8(0x0110), 0x00 },
	{ CCI_REG8(0xec12), 0x01 },
};

static const s64 imx766_link_freqs[] = {
	537600000,	/* 19.2 MHz / 2 * 224 / 2 = 1075.2 Msps */
	626400000,	/* 19.2 MHz / 2 * 261 / 2 = 1252.8 Msps */
	1075200000,	/* 19.2 MHz / 2 * 224 / 1 = 2150.4 Msps */
	1267200000,	/* 19.2 MHz / 2 * 264 / 1 = 2534.4 Msps */
	708000000,	/* 19.2 MHz / 2 * 295 / 2 = 1416.0 Msps (2x remosaic crop) */
};

static const struct imx789_mode imx766_modes[] = {
	{
		.width = 4096,
		.height = 3072,
		.fll = 3452,
		.llp = 15616,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 8192,
			.height = 6144,
		},
		/* VT PLL: 19.2 MHz / 3 * 316 / 5, four pixels per clock */
		.pixel_rate = 1617920000,
		.link_freq_index = 0,
		.regs = imx766_mode_4096x3072_regs,
		.num_regs = ARRAY_SIZE(imx766_mode_4096x3072_regs),
	},
	{
		.width = 4096,
		.height = 2304,
		.fll = 2404,
		.llp = 15616,
		.crop = {
			.left = 0,
			.top = 768,
			.width = 8192,
			.height = 4608,
		},
		/* VT PLL: 19.2 MHz / 3 * 220 / 5, eight pixels per clock */
		.pixel_rate = 2252800000,
		.link_freq_index = 1,
		.regs = imx766_mode_4096x2304_regs,
		.num_regs = ARRAY_SIZE(imx766_mode_4096x2304_regs),
	},
	{
		.width = 1920,
		.height = 1088,
		.fll = 2176,
		.llp = 5568,
		.crop = {
			.left = 256,
			.top = 896,
			.width = 7680,
			.height = 4352,
		},
		/* VT PLL: 19.2 MHz / 3 * 284 / 5, eight pixels per clock */
		.pixel_rate = 2908160000,
		.link_freq_index = 2,
		.regs = imx766_mode_1920x1088_regs,
		.num_regs = ARRAY_SIZE(imx766_mode_1920x1088_regs),
	},
	{
		.width = 8192,
		.height = 6144,
		.fll = 6314,
		.llp = 11552,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 8192,
			.height = 6144,
		},
		/* VT PLL: 19.2 MHz / 3 * 342 / 5, four pixels per clock */
		.pixel_rate = 1751040000,
		.link_freq_index = 3,
		.remosaic = true,
		.regs = imx766_mode_8192x6144_regs,
		.num_regs = ARRAY_SIZE(imx766_mode_8192x6144_regs),
	},
	{
		.width = 4096,
		.height = 3072,
		.fll = 4904,
		.llp = 11552,
		.crop = {
			.left = 2048,
			.top = 1536,
			.width = 4096,
			.height = 3072,
		},
		/* VT PLL: 19.2 MHz / 3 * 166 / (2 * 5), 16 pixels per clock */
		.pixel_rate = 1699840000,
		.link_freq_index = 4,
		.remosaic = true,
		.regs = imx766_mode_4096x3072_crop_regs,
		.num_regs = ARRAY_SIZE(imx766_mode_4096x3072_crop_regs),
	},
};

static const struct imx789_chip imx766_chip = {
	.name = "imx766",
	.id = 0x0766,
	.init_regs = imx766_init_regs,
	.num_init_regs = ARRAY_SIZE(imx766_init_regs),
	.modes = imx766_modes,
	.num_modes = ARRAY_SIZE(imx766_modes),
	.link_freqs = imx766_link_freqs,
	.num_link_freqs = ARRAY_SIZE(imx766_link_freqs),
	.native_width = 8192,
	.native_height = 6144,
};

/* Bayer order by flip: none, h, v, h + v */
static const u32 imx789_bayer_codes[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static u32 imx789_code(struct imx789 *sensor)
{
	return imx789_bayer_codes[sensor->vflip->val << 1 | sensor->hflip->val];
}

static const char * const imx789_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Eight Vertical Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

static int imx789_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx789 *sensor = container_of(ctrl->handler, struct imx789,
					     ctrls);
	struct v4l2_subdev_state *state =
		v4l2_subdev_get_locked_active_state(&sensor->sd);
	const struct v4l2_mbus_framefmt *fmt =
		v4l2_subdev_state_get_format(state, 0);
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = fmt->height + ctrl->val - IMX789_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sensor->exposure,
					       sensor->exposure->minimum, max,
					       sensor->exposure->step,
					       min(sensor->exposure->default_value,
						   max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(sensor->regmap, IMX789_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(sensor->regmap, IMX789_REG_DIG_GAIN_GLOBAL,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(sensor->regmap, IMX789_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(sensor->regmap, IMX789_REG_FLL,
				fmt->height + ctrl->val, NULL);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(sensor->regmap, IMX789_REG_ORIENTATION,
				sensor->hflip->val | sensor->vflip->val << 1,
				NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->regmap, IMX789_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx789_ctrl_ops = {
	.s_ctrl = imx789_set_ctrl,
};

static int imx789_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = imx789_code(to_imx789(sd));

	return 0;
}

static bool imx789_mode_allowed(const struct imx789 *sensor,
				const struct imx789_mode *mode)
{
	return test_bit(mode->link_freq_index, &sensor->link_freq_bitmap);
}

static const struct imx789_mode *imx789_default_mode(const struct imx789 *sensor)
{
	const struct imx789_chip *chip = sensor->chip;
	unsigned int i;

	for (i = 0; i < chip->num_modes; i++) {
		if (imx789_mode_allowed(sensor, &chip->modes[i]))
			return &chip->modes[i];
	}

	return &chip->modes[0];
}

static s64 imx789_mode_max_analog_gain(const struct imx789 *sensor,
				       const struct imx789_mode *mode)
{
	/*
	 * Stock IMX766 module data allows 64x (code 1008) on binned modes and
	 * 16x (code 960) on 1x1 remosaic modes; IMX789 stays at 16x (960).
	 */
	if (sensor->chip == &imx766_chip && !mode->remosaic)
		return IMX766_ANA_GAIN_MAX;

	return IMX789_ANA_GAIN_MAX;
}

static const struct imx789_mode *imx789_find_mode_crop(const struct imx789 *sensor,
						       u32 width, u32 height,
						       const struct v4l2_rect *crop)
{
	const struct imx789_chip *chip = sensor->chip;
	const struct imx789_mode *best = imx789_default_mode(sensor);
	u64 best_err = U64_MAX;
	unsigned int i;

	for (i = 0; i < chip->num_modes; i++) {
		const struct imx789_mode *m = &chip->modes[i];
		u64 err;

		if (!imx789_mode_allowed(sensor, m))
			continue;

		err = (u64)(abs_diff(m->width, width) +
			    abs_diff(m->height, height)) << 20;
		if (crop) {
			err += abs_diff(m->crop.width, crop->width) +
			       abs_diff(m->crop.height, crop->height) +
			       abs_diff(m->crop.left, crop->left) +
			       abs_diff(m->crop.top, crop->top);
		}
		if (err < best_err) {
			best_err = err;
			best = m;
		}
	}

	return best;
}

static const struct imx789_mode *
imx789_find_mode_by_crop(const struct imx789 *sensor,
			 const struct v4l2_rect *crop, u32 width, u32 height)
{
	const struct imx789_chip *chip = sensor->chip;
	const struct imx789_mode *best = imx789_default_mode(sensor);
	u64 best_err = U64_MAX;
	unsigned int i;

	for (i = 0; i < chip->num_modes; i++) {
		const struct imx789_mode *m = &chip->modes[i];
		u64 err;

		if (!imx789_mode_allowed(sensor, m))
			continue;

		err = (u64)(abs_diff(m->crop.width, crop->width) +
			    abs_diff(m->crop.height, crop->height) +
			    abs_diff(m->crop.left, crop->left) +
			    abs_diff(m->crop.top, crop->top)) << 20;
		err += abs_diff(m->width, width) + abs_diff(m->height, height);
		if (err < best_err) {
			best_err = err;
			best = m;
		}
	}

	return best;
}

static const struct imx789_mode *imx789_find_mode(const struct imx789 *sensor,
						  u32 width, u32 height)
{
	return imx789_find_mode_crop(sensor, width, height, NULL);
}

static int imx789_apply_mode_ctrls(struct imx789 *sensor,
				   const struct imx789_mode *mode)
{
	s64 exposure_max, gain_max;
	int ret;

	ret = __v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(sensor->vblank,
				       mode->fll - mode->height,
				       IMX789_FLL_MAX - mode->height, 1,
				       mode->fll - mode->height);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(sensor->vblank, mode->fll - mode->height);
	if (ret)
		return ret;

	exposure_max = mode->fll - IMX789_EXPOSURE_MARGIN;
	ret = __v4l2_ctrl_modify_range(sensor->exposure,
				       sensor->exposure->minimum, exposure_max,
				       sensor->exposure->step,
				       min(sensor->exposure->default_value,
					   exposure_max));
	if (ret)
		return ret;

	gain_max = imx789_mode_max_analog_gain(sensor, mode);
	ret = __v4l2_ctrl_modify_range(sensor->analogue_gain, 0, gain_max, 1,
				       0);
	if (ret)
		return ret;

	return __v4l2_ctrl_modify_range(sensor->hblank,
					mode->llp - mode->width,
					mode->llp - mode->width, 1,
					mode->llp - mode->width);
}

static int imx789_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx789 *sensor = to_imx789(sd);
	const struct imx789_chip *chip = sensor->chip;
	unsigned int i, j, idx = 0;

	if (fse->code != imx789_code(sensor))
		return -EINVAL;

	for (i = 0; i < chip->num_modes; i++) {
		bool dup = false;

		if (!imx789_mode_allowed(sensor, &chip->modes[i]))
			continue;

		for (j = 0; j < i; j++) {
			if (imx789_mode_allowed(sensor, &chip->modes[j]) &&
			    chip->modes[j].width == chip->modes[i].width &&
			    chip->modes[j].height == chip->modes[i].height) {
				dup = true;
				break;
			}
		}
		if (dup)
			continue;

		if (idx++ == fse->index) {
			fse->min_width = chip->modes[i].width;
			fse->max_width = fse->min_width;
			fse->min_height = chip->modes[i].height;
			fse->max_height = fse->min_height;
			return 0;
		}
	}

	return -EINVAL;
}

static int imx789_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx789 *sensor = to_imx789(sd);
	const struct v4l2_rect *crop =
		v4l2_subdev_state_get_crop(state, fmt->pad);
	const struct imx789_mode *mode;

	if (crop->width && crop->height)
		mode = imx789_find_mode_crop(sensor, fmt->format.width,
					     fmt->format.height, crop);
	else
		mode = imx789_find_mode(sensor, fmt->format.width,
					fmt->format.height);

	fmt->format.code = imx789_code(sensor);
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	*v4l2_subdev_state_get_crop(state, fmt->pad) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	return imx789_apply_mode_ctrls(sensor, mode);
}

static int imx789_set_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct imx789 *sensor = to_imx789(sd);
	struct v4l2_mbus_framefmt *fmt;
	const struct imx789_mode *mode;
	struct v4l2_rect req;

	if (sel->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	req.left = clamp_t(s32, sel->r.left, 0, sensor->chip->native_width);
	req.top = clamp_t(s32, sel->r.top, 0, sensor->chip->native_height);
	req.width = min(sel->r.width, sensor->chip->native_width);
	req.height = min(sel->r.height, sensor->chip->native_height);

	fmt = v4l2_subdev_state_get_format(state, sel->pad);
	mode = imx789_find_mode_by_crop(sensor, &req, fmt->width, fmt->height);
	sel->r = mode->crop;
	*v4l2_subdev_state_get_crop(state, sel->pad) = mode->crop;
	fmt->width = mode->width;
	fmt->height = mode->height;

	if (sel->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	return imx789_apply_mode_ctrls(sensor, mode);
}

static int imx789_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, sel->pad);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = to_imx789(sd)->chip->native_width;
		sel->r.height = to_imx789(sd)->chip->native_height;
		return 0;
	}

	return -EINVAL;
}

static int imx789_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	const struct imx789_mode *mode = imx789_default_mode(to_imx789(sd));
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = mode->width,
			.height = mode->height,
		},
	};

	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	return imx789_set_pad_format(sd, NULL, state, &fmt);
}

static int imx789_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx789 *sensor = to_imx789(sd);
	const struct cci_reg_sequence *init_regs = sensor->chip->init_regs;
	unsigned int num_init_regs = sensor->chip->num_init_regs;
	const struct v4l2_mbus_framefmt *fmt;
	const struct v4l2_rect *crop;
	const struct imx789_mode *mode;
	int ret;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	fmt = v4l2_subdev_state_get_format(state, 0);
	crop = v4l2_subdev_state_get_crop(state, 0);
	mode = imx789_find_mode_crop(sensor, fmt->width, fmt->height, crop);

	if (sensor->chip == &imx766_chip && sensor->qsc) {
		init_regs = imx766_qtech_init_regs;
		num_init_regs = ARRAY_SIZE(imx766_qtech_init_regs);
	}

	ret = cci_multi_reg_write(sensor->regmap, init_regs, num_init_regs,
				  NULL);
	if (ret)
		goto err_put;

	if (mode->remosaic && sensor->qsc) {
		ret = regmap_bulk_write(sensor->regmap,
					CCI_REG_ADDR(IMX766_REG_QSC),
					sensor->qsc, IMX766_QSC_SIZE);
		if (ret)
			goto err_put;
	}

	ret = cci_multi_reg_write(sensor->regmap, mode->regs, mode->num_regs,
				  NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sensor->regmap, IMX789_REG_MODE_SELECT,
			IMX789_MODE_STREAMING, NULL);
	if (ret)
		goto err_put;

	__v4l2_ctrl_grab(sensor->hflip, true);
	__v4l2_ctrl_grab(sensor->vflip, true);

	return 0;

err_put:
	dev_err(sensor->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put(sensor->dev);

	return ret;
}

static int imx789_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx789 *sensor = to_imx789(sd);
	int ret;

	ret = cci_write(sensor->regmap, IMX789_REG_MODE_SELECT,
			IMX789_MODE_STANDBY, NULL);
	if (ret)
		dev_err(sensor->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(sensor->hflip, false);
	__v4l2_ctrl_grab(sensor->vflip, false);

	pm_runtime_put(sensor->dev);

	return 0;
}

static const struct v4l2_subdev_video_ops imx789_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx789_pad_ops = {
	.enum_mbus_code = imx789_enum_mbus_code,
	.enum_frame_size = imx789_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx789_set_pad_format,
	.get_selection = imx789_get_selection,
	.set_selection = imx789_set_selection,
	.enable_streams = imx789_enable_streams,
	.disable_streams = imx789_disable_streams,
};

static const struct v4l2_subdev_ops imx789_subdev_ops = {
	.video = &imx789_video_ops,
	.pad = &imx789_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx789_internal_ops = {
	.init_state = imx789_init_state,
};

static int imx789_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx789 *sensor = to_imx789(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies),
				    sensor->supplies);
	if (ret)
		return ret;

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(sensor->clk);
	if (ret) {
		gpiod_set_value_cansleep(sensor->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(sensor->supplies),
				       sensor->supplies);
		return ret;
	}

	usleep_range(10000, 12000);

	return 0;
}

static int imx789_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx789 *sensor = to_imx789(sd);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(sensor->clk);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);

	return 0;
}

static int imx789_init_controls(struct imx789 *sensor)
{
	const struct imx789_mode *mode = imx789_default_mode(sensor);
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 12);

	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL,
						   V4L2_CID_LINK_FREQ,
						   sensor->chip->num_link_freqs - 1,
						   mode->link_freq_index,
						   sensor->chip->link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, NULL,
					       V4L2_CID_PIXEL_RATE,
					       mode->pixel_rate,
					       mode->pixel_rate, 1,
					       mode->pixel_rate);

	sensor->vblank = v4l2_ctrl_new_std(hdl, &imx789_ctrl_ops,
					   V4L2_CID_VBLANK,
					   mode->fll - mode->height,
					   IMX789_FLL_MAX - mode->height, 1,
					   mode->fll - mode->height);

	sensor->hblank = v4l2_ctrl_new_std(hdl, NULL,
					   V4L2_CID_HBLANK,
					   mode->llp - mode->width,
					   mode->llp - mode->width, 1,
					   mode->llp - mode->width);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->exposure = v4l2_ctrl_new_std(hdl, &imx789_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX789_EXPOSURE_MIN,
					     mode->fll - IMX789_EXPOSURE_MARGIN,
					     1, 1000);

	sensor->analogue_gain = v4l2_ctrl_new_std(hdl, &imx789_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN, 0,
						  imx789_mode_max_analog_gain(sensor, mode),
						  1, 0);

	v4l2_ctrl_new_std(hdl, &imx789_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX789_DGTL_GAIN_MIN, IMX789_DGTL_GAIN_MAX, 1,
			  IMX789_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &imx789_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx789_test_pattern_menu) - 1,
				     0, 0, imx789_test_pattern_menu);

	sensor->hflip = v4l2_ctrl_new_std(hdl, &imx789_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (sensor->hflip)
		sensor->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	sensor->vflip = v4l2_ctrl_new_std(hdl, &imx789_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (sensor->vflip)
		sensor->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	v4l2_ctrl_new_fwnode_properties(hdl, &imx789_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

static int imx789_parse_endpoint(struct imx789 *sensor)
{
	struct v4l2_fwnode_endpoint ep = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	struct fwnode_handle *fwnode;
	unsigned long bitmap;
	int ret;

	fwnode = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!fwnode)
		return -ENXIO;

	ret = v4l2_fwnode_endpoint_alloc_parse(fwnode, &ep);
	fwnode_handle_put(fwnode);
	if (ret)
		return ret;

	if (ep.bus.mipi_csi2.num_data_lanes != 3) {
		ret = dev_err_probe(sensor->dev, -EINVAL,
				    "need 3 C-PHY trios, got %u\n",
				    ep.bus.mipi_csi2.num_data_lanes);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(sensor->dev, ep.link_frequencies,
				       ep.nr_of_link_frequencies,
				       sensor->chip->link_freqs,
				       sensor->chip->num_link_freqs, &bitmap);
	if (!ret)
		sensor->link_freq_bitmap = bitmap;
out:
	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int imx789_get_qsc(struct imx789 *sensor, struct device *dev)
{
	struct nvmem_cell *cell;
	size_t len;
	void *qsc;

	cell = devm_nvmem_cell_get(dev, "qsc");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -ENOENT)
			return 0;
		return dev_err_probe(dev, PTR_ERR(cell),
				     "failed to get QSC nvmem cell\n");
	}

	qsc = nvmem_cell_read(cell, &len);
	if (IS_ERR(qsc))
		return dev_err_probe(dev, PTR_ERR(qsc),
				     "failed to read QSC data\n");

	if (len != IMX766_QSC_SIZE) {
		kfree(qsc);
		return dev_err_probe(dev, -EINVAL,
				     "QSC data is %zu bytes, expected %u\n",
				     len, IMX766_QSC_SIZE);
	}

	sensor->qsc = devm_kmemdup(dev, qsc, len, GFP_KERNEL);
	kfree(qsc);

	return sensor->qsc ? 0 : -ENOMEM;
}

static int imx789_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx789 *sensor;
	u64 id;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	sensor->chip = device_get_match_data(dev);

	ret = imx789_parse_endpoint(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse endpoint\n");

	sensor->clk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(dev, PTR_ERR(sensor->clk),
				     "failed to get clock\n");
	if (clk_get_rate(sensor->clk) != IMX789_EXT_CLK)
		return dev_err_probe(dev, -EINVAL, "unsupported clock rate %lu\n",
				     clk_get_rate(sensor->clk));

	ret = imx789_get_qsc(sensor, dev);
	if (ret)
		return ret;

	for (unsigned int i = 0; i < ARRAY_SIZE(imx789_supply_names); i++)
		sensor->supplies[i].supply = imx789_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sensor->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset gpio\n");

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	v4l2_i2c_subdev_init(&sensor->sd, client, &imx789_subdev_ops);
	v4l2_i2c_subdev_set_name(&sensor->sd, client, sensor->chip->name, NULL);

	ret = imx789_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = cci_read(sensor->regmap, IMX789_REG_CHIP_ID, &id, NULL);
	if (ret) {
		dev_err_probe(dev, ret, "failed to read chip id\n");
		goto err_power_off;
	}
	if (id != sensor->chip->id) {
		ret = dev_err_probe(dev, -ENODEV, "unexpected chip id 0x%04llx\n",
				    id);
		goto err_power_off;
	}

	ret = imx789_init_controls(sensor);
	if (ret)
		goto err_power_off;

	sensor->sd.internal_ops = &imx789_internal_ops;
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

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
err_power_off:
	imx789_power_off(dev);

	return ret;
}

static void imx789_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		imx789_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx789_pm_ops, imx789_power_off,
				 imx789_power_on, NULL);

static const struct of_device_id imx789_of_match[] = {
	{ .compatible = "sony,imx766", .data = &imx766_chip },
	{ .compatible = "sony,imx789", .data = &imx789_chip },
	{ }
};
MODULE_DEVICE_TABLE(of, imx789_of_match);

static struct i2c_driver imx789_driver = {
	.driver = {
		.name = "imx789",
		.of_match_table = imx789_of_match,
		.pm = pm_ptr(&imx789_pm_ops),
	},
	.probe = imx789_probe,
	.remove = imx789_remove,
};
module_i2c_driver(imx789_driver);

MODULE_DESCRIPTION("Sony IMX789/IMX766 image sensor driver");
MODULE_LICENSE("GPL");
