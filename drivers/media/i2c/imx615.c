// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX615 32 MP 10-bit RAW MIPI CSI-2 image sensor driver
 *
 * Register sequences extracted from the Realme GT2 Pro (ferrari) front
 * camera module data (com.qti.sensormodule.qtech_imx615.bin).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define IMX615_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX615_CHIP_ID			0x0615

#define IMX615_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX615_MODE_STANDBY		0x00
#define IMX615_MODE_STREAMING		0x01

#define IMX615_REG_ORIENTATION		CCI_REG8(0x0101)

#define IMX615_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX615_EXPOSURE_MIN		16
#define IMX615_EXPOSURE_MARGIN		48

/* Sony 10-bit gain code: gain = 1024 / (1024 - code), 64x at 1008 (0x03f0) */
#define IMX615_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX615_ANA_GAIN_MIN		0
#define IMX615_ANA_GAIN_MAX		1008

/* Per-channel digital gain: U8.8 fixed point (0x0100 = 1.0x) */
#define IMX615_REG_DIG_GAIN_GR		CCI_REG16(0x020e)
#define IMX615_REG_DIG_GAIN_R		CCI_REG16(0x0210)
#define IMX615_REG_DIG_GAIN_B		CCI_REG16(0x0212)
#define IMX615_REG_DIG_GAIN_GB		CCI_REG16(0x0214)
#define IMX615_DGTL_GAIN_MIN		0x0100
#define IMX615_DGTL_GAIN_MAX		0x0fff
#define IMX615_DGTL_GAIN_DEFAULT	0x0100

#define IMX615_REG_FLL			CCI_REG16(0x0340)
#define IMX615_FLL_MAX			0xfffb

#define IMX615_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX615_EXT_CLK			19200000
#define IMX615_DATA_LANES		4

#define IMX615_NATIVE_WIDTH		6560
#define IMX615_NATIVE_HEIGHT		4928

static const char * const imx615_supply_names[] = {
	"avdd",
	"dvdd",
	"dovdd",
};

struct imx615_mode {
	u32 width;
	u32 height;
	u32 fll;
	u32 llp;
	struct v4l2_rect crop;
	unsigned int link_freq_index;
	u64 pixel_rate;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx615 {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *clk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx615_supply_names)];

	const struct imx615_mode *mode;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

#define to_imx615(_sd) container_of(_sd, struct imx615, sd)

static const struct cci_reg_sequence imx615_init_regs[] = {
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x3c7e), 0x01 },
	{ CCI_REG8(0x3c7f), 0x01 },
	{ CCI_REG8(0x0111), 0x02 },
	{ CCI_REG8(0x380c), 0x00 },
	{ CCI_REG8(0x3c00), 0x01 },
	{ CCI_REG8(0x3c01), 0x00 },
	{ CCI_REG8(0x3c02), 0x00 },
	{ CCI_REG8(0x3c03), 0x03 },
	{ CCI_REG8(0x3c04), 0xff },
	{ CCI_REG8(0x3c05), 0x01 },
	{ CCI_REG8(0x3c06), 0x00 },
	{ CCI_REG8(0x3c07), 0x00 },
	{ CCI_REG8(0x3c08), 0x03 },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c0a), 0x00 },
	{ CCI_REG8(0x3c0b), 0x00 },
	{ CCI_REG8(0x3c0c), 0x10 },
	{ CCI_REG8(0x3c0d), 0x10 },
	{ CCI_REG8(0x3c0e), 0x10 },
	{ CCI_REG8(0x3c0f), 0x10 },
	{ CCI_REG8(0x3c10), 0x10 },
	{ CCI_REG8(0x3c11), 0x20 },
	{ CCI_REG8(0x3c15), 0x00 },
	{ CCI_REG8(0x3c16), 0x00 },
	{ CCI_REG8(0x3c17), 0x01 },
	{ CCI_REG8(0x3c18), 0x00 },
	{ CCI_REG8(0x3c19), 0x01 },
	{ CCI_REG8(0x3c1a), 0x00 },
	{ CCI_REG8(0x3c1b), 0x01 },
	{ CCI_REG8(0x3c1c), 0x00 },
	{ CCI_REG8(0x3c1d), 0x01 },
	{ CCI_REG8(0x3c1e), 0x00 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3f89), 0x01 },
	{ CCI_REG8(0x3f8f), 0x01 },
	{ CCI_REG8(0x53b9), 0x01 },
	{ CCI_REG8(0x62c4), 0x04 },
	{ CCI_REG8(0x658f), 0x07 },
	{ CCI_REG8(0x6590), 0x05 },
	{ CCI_REG8(0x6591), 0x07 },
	{ CCI_REG8(0x6592), 0x05 },
	{ CCI_REG8(0x6593), 0x07 },
	{ CCI_REG8(0x6594), 0x05 },
	{ CCI_REG8(0x6595), 0x07 },
	{ CCI_REG8(0x6596), 0x05 },
	{ CCI_REG8(0x6597), 0x05 },
	{ CCI_REG8(0x6598), 0x05 },
	{ CCI_REG8(0x6599), 0x05 },
	{ CCI_REG8(0x659a), 0x05 },
	{ CCI_REG8(0x659b), 0x05 },
	{ CCI_REG8(0x659c), 0x05 },
	{ CCI_REG8(0x659d), 0x05 },
	{ CCI_REG8(0x659e), 0x07 },
	{ CCI_REG8(0x659f), 0x05 },
	{ CCI_REG8(0x65a0), 0x07 },
	{ CCI_REG8(0x65a1), 0x05 },
	{ CCI_REG8(0x65a2), 0x07 },
	{ CCI_REG8(0x65a3), 0x05 },
	{ CCI_REG8(0x65a4), 0x07 },
	{ CCI_REG8(0x65a5), 0x05 },
	{ CCI_REG8(0x65a6), 0x05 },
	{ CCI_REG8(0x65a7), 0x05 },
	{ CCI_REG8(0x65a8), 0x05 },
	{ CCI_REG8(0x65a9), 0x05 },
	{ CCI_REG8(0x65aa), 0x05 },
	{ CCI_REG8(0x65ab), 0x05 },
	{ CCI_REG8(0x65ac), 0x05 },
	{ CCI_REG8(0x65ad), 0x07 },
	{ CCI_REG8(0x65ae), 0x07 },
	{ CCI_REG8(0x65af), 0x07 },
	{ CCI_REG8(0x65b0), 0x05 },
	{ CCI_REG8(0x65b1), 0x05 },
	{ CCI_REG8(0x65b2), 0x05 },
	{ CCI_REG8(0x65b3), 0x05 },
	{ CCI_REG8(0x65b4), 0x07 },
	{ CCI_REG8(0x65b5), 0x07 },
	{ CCI_REG8(0x65b6), 0x07 },
	{ CCI_REG8(0x65b7), 0x07 },
	{ CCI_REG8(0x65b8), 0x05 },
	{ CCI_REG8(0x65b9), 0x05 },
	{ CCI_REG8(0x65ba), 0x05 },
	{ CCI_REG8(0x65bb), 0x05 },
	{ CCI_REG8(0x65bc), 0x05 },
	{ CCI_REG8(0x65bd), 0x05 },
	{ CCI_REG8(0x65be), 0x05 },
	{ CCI_REG8(0x65bf), 0x05 },
	{ CCI_REG8(0x65c0), 0x05 },
	{ CCI_REG8(0x65c1), 0x05 },
	{ CCI_REG8(0x65c2), 0x05 },
	{ CCI_REG8(0x65c3), 0x05 },
	{ CCI_REG8(0x65c4), 0x05 },
	{ CCI_REG8(0x65c5), 0x05 },
	{ CCI_REG8(0x6e1c), 0x00 },
	{ CCI_REG8(0x6e1d), 0x00 },
	{ CCI_REG8(0x6e25), 0x00 },
	{ CCI_REG8(0x6e38), 0x03 },
	{ CCI_REG8(0x895c), 0x01 },
	{ CCI_REG8(0x895d), 0x00 },
	{ CCI_REG8(0x8966), 0x00 },
	{ CCI_REG8(0x8967), 0x4e },
	{ CCI_REG8(0x896a), 0x00 },
	{ CCI_REG8(0x896b), 0x24 },
	{ CCI_REG8(0x896f), 0x34 },
	{ CCI_REG8(0x8976), 0x00 },
	{ CCI_REG8(0x8977), 0x00 },
	{ CCI_REG8(0x9004), 0x1f },
	{ CCI_REG8(0x9200), 0xb7 },
	{ CCI_REG8(0x9201), 0x34 },
	{ CCI_REG8(0x9202), 0xb7 },
	{ CCI_REG8(0x9203), 0x36 },
	{ CCI_REG8(0x9204), 0xb7 },
	{ CCI_REG8(0x9205), 0x37 },
	{ CCI_REG8(0x9206), 0xb7 },
	{ CCI_REG8(0x9207), 0x38 },
	{ CCI_REG8(0x9208), 0xb7 },
	{ CCI_REG8(0x9209), 0x39 },
	{ CCI_REG8(0x920a), 0xb7 },
	{ CCI_REG8(0x920b), 0x3a },
	{ CCI_REG8(0x920c), 0xb7 },
	{ CCI_REG8(0x920d), 0x3c },
	{ CCI_REG8(0x920e), 0xb7 },
	{ CCI_REG8(0x920f), 0x3d },
	{ CCI_REG8(0x9210), 0xb7 },
	{ CCI_REG8(0x9211), 0x3e },
	{ CCI_REG8(0x9212), 0xb7 },
	{ CCI_REG8(0x9213), 0x3f },
	{ CCI_REG8(0x9214), 0xf6 },
	{ CCI_REG8(0x9215), 0x13 },
	{ CCI_REG8(0x9216), 0xf6 },
	{ CCI_REG8(0x9217), 0x34 },
	{ CCI_REG8(0x9218), 0xf4 },
	{ CCI_REG8(0x9219), 0xa7 },
	{ CCI_REG8(0x921a), 0xf4 },
	{ CCI_REG8(0x921b), 0xaa },
	{ CCI_REG8(0x921c), 0xf4 },
	{ CCI_REG8(0x921d), 0xad },
	{ CCI_REG8(0x921e), 0xf4 },
	{ CCI_REG8(0x921f), 0xb0 },
	{ CCI_REG8(0x9220), 0xf4 },
	{ CCI_REG8(0x9221), 0xb3 },
	{ CCI_REG8(0x9222), 0x85 },
	{ CCI_REG8(0x9223), 0x77 },
	{ CCI_REG8(0x9224), 0xc4 },
	{ CCI_REG8(0x9225), 0x4b },
	{ CCI_REG8(0x9226), 0xc4 },
	{ CCI_REG8(0x9227), 0x4c },
	{ CCI_REG8(0x9228), 0xc4 },
	{ CCI_REG8(0x9229), 0x4d },
	{ CCI_REG8(0x922a), 0xf5 },
	{ CCI_REG8(0x922b), 0x5e },
	{ CCI_REG8(0x922c), 0xf5 },
	{ CCI_REG8(0x922d), 0x5f },
	{ CCI_REG8(0x922e), 0xf5 },
	{ CCI_REG8(0x922f), 0x64 },
	{ CCI_REG8(0x9230), 0xf5 },
	{ CCI_REG8(0x9231), 0x65 },
	{ CCI_REG8(0x9232), 0xf5 },
	{ CCI_REG8(0x9233), 0x6a },
	{ CCI_REG8(0x9234), 0xf5 },
	{ CCI_REG8(0x9235), 0x6b },
	{ CCI_REG8(0x9236), 0xf5 },
	{ CCI_REG8(0x9237), 0x70 },
	{ CCI_REG8(0x9238), 0xf5 },
	{ CCI_REG8(0x9239), 0x71 },
	{ CCI_REG8(0x923a), 0xf5 },
	{ CCI_REG8(0x923b), 0x76 },
	{ CCI_REG8(0x923c), 0xf5 },
	{ CCI_REG8(0x923d), 0x77 },
	{ CCI_REG8(0x9810), 0x14 },
	{ CCI_REG8(0x9814), 0x14 },
	{ CCI_REG8(0xc020), 0x00 },
	{ CCI_REG8(0xc026), 0x00 },
	{ CCI_REG8(0xc027), 0x00 },
	{ CCI_REG8(0xc448), 0x01 },
	{ CCI_REG8(0xc44f), 0x01 },
	{ CCI_REG8(0xc450), 0x00 },
	{ CCI_REG8(0xc451), 0x00 },
	{ CCI_REG8(0xc452), 0x01 },
	{ CCI_REG8(0xc455), 0x00 },
	{ CCI_REG8(0xe186), 0x36 },
	{ CCI_REG8(0xe206), 0x35 },
	{ CCI_REG8(0xe226), 0x33 },
	{ CCI_REG8(0xe266), 0x34 },
	{ CCI_REG8(0xe2a6), 0x31 },
	{ CCI_REG8(0xe2c6), 0x37 },
	{ CCI_REG8(0xe2e6), 0x32 },
	{ CCI_REG8(0x88d6), 0x60 },
	{ CCI_REG8(0x9852), 0x00 },
	{ CCI_REG8(0xa569), 0x06 },
	{ CCI_REG8(0xa56a), 0x13 },
	{ CCI_REG8(0xa56b), 0x13 },
	{ CCI_REG8(0xa56c), 0x01 },
	{ CCI_REG8(0xa678), 0x00 },
	{ CCI_REG8(0xa679), 0x20 },
	{ CCI_REG8(0xa812), 0x00 },
	{ CCI_REG8(0xa813), 0x3f },
	{ CCI_REG8(0xa814), 0x3f },
	{ CCI_REG8(0xa830), 0x68 },
	{ CCI_REG8(0xa831), 0x56 },
	{ CCI_REG8(0xa832), 0x2b },
	{ CCI_REG8(0xa833), 0x55 },
	{ CCI_REG8(0xa834), 0x55 },
	{ CCI_REG8(0xa835), 0x16 },
	{ CCI_REG8(0xa837), 0x51 },
	{ CCI_REG8(0xa838), 0x34 },
	{ CCI_REG8(0xa854), 0x4f },
	{ CCI_REG8(0xa855), 0x48 },
	{ CCI_REG8(0xa856), 0x45 },
	{ CCI_REG8(0xa857), 0x02 },
	{ CCI_REG8(0xa85a), 0x23 },
	{ CCI_REG8(0xa85b), 0x16 },
	{ CCI_REG8(0xa85c), 0x12 },
	{ CCI_REG8(0xa85d), 0x02 },
	{ CCI_REG8(0xaa55), 0x00 },
	{ CCI_REG8(0xaa56), 0x01 },
	{ CCI_REG8(0xaa57), 0x30 },
	{ CCI_REG8(0xaa58), 0x01 },
	{ CCI_REG8(0xaa59), 0x30 },
	{ CCI_REG8(0xac72), 0x01 },
	{ CCI_REG8(0xac73), 0x26 },
	{ CCI_REG8(0xac74), 0x01 },
	{ CCI_REG8(0xac75), 0x26 },
	{ CCI_REG8(0xac76), 0x00 },
	{ CCI_REG8(0xac77), 0xc4 },
	{ CCI_REG8(0xae09), 0xff },
	{ CCI_REG8(0xae0a), 0xff },
	{ CCI_REG8(0xae12), 0x58 },
	{ CCI_REG8(0xae13), 0x58 },
	{ CCI_REG8(0xae15), 0x10 },
	{ CCI_REG8(0xae16), 0x10 },
	{ CCI_REG8(0xaf05), 0x48 },
	{ CCI_REG8(0xb069), 0x02 },
	{ CCI_REG8(0xea4b), 0x00 },
	{ CCI_REG8(0xea4c), 0x00 },
	{ CCI_REG8(0xea4d), 0x00 },
	{ CCI_REG8(0xea4e), 0x00 },
	{ CCI_REG8(0x0106), 0x01 },
};

/* 3280x2464 @ 30 fps (2x2 binned, full FOV 4:3, 668.8 Mbps/lane) */
static const struct cci_reg_sequence imx615_mode_3280x2464_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0xb8 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xfe },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x13 },
	{ CCI_REG8(0x034b), 0x3f },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3246), 0x81 },
	{ CCI_REG8(0x3247), 0x81 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0c },
	{ CCI_REG8(0x040d), 0xd0 },
	{ CCI_REG8(0x040e), 0x09 },
	{ CCI_REG8(0x040f), 0xa0 },
	{ CCI_REG8(0x034c), 0x0c },
	{ CCI_REG8(0x034d), 0xd0 },
	{ CCI_REG8(0x034e), 0x09 },
	{ CCI_REG8(0x034f), 0xa0 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xe2 },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xd1 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x3c12), 0x56 },
	{ CCI_REG8(0x3c13), 0x52 },
	{ CCI_REG8(0x3c14), 0x3e },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x01 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0xa0 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x1e },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0xdc },
	{ CCI_REG8(0x0202), 0x09 },
	{ CCI_REG8(0x0203), 0xce },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
};

/* 3280x1856 @ 30 fps (2x2 binned, 16:9, 525.12 Mbps/lane) */
static const struct cci_reg_sequence imx615_mode_3280x1856_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0xb8 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0x90 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x02 },
	{ CCI_REG8(0x0347), 0x60 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x10 },
	{ CCI_REG8(0x034b), 0xdf },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3246), 0x81 },
	{ CCI_REG8(0x3247), 0x81 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0c },
	{ CCI_REG8(0x040d), 0xd0 },
	{ CCI_REG8(0x040e), 0x07 },
	{ CCI_REG8(0x040f), 0x40 },
	{ CCI_REG8(0x034c), 0x0c },
	{ CCI_REG8(0x034d), 0xd0 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x40 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xab },
	{ CCI_REG8(0x030b), 0x04 },
	{ CCI_REG8(0x030d), 0x05 },
	{ CCI_REG8(0x030e), 0x02 },
	{ CCI_REG8(0x030f), 0x23 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x3c12), 0x56 },
	{ CCI_REG8(0x3c13), 0x52 },
	{ CCI_REG8(0x3c14), 0x3e },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x01 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0xa0 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x1e },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0xdc },
	{ CCI_REG8(0x0202), 0x07 },
	{ CCI_REG8(0x0203), 0x60 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
};

/* 1920x1080 @ 120 fps (2x2 binned + digital crop, 889.6 Mbps/lane) */
static const struct cci_reg_sequence imx615_mode_1920x1080_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0xb8 },
	{ CCI_REG8(0x0340), 0x05 },
	{ CCI_REG8(0x0341), 0x16 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x05 },
	{ CCI_REG8(0x0347), 0x68 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x0d },
	{ CCI_REG8(0x034b), 0xd7 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3246), 0x81 },
	{ CCI_REG8(0x3247), 0x81 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x02 },
	{ CCI_REG8(0x0409), 0xa8 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0x80 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x38 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0x80 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x38 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xe6 },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x16 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x3c12), 0x56 },
	{ CCI_REG8(0x3c13), 0x52 },
	{ CCI_REG8(0x3c14), 0x3e },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x01 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0xa0 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x1e },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0xdc },
	{ CCI_REG8(0x0202), 0x04 },
	{ CCI_REG8(0x0203), 0xe6 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
};

/* 1640x1232 @ 30 fps (4x4 binned, full FOV 4:3, 710.4 Mbps/lane) */
static const struct cci_reg_sequence imx615_mode_1640x1232_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x08 },
	{ CCI_REG8(0x0343), 0xc8 },
	{ CCI_REG8(0x0340), 0x10 },
	{ CCI_REG8(0x0341), 0x74 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x13 },
	{ CCI_REG8(0x034b), 0x3f },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x44 },
	{ CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3246), 0x89 },
	{ CCI_REG8(0x3247), 0x89 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x06 },
	{ CCI_REG8(0x040d), 0x68 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0xd0 },
	{ CCI_REG8(0x034c), 0x06 },
	{ CCI_REG8(0x034d), 0x68 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0xd0 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x04 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xde },
	{ CCI_REG8(0x030b), 0x02 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xde },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 },
	{ CCI_REG8(0x3621), 0x00 },
	{ CCI_REG8(0x3c12), 0x3e },
	{ CCI_REG8(0x3c13), 0x3a },
	{ CCI_REG8(0x3c14), 0x22 },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x00 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0x00 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x55 },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0x78 },
	{ CCI_REG8(0x0202), 0x10 },
	{ CCI_REG8(0x0203), 0x44 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
};

/*
 * Stock RMX3301 QTech IMX615 Mode[0]: 6560x4928@15 fps (32 MP full-res 1x1).
 * Extracted verbatim from com.qti.sensormodule.qtech_imx615.bin (89 regs).
 */
static const struct cci_reg_sequence imx615_mode_6560x4928_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x2c },
	{ CCI_REG8(0x0343), 0xd8 },
	{ CCI_REG8(0x0340), 0x13 },
	{ CCI_REG8(0x0341), 0x99 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x19 },
	{ CCI_REG8(0x0349), 0x9f },
	{ CCI_REG8(0x034a), 0x13 },
	{ CCI_REG8(0x034b), 0x3f },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x0902), 0x0a },
	{ CCI_REG8(0x3246), 0x01 },
	{ CCI_REG8(0x3247), 0x01 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x19 },
	{ CCI_REG8(0x040d), 0xa0 },
	{ CCI_REG8(0x040e), 0x13 },
	{ CCI_REG8(0x040f), 0x40 },
	{ CCI_REG8(0x034c), 0x19 },
	{ CCI_REG8(0x034d), 0xa0 },
	{ CCI_REG8(0x034e), 0x13 },
	{ CCI_REG8(0x034f), 0x40 },
	{ CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x02 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0xe1 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x0c },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x01 },
	{ CCI_REG8(0x3621), 0x01 },
	{ CCI_REG8(0x3c12), 0x62 },
	{ CCI_REG8(0x3c13), 0x32 },
	{ CCI_REG8(0x3c14), 0x20 },
	{ CCI_REG8(0x3f0c), 0x00 },
	{ CCI_REG8(0x3f14), 0x01 },
	{ CCI_REG8(0x3f80), 0x00 },
	{ CCI_REG8(0x3f81), 0x46 },
	{ CCI_REG8(0x3f8c), 0x00 },
	{ CCI_REG8(0x3f8d), 0x00 },
	{ CCI_REG8(0x3ffc), 0x00 },
	{ CCI_REG8(0x3ffd), 0x6e },
	{ CCI_REG8(0x3ffe), 0x00 },
	{ CCI_REG8(0x3fff), 0x64 },
	{ CCI_REG8(0x0202), 0x13 },
	{ CCI_REG8(0x0203), 0x69 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0210), 0x01 },
	{ CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 },
	{ CCI_REG8(0x0213), 0x00 },
	{ CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 },
	{ CCI_REG8(0xc47e), 0x01 },
	{ CCI_REG8(0xc47f), 0x01 },
	{ CCI_REG8(0x9856), 0x78 },
	{ CCI_REG8(0x9857), 0x00 },
	{ CCI_REG8(0x9858), 0x00 },
	{ CCI_REG8(0xaf00), 0x00 },
	{ CCI_REG8(0xaf01), 0x04 },
	{ CCI_REG8(0xaf02), 0x00 },
	{ CCI_REG8(0xaf03), 0x04 },
	{ CCI_REG8(0xaf04), 0x00 },
	{ CCI_REG8(0xaf05), 0x08 },
	{ CCI_REG8(0xae06), 0x04 },
	{ CCI_REG8(0xae09), 0x16 },
	{ CCI_REG8(0xae07), 0x16 },
	{ CCI_REG8(0xae0a), 0x16 },
	{ CCI_REG8(0xae08), 0x16 },
	{ CCI_REG8(0xae0b), 0x16 },
};

/*
 * D-PHY DDR link frequencies (half the per-lane bit rate):
 * - 334.40 MHz: 19.2 MHz / 3 * 209 / 2 / 2 = 334.4 MHz (668.8 Mbps/lane)
 * - 262.56 MHz: 19.2 MHz / 5 * 547 / 4 / 2 = 262.56 MHz (525.12 Mbps/lane)
 * - 444.80 MHz: 19.2 MHz / 3 * 278 / 2 / 2 = 444.8 MHz (889.6 Mbps/lane)
 * - 355.20 MHz: 19.2 MHz / 3 * 222 / 2 / 2 = 355.2 MHz (710.4 Mbps/lane)
 * - 643.20 MHz: 19.2 MHz / 4 * 268 / 1 / 2 = 643.2 MHz (1286.4 Mbps/lane)
 */
static const s64 imx615_link_freqs[] = {
	334400000,
	262560000,
	444800000,
	355200000,
	643200000,
};

static const struct imx615_mode imx615_modes[] = {
	{
		.width = 3280,
		.height = 2464,
		.fll = 2558,
		.llp = 3768,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 6560,
			.height = 4928,
		},
		/* VT PLL: 19.2 MHz / 3 * 226 / (4 * 5), 4 pixels/clk */
		.pixel_rate = 289280000,
		.link_freq_index = 0,
		.regs = imx615_mode_3280x2464_regs,
		.num_regs = ARRAY_SIZE(imx615_mode_3280x2464_regs),
	},
	{
		.width = 3280,
		.height = 1856,
		.fll = 1936,
		.llp = 3768,
		.crop = {
			.left = 0,
			.top = 608,
			.width = 6560,
			.height = 3712,
		},
		/* VT PLL: 19.2 MHz / 3 * 171 / (4 * 5), 4 pixels/clk */
		.pixel_rate = 218880000,
		.link_freq_index = 1,
		.regs = imx615_mode_3280x1856_regs,
		.num_regs = ARRAY_SIZE(imx615_mode_3280x1856_regs),
	},
	{
		.width = 1920,
		.height = 1080,
		.fll = 1302,
		.llp = 3768,
		.crop = {
			.left = 1360,
			.top = 1384,
			.width = 3840,
			.height = 2160,
		},
		/* VT PLL: 19.2 MHz / 3 * 230 / (2 * 5), 4 pixels/clk */
		.pixel_rate = 588800000,
		.link_freq_index = 2,
		.regs = imx615_mode_1920x1080_regs,
		.num_regs = ARRAY_SIZE(imx615_mode_1920x1080_regs),
	},
	{
		.width = 1640,
		.height = 1232,
		.fll = 4212,
		.llp = 2248,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 6560,
			.height = 4928,
		},
		/* VT PLL: 19.2 MHz / 3 * 222 / (4 * 5), 4 pixels/clk */
		.pixel_rate = 284160000,
		.link_freq_index = 3,
		.regs = imx615_mode_1640x1232_regs,
		.num_regs = ARRAY_SIZE(imx615_mode_1640x1232_regs),
	},
	{
		.width = 6560,
		.height = 4928,
		.fll = 5017,
		.llp = 11480,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 6560,
			.height = 4928,
		},
		/* VT PLL: 19.2 MHz / 2 * 225 / (2 * 5), 4 pixels/clk */
		.pixel_rate = 864000000,
		.link_freq_index = 4,
		.regs = imx615_mode_6560x4928_regs,
		.num_regs = ARRAY_SIZE(imx615_mode_6560x4928_regs),
	},
};

/* Bayer order by flip: none, h, v, h + v */
static const u32 imx615_bayer_codes[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static u32 imx615_code(struct imx615 *sensor)
{
	return imx615_bayer_codes[sensor->vflip->val << 1 | sensor->hflip->val];
}

static const char * const imx615_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Eight Vertical Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

static int imx615_update_digital_gain(struct imx615 *sensor, u32 val)
{
	int ret = 0;

	cci_write(sensor->regmap, IMX615_REG_DIG_GAIN_GR, val, &ret);
	cci_write(sensor->regmap, IMX615_REG_DIG_GAIN_R, val, &ret);
	cci_write(sensor->regmap, IMX615_REG_DIG_GAIN_B, val, &ret);
	cci_write(sensor->regmap, IMX615_REG_DIG_GAIN_GB, val, &ret);

	return ret;
}

static int imx615_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx615 *sensor = container_of(ctrl->handler, struct imx615,
					     ctrls);
	const struct imx615_mode *mode = sensor->mode;
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = mode->height + ctrl->val - IMX615_EXPOSURE_MARGIN;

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
		ret = cci_write(sensor->regmap, IMX615_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = imx615_update_digital_gain(sensor, ctrl->val);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(sensor->regmap, IMX615_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(sensor->regmap, IMX615_REG_FLL,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(sensor->regmap, IMX615_REG_ORIENTATION,
				sensor->hflip->val | sensor->vflip->val << 1,
				NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->regmap, IMX615_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx615_ctrl_ops = {
	.s_ctrl = imx615_set_ctrl,
};

static int imx615_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = imx615_code(to_imx615(sd));

	return 0;
}

static int imx615_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx615_modes) ||
	    fse->code != imx615_code(to_imx615(sd)))
		return -EINVAL;

	fse->min_width = imx615_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx615_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int imx615_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx615 *sensor = to_imx615(sd);
	const struct imx615_mode *mode;
	s64 exposure_max;
	u32 vblank, hblank;
	int ret;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = v4l2_find_nearest_size(imx615_modes, ARRAY_SIZE(imx615_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);

	fmt->format.code = imx615_code(sensor);
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;

	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	*v4l2_subdev_state_get_crop(state, fmt->pad) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	sensor->mode = mode;

	ret = __v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq_index);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_modify_range(sensor->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (ret)
		return ret;

	vblank = mode->fll - mode->height;
	ret = __v4l2_ctrl_modify_range(sensor->vblank, vblank,
				       IMX615_FLL_MAX - mode->height, 1,
				       vblank);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	if (ret)
		return ret;

	exposure_max = mode->fll - IMX615_EXPOSURE_MARGIN;
	ret = __v4l2_ctrl_modify_range(sensor->exposure, IMX615_EXPOSURE_MIN,
				       exposure_max, 1,
				       min(sensor->exposure->default_value,
					   exposure_max));
	if (ret)
		return ret;

	hblank = mode->llp - mode->width;
	return __v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1,
					hblank);
}

static int imx615_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = IMX615_NATIVE_WIDTH;
		sel->r.height = IMX615_NATIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx615_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	const struct imx615_mode *mode = &imx615_modes[0];
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = mode->width,
			.height = mode->height,
		},
	};

	return imx615_set_pad_format(sd, NULL, state, &fmt);
}

static int imx615_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx615 *sensor = to_imx615(sd);
	const struct imx615_mode *mode = sensor->mode;
	int ret;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(sensor->regmap, imx615_init_regs,
				  ARRAY_SIZE(imx615_init_regs), NULL);
	if (ret)
		goto err_put;

	ret = cci_multi_reg_write(sensor->regmap, mode->regs, mode->num_regs,
				  NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sensor->regmap, IMX615_REG_MODE_SELECT,
			IMX615_MODE_STREAMING, NULL);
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

static int imx615_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx615 *sensor = to_imx615(sd);
	int ret;

	ret = cci_write(sensor->regmap, IMX615_REG_MODE_SELECT,
			IMX615_MODE_STANDBY, NULL);
	if (ret)
		dev_err(sensor->dev, "failed to stop streaming: %d\n", ret);

	__v4l2_ctrl_grab(sensor->hflip, false);
	__v4l2_ctrl_grab(sensor->vflip, false);

	pm_runtime_put(sensor->dev);

	return 0;
}

static const struct v4l2_subdev_video_ops imx615_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx615_pad_ops = {
	.enum_mbus_code = imx615_enum_mbus_code,
	.enum_frame_size = imx615_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx615_set_pad_format,
	.get_selection = imx615_get_selection,
	.enable_streams = imx615_enable_streams,
	.disable_streams = imx615_disable_streams,
};

static const struct v4l2_subdev_ops imx615_subdev_ops = {
	.video = &imx615_video_ops,
	.pad = &imx615_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx615_internal_ops = {
	.init_state = imx615_init_state,
};

static int imx615_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx615 *sensor = to_imx615(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(1000, 2000);

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies),
				    sensor->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sensor->clk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sensor->supplies),
				       sensor->supplies);
		return ret;
	}

	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(10000, 12000);

	return 0;
}

static int imx615_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx615 *sensor = to_imx615(sd);

	clk_disable_unprepare(sensor->clk);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(1000, 1500);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);

	return 0;
}

static int imx615_init_controls(struct imx615 *sensor)
{
	const struct imx615_mode *mode = sensor->mode;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	u32 vblank, hblank;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 12);

	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(imx615_link_freqs) - 1,
						   mode->link_freq_index,
						   imx615_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->pixel_rate = v4l2_ctrl_new_std(hdl, NULL,
					       V4L2_CID_PIXEL_RATE,
					       mode->pixel_rate,
					       mode->pixel_rate, 1,
					       mode->pixel_rate);

	vblank = mode->fll - mode->height;
	sensor->vblank = v4l2_ctrl_new_std(hdl, &imx615_ctrl_ops,
					   V4L2_CID_VBLANK,
					   vblank,
					   IMX615_FLL_MAX - mode->height, 1,
					   vblank);

	hblank = mode->llp - mode->width;
	sensor->hblank = v4l2_ctrl_new_std(hdl, NULL,
					   V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->exposure = v4l2_ctrl_new_std(hdl, &imx615_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX615_EXPOSURE_MIN,
					     mode->fll - IMX615_EXPOSURE_MARGIN,
					     1,
					     mode->fll - IMX615_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &imx615_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX615_ANA_GAIN_MIN, IMX615_ANA_GAIN_MAX, 1,
			  IMX615_ANA_GAIN_MIN);

	v4l2_ctrl_new_std(hdl, &imx615_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX615_DGTL_GAIN_MIN, IMX615_DGTL_GAIN_MAX, 1,
			  IMX615_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(hdl, &imx615_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx615_test_pattern_menu) - 1,
				     0, 0, imx615_test_pattern_menu);

	sensor->hflip = v4l2_ctrl_new_std(hdl, &imx615_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (sensor->hflip)
		sensor->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	sensor->vflip = v4l2_ctrl_new_std(hdl, &imx615_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (sensor->vflip)
		sensor->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	v4l2_ctrl_new_fwnode_properties(hdl, &imx615_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

static int imx615_check_hwcfg(struct device *dev)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -EINVAL, "no endpoint found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX615_DATA_LANES) {
		ret = dev_err_probe(dev, -EINVAL,
				    "only %u data lanes supported\n",
				    IMX615_DATA_LANES);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx615_link_freqs,
				       ARRAY_SIZE(imx615_link_freqs),
				       &freq_bitmap);
	if (ret)
		dev_err_probe(dev, ret, "no supported link frequency found\n");

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int imx615_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx615 *sensor;
	unsigned long clk_rate;
	u64 id = 0;
	int ret;

	ret = imx615_check_hwcfg(dev);
	if (ret)
		return ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	sensor->mode = &imx615_modes[0];

	sensor->clk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(dev, PTR_ERR(sensor->clk),
				     "failed to get clock\n");

	clk_rate = clk_get_rate(sensor->clk);
	if (clk_rate != IMX615_EXT_CLK)
		return dev_err_probe(dev, -EINVAL,
				     "external clock %lu is not supported\n",
				     clk_rate);

	for (unsigned int i = 0; i < ARRAY_SIZE(imx615_supply_names); i++)
		sensor->supplies[i].supply = imx615_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset gpio\n");

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	v4l2_i2c_subdev_init(&sensor->sd, client, &imx615_subdev_ops);

	ret = imx615_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = cci_read(sensor->regmap, IMX615_REG_CHIP_ID, &id, NULL);
	if (ret || id != IMX615_CHIP_ID) {
		/* Power-cycle once in case the first read after boot returns 0 */
		dev_warn(dev, "chip id 0x%04llx (%d), power cycling\n",
			 id, ret);
		imx615_power_off(dev);
		usleep_range(10000, 12000);
		ret = imx615_power_on(dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to power on after retry\n");
		ret = cci_read(sensor->regmap, IMX615_REG_CHIP_ID, &id, NULL);
	}
	if (ret) {
		dev_err_probe(dev, ret, "failed to read chip id\n");
		goto err_power_off;
	}
	if (id != IMX615_CHIP_ID) {
		ret = dev_err_probe(dev, -ENODEV,
				    "unexpected chip id 0x%04llx\n", id);
		goto err_power_off;
	}

	ret = imx615_init_controls(sensor);
	if (ret)
		goto err_power_off;

	sensor->sd.internal_ops = &imx615_internal_ops;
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
	imx615_power_off(dev);

	return ret;
}

static void imx615_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		imx615_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx615_pm_ops, imx615_power_off,
				 imx615_power_on, NULL);

static const struct of_device_id imx615_of_match[] = {
	{ .compatible = "sony,imx615" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx615_of_match);

static struct i2c_driver imx615_driver = {
	.driver = {
		.name = "imx615",
		.of_match_table = imx615_of_match,
		.pm = pm_ptr(&imx615_pm_ops),
	},
	.probe = imx615_probe,
	.remove = imx615_remove,
};
module_i2c_driver(imx615_driver);

MODULE_DESCRIPTION("Sony IMX615 image sensor driver");
MODULE_LICENSE("GPL");
