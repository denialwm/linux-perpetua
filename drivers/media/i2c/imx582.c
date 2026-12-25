// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX582 48 MP camera image sensor driver
 * Modeled on imx355/imx890 mainline V4L2 CCI drivers using 4-in-1 4000x3000 mode.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>

#define IMX582_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX582_MODE_STANDBY		0x00
#define IMX582_MODE_STREAMING		0x01

#define IMX582_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX582_REG_GROUP_HOLD		CCI_REG8(0x0104)

#define IMX582_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX582_CHIP_ID			0x0582

#define IMX582_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX582_EXPOSURE_MIN		6
#define IMX582_EXPOSURE_OFFSET		48
#define IMX582_EXPOSURE_STEP		1
#define IMX582_EXPOSURE_DEFAULT		0x0bbe

#define IMX582_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX582_ANA_GAIN_MIN		0
#define IMX582_ANA_GAIN_MAX		1008
#define IMX582_ANA_GAIN_STEP		1
#define IMX582_ANA_GAIN_DEFAULT		0x0070

#define IMX582_REG_DIG_GAIN_GLOBAL	CCI_REG16(0x020e)
#define IMX582_DGTL_GAIN_MIN		256
#define IMX582_DGTL_GAIN_MAX		4095
#define IMX582_DGTL_GAIN_STEP		1
#define IMX582_DGTL_GAIN_DEFAULT	256

#define IMX582_REG_FLL			CCI_REG16(0x0340)
#define IMX582_FLL_MAX			0xffff
#define IMX582_VBLANK_MIN		54

#define IMX582_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX582_PIXEL_ARRAY_TOP		0
#define IMX582_PIXEL_ARRAY_LEFT		0
#define IMX582_PIXEL_ARRAY_WIDTH	8000
#define IMX582_PIXEL_ARRAY_HEIGHT	6000

#define IMX582_LINK_FREQ_597MHZ		597600000ULL
#define IMX582_PIXEL_RATE		721920000ULL
#define IMX582_XCLK_FREQ		19200000U

struct imx582_reg_list {
	u32 num_of_regs;
	const struct cci_reg_sequence *regs;
};

struct imx582_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;
	u32 fll_def;
	u32 llp;
	struct imx582_reg_list reg_list;
};

struct imx582 {
	struct device *dev;
	struct clk *clk;
	struct regmap *regmap;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;

	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
};

static const struct regulator_bulk_data imx582_supplies[] = {
	{ .supply = "vana" },
	{ .supply = "custom" },
	{ .supply = "vdig" },
	{ .supply = "vio" },
};

static const s64 imx582_link_freq_menu[] = {
	IMX582_LINK_FREQ_597MHZ,
};

static const struct cci_reg_sequence imx582_init_regs[] = {
	{ CCI_REG8(0x0136), 0x13 }, { CCI_REG8(0x0137), 0x33 }, { CCI_REG8(0x3c7e), 0x02 },
	{ CCI_REG8(0x3c7f), 0x05 }, { CCI_REG8(0x5265), 0x13 }, { CCI_REG8(0x5268), 0x05 },
	{ CCI_REG8(0x526a), 0x27 }, { CCI_REG8(0x526b), 0x23 }, { CCI_REG8(0x5727), 0x77 },
	{ CCI_REG8(0x5729), 0x05 }, { CCI_REG8(0x572b), 0x0a }, { CCI_REG8(0x5737), 0x88 },
	{ CCI_REG8(0x5739), 0x0f }, { CCI_REG8(0x573b), 0x0a }, { CCI_REG8(0x574b), 0x4d },
	{ CCI_REG8(0x574f), 0x0a }, { CCI_REG8(0x5757), 0xa8 }, { CCI_REG8(0x5759), 0x14 },
	{ CCI_REG8(0x575b), 0x0a }, { CCI_REG8(0x5765), 0x8c }, { CCI_REG8(0x5768), 0x00 },
	{ CCI_REG8(0x5769), 0xe7 }, { CCI_REG8(0x577d), 0x5a }, { CCI_REG8(0x577f), 0x00 },
	{ CCI_REG8(0x5781), 0x0a }, { CCI_REG8(0x5783), 0x95 }, { CCI_REG8(0x5787), 0xc2 },
	{ CCI_REG8(0x5789), 0x06 }, { CCI_REG8(0x578b), 0x0a }, { CCI_REG8(0x579b), 0x8a },
	{ CCI_REG8(0x579d), 0x00 }, { CCI_REG8(0x579f), 0x0a }, { CCI_REG8(0x57a5), 0x95 },
	{ CCI_REG8(0x57a9), 0x99 }, { CCI_REG8(0x57ab), 0x01 }, { CCI_REG8(0x57af), 0xc9 },
	{ CCI_REG8(0x57b3), 0x95 }, { CCI_REG8(0x57bf), 0x00 }, { CCI_REG8(0x57c1), 0x0a },
	{ CCI_REG8(0x57c9), 0x00 }, { CCI_REG8(0x57cb), 0x0a }, { CCI_REG8(0x5801), 0x00 },
	{ CCI_REG8(0x5803), 0x0a }, { CCI_REG8(0x5811), 0x00 }, { CCI_REG8(0x5813), 0x0a },
	{ CCI_REG8(0x5b79), 0xb5 }, { CCI_REG8(0x5b7b), 0x51 }, { CCI_REG8(0x5c57), 0x54 },
	{ CCI_REG8(0x5c59), 0xd9 }, { CCI_REG8(0x5c5b), 0x90 }, { CCI_REG8(0x5c5d), 0x18 },
	{ CCI_REG8(0x5c5f), 0x2a }, { CCI_REG8(0x5c61), 0xaf }, { CCI_REG8(0x5c62), 0x01 },
	{ CCI_REG8(0x5c63), 0xba }, { CCI_REG8(0x5c65), 0x42 }, { CCI_REG8(0x5c67), 0xc8 },
	{ CCI_REG8(0x5c69), 0x4d }, { CCI_REG8(0x5c6b), 0xbc }, { CCI_REG8(0x5c6d), 0x44 },
	{ CCI_REG8(0x5c7f), 0x40 }, { CCI_REG8(0x5c81), 0xa7 }, { CCI_REG8(0x5c82), 0x01 },
	{ CCI_REG8(0x5c83), 0xd8 }, { CCI_REG8(0x5c85), 0xa6 }, { CCI_REG8(0x5c8b), 0x6f },
	{ CCI_REG8(0x5c8c), 0x01 }, { CCI_REG8(0x5c8d), 0xf7 }, { CCI_REG8(0x6024), 0x05 },
	{ CCI_REG8(0x6027), 0x05 }, { CCI_REG8(0x6030), 0x05 }, { CCI_REG8(0x6033), 0x05 },
	{ CCI_REG8(0x603c), 0x05 }, { CCI_REG8(0x603f), 0x05 }, { CCI_REG8(0x6048), 0x05 },
	{ CCI_REG8(0x604b), 0x05 }, { CCI_REG8(0x606a), 0x08 }, { CCI_REG8(0x606f), 0x08 },
	{ CCI_REG8(0x6071), 0x08 }, { CCI_REG8(0x6079), 0x06 }, { CCI_REG8(0x607a), 0x07 },
	{ CCI_REG8(0x607b), 0x07 }, { CCI_REG8(0x607c), 0x06 }, { CCI_REG8(0x607d), 0x0d },
	{ CCI_REG8(0x607e), 0x06 }, { CCI_REG8(0x607f), 0x06 }, { CCI_REG8(0x6080), 0x06 },
	{ CCI_REG8(0x6081), 0x0e }, { CCI_REG8(0x6082), 0x06 }, { CCI_REG8(0x6083), 0x06 },
	{ CCI_REG8(0x6084), 0x0e }, { CCI_REG8(0x6085), 0x0b }, { CCI_REG8(0x6086), 0x0e },
	{ CCI_REG8(0x6087), 0x0e }, { CCI_REG8(0x6088), 0x0e }, { CCI_REG8(0x6089), 0x0b },
	{ CCI_REG8(0x608b), 0x0e }, { CCI_REG8(0x608c), 0x0e }, { CCI_REG8(0x6091), 0x06 },
	{ CCI_REG8(0x6095), 0x06 }, { CCI_REG8(0x6098), 0x06 }, { CCI_REG8(0x6099), 0x06 },
	{ CCI_REG8(0x609a), 0x06 }, { CCI_REG8(0x609b), 0x06 }, { CCI_REG8(0x609c), 0x06 },
	{ CCI_REG8(0x609d), 0x06 }, { CCI_REG8(0x609e), 0x06 }, { CCI_REG8(0x609f), 0x06 },
	{ CCI_REG8(0x60a0), 0x06 }, { CCI_REG8(0x60b7), 0x32 }, { CCI_REG8(0x60c1), 0x32 },
	{ CCI_REG8(0x60c5), 0x32 }, { CCI_REG8(0x60d5), 0x99 }, { CCI_REG8(0x60df), 0x99 },
	{ CCI_REG8(0x60e3), 0x99 }, { CCI_REG8(0x60f3), 0x99 }, { CCI_REG8(0x60f7), 0xad },
	{ CCI_REG8(0x60fb), 0xce }, { CCI_REG8(0x60fd), 0x99 }, { CCI_REG8(0x60ff), 0xce },
	{ CCI_REG8(0x6103), 0xce }, { CCI_REG8(0x6147), 0x0d }, { CCI_REG8(0x6148), 0x0d },
	{ CCI_REG8(0x6149), 0x0d }, { CCI_REG8(0x614a), 0x0d }, { CCI_REG8(0x614b), 0x0d },
	{ CCI_REG8(0x614c), 0x0d }, { CCI_REG8(0x614d), 0x02 }, { CCI_REG8(0x614e), 0x0d },
	{ CCI_REG8(0x614f), 0x0d }, { CCI_REG8(0x6150), 0x02 }, { CCI_REG8(0x6151), 0x0d },
	{ CCI_REG8(0x6152), 0x02 }, { CCI_REG8(0x6153), 0x02 }, { CCI_REG8(0x6154), 0x02 },
	{ CCI_REG8(0x6155), 0x02 }, { CCI_REG8(0x621e), 0x50 }, { CCI_REG8(0x6223), 0x6e },
	{ CCI_REG8(0x621f), 0x3c }, { CCI_REG8(0x6224), 0x5e }, { CCI_REG8(0x6229), 0x64 },
	{ CCI_REG8(0x6220), 0x30 }, { CCI_REG8(0x6225), 0x5c }, { CCI_REG8(0x622a), 0x66 },
	{ CCI_REG8(0x6221), 0x30 }, { CCI_REG8(0x6226), 0x5c }, { CCI_REG8(0x622b), 0x66 },
	{ CCI_REG8(0x6106), 0x16 }, { CCI_REG8(0x610a), 0x17 }, { CCI_REG8(0x610e), 0x18 },
	{ CCI_REG8(0x6112), 0x18 }, { CCI_REG8(0x6116), 0x18 }, { CCI_REG8(0x6107), 0x15 },
	{ CCI_REG8(0x610b), 0x16 }, { CCI_REG8(0x610f), 0x16 }, { CCI_REG8(0x6113), 0x17 },
	{ CCI_REG8(0x6117), 0x18 }, { CCI_REG8(0x6108), 0x0e }, { CCI_REG8(0x610c), 0x0f },
	{ CCI_REG8(0x6110), 0x0f }, { CCI_REG8(0x6114), 0x10 }, { CCI_REG8(0x6118), 0x11 },
	{ CCI_REG8(0x5e2c), 0x03 }, { CCI_REG8(0x5e2d), 0x03 }, { CCI_REG8(0xa596), 0x06 },
	{ CCI_REG8(0xa779), 0x20 }, { CCI_REG8(0xa112), 0x68 }, { CCI_REG8(0xa113), 0x56 },
	{ CCI_REG8(0xa114), 0x2b }, { CCI_REG8(0xa115), 0x55 }, { CCI_REG8(0xa116), 0x55 },
	{ CCI_REG8(0xa117), 0x16 }, { CCI_REG8(0xa119), 0x51 }, { CCI_REG8(0xa11a), 0x34 },
	{ CCI_REG8(0xac12), 0x01 }, { CCI_REG8(0xac13), 0x26 }, { CCI_REG8(0xac14), 0x01 },
	{ CCI_REG8(0xac15), 0x26 }, { CCI_REG8(0xac17), 0xc4 }, { CCI_REG8(0xb069), 0x02 },
	{ CCI_REG8(0xa597), 0x13 }, { CCI_REG8(0xa598), 0x13 }, { CCI_REG8(0xea4b), 0x00 },
	{ CCI_REG8(0xea4c), 0x00 }, { CCI_REG8(0xea4d), 0x00 }, { CCI_REG8(0xea4e), 0x00 },
	{ CCI_REG8(0xa139), 0x4f }, { CCI_REG8(0xa13a), 0x48 }, { CCI_REG8(0xa13b), 0x45 },
	{ CCI_REG8(0xa13c), 0x02 }, { CCI_REG8(0xa13f), 0x23 }, { CCI_REG8(0xa140), 0x16 },
	{ CCI_REG8(0xa141), 0x12 }, { CCI_REG8(0xa142), 0x02 }, { CCI_REG8(0xf001), 0x10 },
	{ CCI_REG8(0xf00d), 0x40 }, { CCI_REG8(0xf031), 0x10 }, { CCI_REG8(0xf03d), 0x40 },
	{ CCI_REG8(0xf44b), 0x80 }, { CCI_REG8(0xf44d), 0x06 }, { CCI_REG8(0xf44e), 0x80 },
	{ CCI_REG8(0xf450), 0x06 }, { CCI_REG8(0xf451), 0x80 }, { CCI_REG8(0xf453), 0x06 },
	{ CCI_REG8(0xf454), 0x80 }, { CCI_REG8(0xf456), 0x06 }, { CCI_REG8(0xf457), 0x80 },
	{ CCI_REG8(0xf459), 0x06 }, { CCI_REG8(0xf478), 0x20 }, { CCI_REG8(0xf47b), 0x20 },
	{ CCI_REG8(0xf47e), 0x20 }, { CCI_REG8(0xf481), 0x20 }, { CCI_REG8(0xf484), 0x20 },
	{ CCI_REG8(0xaf05), 0x48 }, { CCI_REG8(0x3f89), 0x01 }, { CCI_REG8(0x5c6e), 0x01 },
	{ CCI_REG8(0x5c6f), 0xe5 }, { CCI_REG8(0x5c73), 0x34 }, { CCI_REG8(0x5c74), 0x02 },
	{ CCI_REG8(0x5c75), 0xbc }, { CCI_REG8(0x6157), 0x21 }, { CCI_REG8(0x6159), 0x0c },
	{ CCI_REG8(0x615b), 0x0c }, { CCI_REG8(0x615d), 0x0a }, { CCI_REG8(0x6161), 0x22 },
	{ CCI_REG8(0x6163), 0x20 }, { CCI_REG8(0x6165), 0x1f }, { CCI_REG8(0x6167), 0x1a },
	{ CCI_REG8(0x616b), 0x22 }, { CCI_REG8(0x616d), 0x21 }, { CCI_REG8(0x616f), 0x20 },
	{ CCI_REG8(0x6171), 0x1b }, { CCI_REG8(0x6175), 0x23 }, { CCI_REG8(0x6177), 0x22 },
	{ CCI_REG8(0x6179), 0x21 }, { CCI_REG8(0x617b), 0x1e }, { CCI_REG8(0x617f), 0x23 },
	{ CCI_REG8(0x6181), 0x23 }, { CCI_REG8(0x6183), 0x23 }, { CCI_REG8(0x6185), 0x1e },
	{ CCI_REG8(0x6188), 0xb4 }, { CCI_REG8(0x6189), 0x7e }, { CCI_REG8(0x618a), 0x96 },
	{ CCI_REG8(0x618b), 0x50 }, { CCI_REG8(0x618d), 0xd2 }, { CCI_REG8(0x618e), 0xc8 },
	{ CCI_REG8(0x618f), 0xb4 }, { CCI_REG8(0x6190), 0x78 }, { CCI_REG8(0x6192), 0xe6 },
	{ CCI_REG8(0x6193), 0xcc }, { CCI_REG8(0x6194), 0xb4 }, { CCI_REG8(0x6195), 0x82 },
	{ CCI_REG8(0x6197), 0xe6 }, { CCI_REG8(0x6198), 0xd2 }, { CCI_REG8(0x6199), 0xd2 },
	{ CCI_REG8(0x619a), 0xaa }, { CCI_REG8(0x619c), 0xe6 }, { CCI_REG8(0x619d), 0xe8 },
	{ CCI_REG8(0x619e), 0xdc }, { CCI_REG8(0x619f), 0xcd }, { CCI_REG8(0x61a1), 0x09 },
	{ CCI_REG8(0x61a2), 0x0a }, { CCI_REG8(0x61a3), 0x0b }, { CCI_REG8(0x61a4), 0x0a },
	{ CCI_REG8(0x61a6), 0x08 }, { CCI_REG8(0x61a7), 0x0a }, { CCI_REG8(0x61a8), 0x0b },
	{ CCI_REG8(0x61a9), 0x0a }, { CCI_REG8(0x61ab), 0x08 }, { CCI_REG8(0x61ac), 0x0a },
	{ CCI_REG8(0x61ad), 0x0b }, { CCI_REG8(0x61ae), 0x0a }, { CCI_REG8(0x61b0), 0x08 },
	{ CCI_REG8(0x61b1), 0x08 }, { CCI_REG8(0x61b2), 0x0a }, { CCI_REG8(0x61b3), 0x09 },
	{ CCI_REG8(0x61b5), 0x08 }, { CCI_REG8(0x61b6), 0x08 }, { CCI_REG8(0x61b7), 0x09 },
	{ CCI_REG8(0x61b8), 0x09 }, { CCI_REG8(0x61c4), 0x0f }, { CCI_REG8(0x61c5), 0x05 },
	{ CCI_REG8(0x61c9), 0x14 }, { CCI_REG8(0x61ca), 0x05 }, { CCI_REG8(0x61cc), 0x0a },
	{ CCI_REG8(0x61ce), 0x14 }, { CCI_REG8(0x61cf), 0x14 }, { CCI_REG8(0x61d1), 0x23 },
	{ CCI_REG8(0xc448), 0x01 }, { CCI_REG8(0xc44b), 0x07 }, { CCI_REG8(0xc44c), 0x0e },
	{ CCI_REG8(0xc44d), 0x50 }, { CCI_REG8(0xc451), 0x00 }, { CCI_REG8(0xc452), 0x01 },
	{ CCI_REG8(0xc455), 0x00 }, { CCI_REG8(0x3c00), 0x10 }, { CCI_REG8(0x3c01), 0x10 },
	{ CCI_REG8(0x3c02), 0x10 }, { CCI_REG8(0x3c03), 0x10 }, { CCI_REG8(0x3c04), 0x10 },
	{ CCI_REG8(0x3c05), 0x01 }, { CCI_REG8(0x3c06), 0x00 }, { CCI_REG8(0x3c07), 0x00 },
	{ CCI_REG8(0x3c08), 0x03 }, { CCI_REG8(0x3c09), 0xff }, { CCI_REG8(0x3c0a), 0x01 },
	{ CCI_REG8(0x3c0b), 0x00 }, { CCI_REG8(0x3c0c), 0x00 }, { CCI_REG8(0x3c0d), 0x03 },
	{ CCI_REG8(0x3c0e), 0xff }, { CCI_REG8(0x3c0f), 0x20 }, { CCI_REG8(0x6e1d), 0x00 },
	{ CCI_REG8(0x6e25), 0x00 }, { CCI_REG8(0x6e38), 0x03 }, { CCI_REG8(0x6e3b), 0x01 },
	{ CCI_REG8(0x9004), 0x2c }, { CCI_REG8(0x9200), 0xf4 }, { CCI_REG8(0x9201), 0xa7 },
	{ CCI_REG8(0x9202), 0xf4 }, { CCI_REG8(0x9203), 0xaa }, { CCI_REG8(0x9204), 0xf4 },
	{ CCI_REG8(0x9205), 0xad }, { CCI_REG8(0x9206), 0xf4 }, { CCI_REG8(0x9207), 0xb0 },
	{ CCI_REG8(0x9208), 0xf4 }, { CCI_REG8(0x9209), 0xb3 }, { CCI_REG8(0x920a), 0xb7 },
	{ CCI_REG8(0x920b), 0x34 }, { CCI_REG8(0x920c), 0xb7 }, { CCI_REG8(0x920d), 0x36 },
	{ CCI_REG8(0x920e), 0xb7 }, { CCI_REG8(0x920f), 0x37 }, { CCI_REG8(0x9210), 0xb7 },
	{ CCI_REG8(0x9211), 0x38 }, { CCI_REG8(0x9212), 0xb7 }, { CCI_REG8(0x9213), 0x39 },
	{ CCI_REG8(0x9214), 0xb7 }, { CCI_REG8(0x9215), 0x3a }, { CCI_REG8(0x9216), 0xb7 },
	{ CCI_REG8(0x9217), 0x3c }, { CCI_REG8(0x9218), 0xb7 }, { CCI_REG8(0x9219), 0x3d },
	{ CCI_REG8(0x921a), 0xb7 }, { CCI_REG8(0x921b), 0x3e }, { CCI_REG8(0x921c), 0xb7 },
	{ CCI_REG8(0x921d), 0x3f }, { CCI_REG8(0x921e), 0x85 }, { CCI_REG8(0x921f), 0x77 },
	{ CCI_REG8(0x9226), 0x42 }, { CCI_REG8(0x9227), 0x52 }, { CCI_REG8(0x9228), 0x60 },
	{ CCI_REG8(0x9229), 0xb9 }, { CCI_REG8(0x922a), 0x60 }, { CCI_REG8(0x922b), 0xbf },
	{ CCI_REG8(0x922c), 0x60 }, { CCI_REG8(0x922d), 0xc5 }, { CCI_REG8(0x922e), 0x60 },
	{ CCI_REG8(0x922f), 0xcb }, { CCI_REG8(0x9230), 0x60 }, { CCI_REG8(0x9231), 0xd1 },
	{ CCI_REG8(0x9232), 0x60 }, { CCI_REG8(0x9233), 0xd7 }, { CCI_REG8(0x9234), 0x60 },
	{ CCI_REG8(0x9235), 0xdd }, { CCI_REG8(0x9236), 0x60 }, { CCI_REG8(0x9237), 0xe3 },
	{ CCI_REG8(0x9238), 0x60 }, { CCI_REG8(0x9239), 0xe9 }, { CCI_REG8(0x923a), 0x60 },
	{ CCI_REG8(0x923b), 0xef }, { CCI_REG8(0x923c), 0x60 }, { CCI_REG8(0x923d), 0xf5 },
	{ CCI_REG8(0x923e), 0x60 }, { CCI_REG8(0x923f), 0xf9 }, { CCI_REG8(0x9240), 0x60 },
	{ CCI_REG8(0x9241), 0xfd }, { CCI_REG8(0x9242), 0x61 }, { CCI_REG8(0x9243), 0x01 },
	{ CCI_REG8(0x9244), 0x61 }, { CCI_REG8(0x9245), 0x05 }, { CCI_REG8(0x924a), 0x61 },
	{ CCI_REG8(0x924b), 0x6b }, { CCI_REG8(0x924c), 0x61 }, { CCI_REG8(0x924d), 0x7f },
	{ CCI_REG8(0x924e), 0x61 }, { CCI_REG8(0x924f), 0x92 }, { CCI_REG8(0x9250), 0x61 },
	{ CCI_REG8(0x9251), 0x9c }, { CCI_REG8(0x9252), 0x61 }, { CCI_REG8(0x9253), 0xab },
	{ CCI_REG8(0x9254), 0x61 }, { CCI_REG8(0x9255), 0xc4 }, { CCI_REG8(0x9256), 0x61 },
	{ CCI_REG8(0x9257), 0xce }, { CCI_REG8(0x9810), 0x14 }, { CCI_REG8(0x9814), 0x14 },
	{ CCI_REG8(0xc449), 0x04 }, { CCI_REG8(0xc44a), 0x01 }, { CCI_REG8(0xe286), 0x31 },
	{ CCI_REG8(0xe2a6), 0x32 }, { CCI_REG8(0xe2c6), 0x33 }, { CCI_REG8(0x88d6), 0x60 },
	{ CCI_REG8(0x9852), 0x00 }, { CCI_REG8(0xae09), 0xff }, { CCI_REG8(0xae0a), 0xff },
	{ CCI_REG8(0xae12), 0x58 }, { CCI_REG8(0xae13), 0x58 }, { CCI_REG8(0xae15), 0x10 },
	{ CCI_REG8(0xae16), 0x10 }, { CCI_REG8(0xb071), 0x00 },
};

static const struct cci_reg_sequence imx582_mode_4000x3000_regs[] = {
	{ CCI_REG8(0x0112), 0x0a }, { CCI_REG8(0x0113), 0x0a }, { CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0342), 0x1e }, { CCI_REG8(0x0343), 0xc0 }, { CCI_REG8(0x0340), 0x0b },
	{ CCI_REG8(0x0341), 0xee }, { CCI_REG8(0x0344), 0x00 }, { CCI_REG8(0x0345), 0x00 },
	{ CCI_REG8(0x0346), 0x00 }, { CCI_REG8(0x0347), 0x00 }, { CCI_REG8(0x0348), 0x1f },
	{ CCI_REG8(0x0349), 0x3f }, { CCI_REG8(0x034a), 0x17 }, { CCI_REG8(0x034b), 0x6f },
	{ CCI_REG8(0x0900), 0x01 }, { CCI_REG8(0x0901), 0x22 }, { CCI_REG8(0x0902), 0x08 },
	{ CCI_REG8(0x3246), 0x81 }, { CCI_REG8(0x3247), 0x81 }, { CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 }, { CCI_REG8(0x0405), 0x10 }, { CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 }, { CCI_REG8(0x040a), 0x00 }, { CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x0f }, { CCI_REG8(0x040d), 0xa0 }, { CCI_REG8(0x040e), 0x0b },
	{ CCI_REG8(0x040f), 0xb8 }, { CCI_REG8(0x034c), 0x0f }, { CCI_REG8(0x034d), 0xa0 },
	{ CCI_REG8(0x034e), 0x0b }, { CCI_REG8(0x034f), 0xb8 }, { CCI_REG8(0x0301), 0x05 },
	{ CCI_REG8(0x0303), 0x02 }, { CCI_REG8(0x0305), 0x03 }, { CCI_REG8(0x0306), 0x01 },
	{ CCI_REG8(0x0307), 0x1a }, { CCI_REG8(0x030b), 0x01 }, { CCI_REG8(0x030d), 0x10 },
	{ CCI_REG8(0x030e), 0x03 }, { CCI_REG8(0x030f), 0xe4 }, { CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x3620), 0x00 }, { CCI_REG8(0x3621), 0x00 }, { CCI_REG8(0x380c), 0x80 },
	{ CCI_REG8(0x3c13), 0x00 }, { CCI_REG8(0x3c14), 0x28 }, { CCI_REG8(0x3c15), 0x28 },
	{ CCI_REG8(0x3c16), 0x32 }, { CCI_REG8(0x3c17), 0x46 }, { CCI_REG8(0x3c18), 0x67 },
	{ CCI_REG8(0x3c19), 0x8f }, { CCI_REG8(0x3c1a), 0x8f }, { CCI_REG8(0x3c1b), 0x99 },
	{ CCI_REG8(0x3c1c), 0xad }, { CCI_REG8(0x3c1d), 0xce }, { CCI_REG8(0x3c1e), 0x8f },
	{ CCI_REG8(0x3c1f), 0x8f }, { CCI_REG8(0x3c20), 0x99 }, { CCI_REG8(0x3c21), 0xad },
	{ CCI_REG8(0x3c22), 0xce }, { CCI_REG8(0x3c25), 0x22 }, { CCI_REG8(0x3c26), 0x23 },
	{ CCI_REG8(0x3c27), 0xe6 }, { CCI_REG8(0x3c28), 0xe6 }, { CCI_REG8(0x3c29), 0x08 },
	{ CCI_REG8(0x3c2a), 0x0f }, { CCI_REG8(0x3c2b), 0x14 }, { CCI_REG8(0x3f0c), 0x01 },
	{ CCI_REG8(0x3f14), 0x00 }, { CCI_REG8(0x3f80), 0x00 }, { CCI_REG8(0x3f81), 0x00 },
	{ CCI_REG8(0x3f82), 0x00 }, { CCI_REG8(0x3f83), 0x00 }, { CCI_REG8(0x3f8c), 0x07 },
	{ CCI_REG8(0x3f8d), 0xd0 }, { CCI_REG8(0x3ff4), 0x00 }, { CCI_REG8(0x3ff5), 0x00 },
	{ CCI_REG8(0x3ffc), 0x04 }, { CCI_REG8(0x3ffd), 0xb0 }, { CCI_REG8(0x0202), 0x0b },
	{ CCI_REG8(0x0203), 0xbe }, { CCI_REG8(0x0224), 0x01 }, { CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x3fe0), 0x01 }, { CCI_REG8(0x3fe1), 0xf4 }, { CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x70 }, { CCI_REG8(0x0216), 0x00 }, { CCI_REG8(0x0217), 0x70 },
	{ CCI_REG8(0x0218), 0x01 }, { CCI_REG8(0x0219), 0x00 }, { CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 }, { CCI_REG8(0x0210), 0x01 }, { CCI_REG8(0x0211), 0x00 },
	{ CCI_REG8(0x0212), 0x01 }, { CCI_REG8(0x0213), 0x00 }, { CCI_REG8(0x0214), 0x01 },
	{ CCI_REG8(0x0215), 0x00 }, { CCI_REG8(0x3fe2), 0x00 }, { CCI_REG8(0x3fe3), 0x70 },
	{ CCI_REG8(0x3fe4), 0x01 }, { CCI_REG8(0x3fe5), 0x00 }, { CCI_REG8(0x3e20), 0x02 },
	{ CCI_REG8(0x3e3b), 0x01 }, { CCI_REG8(0x4034), 0x01 }, { CCI_REG8(0x4035), 0xf0 },
};

static const char * const imx582_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Eight Vertical Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

static const struct imx582_mode supported_modes[] = {
	{
		.width = 4000,
		.height = 3000,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 8000,
			.height = 6000,
		},
		.fll_def = 3054,
		.llp = 7872,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(imx582_mode_4000x3000_regs),
			.regs = imx582_mode_4000x3000_regs,
		},
	},
};

static inline struct imx582 *to_imx582(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx582, sd);
}

static u32 imx582_get_format_code(struct imx582 *imx582)
{
	switch ((imx582->hflip->val ? 1 : 0) | (imx582->vflip->val ? 2 : 0)) {
	case 1:
		return MEDIA_BUS_FMT_SGRBG10_1X10;
	case 2:
		return MEDIA_BUS_FMT_SGBRG10_1X10;
	case 3:
		return MEDIA_BUS_FMT_SBGGR10_1X10;
	default:
		return MEDIA_BUS_FMT_SRGGB10_1X10;
	}
}

static int imx582_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx582 *imx582 = container_of(ctrl->handler, struct imx582,
					     ctrl_handler);
	struct v4l2_subdev_state *state;
	const struct v4l2_mbus_framefmt *format;
	s64 exposure_max;
	int ret;

	state = v4l2_subdev_get_locked_active_state(&imx582->sd);
	format = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = format->height + ctrl->val - IMX582_EXPOSURE_OFFSET;
		__v4l2_ctrl_modify_range(imx582->exposure, IMX582_EXPOSURE_MIN,
					 exposure_max, IMX582_EXPOSURE_STEP,
					 min_t(s64, imx582->exposure->val, exposure_max));
	}

	if (pm_runtime_get_if_in_use(imx582->dev) == 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(imx582->regmap, IMX582_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(imx582->regmap, IMX582_REG_DIG_GAIN_GLOBAL,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(imx582->regmap, IMX582_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(imx582->regmap, IMX582_REG_FLL,
				format->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(imx582->regmap, IMX582_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(imx582->regmap, IMX582_REG_ORIENTATION,
				imx582->hflip->val | (imx582->vflip->val << 1),
				NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx582->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx582_ctrl_ops = {
	.s_ctrl = imx582_set_ctrl,
};

static int imx582_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx582 *imx582 = to_imx582(sd);

	if (code->index > 0)
		return -EINVAL;

	code->code = imx582_get_format_code(imx582);
	return 0;
}

static int imx582_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx582 *imx582 = to_imx582(sd);

	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	if (fse->code != imx582_get_format_code(imx582))
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static void imx582_update_pad_format(struct imx582 *imx582,
				     const struct imx582_mode *mode,
				     struct v4l2_subdev_format *fmt)
{
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = imx582_get_format_code(imx582);
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;
	fmt->format.ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->format.xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx582_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx582 *imx582 = to_imx582(sd);
	const struct imx582_mode *mode;
	struct v4l2_mbus_framefmt *framefmt;
	struct v4l2_rect *crop;
	s64 h_blank;

	fmt->format.code = imx582_get_format_code(imx582);
	mode = v4l2_find_nearest_size(supported_modes,
				      ARRAY_SIZE(supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);
	imx582_update_pad_format(imx582, mode, fmt);

	framefmt = v4l2_subdev_state_get_format(sd_state, 0);
	*framefmt = fmt->format;

	crop = v4l2_subdev_state_get_crop(sd_state, 0);
	*crop = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		__v4l2_ctrl_modify_range(imx582->vblank, IMX582_VBLANK_MIN,
					 IMX582_FLL_MAX - mode->height, 1,
					 mode->fll_def - mode->height);
		__v4l2_ctrl_s_ctrl(imx582->vblank, mode->fll_def - mode->height);

		h_blank = mode->llp - mode->width;
		__v4l2_ctrl_modify_range(imx582->hblank, h_blank,
					 h_blank, 1, h_blank);
	}

	return 0;
}

static int imx582_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(sd_state, 0);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.top = IMX582_PIXEL_ARRAY_TOP;
		sel->r.left = IMX582_PIXEL_ARRAY_LEFT;
		sel->r.width = IMX582_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX582_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx582_entity_init_state(struct v4l2_subdev *subdev,
				    struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = { };

	fmt.which = sd_state ? V4L2_SUBDEV_FORMAT_TRY : V4L2_SUBDEV_FORMAT_ACTIVE;
	fmt.format.code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt.format.width = supported_modes[0].width;
	fmt.format.height = supported_modes[0].height;

	imx582_set_pad_format(subdev, NULL, sd_state, &fmt);
	return 0;
}

static int imx582_start_streaming(struct imx582 *imx582)
{
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	const struct imx582_mode *mode;
	int ret = 0;

	cci_multi_reg_write(imx582->regmap, imx582_init_regs,
			    ARRAY_SIZE(imx582_init_regs), &ret);

	state = v4l2_subdev_get_locked_active_state(&imx582->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = v4l2_find_nearest_size(supported_modes,
				      ARRAY_SIZE(supported_modes),
				      width, height, fmt->width, fmt->height);
	cci_multi_reg_write(imx582->regmap, mode->reg_list.regs,
			    mode->reg_list.num_of_regs, &ret);

	if (!ret)
		ret = __v4l2_ctrl_handler_setup(imx582->sd.ctrl_handler);

	cci_write(imx582->regmap, IMX582_REG_MODE_SELECT,
		  IMX582_MODE_STREAMING, &ret);

	return ret;
}

static void imx582_stop_streaming(struct imx582 *imx582)
{
	int ret;

	ret = cci_write(imx582->regmap, IMX582_REG_MODE_SELECT,
			IMX582_MODE_STANDBY, NULL);
	if (ret)
		dev_err(imx582->dev, "failed to stop streaming: %d\n", ret);
}

static int imx582_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx582 *imx582 = to_imx582(sd);
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (enable) {
		ret = pm_runtime_resume_and_get(imx582->dev);
		if (ret < 0)
			goto err_unlock;

		ret = imx582_start_streaming(imx582);
		if (ret)
			goto err_rpm_put;
	} else {
		imx582_stop_streaming(imx582);
		pm_runtime_put_autosuspend(imx582->dev);
	}

	__v4l2_ctrl_grab(imx582->vflip, enable);
	__v4l2_ctrl_grab(imx582->hflip, enable);

	v4l2_subdev_unlock_state(state);
	return ret;

err_rpm_put:
	pm_runtime_put_autosuspend(imx582->dev);
err_unlock:
	v4l2_subdev_unlock_state(state);
	return ret;
}

static int imx582_identify_module(struct imx582 *imx582)
{
	u64 val;
	int ret;

	ret = cci_read(imx582->regmap, IMX582_REG_CHIP_ID, &val, NULL);
	if (ret)
		return ret;

	if (val != IMX582_CHIP_ID) {
		dev_err(imx582->dev, "chip id mismatch: 0x%x != 0x%llx\n",
			IMX582_CHIP_ID, val);
		return -EIO;
	}

	return 0;
}

static int imx582_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx582 *imx582 = to_imx582(sd);

	gpiod_set_value_cansleep(imx582->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(imx582->clk);
	regulator_bulk_disable(ARRAY_SIZE(imx582_supplies), imx582->supplies);

	return 0;
}

static int imx582_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx582 *imx582 = to_imx582(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(imx582_supplies),
				    imx582->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable regulators\n");

	usleep_range(1000, 2000);

	ret = clk_prepare_enable(imx582->clk);
	if (ret) {
		dev_err_probe(dev, ret, "failed to enable clock\n");
		goto err_disable_regulators;
	}

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(imx582->reset_gpio, 0);
	usleep_range(5000, 6000);

	return 0;

err_disable_regulators:
	regulator_bulk_disable(ARRAY_SIZE(imx582_supplies), imx582->supplies);
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx582_pm_ops, imx582_power_off,
				 imx582_power_on, NULL);

static int imx582_init_controls(struct imx582 *imx582)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *ctrl_hdlr;
	const struct imx582_mode *mode = &supported_modes[0];
	s64 exposure_max;
	s64 vblank_def;
	s64 hblank;
	int ret;

	ctrl_hdlr = &imx582->ctrl_handler;
	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 12);
	if (ret)
		return ret;

	imx582->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &imx582_ctrl_ops,
						   V4L2_CID_LINK_FREQ, 0, 0,
						   imx582_link_freq_menu);
	if (imx582->link_freq)
		imx582->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx582->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &imx582_ctrl_ops,
					     V4L2_CID_PIXEL_RATE, 0,
					     IMX582_PIXEL_RATE, 1,
					     IMX582_PIXEL_RATE);

	vblank_def = mode->fll_def - mode->height;
	imx582->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx582_ctrl_ops,
					 V4L2_CID_VBLANK, IMX582_VBLANK_MIN,
					 IMX582_FLL_MAX - mode->height, 1,
					 vblank_def);

	hblank = mode->llp - mode->width;
	imx582->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx582_ctrl_ops,
					 V4L2_CID_HBLANK, hblank, hblank, 1,
					 hblank);
	if (imx582->hblank)
		imx582->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	exposure_max = mode->fll_def - IMX582_EXPOSURE_OFFSET;
	imx582->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx582_ctrl_ops,
					   V4L2_CID_EXPOSURE,
					   IMX582_EXPOSURE_MIN, exposure_max,
					   IMX582_EXPOSURE_STEP,
					   IMX582_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx582_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX582_ANA_GAIN_MIN, IMX582_ANA_GAIN_MAX,
			  IMX582_ANA_GAIN_STEP, IMX582_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx582_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX582_DGTL_GAIN_MIN, IMX582_DGTL_GAIN_MAX,
			  IMX582_DGTL_GAIN_STEP, IMX582_DGTL_GAIN_DEFAULT);

	imx582->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx582_ctrl_ops,
					V4L2_CID_HFLIP, 0, 1, 1, 0);
	imx582->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx582_ctrl_ops,
					V4L2_CID_VFLIP, 0, 1, 1, 0);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &imx582_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx582_test_pattern_menu) - 1,
				     0, 0, imx582_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(imx582->dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx582_ctrl_ops, &props);

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		v4l2_ctrl_handler_free(ctrl_hdlr);
		return ret;
	}

	imx582->sd.ctrl_handler = ctrl_hdlr;
	return 0;
}

static const struct v4l2_subdev_core_ops imx582_subdev_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops imx582_video_ops = {
	.s_stream = imx582_set_stream,
};

static const struct v4l2_subdev_pad_ops imx582_pad_ops = {
	.enum_mbus_code = imx582_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx582_set_pad_format,
	.enum_frame_size = imx582_enum_frame_size,
	.get_selection = imx582_get_selection,
};

static const struct v4l2_subdev_ops imx582_subdev_ops = {
	.core = &imx582_subdev_core_ops,
	.video = &imx582_video_ops,
	.pad = &imx582_pad_ops,
};

static const struct media_entity_operations imx582_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_subdev_internal_ops imx582_internal_ops = {
	.init_state = imx582_entity_init_state,
};

static int imx582_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	struct imx582 *imx582;
	u32 xclk_freq;
	int ret;

	imx582 = devm_kzalloc(dev, sizeof(*imx582), GFP_KERNEL);
	if (!imx582)
		return -ENOMEM;

	imx582->dev = dev;
	v4l2_i2c_subdev_init(&imx582->sd, client, &imx582_subdev_ops);

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -ENXIO, "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 4 ||
	    !bus_cfg.nr_of_link_frequencies ||
	    bus_cfg.link_frequencies[0] != IMX582_LINK_FREQ_597MHZ) {
		ret = dev_err_probe(dev, -EINVAL, "unsupported CSI2 config\n");
		goto err_free_ep;
	}
	v4l2_fwnode_endpoint_free(&bus_cfg);

	imx582->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(imx582->clk))
		return dev_err_probe(dev, PTR_ERR(imx582->clk), "failed to get clock\n");

	xclk_freq = clk_get_rate(imx582->clk);
	if (xclk_freq != IMX582_XCLK_FREQ)
		return dev_err_probe(dev, -EINVAL, "unexpected clock rate %u\n", xclk_freq);

	imx582->supplies = devm_kcalloc(dev, ARRAY_SIZE(imx582_supplies),
					sizeof(*imx582->supplies), GFP_KERNEL);
	if (!imx582->supplies)
		return -ENOMEM;
	memcpy(imx582->supplies, imx582_supplies, sizeof(imx582_supplies));
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx582_supplies),
				      imx582->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	imx582->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(imx582->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx582->reset_gpio),
				     "failed to get reset gpio\n");

	imx582->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx582->regmap))
		return dev_err_probe(dev, PTR_ERR(imx582->regmap),
				     "failed to initialize CCI regmap\n");

	ret = imx582_power_on(dev);
	if (ret)
		return ret;

	ret = imx582_identify_module(imx582);
	if (ret)
		goto err_power_off;

	ret = imx582_init_controls(imx582);
	if (ret)
		goto err_power_off;

	imx582->sd.state_lock = imx582->ctrl_handler.lock;
	imx582->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	imx582->sd.internal_ops = &imx582_internal_ops;
	imx582->sd.entity.ops = &imx582_subdev_entity_ops;
	imx582->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	imx582->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&imx582->sd.entity, 1, &imx582->pad);
	if (ret)
		goto err_free_ctrl;

	ret = v4l2_subdev_init_finalize(&imx582->sd);
	if (ret)
		goto err_media_cleanup;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx582->sd);
	if (ret)
		goto err_pm_disable;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

err_pm_disable:
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&imx582->sd);
err_media_cleanup:
	media_entity_cleanup(&imx582->sd.entity);
err_free_ctrl:
	v4l2_ctrl_handler_free(&imx582->ctrl_handler);
err_power_off:
	imx582_power_off(dev);
	return ret;

err_free_ep:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static void imx582_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx582 *imx582 = to_imx582(sd);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(imx582->dev);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx582->ctrl_handler);

	if (!pm_runtime_status_suspended(imx582->dev))
		imx582_power_off(imx582->dev);
	pm_runtime_set_suspended(imx582->dev);
}

static const struct of_device_id imx582_dt_ids[] = {
	{ .compatible = "sony,imx582" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx582_dt_ids);

static struct i2c_driver imx582_i2c_driver = {
	.driver = {
		.name = "imx582",
		.of_match_table = imx582_dt_ids,
		.pm = pm_ptr(&imx582_pm_ops),
	},
	.probe = imx582_probe,
	.remove = imx582_remove,
};
module_i2c_driver(imx582_i2c_driver);

MODULE_DESCRIPTION("Sony IMX582 image sensor driver");
MODULE_LICENSE("GPL");
