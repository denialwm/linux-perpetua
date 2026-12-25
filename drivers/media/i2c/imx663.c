// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX663 image sensor driver
 *
 * Register tables are the ASUS Zenfone 9 (AI2202) stock camx module settings
 * for the front camera. Driver structure follows imx890.c and imx471.c.
 *
 * The IMX663 is a 12 MP stacked CMOS sensor with a 4032 x 3024 active array,
 * RAW10 output over MIPI D-PHY (4 lanes), controlled over CCI (I2C).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

/*
 * Clocks (EXCK 19.2 MHz, stock PLL settings):
 *   VT pixel rate = 19.2 MHz / PREPLLCK_VT_DIV (0x0305) * PLL_VT_MPY (0x0306)
 *                   / VTSYCK_DIV (0x0303)
 *   link frequency = 19.2 MHz / PREPLLCK_OP_DIV (0x030d) * PLL_OP_MPY (0x030e)
 *                    / 2 (D-PHY DDR)
 *
 * Mode 1 (block 1): VT 19.2/3*281/2*0.8 = 719.36 Mpix/s,
 *   7712 x 3108 -> 30.01 fps; OP 19.2/2*130 = 1248 Mbps/lane -> 624 MHz.
 * Mode 2 (block 2): 545.28 Mpix/s, 7712 x 2356 -> 30.01 fps; OP 940.8 Mbps/lane
 *   -> 470.4 MHz.
 * Mode 4 (block 4): 376.32 Mpix/s, 5204 x 1204 -> 60.06 fps; OP 499.2 Mbps/lane
 *   -> 249.6 MHz.
 * The OP rates match the stock resolutionData outputPixelClock values
 * (499.2, 376.32 and 199.68 Mpix/s = lane rate * 4 lanes / 10 bits).
 */

#define IMX663_LINK_FREQ_624MHZ		624000000ULL
#define IMX663_LINK_FREQ_470MHZ		470400000ULL
#define IMX663_LINK_FREQ_250MHZ		249600000ULL
#define IMX663_MCLK_FREQ_19P2MHZ	(19200 * HZ_PER_KHZ)
#define IMX663_DATA_LANES		4

/* VT pixel rates */
#define IMX663_PIXEL_RATE_MODE1		719360000ULL
#define IMX663_PIXEL_RATE_MODE2		545280000ULL
#define IMX663_PIXEL_RATE_MODE4		376320000ULL

#define IMX663_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX663_CHIP_ID			0x0663

#define IMX663_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX663_MODE_STREAMING		BIT(0)

/*
 * Analogue gain: reg = 1024 - 1024 / gain. The sensormodule text says 512, but
 * the stock com.qti.sensor.imx663_d.so exposure code uses 1024 and clamps the
 * analogue gain to 1x..8x (reg 896); on hardware reg 480 gives about 1.88x.
 */
#define IMX663_REG_AGAIN		CCI_REG16(0x0204)
#define IMX663_AGAIN_MIN		0
#define IMX663_AGAIN_MAX		896
#define IMX663_AGAIN_STEP		1
#define IMX663_AGAIN_DEFAULT		0

/* Coarse integration time (lines) */
#define IMX663_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX663_EXPOSURE_MIN		1
#define IMX663_EXPOSURE_STEP		1
/* Margin from VTS to max exposure: stock blocks have 8 lines margin */
#define IMX663_EXPOSURE_MARGIN		8

/* Digital gain (Q8.8, 256 = 1x) */
#define IMX663_REG_DGAIN		CCI_REG16(0x020e)
#define IMX663_DGAIN_MIN		256
#define IMX663_DGAIN_MAX		4095
#define IMX663_DGAIN_STEP		1
#define IMX663_DGAIN_DEFAULT		256

#define IMX663_REG_VTS			CCI_REG16(0x0340)
#define IMX663_VTS_MAX			0xffff

#define IMX663_REG_TEST_PATTERN		CCI_REG16(0x0600)
#define IMX663_REG_HOLD			CCI_REG8(0x0104)

#define to_imx663(_sd)			container_of(_sd, struct imx663, sd)

static const s64 imx663_link_freq_menu[] = {
	IMX663_LINK_FREQ_624MHZ,
	IMX663_LINK_FREQ_470MHZ,
	IMX663_LINK_FREQ_250MHZ,
};

struct imx663_reg_list {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx663_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 exposure;
	u64 pixel_rate;
	u32 link_freq_idx;

	const struct imx663_reg_list reg_list;
};

static const char * const imx663_test_pattern_menu[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
	"PN9",
};

/*
 * Stock power-up order (camera.md + stock cci node):
 *   vana (pm8010j_l1), vdig (pm8010j_l4), vio (pm8010j_l6),
 *   vaf (pm8010j_l7, autofocus).
 * The driver only requires avdd, dvdd, dovdd.
 */
static const char * const imx663_supply_names[] = {
	"avdd",		/* Analog power (vana) */
	"dvdd",		/* Digital core power (vdig) */
	"dovdd",	/* Digital I/O power (vio) */
};

#define IMX663_NUM_SUPPLIES	ARRAY_SIZE(imx663_supply_names)

struct imx663 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[IMX663_NUM_SUPPLIES];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;

	const struct imx663_mode *mode;
};

/*
 * Global init settings from stock block 10 (entry 1041).
 * Sets MCLK frequency (0x0136/0x0137 = 0x1333 for 19.2 MHz)
 * and various analog / pixel array tuning registers.
 */
static const struct cci_reg_sequence imx663_init[] = {
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x32f0), 0x06 },
	{ CCI_REG8(0x32f1), 0x02 },
	{ CCI_REG8(0x5dae), 0x09 },
	{ CCI_REG8(0x5db0), 0x09 },
	{ CCI_REG8(0x5db1), 0x11 },
	{ CCI_REG8(0x5f0a), 0x15 },
	{ CCI_REG8(0x5f0b), 0x1c },
	{ CCI_REG8(0x5f0c), 0x15 },
	{ CCI_REG8(0x5f0d), 0x1e },
	{ CCI_REG8(0x5f0f), 0x22 },
	{ CCI_REG8(0x5f10), 0x2d },
	{ CCI_REG8(0x5f11), 0x22 },
	{ CCI_REG8(0x5f12), 0x30 },
	{ CCI_REG8(0x5f14), 0x37 },
	{ CCI_REG8(0x5f15), 0x47 },
	{ CCI_REG8(0x5f16), 0x36 },
	{ CCI_REG8(0x5f17), 0x4b },
	{ CCI_REG8(0x5f19), 0x03 },
	{ CCI_REG8(0x5f1a), 0x04 },
	{ CCI_REG8(0x5f1b), 0x03 },
	{ CCI_REG8(0x5f1c), 0x03 },
	{ CCI_REG8(0x5f1e), 0x04 },
	{ CCI_REG8(0x5f1f), 0x04 },
	{ CCI_REG8(0x5f20), 0x04 },
	{ CCI_REG8(0x5f21), 0x03 },
	{ CCI_REG8(0x5f23), 0x04 },
	{ CCI_REG8(0x5f24), 0x04 },
	{ CCI_REG8(0x5f25), 0x04 },
	{ CCI_REG8(0x5f26), 0x04 },
	{ CCI_REG8(0xbc40), 0x03 },
	{ CCI_REG8(0xbc41), 0x03 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x0b06), 0x01 },
	{ CCI_REG8(0xbc4c), 0x03 },
};

/*
 * Mode 1: 4032 x 3024, full 4:3 FoV, 30 fps, 4-lane D-PHY RAW10.
 * Stock block 1 (entry 43, role=resolution, 59 regs).
 *
 * Registers derived:
 *   HTS = 0x1e20 = 7712, VTS = 0x0c24 = 3108
 *   Crop: (0,0) to (0x0fbf, 0x0bcf) = (4031, 3023) → 4032 x 3024
 *   Output: 0x0fc0 x 0x0bd0 = 4032 x 3024
 *
 * Timing: 7712 * 3108 * 30 = 719.4 Mpix/s, matched by PLL.
 */
static const struct cci_reg_sequence imx663_4032x3024_mode[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG16(0x0340), 0x0c24 },
	{ CCI_REG16(0x0342), 0x1e20 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x3004), 0x03 },
	{ CCI_REG8(0x30a8), 0x06 },
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x0348), 0x0fbf },
	{ CCI_REG16(0x034a), 0x0bcf },
	{ CCI_REG16(0x034c), 0x0fc0 },
	{ CCI_REG16(0x034e), 0x0bd0 },
	{ CCI_REG16(0x0408), 0x0000 },
	{ CCI_REG16(0x040a), 0x0000 },
	{ CCI_REG16(0x040c), 0x0fc0 },
	{ CCI_REG16(0x040e), 0x0bd0 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG16(0x0306), 0x0119 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG16(0x030e), 0x0082 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0xdf03), 0x01 },
	{ CCI_REG16(0x40b8), 0x02f8 },
	{ CCI_REG16(0x40bc), 0x0000 },
	{ CCI_REG16(0x40be), 0x0033 },
	/* Default exposure */
	{ CCI_REG16(0x0202), 0x0c1c },
	{ CCI_REG16(0x0204), 0x0000 },
	{ CCI_REG16(0x020e), 0x0100 },
	{ CCI_REG16(0x40b8), 0x01bf },
	{ CCI_REG16(0x40bc), 0x0036 },
	{ CCI_REG16(0x40be), 0x00b9 },
};

/*
 * Mode 2: 4032 x 2272, 16:9 crop, 30 fps, 4-lane D-PHY RAW10.
 * Stock block 2 (entry 250, role=resolution, 53 regs).
 *
 * HTS = 0x1e20 = 7712, VTS = 0x0934 = 2356
 * Crop Y: 0x0178 (376) to 0x0a57 (2647) → 2272 rows
 */
static const struct cci_reg_sequence imx663_4032x2272_mode[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG16(0x0340), 0x0934 },
	{ CCI_REG16(0x0342), 0x1e20 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x11 },
	{ CCI_REG8(0x3004), 0x03 },
	{ CCI_REG8(0x30a8), 0x06 },
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0178 },
	{ CCI_REG16(0x0348), 0x0fbf },
	{ CCI_REG16(0x034a), 0x0a57 },
	{ CCI_REG16(0x034c), 0x0fc0 },
	{ CCI_REG16(0x034e), 0x08e0 },
	{ CCI_REG16(0x0408), 0x0000 },
	{ CCI_REG16(0x040a), 0x0000 },
	{ CCI_REG16(0x040c), 0x0fc0 },
	{ CCI_REG16(0x040e), 0x08e0 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG16(0x0306), 0x00d5 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x02 },
	{ CCI_REG16(0x030e), 0x0062 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0xdf03), 0x01 },
	{ CCI_REG16(0x40b8), 0x02f8 },
	{ CCI_REG16(0x40bc), 0x0000 },
	{ CCI_REG16(0x40be), 0x0033 },
	{ CCI_REG16(0x0202), 0x092c },
	{ CCI_REG16(0x0204), 0x0000 },
	{ CCI_REG16(0x020e), 0x0100 },
};

/*
 * Mode 4: 2016 x 1136, 2x2 binned, 16:9, 60 fps, 4-lane D-PHY RAW10.
 * Stock block 4 (entry 646, role=resolution, 53 regs).
 *
 * HTS = 0x1454 = 5204, VTS = 0x04b4 = 1204
 * Crop Y: 0x0178 (376) to 0x0a57 (2647) → 2272 rows input, binned 2x → 1136.
 */
static const struct cci_reg_sequence imx663_2016x1136_mode[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG16(0x0340), 0x04b4 },
	{ CCI_REG16(0x0342), 0x1454 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x3004), 0x03 },
	{ CCI_REG8(0x30a8), 0x06 },
	{ CCI_REG16(0x0344), 0x0000 },
	{ CCI_REG16(0x0346), 0x0178 },
	{ CCI_REG16(0x0348), 0x0fbf },
	{ CCI_REG16(0x034a), 0x0a57 },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x0470 },
	{ CCI_REG16(0x0408), 0x0000 },
	{ CCI_REG16(0x040a), 0x0000 },
	{ CCI_REG16(0x040c), 0x07e0 },
	{ CCI_REG16(0x040e), 0x0470 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG16(0x0306), 0x0093 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG16(0x030e), 0x004e },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0xdf03), 0x01 },
	{ CCI_REG16(0x40b8), 0x018b },
	{ CCI_REG16(0x40bc), 0x0000 },
	{ CCI_REG16(0x40be), 0x0129 },
	{ CCI_REG16(0x0202), 0x04ac },
	{ CCI_REG16(0x0204), 0x0000 },
	{ CCI_REG16(0x020e), 0x0100 },
};

static const struct imx663_mode imx663_supported_modes[] = {
	{
		/* Full-FoV 4:3 4032x3024, 30.00 fps */
		.width = 4032,
		.height = 3024,
		.hts = 7712,
		.vts = 3108,
		.exposure = 3100,
		.pixel_rate = IMX663_PIXEL_RATE_MODE1,
		.link_freq_idx = 0,
		.reg_list = {
			.regs = imx663_4032x3024_mode,
			.num_regs = ARRAY_SIZE(imx663_4032x3024_mode),
		},
	},
	{
		/* 16:9 crop 4032x2272, 30.00 fps */
		.width = 4032,
		.height = 2272,
		.hts = 7712,
		.vts = 2356,
		.exposure = 2348,
		.pixel_rate = IMX663_PIXEL_RATE_MODE2,
		.link_freq_idx = 1,
		.reg_list = {
			.regs = imx663_4032x2272_mode,
			.num_regs = ARRAY_SIZE(imx663_4032x2272_mode),
		},
	},
	{
		/* 2x2 binned 2016x1136 preview, 60.00 fps */
		.width = 2016,
		.height = 1136,
		.hts = 5204,
		.vts = 1204,
		.exposure = 1196,
		.pixel_rate = IMX663_PIXEL_RATE_MODE4,
		.link_freq_idx = 2,
		.reg_list = {
			.regs = imx663_2016x1136_mode,
			.num_regs = ARRAY_SIZE(imx663_2016x1136_mode),
		},
	},
};

static int imx663_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx663 *imx663 = container_of(ctrl->handler, struct imx663,
					     ctrl_handler);
	const struct imx663_mode *mode = imx663->mode;
	s64 exposure_max;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = mode->height + ctrl->val - IMX663_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(imx663->exposure,
					 imx663->exposure->minimum,
					 exposure_max,
					 imx663->exposure->step,
					 imx663->exposure->default_value);
	}

	if (!pm_runtime_get_if_active(imx663->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(imx663->regmap, IMX663_REG_HOLD, 1, &ret);
		cci_write(imx663->regmap, IMX663_REG_AGAIN,
			  ctrl->val, &ret);
		cci_write(imx663->regmap, IMX663_REG_HOLD, 0, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(imx663->regmap, IMX663_REG_DGAIN,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(imx663->regmap, IMX663_REG_HOLD, 1, &ret);
		cci_write(imx663->regmap, IMX663_REG_EXPOSURE,
			  ctrl->val, &ret);
		cci_write(imx663->regmap, IMX663_REG_HOLD, 0, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(imx663->regmap, IMX663_REG_VTS,
			  ctrl->val + mode->height, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(imx663->regmap, IMX663_REG_TEST_PATTERN,
			  ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx663->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx663_ctrl_ops = {
	.s_ctrl = imx663_set_ctrl,
};

static int imx663_init_controls(struct imx663 *imx663)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &imx663->ctrl_handler;
	const struct imx663_mode *mode = imx663->mode;
	s64 hblank, vblank, exposure_max;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(ctrl_hdlr, 11);

	imx663->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &imx663_ctrl_ops,
					V4L2_CID_LINK_FREQ,
					ARRAY_SIZE(imx663_link_freq_menu) - 1,
					mode->link_freq_idx,
					imx663_link_freq_menu);
	if (imx663->link_freq)
		imx663->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx663->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &imx663_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       mode->pixel_rate,
					       mode->pixel_rate, 1,
					       mode->pixel_rate);
	if (imx663->pixel_rate)
		imx663->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hblank = mode->hts - mode->width;
	imx663->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx663_ctrl_ops,
					   V4L2_CID_HBLANK, hblank,
					   hblank, 1, hblank);
	if (imx663->hblank)
		imx663->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = mode->vts - mode->height;
	imx663->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx663_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   IMX663_VTS_MAX - mode->height, 1,
					   vblank);

	/* Analogue gain: gain = 512 / (512 - reg), 1x to 16x */
	v4l2_ctrl_new_std(ctrl_hdlr, &imx663_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX663_AGAIN_MIN, IMX663_AGAIN_MAX,
			  IMX663_AGAIN_STEP, IMX663_AGAIN_DEFAULT);

	/* Digital gain: Q8.8, 256 = 1x */
	v4l2_ctrl_new_std(ctrl_hdlr, &imx663_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX663_DGAIN_MIN, IMX663_DGAIN_MAX,
			  IMX663_DGAIN_STEP, IMX663_DGAIN_DEFAULT);

	exposure_max = mode->vts - IMX663_EXPOSURE_MARGIN;
	imx663->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx663_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX663_EXPOSURE_MIN,
					     exposure_max,
					     IMX663_EXPOSURE_STEP,
					     mode->exposure);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &imx663_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx663_test_pattern_menu) - 1,
				     0, 0, imx663_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(imx663->dev, &props);
	if (ret)
		goto error_free_hdlr;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx663_ctrl_ops,
					      &props);
	if (ret)
		goto error_free_hdlr;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_free_hdlr;
	}

	imx663->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_free_hdlr:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int imx663_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx663 *imx663 = to_imx663(sd);
	const struct imx663_reg_list *reg_list = &imx663->mode->reg_list;
	int ret;

	ret = pm_runtime_resume_and_get(imx663->dev);
	if (ret)
		return ret;

	/* Write global init, then mode-specific registers */
	ret = cci_multi_reg_write(imx663->regmap, imx663_init,
				  ARRAY_SIZE(imx663_init), NULL);
	cci_multi_reg_write(imx663->regmap, reg_list->regs,
			    reg_list->num_regs, &ret);
	if (ret)
		goto error;

	/* Apply control values (exposure, gain, etc.) */
	ret = __v4l2_ctrl_handler_setup(imx663->sd.ctrl_handler);
	if (ret)
		goto error;

	/* Start streaming */
	cci_write(imx663->regmap, IMX663_REG_MODE_SELECT,
		  IMX663_MODE_STREAMING, &ret);
	if (ret)
		goto error;

	return 0;

error:
	dev_err(imx663->dev, "failed to start streaming: %d\n", ret);
	pm_runtime_put_autosuspend(imx663->dev);

	return ret;
}

static int imx663_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx663 *imx663 = to_imx663(sd);
	int ret;

	ret = cci_write(imx663->regmap, IMX663_REG_MODE_SELECT, 0, NULL);
	if (ret)
		dev_err(imx663->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put_autosuspend(imx663->dev);

	return ret;
}

static void imx663_update_pad_format(const struct imx663_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx663_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx663 *imx663 = to_imx663(sd);
	s64 hblank, vblank, exposure_max;
	const struct imx663_mode *mode;

	mode = v4l2_find_nearest_size(imx663_supported_modes,
				      ARRAY_SIZE(imx663_supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);

	imx663_update_pad_format(mode, &fmt->format);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || imx663->mode == mode)
		goto set_format;

	hblank = mode->hts - mode->width;
	__v4l2_ctrl_modify_range(imx663->hblank, hblank, hblank, 1, hblank);

	vblank = mode->vts - mode->height;
	__v4l2_ctrl_modify_range(imx663->vblank, vblank,
				 IMX663_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(imx663->vblank, vblank);

	exposure_max = mode->vts - IMX663_EXPOSURE_MARGIN;
	__v4l2_ctrl_modify_range(imx663->exposure, IMX663_EXPOSURE_MIN,
				 exposure_max, IMX663_EXPOSURE_STEP,
				 mode->exposure);
	__v4l2_ctrl_s_ctrl(imx663->exposure, mode->exposure);

	__v4l2_ctrl_s_ctrl(imx663->pixel_rate, mode->pixel_rate);
	__v4l2_ctrl_s_ctrl(imx663->link_freq, mode->link_freq_idx);

	if (imx663->sd.ctrl_handler->error)
		return imx663->sd.ctrl_handler->error;

	imx663->mode = mode;

set_format:
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int imx663_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;

	return 0;
}

static int imx663_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx663_supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;

	fse->min_width = imx663_supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx663_supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int imx663_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		/* Full pixel array: 4032 x 3024 */
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = 4032;
		sel->r.height = 3024;
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx663_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct imx663 *imx663 = to_imx663(sd);
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.width = imx663->mode->width,
			.height = imx663->mode->height,
		},
	};

	imx663_set_pad_format(sd, NULL, state, &fmt);

	return 0;
}

static const struct v4l2_subdev_video_ops imx663_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx663_pad_ops = {
	.set_fmt = imx663_set_pad_format,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = imx663_get_selection,
	.enum_mbus_code = imx663_enum_mbus_code,
	.enum_frame_size = imx663_enum_frame_size,
	.enable_streams = imx663_enable_streams,
	.disable_streams = imx663_disable_streams,
};

static const struct v4l2_subdev_ops imx663_subdev_ops = {
	.video = &imx663_video_ops,
	.pad = &imx663_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx663_internal_ops = {
	.init_state = imx663_init_state,
};

static const struct media_entity_operations imx663_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int imx663_identify_sensor(struct imx663 *imx663)
{
	u64 val;
	int ret;

	ret = cci_read(imx663->regmap, IMX663_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(imx663->dev, "failed to read chip id: %d\n", ret);
		return ret;
	}

	if (val != IMX663_CHIP_ID) {
		dev_err(imx663->dev, "chip id mismatch: %x!=%llx\n",
			IMX663_CHIP_ID, val);
		return -ENODEV;
	}

	return 0;
}

static int imx663_check_hwcfg(struct imx663 *imx663)
{
	struct fwnode_handle *fwnode = dev_fwnode(imx663->dev), *ep;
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX663_DATA_LANES) {
		dev_err(imx663->dev, "invalid number of data lanes: %u\n",
			bus_cfg.bus.mipi_csi2.num_data_lanes);
		ret = -EINVAL;
		goto endpoint_free;
	}

	ret = v4l2_link_freq_to_bitmap(imx663->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       imx663_link_freq_menu,
				       ARRAY_SIZE(imx663_link_freq_menu),
				       &freq_bitmap);

endpoint_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

/*
 * Power on: rails → MCLK → release reset.
 * Order follows the stock power-up sequence (camera.md).
 */
static int imx663_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx663 *imx663 = to_imx663(sd);
	int ret;

	ret = regulator_bulk_enable(IMX663_NUM_SUPPLIES, imx663->supplies);
	if (ret)
		return ret;

	usleep_range(1000, 1500);

	ret = clk_prepare_enable(imx663->mclk);
	if (ret)
		goto disable_regulators;

	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(imx663->reset_gpio, 0);
	usleep_range(2000, 2500);

	return 0;

disable_regulators:
	regulator_bulk_disable(IMX663_NUM_SUPPLIES, imx663->supplies);

	return ret;
}

static int imx663_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx663 *imx663 = to_imx663(sd);

	gpiod_set_value_cansleep(imx663->reset_gpio, 1);
	usleep_range(1000, 1500);
	clk_disable_unprepare(imx663->mclk);

	regulator_bulk_disable(IMX663_NUM_SUPPLIES, imx663->supplies);

	return 0;
}

static int imx663_probe(struct i2c_client *client)
{
	struct imx663 *imx663;
	unsigned long freq;
	unsigned int i;
	int ret;

	imx663 = devm_kzalloc(&client->dev, sizeof(*imx663), GFP_KERNEL);
	if (!imx663)
		return -ENOMEM;

	imx663->dev = &client->dev;
	v4l2_i2c_subdev_init(&imx663->sd, client, &imx663_subdev_ops);

	imx663->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx663->regmap))
		return dev_err_probe(imx663->dev, PTR_ERR(imx663->regmap),
				     "failed to init CCI\n");

	imx663->mclk = devm_v4l2_sensor_clk_get(imx663->dev, NULL);
	if (IS_ERR(imx663->mclk))
		return dev_err_probe(imx663->dev, PTR_ERR(imx663->mclk),
				     "failed to get MCLK clock\n");

	freq = clk_get_rate(imx663->mclk);
	if (freq != IMX663_MCLK_FREQ_19P2MHZ)
		return dev_err_probe(imx663->dev, -EINVAL,
				     "MCLK clock frequency %lu is not supported\n",
				     freq);

	ret = imx663_check_hwcfg(imx663);
	if (ret)
		return dev_err_probe(imx663->dev, ret,
				     "failed to check HW configuration\n");

	imx663->reset_gpio = devm_gpiod_get_optional(imx663->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx663->reset_gpio))
		return dev_err_probe(imx663->dev, PTR_ERR(imx663->reset_gpio),
				     "cannot get reset GPIO\n");

	for (i = 0; i < IMX663_NUM_SUPPLIES; i++)
		imx663->supplies[i].supply = imx663_supply_names[i];

	ret = devm_regulator_bulk_get(imx663->dev, IMX663_NUM_SUPPLIES,
				      imx663->supplies);
	if (ret)
		return dev_err_probe(imx663->dev, ret,
				     "failed to get supply regulators\n");

	ret = imx663_power_on(imx663->dev);
	if (ret)
		return ret;

	ret = imx663_identify_sensor(imx663);
	if (ret) {
		dev_err_probe(imx663->dev, ret, "failed to find sensor\n");
		goto power_off;
	}

	imx663->mode = &imx663_supported_modes[0];
	ret = imx663_init_controls(imx663);
	if (ret) {
		dev_err_probe(imx663->dev, ret, "failed to init controls\n");
		goto power_off;
	}

	imx663->sd.state_lock = imx663->ctrl_handler.lock;
	imx663->sd.internal_ops = &imx663_internal_ops;
	imx663->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx663->sd.entity.ops = &imx663_subdev_entity_ops;
	imx663->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx663->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx663->sd.entity, 1, &imx663->pad);
	if (ret) {
		dev_err_probe(imx663->dev, ret,
			      "failed to init media entity pads\n");
		goto v4l2_ctrl_handler_free;
	}

	ret = v4l2_subdev_init_finalize(&imx663->sd);
	if (ret < 0) {
		dev_err_probe(imx663->dev, ret, "failed to init subdev\n");
		goto media_entity_cleanup;
	}

	pm_runtime_set_active(imx663->dev);
	pm_runtime_enable(imx663->dev);

	ret = v4l2_async_register_subdev_sensor(&imx663->sd);
	if (ret < 0) {
		dev_err_probe(imx663->dev, ret,
			      "failed to register V4L2 subdev\n");
		goto subdev_cleanup;
	}

	pm_runtime_set_autosuspend_delay(imx663->dev, 1000);
	pm_runtime_use_autosuspend(imx663->dev);
	pm_runtime_idle(imx663->dev);

	return 0;

subdev_cleanup:
	v4l2_subdev_cleanup(&imx663->sd);
	pm_runtime_disable(imx663->dev);
	pm_runtime_set_suspended(imx663->dev);

media_entity_cleanup:
	media_entity_cleanup(&imx663->sd.entity);

v4l2_ctrl_handler_free:
	v4l2_ctrl_handler_free(imx663->sd.ctrl_handler);

power_off:
	imx663_power_off(imx663->dev);

	return ret;
}

static void imx663_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx663 *imx663 = to_imx663(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	pm_runtime_disable(imx663->dev);

	if (!pm_runtime_status_suspended(imx663->dev)) {
		imx663_power_off(imx663->dev);
		pm_runtime_set_suspended(imx663->dev);
	}
}

static const struct dev_pm_ops imx663_pm_ops = {
	SET_RUNTIME_PM_OPS(imx663_power_off, imx663_power_on, NULL)
};

static const struct of_device_id imx663_of_match[] = {
	{ .compatible = "sony,imx663" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx663_of_match);

static struct i2c_driver imx663_i2c_driver = {
	.driver = {
		.name = "imx663",
		.pm = &imx663_pm_ops,
		.of_match_table = imx663_of_match,
	},
	.probe = imx663_probe,
	.remove = imx663_remove,
};

module_i2c_driver(imx663_i2c_driver);

MODULE_DESCRIPTION("Sony IMX663 image sensor driver");
MODULE_LICENSE("GPL");
