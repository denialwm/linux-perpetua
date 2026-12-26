// SPDX-License-Identifier: GPL-2.0
/*
 * GalaxyCore GC02M1 Bayer and GC02M1B monochrome image sensors.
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

#define GC02M1_REG_PAGE_SEL		CCI_REG8(0xfe)
#define GC02M1_REG_CHIP_ID_HI		CCI_REG8(0xf0)
#define GC02M1_REG_CHIP_ID_LO		CCI_REG8(0xf1)
#define GC02M1_CHIP_ID			0x02e0

#define GC02M1_REG_EXPOSURE_HI		CCI_REG8(0x03)
#define GC02M1_REG_EXPOSURE_LO		CCI_REG8(0x04)
#define GC02M1_REG_VTS_HI		CCI_REG8(0x41)
#define GC02M1_REG_VTS_LO		CCI_REG8(0x42)
#define GC02M1_REG_STREAM		CCI_REG8(0x3e)
#define GC02M1_STREAM_ON		0x90
#define GC02M1_STREAM_OFF		0x00

#define GC02M1_REG_PREGAIN_HI		CCI_REG8(0xb1)
#define GC02M1_REG_PREGAIN_LO		CCI_REG8(0xb2)
#define GC02M1_REG_AGAIN_IDX		CCI_REG8(0xb6)

#define GC02M1_LINK_FREQ		336000000LL
#define GC02M1_PIXEL_RATE		84000000ULL

#define GC02M1_WIDTH			1600
#define GC02M1_HEIGHT			1200
#define GC02M1_HTS			2192
#define GC02M1_VTS_MAX			0x3fff
#define GC02M1_EXPOSURE_MIN		4
#define GC02M1_EXPOSURE_MARGIN		16

#define GC02M1_GAIN_MIN			1024
#define GC02M1_GAIN_MAX			16384
#define GC02M1_GAIN_DEFAULT		1024

enum gc02m1_supply {
	GC02M1_AVDD,
	GC02M1_DOVDD,
};

static const char * const gc02m1_supply_names[] = {
	[GC02M1_AVDD] = "avdd",
	[GC02M1_DOVDD] = "dovdd",
};

struct gc02m1_variant {
	u32 xclk_rate;
	u32 code;
	u16 vts;
	u8 pll_mult;
	bool reset_before_clk;
};

static const struct gc02m1_variant gc02m1_bayer = {
	.xclk_rate = 24000000,
	.code = MEDIA_BUS_FMT_SRGGB10_1X10,
	.vts = 1276,
	.pll_mult = 0x38,
};

static const struct gc02m1_variant gc02m1_mono = {
	.xclk_rate = 19200000,
	.code = MEDIA_BUS_FMT_Y10_1X10,
	.vts = 1268,
	.pll_mult = 0x46,
	.reset_before_clk = true,
};

static const s64 gc02m1_link_freqs[] = {
	GC02M1_LINK_FREQ,
};

static const u32 gc02m1_gain_steps[] = {
	1024, 1536, 2035, 2519, 3165, 3626, 4148, 4593,
	5095, 5696, 6270, 6714, 7210, 7686, 8214, 10337,
};

static const struct cci_reg_sequence gc02m1_init_regs[] = {
	{ CCI_REG8(0xfc), 0x01 }, { CCI_REG8(0xf4), 0x41 },
	{ CCI_REG8(0xf5), 0xc0 }, { CCI_REG8(0xf6), 0x44 },
};

static const struct cci_reg_sequence gc02m1_timing_regs[] = {
	{ CCI_REG8(0xf9), 0x82 },
	{ CCI_REG8(0xfa), 0x00 }, { CCI_REG8(0xfd), 0x80 },
	{ CCI_REG8(0xfc), 0x81 }, { CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x0b }, { CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xfc), 0x80 }, { CCI_REG8(0xfc), 0x80 },
	{ CCI_REG8(0xfc), 0x80 }, { CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0x87), 0x09 },
	{ CCI_REG8(0xee), 0x72 }, { CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x90 }, { CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x90), 0x00 }, { CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x7d }, { CCI_REG8(0x41), 0x04 },
	{ CCI_REG8(0x42), 0xf4 }, { CCI_REG8(0x05), 0x04 },
	{ CCI_REG8(0x06), 0x48 }, { CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x18 }, { CCI_REG8(0x9d), 0x18 },
	{ CCI_REG8(0x09), 0x00 }, { CCI_REG8(0x0a), 0x02 },
	{ CCI_REG8(0x0d), 0x04 }, { CCI_REG8(0x0e), 0xbc },
};

static const struct cci_reg_sequence gc02m1_analog_regs[] = {
	{ CCI_REG8(0x19), 0x04 }, { CCI_REG8(0x24), 0x00 },
	{ CCI_REG8(0x56), 0x20 }, { CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5e), 0x01 }, { CCI_REG8(0x21), 0x3c },
	{ CCI_REG8(0x44), 0x20 }, { CCI_REG8(0xcc), 0x01 },
	{ CCI_REG8(0x1a), 0x04 }, { CCI_REG8(0x1f), 0x11 },
	{ CCI_REG8(0x27), 0x30 }, { CCI_REG8(0x2b), 0x00 },
	{ CCI_REG8(0x33), 0x00 }, { CCI_REG8(0x53), 0x90 },
	{ CCI_REG8(0xe6), 0x50 }, { CCI_REG8(0x39), 0x07 },
	{ CCI_REG8(0x43), 0x04 }, { CCI_REG8(0x46), 0x2a },
	{ CCI_REG8(0x7c), 0xa0 }, { CCI_REG8(0xd0), 0xbe },
	{ CCI_REG8(0xd1), 0x60 }, { CCI_REG8(0xd2), 0x40 },
	{ CCI_REG8(0xd3), 0xf3 }, { CCI_REG8(0xde), 0x1d },
	{ CCI_REG8(0xcd), 0x05 }, { CCI_REG8(0xce), 0x6f },
	{ CCI_REG8(0xfc), 0x88 }, { CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfc), 0x88 }, { CCI_REG8(0xfe), 0x10 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x04 }, { CCI_REG8(0xe0), 0x01 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x53), 0x44 }, { CCI_REG8(0x87), 0x53 },
	{ CCI_REG8(0x89), 0x03 }, { CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xb0), 0x74 }, { CCI_REG8(0xb1), 0x04 },
	{ CCI_REG8(0xb2), 0x00 }, { CCI_REG8(0xb6), 0x00 },
	{ CCI_REG8(0xfe), 0x04 }, { CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xc0), 0x40 }, { CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x60 }, { CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0xc0 }, { CCI_REG8(0xc0), 0x2a },
	{ CCI_REG8(0xc0), 0x80 }, { CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0xa0 }, { CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x90 }, { CCI_REG8(0xc0), 0x19 },
	{ CCI_REG8(0xc0), 0xc0 }, { CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0xd0 }, { CCI_REG8(0xc0), 0x2f },
	{ CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc0), 0x90 }, { CCI_REG8(0xc0), 0x39 },
	{ CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 }, { CCI_REG8(0xc0), 0x04 },
	{ CCI_REG8(0xc0), 0x20 }, { CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x0f },
	{ CCI_REG8(0xc0), 0x40 }, { CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x1a },
	{ CCI_REG8(0xc0), 0x60 }, { CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 }, { CCI_REG8(0xc0), 0x25 },
	{ CCI_REG8(0xc0), 0x80 }, { CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xa0 }, { CCI_REG8(0xc0), 0x2c },
	{ CCI_REG8(0xc0), 0xa0 }, { CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x32 },
	{ CCI_REG8(0xc0), 0xc0 }, { CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x20 }, { CCI_REG8(0xc0), 0x38 },
	{ CCI_REG8(0xc0), 0xe0 }, { CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xc0), 0x60 }, { CCI_REG8(0xc0), 0x3c },
	{ CCI_REG8(0xc0), 0x00 }, { CCI_REG8(0xc0), 0x02 },
	{ CCI_REG8(0xc0), 0xa0 }, { CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc0), 0x80 }, { CCI_REG8(0xc0), 0x02 },
	{ CCI_REG8(0xc0), 0x18 }, { CCI_REG8(0xc0), 0x5c },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0x9f), 0x10 },
	{ CCI_REG8(0xfe), 0x00 }, { CCI_REG8(0x26), 0x20 },
	{ CCI_REG8(0xfe), 0x01 }, { CCI_REG8(0x40), 0x22 },
	{ CCI_REG8(0x46), 0x7f }, { CCI_REG8(0x49), 0x0f },
	{ CCI_REG8(0x4a), 0xf0 }, { CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0x14), 0x80 }, { CCI_REG8(0x15), 0x80 },
	{ CCI_REG8(0x16), 0x80 },
};

static const struct cci_reg_sequence gc02m1_output_regs[] = {
	{ CCI_REG8(0xfe), 0x01 }, { CCI_REG8(0x41), 0x20 },
	{ CCI_REG8(0x4c), 0x00 }, { CCI_REG8(0x4d), 0x0c },
	{ CCI_REG8(0x44), 0x08 }, { CCI_REG8(0x48), 0x03 },
	{ CCI_REG8(0xfe), 0x01 }, { CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x91), 0x00 }, { CCI_REG8(0x92), 0x06 },
	{ CCI_REG8(0x93), 0x00 }, { CCI_REG8(0x94), 0x06 },
	{ CCI_REG8(0x95), 0x04 }, { CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 }, { CCI_REG8(0x98), 0x40 },
	{ CCI_REG8(0xfe), 0x03 }, { CCI_REG8(0x01), 0x23 },
	{ CCI_REG8(0x03), 0xce }, { CCI_REG8(0x04), 0x48 },
	{ CCI_REG8(0x15), 0x00 }, { CCI_REG8(0x21), 0x10 },
	{ CCI_REG8(0x22), 0x05 }, { CCI_REG8(0x23), 0x20 },
	{ CCI_REG8(0x25), 0x20 }, { CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 }, { CCI_REG8(0x2a), 0x0a },
	{ CCI_REG8(0x2b), 0x08 }, { CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x8c), 0x10 }, { CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x3e), 0x00 },
};

struct gc02m1 {
	struct device *dev;
	const struct gc02m1_variant *variant;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc02m1_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
};

static inline struct gc02m1 *to_gc02m1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc02m1, sd);
}

static int gc02m1_set_gain(struct gc02m1 *gc02m1, u32 val)
{
	unsigned int idx = 0;
	u32 pregain;
	int ret = 0;

	if (val < GC02M1_GAIN_MIN)
		val = GC02M1_GAIN_MIN;

	for (idx = ARRAY_SIZE(gc02m1_gain_steps) - 1; idx > 0; idx--) {
		if (val >= gc02m1_gain_steps[idx])
			break;
	}

	pregain = (1024 * val) / gc02m1_gain_steps[idx];

	cci_write(gc02m1->regmap, GC02M1_REG_PAGE_SEL, 0x00, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_AGAIN_IDX, idx, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_PREGAIN_HI, (pregain >> 8) & 0x3f, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_PREGAIN_LO, pregain & 0xff, &ret);
	return ret;
}

static int gc02m1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc02m1 *gc02m1 = container_of(ctrl->handler, struct gc02m1,
					     ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC02M1_HEIGHT + ctrl->val - GC02M1_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc02m1->exposure,
					       GC02M1_EXPOSURE_MIN, exp_max, 1,
					       min_t(s64, gc02m1->exposure->val, exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(gc02m1->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK: {
		u32 vts = GC02M1_HEIGHT + ctrl->val;

		cci_write(gc02m1->regmap, GC02M1_REG_PAGE_SEL, 0x00, &ret);
		cci_write(gc02m1->regmap, GC02M1_REG_VTS_HI, (vts >> 8) & 0xff, &ret);
		cci_write(gc02m1->regmap, GC02M1_REG_VTS_LO, vts & 0xff, &ret);
		break;
	}
	case V4L2_CID_EXPOSURE:
		cci_write(gc02m1->regmap, GC02M1_REG_PAGE_SEL, 0x00, &ret);
		cci_write(gc02m1->regmap, GC02M1_REG_EXPOSURE_HI, (ctrl->val >> 8) & 0x3f, &ret);
		cci_write(gc02m1->regmap, GC02M1_REG_EXPOSURE_LO, ctrl->val & 0xff, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc02m1_set_gain(gc02m1, ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(gc02m1->dev);
	return ret;
}

static const struct v4l2_ctrl_ops gc02m1_ctrl_ops = {
	.s_ctrl = gc02m1_set_ctrl,
};

static int gc02m1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = to_gc02m1(sd)->variant->code;
	return 0;
}

static int gc02m1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != to_gc02m1(sd)->variant->code)
		return -EINVAL;
	fse->min_width = GC02M1_WIDTH;
	fse->max_width = GC02M1_WIDTH;
	fse->min_height = GC02M1_HEIGHT;
	fse->max_height = GC02M1_HEIGHT;
	return 0;
}

static int gc02m1_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	fmt->format.width = GC02M1_WIDTH;
	fmt->format.height = GC02M1_HEIGHT;
	fmt->format.code = to_gc02m1(sd)->variant->code;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_RAW;

	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	return 0;
}

static int gc02m1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = GC02M1_WIDTH,
			.height = GC02M1_HEIGHT,
			.code = to_gc02m1(sd)->variant->code,
			.field = V4L2_FIELD_NONE,
			.colorspace = V4L2_COLORSPACE_RAW,
		},
	};

	*v4l2_subdev_state_get_format(state, 0) = fmt.format;
	return 0;
}

static int gc02m1_configure(struct gc02m1 *gc02m1)
{
	const struct gc02m1_variant *variant = gc02m1->variant;
	bool mono = variant->code == MEDIA_BUS_FMT_Y10_1X10;
	struct regmap *map = gc02m1->regmap;
	int ret = 0;

	cci_multi_reg_write(map, gc02m1_init_regs, ARRAY_SIZE(gc02m1_init_regs), &ret);
	cci_write(map, CCI_REG8(0xf8), variant->pll_mult, &ret);
	cci_multi_reg_write(map, gc02m1_timing_regs, ARRAY_SIZE(gc02m1_timing_regs), &ret);

	/* The two writes to 0x17 belong to different register pages. */
	if (mono)
		cci_write(map, CCI_REG8(0x17), 0x80, &ret);

	cci_multi_reg_write(map, gc02m1_analog_regs, ARRAY_SIZE(gc02m1_analog_regs), &ret);
	cci_write(map, CCI_REG8(0x17), mono ? 0x80 : 0x82, &ret);
	cci_multi_reg_write(map, gc02m1_output_regs, ARRAY_SIZE(gc02m1_output_regs), &ret);

	return ret;
}

static int gc02m1_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct gc02m1 *gc02m1 = to_gc02m1(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc02m1->dev);
	if (ret < 0)
		return ret;

	ret = gc02m1_configure(gc02m1);
	if (ret)
		goto err_pm;

	ret = __v4l2_ctrl_handler_setup(&gc02m1->ctrl_handler);
	if (ret)
		goto err_pm;

	cci_write(gc02m1->regmap, GC02M1_REG_PAGE_SEL, 0x00, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_STREAM, GC02M1_STREAM_ON, &ret);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_put(gc02m1->dev);
	return ret;
}

static int gc02m1_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct gc02m1 *gc02m1 = to_gc02m1(sd);
	int ret = 0;

	cci_write(gc02m1->regmap, GC02M1_REG_PAGE_SEL, 0x00, &ret);
	cci_write(gc02m1->regmap, GC02M1_REG_STREAM, GC02M1_STREAM_OFF, &ret);
	pm_runtime_put(gc02m1->dev);
	return 0;
}

static const struct v4l2_subdev_video_ops gc02m1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc02m1_pad_ops = {
	.enum_mbus_code = gc02m1_enum_mbus_code,
	.enum_frame_size = gc02m1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc02m1_set_fmt,
	.enable_streams = gc02m1_enable_streams,
	.disable_streams = gc02m1_disable_streams,
};

static const struct v4l2_subdev_ops gc02m1_subdev_ops = {
	.video = &gc02m1_video_ops,
	.pad = &gc02m1_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc02m1_internal_ops = {
	.init_state = gc02m1_init_state,
};

/* GC02M1B requires I/O first and RESETB released before MCLK starts. */
static int gc02m1b_power_on(struct gc02m1 *gc02m1)
{
	struct regulator *dovdd = gc02m1->supplies[GC02M1_DOVDD].consumer;
	struct regulator *avdd = gc02m1->supplies[GC02M1_AVDD].consumer;
	int ret;

	ret = regulator_enable(dovdd);
	if (ret)
		return ret;

	usleep_range(1000, 1500);
	ret = regulator_enable(avdd);
	if (ret)
		goto disable_dovdd;

	usleep_range(4000, 4500);
	gpiod_set_value_cansleep(gc02m1->reset_gpio, 0);
	usleep_range(1000, 1500);

	ret = clk_prepare_enable(gc02m1->xclk);
	if (ret)
		goto assert_reset;

	usleep_range(6000, 7000);

	return 0;

assert_reset:
	gpiod_set_value_cansleep(gc02m1->reset_gpio, 1);
	usleep_range(1000, 1500);
	regulator_disable(avdd);
disable_dovdd:
	regulator_disable(dovdd);
	return ret;
}

static int gc02m1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc02m1 *gc02m1 = to_gc02m1(sd);
	int ret;

	gpiod_set_value_cansleep(gc02m1->reset_gpio, 1);

	if (gc02m1->variant->reset_before_clk)
		return gc02m1b_power_on(gc02m1);

	ret = regulator_bulk_enable(ARRAY_SIZE(gc02m1_supply_names),
				    gc02m1->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc02m1->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc02m1_supply_names),
				       gc02m1->supplies);
		return ret;
	}

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(gc02m1->reset_gpio, 0);
	usleep_range(10000, 12000);

	return 0;
}

static int gc02m1_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc02m1 *gc02m1 = to_gc02m1(sd);

	if (gc02m1->variant->reset_before_clk) {
		clk_disable_unprepare(gc02m1->xclk);
		usleep_range(5000, 5500);
		gpiod_set_value_cansleep(gc02m1->reset_gpio, 1);
		usleep_range(1000, 1500);
		regulator_disable(gc02m1->supplies[GC02M1_AVDD].consumer);
		regulator_disable(gc02m1->supplies[GC02M1_DOVDD].consumer);
		return 0;
	}

	gpiod_set_value_cansleep(gc02m1->reset_gpio, 1);
	clk_disable_unprepare(gc02m1->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc02m1_supply_names),
			       gc02m1->supplies);
	return 0;
}

static int gc02m1_identify(struct gc02m1 *gc02m1)
{
	u64 hi = 0, lo = 0;
	u16 id;
	int ret = 0;

	cci_read(gc02m1->regmap, GC02M1_REG_CHIP_ID_HI, &hi, &ret);
	cci_read(gc02m1->regmap, GC02M1_REG_CHIP_ID_LO, &lo, &ret);
	if (ret)
		return dev_err_probe(gc02m1->dev, ret, "failed to read chip id\n");

	id = ((hi & 0xff) << 8) | (lo & 0xff);
	if (id != GC02M1_CHIP_ID)
		return dev_err_probe(gc02m1->dev, -ENODEV,
				     "chip id mismatch: expected 0x%04x, got 0x%04x\n",
				     GC02M1_CHIP_ID, id);

	dev_info(gc02m1->dev, "detected GC02M1 (0x%04x)\n", id);
	return 0;
}

static int gc02m1_init_controls(struct gc02m1 *gc02m1)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &gc02m1->ctrl_handler;
	struct v4l2_ctrl *link_freq, *hblank;
	s64 hb = GC02M1_HTS - GC02M1_WIDTH;
	u32 vts = gc02m1->variant->vts;
	int ret;

	ret = v4l2_fwnode_device_parse(gc02m1->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 8);
	v4l2_ctrl_new_fwnode_properties(hdl, &gc02m1_ctrl_ops, &props);

	link_freq = v4l2_ctrl_new_int_menu(hdl, &gc02m1_ctrl_ops,
					   V4L2_CID_LINK_FREQ,
					   ARRAY_SIZE(gc02m1_link_freqs) - 1,
					   0, gc02m1_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &gc02m1_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  GC02M1_PIXEL_RATE, GC02M1_PIXEL_RATE, 1,
			  GC02M1_PIXEL_RATE);

	hblank = v4l2_ctrl_new_std(hdl, &gc02m1_ctrl_ops,
				   V4L2_CID_HBLANK, hb, hb, 1, hb);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc02m1->vblank = v4l2_ctrl_new_std(hdl, &gc02m1_ctrl_ops,
					   V4L2_CID_VBLANK,
					   vts - GC02M1_HEIGHT,
					   GC02M1_VTS_MAX - GC02M1_HEIGHT,
					   1, vts - GC02M1_HEIGHT);

	gc02m1->exposure = v4l2_ctrl_new_std(hdl, &gc02m1_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC02M1_EXPOSURE_MIN,
					     vts - GC02M1_EXPOSURE_MARGIN,
					     1, 600);

	gc02m1->gain = v4l2_ctrl_new_std(hdl, &gc02m1_ctrl_ops,
					 V4L2_CID_ANALOGUE_GAIN,
					 GC02M1_GAIN_MIN, GC02M1_GAIN_MAX,
					 1, GC02M1_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	gc02m1->sd.ctrl_handler = hdl;
	return 0;
}

static int gc02m1_probe(struct i2c_client *client)
{
	struct gc02m1 *gc02m1;
	unsigned int i;
	int ret;

	gc02m1 = devm_kzalloc(&client->dev, sizeof(*gc02m1), GFP_KERNEL);
	if (!gc02m1)
		return -ENOMEM;

	gc02m1->dev = &client->dev;
	gc02m1->variant = device_get_match_data(gc02m1->dev);
	if (!gc02m1->variant)
		return -ENODEV;

	gc02m1->xclk = devm_v4l2_sensor_clk_get(gc02m1->dev, NULL);
	if (IS_ERR(gc02m1->xclk))
		return dev_err_probe(gc02m1->dev, PTR_ERR(gc02m1->xclk),
				     "failed to get xclk\n");

	if (clk_get_rate(gc02m1->xclk) != gc02m1->variant->xclk_rate)
		return dev_err_probe(gc02m1->dev, -EINVAL,
				     "unsupported xclk rate %lu\n",
				     clk_get_rate(gc02m1->xclk));

	for (i = 0; i < ARRAY_SIZE(gc02m1_supply_names); i++)
		gc02m1->supplies[i].supply = gc02m1_supply_names[i];

	ret = devm_regulator_bulk_get(gc02m1->dev, ARRAY_SIZE(gc02m1_supply_names),
				      gc02m1->supplies);
	if (ret)
		return dev_err_probe(gc02m1->dev, ret, "failed to get regulators\n");

	gc02m1->reset_gpio = devm_gpiod_get_optional(gc02m1->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(gc02m1->reset_gpio))
		return dev_err_probe(gc02m1->dev, PTR_ERR(gc02m1->reset_gpio),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&gc02m1->sd, client, &gc02m1_subdev_ops);

	gc02m1->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(gc02m1->regmap))
		return dev_err_probe(gc02m1->dev, PTR_ERR(gc02m1->regmap),
				     "failed to init cci regmap\n");

	ret = gc02m1_power_on(gc02m1->dev);
	if (ret)
		return ret;

	ret = gc02m1_identify(gc02m1);
	if (ret)
		goto err_power_off;

	ret = gc02m1_init_controls(gc02m1);
	if (ret)
		goto err_power_off;

	gc02m1->sd.internal_ops = &gc02m1_internal_ops;
	gc02m1->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc02m1->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc02m1->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc02m1->sd.entity, 1, &gc02m1->pad);
	if (ret)
		goto err_ctrl;

	gc02m1->sd.state_lock = gc02m1->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&gc02m1->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(gc02m1->dev);
	pm_runtime_enable(gc02m1->dev);

	ret = v4l2_async_register_subdev_sensor(&gc02m1->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(gc02m1->dev);
	return 0;

err_pm:
	pm_runtime_disable(gc02m1->dev);
	pm_runtime_set_suspended(gc02m1->dev);
	v4l2_subdev_cleanup(&gc02m1->sd);
err_entity:
	media_entity_cleanup(&gc02m1->sd.entity);
err_ctrl:
	v4l2_ctrl_handler_free(&gc02m1->ctrl_handler);
err_power_off:
	gc02m1_power_off(gc02m1->dev);
	return ret;
}

static void gc02m1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc02m1 *gc02m1 = to_gc02m1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc02m1->ctrl_handler);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc02m1_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id gc02m1_of_match[] = {
	{ .compatible = "galaxycore,gc02m1", .data = &gc02m1_bayer },
	{ .compatible = "galaxycore,gc02m1b", .data = &gc02m1_mono },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc02m1_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(gc02m1_pm_ops, gc02m1_power_off,
				 gc02m1_power_on, NULL);

static struct i2c_driver gc02m1_i2c_driver = {
	.driver = {
		.name = "gc02m1",
		.of_match_table = gc02m1_of_match,
		.pm = pm_sleep_ptr(&gc02m1_pm_ops),
	},
	.probe = gc02m1_probe,
	.remove = gc02m1_remove,
};
module_i2c_driver(gc02m1_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC02M1 and GC02M1B image sensor driver");
MODULE_LICENSE("GPL");
