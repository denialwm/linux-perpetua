// SPDX-License-Identifier: GPL-2.0
/*
 * GalaxyCore GC2375H 2 megapixel raw sensor
 *
 * Register settings and gain steps from Rockchip's GPL-2.0 sensor
 * driver (Copyright (C) 2020 Rockchip Electronics Co., Ltd.).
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

#define GC2375H_REG_CHIP_ID		CCI_REG16(0xf0)
#define GC2375H_CHIP_ID			0x2375

#define GC2375H_REG_PAGE		CCI_REG8(0xfe)
#define GC2375H_REG_MODE		CCI_REG8(0xef)
#define GC2375H_MODE_STANDBY		0x00
#define GC2375H_MODE_STREAMING		0x90

/* Page 0 */
#define GC2375H_REG_EXPOSURE		CCI_REG16(0x03)
#define GC2375H_REG_VBLANK		CCI_REG16(0x07)
#define GC2375H_REG_GAIN_INDEX		CCI_REG8(0xb6)

#define GC2375H_EXT_CLK			24000000
#define GC2375H_LINK_FREQ		338000000LL
/* one lane, 10 bits per pixel, DDR */
#define GC2375H_PIXEL_RATE		(GC2375H_LINK_FREQ * 2 / 10)

#define GC2375H_WIDTH			1600
#define GC2375H_HEIGHT			1200
#define GC2375H_HTS			2080
#define GC2375H_VTS_DEF			1241
#define GC2375H_VBLANK_MAX		0x1fff
#define GC2375H_EXPOSURE_MIN		4
#define GC2375H_EXPOSURE_MARGIN		4

#define GC2375H_GAIN_MIN		64	/* 1.0x */
#define GC2375H_GAIN_MAX		1023	/* ~16x */
#define GC2375H_GAIN_DEF		192	/* 3x */

static const char * const gc2375h_supply_names[] = {
	"dovdd",
	"avdd",
};

static const s64 gc2375h_link_freqs[] = {
	GC2375H_LINK_FREQ,
};

static const struct cci_reg_sequence gc2375h_init_regs[] = {
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xf8), 0x0c },
	{ CCI_REG8(0xf9), 0x42 },
	{ CCI_REG8(0xfa), 0x88 },
	{ CCI_REG8(0xfc), 0x8e },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x88), 0x03 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x65 },
	{ CCI_REG8(0x05), 0x02 },
	{ CCI_REG8(0x06), 0x5a },
	{ CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x10 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x14 },
	{ CCI_REG8(0x0d), 0x04 },
	{ CCI_REG8(0x0e), 0xb8 },
	{ CCI_REG8(0x0f), 0x06 },
	{ CCI_REG8(0x10), 0x48 },
	{ CCI_REG8(0x17), 0xd4 },
	{ CCI_REG8(0x1c), 0x10 },
	{ CCI_REG8(0x1d), 0x13 },
	{ CCI_REG8(0x20), 0x0b },
	{ CCI_REG8(0x21), 0x6d },
	{ CCI_REG8(0x22), 0x0c },
	{ CCI_REG8(0x25), 0xc1 },
	{ CCI_REG8(0x26), 0x0e },
	{ CCI_REG8(0x27), 0x22 },
	{ CCI_REG8(0x29), 0x5f },
	{ CCI_REG8(0x2b), 0x88 },
	{ CCI_REG8(0x2f), 0x12 },
	{ CCI_REG8(0x38), 0x86 },
	{ CCI_REG8(0x3d), 0x00 },
	{ CCI_REG8(0xcd), 0xa3 },
	{ CCI_REG8(0xce), 0x57 },
	{ CCI_REG8(0xd0), 0x09 },
	{ CCI_REG8(0xd1), 0xca },
	{ CCI_REG8(0xd2), 0x34 },
	{ CCI_REG8(0xd3), 0xbb },
	{ CCI_REG8(0xd8), 0x60 },
	{ CCI_REG8(0xe0), 0x08 },
	{ CCI_REG8(0xe1), 0x1f },
	{ CCI_REG8(0xe4), 0xf8 },
	{ CCI_REG8(0xe5), 0x0c },
	{ CCI_REG8(0xe6), 0x10 },
	{ CCI_REG8(0xe7), 0xcc },
	{ CCI_REG8(0xe8), 0x02 },
	{ CCI_REG8(0xe9), 0x01 },
	{ CCI_REG8(0xea), 0x02 },
	{ CCI_REG8(0xeb), 0x01 },
	{ CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x92), 0x04 },
	{ CCI_REG8(0x94), 0x04 },
	{ CCI_REG8(0x95), 0x04 },
	{ CCI_REG8(0x96), 0xb0 },
	{ CCI_REG8(0x97), 0x06 },
	{ CCI_REG8(0x98), 0x40 },
	{ CCI_REG8(0x18), 0x02 },
	{ CCI_REG8(0x1a), 0x18 },
	{ CCI_REG8(0x28), 0x00 },
	{ CCI_REG8(0x3f), 0x40 },
	{ CCI_REG8(0x40), 0x26 },
	{ CCI_REG8(0x41), 0x00 },
	{ CCI_REG8(0x43), 0x03 },
	{ CCI_REG8(0x4a), 0x00 },
	{ CCI_REG8(0x4e), 0x00 },
	{ CCI_REG8(0x4f), 0x3c },
	{ CCI_REG8(0x66), 0x00 },
	{ CCI_REG8(0x67), 0x03 },
	{ CCI_REG8(0x68), 0x00 },
	{ CCI_REG8(0xb0), 0x58 },
	{ CCI_REG8(0xb1), 0x01 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb6), 0x00 },
	{ CCI_REG8(0xef), 0x00 },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x03 },
	{ CCI_REG8(0x02), 0x33 },
	{ CCI_REG8(0x03), 0x90 },
	{ CCI_REG8(0x04), 0x04 },
	{ CCI_REG8(0x05), 0x00 },
	{ CCI_REG8(0x06), 0x80 },
	{ CCI_REG8(0x11), 0x2b },
	{ CCI_REG8(0x12), 0xd0 },
	{ CCI_REG8(0x13), 0x07 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0x21), 0x08 },
	{ CCI_REG8(0x22), 0x05 },
	{ CCI_REG8(0x23), 0x13 },
	{ CCI_REG8(0x24), 0x02 },
	{ CCI_REG8(0x25), 0x13 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x08 },
	{ CCI_REG8(0x2b), 0x08 },
	{ CCI_REG8(0xfe), 0x00 },
};

/* Analog gain steps: threshold in 1/64 units, then registers 0x20/0x22/0x26 */
static const struct {
	u16 gain;
	u8 r20, r22, r26;
} gc2375h_gain_steps[] = {
	{   64, 0x0b, 0x0c, 0x0e },
	{   88, 0x0c, 0x0e, 0x0e },
	{  122, 0x0c, 0x0e, 0x0e },
	{  168, 0x0c, 0x0e, 0x0e },
	{  239, 0x0c, 0x0e, 0x0e },
	{  330, 0x0e, 0x0e, 0x0e },
	{  470, 0x0c, 0x0c, 0x0e },
	{  725, 0x0e, 0x0e, 0x0e },
	{ 1038, 0x0c, 0x0e, 0x0e },
};

struct gc2375h {
	struct device *dev;
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *powerdown_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc2375h_supply_names)];
	struct regulator *dvdd;

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
};

static inline struct gc2375h *to_gc2375h(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc2375h, sd);
}

static int gc2375h_set_gain(struct gc2375h *sensor, u32 gain)
{
	unsigned int i;
	u32 pregain;
	int ret = 0;

	for (i = ARRAY_SIZE(gc2375h_gain_steps) - 1; i > 0; i--)
		if (gain >= gc2375h_gain_steps[i].gain)
			break;

	/* The remainder goes to the 6.6 fixed point pre-gain */
	pregain = 64 * gain / gc2375h_gain_steps[i].gain;

	cci_write(sensor->regmap, GC2375H_REG_PAGE, 0x00, &ret);
	cci_write(sensor->regmap, CCI_REG8(0x20), gc2375h_gain_steps[i].r20, &ret);
	cci_write(sensor->regmap, CCI_REG8(0x22), gc2375h_gain_steps[i].r22, &ret);
	cci_write(sensor->regmap, CCI_REG8(0x26), gc2375h_gain_steps[i].r26, &ret);
	cci_write(sensor->regmap, GC2375H_REG_GAIN_INDEX, i, &ret);
	cci_write(sensor->regmap, CCI_REG8(0xb1), pregain >> 6, &ret);
	cci_write(sensor->regmap, CCI_REG8(0xb2), (pregain << 2) & 0xfc, &ret);

	return ret;
}

static int gc2375h_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc2375h *sensor = container_of(ctrl->handler, struct gc2375h, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = GC2375H_HEIGHT + ctrl->val - GC2375H_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure, sensor->exposure->minimum,
					 max, 1, min(sensor->exposure->default_value, max));
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, GC2375H_REG_PAGE, 0x00, &ret);
		cci_write(sensor->regmap, GC2375H_REG_EXPOSURE, ctrl->val & 0x3fff, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc2375h_set_gain(sensor, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, GC2375H_REG_PAGE, 0x00, &ret);
		cci_write(sensor->regmap, GC2375H_REG_VBLANK, ctrl->val & 0x1fff, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc2375h_ctrl_ops = {
	.s_ctrl = gc2375h_set_ctrl,
};

static int gc2375h_init_ctrls(struct gc2375h *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int vblank_def = GC2375H_VTS_DEF - GC2375H_HEIGHT;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 8);

	ctrl = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				      gc2375h_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC2375H_PIXEL_RATE,
			  GC2375H_PIXEL_RATE, 1, GC2375H_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
				 GC2375H_HTS - GC2375H_WIDTH,
				 GC2375H_HTS - GC2375H_WIDTH, 1,
				 GC2375H_HTS - GC2375H_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &gc2375h_ctrl_ops, V4L2_CID_VBLANK, vblank_def,
			  GC2375H_VBLANK_MAX, 1, vblank_def);

	sensor->exposure = v4l2_ctrl_new_std(hdl, &gc2375h_ctrl_ops,
					     V4L2_CID_EXPOSURE, GC2375H_EXPOSURE_MIN,
					     GC2375H_VTS_DEF - GC2375H_EXPOSURE_MARGIN,
					     1, GC2375H_VTS_DEF - GC2375H_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc2375h_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC2375H_GAIN_MIN, GC2375H_GAIN_MAX, 1, GC2375H_GAIN_DEF);

	v4l2_ctrl_new_fwnode_properties(hdl, &gc2375h_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

static void gc2375h_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC2375H_WIDTH;
	fmt->height = GC2375H_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc2375h_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	gc2375h_fill_format(v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static int gc2375h_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;

	return 0;
}

static int gc2375h_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;

	fse->min_width = fse->max_width = GC2375H_WIDTH;
	fse->min_height = fse->max_height = GC2375H_HEIGHT;

	return 0;
}

static int gc2375h_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	/* A single mode */
	gc2375h_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int gc2375h_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC2375H_WIDTH;
		sel->r.height = GC2375H_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int gc2375h_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc2375h *sensor = to_gc2375h(sd);
	u64 id;
	int ret;
	int attempt;

	for (attempt = 0; attempt < 2; attempt++) {
		ret = pm_runtime_resume_and_get(sensor->dev);
		if (ret)
			return ret;

		/* Verify the chip actually responded before streaming */
		ret = cci_read(sensor->regmap, GC2375H_REG_CHIP_ID, &id, NULL);
		if (!ret && id == GC2375H_CHIP_ID)
			break;

		dev_warn(sensor->dev, "chip id %#llx, expected %#x (attempt %d)\n",
			 id, GC2375H_CHIP_ID, attempt + 1);
		pm_runtime_put_sync(sensor->dev);

		if (attempt == 1) {
			dev_err(sensor->dev, "chip id mismatch after retry, giving up\n");
			return ret ?: -ENODEV;
		}
		/* Power-cycle once and retry */
	}

	ret = cci_multi_reg_write(sensor->regmap, gc2375h_init_regs,
				  ARRAY_SIZE(gc2375h_init_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_put;

	cci_write(sensor->regmap, GC2375H_REG_PAGE, 0x00, &ret);
	cci_write(sensor->regmap, GC2375H_REG_MODE, GC2375H_MODE_STREAMING, &ret);
	cci_write(sensor->regmap, GC2375H_REG_PAGE, 0x00, &ret);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_sync(sensor->dev);
	return ret;
}

static int gc2375h_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct gc2375h *sensor = to_gc2375h(sd);
	int ret = 0;

	cci_write(sensor->regmap, GC2375H_REG_PAGE, 0x00, &ret);
	cci_write(sensor->regmap, GC2375H_REG_MODE, GC2375H_MODE_STANDBY, &ret);
	pm_runtime_put_sync(sensor->dev);

	return ret;
}

static const struct v4l2_subdev_video_ops gc2375h_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc2375h_pad_ops = {
	.enum_mbus_code = gc2375h_enum_mbus_code,
	.enum_frame_size = gc2375h_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc2375h_set_fmt,
	.get_selection = gc2375h_get_selection,
	.enable_streams = gc2375h_enable_streams,
	.disable_streams = gc2375h_disable_streams,
};

static const struct v4l2_subdev_ops gc2375h_subdev_ops = {
	.video = &gc2375h_video_ops,
	.pad = &gc2375h_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc2375h_internal_ops = {
	.init_state = gc2375h_init_state,
};

static int gc2375h_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc2375h *sensor = to_gc2375h(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->powerdown_gpio, 1);
	gpiod_set_value_cansleep(sensor->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	if (ret)
		return ret;

	if (sensor->dvdd) {
		ret = regulator_enable(sensor->dvdd);
		if (ret)
			goto disable_supplies;
	}

	ret = clk_prepare_enable(sensor->clk);
	if (ret)
		goto disable_dvdd;

	/* Let supplies and MCLK settle before releasing powerdown */
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(sensor->powerdown_gpio, 0);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	/* 8192 MCLK cycles before the first register access */
	usleep_range(5000, 6000);

	return 0;

disable_dvdd:
	if (sensor->dvdd)
		regulator_disable(sensor->dvdd);
disable_supplies:
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	return ret;
}

static int gc2375h_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc2375h *sensor = to_gc2375h(sd);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	gpiod_set_value_cansleep(sensor->powerdown_gpio, 1);
	clk_disable_unprepare(sensor->clk);
	if (sensor->dvdd)
		regulator_disable(sensor->dvdd);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);

	return 0;
}

static int gc2375h_check_endpoint(struct gc2375h *sensor)
{
	struct v4l2_fwnode_endpoint bus_cfg = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!ep)
		return dev_err_probe(sensor->dev, -EPROBE_DEFER, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 1)
		ret = dev_err_probe(sensor->dev, -EINVAL, "only one data lane is supported\n");

	v4l2_fwnode_endpoint_free(&bus_cfg);

	return ret;
}

static int gc2375h_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc2375h *sensor;
	unsigned int i;
	u64 id;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;

	ret = gc2375h_check_endpoint(sensor);
	if (ret)
		return ret;

	sensor->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(dev, PTR_ERR(sensor->clk), "no clock\n");
	if (clk_get_rate(sensor->clk) != GC2375H_EXT_CLK)
		dev_warn(dev, "settings are for a %d Hz clock, not %lu\n",
			 GC2375H_EXT_CLK, clk_get_rate(sensor->clk));

	sensor->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return PTR_ERR(sensor->reset_gpio);

	sensor->powerdown_gpio = devm_gpiod_get_optional(dev, "powerdown", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->powerdown_gpio))
		return PTR_ERR(sensor->powerdown_gpio);

	for (i = 0; i < ARRAY_SIZE(gc2375h_supply_names); i++)
		sensor->supplies[i].supply = gc2375h_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies), sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->dvdd = devm_regulator_get_optional(dev, "dvdd");
	if (IS_ERR(sensor->dvdd)) {
		ret = PTR_ERR(sensor->dvdd);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "failed to get dvdd regulator\n");
		sensor->dvdd = NULL;
	}

	sensor->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc2375h_subdev_ops);
	sensor->sd.internal_ops = &gc2375h_internal_ops;

	ret = gc2375h_power_on(dev);
	if (ret)
		return ret;

	ret = cci_read(sensor->regmap, GC2375H_REG_CHIP_ID, &id, NULL);
	if (ret || id != GC2375H_CHIP_ID) {
		ret = dev_err_probe(dev, ret ?: -ENODEV, "chip id %#llx, expected %#x\n",
				    id, GC2375H_CHIP_ID);
		goto err_power_off;
	}

	ret = gc2375h_init_ctrls(sensor);
	if (ret)
		goto err_power_off;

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
	gc2375h_power_off(dev);
	return ret;
}

static void gc2375h_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc2375h *sensor = to_gc2375h(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev)) {
		gc2375h_power_off(&client->dev);
		pm_runtime_set_suspended(&client->dev);
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc2375h_pm_ops, gc2375h_power_off,
				 gc2375h_power_on, NULL);

static const struct of_device_id gc2375h_of_match[] = {
	{ .compatible = "galaxycore,gc2375h" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc2375h_of_match);

static struct i2c_driver gc2375h_driver = {
	.driver = {
		.name = "gc2375h",
		.of_match_table = gc2375h_of_match,
		.pm = pm_ptr(&gc2375h_pm_ops),
	},
	.probe = gc2375h_probe,
	.remove = gc2375h_remove,
};
module_i2c_driver(gc2375h_driver);

MODULE_DESCRIPTION("GalaxyCore GC2375H camera sensor driver");
MODULE_LICENSE("GPL");
