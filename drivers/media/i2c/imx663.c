// SPDX-License-Identifier: GPL-2.0-only
// Xperia 1 V IMX663, fixed RAW10 capture for Braun.
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>
#include <media/v4l2-async.h>

#include "imx-pdx234.h"

struct supply {
	const char *name;
	int uv;
};
static const struct supply rails[] = {
	{ "vio", 1800000 },
	{ "vana", 2800000 },
	{ "vdig", 1050000 },
};

#define MODE_NAME "sony/pdx234/imx663.bin"
#define MODE_WRITES 111
#define MODE_CHECKS 21

static const u8 mode_hash[SHA256_DIGEST_SIZE] = {
	0x2f, 0x95, 0x84, 0x57, 0xc5, 0x59, 0x37, 0x9f, 0xea, 0x2d, 0x0c,
	0x02, 0xbb, 0x7a, 0x28, 0x6b, 0x45, 0x1b, 0x12, 0xc4, 0xa1, 0xfb,
	0x0b, 0x42, 0x70, 0x95, 0x48, 0xba, 0x33, 0x74, 0x28, 0x57,
};
MODULE_FIRMWARE(MODE_NAME);

static int check_byte(struct i2c_client *client, u16 addr, u8 expect)
{
	u8 pointer[] = { addr >> 8, addr & 0xff }, data = 0;
	struct i2c_msg msg[] = {
		{ .addr = client->addr, .len = 2, .buf = pointer },
		{ .addr = client->addr,
		  .flags = I2C_M_RD,
		  .len = 1,
		  .buf = &data },
	};
	int ret = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));

	if (ret == 2 && data == expect)
		return 0;
	dev_dbg(&client->dev,
		"imx663: check 0x%04x ret=%d got=%02x expected=%02x\n", addr,
		ret, data, expect);
	return ret < 0 ? ret : -EIO;
}

static int verify_mode(struct i2c_client *client, const u8 *mode)
{
	int i, ret;

	ret = check_byte(client, 0x0100, 0);
	if (ret)
		return ret;
	for (i = 0; i < MODE_WRITES; i++, mode += 3) {
		u16 addr = get_unaligned_be16(mode);

		if (addr <= 0x0100 || addr == 0x0103 || addr == 0x0104 ||
		    addr == 0x0601)
			return -EINVAL;
		ret = i2c_master_send(client, mode, 3);
		if (ret != 3) {
			dev_dbg(&client->dev,
				"imx663: standby reg=0x%04x ret=%d\n", addr,
				ret);
			return ret < 0 ? ret : -EIO;
		}
	}
	for (i = 0; i < MODE_CHECKS; i++, mode += 3) {
		ret = check_byte(client, get_unaligned_be16(mode), mode[2]);
		if (ret)
			return ret;
	}
	ret = check_byte(client, 0x0100, 0);
	if (!ret)
		dev_dbg(&client->dev,
			"imx663: standby 4032x3024 RAW10 checked=%d stream=0\n",
			MODE_CHECKS);
	return ret;
}

struct imx663 {
	struct pinctrl *pins;
	struct pinctrl_state *idle, *stream;
	const u8 *mode;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct media_pad pad;
	struct i2c_client *client;
	struct regulator *reg[ARRAY_SIZE(rails)];
	struct gpio_desc *reset;
	struct clk *clk;
	struct mutex lock;
	struct delayed_work watchdog;
	int powered;
	bool clock_on;
	bool cci_held;
	bool active;
	bool failed;
	u16 lines, gain;
	unsigned int gain_updates;
	unsigned int updates;
	unsigned int frames;
	unsigned long last_frame;
};

static const s64 freq[] = { 900000000 };
static const struct v4l2_mbus_framefmt native = {
	.width = 4032,
	.height = 3024,
	.field = V4L2_FIELD_NONE,
	.code = MEDIA_BUS_FMT_SRGGB10_1X10,
	.colorspace = V4L2_COLORSPACE_RAW,
};

static int write_byte(struct imx663 *cam, u16 addr, u8 val)
{
	u8 data[] = { addr >> 8, (u8)addr, val };
	int ret = i2c_master_send(cam->client, data, sizeof(data));

	return ret == sizeof(data) ? 0 : ret < 0 ? ret : -EIO;
}

#define PDX234_HBLANK (5528 - 4032)
#define PDX234_VBLANK (4340 - 3024)

static int encode_exposure(unsigned char data[6], unsigned int lines,
			   unsigned int gain)
{
	unsigned int code;

	if (lines < 16 || lines > 4244 || gain < 256 || gain > 2048)
		return -ERANGE;
	code = 1024 * (gain - 256) / gain;
	data[0] = 0x02;
	data[1] = 0x02;
	data[2] = lines >> 8;
	data[3] = lines & 0xff;
	data[4] = code >> 8;
	data[5] = code & 0xff;
	return 0;
}

static int integration(struct imx663 *cam, u16 lines, u16 gain)
{
	u8 data[6];
	int ret;

	ret = encode_exposure(data, lines, gain);
	if (ret)
		return ret;
	ret = i2c_master_send(cam->client, data, sizeof(data));
	if (ret != sizeof(data))
		return ret < 0 ? ret : -EIO;
	if (gain != cam->gain)
		cam->gain_updates++;
	cam->updates++;
	return 0;
}

static int control(struct v4l2_ctrl *ctrl)
{
	struct imx663 *cam = container_of(ctrl->handler, struct imx663, ctrls);
	int ret = 0;

	u16 lines, gain;

	if (ctrl->id != V4L2_CID_EXPOSURE && ctrl->id != V4L2_CID_ANALOGUE_GAIN)
		return -EINVAL;
	mutex_lock(&cam->lock);
	lines = ctrl->id == V4L2_CID_EXPOSURE ? ctrl->val : cam->lines;
	gain = ctrl->id == V4L2_CID_ANALOGUE_GAIN ? ctrl->val : cam->gain;
	if (cam->failed)
		ret = -EIO;
	else if (cam->active)
		ret = integration(cam, lines, gain);
	if (!ret) {
		cam->lines = lines;
		cam->gain = gain;
	}
	mutex_unlock(&cam->lock);
	return ret;
}

static const struct v4l2_ctrl_ops controls = { .s_ctrl = control };

/* Private kernel subdevice notification from camss-video.c, not an ioctl. */
#define PDX234_FRAME_READ 0x2340563
static long command(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct imx663 *cam = container_of(sd, struct imx663, sd);

	if (cmd != PDX234_FRAME_READ)
		return -ENOIOCTLCMD;
	mutex_lock(&cam->lock);
	if (cam->active) {
		cam->frames++;
		cam->last_frame = jiffies;
	}
	mutex_unlock(&cam->lock);
	return 0;
}

static const struct v4l2_subdev_core_ops core_ops = { .command = command };

static int stop_sensor(struct imx663 *cam)
{
	int err = 0;

	if (cam->active) {
		err = write_byte(cam, 0x0100, 0);
		if (!err)
			err = write_byte(cam, 0x0138, 0);
		msleep(40);
		dev_dbg(&cam->client->dev,
			"imx663: dequeued=%u exposure_updates=%u gain_updates=%u\n",
			cam->frames, cam->updates, cam->gain_updates);
		cam->active = false;
	}
	/*
	 * Return our runtime reference before CAMSS drops TITAN_TOP.
	 * Do not leave the one-second CCI autosuspend timer pending.
	 */
	if (cam->cci_held) {
		struct device *cci = cam->client->adapter->dev.parent;
		int rc = pm_runtime_put_sync_suspend(cci);

		cam->cci_held = false;
		dev_dbg(&cam->client->dev,
			"imx663: cci released=%d suspended=%d\n", rc,
			pm_runtime_suspended(cci));
	}
	gpiod_set_value_cansleep(cam->reset, 1);
	usleep_range(1000, 1300);
	if (cam->clock_on) {
		clk_disable_unprepare(cam->clk);
		cam->clock_on = false;
	}
	while (cam->powered) {
		struct regulator *r;

		r = cam->reg[--cam->powered];
		if (regulator_disable(r) || regulator_is_enabled(r) != 0)
			err = -EIO;
		usleep_range(1000, 1300);
	}
	if (pinctrl_select_state(cam->pins, cam->idle))
		err = -EIO;
	if (gpiod_get_value_cansleep(cam->reset) != 1)
		err = -EIO;
	if (err)
		cam->failed = true;
	dev_dbg(&cam->client->dev, "imx663: shutdown=%d\n", err);
	return err;
}

static void expire(struct work_struct *work)
{
	struct imx663 *cam =
		container_of(to_delayed_work(work), struct imx663, watchdog);

	mutex_lock(&cam->lock);
	if (cam->active) {
		unsigned long deadline =
			cam->last_frame + msecs_to_jiffies(15500);
		unsigned long now = jiffies;

		if (time_before(now, deadline)) {
			schedule_delayed_work(&cam->watchdog, deadline - now);
			mutex_unlock(&cam->lock);
			return;
		}
		dev_err(&cam->client->dev, "imx663: deadline expired\n");
		cam->failed = true;
		stop_sensor(cam);
	}
	mutex_unlock(&cam->lock);
}

static int start_sensor(struct imx663 *cam)
{
	struct i2c_client *client = cam->client;
	u8 id[2] = {}, addr[] = { 0, 0x16 };
	struct i2c_msg msg[] = {
		{ .addr = client->addr, .len = 2, .buf = addr },
		{ .addr = client->addr, .len = 2, .flags = I2C_M_RD, .buf = id },
	};
	int i, ret;

	if (cam->failed || cam->powered ||
	    gpiod_get_value_cansleep(cam->reset) != 1)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		int level = regulator_is_enabled(cam->reg[i]);

		if ((level && !(level == -EINVAL && i != 0)) ||
		    regulator_is_supported_voltage(cam->reg[i], rails[i].uv,
						   rails[i].uv) != 1)
			return -EBUSY;
	}
	ret = pinctrl_select_state(cam->pins, cam->stream);
	if (ret)
		return ret;
	usleep_range(10000, 10500);
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		ret = regulator_set_voltage(cam->reg[i], rails[i].uv,
					    rails[i].uv);
		if (ret)
			return ret;
		ret = regulator_enable(cam->reg[i]);
		if (ret)
			return ret;
		cam->powered++;
		if (regulator_get_voltage(cam->reg[i]) != rails[i].uv ||
		    regulator_is_enabled(cam->reg[i]) != 1)
			return -ERANGE;
	}
	ret = clk_set_rate(cam->clk, 24000000);
	if (ret)
		return ret;
	ret = clk_prepare_enable(cam->clk);
	if (ret)
		return ret;
	cam->clock_on = true;
	if (clk_get_rate(cam->clk) != 24000000)
		return -ERANGE;
	usleep_range(5, 15);
	gpiod_set_value_cansleep(cam->reset, 0);
	usleep_range(3000, 3500);
	if (gpiod_get_value_cansleep(cam->reset) != 0)
		return -EIO;
	/*
	 * Use the CCI controller bound to this adapter, never a bus number.
	 * Retain its clocks across gaps in auto-exposure updates.
	 */
	if (!client->adapter->dev.parent ||
	    !of_device_is_compatible(client->adapter->dev.parent->of_node,
				     "qcom,sm8550-cci"))
		return -ENODEV;
	ret = pm_runtime_resume_and_get(client->adapter->dev.parent);
	if (ret < 0)
		return ret;
	cam->cci_held = true;
	ret = i2c_transfer(client->adapter, msg, 2);
	dev_dbg(&client->dev, "imx663: id=0x%02x%02x read=%d\n", id[0], id[1],
		ret);
	if (ret != 2 || id[0] != 0x06 || id[1] != 0x63)
		return ret < 0 ? ret : -ENODEV;
	ret = verify_mode(client, cam->mode);
	if (ret)
		return ret;
	ret = check_byte(client, 0x0601, 0);
	if (ret)
		return ret;
	cam->frames = 0;
	cam->updates = 0;
	cam->gain_updates = 0;
	{
		ret = integration(cam, cam->lines, cam->gain);
		if (ret)
			return ret;
	}
	cam->last_frame = jiffies;
	cam->active = true;
	ret = write_byte(cam, 0x0100, 1);
	if (!ret)
		ret = write_byte(cam, 0x0138, 1);
	if (!ret)
		ret = check_byte(client, 0x0100, 1);
	if (!ret) {
		schedule_delayed_work(&cam->watchdog, msecs_to_jiffies(15500));
		dev_dbg(&client->dev, "imx663: stream=1 RAW10 mode\n");
	}
	return ret;
}

static int set_stream(struct v4l2_subdev *sd, int on)
{
	struct imx663 *cam = container_of(sd, struct imx663, sd);
	int ret = 0;

	if (!on)
		cancel_delayed_work_sync(&cam->watchdog);
	mutex_lock(&cam->lock);
	if (on && !cam->active) {
		ret = start_sensor(cam);
		if (ret) {
			dev_err(&cam->client->dev, "imx663: start error=%d\n",
				ret);
			cam->failed = true;
			stop_sensor(cam);
		}
	} else if (!on && cam->active) {
		ret = stop_sensor(cam);
	}
	mutex_unlock(&cam->lock);
	return ret;
}

static int format(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		  struct v4l2_subdev_format *fmt)
{
	if (fmt->pad || fmt->stream)
		return -EINVAL;
	fmt->format = native;
	return 0;
}

static int code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		struct v4l2_subdev_mbus_code_enum *c)
{
	if (c->pad || c->index || c->stream)
		return -EINVAL;
	c->code = native.code;
	return 0;
}

static int size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
		struct v4l2_subdev_frame_size_enum *s)
{
	if (s->pad || s->index || s->stream || s->code != native.code)
		return -EINVAL;
	s->min_width = s->max_width = native.width;
	s->min_height = s->max_height = native.height;
	return 0;
}

static const struct v4l2_subdev_video_ops video_ops = { .s_stream =
								set_stream };
static const struct v4l2_subdev_pad_ops pad_ops = {
	.get_fmt = format,
	.set_fmt = format,
	.enum_mbus_code = code,
	.enum_frame_size = size,
};
static const struct v4l2_subdev_ops ops = {
	.core = &core_ops,
	.video = &video_ops,
	.pad = &pad_ops,
};
static const struct media_entity_operations entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx663 *cam;
	struct v4l2_ctrl *link;
	struct v4l2_subdev *sd;
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	int i, ret;

	if (client->addr != 0x10)
		return -ENODEV;
	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus);
	fwnode_handle_put(ep);
	if (ret)
		return ret;
	if (bus.bus.mipi_csi2.num_data_lanes != 4 ||
	    bus.nr_of_link_frequencies != 1 ||
	    bus.link_frequencies[0] != freq[0])
		ret = -EINVAL;
	v4l2_fwnode_endpoint_free(&bus);
	if (ret)
		return ret;
	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	ret = pdx234_load_mode(dev, MODE_NAME, mode_hash, 396, &cam->mode);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot load " MODE_NAME "\n");
	cam->client = client;
	cam->clk = devm_clk_get(dev, "xclk");
	if (IS_ERR(cam->clk))
		return PTR_ERR(cam->clk);
	cam->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cam->reset))
		return PTR_ERR(cam->reset);
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		cam->reg[i] = devm_regulator_get_optional(dev, rails[i].name);
		if (IS_ERR(cam->reg[i]))
			return PTR_ERR(cam->reg[i]);
	}
	cam->pins = devm_pinctrl_get(dev);
	if (IS_ERR(cam->pins))
		return PTR_ERR(cam->pins);
	cam->stream = pinctrl_lookup_state(cam->pins, "stream");
	cam->idle = pinctrl_lookup_state(cam->pins, "default");
	if (IS_ERR(cam->stream) || IS_ERR(cam->idle))
		return -EINVAL;
	mutex_init(&cam->lock);
	INIT_DELAYED_WORK(&cam->watchdog, expire);
	sd = &cam->sd;
	v4l2_i2c_subdev_init(sd, client, &ops);
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sd->entity.ops = &entity_ops;
	cam->pad.flags = MEDIA_PAD_FL_SOURCE;
	v4l2_ctrl_handler_init(&cam->ctrls, 8);
	link = v4l2_ctrl_new_int_menu(&cam->ctrls, NULL, V4L2_CID_LINK_FREQ, 0,
				      0, freq);
	if (link)
		link->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_PIXEL_RATE, 720000000,
			  720000000, 1, 720000000);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_HBLANK, PDX234_HBLANK,
			  PDX234_HBLANK, 1, PDX234_HBLANK);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_VBLANK, PDX234_VBLANK,
			  PDX234_VBLANK, 1, PDX234_VBLANK);
	cam->lines = 4244;
	cam->gain = 256;
	v4l2_ctrl_new_std(&cam->ctrls, &controls, V4L2_CID_ANALOGUE_GAIN, 256,
			  2048, 1, 256);
	v4l2_ctrl_new_std(&cam->ctrls, &controls, V4L2_CID_EXPOSURE, 16, 4244,
			  1, 4244);
	v4l2_ctrl_new_std_menu(&cam->ctrls, NULL, V4L2_CID_CAMERA_ORIENTATION,
			       V4L2_CAMERA_ORIENTATION_EXTERNAL, 0,
			       V4L2_CAMERA_ORIENTATION_FRONT);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_CAMERA_SENSOR_ROTATION,
			  270, 270, 1, 270);
	ret = cam->ctrls.error;
	if (ret)
		goto clean;
	sd->ctrl_handler = &cam->ctrls;
	ret = media_entity_pads_init(&sd->entity, 1, &cam->pad);
	if (ret)
		goto clean;
	ret = v4l2_async_register_subdev_sensor(sd);
	if (!ret)
		return 0;
	media_entity_cleanup(&sd->entity);
clean:
	v4l2_ctrl_handler_free(&cam->ctrls);
	return dev_err_probe(dev, ret, "imx663: registration failed\n");
}

static void detach(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	set_stream(sd, 0);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static const struct of_device_id matches[] = { { .compatible =
							 "sony,pdx234-imx663" },
					       {} };
MODULE_DEVICE_TABLE(of, matches);

static struct i2c_driver imx663_drv = {
	.driver = { .name = "imx663",
		    .of_match_table = matches,
		    .suppress_bind_attrs = true,
		    .probe_type = PROBE_FORCE_SYNCHRONOUS },
	.probe = probe,
	.remove = detach,
};
module_i2c_driver(imx663_drv);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("PDX234 IMX663 Braun RAW10 sensor");
