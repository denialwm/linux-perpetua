// SPDX-License-Identifier: GPL-2.0-only
// Xperia 1 V IMX563, fixed RAW10 capture for Braun.
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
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
	{"vio", 1800000}, {"vana", 2800000}, {"vana2", 1800000},
	{"vdig", 1100000}, {"vaf", 2800000},
};

#define MODE_NAME "sony/pdx234/imx563.bin"
#define MODE_WRITES 90
#define MODE_CHECKS 20

static const u8 mode_hash[SHA256_DIGEST_SIZE] = {
	0xf7, 0x91, 0x18, 0xa6, 0x8a, 0xab, 0xe5, 0x90,
	0x89, 0x3f, 0x30, 0xb9, 0xa6, 0xd7, 0x31, 0x4a,
	0x94, 0xf1, 0x69, 0x11, 0xd3, 0x30, 0x75, 0x22,
	0x61, 0x55, 0x64, 0x8b, 0xa8, 0x62, 0x8b, 0x24,
};
MODULE_FIRMWARE(MODE_NAME);

static int check_byte(struct i2c_client *client, u16 addr, u8 expect)
{
	u8 pointer[] = {addr >> 8, addr & 0xff}, data = 0;
	struct i2c_msg msg[] = {
		{.addr = client->addr, .len = 2, .buf = pointer},
		{.addr = client->addr, .flags = I2C_M_RD, .len = 1, .buf = &data},
	};
	int ret = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));

	if (ret == 2 && data == expect)
		return 0;
	dev_dbg(&client->dev, "imx563: check 0x%04x ret=%d got=%02x expected=%02x\n",
		   addr, ret, data, expect);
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
		    addr == 0x0601 || addr >= 0xc000)
			return -EINVAL;
		ret = i2c_master_send(client, mode, 3);
		if (ret != 3) {
			dev_dbg(&client->dev, "imx563: standby reg=0x%04x ret=%d\n", addr, ret);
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
		ret = check_byte(client, 0x3240, 1);
	if (!ret)
		dev_dbg(&client->dev, "imx563: standby 4032x3024 RAW10 checked=%d stream=0\n",
			   MODE_CHECKS);
	return ret;
}

/* SEM12BC9 on pdx234. 10-bit protocol, not an actuator part-number claim.
 * Avoid the ends of the electrical range until per-module data are available.
 * All callers hold the sensor mutex and keep CCI, VIO and VAF enabled.
 */
#define VCM_MIN 256
#define VCM_MAX 768
#define VCM_START 512
#define VCM_STEP 32

struct pdx_vcm {
	struct i2c_client *client;
	unsigned int target, sent, moves;
	bool engaged, standby;
};

static int vcm_send(struct pdx_vcm *v, const u8 *data, int n)
{
	int ret = i2c_master_send(v->client, data, n);

	return ret == n ? 0 : ret < 0 ? ret : -EIO;
}

static int vcm_mode(struct pdx_vcm *v, u8 mode)
{
	u8 msg[] = {2, mode};

	return vcm_send(v, msg, sizeof(msg));
}

static int vcm_position(struct pdx_vcm *v, unsigned int pos)
{
	u8 msg[] = {0, pos >> 2, (pos & 3) << 6};
	int ret;

	if (pos < VCM_MIN || pos > VCM_MAX)
		return -ERANGE;
	ret = vcm_send(v, msg, sizeof(msg));
	if (!ret)
		v->sent = pos;
	return ret;
}

static int vcm_move(struct pdx_vcm *v, unsigned int goal)
{
	int ret;

	if (!v->engaged)
		return -EPIPE;
	if (goal < VCM_MIN || goal > VCM_MAX)
		return -ERANGE;
	while (v->sent != goal) {
		unsigned int next = goal;

		if (goal > v->sent + VCM_STEP)
			next = v->sent + VCM_STEP;
		else if (v->sent > goal + VCM_STEP)
			next = v->sent - VCM_STEP;
		ret = vcm_position(v, next);
		if (ret)
			return ret;
		usleep_range(1000, 1300);
	}
	return 0;
}

static int vcm_start(struct pdx_vcm *v)
{
	int ret;

	v->moves = 0;
	usleep_range(10000, 10500);
	ret = vcm_mode(v, 0x40);
	if (ret)
		return ret;
	v->standby = true;
	usleep_range(1000, 1300);
	/* Preload a bounded, left-aligned value before enabling the servo. */
	ret = vcm_position(v, VCM_START);
	if (ret)
		return ret;
	ret = vcm_mode(v, 0);
	if (ret)
		return ret;
	usleep_range(1000, 1300);
	v->engaged = true;
	ret = vcm_position(v, VCM_START);
	if (ret)
		return ret;
	usleep_range(1000, 1300);
	return vcm_move(v, v->target);
}

static int vcm_stop(struct pdx_vcm *v)
{
	int ret;

	if (!v->standby)
		return 0;
	v->engaged = false;
	v->standby = false;
	ret = vcm_mode(v, 0x40);
	if (ret)
		return ret;
	usleep_range(1000, 1300);
	return vcm_mode(v, 0x20);
}

struct imx563 {
	struct pdx_vcm vcm;
	const u8 *mode;
	struct v4l2_subdev lens;
	struct v4l2_ctrl_handler lens_ctrls;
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

/* No lens open/close power sequence. Sensor STREAMON/OFF owns both supplies. */
static int lens_control(struct v4l2_ctrl *ctrl)
{
	struct imx563 *cam = container_of(ctrl->handler, struct imx563, lens_ctrls);
	struct pdx_vcm *v = &cam->vcm;
	int ret;

	lockdep_assert_held(&cam->lock);
	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;
	if (!cam->active || !cam->cci_held || !v->engaged || cam->failed)
		return -EPIPE;
	ret = vcm_move(v, ctrl->val);
	if (ret) {
		dev_err(&cam->client->dev, "imx563: focus error=%d\n", ret);
		v->engaged = false;
		return ret;
	}
	v->target = ctrl->val;
	v->moves++;
	if (v->moves == 1 || !(v->moves % 10))
		dev_info(&cam->client->dev, "imx563: focus moves=%u command=%u\n",
			 v->moves, v->sent);
	return 0;
}

static const struct v4l2_ctrl_ops focus_ops = { .s_ctrl = lens_control };
static const struct v4l2_subdev_ops lens_ops = { };

static int lens_register(struct v4l2_subdev *sd)
{
	struct imx563 *cam = container_of(sd, struct imx563, sd);
	struct v4l2_subdev *lens = &cam->lens;
	struct media_link *link;
	int ret;

	ret = v4l2_device_register_subdev(sd->v4l2_dev, lens);
	if (ret)
		return ret;
	link = media_create_ancillary_link(&sd->entity, &lens->entity);
	if (IS_ERR(link)) {
		v4l2_device_unregister_subdev(lens);
		return PTR_ERR(link);
	}
	return 0;
}

static void lens_unregister(struct v4l2_subdev *sd)
{
	struct imx563 *cam = container_of(sd, struct imx563, sd);

	v4l2_device_unregister_subdev(&cam->lens);
}

static const struct v4l2_subdev_internal_ops sensor_internal_ops = {
	.registered = lens_register,
	.unregistered = lens_unregister,
};

static void lens_cleanup(struct imx563 *cam)
{
	media_entity_cleanup(&cam->lens.entity);
	v4l2_ctrl_handler_free(&cam->lens_ctrls);
}

static int lens_prepare(struct imx563 *cam)
{
	struct v4l2_subdev *lens = &cam->lens;
	struct v4l2_ctrl_handler *h = &cam->lens_ctrls;
	struct i2c_client *client = cam->client;
	int ret;

	cam->vcm.client = devm_i2c_new_dummy_device(&client->dev, client->adapter, 0x0c);
	if (IS_ERR(cam->vcm.client))
		return PTR_ERR(cam->vcm.client);
	cam->vcm.target = VCM_START;
	v4l2_subdev_init(lens, &lens_ops);
	lens->dev = &cam->vcm.client->dev;
	lens->flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	lens->entity.function = MEDIA_ENT_F_LENS;
	snprintf(lens->name, sizeof(lens->name), "pdx234-vcm %d-000c", client->adapter->nr);
	ret = media_entity_pads_init(&lens->entity, 0, NULL);
	if (ret)
		return ret;
	v4l2_ctrl_handler_init(h, 1);
	h->lock = &cam->lock;
	v4l2_ctrl_new_std(h, &focus_ops, V4L2_CID_FOCUS_ABSOLUTE,
			  VCM_MIN, VCM_MAX, 1, VCM_START);
	if (h->error) {
		ret = h->error;
		lens_cleanup(cam);
		return ret;
	}
	lens->ctrl_handler = h;
	cam->sd.internal_ops = &sensor_internal_ops;
	return 0;
}

static const s64 freq[] = { 742500000 };
static const struct v4l2_mbus_framefmt native = {
	.width = 4032, .height = 3024, .field = V4L2_FIELD_NONE,
	.code = MEDIA_BUS_FMT_SRGGB10_1X10, .colorspace = V4L2_COLORSPACE_RAW,
};

static int write_byte(struct imx563 *cam, u16 addr, u8 val)
{
	u8 data[] = {addr >> 8, (u8)addr, val};
	int ret = i2c_master_send(cam->client, data, sizeof(data));

	return ret == sizeof(data) ? 0 : ret < 0 ? ret : -EIO;
}

/* The same period as 13008 x 10496, with extra time between rows.
 * The 26016 line length is present in Sony's full-resolution table 11.
 * Preserve mode 0 PLL, frame length and integration margin.
 */
#define PDX234_FRAME_LINES 5248
#define PDX234_LINE_LENGTH 26016
/* Express the VT timing in two-tick units for the V4L2 rate.
 * 26016/4096 MHz = 13008/2048 MHz. The bus rate is independent.
 */
#define PDX234_HBLANK (PDX234_LINE_LENGTH / 2 - 4032)
#define PDX234_VBLANK (PDX234_FRAME_LINES - 3024)
static int set_line_length(struct i2c_client *client)
{
	const u8 data[] = { 0x03, 0x42, PDX234_LINE_LENGTH >> 8,
			    PDX234_LINE_LENGTH & 0xff };
	int ret = i2c_master_send(client, data, sizeof(data));

	if (ret != sizeof(data))
		return ret < 0 ? ret : -EIO;
	ret = check_byte(client, 0x0342, data[2]);
	if (ret)
		return ret;
	return check_byte(client, 0x0343, data[3]);
}

/* V4L2 uses linear 1/256 units. The stock IMX563 library limits analogue
 * gain to 8x and truncates 1024 - 1024/gain toward zero (0x4100..0x414c).
 * Both 16-bit words are big-endian, as in libcammw at 0x12de60.
 */
static int encode_exposure(unsigned char data[6], unsigned int lines,
			   unsigned int gain)
{
	unsigned int code;

	if (lines < 16 || lines > 5152 || gain < 256 || gain > 2048)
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

static int integration(struct imx563 *cam, u16 lines, u16 gain)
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
	struct imx563 *cam = container_of(ctrl->handler, struct imx563, ctrls);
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
	struct imx563 *cam = container_of(sd, struct imx563, sd);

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

static int stop_sensor(struct imx563 *cam)
{
	int err = 0;

	if (cam->active) {
		err = write_byte(cam, 0x0100, 0);
		if (!err)
			err = write_byte(cam, 0x0138, 0);
		msleep(40);
		dev_dbg(&cam->client->dev, "imx563: dequeued=%u exposure_updates=%u gain_updates=%u\n",
			   cam->frames, cam->updates, cam->gain_updates);
		cam->active = false;
	}
	if (cam->vcm.standby) {
		int rc = vcm_stop(&cam->vcm);

		dev_dbg(&cam->client->dev, "imx563: focus stop=%d moves=%u command=%u\n",
			   rc, cam->vcm.moves, cam->vcm.sent);
		if (rc && !err)
			err = rc;
	}
	/* Return our runtime reference before CAMSS drops TITAN_TOP.
	 * Do not leave the one-second CCI autosuspend timer pending.
	 */
	if (cam->cci_held) {
		struct device *cci = cam->client->adapter->dev.parent;
		int rc = pm_runtime_put_sync_suspend(cci);

		cam->cci_held = false;
		dev_info(&cam->client->dev, "imx563: cci released=%d suspended=%d\n",
			 rc, pm_runtime_suspended(cci));
	}
	if (cam->clock_on) {
		clk_disable_unprepare(cam->clk);
		cam->clock_on = false;
		usleep_range(1000, 1300);
	}
	gpiod_set_value_cansleep(cam->reset, 1);
	usleep_range(1000, 1300);
	while (cam->powered) {
		struct regulator *r = cam->reg[--cam->powered];

		if (regulator_disable(r) || regulator_is_enabled(r) != 0)
			err = -EIO;
		usleep_range(1000, 1300);
	}
	if (gpiod_get_value_cansleep(cam->reset) != 1)
		err = -EIO;
	if (err)
		cam->failed = true;
	dev_dbg(&cam->client->dev, "imx563: shutdown=%d\n", err);
	return err;
}

static void expire(struct work_struct *work)
{
	struct imx563 *cam = container_of(to_delayed_work(work), struct imx563, watchdog);

	mutex_lock(&cam->lock);
	if (cam->active) {
		unsigned long deadline = cam->last_frame + msecs_to_jiffies(15500);
		unsigned long now = jiffies;

		if (time_before(now, deadline)) {
			schedule_delayed_work(&cam->watchdog, deadline - now);
			mutex_unlock(&cam->lock);
			return;
		}
		dev_err(&cam->client->dev, "imx563: deadline expired\n");
		cam->failed = true;
		stop_sensor(cam);
	}
	mutex_unlock(&cam->lock);
}

static int start_sensor(struct imx563 *cam)
{
	struct i2c_client *client = cam->client;
	u8 id[2] = {}, addr[] = {0, 0x16};
	struct i2c_msg msg[] = {
		{.addr = client->addr, .len = 2, .buf = addr},
		{.addr = client->addr, .len = 2, .flags = I2C_M_RD, .buf = id},
	};
	int i, ret;

	if (cam->failed || cam->powered || gpiod_get_value_cansleep(cam->reset) != 1)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		int level = regulator_is_enabled(cam->reg[i]);

		if ((level && !(level == -EINVAL && (i == 1 || i == 2))) ||
		    regulator_is_supported_voltage(cam->reg[i], rails[i].uv, rails[i].uv) != 1)
			return -EBUSY;
	}
	usleep_range(10000, 10500);
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		ret = regulator_set_voltage(cam->reg[i], rails[i].uv, rails[i].uv);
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
	/* Use the CCI controller bound to this adapter, never a bus number.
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
	dev_dbg(&client->dev, "imx563: id=0x%02x%02x read=%d\n", id[0], id[1], ret);
	if (ret != 2 || id[0] != 0x05 || id[1] != 0x63)
		return ret < 0 ? ret : -ENODEV;
	ret = verify_mode(client, cam->mode);
	if (!ret)
		ret = set_line_length(client);
	/* Divide the output system clock only. No new PLL multiplier,
	 * supply voltage, binning, exposure limit, or payload format.
	 */
	if (!ret)
		ret = write_byte(cam, 0x030b, 2);
	if (!ret)
		ret = check_byte(client, 0x030b, 2);
	if (!ret)
		ret = write_byte(cam, 0x0601, 0);
	if (!ret)
		ret = check_byte(client, 0x0601, 0);
	if (ret)
		return ret;
	ret = vcm_start(&cam->vcm);
	dev_dbg(&client->dev, "imx563: focus start=%d command=%u\n",
		   ret, cam->vcm.sent);
	if (ret)
		return ret;
	cam->frames = 0;
	cam->updates = 0;
	cam->gain_updates = 0;
	if (cam->lines != 5152 || cam->gain != 256) {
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
		dev_dbg(&client->dev, "imx563: stream=1 op_div=2 line=26016\n");
	}
	return ret;
}

static int set_stream(struct v4l2_subdev *sd, int on)
{
	struct imx563 *cam = container_of(sd, struct imx563, sd);
	int ret = 0;

	if (!on)
		cancel_delayed_work_sync(&cam->watchdog);
	mutex_lock(&cam->lock);
	if (on && !cam->active) {
		ret = start_sensor(cam);
		if (ret) {
			dev_err(&cam->client->dev, "imx563: start error=%d\n", ret);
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

static const struct v4l2_subdev_video_ops video_ops = { .s_stream = set_stream };
static const struct v4l2_subdev_pad_ops pad_ops = {
	.get_fmt = format, .set_fmt = format, .enum_mbus_code = code, .enum_frame_size = size,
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
	struct imx563 *cam;
	struct v4l2_ctrl *link;
	struct v4l2_subdev *sd;
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_CSI2_CPHY };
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
	if (bus.bus.mipi_csi2.num_data_lanes != 3 || bus.nr_of_link_frequencies != 1 ||
	    bus.link_frequencies[0] != freq[0])
		ret = -EINVAL;
	v4l2_fwnode_endpoint_free(&bus);
	if (ret)
		return ret;
	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	ret = pdx234_load_mode(dev, MODE_NAME, mode_hash, 330, &cam->mode);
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
	mutex_init(&cam->lock);
	INIT_DELAYED_WORK(&cam->watchdog, expire);
	sd = &cam->sd;
	v4l2_i2c_subdev_init(sd, client, &ops);
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sd->entity.ops = &entity_ops;
	cam->pad.flags = MEDIA_PAD_FL_SOURCE;
	v4l2_ctrl_handler_init(&cam->ctrls, 8);
	link = v4l2_ctrl_new_int_menu(&cam->ctrls, NULL, V4L2_CID_LINK_FREQ, 0, 0, freq);
	if (link)
		link->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_PIXEL_RATE,
			  2048000000, 2048000000, 1, 2048000000);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_HBLANK,
			  PDX234_HBLANK, PDX234_HBLANK, 1, PDX234_HBLANK);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_VBLANK,
			  PDX234_VBLANK, PDX234_VBLANK, 1, PDX234_VBLANK);
	cam->lines = 5152;
	cam->gain = 256;
	v4l2_ctrl_new_std(&cam->ctrls, &controls, V4L2_CID_ANALOGUE_GAIN, 256, 2048, 1, 256);
	v4l2_ctrl_new_std(&cam->ctrls, &controls, V4L2_CID_EXPOSURE, 16, 5152, 1, 5152);
	v4l2_ctrl_new_std_menu(&cam->ctrls, NULL, V4L2_CID_CAMERA_ORIENTATION,
			       V4L2_CAMERA_ORIENTATION_EXTERNAL, 0, V4L2_CAMERA_ORIENTATION_BACK);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_CAMERA_SENSOR_ROTATION, 270, 270, 1, 270);
	ret = cam->ctrls.error;
	if (ret)
		goto clean;
	sd->ctrl_handler = &cam->ctrls;
	ret = media_entity_pads_init(&sd->entity, 1, &cam->pad);
	if (ret)
		goto clean;
	ret = lens_prepare(cam);
	if (ret)
		goto clean_sensor;
	ret = v4l2_async_register_subdev_sensor(sd);
	if (!ret) {
		dev_dbg(dev, "imx563: registered C-PHY 3 trios\n");
		return 0;
	}
	lens_cleanup(cam);
clean_sensor:
	media_entity_cleanup(&sd->entity);
clean:
	v4l2_ctrl_handler_free(&cam->ctrls);
	return dev_err_probe(dev, ret, "imx563: registration failed\n");
}

static void detach(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	set_stream(sd, 0);
	lens_cleanup(container_of(sd, struct imx563, sd));
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static const struct of_device_id matches[] = { { .compatible = "sony,pdx234-imx563" }, {} };
MODULE_DEVICE_TABLE(of, matches);

static struct i2c_driver imx563_drv = {
	.driver = { .name = "imx563", .of_match_table = matches,
		    .suppress_bind_attrs = true, .probe_type = PROBE_FORCE_SYNCHRONOUS },
	.probe = probe, .remove = detach,
};
module_i2c_driver(imx563_drv);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("PDX234 IMX563 Braun RAW10 sensor");
