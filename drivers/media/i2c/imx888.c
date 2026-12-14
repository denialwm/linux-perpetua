// SPDX-License-Identifier: GPL-2.0-only
// Xperia 1 V IMX888, fixed RAW10 capture for Braun.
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
	{"gyro", 1800000}, {"vio", 1800000}, {"vana", 2800000},
	{"vdig", 870000}, {"vaf", 2900000},
};

#define MODE_NAME "sony/pdx234/imx888.bin"
#define MODE_WRITES 2682
#define MODE_CHECKS 32

static const u8 mode_hash[SHA256_DIGEST_SIZE] = {
	0xa3, 0xc9, 0xb2, 0x2a, 0xea, 0x54, 0x6e, 0x04,
	0xe5, 0x72, 0x49, 0xe3, 0x37, 0x2c, 0xe0, 0x7f,
	0x90, 0x2d, 0x2c, 0x3b, 0x72, 0x03, 0xfa, 0x3f,
	0x60, 0xa6, 0xfb, 0xfb, 0x37, 0x85, 0x83, 0x3f,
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
	dev_dbg(&client->dev, "imx888: check 0x%04x ret=%d got=%02x expected=%02x\n",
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
		    addr == 0x0601)
			return -EINVAL;
		ret = i2c_master_send(client, mode, 3);
		if (ret != 3) {
			dev_dbg(&client->dev, "imx888: standby reg=0x%04x ret=%d\n", addr, ret);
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
		dev_dbg(&client->dev, "imx888: standby 4000x3000 RAW10 checked=%d stream=0\n",
			   MODE_CHECKS);
	return ret;
}

/* BU24532 on SEM52BC0. Hold the IMX888 mutex and retain its rails and CCI.
 * Use only the interior half of the 10-bit range for contrast AF. No
 * writes to module flash, OIS tracking, or use of Android TA data.
 */
#define VCM_MIN 256
#define VCM_START 512
#define VCM_MAX 768
#define VCM_STEP 32

struct pdx_vcm {
	const u8 *init_data;
	struct i2c_client *client;
	unsigned int moves, sent, target;
	bool engaged, standby;
};

struct bu_cmd {
	u16 reg;
	u32 value;
	u8 len;
};

static int bu_read(struct pdx_vcm *v, u16 reg, u8 *data, int n)
{
	u8 pointer[] = { reg >> 8, reg & 255 };
	struct i2c_msg msg[] = {
		{ .addr = v->client->addr, .len = 2, .buf = pointer },
		{ .addr = v->client->addr, .flags = I2C_M_RD, .len = n, .buf = data },
	};
	int ret = i2c_transfer(v->client->adapter, msg, ARRAY_SIZE(msg));

	return ret == 2 ? 0 : ret < 0 ? ret : -EIO;
}

static int bu_ready(struct pdx_vcm *v)
{
	u8 data;
	int ret, i;

	for (i = 0; i < 75; i++) {
		ret = bu_read(v, 0x6024, &data, 1);
		if (ret || data == 1)
			return ret;
		if (data == 0xff)
			return -EIO;
		usleep_range(2000, 2300);
	}
	return -ETIMEDOUT;
}

static int bu_send(struct pdx_vcm *v, u16 reg, u32 value, int n)
{
	u8 data[6] = { reg >> 8, reg & 255 };
	int ret, i;

	if ((n != 1 && n != 2 && n != 4) ||
	    ((reg < 0x6000 || reg >= 0x6200) && reg != 0xf011))
		return -EINVAL;
	for (i = 0; i < n; i++)
		data[2+i] = value >> (8*(n-1-i));
	ret = i2c_master_send(v->client, data, n+2);
	return ret == n+2 ? 0 : ret < 0 ? ret : -EIO;
}

static int bu_table(struct pdx_vcm *v, const struct bu_cmd *cmds, int n)
{
	int i, ret;

	for (i = 0; i < n; i++) {
		const struct bu_cmd *c = &cmds[i];

		ret = c->len ? bu_send(v, c->reg, c->value, c->len) : bu_ready(v);
		if (ret) {
			dev_err(&v->client->dev, "imx888: focus index=%d reg=%04x rc=%d\n",
				i, c->reg, ret);
			return ret;
		}
	}
	return 0;
}

/* Read the controller's reported focus position. It is not a calibrated
 * distance measurement. Sample before moving again, after a frame interval.
 */
static void bu_sample(struct pdx_vcm *v)
{
	u8 data[4];
	int ret = bu_read(v, 0x6188, data, sizeof(data));

	if (!ret)
		dev_info(&v->client->dev, "imx888: focus target=%u reported=%u mode=%u\n",
			 v->sent, ((data[0] & 3) << 8) | data[1], data[0] >> 6);
}

static int vcm_move(struct pdx_vcm *v, unsigned int goal)
{
	int ret;

	if (!v->engaged)
		return -EPIPE;
	if (goal < VCM_MIN || goal > VCM_MAX)
		return -ERANGE;
	if (v->moves && !(v->moves % 5))
		bu_sample(v);
	while (goal != v->sent) {
		unsigned int next = clamp(goal, v->sent - VCM_STEP, v->sent + VCM_STEP);

		ret = bu_ready(v);
		if (!ret)
			ret = bu_send(v, 0x6180, (0x4000U | next) << 16, 4);
		if (ret)
			return ret;
		v->sent = next;
		usleep_range(2000, 2500);
	}
	return 0;
}

static int vcm_start(struct pdx_vcm *v)
{
	/* Exact byte order of onPowerUp, including its two indirect requests. */
	static const struct bu_cmd wake[] = {
		{ 0x6019, 0x87, 1 }, { 0x6018, 0x10, 1 }, { 0 },
		{ 0x6080, 0xc800b4e1, 4 }, { 0x6084, 0, 4 }, { 0 },
		{ 0x6080, 0xc800b0e1, 4 }, { 0x6084, 1, 4 },
	};
	struct bu_cmd init[] = {
		[24] = { 0x6180, 0x42000000, 4 },
		{ 0x6026, 0, 1 }, { 0x6027, 0, 1 }, { 0x6020, 3, 1 },
		{ 0 }, { 0x6020, 1, 1 }, { 0 },
	};
	int i, ret;

	for (i = 0; i < 24; i++) {
		const u8 *p = v->init_data + i * 5;

		init[i].reg = get_unaligned_be16(p);
		init[i].value = get_unaligned_be16(p + 2);
		init[i].len = p[4];
	}

	v->moves = 0;
	ret = bu_ready(v);
	if (ret)
		return ret;
	ret = bu_table(v, wake, ARRAY_SIZE(wake));
	if (ret)
		return ret;
	usleep_range(1000, 1300);
	ret = bu_send(v, 0xf011, 0, 1);
	if (ret)
		return ret;
	msleep(40);
	v->standby = true;
	ret = bu_table(v, init, ARRAY_SIZE(init));
	if (ret)
		return ret;
	v->engaged = true;
	v->sent = VCM_START;
	return vcm_move(v, v->target);
}

static int vcm_stop(struct pdx_vcm *v)
{
	static const struct bu_cmd idle[] = {
		{ 0x61f2, 2, 1 }, { 0x6023, 2, 1 }, { 0 },
		{ 0x6020, 0, 1 }, { 0 }, { 0x60d6, 0, 1 }, { 0 },
	};
	int ret = 0, rc;

	if (!v->standby)
		return 0;
	if (v->engaged) {
		bu_sample(v);
		ret = vcm_move(v, VCM_START);
		if (!ret)
			ret = bu_ready(v);
	}
	v->engaged = false;
	v->standby = false;
	rc = bu_table(v, idle, ARRAY_SIZE(idle));
	return ret ? ret : rc;
}

struct imx888 {
	struct pdx_vcm vcm;
	const u8 *mode;
	struct v4l2_subdev lens;
	struct v4l2_ctrl_handler lens_ctrls;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct media_pad pad;
	struct i2c_client *client;
	struct regulator *reg[ARRAY_SIZE(rails)];
	struct gpio_desc *reset, *vana2;
	bool analog_on;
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
	struct imx888 *cam = container_of(ctrl->handler, struct imx888, lens_ctrls);
	struct pdx_vcm *v = &cam->vcm;
	int ret;

	lockdep_assert_held(&cam->lock);
	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;
	if (!cam->active || !cam->cci_held || !v->engaged || cam->failed)
		return -EPIPE;
	ret = vcm_move(v, ctrl->val);
	if (ret) {
		dev_err(&cam->client->dev, "imx888: focus error=%d\n", ret);
		v->engaged = false;
		return ret;
	}
	v->target = ctrl->val;
	v->moves++;
	if (v->moves == 1 || !(v->moves % 10))
		dev_info(&cam->client->dev, "imx888: focus moves=%u command=%u\n",
			 v->moves, v->sent);
	return 0;
}

static const struct v4l2_ctrl_ops focus_ops = { .s_ctrl = lens_control };
static const struct v4l2_subdev_ops lens_ops = { };

static int lens_register(struct v4l2_subdev *sd)
{
	struct imx888 *cam = container_of(sd, struct imx888, sd);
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
	struct imx888 *cam = container_of(sd, struct imx888, sd);

	v4l2_device_unregister_subdev(&cam->lens);
}

static const struct v4l2_subdev_internal_ops sensor_internal_ops = {
	.registered = lens_register,
	.unregistered = lens_unregister,
};

static void lens_cleanup(struct imx888 *cam)
{
	media_entity_cleanup(&cam->lens.entity);
	v4l2_ctrl_handler_free(&cam->lens_ctrls);
}

static int lens_prepare(struct imx888 *cam)
{
	struct v4l2_subdev *lens = &cam->lens;
	struct v4l2_ctrl_handler *h = &cam->lens_ctrls;
	struct i2c_client *client = cam->client;
	int ret;

	cam->vcm.client = devm_i2c_new_dummy_device(&client->dev, client->adapter, 0x3e);
	if (IS_ERR(cam->vcm.client))
		return PTR_ERR(cam->vcm.client);
	cam->vcm.target = VCM_START;
	v4l2_subdev_init(lens, &lens_ops);
	lens->dev = &cam->vcm.client->dev;
	lens->flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	lens->entity.function = MEDIA_ENT_F_LENS;
	snprintf(lens->name, sizeof(lens->name), "bu24532 %d-003e", client->adapter->nr);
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

static const s64 freq[] = { 390000000 };
static const struct v4l2_mbus_framefmt native = {
	.width = 4000, .height = 3000, .field = V4L2_FIELD_NONE,
	.code = MEDIA_BUS_FMT_SRGGB10_1X10, .colorspace = V4L2_COLORSPACE_RAW,
};

static int write_byte(struct imx888 *cam, u16 addr, u8 val)
{
	u8 data[] = {addr >> 8, (u8)addr, val};
	int ret = i2c_master_send(cam->client, data, sizeof(data));

	return ret == sizeof(data) ? 0 : ret < 0 ? ret : -EIO;
}

/* V4L2 pixel units represent two VT ticks. The line period includes
 * horizontal blanking and is independent of the C-PHY symbol rate.
 */
#define PDX234_FRAME_LINES 3240
#define PDX234_LINE_LENGTH 27968
#define PDX234_HBLANK (PDX234_LINE_LENGTH / 2 - 4000)
#define PDX234_VBLANK (PDX234_FRAME_LINES - 3000)
/* Linear Q8 gain to IMX888 reciprocal code. Limit initial use to 8x.
 * Sony DEFAULT_SENSOR_INFO coefficients are 16384, -1, 16384.
 */
static int encode_exposure(unsigned char data[6], unsigned int lines,
			   unsigned int gain)
{
	unsigned int code;

	if (lines < 16 || lines > 3160 || gain < 256 || gain > 2048)
		return -ERANGE;
	code = 16384 * (gain - 256) / gain;
	data[0] = 0x02;
	data[1] = 0x02;
	data[2] = lines >> 8;
	data[3] = lines & 0xff;
	data[4] = code >> 8;
	data[5] = code & 0xff;
	return 0;
}

static int integration(struct imx888 *cam, u16 lines, u16 gain)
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
	struct imx888 *cam = container_of(ctrl->handler, struct imx888, ctrls);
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
	struct imx888 *cam = container_of(sd, struct imx888, sd);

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

static int stop_sensor(struct imx888 *cam)
{
	int err = 0;

	if (cam->active) {
		if (write_byte(cam, 0x4401, 0))
			err = -EIO;
		if (write_byte(cam, 0x4400, 0))
			err = -EIO;
		if (write_byte(cam, 0x0100, 0))
			err = -EIO;
		msleep(40);
		dev_dbg(&cam->client->dev, "imx888: dequeued=%u exposure_updates=%u gain_updates=%u\n",
			   cam->frames, cam->updates, cam->gain_updates);
		cam->active = false;
	}
	if (cam->vcm.standby) {
		int rc = vcm_stop(&cam->vcm);

		dev_dbg(&cam->client->dev, "imx888: focus stop=%d moves=%u command=%u\n",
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
		dev_info(&cam->client->dev, "imx888: cci released=%d suspended=%d\n",
			 rc, pm_runtime_suspended(cci));
	}
	gpiod_set_value_cansleep(cam->reset, 1);
	usleep_range(1000, 1300);
	if (cam->clock_on) {
		clk_disable_unprepare(cam->clk);
		cam->clock_on = false;
	}
	while (cam->powered) {
		struct regulator *r;

		if (cam->powered == 3 && cam->analog_on) {
			gpiod_set_value_cansleep(cam->vana2, 0);
			cam->analog_on = false;
			usleep_range(5000, 5500);
			if (gpiod_get_value_cansleep(cam->vana2) != 0)
				err = -EIO;
		}
		r = cam->reg[--cam->powered];
		/* The gyro rail may still have other consumers. */
		if (regulator_disable(r) ||
		    (cam->powered && regulator_is_enabled(r) != 0))
			err = -EIO;
	}
	if (gpiod_get_value_cansleep(cam->reset) != 1)
		err = -EIO;
	if (err)
		cam->failed = true;
	dev_dbg(&cam->client->dev, "imx888: shutdown=%d\n", err);
	return err;
}

static void expire(struct work_struct *work)
{
	struct imx888 *cam = container_of(to_delayed_work(work), struct imx888, watchdog);

	mutex_lock(&cam->lock);
	if (cam->active) {
		unsigned long deadline = cam->last_frame + msecs_to_jiffies(15500);
		unsigned long now = jiffies;

		if (time_before(now, deadline)) {
			schedule_delayed_work(&cam->watchdog, deadline - now);
			mutex_unlock(&cam->lock);
			return;
		}
		dev_err(&cam->client->dev, "imx888: deadline expired\n");
		cam->failed = true;
		stop_sensor(cam);
	}
	mutex_unlock(&cam->lock);
}

static int start_sensor(struct imx888 *cam)
{
	struct i2c_client *client = cam->client;
	u8 id[2] = {}, addr[] = {0, 0x16};
	struct i2c_msg msg[] = {
		{.addr = client->addr, .len = 2, .buf = addr},
		{.addr = client->addr, .len = 2, .flags = I2C_M_RD, .buf = id},
	};
	int i, ret;

	if (cam->failed || cam->powered || gpiod_get_value_cansleep(cam->reset) != 1 ||
	    gpiod_get_value_cansleep(cam->vana2) != 0)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		int level = regulator_is_enabled(cam->reg[i]);

		if ((level && !(i == 0 && level == 1) &&
		     !(level == -EINVAL && (i == 0 || i >= 3))) ||
		    regulator_is_supported_voltage(cam->reg[i], rails[i].uv, rails[i].uv) != 1) {
			dev_err(&client->dev, "imx888: rail %s precheck level=%d\n",
				rails[i].name, level);
			return -EBUSY;
		}
	}
	usleep_range(10000, 10500);
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		int uv;

		ret = regulator_set_voltage(cam->reg[i], rails[i].uv, rails[i].uv);
		if (!ret)
			ret = regulator_enable(cam->reg[i]);
		if (ret) {
			dev_err(&client->dev, "imx888: rail %s enable=%d\n", rails[i].name, ret);
			return ret;
		}
		cam->powered++;
		if (i == 0 || i == 4)
			usleep_range(1000, 1300);
		uv = regulator_get_voltage(cam->reg[i]);
		if (uv != rails[i].uv || regulator_is_enabled(cam->reg[i]) != 1) {
			dev_err(&client->dev, "imx888: rail %s uv=%d\n", rails[i].name, uv);
			return -ERANGE;
		}
		if (i == 2) {
			gpiod_set_value_cansleep(cam->vana2, 1);
			cam->analog_on = true;
			usleep_range(5000, 5500);
			if (gpiod_get_value_cansleep(cam->vana2) != 1)
				return -EIO;
		}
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
	dev_dbg(&client->dev, "imx888: id=0x%02x%02x read=%d\n", id[0], id[1], ret);
	if (ret != 2 || id[0] != 0x08 || id[1] != 0x88)
		return ret < 0 ? ret : -ENODEV;
	ret = verify_mode(client, cam->mode);
	if (!ret)
		ret = write_byte(cam, 0x0601, 0);
	if (!ret)
		ret = check_byte(client, 0x0601, 0);
	if (ret)
		return ret;
	ret = vcm_start(&cam->vcm);
	dev_dbg(&client->dev, "imx888: focus start=%d command=%u\n",
		   ret, cam->vcm.sent);
	if (ret)
		return ret;
	cam->frames = 0;
	cam->updates = 0;
	cam->gain_updates = 0;
	if (cam->lines != 1600 || cam->gain != 256) {
		ret = integration(cam, cam->lines, cam->gain);
		if (ret)
			return ret;
	}
	cam->last_frame = jiffies;
	cam->active = true;
	ret = write_byte(cam, 0x0100, 1);
	if (!ret)
		ret = write_byte(cam, 0x4400, 1);
	if (!ret)
		ret = write_byte(cam, 0x4401, 1);
	if (!ret)
		ret = check_byte(client, 0x0100, 1);
	if (!ret) {
		schedule_delayed_work(&cam->watchdog, msecs_to_jiffies(15500));
		dev_dbg(&client->dev, "imx888: stream=1 op_div=4 line=27968\n");
	}
	return ret;
}

static int set_stream(struct v4l2_subdev *sd, int on)
{
	struct imx888 *cam = container_of(sd, struct imx888, sd);
	int ret = 0;

	if (!on)
		cancel_delayed_work_sync(&cam->watchdog);
	mutex_lock(&cam->lock);
	if (on && !cam->active) {
		ret = start_sensor(cam);
		if (ret) {
			dev_err(&cam->client->dev, "imx888: start error=%d\n", ret);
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
	struct imx888 *cam;
	struct v4l2_ctrl *link;
	struct v4l2_subdev *sd;
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_CSI2_CPHY };
	int i, ret;

	if (client->addr != 0x1a)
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
	ret = pdx234_load_mode(dev, MODE_NAME, mode_hash, 8262, &cam->mode);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot load " MODE_NAME "\n");
	cam->vcm.init_data = cam->mode + 3 * (MODE_WRITES + MODE_CHECKS);
	cam->client = client;
	cam->clk = devm_clk_get(dev, "xclk");
	if (IS_ERR(cam->clk))
		return PTR_ERR(cam->clk);
	cam->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cam->reset))
		return PTR_ERR(cam->reset);
	cam->vana2 = devm_gpiod_get(dev, "vana2", GPIOD_OUT_LOW);
	if (IS_ERR(cam->vana2))
		return PTR_ERR(cam->vana2);
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		cam->reg[i] = devm_regulator_get_optional(dev, rails[i].name);
		if (IS_ERR(cam->reg[i]))
			return dev_err_probe(dev, PTR_ERR(cam->reg[i]),
					     "imx888: rail %s unavailable\n", rails[i].name);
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
			  1360000000, 1360000000, 1, 1360000000);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_HBLANK,
			  PDX234_HBLANK, PDX234_HBLANK, 1, PDX234_HBLANK);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_VBLANK,
			  PDX234_VBLANK, PDX234_VBLANK, 1, PDX234_VBLANK);
	cam->lines = 1600;
	cam->gain = 256;
	v4l2_ctrl_new_std(&cam->ctrls, &controls, V4L2_CID_ANALOGUE_GAIN, 256, 2048, 1, 256);
	v4l2_ctrl_new_std(&cam->ctrls, &controls, V4L2_CID_EXPOSURE, 16, 3160, 1, 1600);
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
		dev_dbg(dev, "imx888: registered C-PHY 3 trios\n");
		return 0;
	}
	lens_cleanup(cam);
clean_sensor:
	media_entity_cleanup(&sd->entity);
clean:
	v4l2_ctrl_handler_free(&cam->ctrls);
	return dev_err_probe(dev, ret, "imx888: registration failed\n");
}

static void detach(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	set_stream(sd, 0);
	lens_cleanup(container_of(sd, struct imx888, sd));
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static const struct of_device_id matches[] = { { .compatible = "sony,pdx234-imx888" }, {} };
MODULE_DEVICE_TABLE(of, matches);

static struct i2c_driver imx888_drv = {
	.driver = { .name = "imx888", .of_match_table = matches,
		    .suppress_bind_attrs = true, .probe_type = PROBE_FORCE_SYNCHRONOUS },
	.probe = probe, .remove = detach,
};
module_i2c_driver(imx888_drv);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("PDX234 IMX888 Braun RAW10 sensor");
