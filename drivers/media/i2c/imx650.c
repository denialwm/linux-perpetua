// SPDX-License-Identifier: GPL-2.0-only
// Xperia 1 V IMX650, fixed RAW10 capture for Braun.
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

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
	{ "vio", 1860000 }, { "vana", 2800000 }, { "vdig2", 900000 },
	{ "vdig", 810000 }, { "vaf", 2800000 },	 { "vaf2", 2800000 },
	{ "ois", 2800000 }, { "ois2", 2800000 },
};

#define MODE_NAME "sony/pdx234/imx650.bin"
#define MODE_WRITES 1439
#define MODE_CHECKS 22

static const u8 mode_hash[SHA256_DIGEST_SIZE] = {
	0xba, 0x79, 0x33, 0x11, 0x52, 0x88, 0x10, 0xc1, 0xcd, 0xd3, 0x75,
	0x90, 0x3f, 0x89, 0x80, 0xee, 0x4a, 0xdf, 0x90, 0x80, 0xd9, 0x61,
	0xee, 0x7d, 0x46, 0x21, 0x6f, 0x3b, 0xb3, 0xd9, 0xa4, 0x55,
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
		"imx650: check 0x%04x ret=%d got=%02x expected=%02x\n", addr,
		ret, data, expect);
	return ret < 0 ? ret : -EIO;
}

/*
 * Only the two IMX650 mode payload regions, never control registers.
 * The CCI transfer limit includes both address bytes. Check the complete
 * payload in standby. On mismatch, require a reset before legacy retry.
 */
static bool imx650_single;
static int imx650_payload(struct i2c_client *client, const u8 *data, int len)
{
	u8 tx[10], rx[8];
	struct i2c_msg msgs[] = {
		{ .addr = client->addr, .len = 2, .buf = tx },
		{ .addr = client->addr, .flags = I2C_M_RD, .buf = rx },
	};
	int i, n, ret;

	if (len < 1 || len > 8)
		return -EINVAL;
	memcpy(tx, data, 2);
	for (i = 0; i < len; i++)
		tx[2 + i] = data[3 * i + 2];
	n = 2 + len;
	ret = i2c_master_send(client, tx, n);
	if (ret != n)
		return ret < 0 ? ret : -EIO;
	msgs[1].len = len;
	ret = i2c_transfer(client->adapter, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EIO;
	return memcmp(tx + 2, rx, len) ? -EBADMSG : 0;
}

static int verify_mode(struct i2c_client *client, const u8 *mode)
{
	int i, ret, chunks = 0, verified = 0;

	ret = check_byte(client, 0x0100, 0);
	if (ret)
		return ret;
	for (i = 0; i < MODE_WRITES; i++, mode += 3) {
		u16 addr = get_unaligned_be16(mode);

		if (addr <= 0x0100 || addr == 0x0103 || addr == 0x0104 ||
		    addr == 0x0601)
			return -EINVAL;
		if (!READ_ONCE(imx650_single) &&
		    ((addr >= 0xdb18 && addr < 0xdb7c) ||
		     (addr >= 0xe500 && addr < 0xe796))) {
			int end = addr < 0xe500 ? 0xdb7c : 0xe796;
			int n = 1;

			while (n < 8 && i + n < MODE_WRITES && addr + n < end &&
			       ((addr + n) & 0xff) &&
			       get_unaligned_be16(mode + n * 3) == addr + n)
				n++;
			ret = imx650_payload(client, mode, n);
			if (ret) {
				WRITE_ONCE(imx650_single, true);
				dev_err(&client->dev,
					"imx650: payload %04x rc=%d, reset required\n",
					addr, ret);
				return ret;
			}
			i += n - 1;
			mode += (n - 1) * 3;
			verified += n;
			chunks++;
			continue;
		}
		ret = i2c_master_send(client, mode, 3);
		if (ret != 3) {
			dev_dbg(&client->dev,
				"imx650: standby reg=0x%04x ret=%d\n", addr,
				ret);
			return ret < 0 ? ret : -EIO;
		}
	}
	if (verified && verified != 762)
		return -EINVAL;
	dev_dbg(&client->dev, "imx650: payload checked=%d chunks=%d\n",
		verified, chunks);
	for (i = 0; i < MODE_CHECKS; i++, mode += 3) {
		ret = check_byte(client, get_unaligned_be16(mode), mode[2]);
		if (ret)
			return ret;
	}
	ret = check_byte(client, 0x0100, 0);
	if (!ret)
		dev_dbg(&client->dev,
			"imx650: standby 4048x3024 RAW10 checked=%d stream=0\n",
			MODE_CHECKS);
	return ret;
}

struct imx650 {
	struct pinctrl *pins;
	struct pinctrl_state *idle, *stream;
	struct gpio_desc *analog;
	const u8 *mode;
	struct v4l2_subdev sd, lens;
	struct v4l2_ctrl_handler lens_ctrls;
	struct i2c_client *motor;
	u16 focus_goal, target;
	int af_error;
	bool pending, retried, combined, zoom_ready;
	unsigned long settle;
	u32 moves;
	struct v4l2_ctrl_handler ctrls;
	struct media_pad pad;
	struct i2c_client *client;
	struct regulator *reg[ARRAY_SIZE(rails)];
	struct gpio_desc *reset;
	struct clk *clk;
	struct mutex lock;
	struct delayed_work watchdog, lens_work;
	unsigned long lens_due;
	u32 lens_timers, lens_frames, lens_late, lens_longest, lens_retries;
	int powered;
	bool servo_on, outward, focus_enabled, focus_moved;
	bool calibrated;
	s16 zoom_curve[9], lower[9], upper[9];
	int end_z, ztries, init_tries;
	u32 early_reads, early_ok;
	unsigned long link_normal;
	int link_direction;
	u32 link_checks, link_ok;
	bool early_pending, live_near, startup_axis_retry;
	unsigned int start_z, hold_z;
	unsigned long z_start, z_first, z_ready;
	bool z_trace, z_started, z_ref;
	int z_from, af_from;
	unsigned int z_legs;
	u16 af_floor;
	s16 goal;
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

static const s64 freq[] = { 1548000000 };
static const struct v4l2_mbus_framefmt native = {
	.width = 4048,
	.height = 3024,
	.field = V4L2_FIELD_NONE,
	.code = MEDIA_BUS_FMT_SRGGB10_1X10,
	.colorspace = V4L2_COLORSPACE_RAW,
};

static int write_byte(struct imx650 *cam, u16 addr, u8 val)
{
	u8 data[] = { addr >> 8, (u8)addr, val };
	int ret = i2c_master_send(cam->client, data, sizeof(data));

	return ret == sizeof(data) ? 0 : ret < 0 ? ret : -EIO;
}

#define PDX234_HBLANK (5728 - 4048)
#define PDX234_VBLANK (5932 - 3024)

static int integration(struct imx650 *cam, u16 lines, u16 gain)
{
	u8 exp[] = { 0x01, 0x4d, 0, lines >> 8, lines & 255 };
	int ret;

	if (lines < 16 || lines > 5836 || gain < 256 || gain > 2048)
		return -ERANGE;
	ret = i2c_master_send(cam->client, exp, sizeof(exp));
	if (ret != sizeof(exp))
		return ret < 0 ? ret : -EIO;
	ret = write_byte(cam, 0x0149, 256 * (gain - 256) / gain);
	if (ret)
		return ret;
	if (gain != cam->gain)
		cam->gain_updates++;
	cam->updates++;
	return 0;
}

static int control(struct v4l2_ctrl *ctrl)
{
	struct imx650 *cam = container_of(ctrl->handler, struct imx650, ctrls);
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

static int camino_read(struct i2c_client *client, u8 chip, u16 reg, u8 *data,
		       int len)
{
	u8 pointer[] = { reg >> 8, reg };
	struct i2c_msg msg[] = {
		{ .addr = chip, .len = 2, .buf = pointer },
		{ .addr = chip, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	int ret;

	if (!len || len > 12)
		return -EINVAL;
	ret = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
	return ret == ARRAY_SIZE(msg) ? 0 : ret < 0 ? ret : -EIO;
}

/* LGI12BC0 calibrated AF references, not mechanical end stops. */
#define AF_REF 255
#define AF_LOW 15
#define AF_HIGH 767

/* DW9841 one-shot initialization. Fixed round-trip only, no firmware writes. */
static int camino_power_cmd(struct i2c_client *client, u16 reg, u16 val)
{
	u8 bytes[] = { reg >> 8, reg, val >> 8, val };
	struct i2c_msg m = { .addr = 0x1c, .len = 4, .buf = bytes };
	int ret;

	if (!(reg == 0x72cf && val == 3) && !(reg == 0x72ce && val == 1) &&
	    !(reg == 0x72d2 && val == 0x4000) &&
	    !(reg == 0x70c1 && (val >= AF_LOW && val <= AF_HIGH)) &&
	    !(reg == 0x71d2 && val == 0x4000) &&
	    !(reg == 0x70c0 && (s16)val >= -1285 && (s16)val <= 1720) &&
	    !(reg == 0xebf1 && val == 0x56fa) && !(reg == 0x70aa && val == 1) &&
	    !((reg == 0x7012 || reg == 0x7011) && val <= 1) &&
	    !(val == 1 && (reg == 0xd002 || reg == 0xd001)) &&
	    !(val == 0 && (reg == 0xd001 || reg == 0xd000)))
		return -EINVAL;
	ret = i2c_transfer(client->adapter, &m, 1);
	usleep_range(200, 300);
	return ret == 1 ? 0 : ret < 0 ? ret : -EIO;
}

static int camino_status(struct i2c_client *client)
{
	static const u16 regs[] = { 0x7010, 0x70ee, 0x72d4, 0x70cc, 0x70cd,
				    0x70c8, 0x71d1, 0x72d1, 0x71d4 };
	u16 status[ARRAY_SIZE(regs)] = {};
	u8 buf[10];
	int i, j, ret;

	ret = camino_read(client, 0x1c, 0x7000, buf, 2);
	if (ret)
		return ret;
	dev_dbg(&client->dev, "imx650: camino id=%04x\n",
		get_unaligned_be16(buf));
	if (get_unaligned_be16(buf) != 0x9841)
		return -ENODEV;
	for (j = 0; j < 2; j++) {
		for (i = 0; i < ARRAY_SIZE(regs); i++) {
			ret = camino_read(client, 0x1c, regs[i], buf, 2);
			if (ret)
				return ret;
			status[i] = get_unaligned_be16(buf);
		}
		dev_dbg(&client->dev,
			"imx650: camino state=%04x,%04x,%04x focus=%d,%d zoom=%d hall=%d,%d,%d\n",
			status[0], status[1], status[2], (s16)status[3],
			(s16)status[4], (s16)status[5], (s16)status[6],
			(s16)status[7], (s16)status[8]);
		if (!j)
			msleep(20);
	}
	for (i = 0; i < 2; i++) {
		ret = camino_read(client, 0x1c, 0x7085 + i * 5, buf,
				  sizeof(buf));
		if (ret)
			return ret;
		dev_dbg(&client->dev,
			"imx650: camino limits%d=%d,%d,%d,%d,%d\n", i,
			(s16)get_unaligned_be16(buf),
			(s16)get_unaligned_be16(buf + 2),
			(s16)get_unaligned_be16(buf + 4),
			(s16)get_unaligned_be16(buf + 6),
			(s16)get_unaligned_be16(buf + 8));
	}
	return 0;
}

/*
 * LGI12BC0 getZoomDac. Knots are the native Sony argument units.
 * Reject unsupported inputs instead of treating DAC zero as an error.
 * Interpolate signed positions, then truncate toward zero.
 */
static int camino_zoom_code(const s16 *curve, int request, s16 *value)
{
	static const int knot[] = { 1022, 1071, 1127, 1176, 1230,
				    1281, 1335, 1393, 1450 };
	int i, width, num;

	if (request < knot[0] || request > knot[8])
		return -ERANGE;
	for (i = 0; i < 9; i++)
		if (curve[i] < -2048 || curve[i] > 2047 ||
		    (i && curve[i] <= curve[i - 1]))
			return -EINVAL;
	for (i = 1; i < 9; i++) {
		if (request > knot[i])
			continue;
		width = knot[i] - knot[i - 1];
		num = curve[i - 1] * (knot[i] - request);
		num += curve[i] * (request - knot[i - 1]);
		*value = num / width;
		return 0;
	}
	return -ERANGE;
}

/* Confirm the Sony status mask and measured starting position each time. */
static int camino_check_pos(struct i2c_client *client, int target, bool *near)
{
	const u16 reg[] = { 0x7010, 0x70c8, 0x71d1, 0x72d1,
			    0x70c0, 0x71c1, 0x72c1 };
	u16 data[ARRAY_SIZE(reg)];
	int i, ret;
	u8 buf[2];

	for (i = 0; i < ARRAY_SIZE(reg); i++) {
		ret = camino_read(client, 0x1c, reg[i], buf, 2);
		if (ret)
			return ret;
		data[i] = get_unaligned_be16(buf);
	}
	dev_dbg(&client->dev,
		"imx650: camino request=%d reported=%d state=%04x hall=%d,%d latch=%d axes=%d,%d\n",
		target, (s16)data[1], data[0], (s16)data[2], (s16)data[3],
		(s16)data[4], (s16)data[5], (s16)data[6]);
	if ((data[0] & 0xf003) != 0x1001 || (s16)data[4] != target ||
	    abs((int)(s16)data[2]) > 512 || abs((int)(s16)data[3]) > 512)
		return -ERANGE;
	/*
	 * Only a completed, otherwise healthy sample may request a sooner
	 * re-read. A transient bus error must retain its original delay.
	 */
	if (near)
		*near = abs((s16)data[1] - target) <= 5;
	return abs((s16)data[1] - target) > 2 ? -EAGAIN : 0;
}

/*
 * onMoveFocalLength, 42 at 16666 us and 108 at 33333 us both encode (2,1).
 * Retain the tested short legs for ends, startup, and parking.
 */
#define ZLINK_STEP 108
static int camino_step(struct i2c_client *client, int value, int distance)
{
	u8 speed[] = { 0x71, 0xce, 0, 2, 0, 3 };
	struct i2c_msg m = { .addr = 0x1c, .len = sizeof(speed), .buf = speed };
	int ret;

	if (distance == 42 || distance == ZLINK_STEP)
		speed[5] = 1;
	if (value < -1285 || value > 1720)
		return -ERANGE;
	ret = i2c_transfer(client->adapter, &m, 1);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	usleep_range(200, 300);
	ret = camino_power_cmd(client, 0x71d2, 0x4000);
	if (!ret)
		ret = camino_power_cmd(client, 0x70c0, (u16)value);
	return ret;
}

/*
 * DW9841 onInitActuator 10d77c..10d964. Five signed Q12 coefficients.
 * The SM8550 CCI limit is 11 bytes including register address. Split at
 * a 16-bit word boundary. Require the factory input and output to agree.
 */
static int camino_scales(struct i2c_client *client)
{
	u8 a[10], b[10], table[10], readback[10];
	u8 first[10] = { 0x70, 0x97 }, last[4] = { 0x70, 0x9b };
	struct i2c_msg msgs[] = {
		{ .addr = 0x1c, .len = sizeof(first), .buf = first },
		{ .addr = 0x1c, .len = sizeof(last), .buf = last },
	};
	int ret, i;

	ret = camino_read(client, 0x1c, 0x7085, a, sizeof(a));
	if (ret)
		return ret;
	ret = camino_read(client, 0x1c, 0x708a, b, sizeof(b));
	if (ret)
		return ret;
	for (i = 0; i < 10; i += 2) {
		int diff = (s16)get_unaligned_be16(a + i) -
			   (s16)get_unaligned_be16(b + i);

		if (abs(diff) < 128 || abs(diff) > 4095)
			return -ERANGE;
		put_unaligned_be16((1023 * 4096) / diff, table + i);
	}
	memcpy(first + 2, table, 8);
	memcpy(last + 2, table + 8, 2);
	for (i = 0; i < ARRAY_SIZE(msgs); i++) {
		ret = i2c_transfer(client->adapter, &msgs[i], 1);
		if (ret != 1)
			return ret < 0 ? ret : -EIO;
		usleep_range(200, 300);
	}
	ret = camino_read(client, 0x1c, 0x7097, readback, sizeof(readback));
	if (ret)
		return ret;
	if (memcmp(table, readback, sizeof(table)))
		return -EBADMSG;
	dev_dbg(&client->dev, "imx650: camino coefficients verified=5\n");
	return 0;
}

static int camino_check_idle(struct i2c_client *client)
{
	u8 buf[2];
	int ret, i;
	u16 state = 0;

	ret = camino_read(client, 0x1c, 0x7000, buf, 2);
	if (ret || get_unaligned_be16(buf) != 0x9841)
		return ret ?: -ENODEV;
	ret = camino_read(client, 0x1c, 0x7010, buf, 2);
	if (ret || get_unaligned_be16(buf))
		return ret ?: -EBUSY;
	ret = camino_power_cmd(client, 0x7012, 1);
	if (!ret)
		ret = camino_power_cmd(client, 0x7011, 1);
	if (!ret)
		ret = camino_power_cmd(client, 0xebf1, 0x56fa);
	if (!ret)
		ret = camino_power_cmd(client, 0x70aa, 1);
	if (!ret)
		ret = camino_scales(client);
	for (i = 0; !ret && i < 30; i++) {
		usleep_range(2000, 2400);
		ret = camino_read(client, 0x1c, 0x7010, buf, 2);
		if (ret)
			break;
		state = get_unaligned_be16(buf);
		if ((state & 0xf003) == 0x1001)
			break;
	}
	if (!ret && (state & 0xf003) != 0x1001)
		ret = -ETIMEDOUT;
	dev_dbg(&client->dev, "imx650: camino idle=%04x sample=%d rc=%d\n",
		state, i, ret);
	if (!ret)
		ret = camino_status(client);
	return ret ?: camino_check_pos(client, 0, NULL);
}

/*
 * The two calibration traces correspond to focus codes 255 and 767
 * on this particular module. Below 255, check every 16 codes against the linear continuation.
 */
static int axis_check(struct imx650 *cam, int z, int p, int y, bool *marginal)
{
	const s16 *x = cam->zoom_curve;
	int i, width, lo, hi, predicted;

	if (p < AF_LOW || p > AF_HIGH || z < x[0] || z > x[8])
		return -ERANGE;
	for (i = 1; i < 9 && z > x[i]; i++)
		;
	width = x[i] - x[i - 1];
	if (width <= 0)
		return -EINVAL;
	lo = cam->lower[i - 1] +
	     DIV_ROUND_CLOSEST((z - x[i - 1]) *
				       (cam->lower[i] - cam->lower[i - 1]),
			       width);
	hi = cam->upper[i - 1] +
	     DIV_ROUND_CLOSEST((z - x[i - 1]) *
				       (cam->upper[i] - cam->upper[i - 1]),
			       width);
	if (hi - lo < 330 || hi - lo > 385)
		return -ERANGE;
	predicted = lo + DIV_ROUND_CLOSEST((p - AF_REF) * (hi - lo),
					   AF_HIGH - AF_REF);
	/*
	 * Short-end transients may request one more stationary sample.
	 * The return criterion below stays at eight codes, on every read.
	 */
	if (marginal && (abs(y - predicted) == 9 ||
			 (p == 512 && z < x[1] && abs(y - predicted) == 10) ||
			 (p == AF_REF && z < x[1] && abs(y - predicted) > 9 &&
			  abs(y - predicted) <= 13)))
		*marginal = true;
	return abs(y - predicted) > 8 ? -ERANGE : 0;
}

/* DW9841. Sony onMoveFocus, constant-speed branch (1.25 codes/ms). */
static int focus_read(struct imx650 *cam, int expected, bool *drift,
		      bool *marginal, bool through_probe)
{
	const u16 regs[] = { 0x7010, 0x71d4, 0x72d4, 0x70c1, 0x70cc,
			     0x70cd, 0x70c8, 0x71c1, 0x72c1, 0x72d2 };
	u16 v[ARRAY_SIZE(regs)];
	u8 data[2];
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = camino_read(cam->client, 0x1c, regs[i], data, 2);
		if (ret)
			return ret;
		v[i] = get_unaligned_be16(data);
	}
	dev_dbg(&cam->client->dev,
		"imx650: camino AF n=%u goal=%d latch=%u read=%u,%u zoom=%d xy=%d,%d status=%04x,%04x,%04x mode=%04x\n",
		cam->frames, expected, v[3], v[4], v[5], (s16)v[6], (s16)v[7],
		(s16)v[8], v[0], v[1], v[2], v[9]);
	/*
	 * The actuator status at 0x72d4 includes two state bits.
	 * Permit an early continuation only for our observed quiet value.
	 * Other values defer to normal sampling with the same tolerances.
	 */
	if (through_probe && (v[2] != 0x2000 || v[9] != 0x4000))
		return -ERANGE;
	if (expected < 127 &&
	    (abs((int)v[4] - expected) > 4 || abs((int)v[5] - expected) > 4))
		return -ERANGE;
	if ((v[0] & 0xf003) != 0x1001 || !(v[1] & 0x2000) || v[3] != expected ||
	    abs((int)v[4] - expected) > 12 || abs((int)v[5] - expected) > 12 ||
	    abs((int)(s16)v[7] - cam->goal) > 12 ||
	    abs((int)(s16)v[8]) > 1800 ||
	    axis_check(cam, cam->goal, expected, (s16)v[8],
		       abs((int)(s16)v[6] - cam->goal) <= 6 ? marginal : NULL))
		return -ERANGE;
	if (abs((int)(s16)v[6] - cam->goal) > 6) {
		if (drift && abs((int)(s16)v[6] - cam->goal) <= 8)
			*drift = true;
		return -ERANGE;
	}
	return 0;
}

static int focus_position(struct imx650 *cam, int expected)
{
	return focus_read(cam, expected, NULL, NULL, false);
}

/*
 * During STREAMOFF only, re-read one isolated zoom deviation without
 * moving either lens. The second sample must pass every original check.
 */
static int park_position(struct imx650 *cam, int expected)
{
	bool drift = false;
	int ret;

	ret = focus_read(cam, expected, &drift, NULL, false);
	if (!drift)
		return ret;
	msleep(50);
	ret = focus_position(cam, expected);
	dev_dbg(&cam->client->dev,
		"imx650: park recheck goal=%d zoom=%d rc=%d\n", expected,
		cam->goal, ret);
	return ret;
}

static int focus_drive(struct imx650 *cam, u16 goal)
{
	struct i2c_client *client = cam->client;
	int ret;

	if (!cam->servo_on || !cam->focus_enabled || goal < AF_LOW ||
	    goal > AF_HIGH)
		return -EINVAL;
	ret = camino_power_cmd(client, 0x72cf, 3);
	if (!ret)
		ret = camino_power_cmd(client, 0x72ce, 1);
	if (!ret)
		ret = camino_power_cmd(client, 0x72d2, 0x4000);
	if (!ret) {
		if (goal != 512)
			cam->focus_moved = true;
		ret = camino_power_cmd(client, 0x70c1, goal);
	}
	return ret;
}

/*
 * Native focal arguments are Sony firmware units. The calibrated curve is
 * strictly increasing. DAC zero is the park position, not the short end.
 */
#define NATIVE_MIN 1022
#define NATIVE_MAX 1450
#define ZSTEP 42

static unsigned int zoom_wait(const struct imx650 *cam, int next)
{
	/*
	 * At the short end the secondary axis can still be settling
	 * at 44 ms in a diagnostic sweep. Use the live 62 ms guard
	 * before the first read. Keep every position check intact.
	 */
	if (!cam->focus_enabled)
		return 44;
	if (next - cam->zoom_curve[0] <= 3 * ZSTEP ||
	    cam->zoom_curve[8] - next <= 4 * ZSTEP)
		return 62;
	return 51;
}

/*
 * 255 is the measured lower calibration line. Stay on that line
 * for a live zoom from close focus, never extrapolate during zoom.
 * Startup and shutdown use the original park code.
 */
static int zoom_anchor(const struct imx650 *cam)
{
	return cam->z_ref && cam->focus_enabled ? AF_REF : 512;
}

/*
 * Pick the established 255 rail for long traversals even if the last
 * focus was above it. At most 257 extra focus codes in either direction.
 * Include the default mid-focus position for drags that start with
 * a short step. Keep startup and mid-leg retargeting rules intact.
 */
static bool use_lower_line(int focus, int start, int dest)
{
	return focus <= (AF_LOW + AF_HIGH) / 2 ||
	       abs(dest - start) >= 16 * ZLINK_STEP;
}

static void zoom_select(struct imx650 *cam, int dest)
{
	/* A reversal changes only the destination, not an in-flight anchor. */
	if (!cam->combined || cam->zoom_ready)
		cam->z_ref = cam->combined && cam->zoom_ready && cam->moves &&
			     use_lower_line(cam->focus_goal, cam->goal, dest);
}

/*
 * Only combine travel between verified samples on the lower calibration
 * line. Both ends of a longer leg must be inside the 51 ms region.
 */
static int zoom_delta(const struct imx650 *cam, int dest)
{
	int delta = dest - cam->goal;
	int trial = delta < 0 ? -ZLINK_STEP : ZLINK_STEP;

	if (zoom_anchor(cam) == AF_REF && abs(delta) >= ZLINK_STEP &&
	    zoom_wait(cam, cam->goal) == 51 &&
	    zoom_wait(cam, cam->goal + trial) == 51)
		return trial;
	return clamp(delta, -ZSTEP, ZSTEP);
}

static int zoom_leg(struct imx650 *cam, int dest)
{
	int step = zoom_delta(cam, dest);
	int next = cam->goal + step;
	unsigned long start;
	int ret;

	if (!step || dest < cam->zoom_curve[0] || dest > cam->zoom_curve[8] ||
	    !cam->servo_on || cam->focus_goal != zoom_anchor(cam) ||
	    cam->pending)
		return -EINVAL;
	ret = camino_step(cam->client, next, abs(step));
	if (ret)
		return ret;
	cam->goal = next;
	cam->outward = next != 0;
	/*
	 * Do not sample at the first possible frame. Both axes take
	 * longer to settle near the ends of this module's travel.
	 * Leave the synchronous return path on its original schedule.
	 */
	start = jiffies;
	cam->settle = start + msecs_to_jiffies(zoom_wait(cam, next));
	/*
	 * Slow down into the first calibration interval to avoid
	 * a transient on the first short leg after a long traverse.
	 */
	if (zoom_anchor(cam) == AF_REF && step < 0 && step >= -ZSTEP &&
	    next < cam->zoom_curve[1])
		cam->settle = start + msecs_to_jiffies(66);
	cam->link_direction = 0;
	/*
	 * Allow 47 ms before probing an inner 108-code through leg.
	 * Keep the original deadline for a retarget, stop or unsettled read.
	 * Require full feedback on both axes before continuing.
	 */
	if (abs(step) == ZLINK_STEP &&
	    abs(zoom_delta(cam, dest)) == ZLINK_STEP) {
		cam->link_direction = step;
		cam->link_normal = cam->settle;
		cam->settle = start + msecs_to_jiffies(47);
	}
	cam->startup_axis_retry = false;
	cam->ztries = 0;
	return 0;
}

static int zoom_home(struct imx650 *cam)
{
	int ret, i;

	if (time_before(jiffies, cam->settle))
		msleep(55);
	for (;;) {
		for (i = 0; i < 3; i++) {
			ret = camino_check_pos(cam->client, cam->goal, NULL);
			if (ret != -EAGAIN)
				break;
			msleep(45);
		}
		if (ret)
			return ret;
		ret = park_position(cam, 512);
		if (ret || !cam->goal)
			return ret;
		ret = zoom_leg(cam, 0);
		if (ret)
			return ret;
		msleep(52);
	}
}

/*
 * Only a complete, healthy near sample at the startup anchor may
 * schedule a final stationary read. Never accept a larger position error.
 */
static bool startup_recheck(int ret, bool near, int tries, int anchor,
			    bool hold, bool moved)
{
	return ret == -EAGAIN && near && tries == 2 && anchor == 512 && !hold &&
	       !moved;
}

/*
 * The parked group can lag the zoom axis at the short end on startup.
 * Allow one stationary remeasurement per leg.
 * Never turn a failed measurement into a successful position check.
 */
static bool axis_recheck(const struct imx650 *cam, int ret, bool marginal)
{
	if (ret != -ERANGE || !marginal || cam->ztries)
		return false;
	if (zoom_anchor(cam) == AF_REF)
		return !cam->hold_z;
	return !cam->moves && cam->focus_enabled && !cam->startup_axis_retry &&
	       cam->goal < cam->zoom_curve[1] &&
	       ((!cam->hold_z && cam->end_z < cam->goal) ||
		(cam->goal == cam->zoom_curve[0] && cam->end_z == cam->goal));
}

/*
 * At the short stop the low-focus axis can lag a small step.
 * Leave the ordinary retry budget and position checks unchanged.
 */
static unsigned int focus_retry_ms(const struct imx650 *cam, bool marginal)
{
	if (marginal && cam->zoom_ready && cam->goal == cam->zoom_curve[0] &&
	    cam->focus_goal >= AF_LOW && cam->focus_goal < 127)
		return 86;
	return 36;
}

/*
 * One small nonblocking leg per settle interval. Replacing the ultimate
 * goal never interrupts a leg, even if a tap arrives during the scan.
 */
static void focus_step(struct imx650 *cam)
{
	int ret, delta, goal;

	if (cam->af_error || cam->frames < 6)
		return;
	if (cam->pending) {
		bool marginal = false;

		if (time_before(jiffies, cam->settle))
			return;
		ret = focus_read(cam, cam->focus_goal, NULL, &marginal, false);
		if (ret == -ERANGE && !cam->retried) {
			cam->lens_retries++;
			cam->retried = true;
			cam->settle =
				jiffies +
				msecs_to_jiffies(focus_retry_ms(cam, marginal));
			return;
		}
		if (ret)
			goto fail;
		cam->pending = false;
		cam->focus_moved = cam->focus_goal != 512;
	}
	/*
	 * Complete any in-flight focus leg first. Fold repeated zoom changes
	 * into the latest target without reversing a moving motor.
	 */
	if (cam->combined && !cam->zoom_ready &&
	    cam->focus_goal == zoom_anchor(cam)) {
		bool near = false, marginal = false;

		if (cam->frames < cam->start_z ||
		    time_before(jiffies, cam->settle))
			return;
		if (cam->z_trace && !cam->z_started) {
			cam->z_first = jiffies;
			cam->z_started = true;
		}
		if (cam->link_direction) {
			int dir = cam->link_direction;

			cam->link_direction = 0;
			if (time_before(jiffies, cam->link_normal)) {
				if (zoom_delta(cam, cam->end_z) != dir) {
					cam->settle = cam->link_normal;
					return;
				}
				cam->link_checks++;
				ret = camino_check_pos(cam->client, cam->goal,
						       NULL);
				if (ret) {
					cam->settle = cam->link_normal;
					if (ret == -EAGAIN)
						return;
					goto fail;
				}
				ret = focus_read(cam, AF_REF, NULL, NULL, true);
				if (ret) {
					cam->settle = cam->link_normal;
					if (ret == -ERANGE)
						return;
					goto fail;
				}
				cam->link_ok++;
				goto confirmed;
			}
		}
		ret = camino_check_pos(cam->client, cam->goal, &near);
		/*
		 * Track complete near samples only, never an I/O retry or
		 * a recovery of the other axis. The first read of every leg
		 * starts a new sequence, including after a retarget.
		 */
		if (!cam->ztries)
			cam->live_near = cam->goal != cam->end_z &&
					 zoom_anchor(cam) == AF_REF &&
					 !cam->hold_z &&
					 zoom_wait(cam, cam->goal) == 51;
		cam->live_near &= ret == -EAGAIN && near;
		if (ret == -EAGAIN && cam->ztries < 2) {
			/*
			 * Two standard re-reads with a cumulative 100 ms budget.
			 * Never issue a move until both position checks pass.
			 */
			unsigned int delay = 50;

			if (near && !cam->ztries) {
				delay = 20;
				cam->early_pending = true;
				cam->early_reads++;
			} else if (cam->early_pending) {
				delay = 80;
				cam->early_pending = false;
			}
			cam->ztries++;
			cam->lens_retries++;
			cam->settle = jiffies + msecs_to_jiffies(delay);
			return;
		}
		/*
		 * A stationary extra read after three near misses on a
		 * through leg. No new command until both axes pass, even
		 * when the reported error is only one code over tolerance.
		 */
		if (cam->live_near && cam->ztries == 2 &&
		    cam->goal != cam->end_z && !cam->hold_z &&
		    zoom_anchor(cam) == AF_REF) {
			dev_dbg(&cam->client->dev,
				"imx650: live recheck z=%d\n", cam->goal);
			cam->ztries++;
			cam->lens_retries++;
			cam->settle = jiffies + msecs_to_jiffies(47);
			return;
		}
		if (startup_recheck(ret, near, cam->ztries, zoom_anchor(cam),
				    cam->hold_z, cam->moves != 0)) {
			dev_dbg(&cam->client->dev,
				"imx650: startup recheck z=%d\n", cam->goal);
			cam->ztries++;
			cam->lens_retries++;
			cam->settle = jiffies + msecs_to_jiffies(47);
			return;
		}
		if (!ret)
			ret = focus_read(cam, zoom_anchor(cam), NULL, &marginal,
					 false);
		/*
		 * One stationary recheck for a transient miss on the calibrated
		 * axis, only after a healthy zoom sample. Consume the last
		 * retry so a second failure cannot schedule another attempt.
		 */
		if (axis_recheck(cam, ret, marginal)) {
			dev_dbg(&cam->client->dev,
				"imx650: axis recheck z=%d\n", cam->goal);
			if (zoom_anchor(cam) == AF_REF) {
				cam->ztries = 2;
			} else {
				cam->startup_axis_retry = true;
				cam->ztries = 3;
				if (cam->hold_z)
					cam->hold_z = cam->frames + 3;
			}
			cam->lens_retries++;
			cam->settle = jiffies + msecs_to_jiffies(50);
			return;
		}
		if (ret)
			goto fail;
confirmed:
		if (cam->early_pending)
			cam->early_ok++;
		cam->early_pending = false;
		cam->ztries = 0;
		if (cam->goal != cam->end_z) {
			cam->z_legs++;
			ret = zoom_leg(cam, cam->end_z);
			if (ret)
				goto fail;
			return;
		}
		if (!cam->hold_z) {
			cam->hold_z = cam->frames + 3;
			dev_dbg(&cam->client->dev,
				"imx650: zoom locked n=%u goal=%d\n",
				cam->frames, cam->goal);
		}
		if (cam->frames < cam->hold_z)
			return;
		cam->z_ready = jiffies;
		cam->zoom_ready = true;
	}
	goal = cam->combined && !cam->zoom_ready ? zoom_anchor(cam) :
						   cam->target;
	if (goal == cam->focus_goal) {
		if (cam->z_trace && cam->zoom_ready) {
			dev_dbg(&cam->client->dev,
				"imx650: link z=%d,%d af=%d,%d via=%d steps=%u pre=%u travel=%u post=%u\n",
				cam->z_from, cam->goal, cam->af_from, goal,
				zoom_anchor(cam), cam->z_legs,
				jiffies_to_msecs(cam->z_first - cam->z_start),
				jiffies_to_msecs(cam->z_ready - cam->z_first),
				jiffies_to_msecs(jiffies - cam->z_ready));
			cam->z_trace = false;
		}
		return;
	}
	if (!cam->moves) {
		if (cam->init_tries && time_before(jiffies, cam->settle))
			return;
		ret = focus_position(cam, 512);
		if (ret == -ERANGE && cam->init_tries++ < 2) {
			cam->settle = jiffies + msecs_to_jiffies(36);
			return;
		}
		if (ret)
			goto fail;
	}
	delta = clamp(goal - cam->focus_goal, -96, 96);
	if ((int)cam->focus_goal + delta < AF_REF && delta < 0)
		delta = cam->focus_goal > AF_REF ?
				AF_REF - (int)cam->focus_goal :
				max(delta, cam->focus_goal <= 127 ? -8 : -16);
	ret = focus_drive(cam, cam->focus_goal + delta);
	if (ret)
		goto fail;
	cam->focus_goal += delta;
	cam->moves++;
	cam->pending = true;
	cam->retried = false;
	cam->settle = jiffies + msecs_to_jiffies(abs(delta) + 20);
	return;
fail:
	cam->af_error = ret;
	dev_err(&cam->client->dev, "imx650: focus command=%u rc=%d\n",
		cam->target, ret);
}

/*
 * A fresh frame can authorize one deadline check. Do not chain work
 * from the timer, drive a stalled stream or count a timer as a frame.
 * A late frame or a new target may already have consumed the deadline.
 * All three entry points serialize with STREAMOFF under cam->lock.
 */
static bool lens_waiting(const struct imx650 *cam)
{
	return cam->pending || (cam->combined && !cam->zoom_ready &&
				cam->focus_goal == zoom_anchor(cam) &&
				!cam->hold_z && cam->frames >= cam->start_z);
}

static void focus_tick(struct imx650 *cam)
{
	unsigned long now = jiffies;

	lockdep_assert_held(&cam->lock);
	if (!cam->af_error && cam->frames >= 6 && lens_waiting(cam) &&
	    time_after_eq(now, cam->settle) && cam->lens_due == cam->settle) {
		u32 late = jiffies_to_msecs(now - cam->settle);

		cam->lens_frames++;
		cam->lens_late += late;
		cam->lens_longest = max(cam->lens_longest, late);
		cam->lens_due = cam->settle - 1;
	}
	focus_step(cam);
}

static void lens_deadline(struct work_struct *work)
{
	struct imx650 *cam =
		container_of(to_delayed_work(work), struct imx650, lens_work);
	unsigned long now;

	mutex_lock(&cam->lock);
	now = jiffies;
	if (cam->active && !cam->failed && cam->cci_held && cam->servo_on &&
	    cam->focus_enabled && !cam->af_error &&
	    cam->lens_due == cam->settle && time_after_eq(now, cam->settle) &&
	    time_before(now, cam->last_frame + msecs_to_jiffies(35)) &&
	    lens_waiting(cam)) {
		cam->lens_timers++;
		focus_tick(cam);
	}
	mutex_unlock(&cam->lock);
}

static int lens_control(struct v4l2_ctrl *ctrl)
{
	struct imx650 *cam =
		container_of(ctrl->handler, struct imx650, lens_ctrls);

	lockdep_assert_held(&cam->lock);
	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE &&
	    ctrl->id != V4L2_CID_ZOOM_ABSOLUTE)
		return -EINVAL;
	if (!cam->active || !cam->cci_held || cam->failed)
		return -EPIPE;
	if (!cam->servo_on || !cam->focus_enabled)
		return ctrl->val == 512 ? 0 : -EAGAIN;
	if (ctrl->id == V4L2_CID_ZOOM_ABSOLUTE) {
		s16 dest;
		int ret;

		ret = camino_zoom_code(cam->zoom_curve, ctrl->val, &dest);
		if (ret)
			return ret;
		if (cam->combined && cam->end_z == dest)
			return cam->af_error;
		zoom_select(cam, dest);
		cam->combined = true;
		cam->z_trace = true;
		cam->z_started = false;
		cam->z_legs = 0;
		cam->z_from = cam->goal;
		cam->af_from = cam->focus_goal;
		cam->z_start = jiffies;
		cam->end_z = dest;
		cam->start_z = 6;
		cam->hold_z = 0;
		cam->zoom_ready = false;
		return cam->af_error;
	}
	if (ctrl->val < cam->af_floor)
		return -ERANGE;
	cam->target = ctrl->val;
	focus_tick(cam);
	return cam->af_error;
}

static int lens_status(struct v4l2_ctrl *ctrl)
{
	struct imx650 *cam =
		container_of(ctrl->handler, struct imx650, lens_ctrls);

	lockdep_assert_held(&cam->lock);
	if (ctrl->id != V4L2_CID_AUTO_FOCUS_STATUS)
		return -EINVAL;
	if (!cam->active)
		ctrl->val = V4L2_AUTO_FOCUS_STATUS_IDLE;
	else if (cam->af_error)
		ctrl->val = V4L2_AUTO_FOCUS_STATUS_FAILED;
	else if ((cam->combined && !cam->zoom_ready) || cam->pending ||
		 cam->target != cam->focus_goal)
		ctrl->val = V4L2_AUTO_FOCUS_STATUS_BUSY;
	else
		ctrl->val = V4L2_AUTO_FOCUS_STATUS_REACHED;
	return 0;
}

static const struct v4l2_ctrl_ops focus_ops = { .s_ctrl = lens_control,
						.g_volatile_ctrl =
							lens_status };
static const struct v4l2_subdev_ops lens_ops = {};

static int lens_register(struct v4l2_subdev *sd)
{
	struct imx650 *cam = container_of(sd, struct imx650, sd);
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
	struct imx650 *cam = container_of(sd, struct imx650, sd);

	v4l2_device_unregister_subdev(&cam->lens);
}

static const struct v4l2_subdev_internal_ops sensor_internal_ops = {
	.registered = lens_register,
	.unregistered = lens_unregister,
};

static void lens_cleanup(struct imx650 *cam)
{
	media_entity_cleanup(&cam->lens.entity);
	v4l2_ctrl_handler_free(&cam->lens_ctrls);
}

static int lens_prepare(struct imx650 *cam)
{
	struct v4l2_subdev *lens = &cam->lens;
	struct v4l2_ctrl_handler *h = &cam->lens_ctrls;
	struct i2c_client *client = cam->client;
	struct v4l2_ctrl *focus, *status, *zoom;
	int ret;

	cam->motor =
		devm_i2c_new_dummy_device(&client->dev, client->adapter, 0x1c);
	if (IS_ERR(cam->motor))
		return PTR_ERR(cam->motor);
	v4l2_subdev_init(lens, &lens_ops);
	lens->dev = &cam->motor->dev;
	lens->flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	lens->entity.function = MEDIA_ENT_F_LENS;
	snprintf(lens->name, sizeof(lens->name), "dw9841 %d-001c",
		 client->adapter->nr);
	ret = media_entity_pads_init(&lens->entity, 0, NULL);
	if (ret)
		return ret;
	v4l2_ctrl_handler_init(h, 3);
	h->lock = &cam->lock;
	focus = v4l2_ctrl_new_std(h, &focus_ops, V4L2_CID_FOCUS_ABSOLUTE,
				  AF_LOW, AF_HIGH, 1, 512);
	zoom = v4l2_ctrl_new_std(h, &focus_ops, V4L2_CID_ZOOM_ABSOLUTE,
				 NATIVE_MIN, NATIVE_MAX, 1, 1199);
	status = v4l2_ctrl_new_std(h, &focus_ops, V4L2_CID_AUTO_FOCUS_STATUS, 0,
				   7, 0, V4L2_AUTO_FOCUS_STATUS_IDLE);
	if (h->error) {
		ret = h->error;
		lens_cleanup(cam);
		return ret;
	}
	/* Hardware resets on each STREAMON, even if the last goal is unchanged. */
	focus->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	zoom->flags |= V4L2_CTRL_FLAG_EXECUTE_ON_WRITE;
	status->flags |= V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_READ_ONLY;
	lens->ctrl_handler = h;
	cam->sd.internal_ops = &sensor_internal_ops;
	return 0;
}

static int camino_finish(struct imx650 *cam)
{
	struct i2c_client *client = cam->client;
	int ret = 0, a, b, c, d, zret;
	u16 last = cam->focus_goal;

	if (!cam->servo_on)
		return 0;
	if (cam->link_direction) {
		cam->settle = cam->link_normal;
		cam->link_direction = 0;
	}
	if (cam->pending) {
		msleep(125);
		ret = park_position(cam, cam->focus_goal);
		cam->pending = false;
	}
	/*
	 * STREAMOFF can arrive between zoom legs, including a step to zero.
	 * Check both axes before changing focus for shutdown.
	 */
	if (!ret && cam->z_ref && !cam->zoom_ready &&
	    cam->focus_goal == AF_REF) {
		int i;

		if (time_before(jiffies, cam->settle))
			msleep(100);
		for (i = 0; i < 3; i++) {
			ret = camino_check_pos(client, cam->goal, NULL);
			if (ret != -EAGAIN)
				break;
			msleep(50);
		}
		if (!ret)
			ret = park_position(cam, AF_REF);
	} else if (cam->outward && !cam->zoom_ready &&
		   time_before(jiffies, cam->settle)) {
		msleep(65);
	}
	while (!ret && cam->focus_moved &&
	       abs((int)cam->focus_goal - 512) > 96) {
		int next = cam->focus_goal < 512 ? cam->focus_goal + 96 :
						   cam->focus_goal - 96;

		ret = focus_drive(cam, next);
		if (ret)
			break;
		msleep(120);
		cam->focus_goal = next;
		ret = park_position(cam, next);
		if (ret)
			break;
	}
	if (cam->focus_moved && !ret) {
		ret = focus_drive(cam, 512);
		if (!ret) {
			msleep(130);
			cam->focus_goal = 512;
			ret = park_position(cam, 512);
		}
	}
	if (cam->focus_enabled)
		dev_dbg(&client->dev,
			"imx650: focus moves=%u last=%u park=%d\n", cam->moves,
			last, ret);
	cam->focus_enabled = false;
	cam->focus_moved = false;
	if (cam->outward && !ret) {
		zret = zoom_home(cam);
		if (!ret)
			ret = zret;
	}
	a = camino_power_cmd(client, 0x7012, 0);
	b = camino_power_cmd(client, 0x7011, 0);
	usleep_range(1000, 1500);
	c = camino_power_cmd(client, 0xd001, 0);
	d = camino_power_cmd(client, 0xd000, 0);
	cam->servo_on = false;
	cam->outward = false;
	dev_dbg(&client->dev, "imx650: camino finish=%d off=%d,%d,%d,%d\n", ret,
		a, b, c, d);
	return ret ?: a ?: b ?: c ?: d;
}

static void camino_frame(struct imx650 *cam)
{
	unsigned long now = jiffies;

	if (!cam->servo_on || !cam->focus_enabled)
		return;
	if (!cam->af_error && cam->frames >= 6 && lens_waiting(cam) &&
	    time_before(now, cam->settle)) {
		cam->lens_due = cam->settle;
		schedule_delayed_work(&cam->lens_work, cam->settle - now);
		return;
	}
	focus_tick(cam);
}

static int camino_start(struct imx650 *cam, const s16 *curve)
{
	struct i2c_client *client = cam->client;
	int ret;

	ret = camino_zoom_code(curve, 1202, &cam->goal);
	if (ret || cam->goal != 22)
		return -ERANGE;
	cam->goal = 0;
	if (curve[0] != -1285 || curve[8] != 1720)
		return -ERANGE;
	ret = camino_power_cmd(client, 0xd002, 1);
	if (!ret) {
		usleep_range(4000, 4500);
		ret = camino_power_cmd(client, 0xd001, 1);
	}
	if (!ret) {
		msleep(100);
		cam->servo_on = true;
		ret = camino_check_idle(client);
	}
	if (ret) {
		if (cam->servo_on)
			camino_finish(cam);
		else {
			camino_power_cmd(client, 0xd001, 0);
			camino_power_cmd(client, 0xd000, 0);
		}
	}
	return ret;
}

static int camino_start_lens(struct imx650 *cam)
{
	struct i2c_client *client = cam->client;
	u16 sum = 0;
	u8 *cal;
	int i, n, ret, err = -EINVAL;
	s16 table[9];

	cam->focus_goal = 512;
	cam->target = 512;
	cam->af_error = 0;
	cam->pending = false;
	cam->retried = false;
	cam->moves = 0;
	cam->startup_axis_retry = false;
	cam->af_floor = AF_LOW;
	cam->init_tries = 0;
	cam->end_z = 0;
	cam->settle = jiffies;
	cam->lens_due = cam->settle - 1;
	cam->lens_timers = 0;
	cam->lens_frames = 0;
	cam->lens_late = 0;
	cam->lens_longest = 0;
	cam->lens_retries = 0;
	cam->early_pending = false;
	cam->link_direction = 0;
	cam->link_checks = 0;
	cam->link_ok = 0;
	cam->early_reads = 0;
	cam->early_ok = 0;
	cam->start_z = 40;
	cam->hold_z = 0;
	cam->ztries = 0;
	cam->z_trace = false;
	cam->z_ref = false;
	cam->combined = false;
	cam->zoom_ready = false;
	cam->focus_enabled = true;
	if (cam->calibrated)
		return camino_start(cam, cam->zoom_curve);
	cal = kmalloc(0x1700, GFP_KERNEL);
	if (!cal)
		return -ENOMEM;
	for (i = 0; i < 0x1700; i += n) {
		n = min(12, 0x1700 - i);
		ret = camino_read(client, 0x53, 0x8000 + i, cal + i, n);
		if (ret) {
			err = ret;
			dev_dbg(&client->dev,
				"imx650: camino calibration read=%d offset=%x\n",
				ret, i);
			goto done;
		}
		if (!i && memcmp(cal, "LGI12BC0", 8)) {
			dev_dbg(&client->dev,
				"imx650: camino module mismatch\n");
			goto done;
		}
	}
	for (i = 0; i < 0x1700; i++)
		if (i < 80 || i >= 108)
			sum += cal[i];
	if (sum != get_unaligned_be16(cal + 80)) {
		dev_dbg(&client->dev, "imx650: camino checksum mismatch\n");
		goto done;
	}
	for (i = 1; i < 9; i++)
		if ((s16)get_unaligned_be16(cal + 0x16a0 + 2 * i) <=
		    (s16)get_unaligned_be16(cal + 0x169e + 2 * i))
			goto done;
	for (i = 0; i < 9; i++) {
		s16 z = get_unaligned_be16(cal + 0x16a0 + 2 * i);
		s16 a = get_unaligned_be16(cal + 0x16b2 + 2 * i);
		s16 b = get_unaligned_be16(cal + 0x16c4 + 2 * i);

		cam->lower[i] = b;
		cam->upper[i] = a;
		if (z < -2048 || z > 2047 || a - b < 330 || a - b > 385 ||
		    a > 2047 || b < -2048 ||
		    (i && (a <= cam->upper[i - 1] || b <= cam->lower[i - 1])))
			goto done;
	}
	for (i = 0; i < 9; i++)
		table[i] = get_unaligned_be16(cal + 0x16a0 + 2 * i);
	err = camino_start(cam, table);
	if (!err) {
		memcpy(cam->zoom_curve, table, sizeof(table));
		cam->calibrated = true;
	}
done:
	kfree_sensitive(cal);
	return err;
}

static long command(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct imx650 *cam = container_of(sd, struct imx650, sd);

	if (cmd != PDX234_FRAME_READ)
		return -ENOIOCTLCMD;
	mutex_lock(&cam->lock);
	if (cam->active) {
		cam->frames++;
		camino_frame(cam);
		cam->last_frame = jiffies;
	}
	mutex_unlock(&cam->lock);
	return 0;
}

static const struct v4l2_subdev_core_ops core_ops = { .command = command };

static int stop_sensor(struct imx650 *cam)
{
	int err = 0;

	cancel_delayed_work(&cam->lens_work);
	cam->lens_due = cam->settle - 1;
	if (cam->active && cam->focus_enabled)
		dev_dbg(&cam->client->dev,
			"imx650: settle checked=%u timed=%u late_ms=%u max_ms=%u retries=%u early=%u passed=%u link_checks=%u link_ok=%u\n",
			cam->lens_frames, cam->lens_timers, cam->lens_late,
			cam->lens_longest, cam->lens_retries, cam->early_reads,
			cam->early_ok, cam->link_checks, cam->link_ok);
	if (camino_finish(cam))
		err = -EIO;
	if (cam->active) {
		if (write_byte(cam, 0x0126, 0))
			err = -EIO;
		if (write_byte(cam, 0x0100, 0))
			err = -EIO;
		msleep(40);
		dev_dbg(&cam->client->dev,
			"imx650: dequeued=%u exposure_updates=%u gain_updates=%u\n",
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
			"imx650: cci released=%d suspended=%d\n", rc,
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

		if (cam->powered == 1) {
			gpiod_set_value_cansleep(cam->analog, 0);
			usleep_range(5000, 5500);
		}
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
	dev_dbg(&cam->client->dev, "imx650: shutdown=%d\n", err);
	return err;
}

static void expire(struct work_struct *work)
{
	struct imx650 *cam =
		container_of(to_delayed_work(work), struct imx650, watchdog);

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
		dev_err(&cam->client->dev, "imx650: deadline expired\n");
		cam->failed = true;
		stop_sensor(cam);
	}
	mutex_unlock(&cam->lock);
}

static int start_sensor(struct imx650 *cam)
{
	struct i2c_client *client = cam->client;
	u8 id[2] = {}, addr[] = { 0, 0 };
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

		if ((level && !(level == -EINVAL && i != 1)) ||
		    regulator_is_supported_voltage(cam->reg[i], rails[i].uv,
						   rails[i].uv) != 1)
			return -EBUSY;
	}
	ret = pinctrl_select_state(cam->pins, cam->stream);
	if (ret)
		return ret;
	usleep_range(10000, 10500);
	for (i = 0; i < ARRAY_SIZE(rails); i++) {
		if (i == 1) {
			gpiod_set_value_cansleep(cam->analog, 1);
			usleep_range(5000, 5500);
			if (gpiod_get_value_cansleep(cam->analog) != 1)
				return -EIO;
		}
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
	dev_dbg(&client->dev, "imx650: id=0x%02x%02x read=%d\n", id[0], id[1],
		ret);
	if (ret != 2 || id[0] != 0x06 || id[1] != 0x50)
		return ret < 0 ? ret : -ENODEV;
	ret = camino_start_lens(cam);
	if (ret)
		return ret;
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
		ret = write_byte(cam, 0x0129, 0);
	if (!ret)
		ret = write_byte(cam, 0x0126, 1);
	if (!ret)
		ret = check_byte(client, 0x0100, 1);
	if (!ret) {
		schedule_delayed_work(&cam->watchdog, msecs_to_jiffies(15500));
		dev_dbg(&client->dev, "imx650: stream=1 RAW10 mode\n");
	}
	return ret;
}

static int set_stream(struct v4l2_subdev *sd, int on)
{
	struct imx650 *cam = container_of(sd, struct imx650, sd);
	int ret = 0;

	if (!on)
		cancel_delayed_work_sync(&cam->watchdog);
	mutex_lock(&cam->lock);
	if (on && !cam->active) {
		ret = start_sensor(cam);
		if (ret) {
			dev_err(&cam->client->dev, "imx650: start error=%d\n",
				ret);
			cam->failed = true;
			stop_sensor(cam);
		}
	} else if (!on && cam->active) {
		ret = stop_sensor(cam);
	}
	mutex_unlock(&cam->lock);
	if (!on)
		cancel_delayed_work_sync(&cam->lens_work);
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
	struct imx650 *cam;
	struct v4l2_ctrl *link;
	struct v4l2_subdev *sd;
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_CSI2_CPHY };
	int i, ret;

	if (client->addr != 0x20)
		return -ENODEV;
	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus);
	fwnode_handle_put(ep);
	if (ret)
		return ret;
	if (bus.bus.mipi_csi2.num_data_lanes != 3 ||
	    bus.nr_of_link_frequencies != 1 ||
	    bus.link_frequencies[0] != freq[0])
		ret = -EINVAL;
	v4l2_fwnode_endpoint_free(&bus);
	if (ret)
		return ret;
	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	ret = pdx234_load_mode(dev, MODE_NAME, mode_hash, 4383, &cam->mode);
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
	cam->analog = devm_gpiod_get(dev, "vana2", GPIOD_OUT_LOW);
	if (IS_ERR(cam->analog))
		return PTR_ERR(cam->analog);
	cam->pins = devm_pinctrl_get(dev);
	if (IS_ERR(cam->pins))
		return PTR_ERR(cam->pins);
	cam->stream = pinctrl_lookup_state(cam->pins, "stream");
	cam->idle = pinctrl_lookup_state(cam->pins, "default");
	if (IS_ERR(cam->stream) || IS_ERR(cam->idle))
		return -EINVAL;
	mutex_init(&cam->lock);
	INIT_DELAYED_WORK(&cam->watchdog, expire);
	INIT_DELAYED_WORK(&cam->lens_work, lens_deadline);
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
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_PIXEL_RATE, 2040000000,
			  2040000000, 1, 2040000000);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_HBLANK, PDX234_HBLANK,
			  PDX234_HBLANK, 1, PDX234_HBLANK);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_VBLANK, PDX234_VBLANK,
			  PDX234_VBLANK, 1, PDX234_VBLANK);
	cam->lines = 5836;
	cam->gain = 256;
	v4l2_ctrl_new_std(&cam->ctrls, &controls, V4L2_CID_ANALOGUE_GAIN, 256,
			  2048, 1, 256);
	v4l2_ctrl_new_std(&cam->ctrls, &controls, V4L2_CID_EXPOSURE, 16, 5836,
			  1, 5836);
	v4l2_ctrl_new_std_menu(&cam->ctrls, NULL, V4L2_CID_CAMERA_ORIENTATION,
			       V4L2_CAMERA_ORIENTATION_EXTERNAL, 0,
			       V4L2_CAMERA_ORIENTATION_BACK);
	v4l2_ctrl_new_std(&cam->ctrls, NULL, V4L2_CID_CAMERA_SENSOR_ROTATION,
			  90, 90, 1, 90);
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
	if (!ret)
		return 0;
	lens_cleanup(cam);
clean_sensor:
	media_entity_cleanup(&sd->entity);
clean:
	v4l2_ctrl_handler_free(&cam->ctrls);
	return dev_err_probe(dev, ret, "imx650: registration failed\n");
}

static void detach(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	set_stream(sd, 0);
	lens_cleanup(container_of(sd, struct imx650, sd));
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static const struct of_device_id matches[] = { { .compatible =
							 "sony,pdx234-imx650" },
					       {} };
MODULE_DEVICE_TABLE(of, matches);

static struct i2c_driver imx650_drv = {
	.driver = { .name = "imx650",
		    .of_match_table = matches,
		    .suppress_bind_attrs = true,
		    .probe_type = PROBE_FORCE_SYNCHRONOUS },
	.probe = probe,
	.remove = detach,
};
module_i2c_driver(imx650_drv);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("PDX234 IMX650 Braun RAW10 sensor");
