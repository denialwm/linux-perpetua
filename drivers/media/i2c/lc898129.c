// SPDX-License-Identifier: GPL-2.0-only
/*
 * onsemi LC898129 autofocus and optical image stabilisation controller
 *
 * The LC898129 is a combined closed-loop autofocus and OIS controller with
 * 16-bit register addresses and 32-bit big-endian register values. It
 * shares the main camera module's power and reset with the sensor, so it
 * only answers while the sensor is powered and streaming.
 * The sensor driver takes the lens-focus device's runtime PM while it
 * streams, which powers the VCM/OIS rail and initialises this controller.
 *
 * Register map used (found by probing the controller and disassembling the
 * vendor camera HAL):
 *   0xf010  AF servo mode (7 once the firmware is running)
 *   0xf01a  AF target, command 0x0002 in the upper half, target in the lower
 *   0x8000  OIS firmware identity
 *   0x8004  OIS calibration id
 *   0xf100  OIS command/handshake register (write 0, wait 100 ms)
 *   0xf013  OIS mode (2 = movie, 3 = still)
 */

#include <linux/delay.h>
#include <linux/fwnode.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/iopoll.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define LC898129_REG_SERVO		CCI_REG32(0xf010)
#define LC898129_REG_FOCUS		CCI_REG32(0xf01a)
#define LC898129_REG_OIS_FW		CCI_REG32(0x8000)
#define LC898129_REG_OIS_CAL		CCI_REG32(0x8004)
#define LC898129_REG_OIS_CMD		CCI_REG32(0xf100)
#define LC898129_REG_OIS_MODE		CCI_REG32(0xf013)

#define LC898129_FOCUS_CMD		0x00020000
#define LC898129_FOCUS_MAX_DEFAULT	1023
#define LC898129_OIS_MODE_MOVIE_REG	2
#define LC898129_OIS_MODE_STILL_REG	3
#define LC898129_OIS_DISABLE_REG	2

/* OIS initialization sequences from the sensor module settings. */
struct lc898129_ois_reg {
	u16 reg;
	u32 val;
	u32 delay_us;
};

static const struct lc898129_ois_reg lc898129_ois_init_seq[] = {
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf01f, 0x00000000, 0 },
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf010, 0x00000007, 0 },
	{ 0xf100, 0x00000000, 100000 },
	{ 0x8a14, 0x00000ce5, 0 },
	{ 0x8a18, 0x7fffe635, 0 },
	{ 0x8a1c, 0x00000ce5, 0 },
	{ 0x8a20, 0x0000520d, 0 },
	{ 0x8a24, 0x7fff5be1, 0 },
	{ 0x8a28, 0x0000520d, 0 },
	{ 0x0830, 0x25000000, 0 },
	{ 0x8a54, 0x6bd00000, 0 },
	{ 0x8a58, 0xd1200000, 0 },
};

static const struct lc898129_ois_reg lc898129_ois_enable_seq[] = {
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf012, 0x00000001, 10 },
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf01c, 0x00000001, 10 },
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf01f, 0x00000000, 0 },
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf010, 0x00000007, 0 },
};

static const struct lc898129_ois_reg lc898129_ois_disable_seq[] = {
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf012, 0x00000000, 10 },
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf01c, 0x00000000, 10 },
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf010, 0x00070000, 0 },
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf01f, 0x00000002, 0 },
};

static const struct lc898129_ois_reg lc898129_ois_still_seq[] = {
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf013, 0x00000003, 0 },
};

static const struct lc898129_ois_reg lc898129_ois_movie_seq[] = {
	{ 0xf100, 0x00000000, 100000 },
	{ 0xf013, 0x00000002, 0 },
};

#define LC898129_READY_TIMEOUT_US	200000

static const char * const lc898129_supply_names[] = {
	"vaf", "vdd", "vio",
};

#define LC898129_NUM_SUPPLIES	ARRAY_SIZE(lc898129_supply_names)

struct lc898129 {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	struct v4l2_ctrl *ois_mode;
	struct regulator *supplies[LC898129_NUM_SUPPLIES];
	struct i2c_client *gyro;
	u32 focus_max;
	bool focus_reversed;
	bool active;
};

static inline struct lc898129 *to_lc898129(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898129, sd);
}

static int lc898129_move(struct lc898129 *lens, u32 val)
{
	u32 target = lens->focus_reversed ? lens->focus_max - val : val;
	u64 check = 0;
	int ret;

	ret = cci_write(lens->regmap, LC898129_REG_FOCUS,
			LC898129_FOCUS_CMD | target, NULL);
	if (ret)
		return ret;

	cci_read(lens->regmap, LC898129_REG_FOCUS, &check, NULL);
	dev_dbg(lens->dev, "focus %u target %u readback 0x%08llx\n",
		val, target, check);

	return 0;
}

static int lc898129_ois_write_seq(struct lc898129 *lens,
				  const struct lc898129_ois_reg *seq,
				  unsigned int n)
{
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		ret = cci_write(lens->regmap,
				CCI_REG32(seq[i].reg), seq[i].val, NULL);
		if (ret) {
			dev_err(lens->dev, "OIS write 0x%x failed: %d\n",
				seq[i].reg, ret);
			return ret;
		}
		if (seq[i].delay_us >= 1000)
			msleep(DIV_ROUND_UP(seq[i].delay_us, 1000));
		else if (seq[i].delay_us)
			udelay(seq[i].delay_us);
	}

	return 0;
}

static int lc898129_ois_set_mode(struct lc898129 *lens, u32 mode)
{
	const struct lc898129_ois_reg *seq;
	unsigned int n;
	u32 check_reg;
	u64 expect, check = 0;
	int ret;

	switch (mode) {
	case V4L2_OIS_MODE_OFF:
		seq = lc898129_ois_disable_seq;
		n = ARRAY_SIZE(lc898129_ois_disable_seq);
		check_reg = 0xf01f;
		expect = LC898129_OIS_DISABLE_REG;
		break;
	case V4L2_OIS_MODE_STILL:
		ret = lc898129_ois_write_seq(lens,
				lc898129_ois_enable_seq,
				ARRAY_SIZE(lc898129_ois_enable_seq));
		if (ret)
			return ret;
		seq = lc898129_ois_still_seq;
		n = ARRAY_SIZE(lc898129_ois_still_seq);
		check_reg = 0xf013;
		expect = LC898129_OIS_MODE_STILL_REG;
		break;
	case V4L2_OIS_MODE_MOVIE:
		ret = lc898129_ois_write_seq(lens,
				lc898129_ois_enable_seq,
				ARRAY_SIZE(lc898129_ois_enable_seq));
		if (ret)
			return ret;
		seq = lc898129_ois_movie_seq;
		n = ARRAY_SIZE(lc898129_ois_movie_seq);
		check_reg = 0xf013;
		expect = LC898129_OIS_MODE_MOVIE_REG;
		break;
	default:
		return -EINVAL;
	}

	ret = lc898129_ois_write_seq(lens, seq, n);
	if (ret)
		return ret;

	ret = cci_read(lens->regmap, CCI_REG32(check_reg), &check, NULL);
	if (ret)
		return ret;
	if (check != expect) {
		dev_err(lens->dev, "OIS reg 0x%x readback 0x%llx != 0x%llx\n",
			check_reg, check, expect);
		return -EIO;
	}

	return 0;
}

static int lc898129_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898129 *lens = container_of(ctrl->handler, struct lc898129,
					     ctrls);
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE &&
	    ctrl->id != V4L2_CID_CAMERA_OIS_MODE)
		return -EINVAL;

	/* Only while powered; runtime resume applies the current value. */
	if (pm_runtime_get_if_in_use(lens->dev) <= 0)
		return 0;

	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE)
		ret = lc898129_move(lens, ctrl->val);
	else
		ret = lc898129_ois_set_mode(lens, ctrl->val);

	pm_runtime_put(lens->dev);

	return ret;
}

static const struct v4l2_ctrl_ops lc898129_ctrl_ops = {
	.s_ctrl = lc898129_set_ctrl,
};

static int lc898129_supplies_on(struct lc898129 *lens)
{
	int i, ret;

	for (i = 0; i < LC898129_NUM_SUPPLIES; i++) {
		if (!lens->supplies[i])
			continue;
		ret = regulator_enable(lens->supplies[i]);
		if (ret)
			goto err;
	}

	return 0;

err:
	while (--i >= 0)
		if (lens->supplies[i])
			regulator_disable(lens->supplies[i]);
	return ret;
}

static void lc898129_supplies_off(struct lc898129 *lens)
{
	int i;

	for (i = LC898129_NUM_SUPPLIES - 1; i >= 0; i--)
		if (lens->supplies[i])
			regulator_disable(lens->supplies[i]);
}

static int lc898129_wait_ready(struct lc898129 *lens)
{
	u64 servo = 0;
	int ret, err;

	ret = read_poll_timeout(cci_read, err, !err, 5000,
				LC898129_READY_TIMEOUT_US, false,
				lens->regmap, LC898129_REG_SERVO, &servo, NULL);
	if (ret) {
		dev_err(lens->dev, "doesn't answer: %d\n", err);
		return err ? err : ret;
	}

	dev_dbg(lens->dev, "servo mode 0x%llx\n", servo);
	return 0;
}

static void lc898129_ois_init(struct lc898129 *lens)
{
	u64 fw = 0, cal = 0, mode = 0;
	int ret;

	ret = cci_read(lens->regmap, LC898129_REG_OIS_FW, &fw, NULL);
	if (ret) {
		dev_warn(lens->dev, "OIS firmware read failed: %d\n", ret);
		return;
	}

	ret = cci_read(lens->regmap, LC898129_REG_OIS_CAL, &cal, NULL);
	if (ret) {
		dev_warn(lens->dev, "OIS calibration read failed: %d\n", ret);
		return;
	}

	ret = lc898129_ois_write_seq(lens, lc898129_ois_init_seq,
				     ARRAY_SIZE(lc898129_ois_init_seq));
	if (ret) {
		dev_warn(lens->dev, "OIS init failed: %d\n", ret);
		return;
	}

	ret = lc898129_ois_set_mode(lens, lens->ois_mode->val);
	if (ret) {
		dev_warn(lens->dev, "OIS mode write failed: %d\n", ret);
		return;
	}

	cci_read(lens->regmap, LC898129_REG_OIS_MODE, &mode, NULL);

	dev_dbg(lens->dev,
		"OIS fw 0x%08llx cal 0x%08llx mode %llu\n",
		fw, cal, mode);
}

static int lc898129_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898129 *lens = to_lc898129(sd);
	int ret;

	if (lens->active)
		return 0;

	ret = lc898129_supplies_on(lens);
	if (ret)
		return ret;

	ret = lc898129_wait_ready(lens);
	if (ret)
		goto err_supplies;

	if (lens->gyro) {
		ret = pm_runtime_resume_and_get(&lens->gyro->dev);
		if (ret)
			goto err_supplies;

		lc898129_ois_init(lens);
	}

	ret = lc898129_move(lens, lens->focus->val);
	if (ret)
		goto err_gyro;

	lens->active = true;
	return 0;

err_gyro:
	if (lens->gyro)
		pm_runtime_put(&lens->gyro->dev);
err_supplies:
	lc898129_supplies_off(lens);
	return ret;
}

static int lc898129_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898129 *lens = to_lc898129(sd);

	if (!lens->active)
		return 0;

	if (lens->gyro)
		pm_runtime_put(&lens->gyro->dev);

	lc898129_supplies_off(lens);
	lens->active = false;

	return 0;
}

static const struct v4l2_subdev_ops lc898129_ops = { };

static const char * const lc898129_ois_modes[] = {
	"Off", "Still", "Movie",
};

static int lc898129_init_controls(struct lc898129 *lens)
{
	struct v4l2_ctrl_handler *hdl = &lens->ctrls;

	v4l2_ctrl_handler_init(hdl, lens->gyro ? 2 : 1);
	lens->focus = v4l2_ctrl_new_std(hdl, &lc898129_ctrl_ops,
					V4L2_CID_FOCUS_ABSOLUTE, 0,
					lens->focus_max, 1, 0);
	if (lens->gyro)
		lens->ois_mode = v4l2_ctrl_new_std_menu_items(hdl,
					&lc898129_ctrl_ops,
					V4L2_CID_CAMERA_OIS_MODE,
					ARRAY_SIZE(lc898129_ois_modes) - 1,
					0, V4L2_OIS_MODE_STILL,
					lc898129_ois_modes);
	if (hdl->error) {
		int ret = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	lens->sd.ctrl_handler = hdl;

	return 0;
}

static int lc898129_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lc898129 *lens;
	struct fwnode_handle *endpoint;
	unsigned int i;
	u32 focus_max = LC898129_FOCUS_MAX_DEFAULT;
	int ret;

	lens = devm_kzalloc(dev, sizeof(*lens), GFP_KERNEL);
	if (!lens)
		return -ENOMEM;

	lens->dev = dev;
	lens->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(lens->regmap))
		return PTR_ERR(lens->regmap);

	device_property_read_u32(dev, "onnn,focus-max", &focus_max);
	if (!focus_max || focus_max > LC898129_FOCUS_MAX_DEFAULT) {
		dev_err(dev, "invalid onnn,focus-max %u\n", focus_max);
		return -EINVAL;
	}
	lens->focus_max = focus_max;
	lens->focus_reversed = device_property_read_bool(dev,
							 "onnn,focus-reversed");

	for (i = 0; i < LC898129_NUM_SUPPLIES; i++) {
		const char *name = lc898129_supply_names[i];

		lens->supplies[i] = devm_regulator_get_optional(dev, name);
		if (IS_ERR(lens->supplies[i])) {
			ret = PTR_ERR(lens->supplies[i]);
			if (ret == -ENODEV) {
				lens->supplies[i] = NULL;
				continue;
			}
			return dev_err_probe(dev, ret, "%s supply\n", name);
		}
	}

	if (device_property_present(dev, "ois-gyro")) {
		endpoint = fwnode_find_reference(dev_fwnode(dev), "ois-gyro", 0);
		if (IS_ERR(endpoint))
			return dev_err_probe(dev, PTR_ERR(endpoint),
					     "invalid OIS gyro reference\n");

		lens->gyro = i2c_find_device_by_fwnode(endpoint);
		fwnode_handle_put(endpoint);
		if (!lens->gyro)
			return -EPROBE_DEFER;
		if (!lens->gyro->dev.driver) {
			put_device(&lens->gyro->dev);
			return -EPROBE_DEFER;
		}
	}

	v4l2_i2c_subdev_init(&lens->sd, client, &lc898129_ops);
	lens->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	lens->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = lc898129_init_controls(lens);
	if (ret)
		goto err_gyro;

	ret = media_entity_pads_init(&lens->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&lens->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&lens->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&lens->ctrls);
err_gyro:
	if (lens->gyro)
		put_device(&lens->gyro->dev);
	return ret;
}

static void lc898129_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898129 *lens = to_lc898129(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&lens->ctrls);
	media_entity_cleanup(&sd->entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		lc898129_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	if (lens->gyro) {
		put_device(&lens->gyro->dev);
		lens->gyro = NULL;
	}
}

static DEFINE_RUNTIME_DEV_PM_OPS(lc898129_pm_ops, lc898129_power_off,
				 lc898129_power_on, NULL);

static const struct of_device_id lc898129_of_match[] = {
	{ .compatible = "onnn,lc898129" },
	{ }
};
MODULE_DEVICE_TABLE(of, lc898129_of_match);

static struct i2c_driver lc898129_driver = {
	.probe = lc898129_probe,
	.remove = lc898129_remove,
	.driver = {
		.name = "lc898129",
		.of_match_table = lc898129_of_match,
		.pm = pm_ptr(&lc898129_pm_ops),
	},
};
module_i2c_driver(lc898129_driver);

MODULE_DESCRIPTION("onsemi LC898129 autofocus and OIS driver");
MODULE_LICENSE("GPL");
