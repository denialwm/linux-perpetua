// SPDX-License-Identifier: GPL-2.0
/*
 * onsemi LC898249 / LC898262 closed-loop VCM autofocus drivers.
 *
 * Register usage comes from the ASUS Zenfone 9 stock camera stack
 * (camx sensor modules imx363_d / imx766_d and the vendor camera.ko) and was
 * confirmed on hardware:
 *  - one byte written to an enable register starts the driver
 *    (LC898249: 0xe0, LC898262: 0x60, value 0x01);
 *  - the lens target is a big-endian 16-bit word, of which the chip keeps
 *    the low 10 bits (LC898249: 0x84, LC898262: 0x03);
 *  - LC898262 answers 0xa5 at register 0x00, which the stock driver checks,
 *    and sets bit 4 of register 0x0f once awake.
 * Lower codes move the lens towards infinity.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define LC898_MAX_FOCUS_POS		1023
#define LC898_STATUS			CCI_REG8(0x0f)
#define LC898262_ID_REG			CCI_REG8(0x00)
#define LC898262_ID			0xa5
#define LC898262_STATUS_AWAKE		BIT(4)
#define LC898_WAKE_TIMEOUT_US		10000

struct lc898_chip {
	u32 enable_reg;
	u32 position_reg;
	bool has_id;
	bool wait_awake;
};

static const struct lc898_chip lc898249_chip = {
	.enable_reg = CCI_REG8(0xe0),
	.position_reg = CCI_REG16(0x84),
};

static const struct lc898_chip lc898262_chip = {
	.enable_reg = CCI_REG8(0x60),
	.position_reg = CCI_REG16(0x03),
	.has_id = true,
	.wait_awake = true,
};

static const char * const lc898_supply_names[] = {
	"vdd",	/* VCM driver supply (VAF) */
	"vio",	/* I2C pull-up / interface supply */
};

struct lc898 {
	struct v4l2_subdev sd;
	struct device *dev;
	struct regmap *regmap;
	const struct lc898_chip *chip;
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898_supply_names)];
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
};

static inline struct lc898 *to_lc898(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898, sd);
}

static int lc898_power_off(struct lc898 *lc898)
{
	return regulator_bulk_disable(ARRAY_SIZE(lc898->supplies),
				      lc898->supplies);
}

static int lc898_power_on(struct lc898 *lc898)
{
	u64 val;
	int ret, err;

	ret = regulator_bulk_enable(ARRAY_SIZE(lc898->supplies),
				    lc898->supplies);
	if (ret)
		return ret;

	fsleep(1000);

	ret = cci_write(lc898->regmap, lc898->chip->enable_reg, 0x01, NULL);
	if (ret)
		goto err_off;

	if (lc898->chip->wait_awake) {
		ret = read_poll_timeout(cci_read, err,
					err || (val & LC898262_STATUS_AWAKE),
					1000, LC898_WAKE_TIMEOUT_US, false,
					lc898->regmap, LC898_STATUS, &val, NULL);
		if (err) {
			ret = err;
			goto err_off;
		}
		/* The stock driver also carries on without the flag. */
		if (ret)
			dev_warn(lc898->dev, "driver not awake (status 0x%02llx)\n",
				 val);
	}

	return 0;

err_off:
	lc898_power_off(lc898);
	return ret;
}

static int lc898_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898 *lc898 = container_of(ctrl->handler, struct lc898, ctrls);
	int ret;

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	/* Only touch the hardware while it is powered. */
	if (!pm_runtime_get_if_in_use(lc898->dev))
		return 0;

	ret = cci_write(lc898->regmap, lc898->chip->position_reg, ctrl->val,
			NULL);

	pm_runtime_put_autosuspend(lc898->dev);

	return ret;
}

static const struct v4l2_ctrl_ops lc898_ctrl_ops = {
	.s_ctrl = lc898_set_ctrl,
};

static int lc898_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int lc898_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops lc898_internal_ops = {
	.open = lc898_open,
	.close = lc898_close,
};

static const struct v4l2_subdev_ops lc898_ops = { };

static int lc898_runtime_suspend(struct device *dev)
{
	struct lc898 *lc898 = to_lc898(dev_get_drvdata(dev));

	return lc898_power_off(lc898);
}

static int lc898_runtime_resume(struct device *dev)
{
	struct lc898 *lc898 = to_lc898(dev_get_drvdata(dev));
	int ret;

	ret = lc898_power_on(lc898);
	if (ret)
		return ret;

	/* Restore the lens position. */
	ret = cci_write(lc898->regmap, lc898->chip->position_reg,
			lc898->focus->val, NULL);
	if (ret)
		lc898_power_off(lc898);

	return ret;
}

static int lc898_init_controls(struct lc898 *lc898)
{
	struct v4l2_ctrl_handler *hdl = &lc898->ctrls;

	v4l2_ctrl_handler_init(hdl, 1);

	lc898->focus = v4l2_ctrl_new_std(hdl, &lc898_ctrl_ops,
					 V4L2_CID_FOCUS_ABSOLUTE, 0,
					 LC898_MAX_FOCUS_POS, 1, 0);
	if (hdl->error)
		return hdl->error;

	lc898->sd.ctrl_handler = hdl;

	return 0;
}

static int lc898_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lc898 *lc898;
	unsigned int i;
	u64 id;
	int ret;

	lc898 = devm_kzalloc(dev, sizeof(*lc898), GFP_KERNEL);
	if (!lc898)
		return -ENOMEM;

	lc898->dev = dev;
	lc898->chip = i2c_get_match_data(client);
	if (!lc898->chip)
		return -ENODEV;

	lc898->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(lc898->regmap))
		return PTR_ERR(lc898->regmap);

	for (i = 0; i < ARRAY_SIZE(lc898_supply_names); i++)
		lc898->supplies[i].supply = lc898_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(lc898->supplies),
				      lc898->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	v4l2_i2c_subdev_init(&lc898->sd, client, &lc898_ops);
	lc898->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	lc898->sd.internal_ops = &lc898_internal_ops;

	ret = lc898_init_controls(lc898);
	if (ret)
		goto err_free_ctrls;

	ret = media_entity_pads_init(&lc898->sd.entity, 0, NULL);
	if (ret)
		goto err_free_ctrls;
	lc898->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = lc898_power_on(lc898);
	if (ret) {
		dev_err_probe(dev, ret, "failed to power on\n");
		goto err_cleanup;
	}

	if (lc898->chip->has_id) {
		ret = cci_read(lc898->regmap, LC898262_ID_REG, &id, NULL);
		if (!ret && id != LC898262_ID)
			ret = -ENODEV;
		if (ret) {
			dev_err_probe(dev, ret, "chip id mismatch (0x%02llx)\n",
				      id);
			goto err_power_off;
		}
	}

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&lc898->sd);
	if (ret)
		goto err_pm;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_put_autosuspend(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power_off:
	lc898_power_off(lc898);
err_cleanup:
	media_entity_cleanup(&lc898->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&lc898->ctrls);
	return ret;
}

static void lc898_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898 *lc898 = to_lc898(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&lc898->ctrls);
	media_entity_cleanup(&lc898->sd.entity);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		lc898_power_off(lc898);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id lc898_of_match[] = {
	{ .compatible = "onnn,lc898249", .data = &lc898249_chip },
	{ .compatible = "onnn,lc898262", .data = &lc898262_chip },
	{ }
};
MODULE_DEVICE_TABLE(of, lc898_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(lc898_pm_ops, lc898_runtime_suspend,
				 lc898_runtime_resume, NULL);

static struct i2c_driver lc898_i2c_driver = {
	.driver = {
		.name = "lc898249",
		.pm = pm_ptr(&lc898_pm_ops),
		.of_match_table = lc898_of_match,
	},
	.probe = lc898_probe,
	.remove = lc898_remove,
};
module_i2c_driver(lc898_i2c_driver);

MODULE_DESCRIPTION("onsemi LC898249/LC898262 VCM autofocus driver");
MODULE_LICENSE("GPL");
