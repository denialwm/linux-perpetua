// SPDX-License-Identifier: GPL-2.0-only
/*
 * InvenSense ICM20690 OIS gyro controller
 *
 * The ICM20690 is the dedicated gyro on the rear camera module of phones
 * such as the Google Pixel 5. Its auxiliary SPI bus feeds angular rate
 * samples directly to the LC898129 OIS controller, so the OIS control loop
 * only runs once the gyro is woken up and switched to OIS SPI output.
 *
 * The device is powered from the camera module's always-on rails; the PLL
 * and sensors are enabled by the LC898129 driver while streaming through
 * runtime PM.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#define ICM20690_REG_SMPLRT_DIV		0x19
#define ICM20690_REG_CONFIG		0x1a
#define ICM20690_REG_ACCEL_CONFIG	0x1c
#define ICM20690_REG_ACCEL_CONFIG2	0x1d
#define ICM20690_REG_GYRO_CONFIG	0x68
#define ICM20690_REG_GYRO_CONFIG2	0x69
#define ICM20690_REG_PWR_MGMT_1		0x6b
#define ICM20690_REG_PWR_MGMT_2		0x6c
#define ICM20690_REG_AUX_IF		0x70
#define ICM20690_REG_WHO_AM_I		0x75

#define ICM20690_WHO_AM_I		0x20

#define ICM20690_PWR1_CLKSEL_AUTO	0x01
#define ICM20690_PWR2_ALL_DISABLED	0x3f

static int icm20690_read(struct i2c_client *client, u8 reg, u8 *val)
{
	struct i2c_msg msg[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = 1,
			.buf = val,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msg, 2);
	if (ret < 0)
		return ret;

	return ret == 2 ? 0 : -EIO;
}

static int icm20690_write(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = client->addr,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret;

	ret = i2c_transfer(client->adapter, &msg, 1);
	if (ret < 0)
		return ret;

	return ret == 1 ? 0 : -EIO;
}

static int icm20690_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	u8 val;
	int ret, i;

	/*
	 * Give the camera module a moment after power-up before the first
	 * write, as the vendor driver does with a short retry loop.
	 */
	for (i = 0; i < 10; i++) {
		ret = icm20690_write(client, ICM20690_REG_PWR_MGMT_1,
				     ICM20690_PWR1_CLKSEL_AUTO);
		if (!ret) {
			usleep_range(1000, 2000);
			ret = icm20690_read(client, ICM20690_REG_WHO_AM_I, &val);
			if (!ret && val == ICM20690_WHO_AM_I)
				break;
			ret = -EIO;
		}
		usleep_range(1000, 3000);
	}
	if (ret)
		return ret;

	ret = icm20690_write(client, ICM20690_REG_ACCEL_CONFIG, 0x12);
	if (ret)
		return ret;
	ret = icm20690_write(client, ICM20690_REG_ACCEL_CONFIG2, 0x06);
	if (ret)
		return ret;
	ret = icm20690_write(client, ICM20690_REG_GYRO_CONFIG, 0x28);
	if (ret)
		return ret;
	ret = icm20690_write(client, ICM20690_REG_GYRO_CONFIG2, 0x10);
	if (ret)
		return ret;
	/* Switch the auxiliary bus to OIS SPI so gyro samples reach the OIS. */
	ret = icm20690_write(client, ICM20690_REG_AUX_IF, 0x02);
	if (ret)
		return ret;
	ret = icm20690_write(client, ICM20690_REG_PWR_MGMT_2, 0x00);
	if (ret)
		return ret;

	return 0;
}

static int icm20690_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);

	return icm20690_write(client, ICM20690_REG_PWR_MGMT_2,
			      ICM20690_PWR2_ALL_DISABLED);
}

static const struct dev_pm_ops icm20690_pm_ops = {
	SET_RUNTIME_PM_OPS(icm20690_runtime_suspend,
			   icm20690_runtime_resume, NULL)
};

static int icm20690_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	u8 val;
	int ret;

	ret = devm_regulator_get_enable_optional(dev, "vddio");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vddio\n");

	ret = icm20690_read(client, ICM20690_REG_WHO_AM_I, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read WHO_AM_I\n");
	if (val != ICM20690_WHO_AM_I)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected WHO_AM_I 0x%02x\n", val);

	dev_dbg(dev, "ICM20690 OIS gyro ready\n");

	pm_runtime_enable(dev);

	return 0;
}

static void icm20690_remove(struct i2c_client *client)
{
	struct device *dev = &client->dev;

	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		icm20690_runtime_suspend(dev);
	pm_runtime_set_suspended(dev);
}

static const struct of_device_id icm20690_of_match[] = {
	{ .compatible = "invensense,icm20690-ois" },
	{ }
};
MODULE_DEVICE_TABLE(of, icm20690_of_match);

static struct i2c_driver icm20690_driver = {
	.probe = icm20690_probe,
	.remove = icm20690_remove,
	.driver = {
		.name = "icm20690-ois",
		.of_match_table = icm20690_of_match,
		.pm = pm_ptr(&icm20690_pm_ops),
	},
};
module_i2c_driver(icm20690_driver);

MODULE_DESCRIPTION("InvenSense ICM20690 OIS gyro controller");
MODULE_LICENSE("GPL");
