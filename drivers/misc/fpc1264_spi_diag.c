// SPDX-License-Identifier: GPL-2.0-only
/*
 * FPC1264 SPI sensor control for Xiaomi Pad 6 Pro (SM8475, liuqin).
 * The fpc1020 names below retain the existing device interface. Other sensors
 * using that interface have not been validated by this integration.
 *
 * Opening /dev/fpc1020 powers the sensor; the last close powers it off.
 * Biometric enrolment and matching run in the OEM trusted application.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/spi/spi.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/regulator/consumer.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/pm.h>

struct fpc1020_data {
	struct spi_device	*spi;
	struct gpio_desc	*reset_gpio;
	struct regulator	*vdd_supply;
	int			irq;
	struct miscdevice	miscdev;
	struct mutex		power_lock; /* Serializes power state and open count. */
	unsigned int		users;
	wait_queue_head_t	irq_wait;
	bool			irq_fired;
	bool			powered;
};

static int fpc1020_hw_reset(struct fpc1020_data *data)
{
	if (!data->reset_gpio)
		return 0;

	/* Active-low reset: set to 1 means asserting reset */
	gpiod_set_value_cansleep(data->reset_gpio, 1);
	usleep_range(10000, 12000);
	gpiod_set_value_cansleep(data->reset_gpio, 0);
	msleep(20);

	return 0;
}

static int fpc1020_power_on(struct fpc1020_data *data)
{
	int ret;

	if (data->powered)
		return 0;

	if (data->vdd_supply) {
		ret = regulator_enable(data->vdd_supply);
		if (ret < 0) {
			dev_warn(&data->spi->dev, "Failed to enable vdd: %d\n", ret);
			return ret;
		}
	}

	data->powered = true;
	fpc1020_hw_reset(data);

	if (data->irq > 0)
		enable_irq(data->irq);

	return 0;
}

static void fpc1020_power_off(struct fpc1020_data *data)
{
	if (!data->powered)
		return;

	if (data->irq > 0)
		disable_irq(data->irq);

	/* Put sensor in reset low-power state */
	if (data->reset_gpio)
		gpiod_set_value_cansleep(data->reset_gpio, 1);

	if (data->vdd_supply)
		regulator_disable(data->vdd_supply);

	data->powered = false;
}

static irqreturn_t fpc1020_irq_thread(int irq, void *dev_id)
{
	struct fpc1020_data *data = dev_id;

	data->irq_fired = true;
	wake_up_interruptible(&data->irq_wait);

	return IRQ_HANDLED;
}

static int fpc1020_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct fpc1020_data *data;
	int ret = 0;

	data = container_of(misc, struct fpc1020_data, miscdev);
	mutex_lock(&data->power_lock);
	if (!data->users)
		ret = fpc1020_power_on(data);
	if (!ret) {
		data->users++;
		file->private_data = data;
	}
	mutex_unlock(&data->power_lock);

	return ret;
}

static int fpc1020_release(struct inode *inode, struct file *file)
{
	struct fpc1020_data *data = file->private_data;

	mutex_lock(&data->power_lock);
	if (WARN_ON(!data->users)) {
		mutex_unlock(&data->power_lock);
		return 0;
	}

	data->users--;
	if (!data->users)
		fpc1020_power_off(data);
	mutex_unlock(&data->power_lock);

	return 0;
}

static __poll_t fpc1020_poll(struct file *file, struct poll_table_struct *wait)
{
	struct fpc1020_data *data = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &data->irq_wait, wait);
	if (data->irq_fired) {
		mask |= EPOLLIN | EPOLLRDNORM;
		data->irq_fired = false;
	}
	return mask;
}

static const struct file_operations fpc1020_fops = {
	.owner		= THIS_MODULE,
	.open		= fpc1020_open,
	.release	= fpc1020_release,
	.poll		= fpc1020_poll,
	.llseek		= noop_llseek,
};

static ssize_t power_state_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct fpc1020_data *data = dev_get_drvdata(dev);
	bool powered;

	mutex_lock(&data->power_lock);
	powered = data->powered;
	mutex_unlock(&data->power_lock);

	return sysfs_emit(buf, "%s\n", powered ? "on" : "off");
}
static DEVICE_ATTR_RO(power_state);

static struct attribute *fpc1020_attrs[] = {
	&dev_attr_power_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(fpc1020);

static int fpc1020_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fpc1020_data *data;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->spi = spi;
	mutex_init(&data->power_lock);
	init_waitqueue_head(&data->irq_wait);
	spi_set_drvdata(spi, data);

	/* 1. Regulator setup */
	data->vdd_supply = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(data->vdd_supply)) {
		ret = PTR_ERR(data->vdd_supply);
		if (ret != -ENODEV && ret != -ENOENT)
			return dev_err_probe(dev, ret, "Failed to get vdd supply\n");

		data->vdd_supply = NULL;
	}

	/* 2. GPIO Reset line */
	data->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(data->reset_gpio)) {
		ret = PTR_ERR(data->reset_gpio);
		dev_err(dev, "Failed to request reset GPIO: %d\n", ret);
		return ret;
	}

	/* 3. SPI bus configuration */
	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	if (!spi->max_speed_hz)
		spi->max_speed_hz = 5000000;

	ret = spi_setup(spi);
	if (ret < 0) {
		dev_err(dev, "Failed to setup SPI device: %d\n", ret);
		return ret;
	}

	/* 4. Interrupt configuration */
	if (spi->irq > 0) {
		data->irq = spi->irq;
		irq_set_status_flags(data->irq, IRQ_NOAUTOEN);
		ret = devm_request_threaded_irq(dev, data->irq, NULL,
						fpc1020_irq_thread,
						IRQF_TRIGGER_RISING | IRQF_ONESHOT,
						"fpc1020", data);
		if (ret < 0) {
			dev_warn(dev, "Failed to request IRQ %d: %d\n", data->irq, ret);
			data->irq = 0;
		}
	}

	/* 5. Misc device registration */
	data->miscdev.minor = MISC_DYNAMIC_MINOR;
	data->miscdev.name = "fpc1020";
	data->miscdev.fops = &fpc1020_fops;
	data->miscdev.parent = dev;

	ret = misc_register(&data->miscdev);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to register misc device\n");

	return 0;
}

static void fpc1020_remove(struct spi_device *spi)
{
	struct fpc1020_data *data = spi_get_drvdata(spi);

	misc_deregister(&data->miscdev);
	fpc1020_power_off(data);
}

static const struct of_device_id fpc1020_of_match[] = {
	{ .compatible = "fpc,fpc1020" },
	{ }
};
MODULE_DEVICE_TABLE(of, fpc1020_of_match);

static const struct spi_device_id fpc1020_id[] = {
	{ "fpc1020", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, fpc1020_id);

static int __maybe_unused fpc1020_suspend(struct device *dev)
{
	struct fpc1020_data *data = dev_get_drvdata(dev);

	mutex_lock(&data->power_lock);
	fpc1020_power_off(data);
	mutex_unlock(&data->power_lock);

	return 0;
}

static int __maybe_unused fpc1020_resume(struct device *dev)
{
	struct fpc1020_data *data = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&data->power_lock);
	if (data->users)
		ret = fpc1020_power_on(data);
	mutex_unlock(&data->power_lock);

	return ret;
}

static SIMPLE_DEV_PM_OPS(fpc1020_pm_ops, fpc1020_suspend, fpc1020_resume);

static struct spi_driver fpc1020_driver = {
	.driver = {
		.name = "fpc1264_spi_diag",
		.of_match_table = fpc1020_of_match,
		.dev_groups = fpc1020_groups,
		.pm = &fpc1020_pm_ops,
	},
	.probe = fpc1020_probe,
	.remove = fpc1020_remove,
	.id_table = fpc1020_id,
};

module_spi_driver(fpc1020_driver);

MODULE_AUTHOR("reisa");
MODULE_DESCRIPTION("FPC1020 SPI Fingerprint Sensor Driver with Power Management");
MODULE_LICENSE("GPL");
