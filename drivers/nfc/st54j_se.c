// SPDX-License-Identifier: GPL-2.0-only
/*
 * ST54J embedded Secure Element SPI transport.
 *
 * Exposes the raw SPI channel through /dev/st54j_se and a reset ioctl for the
 * eSE userspace stack.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <uapi/linux/st54j_se.h>

#define ST54_MAX_BUF 258U

struct st54j_se_dev {
	struct spi_device *spi;
	struct mutex mutex;
	struct miscdevice device;
	bool device_open;
	struct gpio_desc *gpiod_se_reset;
	char *kbuf;
};

static long st54j_se_ioctl(struct file *filp, unsigned int cmd,
			   unsigned long arg)
{
	struct st54j_se_dev *ese_dev = filp->private_data;
	int ret = 0;

	mutex_lock(&ese_dev->mutex);
	switch (cmd) {
	case ST54J_SE_RESET:
		if (!IS_ERR_OR_NULL(ese_dev->gpiod_se_reset)) {
			/* Active-low reset: assert low for 5 ms. */
			gpiod_set_value_cansleep(ese_dev->gpiod_se_reset, 1);
			usleep_range(5000, 5500);
			gpiod_set_value_cansleep(ese_dev->gpiod_se_reset, 0);
		}
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&ese_dev->mutex);

	return ret;
}

static int st54j_se_open(struct inode *inode, struct file *filp)
{
	struct st54j_se_dev *ese_dev = container_of(filp->private_data,
						   struct st54j_se_dev,
						   device);

	mutex_lock(&ese_dev->mutex);
	if (ese_dev->device_open) {
		mutex_unlock(&ese_dev->mutex);
		return -EBUSY;
	}
	ese_dev->device_open = true;
	filp->private_data = ese_dev;
	mutex_unlock(&ese_dev->mutex);

	return 0;
}

static int st54j_se_release(struct inode *inode, struct file *filp)
{
	struct st54j_se_dev *ese_dev = filp->private_data;

	mutex_lock(&ese_dev->mutex);
	ese_dev->device_open = false;
	mutex_unlock(&ese_dev->mutex);

	return 0;
}

static ssize_t st54j_se_write(struct file *filp, const char __user *ubuf,
			      size_t len, loff_t *offset)
{
	struct st54j_se_dev *ese_dev = filp->private_data;
	size_t bytes = len;
	int ret = -EFAULT;

	if (len > INT_MAX)
		return -EINVAL;

	mutex_lock(&ese_dev->mutex);
	while (bytes > 0) {
		size_t block = min_t(size_t, bytes, ST54_MAX_BUF);

		if (copy_from_user(ese_dev->kbuf, ubuf, block))
			goto err;

		ret = spi_write(ese_dev->spi, ese_dev->kbuf, block);
		if (ret < 0)
			goto err;

		ubuf += block;
		bytes -= block;
	}
	ret = len;
err:
	mutex_unlock(&ese_dev->mutex);
	return ret;
}

static ssize_t st54j_se_read(struct file *filp, char __user *ubuf, size_t len,
			     loff_t *offset)
{
	struct st54j_se_dev *ese_dev = filp->private_data;
	size_t bytes = len;
	int ret = -EFAULT;

	if (len > INT_MAX)
		return -EINVAL;

	mutex_lock(&ese_dev->mutex);
	while (bytes > 0) {
		size_t block = min_t(size_t, bytes, ST54_MAX_BUF);

		memset(ese_dev->kbuf, 0, ST54_MAX_BUF);
		ret = spi_read(ese_dev->spi, ese_dev->kbuf, block);
		if (ret < 0)
			goto err;

		if (copy_to_user(ubuf, ese_dev->kbuf, block))
			goto err;

		ubuf += block;
		bytes -= block;
	}
	ret = len;
err:
	mutex_unlock(&ese_dev->mutex);
	return ret;
}

static const struct file_operations st54j_se_dev_fops = {
	.owner = THIS_MODULE,
	.llseek = noop_llseek,
	.read = st54j_se_read,
	.write = st54j_se_write,
	.open = st54j_se_open,
	.release = st54j_se_release,
	.unlocked_ioctl = st54j_se_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = st54j_se_ioctl,
#endif
};

static int st54j_se_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct st54j_se_dev *ese_dev;
	int ret;

	ese_dev = devm_kzalloc(dev, sizeof(*ese_dev), GFP_KERNEL);
	if (!ese_dev)
		return -ENOMEM;

	ese_dev->kbuf = devm_kzalloc(dev, ST54_MAX_BUF, GFP_KERNEL);
	if (!ese_dev->kbuf)
		return -ENOMEM;

	ese_dev->spi = spi;
	ese_dev->device.minor = MISC_DYNAMIC_MINOR;
	ese_dev->device.name = "st54j_se";
	ese_dev->device.fops = &st54j_se_dev_fops;
	ese_dev->device.parent = dev;

	/* Active-low reset: logical 0 is released. */
	ese_dev->gpiod_se_reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ese_dev->gpiod_se_reset))
		return dev_err_probe(dev, PTR_ERR(ese_dev->gpiod_se_reset),
				     "failed to get reset GPIO\n");

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	mutex_init(&ese_dev->mutex);
	ret = misc_register(&ese_dev->device);
	if (ret) {
		mutex_destroy(&ese_dev->mutex);
		return ret;
	}
	spi_set_drvdata(spi, ese_dev);

	dev_dbg(dev, "ST54J eSE ready\n");
	return 0;
}

static void st54j_se_remove(struct spi_device *spi)
{
	struct st54j_se_dev *ese_dev = spi_get_drvdata(spi);

	misc_deregister(&ese_dev->device);
	mutex_destroy(&ese_dev->mutex);
}

static const struct of_device_id st54j_se_match_table[] = {
	{ .compatible = "st,st54j_se" },
	{ }
};
MODULE_DEVICE_TABLE(of, st54j_se_match_table);

static struct spi_driver st54j_se_driver = {
	.driver = {
		.name = "st54j_se",
		.of_match_table = st54j_se_match_table,
	},
	.probe = st54j_se_probe,
	.remove = st54j_se_remove,
};
module_spi_driver(st54j_se_driver);

MODULE_DESCRIPTION("ST54J embedded Secure Element SPI driver");
MODULE_LICENSE("GPL");
