// SPDX-License-Identifier: GPL-2.0-only
/*
 * Citadel security processor SPI transport.
 *
 * Exposes /dev/citadel0 with the SPI datagram protocol, reset control and
 * interrupt wake-up used by the userspace Citadel/Titan stack.
 */

#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <uapi/linux/citadel.h>

#define CITADEL_TPM_READ	0x80000000
#define MAX_DATA_SIZE		2044
#define CITADEL_MAX_DEVICES	4
#define CITADEL_TPM_TIMEOUT_MS	10

struct citadel_data {
	dev_t devt;
	struct cdev cdev;
	struct spi_device *spi;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *reset_gpio;
	wait_queue_head_t waitq;
	atomic_t users;
	void *tx_buf;
	void *rx_buf;
};

static struct class *citadel_class;
static dev_t citadel_devt;

static int citadel_wait_cmd_done(struct citadel_data *citadel)
{
	struct spi_device *spi = citadel->spi;
	struct spi_message m;
	unsigned long to = jiffies + 1 + msecs_to_jiffies(CITADEL_TPM_TIMEOUT_MS);
	struct spi_transfer spi_xfer = {
		.rx_buf = citadel->rx_buf,
		.len = 1,
		.cs_change = 1,
	};
	u8 *val = citadel->rx_buf;
	int ret;

	do {
		if (time_after(jiffies, to)) {
			dev_warn(&spi->dev, "Citadel SPI timed out\n");
			return -EBUSY;
		}
		spi_message_init(&m);
		spi_message_add_tail(&spi_xfer, &m);
		ret = spi_sync_locked(spi, &m);
		if (ret)
			return ret;
	} while (!*val);

	return *val & 0x01 ? 0 : -EAGAIN;
}

static int citadel_tpm_datagram(struct citadel_data *citadel,
				struct citadel_ioc_tpm_datagram *dg)
{
	struct spi_device *spi = citadel->spi;
	struct spi_message m;
	struct spi_transfer spi_xfer = {
		.tx_buf = citadel->tx_buf,
		.rx_buf = citadel->rx_buf,
		.len = 4,
		.cs_change = 1,
	};
	u32 *command = citadel->tx_buf;
	u32 *response = citadel->rx_buf;
	void __user *ubuf = (void __user *)(uintptr_t)dg->buf;
	int is_read, citadel_is_awake, ignore_result = 0;
	int ret;

	is_read = dg->command & CITADEL_TPM_READ;

	spi_bus_lock(spi->controller);

	*command = cpu_to_be32(dg->command);

	spi_message_init(&m);
	spi_message_add_tail(&spi_xfer, &m);
	ret = spi_sync_locked(spi, &m);
	if (ret)
		goto exit;

	citadel_is_awake = *response == be32_to_cpu(0xdfdfdfde);
	if (citadel_is_awake) {
		ret = citadel_wait_cmd_done(citadel);
		if (ret)
			citadel_is_awake = 0;
	}

	if (!dg->len || !citadel_is_awake) {
		is_read = 1;
		dg->len = 1;
		ignore_result = 1;
	}

	spi_xfer.cs_change = 0;
	spi_xfer.len = dg->len;
	if (is_read) {
		spi_xfer.rx_buf = citadel->rx_buf;
		spi_xfer.tx_buf = NULL;
	} else {
		spi_xfer.rx_buf = NULL;
		spi_xfer.tx_buf = citadel->tx_buf;
		if (copy_from_user(citadel->tx_buf, ubuf, dg->len)) {
			ret = -EFAULT;
			goto exit;
		}
	}

	spi_message_init(&m);
	spi_message_add_tail(&spi_xfer, &m);
	ret = spi_sync_locked(spi, &m);
	if (ret)
		goto exit;

	if (!citadel_is_awake)
		ret = -EAGAIN;

	if (ignore_result)
		goto exit;

	if (is_read && copy_to_user(ubuf, citadel->rx_buf, dg->len))
		ret = -EFAULT;

exit:
	spi_bus_unlock(spi->controller);
	return ret;
}

static int citadel_reset(struct citadel_data *citadel)
{
	struct spi_device *spi = citadel->spi;

	spi_bus_lock(spi->controller);

	/* Assert reset for at least 3 ms after VDDIOM is stable. */
	gpiod_set_value_cansleep(citadel->reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(citadel->reset_gpio, 0);
	msleep(100);

	spi_bus_unlock(spi->controller);
	return 0;
}

static long citadel_ioctl(struct file *filp, unsigned int cmd,
			  unsigned long arg)
{
	struct citadel_data *citadel = filp->private_data;
	struct citadel_ioc_tpm_datagram dg;

	if (_IOC_TYPE(cmd) != CITADEL_IOC_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case CITADEL_IOC_TPM_DATAGRAM:
		if (_IOC_SIZE(cmd) != sizeof(dg))
			return -EINVAL;
		if (copy_from_user(&dg, (void __user *)arg, sizeof(dg)))
			return -EFAULT;
		if (dg.len > MAX_DATA_SIZE)
			return -E2BIG;
		return citadel_tpm_datagram(citadel, &dg);
	case CITADEL_IOC_RESET:
		return citadel_reset(citadel);
	default:
		return -EINVAL;
	}
}

static ssize_t citadel_read(struct file *filp, char __user *buf,
			    size_t count, loff_t *f_pos)
{
	struct citadel_data *citadel = filp->private_data;
	size_t done = 0;
	int ret;

	while (count) {
		size_t len = min_t(size_t, count, MAX_DATA_SIZE);

		ret = spi_read(citadel->spi, citadel->rx_buf, len);
		if (ret)
			return ret;
		if (copy_to_user(buf + done, citadel->rx_buf, len))
			return -EFAULT;
		done += len;
		count -= len;
	}

	return done;
}

static ssize_t citadel_write(struct file *filp, const char __user *buf,
			     size_t count, loff_t *f_pos)
{
	struct citadel_data *citadel = filp->private_data;
	size_t done = 0;
	int ret;

	while (count) {
		size_t len = min_t(size_t, count, MAX_DATA_SIZE);

		if (copy_from_user(citadel->tx_buf, buf + done, len))
			return -EFAULT;
		ret = spi_write(citadel->spi, citadel->tx_buf, len);
		if (ret)
			return ret;
		done += len;
		count -= len;
	}

	return done;
}

static int citadel_open(struct inode *inode, struct file *filp)
{
	struct citadel_data *citadel =
		container_of(inode->i_cdev, struct citadel_data, cdev);

	if (!atomic_add_unless(&citadel->users, 1, 1))
		return -EBUSY;

	filp->private_data = citadel;
	nonseekable_open(inode, filp);
	return 0;
}

static __poll_t citadel_poll(struct file *filp, poll_table *wait)
{
	struct citadel_data *citadel = filp->private_data;

	poll_wait(filp, &citadel->waitq, wait);
	return gpiod_get_value_cansleep(citadel->irq_gpio) ? POLLIN : 0;
}

static int citadel_release(struct inode *inode, struct file *filp)
{
	struct citadel_data *citadel = filp->private_data;

	atomic_dec(&citadel->users);
	return 0;
}

static const struct file_operations citadel_fops = {
	.owner = THIS_MODULE,
	.write = citadel_write,
	.read = citadel_read,
	.open = citadel_open,
	.poll = citadel_poll,
	.release = citadel_release,
	.unlocked_ioctl = citadel_ioctl,
	.llseek = noop_llseek,
};

static const struct of_device_id citadel_dt_ids[] = {
	{ .compatible = "google,citadel" },
	{ }
};
MODULE_DEVICE_TABLE(of, citadel_dt_ids);

static irqreturn_t citadel_irq_handler(int irq, void *handle)
{
	struct citadel_data *citadel = handle;

	wake_up_interruptible(&citadel->waitq);
	return IRQ_HANDLED;
}

static int citadel_probe(struct spi_device *spi)
{
	struct citadel_data *citadel;
	dev_t devt;
	u32 minor = spi_get_chipselect(spi, 0);
	int ret;

	if (minor >= CITADEL_MAX_DEVICES)
		return dev_err_probe(&spi->dev, -ENXIO, "minor %u out of range\n",
				     minor);

	citadel = devm_kzalloc(&spi->dev, sizeof(*citadel), GFP_KERNEL);
	if (!citadel)
		return -ENOMEM;

	citadel->tx_buf = devm_kzalloc(&spi->dev, MAX_DATA_SIZE, GFP_KERNEL);
	citadel->rx_buf = devm_kzalloc(&spi->dev, MAX_DATA_SIZE, GFP_KERNEL);
	if (!citadel->tx_buf || !citadel->rx_buf)
		return -ENOMEM;

	init_waitqueue_head(&citadel->waitq);
	atomic_set(&citadel->users, 0);
	citadel->spi = spi;
	spi_set_drvdata(spi, citadel);

	citadel->irq_gpio = devm_gpiod_get(&spi->dev, "irq", GPIOD_IN);
	if (IS_ERR(citadel->irq_gpio))
		return dev_err_probe(&spi->dev, PTR_ERR(citadel->irq_gpio),
				     "failed to get irq GPIO\n");

	if (spi->irq <= 0)
		return dev_err_probe(&spi->dev, -EINVAL, "no interrupt\n");

	ret = devm_request_irq(&spi->dev, spi->irq, citadel_irq_handler,
			       IRQF_TRIGGER_RISING,
			       dev_name(&spi->dev), citadel);
	if (ret)
		return dev_err_probe(&spi->dev, ret,
				     "failed to request IRQ\n");
	enable_irq_wake(spi->irq);

	citadel->reset_gpio = devm_gpiod_get(&spi->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(citadel->reset_gpio))
		return dev_err_probe(&spi->dev, PTR_ERR(citadel->reset_gpio),
				     "failed to get reset GPIO\n");

	devt = MKDEV(MAJOR(citadel_devt), minor);
	citadel->devt = devt;
	cdev_init(&citadel->cdev, &citadel_fops);
	citadel->cdev.owner = THIS_MODULE;
	ret = cdev_add(&citadel->cdev, devt, 1);
	if (ret)
		return ret;

	if (IS_ERR(device_create(citadel_class, &spi->dev, devt, NULL,
				 "citadel%u", minor))) {
		cdev_del(&citadel->cdev);
		return -ENODEV;
	}

	dev_dbg(&spi->dev, "Citadel transport ready\n");
	return 0;
}

static void citadel_remove(struct spi_device *spi)
{
	struct citadel_data *citadel = spi_get_drvdata(spi);

	cdev_del(&citadel->cdev);
	device_destroy(citadel_class, citadel->devt);
}

static struct spi_driver citadel_spi_driver = {
	.driver = {
		.name = "citadel",
		.of_match_table = citadel_dt_ids,
	},
	.probe = citadel_probe,
	.remove = citadel_remove,
};

static int __init citadel_init(void)
{
	int ret;

	ret = alloc_chrdev_region(&citadel_devt, 0, CITADEL_MAX_DEVICES,
				  "citadel");
	if (ret)
		return ret;

	citadel_class = class_create("citadel");
	if (IS_ERR(citadel_class)) {
		unregister_chrdev_region(citadel_devt, CITADEL_MAX_DEVICES);
		return PTR_ERR(citadel_class);
	}

	ret = spi_register_driver(&citadel_spi_driver);
	if (ret) {
		class_destroy(citadel_class);
		unregister_chrdev_region(citadel_devt, CITADEL_MAX_DEVICES);
	}
	return ret;
}

static void __exit citadel_exit(void)
{
	spi_unregister_driver(&citadel_spi_driver);
	class_destroy(citadel_class);
	unregister_chrdev_region(citadel_devt, CITADEL_MAX_DEVICES);
}
module_init(citadel_init);
module_exit(citadel_exit);

MODULE_AUTHOR("Fernando Lugo <flugo@google.com>");
MODULE_DESCRIPTION("Google Citadel SPI transport driver");
MODULE_LICENSE("GPL");
