// SPDX-License-Identifier: GPL-2.0-only
/*
 * STMicroelectronics ST21NFC NFC controller, I2C transport.
 *
 * The NCI stack runs in userspace: this driver exposes the raw NCI
 * byte stream through /dev/st21nfc with poll() wake-up on the IRQ line,
 * plus the reset/polarity control ioctls used by the Android NFC HAL.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <uapi/linux/st21nfc.h>

#define MAX_BUFFER_SIZE 260
#define HEADER_LENGTH 3
#define IDLE_CHARACTER 0x7e
#define WAKEUP_SRC_TIMEOUT 2000

enum st21nfc_read_state {
	ST21NFC_HEADER,
	ST21NFC_PAYLOAD
};

struct st21nfc_device {
	wait_queue_head_t read_wq;
	struct mutex read_mutex;
	struct mutex polarity_mutex;
	struct i2c_client *client;
	struct miscdevice st21nfc_device;
	u8 buffer[MAX_BUFFER_SIZE];
	bool irq_enabled;
	bool device_open;
	spinlock_t irq_enabled_lock;
	enum st21nfc_read_state r_state_current;
	int irq;
	struct gpio_desc *gpiod_irq;
	struct gpio_desc *gpiod_reset;
	unsigned int polarity_mode;
};

static void st21nfc_disable_irq(struct st21nfc_device *st21nfc_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&st21nfc_dev->irq_enabled_lock, flags);
	if (st21nfc_dev->irq_enabled) {
		disable_irq_nosync(st21nfc_dev->irq);
		st21nfc_dev->irq_enabled = false;
	}
	spin_unlock_irqrestore(&st21nfc_dev->irq_enabled_lock, flags);
}

static void st21nfc_enable_irq(struct st21nfc_device *st21nfc_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&st21nfc_dev->irq_enabled_lock, flags);
	if (!st21nfc_dev->irq_enabled) {
		st21nfc_dev->irq_enabled = true;
		enable_irq(st21nfc_dev->irq);
	}
	spin_unlock_irqrestore(&st21nfc_dev->irq_enabled_lock, flags);
}

static irqreturn_t st21nfc_dev_irq_handler(int irq, void *dev_id)
{
	struct st21nfc_device *st21nfc_dev = dev_id;

	if (device_may_wakeup(&st21nfc_dev->client->dev))
		pm_wakeup_event(&st21nfc_dev->client->dev,
				WAKEUP_SRC_TIMEOUT);

	st21nfc_disable_irq(st21nfc_dev);
	wake_up_interruptible(&st21nfc_dev->read_wq);

	return IRQ_HANDLED;
}

static int st21nfc_set_polaritymode(struct st21nfc_device *st21nfc_dev,
				    unsigned int mode)
{
	unsigned int irq_type;
	int ret;

	switch (mode) {
	case IRQF_TRIGGER_RISING:
		irq_type = IRQ_TYPE_EDGE_RISING;
		break;
	case IRQF_TRIGGER_HIGH:
		irq_type = IRQ_TYPE_LEVEL_HIGH;
		break;
	default:
		irq_type = IRQ_TYPE_EDGE_RISING;
		mode = IRQF_TRIGGER_RISING;
		break;
	}

	mutex_lock(&st21nfc_dev->polarity_mutex);
	ret = irq_set_irq_type(st21nfc_dev->irq, irq_type);
	if (!ret)
		st21nfc_dev->polarity_mode = mode;
	mutex_unlock(&st21nfc_dev->polarity_mutex);

	return ret;
}

static void st21nfc_pulse_reset(struct st21nfc_device *st21nfc_dev)
{
	if (!IS_ERR_OR_NULL(st21nfc_dev->gpiod_reset)) {
		/* Double pulse is needed to exit the quick boot mode. */
		gpiod_set_value(st21nfc_dev->gpiod_reset, 1);
		msleep(20);
		gpiod_set_value(st21nfc_dev->gpiod_reset, 0);
		usleep_range(10000, 11000);
		gpiod_set_value(st21nfc_dev->gpiod_reset, 1);
		msleep(20);
		gpiod_set_value(st21nfc_dev->gpiod_reset, 0);
	}
	st21nfc_dev->r_state_current = ST21NFC_HEADER;
}

static ssize_t st21nfc_dev_read(struct file *filp, char __user *buf,
				size_t count, loff_t *offset)
{
	struct st21nfc_device *st21nfc_dev = container_of(filp->private_data,
							 struct st21nfc_device,
							 st21nfc_device);
	int ret, idle = 0;

	if (count == 0)
		return 0;

	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	mutex_lock(&st21nfc_dev->read_mutex);

	ret = i2c_master_recv(st21nfc_dev->client, st21nfc_dev->buffer, count);
	if (ret < 0) {
		dev_err(&st21nfc_dev->client->dev,
			"i2c_master_recv returned %d\n", ret);
		mutex_unlock(&st21nfc_dev->read_mutex);
		return ret;
	}

	if (st21nfc_dev->r_state_current == ST21NFC_HEADER) {
		for (idle = 0;
		     idle < ret && st21nfc_dev->buffer[idle] == IDLE_CHARACTER;
		     idle++)
			;

		if (idle > 0 && idle < HEADER_LENGTH) {
			memmove(st21nfc_dev->buffer,
				st21nfc_dev->buffer + idle, ret - idle);
			ret = i2c_master_recv(st21nfc_dev->client,
					      st21nfc_dev->buffer + ret - idle,
					      idle);
			if (ret < 0) {
				dev_err(&st21nfc_dev->client->dev,
					"i2c_master_recv returned %d\n", ret);
				mutex_unlock(&st21nfc_dev->read_mutex);
				return ret;
			}
			ret = count;
		}
	}
	mutex_unlock(&st21nfc_dev->read_mutex);

	if (ret > count)
		return -EIO;

	if (st21nfc_dev->r_state_current == ST21NFC_HEADER) {
		if (ret >= HEADER_LENGTH && st21nfc_dev->buffer[2] > 0)
			st21nfc_dev->r_state_current = ST21NFC_PAYLOAD;
	} else {
		st21nfc_dev->r_state_current = ST21NFC_HEADER;
	}

	if (copy_to_user(buf, st21nfc_dev->buffer, ret))
		return -EFAULT;

	return ret;
}

static ssize_t st21nfc_dev_write(struct file *filp, const char __user *buf,
				 size_t count, loff_t *offset)
{
	struct st21nfc_device *st21nfc_dev = container_of(filp->private_data,
							 struct st21nfc_device,
							 st21nfc_device);
	char *tmp;
	int ret;

	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	tmp = memdup_user(buf, count);
	if (IS_ERR(tmp))
		return PTR_ERR(tmp);

	ret = i2c_master_send(st21nfc_dev->client, tmp, count);
	kfree(tmp);
	if (ret != count)
		return -EIO;

	return ret;
}

static int st21nfc_dev_open(struct inode *inode, struct file *filp)
{
	struct st21nfc_device *st21nfc_dev = container_of(filp->private_data,
							 struct st21nfc_device,
							 st21nfc_device);

	if (st21nfc_dev->device_open)
		return -EBUSY;
	st21nfc_dev->device_open = true;
	return 0;
}

static int st21nfc_release(struct inode *inode, struct file *file)
{
	struct st21nfc_device *st21nfc_dev = container_of(file->private_data,
							 struct st21nfc_device,
							 st21nfc_device);

	st21nfc_dev->device_open = false;
	return 0;
}

static long st21nfc_dev_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	struct st21nfc_device *st21nfc_dev = container_of(filp->private_data,
							 struct st21nfc_device,
							 st21nfc_device);
	int ret = 0;

	switch (cmd) {
	case ST21NFC_SET_POLARITY_RISING:
		ret = st21nfc_set_polaritymode(st21nfc_dev,
					       IRQF_TRIGGER_RISING);
		break;
	case ST21NFC_SET_POLARITY_HIGH:
		ret = st21nfc_set_polaritymode(st21nfc_dev, IRQF_TRIGGER_HIGH);
		break;
	case ST21NFC_PULSE_RESET:
		st21nfc_pulse_reset(st21nfc_dev);
		break;
	case ST21NFC_GET_WAKEUP:
		ret = gpiod_get_value_cansleep(st21nfc_dev->gpiod_irq);
		if (ret != 0)
			ret = 1;
		break;
	case ST21NFC_GET_POLARITY:
		ret = st21nfc_dev->polarity_mode;
		break;
	case ST21NFC_RECOVERY:
		if (!IS_ERR_OR_NULL(st21nfc_dev->gpiod_reset)) {
			disable_irq(st21nfc_dev->irq);
			st21nfc_dev->irq_enabled = false;
			gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 1);
			usleep_range(10000, 11000);
			ret = gpiod_direction_output(st21nfc_dev->gpiod_irq, 1);
			if (ret)
				break;
			usleep_range(10000, 11000);
			gpiod_set_value_cansleep(st21nfc_dev->gpiod_reset, 0);
			msleep(20);
			gpiod_set_value_cansleep(st21nfc_dev->gpiod_irq, 0);
			msleep(20);
			gpiod_set_value_cansleep(st21nfc_dev->gpiod_irq, 1);
			msleep(20);
			gpiod_set_value_cansleep(st21nfc_dev->gpiod_irq, 0);
			msleep(20);
			ret = gpiod_direction_input(st21nfc_dev->gpiod_irq);
			if (!ret) {
				enable_irq(st21nfc_dev->irq);
				st21nfc_dev->irq_enabled = true;
			}
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}
	return ret;
}

static __poll_t st21nfc_poll(struct file *file, poll_table *wait)
{
	struct st21nfc_device *st21nfc_dev = container_of(file->private_data,
							 struct st21nfc_device,
							 st21nfc_device);
	unsigned int mask = 0;
	int pinlev;

	poll_wait(file, &st21nfc_dev->read_wq, wait);

	pinlev = gpiod_get_value_cansleep(st21nfc_dev->gpiod_irq);
	if (pinlev != 0) {
		mask = POLLIN | POLLRDNORM;
		st21nfc_disable_irq(st21nfc_dev);
	} else if (!st21nfc_dev->irq_enabled) {
		st21nfc_enable_irq(st21nfc_dev);
	}

	return mask;
}

static const struct file_operations st21nfc_dev_fops = {
	.owner = THIS_MODULE,
	.llseek = noop_llseek,
	.read = st21nfc_dev_read,
	.write = st21nfc_dev_write,
	.open = st21nfc_dev_open,
	.poll = st21nfc_poll,
	.release = st21nfc_release,
	.unlocked_ioctl = st21nfc_dev_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = st21nfc_dev_ioctl,
#endif
};

static int st21nfc_probe(struct i2c_client *client)
{
	struct st21nfc_device *st21nfc_dev;
	struct device *dev = &client->dev;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	st21nfc_dev = devm_kzalloc(dev, sizeof(*st21nfc_dev), GFP_KERNEL);
	if (!st21nfc_dev)
		return -ENOMEM;

	st21nfc_dev->client = client;
	st21nfc_dev->r_state_current = ST21NFC_HEADER;
	st21nfc_dev->polarity_mode = IRQF_TRIGGER_RISING;

	st21nfc_dev->gpiod_irq = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(st21nfc_dev->gpiod_irq))
		return dev_err_probe(dev, PTR_ERR(st21nfc_dev->gpiod_irq),
				     "failed to get irq GPIO\n");

	/* Active-low reset: logical 0 is the normal (released) state. */
	st21nfc_dev->gpiod_reset = devm_gpiod_get_optional(dev, "reset",
							   GPIOD_OUT_LOW);
	if (IS_ERR(st21nfc_dev->gpiod_reset))
		return dev_err_probe(dev, PTR_ERR(st21nfc_dev->gpiod_reset),
				     "failed to get reset GPIO\n");

	st21nfc_dev->irq = gpiod_to_irq(st21nfc_dev->gpiod_irq);
	if (st21nfc_dev->irq < 0)
		st21nfc_dev->irq = client->irq;
	if (st21nfc_dev->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "no NFC interrupt\n");

	ret = devm_request_irq(dev, st21nfc_dev->irq,
			       st21nfc_dev_irq_handler,
			       IRQF_TRIGGER_RISING,
			       "st21nfc", st21nfc_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request IRQ\n");
	disable_irq(st21nfc_dev->irq);
	st21nfc_dev->irq_enabled = false;

	init_waitqueue_head(&st21nfc_dev->read_wq);
	mutex_init(&st21nfc_dev->read_mutex);
	mutex_init(&st21nfc_dev->polarity_mutex);
	spin_lock_init(&st21nfc_dev->irq_enabled_lock);

	st21nfc_pulse_reset(st21nfc_dev);

	st21nfc_dev->st21nfc_device.minor = MISC_DYNAMIC_MINOR;
	st21nfc_dev->st21nfc_device.name = "st21nfc";
	st21nfc_dev->st21nfc_device.fops = &st21nfc_dev_fops;
	st21nfc_dev->st21nfc_device.parent = dev;

	i2c_set_clientdata(client, st21nfc_dev);
	ret = misc_register(&st21nfc_dev->st21nfc_device);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register misc device\n");

	device_init_wakeup(dev, true);

	dev_dbg(dev, "ST21NFC ready (irq %d)\n", st21nfc_dev->irq);
	return 0;
}

static void st21nfc_remove(struct i2c_client *client)
{
	struct st21nfc_device *st21nfc_dev = i2c_get_clientdata(client);

	misc_deregister(&st21nfc_dev->st21nfc_device);
	device_init_wakeup(&client->dev, false);
}

static int st21nfc_suspend(struct device *dev)
{
	struct st21nfc_device *st21nfc_dev =
		i2c_get_clientdata(to_i2c_client(dev));

	if (device_may_wakeup(dev) && st21nfc_dev->irq_enabled)
		enable_irq_wake(st21nfc_dev->irq);
	return 0;
}

static int st21nfc_resume(struct device *dev)
{
	struct st21nfc_device *st21nfc_dev =
		i2c_get_clientdata(to_i2c_client(dev));

	if (device_may_wakeup(dev) && st21nfc_dev->irq_enabled)
		disable_irq_wake(st21nfc_dev->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(st21nfc_pm_ops, st21nfc_suspend,
				st21nfc_resume);

static const struct i2c_device_id st21nfc_id[] = {
	{ "st21nfc", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st21nfc_id);

static const struct of_device_id st21nfc_of_match[] = {
	{ .compatible = "st,st21nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, st21nfc_of_match);

static struct i2c_driver st21nfc_driver = {
	.driver = {
		.name = "st21nfc",
		.of_match_table = st21nfc_of_match,
		.pm = pm_sleep_ptr(&st21nfc_pm_ops),
	},
	.probe = st21nfc_probe,
	.remove = st21nfc_remove,
	.id_table = st21nfc_id,
};
module_i2c_driver(st21nfc_driver);

MODULE_DESCRIPTION("STMicroelectronics ST21NFC I2C driver");
MODULE_LICENSE("GPL");
