// SPDX-License-Identifier: GPL-2.0-only
/*
 * IDT P9382 / P9221 Qi wireless power receiver.
 *
 * The receiver autonomously negotiates with the Qi transmitter and drives the
 * PMIC charging input. This driver enables the receiver, handles its
 * interrupts, and exposes the status and output measurements through the
 * "wireless" power supply.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/workqueue.h>

/* Common registers */
#define P9382_CHIP_ID			0x00
#define P9382_STATUS			0x34
#define P9382_INT			0x36
#define P9382_INT_ENABLE		0x38
#define P9382_INT_CLEAR			0x3a
#define P9382_ILIM_SET			0x3d
#define P9382_VOUT			0x42
#define P9382_IOUT			0x44
#define P9382_SYSTEM_MODE		0x4c
#define P9382_COM			0x4e
#define P9382_DIE_TEMP_ADC		0x66
#define P9382_FOD			0x70

#define P9382_CHIP_ID_P9382		0x9381

#define P9382_FOD_LEN			16
#define P9382_ILIM_MAX			0x0e	/* 1.6 A */

/* STATUS / INT bits */
#define P9382_STAT_OVC			BIT(0)
#define P9382_STAT_OVV			BIT(1)
#define P9382_STAT_OVT			BIT(2)
#define P9382_STAT_UV			BIT(3)
#define P9382_STAT_MODECHANGED		BIT(5)
#define P9382_STAT_VRECTON		BIT(6)
#define P9382_STAT_VOUTCHANGED		BIT(7)
#define P9382_STAT_LIMIT_MASK		(P9382_STAT_OVC | P9382_STAT_OVV | \
					 P9382_STAT_OVT | P9382_STAT_UV)

/* COM register commands */
#define P9382_COM_CLEAR_INT		BIT(5)

#define P9382_INT_MASK			(P9382_STAT_LIMIT_MASK | \
					 P9382_STAT_VRECTON | \
					 P9382_STAT_VOUTCHANGED | \
					 P9382_STAT_MODECHANGED)

#define P9382_MONITOR_MS		1000

struct p9382_charger {
	struct device *dev;
	struct i2c_client *client;
	struct power_supply *psy;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *boot_enable_gpio;
	struct gpio_desc *switch_gpio;
	struct mutex io_lock;
	struct delayed_work monitor_work;
	int irq;
	u16 chip_id;
	u32 max_vout_uv;
	u8 fod_bpp[P9382_FOD_LEN];
	int fod_bpp_len;
	u8 fod_epp[P9382_FOD_LEN];
	int fod_epp_len;
	bool online;
	bool enabled;
};

static int p9382_read(struct p9382_charger *p, u16 reg, void *buf, size_t len)
{
	struct i2c_msg msgs[2];
	u8 wbuf[2];
	int ret;

	wbuf[0] = reg >> 8;
	wbuf[1] = reg & 0xff;

	msgs[0].addr = p->client->addr;
	msgs[0].flags = p->client->flags & I2C_M_TEN;
	msgs[0].len = sizeof(wbuf);
	msgs[0].buf = wbuf;

	msgs[1].addr = p->client->addr;
	msgs[1].flags = I2C_M_RD | (p->client->flags & I2C_M_TEN);
	msgs[1].len = len;
	msgs[1].buf = buf;

	mutex_lock(&p->io_lock);
	ret = i2c_transfer(p->client->adapter, msgs, ARRAY_SIZE(msgs));
	mutex_unlock(&p->io_lock);

	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int p9382_write(struct p9382_charger *p, u16 reg, const void *buf,
		       size_t len)
{
	size_t datalen = 2 + len;
	u8 *data;
	int ret;

	data = kmalloc(datalen, GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data[0] = reg >> 8;
	data[1] = reg & 0xff;
	memcpy(&data[2], buf, len);

	mutex_lock(&p->io_lock);
	ret = i2c_master_send(p->client, data, datalen);
	mutex_unlock(&p->io_lock);
	kfree(data);

	if (ret < 0)
		return ret;
	return ret == datalen ? 0 : -EIO;
}

static int p9382_read8(struct p9382_charger *p, u16 reg, u8 *val)
{
	return p9382_read(p, reg, val, sizeof(*val));
}

static int p9382_read16(struct p9382_charger *p, u16 reg, u16 *val)
{
	__le16 data;
	int ret;

	ret = p9382_read(p, reg, &data, sizeof(data));
	if (!ret)
		*val = le16_to_cpu(data);
	return ret;
}

static int p9382_write8(struct p9382_charger *p, u16 reg, u8 val)
{
	return p9382_write(p, reg, &val, sizeof(val));
}

static int p9382_write16(struct p9382_charger *p, u16 reg, u16 val)
{
	__le16 data = cpu_to_le16(val);

	return p9382_write(p, reg, &data, sizeof(data));
}

static int p9382_send_cmd(struct p9382_charger *p, u8 cmd)
{
	u8 cur;
	int ret;
	int i;

	for (i = 0; i < 5; i++) {
		ret = p9382_read8(p, P9382_COM, &cur);
		if (ret == 0 && cur == 0)
			break;
		msleep(25);
	}

	if (i == 5)
		return -EBUSY;

	ret = p9382_write8(p, P9382_COM, cmd);
	if (ret)
		dev_err(p->dev, "failed to send command 0x%02x: %d\n", cmd,
			ret);
	return ret;
}

static int p9382_clear_interrupts(struct p9382_charger *p, u16 mask)
{
	int ret;

	ret = p9382_write16(p, P9382_INT_CLEAR, mask);
	if (ret) {
		dev_err(p->dev, "failed to clear interrupts 0x%04x: %d\n",
			mask, ret);
		return ret;
	}

	return p9382_send_cmd(p, P9382_COM_CLEAR_INT);
}

static int p9382_enable_interrupts(struct p9382_charger *p)
{
	int ret;

	ret = p9382_clear_interrupts(p, P9382_INT_MASK);
	if (ret)
		return ret;

	ret = p9382_write8(p, P9382_INT_ENABLE, P9382_INT_MASK);
	if (ret)
		dev_err(p->dev, "failed to enable interrupts: %d\n", ret);
	return ret;
}

static int p9382_write_fod(struct p9382_charger *p)
{
	const u8 *fod;
	size_t len;
	u8 verify[P9382_FOD_LEN];
	int ret;

	/* Prefer the EPP table when the transmitter negotiated EPP. */
	if (p->fod_epp_len && p9382_read8(p, P9382_SYSTEM_MODE, &verify[0]) == 0 &&
	    (verify[0] & BIT(3))) {
		fod = p->fod_epp;
		len = p->fod_epp_len;
	} else if (p->fod_bpp_len) {
		fod = p->fod_bpp;
		len = p->fod_bpp_len;
	} else {
		return 0;
	}

	ret = p9382_write(p, P9382_FOD, fod, len);
	if (ret)
		return ret;

	ret = p9382_read(p, P9382_FOD, verify, len);
	if (ret)
		return ret;

	if (memcmp(fod, verify, len)) {
		dev_warn(p->dev, "FOD table readback mismatch\n");
		return -EIO;
	}

	return 0;
}

static void p9382_set_online(struct p9382_charger *p, bool online)
{
	if (p->online == online)
		return;

	p->online = online;

	if (online) {
		int ret;

		ret = p9382_enable_interrupts(p);
		if (ret)
			dev_warn(p->dev, "could not enable interrupts: %d\n",
				 ret);

		/* Allow the receiver to deliver its maximum output current. */
		ret = p9382_write8(p, P9382_ILIM_SET, P9382_ILIM_MAX);
		if (ret)
			dev_warn(p->dev, "could not raise current limit: %d\n",
				 ret);

		p9382_write_fod(p);
		schedule_delayed_work(&p->monitor_work,
				      msecs_to_jiffies(P9382_MONITOR_MS));
		dev_dbg(p->dev, "wireless power online\n");
	} else {
		dev_dbg(p->dev, "wireless power offline\n");
	}

	power_supply_changed(p->psy);
}

static void p9382_monitor_work(struct work_struct *work)
{
	struct p9382_charger *p = container_of(to_delayed_work(work),
					       struct p9382_charger,
					       monitor_work);
	u16 status;
	int ret;

	ret = p9382_read16(p, P9382_STATUS, &status);
	if (ret) {
		dev_dbg(p->dev, "receiver no longer responds: %d\n", ret);
		p9382_set_online(p, false);
		return;
	}

	if (status & P9382_STAT_LIMIT_MASK)
		dev_warn(p->dev, "receiver limit event, status 0x%04x\n",
			 status);

	schedule_delayed_work(&p->monitor_work,
			      msecs_to_jiffies(P9382_MONITOR_MS));
}

static irqreturn_t p9382_irq_thread(int irq, void *data)
{
	struct p9382_charger *p = data;
	u16 src;
	int ret;

	ret = p9382_read16(p, P9382_INT, &src);
	if (ret) {
		dev_err(p->dev, "failed to read interrupt register: %d\n", ret);
		return IRQ_HANDLED;
	}

	if (!src)
		return IRQ_HANDLED;

	ret = p9382_clear_interrupts(p, src);
	if (ret)
		return IRQ_HANDLED;

	if (src & P9382_STAT_LIMIT_MASK)
		dev_warn(p->dev, "receiver limit event 0x%04x\n", src);

	if (src & P9382_STAT_VRECTON) {
		dev_dbg(p->dev, "receiver in field, interrupt 0x%04x\n", src);
		p9382_set_online(p, true);
	} else if (!p->online && (src & P9382_STAT_VOUTCHANGED)) {
		p9382_set_online(p, true);
	}

	return IRQ_HANDLED;
}

static irqreturn_t p9382_det_irq_thread(int irq, void *data)
{
	struct p9382_charger *p = data;

	dev_dbg(p->dev, "alignment/detect interrupt, online=%d\n", p->online);
	return IRQ_HANDLED;
}

static bool p9382_read_chip_id(struct p9382_charger *p)
{
	int ret;

	ret = p9382_read16(p, P9382_CHIP_ID, &p->chip_id);
	if (!ret)
		return true;

	/*
	 * The receiver is unpowered when no transmitter is present. Turning
	 * on the reverse-power boost lets us read the chip ID once.
	 */
	if (p->boot_enable_gpio) {
		gpiod_set_value_cansleep(p->boot_enable_gpio, 1);
		if (p->switch_gpio)
			gpiod_set_value_cansleep(p->switch_gpio, 1);
		usleep_range(50000, 60000);
		ret = p9382_read16(p, P9382_CHIP_ID, &p->chip_id);
		if (p->switch_gpio)
			gpiod_set_value_cansleep(p->switch_gpio, 0);
		gpiod_set_value_cansleep(p->boot_enable_gpio, 0);
	}

	if (ret) {
		if (of_device_is_compatible(p->dev->of_node, "idt,p9382") &&
		    p->client->addr == 0x3b)
			p->chip_id = P9382_CHIP_ID_P9382;
		dev_dbg(p->dev, "receiver not responding at probe: %d\n", ret);
		return false;
	}

	return true;
}

static int p9382_get_property(struct power_supply *psy,
			      enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct p9382_charger *p = power_supply_get_drvdata(psy);
	u16 raw16;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = p->online && p->enabled;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = (p->online && p->enabled) ?
			      POWER_SUPPLY_STATUS_CHARGING :
			      POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = p->max_vout_uv;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = 0;
		if (!p->online)
			return 0;
		ret = p9382_read16(p, P9382_VOUT, &raw16);
		if (ret)
			return 0;
		val->intval = raw16 * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = 0;
		if (!p->online)
			return 0;
		ret = p9382_read16(p, P9382_IOUT, &raw16);
		if (ret)
			return 0;
		val->intval = raw16 * 1000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = 1600000;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = 0;
		if (!p->online)
			return 0;
		ret = p9382_read16(p, P9382_DIE_TEMP_ADC, &raw16);
		if (ret)
			return 0;
		raw16 &= GENMASK(11, 0);
		val->intval = (raw16 * 10 / 107 - 247) * 10;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property p9382_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
};

static const struct power_supply_desc p9382_psy_desc = {
	.name = "wireless",
	.type = POWER_SUPPLY_TYPE_WIRELESS,
	.properties = p9382_props,
	.num_properties = ARRAY_SIZE(p9382_props),
	.get_property = p9382_get_property,
};

static int p9382_parse_dt(struct p9382_charger *p)
{
	struct device_node *np = p->dev->of_node;
	int len;
	int ret;

	p->max_vout_uv = 9000000;
	if (!of_property_read_u32(np, "max-vout-microvolt", &p->max_vout_uv) &&
	    (p->max_vout_uv < 3500000 || p->max_vout_uv > 29000000)) {
		dev_err(p->dev, "max-vout-microvolt out of range\n");
		return -EINVAL;
	}

	len = of_property_count_elems_of_size(np, "fod-bpp", sizeof(u8));
	if (len > 0) {
		if (len > P9382_FOD_LEN)
			return -EINVAL;
		ret = of_property_read_u8_array(np, "fod-bpp", p->fod_bpp,
						len);
		if (ret)
			return ret;
		p->fod_bpp_len = len;
	}

	len = of_property_count_elems_of_size(np, "fod-epp", sizeof(u8));
	if (len > 0) {
		if (len > P9382_FOD_LEN)
			return -EINVAL;
		ret = of_property_read_u8_array(np, "fod-epp", p->fod_epp,
						len);
		if (ret)
			return ret;
		p->fod_epp_len = len;
	}

	return 0;
}

static const struct i2c_device_id p9382_id[] = {
	{ "p9382", 0 },
	{ "p9221", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, p9382_id);

static const struct of_device_id p9382_of_match[] = {
	{ .compatible = "idt,p9382" },
	{ .compatible = "idt,p9221" },
	{ }
};
MODULE_DEVICE_TABLE(of, p9382_of_match);

static int p9382_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct device *dev = &client->dev;
	struct p9382_charger *p;
	u16 chip_id = 0;
	bool responding;
	int irq;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -EOPNOTSUPP,
				     "I2C adapter lacks raw I2C support\n");

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->dev = dev;
	p->client = client;
	i2c_set_clientdata(client, p);
	mutex_init(&p->io_lock);
	INIT_DELAYED_WORK(&p->monitor_work, p9382_monitor_work);

	ret = p9382_parse_dt(p);
	if (ret)
		return ret;

	p->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(p->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(p->enable_gpio),
				     "failed to get enable GPIO\n");

	p->boot_enable_gpio = devm_gpiod_get_optional(dev, "boot-enable",
						      GPIOD_OUT_LOW);
	if (IS_ERR(p->boot_enable_gpio))
		return dev_err_probe(dev, PTR_ERR(p->boot_enable_gpio),
				     "failed to get boot-enable GPIO\n");

	p->switch_gpio = devm_gpiod_get_optional(dev, "switch", GPIOD_OUT_LOW);
	if (IS_ERR(p->switch_gpio))
		return dev_err_probe(dev, PTR_ERR(p->switch_gpio),
				     "failed to get switch GPIO\n");

	p->enabled = true;

	/* Reading the ID also verifies the I2C link when the chip is powered. */
	responding = p9382_read_chip_id(p);
	if (!p->chip_id) {
		dev_warn(dev, "chip ID unavailable, continuing without it\n");
		chip_id = P9382_CHIP_ID_P9382;
	} else {
		chip_id = p->chip_id;
	}

	if (responding)
		p9382_enable_interrupts(p);

	psy_cfg.drv_data = p;
	psy_cfg.fwnode = dev_fwnode(dev);
	p->psy = devm_power_supply_register(dev, &p9382_psy_desc, &psy_cfg);
	if (IS_ERR(p->psy))
		return dev_err_probe(dev, PTR_ERR(p->psy),
				     "failed to register wireless supply\n");

	irq = of_irq_get_byname(dev->of_node, "int");
	if (irq < 0)
		irq = client->irq;
	if (irq <= 0)
		return dev_err_probe(dev, irq ?: -EINVAL,
				     "failed to get main interrupt\n");
	p->irq = irq;

	ret = devm_request_threaded_irq(dev, irq, NULL, p9382_irq_thread,
					IRQF_ONESHOT | IRQF_TRIGGER_LOW,
					"p9382-int", p);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request main IRQ\n");

	irq = of_irq_get_byname(dev->of_node, "det");
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL,
						p9382_det_irq_thread,
						IRQF_ONESHOT |
						IRQF_TRIGGER_RISING,
						"p9382-det", p);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request detect IRQ\n");
	}

	device_init_wakeup(dev, true);

	if (responding)
		dev_info(dev, "IDT wireless receiver ready (chip ID 0x%04x)\n",
			 chip_id);
	else
		dev_info(dev, "IDT wireless receiver ready (not in field, assuming 0x%04x)\n",
			 chip_id);

	return 0;
}

static void p9382_remove(struct i2c_client *client)
{
	struct p9382_charger *p = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&p->monitor_work);
	device_init_wakeup(p->dev, false);
}

static int p9382_suspend(struct device *dev)
{
	struct p9382_charger *p = dev_get_drvdata(dev);

	disable_irq(p->irq);
	cancel_delayed_work_sync(&p->monitor_work);
	dev_dbg(p->dev, "suspend: monitor quiesced\n");
	return 0;
}

static int p9382_resume(struct device *dev)
{
	struct p9382_charger *p = dev_get_drvdata(dev);

	enable_irq(p->irq);
	if (p->online)
		schedule_delayed_work(&p->monitor_work,
				      msecs_to_jiffies(P9382_MONITOR_MS));
	dev_dbg(p->dev, "resume: monitor restarted\n");
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(p9382_pm_ops, p9382_suspend, p9382_resume);

static struct i2c_driver p9382_driver = {
	.driver = {
		.name = "p9382",
		.of_match_table = p9382_of_match,
		.pm = pm_sleep_ptr(&p9382_pm_ops),
	},
	.probe = p9382_probe,
	.remove = p9382_remove,
	.id_table = p9382_id,
};
module_i2c_driver(p9382_driver);

MODULE_DESCRIPTION("IDT P9382 wireless power receiver driver");
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Google LLC");
