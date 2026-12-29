// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021, The Linux Foundation. All rights reserved.
 */

#include <linux/bitops.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioport.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mfd/core.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#define I2C_INTR_STATUS_BASE		0x0550
#define INT_RT_STS_OFFSET		0x10
#define INT_SET_TYPE_OFFSET		0x11
#define INT_POL_HIGH_OFFSET		0x12
#define INT_POL_LOW_OFFSET		0x13
#define INT_LATCHED_CLR_OFFSET		0x14
#define INT_EN_SET_OFFSET		0x15
#define INT_EN_CLR_OFFSET		0x16
#define INT_LATCHED_STS_OFFSET		0x18

#define PM8008_MISC_CHIP_ENABLE		0x0950
#define PM8008_CHIP_ENABLE_BIT		BIT(0)

enum {
	PM8008_MISC,
	PM8008_TEMP_ALARM,
	PM8008_GPIO1,
	PM8008_GPIO2,
	PM8008_NUM_PERIPHS,
};

enum pm8008_chip_type {
	TYPE_PM8008,
	TYPE_PM8010,
};

#define PM8008_PERIPH_0_BASE	0x900
#define PM8008_PERIPH_1_BASE	0x2400
#define PM8008_PERIPH_2_BASE	0xc000
#define PM8008_PERIPH_3_BASE	0xc100

#define PM8008_TEMP_ALARM_ADDR	PM8008_PERIPH_1_BASE
#define PM8008_GPIO1_ADDR	PM8008_PERIPH_2_BASE
#define PM8008_GPIO2_ADDR	PM8008_PERIPH_3_BASE

/* PM8008 IRQ numbers */
#define PM8008_IRQ_MISC_UVLO	0
#define PM8008_IRQ_MISC_OVLO	1
#define PM8008_IRQ_MISC_OTST2	2
#define PM8008_IRQ_MISC_OTST3	3
#define PM8008_IRQ_MISC_LDO_OCP	4
#define PM8008_IRQ_TEMP_ALARM	5
#define PM8008_IRQ_GPIO1	6
#define PM8008_IRQ_GPIO2	7

#define PM8010_IRQ_MISC_MBG_FAULT	0
#define PM8010_IRQ_MISC_LDO_OCP		4

enum {
	SET_TYPE_INDEX,
	POLARITY_HI_INDEX,
	POLARITY_LO_INDEX,
};

static const unsigned int pm8008_config_regs[] = {
	INT_SET_TYPE_OFFSET,
	INT_POL_HIGH_OFFSET,
	INT_POL_LOW_OFFSET,
};

#define _IRQ(_irq, _off, _mask, _types)			\
	[_irq] = {					\
		.reg_offset = (_off),			\
		.mask = (_mask),			\
		.type = {				\
			.type_reg_offset = (_off),	\
			.types_supported = (_types),	\
		},					\
	}

static const struct regmap_irq pm8008_irqs[] = {
	_IRQ(PM8008_IRQ_MISC_UVLO,    PM8008_MISC,	BIT(0), IRQ_TYPE_EDGE_RISING),
	_IRQ(PM8008_IRQ_MISC_OVLO,    PM8008_MISC,	BIT(1), IRQ_TYPE_EDGE_RISING),
	_IRQ(PM8008_IRQ_MISC_OTST2,   PM8008_MISC,	BIT(2), IRQ_TYPE_EDGE_RISING),
	_IRQ(PM8008_IRQ_MISC_OTST3,   PM8008_MISC,	BIT(3), IRQ_TYPE_EDGE_RISING),
	_IRQ(PM8008_IRQ_MISC_LDO_OCP, PM8008_MISC,	BIT(4), IRQ_TYPE_EDGE_RISING),
	_IRQ(PM8008_IRQ_TEMP_ALARM,   PM8008_TEMP_ALARM,BIT(0), IRQ_TYPE_SENSE_MASK),
	_IRQ(PM8008_IRQ_GPIO1,	      PM8008_GPIO1,	BIT(0), IRQ_TYPE_SENSE_MASK),
	_IRQ(PM8008_IRQ_GPIO2,	      PM8008_GPIO2,	BIT(0), IRQ_TYPE_SENSE_MASK),
};

static const struct regmap_irq pm8010_irqs[] = {
	_IRQ(PM8010_IRQ_MISC_MBG_FAULT, PM8008_MISC, BIT(0), IRQ_TYPE_EDGE_RISING),
	_IRQ(PM8010_IRQ_MISC_LDO_OCP, PM8008_MISC, BIT(4), IRQ_TYPE_EDGE_RISING),
	_IRQ(PM8008_IRQ_TEMP_ALARM, PM8008_TEMP_ALARM, BIT(0), IRQ_TYPE_SENSE_MASK),
};

static const unsigned int pm8008_periph_base[] = {
	PM8008_PERIPH_0_BASE,
	PM8008_PERIPH_1_BASE,
	PM8008_PERIPH_2_BASE,
	PM8008_PERIPH_3_BASE,
};

static unsigned int pm8008_get_irq_reg(struct regmap_irq_chip_data *data,
				       unsigned int base, int index)
{
	/* Simple linear addressing for the main status register */
	if (base == I2C_INTR_STATUS_BASE)
		return base + index;

	return pm8008_periph_base[index] + base;
}

static int pm8008_set_type_config(unsigned int **buf, unsigned int type,
				  const struct regmap_irq *irq_data, int idx,
				  void *irq_drv_data)
{
	switch (type) {
	case IRQ_TYPE_EDGE_FALLING:
	case IRQ_TYPE_LEVEL_LOW:
		buf[POLARITY_HI_INDEX][idx] &= ~irq_data->mask;
		buf[POLARITY_LO_INDEX][idx] |= irq_data->mask;
		break;

	case IRQ_TYPE_EDGE_RISING:
	case IRQ_TYPE_LEVEL_HIGH:
		buf[POLARITY_HI_INDEX][idx] |= irq_data->mask;
		buf[POLARITY_LO_INDEX][idx] &= ~irq_data->mask;
		break;

	case IRQ_TYPE_EDGE_BOTH:
		buf[POLARITY_HI_INDEX][idx] |= irq_data->mask;
		buf[POLARITY_LO_INDEX][idx] |= irq_data->mask;
		break;

	default:
		return -EINVAL;
	}

	if (type & IRQ_TYPE_EDGE_BOTH)
		buf[SET_TYPE_INDEX][idx] |= irq_data->mask;
	else
		buf[SET_TYPE_INDEX][idx] &= ~irq_data->mask;

	return 0;
}

static const struct regmap_irq_chip pm8008_irq_chip = {
	.name			= "pm8008",
	.main_status		= I2C_INTR_STATUS_BASE,
	.num_main_regs		= 1,
	.irqs			= pm8008_irqs,
	.num_irqs		= ARRAY_SIZE(pm8008_irqs),
	.num_regs		= PM8008_NUM_PERIPHS,
	.status_base		= INT_LATCHED_STS_OFFSET,
	.mask_base		= INT_EN_CLR_OFFSET,
	.unmask_base		= INT_EN_SET_OFFSET,
	.mask_unmask_non_inverted = true,
	.ack_base		= INT_LATCHED_CLR_OFFSET,
	.config_base		= pm8008_config_regs,
	.num_config_bases	= ARRAY_SIZE(pm8008_config_regs),
	.num_config_regs	= PM8008_NUM_PERIPHS,
	.set_type_config	= pm8008_set_type_config,
	.get_irq_reg		= pm8008_get_irq_reg,
};

static const struct regmap_irq_chip pm8010_irq_chip = {
	.name			= "pm8010",
	.main_status		= I2C_INTR_STATUS_BASE,
	.num_main_regs		= 1,
	.irqs			= pm8010_irqs,
	.num_irqs		= ARRAY_SIZE(pm8010_irqs),
	.num_regs		= 2,
	.status_base		= INT_LATCHED_STS_OFFSET,
	.mask_base		= INT_EN_CLR_OFFSET,
	.unmask_base		= INT_EN_SET_OFFSET,
	.mask_unmask_non_inverted = true,
	.ack_base		= INT_LATCHED_CLR_OFFSET,
	.config_base		= pm8008_config_regs,
	.num_config_bases	= ARRAY_SIZE(pm8008_config_regs),
	.num_config_regs	= 2,
	.set_type_config	= pm8008_set_type_config,
	.get_irq_reg		= pm8008_get_irq_reg,
};

static const struct regmap_config qcom_mfd_regmap_cfg = {
	.name		= "primary",
	.reg_bits	= 16,
	.val_bits	= 8,
	.max_register	= 0xffff,
};

static const struct regmap_config pm8008_regmap_cfg_2 = {
	.name		= "secondary",
	.reg_bits	= 16,
	.val_bits	= 8,
	.max_register	= 0xffff,
};

static const struct resource pm8008_temp_res[] = {
	DEFINE_RES_MEM(PM8008_TEMP_ALARM_ADDR, 0x100),
	DEFINE_RES_IRQ(PM8008_IRQ_TEMP_ALARM),
};

static const struct mfd_cell pm8008_cells[] = {
	MFD_CELL_NAME("pm8008-regulator"),
	MFD_CELL_RES("qpnp-temp-alarm", pm8008_temp_res),
	MFD_CELL_NAME("pm8008-gpio"),
};

static const struct mfd_cell pm8010_cells[] = {
	MFD_CELL_NAME("pm8010-regulator"),
	MFD_CELL_RES("qpnp-temp-alarm", pm8008_temp_res),
};

static const struct mfd_cell pm8008_regulator_cells[] = {
	MFD_CELL_NAME("pm8008-regulator"),
};

static const struct mfd_cell pm8010_regulator_cells[] = {
	MFD_CELL_NAME("pm8010-regulator"),
};

static void devm_irq_domain_fwnode_release(void *data)
{
	struct fwnode_handle *fwnode = data;

	irq_domain_free_fwnode(fwnode);
}

static int pm8008_probe(struct i2c_client *client)
{
	struct regmap_irq_chip_data *irq_data;
	const struct regmap_irq_chip *irq_chip_desc;
	struct device *dev = &client->dev;
	const struct mfd_cell *mfd_cells, *reg_cells;
	struct regmap *regmap, *regmap2;
	struct fwnode_handle *fwnode;
	struct i2c_client *dummy;
	struct gpio_desc *reset;
	unsigned long pmic_type;
	int num_mfd_cells, num_reg_cells;
	char *name;
	int ret;

	pmic_type = (unsigned long)of_device_get_match_data(dev);
	switch (pmic_type) {
	case TYPE_PM8008:
		irq_chip_desc = &pm8008_irq_chip;
		mfd_cells = pm8008_cells;
		num_mfd_cells = ARRAY_SIZE(pm8008_cells);
		reg_cells = pm8008_regulator_cells;
		num_reg_cells = ARRAY_SIZE(pm8008_regulator_cells);
		break;
	case TYPE_PM8010:
		irq_chip_desc = &pm8010_irq_chip;
		mfd_cells = pm8010_cells;
		num_mfd_cells = ARRAY_SIZE(pm8010_cells);
		reg_cells = pm8010_regulator_cells;
		num_reg_cells = ARRAY_SIZE(pm8010_regulator_cells);
		break;
	default:
		dev_err(dev, "Unknown device type: %lu\n", pmic_type);
		return -EINVAL;
	}

	dummy = devm_i2c_new_dummy_device(dev, client->adapter, client->addr + 1);
	if (IS_ERR(dummy)) {
		ret = PTR_ERR(dummy);
		dev_err(dev, "failed to claim second address: %d\n", ret);
		return ret;
	}

	regmap2 = devm_regmap_init_i2c(dummy, &qcom_mfd_regmap_cfg);
	if (IS_ERR(regmap2))
		return PTR_ERR(regmap2);

	ret = regmap_attach_dev(dev, regmap2, &pm8008_regmap_cfg_2);
	if (ret)
		return ret;

	/* Default regmap must be attached last. */
	regmap = devm_regmap_init_i2c(client, &qcom_mfd_regmap_cfg);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset))
		return PTR_ERR(reset);

	/*
	 * The PMIC does not appear to require a post-reset delay, but wait
	 * for a millisecond for now anyway.
	 */
	usleep_range(1000, 2000);

	/*
	 * The LDOs only regulate once the chip is enabled. Some bootloaders
	 * leave it enabled; the Realme 6 Pro's does not.
	 */
	ret = regmap_update_bits(regmap, PM8008_MISC_CHIP_ENABLE,
				 PM8008_CHIP_ENABLE_BIT, PM8008_CHIP_ENABLE_BIT);
	if (ret)
		return ret;

	/*
	 * Some boards (such as the Realme 6 Pro) do not route the PMIC's
	 * interrupt to the SoC. Its regulators still work without one; the
	 * GPIO and temperature alarm functions need the interrupt controller.
	 */
	if (client->irq <= 0)
		return devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO,
					    reg_cells, num_reg_cells,
					    NULL, 0, NULL);

	name = devm_kasprintf(dev, GFP_KERNEL, "%pOF-internal", dev->of_node);
	if (!name)
		return -ENOMEM;

	name = strreplace(name, '/', ':');

	fwnode = irq_domain_alloc_named_fwnode(name);
	if (!fwnode)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, devm_irq_domain_fwnode_release, fwnode);
	if (ret)
		return ret;

	ret = devm_regmap_add_irq_chip_fwnode(dev, fwnode, regmap, client->irq,
				IRQF_SHARED, 0, irq_chip_desc, &irq_data);
	if (ret) {
		dev_err(dev, "failed to add IRQ chip: %d\n", ret);
		return ret;
	}

	/* Needed by GPIO driver. */
	if (pmic_type == TYPE_PM8008)
		dev_set_drvdata(dev, regmap_irq_get_domain(irq_data));

	return devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO, mfd_cells,
				num_mfd_cells, NULL, 0,
				regmap_irq_get_domain(irq_data));
}

static const struct of_device_id pm8008_match[] = {
	{ .compatible = "qcom,pm8008", .data = (void *)TYPE_PM8008, },
	{ .compatible = "qcom,pm8010-i2c", .data = (void *)TYPE_PM8010, },
	{ },
};
MODULE_DEVICE_TABLE(of, pm8008_match);

static struct i2c_driver pm8008_mfd_driver = {
	.driver = {
		.name = "pm8008",
		.of_match_table = pm8008_match,
	},
	.probe = pm8008_probe,
};
module_i2c_driver(pm8008_mfd_driver);

MODULE_DESCRIPTION("QCOM PM8008 Power Management IC driver");
MODULE_LICENSE("GPL v2");
