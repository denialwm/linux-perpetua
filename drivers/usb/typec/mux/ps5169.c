// SPDX-License-Identifier: GPL-2.0-only
/*
 * Parade PS5169 USB 3 / DisplayPort Type-C redriver
 *
 * The redriver sits between the Type-C connector and the USB/DP combo PHY.
 * It is powered up and tuned when a partner connects, set to the lanes of
 * the mode and orientation the Type-C stack reports, and powered down when
 * the partner leaves.
 */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/usb/typec_retimer.h>
#include <drm/bridge/aux-bridge.h>

#define PS5169_REG_CONFIG		0x40
#define PS5169_CONFIG_ENABLE		BIT(7)
#define PS5169_CONFIG_USB		BIT(6)
#define PS5169_CONFIG_DP		BIT(5)
#define PS5169_CONFIG_FLIP		BIT(4)
#define PS5169_CONFIG_MODE_MASK		GENMASK(7, 4)

#define PS5169_REG_AUX_A		0xa0
#define PS5169_REG_AUX_B		0xa1

#define PS5169_REG_RESET		0x9d
#define PS5169_RESET			BIT(7)

/*
 * The settings of a board: a soft reset, then the equalisation and gain of the
 * USB and DP lanes, as its vendor tuned them.
 */
struct ps5169_board {
	const struct reg_sequence *init;
	int num_init;
};

/* The vendor's settings for the Motorola Edge 40 Pro. */
static const struct reg_sequence ps5169_init[] = {
	{ PS5169_REG_RESET, PS5169_RESET, 10000 },
	{ PS5169_REG_RESET, 0x00 },
	{ PS5169_REG_CONFIG, PS5169_CONFIG_ENABLE },
	{ 0x8d, 0x01 },
	{ 0x90, 0x01 },
	{ 0x51, 0x87 },
	{ 0x50, 0x20 },
	{ 0x54, 0x11 },
	{ 0x5d, 0x66 },
	{ 0x52, 0x50 },
	{ 0x55, 0x00 },
	{ 0x56, 0x00 },
	{ 0x57, 0x00 },
	{ 0x58, 0x00 },
	{ 0x59, 0x00 },
	{ 0x5a, 0x00 },
	{ 0x5b, 0x00 },
	{ 0x5e, 0x07 },
	{ 0x5f, 0x00 },
	{ 0x60, 0x00 },
	{ 0x61, 0x03 },
	{ 0x65, 0x40 },
	{ 0x66, 0x00 },
	{ 0x67, 0x03 },
	{ 0x75, 0x0c },
	{ 0x77, 0x00 },
	{ 0x78, 0x7c },
};

static const struct ps5169_board ps5169_default = {
	.init = ps5169_init,
	.num_init = ARRAY_SIZE(ps5169_init),
};

/* The vendor's settings for the Samsung Galaxy Tab S9 series. */
static const struct reg_sequence ps5169_gts9u_init[] = {
	{ PS5169_REG_RESET, PS5169_RESET, 10000 },
	{ PS5169_REG_RESET, 0x00 },
	{ PS5169_REG_CONFIG, PS5169_CONFIG_ENABLE },
	{ PS5169_REG_AUX_A, 0x02 },
	{ 0x51, 0x70 },
	{ 0x50, 0x10 },
	{ 0x54, 0x02 },
	{ 0x5d, 0x40 },
	{ 0x55, 0x00 },
	{ 0x56, 0x00 },
	{ 0x57, 0x00 },
	{ 0x58, 0x00 },
	{ 0x59, 0x00 },
	{ 0x5a, 0x00 },
	{ 0x5b, 0x00 },
	{ 0x5f, 0x00 },
	{ 0x60, 0x00 },
	{ 0x61, 0x03 },
	{ 0x65, 0x40 },
	{ 0x66, 0x00 },
	{ 0x67, 0x03 },
	{ 0x52, 0x20 },
	{ 0x5e, 0x06 },
	{ 0x8d, 0x01 },
	{ 0x90, 0x01 },
};

static const struct ps5169_board ps5169_gts9u = {
	.init = ps5169_gts9u_init,
	.num_init = ARRAY_SIZE(ps5169_gts9u_init),
};

/* For a chip that nothing can switch off: no lanes, no AUX. */
static const struct reg_sequence ps5169_idle[] = {
	{ PS5169_REG_CONFIG, PS5169_CONFIG_ENABLE },
	{ PS5169_REG_AUX_A, 0x02 },
	{ PS5169_REG_AUX_B, 0x00 },
	{ 0x8d, 0x00 },
	{ 0x90, 0x00 },
};

struct ps5169 {
	struct i2c_client *client;
	const struct ps5169_board *board;
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;
	struct regulator *vcc_supply;

	struct typec_switch_dev *sw;
	struct typec_retimer *retimer;
	struct typec_switch *typec_switch;
	struct typec_mux *typec_mux;

	struct mutex lock; /* the chip and the state below */
	bool powered;
	enum typec_orientation orientation;
	unsigned long mode;
	unsigned int svid;
};

static int ps5169_power_on(struct ps5169 *ps)
{
	int ret;

	if (ps->powered)
		return 0;

	ret = regulator_enable(ps->vcc_supply);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(ps->enable_gpio, 1);
	usleep_range(10000, 11000);

	ret = regmap_multi_reg_write(ps->regmap, ps->board->init, ps->board->num_init);
	if (ret) {
		dev_err(&ps->client->dev, "init sequence failed: %d\n", ret);
		gpiod_set_value_cansleep(ps->enable_gpio, 0);
		regulator_disable(ps->vcc_supply);
		return ret;
	}

	ps->powered = true;

	return 0;
}

static void ps5169_power_off(struct ps5169 *ps)
{
	if (!ps->powered)
		return;

	if (!ps->enable_gpio)
		regmap_multi_reg_write(ps->regmap, ps5169_idle, ARRAY_SIZE(ps5169_idle));

	gpiod_set_value_cansleep(ps->enable_gpio, 0);
	regulator_disable(ps->vcc_supply);
	ps->powered = false;
}

static int ps5169_set(struct ps5169 *ps)
{
	bool flip = ps->orientation == TYPEC_ORIENTATION_REVERSE;
	u8 lanes;
	int ret;

	if (ps->mode == TYPEC_STATE_SAFE || ps->orientation == TYPEC_ORIENTATION_NONE) {
		ps5169_power_off(ps);
		return 0;
	}

	switch (ps->mode) {
	case TYPEC_STATE_USB:
		lanes = PS5169_CONFIG_USB;
		break;
	case TYPEC_DP_STATE_C:
	case TYPEC_DP_STATE_E:
		if (ps->svid != USB_TYPEC_DP_SID)
			return -EINVAL;
		lanes = PS5169_CONFIG_DP;
		break;
	case TYPEC_DP_STATE_D:
	case TYPEC_DP_STATE_F:
		if (ps->svid != USB_TYPEC_DP_SID)
			return -EINVAL;
		lanes = PS5169_CONFIG_USB | PS5169_CONFIG_DP;
		break;
	default:
		return -EOPNOTSUPP;
	}

	ret = ps5169_power_on(ps);
	if (ret)
		return ret;

	ret = regmap_update_bits(ps->regmap, PS5169_REG_CONFIG, PS5169_CONFIG_MODE_MASK,
				 PS5169_CONFIG_ENABLE | lanes | (flip ? PS5169_CONFIG_FLIP : 0));
	if (ret)
		return ret;

	if (!(lanes & PS5169_CONFIG_DP))
		return 0;

	/* Route the DP AUX channel, as the vendor's driver does. */
	ret = regmap_write(ps->regmap, PS5169_REG_AUX_A, 0x00);
	if (ret)
		return ret;

	return regmap_write(ps->regmap, PS5169_REG_AUX_B, 0x04);
}

static int ps5169_sw_set(struct typec_switch_dev *sw, enum typec_orientation orientation)
{
	struct ps5169 *ps = typec_switch_get_drvdata(sw);
	int ret;

	ret = typec_switch_set(ps->typec_switch, orientation);
	if (ret)
		return ret;

	mutex_lock(&ps->lock);
	if (ps->orientation != orientation) {
		enum typec_orientation prev = ps->orientation;

		ps->orientation = orientation;
		ret = ps5169_set(ps);
		if (ret) {
			dev_err(&ps->client->dev, "set orientation %d failed: %d\n",
				orientation, ret);
			ps->orientation = prev;
		}
	}
	mutex_unlock(&ps->lock);

	return ret;
}

static int ps5169_retimer_set(struct typec_retimer *retimer, struct typec_retimer_state *state)
{
	struct ps5169 *ps = typec_retimer_get_drvdata(retimer);
	struct typec_mux_state mux_state;
	int ret = 0;

	mutex_lock(&ps->lock);
	if (ps->mode != state->mode) {
		unsigned long prev_mode = ps->mode;
		unsigned int prev_svid = ps->svid;

		ps->mode = state->mode;
		ps->svid = state->alt ? state->alt->svid : 0;
		ret = ps5169_set(ps);
		if (ret) {
			dev_err(&ps->client->dev, "set mode %lu (svid 0x%x) failed: %d\n",
				ps->mode, ps->svid, ret);
			ps->mode = prev_mode;
			ps->svid = prev_svid;
		}
	}
	mutex_unlock(&ps->lock);

	if (ret)
		return ret;

	mux_state.alt = state->alt;
	mux_state.data = state->data;
	mux_state.mode = state->mode;

	return typec_mux_set(ps->typec_mux, &mux_state);
}

static const struct regmap_config ps5169_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int ps5169_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_switch_desc sw_desc = { };
	struct typec_retimer_desc retimer_desc = { };
	struct ps5169 *ps;
	int ret;

	ps = devm_kzalloc(dev, sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return -ENOMEM;

	ps->client = client;
	ps->board = i2c_get_match_data(client);
	if (!ps->board)
		return -ENODEV;
	ps->mode = TYPEC_STATE_SAFE;
	ps->orientation = TYPEC_ORIENTATION_NONE;
	mutex_init(&ps->lock);

	ps->regmap = devm_regmap_init_i2c(client, &ps5169_regmap);
	if (IS_ERR(ps->regmap))
		return dev_err_probe(dev, PTR_ERR(ps->regmap), "failed to allocate register map\n");

	ps->vcc_supply = devm_regulator_get(dev, "vcc");
	if (IS_ERR(ps->vcc_supply))
		return dev_err_probe(dev, PTR_ERR(ps->vcc_supply), "failed to get vcc\n");

	/* The bootloader may leave the chip on: start from off. */
	ps->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ps->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ps->enable_gpio), "failed to get enable gpio\n");

	ps->typec_switch = fwnode_typec_switch_get(dev->fwnode);
	if (IS_ERR(ps->typec_switch))
		return dev_err_probe(dev, PTR_ERR(ps->typec_switch),
				     "failed to acquire orientation-switch\n");

	ps->typec_mux = fwnode_typec_mux_get(dev->fwnode);
	if (IS_ERR(ps->typec_mux)) {
		ret = dev_err_probe(dev, PTR_ERR(ps->typec_mux), "failed to acquire mode-switch\n");
		goto err_switch_put;
	}

	ret = drm_aux_bridge_register(dev);
	if (ret)
		goto err_mux_put;

	sw_desc.drvdata = ps;
	sw_desc.fwnode = dev->fwnode;
	sw_desc.set = ps5169_sw_set;

	ps->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(ps->sw)) {
		ret = dev_err_probe(dev, PTR_ERR(ps->sw), "failed to register typec switch\n");
		goto err_mux_put;
	}

	retimer_desc.drvdata = ps;
	retimer_desc.fwnode = dev->fwnode;
	retimer_desc.set = ps5169_retimer_set;

	ps->retimer = typec_retimer_register(dev, &retimer_desc);
	if (IS_ERR(ps->retimer)) {
		ret = dev_err_probe(dev, PTR_ERR(ps->retimer),
				    "failed to register typec retimer\n");
		goto err_switch_unregister;
	}

	i2c_set_clientdata(client, ps);

	return 0;

err_switch_unregister:
	typec_switch_unregister(ps->sw);
err_mux_put:
	typec_mux_put(ps->typec_mux);
err_switch_put:
	typec_switch_put(ps->typec_switch);

	return ret;
}

static void ps5169_remove(struct i2c_client *client)
{
	struct ps5169 *ps = i2c_get_clientdata(client);

	typec_retimer_unregister(ps->retimer);
	typec_switch_unregister(ps->sw);

	mutex_lock(&ps->lock);
	ps5169_power_off(ps);
	mutex_unlock(&ps->lock);

	typec_mux_put(ps->typec_mux);
	typec_switch_put(ps->typec_switch);
}

static const struct of_device_id ps5169_of_table[] = {
	{ .compatible = "samsung,gts9u-ps5169", .data = &ps5169_gts9u },
	{ .compatible = "parade,ps5169", .data = &ps5169_default },
	{ }
};
MODULE_DEVICE_TABLE(of, ps5169_of_table);

static struct i2c_driver ps5169_driver = {
	.driver = {
		.name = "ps5169",
		.of_match_table = ps5169_of_table,
	},
	.probe = ps5169_probe,
	.remove = ps5169_remove,
};
module_i2c_driver(ps5169_driver);

MODULE_DESCRIPTION("Parade PS5169 USB 3 / DisplayPort Type-C redriver driver");
MODULE_LICENSE("GPL");
