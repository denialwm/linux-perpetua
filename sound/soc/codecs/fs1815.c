// SPDX-License-Identifier: GPL-2.0
//
// fs1815.c — FourSemi FS1815 analog-in class-G smart PA (I2C, no DAI)
//
// Aux-dev only: WCD EAR/AUX analog out → IN → PGA → OUT. Do not bind
// chargers on the same bus (0x51 / 0x66). Do not use foursemi,fs2105s.

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define FS1815_DEVID		0x01
#define FS1815_REVID		0x02
#define FS1815_CHIPINI		0x0e
#define FS1815_PWRCTRL		0x10
#define FS1815_SYSCTRL		0x11
#define FS1815_SPKCOEF		0x14
#define FS1815_DEVID_FS18V2	0x0012
#define FS1815_CHIPINI_OK	0x0003
#define FS1815_CHIPINI_OK_ALT	0x0300
#define FS1815_REG_MAX		0xbc
/*
 * QCOM DPCM backends set ignore_pmdown_time, so DAPM PRE_PMD runs on every
 * PCM close. Stock fsm_speaker_off only writes PWRCTRL=0x0001 / SYSCTRL=0x0000
 * (standby); GPIO RST is for full deinit. Delay both analog shut_down and
 * that RST so HAL/UCM probing that opens the speaker path a few times in one
 * second does not unmute/mute or cycle RST.
 */
#define FS1815_IDLE_RST_MS	2000

struct fs1815_op {
	u8 kind;	/* 0 = write, 1 = rmw (fsm length encoding) */
	u8 reg;
	u16 a;
	u16 b;
	u16 c;
};

struct fs1815 {
	struct device *dev;
	struct i2c_client *i2c;
	struct regmap *regmap;
	struct gpio_desc *reset;
	struct mutex lock;
	struct delayed_work idle_work;
	bool started;
	bool initialized; /* registers loaded; GPIO RST is deasserted */
	bool top;	/* I2C 0x34 EAR / SpkrTop; else 0x35 AUX / SpkrBot */
};

/*
 * FSM rmw: mask = ((1 << (length + 1)) - 1) << pos. Matches the stock
 * fs1815.fsm interpreter used on this board.
 */
static int fs1815_rmw(struct fs1815 *fs, u8 reg, unsigned int pos,
		      unsigned int length, unsigned int value)
{
	unsigned int temp, mask, placed;
	int ret;

	ret = regmap_read(fs->regmap, reg, &temp);
	if (ret)
		return ret;

	mask = ((1u << (length + 1)) - 1) << pos;
	placed = (value << pos) & mask;
	return regmap_write(fs->regmap, reg, (~mask & temp) | placed);
}

static int fs1815_apply(struct fs1815 *fs, const struct fs1815_op *ops,
			size_t n)
{
	size_t i;
	int ret;

	for (i = 0; i < n; i++) {
		if (ops[i].kind == 0)
			ret = regmap_write(fs->regmap, ops[i].reg, ops[i].a);
		else
			ret = fs1815_rmw(fs, ops[i].reg, ops[i].a, ops[i].b,
					 ops[i].c);
		if (ret)
			return ret;
	}
	return 0;
}

#define W(r, v)		{ .kind = 0, .reg = (r), .a = (v) }
#define RMW(r, p, l, v)	{ .kind = 1, .reg = (r), .a = (p), .b = (l), .c = (v) }

static const struct fs1815_op fs1815_common[] = {
	W(0x11, 0x0001),
	W(0x3e, 0x8500),
	W(0x3f, 0x8110),
	W(0x4c, 0x7008),
	W(0x2a, 0x0030),
	W(0x58, 0x827a),
	W(0x59, 0xd821),
	W(0x5a, 0xd841),
	W(0x5b, 0xd07b),
	W(0x5c, 0xd800),
	W(0x88, 0xa000),
	W(0x89, 0x0032),
	RMW(0xbc, 4, 4, 0x2),
	RMW(0x4c, 3, 0, 0x0),
	W(0x22, 0x0208),
	W(0x23, 0x0027),
	W(0xb8, 0x0002),
	W(0x5d, 0x2005),
};

static const struct fs1815_op fs1815_music_top[] = {
	W(0x20, 0x1722),
	W(0x18, 0x000c),
	RMW(0x3f, 15, 0, 0x0),
	RMW(0xbc, 15, 0, 0x0),
	RMW(0x4c, 13, 0, 0x0),
	W(0x1f, 0xca91),
	W(0x58, 0x827a),
	RMW(0x59, 12, 3, 0x0),
	RMW(0x19, 0, 4, 0x9),
	W(0x5a, 0xf8e0),
	W(0x1f, 0x0000),
};

static const struct fs1815_op fs1815_music_bot[] = {
	W(0x20, 0x1722),
	W(0x18, 0x000c),
	RMW(0x3f, 15, 0, 0x0),
	RMW(0xbc, 15, 0, 0x0),
	RMW(0x4c, 13, 0, 0x0),
	W(0x1f, 0xca91),
	W(0x58, 0x827a),
	RMW(0x59, 12, 3, 0x0),
	RMW(0x19, 0, 4, 0x10),
	W(0x5a, 0xf8d0),
	W(0x1f, 0x0000),
};

static void fs1815_reset_assert(struct fs1815 *fs)
{
	/* GPIO_ACTIVE_LOW: 1 = physical low. */
	gpiod_set_value_cansleep(fs->reset, 1);
}

static void fs1815_reset_deassert(struct fs1815 *fs)
{
	gpiod_set_value_cansleep(fs->reset, 0);
}

static int fs1815_chip_reset(struct fs1815 *fs)
{
	unsigned int chipini = 0;
	int i, ret;

	for (i = 0; i < 5; i++) {
		regmap_write(fs->regmap, FS1815_PWRCTRL, 0x0002);
		regmap_read(fs->regmap, FS1815_PWRCTRL, &chipini);
		usleep_range(15000, 20000);
		ret = regmap_write(fs->regmap, FS1815_PWRCTRL, 0x0001);
		if (ret)
			return ret;
		ret = regmap_read(fs->regmap, FS1815_CHIPINI, &chipini);
		if (ret)
			return ret;
		if (chipini == FS1815_CHIPINI_OK || chipini == FS1815_CHIPINI_OK_ALT)
			return 0;
	}
	dev_err(fs->dev, "CHIPINI timeout (0x%04x)\n", chipini);
	return -ETIMEDOUT;
}

static int fs1815_init_music(struct fs1815 *fs)
{
	unsigned int devid;
	int ret;

	ret = fs1815_chip_reset(fs);
	if (ret)
		return ret;

	ret = regmap_read(fs->regmap, FS1815_DEVID, &devid);
	if (ret)
		return ret;
	if (devid != FS1815_DEVID_FS18V2) {
		dev_err(fs->dev, "unexpected DEVID 0x%04x\n", devid);
		return -ENODEV;
	}

	ret = regmap_write(fs->regmap, FS1815_SPKCOEF, 0x01ca);
	if (ret)
		return ret;
	ret = fs1815_apply(fs, fs1815_common, ARRAY_SIZE(fs1815_common));
	if (ret)
		return ret;
	if (fs->top)
		ret = fs1815_apply(fs, fs1815_music_top,
				   ARRAY_SIZE(fs1815_music_top));
	else
		ret = fs1815_apply(fs, fs1815_music_bot,
				   ARRAY_SIZE(fs1815_music_bot));
	if (ret)
		return ret;

	ret = regmap_write(fs->regmap, FS1815_PWRCTRL, 0x0001);
	if (ret)
		return ret;
	ret = regmap_write(fs->regmap, FS1815_SYSCTRL, 0x0000);
	if (ret)
		return ret;
	usleep_range(10000, 15000);
	return 0;
}

static int fs1815_start_up(struct fs1815 *fs)
{
	unsigned int revid;
	int ret;

	ret = regmap_read(fs->regmap, FS1815_REVID, &revid);
	if (ret)
		return ret;
	if (revid == 0x0011) {
		ret = regmap_write(fs->regmap, 0xbc, 0x9433);
		if (ret)
			return ret;
	}
	ret = regmap_write(fs->regmap, FS1815_SYSCTRL, 0x008f);
	if (ret)
		return ret;
	ret = regmap_write(fs->regmap, FS1815_PWRCTRL, 0x0000);
	if (ret)
		return ret;
	usleep_range(20000, 25000);
	return 0;
}

static void fs1815_shut_down(struct fs1815 *fs)
{
	if (!fs->started)
		return;
	/* Stock fsm_speaker_off: analog off, die stays out of hardware RST. */
	regmap_write(fs->regmap, FS1815_PWRCTRL, 0x0001);
	regmap_write(fs->regmap, FS1815_SYSCTRL, 0x0000);
	usleep_range(10000, 15000);
	fs->started = false;
}

static void fs1815_idle_rst(struct work_struct *work)
{
	struct fs1815 *fs = container_of(work, struct fs1815, idle_work.work);

	guard(mutex)(&fs->lock);
	if (!fs->started && !fs->initialized)
		return;
	/* Mute to stock standby before GPIO RST, matching fsm deinit. */
	fs1815_shut_down(fs);
	fs1815_reset_assert(fs);
	fs->initialized = false;
	dev_info(fs->dev, "idle shut_down+RST addr=0x%02x\n", fs->i2c->addr);
}

static int fs1815_dapm_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct fs1815 *fs = snd_soc_component_get_drvdata(component);
	int ret = 0;

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		cancel_delayed_work_sync(&fs->idle_work);
		break;
	default:
		break;
	}

	guard(mutex)(&fs->lock);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		if (fs->started)
			break;
		if (!fs->initialized) {
			fs1815_reset_deassert(fs);
			msleep(20);
			ret = fs1815_init_music(fs);
			if (ret)
				goto err_rst;
			fs->initialized = true;
		}
		ret = fs1815_start_up(fs);
		if (ret)
			goto err_rst;
		fs->started = true;
		dev_info(fs->dev, "POST_PMU start_up addr=0x%02x\n",
			 fs->i2c->addr);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		mod_delayed_work(system_dfl_wq, &fs->idle_work,
				 msecs_to_jiffies(FS1815_IDLE_RST_MS));
		dev_info(fs->dev, "PRE_PMD idle in %ums addr=0x%02x\n",
			 FS1815_IDLE_RST_MS, fs->i2c->addr);
		break;
	default:
		break;
	}
	return ret;

err_rst:
	fs1815_reset_assert(fs);
	fs->initialized = false;
	fs->started = false;
	dev_err(fs->dev, "POST_PMU failed: %d\n", ret);
	return ret;
}

static const struct snd_soc_dapm_widget fs1815_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("IN"),
	SND_SOC_DAPM_PGA_E("PGA", SND_SOC_NOPM, 0, 0, NULL, 0,
			   fs1815_dapm_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route fs1815_dapm_routes[] = {
	{ "PGA", NULL, "IN" },
	{ "OUT", NULL, "PGA" },
};

static const struct snd_soc_component_driver fs1815_component_drv = {
	.dapm_widgets = fs1815_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(fs1815_dapm_widgets),
	.dapm_routes = fs1815_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(fs1815_dapm_routes),
};

static const struct regmap_config fs1815_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = FS1815_REG_MAX,
};

static void fs1815_stop(struct fs1815 *fs)
{
	cancel_delayed_work_sync(&fs->idle_work);
	guard(mutex)(&fs->lock);
	fs1815_shut_down(fs);
	fs1815_reset_assert(fs);
	fs->initialized = false;
}

static int fs1815_suspend(struct device *dev)
{
	fs1815_stop(dev_get_drvdata(dev));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fs1815_pm_ops, fs1815_suspend, NULL);

static int fs1815_i2c_probe(struct i2c_client *client)
{
	struct fs1815 *fs;
	int ret;

	/* Never bind chargers that share this bus. */
	if (client->addr == 0x51 || client->addr == 0x66)
		return -ENODEV;
	if (client->addr != 0x34 && client->addr != 0x35)
		return dev_err_probe(&client->dev, -ENODEV,
				     "refusing addr 0x%02x\n", client->addr);

	fs = devm_kzalloc(&client->dev, sizeof(*fs), GFP_KERNEL);
	if (!fs)
		return -ENOMEM;

	fs->dev = &client->dev;
	fs->i2c = client;
	fs->top = client->addr == 0x34;
	mutex_init(&fs->lock);
	INIT_DELAYED_WORK(&fs->idle_work, fs1815_idle_rst);
	i2c_set_clientdata(client, fs);

	/*
	 * reset-gpios is GPIO_ACTIVE_LOW. GPIOD_OUT_HIGH asserts reset
	 * (physical low) so the die stays in RST at probe. GPIOD_OUT_LOW
	 * would deassert and power the amp before DAPM.
	 */
	fs->reset = devm_gpiod_get(&client->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fs->reset))
		return dev_err_probe(&client->dev, PTR_ERR(fs->reset),
				     "reset-gpios\n");

	fs->regmap = devm_regmap_init_i2c(client, &fs1815_regmap_config);
	if (IS_ERR(fs->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(fs->regmap),
				     "regmap\n");

	ret = devm_snd_soc_register_component(&client->dev,
					      &fs1815_component_drv, NULL, 0);
	if (ret)
		return ret;

	dev_info(&client->dev, "probed %s RST asserted\n",
		 fs->top ? "SpkrTop/EAR" : "SpkrBot/AUX");
	return 0;
}

static void fs1815_i2c_remove(struct i2c_client *client)
{
	fs1815_stop(i2c_get_clientdata(client));
}

static void fs1815_i2c_shutdown(struct i2c_client *client)
{
	fs1815_stop(i2c_get_clientdata(client));
}

static const struct i2c_device_id fs1815_i2c_id[] = {
	{ "fs1815" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, fs1815_i2c_id);

static const struct of_device_id fs1815_of_match[] = {
	{ .compatible = "foursemi,fs1815" },
	{ }
};
MODULE_DEVICE_TABLE(of, fs1815_of_match);

static struct i2c_driver fs1815_i2c_driver = {
	.driver = {
		.name = "fs1815",
		.of_match_table = fs1815_of_match,
		.pm = pm_sleep_ptr(&fs1815_pm_ops),
	},
	.probe = fs1815_i2c_probe,
	.remove = fs1815_i2c_remove,
	.shutdown = fs1815_i2c_shutdown,
	.id_table = fs1815_i2c_id,
};
module_i2c_driver(fs1815_i2c_driver);

MODULE_DESCRIPTION("ASoC FourSemi FS1815 analog-in smart PA");
MODULE_LICENSE("GPL");
