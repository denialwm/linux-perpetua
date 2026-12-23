// SPDX-License-Identifier: GPL-2.0-only
/*
 * Awinic AW882xx smart power amplifier with product ID 0x1852
 *
 * The Motorola edge 2021 (berlna) carries one of these for its loudspeaker.
 * Its stock driver (Motorola's techpack/audio/asoc/codecs/aw882xx) writes
 * the board's register list (aw882xx_spk_reg.bin, little-endian 16-bit
 * register/value pairs) once, then for every stream powers the amplifier
 * up, waits for the I2S clock and PLL lock in SYSST and releases the hard
 * mute; it mutes and powers down at the end of the stream. This does the
 * same. The stock driver's battery and temperature monitor and its ADSP
 * speaker-protection parameters are not carried over: the amplifier runs
 * as the register list leaves it.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define AW1852_ID_REG		0x00
#define AW1852_SYSST_REG	0x01
#define AW1852_SYSINT_REG	0x02
#define AW1852_SYSCTRL_REG	0x04
#define AW1852_SYSCTRL2_REG	0x05
#define AW1852_I2SCTRL_REG	0x06
#define AW1852_PLLCTRL1_REG	0x66
#define AW1852_REG_MAX		0x7c

#define AW1852_CHIP_ID		0x1852

/* SYSCTRL */
#define AW1852_PWDN		BIT(0)
/* SYSCTRL2 */
#define AW1852_HMUTE		BIT(4)
/* SYSST: the I2S clock is present and the PLL locked */
#define AW1852_PLLS		BIT(0)
#define AW1852_CLKS		BIT(4)
/* I2SCTRL */
#define AW1852_I2SSR		GENMASK(3, 0)
#define AW1852_I2SFS		GENMASK(7, 6)
/* PLLCTRL1: the CCO divider, bypassed for rates other than 8/16/32 kHz */
#define AW1852_CCO_MUX		BIT(14)

#define AW1852_SYSST_TRIES	50

struct aw1852 {
	struct regmap *regmap;
	struct device *dev;
	const char *fw_name;
};

static const struct regmap_config aw1852_regmap = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = AW1852_REG_MAX,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.cache_type = REGCACHE_NONE,
};

static int aw1852_load_regs(struct aw1852 *aw)
{
	const struct firmware *fw;
	int i, ret;

	ret = request_firmware(&fw, aw->fw_name, aw->dev);
	if (ret)
		return dev_err_probe(aw->dev, ret, "no register list %s\n",
				     aw->fw_name);

	if (!fw->size || fw->size % 4) {
		ret = dev_err_probe(aw->dev, -EINVAL,
				    "%s is not a list of register pairs\n",
				    aw->fw_name);
		goto out;
	}

	for (i = 0; i < fw->size; i += 4) {
		unsigned int reg = get_unaligned_le16(fw->data + i);
		unsigned int val = get_unaligned_le16(fw->data + i + 2);

		if (reg > AW1852_REG_MAX) {
			ret = dev_err_probe(aw->dev, -EINVAL,
					    "register 0x%x out of range\n", reg);
			goto out;
		}
		/* Keep the amplifier muted and off until a stream starts */
		if (reg == AW1852_SYSCTRL_REG)
			val |= AW1852_PWDN;
		if (reg == AW1852_SYSCTRL2_REG)
			val |= AW1852_HMUTE;

		ret = regmap_write(aw->regmap, reg, val);
		if (ret)
			goto out;
	}

	ret = regmap_set_bits(aw->regmap, AW1852_SYSCTRL2_REG, AW1852_HMUTE);
	if (!ret)
		ret = regmap_set_bits(aw->regmap, AW1852_SYSCTRL_REG,
				      AW1852_PWDN);
	dev_info(aw->dev, "loaded %zu registers from %s\n", fw->size / 4,
		 aw->fw_name);
out:
	release_firmware(fw);
	return ret;
}

static int aw1852_stop(struct aw1852 *aw)
{
	int ret, ret2;

	/* Try both, so a failed mute still powers the amplifier down. */
	ret = regmap_set_bits(aw->regmap, AW1852_SYSCTRL2_REG, AW1852_HMUTE);
	ret2 = regmap_set_bits(aw->regmap, AW1852_SYSCTRL_REG, AW1852_PWDN);
	if (ret || ret2)
		dev_err(aw->dev, "stop failed: %d %d\n", ret, ret2);
	return ret ?: ret2;
}

static int aw1852_start(struct aw1852 *aw)
{
	unsigned int st = 0;
	int i, ret;

	ret = regmap_clear_bits(aw->regmap, AW1852_SYSCTRL_REG, AW1852_PWDN);
	if (ret)
		return ret;

	for (i = 0; i < AW1852_SYSST_TRIES; i++) {
		ret = regmap_read(aw->regmap, AW1852_SYSST_REG, &st);
		if (ret)
			break;
		if ((st & (AW1852_CLKS | AW1852_PLLS)) ==
		    (AW1852_CLKS | AW1852_PLLS))
			break;
		usleep_range(2000, 2100);
	}

	if (ret || i == AW1852_SYSST_TRIES) {
		dev_err(aw->dev, "no I2S clock or PLL lock: SYSST 0x%04x\n", st);
		aw1852_stop(aw);
		return ret ?: -EIO;
	}

	/* Clear what powering up latched, then play */
	ret = regmap_read(aw->regmap, AW1852_SYSINT_REG, &st);
	if (!ret)
		ret = regmap_clear_bits(aw->regmap, AW1852_SYSCTRL2_REG, AW1852_HMUTE);
	if (ret)
		aw1852_stop(aw);
	return ret;
}

static int aw1852_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S ||
	    (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	return 0;
}

static int aw1852_hw_params(struct snd_pcm_substream *substream,
			    struct snd_pcm_hw_params *params,
			    struct snd_soc_dai *dai)
{
	struct aw1852 *aw = snd_soc_component_get_drvdata(dai->component);
	unsigned int sr, fs, cco = AW1852_CCO_MUX;
	int ret;

	switch (params_rate(params)) {
	case 8000:
		sr = 0;
		cco = 0;
		break;
	case 16000:
		sr = 3;
		cco = 0;
		break;
	case 32000:
		sr = 6;
		cco = 0;
		break;
	case 44100:
		sr = 7;
		break;
	case 48000:
		sr = 8;
		break;
	case 96000:
		sr = 9;
		break;
	default:
		return -EINVAL;
	}

	switch (params_width(params)) {
	case 16:
		fs = 0;
		break;
	case 24:
		fs = 2;
		break;
	case 32:
		fs = 3;
		break;
	default:
		return -EINVAL;
	}

	ret = regmap_update_bits(aw->regmap, AW1852_PLLCTRL1_REG, AW1852_CCO_MUX, cco);
	if (ret)
		return ret;
	return regmap_update_bits(aw->regmap, AW1852_I2SCTRL_REG,
				  AW1852_I2SSR | AW1852_I2SFS,
				  FIELD_PREP(AW1852_I2SSR, sr) |
				  FIELD_PREP(AW1852_I2SFS, fs));
}

static int aw1852_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct aw1852 *aw = snd_soc_component_get_drvdata(dai->component);

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	if (mute)
		return aw1852_stop(aw);

	return aw1852_start(aw);
}

static const struct snd_soc_dai_ops aw1852_dai_ops = {
	.set_fmt = aw1852_set_fmt,
	.hw_params = aw1852_hw_params,
	.mute_stream = aw1852_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver aw1852_dai = {
	.name = "aw882xx-1852-aif",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
			 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
			 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_96000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &aw1852_dai_ops,
};

static const struct snd_soc_dapm_widget aw1852_widgets[] = {
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route aw1852_routes[] = {
	{ "SPK", NULL, "Playback" },
};

static int aw1852_component_probe(struct snd_soc_component *component)
{
	return aw1852_load_regs(snd_soc_component_get_drvdata(component));
}

static const struct snd_soc_component_driver aw1852_component = {
	.probe = aw1852_component_probe,
	.dapm_widgets = aw1852_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aw1852_widgets),
	.dapm_routes = aw1852_routes,
	.num_dapm_routes = ARRAY_SIZE(aw1852_routes),
	.endianness = 1,
};

static int aw1852_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct aw1852 *aw;
	unsigned int id;
	int ret;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;
	aw->dev = dev;
	i2c_set_clientdata(i2c, aw);

	ret = devm_regulator_get_enable_optional(dev, "dvdd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable dvdd\n");

	if (device_property_read_string(dev, "firmware-name", &aw->fw_name))
		aw->fw_name = "aw882xx_spk_reg.bin";

	aw->regmap = devm_regmap_init_i2c(i2c, &aw1852_regmap);
	if (IS_ERR(aw->regmap))
		return dev_err_probe(dev, PTR_ERR(aw->regmap), "no regmap\n");

	ret = regmap_read(aw->regmap, AW1852_ID_REG, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the chip ID\n");
	if (id != AW1852_CHIP_ID)
		return dev_err_probe(dev, -ENODEV, "unsupported chip ID 0x%x\n",
				     id);

	return devm_snd_soc_register_component(dev, &aw1852_component,
					       &aw1852_dai, 1);
}

static const struct of_device_id aw1852_of_match[] = {
	{ .compatible = "awinic,aw882xx-1852" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw1852_of_match);

static const struct i2c_device_id aw1852_i2c_id[] = {
	{ "aw882xx-1852" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw1852_i2c_id);

static struct i2c_driver aw1852_i2c_driver = {
	.driver = {
		.name = "aw882xx-1852",
		.of_match_table = aw1852_of_match,
	},
	.probe = aw1852_i2c_probe,
	.id_table = aw1852_i2c_id,
};
module_i2c_driver(aw1852_i2c_driver);

MODULE_DESCRIPTION("Awinic AW882xx (product ID 0x1852) amplifier");
MODULE_LICENSE("GPL");
