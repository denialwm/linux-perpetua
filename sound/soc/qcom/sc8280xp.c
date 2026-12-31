// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2022, Linaro Limited

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/cleanup.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <linux/soundwire/sdw.h>
#include <sound/jack.h>
#include <linux/input-event-codes.h>
#include "qdsp6/q6afe.h"
#include "qdsp6/q6apm.h"
#include "qdsp6/q6prm.h"
#include "qdsp6/q6dsp-common.h"
#include "qdsp6/q6apm-voice-backend.h"
#include "common.h"
#include "sdw.h"

#define I2S_MCLKFS 256

#define I2S_MCLK_RATE(rate) \
	((rate) * (I2S_MCLKFS))
#define I2S_BIT_RATE(rate, channels, format) \
	((rate) * (channels) * (format))

#define ADAU1977_SYSCLK 0
#define ADAU1977_SYSCLK_SRC_MCLK 0
#define ADAU1977_SYSCLK_SRC_LRCLK 1

static int sc8280xp_parse_sample_format(const char *name)
{
	static const struct {
		const char *name;
		snd_pcm_format_t format;
	} formats[] = {
		{ "s8", SNDRV_PCM_FORMAT_S8 },
		{ "s16_le", SNDRV_PCM_FORMAT_S16_LE },
		{ "s24_le", SNDRV_PCM_FORMAT_S24_LE },
		{ "s24_3le", SNDRV_PCM_FORMAT_S24_3LE },
		{ "s32_le", SNDRV_PCM_FORMAT_S32_LE },
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(formats); i++)
		if (!strcmp(name, formats[i].name))
			return formats[i].format;

	return -EINVAL;
}

static struct snd_soc_dapm_widget sc8280xp_dapm_widgets[] = {
	SND_SOC_DAPM_HP("Headphone Jack", NULL),
	SND_SOC_DAPM_MIC("Mic Jack", NULL),
	SND_SOC_DAPM_SPK("DP0 Jack", NULL),
	SND_SOC_DAPM_SPK("DP1 Jack", NULL),
	SND_SOC_DAPM_SPK("DP2 Jack", NULL),
	SND_SOC_DAPM_SPK("DP3 Jack", NULL),
	SND_SOC_DAPM_SPK("DP4 Jack", NULL),
	SND_SOC_DAPM_SPK("DP5 Jack", NULL),
	SND_SOC_DAPM_SPK("DP6 Jack", NULL),
	SND_SOC_DAPM_SPK("DP7 Jack", NULL),
};

static const struct snd_kcontrol_new max98090_controls[] = {
	SOC_DAPM_PIN_SWITCH("Headset Mic12"),
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Headset Mic56"),
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Receiver"),
	SOC_DAPM_PIN_SWITCH("Int Mic"),
};

static const struct snd_soc_dapm_widget max98090_dapm_widgets[] = {
	SND_SOC_DAPM_HP("Headphone Jack", NULL),
	SND_SOC_DAPM_MIC("Mic Jack", NULL),
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_MIC("Headset Mic12", NULL),
	SND_SOC_DAPM_MIC("Headset Mic56", NULL),
	SND_SOC_DAPM_MIC("Int Mic", NULL),
	SND_SOC_DAPM_SPK("Receiver", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
};

enum sc8280xp_jack_setup {
	SC8280XP_JACK_SETUP_NONE,
	SC8280XP_JACK_SETUP_CODEC,
	SC8280XP_JACK_SETUP_WCD,
};

struct sc8280xp_dai_data {
	unsigned int id;
	unsigned int mclk_rate;
	bool codec_sysclk_set;
	bool mi2s_mclk_enable;
	bool mi2s_bclk_enable;
	enum sc8280xp_jack_setup jack_setup;
};

#define SC8280XP_DAI_DATA(...) \
	.dai_data = (const struct sc8280xp_dai_data[]) { __VA_ARGS__ }, \
	.num_dai_data = ARRAY_SIZE(((const struct sc8280xp_dai_data[]) { __VA_ARGS__ }))

struct qcom_snd_soc_common {
	const char *driver_name;
	const struct snd_soc_dapm_widget *dapm_widgets;
	int num_dapm_widgets;
	const struct snd_soc_dapm_route *dapm_routes;
	int num_dapm_routes;
	const struct snd_kcontrol_new *controls;
	int num_controls;
	unsigned int codec_dai_fmt;
	/* codec format on TDM links; codec_dai_fmt when 0 */
	unsigned int tdm_codec_dai_fmt;
	bool codec_sysclk_set;
	bool mi2s_mclk_enable;
	bool mi2s_bclk_enable;
	bool wcd_jack;
	const struct sc8280xp_dai_data *dai_data;
	size_t num_dai_data;
	int (*snd_init)(struct snd_soc_pcm_runtime *rtd);
	int (*snd_prepare)(struct snd_pcm_substream *substream);
};

struct sc8280xp_snd_data {
	bool stream_prepared[AFE_PORT_MAX];
	struct snd_soc_card *card;
	struct snd_soc_jack jack;
	struct snd_soc_jack dp_jack[8];
	const struct qcom_snd_soc_common *priv;
	bool jack_setup;
};

static const struct sc8280xp_dai_data *
sc8280xp_get_dai_data(const struct qcom_snd_soc_common *common,
		      unsigned int id)
{
	size_t i;

	for (i = 0; i < common->num_dai_data; i++) {
		if (common->dai_data[i].id == id)
			return &common->dai_data[i];
	}

	return NULL;
}

static inline int sc8280xp_get_mclk_freq(struct snd_pcm_hw_params *params)
{
	int rate = params_rate(params);

	switch (rate) {
	case 11025:
	case 44100:
	case 88200:
		return I2S_MCLK_RATE(44100);
	default:
		break;
	}

	return I2S_MCLK_RATE(rate);
}

static inline int sc8280xp_get_bclk_freq(struct snd_pcm_hw_params *params)
{
	return I2S_BIT_RATE(params_rate(params),
			    params_channels(params),
			    snd_pcm_format_width(params_format(params)));
}

static int sc8280xp_tdm_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	const struct sc8280xp_dai_data *dai_data;
	struct snd_soc_dai *codec_dai;
	struct qcom_snd_tdm_slot_cfg cpu_cfg;
	struct qcom_snd_tdm_slot_cfg codec_cfg;
	unsigned int codec_fmt = data->priv->tdm_codec_dai_fmt ?: data->priv->codec_dai_fmt;
	struct device_node *link_np __free(device_node) = qcom_snd_get_link_node(rtd);
	struct device_node *codec_np __free(device_node) = NULL;
	bool codec_sysclk_set = data->priv->codec_sysclk_set;
	bool mi2s_bclk_enable = data->priv->mi2s_bclk_enable;
	int bclk_freq;
	int ret;
	int i;

	dai_data = sc8280xp_get_dai_data(data->priv, cpu_dai->id);
	if (dai_data) {
		codec_sysclk_set = dai_data->codec_sysclk_set;
		mi2s_bclk_enable = dai_data->mi2s_bclk_enable;
	}

	ret = qcom_snd_get_dai_tdm_slots(rtd, &cpu_cfg, &codec_cfg);
	if (ret)
		return ret == -ENOENT ? 0 : ret;

	if (!cpu_cfg.slots)
		return 0;

	ret = snd_soc_dai_set_fmt(cpu_dai, SND_SOC_DAIFMT_BP_FP);
	if (ret && ret != -ENOTSUPP)
		return ret;

	if (link_np)
		codec_np = of_get_child_by_name(link_np, "codec");
	if (codec_np && of_property_present(codec_np, "dai-format")) {
		unsigned int dt_fmt = snd_soc_daifmt_parse_format(codec_np, NULL);

		dt_fmt |= snd_soc_daifmt_parse_clock_provider_as_flag(codec_np, NULL);
		codec_fmt = dt_fmt;
	}

	if (codec_fmt) {
		for_each_rtd_codec_dais(rtd, i, codec_dai) {
			ret = snd_soc_dai_set_fmt(codec_dai, codec_fmt);
			if (ret && ret != -ENOTSUPP)
				return ret;
		}
	}

	ret = qcom_snd_apply_dai_tdm_slots_cfg(rtd, &cpu_cfg, &codec_cfg);
	if (ret)
		return ret;

	bclk_freq = snd_soc_tdm_params_to_bclk(params, cpu_cfg.slot_width, cpu_cfg.slots, 1);
	if (bclk_freq <= 0)
		return -EINVAL;

	if (mi2s_bclk_enable) {
		ret = snd_soc_dai_set_sysclk(cpu_dai, LPAIF_MI2S_BCLK, bclk_freq,
					     SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP) {
			dev_err(rtd->dev, "%s: failed to set cpu sysclk: %d\n",
				__func__, ret);
			return ret;
		}
	}

	if (codec_sysclk_set) {
		for_each_rtd_codec_dais(rtd, i, codec_dai) {
			ret = snd_soc_dai_set_sysclk(codec_dai, 0, bclk_freq,
						     SND_SOC_CLOCK_IN);
			if (ret && ret != -ENOTSUPP) {
				dev_err(rtd->dev, "%s: failed to set codec sysclk on %s: %d\n",
					__func__, codec_dai->name, ret);
				return ret;
			}
		}
	}

	return 0;
}

static int sc8280xp_snd_init(struct snd_soc_pcm_runtime *rtd)
{
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	const struct sc8280xp_dai_data *dai_data;
	struct snd_soc_card *card = rtd->card;
	struct snd_soc_jack *dp_jack  = NULL;
	int dp_pcm_id = 0;
	int ret;

	dai_data = sc8280xp_get_dai_data(data->priv, cpu_dai->id);

	if (data->priv->snd_init) {
		ret = data->priv->snd_init(rtd);
		if (ret)
			return ret;
	}

	switch (cpu_dai->id) {
	case WSA_CODEC_DMA_RX_0:
	case WSA_CODEC_DMA_RX_1:
		/*
		 * Set limit of -3 dB on Digital Volume and 0 dB on PA Volume
		 * to reduce the risk of speaker damage until we have active
		 * speaker protection in place.
		 */
		snd_soc_limit_volume(card, "WSA_RX0 Digital Volume", 81);
		snd_soc_limit_volume(card, "WSA_RX1 Digital Volume", 81);
		snd_soc_limit_volume(card, "SpkrLeft PA Volume", 17);
		snd_soc_limit_volume(card, "SpkrRight PA Volume", 17);
		break;
	case DISPLAY_PORT_RX_0:
		/* DISPLAY_PORT dai ids are not contiguous */
		dp_pcm_id = 0;
		dp_jack = &data->dp_jack[dp_pcm_id];
		break;
	case DISPLAY_PORT_RX_1 ... DISPLAY_PORT_RX_7:
		dp_pcm_id = cpu_dai->id - DISPLAY_PORT_RX_1 + 1;
		dp_jack = &data->dp_jack[dp_pcm_id];
		break;
	default:
		break;
	}

	if (dp_jack)
		return qcom_snd_dp_jack_setup(rtd, dp_jack, dp_pcm_id);

	if (!dai_data) {
		if (data->priv->wcd_jack)
			return qcom_snd_wcd_jack_setup(rtd, &data->jack,
						       &data->jack_setup);

		return 0;
	}

	switch (dai_data->jack_setup) {
	case SC8280XP_JACK_SETUP_CODEC:
		return qcom_snd_headset_jack_setup(rtd, &data->jack,
					   &data->jack_setup);
	case SC8280XP_JACK_SETUP_WCD:
		return qcom_snd_wcd_jack_setup(rtd, &data->jack,
					       &data->jack_setup);
	default:
		return 0;
	}
}

static int sc8280xp_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);
	struct qcom_snd_tdm_slot_cfg cpu_cfg, codec_cfg;
	unsigned int mask;

	rate->min = rate->max = 48000;
	channels->min = 2;
	channels->max = 2;
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S16_LE);
	switch (cpu_dai->id) {
	case TX_CODEC_DMA_TX_0:
	case TX_CODEC_DMA_TX_1:
	case TX_CODEC_DMA_TX_2:
	case TX_CODEC_DMA_TX_3:
		channels->min = 1;
		break;
	case VA_CODEC_DMA_TX_0:
	case VA_CODEC_DMA_TX_1:
	case VA_CODEC_DMA_TX_2:
		rate->min = 16000;
		rate->max = 48000;
		channels->min = 1;
		break;
	case PRIMARY_MI2S_RX:
	case SECONDARY_MI2S_RX:
	case TERTIARY_MI2S_RX:
	case QUATERNARY_MI2S_RX:
		if (!(codec_dai->driver->playback.formats & SNDRV_PCM_FMTBIT_S16_LE)) {
			snd_mask_none(fmt);
			snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S32_LE);
		}
		break;
	case PRIMARY_TDM_RX_0 ... QUINARY_TDM_TX_7:
		/* one channel per active slot, a sample as wide as the slot */
		if (qcom_snd_get_dai_tdm_slots(rtd, &cpu_cfg, &codec_cfg) ||
		    !cpu_cfg.slots)
			break;

		mask = (cpu_dai->id & 0x1) ? cpu_cfg.tx_mask : cpu_cfg.rx_mask;
		channels->min = channels->max = mask ? hweight32(mask) : cpu_cfg.slots;
		if (cpu_cfg.slot_width == 32) {
			snd_mask_none(fmt);
			snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S32_LE);
		}
		break;
	default:
		break;
	}

	{
		struct device_node *link_np __free(device_node) =
			qcom_snd_get_link_node(rtd);
		u32 val;
		const char *sample_format;

		if (!link_np)
			return 0;

		if (!of_property_read_u32(link_np, "convert-rate", &val))
			rate->min = rate->max = val;
		if (!of_property_read_u32(link_np, "convert-channels", &val))
			channels->min = channels->max = val;
		if (!of_property_read_string(link_np, "convert-sample-format",
					     &sample_format)) {
			int sample_fmt = sc8280xp_parse_sample_format(sample_format);

			if (sample_fmt >= 0) {
				snd_mask_none(fmt);
				snd_mask_set_format(fmt, sample_fmt);
			}
		}
	}

	return 0;
}

static int nord_snd_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	switch (cpu_dai->id) {
	case AIF_TDM_TX_8:
		/*
		 * adau1979 PLL clocked from LRCLK, no external MCLK. Selecting
		 * the source also installs the PLL rate constraint, which the
		 * codec applies from its startup() callback, so it has to be
		 * in place before the first stream is opened. The frequency is
		 * unused for an LRCLK-sourced PLL.
		 */
		ret = snd_soc_component_set_sysclk(codec_dai->component,
						   ADAU1977_SYSCLK,
						   ADAU1977_SYSCLK_SRC_LRCLK,
						   48000, SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP)
			return ret;
		break;
	default:
		break;
	}

	return 0;
}

static int sc8280xp_snd_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	const struct sc8280xp_dai_data *dai_data;
	bool codec_sysclk_set = data->priv->codec_sysclk_set;
	bool mi2s_mclk_enable = data->priv->mi2s_mclk_enable;
	bool mi2s_bclk_enable = data->priv->mi2s_bclk_enable;
	int mclk_freq;
	int bclk_freq = sc8280xp_get_bclk_freq(params);
	int ret;

	dai_data = sc8280xp_get_dai_data(data->priv, cpu_dai->id);
	mclk_freq = sc8280xp_get_mclk_freq(params);
	if (dai_data) {
		codec_sysclk_set = dai_data->codec_sysclk_set;
		mi2s_mclk_enable = dai_data->mi2s_mclk_enable;
		mi2s_bclk_enable = dai_data->mi2s_bclk_enable;
		if (dai_data->mclk_rate)
			mclk_freq = dai_data->mclk_rate;
	}

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX ... QUATERNARY_MI2S_TX:
	case QUINARY_MI2S_RX ... QUINARY_MI2S_TX:
	case SENARY_MI2S_RX ... SENARY_MI2S_TX:
	case LPI_MI2S_RX_0 ... LPI_MI2S_TX_4:
	case AIF_MI2S_RX_0 ... AIF_MI2S_TX_12:
		ret = snd_soc_dai_set_fmt(cpu_dai, SND_SOC_DAIFMT_BP_FP);
		if (ret && ret != -ENOTSUPP)
			return ret;

		if (data->priv->codec_dai_fmt) {
			ret = snd_soc_dai_set_fmt(codec_dai,
						  data->priv->codec_dai_fmt);
			if (ret && ret != -ENOTSUPP)
				return ret;
		}

		if (mi2s_mclk_enable) {
			ret = snd_soc_dai_set_sysclk(cpu_dai,
						     LPAIF_MI2S_MCLK, mclk_freq,
						     SND_SOC_CLOCK_OUT);
			if (ret)
				return ret;
		}

		if (mi2s_bclk_enable) {
			ret = snd_soc_dai_set_sysclk(cpu_dai,
						     LPAIF_MI2S_BCLK, bclk_freq,
						     SND_SOC_CLOCK_OUT);
			if (ret)
				return ret;
		}

		if (codec_sysclk_set) {
			ret = snd_soc_dai_set_sysclk(codec_dai,
						     0, mclk_freq,
						     SND_SOC_CLOCK_IN);
			if (ret && ret != -ENOTSUPP)
				return ret;
		}
		break;
	case PRIMARY_TDM_RX_0 ... QUINARY_TDM_TX_7:
	case AIF_TDM_RX_0 ... AIF_TDM_TX_12:
		return sc8280xp_tdm_hw_params(substream, params);
	default:
		break;
	}

	return 0;
}

/*
 * WSA and WSA2 are handled as a single interface with the
 * following channels mask:
 *  __________________________________________________
 *  | Bits  |     3    |     2    |   1     |     0   |
 *  ---------------------------------------------------
 *  | Line  | WSA2 Ch2 | WSA2 Ch1 | WSA Ch2 | WSA Ch1 |
 *  ---------------------------------------------------
 *
 * The Ayaneo Pocket S2 speakers are connected only to
 * the WSA2 interface and the WSA interface is not enabled.
 *
 * Set the channel mapping on the WSA2 channels only.
 */
static const unsigned int ayaneo_ps2_channels_mapping[] = {
	0,			/* WSA Ch1 */
	0,			/* WSA Ch2 */
	PCM_CHANNEL_FL,		/* WSA2 Ch1 */
	PCM_CHANNEL_FR		/* WSA2 Ch2 */
};

static int ayaneo_ps2_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int channels = substream->runtime->channels;

	if (cpu_dai->id != WSA_CODEC_DMA_RX_0)
		return 0;

	if (channels != 2)
		return -EINVAL;

	return snd_soc_dai_set_channel_map(cpu_dai, 0, NULL,
					   ARRAY_SIZE(ayaneo_ps2_channels_mapping),
					   ayaneo_ps2_channels_mapping);
}

static int sc8280xp_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	if (data->priv->snd_prepare) {
		int ret;

		ret = data->priv->snd_prepare(substream);
		if (ret)
			return ret;
	}

	return qcom_snd_sdw_prepare(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sc8280xp_snd_hw_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return qcom_snd_sdw_hw_free(substream, &data->stream_prepared[cpu_dai->id]);
}

static void sc8280xp_snd_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	const struct sc8280xp_dai_data *dai_data;
	bool headset;

	switch (cpu_dai->id) {
	case DISPLAY_PORT_RX_0:
	case DISPLAY_PORT_RX_1 ... DISPLAY_PORT_RX_7:
		return;
	default:
		break;
	}

	dai_data = sc8280xp_get_dai_data(data->priv, cpu_dai->id);
	if (dai_data)
		headset = dai_data->jack_setup == SC8280XP_JACK_SETUP_CODEC;
	else
		headset = data->priv->wcd_jack;

	if (headset) {
		qcom_snd_headset_jack_cleanup(rtd);
		data->jack_setup = false;
	}
}

static const struct snd_soc_ops sc8280xp_be_ops = {
	.startup = qcom_snd_sdw_startup,
	.shutdown = qcom_snd_sdw_shutdown,
	.hw_params = sc8280xp_snd_hw_params,
	.hw_free = sc8280xp_snd_hw_free,
	.prepare = sc8280xp_snd_prepare,
};

static void sc8280xp_add_be_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1) {
			link->init = sc8280xp_snd_init;
			link->exit = sc8280xp_snd_exit;
			link->be_hw_params_fixup = sc8280xp_be_hw_params_fixup;
			link->ops = &sc8280xp_be_ops;
		}
	}
}

static void sc8280xp_put_voice_node(void *node)
{
	of_node_put(node);
}

/*
 * Boards with a voice profile get two private links, copies of the
 * physical backends its graphs use. The voice driver opens them to power
 * codecs, clocks and SoundWire while the DSP moves the call audio.
 */
static struct snd_soc_dai_link *sc8280xp_find_be_link(struct snd_soc_card *card,
						      unsigned int port)
{
	int i;

	for (i = 0; i < card->num_links; i++) {
		struct snd_soc_dai_link *link = &card->dai_link[i];

		if (link->no_pcm && link->id == port)
			return link;
	}
	return NULL;
}

static int sc8280xp_add_voice_links(struct snd_soc_card *card)
{
	struct {
		struct snd_soc_dai_link *be;
		const char *name;
		bool tx;
		int id;
	} added[Q6APM_VOICE_MAX_ROUTES * 2];
	struct snd_soc_dai_link *links, *rx, *tx;
	struct snd_soc_dai_link_component *platform;
	struct q6apm_voice_board board;
	struct device_node *dais;
	int i, j, r, ret, n = 0, extra_id = 12, count = card->num_links;

	if (q6apm_voice_board_load(card, &board))
		return 0;
	rx = sc8280xp_find_be_link(card, board.rx_port);
	tx = sc8280xp_find_be_link(card, board.tx_port);
	if (!rx || !tx)
		return -EINVAL;
	added[n++] = (typeof(added[0])){ rx, Q6APM_VOICE_RX_LINK, false, 14 };
	added[n++] = (typeof(added[0])){ tx, Q6APM_VOICE_TX_LINK, true, 15 };

	for (r = 1; r < Q6APM_VOICE_MAX_ROUTES; r++) {
		unsigned int ports[2];

		if (q6apm_voice_board_load_route(card, q6apm_voice_route_specs[r].suffix, &board))
			continue;
		ports[0] = board.rx_port;
		ports[1] = board.tx_port;
		for (i = 0; i < 2; i++) {
			struct snd_soc_dai_link *be = sc8280xp_find_be_link(card, ports[i]);
			bool seen = false;

			if (!be || extra_id < 8)
				continue;
			for (j = 0; j < n; j++)
				if (added[j].be == be && added[j].tx == (bool)i) {
					seen = true;
					break;
				}
			if (seen)
				continue;
			added[n].be = be;
			added[n].tx = i;
			added[n].id = extra_id--;
			added[n].name = devm_kasprintf(card->dev, GFP_KERNEL, "%s %u",
						       i ? Q6APM_VOICE_TX_LINK : Q6APM_VOICE_RX_LINK,
						       ports[i]);
			if (!added[n].name)
				return -ENOMEM;
			n++;
		}
	}

	links = devm_kcalloc(card->dev, count + n, sizeof(*links), GFP_KERNEL);
	platform = devm_kcalloc(card->dev, n, sizeof(*platform), GFP_KERNEL);
	if (!links || !platform)
		return -ENOMEM;
	/* Frontends are loaded from topology, so no FE exists in the DT link array. */
	dais = of_get_compatible_child(rx->platforms[0].of_node, "qcom,q6apm-dais");
	if (!dais)
		return -ENODEV;
	ret = devm_add_action_or_reset(card->dev, sc8280xp_put_voice_node, dais);
	if (ret)
		return ret;
	memcpy(links, card->dai_link, count * sizeof(*links));
	for (i = 0; i < n; i++) {
		struct snd_soc_dai_link *link = &links[count + i];

		*link = *added[i].be;
		platform[i].of_node = dais;
		link->platforms = &platform[i];
		link->num_platforms = 1;
		link->name = added[i].name;
		link->stream_name = link->name;
		/* Leave topology PCM IDs 0..7, Voice Policy/LPI 13, and BE base 16 untouched. */
		link->id = added[i].id;
		link->no_pcm = 0;
		link->dynamic = 0;
		link->playback_only = !added[i].tx;
		link->capture_only = added[i].tx;
		link->be_hw_params_fixup = NULL;
		link->nonatomic = 1;
	}
	card->dai_link = links;
	card->num_links = count + n;
	return 0;
}

static bool sc8280xp_va_link_has_lpi(struct snd_soc_card *card,
				     const struct snd_soc_dai_link *va)
{
	struct of_phandle_args args;

	if (!card->dev || !card->dev->of_node || !va->cpus || !va->num_cpus)
		return false;

	for_each_available_child_of_node_scoped(card->dev->of_node, np) {
		struct device_node *cpu_np __free(device_node) =
			of_get_child_by_name(np, "cpu");

		if (!cpu_np)
			continue;
		if (of_parse_phandle_with_args(cpu_np, "sound-dai",
					       "#sound-dai-cells", 0, &args))
			continue;
		if (args.np == va->cpus[0].of_node &&
		    args.args_count == 1 && args.args[0] == va->id) {
			of_node_put(args.np);
			return of_property_read_bool(np, "qcom,lpi-capture");
		}
		of_node_put(args.np);
	}

	return false;
}

static int sc8280xp_add_lpi_link(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *links, *va = NULL;
	struct snd_soc_dai_link_component *platform;
	struct device_node *dais;
	int i, ret, count = card->num_links;

	for (i = 0; i < count; i++) {
		struct snd_soc_dai_link *link = &card->dai_link[i];

		if (link->no_pcm && link->id == VA_CODEC_DMA_TX_0) {
			va = link;
			break;
		}
	}
	if (!va || !sc8280xp_va_link_has_lpi(card, va))
		return 0;

	dais = of_get_compatible_child(va->platforms[0].of_node, "qcom,q6apm-dais");
	if (!dais)
		return 0;
	ret = devm_add_action_or_reset(card->dev, sc8280xp_put_voice_node, dais);
	if (ret)
		return ret;

	links = devm_kcalloc(card->dev, count + 1, sizeof(*links), GFP_KERNEL);
	platform = devm_kzalloc(card->dev, sizeof(*platform), GFP_KERNEL);
	if (!links || !platform)
		return -ENOMEM;

	memcpy(links, card->dai_link, count * sizeof(*links));
	links[count] = *va;
	platform->of_node = dais;
	links[count].platforms = platform;
	links[count].num_platforms = 1;
	links[count].name = Q6APM_LPI_VA_LINK;
	links[count].stream_name = Q6APM_LPI_VA_LINK;
	/* Leave topology PCM IDs 0..7 and voice IDs 14..15 untouched. */
	links[count].id = 13;
	links[count].no_pcm = 0;
	links[count].dynamic = 0;
	links[count].playback_only = 0;
	links[count].capture_only = 1;
	links[count].be_hw_params_fixup = NULL;

	card->dai_link = links;
	card->num_links = count + 1;
	return 0;
}

static const struct qcom_snd_soc_common monza_priv_data;
static const struct qcom_snd_soc_common qcs8275_priv_data;

static int sc8280xp_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct sc8280xp_snd_data *data;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc_obj(dev, *card);
	if (!card)
		return -ENOMEM;

	/* Allocate the private data */
	data = devm_kzalloc_obj(dev, *data);
	if (!data)
		return -ENOMEM;

	data->priv = of_device_get_match_data(dev);
	if (!data->priv)
		return -ENODEV;

	/*
	 * Legacy monaco-arduino-monza DTBs used the generic
	 * "qcom,qcs8275-sndcard" compatible before "arduino,monza-sndcard"
	 * was introduced.
	 */
	if (data->priv == &qcs8275_priv_data &&
	    of_machine_is_compatible("arduino,monza"))
		data->priv = &monza_priv_data;

	card->owner = THIS_MODULE;
	card->dev = dev;
	dev_set_drvdata(dev, card);
	snd_soc_card_set_drvdata(card, data);
	card->dapm_widgets = data->priv->dapm_widgets;
	card->num_dapm_widgets = data->priv->num_dapm_widgets;
	card->dapm_routes = data->priv->dapm_routes;
	card->num_dapm_routes = data->priv->num_dapm_routes;
	card->controls = data->priv->controls;
	card->num_controls = data->priv->num_controls;

	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	card->driver_name = data->priv->driver_name;
	sc8280xp_add_be_ops(card);
	ret = sc8280xp_add_voice_links(card);
	if (ret)
		return ret;
	ret = sc8280xp_add_lpi_link(card);
	if (ret)
		return ret;
	return devm_snd_soc_register_card(dev, card);
}

static struct qcom_snd_soc_common ayaneo_ps2_priv_data = {
	.driver_name = "ayaneo-ps2",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.snd_prepare = ayaneo_ps2_snd_prepare,
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common eliza_priv_data = {
	.driver_name = "eliza",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.mi2s_bclk_enable = true,
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common hawi_priv_data = {
	.driver_name = "hawi",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.codec_sysclk_set = true,
	.mi2s_bclk_enable = true,
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common kaanapali_priv_data = {
	.driver_name = "kaanapali",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.mi2s_bclk_enable = true,
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common maili_priv_data = {
	.driver_name = "maili",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.codec_sysclk_set = true,
	.mi2s_bclk_enable = true,
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common monza_priv_data = {
	.driver_name = "qcs8300",
	.dapm_widgets = max98090_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(max98090_dapm_widgets),
	.controls = max98090_controls,
	.num_controls = ARRAY_SIZE(max98090_controls),
	.codec_sysclk_set = true,
	.codec_dai_fmt = SND_SOC_DAIFMT_NB_NF |
			 SND_SOC_DAIFMT_I2S |
			 SND_SOC_DAIFMT_BC_FC,
};

static const struct qcom_snd_soc_common nord_priv_data = {
	.driver_name = "nord",
	.mi2s_bclk_enable = true,
	.codec_dai_fmt = SND_SOC_DAIFMT_CBC_CFC |
			 SND_SOC_DAIFMT_NB_NF |
			 SND_SOC_DAIFMT_DSP_A,
	.snd_init = nord_snd_init,
};

static const struct qcom_snd_soc_common qcs9100_priv_data = {
	.driver_name = "sa8775p",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
};

static const struct qcom_snd_soc_common qcs615_priv_data = {
	.driver_name = "qcs615",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.codec_sysclk_set = true,
};

static const struct qcom_snd_soc_common qcm6490_priv_data = {
	.driver_name = "qcm6490",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common qcs6490_priv_data = {
	.driver_name = "qcs6490",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common rubikpi3_priv_data = {
	.driver_name = "qcs6490",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.codec_dai_fmt = SND_SOC_DAIFMT_I2S |
			 SND_SOC_DAIFMT_NB_NF |
			 SND_SOC_DAIFMT_BC_FC,
	SC8280XP_DAI_DATA({
			.id = PRIMARY_MI2S_RX,
			.mclk_rate = 19200000,
			.codec_sysclk_set = true,
			.mi2s_bclk_enable = true,
			.jack_setup = SC8280XP_JACK_SETUP_CODEC,
		}, {
			.id = PRIMARY_MI2S_TX,
			.mclk_rate = 19200000,
			.codec_sysclk_set = true,
			.mi2s_bclk_enable = true,
		}
	),
};

static const struct qcom_snd_soc_common qcs8275_priv_data = {
	.driver_name = "qcs8300",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
};

static const struct qcom_snd_soc_common sc8280xp_priv_data = {
	.driver_name = "sc8280xp",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common sm8450_priv_data = {
	.driver_name = "sm8450",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.wcd_jack = true,
	/* I2S Connected to HDMI */
	.mi2s_mclk_enable = true,
	.mi2s_bclk_enable = true,
	.codec_dai_fmt = SND_SOC_DAIFMT_BC_FC |
			 SND_SOC_DAIFMT_NB_NF |
			 SND_SOC_DAIFMT_I2S,
};

static const struct qcom_snd_soc_common sm8475_priv_data = {
	.driver_name = "sm8475",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.wcd_jack = true,
};

static const struct qcom_snd_soc_common sm8550_priv_data = {
	.driver_name = "sm8550",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.wcd_jack = true,
	/* I2S Connected to HDMI */
	.mi2s_mclk_enable = true,
	.mi2s_bclk_enable = true,
	.codec_dai_fmt = SND_SOC_DAIFMT_BC_FC |
			 SND_SOC_DAIFMT_NB_NF |
			 SND_SOC_DAIFMT_I2S,
};

static const struct qcom_snd_soc_common sm8650_priv_data = {
	.driver_name = "sm8650",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.wcd_jack = true,
	/* I2S Connected to HDMI */
	.mi2s_mclk_enable = true,
	.mi2s_bclk_enable = true,
	.codec_dai_fmt = SND_SOC_DAIFMT_BC_FC |
			 SND_SOC_DAIFMT_NB_NF |
			 SND_SOC_DAIFMT_I2S,
};

static const struct qcom_snd_soc_common sm8750_priv_data = {
	.driver_name = "sm8750",
	.dapm_widgets = sc8280xp_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(sc8280xp_dapm_widgets),
	.mi2s_bclk_enable = true,
	.codec_dai_fmt = SND_SOC_DAIFMT_BC_FC |
				SND_SOC_DAIFMT_NB_NF |
				SND_SOC_DAIFMT_I2S,
	/*
	 * TDM amplifiers (the AW88261 of the OnePlus Pad 3) take the frame
	 * MSB first from the frame sync, sampling on the inverted bit clock,
	 * as their vendor tuning sets them up.
	 */
	.tdm_codec_dai_fmt = SND_SOC_DAIFMT_BC_FC |
			     SND_SOC_DAIFMT_IB_NF |
			     SND_SOC_DAIFMT_DSP_B,
	.wcd_jack = true,
};

static const struct of_device_id snd_sc8280xp_dt_match[] = {
	{ .compatible = "arduino,monza-sndcard", .data = &monza_priv_data },
	{ .compatible = "ayaneo,pocket-s2-sndcard", .data = &ayaneo_ps2_priv_data },
	{ .compatible = "qcom,eliza-sndcard", .data = &eliza_priv_data },
	{ .compatible = "qcom,hawi-sndcard", .data = &hawi_priv_data },
	{ .compatible = "qcom,kaanapali-sndcard", .data = &kaanapali_priv_data },
	{ .compatible = "qcom,maili-sndcard", .data = &maili_priv_data },
	{ .compatible = "qcom,nord-sndcard", .data = &nord_priv_data },
	{ .compatible = "qcom,qcm6490-idp-sndcard", .data = &qcm6490_priv_data },
	{ .compatible = "qcom,qcs615-sndcard", .data = &qcs615_priv_data },
	{ .compatible = "qcom,qcs6490-rb3gen2-sndcard", .data = &qcs6490_priv_data },
	{ .compatible = "thundercomm,qcs6490-rubikpi3-sndcard", .data = &rubikpi3_priv_data },
	{ .compatible = "qcom,qcs8275-sndcard", .data = &qcs8275_priv_data },
	{ .compatible = "qcom,qcs9075-sndcard", .data = &qcs9100_priv_data },
	{ .compatible = "qcom,qcs9100-sndcard", .data = &qcs9100_priv_data },
	{ .compatible = "qcom,sc8280xp-sndcard", .data = &sc8280xp_priv_data },
	{ .compatible = "qcom,sm8450-sndcard", .data = &sm8450_priv_data },
	{ .compatible = "qcom,sm8475-sndcard", .data = &sm8475_priv_data },
	{ .compatible = "qcom,sm8550-sndcard", .data = &sm8550_priv_data },
	{ .compatible = "qcom,sm8650-sndcard", .data = &sm8650_priv_data },
	{ .compatible = "qcom,sm8750-sndcard", .data = &sm8750_priv_data },
	{}
};

MODULE_DEVICE_TABLE(of, snd_sc8280xp_dt_match);

static struct platform_driver snd_sc8280xp_driver = {
	.probe  = sc8280xp_platform_probe,
	.driver = {
		.name = "snd-sc8280xp",
		.of_match_table = snd_sc8280xp_dt_match,
	},
};
module_platform_driver(snd_sc8280xp_driver);
MODULE_AUTHOR("Srinivas Kandagatla <srinivas.kandagatla@linaro.org");
MODULE_DESCRIPTION("SC8280XP ASoC Machine Driver");
MODULE_LICENSE("GPL");
