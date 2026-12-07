// SPDX-License-Identifier: GPL-2.0-only
/*
 * The sound card of phones on the gs101 SoC, whose audio goes through the
 * Always-on Compute (AoC).
 *
 * Each dai-link child is a link: one whose cpu is an AoC entry point and
 * which has no codec is a front end, a stream of the card's own; the others
 * are back ends, the AoC's interfaces to the codecs.
 *
 * The speaker amplifiers on TDM_0 each play their slot and send their
 * voltage and current monitors back, as stock places them: the voltages in
 * slots 0 and 1, the currents in 2 and 3. The AoC's echo canceller takes
 * slot 0 for its reference, so a call on one amplifier alone puts that
 * one's voltage there: "Echo Reference Amplifier".
 */

#include <dt-bindings/sound/google,gs101-aoc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

/* What the AoC's TDM_0 carries to the speaker amplifiers */
#define GS101_TDM_SLOTS		4
#define GS101_TDM_SLOT_WIDTH	32
#define GS101_RATE		48000
/* The codecs' clock 0, from the AoC's bit clock: CS35L41_CLKID_SCLK */
#define GS101_CODEC_SCLK	0

struct gs101_card {
	struct snd_soc_card card;
	/* TDM_0's back end, once probed */
	struct snd_soc_pcm_runtime *tdm;
	/* The amplifier, by its place among the codecs, in slot 0 */
	unsigned int echo_ref;
};

static struct gs101_card *to_gs101_card(struct snd_soc_card *card)
{
	return container_of(card, struct gs101_card, card);
}

/*
 * Amplifier i sends its voltage in slot i and its current in slot i + 2,
 * but the echo reference's voltage and the first's swap slots.
 */
static int gs101_feedback_slots(struct gs101_card *priv)
{
	struct snd_soc_dai *codec;
	unsigned int tx[2];
	int i, ret;

	if (!priv->tdm)
		return 0;

	for_each_rtd_codec_dais(priv->tdm, i, codec) {
		if (i == priv->echo_ref)
			tx[0] = 0;
		else if (i == 0)
			tx[0] = priv->echo_ref;
		else
			tx[0] = i;
		tx[1] = i + 2;

		ret = snd_soc_dai_set_channel_map(codec, ARRAY_SIZE(tx), tx,
						  0, NULL);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}

	return 0;
}

static const char * const gs101_echo_ref_texts[] = { "First", "Second" };

static SOC_ENUM_SINGLE_EXT_DECL(gs101_echo_ref_enum, gs101_echo_ref_texts);

static int gs101_echo_ref_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_card *priv = to_gs101_card(snd_kcontrol_chip(kcontrol));

	ucontrol->value.enumerated.item[0] = priv->echo_ref;
	return 0;
}

static int gs101_echo_ref_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_card *priv = to_gs101_card(snd_kcontrol_chip(kcontrol));
	unsigned int ref = ucontrol->value.enumerated.item[0];
	int ret;

	if (ref >= ARRAY_SIZE(gs101_echo_ref_texts))
		return -EINVAL;
	if (priv->tdm && ref >= priv->tdm->dai_link->num_codecs)
		return -EINVAL;
	if (ref == priv->echo_ref)
		return 0;

	priv->echo_ref = ref;
	ret = gs101_feedback_slots(priv);
	return ret ? ret : 1;
}

static const struct snd_kcontrol_new gs101_controls[] = {
	SOC_ENUM_EXT("Echo Reference Amplifier", gs101_echo_ref_enum,
		     gs101_echo_ref_get, gs101_echo_ref_put),
};

static int gs101_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				    struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
						      SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels =
		hw_param_interval(params, SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	rate->min = GS101_RATE;
	rate->max = GS101_RATE;
	channels->min = 2;
	channels->max = 2;
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S32_LE);

	return 0;
}

/* The codecs run from the AoC's bit clock. */
static int gs101_be_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	unsigned int bclk = params_rate(params) * GS101_TDM_SLOTS *
			    GS101_TDM_SLOT_WIDTH;
	struct snd_soc_dai *codec;
	int i, ret;

	for_each_rtd_codec_dais(rtd, i, codec) {
		ret = snd_soc_dai_set_sysclk(codec, GS101_CODEC_SCLK, bclk,
					     SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP)
			return ret;

		ret = snd_soc_component_set_sysclk(codec->component,
						   GS101_CODEC_SCLK, 0, bclk,
						   SND_SOC_CLOCK_IN);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}

	return 0;
}

static const struct snd_soc_ops gs101_be_ops = {
	.hw_params = gs101_be_hw_params,
};

static int gs101_parse_link(struct device *dev, struct device_node *np,
			    struct snd_soc_dai_link *link)
{
	struct device_node *cpu __free(device_node) =
		of_get_child_by_name(np, "cpu");
	struct device_node *codec __free(device_node) =
		of_get_child_by_name(np, "codec");
	struct snd_soc_dai_link_component *dlc;
	int ret;

	if (!cpu)
		return dev_err_probe(dev, -EINVAL, "%pOF: no cpu\n", np);

	ret = of_property_read_string(np, "link-name", &link->name);
	if (ret)
		return dev_err_probe(dev, ret, "%pOF: no link-name\n", np);

	dlc = devm_kcalloc(dev, 2, sizeof(*dlc), GFP_KERNEL);
	if (!dlc)
		return -ENOMEM;
	link->cpus = &dlc[0];
	link->num_cpus = 1;
	link->platforms = &dlc[1];
	link->num_platforms = 1;

	ret = snd_soc_of_get_dlc(cpu, NULL, link->cpus, 0);
	if (ret)
		return dev_err_probe(dev, ret, "%pOF: bad cpu\n", np);

	link->stream_name = link->name;
	link->nonatomic = 1;

	if (codec) {
		ret = snd_soc_of_get_dai_link_codecs(dev, codec, link);
		if (ret < 0)
			return dev_err_probe(dev, ret, "%pOF: bad codec\n", np);

		/* A back end: the AoC's interface, with no stream of its own. */
		link->no_pcm = 1;
		link->ignore_pmdown_time = 1;
		link->be_hw_params_fixup = gs101_be_hw_params_fixup;
		link->ops = &gs101_be_ops;
		link->platforms->name = "snd-soc-dummy";
		link->dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF |
				SND_SOC_DAIFMT_CBC_CFC;
	} else {
		/* A front end: the AoC carries its stream. */
		link->platforms->of_node = link->cpus->of_node;
		link->codecs = &snd_soc_dummy_dlc;
		link->num_codecs = 1;
		link->dynamic = 1;
	}

	return 0;
}

static int gs101_be_init(struct snd_soc_pcm_runtime *rtd)
{
	struct gs101_card *priv = to_gs101_card(rtd->card);
	struct snd_soc_dai *codec;
	int i, ret;

	if (!rtd->dai_link->no_pcm)
		return 0;

	if (snd_soc_rtd_to_cpu(rtd, 0)->id == GS101_AOC_TDM_0_RX) {
		priv->tdm = rtd;
		ret = gs101_feedback_slots(priv);
		if (ret)
			return ret;
	}

	/* Each amplifier plays the slot of its place among the codecs. */
	for_each_rtd_codec_dais(rtd, i, codec) {
		if (!strcmp(codec->name, "snd-soc-dummy-dai"))
			continue;
		ret = snd_soc_dai_set_tdm_slot(codec, 0, BIT(i),
					       GS101_TDM_SLOTS,
					       GS101_TDM_SLOT_WIDTH);
		if (ret && ret != -ENOTSUPP)
			return ret;
	}

	return 0;
}

static int gs101_parse_of(struct snd_soc_card *card)
{
	struct device *dev = card->dev;
	struct snd_soc_dai_link *link;
	int ret, n;

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return dev_err_probe(dev, ret, "no model\n");

	if (of_property_present(dev->of_node, "audio-routing")) {
		ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
		if (ret)
			return ret;
	}

	n = 0;
	for_each_available_child_of_node_scoped(dev->of_node, np)
		if (of_node_name_prefix(np, "dai-link"))
			n++;
	if (!n)
		return dev_err_probe(dev, -EINVAL, "no dai-link\n");

	link = devm_kcalloc(dev, n, sizeof(*link), GFP_KERNEL);
	if (!link)
		return -ENOMEM;
	card->dai_link = link;
	card->num_links = n;

	for_each_available_child_of_node_scoped(dev->of_node, np) {
		if (!of_node_name_prefix(np, "dai-link"))
			continue;
		ret = gs101_parse_link(dev, np, link);
		if (ret)
			return ret;
		link->init = gs101_be_init;
		link++;
	}

	return 0;
}

static int gs101_snd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_card *priv;
	struct snd_soc_card *card;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	card = &priv->card;
	card->dev = dev;
	card->controls = gs101_controls;
	card->num_controls = ARRAY_SIZE(gs101_controls);
	card->owner = THIS_MODULE;
	card->driver_name = "gs101";
	dev_set_drvdata(dev, card);

	ret = gs101_parse_of(card);
	if (ret)
		return ret;

	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id gs101_snd_of_match[] = {
	{ .compatible = "google,gs101-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_snd_of_match);

static struct platform_driver gs101_snd_driver = {
	.probe = gs101_snd_probe,
	.driver = {
		.name = "gs101-sound",
		.of_match_table = gs101_snd_of_match,
	},
};
module_platform_driver(gs101_snd_driver);

MODULE_DESCRIPTION("gs101 sound card");
MODULE_LICENSE("GPL");
