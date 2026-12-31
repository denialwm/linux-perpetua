// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm QCA6490 Bluetooth SCO over SLIMbus
 *
 * Based on the downstream btfm_slim driver.
 * Copyright (c) 2016-2021, The Linux Foundation. All rights reserved.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/slimbus.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define BTFM_SLIM_REG_BASE		0x800
#define SLAVE_SB_SLAVE_HW_REV_MSB	0x001
#define SLAVE_SB_SLAVE_HW_REV_LSB	0x002
#define BTFM_SLIM_RX_SCO_CFG		0x040
#define BTFM_SLIM_TX_SCO_CFG		0x050
#define BTFM_SLIM_TX_SCO_MULTI_CH	0x100
#define BTFM_SLIM_RX_SCO_MULTI_CH	0x180
#define BTFM_SLIM_TX_SCO_OR_UR_CFG	0x1f0

#define BTFM_SLIM_PORT_ENABLE		BIT(0)
#define BTFM_SLIM_TX_SCO_WATERMARK	BIT(1)
#define BTFM_SLIM_RX_SCO_WATERMARK	(0xb << 1)
#define BTFM_SLIM_SCO_MULTI_CH_MASK	BIT(0)
#define BTFM_SLIM_TX_AUTO_RECOVERY	(BIT(1) | BIT(0))

#define BTFM_SLIM_RX_SCO_PORT		16
#define BTFM_SLIM_TX_SCO_PORT		0
#define BTFM_SLIM_RX_SCO_CHANNEL	157
#define BTFM_SLIM_TX_SCO_CHANNEL	159
#define BTFM_SLIM_RESET_DELAY_MS	200

struct btfm_slim_dai {
	struct slim_stream_runtime *stream;
	unsigned int channel;
	unsigned int rate;
	bool port_enabled;
	bool prepared;
	bool active;
};

struct btfm_slim {
	struct slim_device *pgd;
	struct slim_device *ifd;
	struct btfm_slim_dai dai[2];
	/* Serialize status changes and SCO stream and register operations. */
	struct mutex lock;
	bool ready;
};

static bool btfm_slim_is_ready(struct btfm_slim *btfm)
{
	lockdep_assert_held(&btfm->lock);

	/* The controller can invalidate the addresses after a bus restart. */
	return btfm->ready && READ_ONCE(btfm->pgd->is_laddr_valid) &&
	       READ_ONCE(btfm->ifd->is_laddr_valid);
}

static int btfm_slim_write(struct btfm_slim *btfm, unsigned int reg, u8 value)
{
	return slim_writeb(btfm->ifd, BTFM_SLIM_REG_BASE + reg, value);
}

static int btfm_slim_enable_port(struct btfm_slim *btfm, int direction)
{
	int ret;

	if (direction == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = btfm_slim_write(btfm, BTFM_SLIM_RX_SCO_MULTI_CH,
				      BTFM_SLIM_SCO_MULTI_CH_MASK);
		if (ret)
			return ret;

		return btfm_slim_write(btfm, BTFM_SLIM_RX_SCO_CFG,
				       BTFM_SLIM_PORT_ENABLE | BTFM_SLIM_RX_SCO_WATERMARK);
	}

	ret = btfm_slim_write(btfm, BTFM_SLIM_TX_SCO_MULTI_CH, BTFM_SLIM_SCO_MULTI_CH_MASK);
	if (ret)
		return ret;

	ret = btfm_slim_write(btfm, BTFM_SLIM_TX_SCO_OR_UR_CFG, BTFM_SLIM_TX_AUTO_RECOVERY);
	if (ret)
		return ret;

	return btfm_slim_write(btfm, BTFM_SLIM_TX_SCO_CFG,
			       BTFM_SLIM_PORT_ENABLE | BTFM_SLIM_TX_SCO_WATERMARK);
}

static int btfm_slim_disable_port(struct btfm_slim *btfm, int direction)
{
	struct btfm_slim_dai *data = &btfm->dai[direction];
	unsigned int reg;
	int ret;

	if (!data->port_enabled)
		return 0;

	if (btfm_slim_is_ready(btfm)) {
		reg = direction == SNDRV_PCM_STREAM_PLAYBACK ?
			BTFM_SLIM_RX_SCO_CFG : BTFM_SLIM_TX_SCO_CFG;
		ret = btfm_slim_write(btfm, reg, 0);
		if (ret)
			return ret;
	}

	data->port_enabled = false;

	/* Hastings Prime needs time for SLIMbus reset after the last port closes. */
	if (btfm_slim_is_ready(btfm) && !btfm->dai[SNDRV_PCM_STREAM_PLAYBACK].port_enabled &&
	    !btfm->dai[SNDRV_PCM_STREAM_CAPTURE].port_enabled)
		msleep(BTFM_SLIM_RESET_DELAY_MS);

	return 0;
}

static int btfm_slim_hw_init(struct btfm_slim *btfm)
{
	struct slim_device *pgd = btfm->pgd;
	struct slim_eaddr ifd_addr = pgd->e_addr;
	int ret, msb, lsb;

	lockdep_assert_held(&btfm->lock);

	if (btfm_slim_is_ready(btfm))
		return 0;

	btfm->ready = false;

	ret = slim_get_logical_addr(pgd);
	if (ret) {
		dev_err(&pgd->dev, "Failed to get PGD logical address: %d\n", ret);
		return ret;
	}

	if (!btfm->ifd) {
		struct slim_device *ifd;

		ifd_addr.dev_index = 0;
		ifd = slim_get_device(pgd->ctrl, &ifd_addr);
		if (IS_ERR(ifd))
			return PTR_ERR(ifd);

		btfm->ifd = ifd;
	}

	/* The IFD can report present after the PGD. */
	if (read_poll_timeout(slim_get_logical_addr, ret, !ret, 1000, 100000,
			      false, btfm->ifd)) {
		dev_err(&pgd->dev, "Failed to get IFD logical address: %d\n", ret);
		return ret;
	}

	msb = slim_readb(btfm->ifd, BTFM_SLIM_REG_BASE + SLAVE_SB_SLAVE_HW_REV_MSB);
	if (msb < 0)
		return msb;

	lsb = slim_readb(btfm->ifd, BTFM_SLIM_REG_BASE + SLAVE_SB_SLAVE_HW_REV_LSB);
	if (lsb < 0)
		return lsb;

	if (!READ_ONCE(pgd->is_laddr_valid) || !READ_ONCE(btfm->ifd->is_laddr_valid))
		return -ENODEV;

	btfm->ready = true;
	dev_dbg(&pgd->dev, "PGD %#04x, IFD %#04x, hardware revision %02x%02x\n",
		pgd->laddr, btfm->ifd->laddr, msb, lsb);

	return 0;
}

static int btfm_slim_startup(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);
	struct btfm_slim_dai *data = &btfm->dai[dai->id];
	struct slim_stream_runtime *stream;
	int ret;

	/* SLIMbus stream operations in trigger can sleep. */
	if (!substream->pcm->nonatomic) {
		dev_err(&btfm->pgd->dev, "SCO requires a nonatomic PCM link\n");
		return -EINVAL;
	}

	guard(mutex)(&btfm->lock);

	if (data->stream)
		return -EBUSY;

	ret = btfm_slim_hw_init(btfm);
	if (ret)
		return ret;

	stream = slim_stream_allocate(btfm->pgd, dai->name);
	if (IS_ERR(stream))
		return PTR_ERR(stream);

	data->stream = stream;
	return 0;
}

static int btfm_slim_set_channel_map(struct snd_soc_dai *dai,
				     unsigned int tx_num, const unsigned int *tx_slot,
				     unsigned int rx_num, const unsigned int *rx_slot)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);
	struct btfm_slim_dai *data = &btfm->dai[dai->id];
	unsigned int channel;

	/* Each mono SCO DAI uses the first channel in its direction. */
	if (dai->id == SNDRV_PCM_STREAM_PLAYBACK) {
		if (rx_num && !rx_slot)
			return -EINVAL;

		channel = rx_num ? rx_slot[0] : BTFM_SLIM_RX_SCO_CHANNEL;
	} else {
		if (tx_num && !tx_slot)
			return -EINVAL;

		channel = tx_num ? tx_slot[0] : BTFM_SLIM_TX_SCO_CHANNEL;
	}
	if (channel >= SLIM_DEVICE_MAX_CHANNELS)
		return -EINVAL;

	guard(mutex)(&btfm->lock);

	if (data->prepared)
		return -EBUSY;

	data->channel = channel;
	return 0;
}

static int btfm_slim_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);
	struct btfm_slim_dai *data = &btfm->dai[dai->id];
	unsigned int rate = params_rate(params);

	if ((rate != 8000 && rate != 16000) ||
	    params_format(params) != SNDRV_PCM_FORMAT_S16_LE || params_channels(params) != 1)
		return -EINVAL;

	guard(mutex)(&btfm->lock);

	data->rate = rate;
	return 0;
}

static int btfm_slim_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);
	int direction = substream->stream;
	struct btfm_slim_dai *data = &btfm->dai[direction];
	struct slim_stream_config cfg = {
		.direction = direction,
		.port_mask = direction == SNDRV_PCM_STREAM_PLAYBACK ?
			BIT(BTFM_SLIM_RX_SCO_PORT) : BIT(BTFM_SLIM_TX_SCO_PORT),
		.bps = 16,
		.ch_count = 1,
		.chs = &data->channel,
	};
	int ret;

	guard(mutex)(&btfm->lock);

	if (!btfm_slim_is_ready(btfm) || !data->stream)
		return -ENODEV;
	if (data->prepared)
		return 0;

	data->port_enabled = true;
	ret = btfm_slim_enable_port(btfm, direction);
	if (ret)
		goto disable_port;

	cfg.rate = data->rate;
	ret = slim_stream_prepare(data->stream, &cfg);
	if (ret) {
		/* A failed prepare can leave the core's port array allocated. */
		slim_stream_unprepare(data->stream);
		goto disable_port;
	}

	data->prepared = true;
	return 0;

disable_port:
	if (btfm_slim_disable_port(btfm, direction))
		dev_warn(&btfm->pgd->dev, "Failed to roll back %s port setup\n", dai->name);
	return ret;
}

static int btfm_slim_trigger(struct snd_pcm_substream *substream, int cmd,
			     struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);
	struct btfm_slim_dai *data = &btfm->dai[dai->id];
	int ret = 0;

	guard(mutex)(&btfm->lock);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (!btfm_slim_is_ready(btfm) || !data->prepared)
			return -ENODEV;

		ret = slim_stream_enable(data->stream);
		if (!ret)
			data->active = true;
		else
			data->active = slim_stream_disable(data->stream) != 0;
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		if (data->active && btfm_slim_is_ready(btfm))
			ret = slim_stream_disable(data->stream);
		if (!ret)
			data->active = false;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static int btfm_slim_release_port(struct btfm_slim *btfm, int direction)
{
	struct btfm_slim_dai *data = &btfm->dai[direction];
	int ret = 0, err;

	if (data->active && btfm_slim_is_ready(btfm))
		ret = slim_stream_disable(data->stream);
	data->active = false;

	if (data->prepared) {
		slim_stream_unprepare(data->stream);
		data->prepared = false;
	}

	err = btfm_slim_disable_port(btfm, direction);
	return ret ?: err;
}

static int btfm_slim_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);

	guard(mutex)(&btfm->lock);

	return btfm_slim_release_port(btfm, dai->id);
}

static void btfm_slim_shutdown(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);
	struct btfm_slim_dai *data = &btfm->dai[dai->id];
	int ret;

	guard(mutex)(&btfm->lock);

	ret = btfm_slim_release_port(btfm, dai->id);
	if (ret)
		dev_warn(&btfm->pgd->dev, "Failed to release %s port: %d\n", dai->name, ret);

	slim_stream_free(data->stream);
	data->stream = NULL;
}

static const struct snd_soc_dai_ops btfm_slim_dai_ops = {
	.startup = btfm_slim_startup,
	.set_channel_map = btfm_slim_set_channel_map,
	.hw_params = btfm_slim_hw_params,
	.prepare = btfm_slim_prepare,
	.trigger = btfm_slim_trigger,
	.hw_free = btfm_slim_hw_free,
	.shutdown = btfm_slim_shutdown,
};

/* FM and A2DP use other port configurations outside the HFP SCO path. */
static struct snd_soc_dai_driver btfm_slim_dais[] = {
	{
		.id = SNDRV_PCM_STREAM_PLAYBACK,
		.name = "btfm-sco-rx",
		.playback = {
			.stream_name = "SCO RX Playback",
			.channels_min = 1,
			.channels_max = 1,
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &btfm_slim_dai_ops,
	},
	{
		.id = SNDRV_PCM_STREAM_CAPTURE,
		.name = "btfm-sco-tx",
		.capture = {
			.stream_name = "SCO TX Capture",
			.channels_min = 1,
			.channels_max = 1,
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
		},
		.ops = &btfm_slim_dai_ops,
	},
};

static const struct snd_soc_component_driver btfm_slim_component = {
	.name = "qcom-btfm-slim",
};

static void btfm_slim_put_ifd(void *data)
{
	struct btfm_slim *btfm = data;

	if (btfm->ifd)
		put_device(&btfm->ifd->dev);
}

static int btfm_slim_probe(struct slim_device *pgd)
{
	struct device *dev = &pgd->dev;
	struct btfm_slim *btfm;
	int ret;

	btfm = devm_kzalloc(dev, sizeof(*btfm), GFP_KERNEL);
	if (!btfm)
		return -ENOMEM;

	btfm->pgd = pgd;
	btfm->dai[SNDRV_PCM_STREAM_PLAYBACK].channel = BTFM_SLIM_RX_SCO_CHANNEL;
	btfm->dai[SNDRV_PCM_STREAM_CAPTURE].channel = BTFM_SLIM_TX_SCO_CHANNEL;
	mutex_init(&btfm->lock);
	ret = devm_add_action_or_reset(dev, btfm_slim_put_ifd, btfm);
	if (ret)
		return ret;

	slim_set_devicedata(pgd, btfm);

	return devm_snd_soc_register_component(dev, &btfm_slim_component,
					       btfm_slim_dais, ARRAY_SIZE(btfm_slim_dais));
}

static const struct slim_device_id btfm_slim_id[] = {
	{ .manf_id = 0x217, .prod_code = 0x221, .dev_index = 1, .instance = 0 },
	{ }
};
MODULE_DEVICE_TABLE(slim, btfm_slim_id);

static struct slim_driver btfm_slim_driver = {
	.driver = {
		.name = "qcom-btfm-slim",
	},
	.probe = btfm_slim_probe,
	.id_table = btfm_slim_id,
	.defer_laddr = true,
};
module_slim_driver(btfm_slim_driver);

MODULE_DESCRIPTION("Qualcomm QCA6490 Bluetooth SCO SLIMbus codec");
MODULE_LICENSE("GPL");
