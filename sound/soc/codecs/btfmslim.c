// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm WCN3990 Bluetooth/FM SLIMbus codec.
 *
 * The WCN3990 routes Bluetooth SCO audio over its SLIMbus slave interface.
 * The slave exposes a ported generic device (PGD) with the audio ports and
 * an interface device (IFD) carrying the port configuration registers.
 * Audio samples themselves flow through the ADSP SLIMbus framer and the
 * Q6AFE SLIMBUS_7 ports, so this driver only programs the slave ports and
 * asks the SLIMbus controller to connect the channels.
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/slimbus.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define BTFM_SLIM_MANF_ID_QCOM		0x0217
#define BTFM_SLIM_PROD_CODE_WCN3990	0x0220
#define BTFM_SLIM_DEV_INDEX		0x1
#define BTFM_SLIM_DEV_INSTANCE		0x0

#define BTFM_SLIM_REG_OFFSET		0x0800

#define SLAVE_SB_SLAVE_HW_REV_MSB	0x01
#define SLAVE_SB_SLAVE_HW_REV_LSB	0x02
#define SLAVE_SB_PGD_TX_CFGN(n)		(0x50 + (n))
#define SLAVE_SB_PGD_RX_CFGN(n)		(0x40 + (n))
#define SLAVE_SB_PGD_TX_PORTn_MULTI_CHNL_0(n)	(0x100 + 4 * (n))
#define SLAVE_SB_PGD_RX_PORTn_MULTI_CHNL_0(n)	(0x180 + 4 * (n))
#define SLAVE_SB_PGD_PORT_TX_OR_UR_CFGN(n)	(0x1f0 + (n))

#define SLAVE_SB_PGD_PORT_ENABLE	BIT(0)
#define SLAVE_SB_PGD_PORT_DISABLE	0
#define SLAVE_SB_PGD_PORT_WM_L1		(0x1 << 1)
#define SLAVE_SB_PGD_PORT_WM_LB		(0xB << 1)
#define SLAVE_ENABLE_OVERRUN_AUTO_RECOVERY	BIT(1)
#define SLAVE_ENABLE_UNDERRUN_AUTO_RECOVERY	BIT(0)

#define SLAVE_SB_PGD_PORT_TX_SCO	0
#define SLAVE_SB_PGD_PORT_RX_SCO	16

#define BTFM_SLIM_RW_RETRIES		3
#define BTFM_SLIM_LADDR_TIMEOUT_MS	100

/* Default SLIMbus channel numbers used by the lito mobile machine driver. */
#define BTFM_SLIM_RX_SCO_CHANNEL	157
#define BTFM_SLIM_TX_SCO_CHANNEL	159

enum btfm_slim_dai_id {
	BTFM_BT_SCO_A2DP_SLIM_RX = 1,
	BTFM_BT_SCO_SLIM_TX,
	BTFM_SLIM_NUM_CODEC_DAIS,
};

struct btfm_slim_ch {
	u16 port;
	unsigned int ch;
};

struct btfm_slim {
	struct device *dev;
	struct slim_device *pgd;
	struct slim_device *ifd;
	struct mutex io_lock;
	struct mutex xfer_lock;
	bool enabled;
	bool pgd_laddr_valid;
	unsigned int sample_rate;
	unsigned int bits_per_sample;
	struct btfm_slim_ch rx_ch;
	struct btfm_slim_ch tx_ch;
	struct slim_stream_runtime *rx_stream;
	struct slim_stream_runtime *tx_stream;
	bool component_registered;
};

static int btfm_slim_write(struct btfm_slim *btfm, u16 reg, u8 val)
{
	int ret = -EINVAL;
	int tries = BTFM_SLIM_RW_RETRIES;

	while (tries--) {
		mutex_lock(&btfm->xfer_lock);
		ret = slim_writeb(btfm->ifd, BTFM_SLIM_REG_OFFSET + reg, val);
		mutex_unlock(&btfm->xfer_lock);
		if (!ret)
			return 0;
		usleep_range(5000, 5100);
	}

	dev_err(btfm->dev, "failed to write 0x%02x to IFD register 0x%x: %d\n",
		val, reg, ret);
	return ret;
}

static int btfm_slim_read(struct btfm_slim *btfm, u16 reg)
{
	int ret = -EINVAL;
	int tries = BTFM_SLIM_RW_RETRIES;

	while (tries--) {
		mutex_lock(&btfm->xfer_lock);
		ret = slim_readb(btfm->ifd, BTFM_SLIM_REG_OFFSET + reg);
		mutex_unlock(&btfm->xfer_lock);
		if (ret >= 0)
			return ret;
		usleep_range(5000, 5100);
	}

	dev_err(btfm->dev, "failed to read IFD register 0x%x: %d\n", reg, ret);
	return ret;
}

static int btfm_slim_port_enable(struct btfm_slim *btfm, u16 port, bool rx,
				 bool enable)
{
	u8 reg_val, en;
	u16 reg;
	int ret;

	if (rx) {
		if (enable && btfm->sample_rate != 44100 &&
		    btfm->sample_rate != 88200) {
			/* Program the port multi-channel bit for SCO/A2DP Rx. */
			reg = SLAVE_SB_PGD_RX_PORTn_MULTI_CHNL_0(port - 0x10);
			ret = btfm_slim_write(btfm, reg, BIT(port - 0x10));
			if (ret)
				return ret;
		}

		reg = SLAVE_SB_PGD_RX_CFGN(port - 0x10);
		en = enable ? SLAVE_SB_PGD_PORT_ENABLE :
			      SLAVE_SB_PGD_PORT_DISABLE;
		reg_val = enable ? en | SLAVE_SB_PGD_PORT_WM_LB : en;
		ret = btfm_slim_write(btfm, reg, reg_val);
		if (ret)
			return ret;

		/* Wait for the slave to apply the port configuration. */
		ret = btfm_slim_read(btfm, reg);
		if (ret < 0)
			return ret;
	} else {
		if (enable) {
			if (port == SLAVE_SB_PGD_PORT_TX_SCO) {
				reg = SLAVE_SB_PGD_TX_PORTn_MULTI_CHNL_0(port);
				ret = btfm_slim_write(btfm, reg, BIT(port));
				if (ret)
					return ret;
			}

			reg = SLAVE_SB_PGD_PORT_TX_OR_UR_CFGN(port);
			reg_val = SLAVE_ENABLE_OVERRUN_AUTO_RECOVERY |
				  SLAVE_ENABLE_UNDERRUN_AUTO_RECOVERY;
			ret = btfm_slim_write(btfm, reg, reg_val);
			if (ret)
				return ret;
		}

		reg = SLAVE_SB_PGD_TX_CFGN(port);
		en = enable ? SLAVE_SB_PGD_PORT_ENABLE :
			      SLAVE_SB_PGD_PORT_DISABLE;
		if (port == SLAVE_SB_PGD_PORT_TX_SCO)
			reg_val = enable ? en | SLAVE_SB_PGD_PORT_WM_L1 : en;
		else
			reg_val = enable ? en | SLAVE_SB_PGD_PORT_WM_LB : en;
		ret = btfm_slim_write(btfm, reg, reg_val);
		if (ret)
			return ret;

		/* Wait for the slave to apply the port configuration. */
		ret = btfm_slim_read(btfm, reg);
		if (ret < 0)
			return ret;
	}

	dev_dbg(btfm->dev, "port %u %s %s\n", port,
		rx ? "RX" : "TX", enable ? "enabled" : "disabled");
	return 0;
}

static int btfm_slim_get_logical_addr(struct slim_device *sdev)
{
	unsigned long timeout = jiffies +
				msecs_to_jiffies(BTFM_SLIM_LADDR_TIMEOUT_MS);
	int ret;

	sdev->is_laddr_valid = false;

	do {
		ret = slim_get_logical_addr(sdev);
		if (!ret)
			return 0;
		usleep_range(1000, 1100);
	} while (time_before(jiffies, timeout));

	return ret;
}

static int btfm_slim_hw_init(struct btfm_slim *btfm)
{
	int ret;

	if (btfm->enabled)
		return 0;

	mutex_lock(&btfm->io_lock);

	if (!btfm->pgd_laddr_valid) {
		ret = btfm_slim_get_logical_addr(btfm->pgd);
		if (ret) {
			dev_err(btfm->dev,
				"failed to get PGD logical address: %d\n", ret);
			/* Keep the bus device bound until the chip is up. */
			btfm->pgd->is_laddr_valid = true;
			goto out;
		}
		btfm->pgd_laddr_valid = true;
	}

	if (!btfm->ifd->is_laddr_valid) {
		ret = btfm_slim_get_logical_addr(btfm->ifd);
		if (ret) {
			dev_err(btfm->dev,
				"failed to get IFD logical address: %d\n", ret);
			goto out;
		}
	}

	dev_dbg(btfm->dev, "laddr PGD 0x%x IFD 0x%x\n",
		btfm->pgd->laddr, btfm->ifd->laddr);

	ret = btfm_slim_read(btfm, SLAVE_SB_SLAVE_HW_REV_MSB);
	if (ret < 0)
		goto out;
	dev_dbg(btfm->dev, "WCN3990 HW revision major 0x%x\n", ret >> 4);

	ret = btfm_slim_read(btfm, SLAVE_SB_SLAVE_HW_REV_LSB);
	if (ret < 0)
		goto out;
	dev_dbg(btfm->dev, "WCN3990 HW revision minor 0x%x\n", ret & 0xf);

	btfm->enabled = true;
	ret = 0;

out:
	mutex_unlock(&btfm->io_lock);
	return ret;
}

static int btfm_slim_enable_channel(struct btfm_slim *btfm,
				    struct btfm_slim_ch *ch, bool rx,
				    unsigned int rate)
{
	struct slim_stream_config cfg = {};
	struct slim_stream_runtime *rt;
	unsigned int channel = ch->ch;
	int ret;

	if (rx ? btfm->rx_stream : btfm->tx_stream)
		return 0;

	rt = slim_stream_allocate(btfm->pgd, "BTFM_SLIM");
	if (IS_ERR(rt))
		return PTR_ERR(rt);

	cfg.rate = rate;
	cfg.bps = btfm->bits_per_sample;
	cfg.direction = rx ? SNDRV_PCM_STREAM_PLAYBACK :
			     SNDRV_PCM_STREAM_CAPTURE;
	cfg.ch_count = 1;
	cfg.chs = &channel;
	cfg.port_mask = BIT(ch->port);

	ret = btfm_slim_port_enable(btfm, ch->port, rx, true);
	if (ret)
		goto err_free;

	ret = slim_stream_prepare(rt, &cfg);
	if (ret)
		goto err_disable_port;

	ret = slim_stream_enable(rt);
	if (ret)
		goto err_unprepare;

	if (rx)
		btfm->rx_stream = rt;
	else
		btfm->tx_stream = rt;

	return 0;

err_unprepare:
	slim_stream_unprepare(rt);
err_disable_port:
	btfm_slim_port_enable(btfm, ch->port, rx, false);
err_free:
	slim_stream_free(rt);
	return ret;
}

static void btfm_slim_disable_channel(struct btfm_slim *btfm,
				      struct btfm_slim_ch *ch, bool rx)
{
	struct slim_stream_runtime *rt = rx ? btfm->rx_stream : btfm->tx_stream;

	if (!rt)
		return;

	slim_stream_disable(rt);
	slim_stream_unprepare(rt);
	slim_stream_free(rt);
	btfm_slim_port_enable(btfm, ch->port, rx, false);

	if (rx)
		btfm->rx_stream = NULL;
	else
		btfm->tx_stream = NULL;
}

static int btfm_slim_dai_startup(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);

	return btfm_slim_hw_init(btfm);
}

static void btfm_slim_dai_shutdown(struct snd_pcm_substream *substream,
				   struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);

	switch (dai->id) {
	case BTFM_BT_SCO_A2DP_SLIM_RX:
		btfm_slim_disable_channel(btfm, &btfm->rx_ch, true);
		break;
	case BTFM_BT_SCO_SLIM_TX:
		btfm_slim_disable_channel(btfm, &btfm->tx_ch, false);
		break;
	default:
		dev_err(dai->dev, "invalid DAI id %d\n", dai->id);
		break;
	}
}

static int btfm_slim_dai_hw_params(struct snd_pcm_substream *substream,
				   struct snd_pcm_hw_params *params,
				   struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);
	int ret;

	btfm->bits_per_sample = params_width(params);
	btfm->sample_rate = params_rate(params);

	ret = btfm_slim_hw_init(btfm);
	if (ret)
		return ret;

	switch (dai->id) {
	case BTFM_BT_SCO_A2DP_SLIM_RX:
		return btfm_slim_enable_channel(btfm, &btfm->rx_ch, true,
						btfm->sample_rate);
	case BTFM_BT_SCO_SLIM_TX:
		return btfm_slim_enable_channel(btfm, &btfm->tx_ch, false,
						btfm->sample_rate);
	default:
		return -EINVAL;
	}
}

static int btfm_slim_dai_prepare(struct snd_pcm_substream *substream,
				 struct snd_soc_dai *dai)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = btfm->sample_rate;

	switch (dai->id) {
	case BTFM_BT_SCO_A2DP_SLIM_RX:
		return btfm_slim_enable_channel(btfm, &btfm->rx_ch, true,
						rate);
	case BTFM_BT_SCO_SLIM_TX:
		return btfm_slim_enable_channel(btfm, &btfm->tx_ch, false,
						rate);
	default:
		dev_err(dai->dev, "invalid DAI id %d\n", dai->id);
		return -EINVAL;
	}
}

static int btfm_slim_dai_set_channel_map(struct snd_soc_dai *dai,
					 unsigned int tx_num,
					 const unsigned int *tx_slot,
					 unsigned int rx_num,
					 const unsigned int *rx_slot)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);

	if (tx_num && tx_slot)
		btfm->tx_ch.ch = tx_slot[0];
	if (rx_num && rx_slot)
		btfm->rx_ch.ch = rx_slot[0];

	return 0;
}

static int btfm_slim_dai_get_channel_map(const struct snd_soc_dai *dai,
					 unsigned int *tx_num,
					 unsigned int *tx_slot,
					 unsigned int *rx_num,
					 unsigned int *rx_slot)
{
	struct btfm_slim *btfm = snd_soc_component_get_drvdata(dai->component);

	switch (dai->id) {
	case BTFM_BT_SCO_A2DP_SLIM_RX:
		if (!rx_num || !rx_slot)
			return -EINVAL;
		*rx_num = 1;
		rx_slot[0] = btfm->rx_ch.ch;
		if (tx_num)
			*tx_num = 0;
		if (tx_slot)
			tx_slot[0] = 0;
		return 0;
	case BTFM_BT_SCO_SLIM_TX:
		if (!tx_num || !tx_slot)
			return -EINVAL;
		*tx_num = 1;
		tx_slot[0] = btfm->tx_ch.ch;
		if (rx_num)
			*rx_num = 0;
		if (rx_slot)
			rx_slot[0] = 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops btfm_slim_dai_ops = {
	.startup		= btfm_slim_dai_startup,
	.shutdown		= btfm_slim_dai_shutdown,
	.hw_params		= btfm_slim_dai_hw_params,
	.prepare		= btfm_slim_dai_prepare,
	.set_channel_map	= btfm_slim_dai_set_channel_map,
	.get_channel_map	= btfm_slim_dai_get_channel_map,
};

static struct snd_soc_dai_driver btfm_slim_dais[] = {
	{
		.name = "btfm_bt_sco_a2dp_slim_rx",
		.id = BTFM_BT_SCO_A2DP_SLIM_RX,
		.playback = {
			.stream_name = "SCO A2DP RX Playback",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
				 SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000 |
				 SNDRV_PCM_RATE_192000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &btfm_slim_dai_ops,
	},
	{
		.name = "btfm_bt_sco_slim_tx",
		.id = BTFM_BT_SCO_SLIM_TX,
		.capture = {
			.stream_name = "SCO TX Capture",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
				 SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000 |
				 SNDRV_PCM_RATE_192000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.rate_min = 8000,
			.rate_max = 192000,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &btfm_slim_dai_ops,
	},
};

static const struct snd_soc_component_driver btfm_slim_component = {
	.name = "btfmslim_slave",
};

static int btfm_slim_register_component(struct btfm_slim *btfm)
{
	int ret;

	if (btfm->component_registered)
		return 0;

	ret = snd_soc_register_component(btfm->dev, &btfm_slim_component,
					 btfm_slim_dais,
					 ARRAY_SIZE(btfm_slim_dais));
	if (ret) {
		dev_err(btfm->dev, "failed to register ASoC component: %d\n",
			ret);
		return ret;
	}

	btfm->component_registered = true;
	return 0;
}

static void btfm_slim_unregister_component(struct btfm_slim *btfm)
{
	if (!btfm->component_registered)
		return;

	snd_soc_unregister_component(btfm->dev);
	btfm->component_registered = false;
}

static int btfm_slim_status(struct slim_device *sdev,
			    enum slim_device_status status)
{
	struct btfm_slim *btfm = dev_get_drvdata(&sdev->dev);

	switch (status) {
	case SLIM_DEVICE_STATUS_UP:
		return btfm_slim_register_component(btfm);
	case SLIM_DEVICE_STATUS_DOWN:
		btfm->pgd_laddr_valid = false;
		btfm->ifd->is_laddr_valid = false;
		btfm_slim_unregister_component(btfm);
		return 0;
	default:
		return 0;
	}
}

static void btfm_slim_put_ifd(void *data)
{
	struct slim_device *ifd = data;

	put_device(&ifd->dev);
}

static int btfm_slim_probe(struct slim_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct device_node *ifd_np;
	struct btfm_slim *btfm;
	int ret;

	btfm = devm_kzalloc(dev, sizeof(*btfm), GFP_KERNEL);
	if (!btfm)
		return -ENOMEM;

	ifd_np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!ifd_np) {
		dev_err(dev, "missing slim-ifc-dev phandle\n");
		return -EINVAL;
	}

	btfm->ifd = of_slim_get_device(sdev->ctrl, ifd_np);
	of_node_put(ifd_np);
	if (!btfm->ifd)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(dev, btfm_slim_put_ifd, btfm->ifd);
	if (ret)
		return ret;

	btfm->dev = dev;
	btfm->pgd = sdev;
	btfm->rx_ch.port = SLAVE_SB_PGD_PORT_RX_SCO;
	btfm->rx_ch.ch = BTFM_SLIM_RX_SCO_CHANNEL;
	btfm->tx_ch.port = SLAVE_SB_PGD_PORT_TX_SCO;
	btfm->tx_ch.ch = BTFM_SLIM_TX_SCO_CHANNEL;
	mutex_init(&btfm->io_lock);
	mutex_init(&btfm->xfer_lock);

	/*
	 * The controller queries the logical address right after probe, but the
	 * Bluetooth chip may not be powered yet. Keep the device bound and
	 * resolve the address on the first audio stream instead.
	 */
	sdev->is_laddr_valid = true;
	dev_set_drvdata(dev, btfm);
	dev_dbg(dev, "BTFM SLIMbus codec probed\n");

	return 0;
}

static void btfm_slim_remove(struct slim_device *sdev)
{
	struct btfm_slim *btfm = dev_get_drvdata(&sdev->dev);

	btfm_slim_unregister_component(btfm);
}

static const struct slim_device_id btfm_slim_id[] = {
	{
		.manf_id = BTFM_SLIM_MANF_ID_QCOM,
		.prod_code = BTFM_SLIM_PROD_CODE_WCN3990,
		.dev_index = BTFM_SLIM_DEV_INDEX,
		.instance = BTFM_SLIM_DEV_INSTANCE,
	},
	{}
};
MODULE_DEVICE_TABLE(slim, btfm_slim_id);

static struct slim_driver btfm_slim_driver = {
	.driver = {
		.name = "btfmslim-driver",
	},
	.probe = btfm_slim_probe,
	.remove = btfm_slim_remove,
	.device_status = btfm_slim_status,
	.id_table = btfm_slim_id,
};

module_slim_driver(btfm_slim_driver);

MODULE_DESCRIPTION("Qualcomm BTFM SLIMbus codec");
MODULE_LICENSE("GPL");
