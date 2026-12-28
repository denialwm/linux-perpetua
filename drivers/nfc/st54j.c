// SPDX-License-Identifier: GPL-2.0-only
/*
 * NFC controller of the ST54J (ST21NFCD core), on I2C.
 *
 * Unlike the ST21NFCB/C handled by st-nci, this controller exchanges plain
 * NCI 2.0 packets on I2C, without the NDLC link layer: the host writes a
 * packet in one transfer, and when the interrupt line is high it reads the
 * three-byte packet header, then the payload the header announces.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/nfc.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/skbuff.h>
#include <net/nfc/nci.h>
#include <net/nfc/nci_core.h>

#define ST54J_HDR_LEN		3
/* Read back while the controller has nothing to send. */
#define ST54J_IDLE		0x7e
/* ST's proprietary NFC_MODE_SET: on, or off. */
#define ST54J_OID_NFC_MODE	0x02
#define ST54J_NFC_MODE_PARAM	0x02
#define ST54J_NFC_MODE_ON	0x01
#define ST54J_RESET_TIMEOUT_MS	1000
/* NCI 2.0 configuration parameter */
#define ST54J_NFCC_CONFIG_CONTROL	0x85

/* Three tries, then three more after each half-second pause: about 2 s. */
#define ST54J_WRITE_TRIES	12

#define ST54J_PROTOCOLS		(NFC_PROTO_JEWEL_MASK | \
				 NFC_PROTO_MIFARE_MASK | \
				 NFC_PROTO_FELICA_MASK | \
				 NFC_PROTO_ISO14443_MASK | \
				 NFC_PROTO_ISO14443_B_MASK | \
				 NFC_PROTO_ISO15693_MASK | \
				 NFC_PROTO_NFC_DEP_MASK)

struct st54j {
	struct i2c_client *client;
	struct nci_dev *ndev;
	struct gpio_desc *reset;
	struct clk *clk;
	bool clk_on;
	/* NFC_MODE_SET(on) restarts the controller: its CORE_RESET_NTF */
	struct completion mode_reset;
	bool await_mode_reset;
	/* Out of reset, with its interrupt enabled */
	bool powered;
};

static int st54j_open(struct nci_dev *ndev)
{
	struct st54j *st = nci_get_drvdata(ndev);
	int ret;

	/* The reference clock must run before the controller leaves reset. */
	if (st->clk && !st->clk_on) {
		ret = clk_prepare_enable(st->clk);
		if (ret)
			return ret;
		st->clk_on = true;
	}

	/*
	 * Restart the controller; its boot notification is not wanted yet.
	 * A second pulse takes it out of quick boot, as the stock driver does.
	 */
	gpiod_set_value_cansleep(st->reset, 0);
	msleep(20);
	gpiod_set_value_cansleep(st->reset, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(st->reset, 0);
	msleep(20);
	gpiod_set_value_cansleep(st->reset, 1);
	enable_irq(st->client->irq);
	st->powered = true;
	msleep(20);

	return 0;
}

static int st54j_close(struct nci_dev *ndev)
{
	struct st54j *st = nci_get_drvdata(ndev);

	st->powered = false;
	disable_irq(st->client->irq);
	gpiod_set_value_cansleep(st->reset, 0);

	if (st->clk_on) {
		clk_disable_unprepare(st->clk);
		st->clk_on = false;
	}

	return 0;
}

static int st54j_send(struct nci_dev *ndev, struct sk_buff *skb)
{
	struct st54j *st = nci_get_drvdata(ndev);
	int ret, i;

	/*
	 * A sleeping controller refuses the first transfers. ST's HAL tries
	 * three times 4 ms apart, then again every half second.
	 */
	for (i = 0; i < ST54J_WRITE_TRIES; i++) {
		if (i)
			msleep(i % 3 ? 4 : 500);
		ret = i2c_master_send(st->client, skb->data, skb->len);
		if (ret == skb->len)
			break;
		if (ret >= 0)
			ret = -EREMOTEIO;
	}
	if (ret < 0) {
		dev_err(&st->client->dev, "write failed: %d\n", ret);
		return ret;
	}

	consume_skb(skb);
	return 0;
}

/*
 * Out of reset the controller sleeps after a few seconds of idleness and then
 * stops acknowledging its address until it is reset again. ST's HAL switches
 * it on with NFC_MODE_SET once CORE_INIT is done; the controller answers, then
 * restarts in that mode with a new CORE_RESET_NTF and wants CORE_INIT again.
 */
static int st54j_post_setup(struct nci_dev *ndev)
{
	struct st54j *st = nci_get_drvdata(ndev);
	static const u8 mode_on[] = { ST54J_NFC_MODE_PARAM, ST54J_NFC_MODE_ON };
	/* NCI 2.0 CORE_INIT: no feature enables. */
	static const u8 core_init[] = { 0, 0 };
	/* CORE_SET_CONFIG payloads: a count, then id, length, value. */
	static const u8 conf_prop[] = { 3, 0xa1, 1, 0x1e, 0xa2, 1, 0x19,
					0x80, 1, 0x01 };
	static const u8 nfcc_ctrl[] = { 1, ST54J_NFCC_CONFIG_CONTROL, 1, 0x01 };
	int ret;

	reinit_completion(&st->mode_reset);
	WRITE_ONCE(st->await_mode_reset, true);

	ret = nci_prop_cmd(ndev, ST54J_OID_NFC_MODE, sizeof(mode_on), mode_on);
	if (ret) {
		dev_err(&st->client->dev, "NFC_MODE_SET failed: %d\n", ret);
		goto out;
	}

	if (!wait_for_completion_timeout(&st->mode_reset,
				msecs_to_jiffies(ST54J_RESET_TIMEOUT_MS))) {
		dev_err(&st->client->dev, "no reset after NFC_MODE_SET\n");
		ret = -ETIMEDOUT;
		goto out;
	}

	ret = nci_core_cmd(ndev, NCI_OP_CORE_INIT_CMD, sizeof(core_init),
			   core_init);
	if (ret) {
		dev_err(&st->client->dev, "CORE_INIT after reset failed: %d\n",
			ret);
		goto out;
	}

	/* ST's configuration block, as stock's libnfc-hal-st.conf sends it. */
	ret = nci_core_cmd(ndev, NCI_OP_CORE_SET_CONFIG_CMD, sizeof(conf_prop),
			   conf_prop);
	if (ret) {
		dev_err(&st->client->dev, "CORE_CONF_PROP failed: %d\n", ret);
		goto out;
	}

	/*
	 * Let the controller manage its RF configuration, as stock's
	 * libnfc-nci.conf does. Without it the controller runs its polling
	 * loop but never reports a tag.
	 */
	ret = nci_core_cmd(ndev, NCI_OP_CORE_SET_CONFIG_CMD, sizeof(nfcc_ctrl),
			   nfcc_ctrl);
	if (ret)
		dev_err(&st->client->dev, "NFCC_CONFIG_CONTROL failed: %d\n",
			ret);

out:
	WRITE_ONCE(st->await_mode_reset, false);
	return ret;
}

static int st54j_nfc_mode_rsp(struct nci_dev *ndev, struct sk_buff *skb)
{
	nci_req_complete(ndev, skb->len ? skb->data[0] : NCI_STATUS_SYNTAX_ERROR);
	return 0;
}

/*
 * ST54J/ST54L firmware with factory RF logging enabled in NVM emits
 * proprietary trace notifications on opcode 0xf02 (same OID as
 * NFC_MODE_SET) on every RF poll and transaction. Accept them silently so
 * the NCI core does not log "unsupported ntf opcode 0xf02" on every frame.
 */
static int st54j_prop_ntf(struct nci_dev *ndev, struct sk_buff *skb)
{
	return 0;
}

static const struct nci_driver_ops st54j_prop_ops[] = {
	{
		.opcode = nci_opcode_pack(NCI_GID_PROPRIETARY,
					  ST54J_OID_NFC_MODE),
		.rsp = st54j_nfc_mode_rsp,
		.ntf = st54j_prop_ntf,
	},
};

static const struct nci_ops st54j_nci_ops = {
	.open = st54j_open,
	.close = st54j_close,
	.send = st54j_send,
	.post_setup = st54j_post_setup,
	.prop_ops = st54j_prop_ops,
	.n_prop_ops = ARRAY_SIZE(st54j_prop_ops),
};

static int st54j_read(struct i2c_client *client, u8 *buf, int len)
{
	static const u8 delay_ms[] = { 2, 3, 5 };
	int ret, i;

	for (i = 0; ; i++) {
		ret = i2c_master_recv(client, buf, len);
		if (ret == len)
			return 0;
		if (i == ARRAY_SIZE(delay_ms))
			return ret < 0 ? ret : -EREMOTEIO;
		msleep(delay_ms[i]);
	}
}

static irqreturn_t st54j_irq(int irq, void *data)
{
	struct st54j *st = data;
	struct i2c_client *client = st->client;
	u8 hdr[ST54J_HDR_LEN];
	struct sk_buff *skb;
	int idle, ret;

	ret = st54j_read(client, hdr, sizeof(hdr));
	if (ret)
		goto err;

	/* Idle bytes can come before the packet: drop them, read the rest. */
	for (idle = 0; idle < ST54J_HDR_LEN && hdr[idle] == ST54J_IDLE; idle++)
		;
	if (idle == ST54J_HDR_LEN)
		return IRQ_HANDLED;
	if (idle) {
		memmove(hdr, hdr + idle, ST54J_HDR_LEN - idle);
		ret = st54j_read(client, hdr + ST54J_HDR_LEN - idle, idle);
		if (ret)
			goto err;
	}

	skb = alloc_skb(ST54J_HDR_LEN + hdr[2], GFP_KERNEL);
	if (!skb)
		return IRQ_HANDLED;
	skb_put_data(skb, hdr, sizeof(hdr));

	if (hdr[2]) {
		ret = st54j_read(client, skb_put(skb, hdr[2]), hdr[2]);
		if (ret) {
			kfree_skb(skb);
			goto err;
		}
	}

	if (READ_ONCE(st->await_mode_reset) &&
	    nci_mt(hdr) == NCI_MT_NTF_PKT &&
	    nci_opcode(hdr) == NCI_OP_CORE_RESET_NTF)
		complete(&st->mode_reset);

	nci_recv_frame(st->ndev, skb);
	return IRQ_HANDLED;

err:
	dev_err(&client->dev, "read failed: %d\n", ret);
	return IRQ_HANDLED;
}

/*
 * The controller asks for its reference clock on CLKREQ. Where that line
 * reaches the clock buffer through the SoC's interrupt controller, as with
 * the Qualcomm PDC, it only gets there while an interrupt is requested on
 * it; nothing has to be done with the edges themselves.
 */
static irqreturn_t st54j_clkreq_irq(int irq, void *data)
{
	return IRQ_HANDLED;
}

static int st54j_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct st54j *st;
	int clkreq_irq;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	st = devm_kzalloc(dev, sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;
	st->client = client;
	init_completion(&st->mode_reset);

	st->clk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(st->clk))
		return dev_err_probe(dev, PTR_ERR(st->clk),
				     "unable to get reference clock\n");

	/* Held in reset until the NFC core opens the device. */
	st->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(st->reset))
		return dev_err_probe(dev, PTR_ERR(st->reset),
				     "no reset GPIO\n");

	clkreq_irq = fwnode_irq_get_byname(dev_fwnode(dev), "clkreq");
	if (clkreq_irq > 0) {
		ret = devm_request_irq(dev, clkreq_irq, st54j_clkreq_irq, 0,
				       "st54j-clkreq", st);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request CLKREQ IRQ\n");
	} else if (clkreq_irq == -EPROBE_DEFER) {
		return clkreq_irq;
	}

	st->ndev = nci_allocate_device(&st54j_nci_ops, ST54J_PROTOCOLS, 0, 0);
	if (!st->ndev)
		return -ENOMEM;
	nci_set_parent_dev(st->ndev, dev);
	nci_set_drvdata(st->ndev, st);
	i2c_set_clientdata(client, st);

	ret = devm_request_threaded_irq(dev, client->irq, NULL, st54j_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"st54j", st);
	if (ret)
		goto err_free;

	ret = nci_register_device(st->ndev);
	if (ret)
		goto err_free;

	return 0;

err_free:
	nci_free_device(st->ndev);
	return ret;
}

static void st54j_remove(struct i2c_client *client)
{
	struct st54j *st = i2c_get_clientdata(client);

	nci_unregister_device(st->ndev);
	nci_free_device(st->ndev);
}

/*
 * The controller can send a frame as the system goes down, and the I2C
 * controller may already be suspended when the interrupt thread reads it.
 * Hold the interrupt off across the suspend: an edge that comes meanwhile
 * is replayed when it is enabled again.
 */
static int st54j_suspend(struct device *dev)
{
	struct st54j *st = i2c_get_clientdata(to_i2c_client(dev));

	if (st->powered)
		disable_irq(st->client->irq);
	return 0;
}

static int st54j_resume(struct device *dev)
{
	struct st54j *st = i2c_get_clientdata(to_i2c_client(dev));

	if (st->powered)
		enable_irq(st->client->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(st54j_pm_ops, st54j_suspend, st54j_resume);

static const struct of_device_id st54j_of_match[] = {
	{ .compatible = "st,st54j-nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, st54j_of_match);

static const struct i2c_device_id st54j_id[] = {
	{ "st54j-nfc" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st54j_id);

static struct i2c_driver st54j_driver = {
	.driver = {
		.name = "st54j-nfc",
		.of_match_table = st54j_of_match,
		.pm = pm_sleep_ptr(&st54j_pm_ops),
	},
	.probe = st54j_probe,
	.remove = st54j_remove,
	.id_table = st54j_id,
};
module_i2c_driver(st54j_driver);

MODULE_DESCRIPTION("ST54J NFC controller on I2C");
MODULE_LICENSE("GPL");
