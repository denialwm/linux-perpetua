// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm ADSP Bluetooth co-processor GLINK control driver (bt_cp_ctrl)
 */

#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rpmsg.h>

#include "q6bt-cp.h"

#define Q6BT_CP_CMD_STREAM_CFG_V1	0x20001003
#define Q6BT_CP_CMD_STREAM_CFG_V2	0x20001007
#define Q6BT_CP_RSP_STREAM_CFG_V1	0x21002003
#define Q6BT_CP_RSP_STREAM_CFG_V2	0x21002007

#define Q6BT_CP_DIR_RX			1
#define Q6BT_CP_DIR_TX			2

#define Q6BT_CP_BIT_WIDTH_16		16
#define Q6BT_CP_COP_VER_1		1

#define Q6BT_CP_TIMEOUT_MS		1000

struct q6bt_cp_hdr {
	__le32 opcode;
	__le32 length;
} __packed;

struct q6bt_cp_cfg_v1 {
	struct q6bt_cp_hdr hdr;
	u8 stream_dir_id;
	__le32 sample_rate;
	u8 bit_width;
	u8 num_channels;
	u8 codec_id;
	u8 reserved0;
	u8 reserved1;
	u8 reserved2;
	u8 cop_ver;
} __packed;

struct q6bt_cp_cfg_v2 {
	struct q6bt_cp_hdr hdr;
	u8 stream_dir_id;
	__le32 sample_rate;
	u8 bit_width;
	u8 ch_mode;
	u8 direction;
	u8 enable;
	u8 codec_id;
	u8 reserved0;
	u8 reserved1;
	u8 cop_ver;
} __packed;

static_assert(sizeof(struct q6bt_cp_hdr) == 8);
static_assert(sizeof(struct q6bt_cp_cfg_v1) == 20);
static_assert(sizeof(struct q6bt_cp_cfg_v2) == 21);

struct q6bt_cp {
	struct rpmsg_device *rpdev;
	struct completion ack;
	u32 ack_opcode;
};

static DEFINE_MUTEX(q6bt_cp_lock);
static struct q6bt_cp *q6bt_cp_dev;

int q6bt_cp_prepare_stream(u8 stream_dir_id, u32 sample_rate,
			   u8 codec_id, bool use_v2)
{
	struct q6bt_cp *cp;
	unsigned long rem;
	int ret;

	if (stream_dir_id < Q6BT_CP_STREAM_SCO_TX ||
	    stream_dir_id > Q6BT_CP_STREAM_A2DP_TX)
		return -EINVAL;

	guard(mutex)(&q6bt_cp_lock);

	cp = q6bt_cp_dev;
	if (!cp)
		return -ENODEV;

	cp->ack_opcode = 0;
	reinit_completion(&cp->ack);

	if (use_v2) {
		struct q6bt_cp_cfg_v2 msg = {
			.hdr = {
				.opcode = cpu_to_le32(Q6BT_CP_CMD_STREAM_CFG_V2),
				.length = cpu_to_le32(sizeof(msg) - sizeof(msg.hdr)),
			},
			.stream_dir_id = stream_dir_id,
			.sample_rate = cpu_to_le32(sample_rate),
			.bit_width = Q6BT_CP_BIT_WIDTH_16,
			.ch_mode = 2,
			.direction = (stream_dir_id == Q6BT_CP_STREAM_SCO_RX ||
				      stream_dir_id == Q6BT_CP_STREAM_A2DP_RX) ?
				     Q6BT_CP_DIR_RX : Q6BT_CP_DIR_TX,
			.enable = 1,
			.codec_id = codec_id,
			.reserved0 = 0x05,
			.reserved1 = 0x01,
			.cop_ver = Q6BT_CP_COP_VER_1,
		};

		ret = rpmsg_send(cp->rpdev->ept, &msg, sizeof(msg));
	} else {
		struct q6bt_cp_cfg_v1 msg = {
			.hdr = {
				.opcode = cpu_to_le32(Q6BT_CP_CMD_STREAM_CFG_V1),
				.length = cpu_to_le32(sizeof(msg) - sizeof(msg.hdr)),
			},
			.stream_dir_id = stream_dir_id,
			.sample_rate = cpu_to_le32(sample_rate),
			.bit_width = Q6BT_CP_BIT_WIDTH_16,
			.num_channels = 1,
			.codec_id = codec_id,
			.reserved0 = 0x05,
			.reserved1 = 0x01,
			.reserved2 = 0x01,
			.cop_ver = Q6BT_CP_COP_VER_1,
		};

		ret = rpmsg_send(cp->rpdev->ept, &msg, sizeof(msg));
	}

	if (ret) {
		dev_err(&cp->rpdev->dev, "failed to send stream cfg: %d\n", ret);
		return ret;
	}

	rem = wait_for_completion_timeout(&cp->ack,
					  msecs_to_jiffies(Q6BT_CP_TIMEOUT_MS));
	if (!rem) {
		dev_err(&cp->rpdev->dev,
			"timed out waiting for bt_cp_ctrl ack (dir=%u rate=%u codec=%u)\n",
			stream_dir_id, sample_rate, codec_id);
		return -ETIMEDOUT;
	}

	if (cp->ack_opcode != Q6BT_CP_RSP_STREAM_CFG_V1 &&
	    cp->ack_opcode != Q6BT_CP_RSP_STREAM_CFG_V2) {
		dev_err(&cp->rpdev->dev, "unexpected bt_cp_ctrl ack opcode 0x%08x\n",
			cp->ack_opcode);
		return -EIO;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(q6bt_cp_prepare_stream);

static int q6bt_cp_callback(struct rpmsg_device *rpdev, void *data, int len,
			    void *priv, u32 addr)
{
	struct q6bt_cp *cp = dev_get_drvdata(&rpdev->dev);
	const struct q6bt_cp_hdr *hdr = data;
	u32 opcode;

	if (len < sizeof(*hdr)) {
		dev_dbg(&rpdev->dev, "ignoring short message (%d bytes)\n", len);
		return 0;
	}

	opcode = le32_to_cpu(hdr->opcode);
	if (opcode == Q6BT_CP_RSP_STREAM_CFG_V1 ||
	    opcode == Q6BT_CP_RSP_STREAM_CFG_V2) {
		cp->ack_opcode = opcode;
		complete(&cp->ack);
		return 0;
	}

	dev_dbg(&rpdev->dev, "unhandled bt_cp_ctrl opcode 0x%08x (len=%d)\n",
		opcode, len);
	return 0;
}

static int q6bt_cp_probe(struct rpmsg_device *rpdev)
{
	struct q6bt_cp *cp;

	cp = devm_kzalloc(&rpdev->dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;

	cp->rpdev = rpdev;
	init_completion(&cp->ack);
	dev_set_drvdata(&rpdev->dev, cp);

	guard(mutex)(&q6bt_cp_lock);
	q6bt_cp_dev = cp;

	return 0;
}

static void q6bt_cp_remove(struct rpmsg_device *rpdev)
{
	struct q6bt_cp *cp = dev_get_drvdata(&rpdev->dev);

	guard(mutex)(&q6bt_cp_lock);
	if (q6bt_cp_dev == cp)
		q6bt_cp_dev = NULL;
}

static const struct rpmsg_device_id q6bt_cp_id_table[] = {
	{ .name = "bt_cp_ctrl" },
	{ },
};
MODULE_DEVICE_TABLE(rpmsg, q6bt_cp_id_table);

static struct rpmsg_driver q6bt_cp_driver = {
	.probe = q6bt_cp_probe,
	.remove = q6bt_cp_remove,
	.callback = q6bt_cp_callback,
	.id_table = q6bt_cp_id_table,
	.drv = {
		.name = "q6bt-cp",
	},
};
module_rpmsg_driver(q6bt_cp_driver);

MODULE_DESCRIPTION("Qualcomm QDSP6 Bluetooth co-processor GLINK control driver");
MODULE_LICENSE("GPL");
