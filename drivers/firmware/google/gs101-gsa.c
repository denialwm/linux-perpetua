// SPDX-License-Identifier: GPL-2.0-only
/*
 * The gs101 Google Security Anchor (GSA), a security core that
 * authenticates and starts the firmware of other subsystems. The
 * application processor sends it one request at a time over a mailbox and
 * waits for the reply.
 *
 * Only the requests for the Always-on Compute (AoC) subsystem are here.
 */

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/firmware/google/gs101-gsa.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox/exynos-message.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/string.h>

/* Requests */
#define GSA_CMD_LOAD_AOC_FW_IMG		90
#define GSA_CMD_AOC_CMD			91
#define GSA_CMD_UNLOAD_AOC_FW_IMG	92

/* A reply carries its request's command with this bit set. */
#define GSA_CMD_RSP			BIT(31)

/* Request: command, argument count, arguments. */
#define GSA_REQ_HDR_WORDS		2
/* Reply: command, error, argument count, arguments. */
#define GSA_RSP_CMD			0
#define GSA_RSP_ERR			1
#define GSA_RSP_ARGC			2
#define GSA_RSP_ARGS			3

/* Errors in a reply, as the GSA's ROM and firmware define them */
#define GSA_ERR_OK			0
#define GSA_ERR_INVALID_ARGS		1
#define GSA_ERR_AUTH_FAILED		2
#define GSA_ERR_BUSY			3
#define GSA_ERR_ALREADY_RUNNING		4
#define GSA_ERR_OUT_OF_RESOURCES	5
#define GSA_ERR_BAD_HANDLE		6
#define GSA_ERR_TIMED_OUT		130

/* Authenticating an image takes the longest. */
#define GSA_TIMEOUT_MS			10000

/**
 * struct gs101_gsa - the GSA's driver data.
 * @dev:	the GSA's device.
 * @cl:		the mailbox client.
 * @chan:	the mailbox channel.
 * @lock:	one request at a time.
 * @done:	completed by the reply.
 * @rsp:	the reply.
 */
struct gs101_gsa {
	struct device *dev;
	struct mbox_client cl;
	struct mbox_chan *chan;
	struct mutex lock; /* one request at a time */
	struct completion done;
	u32 rsp[EXYNOS_MBOX_MSG_WORDS];
};

static void gs101_gsa_rx(struct mbox_client *cl, void *msg)
{
	struct gs101_gsa *gsa = container_of(cl, struct gs101_gsa, cl);

	memcpy(gsa->rsp, msg, sizeof(gsa->rsp));
	complete(&gsa->done);
}

static int gs101_gsa_errno(struct gs101_gsa *gsa, u32 cmd, u32 err)
{
	if (err == GSA_ERR_OK)
		return 0;

	dev_err(gsa->dev, "request %u failed: error %u\n", cmd, err);

	switch (err) {
	case GSA_ERR_INVALID_ARGS:
	case GSA_ERR_BAD_HANDLE:
		return -EINVAL;
	case GSA_ERR_AUTH_FAILED:
		return -EACCES;
	case GSA_ERR_BUSY:
		return -EBUSY;
	case GSA_ERR_ALREADY_RUNNING:
		return -EEXIST;
	case GSA_ERR_OUT_OF_RESOURCES:
		return -ENOMEM;
	case GSA_ERR_TIMED_OUT:
		return -ETIMEDOUT;
	default:
		return -EIO;
	}
}

/*
 * Send @cmd with @argc arguments and wait for the reply, whose first
 * @rsp_max arguments go to @rsp. Returns how many arguments the reply had,
 * or an error.
 */
static int gs101_gsa_send(struct gs101_gsa *gsa, u32 cmd, const u32 *args,
			  unsigned int argc, u32 *rsp, unsigned int rsp_max)
{
	u32 words[EXYNOS_MBOX_MSG_WORDS];
	struct exynos_mbox_data_msg msg = {
		.words = words,
		.count = GSA_REQ_HDR_WORDS + argc,
	};
	unsigned int rsp_argc;
	int ret;

	if (msg.count > EXYNOS_MBOX_MSG_WORDS)
		return -EINVAL;

	words[0] = cmd;
	words[1] = argc;
	memcpy(&words[GSA_REQ_HDR_WORDS], args, argc * sizeof(*args));

	mutex_lock(&gsa->lock);
	reinit_completion(&gsa->done);

	ret = mbox_send_message(gsa->chan, &msg);
	if (ret < 0)
		goto out;

	if (!wait_for_completion_timeout(&gsa->done,
					 msecs_to_jiffies(GSA_TIMEOUT_MS))) {
		dev_err(gsa->dev, "request %u: no reply\n", cmd);
		ret = -ETIMEDOUT;
		mbox_client_txdone(gsa->chan, ret);
		goto out;
	}
	mbox_client_txdone(gsa->chan, 0);

	if (gsa->rsp[GSA_RSP_CMD] != (cmd | GSA_CMD_RSP)) {
		dev_err(gsa->dev, "request %u: reply to %#x\n", cmd,
			gsa->rsp[GSA_RSP_CMD]);
		ret = -EIO;
		goto out;
	}

	ret = gs101_gsa_errno(gsa, cmd, gsa->rsp[GSA_RSP_ERR]);
	if (ret)
		goto out;

	rsp_argc = gsa->rsp[GSA_RSP_ARGC];
	if (rsp_argc > EXYNOS_MBOX_MSG_WORDS - GSA_RSP_ARGS) {
		ret = -EIO;
		goto out;
	}
	memcpy(rsp, &gsa->rsp[GSA_RSP_ARGS],
	       min(rsp_argc, rsp_max) * sizeof(*rsp));
	ret = rsp_argc;
out:
	mutex_unlock(&gsa->lock);
	return ret;
}

/**
 * gs101_gsa_aoc_load() - have the GSA authenticate and load an AoC image.
 * @gsa:	the GSA.
 * @header:	the image's signed header.
 * @header_len:	its length.
 * @body:	where the image's body is, in the AoC's carveout.
 *
 * The GSA keeps a loaded image until gs101_gsa_aoc_unload().
 *
 * Return: 0, or an error.
 */
int gs101_gsa_aoc_load(struct gs101_gsa *gsa, const void *header,
		       size_t header_len, phys_addr_t body)
{
	dma_addr_t hdr_dma;
	void *hdr;
	u32 args[4];
	int ret;

	hdr = dma_alloc_coherent(gsa->dev, header_len, &hdr_dma, GFP_KERNEL);
	if (!hdr)
		return -ENOMEM;
	memcpy(hdr, header, header_len);

	args[0] = lower_32_bits(hdr_dma);
	args[1] = upper_32_bits(hdr_dma);
	args[2] = lower_32_bits(body);
	args[3] = upper_32_bits(body);

	ret = gs101_gsa_send(gsa, GSA_CMD_LOAD_AOC_FW_IMG, args,
			     ARRAY_SIZE(args), NULL, 0);

	dma_free_coherent(gsa->dev, header_len, hdr, hdr_dma);
	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(gs101_gsa_aoc_load);

/**
 * gs101_gsa_aoc_unload() - have the GSA drop the AoC image it loaded.
 * @gsa:	the GSA.
 *
 * Return: 0, or an error.
 */
int gs101_gsa_aoc_unload(struct gs101_gsa *gsa)
{
	int ret = gs101_gsa_send(gsa, GSA_CMD_UNLOAD_AOC_FW_IMG, NULL, 0,
				 NULL, 0);

	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(gs101_gsa_aoc_unload);

/**
 * gs101_gsa_aoc_cmd() - have the GSA act on the AoC.
 * @gsa:	the GSA.
 * @cmd:	what to do.
 * @reply:	if not NULL, the GSA's answer: for %GS101_GSA_AOC_GET_STATE,
 *		the AoC's state.
 *
 * Return: 0, or an error.
 */
int gs101_gsa_aoc_cmd(struct gs101_gsa *gsa, enum gs101_gsa_aoc_cmd cmd,
		      u32 *reply)
{
	u32 arg = cmd, rsp = 0;
	int ret;

	ret = gs101_gsa_send(gsa, GSA_CMD_AOC_CMD, &arg, 1, &rsp, 1);
	if (ret < 0)
		return ret;

	if (reply)
		*reply = rsp;
	return 0;
}
EXPORT_SYMBOL_GPL(gs101_gsa_aoc_cmd);

static void gs101_gsa_put_device(void *data)
{
	put_device(data);
}

/**
 * devm_gs101_gsa_get_by_phandle() - the GSA that a device's property names.
 * @dev:	the client device.
 * @prop:	the name of the property holding the GSA's phandle.
 *
 * Return: the GSA, ERR_PTR(-EPROBE_DEFER) while it has not probed, or
 * another error.
 */
struct gs101_gsa *devm_gs101_gsa_get_by_phandle(struct device *dev,
						const char *prop)
{
	struct platform_device *pdev;
	struct device_node *np;
	struct gs101_gsa *gsa;
	int ret;

	np = of_parse_phandle(dev->of_node, prop, 0);
	if (!np)
		return ERR_PTR(-ENODEV);

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	ret = devm_add_action_or_reset(dev, gs101_gsa_put_device, &pdev->dev);
	if (ret)
		return ERR_PTR(ret);

	gsa = platform_get_drvdata(pdev);
	if (!gsa)
		return ERR_PTR(-EPROBE_DEFER);

	return gsa;
}
EXPORT_SYMBOL_GPL(devm_gs101_gsa_get_by_phandle);

static int gs101_gsa_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_gsa *gsa;

	gsa = devm_kzalloc(dev, sizeof(*gsa), GFP_KERNEL);
	if (!gsa)
		return -ENOMEM;

	gsa->dev = dev;
	mutex_init(&gsa->lock);
	init_completion(&gsa->done);

	gsa->cl.dev = dev;
	gsa->cl.rx_callback = gs101_gsa_rx;
	gsa->cl.knows_txdone = true;

	gsa->chan = mbox_request_channel(&gsa->cl, 0);
	if (IS_ERR(gsa->chan))
		return dev_err_probe(dev, PTR_ERR(gsa->chan),
				     "Failed to get the mailbox\n");

	platform_set_drvdata(pdev, gsa);
	return 0;
}

static void gs101_gsa_remove(struct platform_device *pdev)
{
	struct gs101_gsa *gsa = platform_get_drvdata(pdev);

	mbox_free_channel(gsa->chan);
}

static const struct of_device_id gs101_gsa_match[] = {
	{ .compatible = "google,gs101-gsa" },
	{}
};
MODULE_DEVICE_TABLE(of, gs101_gsa_match);

static struct platform_driver gs101_gsa_driver = {
	.probe = gs101_gsa_probe,
	.remove = gs101_gsa_remove,
	.driver = {
		.name = "gs101-gsa",
		.of_match_table = gs101_gsa_match,
	},
};
module_platform_driver(gs101_gsa_driver);

MODULE_DESCRIPTION("gs101 Google Security Anchor (GSA) client");
MODULE_LICENSE("GPL");
