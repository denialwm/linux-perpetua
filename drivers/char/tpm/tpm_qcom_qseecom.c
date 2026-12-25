// SPDX-License-Identifier: GPL-2.0-only
/*
 * Client driver for Qualcomm QSEECOM firmware TPM 2.0 (qcom.tz.tpm).
 *
 * Interfaces with the qcom.tz.tpm trusted application over QSEECOM and its
 * Command Response Buffer (CRB) shared-memory bridge, exposing a standard
 * TPM 2.0 character device (/dev/tpm0 and /dev/tpmrm0).
 */

#include <linux/auxiliary_bus.h>
#include <linux/device.h>
#include <linux/firmware/qcom/qcom_qseecom.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/sizes.h>
#include <linux/tpm.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#include "tpm.h"

#define TPM_QSEE_CMD_GET_TA_VERSION	0x1000
#define TPM_QSEE_CMD_SERVICE_INVOKE	0x4008
#define TPM_QSEE_CMD_GET_CRB_ADDR	0x4012

#define TPM_QSEE_INVOKE_DATA_SIZE	0x400

#define TPM_CRB_CTRL_START		0x0c
#define TPM_CRB_CMD_SIZE		0x18
#define TPM_CRB_CMD_PA			0x1c
#define TPM_CRB_RSP_SIZE		0x24
#define TPM_CRB_RSP_PA			0x28
#define TPM_CRB_MIN_REGION_SIZE		0x2030

struct tpm_qsee_get_crb_rsp {
	__le32 size;
	__le64 phys_addr;
} __packed;

struct tpm_qsee_invoke_req {
	__le32 cmd_id;
	__le32 len;
	u8 data[TPM_QSEE_INVOKE_DATA_SIZE];
} __packed;

struct tpm_qsee_invoke_rsp {
	__le32 status;
	u8 data[TPM_QSEE_INVOKE_DATA_SIZE];
} __packed;

struct tpm_qcom_qseecom_priv {
	struct qseecom_client *client;
	struct qcom_tzmem_pool *mempool;
	struct tpm_chip *chip;
	void *qsee_buf;
	void __iomem *crb;
	size_t cmd_off;
	size_t cmd_size;
	size_t rsp_off;
	size_t rsp_size;
	u64 shm_handle;
};

static int tpm_qcom_qseecom_app_send(struct tpm_qcom_qseecom_priv *priv,
				     const void *req, size_t req_len,
				     void *rsp, size_t rsp_len)
{
	size_t rsp_off = ALIGN(req_len, 8);
	size_t total = rsp_off + rsp_len;
	u8 *buf = priv->qsee_buf;
	int ret;

	if (total > SZ_4K)
		return -EINVAL;

	memset(buf, 0, total);
	memcpy(buf, req, req_len);

	ret = qcom_qseecom_app_send(priv->client, buf, req_len,
				    buf + rsp_off, rsp_len);
	if (!ret && rsp && rsp_len)
		memcpy(rsp, buf + rsp_off, rsp_len);

	return ret;
}

static int tpm_qcom_qseecom_send(struct tpm_chip *chip, u8 *buf, size_t bufsiz,
				 size_t cmd_len)
{
	struct tpm_qcom_qseecom_priv *priv = dev_get_drvdata(&chip->dev);
	struct tpm_qsee_invoke_req *req;
	struct tpm_qsee_invoke_rsp *rsp;
	size_t rsp_off = ALIGN(sizeof(*req), 8);
	u8 hdr[TPM_HEADER_SIZE];
	size_t resp_len;
	int ret;

	if (cmd_len < TPM_HEADER_SIZE || cmd_len > priv->cmd_size ||
	    cmd_len > bufsiz)
		return -EINVAL;

	memset(priv->qsee_buf, 0, rsp_off + sizeof(*rsp));
	req = priv->qsee_buf;
	rsp = priv->qsee_buf + rsp_off;

	req->cmd_id = cpu_to_le32(TPM_QSEE_CMD_SERVICE_INVOKE);
	req->len = cpu_to_le32(TPM_QSEE_INVOKE_DATA_SIZE);

	memset_io(priv->crb + priv->rsp_off, 0, TPM_HEADER_SIZE);
	memcpy_toio(priv->crb + priv->cmd_off, buf, cmd_len);
	/* Ensure command payload is visible in CRB before ringing START. */
	wmb();
	writel(1, priv->crb + TPM_CRB_CTRL_START);
	/* Ensure CTRL_START write reaches CRB before entering TrustZone. */
	wmb();

	ret = qcom_qseecom_app_send(priv->client, req, sizeof(*req),
				    rsp, sizeof(*rsp));
	if (ret)
		return ret;

	if (le32_to_cpu(rsp->status)) {
		dev_err(&chip->dev, "QSEECOM TPM invoke error: 0x%x\n",
			le32_to_cpu(rsp->status));
		return -EIO;
	}

	/* Ensure TrustZone CRB response writes are observed before reading. */
	rmb();
	memcpy_fromio(hdr, priv->crb + priv->rsp_off, sizeof(hdr));
	resp_len = be32_to_cpu(((struct tpm_header *)hdr)->length);
	if (resp_len < TPM_HEADER_SIZE || resp_len > priv->rsp_size ||
	    resp_len > bufsiz) {
		dev_err(&chip->dev, "invalid TPM response length %zu\n",
			resp_len);
		return -EIO;
	}

	memcpy_fromio(buf, priv->crb + priv->rsp_off, resp_len);
	return resp_len;
}

static const struct tpm_class_ops tpm_qcom_qseecom_ops = {
	.flags = TPM_OPS_AUTO_STARTUP,
	.send = tpm_qcom_qseecom_send,
};

static void tpm_qcom_qseecom_free_buf(void *data)
{
	struct tpm_qcom_qseecom_priv *priv = data;

	qcom_tzmem_free(priv->qsee_buf);
}

static void tpm_qcom_qseecom_shm_delete(void *data)
{
	struct tpm_qcom_qseecom_priv *priv = data;

	qcom_tzmem_shm_bridge_delete(priv->shm_handle);
}

static int tpm_qcom_qseecom_probe(struct auxiliary_device *aux_dev,
				  const struct auxiliary_device_id *id)
{
	struct device *dev = &aux_dev->dev;
	struct qcom_tzmem_pool_config pool_cfg = {
		.initial_size = SZ_8K,
		.policy = QCOM_TZMEM_POLICY_STATIC,
	};
	struct tpm_qcom_qseecom_priv *priv;
	struct tpm_qsee_get_crb_rsp crb_rsp;
	__le32 cmd;
	u8 ver_rsp[12];
	u64 crb_pa, cmd_pa, rsp_pa;
	u32 crb_size, cmd_size, rsp_size;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;

	priv->client = container_of(aux_dev, struct qseecom_client, aux_dev);

	priv->mempool = devm_qcom_tzmem_pool_new(dev, &pool_cfg);
	if (IS_ERR(priv->mempool))
		return PTR_ERR(priv->mempool);

	priv->qsee_buf = qcom_tzmem_alloc(priv->mempool, SZ_4K, GFP_KERNEL);
	if (!priv->qsee_buf)
		return -ENOMEM;

	ret = devm_add_action_or_reset(dev, tpm_qcom_qseecom_free_buf, priv);
	if (ret)
		return ret;

	cmd = cpu_to_le32(TPM_QSEE_CMD_GET_TA_VERSION);
	ret = tpm_qcom_qseecom_app_send(priv, &cmd, sizeof(cmd),
					ver_rsp, sizeof(ver_rsp));
	if (ret)
		return dev_err_probe(dev, ret, "failed to query TA version\n");

	dev_dbg(dev, "qcom.tz.tpm TA version: %08x %08x %08x\n",
		get_unaligned_le32(ver_rsp + 0),
		get_unaligned_le32(ver_rsp + 4),
		get_unaligned_le32(ver_rsp + 8));

	cmd = cpu_to_le32(TPM_QSEE_CMD_GET_CRB_ADDR);
	ret = tpm_qcom_qseecom_app_send(priv, &cmd, sizeof(cmd),
					&crb_rsp, sizeof(crb_rsp));
	if (ret)
		return dev_err_probe(dev, ret, "failed to query CRB address\n");

	crb_size = le32_to_cpu(crb_rsp.size);
	crb_pa = le64_to_cpu(crb_rsp.phys_addr);
	if (!crb_pa || crb_size < TPM_CRB_MIN_REGION_SIZE) {
		dev_err(dev, "invalid CRB region: pa=%#llx size=%#x\n",
			crb_pa, crb_size);
		return -EINVAL;
	}

	priv->crb = devm_ioremap_wc(dev, crb_pa, crb_size);
	if (!priv->crb)
		return -ENOMEM;

	cmd_size = readl(priv->crb + TPM_CRB_CMD_SIZE);
	cmd_pa = (u64)readl(priv->crb + TPM_CRB_CMD_PA) |
		 ((u64)readl(priv->crb + TPM_CRB_CMD_PA + 4) << 32);
	rsp_size = readl(priv->crb + TPM_CRB_RSP_SIZE);
	rsp_pa = (u64)readl(priv->crb + TPM_CRB_RSP_PA) |
		 ((u64)readl(priv->crb + TPM_CRB_RSP_PA + 4) << 32);

	if (cmd_pa < crb_pa || rsp_pa < crb_pa ||
	    !cmd_size || !rsp_size ||
	    (cmd_pa - crb_pa) + cmd_size > crb_size ||
	    (rsp_pa - crb_pa) + rsp_size > crb_size) {
		dev_err(dev, "invalid CRB layout: cmd=%#llx/%#x rsp=%#llx/%#x\n",
			cmd_pa, cmd_size, rsp_pa, rsp_size);
		return -EINVAL;
	}

	priv->cmd_off = cmd_pa - crb_pa;
	priv->cmd_size = cmd_size;
	priv->rsp_off = rsp_pa - crb_pa;
	priv->rsp_size = rsp_size;

	ret = qcom_tzmem_shm_bridge_create(crb_pa, crb_size, &priv->shm_handle);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create CRB SHM bridge\n");

	ret = devm_add_action_or_reset(dev, tpm_qcom_qseecom_shm_delete, priv);
	if (ret)
		return ret;

	priv->chip = tpmm_chip_alloc(dev, &tpm_qcom_qseecom_ops);
	if (IS_ERR(priv->chip))
		return PTR_ERR(priv->chip);

	dev_set_drvdata(&priv->chip->dev, priv);
	priv->chip->flags |= TPM_CHIP_FLAG_TPM2 | TPM_CHIP_FLAG_SYNC;

	return tpm_chip_register(priv->chip);
}

static void tpm_qcom_qseecom_remove(struct auxiliary_device *aux_dev)
{
	struct tpm_chip *chip = auxiliary_get_drvdata(aux_dev);

	tpm_chip_unregister(chip);
}

static const struct auxiliary_device_id tpm_qcom_qseecom_id_table[] = {
	{ .name = "qcom_qseecom.tpm" },
	{}
};
MODULE_DEVICE_TABLE(auxiliary, tpm_qcom_qseecom_id_table);

static struct auxiliary_driver tpm_qcom_qseecom_driver = {
	.probe = tpm_qcom_qseecom_probe,
	.remove = tpm_qcom_qseecom_remove,
	.id_table = tpm_qcom_qseecom_id_table,
	.driver = {
		.name = "tpm_qcom_qseecom",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_auxiliary_driver(tpm_qcom_qseecom_driver);

MODULE_DESCRIPTION("Qualcomm QSEECOM firmware TPM 2.0 driver");
MODULE_LICENSE("GPL");
