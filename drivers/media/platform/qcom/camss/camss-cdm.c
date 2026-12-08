// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm CPAS CDM driver for the SM7250 CAMSS VFE.
 *
 * The lito VFE 1.7.5 does not accept CPU writes to its write-master image
 * address registers; the vendor camera stack programs them through the CPAS
 * CDM. This is a minimal CDM driver that only supports the "register random"
 * command blocks needed for the VFE output path.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>

#include "camss-cdm.h"

#define CDM_HW_VERSION		0x00
#define CDM_RST_CMD		0x10
#define CDM_CORE_EN		0x1c
#define CDM_IRQ_MASK		0x30
#define CDM_IRQ_CLEAR		0x34
#define CDM_IRQ_STATUS		0x44
#define CDM_BL_FIFO_BASE	0x50
#define CDM_BL_FIFO_LEN		0x54
#define CDM_BL_FIFO_STORE	0x58

#define CDM_RST_CMD_MASK	0x9
#define CDM_IRQ_RST_DONE	BIT(0)
#define CDM_IRQ_BL_DONE		BIT(2)
#define CDM_CORE_EN_BIT		0x1
#define CDM_IRQ_MASK_ALL	0x70003

#define CDM_CMD_REG_RANDOM	0x4
#define CDM_CMD_CHANGE_BASE	0x8

#define CDM_SLOT_SIZE		512
#define CDM_NUM_SLOTS		32

struct camss_cdm {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data clks[7];

	/* DMA-coherent command ring shared with the CDM. */
	void *ring;
	dma_addr_t ring_dma;

	spinlock_t lock;
	unsigned int slot;
	u8 tag;
};

static void camss_cdm_kick(struct camss_cdm *cdm, u32 *cmd, u32 len)
{
	dma_addr_t addr;

	addr = cdm->ring_dma + (dma_addr_t)((u8 *)cmd - (u8 *)cdm->ring);

	/* Make the command block visible before the CDM reads it. */
	wmb();
	writel(lower_32_bits(addr), cdm->base + CDM_BL_FIFO_BASE);
	/* The BL FIFO length field is "number of bytes - 1". */
	writel(((len - 1) & 0xfffff) | ((cdm->tag & 0xff) << 20),
	       cdm->base + CDM_BL_FIFO_LEN);
	writel(1, cdm->base + CDM_BL_FIFO_STORE);
	cdm->tag++;
}

int camss_cdm_write(struct camss_cdm *cdm, u32 base, const u32 *pairs,
		    unsigned int npairs, bool reg_update)
{
	unsigned long flags;
	u32 *cmd;
	unsigned int i;

	if (!cdm)
		return -ENODEV;

	spin_lock_irqsave(&cdm->lock, flags);

	/* The change-base must be committed as its own BL. */
	cmd = (u32 *)((u8 *)cdm->ring + cdm->slot * CDM_SLOT_SIZE);
	*cmd = (CDM_CMD_CHANGE_BASE << 24) | (base & 0xffffff);
	camss_cdm_kick(cdm, cmd, 4);
	cdm->slot = (cdm->slot + 1) % CDM_NUM_SLOTS;

	cmd = (u32 *)((u8 *)cdm->ring + cdm->slot * CDM_SLOT_SIZE);
	{
		u32 *start = cmd;

	*cmd++ = (CDM_CMD_REG_RANDOM << 24) | (npairs & 0xffff);
	for (i = 0; i < npairs; i++) {
		*cmd++ = pairs[2 * i] & 0xffffff;
		*cmd++ = pairs[2 * i + 1];
	}
	if (reg_update) {
		/* VFE_REG_UPDATE_CMD: RDI0 update. */
		*cmd++ = (CDM_CMD_REG_RANDOM << 24) | 1;
		*cmd++ = 0x4ac;
		*cmd++ = 0x2;
	}
	camss_cdm_kick(cdm, start, (u32)((u8 *)cmd - (u8 *)start));
	}
	cdm->slot = (cdm->slot + 1) % CDM_NUM_SLOTS;

	spin_unlock_irqrestore(&cdm->lock, flags);

	return 0;
}

static int camss_cdm_reset(struct camss_cdm *cdm)
{
	u32 status;
	int ret;

	writel(CDM_IRQ_MASK_ALL, cdm->base + CDM_IRQ_MASK);
	writel(CDM_RST_CMD_MASK, cdm->base + CDM_RST_CMD);

	ret = readl_poll_timeout(cdm->base + CDM_IRQ_STATUS, status,
				 status & CDM_IRQ_RST_DONE, 1000, 100000);
	if (ret) {
		dev_err(cdm->dev, "reset timed out, status=0x%08x\n", status);
		return ret;
	}

	writel(status, cdm->base + CDM_IRQ_CLEAR);
	/* The driver does not use CDM interrupts. */
	writel(0, cdm->base + CDM_IRQ_MASK);
	writel(CDM_CORE_EN_BIT, cdm->base + CDM_CORE_EN);

	return 0;
}

static int camss_cdm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct camss_cdm *cdm;
	int ret;

	cdm = devm_kzalloc(dev, sizeof(*cdm), GFP_KERNEL);
	if (!cdm)
		return -ENOMEM;

	cdm->dev = dev;
	cdm->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cdm->base))
		return PTR_ERR(cdm->base);

	cdm->clks[0].id = "gcc_ahb";
	cdm->clks[1].id = "gcc_axi_hf";
	cdm->clks[2].id = "gcc_axi_sf";
	cdm->clks[3].id = "slow_ahb_src";
	cdm->clks[4].id = "cpas_ahb";
	cdm->clks[5].id = "camnoc_axi_src";
	cdm->clks[6].id = "camnoc_axi";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(cdm->clks), cdm->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(cdm->clks), cdm->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable clocks\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto err_clocks;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto err_clocks;

	spin_lock_init(&cdm->lock);

	ret = dma_set_mask_and_coherent(dev, 0xffffff);
	if (ret)
		goto err_pm;

	cdm->ring = dma_alloc_coherent(dev, CDM_SLOT_SIZE * CDM_NUM_SLOTS,
				       &cdm->ring_dma, GFP_KERNEL);
	if (!cdm->ring) {
		ret = -ENOMEM;
		goto err_pm;
	}

	if (upper_32_bits(cdm->ring_dma)) {
		dev_err(dev, "CDM command ring above 4G: %pad\n",
			&cdm->ring_dma);
		ret = -ERANGE;
		goto err_free;
	}

	ret = camss_cdm_reset(cdm);
	if (ret)
		goto err_free;

	platform_set_drvdata(pdev, cdm);

	dev_dbg(dev, "CDM ready\n");
	return 0;

err_free:
	dma_free_coherent(dev, CDM_SLOT_SIZE * CDM_NUM_SLOTS, cdm->ring,
			  cdm->ring_dma);
err_pm:
	pm_runtime_put_sync(dev);
err_clocks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(cdm->clks), cdm->clks);
	return ret;
}

static void camss_cdm_remove(struct platform_device *pdev)
{
	struct camss_cdm *cdm = platform_get_drvdata(pdev);

	dma_free_coherent(cdm->dev, CDM_SLOT_SIZE * CDM_NUM_SLOTS, cdm->ring,
			  cdm->ring_dma);
	pm_runtime_put_sync(cdm->dev);
	clk_bulk_disable_unprepare(ARRAY_SIZE(cdm->clks), cdm->clks);
}

static const struct of_device_id camss_cdm_dt_match[] = {
	{ .compatible = "qcom,sm7250-cpas-cdm" },
	{ }
};
MODULE_DEVICE_TABLE(of, camss_cdm_dt_match);

static struct platform_driver camss_cdm_driver = {
	.probe = camss_cdm_probe,
	.remove = camss_cdm_remove,
	.driver = {
		.name = "camss-cdm",
		.of_match_table = camss_cdm_dt_match,
	},
};
module_platform_driver(camss_cdm_driver);

/*
 * Find the CDM referenced by the CAMSS node's "qcom,cdm" phandle.
 */
struct camss_cdm *camss_cdm_get(struct device *camss_dev)
{
	struct platform_device *pdev;
	struct device_node *np;

	np = of_parse_phandle(camss_dev->of_node, "qcom,cdm", 0);
	if (!np)
		return NULL;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	if (!pdev->dev.driver) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}

	put_device(&pdev->dev);
	return platform_get_drvdata(pdev);
}

MODULE_DESCRIPTION("Qualcomm CPAS CDM driver for SM7250 CAMSS");
MODULE_LICENSE("GPL");
