// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Kaanapali PCIe CESTA resource manager (CRM), hardware DRV 0.
 *
 * The PCIe state manager (CESTA) moves RC0 between power states on its own:
 * ST1 while the link is active, ST0 while it sits in L1.2 past the timeout.
 * The host gives it, per state, a performance level (clocks and rails) and
 * the bandwidth votes for the path to DDR. A vote is published by writing
 * the idle bank of a two-bank channel and switching to it.
 */
#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <soc/qcom/cmd-db.h>
#include <soc/qcom/tcs.h>

#include "pcie-qcom-crm.h"

#define CRM_CHN_BUSY		0x370
#define CRM_CHN_UPDATE		0x374
#define CRM_BANK_STRIDE		0x14
#define CRM_NODE_STRIDE		0x2c
#define CRM_PT_BASE		0xb0

#define CRM_CFG1		0x4
#define CRM_CFG1_KAANAPALI	0x4008a0a5
#define CRM_ENABLE		0xc

#define CRM_CURR_PERF_OL	0x24
#define CRM_CURR_PERF_MASK	GENMASK(2, 0)

#define CRM_NUM_STATES		5
#define CRM_NUM_PERF		2
#define CRM_NUM_PT		16
#define CRM_POLL_US		100
#define CRM_TIMEOUT_US		10000

/* Bandwidth nodes RC0 votes on, by PT index, on the path to DDR */
#define CRM_PT_MC0		0
#define CRM_PT_SH0		1
#define CRM_PT_SH1		2
#define CRM_PT_SN4		3
#define CRM_PT_ACV		5
#define CRM_NUM_BW		6

/* Average and peak bandwidth of the RC0 to DDR path, kB/s */
#define CRM_BW_AVG_KBPS		500
#define CRM_BW_PEAK_KBPS	800

struct crm_hw {
	void __iomem *base;
	void __iomem *status;
	u32 bw[CRM_NUM_BW];
	bool bw_valid[CRM_NUM_BW];
};

static const struct {
	const char *name;
	u32 index;
	u32 width;
	u32 channels;
} crm_bcms[] = {
	{ "MC0", CRM_PT_MC0, 4, 4 },
	{ "SH0", CRM_PT_SH0, 16, 4 },
	{ "SN4", CRM_PT_SN4, 16, 1 },
};

static u32 crm_hw_div(u32 value, u32 divisor)
{
	return max(1U, value / divisor);
}

static int crm_hw_prepare_bw(struct crm_hw *crm)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(crm_bcms); i++) {
		u32 unit, mult, x, y;
		const u8 *data;
		size_t len;

		data = cmd_db_read_aux_data(crm_bcms[i].name, &len);
		if (IS_ERR(data))
			return PTR_ERR(data);
		if (len < 6)
			return -EINVAL;

		unit = get_unaligned_le32(data);
		mult = get_unaligned_le16(data + 4);
		if (!unit || !mult)
			return -EINVAL;

		x = crm_hw_div(CRM_BW_AVG_KBPS * mult,
			       crm_bcms[i].width * crm_bcms[i].channels);
		y = crm_hw_div(CRM_BW_PEAK_KBPS * mult, crm_bcms[i].width);
		x = min_t(u32, crm_hw_div(x * 1000, unit), BCM_TCS_CMD_VOTE_MASK);
		y = min_t(u32, crm_hw_div(y * 1000, unit), BCM_TCS_CMD_VOTE_MASK);

		crm->bw[crm_bcms[i].index] = BCM_TCS_CMD(1, 1, x, y);
		crm->bw_valid[crm_bcms[i].index] = true;
	}

	/* SH1 only needs to be enabled; ACV has no enable mask on this path */
	crm->bw[CRM_PT_SH1] = BCM_TCS_CMD(1, 1, 0, 1);
	crm->bw_valid[CRM_PT_SH1] = true;
	crm->bw[CRM_PT_ACV] = BCM_TCS_CMD(1, 1, 0, 0);
	crm->bw_valid[CRM_PT_ACV] = true;

	return 0;
}

struct crm_hw *crm_hw_get(struct device *dev, struct device_node *np)
{
	void __iomem *common;
	struct resource res;
	struct crm_hw *crm;
	int ret;

	if (!of_device_is_compatible(np, "qcom,kaanapali-pcie-crm"))
		return ERR_PTR(-EINVAL);

	ret = cmd_db_ready();
	if (ret)
		return ERR_PTR(ret);

	crm = devm_kzalloc(dev, sizeof(*crm), GFP_KERNEL);
	if (!crm)
		return ERR_PTR(-ENOMEM);

	if (of_address_to_resource(np, 0, &res) ||
	    resource_size(&res) < CRM_CHN_UPDATE + 4)
		return ERR_PTR(-EINVAL);
	crm->base = devm_ioremap_resource(dev, &res);
	if (IS_ERR(crm->base))
		return ERR_CAST(crm->base);

	if (of_address_to_resource(np, 1, &res) ||
	    resource_size(&res) < CRM_CURR_PERF_OL + 4)
		return ERR_PTR(-EINVAL);
	crm->status = devm_ioremap_resource(dev, &res);
	if (IS_ERR(crm->status))
		return ERR_CAST(crm->status);

	if (of_address_to_resource(np, 2, &res) ||
	    resource_size(&res) < CRM_ENABLE + 4)
		return ERR_PTR(-EINVAL);
	common = devm_ioremap_resource(dev, &res);
	if (IS_ERR(common))
		return ERR_CAST(common);

	/* Five power states, two channels, two PERF_OL and 16 PT nodes */
	if (readl(common + CRM_CFG1) != CRM_CFG1_KAANAPALI ||
	    !readl(common + CRM_ENABLE))
		return ERR_PTR(-ENODEV);

	ret = crm_hw_prepare_bw(crm);
	if (ret)
		return ERR_PTR(ret);

	return crm;
}

static u32 crm_hw_node_offset(unsigned int node)
{
	if (node < CRM_NUM_PERF)
		return node * CRM_NODE_STRIDE;

	return CRM_PT_BASE + (node - CRM_NUM_PERF) * CRM_NODE_STRIDE;
}

/**
 * crm_hw_vote() - Publish the RC0 performance levels of ST0 and ST1
 * @crm: resource manager
 * @idle: level CESTA applies in ST0 (link in L1.2 past the timeout)
 * @active: level CESTA applies in ST1
 *
 * Level 0 is off (D3cold), 1 keeps only what L1.2 needs, 2 and above run
 * the link at Gen 1 and above. The bandwidth votes follow: on where the
 * level runs the link, a zero vote elsewhere.
 *
 * Return: 0 once CESTA took the new channel, -EBUSY if a switch is still
 * pending, -ETIMEDOUT if it did not complete.
 */
int crm_hw_vote(struct crm_hw *crm, u32 idle, u32 active)
{
	u32 perf[CRM_NUM_STATES] = { idle, active };
	void __iomem *base = crm->base;
	unsigned int node, state, next, pt;
	u32 update, offset, val;
	int ret;

	update = readl(base + CRM_CHN_UPDATE);
	if (update > 2 || (readl(base + CRM_CHN_BUSY) & 3) != update)
		return -EBUSY;

	next = update == 1;
	for (node = 0; node < CRM_NUM_PERF + CRM_NUM_PT; node++) {
		for (state = 0; state < CRM_NUM_STATES; state++) {
			offset = crm_hw_node_offset(node) + state * 4;
			pt = node - CRM_NUM_PERF;

			if (!node) {
				val = perf[state];
			} else if (node >= CRM_NUM_PERF && pt < CRM_NUM_BW &&
				   crm->bw_valid[pt]) {
				if (state < 2 && perf[state] > 1)
					val = crm->bw[pt];
				else
					val = BCM_TCS_CMD(1, 1, 0, 0);
			} else if (update) {
				/* Keep what other clients put in this node */
				val = readl(base + offset + !next * CRM_BANK_STRIDE);
			} else {
				val = 0;
			}
			writel(val, base + offset + next * CRM_BANK_STRIDE);
		}
	}

	writel(BIT(next), base + CRM_CHN_UPDATE);
	ret = readl_poll_timeout_atomic(base + CRM_CHN_BUSY, val,
					(val & 3) == BIT(next), CRM_POLL_US,
					CRM_TIMEOUT_US);
	if (ret)
		return ret;

	/* The vendor sequence leaves CESTA this long to act on the switch */
	udelay(CRM_POLL_US);

	return 0;
}

/**
 * crm_hw_wait_perf() - Wait for CESTA to run RC0 at a performance level
 * @crm: resource manager
 * @perf: level to wait for
 *
 * Return: 0 or -ETIMEDOUT.
 */
int crm_hw_wait_perf(struct crm_hw *crm, u32 perf)
{
	u32 val;

	return readl_poll_timeout_atomic(crm->status + CRM_CURR_PERF_OL, val,
					 FIELD_GET(CRM_CURR_PERF_MASK, val) == perf,
					 10, CRM_TIMEOUT_US);
}
