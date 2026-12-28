// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm PCIe root complex driver
 *
 * Copyright (c) 2014-2015, The Linux Foundation. All rights reserved.
 * Copyright 2015 Linaro Limited.
 *
 * Author: Stanimir Varbanov <svarbanov@mm-sol.com>
 */

#include <linux/clk.h>
#include <linux/crc8.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/init.h>
#include <linux/mfd/syscon.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_pci.h>
#include <linux/pci.h>
#include <linux/pci-ecam.h>
#include <linux/pci-pwrctrl.h>
#include <linux/pinctrl/qcom-wake.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/platform_device.h>
#include <linux/phy/pcie.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/types.h>
#include <linux/units.h>

#include "../../pci.h"
#include "../pci-host-common.h"
#include "pcie-qcom-crm.h"
#include "pcie-designware.h"
#include "pcie-qcom-common.h"

/* PARF registers */
#define PARF_SYS_CTRL				0x00
#define PARF_PM_CTRL				0x20
#define PARF_PCS_DEEMPH				0x34
#define PARF_PCS_SWING				0x38
#define PARF_PHY_CTRL				0x40
#define PARF_PHY_REFCLK				0x4c
#define PARF_CONFIG_BITS			0x50
#define PARF_DBI_BASE_ADDR			0x168
#define PARF_SLV_ADDR_SPACE_SIZE		0x16c
#define PARF_MHI_CLOCK_RESET_CTRL		0x174
#define PARF_AXI_MSTR_WR_ADDR_HALT		0x178
#define PARF_AXI_MSTR_RD_HALT_NO_WRITES		0x1a4
#define PARF_AXI_MSTR_WR_ADDR_HALT_V2		0x1a8
#define PARF_Q2A_FLUSH				0x1ac
#define PARF_LTSSM				0x1b0
#define PARF_L1SUB_AHB_CLK_MAX_TIMER		0x180
#define PARF_INT_ALL_STATUS			0x224
#define PARF_INT_ALL_CLEAR			0x228
#define PARF_INT_ALL_MASK			0x22c
#define PARF_STATUS				0x230
#define PARF_SID_OFFSET				0x234
#define PARF_BDF_TRANSLATE_CFG			0x24c
#define PARF_DBI_BASE_ADDR_V2			0x350
#define PARF_DBI_BASE_ADDR_V2_HI		0x354
#define PARF_SLV_ADDR_SPACE_SIZE_V2		0x358
#define PARF_SLV_ADDR_SPACE_SIZE_V2_HI		0x35c
#define PARF_NO_SNOOP_OVERRIDE			0x3d4
#define PARF_AXI_MSTR_WR_NS_BDF_HALT		0x4a0
#define PARF_ATU_BASE_ADDR			0x634
#define PARF_ATU_BASE_ADDR_HI			0x638
#define PARF_DEVICE_TYPE			0x1000
#define PARF_BDF_TO_SID_TABLE_N			0x2000
#define PARF_BDF_TO_SID_CFG			0x2c00
#define PARF_CESTA_CFG				0x2c48

/*
 * Outbound blocker range registers. The blocked range has a write pair
 * (WR_BASE/WR_LIMIT) and a read pair (RD_BASE/RD_LIMIT); each address is
 * split into a low (32-bit) and a HI (upper 32-bit) register.
 */
#define PARF_BLOCK_SLV_AXI_WR_BASE		0x360
#define PARF_BLOCK_SLV_AXI_WR_BASE_HI		0x364
#define PARF_BLOCK_SLV_AXI_WR_LIMIT		0x368
#define PARF_BLOCK_SLV_AXI_WR_LIMIT_HI		0x36c
#define PARF_BLOCK_SLV_AXI_RD_BASE		0x370
#define PARF_BLOCK_SLV_AXI_RD_BASE_HI		0x374
#define PARF_BLOCK_SLV_AXI_RD_LIMIT		0x378
#define PARF_BLOCK_SLV_AXI_RD_LIMIT_HI		0x37c

#define PARF_ECAM_BASE				0x380
#define PARF_ECAM_BASE_HI			0x384

/* ELBI registers */
#define ELBI_SYS_CTRL				0x04
#define ELBI_SYS_STTS				0x08

/* DBI registers */
#define AXI_MSTR_RESP_COMP_CTRL0		0x818
#define AXI_MSTR_RESP_COMP_CTRL1		0x81c

/* MHI registers */
#define PARF_DEBUG_CNT_PM_LINKST_IN_L2		0xc04
#define PARF_DEBUG_CNT_PM_LINKST_IN_L1		0xc0c
#define PARF_DEBUG_CNT_PM_LINKST_IN_L0S		0xc10
#define PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L1	0xc84
#define PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L2	0xc88

/* PARF_L1SUB_AHB_CLK_MAX_TIMER register fields */
#define L1SUB_TIMER_RESET			BIT(31)
#define L1SUB_TIMER_COUNT			GENMASK(30, 0)

/* PARF_CESTA_CFG register fields */
#define CESTA_CLKREQ_SEL			BIT(0)
#define CESTA_L1SUB_TIMEOUT_EN			BIT(3)

/* PCIe state manager (pcie_sm) registers */
#define CESTA_SM_BRANCH				0x1000
#define CESTA_SM_PWR_CTRL			0x1040
#define CESTA_SM_PWR_MASK			0x1048
#define CESTA_SM_START				0x1090

/* PCIe PDC registers */
#define PCIE_PDC_IRQ_CFG(n)			(0x110 + 4 * (n))
#define PCIE_PDC_EDGE_FALLING			0x2
#define PCIE_PDC_IRQ_ENABLE			BIT(3)
#define PCIE_PDC_IRQ_SELECT			0x4800

/* PARF_SYS_CTRL register fields */
#define MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN	BIT(29)
#define OUTBOUND_BLOCKER_EN			BIT(26)
#define MST_WAKEUP_EN				BIT(13)
#define SLV_WAKEUP_EN				BIT(12)
#define MSTR_ACLK_CGC_DIS			BIT(10)
#define SLV_ACLK_CGC_DIS			BIT(9)
#define CORE_CLK_CGC_DIS			BIT(6)
#define AUX_PWR_DET				BIT(4)
#define L23_CLK_RMV_DIS				BIT(2)
#define L1_CLK_RMV_DIS				BIT(1)

/* PARF_PM_CTRL register fields */
#define REQ_NOT_ENTR_L1				BIT(5)

/* PARF_PCS_DEEMPH register fields */
#define PCS_DEEMPH_TX_DEEMPH_GEN1(x)		FIELD_PREP(GENMASK(21, 16), x)
#define PCS_DEEMPH_TX_DEEMPH_GEN2_3_5DB(x)	FIELD_PREP(GENMASK(13, 8), x)
#define PCS_DEEMPH_TX_DEEMPH_GEN2_6DB(x)	FIELD_PREP(GENMASK(5, 0), x)

/* PARF_PCS_SWING register fields */
#define PCS_SWING_TX_SWING_FULL(x)		FIELD_PREP(GENMASK(14, 8), x)
#define PCS_SWING_TX_SWING_LOW(x)		FIELD_PREP(GENMASK(6, 0), x)

/* PARF_PHY_CTRL register fields */
#define PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK	GENMASK(20, 16)
#define PHY_CTRL_PHY_TX0_TERM_OFFSET(x)		FIELD_PREP(PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK, x)
#define PHY_TEST_PWR_DOWN			BIT(0)

/* PARF_PHY_REFCLK register fields */
#define PHY_REFCLK_SSP_EN			BIT(16)
#define PHY_REFCLK_USE_PAD			BIT(12)

/* PARF_CONFIG_BITS register fields */
#define PHY_RX0_EQ(x)				FIELD_PREP(GENMASK(26, 24), x)

/* PARF_SLV_ADDR_SPACE_SIZE register value */
#define SLV_ADDR_SPACE_SZ			0x80000000

/* PARF_MHI_CLOCK_RESET_CTRL register fields */
#define AHB_CLK_EN				BIT(0)
#define MSTR_AXI_CLK_EN				BIT(1)
#define BYPASS					BIT(4)

/* PARF_AXI_MSTR_WR_ADDR_HALT register fields */
#define EN					BIT(31)

/* PARF_AXI_MSTR_RD_HALT_NO_WRITES */
#define RD_HALT_NO_WRITES_EN			BIT(0)

/* PARF_LTSSM register fields */
#define LTSSM_EN				BIT(8)
#define PARF_LTSSM_STATE_MASK			GENMASK(5, 0)
#define SW_CLEAR_FLUSH_MODE			BIT(10)
#define FLUSH_MODE				BIT(11)

/* PARF_INT_ALL_{STATUS/CLEAR/MASK} register fields */
#define INT_ALL_LINK_DOWN			1
#define PARF_INT_ALL_LINK_DOWN			BIT(INT_ALL_LINK_DOWN)
#define PARF_INT_MSI_DEV_0_7			GENMASK(30, 23)

/* PARF_NO_SNOOP_OVERRIDE register fields */
#define WR_NO_SNOOP_OVERRIDE_EN			BIT(1)
#define RD_NO_SNOOP_OVERRIDE_EN			BIT(3)

/* PARF_AXI_MSTR_WR_NS_BDF_HALT */
#define BDF_CHANGE_HALT_EN			BIT(0)

/* PARF_DEVICE_TYPE register fields */
#define DEVICE_TYPE_RC				0x4

/* PARF_BDF_TO_SID_CFG fields */
#define BDF_TO_SID_BYPASS			BIT(0)

/* PARF_STATUS fields */
#define FLUSH_COMPLETED				BIT(8)

/* ELBI_SYS_CTRL register fields */
#define ELBI_SYS_CTRL_LT_ENABLE			BIT(0)
#define ELBI_SYS_CTRL_PME_TURNOFF_MSG		BIT(4)

/* ELBI_SYS_STTS register fields */
#define ELBI_SYS_STTS_LTSSM_STATE_MASK		GENMASK(17, 12)

/* AXI_MSTR_RESP_COMP_CTRL0 register fields */
#define CFG_REMOTE_RD_REQ_BRIDGE_SIZE_2K	0x4
#define CFG_REMOTE_RD_REQ_BRIDGE_SIZE_4K	0x5

/* AXI_MSTR_RESP_COMP_CTRL1 register fields */
#define CFG_BRIDGE_SB_INIT			BIT(0)

/* PCI_EXP_SLTCAP register fields */
#define PCIE_CAP_SLOT_POWER_LIMIT_VAL		FIELD_PREP(PCI_EXP_SLTCAP_SPLV, 250)
#define PCIE_CAP_SLOT_POWER_LIMIT_SCALE		FIELD_PREP(PCI_EXP_SLTCAP_SPLS, 1)
#define PCIE_CAP_SLOT_VAL			(PCI_EXP_SLTCAP_ABP | \
						PCI_EXP_SLTCAP_PCP | \
						PCI_EXP_SLTCAP_MRLSP | \
						PCI_EXP_SLTCAP_AIP | \
						PCI_EXP_SLTCAP_PIP | \
						PCI_EXP_SLTCAP_HPS | \
						PCI_EXP_SLTCAP_EIP | \
						PCIE_CAP_SLOT_POWER_LIMIT_VAL | \
						PCIE_CAP_SLOT_POWER_LIMIT_SCALE)

#define PERST_DELAY_US				1000
#define FLUSH_TIMEOUT_US			100

#define QCOM_PCIE_CRC8_POLYNOMIAL		(BIT(2) | BIT(1) | BIT(0))

#define QCOM_PCIE_LINK_SPEED_TO_BW(speed) \
		Mbps_to_icc(PCIE_SPEED2MBS_ENC(pcie_get_link_speed(speed)))

struct qcom_pcie_resources_1_0_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *core;
	struct regulator *vdda;
};

#define QCOM_PCIE_2_1_0_MAX_RESETS		6
#define QCOM_PCIE_2_1_0_MAX_SUPPLY		3
struct qcom_pcie_resources_2_1_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_1_0_MAX_RESETS];
	int num_resets;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_1_0_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_2_MAX_SUPPLY		2
struct qcom_pcie_resources_2_3_2 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_3_2_MAX_SUPPLY];
};

#define QCOM_PCIE_2_3_3_MAX_RESETS		7
struct qcom_pcie_resources_2_3_3 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data rst[QCOM_PCIE_2_3_3_MAX_RESETS];
};

#define QCOM_PCIE_2_4_0_MAX_RESETS		12
struct qcom_pcie_resources_2_4_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control_bulk_data resets[QCOM_PCIE_2_4_0_MAX_RESETS];
	int num_resets;
};

#define QCOM_PCIE_2_7_0_MAX_SUPPLIES		2
struct qcom_pcie_resources_2_7_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator_bulk_data supplies[QCOM_PCIE_2_7_0_MAX_SUPPLIES];
	struct reset_control *rst;
};

struct qcom_pcie_resources_2_9_0 {
	struct clk_bulk_data *clks;
	int num_clks;
	struct reset_control *rst;
};

union qcom_pcie_resources {
	struct qcom_pcie_resources_1_0_0 v1_0_0;
	struct qcom_pcie_resources_2_1_0 v2_1_0;
	struct qcom_pcie_resources_2_3_2 v2_3_2;
	struct qcom_pcie_resources_2_3_3 v2_3_3;
	struct qcom_pcie_resources_2_4_0 v2_4_0;
	struct qcom_pcie_resources_2_7_0 v2_7_0;
	struct qcom_pcie_resources_2_9_0 v2_9_0;
};

struct qcom_pcie;

struct qcom_pcie_ops {
	int (*get_resources)(struct qcom_pcie *pcie);
	int (*init)(struct qcom_pcie *pcie);
	int (*post_init)(struct qcom_pcie *pcie);
	void (*host_post_init)(struct qcom_pcie *pcie);
	void (*deinit)(struct qcom_pcie *pcie);
	void (*ltssm_enable)(struct qcom_pcie *pcie);
	int (*config_sid)(struct qcom_pcie *pcie);
	enum dw_pcie_ltssm (*get_ltssm)(struct qcom_pcie *pcie);
};

 /**
  * struct qcom_pcie_cfg - Per SoC config struct
  * @ops: qcom PCIe ops structure
  * @override_no_snoop: Override NO_SNOOP attribute in TLP to enable cache
  * snooping
  * @firmware_managed: Set if the Root Complex is firmware managed
  * @noc_ensures_ordering: Set if the NoC keeps inbound writes in order, so the
  * controller need not halt the AXI bus for it
  * @cesta: PCIe state manager program, if the SoC has one
  */
struct qcom_pcie_cfg {
	const struct qcom_pcie_ops *ops;
	const struct qcom_cesta_data *cesta;
	bool override_no_snoop;
	bool firmware_managed;
	bool no_l0s;
	bool noc_ensures_ordering;
};

struct qcom_pcie_perst {
	struct list_head list;
	struct gpio_desc *desc;
};

struct qcom_pcie_port {
	struct list_head list;
	struct phy *phy;
	u32 l1ss_t_power_on;
	struct list_head perst;
};

/**
 * struct qcom_cesta_data - PCIe state manager (CESTA) program
 * @seq: sequencer instructions
 * @branch: branch table
 * @clkreq_pin: TLMM pin of the RC0 CLKREQ# line
 * @pdc_mux: PCIe PDC input the CLKREQ# pin is routed to
 * @pdc_irq: PCIe PDC interrupt the input raises
 * @l1ss_timeout_us: L1.2 residency after which CESTA leaves ST1
 * @max_link_speed: fastest link speed CESTA may hold the link at
 */
struct qcom_cesta_data {
	u32 seq[13];
	u32 branch[7];
	u32 clkreq_pin;
	u32 pdc_mux;
	u32 pdc_irq;
	u32 l1ss_timeout_us;
	u32 max_link_speed;
};

/**
 * struct qcom_cesta - PCIe state manager state
 * @data: SoC program
 * @sm: sequencer registers
 * @crm: resource manager voter
 * @pdc: PCIe PDC
 * @tlmm: pin controller of the CLKREQ# line
 * @perf: performance level CESTA runs the controller at while active
 * @start_pending: bank requested before a start timeout, zero if none
 * @off_pending: discharge requested after a late start ACK, awaiting ACK
 * @running: CESTA owns the controller resources
 * @held: CESTA holds the link through system suspend
 * @released: start declined before publication or OFF acknowledged; no restart
 * @broken: host access cannot be restored safely
 * @child: pinned downstream bus while config is blocked
 * @lnksta: link status offset saved before handoff
 * @hwmode: core vote withdrawn across keep-link sleeps
 * @return_pending: software vote requested but not yet confirmed
 * @routed: wake routing attempted
 * @mapped: L1SS map acknowledged
 * @clks_off: host clocks released
 * @bw_off: ST0 bandwidth withdrawn
 * @mem_off: memory path disable attempted
 * @cpu_off: CPU path disable attempted
 * @opp_off: OPP release attempted
 */
struct qcom_cesta {
	const struct qcom_cesta_data *data;
	void __iomem *sm;
	struct crm_hw *crm;
	struct regmap *pdc;
	struct device *tlmm;
	u32 perf;
	unsigned int start_pending;
	unsigned int off_pending;
	bool running;
	bool held;
	bool released;
	bool broken;
	struct pci_bus *child;
	u16 lnksta;
	bool hwmode;
	bool return_pending;
	bool routed;
	bool mapped;
	bool clks_off;
	bool bw_off;
	bool mem_off;
	bool cpu_off;
	bool opp_off;
};

struct qcom_pcie {
	struct dw_pcie *pci;
	void __iomem *parf;			/* DT parf */
	void __iomem *mhi;
	union qcom_pcie_resources res;
	struct icc_path *icc_mem;
	struct icc_path *icc_cpu;
	const struct qcom_pcie_cfg *cfg;
	struct dentry *debugfs;
	struct list_head ports;
	struct gpio_desc *reset;
	int global_irq;
	bool use_pm_opp;
	bool is_usb4;
	int drv_id;			/* PCIe DRV device id, <0 without */
	bool drv_active;
	int wake_irq;
	bool wake_armed;
	struct mutex reset_lock;
	bool speed_ready;
	bool speed_suspended;
	bool reset_failed;
	struct qcom_cesta *cesta;
};

#define to_qcom_pcie(x)		dev_get_drvdata((x)->dev)
static const struct qcom_pcie_cfg cfg_kaanapali;
static int qcom_pcie_change_link_speed(struct pci_dev *port, struct pci_dev *ep,
				       u16 target, u8 requested_width, bool use_lt,
				       int (*change)(struct pci_dev *, u16, bool));
static bool qcom_pcie_link_speed_ready(struct pci_dev *port);
static int qcom_pcie_reset_root_port(struct pci_host_bridge *bridge,
				  struct pci_dev *pdev);

static void __qcom_pcie_perst_assert(struct qcom_pcie *pcie, bool assert)
{
	struct qcom_pcie_perst *perst;
	struct qcom_pcie_port *port;
	int val = assert ? 1 : 0;

	list_for_each_entry(port, &pcie->ports, list) {
		list_for_each_entry(perst, &port->perst, list)
			gpiod_set_value_cansleep(perst->desc, val);
	}

	usleep_range(PERST_DELAY_US, PERST_DELAY_US + 500);
}

static void qcom_pcie_perst_assert(struct qcom_pcie *pcie)
{
	__qcom_pcie_perst_assert(pcie, true);
}

static void qcom_pcie_perst_deassert(struct qcom_pcie *pcie)
{
	/* Ensure that PERST# has been asserted for at least 100 ms */
	msleep(PCIE_T_PVPERL_MS);
	__qcom_pcie_perst_assert(pcie, false);
}

static int qcom_pcie_start_link(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	qcom_pcie_common_set_equalization(pci);

	if (pcie_get_link_speed(pci->max_link_speed) == PCIE_SPEED_16_0GT)
		qcom_pcie_common_set_16gt_lane_margining(pci);

	/* Enable Link Training state machine */
	if (pcie->cfg->ops->ltssm_enable)
		pcie->cfg->ops->ltssm_enable(pcie);

	return 0;
}

static void qcom_pcie_clear_aspm_l0s(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u16 offset;
	u32 val;

	if (!pcie->cfg->no_l0s)
		return;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);

	dw_pcie_dbi_ro_wr_en(pci);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPM_L0S;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	dw_pcie_dbi_ro_wr_dis(pci);
}

static void qcom_pcie_set_slot_cap(struct dw_pcie *pci)
{
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	dw_pcie_dbi_ro_wr_en(pci);

	/*
	 * Qcom PCIe Root Ports do not support generating command completion
	 * notifications for the Hot-Plug commands. So set the NCCS field to
	 * avoid waiting for the completions.
	 */
	val = readl(pci->dbi_base + offset + PCI_EXP_SLTCAP);
	val |= PCI_EXP_SLTCAP_NCCS;

	/*
	 * Qcom PCIe Root Ports do not support Attention Button, so clear
	 * Attention Button Present in Slot Capabilities.
	 */
	val &= ~PCI_EXP_SLTCAP_ABP;
	writel(val, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	dw_pcie_dbi_ro_wr_dis(pci);
}

static void qcom_pcie_configure_dbi_base(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	if (pci->dbi_phys_addr) {
		/*
		 * PARF_DBI_BASE_ADDR register is in CPU domain and require to
		 * be programmed with CPU physical address.
		 */
		writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf +
							PARF_DBI_BASE_ADDR);
		writel(SLV_ADDR_SPACE_SZ, pcie->parf +
						PARF_SLV_ADDR_SPACE_SIZE);
	}
}

static void qcom_pcie_configure_dbi_atu_base(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	if (pci->dbi_phys_addr) {
		/*
		 * PARF_DBI_BASE_ADDR_V2 and PARF_ATU_BASE_ADDR registers are
		 * in CPU domain and require to be programmed with CPU
		 * physical addresses.
		 */
		writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf +
							PARF_DBI_BASE_ADDR_V2);
		writel(upper_32_bits(pci->dbi_phys_addr), pcie->parf +
						PARF_DBI_BASE_ADDR_V2_HI);

		if (pci->atu_phys_addr) {
			writel(lower_32_bits(pci->atu_phys_addr), pcie->parf +
							PARF_ATU_BASE_ADDR);
			writel(upper_32_bits(pci->atu_phys_addr), pcie->parf +
							PARF_ATU_BASE_ADDR_HI);
		}

		writel(0x0, pcie->parf + PARF_SLV_ADDR_SPACE_SIZE_V2);
		writel(SLV_ADDR_SPACE_SZ, pcie->parf +
					PARF_SLV_ADDR_SPACE_SIZE_V2_HI);
	}
}

static void qcom_pcie_init_outbound_blocker(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;

	/* ECAM base must match the DBI base address */
	writel(lower_32_bits(pci->dbi_phys_addr), pcie->parf + PARF_ECAM_BASE);
	writel(upper_32_bits(pci->dbi_phys_addr), pcie->parf + PARF_ECAM_BASE_HI);

	writel(0, pcie->parf + PARF_BLOCK_SLV_AXI_WR_BASE);
	writel(0, pcie->parf + PARF_BLOCK_SLV_AXI_WR_BASE_HI);
	writel(U32_MAX, pcie->parf + PARF_BLOCK_SLV_AXI_WR_LIMIT);
	writel(U32_MAX, pcie->parf + PARF_BLOCK_SLV_AXI_WR_LIMIT_HI);

	writel(0, pcie->parf + PARF_BLOCK_SLV_AXI_RD_BASE);
	writel(0, pcie->parf + PARF_BLOCK_SLV_AXI_RD_BASE_HI);
	writel(U32_MAX, pcie->parf + PARF_BLOCK_SLV_AXI_RD_LIMIT);
	writel(U32_MAX, pcie->parf + PARF_BLOCK_SLV_AXI_RD_LIMIT_HI);
}

static void qcom_pcie_2_1_0_ltssm_enable(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u32 val;

	if (!pci->elbi_base) {
		dev_err(pci->dev, "ELBI is not present\n");
		return;
	}
	/* enable link training */
	val = readl(pci->elbi_base + ELBI_SYS_CTRL);
	val |= ELBI_SYS_CTRL_LT_ENABLE;
	writel(val, pci->elbi_base + ELBI_SYS_CTRL);
}

static enum dw_pcie_ltssm qcom_pcie_2_1_0_get_ltssm(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u32 val;

	val = readl(pci->elbi_base + ELBI_SYS_STTS);
	return (enum dw_pcie_ltssm)FIELD_GET(ELBI_SYS_STTS_LTSSM_STATE_MASK, val);
}

static int qcom_pcie_get_resources_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	bool is_apq = of_device_is_compatible(dev->of_node, "qcom,pcie-apq8064");
	int ret;

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vdda_phy";
	res->supplies[2].supply = "vdda_refclk";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->resets[0].id = "pci";
	res->resets[1].id = "axi";
	res->resets[2].id = "ahb";
	res->resets[3].id = "por";
	res->resets[4].id = "phy";
	res->resets[5].id = "ext";

	/* ext is optional on APQ8016 */
	res->num_resets = is_apq ? 5 : 6;
	ret = devm_reset_control_bulk_get_exclusive(dev, res->num_resets, res->resets);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	reset_control_bulk_assert(res->num_resets, res->resets);

	writel(1, pcie->parf + PARF_PHY_CTRL);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_init_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	/* reset the PCIe interface as uboot can leave it undefined state */
	ret = reset_control_bulk_assert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = reset_control_bulk_deassert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
		return ret;
	}

	return 0;
}

static int qcom_pcie_post_init_2_1_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_1_0 *res = &pcie->res.v2_1_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	struct device_node *node = dev->of_node;
	u32 val;
	int ret;

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret)
		return ret;

	if (of_device_is_compatible(node, "qcom,pcie-ipq8064") ||
	    of_device_is_compatible(node, "qcom,pcie-ipq8064-v2")) {
		writel(PCS_DEEMPH_TX_DEEMPH_GEN1(24) |
			       PCS_DEEMPH_TX_DEEMPH_GEN2_3_5DB(24) |
			       PCS_DEEMPH_TX_DEEMPH_GEN2_6DB(34),
		       pcie->parf + PARF_PCS_DEEMPH);
		writel(PCS_SWING_TX_SWING_FULL(120) |
			       PCS_SWING_TX_SWING_LOW(120),
		       pcie->parf + PARF_PCS_SWING);
		writel(PHY_RX0_EQ(4), pcie->parf + PARF_CONFIG_BITS);
	}

	if (of_device_is_compatible(node, "qcom,pcie-ipq8064")) {
		/* set TX termination offset */
		val = readl(pcie->parf + PARF_PHY_CTRL);
		val &= ~PHY_CTRL_PHY_TX0_TERM_OFFSET_MASK;
		val |= PHY_CTRL_PHY_TX0_TERM_OFFSET(7);
		writel(val, pcie->parf + PARF_PHY_CTRL);
	}

	/* enable external reference clock */
	val = readl(pcie->parf + PARF_PHY_REFCLK);
	/* USE_PAD is required only for ipq806x */
	if (!of_device_is_compatible(node, "qcom,pcie-apq8064"))
		val &= ~PHY_REFCLK_USE_PAD;
	val |= PHY_REFCLK_SSP_EN;
	writel(val, pcie->parf + PARF_PHY_REFCLK);

	/* wait for clock acquisition */
	usleep_range(1000, 1500);

	/* Set the Max TLP size to 2K, instead of using default of 4K */
	writel(CFG_REMOTE_RD_REQ_BRIDGE_SIZE_2K,
	       pci->dbi_base + AXI_MSTR_RESP_COMP_CTRL0);
	writel(CFG_BRIDGE_SB_INIT,
	       pci->dbi_base + AXI_MSTR_RESP_COMP_CTRL1);

	qcom_pcie_set_slot_cap(pcie->pci);

	return 0;
}

static int qcom_pcie_get_resources_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;

	res->vdda = devm_regulator_get(dev, "vdda");
	if (IS_ERR(res->vdda))
		return PTR_ERR(res->vdda);

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->core = devm_reset_control_get_exclusive(dev, "core");
	return PTR_ERR_OR_ZERO(res->core);
}

static void qcom_pcie_deinit_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;

	reset_control_assert(res->core);
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	regulator_disable(res->vdda);
}

static int qcom_pcie_init_1_0_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_1_0_0 *res = &pcie->res.v1_0_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_deassert(res->core);
	if (ret) {
		dev_err(dev, "cannot deassert core reset\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		goto err_assert_reset;
	}

	ret = regulator_enable(res->vdda);
	if (ret) {
		dev_err(dev, "cannot enable vdda regulator\n");
		goto err_disable_clks;
	}

	return 0;

err_disable_clks:
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
err_assert_reset:
	reset_control_assert(res->core);

	return ret;
}

static int qcom_pcie_post_init_1_0_0(struct qcom_pcie *pcie)
{
	qcom_pcie_configure_dbi_base(pcie);

	if (IS_ENABLED(CONFIG_PCI_MSI)) {
		u32 val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT);

		val |= EN;
		writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT);
	}

	qcom_pcie_set_slot_cap(pcie->pci);

	return 0;
}

static void qcom_pcie_2_3_2_ltssm_enable(struct qcom_pcie *pcie)
{
	u32 val;

	if (pcie->is_usb4) {
		writel(0, pcie->parf + 0x494);
		writel(2, pcie->parf + 0x494);
		writel(0, pcie->parf + 0x494);
		writel(5, pcie->parf + 0x494);
	}

	/* enable link training */
	val = readl(pcie->parf + PARF_LTSSM);
	val |= LTSSM_EN;
	writel(val, pcie->parf + PARF_LTSSM);
}

static int qcom_pcie_get_resources_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vddpe-3v3";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	return 0;
}

static void qcom_pcie_deinit_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	u32 val;

	/* Force PHY to lowest power state*/
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_init_2_3_2(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_2 *res = &pcie->res.v2_3_2;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
		return ret;
	}

	return 0;
}

static int qcom_pcie_post_init_2_3_2(struct qcom_pcie *pcie)
{
	u32 val;

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_base(pcie);

	/* MAC PHY_POWERDOWN MUX DISABLE  */
	val = readl(pcie->parf + PARF_SYS_CTRL);
	val &= ~MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN;
	writel(val, pcie->parf + PARF_SYS_CTRL);

	val = readl(pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	val |= BYPASS;
	writel(val, pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);

	val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
	val |= EN;
	writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);

	qcom_pcie_set_slot_cap(pcie->pci);

	return 0;
}

static int qcom_pcie_get_resources_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	bool is_ipq = of_device_is_compatible(dev->of_node, "qcom,pcie-ipq4019");
	int ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->resets[0].id = "axi_m";
	res->resets[1].id = "axi_s";
	res->resets[2].id = "axi_m_sticky";
	res->resets[3].id = "pipe_sticky";
	res->resets[4].id = "pwr";
	res->resets[5].id = "ahb";
	res->resets[6].id = "pipe";
	res->resets[7].id = "axi_m_vmid";
	res->resets[8].id = "axi_s_xpu";
	res->resets[9].id = "parf";
	res->resets[10].id = "phy";
	res->resets[11].id = "phy_ahb";

	res->num_resets = is_ipq ? 12 : 6;

	ret = devm_reset_control_bulk_get_exclusive(dev, res->num_resets, res->resets);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	u32 val;

	/* Force PHY to lowest power state*/
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	reset_control_bulk_assert(res->num_resets, res->resets);
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_4_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_4_0 *res = &pcie->res.v2_4_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_bulk_assert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	usleep_range(10000, 12000);

	ret = reset_control_bulk_deassert(res->num_resets, res->resets);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		return ret;
	}

	usleep_range(10000, 12000);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		reset_control_bulk_assert(res->num_resets, res->resets);
		return ret;
	}

	return 0;
}

static int qcom_pcie_get_resources_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->rst[0].id = "axi_m";
	res->rst[1].id = "axi_s";
	res->rst[2].id = "pipe";
	res->rst[3].id = "axi_m_sticky";
	res->rst[4].id = "sticky";
	res->rst[5].id = "ahb";
	res->rst[6].id = "sleep";

	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0)
		return ret;

	return 0;
}

static void qcom_pcie_deinit_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	u32 val;

	/* Force PHY to lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_3_3(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_3_3 *res = &pcie->res.v2_3_3;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	ret = reset_control_bulk_assert(ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0) {
		dev_err(dev, "cannot assert resets\n");
		return ret;
	}

	usleep_range(2000, 2500);

	ret = reset_control_bulk_deassert(ARRAY_SIZE(res->rst), res->rst);
	if (ret < 0) {
		dev_err(dev, "cannot deassert resets\n");
		return ret;
	}

	/*
	 * Don't have a way to see if the reset has completed.
	 * Wait for some time.
	 */
	usleep_range(2000, 2500);

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret) {
		dev_err(dev, "cannot prepare/enable clocks\n");
		goto err_assert_resets;
	}

	return 0;

err_assert_resets:
	/*
	 * Not checking for failure, will anyway return
	 * the original failure in 'ret'.
	 */
	reset_control_bulk_assert(ARRAY_SIZE(res->rst), res->rst);

	return ret;
}

static int qcom_pcie_post_init_2_3_3(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	writel(MST_WAKEUP_EN | SLV_WAKEUP_EN | MSTR_ACLK_CGC_DIS
		| SLV_ACLK_CGC_DIS | CORE_CLK_CGC_DIS |
		AUX_PWR_DET | L23_CLK_RMV_DIS | L1_CLK_RMV_DIS,
		pcie->parf + PARF_SYS_CTRL);
	writel(0, pcie->parf + PARF_Q2A_FLUSH);

	writel(PCI_COMMAND_MASTER, pci->dbi_base + PCI_COMMAND);

	dw_pcie_dbi_ro_wr_en(pci);

	writel(PCIE_CAP_SLOT_VAL, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	writel(PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, pci->dbi_base + offset +
		PCI_EXP_DEVCTL2);

	dw_pcie_dbi_ro_wr_dis(pci);

	qcom_pcie_init_outbound_blocker(pcie);

	return 0;
}

static int qcom_pcie_get_resources_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	int ret;

	res->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(res->rst))
		return PTR_ERR(res->rst);

	res->supplies[0].supply = "vdda";
	res->supplies[1].supply = "vddpe-3v3";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(res->supplies),
				      res->supplies);
	if (ret)
		return ret;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	return 0;
}

static int qcom_pcie_init_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	u32 val;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(res->supplies), res->supplies);
	if (ret < 0) {
		dev_err(dev, "cannot enable regulators\n");
		return ret;
	}

	ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
	if (ret < 0)
		goto err_disable_regulators;

	ret = reset_control_assert(res->rst);
	if (ret) {
		dev_err(dev, "reset assert failed (%d)\n", ret);
		goto err_disable_clocks;
	}

	usleep_range(1000, 1500);

	ret = reset_control_deassert(res->rst);
	if (ret) {
		dev_err(dev, "reset deassert failed (%d)\n", ret);
		goto err_disable_clocks;
	}

	/* Wait for reset to complete, required on SM8450 */
	usleep_range(1000, 1500);

	/* configure PCIe to RC mode */
	writel(DEVICE_TYPE_RC, pcie->parf + PARF_DEVICE_TYPE);

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	/* MAC PHY_POWERDOWN MUX DISABLE  */
	val = readl(pcie->parf + PARF_SYS_CTRL);
	val &= ~MAC_PHY_POWERDOWN_IN_P2_D_MUX_EN;
	writel(val, pcie->parf + PARF_SYS_CTRL);

	val = readl(pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	val |= BYPASS;
	writel(val, pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);

	/* Enable L1 and L1SS */
	val = readl(pcie->parf + PARF_PM_CTRL);
	val &= ~REQ_NOT_ENTR_L1;
	writel(val, pcie->parf + PARF_PM_CTRL);

	pci->l1ss_support = true;

	if (pcie->cfg->noc_ensures_ordering) {
		val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
		val &= ~EN;
		writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);

		val = readl(pcie->parf + PARF_AXI_MSTR_RD_HALT_NO_WRITES);
		val &= ~RD_HALT_NO_WRITES_EN;
		writel(val, pcie->parf + PARF_AXI_MSTR_RD_HALT_NO_WRITES);

		val = readl(pcie->parf + PARF_AXI_MSTR_WR_NS_BDF_HALT);
		val &= ~BDF_CHANGE_HALT_EN;
		writel(val, pcie->parf + PARF_AXI_MSTR_WR_NS_BDF_HALT);
	} else {
		val = readl(pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
		val |= EN;
		writel(val, pcie->parf + PARF_AXI_MSTR_WR_ADDR_HALT_V2);
	}

	return 0;
err_disable_clocks:
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
err_disable_regulators:
	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);

	return ret;
}

static int qcom_pcie_post_init_2_7_0(struct qcom_pcie *pcie)
{
	const struct qcom_pcie_cfg *pcie_cfg = pcie->cfg;

	if (pcie_cfg->override_no_snoop)
		writel(WR_NO_SNOOP_OVERRIDE_EN | RD_NO_SNOOP_OVERRIDE_EN,
				pcie->parf + PARF_NO_SNOOP_OVERRIDE);

	qcom_pcie_set_slot_cap(pcie->pci);

	if (pcie->is_usb4) {
		struct dw_pcie *pci = pcie->pci;
		u32 val;

		val = readl(pcie->parf + 0x1b4);
		val = (val & ~0xfff) | 0xf40;
		writel(val, pcie->parf + 0x1b4);

		dw_pcie_dbi_ro_wr_en(pci);

		val = dw_pcie_readl_dbi(pci, 0x644);
		val &= ~BIT(0);
		dw_pcie_writel_dbi(pci, 0x644, val);

		val = dw_pcie_readl_dbi(pci, 0xb90);
		val |= BIT(8);
		dw_pcie_writel_dbi(pci, 0xb90, val);

		val = dw_pcie_readl_dbi(pci, 0xb4c);
		val = (val & ~0xf00) | 0x400;
		dw_pcie_writel_dbi(pci, 0xb4c, val);

		val = dw_pcie_readl_dbi(pci, TIMER_CTRL_MAX_FUNC_NUM);
		val |= 0x7c000;
		dw_pcie_writel_dbi(pci, TIMER_CTRL_MAX_FUNC_NUM, val);

		val = dw_pcie_readl_dbi(pci, 0x71c);
		val = (val & ~0xffff0000) | 0x04000000;
		dw_pcie_writel_dbi(pci, 0x71c, val);

		dw_pcie_dbi_ro_wr_dis(pci);
	}

	qcom_pcie_init_outbound_blocker(pcie);

	return 0;
}

static int qcom_pcie_enable_aspm(struct pci_dev *pdev, void *userdata)
{
	/*
	 * Downstream devices need to be in D0 state before enabling PCI PM
	 * substates.
	 */
	pci_set_power_state_locked(pdev, PCI_D0);
	pci_enable_link_state_locked(pdev, PCIE_LINK_STATE_ALL);

	return 0;
}

static void qcom_pcie_host_post_init_2_7_0(struct qcom_pcie *pcie)
{
	struct dw_pcie_rp *pp = &pcie->pci->pp;

	if (pcie->is_usb4) {
		struct pci_dev *rp;

		list_for_each_entry(rp, &pp->bridge->bus->devices, bus_list)
			pm_runtime_forbid(&rp->dev);
	}

	pci_walk_bus(pp->bridge->bus, qcom_pcie_enable_aspm, NULL);
}

static void qcom_pcie_deinit_2_7_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	u32 val;

	/* Force PHY to lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	clk_bulk_disable_unprepare(res->num_clks, res->clks);

	regulator_bulk_disable(ARRAY_SIZE(res->supplies), res->supplies);
}

static int qcom_pcie_config_sid_1_9_0(struct qcom_pcie *pcie)
{
	void __iomem *bdf_to_sid_base = pcie->parf + PARF_BDF_TO_SID_TABLE_N;
	struct device *dev = pcie->pci->dev;
	struct device_node *iommu_np;
	u8 qcom_pcie_crc8_table[CRC8_TABLE_SIZE];
	const __be32 *map;
	u32 iommu_cells, entry_cells, phandle, smmu_sid_base;
	int i, nr_cells, nr_map, size = 0;
	u32 val;

	map = of_get_property(dev->of_node, "iommu-map", &size);
	if (!map || !size)
		return 0;

	if (size % sizeof(*map)) {
		dev_err(dev, "Malformed iommu-map property\n");
		return -EINVAL;
	}
	nr_cells = size / sizeof(*map);

	/*
	 * Each iommu-map entry is: rid-base (1 cell), phandle (1 cell),
	 * IOMMU specifier (#iommu-cells cells), length (1 cell). Read
	 * #iommu-cells from the IOMMU provider referenced by the first
	 * entry to compute the per-entry stride.
	 */
	phandle = be32_to_cpu(map[1]);
	iommu_np = of_find_node_by_phandle(phandle);
	if (!iommu_np) {
		dev_err(dev, "Failed to find IOMMU node in iommu-map\n");
		return -ENODEV;
	}

	if (of_property_read_u32(iommu_np, "#iommu-cells", &iommu_cells))
		iommu_cells = 1;
	of_node_put(iommu_np);

	entry_cells = 3 + iommu_cells;

	/*
	 * Retain backward compatibility with DTs that describe iommu-map
	 * with 4-cell entries against an IOMMU declaring #iommu-cells = 2,
	 * matching the fallback in drivers/of/base.c::of_check_bad_map().
	 */
	if (iommu_cells == 2 && !(nr_cells % 4)) {
		bool legacy = true;

		for (i = 0; i < nr_cells; i += 4) {
			if (be32_to_cpu(map[i + 1]) != phandle ||
			    be32_to_cpu(map[i + 3]) != 1) {
				legacy = false;
				break;
			}
		}

		if (legacy) {
			dev_warn_once(dev, "iommu-map has 1-cell entries with #iommu-cells=2, using 1-cell\n");
			entry_cells = 4;
		}
	}

	if (nr_cells % entry_cells) {
		dev_err(dev, "Malformed iommu-map property\n");
		return -EINVAL;
	}
	nr_map = nr_cells / entry_cells;

	/* Enable BDF to SID translation by disabling bypass mode (default) */
	val = readl(pcie->parf + PARF_BDF_TO_SID_CFG);
	val &= ~BDF_TO_SID_BYPASS;
	writel(val, pcie->parf + PARF_BDF_TO_SID_CFG);

	crc8_populate_msb(qcom_pcie_crc8_table, QCOM_PCIE_CRC8_POLYNOMIAL);

	/* Registers need to be zero out first */
	memset_io(bdf_to_sid_base, 0, CRC8_TABLE_SIZE * sizeof(u32));

	/* Extract the SMMU SID base from the first entry of iommu-map */
	smmu_sid_base = be32_to_cpu(map[2]);

	/* Look for an available entry to hold the mapping */
	for (i = 0; i < nr_map; i++) {
		u32 bdf = be32_to_cpu(map[i * entry_cells]);
		u32 sid = be32_to_cpu(map[i * entry_cells + 2]);
		__be16 bdf_be = cpu_to_be16(bdf);
		u8 hash;

		hash = crc8(qcom_pcie_crc8_table, (u8 *)&bdf_be, sizeof(bdf_be), 0);

		val = readl(bdf_to_sid_base + hash * sizeof(u32));

		/* If the register is already populated, look for next available entry */
		while (val) {
			u8 current_hash = hash++;
			u8 next_mask = 0xff;

			/* If NEXT field is NULL then update it with next hash */
			if (!(val & next_mask)) {
				val |= (u32)hash;
				writel(val, bdf_to_sid_base + current_hash * sizeof(u32));
			}

			val = readl(bdf_to_sid_base + hash * sizeof(u32));
		}

		/* BDF [31:16] | SID [15:8] | NEXT [7:0] */
		val = bdf << 16 | (sid - smmu_sid_base) << 8 | 0;
		writel(val, bdf_to_sid_base + hash * sizeof(u32));
	}

	return 0;
}

static int qcom_pcie_get_resources_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;

	res->num_clks = devm_clk_bulk_get_all(dev, &res->clks);
	if (res->num_clks < 0) {
		dev_err(dev, "Failed to get clocks\n");
		return res->num_clks;
	}

	res->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(res->rst))
		return PTR_ERR(res->rst);

	return 0;
}

static void qcom_pcie_deinit_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	u32 val;

	/* Force PHY to lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val |= PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	clk_bulk_disable_unprepare(res->num_clks, res->clks);
}

static int qcom_pcie_init_2_9_0(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_9_0 *res = &pcie->res.v2_9_0;
	struct device *dev = pcie->pci->dev;
	int ret;

	ret = reset_control_assert(res->rst);
	if (ret) {
		dev_err(dev, "reset assert failed (%d)\n", ret);
		return ret;
	}

	/*
	 * Delay periods before and after reset deassert are working values
	 * from downstream Codeaurora kernel
	 */
	usleep_range(2000, 2500);

	ret = reset_control_deassert(res->rst);
	if (ret) {
		dev_err(dev, "reset deassert failed (%d)\n", ret);
		return ret;
	}

	usleep_range(2000, 2500);

	return clk_bulk_prepare_enable(res->num_clks, res->clks);
}

static int qcom_pcie_post_init_2_9_0(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;
	int i;

	/* Force PHY out of lowest power state */
	val = readl(pcie->parf + PARF_PHY_CTRL);
	val &= ~PHY_TEST_PWR_DOWN;
	writel(val, pcie->parf + PARF_PHY_CTRL);

	qcom_pcie_configure_dbi_atu_base(pcie);

	writel(DEVICE_TYPE_RC, pcie->parf + PARF_DEVICE_TYPE);
	writel(BYPASS | MSTR_AXI_CLK_EN | AHB_CLK_EN,
		pcie->parf + PARF_MHI_CLOCK_RESET_CTRL);
	writel(GEN3_CTRL_RXEQ_RGRDLESS_RXTS |
		GEN3_CTRL_GEN3_ZRXDC_NONCOMPL,
		pci->dbi_base + GEN3_CTRL);

	writel(MST_WAKEUP_EN | SLV_WAKEUP_EN | MSTR_ACLK_CGC_DIS |
		SLV_ACLK_CGC_DIS | CORE_CLK_CGC_DIS |
		AUX_PWR_DET | L23_CLK_RMV_DIS | L1_CLK_RMV_DIS,
		pcie->parf + PARF_SYS_CTRL);

	writel(0, pcie->parf + PARF_Q2A_FLUSH);

	dw_pcie_dbi_ro_wr_en(pci);

	writel(PCIE_CAP_SLOT_VAL, pci->dbi_base + offset + PCI_EXP_SLTCAP);

	val = readl(pci->dbi_base + offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	writel(val, pci->dbi_base + offset + PCI_EXP_LNKCAP);

	writel(PCI_EXP_DEVCTL2_COMP_TMOUT_DIS, pci->dbi_base + offset +
			PCI_EXP_DEVCTL2);

	dw_pcie_dbi_ro_wr_dis(pci);

	for (i = 0; i < 256; i++)
		writel(0, pcie->parf + PARF_BDF_TO_SID_TABLE_N + (4 * i));

	qcom_pcie_init_outbound_blocker(pcie);

	return 0;
}

static bool qcom_pcie_link_up(struct dw_pcie *pci)
{
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u16 val = readw(pci->dbi_base + offset + PCI_EXP_LNKSTA);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	if (pcie->cesta && val == 0xffff)
		return false;
	return val & PCI_EXP_LNKSTA_DLLLA;
}

static enum dw_pcie_ltssm qcom_pcie_get_ltssm(struct dw_pcie *pci)
{
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	u32 val;

	if (pcie->cfg->ops->get_ltssm)
		return pcie->cfg->ops->get_ltssm(pcie);

	val = readl(pcie->parf + PARF_LTSSM);

	return (enum dw_pcie_ltssm)FIELD_GET(PARF_LTSSM_STATE_MASK, val);
}

static void qcom_pcie_phy_power_off(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, list)
		phy_power_off(port->phy);
}

static int qcom_pcie_phy_power_on(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;
	int ret;

	list_for_each_entry(port, &pcie->ports, list) {
		ret = phy_set_mode_ext(port->phy, PHY_MODE_PCIE, PHY_MODE_PCIE_RC);
		if (ret)
			return ret;

		ret = phy_power_on(port->phy);
		if (ret) {
			qcom_pcie_phy_power_off(pcie);
			return ret;
		}
	}

	return 0;
}

static void qcom_pcie_configure_ports(struct qcom_pcie *pcie)
{
	struct qcom_pcie_port *port;

	list_for_each_entry(port, &pcie->ports, list)
		dw_pcie_program_t_power_on(pcie->pci, port->l1ss_t_power_on);
}

static void qcom_pcie_enable_outbound_blocker(struct qcom_pcie *pcie)
{
	u32 sys_ctrl;

	sys_ctrl = readl(pcie->parf + PARF_SYS_CTRL);
	sys_ctrl |= OUTBOUND_BLOCKER_EN;
	writel(sys_ctrl, pcie->parf + PARF_SYS_CTRL);

	/* Flush the write so the blocker is enabled before this function returns */
	readl(pcie->parf + PARF_SYS_CTRL);
}

static int qcom_cesta_probe(struct platform_device *pdev, struct qcom_pcie *pcie)
{
	struct device *dev = &pdev->dev;
	struct platform_device *tlmm;
	struct device_node *np;
	struct qcom_cesta *cesta;
	struct resource *res;
	int ret;

	if (!IS_ENABLED(CONFIG_PCIE_QCOM_CESTA) || !pcie->cfg->cesta)
		return 0;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pcie_sm");
	if (!res)
		return 0;

	cesta = devm_kzalloc(dev, sizeof(*cesta), GFP_KERNEL);
	if (!cesta)
		return -ENOMEM;
	cesta->data = pcie->cfg->cesta;

	if (resource_size(res) < CESTA_SM_START + 4)
		return -EINVAL;

	/*
	 * The vendor stack never hands a link faster than this to CESTA, and
	 * the hand-off was only validated at that speed. Boards that want
	 * CESTA cap the link with max-link-speed.
	 */
	ret = of_pci_get_max_link_speed(dev->of_node);
	if (ret < 0 || ret > pcie->cfg->cesta->max_link_speed)
		return -EOPNOTSUPP;

	/*
	 * In ST0 CESTA collapses the controller GDSC, which it can only do
	 * once the host has withdrawn its vote: the hand-off needs the HW
	 * mode of the domain. Check for it here rather than on each suspend,
	 * and start from SW mode, which is what the GDSC is in after probe.
	 */
	ret = dev_pm_genpd_set_hwmode(dev, false);
	if (ret)
		return ret;

	cesta->sm = devm_ioremap_resource(dev, res);
	if (IS_ERR(cesta->sm))
		return PTR_ERR(cesta->sm);

	np = of_parse_phandle(dev->of_node, "qcom,crm", 0);
	if (!np)
		return -EINVAL;
	cesta->crm = crm_hw_get(dev, np);
	of_node_put(np);
	if (IS_ERR(cesta->crm))
		return PTR_ERR(cesta->crm);

	cesta->pdc = syscon_regmap_lookup_by_phandle(dev->of_node, "qcom,pcie-pdc");
	if (IS_ERR(cesta->pdc))
		return PTR_ERR(cesta->pdc);

	np = of_parse_phandle(dev->of_node, "qcom,clkreq-tlmm", 0);
	if (!np)
		return -EINVAL;
	/* msm_pin_wake() takes the driver data of an MSM pin controller */
	if (!of_device_is_compatible(np, "qcom,kaanapali-tlmm")) {
		of_node_put(np);
		return -EINVAL;
	}
	tlmm = of_find_device_by_node(np);
	of_node_put(np);
	if (!tlmm)
		return -EPROBE_DEFER;
	if (device_link_add(dev, &tlmm->dev, DL_FLAG_AUTOREMOVE_CONSUMER))
		cesta->tlmm = &tlmm->dev;
	put_device(&tlmm->dev);
	if (!cesta->tlmm || !dev_get_drvdata(cesta->tlmm))
		return -EPROBE_DEFER;

	pcie->cesta = cesta;

	return 0;
}

/*
 * CESTA performance level for the fastest speed the link may train to: 2 for
 * Gen1 and one more per generation. The vendor driver votes it before link
 * training; it covers a link that bandwidth control retrains up later, as
 * nothing here votes again on a speed change.
 */
static u32 qcom_cesta_perf(struct qcom_pcie *pcie)
{
	return CRM_PERF_GEN(pcie->pci->max_link_speed);
}

/* Hand the controller resources to CESTA once the link is up */
static void qcom_cesta_start(struct qcom_pcie *pcie)
{
	struct qcom_cesta *cesta = pcie->cesta;
	const struct qcom_cesta_data *data = cesta->data;
	struct dw_pcie *pci = pcie->pci;
	struct crm_result result;
	unsigned int i;
	u32 val;
	int ret;

	cesta->perf = qcom_cesta_perf(pcie);

	ret = crm_hw_vote_result(cesta->crm, cesta->perf, cesta->perf, 0, &result);
	if (ret) {
		if (result.stage == CRM_REQUESTED)
			cesta->start_pending = result.target;

		/*
		 * Endpoint drivers that probe from now on must not count on
		 * the link being kept through suspend.
		 */
		cesta->released = !cesta->start_pending;
		pci->pp.bridge->suspend_keeps_link = 0;
		pci->pp.bridge->suspend_keeps_link_always = 0;
		dev_warn(pci->dev, "CESTA not started: stage %u target %#x busy %#x: %d\n",
			 result.stage, result.target, result.busy, ret);
		return;
	}

	writel(0, cesta->sm + CESTA_SM_PWR_CTRL);
	writel(0, cesta->sm + CESTA_SM_PWR_MASK);
	for (i = 0; i < ARRAY_SIZE(data->seq); i++)
		writel(data->seq[i], cesta->sm + 4 * i);
	for (i = 0; i < ARRAY_SIZE(data->branch); i++)
		writel(data->branch[i], cesta->sm + CESTA_SM_BRANCH + 4 * i);
	writel(readl(cesta->sm + CESTA_SM_START) | BIT(0),
	       cesta->sm + CESTA_SM_START);

	val = readl(pcie->parf + PARF_CESTA_CFG);
	writel(val | CESTA_CLKREQ_SEL | CESTA_L1SUB_TIMEOUT_EN,
	       pcie->parf + PARF_CESTA_CFG);

	cesta->running = true;
}

/* Software still owns the RC. Drain both switches before any teardown. */
static int qcom_cesta_discharge(struct qcom_cesta *cesta)
{
	struct crm_result result;
	int ret;

	if (cesta->off_pending) {
		ret = crm_hw_confirm_bank(cesta->crm, cesta->off_pending);
	} else {
		ret = crm_hw_confirm_bank(cesta->crm, cesta->start_pending);
		if (ret)
			return ret;

		ret = crm_hw_vote_result(cesta->crm, CRM_PERF_OFF, CRM_PERF_OFF,
					 cesta->start_pending, &result);
		if (ret && result.stage == CRM_REQUESTED)
			cesta->off_pending = result.target;
	}
	if (ret)
		return ret;

	cesta->off_pending = 0;
	cesta->start_pending = 0;
	cesta->released = true;
	return 0;
}

static int qcom_cesta_stop(struct qcom_pcie *pcie)
{
	struct qcom_cesta *cesta = pcie->cesta;
	int ret;

	if (!cesta)
		return 0;
	if (cesta->broken)
		return -EIO;
	if (cesta->start_pending)
		return qcom_cesta_discharge(cesta);
	if (!cesta->running)
		return 0;

	ret = crm_hw_vote(cesta->crm, CRM_PERF_OFF, CRM_PERF_OFF);
	if (ret) {
		cesta->broken = true;
		dev_err(pcie->pci->dev, "CESTA release failed: %d\n", ret);
		return ret;
	}

	/*
	 * CESTA acknowledges the off vote but does not take the controller
	 * back afterwards: the link is no longer kept through suspend.
	 */
	cesta->running = false;
	cesta->released = true;
	pcie->pci->pp.bridge->suspend_keeps_link = 0;
	pcie->pci->pp.bridge->suspend_keeps_link_always = 0;
	return 0;
}

static int qcom_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);
	int ret;

	qcom_pcie_perst_assert(pcie);

	ret = pcie->cfg->ops->init(pcie);
	if (ret)
		return ret;

	ret = qcom_pcie_phy_power_on(pcie);
	if (ret)
		goto err_deinit;

	if (!pci->suspended) {
		ret = pci_pwrctrl_create_devices(pci->dev);
		if (ret)
			goto err_disable_phy;
	}

	if (!pp->skip_pwrctrl_off) {
		ret = pci_pwrctrl_power_on_devices(pci->dev);
		if (ret)
			goto err_pwrctrl_destroy;
	}

	if (pcie->cfg->ops->post_init) {
		ret = pcie->cfg->ops->post_init(pcie);
		if (ret)
			goto err_pwrctrl_power_off;
	}

	qcom_pcie_clear_aspm_l0s(pcie->pci);
	dw_pcie_remove_capability(pcie->pci, PCI_CAP_ID_MSIX);
	dw_pcie_remove_ext_capability(pcie->pci, PCI_EXT_CAP_ID_DPC);

	qcom_pcie_configure_ports(pcie);

	/*
	 * Endpoint drivers read this when they probe, before CESTA starts:
	 * with CESTA the link stays in L1.2 through every system suspend.
	 */
	if (pcie->cesta && !pcie->cesta->released && !pcie->cesta->start_pending) {
		pp->bridge->suspend_keeps_link = 1;
		pp->bridge->suspend_keeps_link_always = 1;
	}

	qcom_pcie_perst_deassert(pcie);

	if (pcie->cfg->ops->config_sid) {
		ret = pcie->cfg->ops->config_sid(pcie);
		if (ret)
			goto err_assert_reset;
	}

	pp->bridge->reset_root_port = qcom_pcie_reset_root_port;
	if (!pp->bridge->bus && pcie->cfg == &cfg_kaanapali &&
	    of_get_pci_domain_nr(pci->dev->of_node) == 0 &&
	    pci->max_link_speed == 2 && pci->num_lanes == 2) {
		pp->bridge->link_speed_ready = qcom_pcie_link_speed_ready;
		pp->bridge->change_link_speed = qcom_pcie_change_link_speed;
	}

	return 0;

err_assert_reset:
	qcom_pcie_perst_assert(pcie);
err_pwrctrl_power_off:
	if (!pp->skip_pwrctrl_off)
		pci_pwrctrl_power_off_devices(pci->dev);
err_pwrctrl_destroy:
	if (ret != -EPROBE_DEFER && !pci->suspended)
		pci_pwrctrl_destroy_devices(pci->dev);
err_disable_phy:
	qcom_pcie_phy_power_off(pcie);
err_deinit:
	if (qcom_cesta_stop(pcie))
		return ret;
	pcie->cfg->ops->deinit(pcie);

	return ret;
}

/* End the keep-link session before any destructive host operation. */
static int qcom_cesta_take_core(struct qcom_pcie *pcie)
{
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	int ret;

	if (!cesta)
		return 0;
	if (cesta->broken || cesta->held || cesta->child)
		return -EBUSY;
	if (cesta->start_pending)
		return qcom_cesta_stop(pcie);
	if (!cesta->hwmode && !cesta->return_pending)
		return 0;

	ret = crm_hw_check_d0(cesta->crm, cesta->perf);
	if (ret)
		return ret;

	cesta->return_pending = true;
	ret = dev_pm_genpd_set_hwmode(dev, false);
	if (ret)
		return ret;
	cesta->hwmode = false;
	ret = dev_pm_genpd_check_hwmode_on(dev, false);
	if (!ret)
		cesta->return_pending = false;
	return ret;
}

static void qcom_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	if (qcom_cesta_take_core(pcie)) {
		dev_err(pci->dev, "Cannot reclaim PCIe power domain for teardown\n");
		return;
	}

	qcom_pcie_perst_assert(pcie);

	if (!pci->pp.skip_pwrctrl_off) {
		/*
		 * No need to destroy pwrctrl devices as this function only
		 * gets called during system suspend as of now.
		 */
		pci_pwrctrl_power_off_devices(pci->dev);
	}

	qcom_pcie_phy_power_off(pcie);
	if (qcom_cesta_stop(pcie))
		return;
	pcie->cfg->ops->deinit(pcie);
}

static void qcom_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct qcom_pcie *pcie = to_qcom_pcie(pci);

	/*
	 * During system suspend, the Qcom RC driver may turn off the
	 * analog circuitry of PHY and remove controller votes to save
	 * power. If the link is in L1SS and the endpoint asserts CLKREQ#
	 * to exit L1SS, the time required to wake the system and restore
	 * the PHY/REFCLK may exceed the L1SS exit timing (L10_REFCLK_ON +
	 * T_COMMONMODE), resulting in Link Down (LDn) and a reset of the
	 * endpoint. Set this flag to indicate this limitation to client
	 * drivers so that they can avoid relying on device state being
	 * preserved during system suspend.
	 */
	pp->bridge->broken_l1ss_resume = true;

	if (pcie->cfg->ops->host_post_init)
		pcie->cfg->ops->host_post_init(pcie);

	/*
	 * CESTA needs a running link: it takes over in the state the link
	 * is in, and the CRM vote does not complete before the PHY is up.
	 */
	if (pcie->cesta && !pcie->cesta->running && !pcie->cesta->released &&
	    !pcie->cesta->start_pending && dw_pcie_link_up(pci))
		qcom_cesta_start(pcie);
}

static void qcom_pcie_host_pme_turn_off(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);

	writel(ELBI_SYS_CTRL_PME_TURNOFF_MSG, pci->elbi_base + ELBI_SYS_CTRL);
}

static const struct dw_pcie_host_ops qcom_pcie_dw_ops = {
	.init		= qcom_pcie_host_init,
	.deinit		= qcom_pcie_host_deinit,
	.post_init	= qcom_pcie_host_post_init,
	.pme_turn_off	= qcom_pcie_host_pme_turn_off,
};

/* Qcom IP rev.: 2.1.0	Synopsys IP rev.: 4.01a */
static const struct qcom_pcie_ops ops_2_1_0 = {
	.get_resources = qcom_pcie_get_resources_2_1_0,
	.init = qcom_pcie_init_2_1_0,
	.post_init = qcom_pcie_post_init_2_1_0,
	.deinit = qcom_pcie_deinit_2_1_0,
	.ltssm_enable = qcom_pcie_2_1_0_ltssm_enable,
	.get_ltssm = qcom_pcie_2_1_0_get_ltssm,
};

/* Qcom IP rev.: 1.0.0	Synopsys IP rev.: 4.11a */
static const struct qcom_pcie_ops ops_1_0_0 = {
	.get_resources = qcom_pcie_get_resources_1_0_0,
	.init = qcom_pcie_init_1_0_0,
	.post_init = qcom_pcie_post_init_1_0_0,
	.deinit = qcom_pcie_deinit_1_0_0,
	.ltssm_enable = qcom_pcie_2_1_0_ltssm_enable,
	.get_ltssm = qcom_pcie_2_1_0_get_ltssm,
};

/* Qcom IP rev.: 2.3.2	Synopsys IP rev.: 4.21a */
static const struct qcom_pcie_ops ops_2_3_2 = {
	.get_resources = qcom_pcie_get_resources_2_3_2,
	.init = qcom_pcie_init_2_3_2,
	.post_init = qcom_pcie_post_init_2_3_2,
	.deinit = qcom_pcie_deinit_2_3_2,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.4.0	Synopsys IP rev.: 4.20a */
static const struct qcom_pcie_ops ops_2_4_0 = {
	.get_resources = qcom_pcie_get_resources_2_4_0,
	.init = qcom_pcie_init_2_4_0,
	.post_init = qcom_pcie_post_init_2_3_2,
	.deinit = qcom_pcie_deinit_2_4_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.3.3	Synopsys IP rev.: 4.30a */
static const struct qcom_pcie_ops ops_2_3_3 = {
	.get_resources = qcom_pcie_get_resources_2_3_3,
	.init = qcom_pcie_init_2_3_3,
	.post_init = qcom_pcie_post_init_2_3_3,
	.deinit = qcom_pcie_deinit_2_3_3,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.7.0	Synopsys IP rev.: 4.30a */
static const struct qcom_pcie_ops ops_2_7_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 1.9.0 */
static const struct qcom_pcie_ops ops_1_9_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.host_post_init = qcom_pcie_host_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
	.config_sid = qcom_pcie_config_sid_1_9_0,
};

/* Qcom IP rev.: 1.21.0  Synopsys IP rev.: 5.60a */
static const struct qcom_pcie_ops ops_1_21_0 = {
	.get_resources = qcom_pcie_get_resources_2_7_0,
	.init = qcom_pcie_init_2_7_0,
	.post_init = qcom_pcie_post_init_2_7_0,
	.host_post_init = qcom_pcie_host_post_init_2_7_0,
	.deinit = qcom_pcie_deinit_2_7_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

/* Qcom IP rev.: 2.9.0  Synopsys IP rev.: 5.00a */
static const struct qcom_pcie_ops ops_2_9_0 = {
	.get_resources = qcom_pcie_get_resources_2_9_0,
	.init = qcom_pcie_init_2_9_0,
	.post_init = qcom_pcie_post_init_2_9_0,
	.deinit = qcom_pcie_deinit_2_9_0,
	.ltssm_enable = qcom_pcie_2_3_2_ltssm_enable,
};

static const struct qcom_pcie_cfg cfg_1_0_0 = {
	.ops = &ops_1_0_0,
};

static const struct qcom_pcie_cfg cfg_1_9_0 = {
	.ops = &ops_1_9_0,
};

static const struct qcom_cesta_data kaanapali_cesta = {
	.seq = {
		0x1c018081, 0x70074002, 0x50028000, 0x28007003, 0x80804002,
		0x70021c01, 0x18002802, 0x70005000, 0x10004000, 0x80814002,
		0x18001c01, 0x1c018080, 0x00001000,
	},
	.branch = { 0x04, 0x1c, 0x24, 0x2c },
	.clkreq_pin = 103,
	.pdc_mux = 63,
	.pdc_irq = 10,
	.l1ss_timeout_us = 5000,
	.max_link_speed = 2,
};

static const struct qcom_pcie_cfg cfg_kaanapali = {
	.ops = &ops_1_9_0,
	.cesta = &kaanapali_cesta,
};

static const struct qcom_pcie_cfg cfg_1_34_0 = {
	.ops = &ops_1_9_0,
	.override_no_snoop = true,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_2_1_0 = {
	.ops = &ops_2_1_0,
};

static const struct qcom_pcie_cfg cfg_2_3_2 = {
	.ops = &ops_2_3_2,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_2_3_3 = {
	.ops = &ops_2_3_3,
};

static const struct qcom_pcie_cfg cfg_2_4_0 = {
	.ops = &ops_2_4_0,
};

static const struct qcom_pcie_cfg cfg_2_7_0 = {
	.ops = &ops_2_7_0,
};

static const struct qcom_pcie_cfg cfg_2_9_0 = {
	.ops = &ops_2_9_0,
};

static const struct qcom_pcie_cfg cfg_sc8280xp = {
	.ops = &ops_1_21_0,
	.no_l0s = true,
};

static const struct qcom_pcie_cfg cfg_glymur = {
	.ops = &ops_1_21_0,
	.no_l0s = true,
	.noc_ensures_ordering = true,
};

static const struct qcom_pcie_cfg cfg_fw_managed = {
	.firmware_managed = true,
};

static const struct dw_pcie_ops dw_pcie_ops = {
	.link_up = qcom_pcie_link_up,
	.start_link = qcom_pcie_start_link,
	.get_ltssm = qcom_pcie_get_ltssm,
};

static int qcom_pcie_icc_init(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	int ret;

	pcie->icc_mem = devm_of_icc_get(pci->dev, "pcie-mem");
	if (IS_ERR(pcie->icc_mem))
		return PTR_ERR(pcie->icc_mem);

	pcie->icc_cpu = devm_of_icc_get(pci->dev, "cpu-pcie");
	if (IS_ERR(pcie->icc_cpu))
		return PTR_ERR(pcie->icc_cpu);
	/*
	 * Some Qualcomm platforms require interconnect bandwidth constraints
	 * to be set before enabling interconnect clocks.
	 *
	 * Set an initial peak bandwidth corresponding to single-lane Gen 1
	 * for the pcie-mem path.
	 */
	ret = icc_set_bw(pcie->icc_mem, 0, QCOM_PCIE_LINK_SPEED_TO_BW(1));
	if (ret) {
		dev_err(pci->dev, "Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
			ret);
		return ret;
	}

	/*
	 * Since the CPU-PCIe path is only used for activities like register
	 * access of the host controller and endpoint Config/BAR space access,
	 * HW team has recommended to use a minimal bandwidth of 1KBps just to
	 * keep the path active.
	 */
	ret = icc_set_bw(pcie->icc_cpu, 0, kBps_to_icc(1));
	if (ret) {
		dev_err(pci->dev, "Failed to set bandwidth for CPU-PCIe interconnect path: %d\n",
			ret);
		icc_set_bw(pcie->icc_mem, 0, 0);
		return ret;
	}

	return 0;
}

static int qcom_pcie_set_link_vote(struct qcom_pcie *pcie, u32 speed, u32 width)
{
	struct dw_pcie *pci = pcie->pci;
	struct dev_pm_opp_key key = {};
	unsigned long freq_kbps;
	struct dev_pm_opp *opp;
	int ret = 0, freq_mbps;

	if (pcie->icc_mem) {
		ret = icc_set_bw(pcie->icc_mem, 0,
				 width * QCOM_PCIE_LINK_SPEED_TO_BW(speed));
		if (ret) {
			dev_err(pci->dev, "Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
				ret);
		}
	} else if (pcie->use_pm_opp) {
		freq_mbps = pcie_dev_speed_mbps(pcie_get_link_speed(speed));
		if (freq_mbps < 0)
			return freq_mbps;

		freq_kbps = freq_mbps * KILO;
		opp = dev_pm_opp_find_level_exact(pci->dev, speed);
		if (IS_ERR(opp)) {
			 /* opp-level is not defined use only frequency */
			opp = dev_pm_opp_find_freq_exact(pci->dev, freq_kbps * width,
							 true);
		} else {
			/* put opp-level OPP */
			dev_pm_opp_put(opp);

			key.freq = freq_kbps * width;
			key.level = speed;
			key.bw = 0;
			opp = dev_pm_opp_find_key_exact(pci->dev, &key, true);
		}
		if (IS_ERR(opp))
			return PTR_ERR(opp);
		ret = dev_pm_opp_set_opp(pci->dev, opp);
		if (ret)
			dev_err(pci->dev, "Failed to set OPP for freq (%lu): %d\n",
				freq_kbps * width, ret);
		dev_pm_opp_put(opp);
	}

	return ret;
}

static int qcom_pcie_vote_from_status(struct qcom_pcie *pcie, u16 status)
{
	u32 width, speed;

	if (status == 0xffff)
		return -EIO;
	if (!(status & PCI_EXP_LNKSTA_DLLLA))
		return -ENOLINK;

	speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, status);
	width = FIELD_GET(PCI_EXP_LNKSTA_NLW, status);

	/* Also applies when restoring the operating point after CESTA. */
	if (pcie->pci->pp.bridge->change_link_speed &&
	    ((status & PCI_EXP_LNKSTA_LT) || !speed || speed > 2 || !width || width > 2))
		return -EAGAIN;

	return qcom_pcie_set_link_vote(pcie, speed, width);
}

static int qcom_pcie_icc_opp_update(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 offset, status;

	if (pci->pp.bridge->change_link_speed && pcie->reset_failed)
		return -EIO;

	offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	if (!offset)
		return -ENODEV;
	status = readw(pci->dbi_base + offset + PCI_EXP_LNKSTA);

	return qcom_pcie_vote_from_status(pcie, status);
}

static int qcom_pcie_set_max_opp(struct device *dev)
{
	unsigned long max_freq = ULONG_MAX;
	struct dev_pm_opp *opp;
	int ret;

	opp = dev_pm_opp_find_freq_floor(dev, &max_freq);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	ret = dev_pm_opp_set_opp(dev, opp);
	dev_pm_opp_put(opp);

	return ret;
}

/*
 * Qcom PCIe controllers only support one Root Port per controller instance. So
 * this function ignores the 'pci_dev' associated with the Root Port and just
 * resets the host bridge, which in turn resets the Root Port also.
 */
static int qcom_pcie_reset_root_port(struct pci_host_bridge *bridge,
				  struct pci_dev *pdev)
{
	struct device *dev = bridge->dev.parent;
	struct qcom_pcie *pcie = dev_get_drvdata(dev);
	struct dw_pcie *pci = pcie->pci;
	struct dw_pcie_rp *pp = &pci->pp;
	u32 val;
	int ret;

	guard(mutex)(&pcie->reset_lock);

	ret = qcom_cesta_take_core(pcie);
	if (ret)
		return ret;

	val = readl(pcie->parf + PARF_LTSSM);
	if (val & FLUSH_MODE) {
		/* Wait for the pending transactions to be completed */
		ret = readl_relaxed_poll_timeout(pcie->parf + PARF_STATUS, val,
						 val & FLUSH_COMPLETED, 10,
						 FLUSH_TIMEOUT_US);
		if (ret) {
			dev_err(dev, "Flush completion failed: %d\n", ret);
			return ret;
		}

		/* Clear the FLUSH_MODE to allow the core to be reset */
		val = readl(pcie->parf + PARF_LTSSM);
		val |= SW_CLEAR_FLUSH_MODE;
		writel(val, pcie->parf + PARF_LTSSM);

		/* Wait for the FLUSH_MODE to clear */
		ret = readl_relaxed_poll_timeout(pcie->parf + PARF_LTSSM, val,
						 !(val & FLUSH_MODE), 10,
						 FLUSH_TIMEOUT_US);
		if (ret) {
			dev_err(dev, "Flush mode clear failed: %d\n", ret);
			return ret;
		}
	}

	/* Reset can retrain at Gen2 x2 even after a successful downshift. */
	if (bridge->change_link_speed) {
		if (!pcie->use_pm_opp && !pcie->icc_mem)
			return -EOPNOTSUPP;
		ret = qcom_pcie_set_link_vote(pcie, 2, 2);
		if (ret)
			return ret;
	}

	/* Do not access DBI after a failed destructive reset. */
	pcie->reset_failed = true;
	qcom_pcie_host_deinit(pp);
	if (pcie->cesta && pcie->cesta->broken)
		return -EIO;

	ret = qcom_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "Host init failed\n");
		return ret;
	}

	ret = dw_pcie_setup_rc(pp);
	if (ret)
		return ret;

	/*
	 * Re-enable global IRQ events as the PARF_INT_ALL_MASK register is
	 * non-sticky.
	 */
	if (pcie->global_irq)
		writel_relaxed(PARF_INT_ALL_LINK_DOWN | PARF_INT_MSI_DEV_0_7,
				pcie->parf + PARF_INT_ALL_MASK);

	qcom_pcie_start_link(pci);

	if (!pcie->is_usb4) {
		ret = dw_pcie_wait_for_link(pci);
		/* This linkdown might have been a hot-unplug */
		if (ret == -ENODEV)
			ret = 0;
		if (ret)
			return ret;
	}

	pcie->reset_failed = false;
	dev_dbg(dev, "Root Port reset completed\n");

	return 0;
}

static int qcom_pcie_link_transition_count(struct seq_file *s, void *data)
{
	struct qcom_pcie *pcie = (struct qcom_pcie *)dev_get_drvdata(s->private);

	seq_printf(s, "L0s transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L0S));

	seq_printf(s, "L1 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L1));

	seq_printf(s, "L1.1 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L1));

	seq_printf(s, "L1.2 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_AUX_CLK_IN_L1SUB_L2));

	seq_printf(s, "L2 transition count: %u\n",
		   readl_relaxed(pcie->mhi + PARF_DEBUG_CNT_PM_LINKST_IN_L2));

	return 0;
}

static void qcom_pcie_init_debugfs(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	struct device *dev = pci->dev;
	char *name;

	name = devm_kasprintf(dev, GFP_KERNEL, "%pOFP", dev->of_node);
	if (!name)
		return;

	pcie->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_devm_seqfile(dev, "link_transition_count", pcie->debugfs,
				    qcom_pcie_link_transition_count);
}

static irqreturn_t qcom_pcie_global_irq_thread(int irq, void *data)
{
	struct qcom_pcie *pcie = data;
	struct dw_pcie_rp *pp = &pcie->pci->pp;
	struct device *dev = pcie->pci->dev;
	struct pci_dev *port;
	unsigned long status;

	if (pcie->cesta && (pcie->cesta->broken || pcie->cesta->child))
		return IRQ_HANDLED;

	status = readl_relaxed(pcie->parf + PARF_INT_ALL_STATUS);

	writel_relaxed(status, pcie->parf + PARF_INT_ALL_CLEAR);

	if (test_and_clear_bit(INT_ALL_LINK_DOWN, &status)) {
		dev_dbg(dev, "Received Link down event\n");

		mutex_lock(&pcie->reset_lock);
		qcom_pcie_enable_outbound_blocker(pcie);
		mutex_unlock(&pcie->reset_lock);

		for_each_pci_bridge(port, pp->bridge->bus) {
			if (pci_pcie_type(port) == PCI_EXP_TYPE_ROOT_PORT)
				pci_host_handle_link_down(port);
		}
	}

	return IRQ_HANDLED;
}

static void qcom_pci_free_msi(void *ptr)
{
	struct dw_pcie_rp *pp = (struct dw_pcie_rp *)ptr;

	if (pp && pp->use_imsi_rx)
		dw_pcie_free_msi(pp);
}

static int qcom_pcie_ecam_host_init(struct pci_config_window *cfg)
{
	struct device *dev = cfg->parent;
	struct dw_pcie_rp *pp;
	struct dw_pcie *pci;
	int ret;

	pci = devm_kzalloc_obj(dev, *pci);
	if (!pci)
		return -ENOMEM;

	pci->dev = dev;
	pp = &pci->pp;
	pci->dbi_base = cfg->win;
	pp->num_vectors = MSI_DEF_NUM_VECTORS;

	/*
	 * dw_pcie_msi_host_init() is called directly here, bypassing
	 * dw_pcie_host_init() where pp->lock is normally initialized.
	 */
	raw_spin_lock_init(&pp->lock);

	pp->use_imsi_rx = !pci_host_of_has_msi_map(dev);
	if (pp->use_imsi_rx) {
		ret = dw_pcie_msi_host_init(pp);
		if (ret)
			return ret;
	}

	dw_pcie_msi_init(pp);

	return devm_add_action_or_reset(dev, qcom_pci_free_msi, pp);
}

static const struct pci_ecam_ops pci_qcom_ecam_ops = {
	.init		= qcom_pcie_ecam_host_init,
	.pci_ops	= {
		.map_bus	= pci_ecam_map_bus,
		.read		= pci_generic_config_read,
		.write		= pci_generic_config_write,
	}
};

/* Check if @node is a child of @dev in DT */
static bool qcom_pcie_is_child_node(struct device *dev,
				    struct device_node *node)
{
	struct device_node *parent;

	for (parent = of_get_parent(node); parent;
	     parent = of_get_next_parent(parent)) {
		if (parent == dev->of_node) {
			of_node_put(parent);
			return true;
		}
	}

	return false;
}

/* Collect PERST# GPIOs from PCI bridge nodes depth-first, starting at @np */
static int qcom_pcie_parse_perst(struct qcom_pcie *pcie,
				 struct qcom_pcie_port *port,
				 struct device_node *np)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_perst *perst;
	struct device_node *gpio_np;
	struct gpio_desc *reset;
	int ret;

	if (pcie->reset) {
		dev_warn_once(dev,
			      "Reusing PERST# from Root Complex node. DT needs to be fixed!\n");
		reset = pcie->reset;
		goto skip_perst_parsing;
	}

	if (!of_find_property(np, "reset-gpios", NULL))
		goto parse_child_node;

	/*
	 * Skip GPIOs provided by a PCIe device which is a child of the Root
	 * Complex (e.g., a PCIe switch with GPIO controller capability). Such
	 * controllers won't be available at RC probe time and their PERST#
	 * should be controlled by the respective PCI client driver
	 * implementation.
	 */
	gpio_np = of_parse_phandle(np, "reset-gpios", 0);
	if (!gpio_np) {
		dev_err(dev, "Failed to parse GPIO provider\n");
		return -EINVAL;
	}

	if (qcom_pcie_is_child_node(dev, gpio_np)) {
		of_node_put(gpio_np);
		goto parse_child_node;
	}
	of_node_put(gpio_np);

	reset = devm_fwnode_gpiod_get(dev, of_fwnode_handle(np), "reset",
				      GPIOD_OUT_HIGH, "PERST#");
	if (IS_ERR(reset)) {
		/*
		 * FIXME: GPIOLIB currently supports exclusive GPIO access only.
		 * Non exclusive access is broken. But shared PERST# requires
		 * non-exclusive access. So once GPIOLIB properly supports it,
		 * implement it here.
		 */
		if (PTR_ERR(reset) == -EBUSY)
			dev_err(dev, "Shared PERST# is not supported\n");

		return PTR_ERR(reset);
	}

skip_perst_parsing:
	perst = devm_kzalloc_obj(dev, *perst);
	if (!perst)
		return -ENOMEM;

	INIT_LIST_HEAD(&perst->list);
	perst->desc = reset;
	list_add_tail(&perst->list, &port->perst);

parse_child_node:
	for_each_available_child_of_node_scoped(np, child) {
		if (!of_node_is_type(child, "pci"))
			continue;

		ret = qcom_pcie_parse_perst(pcie, port, child);
		if (ret)
			return ret;
	}

	return 0;
}

static int qcom_pcie_parse_port(struct qcom_pcie *pcie, struct device_node *node)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	struct phy *phy;
	int ret;

	phy = devm_of_phy_optional_get(dev, node, NULL);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	port = devm_kzalloc_obj(dev, *port);
	if (!port)
		return -ENOMEM;

	ret = phy_init(phy);
	if (ret)
		return ret;

	INIT_LIST_HEAD(&port->perst);

	ret = qcom_pcie_parse_perst(pcie, port, node);
	if (ret)
		return ret;

	/* TODO: Move to DWC core after multi Root Port support is added */
	of_property_read_u32(node, "t-power-on-us", &port->l1ss_t_power_on);

	if (of_property_present(node, "usb4-host-interface"))
		pcie->is_usb4 = true;

	port->phy = phy;
	INIT_LIST_HEAD(&port->list);
	list_add_tail(&port->list, &pcie->ports);

	return 0;
}

static int qcom_pcie_parse_ports(struct qcom_pcie *pcie)
{
	struct qcom_pcie_perst *perst, *tmp_perst;
	struct qcom_pcie_port *port, *tmp_port;
	struct device *dev = pcie->pci->dev;
	int ret = -ENODEV;

	if (of_find_property(dev->of_node, "perst-gpios", NULL)) {
		pcie->reset = devm_gpiod_get_optional(dev, "perst",
						      GPIOD_OUT_HIGH);
		if (IS_ERR(pcie->reset))
			return PTR_ERR(pcie->reset);
	}

	for_each_available_child_of_node_scoped(dev->of_node, of_port) {
		if (!of_node_is_type(of_port, "pci"))
			continue;
		ret = qcom_pcie_parse_port(pcie, of_port);
		if (ret)
			goto err_port_del;
	}

	return ret;

err_port_del:
	list_for_each_entry_safe(port, tmp_port, &pcie->ports, list) {
		list_for_each_entry_safe(perst, tmp_perst, &port->perst, list)
			list_del(&perst->list);
		phy_exit(port->phy);
		list_del(&port->list);
	}

	return ret;
}

static int qcom_pcie_parse_legacy_binding(struct qcom_pcie *pcie)
{
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_perst *perst;
	struct qcom_pcie_port *port;
	struct phy *phy;
	int ret;

	phy = devm_phy_optional_get(dev, "pciephy");
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	ret = phy_init(phy);
	if (ret)
		return ret;

	port = devm_kzalloc_obj(dev, *port);
	if (!port)
		return -ENOMEM;

	perst = devm_kzalloc_obj(dev, *perst);
	if (!perst)
		return -ENOMEM;

	port->phy = phy;
	INIT_LIST_HEAD(&port->list);
	list_add_tail(&port->list, &pcie->ports);

	perst->desc = pcie->reset;
	INIT_LIST_HEAD(&port->perst);
	INIT_LIST_HEAD(&perst->list);
	list_add_tail(&perst->list, &port->perst);

	return 0;
}

/* WAKE# during the way into suspend aborts it, like one in suspend. */
static irqreturn_t qcom_pcie_wake_irq(int irq, void *data)
{
	struct qcom_pcie *pcie = data;

	if (READ_ONCE(pcie->wake_armed))
		pm_system_wakeup();

	return IRQ_HANDLED;
}

static int qcom_pcie_probe(struct platform_device *pdev)
{
	struct qcom_pcie_perst *perst, *tmp_perst;
	struct qcom_pcie_port *port, *tmp_port;
	const struct qcom_pcie_cfg *pcie_cfg;
	struct device *dev = &pdev->dev;
	struct qcom_pcie *pcie;
	struct dw_pcie_rp *pp;
	struct resource *res;
	struct gpio_desc *wake;
	struct dw_pcie *pci;
	int ret, irq;

	pcie_cfg = of_device_get_match_data(dev);
	if (!pcie_cfg) {
		dev_err(dev, "No platform data\n");
		return -ENODATA;
	}

	if (!pcie_cfg->firmware_managed && !pcie_cfg->ops) {
		dev_err(dev, "No platform ops\n");
		return -ENODATA;
	}

	pm_runtime_enable(dev);
	ret = pm_runtime_get_sync(dev);
	if (ret < 0)
		goto err_pm_runtime_put;

	if (pcie_cfg->firmware_managed) {
		struct pci_host_bridge *bridge;
		struct pci_config_window *cfg;

		bridge = devm_pci_alloc_host_bridge(dev, 0);
		if (!bridge) {
			ret = -ENOMEM;
			goto err_pm_runtime_put;
		}

		/* Parse and map our ECAM configuration space area */
		cfg = pci_host_common_ecam_create(dev, bridge,
				&pci_qcom_ecam_ops);
		if (IS_ERR(cfg)) {
			ret = PTR_ERR(cfg);
			goto err_pm_runtime_put;
		}

		bridge->sysdata = cfg;
		bridge->ops = (struct pci_ops *)&pci_qcom_ecam_ops.pci_ops;
		bridge->msi_domain = true;

		ret = pci_host_probe(bridge);
		if (ret)
			goto err_pm_runtime_put;

		return 0;
	}

	pcie = devm_kzalloc_obj(dev, *pcie);
	if (!pcie) {
		ret = -ENOMEM;
		goto err_pm_runtime_put;
	}

	pci = devm_kzalloc_obj(dev, *pci);
	if (!pci) {
		ret = -ENOMEM;
		goto err_pm_runtime_put;
	}

	INIT_LIST_HEAD(&pcie->ports);

	ret = devm_mutex_init(dev, &pcie->reset_lock);
	if (ret)
		goto err_pm_runtime_put;

	pci->dev = dev;
	pci->ops = &dw_pcie_ops;
	pp = &pci->pp;

	pcie->pci = pci;

	pcie->cfg = pcie_cfg;

	pcie->parf = devm_platform_ioremap_resource_byname(pdev, "parf");
	if (IS_ERR(pcie->parf)) {
		ret = PTR_ERR(pcie->parf);
		goto err_pm_runtime_put;
	}

	/* Without CESTA the link is only not held through suspend */
	ret = qcom_cesta_probe(pdev, pcie);
	if (ret == -EPROBE_DEFER)
		goto err_pm_runtime_put;
	if (ret && ret != -EOPNOTSUPP)
		dev_warn(dev, "CESTA not available: %d\n", ret);

	/* MHI region is optional */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "mhi");
	if (res) {
		pcie->mhi = devm_ioremap_resource(dev, res);
		if (IS_ERR(pcie->mhi)) {
			ret = PTR_ERR(pcie->mhi);
			goto err_pm_runtime_put;
		}
	}

	/* OPP table is optional */
	ret = devm_pm_opp_of_add_table(dev);
	if (ret && ret != -ENODEV) {
		dev_err_probe(dev, ret, "Failed to add OPP table\n");
		goto err_pm_runtime_put;
	}

	/*
	 * Before the PCIe link is initialized, vote for highest OPP in the OPP
	 * table, so that we are voting for maximum voltage corner for the
	 * link to come up in maximum supported speed. At the end of the
	 * probe(), OPP will be updated using qcom_pcie_icc_opp_update().
	 */
	if (!ret) {
		ret = qcom_pcie_set_max_opp(dev);
		if (ret) {
			dev_err_probe(dev, ret, "Failed to set max OPP\n");
			goto err_pm_runtime_put;
		}

		pcie->use_pm_opp = true;
	} else {
		/* Skip ICC init if OPP is supported as it is handled by OPP */
		ret = qcom_pcie_icc_init(pcie);
		if (ret)
			goto err_pm_runtime_put;
	}

	ret = pcie->cfg->ops->get_resources(pcie);
	if (ret)
		goto err_pm_runtime_put;

	pp->ops = &qcom_pcie_dw_ops;

	ret = qcom_pcie_parse_ports(pcie);
	if (ret) {
		if (ret != -ENODEV) {
			dev_err_probe(pci->dev, ret,
				      "Failed to parse Root Port: %d\n", ret);
			goto err_pm_runtime_put;
		}

		/*
		 * In the case of properties not populated in Root Port node,
		 * fallback to the legacy method of parsing the Host Bridge
		 * node. This is to maintain DT backwards compatibility.
		 */
		ret = qcom_pcie_parse_legacy_binding(pcie);
		if (ret)
			goto err_pm_runtime_put;
	}

	platform_set_drvdata(pdev, pcie);

	pcie->drv_id = -1;
	if (of_property_read_bool(dev->of_node, "qcom,drv-supported"))
		pcie->drv_id = of_get_pci_domain_nr(dev->of_node);

	/* WAKE# wakes the system while the ADSP holds the link (PCIe DRV). */
	wake = devm_gpiod_get_optional(dev, "wake", GPIOD_IN);
	if (!IS_ERR_OR_NULL(wake)) {
		irq = gpiod_to_irq(wake);
		if (irq > 0 && !devm_request_irq(dev, irq, qcom_pcie_wake_irq,
						 IRQF_TRIGGER_FALLING,
						 "qcom_pcie_wake", pcie))
			pcie->wake_irq = irq;
	}

	ret = dw_pcie_host_init(pp);
	if (!ret && pcie->drv_id >= 0)
		pp->bridge->suspend_keeps_link = 1;
	if (ret) {
		dev_err_probe(dev, ret, "cannot initialize host\n");
		goto err_phy_exit;
	}

	irq = platform_get_irq_byname_optional(pdev, "global");
	if (irq > 0) {
		const char *name;

		name = devm_kasprintf(dev, GFP_KERNEL, "qcom_pcie_global_irq%d",
				      pci_domain_nr(pp->bridge->bus));
		if (!name) {
			ret = -ENOMEM;
			goto err_host_deinit;
		}

		ret = devm_request_threaded_irq(&pdev->dev, irq, NULL,
						qcom_pcie_global_irq_thread,
						IRQF_ONESHOT, name, pcie);
		if (ret) {
			dev_err_probe(&pdev->dev, ret,
				      "Failed to request Global IRQ\n");
			goto err_host_deinit;
		}

		writel_relaxed(PARF_INT_ALL_LINK_DOWN | PARF_INT_MSI_DEV_0_7,
				pcie->parf + PARF_INT_ALL_MASK);

		pcie->global_irq = irq;
	}

	/* Enumeration precedes CESTA startup and the initial link vote. */
	if (pp->bridge->change_link_speed) {
		guard(mutex)(&pcie->reset_lock);

		ret = qcom_pcie_icc_opp_update(pcie);
		pcie->speed_ready = !ret;
	} else {
		qcom_pcie_icc_opp_update(pcie);
	}

	/*
	 * The PARF debug counters behind this file are read without waking
	 * the link, which has reset the SoC with the link idle in L1.2.
	 */
	if (pcie->mhi && !pcie->cesta)
		qcom_pcie_init_debugfs(pcie);

	return 0;

err_host_deinit:
	dw_pcie_host_deinit(pp);
err_phy_exit:
	list_for_each_entry_safe(port, tmp_port, &pcie->ports, list) {
		list_for_each_entry_safe(perst, tmp_perst, &port->perst, list)
			list_del(&perst->list);
		phy_exit(port->phy);
		list_del(&port->list);
	}
err_pm_runtime_put:
	pm_runtime_put(dev);
	pm_runtime_disable(dev);

	return ret;
}

/*
 * PCIe DRV: while the system sleeps, the ADSP holds the link in L1.2 and
 * votes the clocks, power and bandwidth the link needs whenever the endpoint
 * wakes it. The host hands the link over on the "pcie_drv" rpmsg channel and
 * drops all of its own votes, so a Wi-Fi chip armed for wake stays connected
 * while CX and XO collapse.
 */
#define QCOM_PCIE_DRV_MSG_ACK			0xa
#define QCOM_PCIE_DRV_MSG_CMD			0xc
#define QCOM_PCIE_DRV_CMD_ENABLE		0xc0000000
#define QCOM_PCIE_DRV_CMD_DISABLE		0xc0000001
#define QCOM_PCIE_DRV_CMD_ENABLE_L1SS_SLEEP	0xc0000005
#define QCOM_PCIE_DRV_CMD_DISABLE_L1SS_SLEEP	0xc0000006
#define QCOM_PCIE_DRV_L1SS_TIMEOUT_MS		5
#define QCOM_PCIE_DRV_ACK_TIMEOUT_MS		250
#define QCOM_PCIE_DRV_SEQ_RESERVED		0xffff

struct qcom_pcie_drv_header {
	__le16 major;
	__le16 minor;
	__le16 msg_id;
	__le16 seq;
	__le16 reply_seq;
	__le16 payload_size;
	__le32 dev_id;
	u8 reserved[8];
} __packed;

struct qcom_pcie_drv_msg {
	struct qcom_pcie_drv_header hdr;
	__le32 dword[4];
} __packed;

static struct {
	struct mutex lock;
	struct rpmsg_device *rpdev;
	struct completion ack;
	u16 seq;
	u16 reply_seq;
	u32 status;
} qcom_pcie_drv = {
	.lock = __MUTEX_INITIALIZER(qcom_pcie_drv.lock),
	.ack = COMPLETION_INITIALIZER(qcom_pcie_drv.ack),
};

static int qcom_pcie_drv_send(struct qcom_pcie *pcie, u32 cmd)
{
	struct qcom_pcie_drv_msg msg = {};
	int ret;

	mutex_lock(&qcom_pcie_drv.lock);
	if (!qcom_pcie_drv.rpdev) {
		ret = -ENODEV;
		goto out;
	}

	reinit_completion(&qcom_pcie_drv.ack);
	qcom_pcie_drv.reply_seq = qcom_pcie_drv.seq++;
	if (qcom_pcie_drv.seq == QCOM_PCIE_DRV_SEQ_RESERVED)
		qcom_pcie_drv.seq = 0;

	msg.hdr.major = cpu_to_le16(1);
	msg.hdr.minor = cpu_to_le16(0);
	msg.hdr.msg_id = cpu_to_le16(QCOM_PCIE_DRV_MSG_CMD);
	msg.hdr.seq = cpu_to_le16(qcom_pcie_drv.reply_seq);
	msg.hdr.payload_size = cpu_to_le16(sizeof(msg.dword));
	msg.hdr.dev_id = cpu_to_le32(pcie->drv_id);
	msg.dword[0] = cpu_to_le32(cmd);
	msg.dword[1] = cpu_to_le32(pcie->drv_id);
	if (cmd == QCOM_PCIE_DRV_CMD_ENABLE ||
	    cmd == QCOM_PCIE_DRV_CMD_ENABLE_L1SS_SLEEP)
		msg.dword[2] = cpu_to_le32(QCOM_PCIE_DRV_L1SS_TIMEOUT_MS);

	ret = rpmsg_send(qcom_pcie_drv.rpdev->ept, &msg, sizeof(msg));
	if (ret)
		goto out;

	if (!wait_for_completion_timeout(&qcom_pcie_drv.ack,
				msecs_to_jiffies(QCOM_PCIE_DRV_ACK_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	else if (qcom_pcie_drv.status)
		ret = -EIO;
out:
	mutex_unlock(&qcom_pcie_drv.lock);
	if (ret)
		dev_err(pcie->pci->dev, "DRV command %#x failed: %d\n", cmd, ret);

	return ret;
}

static int qcom_pcie_drv_callback(struct rpmsg_device *rpdev, void *data,
				  int len, void *priv, u32 src)
{
	struct qcom_pcie_drv_header *hdr = data;
	__le32 *status = data + sizeof(*hdr);

	if (len < sizeof(*hdr) + sizeof(*status) ||
	    le16_to_cpu(hdr->msg_id) != QCOM_PCIE_DRV_MSG_ACK ||
	    le16_to_cpu(hdr->payload_size) != sizeof(*status)) {
		dev_warn_ratelimited(&rpdev->dev, "unexpected message\n");
		return 0;
	}

	/* A late reply to a command that timed out is dropped. */
	if (le16_to_cpu(hdr->reply_seq) != READ_ONCE(qcom_pcie_drv.reply_seq))
		return 0;

	qcom_pcie_drv.status = le32_to_cpu(*status);
	complete(&qcom_pcie_drv.ack);

	return 0;
}

static int qcom_pcie_drv_probe(struct rpmsg_device *rpdev)
{
	mutex_lock(&qcom_pcie_drv.lock);
	qcom_pcie_drv.rpdev = rpdev;
	mutex_unlock(&qcom_pcie_drv.lock);

	return 0;
}

static void qcom_pcie_drv_remove(struct rpmsg_device *rpdev)
{
	mutex_lock(&qcom_pcie_drv.lock);
	qcom_pcie_drv.rpdev = NULL;
	mutex_unlock(&qcom_pcie_drv.lock);
}

static const struct rpmsg_device_id qcom_pcie_drv_id_table[] = {
	{ .name = "pcie_drv" },
	{ }
};

static struct rpmsg_driver qcom_pcie_drv_driver = {
	.probe = qcom_pcie_drv_probe,
	.remove = qcom_pcie_drv_remove,
	.callback = qcom_pcie_drv_callback,
	.id_table = qcom_pcie_drv_id_table,
	.drv = {
		.name = "qcom-pcie-drv",
	},
};

static int qcom_pcie_wake_armed_one(struct pci_dev *pdev, void *data)
{
	bool *armed = data;

	if (!pci_is_bridge(pdev) && pdev->dev.driver &&
	    device_may_wakeup(&pdev->dev)) {
		*armed = true;
		return 1;
	}

	return 0;
}

/* An endpoint that must wake the system keeps its link. */
static bool qcom_pcie_wake_armed(struct qcom_pcie *pcie)
{
	struct pci_host_bridge *bridge = pcie->pci->pp.bridge;
	bool armed = false;

	if (bridge && bridge->bus)
		pci_walk_bus(bridge->bus, qcom_pcie_wake_armed_one, &armed);

	return armed;
}

static int qcom_pcie_drv_suspend(struct qcom_pcie *pcie)
{
	union phy_notify enter = { .pcie_state = PHY_PCIE_DRV_ENTER };
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct dw_pcie *pci = pcie->pci;
	struct qcom_pcie_port *port;
	int ret;

	if (pcie->drv_id < 0 ||
	    pcie->cfg->ops->get_resources != qcom_pcie_get_resources_2_7_0 ||
	    !dw_pcie_link_up(pci) || !qcom_pcie_wake_armed(pcie))
		return -EOPNOTSUPP;

	ret = qcom_pcie_drv_send(pcie, QCOM_PCIE_DRV_CMD_ENABLE);
	if (ret)
		return ret;

	/* The ADSP owns the link: no DBI or config access from here on. */
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	list_for_each_entry(port, &pcie->ports, list)
		phy_notify_state(port->phy, enter);

	icc_disable(pcie->icc_mem);
	icc_disable(pcie->icc_cpu);
	if (pcie->use_pm_opp)
		dev_pm_opp_set_opp(pci->dev, NULL);

	pcie->drv_active = true;

	/* Without it the link only stays in L1.2 longer; not fatal. */
	qcom_pcie_drv_send(pcie, QCOM_PCIE_DRV_CMD_ENABLE_L1SS_SLEEP);

	return 0;
}

static int qcom_pcie_drv_resume(struct qcom_pcie *pcie)
{
	union phy_notify exit = { .pcie_state = PHY_PCIE_DRV_EXIT };
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct device *dev = pcie->pci->dev;
	struct qcom_pcie_port *port;
	int ret;

	pcie->drv_active = false;

	ret = qcom_pcie_drv_send(pcie, QCOM_PCIE_DRV_CMD_DISABLE_L1SS_SLEEP);

	if (pcie->use_pm_opp)
		qcom_pcie_set_max_opp(dev);
	icc_enable(pcie->icc_cpu);
	icc_enable(pcie->icc_mem);

	list_for_each_entry(port, &pcie->ports, list)
		phy_notify_state(port->phy, exit);
	if (clk_bulk_prepare_enable(res->num_clks, res->clks))
		dev_err(dev, "Failed to enable clocks after DRV\n");

	/* An ADSP that lost the hand-off (restarted) has nothing to return. */
	if (!ret)
		ret = qcom_pcie_drv_send(pcie, QCOM_PCIE_DRV_CMD_DISABLE);

	qcom_pcie_icc_opp_update(pcie);

	return ret;
}

/* CLKREQ# reaches CESTA through the PCIe PDC while the host sleeps */
static int qcom_cesta_route_wake(struct qcom_pcie *pcie, bool enable)
{
	struct qcom_cesta *cesta = pcie->cesta;
	const struct qcom_cesta_data *data = cesta->data;
	int ret;

	if (!enable) {
		int mux, pin;

		/* Mask first, then unwind both routes even on a partial failure. */
		ret = regmap_write(cesta->pdc, PCIE_PDC_IRQ_CFG(data->pdc_irq),
				   PCIE_PDC_EDGE_FALLING);
		mux = regmap_write(cesta->pdc, PCIE_PDC_IRQ_SELECT, 0);
		pin = msm_pin_wake(cesta->tlmm, data->clkreq_pin, false);
		return ret ?: mux ?: pin;
	}

	ret = msm_pin_wake(cesta->tlmm, data->clkreq_pin, true);
	if (ret)
		return ret;
	ret = regmap_write(cesta->pdc, PCIE_PDC_IRQ_SELECT, data->pdc_mux);
	if (ret)
		return ret;

	return regmap_write(cesta->pdc, PCIE_PDC_IRQ_CFG(data->pdc_irq),
			    PCIE_PDC_EDGE_FALLING | PCIE_PDC_IRQ_ENABLE);
}

static void qcom_cesta_set_l1ss_timer(struct qcom_pcie *pcie, bool enable)
{
	u32 ticks;

	if (!enable) {
		writel(0, pcie->parf + PARF_L1SUB_AHB_CLK_MAX_TIMER);
		return;
	}

	/* 20 ticks per microsecond, the count the vendor driver programs */
	ticks = pcie->cesta->data->l1ss_timeout_us * 20;
	writel(L1SUB_TIMER_RESET, pcie->parf + PARF_L1SUB_AHB_CLK_MAX_TIMER);
	writel(L1SUB_TIMER_RESET | FIELD_PREP(L1SUB_TIMER_COUNT, ticks),
	       pcie->parf + PARF_L1SUB_AHB_CLK_MAX_TIMER);
}

/* Only the single-port, externally routed MSI topology is supported. */
static int qcom_cesta_notify(struct qcom_pcie *pcie, enum phy_pcie_state state)
{
	union phy_notify notify = { .pcie_state = state };
	struct qcom_pcie_port *port;

	if (!list_is_singular(&pcie->ports))
		return -EOPNOTSUPP;
	port = list_first_entry(&pcie->ports, struct qcom_pcie_port, list);
	if (!port->phy || !port->phy->ops->notify_phystate)
		return -EOPNOTSUPP;

	return phy_notify_state(port->phy, notify);
}

static void __iomem *qcom_cesta_no_config(struct pci_bus *bus, unsigned int devfn,
					 int where)
{
	return NULL;
}

static struct pci_ops qcom_cesta_blocked_ops = {
	.map_bus = qcom_cesta_no_config,
	.read = pci_generic_config_read,
	.write = pci_generic_config_write,
};

/*
 * System noirq: the children and the threaded global IRQ are quiesced.
 * Drain config cycles and close both buses under the same PCI lock. Do not
 * replace another driver's ops or allow a switch below the Root Port.
 */
static int qcom_cesta_block(struct qcom_pcie *pcie)
{
	struct dw_pcie_rp *pp = &pcie->pci->pp;
	struct pci_bus *root = pp->bridge->bus, *child;
	struct qcom_cesta *cesta = pcie->cesta;
	unsigned long flags;
	int ret = -EBUSY;

	if (IS_ENABLED(CONFIG_PCI_LOCKLESS_CONFIG) || pp->use_imsi_rx || pp->ecam_enabled)
		return -EOPNOTSUPP;

	down_read(&pci_bus_sem);
	if (!list_is_singular(&root->children))
		goto out;
	child = list_first_entry(&root->children, struct pci_bus, node);
	if (!list_empty(&child->children) || !list_is_singular(&child->devices))
		goto out;

	raw_spin_lock_irqsave(&pci_lock, flags);
	if (root->ops == pp->bridge->ops && child->ops == pp->bridge->child_ops) {
		cesta->child = child;
		get_device(&child->dev);
		root->ops = &qcom_cesta_blocked_ops;
		child->ops = &qcom_cesta_blocked_ops;
		ret = 0;
	}
	raw_spin_unlock_irqrestore(&pci_lock, flags);
out:
	up_read(&pci_bus_sem);
	return ret;
}

static int qcom_cesta_unblock(struct qcom_pcie *pcie)
{
	struct pci_host_bridge *bridge = pcie->pci->pp.bridge;
	struct pci_bus *root = bridge->bus, *child = pcie->cesta->child;
	unsigned long flags;
	int ret = -EBUSY;

	raw_spin_lock_irqsave(&pci_lock, flags);
	if (root->ops == &qcom_cesta_blocked_ops && child->ops == &qcom_cesta_blocked_ops) {
		root->ops = bridge->ops;
		child->ops = bridge->child_ops;
		ret = 0;
	}
	raw_spin_unlock_irqrestore(&pci_lock, flags);
	if (!ret) {
		pcie->cesta->child = NULL;
		put_device(&child->dev);
	}
	return ret;
}

static int qcom_cesta_fail(struct qcom_pcie *pcie, int error)
{
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;

	cesta->broken = true;
	cesta->held = false;
	if (cesta->child) {
		put_device(&cesta->child->dev);
		cesta->child = NULL;
	}
	if (pcie->global_irq)
		disable_irq_nosync(pcie->global_irq);
	if (cesta->routed && qcom_cesta_route_wake(pcie, false))
		dev_err(dev, "Failed to release CLKREQ wake route\n");
	dev_err(dev, "CESTA: host access not confirmed: %d\n", error);
	return error;
}

static int qcom_cesta_step(struct qcom_pcie *pcie, enum crm_step step,
			   enum crm_stage *stage)
{
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	struct crm_result result;
	int ret;

	ret = crm_hw_transition(cesta->crm, step, cesta->perf, &result);
	if (stage)
		*stage = result.stage;
	if (result.polls)
		dev_dbg(dev, "CRM guard: %u polls, %llu ns\n", result.polls, result.elapsed_ns);
	if (ret)
		dev_err(dev, "CRM step %u stage %u target %#x busy %#x: %d\n",
			step, result.stage, result.target, result.busy, ret);
	return ret;
}

static int qcom_cesta_wait_link(struct qcom_pcie *pcie, u16 *lnksta)
{
	struct dw_pcie *pci = pcie->pci;
	u16 mask = PCI_EXP_LNKSTA_DLLLA;
	u16 status;
	int ret;

	/* For a link vote, wait for training to finish even if DLLLA is set. */
	if (lnksta && pci->pp.bridge->change_link_speed) {
		if (pcie->reset_failed)
			return -EIO;
		mask |= PCI_EXP_LNKSTA_LT;
	}

	ret = readw_poll_timeout_atomic(pci->dbi_base + pcie->cesta->lnksta, status,
					status == 0xffff ||
					(status & mask) == PCI_EXP_LNKSTA_DLLLA,
					10, 10000);
	if (ret)
		return ret;
	if (status == 0xffff)
		return -EIO;

	if (lnksta)
		*lnksta = status;

	return 0;
}

static int qcom_cesta_confirm(struct qcom_pcie *pcie)
{
	struct qcom_cesta *cesta = pcie->cesta;
	int ret;

	ret = crm_hw_check_d0(cesta->crm, cesta->perf);
	if (ret)
		return ret;

	return dev_pm_genpd_check_hwmode_on(pcie->pci->dev, cesta->hwmode);
}

static int qcom_pcie_speed_status(struct pci_dev *port, u16 target, u8 requested_width,
				  bool after)
{
	u32 speed, width;
	u16 status;

	if (pcie_capability_read_word(port, PCI_EXP_LNKSTA, &status) || status == 0xffff)
		return -EIO;

	speed = FIELD_GET(PCI_EXP_LNKSTA_CLS, status);
	width = FIELD_GET(PCI_EXP_LNKSTA_NLW, status);
	dev_dbg(&port->dev, "%s: Gen%u x%u, requested Gen%u x%u (LnkSta %#x)\n",
		after ? "after" : "before", speed, width, target, requested_width, status);
	if (!(status & PCI_EXP_LNKSTA_DLLLA))
		return -ENOLINK;
	if (status & PCI_EXP_LNKSTA_LT)
		return -EBUSY;
	if (!speed || speed > 2 || !width || width > 2 || width != requested_width ||
	    (after && speed != target))
		return -EAGAIN;

	return 0;
}

/* Under reset_lock; do not touch config space or wake hardware at probe. */
static bool qcom_pcie_speed_available(struct qcom_pcie *pcie, struct pci_dev *port)
{
	struct qcom_cesta *cesta = pcie->cesta;

	if (!pcie->speed_ready || pcie->speed_suspended || pcie->reset_failed ||
	    pcie->pci->suspended || pcie->drv_active || port->current_state != PCI_D0 ||
	    (!pcie->use_pm_opp && !pcie->icc_mem))
		return false;

	return !cesta || !(cesta->broken || cesta->held || cesta->child ||
			   cesta->start_pending || cesta->off_pending || cesta->return_pending);
}

static bool qcom_pcie_link_speed_ready(struct pci_dev *port)
{
	struct pci_host_bridge *bridge = pci_find_host_bridge(port->bus);
	struct qcom_pcie *pcie = dev_get_drvdata(bridge->dev.parent);
	bool ready;

	if (!pcie || !mutex_trylock(&pcie->reset_lock))
		return false;

	ready = qcom_pcie_speed_available(pcie, port);
	mutex_unlock(&pcie->reset_lock);
	return ready;
}

/* The caller holds the PCI bus read, bandwidth and ASPM locks, in order. */
static int qcom_pcie_change_link_speed(struct pci_dev *port, struct pci_dev *ep,
				       u16 target, u8 requested_width, bool use_lt,
				       int (*change)(struct pci_dev *, u16, bool))
{
	struct pci_host_bridge *bridge = pci_find_host_bridge(port->bus);
	struct qcom_pcie *pcie = dev_get_drvdata(bridge->dev.parent);
	struct qcom_cesta *cesta = pcie->cesta;
	int ret, status;

	if (!ep || pci_upstream_bridge(ep) != port || !target || target > 2)
		return -EINVAL;

	guard(mutex)(&pcie->reset_lock);
	if (!qcom_pcie_speed_available(pcie, port) || ep->current_state != PCI_D0)
		return -EBUSY;

	if (cesta && cesta->running) {
		ret = qcom_cesta_confirm(pcie);
		if (ret)
			return ret;
	}

	ret = qcom_pcie_speed_status(port, target, requested_width, false);
	if (ret)
		return ret;

	/* Cover either direction and any width negotiated during retrain. */
	ret = qcom_pcie_set_link_vote(pcie, 2, 2);
	if (ret)
		return ret;

	ret = change(port, target, use_lt);

	/* Keep the Gen2 x2 vote unless the new operating point is certain. */
	status = qcom_pcie_speed_status(port, target, requested_width, true);
	if (ret || status || (target == 2 && requested_width == 2))
		return ret ?: status;

	return qcom_pcie_set_link_vote(pcie, target, requested_width);
}

/* Restore only the resources that entry attempted to release. */
static int qcom_cesta_reclaim(struct qcom_pcie *pcie, bool abort)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	u16 status;
	int ret;

	if (cesta->opp_off) {
		ret = qcom_pcie_set_max_opp(dev);
		if (ret)
			goto fail;
		cesta->opp_off = false;
	}
	if (cesta->cpu_off) {
		ret = icc_enable(pcie->icc_cpu);
		if (ret)
			goto fail;
		cesta->cpu_off = false;
	}
	if (cesta->mem_off) {
		ret = icc_enable(pcie->icc_mem);
		if (ret)
			goto fail;
		cesta->mem_off = false;
	}
	if (cesta->bw_off) {
		ret = qcom_cesta_step(pcie, CRM_EXIT_BW, NULL);
		if (ret)
			goto fail;
		cesta->bw_off = false;
	}
	if (cesta->mapped) {
		ret = qcom_cesta_step(pcie, CRM_EXIT_D0, NULL);
		if (ret)
			goto fail;
		cesta->mapped = false;
	} else {
		ret = crm_hw_check_d0(cesta->crm, cesta->perf);
		if (ret)
			goto fail;
	}
	ret = dev_pm_genpd_check_hwmode_on(dev, true);
	if (ret)
		goto fail;
	if (cesta->clks_off) {
		ret = clk_bulk_prepare_enable(res->num_clks, res->clks);
		if (ret)
			goto fail;
		cesta->clks_off = false;
	}
	ret = qcom_cesta_notify(pcie, abort ? PHY_PCIE_CESTA_ABORT : PHY_PCIE_CESTA_EXIT);
	if (ret) {
		/* QMP tracks partial votes. Never replay a CRM request here. */
		dev_warn(dev, "PHY restore failed: %d, rechecking D0\n", ret);
		ret = qcom_cesta_confirm(pcie);
		if (ret)
			goto fail;
		ret = qcom_cesta_notify(pcie, abort ? PHY_PCIE_CESTA_ABORT : PHY_PCIE_CESTA_EXIT);
		if (ret)
			goto fail;
	}
	qcom_cesta_set_l1ss_timer(pcie, false);
	ret = qcom_cesta_route_wake(pcie, false);
	if (ret)
		goto fail;
	cesta->routed = false;
	ret = qcom_cesta_wait_link(pcie, &status);
	if (ret)
		goto fail;
	ret = qcom_pcie_vote_from_status(pcie, status);
	if (ret)
		goto fail;
	ret = qcom_cesta_unblock(pcie);
	if (ret)
		goto fail;
	cesta->held = false;
	return 0;
fail:
	return qcom_cesta_fail(pcie, ret);
}

static int qcom_cesta_suspend(struct qcom_pcie *pcie)
{
	struct qcom_pcie_resources_2_7_0 *res = &pcie->res.v2_7_0;
	struct qcom_cesta *cesta = pcie->cesta;
	struct device *dev = pcie->pci->dev;
	enum crm_stage stage;
	int ret, err;

	ret = qcom_cesta_wait_link(pcie, NULL);
	if (ret)
		goto fail;
	ret = qcom_cesta_notify(pcie, PHY_PCIE_CESTA_PREPARE);
	if (ret) {
		err = qcom_cesta_unblock(pcie);
		return err ? qcom_cesta_fail(pcie, err) : ret;
	}

	qcom_cesta_set_l1ss_timer(pcie, true);
	cesta->routed = true;
	ret = qcom_cesta_route_wake(pcie, true);
	if (ret)
		goto abort;

	ret = qcom_cesta_step(pcie, CRM_ENTER_MAP, &stage);
	if (ret)
		goto entry_error;
	cesta->mapped = true;
	clk_bulk_disable_unprepare(res->num_clks, res->clks);
	cesta->clks_off = true;
	ret = qcom_cesta_notify(pcie, PHY_PCIE_CESTA_ENTER);
	if (ret)
		goto abort;
	ret = qcom_cesta_step(pcie, CRM_ENTER_BW, &stage);
	if (ret)
		goto entry_error;
	cesta->bw_off = true;

	/* ICC changes its enable flag even if applying bandwidth fails. */
	cesta->mem_off = true;
	ret = icc_disable(pcie->icc_mem);
	if (ret)
		goto abort;
	cesta->cpu_off = true;
	ret = icc_disable(pcie->icc_cpu);
	if (ret)
		goto abort;
	if (pcie->use_pm_opp) {
		cesta->opp_off = true;
		ret = dev_pm_opp_set_opp(dev, NULL);
		if (ret)
			goto abort;
	}
	cesta->held = true;
	return 0;

entry_error:
	/* Never counter-vote a switch that could still complete. */
	if (stage != CRM_PRECHECK)
		goto fail;
abort:
	err = qcom_cesta_reclaim(pcie, true);
	if (err)
		dev_err(dev, "CESTA rollback failed: %d (entry %d)\n", err, ret);
	return ret;
fail:
	return qcom_cesta_fail(pcie, ret);
}

struct qcom_pcie_ep_scan {
	bool kept;
	bool dropped;
};

static int qcom_pcie_ep_scan_one(struct pci_dev *pdev, void *data)
{
	struct qcom_pcie_ep_scan *scan = data;

	if (pci_is_bridge(pdev))
		return 0;

	/*
	 * Outside s2idle the PCI core has already marked an endpoint that was
	 * left in D0 as PCI_UNKNOWN.
	 */
	if (pdev->dev.driver && (pdev->current_state == PCI_D0 ||
				 pdev->current_state == PCI_UNKNOWN))
		scan->kept = true;
	else
		scan->dropped = true;

	return 0;
}

static int qcom_cesta_link(struct qcom_pcie *pcie)
{
	struct dw_pcie *pci = pcie->pci;
	u16 cap, status;

	cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	if (!cap)
		return -ENODEV;
	pcie->cesta->lnksta = cap + PCI_EXP_LNKSTA;
	status = readw(pci->dbi_base + pcie->cesta->lnksta);
	if (status == 0xffff)
		return -EIO;

	return !!(status & PCI_EXP_LNKSTA_DLLLA);
}

static int qcom_cesta_begin(struct qcom_pcie *pcie)
{
	struct qcom_cesta *cesta = pcie->cesta;
	int ret;

	if (cesta->hwmode)
		return 0;

	ret = dev_pm_genpd_set_hwmode(pcie->pci->dev, true);
	if (ret)
		return ret;
	cesta->hwmode = true;

	/* Never force a software vote if the new owner cannot confirm D0. */
	return qcom_cesta_confirm(pcie);
}

/*
 * Once CESTA runs the controller, the link stays with it through s2idle,
 * whether or not an endpoint is armed for wakeup: CESTA does not take a
 * controller back after an off vote. Only a link to endpoints that their
 * drivers keep running in D0 may be handed over, though, as CESTA cannot
 * hold a link to an endpoint that was powered down. A link with no endpoint
 * kept running is torn down as without CESTA, which releases CESTA for good;
 * an endpoint kept running whose link cannot be handed over fails the
 * suspend, as tearing its link down would leave it in D0 without one.
 *
 * Return: 1 to tear the link down, 0 or an error otherwise.
 */
static int qcom_cesta_suspend_noirq(struct qcom_pcie *pcie)
{
	struct qcom_pcie_ep_scan scan = {};
	struct qcom_cesta *cesta = pcie->cesta;
	int ret;

	if (cesta->broken)
		return -EIO;
	if (cesta->return_pending) {
		ret = qcom_cesta_take_core(pcie);
		if (ret)
			return ret;
	}

	pci_walk_bus(pcie->pci->pp.bridge->bus, qcom_pcie_ep_scan_one, &scan);
	if (!scan.kept) {
		if (!cesta->running)
			return 1;
		ret = qcom_cesta_confirm(pcie);
		if (ret)
			return ret;
		ret = qcom_cesta_link(pcie);
		return ret < 0 ? ret : 1;
	}
	if (!cesta->running || scan.dropped || pm_suspend_target_state != PM_SUSPEND_TO_IDLE)
		return -EBUSY;
	if (cesta->perf != CRM_PERF_GEN(2))
		return -EOPNOTSUPP;

	/* Quiesce config before changing ownership, with link IRQs suspended. */
	ret = qcom_cesta_block(pcie);
	if (ret)
		return ret;
	ret = qcom_cesta_confirm(pcie);
	if (ret)
		return qcom_cesta_fail(pcie, ret);
	ret = qcom_cesta_link(pcie);
	if (ret <= 0)
		return qcom_cesta_fail(pcie, ret ?: -ENOLINK);
	ret = qcom_cesta_begin(pcie);
	if (ret)
		return qcom_cesta_fail(pcie, ret);

	return qcom_cesta_suspend(pcie);
}

static int qcom_pcie_suspend(struct device *dev)
{
	struct qcom_pcie *pcie = dev_get_drvdata(dev);

	/* Drain retrains before noirq handoff; never nest pci_walk_bus(). */
	if (pcie && pcie->pci->pp.bridge->change_link_speed) {
		guard(mutex)(&pcie->reset_lock);
		pcie->speed_suspended = true;
	}

	if (pcie && pcie->wake_irq > 0 && qcom_pcie_wake_armed(pcie))
		pcie->wake_armed = !enable_irq_wake(pcie->wake_irq);

	return 0;
}

static int qcom_pcie_resume(struct device *dev)
{
	struct qcom_pcie *pcie = dev_get_drvdata(dev);

	if (pcie && pcie->wake_armed) {
		disable_irq_wake(pcie->wake_irq);
		pcie->wake_armed = false;
	}

	if (pcie && pcie->pci->pp.bridge->change_link_speed) {
		guard(mutex)(&pcie->reset_lock);
		pcie->speed_suspended = false;
	}

	return 0;
}

static int qcom_pcie_suspend_noirq(struct device *dev)
{
	struct qcom_pcie *pcie;
	int ret = 0;
	const struct qcom_pcie_cfg *pcie_cfg = of_device_get_match_data(dev);

	if (pcie_cfg && pcie_cfg->firmware_managed)
		return 0;

	pcie = dev_get_drvdata(dev);
	if (!pcie)
		return 0;

	if (pcie->cesta) {
		ret = qcom_cesta_suspend_noirq(pcie);
		if (ret <= 0)
			return ret;
		ret = qcom_cesta_take_core(pcie);
		if (ret)
			return ret;
	}

	if (!qcom_pcie_drv_suspend(pcie))
		return 0;

	ret = dw_pcie_suspend_noirq(pcie->pci);
	if (ret)
		return ret;
	if (pcie->cesta && pcie->cesta->broken)
		return -EIO;

	if (pcie->pci->suspended) {
		ret = icc_disable(pcie->icc_mem);
		if (ret)
			dev_err(dev, "Failed to disable PCIe-MEM interconnect path: %d\n", ret);

		ret = icc_disable(pcie->icc_cpu);
		if (ret)
			dev_err(dev, "Failed to disable CPU-PCIe interconnect path: %d\n", ret);

		if (pcie->use_pm_opp)
			dev_pm_opp_set_opp(pcie->pci->dev, NULL);
	} else {
		/*
		 * Set minimum bandwidth required to keep data path
		 * functional during suspend.
		 */
		if (pcie->icc_mem) {
			ret = icc_set_bw(pcie->icc_mem, 0, kBps_to_icc(1));
			if (ret) {
				dev_err(dev,
					"Failed to set bandwidth for PCIe-MEM interconnect path: %d\n",
					ret);
				return ret;
			}
		}

		/*
		 * Only disable CPU-PCIe interconnect path if the suspend
		 * is non-S2RAM.  On some platforms, DBI access can happen
		 * very late during S2RAM and a non-active CPU-PCIe
		 * interconnect path may lead to NoC error.
		 */
		if (pm_suspend_target_state != PM_SUSPEND_MEM) {
			ret = icc_disable(pcie->icc_cpu);
			if (ret)
				dev_err(dev, "Failed to disable CPU-PCIe interconnect path: %d\n",
					ret);

			if (pcie->use_pm_opp)
				dev_pm_opp_set_opp(pcie->pci->dev, NULL);
		}
	}
	return ret;
}

static int qcom_pcie_resume_noirq(struct device *dev)
{
	struct qcom_pcie *pcie;
	int ret;
	const struct qcom_pcie_cfg *pcie_cfg = of_device_get_match_data(dev);

	if (pcie_cfg && pcie_cfg->firmware_managed)
		return 0;

	pcie = dev_get_drvdata(dev);
	if (!pcie)
		return 0;

	if (pcie->cesta && pcie->cesta->broken)
		return -EIO;
	if (pcie->cesta && pcie->cesta->held)
		return qcom_cesta_reclaim(pcie, false);

	if (pcie->drv_active)
		return qcom_pcie_drv_resume(pcie);

	if (pcie->pci->suspended) {
		if (pcie->use_pm_opp) {
			ret = qcom_pcie_set_max_opp(dev);
			if (ret) {
				dev_err(dev, "Failed to set max OPP: %d\n", ret);
				return ret;
			}
		}

		ret = icc_enable(pcie->icc_cpu);
		if (ret) {
			dev_err(dev, "Failed to enable CPU-PCIe interconnect path: %d\n", ret);
			return ret;
		}

		ret = icc_enable(pcie->icc_mem);
		if (ret) {
			dev_err(dev, "Failed to enable PCIe-MEM interconnect path: %d\n", ret);
			goto disable_icc_cpu;
		}

		/*
		 * Ignore -ENODEV & -EIO here since it is expected when no
		 * endpoint is connected to the PCIe link.
		 */
		ret = dw_pcie_resume_noirq(pcie->pci);
		if (ret && ret != -ENODEV && ret != -EIO)
			goto disable_icc_mem;
	} else {
		if (pm_suspend_target_state != PM_SUSPEND_MEM) {
			if (pcie->use_pm_opp) {
				ret = qcom_pcie_set_max_opp(dev);
				if (ret) {
					dev_err(dev, "Failed to set max OPP: %d\n", ret);
					return ret;
				}
			}

			ret = icc_enable(pcie->icc_cpu);
			if (ret) {
				dev_err(dev, "Failed to enable CPU-PCIe interconnect path: %d\n",
					ret);
				return ret;
			}
		}
	}

	qcom_pcie_icc_opp_update(pcie);

	return 0;
disable_icc_mem:
	icc_disable(pcie->icc_mem);
disable_icc_cpu:
	icc_disable(pcie->icc_cpu);

	return ret;
}

static const struct of_device_id qcom_pcie_match[] = {
	{ .compatible = "qcom,glymur-pcie", .data = &cfg_glymur },
	{ .compatible = "qcom,hawi-pcie", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,kaanapali-pcie", .data = &cfg_kaanapali },
	{ .compatible = "qcom,pcie-apq8064", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-apq8084", .data = &cfg_1_0_0 },
	{ .compatible = "qcom,pcie-ipq4019", .data = &cfg_2_4_0 },
	{ .compatible = "qcom,pcie-ipq5018", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq6018", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq8064", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-ipq8064-v2", .data = &cfg_2_1_0 },
	{ .compatible = "qcom,pcie-ipq8074", .data = &cfg_2_3_3 },
	{ .compatible = "qcom,pcie-ipq8074-gen3", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-ipq9574", .data = &cfg_2_9_0 },
	{ .compatible = "qcom,pcie-msm8996", .data = &cfg_2_3_2 },
	{ .compatible = "qcom,pcie-qcs404", .data = &cfg_2_4_0 },
	{ .compatible = "qcom,pcie-sa8255p", .data = &cfg_fw_managed },
	{ .compatible = "qcom,pcie-sa8540p", .data = &cfg_sc8280xp },
	{ .compatible = "qcom,pcie-sa8775p", .data = &cfg_1_34_0},
	{ .compatible = "qcom,pcie-sc7280", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sc8180x", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sc8280xp", .data = &cfg_sc8280xp },
	{ .compatible = "qcom,pcie-sdm845", .data = &cfg_2_7_0 },
	{ .compatible = "qcom,pcie-sdx55", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8150", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8250", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8350", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8450-pcie0", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8450-pcie1", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-sm8550", .data = &cfg_1_9_0 },
	{ .compatible = "qcom,pcie-x1e80100", .data = &cfg_sc8280xp },
	{ }
};

static void qcom_fixup_class(struct pci_dev *dev)
{
	dev->class = PCI_CLASS_BRIDGE_PCI_NORMAL;
}
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0101, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0104, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0106, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0107, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x0302, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x1000, qcom_fixup_class);
DECLARE_PCI_FIXUP_EARLY(PCI_VENDOR_ID_QCOM, 0x1001, qcom_fixup_class);

static const struct dev_pm_ops qcom_pcie_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(qcom_pcie_suspend, qcom_pcie_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(qcom_pcie_suspend_noirq, qcom_pcie_resume_noirq)
};

static struct platform_driver qcom_pcie_driver = {
	.probe = qcom_pcie_probe,
	.driver = {
		.name = "qcom-pcie",
		.suppress_bind_attrs = true,
		.of_match_table = qcom_pcie_match,
		.pm = &qcom_pcie_pm_ops,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
static int __init qcom_pcie_driver_init(void)
{
	int ret;

	ret = register_rpmsg_driver(&qcom_pcie_drv_driver);
	if (ret)
		return ret;

	return platform_driver_register(&qcom_pcie_driver);
}
device_initcall(qcom_pcie_driver_init);
