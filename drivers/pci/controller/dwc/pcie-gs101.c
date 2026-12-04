// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCIe host controller driver for the Google gs101 SoC
 *
 * gs101 has two DesignWare PCIe Gen4 root complexes, each with its own
 * two-lane PHY. The vendor's driver was read as documentation for the
 * bring-up order and the ELBI registers; no code is taken from it.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/pci-pwrctrl.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>

#include "../../pci.h"
#include "pcie-designware.h"

#define to_gs101_pcie(x)	dev_get_drvdata((x)->dev)

/* ELBI registers */
#define PCIE_IRQ0			0x000
#define   PCIE_IRQ0_PM_TO_ACK		BIT(29)
#define PCIE_IRQ2			0x008
#define PCIE_IRQ2_EN			0x018
#define   PCIE_IRQ2_MSI			BIT(17)
#define PCIE_APP_LTSSM_ENABLE		0x054
#define   PCIE_LTSSM_ENABLE		BIT(0)
#define PCIE_APP_REQ_EXIT_L1_NOW	0x06c
#define PCIE_DEVICE_TYPE		0x080
#define   PCIE_DEVICE_TYPE_RC		0x4
#define PCIE_XMIT_PME_TURNOFF		0x118
#define PCIE_ELBI_LTSSM_STATE		0x2c8
#define   PCIE_LTSSM_STATE		GENMASK(5, 0)
#define PCIE_SOFT_RESET			0x3a4
#define   PCIE_SOFT_PWR_RESET		BIT(1)
#define   PCIE_SOFT_NON_STICKY_RESET	BIT(3)
#define PCIE_APP_REQ_EXIT_L1		0x3bc
#define   PCIE_APP_REQ_EXIT_L1_MODE	BIT(0)
#define   PCIE_L1_REQ_NAK_CONTROL	BIT(4)
/* The PHY's reset inputs, active low */
#define PCIE_PHY_CMN_RST_N		0x1400
#define PCIE_PHY_INIT_RST_N		0x1404
#define PCIE_PHY_PORT_RST_N		0x1408

/* The shadow (DBI2) registers are 1 MB above the DBI ones */
#define GS101_DBI2_OFFSET		SZ_1M
/* the expansion ROM BAR's mask in DBI2, at its Type 0 header place */
#define GS101_DBI2_ROM_BAR_MASK		PCI_ROM_ADDRESS

/*
 * A Root Port reset retrains from a fresh PERST# a few times, waiting briefly
 * each time: a try that misses does not train however long it waits, and
 * the modem gives up about a second after it raised its wakeup line.
 */
#define GS101_RETRAIN_TRIES		10
#define GS101_RETRAIN_PERST_US		20000
#define GS101_RETRAIN_WAIT_US		50000
#define GS101_RETRAIN_POLL_US		1000

/* PME_Turn_Off to PME_TO_Ack, and on to L2 */
#define GS101_L2_POLL_US		10
#define GS101_L2_TIMEOUT_US		20000

/* LTSSM states in which the data link is up */
#define LTSSM_RCVRY_LOCK		0x0d
#define LTSSM_L1_IDLE			0x14
#define LTSSM_L2_IDLE			0x15

struct gs101_pcie {
	struct dw_pcie pci;
	struct clk_bulk_data *clks;
	int num_clks;
	struct phy *phy;
	struct gpio_desc *perst;
	int irq;
	/* the controller is clocked and its IRQ2 can be read */
	bool irq_ready;
	/* powered off with the link, and again by the Root Port reset */
	bool phy_on;
};

static u32 gs101_pcie_readl(struct gs101_pcie *pcie, u32 reg)
{
	return readl(pcie->pci.elbi_base + reg);
}

static void gs101_pcie_writel(struct gs101_pcie *pcie, u32 val, u32 reg)
{
	writel(val, pcie->pci.elbi_base + reg);
}

static void gs101_pcie_phy_resets(struct gs101_pcie *pcie, u32 val)
{
	gs101_pcie_writel(pcie, val, PCIE_PHY_INIT_RST_N);
	gs101_pcie_writel(pcie, val, PCIE_PHY_PORT_RST_N);
	gs101_pcie_writel(pcie, val, PCIE_PHY_CMN_RST_N);
}

static int gs101_pcie_phy_on(struct gs101_pcie *pcie)
{
	int ret;

	ret = phy_init(pcie->phy);
	if (ret)
		return ret;

	/* Pulse all PHY resets, then take the PHY out of its init reset. */
	gs101_pcie_phy_resets(pcie, 1);
	gs101_pcie_phy_resets(pcie, 0);
	usleep_range(10, 20);
	gs101_pcie_writel(pcie, 1, PCIE_PHY_INIT_RST_N);
	usleep_range(10, 20);

	ret = phy_power_on(pcie->phy);
	if (ret)
		goto err_exit;

	gs101_pcie_writel(pcie, 1, PCIE_PHY_CMN_RST_N);
	gs101_pcie_writel(pcie, 1, PCIE_PHY_PORT_RST_N);

	ret = phy_calibrate(pcie->phy);
	if (ret)
		goto err_power_off;

	pcie->phy_on = true;
	return 0;

err_power_off:
	phy_power_off(pcie->phy);
err_exit:
	phy_exit(pcie->phy);
	return ret;
}

static void gs101_pcie_phy_off(struct gs101_pcie *pcie)
{
	if (!pcie->phy_on)
		return;
	pcie->phy_on = false;
	phy_power_off(pcie->phy);
	phy_exit(pcie->phy);
}

static u32 gs101_pcie_ltssm(struct gs101_pcie *pcie)
{
	return FIELD_GET(PCIE_LTSSM_STATE,
			 gs101_pcie_readl(pcie, PCIE_ELBI_LTSSM_STATE));
}

static bool gs101_pcie_link_up(struct dw_pcie *pci)
{
	u32 state = gs101_pcie_ltssm(to_gs101_pcie(pci));

	return state >= LTSSM_RCVRY_LOCK && state <= LTSSM_L1_IDLE;
}

static int gs101_pcie_start_link(struct dw_pcie *pci)
{
	gs101_pcie_writel(to_gs101_pcie(pci), PCIE_LTSSM_ENABLE,
			  PCIE_APP_LTSSM_ENABLE);

	return 0;
}

static void gs101_pcie_stop_link(struct dw_pcie *pci)
{
	gs101_pcie_writel(to_gs101_pcie(pci), 0, PCIE_APP_LTSSM_ENABLE);
}

/*
 * The MSI receiver's output reaches the GIC only through IRQ2, which
 * latches its rising edge. That output is the OR of all unmasked pending
 * vectors, so a vector that becomes pending while another is being
 * handled raises no new edge, and would never interrupt again. Mask and
 * unmask all vectors after handling them, so that a vector still pending
 * raises a new edge.
 */
static void gs101_pcie_msi_rearm(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	unsigned int i, num_ctrls = pp->num_vectors / MAX_MSI_IRQS_PER_CTRL;

	guard(raw_spinlock_irqsave)(&pp->lock);

	for (i = 0; i < num_ctrls; i++) {
		u32 reg = PCIE_MSI_INTR0_MASK + i * MSI_REG_CTRL_BLOCK_SIZE;

		dw_pcie_writel_dbi(pci, reg, ~0);
		dw_pcie_readl_dbi(pci, reg);
		dw_pcie_writel_dbi(pci, reg, pp->irq_mask[i]);
	}
}

static irqreturn_t gs101_pcie_irq_handler(int irq, void *arg)
{
	struct gs101_pcie *pcie = arg;
	struct dw_pcie_rp *pp = &pcie->pci.pp;
	u32 val;

	/*
	 * The line is shared and requested before the host is up: the ELBI
	 * registers are not readable until host_init has enabled the clocks.
	 */
	if (!READ_ONCE(pcie->irq_ready))
		return IRQ_NONE;

	val = gs101_pcie_readl(pcie, PCIE_IRQ2);
	if (!val)
		return IRQ_NONE;

	gs101_pcie_writel(pcie, val, PCIE_IRQ2);

	if (val & PCIE_IRQ2_MSI) {
		dw_handle_msi_irq(pp);
		gs101_pcie_msi_rearm(pp);
	}

	return IRQ_HANDLED;
}

/* Reset the controller's power domain and its non-sticky registers */
static void gs101_pcie_soft_reset(struct gs101_pcie *pcie)
{
	u32 val;

	val = gs101_pcie_readl(pcie, PCIE_SOFT_RESET);
	gs101_pcie_writel(pcie, val & ~PCIE_SOFT_PWR_RESET, PCIE_SOFT_RESET);
	usleep_range(1000, 1100);
	gs101_pcie_writel(pcie, val | PCIE_SOFT_PWR_RESET, PCIE_SOFT_RESET);

	gs101_pcie_writel(pcie, PCIE_DEVICE_TYPE_RC, PCIE_DEVICE_TYPE);

	val = gs101_pcie_readl(pcie, PCIE_SOFT_RESET);
	gs101_pcie_writel(pcie, val & ~PCIE_SOFT_NON_STICKY_RESET, PCIE_SOFT_RESET);
	usleep_range(1000, 1100);
	gs101_pcie_writel(pcie, val | PCIE_SOFT_NON_STICKY_RESET, PCIE_SOFT_RESET);
}

/*
 * Take the link out of reset: PHY on, optionally the controller reset,
 * PERST# released, MSIs through IRQ2.
 */
static int gs101_pcie_link_on(struct gs101_pcie *pcie, bool soft_reset,
			      unsigned int perst_us)
{
	u32 val;
	int ret;

	ret = gs101_pcie_phy_on(pcie);
	if (ret)
		return ret;

	if (soft_reset)
		gs101_pcie_soft_reset(pcie);

	gpiod_set_value_cansleep(pcie->perst, 0);
	fsleep(perst_us);

	val = gs101_pcie_readl(pcie, PCIE_APP_REQ_EXIT_L1);
	val |= PCIE_APP_REQ_EXIT_L1_MODE | PCIE_L1_REQ_NAK_CONTROL;
	gs101_pcie_writel(pcie, val, PCIE_APP_REQ_EXIT_L1);

	val = gs101_pcie_readl(pcie, PCIE_IRQ2_EN);
	gs101_pcie_writel(pcie, val | PCIE_IRQ2_MSI, PCIE_IRQ2_EN);

	WRITE_ONCE(pcie->irq_ready, true);

	return 0;
}

static void gs101_pcie_link_off(struct gs101_pcie *pcie)
{
	gs101_pcie_writel(pcie, 0, PCIE_IRQ2_EN);
	WRITE_ONCE(pcie->irq_ready, false);
	synchronize_irq(pcie->irq);
	gpiod_set_value_cansleep(pcie->perst, 1);
	gs101_pcie_phy_off(pcie);
}

/*
 * The Root Port's BAR and expansion ROM decode nothing, but the PCI core
 * still sizes them from their masks and gives them the bottom of the
 * window. Clear the masks so that the window starts with the device's own
 * BARs: the Pixel modem's firmware expects its BAR 0 there. They are reset
 * with the controller's non-sticky registers.
 */
static void gs101_pcie_no_rp_bars(struct dw_pcie *pci)
{
	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writel_dbi2(pci, PCI_BASE_ADDRESS_0, 0);
	dw_pcie_writel_dbi2(pci, GS101_DBI2_ROM_BAR_MASK, 0);
	dw_pcie_dbi_ro_wr_dis(pci);
}

/*
 * The vendor driver turns Gen3 equalization off before it trains. Without
 * that, the modem's link comes back from a Root Port reset at 2.5 GT/s
 * and does not reach 8 GT/s again.
 */
static void gs101_pcie_gen3_eq_off(struct dw_pcie *pci)
{
	u32 val;

	val = dw_pcie_readl_dbi(pci, GEN3_RELATED_OFF);
	val |= GEN3_RELATED_OFF_GEN3_EQ_DISABLE |
	       GEN3_RELATED_OFF_RXEQ_RGRDLESS_RXTS;
	dw_pcie_writel_dbi(pci, GEN3_RELATED_OFF, val);
}

/*
 * A device that comes up after the host, like the modem, which brings its
 * endpoint up only once it is booted, finds the LTSSM stuck in
 * Polling.Compliance. Train the link again from a PHY and controller reset
 * and a fresh PERST#, as the vendor driver does each time it powers the
 * link on.
 */
static int gs101_pcie_reset_root_port(struct pci_host_bridge *bridge,
				      struct pci_dev *pdev)
{
	struct dw_pcie_rp *pp = bridge->bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);
	u32 ltssm;
	bool up;
	int i, ret;

	for (i = 0; i < GS101_RETRAIN_TRIES; i++) {
		dw_pcie_stop_link(pci);
		gs101_pcie_link_off(pcie);

		ret = gs101_pcie_link_on(pcie, true, GS101_RETRAIN_PERST_US);
		if (ret)
			return ret;

		ret = dw_pcie_setup_rc(pp);
		if (ret)
			return ret;
		gs101_pcie_no_rp_bars(pci);
		gs101_pcie_gen3_eq_off(pci);

		ret = dw_pcie_start_link(pci);
		if (ret)
			return ret;

		ret = read_poll_timeout(gs101_pcie_link_up, up, up,
					GS101_RETRAIN_POLL_US,
					GS101_RETRAIN_WAIT_US, false, pci);
		if (!ret) {
			dev_dbg(pci->dev, "link trained (try %d)\n", i + 1);
			/*
			 * A device already on the bus is being woken, and may
			 * be waiting for the link: the PCI core waits after
			 * the reset as long as the device needs.
			 */
			if (pdev->subordinate &&
			    !list_empty(&pdev->subordinate->devices))
				return 0;
			/* reports the speed and width */
			return dw_pcie_wait_for_link(pci);
		}
		ltssm = gs101_pcie_ltssm(pcie);
		dev_dbg(pci->dev, "no link, LTSSM 0x%x (try %d)\n", ltssm, i + 1);
	}

	dev_err(pci->dev, "no link after %d tries\n", GS101_RETRAIN_TRIES);
	return -ETIMEDOUT;
}

/*
 * Power the link off as the vendor driver does when the modem lets it go:
 * PME_Turn_Off, wait for PME_TO_Ack and L2, stop the LTSSM, assert PERST#
 * and power the PHY off, which stops the reference clock. The controller
 * stays clocked, for the Root Port's config space. reset_root_port() brings
 * the link back.
 */
static int gs101_pcie_power_off_root_port_link(struct pci_host_bridge *bridge,
					       struct pci_dev *pdev)
{
	struct dw_pcie_rp *pp = bridge->bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);
	u32 val;
	int ret;

	if (gs101_pcie_link_up(pci)) {
		/* leave L1 and refuse it from here on */
		gs101_pcie_writel(pcie, 1, PCIE_APP_REQ_EXIT_L1_NOW);
		val = gs101_pcie_readl(pcie, PCIE_APP_REQ_EXIT_L1);
		val &= ~PCIE_APP_REQ_EXIT_L1_MODE;
		val |= PCIE_L1_REQ_NAK_CONTROL;
		gs101_pcie_writel(pcie, val, PCIE_APP_REQ_EXIT_L1);

		gs101_pcie_writel(pcie, 1, PCIE_XMIT_PME_TURNOFF);
		ret = read_poll_timeout(gs101_pcie_readl, val,
					val & PCIE_IRQ0_PM_TO_ACK,
					GS101_L2_POLL_US, GS101_L2_TIMEOUT_US,
					false, pcie, PCIE_IRQ0);
		gs101_pcie_writel(pcie, PCIE_IRQ0_PM_TO_ACK, PCIE_IRQ0);
		gs101_pcie_writel(pcie, 0, PCIE_XMIT_PME_TURNOFF);
		if (ret)
			dev_warn(pci->dev, "no PME_TO_Ack\n");

		ret = read_poll_timeout(gs101_pcie_ltssm, val,
					val == LTSSM_L2_IDLE,
					GS101_L2_POLL_US, GS101_L2_TIMEOUT_US,
					false, pcie);
		if (ret)
			dev_warn(pci->dev, "no L2, LTSSM 0x%x\n", val);
	}

	dw_pcie_stop_link(pci);
	gs101_pcie_link_off(pcie);
	dev_dbg(pci->dev, "link off, LTSSM 0x%x\n", gs101_pcie_ltssm(pcie));

	return 0;
}

static int gs101_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);
	int ret;

	gpiod_set_value_cansleep(pcie->perst, 1);
	pci->dbi_base2 = pci->dbi_base + GS101_DBI2_OFFSET;

	ret = clk_bulk_prepare_enable(pcie->num_clks, pcie->clks);
	if (ret)
		return ret;

	ret = pci_pwrctrl_create_devices(pci->dev);
	if (ret)
		goto err_clk;

	ret = pci_pwrctrl_power_on_devices(pci->dev);
	if (ret)
		goto err_pwrctrl_destroy;

	ret = gs101_pcie_link_on(pcie, false, PCIE_T_PVPERL_MS * USEC_PER_MSEC);
	if (ret)
		goto err_pwrctrl_off;

	pp->bridge->reset_root_port = gs101_pcie_reset_root_port;
	pp->bridge->power_off_root_port_link =
		gs101_pcie_power_off_root_port_link;
	gs101_pcie_no_rp_bars(pci);

	return 0;

err_pwrctrl_off:
	pci_pwrctrl_power_off_devices(pci->dev);
err_pwrctrl_destroy:
	if (ret != -EPROBE_DEFER)
		pci_pwrctrl_destroy_devices(pci->dev);
err_clk:
	clk_bulk_disable_unprepare(pcie->num_clks, pcie->clks);
	return ret;
}

static void gs101_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct gs101_pcie *pcie = to_gs101_pcie(pci);

	gs101_pcie_link_off(pcie);
	pci_pwrctrl_power_off_devices(pci->dev);
	pci_pwrctrl_destroy_devices(pci->dev);
	clk_bulk_disable_unprepare(pcie->num_clks, pcie->clks);
}

/*
 * A board can give the MSI target a reserved page of its own
 * (memory-region). The Pixel modem's boot loader sends its MSIs to the
 * address in its MSI capability, but its main firmware to a fixed page of
 * host memory: the receiver has to decode that page.
 */
static int gs101_pcie_msi_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct resource res;
	int ret;

	/*
	 * Having this op turns the core's own MSI receiver off; it is still
	 * the one in use.
	 */
	pp->use_imsi_rx = true;
	ret = dw_pcie_msi_host_init(pp);
	if (ret)
		return ret;

	if (!of_reserved_mem_region_to_resource(pci->dev->of_node, 0, &res)) {
		pp->msi_data = res.start;
		dev_dbg(pci->dev, "MSI target %pa\n", &pp->msi_data);
	}
	return 0;
}

static const struct dw_pcie_host_ops gs101_pcie_host_ops = {
	.msi_init = gs101_pcie_msi_init,
	.init = gs101_pcie_host_init,
	.deinit = gs101_pcie_host_deinit,
};

static const struct dw_pcie_ops gs101_pcie_ops = {
	.link_up = gs101_pcie_link_up,
	.start_link = gs101_pcie_start_link,
	.stop_link = gs101_pcie_stop_link,
};

static int gs101_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gs101_pcie *pcie;
	struct dw_pcie_rp *pp;
	int ret;

	pcie = devm_kzalloc(dev, sizeof(*pcie), GFP_KERNEL);
	if (!pcie)
		return -ENOMEM;

	pcie->pci.dev = dev;
	pcie->pci.ops = &gs101_pcie_ops;
	pp = &pcie->pci.pp;
	pp->ops = &gs101_pcie_host_ops;
	platform_set_drvdata(pdev, pcie);

	pcie->pci.elbi_base = devm_platform_ioremap_resource_byname(pdev, "elbi");
	if (IS_ERR(pcie->pci.elbi_base))
		return PTR_ERR(pcie->pci.elbi_base);

	pcie->num_clks = devm_clk_bulk_get_all(dev, &pcie->clks);
	if (pcie->num_clks < 0)
		return dev_err_probe(dev, pcie->num_clks,
				     "failed to get clocks\n");

	pcie->phy = devm_phy_get(dev, NULL);
	if (IS_ERR(pcie->phy))
		return dev_err_probe(dev, PTR_ERR(pcie->phy),
				     "failed to get the PHY\n");

	pcie->perst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pcie->perst))
		return dev_err_probe(dev, PTR_ERR(pcie->perst),
				     "failed to get the PERST# GPIO\n");

	/*
	 * The controller's interrupts, MSI among them, share one line and
	 * are told apart in IRQ2. Demultiplex the MSIs here rather than in a
	 * chained handler of the DesignWare core. The root port's services
	 * (AER, PME, bandwidth control) share the line too.
	 */
	pcie->irq = platform_get_irq(pdev, 0);
	if (pcie->irq < 0)
		return pcie->irq;

	ret = devm_request_irq(dev, pcie->irq, gs101_pcie_irq_handler,
			       IRQF_SHARED, dev_name(dev), pcie);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	pp->msi_irq[0] = -ENODEV;

	return dw_pcie_host_init(pp);
}

static const struct of_device_id gs101_pcie_of_match[] = {
	{ .compatible = "google,gs101-pcie" },
	{ }
};

static struct platform_driver gs101_pcie_driver = {
	.probe = gs101_pcie_probe,
	.driver = {
		.name = "gs101-pcie",
		.of_match_table = gs101_pcie_of_match,
		.suppress_bind_attrs = true,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
builtin_platform_driver(gs101_pcie_driver);
