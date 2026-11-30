// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon modem (s5123) control: power, reset and the first boot
 * stage, which goes over SPI.
 *
 * The modem is a separate chip with its own PMIC. The application
 * processor powers it and takes it out of reset with GPIOs, then sends its
 * boot loader (the BOOT section of the modem image) over SPI. The boot
 * loader brings up the modem's PCIe endpoint and raises CP2AP_WAKEUP; the
 * rest of the image goes over PCIe.
 *
 * The modem does not start at probe: userspace boots it, once the files it
 * needs are in place, with "devlink dev reload" (DRIVER_REINIT), which also
 * restarts it. The reload powers the modem off ("down"), then runs the
 * first stage, brings the link up, and has the PCI side run the second stage
 * and wait for the modem to come online ("up").
 *
 * Samsung's cpif driver was read for the power sequence and the boot
 * order; no code is taken from it.
 */

#include <linux/delay.h>
#include <net/devlink.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>

#include "shannon.h"

/* the default; boards name theirs with firmware-name */
#define SHANNON_FW_NAME		"google/gs101-modem/modem.bin"

/* The image starts with a table of contents of 32-byte entries */
#define SHANNON_TOC_MAX		64
#define SHANNON_BOOT_MAX	SZ_128K

struct shannon_toc_entry {
	char name[12];
	__le32 offset;
	__le32 load_addr;
	__le32 size;
	__le32 crc;
	__le32 id;
} __packed;

/* CP2AP_WAKEUP rises ~0.6 s after the boot loader starts on stock */
#define SHANNON_WAKEUP_POLL_MS	20
#define SHANNON_WAKEUP_TIMEOUT_MS 4000

struct shannon_ctrl {
	struct spi_device *spi;
	struct devlink *devlink;
	/* the modem's PCI node, under its Root Port */
	struct device_node *pci_np;
	/* its Root Port, held active while the modem is on the link */
	struct pci_dev *rp;
	/* the host memory the modem boots and talks through */
	void __iomem *shm;
	/* serialises power on and off (devlink reload, remove, shutdown) */
	struct mutex lock;
	bool powered;
	const char *fw_name;

	/* AP to CP */
	struct gpio_desc *power;
	struct gpio_desc *reset;
	struct gpio_desc *ap_active;
	struct gpio_desc *ap_wakeup;
	struct gpio_desc *dump;
	/* CP to AP */
	struct gpio_desc *cp_active;
	struct gpio_desc *cp_wakeup;
	struct gpio_desc *ps_hold;
};

/* Take the modem off the bus before its link goes away */
static void shannon_pci_remove(struct shannon_ctrl *sc)
{
	struct device *d;

	d = bus_find_device(&pci_bus_type, NULL, sc->pci_np, device_match_of_node);
	if (!d)
		return;
	pci_stop_and_remove_bus_device_locked(to_pci_dev(d));
	put_device(d);
}

static void shannon_power_off(struct shannon_ctrl *sc)
{
	shannon_pci_remove(sc);
	if (sc->rp) {
		pm_runtime_put(&sc->rp->dev);
		pci_dev_put(sc->rp);
		sc->rp = NULL;
	}
	gpiod_set_value_cansleep(sc->ap_wakeup, 0);
	gpiod_set_value_cansleep(sc->reset, 1);
	msleep(50);
	gpiod_set_value_cansleep(sc->power, 0);
	sc->powered = false;
}

static void shannon_power_on(struct shannon_ctrl *sc)
{
	gpiod_set_value_cansleep(sc->ap_active, 1);
	gpiod_set_value_cansleep(sc->dump, 0);

	shannon_power_off(sc);
	usleep_range(50, 100);

	gpiod_set_value_cansleep(sc->power, 1);
	msleep(50);
	gpiod_set_value_cansleep(sc->reset, 0);
	msleep(50);
	sc->powered = true;
}

/* Read the BOOT section of the image into a buffer of its own size */
static int shannon_read_boot(struct shannon_ctrl *sc, void **buf, size_t *len)
{
	struct device *dev = &sc->spi->dev;
	struct shannon_toc_entry *toc, *e = NULL;
	const struct firmware *fw;
	size_t toc_size = SHANNON_TOC_MAX * sizeof(*toc);
	u32 off, size;
	int i, ret;

	toc = kzalloc(toc_size, GFP_KERNEL);
	if (!toc)
		return -ENOMEM;

	ret = request_partial_firmware_into_buf(&fw, sc->fw_name, dev,
						toc, toc_size, 0);
	if (ret)
		goto out_toc;
	release_firmware(fw);

	if (strncmp(toc[0].name, "TOC", sizeof(toc[0].name))) {
		dev_err(dev, "no table of contents in %s\n", sc->fw_name);
		ret = -EINVAL;
		goto out_toc;
	}

	for (i = 1; i < SHANNON_TOC_MAX; i++) {
		if (!strncmp(toc[i].name, "BOOT", sizeof(toc[i].name))) {
			e = &toc[i];
			break;
		}
	}
	if (!e) {
		dev_err(dev, "no BOOT section in %s\n", sc->fw_name);
		ret = -EINVAL;
		goto out_toc;
	}

	off = le32_to_cpu(e->offset);
	size = le32_to_cpu(e->size);
	if (!size || size > SHANNON_BOOT_MAX) {
		dev_err(dev, "BOOT section size %u\n", size);
		ret = -EINVAL;
		goto out_toc;
	}

	/* PIO transfer, so any kernel memory will do */
	*buf = kvmalloc(size, GFP_KERNEL);
	if (!*buf) {
		ret = -ENOMEM;
		goto out_toc;
	}

	ret = request_partial_firmware_into_buf(&fw, sc->fw_name, dev,
						*buf, size, off);
	if (ret) {
		kvfree(*buf);
		goto out_toc;
	}
	if (fw->size != size) {
		dev_err(dev, "BOOT section: read %zu of %u bytes\n",
			fw->size, size);
		release_firmware(fw);
		kvfree(*buf);
		ret = -EIO;
		goto out_toc;
	}
	release_firmware(fw);
	*len = size;
	dev_info(dev, "BOOT section: %u bytes at 0x%x\n", size, off);

out_toc:
	kfree(toc);
	return ret;
}

/*
 * The handover block. The Pixel bootloader reports the board in /chosen/plat
 * and the IMEIs in /chosen/config, which fdt-handoff keeps; the signature is
 * a file of the device's own, beside the image.
 */
/* A value of the board, 0 when the bootloader does not give it */
static u32 shannon_plat(struct device_node *np, const char *name)
{
	u32 v = 0;

	of_property_read_u32(np, name, &v);
	return v;
}

static void shannon_handover_fill(struct shannon_ctrl *sc,
				  struct shannon_handover *hb)
{
	struct device *dev = &sc->spi->dev;
	struct device_node *np;
	const struct firmware *fw;
	const char *imei;
	char *path;

	memset(hb, 0, sizeof(*hb));
	hb->version = cpu_to_le32(1);

	np = of_find_node_by_path("/chosen/plat");
	if (np) {
		hb->platform = cpu_to_le32(shannon_plat(np, "platform"));
		hb->major = cpu_to_le32(shannon_plat(np, "major"));
		hb->minor = cpu_to_le16(shannon_plat(np, "minor"));
		hb->modem_sku = cpu_to_le32(shannon_plat(np, "modem_sku"));
		hb->modem_hw = cpu_to_le16(shannon_plat(np, "modem_hw"));
		hb->rf_sub = cpu_to_le32(shannon_plat(np, "rf_sub"));
		hb->rf_config = cpu_to_le32(shannon_plat(np, "rfid"));
		hb->product = cpu_to_le16(shannon_plat(np, "product"));
		hb->stage = cpu_to_le32(shannon_plat(np, "stage"));
		hb->variant = cpu_to_le16(shannon_plat(np, "variant"));
		of_node_put(np);
	} else {
		dev_warn(dev, "no /chosen/plat: the CP will not know the board\n");
	}

	np = of_find_node_by_path("/chosen/config");
	if (np) {
		if (!of_property_read_string(np, "imei1", &imei))
			strscpy_pad(hb->cpid[0], imei);
		if (!of_property_read_string(np, "imei2", &imei))
			strscpy_pad(hb->cpid[1], imei);
		of_node_put(np);
	}

	path = shannon_fw_path(sc->fw_name, "cpsha");
	if (path && !firmware_request_nowarn(&fw, path, dev)) {
		memcpy(hb->cpsig, fw->data, min(fw->size, sizeof(hb->cpsig) - 1));
		release_firmware(fw);
	}
	kfree(path);
}

/*
 * The endpoint appears only now, after the host trained its link long ago:
 * reset the Root Port so that it trains again, then add the modem as a
 * hotplug driver would. The Root Port's window was sized at boot for an
 * empty bus, so it is sized again for the modem's BARs.
 */
static int shannon_link_up(struct shannon_ctrl *sc, struct pci_dev **modem)
{
	struct device *dev = &sc->spi->dev;
	struct device_node *rp_np;
	struct device *rp_dev;
	struct pci_dev *rp, *pdev;
	struct shannon_handover hb;
	struct pci_bus *bus;
	int ret;

	rp_np = of_get_parent(sc->pci_np);
	rp_dev = bus_find_device(&pci_bus_type, NULL, rp_np, device_match_of_node);
	of_node_put(rp_np);
	if (!rp_dev) {
		dev_err(dev, "no Root Port for %pOF\n", sc->pci_np);
		return -ENODEV;
	}
	rp = to_pci_dev(rp_dev);
	bus = rp->subordinate;

	ret = pm_runtime_resume_and_get(&rp->dev);
	if (ret) {
		pci_err(rp, "resume: %d\n", ret);
		pci_dev_put(rp);
		return ret;
	}
	sc->rp = rp;

	shannon_handover_fill(sc, &hb);
	shannon_shm_boot_init(sc->shm, &hb);
	memzero_explicit(&hb, sizeof(hb));

	/* The modem trains its link only while the AP holds it awake */
	gpiod_set_value_cansleep(sc->ap_wakeup, 1);
	usleep_range(5000, 6000);

	pci_cfg_access_lock(rp);
	ret = pci_bridge_secondary_bus_reset(rp);
	pci_cfg_access_unlock(rp);
	if (ret) {
		pci_err(rp, "link to the modem: %d\n", ret);
		return ret;
	}

	pci_lock_rescan_remove();
	pdev = pci_get_slot(bus, PCI_DEVFN(0, 0));
	if (pdev) {
		/* left from an earlier boot: take it off first */
		pci_stop_and_remove_bus_device(pdev);
		pci_dev_put(pdev);
	}
	if (!pci_scan_slot(bus, PCI_DEVFN(0, 0))) {
		pci_unlock_rescan_remove();
		dev_err(dev, "modem not found on %s\n", pci_name(rp));
		return -ENODEV;
	}
	pci_assign_unassigned_bridge_resources(rp);
	pcie_bus_configure_settings(bus);
	pci_bus_add_devices(bus);
	pci_unlock_rescan_remove();

	*modem = pci_get_slot(bus, PCI_DEVFN(0, 0));
	return *modem ? 0 : -ENODEV;
}

static int shannon_boot(struct shannon_ctrl *sc)
{
	struct device *dev = &sc->spi->dev;
	struct pci_dev *modem;
	size_t len;
	void *buf;
	int ret, val;

	ret = shannon_read_boot(sc, &buf, &len);
	if (ret)
		return ret;

	shannon_power_on(sc);

	ret = spi_write(sc->spi, buf, len);
	kvfree(buf);
	if (ret) {
		dev_err(dev, "sending the boot loader: %d\n", ret);
		goto err_off;
	}

	ret = read_poll_timeout(gpiod_get_value_cansleep, val, val == 1,
				SHANNON_WAKEUP_POLL_MS * USEC_PER_MSEC,
				SHANNON_WAKEUP_TIMEOUT_MS * USEC_PER_MSEC,
				false, sc->cp_wakeup);
	if (ret) {
		dev_err(dev, "no CP2AP_WAKEUP after the boot loader\n");
		goto err_off;
	}

	ret = shannon_link_up(sc, &modem);
	if (ret)
		goto err_off;

	ret = shannon_pci_boot(modem, sc->fw_name);
	pci_dev_put(modem);
	if (ret)
		goto err_off;
	return 0;

err_off:
	shannon_power_off(sc);
	return ret;
}

static int shannon_reload_down(struct devlink *devlink, bool netns_change,
			       enum devlink_reload_action action,
			       enum devlink_reload_limit limit,
			       struct netlink_ext_ack *extack)
{
	struct shannon_ctrl *sc = *(struct shannon_ctrl **)devlink_priv(devlink);

	if (netns_change) {
		NL_SET_ERR_MSG_MOD(extack, "the modem cannot change namespaces");
		return -EOPNOTSUPP;
	}
	guard(mutex)(&sc->lock);
	shannon_power_off(sc);
	return 0;
}

static int shannon_reload_up(struct devlink *devlink,
			     enum devlink_reload_action action,
			     enum devlink_reload_limit limit,
			     u32 *actions_performed,
			     struct netlink_ext_ack *extack)
{
	struct shannon_ctrl *sc = *(struct shannon_ctrl **)devlink_priv(devlink);
	int ret;

	*actions_performed = BIT(DEVLINK_RELOAD_ACTION_DRIVER_REINIT);
	guard(mutex)(&sc->lock);
	ret = shannon_boot(sc);
	if (ret)
		NL_SET_ERR_MSG_MOD(extack, "the modem did not boot, see the kernel log");
	return ret;
}

static const struct devlink_ops shannon_devlink_ops = {
	.reload_actions = BIT(DEVLINK_RELOAD_ACTION_DRIVER_REINIT),
	.reload_down = shannon_reload_down,
	.reload_up = shannon_reload_up,
};

static void shannon_devlink_free(void *devlink)
{
	devlink_free(devlink);
}

static void shannon_put_node(void *np)
{
	of_node_put(np);
}

static int shannon_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct shannon_ctrl *sc;
	int ret;

	sc = devm_kzalloc(dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;
	sc->spi = spi;
	ret = devm_mutex_init(dev, &sc->lock);
	if (ret)
		return ret;

	sc->devlink = devlink_alloc(&shannon_devlink_ops, sizeof(sc), dev);
	if (!sc->devlink)
		return -ENOMEM;
	*(struct shannon_ctrl **)devlink_priv(sc->devlink) = sc;
	ret = devm_add_action_or_reset(dev, shannon_devlink_free, sc->devlink);
	if (ret)
		return ret;

	/* The modem stays off until it is booted */
	sc->power = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(sc->power))
		return dev_err_probe(dev, PTR_ERR(sc->power), "enable GPIO\n");
	sc->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc->reset))
		return dev_err_probe(dev, PTR_ERR(sc->reset), "reset GPIO\n");
	sc->ap_active = devm_gpiod_get(dev, "pda-active", GPIOD_OUT_LOW);
	if (IS_ERR(sc->ap_active))
		return dev_err_probe(dev, PTR_ERR(sc->ap_active), "pda-active GPIO\n");
	sc->ap_wakeup = devm_gpiod_get(dev, "ap2cp-wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(sc->ap_wakeup))
		return dev_err_probe(dev, PTR_ERR(sc->ap_wakeup), "ap2cp-wakeup GPIO\n");
	sc->dump = devm_gpiod_get_optional(dev, "dump-noti", GPIOD_OUT_LOW);
	if (IS_ERR(sc->dump))
		return dev_err_probe(dev, PTR_ERR(sc->dump), "dump-noti GPIO\n");
	sc->cp_active = devm_gpiod_get(dev, "phone-active", GPIOD_IN);
	if (IS_ERR(sc->cp_active))
		return dev_err_probe(dev, PTR_ERR(sc->cp_active), "phone-active GPIO\n");
	sc->cp_wakeup = devm_gpiod_get(dev, "cp2ap-wakeup", GPIOD_IN);
	if (IS_ERR(sc->cp_wakeup))
		return dev_err_probe(dev, PTR_ERR(sc->cp_wakeup), "cp2ap-wakeup GPIO\n");
	sc->ps_hold = devm_gpiod_get(dev, "ps-hold", GPIOD_IN);
	if (IS_ERR(sc->ps_hold))
		return dev_err_probe(dev, PTR_ERR(sc->ps_hold), "ps-hold GPIO\n");

	sc->fw_name = SHANNON_FW_NAME;
	device_property_read_string(dev, "firmware-name", &sc->fw_name);

	sc->pci_np = of_parse_phandle(dev->of_node, "samsung,pcie-device", 0);
	if (!sc->pci_np)
		return dev_err_probe(dev, -EINVAL, "no samsung,pcie-device\n");
	ret = devm_add_action_or_reset(dev, shannon_put_node, sc->pci_np);
	if (ret)
		return ret;

	{
		struct resource res;

		ret = of_reserved_mem_region_to_resource_byname(sc->pci_np, "ipc", &res);
		if (ret)
			return dev_err_probe(dev, ret, "no ipc memory region\n");
		sc->shm = devm_ioremap_wc(dev, res.start, resource_size(&res));
		if (!sc->shm)
			return -ENOMEM;
	}

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "SPI setup\n");

	spi_set_drvdata(spi, sc);
	devlink_register(sc->devlink);
	return 0;
}

static void shannon_remove(struct spi_device *spi)
{
	struct shannon_ctrl *sc = spi_get_drvdata(spi);

	devlink_unregister(sc->devlink);
	guard(mutex)(&sc->lock);
	shannon_power_off(sc);
}

/* The modem holds the link: it has to be off before the host goes down */
static void shannon_shutdown(struct spi_device *spi)
{
	struct shannon_ctrl *sc = spi_get_drvdata(spi);

	guard(mutex)(&sc->lock);
	shannon_power_off(sc);
}

static const struct of_device_id shannon_of_match[] = {
	{ .compatible = "samsung,s5123" },
	{ }
};
MODULE_DEVICE_TABLE(of, shannon_of_match);

static const struct spi_device_id shannon_spi_id[] = {
	{ "s5123" },
	{ }
};
MODULE_DEVICE_TABLE(spi, shannon_spi_id);

static struct spi_driver shannon_ctrl_driver = {
	.driver = {
		.name = "shannon-ctrl",
		.of_match_table = shannon_of_match,
	},
	.id_table = shannon_spi_id,
	.probe = shannon_probe,
	.remove = shannon_remove,
	.shutdown = shannon_shutdown,
};

static int __init shannon_init(void)
{
	int ret;

	ret = pci_register_driver(&shannon_pci_driver);
	if (ret)
		return ret;
	ret = spi_register_driver(&shannon_ctrl_driver);
	if (ret)
		pci_unregister_driver(&shannon_pci_driver);
	return ret;
}
module_init(shannon_init);

static void __exit shannon_exit(void)
{
	spi_unregister_driver(&shannon_ctrl_driver);
	pci_unregister_driver(&shannon_pci_driver);
}
module_exit(shannon_exit);

MODULE_DESCRIPTION("Samsung Shannon modem control");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(SHANNON_FW_NAME);
