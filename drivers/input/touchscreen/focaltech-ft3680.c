// SPDX-License-Identifier: GPL-2.0
/*
 * FocalTech FT3680 SPI touchscreen, as found in the Nothing Phone (1).
 *
 * The FT3680 has no flash: after every reset its boot ROM waits for the
 * host to load the application into program RAM. The protocol comes from
 * the vendor driver (NothingOSS android_kernel_msm-5.4_nothing_sm7325,
 * drivers/input/touchscreen/focaltech_touch, branch sm7325/s):
 *
 *   SPI frame:   [cmd] [ctrl] [len hi] [len lo] [3 dummy bytes] [data]
 *                ctrl 0x00 writes; 0xa0 reads, and the data then carries a
 *                CRC-16 (init 0xffff, poly 0x8408, little endian) after it.
 *                A frame that only sends a command has no dummy bytes.
 *                rx[3] & 0xa0 is the controller's busy/error status.
 *   Boot ROM:    0x55 enters it, 0x90 reads its ID (56 62),
 *                0xad sets the RAM address, 0xae writes,
 *                0xcc computes a checksum over RAM and 0xcd reads it,
 *                0x08 starts the application.
 *   Application: reading 0x01 returns 2 + 6 * 10 bytes: [1] is the event
 *                type (high nibble) and finger count; each contact is
 *                [0] event << 6 | x hi, [1] x lo, [2] id << 4 | y hi,
 *                [3] y lo, [4] pressure, [5] area. 0xef ef ef means the
 *                application crashed and has to be loaded again.
 *
 * The controller is held in reset while the panel is off, and the firmware
 * is loaded again when it comes back on.
 */
#include <linux/crc-ccitt.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <drm/drm_panel.h>

#define FT_CTRL_WRITE		0x00
#define FT_CTRL_READ		0xa0
#define FT_STATUS_BAD		0xa0
#define FT_HEADER_LEN		4
#define FT_DUMMY_LEN		3
#define FT_CRC_LEN		2
#define FT_RETRIES		3
#define FT_CS_HIGH_US		150

#define FT_ROM_ENTER		0x55
#define FT_ROM_READ_ID		0x90
#define FT_ROM_SET_ADDR		0xad
#define FT_ROM_WRITE		0xae
#define FT_ROM_ECC		0xcc
#define FT_ROM_ECC_READ		0xcd
#define FT_ROM_START		0x08
#define FT_ROM_ID		0x5662

#define FT_REG_TOUCH		0x01
#define FT_REG_CHIP_ID		0xa3
#define FT_REG_FW_VER		0xa6

#define FT_APPINFO		0x100
#define FT_LEN_UNIT		4	/* the code length counts 32-bit words */
#define FT_PACKET		(32 * 1024 - 16)
#define FT_MAX_FW		(128 * 1024)

#define FT_MAX_FINGERS		10
#define FT_POINT_LEN		6
#define FT_TOUCH_LEN		(2 + FT_MAX_FINGERS * FT_POINT_LEN)
#define FT_EVENT_UP		1

#define FT_BUF_LEN		(FT_HEADER_LEN + FT_DUMMY_LEN + FT_PACKET + \
				 FT_CRC_LEN)

#define FT_DEFAULT_FW		"focaltech/ft3680.bin"

struct ft3680 {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[2];
	struct drm_panel_follower panel_follower;
	struct work_struct load_work;

	const u8 *fw;
	size_t fw_len;

	/* bus buffers, DMA-safe */
	u8 *tx;
	u8 *rx;

	struct mutex lock;	/* running, and the controller's state */
	bool running;
	bool irq_on;
};

static int ft3680_xfer(struct ft3680 *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = len,
	};
	int ret;

	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	usleep_range(FT_CS_HIGH_US, FT_CS_HIGH_US + 50);
	if (ret)
		return ret;

	return (ts->rx[3] & FT_STATUS_BAD) ? -EIO : 0;
}

/* Sends cmd and, if len, len bytes of data after it. */
static int ft3680_write(struct ft3680 *ts, u8 cmd, const u8 *data, size_t len)
{
	size_t total = FT_HEADER_LEN;
	int i, ret = -EINVAL;

	if (len > FT_PACKET)
		return -EINVAL;

	for (i = 0; i < FT_RETRIES; i++) {
		ts->tx[0] = cmd;
		ts->tx[1] = FT_CTRL_WRITE;
		ts->tx[2] = len >> 8;
		ts->tx[3] = len & 0xff;
		total = FT_HEADER_LEN;
		if (len) {
			memset(&ts->tx[total], 0, FT_DUMMY_LEN);
			total += FT_DUMMY_LEN;
			memcpy(&ts->tx[total], data, len);
			total += len;
		}
		ret = ft3680_xfer(ts, total);
		if (!ret)
			return 0;
	}

	dev_dbg(&ts->spi->dev, "write %02x failed: %d (status %02x)\n",
		cmd, ret, ts->rx[3]);
	return ret;
}

static int ft3680_read(struct ft3680 *ts, u8 cmd, u8 *data, size_t len)
{
	size_t dp = FT_HEADER_LEN + FT_DUMMY_LEN;
	size_t total = dp + len + FT_CRC_LEN;
	int i, ret = -EINVAL;
	u16 crc;

	if (len > FT_PACKET)
		return -EINVAL;

	for (i = 0; i < FT_RETRIES; i++) {
		memset(ts->tx, 0, total);
		ts->tx[0] = cmd;
		ts->tx[1] = FT_CTRL_READ;
		ts->tx[2] = len >> 8;
		ts->tx[3] = len & 0xff;
		ret = ft3680_xfer(ts, total);
		if (ret)
			continue;

		crc = crc_ccitt(0xffff, &ts->rx[dp], len);
		if (crc != get_unaligned_le16(&ts->rx[dp + len])) {
			ret = -EBADMSG;
			continue;
		}
		memcpy(data, &ts->rx[dp], len);
		return 0;
	}

	dev_dbg(&ts->spi->dev, "read %02x failed: %d (status %02x)\n",
		cmd, ret, ts->rx[3]);
	return ret;
}

/* The boot ROM's checksum: CRC-16 over big-endian 16-bit words. */
static u16 ft3680_ecc(const u8 *data, size_t len)
{
	u16 ecc = 0;
	size_t i;
	int j;

	for (i = 0; i + 1 < len; i += 2) {
		ecc ^= (data[i] << 8) | data[i + 1];
		for (j = 0; j < 16; j++)
			ecc = (ecc & 1) ? (ecc >> 1) ^ 0x8408 : ecc >> 1;
	}

	return ecc;
}

static void ft3680_hold_reset(struct ft3680 *ts)
{
	gpiod_set_value_cansleep(ts->reset, 1);
}

static int ft3680_enter_rom(struct ft3680 *ts)
{
	u8 id[2] = { 0 };
	int i, j, ret = -ENODEV;

	for (i = 0; i < 30; i++) {
		gpiod_set_value_cansleep(ts->reset, 1);
		usleep_range(1000, 1500);
		gpiod_set_value_cansleep(ts->reset, 0);
		msleep(8 + i);

		for (j = 0; j < 3; j++) {
			ret = ft3680_write(ts, FT_ROM_ENTER, NULL, 0);
			if (ret)
				continue;
			msleep(8);
			ret = ft3680_read(ts, FT_ROM_READ_ID, id, sizeof(id));
			if (!ret && get_unaligned_be16(id) == FT_ROM_ID)
				return 0;
		}
	}

	dev_err(&ts->spi->dev, "boot ROM did not answer (id %02x %02x)\n",
		id[0], id[1]);
	return -ENODEV;
}

static int ft3680_write_ram(struct ft3680 *ts, const u8 *buf, size_t len)
{
	size_t off, n;
	u8 addr[3];
	int ret;

	for (off = 0; off < len; off += n) {
		n = min_t(size_t, len - off, FT_PACKET);
		addr[0] = off >> 16;
		addr[1] = off >> 8;
		addr[2] = off;
		ret = ft3680_write(ts, FT_ROM_SET_ADDR, addr, sizeof(addr));
		if (ret)
			return ret;
		ret = ft3680_write(ts, FT_ROM_WRITE, buf + off, n);
		if (ret)
			return ret;
	}

	return 0;
}

static int ft3680_check_ram(struct ft3680 *ts, const u8 *buf, size_t len)
{
	u8 cmd[6] = { 0, 0, 0, len >> 16, len >> 8, len };
	u16 host = ft3680_ecc(buf, len), chip;
	u8 val[2];
	int ret;

	ret = ft3680_write(ts, FT_ROM_ECC, cmd, sizeof(cmd));
	if (ret)
		return ret;
	msleep(10);
	ret = ft3680_read(ts, FT_ROM_ECC_READ, val, sizeof(val));
	if (ret)
		return ret;

	chip = get_unaligned_be16(val);
	if (chip != host) {
		dev_err(&ts->spi->dev, "RAM checksum %04x, expected %04x\n",
			chip, host);
		return -EIO;
	}

	return 0;
}

/* Loads the firmware and starts it. Called with ts->lock held. */
static int ft3680_load(struct ft3680 *ts)
{
	size_t len = get_unaligned_be16(ts->fw + FT_APPINFO) * FT_LEN_UNIT;
	u8 id, ver;
	int i, ret = -EIO;

	for (i = 0; i < 3; i++) {
		ret = ft3680_enter_rom(ts);
		if (ret)
			continue;
		ret = ft3680_write_ram(ts, ts->fw, len);
		if (ret) {
			dev_warn(&ts->spi->dev, "RAM write failed: %d\n", ret);
			continue;
		}
		ret = ft3680_check_ram(ts, ts->fw, len);
		if (ret)
			continue;
		ret = ft3680_write(ts, FT_ROM_START, NULL, 0);
		if (ret)
			continue;
		msleep(60);

		ret = ft3680_read(ts, FT_REG_CHIP_ID, &id, 1);
		if (!ret)
			ret = ft3680_read(ts, FT_REG_FW_VER, &ver, 1);
		if (ret)
			continue;
		dev_dbg(&ts->spi->dev, "running: chip %02x, firmware %02x\n",
			id, ver);
		return 0;
	}

	ft3680_hold_reset(ts);
	return ret;
}

static void ft3680_release_all(struct ft3680 *ts)
{
	int i;

	for (i = 0; i < FT_MAX_FINGERS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_inactive(ts->input);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

/* Called with ts->lock held. */
static void ft3680_stop(struct ft3680 *ts)
{
	/*
	 * The handler takes ts->lock: don't wait for it here. Once running
	 * is false, a handler that still runs returns without reading.
	 */
	if (ts->irq_on) {
		disable_irq_nosync(ts->spi->irq);
		ts->irq_on = false;
	}
	if (ts->running) {
		ft3680_hold_reset(ts);
		ft3680_release_all(ts);
		ts->running = false;
	}
}

/* Called with ts->lock held. */
static int ft3680_start(struct ft3680 *ts)
{
	int ret;

	if (ts->running)
		return 0;

	ret = ft3680_load(ts);
	if (ret)
		return ret;

	ts->running = true;
	if (!ts->irq_on) {
		enable_irq(ts->spi->irq);
		ts->irq_on = true;
	}
	return 0;
}

static void ft3680_load_work(struct work_struct *work)
{
	struct ft3680 *ts = container_of(work, struct ft3680, load_work);
	int ret;

	mutex_lock(&ts->lock);
	ret = ft3680_start(ts);
	mutex_unlock(&ts->lock);
	if (ret)
		dev_err(&ts->spi->dev, "firmware load failed: %d\n", ret);
}

static irqreturn_t ft3680_irq(int irq, void *data)
{
	struct ft3680 *ts = data;
	u8 buf[FT_TOUCH_LEN];
	const u8 *p;
	unsigned int x, y, id;
	int i, ret;

	mutex_lock(&ts->lock);
	if (!ts->running)
		goto out;

	ret = ft3680_read(ts, FT_REG_TOUCH, buf, sizeof(buf));
	if (ret) {
		dev_dbg(&ts->spi->dev, "touch read failed: %d\n", ret);
		goto out;
	}

	if (buf[1] == 0xef && buf[2] == 0xef && buf[3] == 0xef) {
		dev_warn(&ts->spi->dev, "firmware stopped, loading it again\n");
		ft3680_release_all(ts);
		ts->running = false;
		ft3680_hold_reset(ts);
		schedule_work(&ts->load_work);
		goto out;
	}
	/* All 0xff: the application is still initializing. */
	if (buf[1] == 0xff && buf[2] == 0xff && buf[3] == 0xff)
		goto out;
	/* Gestures and other events: not contacts. */
	if (buf[1] >> 4)
		goto out;

	for (i = 0; i < FT_MAX_FINGERS; i++) {
		p = &buf[2 + i * FT_POINT_LEN];
		id = p[2] >> 4;
		if (id >= FT_MAX_FINGERS)
			break;

		input_mt_slot(ts->input, id);
		if ((p[0] >> 6) == FT_EVENT_UP) {
			input_mt_report_slot_inactive(ts->input);
			continue;
		}

		x = ((p[0] & 0x0f) << 8) | p[1];
		y = ((p[2] & 0x0f) << 8) | p[3];
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		input_report_abs(ts->input, ABS_MT_PRESSURE, p[4] ?: 0x3f);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, p[5] ?: 0x09);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
out:
	mutex_unlock(&ts->lock);
	return IRQ_HANDLED;
}

static int ft3680_panel_disabling(struct drm_panel_follower *follower)
{
	struct ft3680 *ts = container_of(follower, struct ft3680,
					 panel_follower);

	cancel_work_sync(&ts->load_work);
	mutex_lock(&ts->lock);
	ft3680_stop(ts);
	mutex_unlock(&ts->lock);
	return 0;
}

static int ft3680_panel_enabled(struct drm_panel_follower *follower)
{
	struct ft3680 *ts = container_of(follower, struct ft3680,
					 panel_follower);

	/* Loading takes a few hundred milliseconds: not in the panel's path. */
	schedule_work(&ts->load_work);
	return 0;
}

static const struct drm_panel_follower_funcs ft3680_panel_follower_funcs = {
	.panel_disabling = ft3680_panel_disabling,
	.panel_enabled = ft3680_panel_enabled,
};

static int ft3680_suspend(struct device *dev)
{
	struct ft3680 *ts = dev_get_drvdata(dev);

	cancel_work_sync(&ts->load_work);
	mutex_lock(&ts->lock);
	ft3680_stop(ts);
	mutex_unlock(&ts->lock);
	return 0;
}

static int ft3680_resume(struct device *dev)
{
	struct ft3680 *ts = dev_get_drvdata(dev);

	/* With a panel to follow, the panel says when to start again. */
	if (!drm_is_panel_follower(dev))
		schedule_work(&ts->load_work);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft3680_pm_ops, ft3680_suspend, ft3680_resume);

static void ft3680_power_off(void *data)
{
	struct ft3680 *ts = data;

	ft3680_hold_reset(ts);
	regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
}

static int ft3680_get_firmware(struct ft3680 *ts)
{
	struct device *dev = &ts->spi->dev;
	const char *name = FT_DEFAULT_FW;
	const struct firmware *fw;
	size_t len;
	int ret;

	of_property_read_string(dev->of_node, "firmware-name", &name);
	ret = request_firmware(&fw, name, dev);
	if (ret)
		return dev_err_probe(dev, ret, "firmware %s\n", name);

	ret = -EINVAL;
	if (fw->size < FT_APPINFO + 4 || fw->size > FT_MAX_FW)
		goto out;
	len = get_unaligned_be16(fw->data + FT_APPINFO);
	if ((len ^ get_unaligned_be16(fw->data + FT_APPINFO + 2)) != 0xffff ||
	    len * FT_LEN_UNIT > fw->size || (len * FT_LEN_UNIT) & 1)
		goto out;

	ts->fw = devm_kmemdup(dev, fw->data, fw->size, GFP_KERNEL);
	ts->fw_len = fw->size;
	ret = ts->fw ? 0 : -ENOMEM;
out:
	release_firmware(fw);
	if (ret == -EINVAL)
		dev_err(dev, "%s is not FT3680 firmware\n", name);
	return ret;
}

static int ft3680_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft3680 *ts;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->spi = spi;
	spi_set_drvdata(spi, ts);
	mutex_init(&ts->lock);

	ts->tx = devm_kzalloc(dev, FT_BUF_LEN, GFP_KERNEL);
	ts->rx = devm_kzalloc(dev, FT_BUF_LEN, GFP_KERNEL);
	if (!ts->tx || !ts->rx)
		return -ENOMEM;

	ret = ft3680_get_firmware(ts);
	if (ret)
		return ret;

	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset))
		return dev_err_probe(dev, PTR_ERR(ts->reset), "reset gpio\n");

	ts->supplies[0].supply = "iovdd";
	ts->supplies[1].supply = "vdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ts->supplies),
				      ts->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "supplies\n");

	/* iovdd first, then vdd, with reset held. */
	ret = regulator_enable(ts->supplies[0].consumer);
	if (ret)
		return dev_err_probe(dev, ret, "enable iovdd\n");
	usleep_range(1000, 1500);
	ret = regulator_enable(ts->supplies[1].consumer);
	if (ret) {
		regulator_disable(ts->supplies[0].consumer);
		return dev_err_probe(dev, ret, "enable vdd\n");
	}
	ret = devm_add_action_or_reset(dev, ft3680_power_off, ts);
	if (ret)
		return ret;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "spi_setup\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = "FocalTech FT3680 Touchscreen";
	ts->input->phys = "ft3680/input0";
	ts->input->id.bustype = BUS_SPI;
	ts->input->id.vendor = 0x2808;
	ts->input->id.product = 0x3680;

	input_set_abs_params(ts->input, ABS_MT_POSITION_X, 0, 1079, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_POSITION_Y, 0, 2399, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);

	ret = input_mt_init_slots(ts->input, FT_MAX_FINGERS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = devm_work_autocancel(dev, &ts->load_work, ft3680_load_work);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ft3680_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"ft3680", ts);
	if (ret)
		return dev_err_probe(dev, ret, "request irq\n");

	mutex_lock(&ts->lock);
	ret = ft3680_start(ts);
	mutex_unlock(&ts->lock);
	if (ret)
		return dev_err_probe(dev, ret, "firmware load\n");

	if (drm_is_panel_follower(dev)) {
		ts->panel_follower.funcs = &ft3680_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret, "panel follower\n");
	}

	dev_info(dev, "FT3680 running, firmware loaded (%zu bytes)\n",
		 ts->fw_len);
	return 0;
}

static void ft3680_remove(struct spi_device *spi)
{
	struct ft3680 *ts = spi_get_drvdata(spi);

	cancel_work_sync(&ts->load_work);
	mutex_lock(&ts->lock);
	ft3680_stop(ts);
	mutex_unlock(&ts->lock);
}

static const struct of_device_id ft3680_of_match[] = {
	{ .compatible = "focaltech,ft3680" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft3680_of_match);

static const struct spi_device_id ft3680_ids[] = {
	{ "ft3680" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft3680_ids);

static struct spi_driver ft3680_driver = {
	.driver = {
		.name = "focaltech-ft3680",
		.of_match_table = ft3680_of_match,
		.pm = pm_sleep_ptr(&ft3680_pm_ops),
	},
	.probe = ft3680_probe,
	.remove = ft3680_remove,
	.id_table = ft3680_ids,
};
module_spi_driver(ft3680_driver);

MODULE_DESCRIPTION("FocalTech FT3680 SPI touchscreen");
MODULE_LICENSE("GPL");
