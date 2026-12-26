// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synaptics TouchComm touchscreen driver (SPI and I2C)
 *
 * Supports controllers that speak version 1 of the Synaptics TouchComm
 * protocol, such as the S3908 in the Google Pixel 7 Pro.
 *
 * Protocol and touch report parsing follow Google's GPL Synaptics TouchComm
 * driver for Pixel devices:
 *   Copyright (C) 2017-2020 Synaptics Incorporated
 *
 * I2C transport based on the TouchComm driver by Vsevolod Nevorotov.
 *
 * TouchComm v1 in brief. The host writes commands as
 *
 *	command (1) | payload length (2, LE) | payload [| CRC-16 (2, LE)]
 *
 * and the device raises ATTN (a level-low interrupt) when it has a message.
 * Every message starts with a four byte header
 *
 *	0xa5 | status or report code (1) | payload length (2, LE)
 *
 * which the SPI host reads on its own. The payload is fetched with a second read
 * that the device prefixes with 0xa5 0x03 ("continued read") and ends with
 * a 0x5a padding byte, optionally followed by a CRC-16. Codes below 0x10 are
 * command responses; 0x10 and up are reports (identify, touch, ...).
 *
 * Touch reports are bit streams. Their layout is described by the touch
 * report configuration, a small byte code that the firmware hands out and
 * that this driver interprets for each report.
 */

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/crc-itu-t.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#include <drm/drm_panel.h>

#define TCM_MARKER			0xa5
#define TCM_PADDING			0x5a
#define TCM_HEADER_SIZE			4

/* Largest payload we read in one go; longer messages are read in chunks. */
#define TCM_MAX_PAYLOAD			2048
/* 0xa5 0x03 + payload + padding + CRC */
#define TCM_XFER_SIZE			(TCM_MAX_PAYLOAD + 5)

#define TCM_MAX_OBJECTS			10
#define TCM_CMD_TIMEOUT_MS		1000
#define TCM_IDENTIFY_TIMEOUT_MS		1000
#define TCM_READ_RETRIES		10

/* Commands */
#define TCM_CMD_IDENTIFY		0x02
#define TCM_CMD_RESET			0x04
#define TCM_CMD_DISABLE_REPORT		0x06
#define TCM_CMD_RUN_APP_FW		0x14
#define TCM_CMD_GET_APP_INFO		0x20
#define TCM_CMD_GET_TOUCH_REPORT_CONFIG	0x25

/* Status codes */
#define TCM_STATUS_IDLE			0x00
#define TCM_STATUS_OK			0x01
#define TCM_STATUS_CONTINUED_READ	0x03

/* Report codes */
#define TCM_REPORT_IDENTIFY		0x10
#define TCM_REPORT_TOUCH		0x11
#define TCM_REPORT_HEAT_MAP		0xc3

/* Firmware modes in the identify report */
#define TCM_MODE_APP_FW			0x01

/* Touch report configuration codes */
#define TCM_TR_END			0x00
#define TCM_TR_FOREACH_ACTIVE_OBJECT	0x01
#define TCM_TR_FOREACH_OBJECT		0x02
#define TCM_TR_FOREACH_END		0x03
#define TCM_TR_PAD_TO_NEXT_BYTE		0x04
#define TCM_TR_OBJECT_N_INDEX		0x06
#define TCM_TR_OBJECT_N_CLASSIFICATION	0x07
#define TCM_TR_OBJECT_N_X_POSITION	0x08
#define TCM_TR_OBJECT_N_Y_POSITION	0x09
#define TCM_TR_OBJECT_N_Z		0x0a
#define TCM_TR_OBJECT_N_X_WIDTH		0x0b
#define TCM_TR_OBJECT_N_Y_WIDTH		0x0c
#define TCM_TR_NUM_OF_ACTIVE_OBJECTS	0x18

/* Object classifications */
#define TCM_OBJ_LIFT			0
#define TCM_OBJ_FINGER			1
#define TCM_OBJ_GLOVED			2
#define TCM_OBJ_STYLUS			3
#define TCM_OBJ_SMALL			5
#define TCM_OBJ_PALM			6

struct tcm_identify {
	u8 version;
	u8 mode;
	char part_number[16];
	__le32 build_id;
	__le16 max_write_size;
} __packed;

struct tcm_app_info {
	__le16 version;
	__le16 status;
	__le16 static_config_size;
	__le16 dynamic_config_size;
	__le16 app_config_start_write_block;
	__le16 app_config_size;
	__le16 max_touch_report_config_size;
	__le16 max_touch_report_payload_size;
	u8 customer_config_id[16];
	__le16 max_x;
	__le16 max_y;
	__le16 max_objects;
	__le16 num_of_buttons;
	__le16 num_of_image_rows;
	__le16 num_of_image_cols;
	__le16 has_hybrid_data;
} __packed;

struct tcm_object {
	u8 status;
	u32 x;
	u32 y;
	u32 z;
	u32 x_width;
	u32 y_width;
};

struct tcm_ts;
typedef int (*tcm_command_fn)(struct tcm_ts *ts, u8 cmd, const u8 *payload,
			      unsigned int len, void *resp, unsigned int resp_size);

struct tcm_ts {
	struct device *dev;
	unsigned short bustype;
	tcm_command_fn command;
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct touchscreen_properties prop;

	/* Serialises bus transfers (the IRQ thread and command writers). */
	struct mutex io_lock;
	/* One command in flight at a time. */
	struct mutex cmd_lock;

	struct completion cmd_done;
	struct completion identify_done;
	u8 cmd;
	u8 resp_code;
	unsigned int resp_len;
	u8 resp[TCM_MAX_PAYLOAD];

	bool has_crc;
	bool crc_known;
	u16 max_write_size;

	struct tcm_identify id;
	struct tcm_app_info app;
	unsigned int max_x;
	unsigned int max_y;
	unsigned int max_objects;
	u8 *report_cfg;
	unsigned int report_cfg_len;
	unsigned int report_cfg_size;
	struct tcm_object objs[TCM_MAX_OBJECTS];
	bool input_ready;
	u16 default_report_mode;
	u8 report_mode;

	/* The message read before the current one, for desync reports */
	u8 last_code;
	unsigned int last_len;
	unsigned int desyncs;

	/* Message being read; DMA safe. */
	u8 *rx;
	u8 *tx;

	/* Display blanking and system sleep can happen independently. */
	struct drm_panel_follower panel_follower;
	bool panel_off;
	bool gesturing;

	/*
	 * When armed as a system wake source the IRQ thread leaves a
	 * pending report for resume, with the line masked. The parent
	 * bus controller may already be asleep.
	 */
	bool suspended;
	bool irq_deferred;
};

#if IS_ENABLED(CONFIG_SPI_MASTER)
static int tcm_spi_read(struct tcm_ts *ts, u8 *buf, unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = buf,
		.len = len,
	};

	/* The device clocks out data while it sees 0xff on MOSI. */
	return spi_sync_transfer(ts->spi, &xfer, 1);
}

/*
 * Read a message header or payload. A device that is not ready yet answers
 * with 0xff instead of the 0xa5 marker; retry for a while, like Synaptics'
 * reference driver does.
 */
static int tcm_read_packet(struct tcm_ts *ts, unsigned int len)
{
	int retry, error;

	for (retry = 0; retry < TCM_READ_RETRIES; retry++) {
		error = tcm_spi_read(ts, ts->rx, len);
		if (error)
			return error;
		if (ts->rx[0] == TCM_MARKER)
			return 0;
		usleep_range(5000, 10000);
	}

	return -EAGAIN;
}

static int tcm_spi_write(struct tcm_ts *ts, const u8 *buf, unsigned int len)
{
	struct spi_transfer xfer = {
		.tx_buf = buf,
		.len = len,
	};

	return spi_sync_transfer(ts->spi, &xfer, 1);
}

/*
 * Read the payload of the message whose header was just read. Called with
 * io_lock held. Up to TCM_MAX_PAYLOAD bytes land in ts->rx + 2; anything
 * beyond that is read and dropped.
 */
static int tcm_read_payload(struct tcm_ts *ts, unsigned int len)
{
	unsigned int extra = ts->crc_known ? (ts->has_crc ? 2 : 0) : 2;
	unsigned int xfer_len;
	int error;

	if (len > TCM_MAX_PAYLOAD) {
		/*
		 * Chunked continued reads: each one is prefixed by 0xa5 0x03
		 * again. Read the head into rx and drop the rest.
		 */
		unsigned int left = len + 1 + extra;

		dev_warn_ratelimited(ts->dev,
				     "dropping %u bytes of a %u byte message\n",
				     len - TCM_MAX_PAYLOAD, len);
		while (left) {
			unsigned int chunk = min(left, TCM_XFER_SIZE - 2);

			error = tcm_read_packet(ts, chunk + 2);
			if (error)
				return error;
			if (ts->rx[1] != TCM_STATUS_CONTINUED_READ)
				return -EIO;
			left -= chunk;
		}
		return -EOVERFLOW;
	}

	xfer_len = 2 + len + 1 + extra;
	error = tcm_read_packet(ts, xfer_len);
	if (error) {
		dev_err_ratelimited(ts->dev,
				    "no payload for %u byte message: %d\n",
				    len, error);
		return error;
	}

	if (ts->rx[1] != TCM_STATUS_CONTINUED_READ) {
		dev_err_ratelimited(ts->dev,
				    "bad continued read header %02x %02x\n",
				    ts->rx[0], ts->rx[1]);
		return -EIO;
	}

	/*
	 * Firmware with message CRCs enabled appends a CRC-16 after the
	 * padding byte; without, the device keeps sending padding. Decide
	 * once, on the first message with a payload (the identify report).
	 */
	if (!ts->crc_known) {
		u8 a = ts->rx[xfer_len - 2];
		u8 b = ts->rx[xfer_len - 1];

		/*
		 * Without CRCs the device sends padding after the message, or
		 * starts the next chunk (0xa5 0x03). A CRC that happens to be
		 * 0xa5 0x03 (1 in 65,536, once per probe) is read as no CRC.
		 */
		ts->has_crc = !((a == TCM_PADDING && b == TCM_PADDING) ||
				(a == TCM_MARKER && b == TCM_STATUS_CONTINUED_READ));
		ts->crc_known = true;
	}

	return 0;
}

static void tcm_handle_identify(struct tcm_ts *ts, const u8 *data,
				unsigned int len)
{
	memset(&ts->id, 0, sizeof(ts->id));
	memcpy(&ts->id, data, min_t(unsigned int, len, sizeof(ts->id)));
	ts->max_write_size = le16_to_cpu(ts->id.max_write_size);

	complete(&ts->identify_done);
}

#endif /* CONFIG_SPI_MASTER */

static u32 tcm_get_bits(const u8 *report, unsigned int size,
			unsigned int offset, unsigned int bits)
{
	u32 val = 0;
	unsigned int done = 0;

	if (!bits || bits > 32 || offset + bits > size * 8)
		return 0;

	while (done < bits) {
		unsigned int bit = offset % 8;
		unsigned int n = min(8 - bit, bits - done);
		u32 byte = (report[offset / 8] >> bit) & GENMASK(n - 1, 0);

		val |= byte << done;
		done += n;
		offset += n;
	}

	return val;
}

/* Index just past the FOREACH_END that closes the loop body at @idx. */
static unsigned int tcm_skip_foreach(const u8 *cfg, unsigned int len,
				     unsigned int idx)
{
	while (idx < len) {
		u8 code = cfg[idx++];

		switch (code) {
		case TCM_TR_END:
			return len;
		case TCM_TR_FOREACH_END:
			return idx;
		case TCM_TR_FOREACH_ACTIVE_OBJECT:
		case TCM_TR_FOREACH_OBJECT:
		case TCM_TR_PAD_TO_NEXT_BYTE:
			break;
		default:
			idx++;	/* bit count */
			break;
		}
	}

	return len;
}

static void tcm_parse_touch_report(struct tcm_ts *ts, const u8 *report,
				   unsigned int size)
{
	const u8 *cfg = ts->report_cfg;
	unsigned int len = ts->report_cfg_len;
	unsigned int idx = 0, offset = 0, obj = 0, loop_start = 0;
	unsigned int active = 0, done = 0;
	bool active_only = false, have_active = false;

	memset(ts->objs, 0, sizeof(ts->objs));

	while (idx < len) {
		u8 code = cfg[idx++];
		unsigned int bits;
		u32 val;

		switch (code) {
		case TCM_TR_END:
			return;
		case TCM_TR_FOREACH_ACTIVE_OBJECT:
		case TCM_TR_FOREACH_OBJECT:
			active_only = code == TCM_TR_FOREACH_ACTIVE_OBJECT;
			obj = 0;
			done = 0;
			loop_start = idx;
			continue;
		case TCM_TR_FOREACH_END:
			obj++;
			done++;
			if (done >= ts->max_objects)
				continue;
			if (active_only) {
				if (have_active ? done < active
						: offset < size * 8)
					idx = loop_start;
			} else {
				idx = loop_start;
			}
			continue;
		case TCM_TR_PAD_TO_NEXT_BYTE:
			offset = round_up(offset, 8);
			continue;
		}

		if (idx >= len)
			return;
		bits = cfg[idx++];
		if (offset + bits > size * 8)
			return;
		val = tcm_get_bits(report, size, offset, bits);
		offset += bits;

		if (code == TCM_TR_NUM_OF_ACTIVE_OBJECTS) {
			active = val;
			have_active = true;
			if (!active)
				idx = tcm_skip_foreach(cfg, len, idx);
			continue;
		}

		if (code == TCM_TR_OBJECT_N_INDEX) {
			obj = val;
			continue;
		}

		if (obj >= TCM_MAX_OBJECTS)
			continue;

		switch (code) {
		case TCM_TR_OBJECT_N_CLASSIFICATION:
			ts->objs[obj].status = val;
			break;
		case TCM_TR_OBJECT_N_X_POSITION:
			ts->objs[obj].x = val;
			break;
		case TCM_TR_OBJECT_N_Y_POSITION:
			ts->objs[obj].y = val;
			break;
		case TCM_TR_OBJECT_N_Z:
			ts->objs[obj].z = val;
			break;
		case TCM_TR_OBJECT_N_X_WIDTH:
			ts->objs[obj].x_width = val;
			break;
		case TCM_TR_OBJECT_N_Y_WIDTH:
			ts->objs[obj].y_width = val;
			break;
		default:
			/* Timestamps, noise state, gestures, vendor data... */
			break;
		}
	}
}

static void tcm_report_touch(struct tcm_ts *ts, const u8 *report,
			     unsigned int size)
{
	struct input_dev *input = ts->input;
	unsigned int i;

	tcm_parse_touch_report(ts, report, size);

	for (i = 0; i < ts->max_objects; i++) {
		struct tcm_object *o = &ts->objs[i];
		int tool;

		switch (o->status) {
		case TCM_OBJ_FINGER:
		case TCM_OBJ_GLOVED:
		case TCM_OBJ_STYLUS:
		case TCM_OBJ_SMALL:
			tool = MT_TOOL_FINGER;
			break;
		case TCM_OBJ_PALM:
			tool = MT_TOOL_PALM;
			break;
		default:
			continue;	/* lifted: dropped by INPUT_MT_DROP_UNUSED */
		}

		input_mt_slot(input, i);
		input_mt_report_slot_state(input, tool, true);
		touchscreen_report_pos(input, &ts->prop, o->x, o->y, true);
		input_report_abs(input, ABS_MT_PRESSURE, min(o->z ?: 1, 255u));
		input_report_abs(input, ABS_MT_TOUCH_MAJOR,
				 max(o->x_width, o->y_width));
		input_report_abs(input, ABS_MT_TOUCH_MINOR,
				 min(o->x_width, o->y_width));
	}

	input_mt_sync_frame(input);
	input_sync(input);
}

/* The level interrupt remains asserted until we can use the bus again. */
static bool tcm_defer_irq(struct tcm_ts *ts, int irq)
{
	if (!READ_ONCE(ts->suspended))
		return false;

	disable_irq_nosync(irq);
	WRITE_ONCE(ts->irq_deferred, true);
	/* Also abort an in-progress suspend if the IRQ core hasn't done so. */
	pm_wakeup_dev_event(ts->dev, 0, true);
	return true;
}

#if IS_ENABLED(CONFIG_SPI_MASTER)
/* Read and dispatch one message. Called from the IRQ thread. */
static int tcm_read_message(struct tcm_ts *ts)
{
	u8 hdr[TCM_HEADER_SIZE];
	unsigned int len;
	u8 code;
	int error;

	mutex_lock(&ts->io_lock);

	error = tcm_read_packet(ts, TCM_HEADER_SIZE);
	if (error) {
		dev_err_ratelimited(ts->dev,
				    "bad message header %*ph\n",
				    TCM_HEADER_SIZE, ts->rx);
		goto out_unlock;
	}
	memcpy(hdr, ts->rx, sizeof(hdr));

	code = hdr[1];
	len = get_unaligned_le16(&hdr[2]);
	/*
	 * A "continued read" header here means this read landed in the middle
	 * of a message whose payload was not taken (the stream of 0xc3 frames
	 * does this now and then). Its length field is payload data, so
	 * reading that many bytes would stall everything: drop it and resync.
	 */
	if (code == TCM_STATUS_CONTINUED_READ) {
		/* A touched screen does this a few times a second */
		if (!ts->desyncs++)
			dev_warn(ts->dev,
				 "Out-of-sync continued read after message %#04x of %u bytes (more are only counted)\n",
				 ts->last_code, ts->last_len);
		else
			dev_dbg(ts->dev,
				"Out-of-sync continued read #%u after message %#04x of %u bytes\n",
				ts->desyncs, ts->last_code, ts->last_len);
		goto out_unlock;
	}
	ts->last_code = code;
	ts->last_len = len;
	if (code == TCM_STATUS_IDLE)
		goto out_unlock;

	if (len) {
		error = tcm_read_payload(ts, len);
		if (error)
			goto out_unlock;
	}

	mutex_unlock(&ts->io_lock);

	if (code >= TCM_REPORT_IDENTIFY) {
		if (code == TCM_REPORT_TOUCH) {
			if (READ_ONCE(ts->input_ready))
				tcm_report_touch(ts, ts->rx + 2, len);
		} else if (code == TCM_REPORT_IDENTIFY) {
			dev_dbg(ts->dev, "identify report\n");
			tcm_handle_identify(ts, ts->rx + 2, len);
			/* It is the answer to a RESET command */
			if (ts->cmd == TCM_CMD_RESET) {
				ts->resp_code = TCM_STATUS_OK;
				ts->resp_len = 0;
				complete(&ts->cmd_done);
			}
		}
		return 0;
	}

	/* A response to the command in flight */
	if (!ts->cmd) {
		dev_warn_ratelimited(ts->dev,
				     "unexpected status %#04x\n", code);
		return 0;
	}

	ts->resp_code = code;
	ts->resp_len = min_t(unsigned int, len, sizeof(ts->resp));
	memcpy(ts->resp, ts->rx + 2, ts->resp_len);
	complete(&ts->cmd_done);
	return 0;

out_unlock:
	mutex_unlock(&ts->io_lock);
	return error;
}

static irqreturn_t tcm_irq(int irq, void *data)
{
	struct tcm_ts *ts = data;

	if (tcm_defer_irq(ts, irq))
		return IRQ_HANDLED;

	tcm_read_message(ts);

	return IRQ_HANDLED;
}

/*
 * Send a command and wait for its response, which the IRQ thread reads.
 * Returns the response payload length.
 */
static int tcm_spi_command(struct tcm_ts *ts, u8 cmd, const u8 *payload,
		       unsigned int len, void *resp, unsigned int resp_size)
{
	unsigned int size = 3 + len + (ts->has_crc ? 2 : 0);
	int error;

	if (size > TCM_XFER_SIZE ||
	    (ts->max_write_size && size > ts->max_write_size))
		return -E2BIG;

	mutex_lock(&ts->cmd_lock);

	mutex_lock(&ts->io_lock);
	ts->tx[0] = cmd;
	put_unaligned_le16(len, &ts->tx[1]);
	if (len)
		memcpy(&ts->tx[3], payload, len);
	if (ts->has_crc)
		put_unaligned_le16(crc_itu_t(0xffff, ts->tx, 3 + len),
				   &ts->tx[3 + len]);

	reinit_completion(&ts->cmd_done);
	ts->cmd = cmd;
	error = tcm_spi_write(ts, ts->tx, size);
	/* Reads clock out 0xff */
	memset(ts->tx, 0xff, TCM_XFER_SIZE);
	mutex_unlock(&ts->io_lock);
	if (error)
		goto out;

	if (!wait_for_completion_timeout(&ts->cmd_done,
					 msecs_to_jiffies(TCM_CMD_TIMEOUT_MS))) {
		dev_err(ts->dev, "command %#04x timed out\n", cmd);
		error = -ETIMEDOUT;
		goto out;
	}

	if (ts->resp_code != TCM_STATUS_OK) {
		dev_err(ts->dev, "command %#04x failed: status %#04x\n",
			cmd, ts->resp_code);
		error = -EIO;
		goto out;
	}

	if (resp)
		memcpy(resp, ts->resp, min(ts->resp_len, resp_size));
	error = ts->resp_len;

out:
	ts->cmd = 0;
	mutex_unlock(&ts->cmd_lock);
	return error;
}

static int tcm_wait_identify(struct tcm_ts *ts)
{
	unsigned long timeout = msecs_to_jiffies(TCM_IDENTIFY_TIMEOUT_MS);

	if (wait_for_completion_timeout(&ts->identify_done, timeout))
		return 0;

	return -ETIMEDOUT;
}

static int tcm_reset_and_identify(struct tcm_ts *ts)
{
	struct device *dev = ts->dev;
	u8 report = TCM_REPORT_HEAT_MAP;
	u8 id[sizeof(ts->id)];
	int error;

	reinit_completion(&ts->identify_done);

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	msleep(20);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);

	error = tcm_wait_identify(ts);
	if (error) {
		/* Tell a dead bus from a dead interrupt line */
		disable_irq(ts->spi->irq);
		tcm_read_message(ts);
		enable_irq(ts->spi->irq);
		if (try_wait_for_completion(&ts->identify_done)) {
			dev_err(dev, "identify report read, but ATTN interrupt never fired\n");
			return error;
		}

		/*
		 * On some units the reset line does not restart the controller:
		 * it keeps running its application firmware and streaming
		 * reports, so no identify report follows. Ask for it, as
		 * Google's driver does (syna_tcm_v1_detect()).
		 */
		dev_warn(dev, "no identify report after reset, sending IDENTIFY\n");
		reinit_completion(&ts->identify_done);
		error = ts->command(ts, TCM_CMD_IDENTIFY, NULL, 0,
				    id, sizeof(id));
		if (error > 0) {
			/* The response carries the identify record */
			tcm_handle_identify(ts, id, min_t(int, error, sizeof(id)));
		} else if (error < 0) {
			dev_warn(dev, "IDENTIFY failed: %d, sending RESET\n", error);
			reinit_completion(&ts->identify_done);
			error = ts->command(ts, TCM_CMD_RESET, NULL, 0, NULL, 0);
			if (error < 0) {
				dev_err(dev, "RESET failed: %d\n", error);
				return error;
			}
			error = tcm_wait_identify(ts);
			if (error) {
				dev_err(dev, "no identify report after RESET\n");
				return error;
			}
		} else {
			/*
			 * The Pixel 7 Pro unit this was found on acknowledges
			 * both IDENTIFY and RESET without a payload, sends no
			 * identify report for either, and RESET does not
			 * restart it. It is alive and in application mode, so
			 * carry on without the identify record (the part
			 * number and build id stay unknown).
			 */
			dev_warn(dev, "IDENTIFY answered without an identify record, assuming application firmware\n");
			memset(&ts->id, 0, sizeof(ts->id));
			ts->id.mode = TCM_MODE_APP_FW;
		}

		/*
		 * A controller left running streams heat map frames (report
		 * 0xc3) at the display rate; this driver does not use them.
		 * Ask it to stop, as Google's driver does at suspend. Touch
		 * reports stay on.
		 */
		error = ts->command(ts, TCM_CMD_DISABLE_REPORT, &report, 1,
				    NULL, 0);
		if (error < 0)
			dev_warn(dev, "could not disable report %#04x: %d\n",
				 report, error);
	}

	if (ts->id.mode != TCM_MODE_APP_FW) {
		dev_info(dev, "firmware mode %#04x, starting application firmware\n",
			 ts->id.mode);
		reinit_completion(&ts->identify_done);
		error = ts->command(ts, TCM_CMD_RUN_APP_FW, NULL, 0, NULL, 0);
		if (error < 0)
			return error;
		error = tcm_wait_identify(ts);
		if (error)
			return error;
		if (ts->id.mode != TCM_MODE_APP_FW) {
			dev_err(dev, "application firmware not running (mode %#04x)\n",
				ts->id.mode);
			return -ENODEV;
		}
	}

	return 0;
}

#endif /* CONFIG_SPI_MASTER */

static int tcm_read_config(struct tcm_ts *ts)
{
	int ret;

	ret = ts->command(ts, TCM_CMD_GET_TOUCH_REPORT_CONFIG, NULL, 0,
			  ts->report_cfg, ts->report_cfg_size);
	if (ret < 0)
		return ret;
	if (!ret) {
		dev_err(ts->dev, "empty touch report configuration\n");
		return -EIO;
	}
	if (ret > ts->report_cfg_size)
		return -EMSGSIZE;
	ts->report_cfg_len = ret;
	dev_dbg(ts->dev, "touch report config: %*ph\n",
		ts->report_cfg_len, ts->report_cfg);

	return 0;
}

static int tcm_get_info(struct tcm_ts *ts)
{
	struct device *dev = ts->dev;
	unsigned int cfg_size;
	int ret;

	ret = ts->command(ts, TCM_CMD_GET_APP_INFO, NULL, 0,
			  &ts->app, sizeof(ts->app));
	if (ret < 0)
		return ret;
	if (ret < (int)(offsetof(struct tcm_app_info, max_objects) + 2)) {
		dev_err(dev, "short application info (%d bytes)\n", ret);
		return -EIO;
	}

	ts->max_x = le16_to_cpu(ts->app.max_x);
	ts->max_y = le16_to_cpu(ts->app.max_y);
	ts->max_objects = min_t(unsigned int,
				le16_to_cpu(ts->app.max_objects),
				TCM_MAX_OBJECTS);
	if (!ts->max_x || !ts->max_y || !ts->max_objects) {
		dev_err(dev, "invalid sensor size %ux%u, %u objects\n",
			ts->max_x, ts->max_y, ts->max_objects);
		return -EINVAL;
	}
	if (le16_to_cpu(ts->app.status))
		dev_warn(dev, "application firmware status %#06x\n",
			 le16_to_cpu(ts->app.status));

	cfg_size = le16_to_cpu(ts->app.max_touch_report_config_size);
	if (!cfg_size || cfg_size > TCM_MAX_PAYLOAD)
		cfg_size = TCM_MAX_PAYLOAD;
	ts->report_cfg = devm_kzalloc(dev, cfg_size, GFP_KERNEL);
	if (!ts->report_cfg)
		return -ENOMEM;

	ts->report_cfg_size = cfg_size;
	return tcm_read_config(ts);
}

static int tcm_input_init(struct tcm_ts *ts)
{
	struct device *dev = ts->dev;
	struct input_dev *input;
	u32 x_mm, y_mm;
	int width_max = ts->bustype == BUS_I2C ? 4095 : 255;
	int error;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "Synaptics TouchComm Touchscreen";
	input->phys = "input/ts";
	input->id.bustype = ts->bustype;
	input->id.vendor = 0x06cb;
	input->id.version = le32_to_cpu(ts->id.build_id) & 0xffff;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, width_max, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, width_max, 0, 0);
	input_set_abs_params(input, ABS_MT_TOOL_TYPE, 0, MT_TOOL_MAX, 0, 0);

	if (ts->bustype == BUS_I2C && device_property_read_bool(dev, "wakeup-source"))
		input_set_capability(input, EV_KEY, KEY_WAKEUP);

	touchscreen_parse_properties(input, true, &ts->prop);

	if (!device_property_read_u32(dev, "touchscreen-x-mm", &x_mm) &&
	    !device_property_read_u32(dev, "touchscreen-y-mm", &y_mm) &&
	    x_mm && y_mm) {
		input_abs_set_res(input, ABS_MT_POSITION_X,
				  (input_abs_get_max(input, ABS_MT_POSITION_X) + 1) / x_mm);
		input_abs_set_res(input, ABS_MT_POSITION_Y,
				  (input_abs_get_max(input, ABS_MT_POSITION_Y) + 1) / y_mm);
	}

	error = input_mt_init_slots(input, ts->max_objects,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;

	ts->input = input;

	error = input_register_device(input);
	if (error)
		return error;

	WRITE_ONCE(ts->input_ready, true);
	return 0;
}

static struct tcm_ts *tcm_alloc(struct device *dev, unsigned short bustype,
				tcm_command_fn command)
{
	struct tcm_ts *ts;
	int error;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return ERR_PTR(-ENOMEM);

	ts->dev = dev;
	ts->bustype = bustype;
	ts->command = command;
	dev_set_drvdata(dev, ts);

	ts->rx = devm_kzalloc(dev, TCM_XFER_SIZE, GFP_KERNEL);
	ts->tx = devm_kmalloc(dev, TCM_XFER_SIZE, GFP_KERNEL);
	if (!ts->rx || !ts->tx)
		return ERR_PTR(-ENOMEM);

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_cast_probe(dev, ts->reset_gpio, "failed to get reset GPIO\n");

	/* Keep the analog rail ahead of the digital rail, as at cold startup. */
	error = devm_regulator_get_enable(dev, "avdd");
	if (error)
		return dev_err_ptr_probe(dev, error, "failed to enable analog supply\n");
	error = devm_regulator_get_enable(dev, "vdd");
	if (error)
		return dev_err_ptr_probe(dev, error, "failed to enable digital supply\n");

	return ts;
}

static const struct of_device_id tcm_of_match[] = {
	{ .compatible = "syna,s3908" },
	{ }
};
MODULE_DEVICE_TABLE(of, tcm_of_match);

#if IS_ENABLED(CONFIG_SPI_MASTER)
static int tcm_spi_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct tcm_ts *ts;
	int error;

	spi->bits_per_word = 8;
	error = spi_setup(spi);
	if (error)
		return error;

	ts = tcm_alloc(dev, BUS_SPI, tcm_spi_command);
	if (IS_ERR(ts))
		return PTR_ERR(ts);

	ts->spi = spi;
	mutex_init(&ts->io_lock);
	mutex_init(&ts->cmd_lock);
	init_completion(&ts->cmd_done);
	init_completion(&ts->identify_done);
	memset(ts->tx, 0xff, TCM_XFER_SIZE);
	msleep(200);

	error = devm_request_threaded_irq(dev, spi->irq, NULL, tcm_irq,
					  IRQF_ONESHOT | IRQF_NO_AUTOEN,
					  dev_name(dev), ts);
	if (error)
		return dev_err_probe(dev, error, "failed to request IRQ\n");

	enable_irq(spi->irq);

	error = tcm_reset_and_identify(ts);
	if (error)
		return dev_err_probe(dev, error, "device did not identify\n");

	/* Able to wake the system on a touch; off until user space asks. */
	device_set_wakeup_capable(dev, true);

	dev_info(dev, "%.16s, TouchComm v%u, build %u, message CRC %s\n",
		 ts->id.part_number, ts->id.version,
		 le32_to_cpu(ts->id.build_id),
		 ts->has_crc ? "on" : "off");

	error = tcm_get_info(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to read sensor info\n");

	dev_info(dev, "app fw %#06x, config %16phN, %ux%u, %u objects, %u byte report config\n",
		 le16_to_cpu(ts->app.version), ts->app.customer_config_id,
		 ts->max_x + 1, ts->max_y + 1, ts->max_objects,
		 ts->report_cfg_len);

	/*
	 * Touch reports that arrive before the input device exists are
	 * dropped by tcm_read_message().
	 */
	error = tcm_input_init(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to register input\n");

	return 0;
}

/*
 * Keep the attention interrupt from reading anything across system sleep:
 * it can fire after the SPI controller has suspended, and a read then
 * fails part way and leaves the message stream out of step.
 *
 * By default the interrupt is simply off. When user space has enabled the
 * device as a wakeup source (power/wakeup), it stays on and armed for
 * wakeup instead, so a touch wakes the system (double tap to wake from
 * suspend-to-idle); the IRQ thread then defers the read to tcm_resume().
 */
static int tcm_suspend(struct device *dev)
{
	struct tcm_ts *ts = dev_get_drvdata(dev);
	int irq = ts->spi->irq;

	if (!device_may_wakeup(dev)) {
		disable_irq(irq);
		return 0;
	}

	WRITE_ONCE(ts->suspended, true);
	/* A thread already reading finishes before the bus can suspend. */
	synchronize_irq(irq);
	if (enable_irq_wake(irq))
		dev_warn(dev, "could not arm the touch interrupt for wakeup\n");
	return 0;
}

static int tcm_resume(struct device *dev)
{
	struct tcm_ts *ts = dev_get_drvdata(dev);
	int irq = ts->spi->irq;

	if (!READ_ONCE(ts->suspended)) {
		enable_irq(irq);
		return 0;
	}

	disable_irq_wake(irq);
	/* The IRQ thread can't be in its deferral once this returns. */
	synchronize_irq(irq);
	WRITE_ONCE(ts->suspended, false);
	if (READ_ONCE(ts->irq_deferred)) {
		WRITE_ONCE(ts->irq_deferred, false);
		/* Still asserted, so the thread now reads what woke us. */
		enable_irq(irq);
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tcm_pm_ops, tcm_suspend, tcm_resume);

static const struct spi_device_id tcm_spi_ids[] = {
	{ "s3908" },
	{ }
};
MODULE_DEVICE_TABLE(spi, tcm_spi_ids);

static struct spi_driver tcm_driver = {
	.driver = {
		.name = "synaptics-tcm",
		.of_match_table = tcm_of_match,
		.pm = pm_sleep_ptr(&tcm_pm_ops),
	},
	.id_table = tcm_spi_ids,
	.probe = tcm_spi_probe,
};
#endif /* CONFIG_SPI_MASTER */

#if IS_ENABLED(CONFIG_I2C)
/*
 * I2C firmware boots from flash. Unlike SPI, it sends the first 60
 * payload bytes with the header and expects command responses to be
 * polled with ATTN masked. Each transfer is at most 64 bytes.
 */
#define TCM_I2C_CHUNK			64
#define TCM_CMD_ENABLE_REPORT		0x05
#define TCM_CMD_GET_DYNAMIC_CONFIG	0x23
#define TCM_CMD_SET_DYNAMIC_CONFIG	0x24
#define TCM_CMD_SET_TOUCH_REPORT_CONFIG	0x26
#define TCM_CMD_ENTER_DEEP_SLEEP	0x2c
#define TCM_CMD_EXIT_DEEP_SLEEP		0x2d
#define TCM_STATUS_BUSY			0x02
#define TCM_DC_WAKEUP_GESTURE_MODE	0x09
#define TCM_DC_REPORT_RATE		0xe6
#define TCM_DC_GESTURE_MASK		0xfe
#define TCM_TR_GESTURE_DOUBLE_TAP	0x10
#define TCM_TR_GESTURE_INFO		0xc6
#define TCM_TR_GESTURE_COORDINATE	0xc7

static const u8 tcm_default_config[] = {
	TCM_TR_FOREACH_ACTIVE_OBJECT,
	TCM_TR_OBJECT_N_INDEX, 4,
	TCM_TR_OBJECT_N_CLASSIFICATION, 4,
	TCM_TR_OBJECT_N_X_POSITION, 16,
	TCM_TR_OBJECT_N_Y_POSITION, 16,
	TCM_TR_OBJECT_N_Z, 8,
	TCM_TR_OBJECT_N_X_WIDTH, 12,
	TCM_TR_OBJECT_N_Y_WIDTH, 12,
	TCM_TR_FOREACH_END, TCM_TR_END,
};

static const u8 tcm_gesture_config[] = {
	TCM_TR_GESTURE_DOUBLE_TAP, 8,
	TCM_TR_GESTURE_INFO, 48,
	TCM_TR_GESTURE_COORDINATE, 192,
	TCM_TR_FOREACH_ACTIVE_OBJECT,
	TCM_TR_OBJECT_N_INDEX, 4,
	TCM_TR_OBJECT_N_CLASSIFICATION, 4,
	TCM_TR_OBJECT_N_X_POSITION, 16,
	TCM_TR_OBJECT_N_Y_POSITION, 16,
	TCM_TR_FOREACH_END, TCM_TR_END,
};

/* Return the payload length, or a negative errno. */
static int tcm_i2c_read(struct tcm_ts *ts, u8 *code)
{
	struct i2c_client *client = to_i2c_client(ts->dev);
	u8 buf[TCM_I2C_CHUNK];
	unsigned int size, copied, chunk;
	int ret;

	ret = i2c_master_recv(client, buf, sizeof(buf));
	if (ret != sizeof(buf))
		return ret < 0 ? ret : -EIO;
	if (buf[0] != TCM_MARKER)
		return -EPROTO;

	*code = buf[1];
	if (*code == TCM_STATUS_IDLE || *code == TCM_STATUS_BUSY ||
	    *code == TCM_STATUS_CONTINUED_READ)
		return 0;

	size = get_unaligned_le16(buf + 2);
	if (size > TCM_MAX_PAYLOAD)
		return -EMSGSIZE;

	copied = min_t(unsigned int, size, sizeof(buf) - TCM_HEADER_SIZE);
	memcpy(ts->rx, buf + TCM_HEADER_SIZE, copied);
	if (size < sizeof(buf) - TCM_HEADER_SIZE && buf[TCM_HEADER_SIZE + size] != TCM_PADDING)
		return -EPROTO;

	/* No continued read is needed for a lone padding byte. */
	while (copied < size) {
		bool last = size - copied <= sizeof(buf) - 3;
		unsigned int len;

		chunk = min_t(unsigned int, size - copied, sizeof(buf) - 3);
		len = 2 + chunk + last;
		ret = i2c_master_recv(client, buf, len);
		if (ret != len)
			return ret < 0 ? ret : -EIO;
		if (buf[0] != TCM_MARKER || buf[1] != TCM_STATUS_CONTINUED_READ ||
		    (last && buf[len - 1] != TCM_PADDING))
			return -EPROTO;

		memcpy(ts->rx + copied, buf + 2, chunk);
		copied += chunk;
	}

	return size;
}

static void tcm_i2c_gesture_report(struct tcm_ts *ts, unsigned int len)
{
	/* 8-bit ID, 48-bit information and 192-bit coordinates precede contacts. */
	if (len < 1 + 6 + 24 || ts->rx[0] != BIT(0) || !device_may_wakeup(ts->dev))
		return;

	input_report_key(ts->input, KEY_WAKEUP, 1);
	input_sync(ts->input);
	input_report_key(ts->input, KEY_WAKEUP, 0);
	input_sync(ts->input);
	pm_wakeup_event(ts->dev, 0);
}

/* Called only before requesting the IRQ or with the IRQ disabled. */
static int tcm_i2c_command(struct tcm_ts *ts, u8 cmd, const u8 *payload,
			   unsigned int len, void *resp, unsigned int resp_size)
{
	unsigned long deadline;
	u8 code;
	int ret;

	if (len > TCM_MAX_PAYLOAD)
		return -E2BIG;

	ts->tx[0] = cmd;
	put_unaligned_le16(len, ts->tx + 1);
	if (len)
		memcpy(ts->tx + 3, payload, len);
	ret = i2c_master_send(to_i2c_client(ts->dev), ts->tx, len + 3);
	if (ret != len + 3)
		return ret < 0 ? ret : -EIO;

	deadline = jiffies + msecs_to_jiffies(TCM_CMD_TIMEOUT_MS);
	do {
		usleep_range(15000, 20000);
		ret = tcm_i2c_read(ts, &code);
		if (ret == -EPROTO)
			continue;
		if (ret < 0)
			return ret;
		/* The panel may turn on with a gesture already in flight. */
		if (code == TCM_REPORT_TOUCH && ts->gesturing) {
			tcm_i2c_gesture_report(ts, ret);
			continue;
		}
		/* A live rate change can interleave a contact or lift report. */
		if (code == TCM_REPORT_TOUCH && len && payload[0] == TCM_DC_REPORT_RATE &&
		    (cmd == TCM_CMD_GET_DYNAMIC_CONFIG || cmd == TCM_CMD_SET_DYNAMIC_CONFIG)) {
			tcm_report_touch(ts, ts->rx, ret);
			continue;
		}
		if (code == TCM_STATUS_OK ||
		    (cmd == TCM_CMD_IDENTIFY && code == TCM_REPORT_IDENTIFY)) {
			if (resp)
				memcpy(resp, ts->rx, min_t(unsigned int, ret, resp_size));
			return ret;
		}
		if (code < TCM_REPORT_IDENTIFY && code != TCM_STATUS_IDLE &&
		    code != TCM_STATUS_BUSY && code != TCM_STATUS_CONTINUED_READ)
			return -EIO;
	} while (time_before(jiffies, deadline));

	return -ETIMEDOUT;
}

static bool tcm_has_coordinates(const u8 *cfg, unsigned int len)
{
	bool x = false, y = false;

	for (unsigned int i = 0; i < len && cfg[i] != TCM_TR_END; i++) {
		if (cfg[i] <= TCM_TR_PAD_TO_NEXT_BYTE)
			continue;
		if (cfg[i] == TCM_TR_OBJECT_N_X_POSITION)
			x = true;
		if (cfg[i] == TCM_TR_OBJECT_N_Y_POSITION)
			y = true;
		i++; /* bit count */
	}
	return x && y;
}

static int tcm_i2c_identify(struct tcm_ts *ts)
{
	int ret;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(1000);

	ret = tcm_i2c_command(ts, TCM_CMD_IDENTIFY, NULL, 0, &ts->id, sizeof(ts->id));
	if (ret < 0)
		return ret;
	if (ret < offsetofend(struct tcm_identify, part_number) || ts->id.mode != TCM_MODE_APP_FW)
		return -ENODEV;
	return 0;
}

/* Keep the cached normal layout intact while switching to gesture reports. */
static int tcm_i2c_set_config(struct tcm_ts *ts, const u8 *cfg, unsigned int len)
{
	int ret;

	ret = tcm_i2c_command(ts, TCM_CMD_SET_TOUCH_REPORT_CONFIG, cfg, len, NULL, 0);
	if (ret < 0)
		return ret;

	ret = tcm_i2c_command(ts, TCM_CMD_GET_TOUCH_REPORT_CONFIG, NULL, 0, NULL, 0);
	if (ret < 0)
		return ret;
	if (ret < len || memcmp(ts->rx, cfg, len))
		return -EPROTO;

	return 0;
}

static int tcm_i2c_enable_touch(struct tcm_ts *ts)
{
	u8 report = TCM_REPORT_TOUCH;
	int ret;

	ret = tcm_i2c_command(ts, TCM_CMD_ENABLE_REPORT, &report, 1, NULL, 0);
	return ret < 0 ? ret : 0;
}

static void tcm_i2c_report(struct tcm_ts *ts)
{
	u8 code;
	int len;

	len = tcm_i2c_read(ts, &code);
	if (len < 0 || code != TCM_REPORT_TOUCH || !ts->input_ready)
		return;

	if (ts->gesturing)
		tcm_i2c_gesture_report(ts, len);
	else
		tcm_report_touch(ts, ts->rx, len);
}

static irqreturn_t tcm_i2c_irq(int irq, void *data)
{
	struct tcm_ts *ts = data;

	if (!tcm_defer_irq(ts, irq))
		tcm_i2c_report(ts);

	return IRQ_HANDLED;
}

static int tcm_i2c_set_dynamic(struct tcm_ts *ts, u8 id, u16 value)
{
	u8 payload[] = { id, value & 0xff, value >> 8 };

	return tcm_i2c_command(ts, TCM_CMD_SET_DYNAMIC_CONFIG, payload, sizeof(payload),
			       NULL, 0);
}

static const struct drm_panel_follower_funcs tcm_i2c_panel_funcs;

static int tcm_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct tcm_ts *ts;
	bool gesture_layout;
	int error;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	ts = tcm_alloc(dev, BUS_I2C, tcm_i2c_command);
	if (IS_ERR(ts))
		return PTR_ERR(ts);

	mutex_init(&ts->cmd_lock);
	error = tcm_i2c_identify(ts);
	if (error)
		return dev_err_probe(dev, error, "device did not identify\n");

	error = tcm_get_info(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to read sensor info\n");

	/* Our gesture layout also contains X/Y, but only after a wake ID. */
	gesture_layout = ts->report_cfg_len >= sizeof(tcm_gesture_config) &&
			 !memcmp(ts->report_cfg, tcm_gesture_config, sizeof(tcm_gesture_config));
	if (gesture_layout) {
		error = tcm_i2c_set_dynamic(ts, TCM_DC_WAKEUP_GESTURE_MODE, 0);
		if (error < 0)
			return error;
	}

	if (gesture_layout || !tcm_has_coordinates(ts->report_cfg, ts->report_cfg_len)) {
		error = tcm_i2c_command(ts, TCM_CMD_SET_TOUCH_REPORT_CONFIG,
				      tcm_default_config, sizeof(tcm_default_config), NULL, 0);
		if (error < 0)
			return error;
		error = tcm_read_config(ts);
		if (error)
			return error;
		if (ts->report_cfg_len < sizeof(tcm_default_config) ||
		    memcmp(ts->report_cfg, tcm_default_config, sizeof(tcm_default_config)))
			return dev_err_probe(dev, -ENODEV, "unexpected touch layout\n");
	}

	error = tcm_i2c_enable_touch(ts);
	if (error)
		return error;

	error = tcm_input_init(ts);
	if (error)
		return error;

	error = devm_request_threaded_irq(dev, client->irq, NULL, tcm_i2c_irq,
					  IRQF_ONESHOT, dev_name(dev), ts);
	if (error)
		return error;

	if (!device_property_read_bool(dev, "wakeup-source"))
		return 0;

	error = devm_device_init_wakeup(dev);
	if (error || !drm_is_panel_follower(dev))
		return error;

	/* Keep screen-off gesture scanning opt-in via power/wakeup. */
	device_wakeup_disable(dev);
	ts->panel_follower.funcs = &tcm_i2c_panel_funcs;
	error = devm_drm_panel_add_follower(dev, &ts->panel_follower);
	if (error)
		return dev_err_probe(dev, error, "failed to follow display panel\n");

	return 0;
}

/*
 * The S3908 firmware uses selectors, not a linear frequency. Remember
 * the initial selector so a temporary override can be undone without
 * resetting the controller. Leave it alone until explicitly requested.
 */
static ssize_t report_rate_mode_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct tcm_ts *ts = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(ts->report_mode));
}

static ssize_t report_rate_mode_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct tcm_ts *ts = dev_get_drvdata(dev);
	int irq = to_i2c_client(dev)->irq;
	u8 id = TCM_DC_REPORT_RATE;
	__le16 initial;
	u8 mode;
	int ret;

	ret = kstrtou8(buf, 10, &mode);
	if (ret)
		return ret;
	if (mode > 3)
		return -EINVAL;

	guard(mutex)(&ts->cmd_lock);
	if (ts->suspended || ts->gesturing)
		return -EBUSY;
	if (!ts->input_ready)
		return -EIO;
	if (ts->report_mode == mode)
		return count;

	disable_irq(irq);
	if (!ts->report_mode) {
		ret = tcm_i2c_command(ts, TCM_CMD_GET_DYNAMIC_CONFIG, &id, 1,
				      &initial, sizeof(initial));
		if (ret < 0)
			goto out;
		if (ret != sizeof(initial)) {
			ret = -EPROTO;
			goto out;
		}
		ts->default_report_mode = le16_to_cpu(initial);
		if (ts->default_report_mode > 3) {
			ret = -EOPNOTSUPP;
			goto out;
		}
	}
	ret = tcm_i2c_set_dynamic(ts, id, mode ?: ts->default_report_mode);
	if (ret >= 0)
		WRITE_ONCE(ts->report_mode, mode);
out:
	enable_irq(irq);
	return ret < 0 ? ret : count;
}
static DEVICE_ATTR_RW(report_rate_mode);

static struct attribute *tcm_i2c_attrs[] = {
	&dev_attr_report_rate_mode.attr,
	NULL,
};
ATTRIBUTE_GROUPS(tcm_i2c);

/* All layout changes hold cmd_lock with the IRQ thread stopped. */
static int tcm_i2c_restore(struct tcm_ts *ts)
{
	int ret;

	if (ts->gesturing) {
		ret = tcm_i2c_set_dynamic(ts, TCM_DC_WAKEUP_GESTURE_MODE, 0);
		ts->gesturing = false;
		if (ret >= 0)
			ret = tcm_i2c_set_config(ts, ts->report_cfg, ts->report_cfg_len);
	} else if (ts->input_ready) {
		ret = tcm_i2c_command(ts, TCM_CMD_EXIT_DEEP_SLEEP, NULL, 0, NULL, 0);
	} else {
		/* Retry a failed recovery when the panel next comes back. */
		ret = -EIO;
	}

	if (ret < 0) {
		ret = tcm_i2c_identify(ts);
		/* A reset can leave the wake scanner armed independently of the layout. */
		if (!ret && device_can_wakeup(ts->dev))
			ret = tcm_i2c_set_dynamic(ts, TCM_DC_WAKEUP_GESTURE_MODE, 0);
		if (ret >= 0)
			ret = tcm_i2c_set_config(ts, ts->report_cfg, ts->report_cfg_len);
		if (!ret)
			ret = tcm_i2c_enable_touch(ts);
	}
	/* Never decode a gesture-only layout as ordinary contacts. */
	ts->input_ready = ret >= 0;
	if (ret >= 0 && ts->report_mode &&
	    tcm_i2c_set_dynamic(ts, TCM_DC_REPORT_RATE, ts->report_mode) < 0)
		dev_warn(ts->dev, "could not restore touch report mode\n");

	return ret < 0 ? ret : 0;
}

static void tcm_i2c_release_contacts(struct tcm_ts *ts)
{
	/* The low-power layouts don't report lifts. */
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static int tcm_i2c_gestures(struct tcm_ts *ts)
{
	int ret;

	tcm_i2c_release_contacts(ts);

	/* Leave any previous low-power state before selecting the wake layout. */
	ret = tcm_i2c_command(ts, TCM_CMD_EXIT_DEEP_SLEEP, NULL, 0, NULL, 0);
	if (ret < 0)
		return ret;

	ret = tcm_i2c_set_config(ts, tcm_gesture_config, sizeof(tcm_gesture_config));
	if (!ret)
		ret = tcm_i2c_set_dynamic(ts, TCM_DC_WAKEUP_GESTURE_MODE, 1);
	if (ret >= 0)
		ret = tcm_i2c_set_dynamic(ts, TCM_DC_GESTURE_MASK, BIT(0));
	/* An incomplete transition also needs the normal layout restored. */
	ts->gesturing = true;
	if (ret >= 0)
		return 0;

	if (tcm_i2c_restore(ts))
		dev_err(ts->dev, "could not restore touch after gesture setup failure\n");

	return ret;
}

static int tcm_i2c_panel(struct drm_panel_follower *follower, bool off)
{
	struct tcm_ts *ts = container_of(follower, struct tcm_ts, panel_follower);
	int irq = to_i2c_client(ts->dev)->irq;
	int ret;

	guard(mutex)(&ts->cmd_lock);
	ts->panel_off = off;
	if (ts->suspended)
		return 0;
	if (off) {
		if (ts->gesturing || !ts->input_ready || !device_may_wakeup(ts->dev))
			return 0;
	} else if (!ts->gesturing && ts->input_ready) {
		return 0;
	}

	disable_irq(irq);
	ret = off ? tcm_i2c_gestures(ts) : tcm_i2c_restore(ts);
	enable_irq(irq);
	return ret;
}

static int tcm_i2c_panel_disabling(struct drm_panel_follower *follower)
{
	return tcm_i2c_panel(follower, true);
}

static int tcm_i2c_panel_enabled(struct drm_panel_follower *follower)
{
	return tcm_i2c_panel(follower, false);
}

static const struct drm_panel_follower_funcs tcm_i2c_panel_funcs = {
	.panel_disabling = tcm_i2c_panel_disabling,
	.panel_enabled = tcm_i2c_panel_enabled,
};

static void tcm_i2c_remove(struct i2c_client *client)
{
	struct tcm_ts *ts = i2c_get_clientdata(client);

	/* Removing a follower from a lit panel also calls panel_disabling. */
	if (!ts->panel_follower.funcs)
		return;

	device_wakeup_disable(&client->dev);
	tcm_i2c_panel_enabled(&ts->panel_follower);
}

static int tcm_i2c_suspend(struct device *dev)
{
	struct tcm_ts *ts = dev_get_drvdata(dev);
	int irq = to_i2c_client(dev)->irq;
	int ret;

	guard(mutex)(&ts->cmd_lock);
	disable_irq(irq);
	if (!device_may_wakeup(dev) || !ts->input_ready) {
		if (ts->gesturing) {
			ret = tcm_i2c_restore(ts);
			if (ret)
				goto out;
		}
		tcm_i2c_release_contacts(ts);
		ret = tcm_i2c_command(ts, TCM_CMD_ENTER_DEEP_SLEEP, NULL, 0, NULL, 0);
		if (ret < 0)
			goto out;
		ts->suspended = true;
		return 0;
	}

	/* The display can already be off before system sleep starts. */
	if (!ts->gesturing) {
		ret = tcm_i2c_gestures(ts);
		if (ret)
			goto out;
	}
	ret = enable_irq_wake(irq);
	if (!ret)
		WRITE_ONCE(ts->suspended, true);
	else if (!ts->panel_off)
		tcm_i2c_restore(ts);
out:
	enable_irq(irq);
	return ret;
}

static int tcm_i2c_resume(struct device *dev)
{
	struct tcm_ts *ts = dev_get_drvdata(dev);
	int irq = to_i2c_client(dev)->irq;
	int ret = 0;

	guard(mutex)(&ts->cmd_lock);
	if (ts->gesturing) {
		disable_irq_wake(irq);
		disable_irq(irq);
		if (READ_ONCE(ts->irq_deferred)) {
			WRITE_ONCE(ts->irq_deferred, false);
			/* Read the held report before changing its layout. */
			tcm_i2c_report(ts);
			enable_irq(irq);
		}
	}
	WRITE_ONCE(ts->suspended, false);
	if (!ts->gesturing || !ts->panel_off || !device_may_wakeup(dev))
		ret = tcm_i2c_restore(ts);
	enable_irq(irq);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tcm_i2c_pm_ops, tcm_i2c_suspend, tcm_i2c_resume);

static const struct i2c_device_id tcm_i2c_ids[] = {
	{ "s3908" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tcm_i2c_ids);

static struct i2c_driver tcm_i2c_driver = {
	.driver = {
		.name = "synaptics-tcm-i2c",
		.of_match_table = tcm_of_match,
		.dev_groups = tcm_i2c_groups,
		.pm = pm_sleep_ptr(&tcm_i2c_pm_ops),
	},
	.id_table = tcm_i2c_ids,
	.probe = tcm_i2c_probe,
	.remove = tcm_i2c_remove,
};
#endif /* CONFIG_I2C */

static int __init tcm_init(void)
{
	int ret;

#if IS_ENABLED(CONFIG_I2C)
	ret = i2c_add_driver(&tcm_i2c_driver);
	if (ret)
		return ret;
#endif
#if IS_ENABLED(CONFIG_SPI_MASTER)
	ret = spi_register_driver(&tcm_driver);
#if IS_ENABLED(CONFIG_I2C)
	if (ret)
		i2c_del_driver(&tcm_i2c_driver);
#endif
#endif
	return ret;
}
module_init(tcm_init);

static void __exit tcm_exit(void)
{
#if IS_ENABLED(CONFIG_SPI_MASTER)
	spi_unregister_driver(&tcm_driver);
#endif
#if IS_ENABLED(CONFIG_I2C)
	i2c_del_driver(&tcm_i2c_driver);
#endif
}
module_exit(tcm_exit);

MODULE_DESCRIPTION("Synaptics TouchComm touchscreen driver");
MODULE_LICENSE("GPL");
