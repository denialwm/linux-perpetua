// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Synaptics TouchComm v1 I2C touchscreen driver (S3908)
 *
 * Copyright (C) 2017-2019 Synaptics Incorporated. All rights reserved.
 *
 * Copyright (C) 2017-2019 Scott Lin <scott.lin@tw.synaptics.com>
 *
 * INFORMATION CONTAINED IN THIS DOCUMENT IS PROVIDED "AS-IS," AND SYNAPTICS
 * EXPRESSLY DISCLAIMS ALL EXPRESS AND IMPLIED WARRANTIES, INCLUDING ANY
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE,
 * AND ANY WARRANTIES OF NON-INFRINGEMENT OF ANY INTELLECTUAL PROPERTY RIGHTS.
 * IN NO EVENT SHALL SYNAPTICS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, PUNITIVE, OR CONSEQUENTIAL DAMAGES ARISING OUT OF OR IN CONNECTION
 * WITH THE USE OF THE INFORMATION CONTAINED IN THIS DOCUMENT, HOWEVER CAUSED
 * AND BASED ON ANY THEORY OF LIABILITY, WHETHER IN AN ACTION OF CONTRACT,
 * NEGLIGENCE OR OTHER TORTIOUS ACTION, AND EVEN IF SYNAPTICS WAS ADVISED OF
 * THE POSSIBILITY OF SUCH DAMAGE. IF A TRIBUNAL OF COMPETENT JURISDICTION DOES
 * NOT PERMIT THE DISCLAIMER OF DIRECT DAMAGES OR ANY OTHER DAMAGES, SYNAPTICS'
 * TOTAL CUMULATIVE LIABILITY TO ANY PARTY SHALL NOT EXCEED ONE HUNDRED U.S.
 * DOLLARS.
 *
 * Adapted from synaptics_tcm_spi.c for I2C-attached TouchComm v1 controllers
 * such as the Synaptics S3908 on Realme GT2 Pro (RMX3301 / ferrari).
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#include "synaptics_tcm_gesture.h"

#define SYNA_TCM_INPUT_NAME			"synaptics_tcm_touch"

#define SYNA_TCM_MESSAGE_MARKER			0xa5
#define SYNA_TCM_MESSAGE_PADDING		0x5a
#define SYNA_TCM_HEADER_SIZE			4
#define SYNA_TCM_MIN_READ_LENGTH		9
#define SYNA_TCM_RD_CHUNK_SIZE			256

#define SYNA_TCM_CMD_NONE			0x00
#define SYNA_TCM_CMD_CONTINUE_WRITE		0x01
#define SYNA_TCM_CMD_RESET			0x04
#define SYNA_TCM_CMD_RUN_APPLICATION_FIRMWARE	0x14
#define SYNA_TCM_CMD_GET_APPLICATION_INFO	0x20
#define SYNA_TCM_CMD_GET_DYNAMIC_CONFIG		0x23
#define SYNA_TCM_CMD_SET_DYNAMIC_CONFIG		0x24
#define SYNA_TCM_CMD_GET_TOUCH_REPORT_CONFIG	0x25
#define SYNA_TCM_CMD_SET_TOUCH_REPORT_CONFIG	0x26
#define SYNA_TCM_CMD_ENTER_DEEP_SLEEP		0x2c
#define SYNA_TCM_DC_GESTURE			0x09
#define SYNA_TCM_DC_TOUCH_HOLD			0xd4
#define SYNA_TCM_DC_REPORT_RATE			0xe6
#define SYNA_TCM_DC_GESTURE_MASK		0xfe

#define SYNA_TCM_STATUS_IDLE			0x00
#define SYNA_TCM_STATUS_OK			0x01
#define SYNA_TCM_STATUS_BUSY			0x02
#define SYNA_TCM_STATUS_CONTINUED_READ		0x03
#define SYNA_TCM_STATUS_ERROR			0x0f
#define SYNA_TCM_STATUS_INVALID			0xff

#define SYNA_TCM_REPORT_IDENTIFY		0x10
#define SYNA_TCM_REPORT_TOUCH			0x11

#define SYNA_TCM_MODE_APPLICATION		0x01
#define SYNA_TCM_MODE_HOST_DOWNLOAD		0x02

#define SYNA_TCM_APP_STATUS_OK			0x00
#define SYNA_TCM_APP_STATUS_BOOTING		0x01
#define SYNA_TCM_APP_STATUS_UPDATING		0x02

#define SYNA_TCM_OBJECT_FINGER			1
#define SYNA_TCM_OBJECT_GLOVED_FINGER		2
#define SYNA_TCM_OBJECT_PALM			5
#define SYNA_TCM_OBJECT_LARGE_OBJECT		6

#define SYNA_TCM_TOUCH_REPORT_CONFIG_SIZE	128

#define SYNA_TCM_POWER_DELAY_MS			200
#define SYNA_TCM_RESET_ACTIVE_MS		20
#define SYNA_TCM_RESET_DELAY_MS			80
#define SYNA_TCM_IRQ_ENABLE_DELAY_MS		20
#define SYNA_TCM_RESPONSE_TIMEOUT_MS		3000
#define SYNA_TCM_APP_STATUS_POLL_MS		100
#define SYNA_TCM_APP_STATUS_TIMEOUT_MS		1000
#define SYNA_TCM_RESUME_DELAY_MS		50
#define SYNA_TCM_READ_RETRY_US			5000
#define SYNA_TCM_WRITE_DELAY_US			500

/* Opcodes of a TouchComm v1 touch report layout. */
enum syna_tcm_touch_code {
	SYNA_TCM_TOUCH_END = 0x00,
	SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT = 0x01,
	SYNA_TCM_TOUCH_FOREACH_OBJECT = 0x02,
	SYNA_TCM_TOUCH_FOREACH_END = 0x03,
	SYNA_TCM_TOUCH_PAD_TO_NEXT_BYTE = 0x04,
	SYNA_TCM_TOUCH_OBJECT_N_INDEX = 0x06,
	SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION = 0x07,
	SYNA_TCM_TOUCH_OBJECT_N_X_POSITION = 0x08,
	SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION = 0x09,
	SYNA_TCM_TOUCH_OBJECT_N_Z = 0x0a,
	SYNA_TCM_TOUCH_OBJECT_N_X_WIDTH = 0x0b,
	SYNA_TCM_TOUCH_OBJECT_N_Y_WIDTH = 0x0c,
	SYNA_TCM_TOUCH_GESTURE_ID = 0x10,
	SYNA_TCM_TOUCH_NUM_OF_ACTIVE_OBJECTS = 0x18,
	SYNA_TCM_TOUCH_GESTURE_DATA = 0x1b,
	SYNA_TCM_TOUCH_TUNING_GAUSSIAN_WIDTHS = 0x80,
};

enum syna_tcm_command_state {
	SYNA_TCM_CMD_IDLE,
	SYNA_TCM_CMD_BUSY,
	SYNA_TCM_CMD_ERROR,
};

struct syna_tcm_identification {
	u8 version;
	u8 mode;
	char part_number[16];
	__le32 build_id;
	__le16 max_write_size;
} __packed;

struct syna_tcm_app_info {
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

struct syna_tcm_object {
	u8 status;
	unsigned int x;
	unsigned int y;
	unsigned int wx;
	unsigned int wy;
};

struct syna_tcm_i2c {
	struct i2c_client *client;
	struct input_dev *input;
	struct input_dev *gesture_input;
	struct drm_panel_follower panel_follower;
	bool has_panel, panel_off, gesture_mode, fod_contact, wake_suspend;
	/*
	 * fod_layout: firmware took the factory prefix with FOD coordinates.
	 * gesture_id_layout: firmware layout leads with 8-bit gesture id.
	 */
	bool fod_layout;
	bool gesture_id_layout;
	bool gesture_mask_unsupported;
	bool touch_hold_unsupported;
	u32 gesture_entries, gesture_exits, double_taps, fod_downs, fod_ups;
	u32 gesture_errors, fod_rearms, fod_missed;
	/* When a re-arm was last queued for a fingerprint touch never seen. */
	unsigned long fod_missed_at;
	u64 mode_us;
	/*
	 * Report rate code set with the panel on, or after each reset when
	 * there is no panel to follow; 0 = firmware default. Protected by
	 * reset_lock.
	 */
	u16 report_rate;
	struct touchscreen_properties prop;
	struct gpio_desc *reset_gpio;
	struct regulator *vdd;
	struct regulator *avdd;

	struct work_struct reinit_work;
	/* Re-arms fingerprint-area detection after a lift with the panel off. */
	struct work_struct fod_rearm_work;
	struct delayed_work resume_work;

	struct mutex reset_lock;
	struct mutex cmd_lock;
	struct completion cmd_done;

	struct mutex io_lock;
	struct completion reset_done;
	bool ready;
	bool suspended;
	bool resetting;
	bool report_touch;

	u8 command;
	enum syna_tcm_command_state command_state;
	u8 response_code;

	u8 *in;
	unsigned int in_size;
	u8 *temp;
	unsigned int temp_size;
	u8 *out;
	unsigned int out_size;
	u8 *resp;
	unsigned int resp_size;
	unsigned int resp_length;
	u8 *config;
	unsigned int config_size;
	unsigned int config_length;

	unsigned int read_length;
	unsigned int payload_length;
	u8 code;

	struct syna_tcm_identification id_info;
	struct syna_tcm_app_info app_info;
	unsigned int wr_chunk_size;

	unsigned int max_x;
	unsigned int max_y;
	unsigned int max_objects;
	struct syna_tcm_object *objects;

	ktime_t irq_time;
};

static const u8 syna_tcm_touch_config[] = {
	SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT,
	SYNA_TCM_TOUCH_OBJECT_N_INDEX, 4,
	SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION, 4,
	SYNA_TCM_TOUCH_OBJECT_N_X_POSITION, 16,
	SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION, 16,
	SYNA_TCM_TOUCH_OBJECT_N_X_WIDTH, 8,
	SYNA_TCM_TOUCH_OBJECT_N_Y_WIDTH, 8,
	SYNA_TCM_TOUCH_FOREACH_END,
	SYNA_TCM_TOUCH_END,
};

static const u8 syna_tcm_touch_config_basic[] = {
	SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT,
	SYNA_TCM_TOUCH_OBJECT_N_INDEX, 4,
	SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION, 4,
	SYNA_TCM_TOUCH_OBJECT_N_X_POSITION, 16,
	SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION, 16,
	SYNA_TCM_TOUCH_FOREACH_END,
	SYNA_TCM_TOUCH_END,
};

/*
 * Factory OPLUS TouchComm gesture/FOD prefix followed by MT objects.
 * Keeping one layout across modes avoids a contact discontinuity while
 * fingerprint presentation wakes the display.
 */
static const u8 syna_tcm_fod_prefix[] = {
	0x10, 8, 0xc6, 48, 0xc7, 192,
};

static const u8 syna_tcm_gesture_config[] = {
	0x10, 8, 0xc6, 48, 0xc7, 192,
	SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT,
	SYNA_TCM_TOUCH_OBJECT_N_INDEX, 4,
	SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION, 4,
	SYNA_TCM_TOUCH_OBJECT_N_X_POSITION, 16,
	SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION, 16,
	SYNA_TCM_TOUCH_OBJECT_N_X_WIDTH, 8,
	SYNA_TCM_TOUCH_OBJECT_N_Y_WIDTH, 8,
	SYNA_TCM_TOUCH_FOREACH_END,
	SYNA_TCM_TOUCH_END,
};

static const u8 syna_tcm_gesture_config_basic[] = {
	0x10, 8, 0xc6, 48, 0xc7, 192,
	SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT,
	SYNA_TCM_TOUCH_OBJECT_N_INDEX, 4,
	SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION, 4,
	SYNA_TCM_TOUCH_OBJECT_N_X_POSITION, 16,
	SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION, 16,
	SYNA_TCM_TOUCH_FOREACH_END,
	SYNA_TCM_TOUCH_END,
};

static int syna_tcm_apply_mode(struct syna_tcm_i2c *ts, bool screen_off);
static int syna_tcm_config_value(struct syna_tcm_i2c *ts, u8 id, u16 value);
static void syna_tcm_apply_report_rate(struct syna_tcm_i2c *ts);

static int syna_tcm_grow(u8 **buf, unsigned int *size, unsigned int need)
{
	u8 *p;

	if (need <= *size)
		return 0;

	p = krealloc(*buf, need, GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	*buf = p;
	*size = need;

	return 0;
}

static int syna_tcm_i2c_read(struct syna_tcm_i2c *ts, u8 *data,
			     unsigned int length)
{
	int ret;

	ret = i2c_master_recv(ts->client, data, length);
	if (ret < 0) {
		dev_err_ratelimited(&ts->client->dev, "I2C read(%u) failed: %d\n",
				    length, ret);
		return ret;
	}
	if (ret != length) {
		dev_err_ratelimited(&ts->client->dev, "I2C short read: %d/%u\n",
				    ret, length);
		return -EIO;
	}

	return 0;
}

static int syna_tcm_i2c_write(struct syna_tcm_i2c *ts, const u8 *data,
			      unsigned int length)
{
	int ret;

	ret = i2c_master_send(ts->client, data, length);
	if (ret < 0) {
		dev_err_ratelimited(&ts->client->dev, "I2C write(%u) failed: %d\n",
				    length, ret);
		return ret;
	}
	if (ret != length) {
		dev_err_ratelimited(&ts->client->dev, "I2C short write: %d/%u\n",
				    ret, length);
		return -EIO;
	}

	return 0;
}

static int syna_tcm_i2c_continued_read(struct syna_tcm_i2c *ts,
				       unsigned int total_length)
{
	struct device *dev = &ts->client->dev;
	unsigned int remaining = total_length - ts->read_length;
	unsigned int offset = ts->read_length;
	unsigned int chunk;
	int error;

	error = syna_tcm_grow(&ts->in, &ts->in_size, total_length + 1);
	if (error)
		return error;

	while (remaining) {
		chunk = min_t(unsigned int, remaining, SYNA_TCM_RD_CHUNK_SIZE);

		error = syna_tcm_grow(&ts->temp, &ts->temp_size, chunk + 2);
		if (error)
			return error;

		error = syna_tcm_i2c_read(ts, ts->temp, chunk + 2);
		if (error)
			return error;

		if (ts->temp[0] != SYNA_TCM_MESSAGE_MARKER) {
			dev_err_ratelimited(dev, "incorrect continued read marker 0x%02x\n",
					    ts->temp[0]);
			return -EIO;
		}
		if (ts->temp[1] != SYNA_TCM_STATUS_CONTINUED_READ) {
			dev_err_ratelimited(dev, "incorrect continued read code 0x%02x\n",
					    ts->temp[1]);
			return -EIO;
		}

		memcpy(&ts->in[offset], &ts->temp[2], chunk);
		offset += chunk;
		remaining -= chunk;
	}

	return 0;
}

static int syna_tcm_read_message(struct syna_tcm_i2c *ts)
{
	struct device *dev = &ts->client->dev;
	unsigned int total_length;
	bool retry = true;
	int error;

	lockdep_assert_held(&ts->io_lock);

	error = syna_tcm_grow(&ts->in, &ts->in_size, ts->read_length + 1);
	if (error)
		return error;

again:
	error = syna_tcm_i2c_read(ts, ts->in, ts->read_length);
	if (error)
		goto retry_read;

	if (ts->in[0] != SYNA_TCM_MESSAGE_MARKER) {
		dev_err_ratelimited(dev, "incorrect header marker 0x%02x\n",
				    ts->in[0]);
		error = -ENXIO;
		goto retry_read;
	}

	ts->code = ts->in[1];
	ts->payload_length = get_unaligned_le16(&ts->in[2]);

	if (ts->code <= SYNA_TCM_STATUS_ERROR ||
	    ts->code == SYNA_TCM_STATUS_INVALID) {
		switch (ts->code) {
		case SYNA_TCM_STATUS_OK:
			break;
		case SYNA_TCM_STATUS_CONTINUED_READ:
			dev_dbg(dev, "out-of-sync continued read\n");
			fallthrough;
		case SYNA_TCM_STATUS_IDLE:
		case SYNA_TCM_STATUS_BUSY:
			ts->payload_length = 0;
			return 1;
		default:
			dev_err_ratelimited(dev, "incorrect header code 0x%02x\n",
					    ts->code);
			if (ts->code == SYNA_TCM_STATUS_INVALID) {
				if (retry) {
					error = -EIO;
					goto retry_read;
				}
				ts->payload_length = 0;
			}
			break;
		}
	}

	total_length = SYNA_TCM_HEADER_SIZE + ts->payload_length + 1;

	if (total_length - 1 == ts->read_length) {
		ts->in[total_length - 1] = SYNA_TCM_MESSAGE_PADDING;
	} else if (total_length > ts->read_length) {
		error = syna_tcm_i2c_continued_read(ts, total_length);
		if (error)
			return error;
	}

	if (ts->in[total_length - 1] != SYNA_TCM_MESSAGE_PADDING) {
		dev_err_ratelimited(dev, "incorrect message padding byte 0x%02x\n",
				    ts->in[total_length - 1]);
		return -EIO;
	}

	ts->read_length = clamp(total_length, SYNA_TCM_MIN_READ_LENGTH,
				SYNA_TCM_RD_CHUNK_SIZE);

	return 0;

retry_read:
	if (!retry)
		return error;

	retry = false;
	usleep_range(SYNA_TCM_READ_RETRY_US, 2 * SYNA_TCM_READ_RETRY_US);
	goto again;
}

static void syna_tcm_release_contacts(struct syna_tcm_i2c *ts)
{
	lockdep_assert_held(&ts->io_lock);

	if (!ts->ready)
		return;

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static bool syna_tcm_code_has_width(u8 code)
{
	return (code >= 0x05 && code <= 0x1f) ||
	       (code >= 0x80 && code <= 0x8f) ||
	       (code >= 0xc0 && code <= 0xcf);
}

static unsigned int syna_tcm_skip_foreach(const u8 *config,
					  unsigned int length,
					  unsigned int idx)
{
	while (idx < length) {
		u8 code = config[idx++];

		if (code == SYNA_TCM_TOUCH_END)
			return idx - 1;
		if (code == SYNA_TCM_TOUCH_FOREACH_END)
			return idx;
		if (syna_tcm_code_has_width(code))
			idx++;
	}

	return idx;
}

static int syna_tcm_get_report_data(struct syna_tcm_i2c *ts,
				    unsigned int offset,
				    unsigned int bits,
				    unsigned int *data)
{
	const u8 *report = &ts->in[SYNA_TCM_HEADER_SIZE];
	unsigned int byte_offset = offset / 8;
	unsigned int bit_offset = offset % 8;
	unsigned int remaining = bits;
	unsigned int output = 0;
	unsigned int count;
	u8 value;

	if (bits == 0 || bits > 32)
		return -EINVAL;

	if (offset + bits > ts->payload_length * 8) {
		*data = 0;
		return 0;
	}

	while (remaining) {
		count = min(8 - bit_offset, remaining);
		value = report[byte_offset] >> bit_offset;
		value &= 0xff >> (8 - count);
		output |= (unsigned int)value << (bits - remaining);

		bit_offset = 0;
		byte_offset++;
		remaining -= count;
	}

	*data = output;

	return 0;
}

static int syna_tcm_parse_touch_report(struct syna_tcm_i2c *ts)
{
	const u8 *config = ts->config;
	unsigned int length = ts->config_length;
	unsigned int report_bits = ts->payload_length * 8;
	unsigned int idx = 0, next = 0, obj = 0, objects = 0;
	unsigned int offset = 0, loop_offset = 0;
	unsigned int active_objects = 0;
	bool active_only = false, have_count = false;
	struct syna_tcm_object *object;
	unsigned int bits, data;
	int error;
	u8 code;

	memset(ts->objects, 0, ts->max_objects * sizeof(*ts->objects));

	while (idx < length) {
		code = config[idx++];

		switch (code) {
		case SYNA_TCM_TOUCH_END:
			return 0;

		case SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT:
		case SYNA_TCM_TOUCH_FOREACH_OBJECT:
			active_only = code == SYNA_TCM_TOUCH_FOREACH_ACTIVE_OBJECT;
			obj = 0;
			next = idx;
			loop_offset = offset;
			continue;

		case SYNA_TCM_TOUCH_FOREACH_END:
			if (!active_only) {
				if (++obj < ts->max_objects)
					idx = next;
			} else if (have_count) {
				if (++objects < active_objects &&
				    objects < ts->max_objects)
					idx = next;
			} else if (offset < report_bits && offset != loop_offset) {
				idx = next;
			}
			loop_offset = offset;
			continue;

		case SYNA_TCM_TOUCH_PAD_TO_NEXT_BYTE:
			offset = round_up(offset, 8);
			continue;
		}

		if (!syna_tcm_code_has_width(code))
			continue;

		if (idx >= length)
			return -EINVAL;

		bits = config[idx++];

		if (code >= SYNA_TCM_TOUCH_TUNING_GAUSSIAN_WIDTHS) {
			offset += bits;
			continue;
		}

		error = syna_tcm_get_report_data(ts, offset, bits, &data);
		if (error)
			return error;

		offset += bits;

		object = obj < ts->max_objects ? &ts->objects[obj] : NULL;

		switch (code) {
		case SYNA_TCM_TOUCH_OBJECT_N_INDEX:
			obj = data;
			break;
		case SYNA_TCM_TOUCH_OBJECT_N_CLASSIFICATION:
			if (object)
				object->status = data;
			break;
		case SYNA_TCM_TOUCH_OBJECT_N_X_POSITION:
			if (object)
				object->x = data;
			break;
		case SYNA_TCM_TOUCH_OBJECT_N_Y_POSITION:
			if (object)
				object->y = data;
			break;
		case SYNA_TCM_TOUCH_OBJECT_N_X_WIDTH:
			if (object)
				object->wx = data;
			break;
		case SYNA_TCM_TOUCH_OBJECT_N_Y_WIDTH:
			if (object)
				object->wy = data;
			break;
		case SYNA_TCM_TOUCH_NUM_OF_ACTIVE_OBJECTS:
			active_objects = data;
			have_count = true;
			if (!active_objects)
				idx = syna_tcm_skip_foreach(config, length, idx);
			break;
		default:
			break;
		}
	}

	return 0;
}

static void syna_tcm_report_double_tap(struct syna_tcm_i2c *ts)
{
	ts->double_taps++;
	pm_wakeup_event(&ts->client->dev, 500);
	if (!ts->gesture_input)
		return;
	input_report_key(ts->gesture_input, KEY_WAKEUP, 1);
	input_sync(ts->gesture_input);
	input_report_key(ts->gesture_input, KEY_WAKEUP, 0);
	input_sync(ts->gesture_input);
}

static bool syna_tcm_report_gesture(struct syna_tcm_i2c *ts)
{
	struct syna_tcm_gesture gesture;
	int error;

	if (!ts->fod_layout) {
		if (ts->gesture_mode && ts->gesture_id_layout &&
		    ts->payload_length &&
		    ts->in[SYNA_TCM_HEADER_SIZE] == SYNA_TCM_GESTURE_DTAP)
			syna_tcm_report_double_tap(ts);
		return ts->gesture_mode;
	}

	error = syna_tcm_decode_gesture(&ts->in[SYNA_TCM_HEADER_SIZE],
					ts->payload_length, ts->max_x,
					ts->max_y, &gesture);
	if (error) {
		ts->gesture_errors++;
		if (ts->fod_contact) {
			syna_tcm_release_contacts(ts);
			ts->fod_contact = false;
		}
		return true;
	}

	if (gesture.code == SYNA_TCM_GESTURE_DTAP && ts->gesture_mode) {
		syna_tcm_report_double_tap(ts);
	} else if (gesture.code == SYNA_TCM_GESTURE_FOD_DOWN &&
		   (ts->gesture_mode || ts->fod_contact)) {
		if (!ts->fod_contact) {
			ts->fod_downs++;
			pm_wakeup_event(&ts->client->dev, 1000);
			input_mt_slot(ts->input, 0);
			input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
			touchscreen_report_pos(ts->input, &ts->prop,
					       gesture.x, gesture.y, true);
			input_mt_sync_frame(ts->input);
			input_sync(ts->input);
			ts->fod_contact = true;
		}
		return true;
	} else if (gesture.code == SYNA_TCM_GESTURE_FOD_UP && ts->fod_contact) {
		ts->fod_ups++;
		syna_tcm_release_contacts(ts);
		ts->fod_contact = false;
		return true;
	} else if (gesture.code == SYNA_TCM_GESTURE_NONE && ts->gesture_mode) {
		/*
		 * Some OPLUS firmware sends no FOD up: after a down it reports
		 * continuously with no gesture once the finger has lifted, and
		 * detects the fingerprint area again only after re-entering
		 * gesture mode. Re-arm on lift or (rate-limited) on missed down.
		 */
		if (ts->fod_contact) {
			ts->fod_ups++;
			syna_tcm_release_contacts(ts);
			ts->fod_contact = false;
		} else if (time_before(jiffies, ts->fod_missed_at + HZ / 2)) {
			return true;
		} else {
			ts->fod_missed++;
			ts->fod_missed_at = jiffies;
		}
		schedule_work(&ts->fod_rearm_work);
		return true;
	}

	return ts->gesture_mode;
}

static void syna_tcm_report_touch(struct syna_tcm_i2c *ts)
{
	struct syna_tcm_object *object;
	unsigned int i;
	int error;

	if (!ts->report_touch)
		return;
	if (ts->has_panel && syna_tcm_report_gesture(ts))
		return;

	error = syna_tcm_parse_touch_report(ts);
	if (error) {
		dev_err_ratelimited(&ts->client->dev,
				    "failed to parse touch report: %d\n", error);
		return;
	}

	input_set_timestamp(ts->input, ts->irq_time);
	ts->fod_contact = false;
	for (i = 0; i < ts->max_objects; i++) {
		bool is_palm;

		object = &ts->objects[i];
		is_palm = object->status == SYNA_TCM_OBJECT_PALM ||
			  object->status == SYNA_TCM_OBJECT_LARGE_OBJECT;

		if (!is_palm &&
		    object->status != SYNA_TCM_OBJECT_FINGER &&
		    object->status != SYNA_TCM_OBJECT_GLOVED_FINGER)
			continue;

		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input,
					   is_palm ? MT_TOOL_PALM : MT_TOOL_FINGER,
					   true);
		touchscreen_report_pos(ts->input, &ts->prop,
				       object->x, object->y, true);
		if (object->wx || object->wy) {
			unsigned int major = max(object->wx, object->wy);
			unsigned int minor = min(object->wx, object->wy);

			input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR,
					 min_t(unsigned int, major, 255));
			input_report_abs(ts->input, ABS_MT_TOUCH_MINOR,
					 min_t(unsigned int, minor, 255));
		}
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void syna_tcm_handle_identify(struct syna_tcm_i2c *ts)
{
	struct device *dev = &ts->client->dev;
	bool expected = ts->resetting;

	memcpy(&ts->id_info, &ts->in[SYNA_TCM_HEADER_SIZE],
	       min_t(unsigned int, sizeof(ts->id_info), ts->payload_length));
	ts->wr_chunk_size = le16_to_cpu(ts->id_info.max_write_size);

	if (ts->command_state == SYNA_TCM_CMD_BUSY) {
		if (ts->command == SYNA_TCM_CMD_RESET ||
		    ts->command == SYNA_TCM_CMD_RUN_APPLICATION_FIRMWARE) {
			ts->response_code = SYNA_TCM_STATUS_OK;
			ts->command_state = SYNA_TCM_CMD_IDLE;
			expected = true;
		} else {
			dev_notice(dev, "controller was reset\n");
			ts->command_state = SYNA_TCM_CMD_ERROR;
		}
		complete(&ts->cmd_done);
	}

	if (ts->resetting)
		complete(&ts->reset_done);

	if (ts->id_info.mode == SYNA_TCM_MODE_HOST_DOWNLOAD) {
		dev_err(dev, "controller waits for firmware download, not supported\n");
		return;
	}

	syna_tcm_release_contacts(ts);

	if (!expected && ts->ready && !ts->suspended &&
	    ts->id_info.mode == SYNA_TCM_MODE_APPLICATION) {
		ts->report_touch = false;
		schedule_work(&ts->reinit_work);
	}
}

static void syna_tcm_handle_response(struct syna_tcm_i2c *ts)
{
	int error;

	if (ts->command_state != SYNA_TCM_CMD_BUSY)
		return;

	ts->response_code = ts->code;
	ts->resp_length = 0;

	if (ts->payload_length) {
		error = syna_tcm_grow(&ts->resp, &ts->resp_size,
				      ts->payload_length);
		if (error) {
			ts->command_state = SYNA_TCM_CMD_ERROR;
			complete(&ts->cmd_done);
			return;
		}

		memcpy(ts->resp, &ts->in[SYNA_TCM_HEADER_SIZE],
		       ts->payload_length);
		ts->resp_length = ts->payload_length;
	}

	ts->command_state = SYNA_TCM_CMD_IDLE;
	complete(&ts->cmd_done);
}

static irqreturn_t syna_tcm_hardirq(int irq, void *data)
{
	struct syna_tcm_i2c *ts = data;

	ts->irq_time = ktime_get();

	return IRQ_WAKE_THREAD;
}

static irqreturn_t syna_tcm_irq(int irq, void *data)
{
	struct syna_tcm_i2c *ts = data;
	int ret;

	guard(mutex)(&ts->io_lock);

	ret = syna_tcm_read_message(ts);
	if (ret < 0) {
		dev_err_ratelimited(&ts->client->dev,
				    "failed to read message: %d\n", ret);
		if (ts->command_state == SYNA_TCM_CMD_BUSY) {
			ts->command_state = SYNA_TCM_CMD_ERROR;
			complete(&ts->cmd_done);
		}
		return IRQ_HANDLED;
	}

	if (ret > 0)
		return IRQ_HANDLED;

	if (ts->code < SYNA_TCM_REPORT_IDENTIFY)
		syna_tcm_handle_response(ts);
	else if (ts->code == SYNA_TCM_REPORT_IDENTIFY)
		syna_tcm_handle_identify(ts);
	else if (ts->code == SYNA_TCM_REPORT_TOUCH)
		syna_tcm_report_touch(ts);
	else
		dev_dbg(&ts->client->dev, "report %#x of %u bytes\n",
			ts->code, ts->payload_length);

	return IRQ_HANDLED;
}

static int syna_tcm_write_command(struct syna_tcm_i2c *ts, u8 command,
				  const u8 *payload, unsigned int length)
{
	unsigned int remaining = length + 2;
	unsigned int chunk_space, chunks, xfer_length, idx;
	int error;

	lockdep_assert_held(&ts->io_lock);

	chunk_space = ts->wr_chunk_size > 2 ? ts->wr_chunk_size - 1 : remaining;
	chunks = DIV_ROUND_UP(remaining, chunk_space);

	for (idx = 0; idx < chunks; idx++) {
		xfer_length = min(remaining, chunk_space);

		error = syna_tcm_grow(&ts->out, &ts->out_size, xfer_length + 1);
		if (error)
			return error;

		if (idx == 0) {
			ts->out[0] = command;
			put_unaligned_le16(length, &ts->out[1]);
			if (xfer_length > 2)
				memcpy(&ts->out[3], payload, xfer_length - 2);
		} else {
			ts->out[0] = SYNA_TCM_CMD_CONTINUE_WRITE;
			memcpy(&ts->out[1], &payload[idx * chunk_space - 2],
			       xfer_length);
		}

		error = syna_tcm_i2c_write(ts, ts->out, xfer_length + 1);
		if (error)
			return error;

		remaining -= xfer_length;

		if (chunks > 1)
			usleep_range(SYNA_TCM_WRITE_DELAY_US,
				     2 * SYNA_TCM_WRITE_DELAY_US);
	}

	return 0;
}

static int __syna_tcm_command(struct syna_tcm_i2c *ts, u8 command,
			      const u8 *payload, unsigned int length)
{
	struct device *dev = &ts->client->dev;
	unsigned long timeout = msecs_to_jiffies(SYNA_TCM_RESPONSE_TIMEOUT_MS);
	int error;

	lockdep_assert_held(&ts->cmd_lock);

	scoped_guard(mutex, &ts->io_lock) {
		ts->command = command;
		ts->command_state = SYNA_TCM_CMD_BUSY;
		ts->resp_length = 0;
		reinit_completion(&ts->cmd_done);

		error = syna_tcm_write_command(ts, command, payload, length);
		if (error)
			dev_err(dev, "failed to write command 0x%02x: %d\n",
				command, error);
	}

	if (!error && !wait_for_completion_timeout(&ts->cmd_done, timeout)) {
		dev_err(dev, "timed out waiting for response to command 0x%02x\n",
			command);
		error = -ETIMEDOUT;
	}

	guard(mutex)(&ts->io_lock);

	if (!error && ts->command_state != SYNA_TCM_CMD_IDLE) {
		dev_err(dev, "no valid response to command 0x%02x\n", command);
		error = -EIO;
	} else if (!error && ts->response_code != SYNA_TCM_STATUS_OK) {
		if (ts->resp_length)
			dev_err(dev, "command 0x%02x failed: status 0x%02x, error 0x%02x\n",
				command, ts->response_code, ts->resp[0]);
		else
			dev_err(dev, "command 0x%02x failed: status 0x%02x\n",
				command, ts->response_code);
		error = -EIO;
	}

	ts->command = SYNA_TCM_CMD_NONE;
	ts->command_state = SYNA_TCM_CMD_IDLE;

	return error;
}

static int syna_tcm_command(struct syna_tcm_i2c *ts, u8 command,
			    const u8 *payload, unsigned int length)
{
	guard(mutex)(&ts->cmd_lock);

	return __syna_tcm_command(ts, command, payload, length);
}

static u8 syna_tcm_mode(struct syna_tcm_i2c *ts)
{
	guard(mutex)(&ts->io_lock);

	return ts->id_info.mode;
}

static int syna_tcm_get_app_info(struct syna_tcm_i2c *ts)
{
	unsigned int timeout = SYNA_TCM_APP_STATUS_TIMEOUT_MS;
	unsigned int status;
	int error;

	guard(mutex)(&ts->cmd_lock);

	for (;;) {
		error = __syna_tcm_command(ts, SYNA_TCM_CMD_GET_APPLICATION_INFO,
					   NULL, 0);
		if (error)
			return error;

		if (ts->resp_length)
			memcpy(&ts->app_info, ts->resp,
			       min_t(unsigned int, sizeof(ts->app_info),
				     ts->resp_length));

		status = le16_to_cpu(ts->app_info.status);
		if ((status != SYNA_TCM_APP_STATUS_BOOTING &&
		     status != SYNA_TCM_APP_STATUS_UPDATING) || !timeout)
			return 0;

		msleep(SYNA_TCM_APP_STATUS_POLL_MS);
		timeout -= SYNA_TCM_APP_STATUS_POLL_MS;
	}
}

static int syna_tcm_check_application(struct syna_tcm_i2c *ts)
{
	unsigned int status = le16_to_cpu(ts->app_info.status);

	if (status != SYNA_TCM_APP_STATUS_OK) {
		dev_err(&ts->client->dev, "application firmware status 0x%02x\n",
			status);
		return -ENODEV;
	}

	return 0;
}

static int syna_tcm_start_application(struct syna_tcm_i2c *ts)
{
	struct device *dev = &ts->client->dev;
	u8 mode;
	int error;

	if (syna_tcm_mode(ts) != SYNA_TCM_MODE_APPLICATION) {
		error = syna_tcm_command(ts, SYNA_TCM_CMD_RUN_APPLICATION_FIRMWARE,
					 NULL, 0);
		if (error)
			dev_notice(dev, "failed to run application firmware: %d\n",
				   error);
	}

	mode = syna_tcm_mode(ts);
	if (mode != SYNA_TCM_MODE_APPLICATION) {
		dev_err(dev, "controller is in firmware mode 0x%02x\n", mode);
		return -ENODEV;
	}

	error = syna_tcm_get_app_info(ts);
	if (error)
		return error;

	return syna_tcm_check_application(ts);
}

static int syna_tcm_set_report_config(struct syna_tcm_i2c *ts)
{
	unsigned int length =
		le16_to_cpu(ts->app_info.max_touch_report_config_size);
	u8 *config;
	int error;

	if (length < SYNA_TCM_TOUCH_REPORT_CONFIG_SIZE)
		return -EINVAL;

	config = kzalloc(length, GFP_KERNEL);
	if (!config)
		return -ENOMEM;

	if (ts->has_panel)
		memcpy(config, syna_tcm_gesture_config,
		       sizeof(syna_tcm_gesture_config));
	else
		memcpy(config, syna_tcm_touch_config,
		       sizeof(syna_tcm_touch_config));

	error = syna_tcm_command(ts, SYNA_TCM_CMD_SET_TOUCH_REPORT_CONFIG,
				 config, length);
	if (error) {
		/* Fall back to compact layout without X/Y width fields. */
		memset(config, 0, length);
		if (ts->has_panel)
			memcpy(config, syna_tcm_gesture_config_basic,
			       sizeof(syna_tcm_gesture_config_basic));
		else
			memcpy(config, syna_tcm_touch_config_basic,
			       sizeof(syna_tcm_touch_config_basic));

		error = syna_tcm_command(ts, SYNA_TCM_CMD_SET_TOUCH_REPORT_CONFIG,
					 config, length);
	}
	kfree(config);

	return error;
}

static int syna_tcm_get_report_config(struct syna_tcm_i2c *ts)
{
	int error;

	guard(mutex)(&ts->cmd_lock);

	error = __syna_tcm_command(ts, SYNA_TCM_CMD_GET_TOUCH_REPORT_CONFIG,
				   NULL, 0);
	if (error)
		return error;

	guard(mutex)(&ts->io_lock);

	error = syna_tcm_grow(&ts->config, &ts->config_size, ts->resp_length);
	if (error)
		return error;

	if (ts->resp_length)
		memcpy(ts->config, ts->resp, ts->resp_length);
	ts->config_length = ts->resp_length;

	dev_dbg(&ts->client->dev, "touch report config (%u bytes): %*ph\n",
		ts->config_length, min(ts->config_length, 32U), ts->config);

	if (!ts->has_panel)
		return 0;

	ts->fod_layout = ts->config_length >= sizeof(syna_tcm_fod_prefix) &&
			 !memcmp(ts->config, syna_tcm_fod_prefix,
				 sizeof(syna_tcm_fod_prefix));
	ts->gesture_id_layout = ts->config_length >= 2 &&
				ts->config[0] == SYNA_TCM_TOUCH_GESTURE_ID &&
				ts->config[1] == 8;
	if (!ts->fod_layout && !ts->gesture_id_layout)
		dev_warn(&ts->client->dev,
			 "report layout lacks leading gesture id (%*ph); screen-off gestures limited\n",
			 min(ts->config_length, 32U), ts->config);

	return 0;
}

static int syna_tcm_configure(struct syna_tcm_i2c *ts)
{
	int error;

	scoped_guard(mutex, &ts->io_lock) {
		ts->report_touch = false;
		syna_tcm_release_contacts(ts);
	}

	error = syna_tcm_set_report_config(ts);
	if (error)
		dev_warn(&ts->client->dev,
			 "failed to set compact report config (%d); keeping firmware layout\n",
			 error);

	return syna_tcm_get_report_config(ts);
}

static void syna_tcm_start_reporting(struct syna_tcm_i2c *ts)
{
	guard(mutex)(&ts->io_lock);

	if (!ts->suspended)
		ts->report_touch = true;
}

static void syna_tcm_reset_pulse(struct syna_tcm_i2c *ts)
{
	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	msleep(SYNA_TCM_RESET_ACTIVE_MS);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(SYNA_TCM_RESET_DELAY_MS);
}

static int syna_tcm_hw_reset(struct syna_tcm_i2c *ts)
{
	unsigned long timeout = msecs_to_jiffies(SYNA_TCM_RESPONSE_TIMEOUT_MS);
	int error = 0;

	scoped_guard(mutex, &ts->io_lock) {
		ts->resetting = true;
		reinit_completion(&ts->reset_done);
	}

	syna_tcm_reset_pulse(ts);

	if (!wait_for_completion_timeout(&ts->reset_done, timeout)) {
		dev_err(&ts->client->dev, "no identify report after reset\n");
		error = -ETIMEDOUT;
	}

	scoped_guard(mutex, &ts->io_lock)
		ts->resetting = false;

	return error;
}

static int syna_tcm_reinit(struct syna_tcm_i2c *ts)
{
	int error;

	guard(mutex)(&ts->reset_lock);

	scoped_guard(mutex, &ts->io_lock) {
		if (ts->suspended)
			return 0;
	}

	if (syna_tcm_mode(ts) != SYNA_TCM_MODE_APPLICATION)
		return 0;

	error = syna_tcm_get_app_info(ts);
	if (error)
		return error;

	error = syna_tcm_check_application(ts);
	if (error)
		return error;

	error = syna_tcm_configure(ts);
	if (error)
		return error;

	syna_tcm_start_reporting(ts);
	if (ts->has_panel)
		return syna_tcm_apply_mode(ts, READ_ONCE(ts->panel_off));

	syna_tcm_apply_report_rate(ts);
	return 0;
}

/*
 * Leave and re-enter gesture mode after a FOD lift while the display is off:
 * the firmware detects the fingerprint area once per entry.
 */
static void syna_tcm_fod_rearm_work(struct work_struct *work)
{
	struct syna_tcm_i2c *ts = container_of(work, struct syna_tcm_i2c,
					       fod_rearm_work);
	int error;

	guard(mutex)(&ts->reset_lock);
	if (!READ_ONCE(ts->panel_off) || READ_ONCE(ts->suspended))
		return;
	error = syna_tcm_config_value(ts, SYNA_TCM_DC_GESTURE, 0);
	if (!error)
		error = syna_tcm_apply_mode(ts, true);
	if (error) {
		dev_err(&ts->client->dev,
			"failed to re-arm fingerprint-area detection: %d\n",
			error);
		return;
	}
	scoped_guard(mutex, &ts->io_lock)
		ts->fod_rearms++;
}

static void syna_tcm_reinit_work(struct work_struct *work)
{
	struct syna_tcm_i2c *ts = container_of(work, struct syna_tcm_i2c,
					       reinit_work);
	int error;

	error = syna_tcm_reinit(ts);
	if (error)
		dev_err(&ts->client->dev,
			"failed to reconfigure after controller reset: %d\n",
			error);
}

static int syna_tcm_wake(struct syna_tcm_i2c *ts)
{
	int error;

	guard(mutex)(&ts->reset_lock);

	enable_irq(ts->client->irq);
	msleep(SYNA_TCM_IRQ_ENABLE_DELAY_MS);

	scoped_guard(mutex, &ts->io_lock)
		ts->suspended = false;

	error = syna_tcm_hw_reset(ts);
	if (error)
		return error;

	error = syna_tcm_start_application(ts);
	if (error)
		return error;

	error = syna_tcm_configure(ts);
	if (error)
		return error;

	syna_tcm_start_reporting(ts);
	if (ts->has_panel)
		return syna_tcm_apply_mode(ts, READ_ONCE(ts->panel_off));

	syna_tcm_apply_report_rate(ts);
	return 0;
}

static void syna_tcm_resume_work(struct work_struct *work)
{
	struct syna_tcm_i2c *ts = container_of(to_delayed_work(work),
					       struct syna_tcm_i2c,
					       resume_work);
	int error;

	if (ts->has_panel && !READ_ONCE(ts->suspended)) {
		guard(mutex)(&ts->reset_lock);
		error = syna_tcm_apply_mode(ts, READ_ONCE(ts->panel_off));
	} else {
		error = syna_tcm_wake(ts);
	}
	if (error)
		dev_err(&ts->client->dev, "failed to reinitialize after resume: %d\n",
			error);
}

static int syna_tcm_power_on(struct syna_tcm_i2c *ts)
{
	int error;

	error = regulator_enable(ts->vdd);
	if (error)
		return error;

	error = regulator_enable(ts->avdd);
	if (error) {
		regulator_disable(ts->vdd);
		return error;
	}

	msleep(SYNA_TCM_POWER_DELAY_MS);
	syna_tcm_reset_pulse(ts);

	return 0;
}

static void syna_tcm_power_off(void *data)
{
	struct syna_tcm_i2c *ts = data;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	regulator_disable(ts->avdd);
	regulator_disable(ts->vdd);
}

static void syna_tcm_free_buffers(void *data)
{
	struct syna_tcm_i2c *ts = data;

	kfree(ts->in);
	kfree(ts->temp);
	kfree(ts->out);
	kfree(ts->resp);
	kfree(ts->config);
}

static void syna_tcm_stop(void *data)
{
	struct syna_tcm_i2c *ts = data;

	scoped_guard(mutex, &ts->io_lock) {
		ts->ready = false;
		ts->report_touch = false;
	}

	cancel_work_sync(&ts->reinit_work);
	cancel_work_sync(&ts->fod_rearm_work);
	cancel_delayed_work_sync(&ts->resume_work);
}

#define SYNA_TCM_MAX_OBJECTS	10

static int syna_tcm_setup_input(struct syna_tcm_i2c *ts)
{
	struct device *dev = &ts->client->dev;
	struct input_dev *input = ts->input;
	int error;

	ts->max_x = le16_to_cpu(ts->app_info.max_x);
	ts->max_y = le16_to_cpu(ts->app_info.max_y);
	ts->max_objects = min_t(unsigned int,
				le16_to_cpu(ts->app_info.max_objects),
				SYNA_TCM_MAX_OBJECTS);

	if (!ts->max_x || !ts->max_y || !ts->max_objects)
		return dev_err_probe(dev, -EINVAL,
				     "invalid touch geometry %ux%u, %u objects\n",
				     ts->max_x, ts->max_y, ts->max_objects);

	ts->objects = devm_kcalloc(dev, ts->max_objects, sizeof(*ts->objects),
				   GFP_KERNEL);
	if (!ts->objects)
		return -ENOMEM;

	input->name = SYNA_TCM_INPUT_NAME;
	input->id.bustype = BUS_I2C;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->max_y, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOOL_TYPE, 0, MT_TOOL_MAX, 0, 0);
	touchscreen_parse_properties(input, true, &ts->prop);

	error = input_mt_init_slots(input, ts->max_objects,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return dev_err_probe(dev, error, "failed to init MT slots\n");

	error = input_register_device(input);
	if (error)
		return dev_err_probe(dev, error,
				     "failed to register input device\n");

	return 0;
}

/* reset_lock serialises panel changes, PM and controller recovery. */
static int syna_tcm_config_value(struct syna_tcm_i2c *ts, u8 id, u16 value)
{
	u8 payload[3] = { id, value, value >> 8 };
	int error;

	guard(mutex)(&ts->cmd_lock);
	error = __syna_tcm_command(ts, SYNA_TCM_CMD_SET_DYNAMIC_CONFIG,
				   payload, sizeof(payload));
	if (error)
		return error;
	error = __syna_tcm_command(ts, SYNA_TCM_CMD_GET_DYNAMIC_CONFIG, &id, 1);
	if (error)
		return error;
	if (ts->resp_length < 2 || get_unaligned_le16(ts->resp) != value)
		return -EIO;
	return 0;
}

static int syna_tcm_read_config_value(struct syna_tcm_i2c *ts, u8 id, u16 *value)
{
	int error;

	guard(mutex)(&ts->cmd_lock);
	error = __syna_tcm_command(ts, SYNA_TCM_CMD_GET_DYNAMIC_CONFIG, &id, 1);
	if (error)
		return error;
	if (ts->resp_length < 2)
		return -EIO;
	*value = get_unaligned_le16(ts->resp);
	return 0;
}

/*
 * Called with the panel on and touch mode applied. A failure keeps the
 * firmware's own rate; touch reporting stays on.
 */
static void syna_tcm_apply_report_rate(struct syna_tcm_i2c *ts)
{
	int error;

	lockdep_assert_held(&ts->reset_lock);
	if (!ts->report_rate)
		return;
	error = syna_tcm_config_value(ts, SYNA_TCM_DC_REPORT_RATE,
				      ts->report_rate);
	if (error)
		dev_warn(&ts->client->dev, "report rate %u not applied: %d\n",
			 ts->report_rate, error);
}

static int syna_tcm_apply_mode(struct syna_tcm_i2c *ts, bool screen_off)
{
	struct device *dev = &ts->client->dev;
	u64 start = ktime_get_ns();
	int error, opt_err;

	lockdep_assert_held(&ts->reset_lock);
	scoped_guard(mutex, &ts->io_lock) {
		ts->report_touch = false;
		if (screen_off && !ts->fod_contact)
			syna_tcm_release_contacts(ts);
	}

	/*
	 * Dynamic configs are volatile (never written to flash). Keep safe
	 * fallbacks if S3908 firmware rejects an optional OPLUS config ID.
	 */
	if (screen_off) {
		error = syna_tcm_config_value(ts, SYNA_TCM_DC_GESTURE, 1);
		if (!error && !ts->gesture_mask_unsupported) {
			opt_err = syna_tcm_config_value(ts,
							SYNA_TCM_DC_GESTURE_MASK,
							1);
			if (opt_err) {
				ts->gesture_mask_unsupported = true;
				dev_warn(dev,
					 "DC_GESTURE_MASK rejected (%d); keeping firmware mask\n",
					 opt_err);
			}
		}
		if (!error && !ts->touch_hold_unsupported) {
			opt_err = syna_tcm_config_value(ts,
							SYNA_TCM_DC_TOUCH_HOLD,
							1);
			if (opt_err) {
				ts->touch_hold_unsupported = true;
				dev_warn(dev,
					 "DC_TOUCH_HOLD rejected (%d); continuing without touch-hold\n",
					 opt_err);
			}
		}
	} else {
		error = syna_tcm_config_value(ts, SYNA_TCM_DC_GESTURE, 0);
		if (!error && !ts->touch_hold_unsupported) {
			opt_err = syna_tcm_config_value(ts,
							SYNA_TCM_DC_TOUCH_HOLD,
							2);
			if (opt_err) {
				ts->touch_hold_unsupported = true;
				dev_warn(dev,
					 "DC_TOUCH_HOLD exit rejected (%d); continuing\n",
					 opt_err);
			}
		}
	}

	scoped_guard(mutex, &ts->io_lock) {
		ts->mode_us = div_u64(ktime_get_ns() - start, 1000);
		if (!error) {
			ts->gesture_mode = screen_off;
			ts->report_touch = true;
			if (screen_off)
				ts->gesture_entries++;
			else
				ts->gesture_exits++;
		} else {
			ts->gesture_errors++;
			syna_tcm_release_contacts(ts);
			ts->fod_contact = false;
			if (!screen_off) {
				/* Keep normal touch usable if DC_GESTURE fails. */
				ts->gesture_mode = false;
				ts->report_touch = true;
			}
		}
	}

	if (!error && !screen_off)
		syna_tcm_apply_report_rate(ts);
	dev_info(dev, "screen=%s gesture=%u verified=%u transition=%llu us\n",
		 screen_off ? "off" : "on", screen_off, !error, ts->mode_us);
	return error;
}

static int syna_tcm_panel_prepared(struct drm_panel_follower *follower)
{
	struct syna_tcm_i2c *ts = container_of(follower, struct syna_tcm_i2c,
					       panel_follower);

	guard(mutex)(&ts->reset_lock);
	WRITE_ONCE(ts->panel_off, false);
	/*
	 * A DRM supplier may resume before this I2C consumer. Defer commands
	 * until PM resume, after the bus and pending wake IRQ are ready.
	 */
	if (READ_ONCE(ts->suspended))
		return 0;
	return syna_tcm_apply_mode(ts, false);
}

static int syna_tcm_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct syna_tcm_i2c *ts = container_of(follower, struct syna_tcm_i2c,
					       panel_follower);

	guard(mutex)(&ts->reset_lock);
	WRITE_ONCE(ts->panel_off, true);
	if (READ_ONCE(ts->suspended))
		return 0;
	return syna_tcm_apply_mode(ts, true);
}

static const struct drm_panel_follower_funcs syna_tcm_panel_funcs = {
	.panel_prepared = syna_tcm_panel_prepared,
	.panel_unpreparing = syna_tcm_panel_unpreparing,
};

static ssize_t gesture_state_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct syna_tcm_i2c *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->io_lock);
	return sysfs_emit(buf,
		"panel_off=%u gesture=%u reporting=%u suspended=%u wake_suspend=%u fod_contact=%u entries=%u exits=%u double_taps=%u fod_downs=%u fod_ups=%u errors=%u transition_us=%llu fod_rearms=%u fod_missed=%u\n",
		ts->panel_off, ts->gesture_mode, ts->report_touch,
		ts->suspended, ts->wake_suspend, ts->fod_contact,
		ts->gesture_entries, ts->gesture_exits, ts->double_taps,
		ts->fod_downs, ts->fod_ups, ts->gesture_errors, ts->mode_us,
		ts->fod_rearms, ts->fod_missed);
}
static DEVICE_ATTR_RO(gesture_state);

/*
 * The controller's report rate code, read back. Writing a code sets it now
 * and after every reset while the panel is on; 0 leaves the firmware's own
 * rate from the next reset.
 */
static ssize_t report_rate_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct syna_tcm_i2c *ts = dev_get_drvdata(dev);
	u16 value;
	int error;

	guard(mutex)(&ts->reset_lock);
	if (READ_ONCE(ts->suspended))
		return -EAGAIN;
	error = syna_tcm_read_config_value(ts, SYNA_TCM_DC_REPORT_RATE, &value);
	if (error)
		return error;
	return sysfs_emit(buf, "%u\n", value);
}

static ssize_t report_rate_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct syna_tcm_i2c *ts = dev_get_drvdata(dev);
	u16 value;
	int error;

	error = kstrtou16(buf, 0, &value);
	if (error)
		return error;

	guard(mutex)(&ts->reset_lock);
	ts->report_rate = value;
	if (!value || READ_ONCE(ts->suspended) || READ_ONCE(ts->panel_off))
		return count;
	error = syna_tcm_config_value(ts, SYNA_TCM_DC_REPORT_RATE, value);
	if (error) {
		ts->report_rate = 0;
		return error;
	}
	return count;
}
static DEVICE_ATTR_RW(report_rate);

static struct attribute *syna_tcm_attrs[] = {
	&dev_attr_gesture_state.attr,
	&dev_attr_report_rate.attr,
	NULL,
};
ATTRIBUTE_GROUPS(syna_tcm);

static int syna_tcm_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct syna_tcm_i2c *ts;
	u32 report_rate = 0;
	int error;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return dev_err_probe(dev, -ENODEV, "I2C functionality missing\n");

	if (!client->irq)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	ts->has_panel = drm_is_panel_follower(dev);
	ts->panel_off = ts->has_panel;
	i2c_set_clientdata(client, ts);

	device_property_read_u32(dev, "syna,report-rate", &report_rate);
	if (report_rate > U16_MAX)
		return dev_err_probe(dev, -EINVAL, "invalid report rate %u\n",
				     report_rate);
	ts->report_rate = report_rate;

	error = devm_mutex_init(dev, &ts->reset_lock);
	if (error)
		return error;

	error = devm_mutex_init(dev, &ts->cmd_lock);
	if (error)
		return error;

	error = devm_mutex_init(dev, &ts->io_lock);
	if (error)
		return error;

	init_completion(&ts->cmd_done);
	init_completion(&ts->reset_done);
	INIT_WORK(&ts->reinit_work, syna_tcm_reinit_work);
	INIT_WORK(&ts->fod_rearm_work, syna_tcm_fod_rearm_work);
	/* jiffies start near wrap-around: do not hold back the first one. */
	ts->fod_missed_at = jiffies - HZ;
	INIT_DELAYED_WORK(&ts->resume_work, syna_tcm_resume_work);

	error = devm_add_action_or_reset(dev, syna_tcm_free_buffers, ts);
	if (error)
		return error;

	ts->read_length = SYNA_TCM_MIN_READ_LENGTH;

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd),
				     "failed to get vdd supply\n");

	ts->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ts->avdd))
		return dev_err_probe(dev, PTR_ERR(ts->avdd),
				     "failed to get avdd supply\n");

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "failed to get reset GPIO\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	error = syna_tcm_power_on(ts);
	if (error)
		return dev_err_probe(dev, error, "failed to power on\n");

	error = devm_add_action_or_reset(dev, syna_tcm_power_off, ts);
	if (error)
		return error;

	error = devm_request_threaded_irq(dev, client->irq, syna_tcm_hardirq,
					  syna_tcm_irq, IRQF_ONESHOT,
					  dev_name(dev), ts);
	if (error)
		return dev_err_probe(dev, error, "failed to request IRQ\n");

	msleep(SYNA_TCM_IRQ_ENABLE_DELAY_MS);

	error = syna_tcm_command(ts, SYNA_TCM_CMD_RESET, NULL, 0);
	if (error)
		return dev_err_probe(dev, error, "failed to reset controller\n");

	msleep(80);

	error = syna_tcm_start_application(ts);
	if (error)
		return error;

	error = syna_tcm_configure(ts);
	if (error)
		return dev_err_probe(dev, error,
				     "failed to set up touch reports\n");

	error = syna_tcm_setup_input(ts);
	if (error)
		return error;

	error = devm_add_action_or_reset(dev, syna_tcm_stop, ts);
	if (error)
		return error;

	scoped_guard(mutex, &ts->io_lock) {
		ts->ready = true;
		ts->report_touch = true;
	}

	if (ts->has_panel) {
		ts->gesture_input = devm_input_allocate_device(dev);
		if (!ts->gesture_input)
			return -ENOMEM;
		ts->gesture_input->name = "synaptics_tcm_gesture";
		ts->gesture_input->id.bustype = BUS_I2C;
		input_set_capability(ts->gesture_input, EV_KEY, KEY_WAKEUP);
		error = input_register_device(ts->gesture_input);
		if (error)
			return dev_err_probe(dev, error,
					     "failed to register gesture input\n");

		/*
		 * i2c-core already calls device_init_wakeup() and
		 * dev_pm_set_wake_irq() when wakeup-source is set in DT.
		 */
		if (!(client->flags & I2C_CLIENT_WAKE)) {
			error = devm_device_init_wakeup(dev);
			if (error)
				return error;
			error = devm_pm_set_wake_irq(dev, client->irq);
			if (error)
				return error;
		}

		ts->panel_follower.funcs = &syna_tcm_panel_funcs;
		error = devm_drm_panel_add_follower(dev, &ts->panel_follower);
		if (error)
			return dev_err_probe(dev, error,
					     "failed to follow display panel\n");

		scoped_guard(mutex, &ts->reset_lock) {
			if (READ_ONCE(ts->panel_off)) {
				error = syna_tcm_apply_mode(ts, true);
				if (error)
					dev_warn(dev,
						 "failed to initialise gesture mode (%d); continuing\n",
						 error);
			}
		}
	} else {
		scoped_guard(mutex, &ts->reset_lock)
			syna_tcm_apply_report_rate(ts);
	}

	dev_info(dev, "TouchComm v%u, %.*s, build %u: %ux%u, %u objects (panel=%u fod_layout=%u)\n",
		 ts->id_info.version,
		 (int)strnlen(ts->id_info.part_number,
			      sizeof(ts->id_info.part_number)),
		 ts->id_info.part_number, le32_to_cpu(ts->id_info.build_id),
		 ts->max_x, ts->max_y, ts->max_objects,
		 ts->has_panel, ts->fod_layout);

	return 0;
}

static int syna_tcm_suspend(struct device *dev)
{
	struct syna_tcm_i2c *ts = dev_get_drvdata(dev);
	int error;

	cancel_delayed_work_sync(&ts->resume_work);
	cancel_work_sync(&ts->reinit_work);

	if (ts->has_panel && device_may_wakeup(dev)) {
		/*
		 * Let a queued FOD re-arm finish first so fingerprint-area
		 * detection stays armed across s2idle suspend.
		 */
		flush_work(&ts->fod_rearm_work);
		guard(mutex)(&ts->reset_lock);
		if (!ts->gesture_mode || !ts->report_touch) {
			error = syna_tcm_apply_mode(ts, true);
			if (error)
				dev_warn(dev,
					 "gesture suspend unavailable (%d); falling back to deep sleep\n",
					 error);
		}
		if (ts->gesture_mode && ts->report_touch) {
			scoped_guard(mutex, &ts->io_lock) {
				ts->suspended = true;
				ts->wake_suspend = true;
			}
			/*
			 * PM wakeirq arms enable_irq_wake() and masks level
			 * delivery while the I2C controller sleeps, replaying
			 * any pending IRQ on resume.
			 */
			return 0;
		}
	}

	scoped_guard(mutex, &ts->io_lock) {
		if (ts->suspended)
			return 0;

		ts->suspended = true;
		ts->report_touch = false;
		syna_tcm_release_contacts(ts);
	}

	cancel_work_sync(&ts->reinit_work);
	cancel_work_sync(&ts->fod_rearm_work);

	if (syna_tcm_mode(ts) == SYNA_TCM_MODE_APPLICATION &&
	    le16_to_cpu(ts->app_info.status) == SYNA_TCM_APP_STATUS_OK) {
		error = syna_tcm_command(ts, SYNA_TCM_CMD_ENTER_DEEP_SLEEP,
					 NULL, 0);
		if (error)
			dev_err(dev, "failed to enter deep sleep: %d\n", error);
	}

	disable_irq(ts->client->irq);

	return 0;
}

static int syna_tcm_resume(struct device *dev)
{
	struct syna_tcm_i2c *ts = dev_get_drvdata(dev);

	if (ts->wake_suspend) {
		/*
		 * Keep gesture mode until the DRM panel prepares; let the
		 * wake-causing report drain before switching firmware mode.
		 */
		guard(mutex)(&ts->io_lock);
		ts->suspended = false;
		ts->wake_suspend = false;
		if (!READ_ONCE(ts->panel_off))
			mod_delayed_work(system_dfl_wq, &ts->resume_work,
					 msecs_to_jiffies(SYNA_TCM_RESUME_DELAY_MS));
		return 0;
	}

	scoped_guard(mutex, &ts->io_lock) {
		if (!ts->suspended)
			return 0;
	}

	if (ts->has_panel)
		return syna_tcm_wake(ts);

	mod_delayed_work(system_dfl_wq, &ts->resume_work,
			 msecs_to_jiffies(SYNA_TCM_RESUME_DELAY_MS));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(syna_tcm_pm_ops,
				syna_tcm_suspend, syna_tcm_resume);

static const struct i2c_device_id syna_tcm_i2c_ids[] = {
	{ "s3908" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, syna_tcm_i2c_ids);

static const struct of_device_id syna_tcm_of_match[] = {
	{ .compatible = "syna,s3908" },
	{ }
};
MODULE_DEVICE_TABLE(of, syna_tcm_of_match);

static struct i2c_driver syna_tcm_i2c_driver = {
	.driver = {
		.name = "synaptics_tcm_i2c",
		.of_match_table = syna_tcm_of_match,
		.pm = pm_sleep_ptr(&syna_tcm_pm_ops),
		.dev_groups = syna_tcm_groups,
	},
	.probe = syna_tcm_i2c_probe,
	.id_table = syna_tcm_i2c_ids,
};
module_i2c_driver(syna_tcm_i2c_driver);

MODULE_DESCRIPTION("Synaptics TouchComm v1 I2C touchscreen driver");
MODULE_LICENSE("GPL");
