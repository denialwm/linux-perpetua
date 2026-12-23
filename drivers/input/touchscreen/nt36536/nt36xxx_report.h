/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The NT36675 touch report, as the Motorola firmware sends it.
 *
 * A frame is read with one dummy byte first: buf[0] is that byte and the
 * report is buf[1] .. buf[65]. Contact i occupies buf[1 + 6 * i] ..
 * buf[6 + 6 * i]: contact id (1-based) in bits 7:3 of the first byte, state in
 * bits 2:0 (1 entering, 2 moving), then x and y as 12 bits each
 * (x = b1 << 4 | b3 >> 4, y = b2 << 4 | (b3 & 0xf)), major and pressure. The
 * first two contacts carry the pressure high byte in buf[63] and buf[64].
 * buf[65] is the two's complement of the byte sum of buf[1] .. buf[64].
 */
#ifndef _NT36XXX_REPORT_H
#define _NT36XXX_REPORT_H

#include <linux/types.h>

#define NVT_CONTACT_STRIDE	6
#define NVT_PACKED_REPORT_LEN	65

struct nvt_contact {
	uint8_t slot;		/* contact id - 1 */
	uint32_t x;
	uint32_t y;
	uint32_t major;
	uint32_t pressure;
};

static inline bool nvt_report_checksum_ok(const uint8_t *buf, unsigned int len)
{
	uint8_t sum = 0;
	unsigned int i;

	for (i = 1; i <= len; i++)
		sum += buf[i];
	return !sum;
}

/*
 * Collect the contacts that are down and mark their slots in pressed[]
 * (max_num entries, zeroed by the caller). A contact is dropped when its id is
 * out of range or already seen, or its position lies beyond max_x + 1,
 * max_y + 1: the stock driver takes positions up to the panel size inclusive,
 * which are clamped to max_x, max_y. Returns the number written to out[].
 */
static inline unsigned int nvt_report_contacts(const uint8_t *buf,
					       unsigned int max_num,
					       uint32_t max_x, uint32_t max_y,
					       struct nvt_contact *out,
					       uint8_t *pressed)
{
	unsigned int i, n = 0;

	for (i = 0; i < max_num; i++) {
		const uint8_t *c = &buf[1 + NVT_CONTACT_STRIDE * i];
		unsigned int id = c[0] >> 3;
		unsigned int state = c[0] & 0x07;
		struct nvt_contact *t = &out[n];

		if (!id || id > max_num || pressed[id - 1])
			continue;
		if (state != 1 && state != 2)
			continue;

		t->x = (uint32_t)c[1] << 4 | c[3] >> 4;
		t->y = (uint32_t)c[2] << 4 | (c[3] & 0x0f);
		if (t->x > max_x + 1 || t->y > max_y + 1)
			continue;
		if (t->x > max_x)
			t->x = max_x;
		if (t->y > max_y)
			t->y = max_y;
		t->major = c[4] ? c[4] : 1;
		t->pressure = c[5];
		if (i < 2)
			t->pressure += (uint32_t)buf[63 + i] << 8;
		if (!t->pressure)
			t->pressure = 1;

		t->slot = id - 1;
		pressed[id - 1] = 1;
		n++;
	}
	return n;
}

#endif /* _NT36XXX_REPORT_H */
