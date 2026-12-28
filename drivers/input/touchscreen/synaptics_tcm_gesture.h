/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef SYNA_TCM_GESTURE_H
#define SYNA_TCM_GESTURE_H

/* Fixed factory prefix: gesture byte, six info bytes, 24 coordinate bytes. */
#define SYNA_TCM_GESTURE_BYTES		31
/* Minimum GESTURE_DATA (0x1b) payload carrying le16 x and le16 y. */
#define SYNA_TCM_GESTURE_DATA_MIN_BYTES	4

#define SYNA_TCM_GESTURE_NONE		0x00
#define SYNA_TCM_GESTURE_DTAP		0x01
#define SYNA_TCM_GESTURE_FOD_DOWN	0x80
#define SYNA_TCM_GESTURE_FOD_UP		0x81
#define SYNA_TCM_GESTURE_FOD_DOWN_LPWG	0x83

enum syna_tcm_gesture_layout {
	SYNA_TCM_GESTURE_LAYOUT_ID_ONLY = 0,
	/* Factory S3910 prefix: 0x10 8, 0xc6 48, 0xc7 192 (31 bytes). */
	SYNA_TCM_GESTURE_LAYOUT_FACTORY,
	/* Standard TouchComm prefix: 0x10 8, 0x1b N (N >= 32, byte-aligned). */
	SYNA_TCM_GESTURE_LAYOUT_STANDARD,
};

struct syna_tcm_gesture {
	unsigned char code;
	unsigned int x;
	unsigned int y;
};

static inline int syna_tcm_gesture_is_fod_down(unsigned char code)
{
	return code == SYNA_TCM_GESTURE_FOD_DOWN ||
	       code == SYNA_TCM_GESTURE_FOD_DOWN_LPWG;
}

static inline int syna_tcm_gesture_parse_config(const unsigned char *config,
						unsigned int length,
						const unsigned char *factory,
						unsigned int factory_length,
						enum syna_tcm_gesture_layout *layout,
						unsigned int *data_bytes)
{
	unsigned int i;

	if (factory_length > 0 && length >= factory_length) {
		for (i = 0; i < factory_length; i++) {
			if (config[i] != factory[i])
				break;
		}
		if (i == factory_length) {
			*layout = SYNA_TCM_GESTURE_LAYOUT_FACTORY;
			*data_bytes = SYNA_TCM_GESTURE_BYTES - 1;
			return 0;
		}
	}

	if (length >= 4 && config[0] == 0x10 && config[1] == 8 &&
	    config[2] == 0x1b && config[3] >= 32 && !(config[3] & 7)) {
		*layout = SYNA_TCM_GESTURE_LAYOUT_STANDARD;
		*data_bytes = config[3] / 8;
		return 0;
	}

	if (length >= 2 && config[0] == 0x10 && config[1] == 8) {
		*layout = SYNA_TCM_GESTURE_LAYOUT_ID_ONLY;
		*data_bytes = 0;
		return 0;
	}

	return -EPROTO;
}

static inline int syna_tcm_decode_gesture(const unsigned char *p,
					  unsigned int n,
					  unsigned int max_x,
					  unsigned int max_y,
					  struct syna_tcm_gesture *g)
{
	if (n < SYNA_TCM_GESTURE_BYTES)
		return -EINVAL;
	g->code = p[0];
	g->x = p[7] | (unsigned int)p[8] << 8;
	g->y = p[9] | (unsigned int)p[10] << 8;
	if (syna_tcm_gesture_is_fod_down(g->code) &&
	    (g->x > max_x || g->y > max_y))
		return -ERANGE;
	return 0;
}

/*
 * Decodes a standard TouchComm gesture prefix: 8-bit GESTURE_ID (0x10)
 * followed by byte-aligned GESTURE_DATA (0x1b, at least 32 bits: le16 x,
 * le16 y, plus any trailing firmware-specific bytes such as overlap and
 * major on Xiaomi S3910 THP firmware).
 */
static inline int syna_tcm_decode_standard_gesture(const unsigned char *p,
						   unsigned int n,
						   unsigned int data_bytes,
						   unsigned int max_x,
						   unsigned int max_y,
						   struct syna_tcm_gesture *g)
{
	if (data_bytes < SYNA_TCM_GESTURE_DATA_MIN_BYTES || n < 1)
		return -EINVAL;

	g->code = p[0];
	g->x = 0;
	g->y = 0;

	if (n - 1 < data_bytes) {
		if (syna_tcm_gesture_is_fod_down(g->code))
			return -EINVAL;
		return 0;
	}

	g->x = p[1] | ((unsigned int)p[2] << 8);
	g->y = p[3] | ((unsigned int)p[4] << 8);
	if (syna_tcm_gesture_is_fod_down(g->code) &&
	    (g->x > max_x || g->y > max_y))
		return -ERANGE;
	return 0;
}

#endif
