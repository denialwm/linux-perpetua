/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_ST21NFC_H
#define _UAPI_ST21NFC_H

#include <linux/ioctl.h>

#define ST21NFC_MAGIC	0xEA

#define ST21NFC_GET_WAKEUP		_IOR(ST21NFC_MAGIC, 0x01, unsigned int)
#define ST21NFC_PULSE_RESET		_IOR(ST21NFC_MAGIC, 0x02, unsigned int)
#define ST21NFC_SET_POLARITY_RISING	_IOR(ST21NFC_MAGIC, 0x03, unsigned int)
#define ST21NFC_SET_POLARITY_HIGH	_IOR(ST21NFC_MAGIC, 0x05, unsigned int)
#define ST21NFC_GET_POLARITY		_IOR(ST21NFC_MAGIC, 0x07, unsigned int)
#define ST21NFC_RECOVERY		_IOR(ST21NFC_MAGIC, 0x08, unsigned int)

#endif /* _UAPI_ST21NFC_H */
