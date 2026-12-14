/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _IMX_PDX234_H
#define _IMX_PDX234_H

#include <crypto/sha2.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/unaligned.h>

/*
 * The stream sequence is driver-owned. Accept only the exact standby data
 * reconstructed from the supported library, before touching any supplies.
 */
static inline int pdx234_load_mode(struct device *dev, const char *name,
				   const u8 *expected, size_t size, const u8 **mode)
{
	u8 hash[SHA256_DIGEST_SIZE];
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return ret;
	ret = -EINVAL;
	if (fw->size != size)
		goto out;
	sha256(fw->data, size, hash);
	if (memcmp(hash, expected, sizeof(hash)))
		goto out;
	*mode = devm_kmemdup(dev, fw->data, size, GFP_KERNEL);
	ret = *mode ? 0 : -ENOMEM;
out:
	release_firmware(fw);
	return ret;
}

#endif
