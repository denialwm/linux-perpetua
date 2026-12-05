/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm CPAS CDM support for the SM7250 CAMSS VFE.
 */

#ifndef __CAMSS_CDM_H__
#define __CAMSS_CDM_H__

#include <linux/types.h>

struct camss_cdm;

/*
 * Submit a register write block to the CDM. @base is the 24-bit camera-block
 * offset of the target register range (e.g. 0xaf000 for VFE0), @pairs is an
 * array of register-offset/value pairs relative to that base. The caller
 * appends any register-update write it needs as the last pair.
 *
 * The submission is asynchronous; the CDM executes queued blocks in order.
 * Returns 0 on success.
 */
int camss_cdm_write(struct camss_cdm *cdm, u32 base, const u32 *pairs,
		    unsigned int npairs);

/*
 * Hold the CDM clocks and power domain while CAMSS streams.
 */
int camss_cdm_pm_get(struct camss_cdm *cdm);
void camss_cdm_pm_put(struct camss_cdm *cdm);

struct camss_cdm *camss_cdm_get(struct device *camss_dev);


#endif /* __CAMSS_CDM_H__ */
