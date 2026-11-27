/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The gs101 Google Security Anchor (GSA): what its clients can ask.
 */

#ifndef __LINUX_FIRMWARE_GOOGLE_GS101_GSA_H
#define __LINUX_FIRMWARE_GOOGLE_GS101_GSA_H

#include <linux/err.h>
#include <linux/types.h>

struct device;
struct gs101_gsa;

/**
 * enum gs101_gsa_aoc_cmd - what the GSA can do to the AoC subsystem.
 * @GS101_GSA_AOC_GET_STATE:	report the AoC's state.
 * @GS101_GSA_AOC_START:	start a loaded image.
 * @GS101_GSA_AOC_SHUTDOWN:	stop the AoC.
 * @GS101_GSA_AOC_RELEASE_RESET: take the AoC's processors out of reset.
 * @GS101_GSA_AOC_RESET:	reset the AoC.
 */
enum gs101_gsa_aoc_cmd {
	GS101_GSA_AOC_GET_STATE = 0,
	GS101_GSA_AOC_START = 1,
	GS101_GSA_AOC_SHUTDOWN = 4,
	GS101_GSA_AOC_RELEASE_RESET = 5,
	GS101_GSA_AOC_RESET = 6,
};

#if IS_ENABLED(CONFIG_GS101_GSA)

struct gs101_gsa *devm_gs101_gsa_get_by_phandle(struct device *dev,
						const char *prop);

int gs101_gsa_aoc_load(struct gs101_gsa *gsa, const void *header,
		       size_t header_len, phys_addr_t body);
int gs101_gsa_aoc_unload(struct gs101_gsa *gsa);
int gs101_gsa_aoc_cmd(struct gs101_gsa *gsa, enum gs101_gsa_aoc_cmd cmd,
		      u32 *reply);
int gs101_gsa_aoc_hwmgr_cmd(struct gs101_gsa *gsa, enum gs101_gsa_aoc_cmd cmd,
			    u32 *state);
int gs101_gsa_aoc_hwmgr_unload(struct gs101_gsa *gsa);

#else

static inline struct gs101_gsa *
devm_gs101_gsa_get_by_phandle(struct device *dev, const char *prop)
{
	return ERR_PTR(-ENODEV);
}

static inline int gs101_gsa_aoc_load(struct gs101_gsa *gsa,
				     const void *header, size_t header_len,
				     phys_addr_t body)
{
	return -ENODEV;
}

static inline int gs101_gsa_aoc_unload(struct gs101_gsa *gsa)
{
	return -ENODEV;
}

static inline int gs101_gsa_aoc_cmd(struct gs101_gsa *gsa,
				    enum gs101_gsa_aoc_cmd cmd, u32 *reply)
{
	return -ENODEV;
}

static inline int gs101_gsa_aoc_hwmgr_cmd(struct gs101_gsa *gsa,
					  enum gs101_gsa_aoc_cmd cmd,
					  u32 *state)
{
	return -ENODEV;
}

static inline int gs101_gsa_aoc_hwmgr_unload(struct gs101_gsa *gsa)
{
	return -ENODEV;
}

#endif

#endif /* __LINUX_FIRMWARE_GOOGLE_GS101_GSA_H */
