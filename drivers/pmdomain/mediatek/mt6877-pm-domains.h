/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __PMDOMAIN_MEDIATEK_MT6877_PM_DOMAINS_H
#define __PMDOMAIN_MEDIATEK_MT6877_PM_DOMAINS_H

#include "mtk-pm-domains.h"
#include <dt-bindings/power/mediatek,mt6877-power.h>

/*
 * MT6877 power domain support
 *
 * MFG0 and MFG1 stay always on for now because the GPU PLL and MFGCFG
 * clock gate are still left as configured by the bootloader. MFG2..MFG5
 * control the four Mali-G68 shader core stacks dynamically.
 */

/* INFRA bus protection registers */
#define MT6877_TOP_AXI_PROT_EN_SET		0x2a0
#define MT6877_TOP_AXI_PROT_EN_CLR		0x2a4
#define MT6877_TOP_AXI_PROT_EN_STA1		0x228
 #define MT6877_TOP_AXI_PROT_EN_MD1_STEP1	BIT(7)
 #define MT6877_TOP_AXI_PROT_EN_CONN_STEP1	(BIT(13) | BIT(18))
 #define MT6877_TOP_AXI_PROT_EN_CONN_STEP2	(BIT(14) | BIT(19))
 #define MT6877_TOP_AXI_PROT_EN_MFG1_STEP2	GENMASK(22, 21)

#define MT6877_TOP_AXI_PROT_EN_1_SET		0x2a8
#define MT6877_TOP_AXI_PROT_EN_1_CLR		0x2ac
#define MT6877_TOP_AXI_PROT_EN_1_STA1		0x258
 #define MT6877_TOP_AXI_PROT_EN_1_CAM_STEP2	BIT(22)

#define MT6877_TOP_AXI_PROT_EN_MM_SET		0x2d4
#define MT6877_TOP_AXI_PROT_EN_MM_CLR		0x2d8
#define MT6877_TOP_AXI_PROT_EN_MM_STA1		0x2ec
 #define MT6877_TOP_AXI_PROT_EN_MM_CAM_STEP1	(BIT(0) | BIT(2))
 #define MT6877_TOP_AXI_PROT_EN_MM_CAM_STEP2	(BIT(1) | BIT(3))

#define MT6877_TOP_AXI_PROT_EN_2_SET		0x714
#define MT6877_TOP_AXI_PROT_EN_2_CLR		0x718
#define MT6877_TOP_AXI_PROT_EN_2_STA1		0x724
 #define MT6877_TOP_AXI_PROT_EN_2_CAM_STEP1	BIT(0)
 #define MT6877_TOP_AXI_PROT_EN_2_AUDIO		BIT(4)
 #define MT6877_TOP_AXI_PROT_EN_2_MFG1_STEP1	GENMASK(6, 5)

#define MT6877_TOP_AXI_PROT_EN_VDNR_SET		0xb84
#define MT6877_TOP_AXI_PROT_EN_VDNR_CLR		0xb88
#define MT6877_TOP_AXI_PROT_EN_VDNR_STA1	0xb90
 #define MT6877_TOP_AXI_PROT_EN_VDNR_MD1_STEP2	(BIT(2) | BIT(16) | BIT(24))

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6877[] = {
	BUS_PROT_BLOCK_INFRA,
};

static const struct scpsys_domain_data scpsys_domain_data_mt6877[] = {
	[MT6877_POWER_DOMAIN_MFG0] = {
		.name = "mfg0",
		.sta_mask = BIT(0),
		.ctl_offs = 0xe80,
		.pwr_sta_offs = 0xef8,
		.pwr_sta2nd_offs = 0xefc,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_ALWAYS_ON,
	},
	[MT6877_POWER_DOMAIN_MFG1] = {
		.name = "mfg1",
		.sta_mask = BIT(1),
		.ctl_offs = 0xe84,
		.pwr_sta_offs = 0xef8,
		.pwr_sta2nd_offs = 0xefc,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_2_MFG1_STEP1,
					MT6877_TOP_AXI_PROT_EN_2_SET,
					MT6877_TOP_AXI_PROT_EN_2_CLR,
					MT6877_TOP_AXI_PROT_EN_2_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_MFG1_STEP2,
					MT6877_TOP_AXI_PROT_EN_SET,
					MT6877_TOP_AXI_PROT_EN_CLR,
					MT6877_TOP_AXI_PROT_EN_STA1),
		},
		.caps = MTK_SCPD_ALWAYS_ON,
	},
	[MT6877_POWER_DOMAIN_MFG2] = {
		.name = "mfg2",
		.sta_mask = BIT(2),
		.ctl_offs = 0xe88,
		.pwr_sta_offs = 0xef8,
		.pwr_sta2nd_offs = 0xefc,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6877_POWER_DOMAIN_MFG3] = {
		.name = "mfg3",
		.sta_mask = BIT(3),
		.ctl_offs = 0xe8c,
		.pwr_sta_offs = 0xef8,
		.pwr_sta2nd_offs = 0xefc,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6877_POWER_DOMAIN_MFG4] = {
		.name = "mfg4",
		.sta_mask = BIT(4),
		.ctl_offs = 0xe90,
		.pwr_sta_offs = 0xef8,
		.pwr_sta2nd_offs = 0xefc,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6877_POWER_DOMAIN_MFG5] = {
		.name = "mfg5",
		.sta_mask = BIT(5),
		.ctl_offs = 0xe94,
		.pwr_sta_offs = 0xef8,
		.pwr_sta2nd_offs = 0xefc,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6877_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = BIT(0),
		.ctl_offs = 0xe00,
		.pwr_sta_offs = 0xef0,
		.pwr_sta2nd_offs = 0xef0,
		.ext_buck_iso_offs = 0xee8,
		.ext_buck_iso_mask = GENMASK(1, 0),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_MD1_STEP1,
					MT6877_TOP_AXI_PROT_EN_SET,
					MT6877_TOP_AXI_PROT_EN_CLR,
					MT6877_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_VDNR_MD1_STEP2,
					MT6877_TOP_AXI_PROT_EN_VDNR_SET,
					MT6877_TOP_AXI_PROT_EN_VDNR_CLR,
					MT6877_TOP_AXI_PROT_EN_VDNR_STA1),
		},
		.caps = MTK_SCPD_MODEM_PWRSEQ | MTK_SCPD_EXT_BUCK_ISO |
			MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_ACTIVE_WAKEUP,
	},
	[MT6877_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = BIT(1),
		.ctl_offs = 0xe04,
		.pwr_sta_offs = 0xef0,
		.pwr_sta2nd_offs = 0xef4,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_CONN_STEP1,
					MT6877_TOP_AXI_PROT_EN_SET,
					MT6877_TOP_AXI_PROT_EN_CLR,
					MT6877_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_CONN_STEP2,
					MT6877_TOP_AXI_PROT_EN_SET,
					MT6877_TOP_AXI_PROT_EN_CLR,
					MT6877_TOP_AXI_PROT_EN_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_ACTIVE_WAKEUP,
	},
	[MT6877_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = BIT(21),
		.ctl_offs = 0xe54,
		.pwr_sta_offs = 0xef0,
		.pwr_sta2nd_offs = 0xef4,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_2_AUDIO,
					MT6877_TOP_AXI_PROT_EN_2_SET,
					MT6877_TOP_AXI_PROT_EN_2_CLR,
					MT6877_TOP_AXI_PROT_EN_2_STA1),
		},
	},
	[MT6877_POWER_DOMAIN_CAM] = {
		.name = "cam",
		.sta_mask = BIT(23),
		.ctl_offs = 0xe5c,
		.pwr_sta_offs = 0xef0,
		.pwr_sta2nd_offs = 0xef4,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_2_CAM_STEP1,
					MT6877_TOP_AXI_PROT_EN_2_SET,
					MT6877_TOP_AXI_PROT_EN_2_CLR,
					MT6877_TOP_AXI_PROT_EN_2_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_MM_CAM_STEP1,
					MT6877_TOP_AXI_PROT_EN_MM_SET,
					MT6877_TOP_AXI_PROT_EN_MM_CLR,
					MT6877_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_1_CAM_STEP2,
					MT6877_TOP_AXI_PROT_EN_1_SET,
					MT6877_TOP_AXI_PROT_EN_1_CLR,
					MT6877_TOP_AXI_PROT_EN_1_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6877_TOP_AXI_PROT_EN_MM_CAM_STEP2,
					MT6877_TOP_AXI_PROT_EN_MM_SET,
					MT6877_TOP_AXI_PROT_EN_MM_CLR,
					MT6877_TOP_AXI_PROT_EN_MM_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6877_POWER_DOMAIN_CAM_RAWA] = {
		.name = "cam_rawa",
		.sta_mask = BIT(24),
		.ctl_offs = 0xe60,
		.pwr_sta_offs = 0xef0,
		.pwr_sta2nd_offs = 0xef4,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6877_POWER_DOMAIN_CAM_RAWB] = {
		.name = "cam_rawb",
		.sta_mask = BIT(25),
		.ctl_offs = 0xe64,
		.pwr_sta_offs = 0xef0,
		.pwr_sta2nd_offs = 0xef4,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6877_POWER_DOMAIN_CSI] = {
		.name = "csi",
		.sta_mask = BIT(30),
		.ctl_offs = 0xe78,
		.pwr_sta_offs = 0xef0,
		.pwr_sta2nd_offs = 0xef4,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
};

static const struct scpsys_soc_data mt6877_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6877,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6877),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6877,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6877),
	.type = SCPSYS_MTCMOS_TYPE_DIRECT_CTL,
};

#endif /* __PMDOMAIN_MEDIATEK_MT6877_PM_DOMAINS_H */
