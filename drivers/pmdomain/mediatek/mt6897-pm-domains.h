/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __PMDOMAIN_MEDIATEK_MT6897_PM_DOMAINS_H
#define __PMDOMAIN_MEDIATEK_MT6897_PM_DOMAINS_H

#include "mtk-pm-domains.h"
#include <dt-bindings/power/mediatek,mt6897-power.h>

/*
 * MT6897 power domain support
 *
 * Direct SPM domains (CONN, AUDIO, DP_TX, MM_PROC_DORMANT) live under
 * syscon@1c001000, while HW-voter managed multimedia domains (MM_INFRA,
 * VDE0, VDE1) live under hwv@10320000.
 */

/* INFRA bus protection registers */
#define MT6897_TOP_AXI_PROT_EN_SET		0x004
#define MT6897_TOP_AXI_PROT_EN_CLR		0x008
#define MT6897_TOP_AXI_PROT_EN_STA		0x00c
 #define MT6897_TOP_AXI_PROT_EN_CONN		BIT(25)
 #define MT6897_TOP_AXI_PROT_EN_CONN_2ND	BIT(26)
 #define MT6897_TOP_AXI_PROT_EN_CAM_VCORE	BIT(27)

#define MT6897_TOP_AXI_PROT_EN_CONNSYS_SET	0x1c4
#define MT6897_TOP_AXI_PROT_EN_CONNSYS_CLR	0x1c8
#define MT6897_TOP_AXI_PROT_EN_CONNSYS_STA	0x1cc
 #define MT6897_TOP_AXI_PROT_EN_CONNSYS_CONN	BIT(1)
 #define MT6897_TOP_AXI_PROT_EN_CONNSYS_CONN_2ND	BIT(0)

#define MT6897_TOP_AXI_PROT_EN_AUDIO_SET	0x0e4
#define MT6897_TOP_AXI_PROT_EN_AUDIO_CLR	0x0e8
#define MT6897_TOP_AXI_PROT_EN_AUDIO_STA	0x0ec
 #define MT6897_TOP_AXI_PROT_EN_AUDIO		BIT(6)

#define MT6897_TOP_AXI_PROT_EN_MMSYS0_SET	0x1e4
#define MT6897_TOP_AXI_PROT_EN_MMSYS0_CLR	0x1e8
#define MT6897_TOP_AXI_PROT_EN_MMSYS0_STA	0x1ec
 #define MT6897_TOP_AXI_PROT_EN_MMSYS0_CAM_MAIN		BIT(30)
 #define MT6897_TOP_AXI_PROT_EN_MMSYS0_CAM_VCORE	(BIT(17) | BIT(27) | BIT(31))

#define MT6897_TOP_AXI_PROT_EN_MMSYS1_SET	0x204
#define MT6897_TOP_AXI_PROT_EN_MMSYS1_CLR	0x208
#define MT6897_TOP_AXI_PROT_EN_MMSYS1_STA	0x20c
 #define MT6897_TOP_AXI_PROT_EN_MMSYS1_CAM_VCORE	BIT(19)

#define MT6897_TOP_AXI_PROT_EN_MMSYS2_SET	0x224
#define MT6897_TOP_AXI_PROT_EN_MMSYS2_CLR	0x228
#define MT6897_TOP_AXI_PROT_EN_MMSYS2_STA	0x22c
 #define MT6897_TOP_AXI_PROT_EN_MMSYS2_CAM_MAIN		BIT(4)
 #define MT6897_TOP_AXI_PROT_EN_MMSYS2_CAM_VCORE	BIT(5)
 #define MT6897_TOP_AXI_PROT_EN_MMSYS2_MM_PROC		BIT(12)
 #define MT6897_TOP_AXI_PROT_EN_MMSYS2_MM_PROC_2ND	BIT(15)

#define MT6897_TOP_AXI_PROT_EN_CCUSYS0_SET	0x264
#define MT6897_TOP_AXI_PROT_EN_CCUSYS0_CLR	0x268
#define MT6897_TOP_AXI_PROT_EN_CCUSYS0_STA	0x26c
 #define MT6897_TOP_AXI_PROT_EN_CCUSYS0_CAM_VCORE	BIT(12)

/* VLP bus protection registers */
#define MT6897_VLP_AXI_PROT_EN_SET		0x214
#define MT6897_VLP_AXI_PROT_EN_CLR		0x218
#define MT6897_VLP_AXI_PROT_EN_STA		0x220
 #define MT6897_VLP_AXI_PROT_EN_MM_PROC		BIT(11)
 #define MT6897_VLP_AXI_PROT_EN_MM_PROC_2ND	BIT(12)

/* PWR_CON registers */
#define MT6897_PWR_ACK				BIT(30)
#define MT6897_PWR_ACK_2ND			BIT(31)

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6897[] = {
	BUS_PROT_BLOCK_INFRA, BUS_PROT_BLOCK_VLP,
};

static const struct scpsys_domain_data scpsys_domain_data_mt6897[] = {
	[MT6897_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = MT6897_PWR_ACK,
		.sta2nd_mask = MT6897_PWR_ACK_2ND,
		.ctl_offs = 0xe04,
		.pwr_sta_offs = 0xe04,
		.pwr_sta2nd_offs = 0xe04,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_CONN,
					MT6897_TOP_AXI_PROT_EN_SET,
					MT6897_TOP_AXI_PROT_EN_CLR,
					MT6897_TOP_AXI_PROT_EN_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_CONNSYS_CONN,
					MT6897_TOP_AXI_PROT_EN_CONNSYS_SET,
					MT6897_TOP_AXI_PROT_EN_CONNSYS_CLR,
					MT6897_TOP_AXI_PROT_EN_CONNSYS_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_CONN_2ND,
					MT6897_TOP_AXI_PROT_EN_SET,
					MT6897_TOP_AXI_PROT_EN_CLR,
					MT6897_TOP_AXI_PROT_EN_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_CONNSYS_CONN_2ND,
					MT6897_TOP_AXI_PROT_EN_CONNSYS_SET,
					MT6897_TOP_AXI_PROT_EN_CONNSYS_CLR,
					MT6897_TOP_AXI_PROT_EN_CONNSYS_STA),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_ACTIVE_WAKEUP,
	},
	[MT6897_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = MT6897_PWR_ACK,
		.sta2nd_mask = MT6897_PWR_ACK_2ND,
		.ctl_offs = 0xe2c,
		.pwr_sta_offs = 0xe2c,
		.pwr_sta2nd_offs = 0xe2c,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_AUDIO,
					MT6897_TOP_AXI_PROT_EN_AUDIO_SET,
					MT6897_TOP_AXI_PROT_EN_AUDIO_CLR,
					MT6897_TOP_AXI_PROT_EN_AUDIO_STA),
		},
	},
	[MT6897_POWER_DOMAIN_MM_PROC_DORMANT] = {
		.name = "mm-proc-dormant",
		.sta_mask = MT6897_PWR_ACK,
		.sta2nd_mask = MT6897_PWR_ACK_2ND,
		.ctl_offs = 0xeb0,
		.pwr_sta_offs = 0xeb0,
		.pwr_sta2nd_offs = 0xeb0,
		.sram_pdn_bits = BIT(9),
		.sram_pdn_ack_bits = BIT(13),
		.bp_cfg = {
			BUS_PROT_WR_IGN(VLP, MT6897_VLP_AXI_PROT_EN_MM_PROC,
					MT6897_VLP_AXI_PROT_EN_SET,
					MT6897_VLP_AXI_PROT_EN_CLR,
					MT6897_VLP_AXI_PROT_EN_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_MMSYS2_MM_PROC,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_SET,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_CLR,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_STA),
			BUS_PROT_WR_IGN(VLP, MT6897_VLP_AXI_PROT_EN_MM_PROC_2ND,
					MT6897_VLP_AXI_PROT_EN_SET,
					MT6897_VLP_AXI_PROT_EN_CLR,
					MT6897_VLP_AXI_PROT_EN_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_MMSYS2_MM_PROC_2ND,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_SET,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_CLR,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_STA),
		},
		.caps = MTK_SCPD_SRAM_ISO | MTK_SCPD_SRAM_PDN_INVERTED |
			MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6897_POWER_DOMAIN_CAM_VCORE] = {
		.name = "cam_vcore",
		.sta_mask = MT6897_PWR_ACK,
		.sta2nd_mask = MT6897_PWR_ACK_2ND,
		.ctl_offs = 0xe84,
		.pwr_sta_offs = 0xe84,
		.pwr_sta2nd_offs = 0xe84,
		.ext_buck_iso_offs = 0xfa4,
		.ext_buck_iso_mask = GENMASK(22, 20),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_MMSYS2_CAM_VCORE,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_SET,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_CLR,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_CCUSYS0_CAM_VCORE,
					MT6897_TOP_AXI_PROT_EN_CCUSYS0_SET,
					MT6897_TOP_AXI_PROT_EN_CCUSYS0_CLR,
					MT6897_TOP_AXI_PROT_EN_CCUSYS0_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_CAM_VCORE,
					MT6897_TOP_AXI_PROT_EN_SET,
					MT6897_TOP_AXI_PROT_EN_CLR,
					MT6897_TOP_AXI_PROT_EN_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_MMSYS0_CAM_VCORE,
					MT6897_TOP_AXI_PROT_EN_MMSYS0_SET,
					MT6897_TOP_AXI_PROT_EN_MMSYS0_CLR,
					MT6897_TOP_AXI_PROT_EN_MMSYS0_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_MMSYS1_CAM_VCORE,
					MT6897_TOP_AXI_PROT_EN_MMSYS1_SET,
					MT6897_TOP_AXI_PROT_EN_MMSYS1_CLR,
					MT6897_TOP_AXI_PROT_EN_MMSYS1_STA),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_DOMAIN_SUPPLY |
			MTK_SCPD_EXT_BUCK_ISO_SETCLR,
	},
	[MT6897_POWER_DOMAIN_CAM_MAIN] = {
		.name = "cam_main",
		.sta_mask = MT6897_PWR_ACK,
		.sta2nd_mask = MT6897_PWR_ACK_2ND,
		.ctl_offs = 0xe68,
		.pwr_sta_offs = 0xe68,
		.pwr_sta2nd_offs = 0xe68,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_MMSYS0_CAM_MAIN,
					MT6897_TOP_AXI_PROT_EN_MMSYS0_SET,
					MT6897_TOP_AXI_PROT_EN_MMSYS0_CLR,
					MT6897_TOP_AXI_PROT_EN_MMSYS0_STA),
			BUS_PROT_WR_IGN(INFRA, MT6897_TOP_AXI_PROT_EN_MMSYS2_CAM_MAIN,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_SET,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_CLR,
					MT6897_TOP_AXI_PROT_EN_MMSYS2_STA),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6897_POWER_DOMAIN_DP_TX] = {
		.name = "dp-tx",
		.sta_mask = MT6897_PWR_ACK,
		.sta2nd_mask = MT6897_PWR_ACK_2ND,
		.ctl_offs = 0xeb4,
		.pwr_sta_offs = 0xeb4,
		.pwr_sta2nd_offs = 0xeb4,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6897_POWER_DOMAIN_CSI_RX] = {
		.name = "csi_rx",
		.sta_mask = MT6897_PWR_ACK,
		.sta2nd_mask = MT6897_PWR_ACK_2ND,
		.ctl_offs = 0xef4,
		.pwr_sta_offs = 0xef4,
		.pwr_sta2nd_offs = 0xef4,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
};

static const struct scpsys_hwv_domain_data scpsys_hwv_domain_data_mt6897[] = {
	[MT6897_POWER_DOMAIN_MM_INFRA] = {
		.name = "mm-infra",
		.set = 0x0198,
		.clr = 0x019c,
		.done = 0x141c,
		.en = 0x1410,
		.set_sta = 0x146c,
		.clr_sta = 0x1470,
		.setclr_bit = 0,
		/* Keep MM_INFRA on while display runs outside genpd. */
		.caps = MTK_SCPD_ALWAYS_ON,
	},
	[MT6897_POWER_DOMAIN_VDE0] = {
		.name = "vde0",
		.set = 0x0198,
		.clr = 0x019c,
		.done = 0x141c,
		.en = 0x1410,
		.set_sta = 0x146c,
		.clr_sta = 0x1470,
		.setclr_bit = 1,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6897_POWER_DOMAIN_VDE1] = {
		.name = "vde1",
		.set = 0x0198,
		.clr = 0x019c,
		.done = 0x141c,
		.en = 0x1410,
		.set_sta = 0x146c,
		.clr_sta = 0x1470,
		.setclr_bit = 2,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
};

static const struct scpsys_soc_data mt6897_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6897,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6897),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6897,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6897),
	.type = SCPSYS_MTCMOS_TYPE_DIRECT_CTL,
};

static const struct scpsys_soc_data mt6897_scpsys_hwv_data = {
	.hwv_domains_data = scpsys_hwv_domain_data_mt6897,
	.num_hwv_domains = ARRAY_SIZE(scpsys_hwv_domain_data_mt6897),
	.type = SCPSYS_MTCMOS_TYPE_HW_VOTER,
};

#endif /* __PMDOMAIN_MEDIATEK_MT6897_PM_DOMAINS_H */
