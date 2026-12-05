// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6877 (MD6297) integrated cellular modem CCCI core driver
 */

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/random.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/vmalloc.h>

#include "mtk_ccci.h"

static bool autostart = true;
module_param(autostart, bool, 0644);
MODULE_PARM_DESC(autostart, "Automatically start MD1 on probe (default: true)");

static bool lk_brom_sync = true;
module_param(lk_brom_sync, bool, 0644);
MODULE_PARM_DESC(lk_brom_sync, "Run initial LK BROM sync on first boot (set 0 on module reload)");

/* LK ccci_tag_mem v2 structures */
#define CCCI_TAG_NAME_LEN_V2		64
#define CCB_CACHE_MIN_SIZE		(2 * 1024 * 1024)

struct ccci_tag_v2 {
	char tag_name[CCCI_TAG_NAME_LEN_V2];
	u32 data_offset;
	u32 data_size;
	u32 next_tag_offset;
} __packed;

struct ccci_tag_md_info {
	u64 base_addr;
	u32 size;
	u8 md_id;
	u8 err_no;
	u8 md_type;
	u8 ver;
	u32 reserved[2];
} __packed;

struct ccci_tag_smem_layout {
	u64 base_addr;
	u32 ap_md1_smem_offset;
	u32 ap_md1_smem_size;
	u32 ap_md3_smem_offset;
	u32 ap_md3_smem_size;
	u32 md1_md3_smem_offset;
	u32 md1_md3_smem_size;
	u32 total_smem_size;
	u32 pad;
};

struct ccci_nc_smem_node {
	u32 ap_offset;
	u32 md_offset;
	u32 size;
	u32 id;
};

struct ccci_csmem_item {
	u64 buffer_addr;
	u32 md_offset;
	u32 buffer_size;
	u32 item_cnt;
	u32 pad;
};

/* MD6297 non-cacheable bank4 sub-regions (CCCI_USE_DFD_OFFSET_0 layout) */
struct ccci_smem_template {
	u32 id;
	u32 size;
	u32 flags;
};

static const struct ccci_smem_template md6297_nc_template[] = {
	{ SMEM_USER_RAW_DFD,		0,			0 },
	{ SMEM_USER_RAW_UDC_DATA,	0,			0 },
	{ SMEM_USER_MD_WIFI_PROXY,	0,			0 },
	{ SMEM_USER_RAW_AMMS_POS,	0,			SMF_NCLR_FIRST },
	{ SMEM_USER_RAW_MDCCCI_DBG,	2 * 1024,		0 },
	{ SMEM_USER_RAW_MDSS_DBG,	14 * 1024,		0 },
	{ SMEM_USER_RAW_RESERVED,	42 * 1024,		0 },
	{ SMEM_USER_RAW_RUNTIME_DATA,	4 * 1024,		0 },
	{ SMEM_USER_RAW_FORCE_ASSERT,	1 * 1024,		0 },
	{ SMEM_USER_LOW_POWER,		512,			0 },
	{ SMEM_USER_RAW_DBM,		512,			0 },
	{ SMEM_USER_CCISM_SCP,		32 * 1024,		0 },
	{ SMEM_USER_RAW_CCB_CTRL,	4 * 1024,		SMF_NCLR_FIRST },
	{ SMEM_USER_RAW_NETD,		8 * 1024,		0 },
	{ SMEM_USER_RAW_USB,		4 * 1024,		0 },
	{ SMEM_USER_RAW_AUDIO,		52 * 1024,		SMF_NCLR_FIRST },
	{ SMEM_USER_CCISM_MCU,		(720 + 1) * 1024,	0 },
	{ SMEM_USER_CCISM_MCU_EXP,	(120 + 1) * 1024,	0 },
};

static const struct ccci_smem_template md6297_c_template[] = {
	{ SMEM_USER_RAW_MD_CONSYS,	0, SMF_NCLR_FIRST },
	{ SMEM_USER_MD_NVRAM_CACHE,	0, 0 },
	{ SMEM_USER_CCB_DHL,		0, 0 },
	{ SMEM_USER_CCB_MD_MONITOR,	0, 0 },
	{ SMEM_USER_CCB_META,		0, 0 },
	{ SMEM_USER_RAW_DHL,		0, 0 },
	{ SMEM_USER_RAW_MDM,		0, 0 },
	{ SMEM_USER_RAW_UDC_DESCTAB,	0, 0 },
	{ SMEM_USER_RAW_USIP,		0, SMF_NCLR_FIRST },
};

static const char *md_state_name(enum ccci_md_state state)
{
	switch (state) {
	case MD_STATE_GATED:
		return "gated";
	case MD_STATE_BOOT_WAIT_HS1:
		return "boot_wait_hs1";
	case MD_STATE_BOOT_WAIT_HS2:
		return "boot_wait_hs2";
	case MD_STATE_READY:
		return "ready";
	case MD_STATE_EXCEPTION:
		return "exception";
	default:
		return "unknown";
	}
}

static void *mtk_ccci_map_wc(phys_addr_t phys, size_t size,
			     struct page ***pages_out)
{
	unsigned long nr_pages = PAGE_ALIGN(size) >> PAGE_SHIFT;
	struct page **pages;
	void *va;
	unsigned long i;

	if (!pfn_valid(__phys_to_pfn(phys))) {
		*pages_out = NULL;
		return (__force void *)ioremap_wc(phys, size);
	}

	pages = kvcalloc(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return NULL;

	for (i = 0; i < nr_pages; i++)
		pages[i] = phys_to_page(phys + (i << PAGE_SHIFT));

	va = vmap(pages, nr_pages, VM_MAP, pgprot_writecombine(PAGE_KERNEL));
	if (!va) {
		kvfree(pages);
		return NULL;
	}

	*pages_out = pages;
	return va;
}

static void mtk_ccci_unmap_wc(void *va, struct page **pages)
{
	if (!va)
		return;
	if (pages) {
		vunmap(va);
		kvfree(pages);
	} else {
		iounmap((void __iomem *)va);
	}
}

static int find_lk_tag(struct mtk_ccci *md, const char *name,
		       void *out_buf, size_t max_len)
{
	const u8 *base = md->tag_vir;
	u32 offset = 0;
	int iter;

	if (!base)
		return -ENODEV;

	for (iter = 0; iter < 64; iter++) {
		const struct ccci_tag_v2 *tag;
		size_t copy_len;

		if (offset + sizeof(*tag) > md->tag_size)
			break;
		tag = (const struct ccci_tag_v2 *)(base + offset);
		if (!tag->tag_name[0])
			break;

		if (!strncmp(tag->tag_name, name, CCCI_TAG_NAME_LEN_V2)) {
			if (tag->data_offset + tag->data_size > md->tag_size)
				return -EOVERFLOW;
			copy_len = min_t(size_t, max_len, tag->data_size);
			memcpy(out_buf, base + tag->data_offset, copy_len);
			return copy_len;
		}

		if (!tag->next_tag_offset || tag->next_tag_offset <= offset ||
		    tag->next_tag_offset >= md->tag_size)
			break;
		offset = tag->next_tag_offset;
	}

	return -ENOENT;
}

static void dump_lk_tags(struct mtk_ccci *md)
{
	const u8 *base = md->tag_vir;
	u32 offset = 0;
	int iter;

	for (iter = 0; iter < 64; iter++) {
		const struct ccci_tag_v2 *tag;
		char name[CCCI_TAG_NAME_LEN_V2 + 1];

		if (offset + sizeof(*tag) > md->tag_size)
			break;
		tag = (const struct ccci_tag_v2 *)(base + offset);
		if (!tag->tag_name[0])
			break;

		memcpy(name, tag->tag_name, CCCI_TAG_NAME_LEN_V2);
		name[CCCI_TAG_NAME_LEN_V2] = '\0';
		dev_dbg(md->dev, "LK tag[%d]: '%s' off=0x%x size=0x%x next=0x%x\n",
			iter, name, tag->data_offset, tag->data_size,
			tag->next_tag_offset);

		if (!tag->next_tag_offset || tag->next_tag_offset <= offset ||
		    tag->next_tag_offset >= md->tag_size)
			break;
		offset = tag->next_tag_offset;
	}
}

struct ccci_smem_region *mtk_ccci_get_smem(struct mtk_ccci *md,
					   enum ccci_smem_user_id id)
{
	int i;

	for (i = 0; i < md->num_nc_regions; i++) {
		if (md->nc_regions[i].id == id)
			return &md->nc_regions[i];
	}
	for (i = 0; i < md->num_c_regions; i++) {
		if (md->c_regions[i].id == id)
			return &md->c_regions[i];
	}
	return NULL;
}

static int mtk_ccci_parse_smem(struct mtk_ccci *md)
{
	struct ccci_tag_md_info md_inf[4];
	struct ccci_tag_smem_layout sl;
	struct ccci_nc_smem_node *nc_nodes = NULL;
	struct ccci_csmem_item csmem_info;
	struct ccci_csmem_item *csmem_items = NULL;
	u32 nc_ext_num = 0, cache_off = 0x8000000;
	u32 ccb_off = 0, ccb_size = 0;
	int ret, i, j;

	dump_lk_tags(md);

	/* 1. Bank0 (MD ROM + RAM) */
	memset(md_inf, 0, sizeof(md_inf));
	ret = find_lk_tag(md, "md_inf", md_inf, sizeof(md_inf));
	if (ret >= (int)sizeof(struct ccci_tag_md_info)) {
		int cnt = ret / sizeof(struct ccci_tag_md_info);

		for (i = 0; i < cnt; i++) {
			if (md_inf[i].md_id == 0) {
				md->bank0_ap_phy = md_inf[i].base_addr;
				md->bank0_size = md_inf[i].size;
				break;
			}
		}
	}
	if (!md->bank0_ap_phy) {
		md->bank0_ap_phy = 0xe0000000;
		md->bank0_size = 0x20000000;
	}

	/* 2. Non-cacheable SMEM */
	memset(&sl, 0, sizeof(sl));
	ret = find_lk_tag(md, "smem_layout", &sl, sizeof(sl));
	if (ret != sizeof(sl)) {
		dev_err(md->dev, "smem_layout tag missing (%d)\n", ret);
		return -EINVAL;
	}

	md->nc_ap_phy = sl.base_addr + sl.ap_md1_smem_offset;
	md->nc_size = sl.ap_md1_smem_size + sl.md1_md3_smem_size;
	md->nc_md_phy = 0x40000000 +
			(u32)(md->nc_ap_phy - round_down(md->nc_ap_phy, 0x02000000ULL));

	md->nc_ap_vir = mtk_ccci_map_wc(md->nc_ap_phy, md->nc_size, &md->nc_pages);
	if (!md->nc_ap_vir)
		return -ENOMEM;

	if (find_lk_tag(md, "nc_smem_info_ext_num", &nc_ext_num, sizeof(nc_ext_num)) ==
	    sizeof(nc_ext_num) && nc_ext_num > 0 && nc_ext_num <= 32) {
		nc_nodes = kcalloc(nc_ext_num, sizeof(*nc_nodes), GFP_KERNEL);
		if (nc_nodes &&
		    find_lk_tag(md, "nc_smem_info_ext", nc_nodes,
				nc_ext_num * sizeof(*nc_nodes)) !=
		    (int)(nc_ext_num * sizeof(*nc_nodes))) {
			kfree(nc_nodes);
			nc_nodes = NULL;
			nc_ext_num = 0;
		}
	}

	md->num_nc_regions = ARRAY_SIZE(md6297_nc_template);
	for (i = 0; i < md->num_nc_regions; i++) {
		struct ccci_smem_region *r = &md->nc_regions[i];

		r->id = md6297_nc_template[i].id;
		r->size = md6297_nc_template[i].size;
		r->flags = md6297_nc_template[i].flags;
		r->offset = 0;

		for (j = 0; j < (int)nc_ext_num; j++) {
			if (nc_nodes[j].id == r->id) {
				r->offset = nc_nodes[j].ap_offset;
				r->size = nc_nodes[j].size;
				break;
			}
		}

		if (i > 0 && r->offset == 0)
			r->offset = md->nc_regions[i - 1].offset +
				    md->nc_regions[i - 1].size;

		r->ap_phy = md->nc_ap_phy + r->offset;
		r->ap_vir = (u8 *)md->nc_ap_vir + r->offset;
		r->md_phy = md->nc_md_phy + r->offset;
	}
	kfree(nc_nodes);

	/* 3. Cacheable SMEM */
	if (find_lk_tag(md, "md1_smem_cahce_offset", &cache_off, sizeof(cache_off)) !=
	    sizeof(cache_off))
		cache_off = 0x8000000;
	md->c_cache_offset = cache_off;

	memset(&csmem_info, 0, sizeof(csmem_info));
	ret = find_lk_tag(md, "md1_bank4_cache_info", &csmem_info, sizeof(csmem_info));
	if (ret == sizeof(csmem_info) && csmem_info.buffer_addr && csmem_info.buffer_size) {
		md->c_ap_phy = csmem_info.buffer_addr;
		md->c_size = csmem_info.buffer_size;
		md->c_md_phy = 0x40000000 + cache_off +
			       (u32)(md->c_ap_phy - round_down(md->c_ap_phy, 0x00100000ULL));

		md->c_ap_vir = mtk_ccci_map_wc(md->c_ap_phy, md->c_size, &md->c_pages);
		if (!md->c_ap_vir)
			return -ENOMEM;

		if (csmem_info.item_cnt > 0 && csmem_info.item_cnt <= 32) {
			csmem_items = kcalloc(csmem_info.item_cnt, sizeof(*csmem_items),
					      GFP_KERNEL);
			if (csmem_items &&
			    find_lk_tag(md, "md1_bank4_cache_layout", csmem_items,
					csmem_info.item_cnt * sizeof(*csmem_items)) !=
			    (int)(csmem_info.item_cnt * sizeof(*csmem_items))) {
				kfree(csmem_items);
				csmem_items = NULL;
			}
		}

		for (j = 0; csmem_items && j < (int)csmem_info.item_cnt; j++) {
			if (csmem_items[j].item_cnt == SMEM_USER_CCB_START) {
				ccb_off = csmem_items[j].md_offset;
				ccb_size = csmem_items[j].buffer_size;
				break;
			}
		}

		md->num_c_regions = ARRAY_SIZE(md6297_c_template);
		for (i = 0; i < md->num_c_regions; i++) {
			struct ccci_smem_region *r = &md->c_regions[i];

			r->id = md6297_c_template[i].id;
			r->flags = md6297_c_template[i].flags;
			r->offset = 0;
			r->size = 0;

			switch (r->id) {
			case SMEM_USER_CCB_DHL:
				r->offset = ccb_off;
				r->size = (ccb_size > CCB_CACHE_MIN_SIZE) ?
					  CCB_CACHE_MIN_SIZE : 0;
				break;
			case SMEM_USER_CCB_MD_MONITOR:
			case SMEM_USER_CCB_META:
				r->offset = ccb_off;
				r->size = 0;
				break;
			case SMEM_USER_RAW_DHL:
			case SMEM_USER_RAW_MDM:
				r->offset = (ccb_size > CCB_CACHE_MIN_SIZE) ?
					    (ccb_off + CCB_CACHE_MIN_SIZE) : ccb_off;
				r->size = (ccb_size > CCB_CACHE_MIN_SIZE) ?
					  (ccb_size - CCB_CACHE_MIN_SIZE) : 0;
				break;
			default:
				for (j = 0; csmem_items && j < (int)csmem_info.item_cnt; j++) {
					if (csmem_items[j].item_cnt == r->id) {
						r->offset = csmem_items[j].md_offset;
						r->size = csmem_items[j].buffer_size;
						break;
					}
				}
				break;
			}

			r->ap_phy = md->c_ap_phy + r->offset;
			r->ap_vir = (u8 *)md->c_ap_vir + r->offset;
			r->md_phy = md->c_md_phy + r->offset;
		}
		kfree(csmem_items);
	}

	/* Default NR + LTE + WCDMA + GSM RAT bitmap (MD bit layout) */
	md->rat_bitmap = BIT(6) | BIT(5) | BIT(4) | BIT(3) | BIT(0);

	dev_info(md->dev,
		 "SMEM: bank0=%pa(0x%x) nc=%pa->0x%x(0x%x) c=%pa->0x%x(0x%x)\n",
		 &md->bank0_ap_phy, md->bank0_size,
		 &md->nc_ap_phy, md->nc_md_phy, md->nc_size,
		 &md->c_ap_phy, md->c_md_phy, md->c_size);
	for (i = 0; i < md->num_nc_regions; i++) {
		if (md->nc_regions[i].size)
			dev_dbg(md->dev, "  NC_SMEM id=%u ap=%pa md=0x%x size=0x%x\n",
				md->nc_regions[i].id, &md->nc_regions[i].ap_phy,
				md->nc_regions[i].md_phy, md->nc_regions[i].size);
	}
	for (i = 0; i < md->num_c_regions; i++) {
		if (md->c_regions[i].size)
			dev_dbg(md->dev, "  C_SMEM id=%u ap=%pa md=0x%x size=0x%x\n",
				md->c_regions[i].id, &md->c_regions[i].ap_phy,
				md->c_regions[i].md_phy, md->c_regions[i].size);
	}

	return 0;
}

static void mtk_ccci_clear_smem(struct mtk_ccci *md, bool first_boot)
{
	int i;

	if (!first_boot)
		return;

	for (i = 0; i < md->num_nc_regions; i++) {
		struct ccci_smem_region *r = &md->nc_regions[i];

		if (!(r->flags & SMF_NCLR_FIRST) && r->size && r->ap_vir)
			memset(r->ap_vir, 0, r->size);
	}

	for (i = 0; i < md->num_c_regions; i++) {
		struct ccci_smem_region *r = &md->c_regions[i];

		if (!(r->flags & SMF_NCLR_FIRST) && r->size && r->ap_vir)
			memset(r->ap_vir, 0, r->size);
	}
}

static void smc_flight_mode(struct mtk_ccci *md, bool flight)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, CCCI_SMC_MD_FLIGHT_MODE_SET,
		      flight ? 1 : 0, 0, 0, 0, 0, 0, &res);
	dev_info(md->dev, "SMC flight_mode(%d) -> a0=%lu\n", flight, res.a0);
}

static void smc_boot_status(struct mtk_ccci *md, const char *tag)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, CCCI_SMC_MD_POWER_CONFIG,
		      MD_BOOT_STATUS, 0, 0, 0, 0, 0, &res);
	dev_info(md->dev, "MD boot_status [%s]: ret=%lu stat0=0x%08lx stat1=0x%08lx\n",
		 tag, res.a0, res.a1, res.a2);
}

/* MD6297 exception overview header inside SMEM_USER_RAW_MDSS_DBG */
struct md_ex_assert_v5 {
	char filepath[256];
	u32 line_number;
	u32 para1;
	u32 para2;
	u32 para3;
	u32 lr;
} __packed;

struct md_ex_fatal_v5 {
	u32 code1;
	u32 code2;
	u32 code3;
	char offender[8];
	u8 is_cadefa_supported;
	u8 is_filename_supported;
	u8 error_section;
	u8 is_valid_dispatch_arg;
	u8 pad[4];
	u32 error_status;
	u32 error_sp;
	u32 error_pc;
	u32 error_lr;
	u32 error_address;
	u32 error_cause;
} __packed;

struct md_ex_maininfo_v5 {
	u16 ex_type;
	u8 e_type_format;
	u8 maincontent_type;
	u8 elm_status;
	u8 system_info1;
	u8 system_info2;
	u8 pad;
	union {
		struct md_ex_fatal_v5 fatalerr;
		struct md_ex_assert_v5 assert;
	} info;
} __packed;

struct md_ex_reason_v5 {
	char core_name[11];
	u8 is_offender;
} __packed;

struct md_ex_overview_v5 {
	u32 overview_verno;
	u32 core_num;
	struct md_ex_reason_v5 main_reason[12];
	struct md_ex_maininfo_v5 ex_info;
} __packed;

static void mtk_ccci_dump_exc_smem(struct mtk_ccci *md)
{
	struct ccci_smem_region *mdss = mtk_ccci_get_smem(md, SMEM_USER_RAW_MDSS_DBG);
	const struct md_ex_overview_v5 *ov;
	int i;

	if (!mdss || !mdss->ap_vir || mdss->size < sizeof(*ov))
		return;

	ov = mdss->ap_vir;
	dev_err(md->dev,
		"MDSS_DBG: ver=0x%x cores=%u ex_type=0x%x fmt=%u content=%u vpe=%u tc=%u\n",
		ov->overview_verno, ov->core_num,
		ov->ex_info.ex_type, ov->ex_info.e_type_format,
		ov->ex_info.maincontent_type,
		ov->ex_info.system_info1, ov->ex_info.system_info2);

	for (i = 0; i < 12; i++) {
		if (ov->main_reason[i].is_offender) {
			dev_err(md->dev, "MDSS_DBG offender core[%d]: %.11s\n",
				i, ov->main_reason[i].core_name);
		}
	}

	if (ov->ex_info.maincontent_type == 0) {
		char path[129];

		memcpy(path, ov->ex_info.info.assert.filepath, 128);
		path[128] = '\0';
		dev_err(md->dev,
			"MDSS_DBG ASSERT: file='%s' line=%u p1=0x%x p2=0x%x p3=0x%x lr=0x%x\n",
			path,
			ov->ex_info.info.assert.line_number,
			ov->ex_info.info.assert.para1,
			ov->ex_info.info.assert.para2,
			ov->ex_info.info.assert.para3,
			ov->ex_info.info.assert.lr);
	} else {
		const struct md_ex_fatal_v5 *f = &ov->ex_info.info.fatalerr;

		dev_err(md->dev,
			"MDSS_DBG FATAL: offender='%.8s' c1=0x%x c2=0x%x c3=0x%x pc=0x%x lr=0x%x addr=0x%x cause=0x%x\n",
			f->offender, f->code1, f->code2, f->code3,
			f->error_pc, f->error_lr, f->error_address, f->error_cause);
	}
}

void mtk_ccci_dump_status(struct mtk_ccci *md, const char *reason)
{
	dev_info(md->dev, "=== MD status dump (%s, state=%s) ===\n",
		 reason, md_state_name(md->state));
	smc_boot_status(md, reason);
	mtk_ccci_ccif_dump_regs(md);
	if (md->state == MD_STATE_EXCEPTION || !strcmp(reason, "sysfs"))
		mtk_ccci_dump_exc_smem(md);
}

/* Prepare runtime feature table in SMEM_USER_RAW_RUNTIME_DATA and send HS2 */
static void append_rt_feature(u8 **cursor, u8 *end,
			      const struct ccci_runtime_feature *feat,
			      const void *data)
{
	size_t need = sizeof(*feat) + (data ? feat->data_len : 0);

	if (*cursor + need > end)
		return;

	memcpy(*cursor, feat, sizeof(*feat));
	*cursor += sizeof(*feat);
	if (data && feat->data_len) {
		memcpy(*cursor, data, feat->data_len);
		*cursor += feat->data_len;
	}
}

static void set_ap_feature_mask(struct ccci_feature_support *ap)
{
	ap[RT_BOOT_INFO].support_mask			= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_EXCEPTION_SHARE_MEMORY].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_CCIF_SHARE_MEMORY].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_CCISM_SHARE_MEMORY_EXP].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MD_CONSYS_SHARE_MEMORY].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_CCB_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_DHL_RAW_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_LWA_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_DT_NETD_SHARE_MEMORY].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_DT_USB_SHARE_MEMORY].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_AUDIO_RAW_SHARE_MEMORY].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_HIF_DMA_REMAP].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MULTI_MD_MPU].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_RTC_32K_LESS].support_mask	= CCCI_FEATURE_OPTIONAL_SUPPORT;
	ap[RT_MISC_INFO_RANDOM_SEED_NUM].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_GPS_COCLOCK].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_SBP_ID].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_CCCI].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_CLIB_TIME].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MISC_INFO_C2K].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MD_IMAGE_START_MEMORY].support_mask	= CCCI_FEATURE_OPTIONAL_SUPPORT;
	ap[RT_EE_AFTER_EPOF].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_AP_CCMNI_MTU].support_mask		= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MD_USIP_SHARE_MEMORY].support_mask	= CCCI_FEATURE_OPTIONAL_SUPPORT;
	ap[RT_MD_MTEE_SHARE_MEMORY_ENABLE].support_mask	= CCCI_FEATURE_OPTIONAL_SUPPORT;
	ap[RT_MD_WIFI_PROXY_SHARE_MEMORY].support_mask	= CCCI_FEATURE_OPTIONAL_SUPPORT;
	ap[RT_NVRAM_CACHE_SHARE_MEMORY].support_mask	= CCCI_FEATURE_MUST_SUPPORT;
	ap[RT_MD_MEM_AP_VIEW_INF].support_mask		= CCCI_FEATURE_OPTIONAL_SUPPORT;

	/* Not present / disabled */
	ap[RT_SMART_LOGGING_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD1MD3_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_CCISM_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD_PHY_CAPTURE].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MD_POS_SHARE_MEMORY].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_UDC_RAW_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_SECURITY_SHARE_MEMORY].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MISC_INFO_CUSTOMER_VAL].support_mask	= CCCI_FEATURE_NOT_SUPPORT;
	ap[RT_MISC_INFO_C2K_MEID].support_mask		= CCCI_FEATURE_NOT_SUPPORT;
}

static void fill_shm_rt(struct mtk_ccci *md, enum ccci_smem_user_id id,
			struct ccci_runtime_feature *feat,
			struct ccci_runtime_share_memory *shm)
{
	struct ccci_smem_region *r = mtk_ccci_get_smem(md, id);

	feat->data_len = sizeof(*shm);
	shm->addr = r ? r->md_phy : 0;
	shm->size = r ? r->size : 0;
}

static void send_hs2_sram(struct mtk_ccci *md)
{
	struct ccci_smem_region *rt_reg = mtk_ccci_get_smem(md, SMEM_USER_RAW_RUNTIME_DATA);
	struct ccci_header up_hdr;
	size_t up_off = offsetof(struct ccif_sram_layout, up_header);
	size_t data_off = offsetof(struct ccif_sram_layout, ap_rt_data);
	const u32 *words;
	size_t i, payload_size;

	if (!rt_reg)
		return;

	memset(&up_hdr, 0, sizeof(up_hdr));
	up_hdr.channel = CCCI_CONTROL_TX;
	up_hdr.reserved = MD_INIT_CHK_ID;

	if (md->multi_md_mpu_support) {
		struct ap_query_md_feature_v2_1 ap_v2_1;

		memset(&ap_v2_1, 0, sizeof(ap_v2_1));
		ap_v2_1.head_pattern = AP_FEATURE_QUERY_PATTERN;
		ap_v2_1.share_memory_support = 2; /* MULTI_MD_MPU_SUPPORT */
		ap_v2_1.ap_runtime_data_addr = rt_reg->md_phy;
		ap_v2_1.ap_runtime_data_size = CCCI_SMEM_SIZE_RUNTIME_AP;
		ap_v2_1.md_runtime_data_addr = rt_reg->md_phy + CCCI_SMEM_SIZE_RUNTIME_AP;
		ap_v2_1.md_runtime_data_size = CCCI_SMEM_SIZE_RUNTIME_MD;
		ap_v2_1.noncached_mpu_start_addr = md->nc_md_phy;
		ap_v2_1.noncached_mpu_total_size = md->nc_size;
		ap_v2_1.cached_mpu_start_addr = md->c_md_phy;
		ap_v2_1.cached_mpu_total_size = md->c_size;
		ap_v2_1.feature_set[1].support_mask = 0;
		ap_v2_1.feature_set[1].version = 1;
		ap_v2_1.tail_pattern = AP_FEATURE_QUERY_PATTERN;

		payload_size = sizeof(ap_v2_1);
		up_hdr.data[1] = sizeof(up_hdr) + payload_size;

		words = (const u32 *)&up_hdr;
		for (i = 0; i < sizeof(up_hdr) / 4; i++)
			writel(words[i], md->ap_ccif_base + APCCIF_CHDATA + up_off + i * 4);

		words = (const u32 *)&ap_v2_1;
		for (i = 0; i < payload_size / 4; i++)
			writel(words[i], md->ap_ccif_base + APCCIF_CHDATA + data_off + i * 4);
	} else {
		struct ap_query_md_feature ap_v2;

		memset(&ap_v2, 0, sizeof(ap_v2));
		ap_v2.head_pattern = AP_FEATURE_QUERY_PATTERN;
		ap_v2.share_memory_support = 1; /* INTERNAL_MODEM */
		ap_v2.ap_runtime_data_addr = rt_reg->md_phy;
		ap_v2.ap_runtime_data_size = CCCI_SMEM_SIZE_RUNTIME_AP;
		ap_v2.md_runtime_data_addr = rt_reg->md_phy + CCCI_SMEM_SIZE_RUNTIME_AP;
		ap_v2.md_runtime_data_size = CCCI_SMEM_SIZE_RUNTIME_MD;
		ap_v2.set_md_mpu_start_addr = md->nc_md_phy;
		ap_v2.set_md_mpu_total_size = md->nc_size;
		ap_v2.feature_set[1].support_mask = 0;
		ap_v2.feature_set[1].version = 1;
		ap_v2.tail_pattern = AP_FEATURE_QUERY_PATTERN;

		payload_size = sizeof(ap_v2);
		up_hdr.data[1] = sizeof(up_hdr) + payload_size;

		words = (const u32 *)&up_hdr;
		for (i = 0; i < sizeof(up_hdr) / 4; i++)
			writel(words[i], md->ap_ccif_base + APCCIF_CHDATA + up_off + i * 4);

		words = (const u32 *)&ap_v2;
		for (i = 0; i < payload_size / 4; i++)
			writel(words[i], md->ap_ccif_base + APCCIF_CHDATA + data_off + i * 4);
	}

	wmb();
	mtk_ccci_ccif_send_ch(md, H2D_SRAM);
	dev_info(md->dev, "HS2 sent via H2D_SRAM (multi_mpu=%d rt_md_phy=0x%x)\n",
		 md->multi_md_mpu_support, rt_reg->md_phy);
}

void mtk_ccci_handle_hs1(struct mtk_ccci *md, const struct ccci_header *hdr,
			 const struct md_query_ap_feature *md_feat)
{
	struct ccci_smem_region *rt_reg = mtk_ccci_get_smem(md, SMEM_USER_RAW_RUNTIME_DATA);
	struct ccci_feature_support ap_feat[CCCI_FEATURE_COUNT];
	u8 *cursor, *end;
	int i;

	if (md_feat->head_pattern != MD_FEATURE_QUERY_PATTERN ||
	    md_feat->tail_pattern != MD_FEATURE_QUERY_PATTERN) {
		dev_err(md->dev, "HS1 bad feature query pattern 0x%x / 0x%x\n",
			md_feat->head_pattern, md_feat->tail_pattern);
		return;
	}

	if (!rt_reg || !rt_reg->ap_vir)
		return;

	smc_boot_status(md, "HS1");
	md->state = MD_STATE_BOOT_WAIT_HS2;
	md->multi_md_mpu_support = false;

	memset(ap_feat, 0, sizeof(ap_feat));
	set_ap_feature_mask(ap_feat);

	memset(rt_reg->ap_vir, 0, CCCI_SMEM_SIZE_RUNTIME_AP);
	cursor = rt_reg->ap_vir;
	end = cursor + CCCI_SMEM_SIZE_RUNTIME_AP;

	for (i = 0; i < CCCI_FEATURE_COUNT; i++) {
		struct ccci_runtime_feature rf;
		struct ccci_runtime_share_memory shm;
		struct ccci_misc_info_element misc;
		struct ccci_feature_support mf = md_feat->feature_set[i];

		memset(&rf, 0, sizeof(rf));
		memset(&shm, 0, sizeof(shm));
		memset(&misc, 0, sizeof(misc));
		rf.feature_id = i;

		if (mf.support_mask != CCCI_FEATURE_NOT_EXIST)
			dev_dbg(md->dev, "HS1 feat[%d]: md_mask=%u md_ver=%u ap_mask=%u\n",
				i, mf.support_mask, mf.version, ap_feat[i].support_mask);

		if (mf.support_mask == CCCI_FEATURE_MUST_SUPPORT &&
		    ap_feat[i].support_mask < CCCI_FEATURE_MUST_SUPPORT) {
			dev_err(md->dev, "HS1 MD requires unsupported feature %d!\n", i);
			return;
		}

		if (mf.support_mask == CCCI_FEATURE_NOT_EXIST ||
		    mf.support_mask == CCCI_FEATURE_MUST_SUPPORT) {
			rf.support_info = mf;
		} else if (mf.support_mask == CCCI_FEATURE_OPTIONAL_SUPPORT) {
			if (mf.version == ap_feat[i].version &&
			    ap_feat[i].support_mask >= CCCI_FEATURE_MUST_SUPPORT) {
				rf.support_info.support_mask = CCCI_FEATURE_MUST_SUPPORT;
				rf.support_info.version = ap_feat[i].version;
			} else {
				rf.support_info.support_mask = CCCI_FEATURE_NOT_SUPPORT;
				rf.support_info.version = ap_feat[i].version;
			}
		} else if (mf.support_mask == CCCI_FEATURE_SUPPORT_BACKWARD_COMPAT) {
			if (mf.version >= ap_feat[i].version &&
			    ap_feat[i].support_mask >= CCCI_FEATURE_MUST_SUPPORT) {
				rf.support_info.support_mask = CCCI_FEATURE_MUST_SUPPORT;
				rf.support_info.version = ap_feat[i].version;
			} else {
				rf.support_info.support_mask = CCCI_FEATURE_NOT_SUPPORT;
				rf.support_info.version = ap_feat[i].version;
			}
		}

		if (rf.support_info.support_mask != CCCI_FEATURE_MUST_SUPPORT) {
			rf.data_len = 0;
			append_rt_feature(&cursor, end, &rf, NULL);
			continue;
		}

		switch (i) {
		case RT_BOOT_INFO: {
			struct ccci_runtime_boot_info bi = {
				.boot_channel = CCCI_CONTROL_RX,
				.booting_start_id = NORMAL_BOOT_ID,
				.boot_attributes = 0,
				.boot_ready_id = 0,
			};

			rf.data_len = sizeof(bi);
			append_rt_feature(&cursor, end, &rf, &bi);
			break;
		}
		case RT_EXCEPTION_SHARE_MEMORY: {
			struct ccci_smem_region *r = mtk_ccci_get_smem(md, SMEM_USER_RAW_MDCCCI_DBG);

			rf.data_len = sizeof(shm);
			shm.addr = r ? r->md_phy : 0;
			shm.size = CCCI_EE_SMEM_TOTAL_SIZE;
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		}
		case RT_CCIF_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_CCISM_MCU, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_CCISM_SHARE_MEMORY_EXP:
			fill_shm_rt(md, SMEM_USER_CCISM_MCU_EXP, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_CCB_SHARE_MEMORY: {
			struct ccci_smem_region *ctrl = mtk_ccci_get_smem(md, SMEM_USER_RAW_CCB_CTRL);
			struct ccci_smem_region *dhl = mtk_ccci_get_smem(md, SMEM_USER_CCB_DHL);

			rf.data_len = sizeof(misc);
			if (ctrl) {
				misc.feature[0] = ctrl->md_phy;
				misc.feature[1] = ctrl->size;
			}
			if (dhl) {
				misc.feature[2] = dhl->md_phy;
				misc.feature[3] = dhl->size;
			}
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		}
		case RT_DHL_RAW_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_RAW_DHL, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_LWA_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_RAW_LWA, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_MULTI_MD_MPU:
			md->multi_md_mpu_support = true;
			rf.data_len = 0;
			append_rt_feature(&cursor, end, &rf, NULL);
			break;
		case RT_DT_NETD_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_RAW_NETD, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_DT_USB_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_RAW_USB, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_AUDIO_RAW_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_RAW_AUDIO, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_MD_CONSYS_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_RAW_MD_CONSYS, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_MD_USIP_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_RAW_USIP, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_MD_WIFI_PROXY_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_MD_WIFI_PROXY, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_NVRAM_CACHE_SHARE_MEMORY:
			fill_shm_rt(md, SMEM_USER_MD_NVRAM_CACHE, &rf, &shm);
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_MD_IMAGE_START_MEMORY:
			rf.data_len = sizeof(shm);
			shm.addr = (u32)md->bank0_ap_phy;
			shm.size = md->bank0_size;
			append_rt_feature(&cursor, end, &rf, &shm);
			break;
		case RT_MISC_INFO_HIF_DMA_REMAP:
		case RT_MISC_INFO_RTC_32K_LESS:
		case RT_MISC_INFO_GPS_COCLOCK:
		case RT_MISC_INFO_C2K:
		case RT_EE_AFTER_EPOF:
			rf.data_len = sizeof(misc);
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		case RT_MISC_INFO_RANDOM_SEED_NUM:
			rf.data_len = sizeof(misc);
			get_random_bytes(&misc.feature[0], sizeof(u32));
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		case RT_MISC_INFO_SBP_ID:
			rf.data_len = sizeof(misc);
			misc.feature[0] = 0;
			misc.feature[1] = md->rat_bitmap;
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		case RT_MISC_INFO_CCCI:
			rf.data_len = sizeof(misc);
			/* bit0: seq check, bit1: polling status */
			misc.feature[0] = BIT(0) | BIT(1);
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		case RT_MISC_INFO_CLIB_TIME: {
			struct timespec64 ts;

			ktime_get_real_ts64(&ts);
			rf.data_len = sizeof(misc);
			misc.feature[0] = lower_32_bits(ts.tv_sec);
			misc.feature[1] = upper_32_bits(ts.tv_sec);
			misc.feature[2] = 0;
			misc.feature[3] = 0;
			append_rt_feature(&cursor, end, &rf, &misc);
			break;
		}
		case RT_AP_CCMNI_MTU: {
			u32 mtu = CCCI_NET_RX_BUF - sizeof(struct ccci_header);

			rf.data_len = sizeof(mtu);
			append_rt_feature(&cursor, end, &rf, &mtu);
			break;
		}
		case RT_MD_MTEE_SHARE_MEMORY_ENABLE: {
			u32 mtee = 0;

			rf.data_len = sizeof(mtee);
			append_rt_feature(&cursor, end, &rf, &mtee);
			break;
		}
		case RT_MD_MEM_AP_VIEW_INF: {
			struct ccci_runtime_md_mem_ap_addr tbl[3] = {
				{
					.md_view_phy = 0x0,
					.size = md->bank0_size,
					.ap_view_phy_lo32 = lower_32_bits(md->bank0_ap_phy),
					.ap_view_phy_hi32 = upper_32_bits(md->bank0_ap_phy),
				},
				{
					.md_view_phy = 0x40000000,
					.size = md->nc_size,
					.ap_view_phy_lo32 = lower_32_bits(md->nc_ap_phy),
					.ap_view_phy_hi32 = upper_32_bits(md->nc_ap_phy),
				},
				{
					.md_view_phy = 0x40000000 + md->c_cache_offset,
					.size = md->c_size,
					.ap_view_phy_lo32 = lower_32_bits(md->c_ap_phy),
					.ap_view_phy_hi32 = upper_32_bits(md->c_ap_phy),
				},
			};

			rf.data_len = sizeof(tbl);
			append_rt_feature(&cursor, end, &rf, tbl);
			break;
		}
		default:
			rf.data_len = 0;
			append_rt_feature(&cursor, end, &rf, NULL);
			break;
		}
	}

	wmb();
	dev_info(md->dev, "HS1 runtime data prepared (%td bytes)\n",
		 cursor - (u8 *)rt_reg->ap_vir);

	complete(&md->hs1_done);
	send_hs2_sram(md);
}

static void handle_control_msg(struct mtk_ccci *md, const struct ccci_header *hdr)
{
	dev_info(md->dev, "CTRL RX: data[0]=0x%08x data[1]=0x%08x resv=0x%08x\n",
		 hdr->data[0], hdr->data[1], hdr->reserved);

	switch (hdr->data[1]) {
	case MD_INIT_START_BOOT:
		if (hdr->reserved != MD_INIT_CHK_ID) {
			md->state = MD_STATE_READY;
			dev_info(md->dev, "MD1 HANDSHAKE COMPLETE -> READY!\n");
			smc_boot_status(md, "READY");
			complete(&md->hs2_done);
		}
		break;
	case MD_EX:
	case MD_EX_REC_OK:
	case MD_EX_PASS:
	case CCCI_DRV_VER_ERROR:
		dev_err(md->dev, "MD exception message 0x%x (resv=0x%x)\n",
			hdr->data[1], hdr->reserved);
		md->state = MD_STATE_EXCEPTION;
		mtk_ccci_dump_status(md, "ctrl_ex");
		break;
	default:
		break;
	}
}

static void handle_system_msg(struct mtk_ccci *md, const struct ccci_header *hdr)
{
	struct ccci_header resp = {
		.data = { 0, 0 },
		.channel = CCCI_SYSTEM_TX,
		.reserved = 0,
	};

	dev_info(md->dev, "SYS RX: msg=0x%08x resv=0x%08x\n",
		 hdr->data[1], hdr->reserved);

	switch (hdr->data[1]) {
	case TEST_MSG_ID_MD2AP:
		resp.data[1] = TEST_MSG_ID_AP2MD;
		resp.reserved = hdr->reserved;
		mtk_ccci_ccif_send_pkt(md, 0, &resp, NULL, 0);
		break;
	case TEST_MSG_ID_L1CORE_MD2AP:
		resp.data[1] = TEST_MSG_ID_L1CORE_AP2MD;
		resp.reserved = hdr->reserved;
		mtk_ccci_ccif_send_pkt(md, 0, &resp, NULL, 0);
		break;
	case MD_GET_BATTERY_INFO:
		resp.data[1] = MD_GET_BATTERY_INFO;
		resp.reserved = 4000; /* nominal 4000 mV */
		mtk_ccci_ccif_send_pkt(md, 0, &resp, NULL, 0);
		break;
	default:
		break;
	}
}

void mtk_ccci_handle_rx_packet(struct mtk_ccci *md, u8 qno, struct sk_buff *skb)
{
	struct ccci_header *hdr;

	if (skb->len < sizeof(*hdr)) {
		kfree_skb(skb);
		return;
	}

	hdr = (struct ccci_header *)skb->data;

	switch (hdr->channel) {
	case CCCI_CONTROL_RX:
		handle_control_msg(md, hdr);
		kfree_skb(skb);
		return;
	case CCCI_SYSTEM_RX:
		handle_system_msg(md, hdr);
		kfree_skb(skb);
		return;
	case CCCI_STATUS_RX:
		dev_dbg(md->dev, "STATUS RX: seq=%u resv=0x%x\n",
			hdr->seq_num, hdr->reserved);
		kfree_skb(skb);
		return;
	case CCCI_RPC_RX:
		if (mtk_ccci_rpc_handle(md, skb)) {
			kfree_skb(skb);
			return;
		}
		break;
	case CCCI_FS_RX:
		if (skb->len >= sizeof(*hdr) + 8) {
			const u32 *fs = (const u32 *)(skb->data + sizeof(*hdr));

			dev_dbg(md->dev,
				"FS RX: q=%u len=%u op=0x%08x para=%u resv=0x%x\n",
				qno, skb->len, fs[0], fs[1], hdr->reserved);
		}
		break;
	default:
		break;
	}

	if (mtk_ccci_char_deliver(md, hdr->channel, skb))
		return;

	dev_dbg(md->dev,
		"Q%u unhandled RX ch=%u len=%u d0=0x%x d1=0x%x resv=0x%x\n",
		qno, hdr->channel, skb->len,
		hdr->data[0], hdr->data[1], hdr->reserved);
	kfree_skb(skb);
}

static irqreturn_t mtk_ccci_wdt_irq(int irq, void *data)
{
	struct mtk_ccci *md = data;

	dev_err(md->dev, "MD1 WDT interrupt fired!\n");
	queue_work(md->wq, &md->wdt_work);
	return IRQ_HANDLED;
}

static void mtk_ccci_wdt_work(struct work_struct *work)
{
	struct mtk_ccci *md = container_of(work, struct mtk_ccci, wdt_work);

	md->state = MD_STATE_EXCEPTION;
	mtk_ccci_dump_status(md, "md_wdt");
}

static void mtk_ccci_power_off_md(struct mtk_ccci *md)
{
	if (md->md_powered) {
		pm_runtime_put_sync(md->dev);
		md->md_powered = false;
	}
	smc_flight_mode(md, true);
	regmap_update_bits(md->topckgen, 0x0, BIT(8) | BIT(9), BIT(8) | BIT(9));
}

static int mtk_ccci_power_on_md(struct mtk_ccci *md)
{
	int ret;

	/* topckgen CLK_MODE: clear MD1 clock gate bits 8 and 9 */
	regmap_update_bits(md->topckgen, 0x0, BIT(8) | BIT(9), 0);

	/* SPM srclken_o1 enable for MT6877 (bit 15 at +0x8) */
	regmap_write(md->spm, 0x0, 0x0B160001);
	regmap_update_bits(md->spm, 0x8, BIT(15), BIT(15));

	smc_flight_mode(md, false);

	ret = pm_runtime_resume_and_get(md->dev);
	if (ret < 0) {
		dev_err(md->dev, "failed to power on MD1 domain: %d\n", ret);
		return ret;
	}
	md->md_powered = true;
	return 0;
}

static int mtk_ccci_stop_locked(struct mtk_ccci *md)
{
	if (md->state == MD_STATE_GATED && !md->md_powered)
		return 0;

	disable_irq(md->wdt_irq);
	mtk_ccci_ccif_disable_irqs(md);
	mtk_ccci_dpmaif_stop(md);
	mtk_ccci_char_flush_fs(md);
	mtk_ccci_power_off_md(md);

	if (md->clks_enabled) {
		clk_bulk_disable_unprepare(md->num_clks, md->clks);
		md->clks_enabled = false;
	}

	md->state = MD_STATE_GATED;
	dev_info(md->dev, "MD1 stopped\n");
	return 0;
}

static int mtk_ccci_start_locked(struct mtk_ccci *md)
{
	struct arm_smccc_res res;
	int ret, timeout;

	if (md->state != MD_STATE_GATED)
		return 0;

	if (md->first_boot) {
		if (lk_brom_sync) {
			/*
			 * LK powered on MD1 and started MD1 BROM before Linux booted.
			 * Sync genpd ON, poll BROM completion, then power-cycle MD1 off.
			 */
			ret = pm_runtime_resume_and_get(md->dev);
			if (ret < 0) {
				dev_err(md->dev, "initial MD1 genpd sync failed: %d\n", ret);
				return ret;
			}
			md->md_powered = true;

			ret = -ETIMEDOUT;
			for (timeout = 0; timeout < 100; timeout++) {
				arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL,
					      CCCI_SMC_MD_POWER_CONFIG, MD_CHECK_DONE,
					      0, 0, 0, 0, 0, &res);
				if (res.a0 == 0) {
					dev_info(md->dev, "MD1 LK BROM check passed\n");
					ret = 0;
					break;
				}
				msleep(20);
			}

			arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL,
				      CCCI_SMC_MD_POWER_CONFIG, MD_CHECK_FLAG,
				      0, 0, 0, 0, 0, &res);
			dev_info(md->dev, "MD1 BROM flags: %lu %lu %lu %lu\n",
				 res.a0, res.a1, res.a2, res.a3);
			smc_boot_status(md, "BROM");

			mtk_ccci_power_off_md(md);
			if (ret) {
				dev_err(md->dev, "MD1 BROM check timed out\n");
				return ret;
			}
		}

		mtk_ccci_clear_smem(md, true);
		ret = mtk_ccci_ccif_ringbuf_init(md);
		if (ret)
			return ret;
		md->first_boot = false;
	}

	if (!md->clks_enabled) {
		ret = clk_bulk_prepare_enable(md->num_clks, md->clks);
		if (ret) {
			dev_err(md->dev, "failed to enable CCIF/DPMAIF clocks: %d\n", ret);
			return ret;
		}
		md->clks_enabled = true;
	}

	mtk_ccci_ccif_reset_queues(md);
	mtk_ccci_ccif_reset_hw(md);

	ret = mtk_ccci_power_on_md(md);
	if (ret) {
		clk_bulk_disable_unprepare(md->num_clks, md->clks);
		md->clks_enabled = false;
		return ret;
	}

	reinit_completion(&md->hs1_done);
	reinit_completion(&md->hs2_done);
	md->state = MD_STATE_BOOT_WAIT_HS1;

	ret = mtk_ccci_dpmaif_start(md);
	if (ret)
		dev_warn(md->dev, "DPMAIF start failed (%d), continuing without data plane\n",
			 ret);

	/* Release MD1 from reset via TF-A SMC */
	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, CCCI_SMC_MD_POWER_CONFIG,
		      MD_KERNEL_BOOT_UP, 0, 0, 0, 0, 0, &res);
	dev_info(md->dev, "MD1 released: ret=%lu stat0=0x%08lx stat1=0x%08lx\n",
		 res.a0, res.a1, res.a2);

	enable_irq(md->wdt_irq);
	mtk_ccci_ccif_enable_irqs(md);

	if (!wait_for_completion_timeout(&md->hs1_done, msecs_to_jiffies(10000))) {
		dev_err(md->dev, "MD1 HS1 timeout (10s)\n");
		mtk_ccci_dump_status(md, "hs1_timeout");
		return -ETIMEDOUT;
	}

	if (!wait_for_completion_timeout(&md->hs2_done, msecs_to_jiffies(5000))) {
		dev_info(md->dev,
			 "MD1 HS1+HS2 sent; waiting asynchronously for READY (state=%s)\n",
			 md_state_name(md->state));
	}

	return 0;
}

static void mtk_ccci_start_work(struct work_struct *work)
{
	struct mtk_ccci *md = container_of(work, struct mtk_ccci, start_work);

	mutex_lock(&md->state_lock);
	mtk_ccci_start_locked(md);
	mutex_unlock(&md->state_lock);
}

/* Sysfs interface */
static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct mtk_ccci *md = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", md_state_name(md->state));
}
static DEVICE_ATTR_RO(state);

static ssize_t boot_status_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_KERNEL_CCCI_CONTROL, CCCI_SMC_MD_POWER_CONFIG,
		      MD_BOOT_STATUS, 0, 0, 0, 0, 0, &res);
	return sysfs_emit(buf, "ret=%lu stat0=0x%08lx stat1=0x%08lx\n",
			  res.a0, res.a1, res.a2);
}
static DEVICE_ATTR_RO(boot_status);

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct mtk_ccci *md = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&md->state_lock);
	if (sysfs_streq(buf, "start")) {
		ret = mtk_ccci_start_locked(md);
	} else if (sysfs_streq(buf, "stop")) {
		ret = mtk_ccci_stop_locked(md);
	} else if (sysfs_streq(buf, "reset")) {
		mtk_ccci_stop_locked(md);
		msleep(100);
		ret = mtk_ccci_start_locked(md);
	} else if (sysfs_streq(buf, "dump")) {
		mtk_ccci_dump_status(md, "sysfs");
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&md->state_lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(control);

static struct attribute *mtk_ccci_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_boot_status.attr,
	&dev_attr_control.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mtk_ccci);

static int mtk_ccci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *rmem_np;
	struct reserved_mem *rmem;
	struct mtk_ccci *md;
	int ret;

	dev_dbg(dev, "mtk_ccci_probe enter (lk_brom_sync=%d)\n", lk_brom_sync);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(40));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 40-bit DMA mask\n");

	md = devm_kzalloc(dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;

	md->dev = dev;
	md->first_boot = true;
	md->state = MD_STATE_GATED;
	mutex_init(&md->state_lock);
	init_completion(&md->hs1_done);
	init_completion(&md->hs2_done);
	INIT_WORK(&md->start_work, mtk_ccci_start_work);
	INIT_WORK(&md->wdt_work, mtk_ccci_wdt_work);
	platform_set_drvdata(pdev, md);

	md->ap_ccif_base = devm_platform_ioremap_resource_byname(pdev, "ap_ccif0");
	if (IS_ERR(md->ap_ccif_base))
		return PTR_ERR(md->ap_ccif_base);

	md->md_ccif_base = devm_platform_ioremap_resource_byname(pdev, "md_ccif0");
	if (IS_ERR(md->md_ccif_base))
		return PTR_ERR(md->md_ccif_base);

	md->topckgen = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,topckgen");
	if (IS_ERR(md->topckgen))
		return dev_err_probe(dev, PTR_ERR(md->topckgen), "missing topckgen\n");

	md->infracfg_ao = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,infracfg");
	if (IS_ERR(md->infracfg_ao))
		return dev_err_probe(dev, PTR_ERR(md->infracfg_ao), "missing infracfg\n");

	md->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(md->spm))
		return dev_err_probe(dev, PTR_ERR(md->spm), "missing spm\n");

	md->wdt_irq = platform_get_irq_byname(pdev, "md_wdt");
	if (md->wdt_irq < 0)
		return md->wdt_irq;

	md->ccif_irq0 = platform_get_irq_byname(pdev, "ccif0_irq0");
	if (md->ccif_irq0 < 0)
		return md->ccif_irq0;

	md->ccif_irq1 = platform_get_irq_byname(pdev, "ccif0_irq1");
	if (md->ccif_irq1 < 0)
		return md->ccif_irq1;

	md->num_clks = devm_clk_bulk_get_all(dev, &md->clks);
	if (md->num_clks < 0)
		return dev_err_probe(dev, md->num_clks, "failed to get clocks\n");

	rmem_np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!rmem_np)
		return dev_err_probe(dev, -EINVAL, "missing ccci_tag_mem memory-region\n");

	rmem = of_reserved_mem_lookup(rmem_np);
	of_node_put(rmem_np);
	if (!rmem)
		return dev_err_probe(dev, -ENODEV, "ccci_tag_mem lookup failed\n");

	md->tag_phy = rmem->base;
	md->tag_size = rmem->size;
	md->tag_vir = memremap(md->tag_phy, md->tag_size, MEMREMAP_WB);
	if (!md->tag_vir)
		return -ENOMEM;

	ret = mtk_ccci_parse_smem(md);
	if (ret)
		goto err_unmap;

	ret = mtk_ccci_ccif_init(md);
	if (ret)
		goto err_unmap;

	irq_set_status_flags(md->wdt_irq, IRQ_NOAUTOEN);
	ret = devm_request_irq(dev, md->wdt_irq, mtk_ccci_wdt_irq, 0, "md1-wdt", md);
	if (ret)
		goto err_ccif;

	ret = mtk_ccci_char_init(md);
	if (ret)
		goto err_ccif;

	ret = mtk_ccci_dpmaif_init(md);
	if (ret)
		goto err_char;

	pm_runtime_enable(dev);

	if (autostart)
		queue_work(md->wq, &md->start_work);

	dev_info(dev, "MT6877 CCCI modem driver probed (autostart=%d)\n", autostart);
	return 0;

err_char:
	mtk_ccci_char_fini(md);
err_ccif:
	mtk_ccci_ccif_fini(md);
err_unmap:
	mtk_ccci_unmap_wc(md->c_ap_vir, md->c_pages);
	mtk_ccci_unmap_wc(md->nc_ap_vir, md->nc_pages);
	memunmap(md->tag_vir);
	return ret;
}

static void mtk_ccci_remove(struct platform_device *pdev)
{
	struct mtk_ccci *md = platform_get_drvdata(pdev);

	cancel_work_sync(&md->start_work);
	cancel_work_sync(&md->exc_work);
	cancel_work_sync(&md->wdt_work);

	mutex_lock(&md->state_lock);
	mtk_ccci_stop_locked(md);
	/*
	 * Leave flight_mode=0 and topckgen MD1 clock gate clear so that
	 * platform_probe()'s dev_pm_domain_attach() can power on the MD1
	 * genpd if the module is reloaded without a reboot.
	 */
	regmap_update_bits(md->topckgen, 0x0, BIT(8) | BIT(9), 0);
	smc_flight_mode(md, false);
	mutex_unlock(&md->state_lock);

	pm_runtime_disable(&pdev->dev);
	mtk_ccci_dpmaif_fini(md);
	mtk_ccci_char_fini(md);
	mtk_ccci_ccif_fini(md);
	mtk_ccci_unmap_wc(md->c_ap_vir, md->c_pages);
	mtk_ccci_unmap_wc(md->nc_ap_vir, md->nc_pages);
	memunmap(md->tag_vir);
}

static const struct of_device_id mtk_ccci_of_match[] = {
	{ .compatible = "mediatek,mt6877-ccci" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_ccci_of_match);

static struct platform_driver mtk_ccci_driver = {
	.probe = mtk_ccci_probe,
	.remove = mtk_ccci_remove,
	.driver = {
		.name = "mtk-ccci",
		.of_match_table = mtk_ccci_of_match,
		.dev_groups = mtk_ccci_groups,
	},
};
module_platform_driver(mtk_ccci_driver);

MODULE_DESCRIPTION("MediaTek MT6877 integrated modem CCCI driver");
MODULE_LICENSE("GPL");
