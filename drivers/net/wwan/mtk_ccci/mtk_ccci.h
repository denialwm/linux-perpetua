/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6877 (MD6297) integrated cellular modem CCCI driver
 */

#ifndef __MTK_CCCI_H__
#define __MTK_CCCI_H__

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* TF-A SMC interface */
#define MTK_SIP_KERNEL_CCCI_CONTROL	0xC2000505
#define CCCI_SMC_MD_POWER_CONFIG	6
#define CCCI_SMC_MD_FLIGHT_MODE_SET	7

#define MD_KERNEL_BOOT_UP		0
#define MD_CHECK_FLAG			2
#define MD_CHECK_DONE			3
#define MD_BOOT_STATUS			4

/* CCIF0 registers */
#define APCCIF_CON			0x00
#define APCCIF_BUSY			0x04
#define APCCIF_START			0x08
#define APCCIF_TCHNUM			0x0c
#define APCCIF_RCHNUM			0x10
#define APCCIF_ACK			0x14
#define APCCIF_CHDATA			0x100
#define APCCIF_SRAM_SIZE		512

/* INFRACFG_AO CCIF0/1 reset registers */
#define INFRA_CCIF_RST_SET		0x150
#define INFRA_CCIF_RST_CLR		0x154
#define INFRA_CCIF0_RST_BIT		BIT(8)
#define INFRA_CCIF1_RST_BIT		BIT(7)

/* MD6297 CCIF hardware channels (24 total: 0..15 IRQ0, 16..23 IRQ1) */
#define CCIF_CH_NUM			24
#define CCIF_QUEUE_NUM			16
#define CCIF_RINGQ_BASE			0
#define CCIF_RINGQ_SRAM			15
#define CCIF_RINGQ_EXP_BASE		15
#define CCIF_CCB_WAKEUP_CH		7

#define H2D_SRAM			CCIF_RINGQ_SRAM
#define D2H_SRAM			CCIF_RINGQ_SRAM
#define D2H_EXCEPTION_INIT		(CCIF_RINGQ_EXP_BASE + 1)
#define D2H_EXCEPTION_INIT_DONE		(CCIF_RINGQ_EXP_BASE + 2)
#define D2H_EXCEPTION_CLEARQ_DONE	(CCIF_RINGQ_EXP_BASE + 3)
#define D2H_EXCEPTION_ALLQ_RESET	(CCIF_RINGQ_EXP_BASE + 4)
#define AP_MD_PEER_WAKEUP		(CCIF_RINGQ_EXP_BASE + 5)
#define AP_MD_SEQ_ERROR			(CCIF_RINGQ_EXP_BASE + 6)

#define H2D_EXCEPTION_ACK		(CCIF_RINGQ_EXP_BASE + 1)
#define H2D_FORCE_MD_ASSERT		(CCIF_RINGQ_EXP_BASE + 3)

/* Ringbuffer framing */
#define CCCI_RBF_HEADER			0xEE0000EE
#define CCCI_RBF_FOOTER			0xFF0000FF
#define CCIF_PKG_HEADER			0xAABBAABB
#define CCIF_PKG_FOOTER			0xCCDDEEFF
#define CCIF_HEADER_LEN			8
#define CCIF_FOOTER_LEN			8

/* CCCI protocol constants */
#define CCCI_MTU			(3584 - 128)
#define CCCI_NET_RX_BUF			3584
#define CCCI_EE_SMEM_TOTAL_SIZE		(64 * 1024)
#define CCCI_SMEM_SIZE_RUNTIME_AP	0x800
#define CCCI_SMEM_SIZE_RUNTIME_MD	0x800
#define CCCI_MAX_CH_NUM			256

#define MD_INIT_START_BOOT		0x0
#define MD_EX				0x4
#define CCCI_DRV_VER_ERROR		0x5
#define MD_EX_REC_OK			0x6
#define MD_EX_PASS			0x8
#define MD_INIT_CHK_ID			0x5555FFFF
#define NORMAL_BOOT_ID			0

/* System messages */
#define MD_GET_BATTERY_INFO		0x105
#define MD_SIM_TYPE			0x107
#define TEST_MSG_ID_MD2AP		0x114
#define TEST_MSG_ID_AP2MD		0x115
#define TEST_MSG_ID_L1CORE_MD2AP	0x116
#define TEST_MSG_ID_L1CORE_AP2MD	0x117

/* Logical CCCI channels */
enum ccci_ch {
	CCCI_CONTROL_RX		= 0,
	CCCI_CONTROL_TX		= 1,
	CCCI_SYSTEM_RX		= 2,
	CCCI_SYSTEM_TX		= 3,
	CCCI_PCM_RX		= 4,
	CCCI_PCM_TX		= 5,
	CCCI_UART1_RX		= 6,
	CCCI_UART1_TX		= 8,
	CCCI_UART2_RX		= 10,	/* AT command port (ttyC0) */
	CCCI_UART2_TX		= 12,
	CCCI_FS_RX		= 14,	/* NVRAM filesystem RPC (ccci_fs) */
	CCCI_FS_TX		= 15,
	CCCI_RPC_RX		= 32,	/* Kernel/userspace RPC */
	CCCI_RPC_TX		= 33,
	CCCI_IPC_RX		= 34,
	CCCI_IPC_TX		= 36,
	CCCI_IPC_UART_RX	= 38,
	CCCI_IPC_UART_TX	= 40,
	CCCI_MD_LOG_RX		= 42,	/* MD log (ttyC1) */
	CCCI_MD_LOG_TX		= 43,
	CCCI_STATUS_RX		= 67,	/* Heartbeat poller */
	CCCI_STATUS_TX		= 68,
};

/* SMEM user IDs (must match LK ccci_tag_mem IDs) */
enum ccci_smem_user_id {
	SMEM_USER_RAW_DBM		= 0,
	SMEM_USER_CCB_START		= 1,
	SMEM_USER_CCB_DHL		= 1,
	SMEM_USER_CCB_MD_MONITOR	= 2,
	SMEM_USER_CCB_META		= 3,
	SMEM_USER_CCB_END		= 3,
	SMEM_USER_RAW_CCB_CTRL		= 4,
	SMEM_USER_RAW_DHL		= 5,
	SMEM_USER_RAW_MDM		= 6,
	SMEM_USER_RAW_NETD		= 7,
	SMEM_USER_RAW_USB		= 8,
	SMEM_USER_RAW_AUDIO		= 9,
	SMEM_USER_RAW_DFD		= 10,
	SMEM_USER_RAW_LWA		= 11,
	SMEM_USER_RAW_MDCCCI_DBG	= 12,
	SMEM_USER_RAW_MDSS_DBG		= 13,
	SMEM_USER_RAW_RUNTIME_DATA	= 14,
	SMEM_USER_RAW_FORCE_ASSERT	= 15,
	SMEM_USER_CCISM_SCP		= 16,
	SMEM_USER_RAW_MD2MD		= 17,
	SMEM_USER_RAW_RESERVED		= 18,
	SMEM_USER_CCISM_MCU		= 19,
	SMEM_USER_CCISM_MCU_EXP		= 20,
	SMEM_USER_SMART_LOGGING		= 21,
	SMEM_USER_RAW_MD_CONSYS		= 22,
	SMEM_USER_RAW_PHY_CAP		= 23,
	SMEM_USER_RAW_USIP		= 24,
	SMEM_USER_RESV_0		= 25,
	SMEM_USER_ALIGN_PADDING		= 26,
	SMEM_USER_RAW_UDC_DATA		= 27,
	SMEM_USER_RAW_UDC_DESCTAB	= 28,
	SMEM_USER_RAW_AMMS_POS		= 29,
	SMEM_USER_RAW_ALIGN_PADDING	= 30,
	SMEM_USER_MD_WIFI_PROXY		= 31,
	SMEM_USER_MD_NVRAM_CACHE	= 32,
	SMEM_USER_LOW_POWER		= 33,
	SMEM_USER_SECURITY_SMEM		= 34,
	SMEM_USER_MAX			= 35,
};

#define SMF_NCLR_FIRST			BIT(1)

/* Runtime feature negotiation */
#define CCCI_FEATURE_COUNT		64
#define MD_FEATURE_QUERY_PATTERN	0x49434343
#define AP_FEATURE_QUERY_PATTERN	0x43434349
#define CCCI_AP_RUNTIME_RESERVED_SIZE	120
#define CCCI_MD_RUNTIME_RESERVED_SIZE	152

enum ccci_feature_support_type {
	CCCI_FEATURE_NOT_EXIST			= 0,
	CCCI_FEATURE_NOT_SUPPORT		= 1,
	CCCI_FEATURE_MUST_SUPPORT		= 2,
	CCCI_FEATURE_OPTIONAL_SUPPORT		= 3,
	CCCI_FEATURE_SUPPORT_BACKWARD_COMPAT	= 4,
};

enum ccci_rt_feature_id {
	RT_BOOT_INFO			= 0,
	RT_EXCEPTION_SHARE_MEMORY	= 1,
	RT_CCIF_SHARE_MEMORY		= 2,
	RT_SMART_LOGGING_SHARE_MEMORY	= 3,
	RT_MD1MD3_SHARE_MEMORY		= 4,
	RT_MISC_INFO_HIF_DMA_REMAP	= 5,
	RT_MISC_INFO_RTC_32K_LESS	= 6,
	RT_MISC_INFO_RANDOM_SEED_NUM	= 7,
	RT_MISC_INFO_GPS_COCLOCK	= 8,
	RT_MISC_INFO_SBP_ID		= 9,
	RT_MISC_INFO_CCCI		= 10,
	RT_MISC_INFO_CLIB_TIME		= 11,
	RT_MISC_INFO_C2K		= 12,
	RT_MD_IMAGE_START_MEMORY	= 13,
	RT_CCISM_SHARE_MEMORY		= 14,
	RT_CCB_SHARE_MEMORY		= 15,
	RT_DHL_RAW_SHARE_MEMORY		= 16,
	RT_DT_NETD_SHARE_MEMORY		= 17,
	RT_DT_USB_SHARE_MEMORY		= 18,
	RT_EE_AFTER_EPOF		= 19,
	RT_AP_CCMNI_MTU			= 20,
	RT_MISC_INFO_CUSTOMER_VAL	= 21,
	RT_CCCI_FAST_HEADER		= 22,
	RT_MISC_INFO_C2K_MEID		= 24,
	RT_LWA_SHARE_MEMORY		= 25,
	RT_AUDIO_RAW_SHARE_MEMORY	= 26,
	RT_MULTI_MD_MPU			= 27,
	RT_CCISM_SHARE_MEMORY_EXP	= 28,
	RT_MD_PHY_CAPTURE		= 29,
	RT_MD_CONSYS_SHARE_MEMORY	= 30,
	RT_MD_USIP_SHARE_MEMORY		= 31,
	RT_MD_MTEE_SHARE_MEMORY_ENABLE	= 32,
	RT_MD_POS_SHARE_MEMORY		= 33,
	RT_UDC_RAW_SHARE_MEMORY		= 34,
	RT_MD_WIFI_PROXY_SHARE_MEMORY	= 35,
	RT_NVRAM_CACHE_SHARE_MEMORY	= 36,
	RT_SECURITY_SHARE_MEMORY	= 37,
	RT_MD_MEM_AP_VIEW_INF		= 38,
	RT_MD_FEATURE_ID_MAX		= 39,
};

enum ccci_md_state {
	MD_STATE_GATED = 0,
	MD_STATE_BOOT_WAIT_HS1,
	MD_STATE_BOOT_WAIT_HS2,
	MD_STATE_READY,
	MD_STATE_EXCEPTION,
};

/* IOCTLs compatible with MediaTek userspace tools */
#define CCCI_IOC_MAGIC			'C'
#define CCCI_IOC_GET_MD_STATE		_IOR(CCCI_IOC_MAGIC, 1, unsigned int)

struct ccci_header {
	u32 data[2];
	u16 channel;
	u16 seq_num:15;
	u16 assert_bit:1;
	u32 reserved;
} __packed;

struct ccci_feature_support {
	u8 support_mask:4;
	u8 version:4;
} __packed;

struct md_query_ap_feature {
	u32 head_pattern;
	struct ccci_feature_support feature_set[CCCI_FEATURE_COUNT];
	u32 tail_pattern;
	u8 reserved[CCCI_MD_RUNTIME_RESERVED_SIZE];
} __packed;

struct ap_query_md_feature {
	u32 head_pattern;
	struct ccci_feature_support feature_set[CCCI_FEATURE_COUNT];
	u32 share_memory_support;
	u32 ap_runtime_data_addr;
	u32 ap_runtime_data_size;
	u32 md_runtime_data_addr;
	u32 md_runtime_data_size;
	u32 set_md_mpu_start_addr;
	u32 set_md_mpu_total_size;
	u32 tail_pattern;
	u8 reserved[CCCI_AP_RUNTIME_RESERVED_SIZE];
} __packed;

struct ap_query_md_feature_v2_1 {
	u32 head_pattern;
	struct ccci_feature_support feature_set[CCCI_FEATURE_COUNT];
	u32 share_memory_support;
	u32 ap_runtime_data_addr;
	u32 ap_runtime_data_size;
	u32 md_runtime_data_addr;
	u32 md_runtime_data_size;
	u32 noncached_mpu_start_addr;
	u32 noncached_mpu_total_size;
	u32 cached_mpu_start_addr;
	u32 cached_mpu_total_size;
	u32 reserve_addr[12];
	u32 tail_pattern;
} __packed;

struct ccif_sram_layout {
	struct ccci_header dl_header;
	struct md_query_ap_feature md_rt_data;
	struct ccci_header up_header;
	struct ap_query_md_feature ap_rt_data;
} __packed;

struct ccci_runtime_feature {
	u8 feature_id;
	struct ccci_feature_support support_info;
	u8 reserved[2];
	u32 data_len;
	u8 data[];
} __packed;

struct ccci_runtime_boot_info {
	u32 boot_channel;
	u32 booting_start_id;
	u32 boot_attributes;
	u32 boot_ready_id;
} __packed;

struct ccci_runtime_share_memory {
	u32 addr;
	u32 size;
} __packed;

struct ccci_misc_info_element {
	u32 feature[4];
} __packed;

struct ccci_runtime_md_mem_ap_addr {
	u32 md_view_phy;
	u32 size;
	u32 ap_view_phy_lo32;
	u32 ap_view_phy_hi32;
} __packed;

/* Ringbuffer shared with MD in SMEM_USER_CCISM_MCU */
struct ccci_ringbuf {
	struct {
		u32 read;
		u32 write;
		u32 length;
	} rx_control, tx_control;
	u8 buffer[];
} __packed;

#define CCCI_RINGBUF_CTL_LEN		(8 + sizeof(struct ccci_ringbuf) + 8)

struct ccci_smem_region {
	u32 id;
	u32 offset;
	u32 size;
	u32 flags;
	phys_addr_t ap_phy;
	void *ap_vir;
	u32 md_phy;
};

struct mtk_ccci;
struct mtk_ccci_dpmaif;

struct mtk_ccci_queue {
	struct mtk_ccci *md;
	u8 index;
	struct ccci_ringbuf *rb;
	struct ccci_ringbuf *rb_normal;
	struct ccci_ringbuf *rb_exp;
	spinlock_t rx_lock;
	spinlock_t tx_lock;
	struct work_struct rx_work;
};

struct mtk_ccci_port {
	struct mtk_ccci *md;
	const char *name;
	u16 tx_ch;
	u16 rx_ch;
	u8 qno;
	bool user_header;
	bool drop_if_closed;
	unsigned int max_rx_qlen;
	struct miscdevice misc;
	struct sk_buff_head rx_list;
	wait_queue_head_t rx_wq;
	atomic_t open_cnt;
	bool registered;
};

#define MTK_CCCI_NUM_PORTS		4

struct mtk_ccci {
	struct device *dev;
	void __iomem *ap_ccif_base;
	void __iomem *md_ccif_base;
	struct regmap *topckgen;
	struct regmap *infracfg_ao;
	struct regmap *spm;

	int wdt_irq;
	int ccif_irq0;
	int ccif_irq1;

	struct clk_bulk_data *clks;
	int num_clks;

	/* Reserved memory regions discovered from LK ccci_tag_mem */
	phys_addr_t tag_phy;
	size_t tag_size;
	void *tag_vir;

	phys_addr_t bank0_ap_phy;
	u32 bank0_size;

	phys_addr_t nc_ap_phy;
	u32 nc_size;
	u32 nc_md_phy;
	void *nc_ap_vir;
	struct page **nc_pages;

	phys_addr_t c_ap_phy;
	u32 c_size;
	u32 c_md_phy;
	u32 c_cache_offset;
	void *c_ap_vir;
	struct page **c_pages;

	struct ccci_smem_region nc_regions[24];
	int num_nc_regions;
	struct ccci_smem_region c_regions[12];
	int num_c_regions;

	/* Modem runtime state */
	struct mutex state_lock;
	enum ccci_md_state state;
	bool first_boot;
	bool md_powered;
	bool clks_enabled;
	bool multi_md_mpu_support;
	u32 rat_bitmap;
	struct completion hs1_done;
	struct completion hs2_done;

	/* CCIF0 transport */
	struct workqueue_struct *wq;
	struct work_struct sram_rx_work;
	struct work_struct exc_work;
	struct work_struct start_work;
	struct work_struct wdt_work;
	struct mtk_ccci_queue queues[CCIF_QUEUE_NUM];
	u16 tx_seq[CCCI_MAX_CH_NUM];
	spinlock_t seq_lock;

	/* Char ports */
	struct mtk_ccci_port ports[MTK_CCCI_NUM_PORTS];

	/* DPMAIF IP data plane */
	struct mtk_ccci_dpmaif *dpmaif;
};

/* Core helpers */
struct ccci_smem_region *mtk_ccci_get_smem(struct mtk_ccci *md,
					   enum ccci_smem_user_id id);
void mtk_ccci_handle_hs1(struct mtk_ccci *md, const struct ccci_header *hdr,
			 const struct md_query_ap_feature *md_feat);
void mtk_ccci_handle_rx_packet(struct mtk_ccci *md, u8 qno,
			       struct sk_buff *skb);
void mtk_ccci_dump_status(struct mtk_ccci *md, const char *reason);

/* CCIF0 transport (mtk_ccci_ccif.c) */
int mtk_ccci_ccif_init(struct mtk_ccci *md);
void mtk_ccci_ccif_fini(struct mtk_ccci *md);
int mtk_ccci_ccif_ringbuf_init(struct mtk_ccci *md);
void mtk_ccci_ccif_reset_hw(struct mtk_ccci *md);
void mtk_ccci_ccif_reset_queues(struct mtk_ccci *md);
void mtk_ccci_ccif_enable_irqs(struct mtk_ccci *md);
void mtk_ccci_ccif_disable_irqs(struct mtk_ccci *md);
int mtk_ccci_ccif_send_ch(struct mtk_ccci *md, u32 ch_id);
int mtk_ccci_ccif_send_pkt(struct mtk_ccci *md, u8 qno,
			   struct ccci_header *hdr, const void *payload,
			   size_t payload_len);
void mtk_ccci_ccif_dump_regs(struct mtk_ccci *md);

/* Kernel RPC handler (mtk_ccci_rpc.c) */
bool mtk_ccci_rpc_handle(struct mtk_ccci *md, struct sk_buff *skb);

/* Character device ports (mtk_ccci_char.c) */
int mtk_ccci_char_init(struct mtk_ccci *md);
void mtk_ccci_char_fini(struct mtk_ccci *md);
bool mtk_ccci_char_deliver(struct mtk_ccci *md, u16 rx_ch, struct sk_buff *skb);
void mtk_ccci_char_flush_fs(struct mtk_ccci *md);

/* DPMAIF IP data plane + CCMNI netdevs (mtk_ccci_dpmaif.c) */
int mtk_ccci_dpmaif_init(struct mtk_ccci *md);
void mtk_ccci_dpmaif_fini(struct mtk_ccci *md);
int mtk_ccci_dpmaif_start(struct mtk_ccci *md);
void mtk_ccci_dpmaif_stop(struct mtk_ccci *md);

#endif /* __MTK_CCCI_H__ */
