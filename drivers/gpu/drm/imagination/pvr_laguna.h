/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Clean-room Tensor G5 (Laguna) platform glue for PowerVR Volcanic
 * (DXT-48-1536, BVNC 71.2.2448.1212):
 *  - SLC PBHA LUT programming (req_pbha_lut + ra_lut_{0..2}, OSID 1 only)
 *  - PFSM frequency/clock state wrapper (pfsm)
 *  - GPU MBA host glue & client CSR binding (mba_glue + mba_client)
 *  - Core logic power-on/off sequence (gpu_control / pvtc / dts)
 *  - Trusty IPC ("com.android.trusty.pixel_gpu") + TF-A SMC_OEM_GPU_CONTROL
 *    (0xC300000C) signed rgx.fw.signed loader using gpu_fw@b9f00000 carveout
 */

#ifndef PVR_LAGUNA_H
#define PVR_LAGUNA_H

#include <soc/google/lga_gpu_pf_state.h>

#include "pvr_laguna_fwif.h"

#include <drm/drm_mm.h>

#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pm_qos.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

/* Private kernel/Mesa stream contracts for Laguna ABI 41. */
#define PVR_LAGUNA_QUIRK_GEOM_SHARED_REGS 0x4c474131U
/* Optional linear D24S8 stream for testing stencil preservation across PR. */
#define PVR_LAGUNA_QUIRK_D24S8 0x4c474132U
/*
 * "LGA3", Laguna ZLS formats, 0x4c474133: optional, reported only together
 * with LGA1 (0x4c474131) and LGA2 (0x4c474132). When the kernel reports
 * it, the fragment job's LGA2 ZLS extension (u32 BIT29|BIT0 +
 * ZLS_WORD0..2) may carry ISP_ZLSCTL.zformat 0 (F32Z: D32F, S8), 1 (D24S8:
 * D24S8, X8D24), 2 (U16: D16) or 3 (EXT: D32S8), with depth load/store
 * enables only for a format with depth and stencil ones only for a format
 * with stencil. Each format is one linear plane of 1 (S8), 2 (D16), 4
 * (X8D24, D24S8, D32F) or 8 (D32S8) bytes per pixel; a base that is used
 * is the image address, 16-byte aligned; an unused base is 0. Both layer
 * strides are the image's layer stride, as stock writes them for every
 * format, and cover the plane. ISP_BGOBJDEPTH: <= 0xffff for U16, <=
 * 0xffffff for D24S8, any 32 bits for F32Z and EXT. Without LGA3 the ICD
 * sends only the LGA2 shape (zformat 1, both bases equal). Not covered
 * yet: multisampling (step D), compression, twiddled layout.
 */
#define PVR_LAGUNA_QUIRK_ZLS_FORMATS 0x4c474133U
/*
 * "LGA4", Laguna colour attachments, 0x4c474134: optional, reported only
 * together with LGA1 (0x4c474131). When the kernel reports it, a fragment
 * job may carry PBE state for any of the eight colour attachments,
 * including none (a depth/stencil-only pass) and several (MRT). The ICD
 * owns what its partial-render background reloads for them. A pass
 * with no colour attachment may set ISP_ZLSCTL bit 0 (depth-only
 * render), as CP4A SetupTAKick does for it. Without LGA4 a fragment job
 * has PBE state for colour attachment zero only and ISP_ZLSCTL bit 0
 * clear.
 */
#define PVR_LAGUNA_QUIRK_COLOR_ATTACHMENTS 0x4c474134U
/*
 * "LGA5", Laguna multisampling, 0x4c474135: optional, reported only
 * together with LGA1 (0x4c474131). When the kernel reports it, an HWRT
 * dataset may have 2, 4 or 8 samples (still one layer), and a fragment
 * job on it carries ISP_AA = log2(samples) in the fragment stream's
 * isp_aa; the kernel checks it against the dataset and writes it to
 * both words at command +0x3c and +0x40, as libsrv_um Setup3DCommand
 * does from the 3D kick's +0x10 (SetupTAKick). A depth/stencil
 * attachment keeps its 1x ZLS_WORD0/WORD2; both layer strides are the
 * layer stride, which holds the samples, and cover
 * pitch * rows * samples. Without LGA5 an HWRT dataset has one sample
 * and isp_aa is 0. Depth/stencil resolve (ZLSCTL bits 22/23, third
 * base) is not covered.
 */
#define PVR_LAGUNA_QUIRK_MULTISAMPLE 0x4c474135U
/*
 * "LGA6", Laguna TDM transfers, 0x4c474136: optional, reported only
 * together with LGA1 (0x4c474131). When the kernel reports it, a transfer
 * job (DRM_PVR_JOB_TYPE_TRANSFER_FRAG on a DRM_PVR_CTX_TYPE_TRANSFER_FRAG
 * context) is a TDM job: its main stream holds ctx_store_base (u64),
 * ctrl_stream_base (u64), eot_pds_info, eot_pds_code, eot_pds_data and a
 * reserved word of 0 (u32 each), and no extension header. The kernel
 * packs it into the firmware's TQ_TDM command as libsrv_um RGXTQSubmitTDM
 * does, with the frame number, 0x20 in the two words at +0x10, and flags
 * bit 7 for DRM_PVR_SUBMIT_JOB_TRANSFER_CMD_SINGLE_CORE. It checks:
 * the context store buffer is 128-byte aligned and lies with 0x180 bytes
 * per core (one core with SINGLE_CORE) inside one GPU mapping of the
 * context's VM; the control stream base is 4-byte aligned inside a GPU
 * mapping (the kernel does not parse the stream); the end-of-tile PDS
 * code and data are 16-byte aligned offsets into the PDS code/data heap,
 * each inside a GPU mapping, the data mapping covering the data size;
 * eot_pds_info has bits 7..16 and 22..26 clear (bits 6:0 USC shared size
 * in 16-dword units, 21:17 PDS temps / 2, 31:27 PDS data size in 4-dword
 * units). Without LGA6 a Laguna device refuses transfer jobs.
 */
#define PVR_LAGUNA_QUIRK_TDM 0x4c474136U

/* A mapping or a page catalogue whose backing must survive an invalidate. */
struct pvr_laguna_mmu_retirement {
	struct list_head node;
	struct work_struct work;
	struct drm_device *drm;
	void (*release)(struct pvr_laguna_mmu_retirement *);
};

struct clk;
struct firmware;
struct lga_timing_kick;
struct pvr_device;
struct pvr_fw_object;
struct pvr_job;
struct pvr_power_sequence_ops;
struct pvr_queue;
struct rogue_fwif_cdm_registers_cswitch;
struct rogue_fwif_geom_registers_caswitch;
struct rogue_fwif_kccb_cmd;
struct tipc_chan;

/* Laguna PowerVR firmware carveout layout (gpu_fw@b9f00000, 33 MiB no-map). */
#define PVR_LAGUNA_FW_CARVEOUT_MIN_SIZE		0x02100000ULL /* 33 MiB */
#define PVR_LAGUNA_SECURE_FW_MEM_SIZE		0x00200000ULL /* 2 MiB (Trusty isolated) */
#define PVR_LAGUNA_RISCV_PRIVATE_BASE		0xa0000000U
#define PVR_LAGUNA_FW_CODE_HEAP_OFFSET		0x00000000ULL
#ifdef CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41
#define PVR_LAGUNA_FW_ABI			41U
#define PVR_LAGUNA_DDK_MAJOR			26U
#define PVR_LAGUNA_DDK_MINOR			1U
#define PVR_LAGUNA_DDK_BUILD			6967606U
#define PVR_LAGUNA_FW_CODE_HEAP_SIZE		0x00130000ULL
#define PVR_LAGUNA_FW_PRIV_DATA_HEAP_SIZE	0x000B0000ULL
#else
#define PVR_LAGUNA_FW_ABI			33U
#define PVR_LAGUNA_DDK_MAJOR			25U
#define PVR_LAGUNA_DDK_MINOR			3U
#define PVR_LAGUNA_DDK_BUILD			6908880U
#define PVR_LAGUNA_FW_CODE_HEAP_SIZE		0x00120000ULL
#define PVR_LAGUNA_FW_PRIV_DATA_HEAP_SIZE	0x000C0000ULL
#endif
#define PVR_LAGUNA_FW_PRIV_DATA_HEAP_OFFSET	PVR_LAGUNA_FW_CODE_HEAP_SIZE
#define PVR_LAGUNA_FW_RODATA_HEAP_OFFSET	0x001E0000ULL
#define PVR_LAGUNA_FW_RODATA_HEAP_SIZE		0x00020000ULL
#define PVR_LAGUNA_FW_SHARED_HEAP_OFFSET	0x00200000ULL
#define PVR_LAGUNA_FW_SHARED_HEAP_SIZE		0x01E00000ULL /* 30 MiB */
#define PVR_LAGUNA_FW_PT_HEAP_OFFSET		0x02000000ULL
#define PVR_LAGUNA_FW_PT_HEAP_SIZE		0x00100000ULL /* 1 MiB */

/* Signed firmware ("rgx.fw.signed") catalogue, footer, and auth header ABI. */
#define PVR_LAGUNA_SIGNED_FW_NAME		"google/rgx.fw.signed"
#define PVR_LAGUNA_SIGNED_FW_MAGIC		0x46555047U /* "GPUF" */
#define PVR_LAGUNA_SIGNED_FW_WHI_HDR_SIZE	0x1000U
#define PVR_LAGUNA_SIGNED_FW_WHI_MAGIC_OFF	0x0400U
#define PVR_LAGUNA_SIGNED_FW_LGA_VERSION	1U
#define PVR_LAGUNA_SIGNED_FW_LGA_HDR_SIZE	0x1000U
#define PVR_LAGUNA_SIGNED_FW_LGA_MAGIC_OFF	0x0864U
#define PVR_LAGUNA_SIGNED_FW_MBU_VERSION	2U
#define PVR_LAGUNA_SIGNED_FW_MBU_HDR_SIZE	0x5000U
#define PVR_LAGUNA_SIGNED_FW_MBU_MAGIC_OFF	0x463CU

#define PVR_LAGUNA_FW_FOOTER_OFF_FROM_END	0x0800U
#define PVR_LAGUNA_FW_FOOTER_MAGIC		0x1BADD00DU
#define PVR_LAGUNA_FW_FOOTER_VERSION		0U
#define PVR_LAGUNA_FW_FOOTER_MAX_PA_RANGES	64U

/* Trusty IPC port and TF-A EL3 SMC_OEM_GPU_CONTROL ABI. */
#define PVR_LAGUNA_TRUSTY_GPU_PORT		"com.android.trusty.pixel_gpu"
#define PVR_LAGUNA_GPU_SECURE_MAX_MSG_SIZE	1024U
#define PVR_LAGUNA_GPU_SECURE_CMD_PING		0U
#define PVR_LAGUNA_GPU_SECURE_CMD_SEND_FW	1U
#define PVR_LAGUNA_GPU_SECURE_CMD_START		2U
#define PVR_LAGUNA_GPU_SECURE_CMD_STOP		3U
#define PVR_LAGUNA_GPU_SECURE_CMD_FAULT		4U

#define PVR_LAGUNA_GPU_SECURE_FW_VER_PRE_25_2	0U
#define PVR_LAGUNA_GPU_SECURE_FW_VER_25_2	1U

#define PVR_LAGUNA_GPU_SECURE_SEC_CODE		0U
#define PVR_LAGUNA_GPU_SECURE_SEC_DATA		1U
#define PVR_LAGUNA_GPU_SECURE_SEC_RODATA	2U
#define PVR_LAGUNA_GPU_SECURE_SEC_COREMEM_CODE	3U
#define PVR_LAGUNA_GPU_SECURE_SEC_COREMEM_DATA	4U
#define PVR_LAGUNA_GPU_SECURE_SEC_COUNT		5U

/* RISC-V FW cached heap base (region 0xC << 28) for COREMEM fw_va mapping. */
#define PVR_LAGUNA_RISCV_FW_HEAP_BASE		0xC0000000U

#define PVR_LAGUNA_SMC_OEM_GPU_CONTROL		0xC300000CUL
#define PVR_LAGUNA_OEM_GPU_CONTROL_START	1UL
#define PVR_LAGUNA_OEM_GPU_CONTROL_STOP		2UL

/* SLC PBHA LUT: OSID 1 (Non-Secure Linux) only; never touch OSID 0 (FW) or 7 (TZ). */
#define PVR_LAGUNA_OSID_FW			0U
#define PVR_LAGUNA_OSID_LINUX			1U
#define PVR_LAGUNA_OSID_TZ			7U
#define PVR_LAGUNA_RA_LUT_BANKS			3U

/* PFSM operating range (Hz) when standard CCF "core" clock is absent. */
#define PVR_LAGUNA_GPU_INIT_FREQ_HZ		300000000UL
#define PVR_LAGUNA_GPU_SOFT_MIN_FREQ_HZ		396000000UL
#define PVR_LAGUNA_GPU_SOFT_MAX_FREQ_HZ		1094000000UL

/* GPU MBA client stride and message register offsets. */
#define PVR_LAGUNA_MBA_GLUE_INTR_ITR_OFF	0x00U
#define PVR_LAGUNA_MBA_CLIENT_STRIDE		0x1000U
#define PVR_LAGUNA_MBA_CLIENT_MAX		4U
#define PVR_LAGUNA_MBA_CLIENT_COMMON_MSG_OFF	0x00U

/**
 * struct pvr_laguna_tz - Trusty IPC session state for pixel_gpu TA
 */
struct pvr_laguna_tz {
	struct device *dev;
	const char *port;
	struct tipc_chan *chan;
	struct mutex req_lock; /* serializes Trusty IPC requests */
	struct mutex rsp_lock; /* protects rsp_buf, rsp_size, and rsp_res */
	struct completion reply;
	void *rsp_buf;
	size_t rsp_size;
	int rsp_res;
	int last_event;
};

/**
 * struct pvr_laguna_data - Tensor G5 Laguna platform state for PowerVR Volcanic
 */
struct pvr_laguna_data {
	struct pvr_device *pvr_dev;
	void __iomem *pfsm;
	void __iomem *req_pbha_lut;
	void __iomem *ra_lut[PVR_LAGUNA_RA_LUT_BANKS];
	void __iomem *mba_glue;
	void __iomem *mba_client;

	/* Optional core-logic power control CSRs (Stage G0 verified sequence). */
	void __iomem *gpu_control;
	void __iomem *pvtc;
	void __iomem *pvtc_pwroff;
	void __iomem *dts;

	/* Optional PFSM protocol clock ("gpu_pf_state") and devfreq state. */
	struct clk *pf_state_clk;
	unsigned long core_freq_hz;
	struct devfreq *devfreq;
	struct thermal_cooling_device *cooling;

	struct dev_pm_qos_request demand_request;
	struct delayed_work demand_work;
	struct mutex demand_lifecycle;
	spinlock_t demand_lock;
	u64 demand_deadline;
	bool demand_ready, demand_enabled, demand_stopped;
	bool demand_applied; /* Worker only, or after synchronous cancellation. */

	/* Reserved memory carveout (gpu_fw@b9f00000, no-map). */
	phys_addr_t fw_carveout_phys;
	size_t fw_carveout_size;

	/* Parsed signed firmware entry & carveout staging metadata. */
	u32 fw_hdr_file_off;
	u32 fw_hdr_size;
	u32 fw_hdr_magic_off;
	u32 fw_body_file_off;
	u32 fw_body_size;
	u32 fw_abi_version;
	struct pvr_laguna_fwif_opp_info opp_info;
	struct lga_gpu_fw_voltages fw_voltages;
	u32 fw_code_alloc_size;
	u32 fw_data_alloc_size;
	u32 fw_rodata_alloc_size;
	u32 fw_coremem_code_alloc_size;
	u32 fw_coremem_data_alloc_size;
	u64 fw_coremem_code_carveout_off;
	u64 fw_coremem_data_carveout_off;
	u64 fw_body_carveout_off;
	u64 fw_hdr_carveout_off;
	bool fw_authenticated;
	bool fw_running;
	bool fw_kccb_ready;

	/* Protected by kccb.ccb.lock. Control commands remain available
	 * while admission of client kicks is closed for POW_OFF.
	 */
	bool client_kicks_closed;
	u64 quiesce_epoch;
	struct list_head unretired_jobs;
	bool fw_wedged;
	struct completion bind_done;
	bool bind_admitted;
	bool bind_retained;
	struct task_struct *remove_task;
	bool opps_available;
	struct device *bind_pd;
	struct notifier_block bind_pd_nb;
	struct notifier_block bind_sleep_nb;

	/* Shared FW heap (gpu_fw@b9f00000 + 2 MiB, 30 MiB pre-mapped by Trusty). */
	void *fw_shared_cpu;
	struct drm_mm_node fw_secure_rsvd;

	/* DDK 25.3 FWIF objects allocated in the Trusty pre-mapped FW heap. */
	struct pvr_fw_object *fwif_connection_ctl_obj;
	struct pvr_fw_object *fwif_osinit_obj;
	struct pvr_fw_object *fwif_sysinit_obj;
	struct pvr_fw_object *fwif_osdata_obj;
	struct pvr_fw_object *fwif_sysdata_obj;
	struct pvr_fw_object *fwif_runtime_cfg_obj;
	struct pvr_fw_object *fwif_tracebuf_obj;
	struct pvr_fw_object *fwif_trace_data_obj;
	struct pvr_fw_object *fwif_hwrinfobuf_obj;
	struct pvr_fw_object *fwif_gpu_util_obj;
	struct pvr_fw_object *fwif_hwperf_data_obj;
	struct pvr_fw_object *fwif_hwperf_rtcfg_obj;
	struct pvr_fw_object *fwif_hwperf_ctl_obj;
	struct pvr_fw_object *fwif_fault_page_obj;
	struct pvr_fw_object *fwif_align_checks_obj;
	struct pvr_fw_object *fwif_power_sync_obj;
	struct pvr_fw_object *fwif_mmucache_sync_obj;
	struct pvr_fw_object *kccb_ctl_obj;
	struct pvr_fw_object *kccb_obj;
	struct pvr_fw_object *kccb_rtn_obj;
	struct pvr_fw_object *fwccb_ctl_obj;
	struct pvr_fw_object *fwccb_obj;

	struct pvr_laguna_fwif_connection_ctl *fwif_connection_ctl;
	struct pvr_laguna_fwif_osinit *fwif_osinit;
	struct pvr_laguna_fwif_sysinit *fwif_sysinit;
	struct pvr_laguna_fwif_osdata *fwif_osdata;
	struct pvr_laguna_fwif_sysdata *fwif_sysdata;
	struct pvr_laguna_fwif_runtime_cfg *fwif_runtime_cfg;
	struct pvr_laguna_fwif_tracebuf *fwif_tracebuf;
	u32 *fwif_trace_data;
	struct pvr_laguna_fwif_hwrinfobuf *fwif_hwrinfobuf;
	struct pvr_laguna_fwif_ccb_ctl *kccb_ctl;
	struct pvr_laguna_fwif_kccb_cmd *kccb;
	u32 *kccb_rtn;
	struct pvr_laguna_fwif_ccb_ctl *fwccb_ctl;
	struct pvr_laguna_fwif_fwccb_cmd *fwccb;
	u32 *power_sync;
	u32 *mmucache_sync;
	/* Serializes MMUCACHE publishers through acknowledgement, including
	 * discovery of pending flush flags and the initial IRQ proof.
	 */
	struct mutex mmucache_lock;
	spinlock_t mmu_retire_lock;
	struct list_head mmu_retired;
	struct delayed_work mmu_flush_work;
	bool mmu_final_stop;
	bool mmu_retire_failed;
	u32 mmucache_sync_seq;
	u32 irq_probe_target; /* Nonzero only during the probe's MMUCACHE check. */
	u32 irq_probe_seen; /* Matching sync value observed by the OS0 IRQ thread. */
	u64 last_cdm_cs_base;
	u64 last_cdm_ctx_state_base;
	u64 last_cdm_stack_base;
	u32 last_cdm_flags;

	atomic_long_t last_freelist_id;
	struct delayed_work freelist_work;
	struct work_struct restart_work;
	struct work_struct unplug_work;
	spinlock_t restart_lock; /* protects restart burst tracking */
	unsigned long restart_window_jiffies;
	u32 restart_burst_count;

	struct pvr_laguna_tz tz;
};

extern const struct pvr_power_sequence_ops pvr_power_sequence_ops_laguna;

int pvr_laguna_request_signed_firmware(struct pvr_device *pvr_dev);
int pvr_laguna_fw_init(struct pvr_device *pvr_dev);
bool pvr_laguna_probe_blocked(struct device *dev);
void pvr_laguna_bind_complete(struct pvr_device *pvr_dev);
void pvr_laguna_demand_hint(struct pvr_device *pvr_dev);
void pvr_laguna_demand_pause(struct pvr_device *pvr_dev, bool permanent);
void pvr_laguna_demand_resume(struct pvr_device *pvr_dev);
int pvr_laguna_bind_stop(struct pvr_device *pvr_dev);
void pvr_laguna_fw_fini(struct pvr_device *pvr_dev);
int pvr_laguna_fw_start(struct pvr_device *pvr_dev);
int pvr_laguna_fw_stop(struct pvr_device *pvr_dev);
int pvr_laguna_fw_wait_boot(struct pvr_device *pvr_dev);
void pvr_laguna_note_fw_irq(struct pvr_device *pvr_dev);
void pvr_laguna_mmu_retire(struct pvr_device *dev, struct pvr_laguna_mmu_retirement *item,
			   void (*release)(struct pvr_laguna_mmu_retirement *));
int pvr_laguna_mmu_flush(struct pvr_device *dev);
int pvr_laguna_fw_health_check_irq(struct pvr_device *pvr_dev);
void pvr_laguna_slc_program_lut(struct pvr_device *pvr_dev);
int pvr_laguna_mba_send_msg(struct pvr_device *pvr_dev, u32 client_idx, u32 msg);
unsigned long pvr_laguna_get_core_clk_rate(const struct pvr_device *pvr_dev);

void *pvr_laguna_fw_shared_vaddr(struct pvr_device *pvr_dev, u32 fw_offset);
phys_addr_t pvr_laguna_fw_shared_paddr(struct pvr_device *pvr_dev, u32 fw_offset);
bool pvr_laguna_fw_ready(const struct pvr_device *pvr_dev);
bool pvr_laguna_kccb_ready(const struct pvr_device *pvr_dev);
void pvr_laguna_suspend_for_remove(struct pvr_device *dev);
bool pvr_laguna_is_wedged(const struct pvr_device *pvr_dev);
bool pvr_laguna_power_is_idle(struct pvr_device *pvr_dev);
bool pvr_laguna_needs_reset(const struct pvr_device *pvr_dev);
void pvr_laguna_clear_hwr_flags(struct pvr_device *pvr_dev);
void pvr_laguna_schedule_restart(struct pvr_device *pvr_dev);
void pvr_laguna_dump_fw_state(struct pvr_device *pvr_dev, const char *reason);
u32 pvr_laguna_translate_cccb_cmd_type(u32 rogue_cmd_type);
u32 pvr_laguna_kccb_used_slot_count_locked(struct pvr_device *pvr_dev);
int pvr_laguna_kccb_send_cmd_reserved_powered(struct pvr_device *pvr_dev,
					       struct rogue_fwif_kccb_cmd *cmd,
					       u32 *kccb_slot, u64 *kick_epoch, struct lga_timing_kick *timing);
bool pvr_laguna_kccb_is_idle(struct pvr_device *pvr_dev);
void pvr_laguna_fwccb_process(struct pvr_device *pvr_dev);
void pvr_laguna_init_fw_common_context(struct pvr_queue *queue, void *fw_ctx_map);
int pvr_laguna_set_render_cswitch_regs(struct pvr_device *pvr_dev, void *fw_ctx_map,
				       const struct rogue_fwif_geom_registers_caswitch *src);
void pvr_laguna_copy_cdm_cswitch_regs(void *fw_ctx_map,
				      const struct rogue_fwif_cdm_registers_cswitch *src);
int pvr_laguna_translate_cmd_compute(struct pvr_job *job);

#endif /* PVR_LAGUNA_H */
