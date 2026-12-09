/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
/*
 * Laguna DDK 25.3 and 26.1 Volcanic FWIF ABI definitions for Tensor G5 (Laguna).
 *
 * All structure sizes and field offsets are verified against the GPL-2.0
 * Tensor G5 (lga/production, BVNC 71.2.2448.1212) kernel interface and locked
 * with compile-time static_assert() checks.
 */

#ifndef PVR_LAGUNA_FWIF_H
#define PVR_LAGUNA_FWIF_H

#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/stddef.h>
#include <linux/types.h>

#include "pvr_rogue_fwif_shared.h"

/* CP4A production FW and libsrv_um agree on the 176-byte TA payload.
 * Unnamed words are kept at their stock offsets pending producer evidence.
 */
struct pvr_laguna_cmd_ta {
	struct rogue_fwif_cmd_geom_frag_shared shared;
	u64 rgn_header;
	u64 ctrl_stream;
	u64 word_20;
	u64 rtc;
	u64 rtc_slice;
	u64 border_table;
	u64 yuv_csc;
	u64 scissor;
	u64 depth_bias;
	u64 vertex_shared;
	u64 other_shared;
	u64 sample_positions;
	u32 word_70;
	u32 ppp_ctrl;
	u32 word_78;
	u32 view[2];
	u32 screen_pixel_max;
	u32 region_tpc_strides;
	u32 teaa;
	u32 flags;
	u32 words_94[3];
	struct rogue_fwif_ufo pr_fence;
	u64 xfb_spu_info;
};

static_assert(sizeof(struct pvr_laguna_cmd_ta) == 176);
static_assert(offsetof(struct pvr_laguna_cmd_ta, rgn_header) == 0x10);
static_assert(offsetof(struct pvr_laguna_cmd_ta, vertex_shared) == 0x58);
static_assert(offsetof(struct pvr_laguna_cmd_ta, word_78) == 0x78);
static_assert(offsetof(struct pvr_laguna_cmd_ta, flags) == 0x90);
static_assert(offsetof(struct pvr_laguna_cmd_ta, pr_fence) == 0xa0);

/* CP4A production CMD3D and CMD3DPR use the same layout. Both contain
 * the complete PBE bank and separate load and SPM background triples.
 */
struct pvr_laguna_cmd_3d {
	struct rogue_fwif_cmd_geom_frag_shared shared;
	u32 pipe_width;
	u32 words_14[8];
	u32 depth_clear;
	u32 background_control;
	/* ISP AA mode, log2 of the sample count, in both words. */
	u32 isp_aa[2];
	u32 isp_control[2];
	u32 tiles_control[2];
	u32 event_data;
	u32 view;
	u32 word_5c;
	u32 zls_control;
	u32 word_64;
	u32 screen_pixel_max[2];
	u32 region_stride_bytes;
	u32 merge_lower_x, merge_lower_y;
	u32 merge_upper_x, merge_upper_y;
	u32 merge_scale_x, merge_scale_y;
	u32 word_8c;
	u64 rgn_header;
	u64 scissor;
	u64 depth_bias[2];
	u64 word_b0;
	/* CP4A SetupZLSState seeds the load bases. Setup3DCommand copies
	 * them to the store bases for both the full and PR commands.
	 */
	u64 depth_load_base;
	u64 depth_store_base;
	u64 stencil_load_base;
	u64 stencil_store_base;
	u64 word_d8;
	u64 zls_words[3];
	u64 pbe[8][3];
	u64 border_table;
	u64 yuv_csc;
	u64 background[3];
	u64 spm_background[3];
	u64 words_1f8[3];
	u64 sample_positions;
	u64 word_218;
	u32 flags;
	u32 depth_layer_stride;
	u32 stencil_layer_stride;
	u32 words_22c[7];
};

static_assert(sizeof(struct pvr_laguna_cmd_3d) == 584);
static_assert(offsetof(struct pvr_laguna_cmd_3d, pipe_width) == 0x10);
static_assert(offsetof(struct pvr_laguna_cmd_3d, isp_aa) == 0x3c);
static_assert(offsetof(struct pvr_laguna_cmd_3d, event_data) == 0x54);
static_assert(offsetof(struct pvr_laguna_cmd_3d, screen_pixel_max) == 0x68);
static_assert(offsetof(struct pvr_laguna_cmd_3d, rgn_header) == 0x90);
static_assert(offsetof(struct pvr_laguna_cmd_3d, scissor) == 0x98);
static_assert(offsetof(struct pvr_laguna_cmd_3d, zls_control) == 0x60);
static_assert(offsetof(struct pvr_laguna_cmd_3d, depth_load_base) == 0xb8);
static_assert(offsetof(struct pvr_laguna_cmd_3d, depth_store_base) == 0xc0);
static_assert(offsetof(struct pvr_laguna_cmd_3d, stencil_load_base) == 0xc8);
static_assert(offsetof(struct pvr_laguna_cmd_3d, stencil_store_base) == 0xd0);
static_assert(offsetof(struct pvr_laguna_cmd_3d, zls_words) == 0xe0);
static_assert(offsetof(struct pvr_laguna_cmd_3d, pbe) == 0xf8);
static_assert(offsetof(struct pvr_laguna_cmd_3d, spm_background) == 0x1e0);
static_assert(offsetof(struct pvr_laguna_cmd_3d, sample_positions) == 0x210);
static_assert(offsetof(struct pvr_laguna_cmd_3d, flags) == 0x220);
static_assert(offsetof(struct pvr_laguna_cmd_3d, depth_layer_stride) == 0x224);
static_assert(offsetof(struct pvr_laguna_cmd_3d, stencil_layer_stride) == 0x228);

/* Laguna FW heap offsets inside the 32 MiB pre-mapped FW address space. */
#define PVR_LAGUNA_FW_HEAP_SHIFT		25U
#define PVR_LAGUNA_FW_HEAP_RAW_SIZE		((u32)BIT(PVR_LAGUNA_FW_HEAP_SHIFT))
#define PVR_LAGUNA_FW_CONFIG_GRANULARITY	0x10000U
#define PVR_LAGUNA_FW_CONFIG_HEAP_SIZE		(3U * PVR_LAGUNA_FW_CONFIG_GRANULARITY)
#define PVR_LAGUNA_FW_CONFIG_HEAP_OFFSET	(PVR_LAGUNA_FW_HEAP_RAW_SIZE - \
						 PVR_LAGUNA_FW_CONFIG_HEAP_SIZE)
#define PVR_LAGUNA_FW_CONNECTION_CTL_OFF	(PVR_LAGUNA_FW_CONFIG_HEAP_OFFSET + 0x00000U)
#define PVR_LAGUNA_FW_OSINIT_OFF		(PVR_LAGUNA_FW_CONFIG_HEAP_OFFSET + 0x10000U)
#define PVR_LAGUNA_FW_SYSINIT_OFF		(PVR_LAGUNA_FW_CONFIG_HEAP_OFFSET + 0x20000U)

/* DDK 25.3 KCCB / FWCCB geometry and command encoding. */
#define PVR_LAGUNA_KCCB_NUMCMDS_LOG2		7U
#define PVR_LAGUNA_KCCB_NUMCMDS			((u32)BIT(PVR_LAGUNA_KCCB_NUMCMDS_LOG2))
#define PVR_LAGUNA_FWCCB_NUMCMDS_LOG2		5U
#define PVR_LAGUNA_FWCCB_NUMCMDS		((u32)BIT(PVR_LAGUNA_FWCCB_NUMCMDS_LOG2))

#define PVR_LAGUNA_CMD_MAGIC_SHIFTED		0x2abc0000U
#define PVR_LAGUNA_KCCB_CMD_KICK		(101U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_MMUCACHE		(102U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_CLEANUP		(105U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_FREELIST_GROW_UPDATE	(108U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_FREELISTS_RECONSTRUCTION_UPDATE (109U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_HEALTH_CHECK	(111U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_COMBINED_TA_3D_KICK	(113U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_KCCB_CMD_POW			(200U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)

#define PVR_LAGUNA_KCCB_RTN_NO_RESPONSE		0U
#define PVR_LAGUNA_KCCB_RTN_CMD_EXECUTED	BIT(0)
#define PVR_LAGUNA_KCCB_RTN_CLEANUP_BUSY	BIT(1)

/* DDK 25.3 FWCCB command types (RGXCheckFirmwareCCB jump table). */
#define PVR_LAGUNA_FWCCB_CMD_ZSBUFFER_BACKING		(101U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_ZSBUFFER_UNBACKING		(102U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_FREELIST_GROW		(103U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_FREELISTS_RECONSTRUCT	(104U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_CONTEXT_RESET		(105U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_DEBUG_DUMP			(106U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_UPDATE_STATS		(107U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_CORECLK_RATE_CHANGE	(108U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_REQUEST_GPU_RESTART	(109U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_FWCCB_CMD_FW_PAGEFAULT		(112U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)

/* DDK 25.3 Client CCB (cCCB) command types (DumpCCB / RGXCmdHelperAcquireCmdCCB). */
#define PVR_LAGUNA_CCB_CMD_DM_BIT		BIT(15)
#define PVR_LAGUNA_CCB_CMD_TYPE_TA		(201U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_TQ_3D		(202U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_3D		(203U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_3D_PR		(204U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_CDM		(205U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_TQ_TDM		(206U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_NULL		(210U | PVR_LAGUNA_CMD_MAGIC_SHIFTED | \
						 PVR_LAGUNA_CCB_CMD_DM_BIT)
#define PVR_LAGUNA_CCB_CMD_TYPE_FENCE		(212U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_CCB_CMD_TYPE_UPDATE		(213U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_CCB_CMD_TYPE_RMW_UPDATE	(214U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_CCB_CMD_TYPE_FENCE_PR	(215U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)
#define PVR_LAGUNA_CCB_CMD_TYPE_PADDING		(221U | PVR_LAGUNA_CMD_MAGIC_SHIFTED)

/* DDK 25.3 Client CCB command header (16 bytes; no Rogue workest trailer). */
struct pvr_laguna_fwif_ccb_cmd_header {
	u32 cmd_type;
	u32 cmd_size;
	u32 ext_job_ref;
	u32 int_job_ref;
};

static_assert(sizeof(struct pvr_laguna_fwif_ccb_cmd_header) == 16);

/* DDK 25.3 Volcanic RGXFWIF_CMDCDM flags (at cmd_cdm + 0x40). */
#define PVR_LAGUNA_CDM_FLAG_WGP_CHECKSUM	BIT(0)
#define PVR_LAGUNA_CDM_FLAG_PREVENT_ALL_OVERLAP	BIT(1)
#define PVR_LAGUNA_CDM_FLAG_USRM_RECONFIG	BIT(3)
/*
 * BIT(4) -> CR 0x05b8 (written by Volcanic FW CDM kick; also set to 1 by FW
 * register clear and direct-stream compute kicks so top-level CDM streams do
 * not fetch a return address from CDM Stack State CR 0x0598 + 0x180).
 */
#define PVR_LAGUNA_CDM_FLAG_DIRECT_STREAM	BIT(4)

/*
 * Default Volcanic CR 0x1878 (TPU_TAG_CDM_CTRL) value: General heap base
 * plus 0x80 shifted right by 2 ((0x8000000000 + 0x80) >> 2).
 */
#define PVR_LAGUNA_TPU_TAG_CDM_CTRL_DEFAULT	0x2000000020ULL

/*
 * DDK 25.3 Volcanic RGXFWIF_CDM_REGISTERS (56 bytes, loaded at CMDCDM + 0x08).
 * Matches the live Volcanic firmware register-load order:
 *   +0x00: CR 0x17a8 (TPU_BORDER_COLOUR_TABLE_CDM)
 *   +0x08: CR 0x1878 (TPU_TAG_CDM_CTRL)
 *   +0x10: CR 0x04e8 (CDM_CTRL_STREAM_BASE)
 *   +0x18: CR 0x0598 (CDM_STACK_STATE_BASE_ADDR on Volcanic DXT-48-1536:
 *                     2048 B / 256 B-aligned GPU R/W scratchpad, raw 40-bit VA;
 *                     same offset as Rogue CDM_CB_QUEUE)
 *   +0x20: CDM_CONTEXT_LOAD_PDS1 (written via CR 0x04e0 on context load)
 *   +0x28: CR 0x0498 (CDM_CONTEXT_STATE_BASE_ADDR)
 *   +0x30: CR 0x04d0 (CDM_ITEM)
 */
struct pvr_laguna_fwif_cdm_regs {
	u64 tpu_border_colour_table;
	u64 tpu_tag_cdm_ctrl;
	u64 cdm_ctrl_stream_base;
	u64 cdm_cb_queue; /* CR 0x0598: Volcanic CDM Stack State base addr */
	u32 cdm_resume_pds1;
	u32 pad_24;
	u64 cdm_context_state_base_addr;
	u32 cdm_item;
	u32 pad_34;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cdm_regs) == 56);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_ctrl_stream_base) == 0x10);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_cb_queue) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_resume_pds1) == 0x20);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_context_state_base_addr) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_cdm_regs, cdm_item) == 0x30);

/*
 * DDK 25.3 Volcanic RGXFWIF_CMDCDM (120 bytes; 136 bytes / 0x88 with 16-byte
 * cCCB command header as DMA-loaded by the Volcanic firmware CDM kick path).
 */
struct pvr_laguna_fwif_cmd_cdm {
	u32 frame_num;
	u32 pad_04;
	struct pvr_laguna_fwif_cdm_regs regs;
	u32 flags;
	u32 num_shareds;
	u32 max_num_temp_regions;
	u32 usc_tasks_stride;
	u64 reserved_50;
	u32 wgp_checksum[8];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cmd_cdm) == 120);
static_assert(sizeof(struct pvr_laguna_fwif_ccb_cmd_header) +
	      sizeof(struct pvr_laguna_fwif_cmd_cdm) == 136);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, regs) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, flags) == 0x40);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, max_num_temp_regions) == 0x48);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, usc_tasks_stride) == 0x4c);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_cdm, wgp_checksum) == 0x58);

/*
 * RGXFWIF_CMDTDM, the TQ_TDM command of DDK 26.1 lga/production (0x38
 * bytes), as libsrv_um RGXTQSubmitTDM and TDMQueueTransfer build it.
 */
struct pvr_laguna_fwif_cmd_tdm {
	u32 frame_num;
	u32 pad_04;
	/* Context store buffer, 0x180 bytes per core. */
	u64 ctx_store_base;
	/* Stock writes 0x20 to both words. */
	u32 word_10[2];
	u64 ctrl_stream_base;
	u32 eot_pds_info;
	/* PDS code/data heap offsets of the end-of-tile program. */
	u32 eot_pds_code;
	u32 eot_pds_data;
	u32 pad_2c;
	u32 flags;
	u32 pad_34;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cmd_tdm) == 0x38);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_tdm, ctx_store_base) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_tdm, word_10) == 0x10);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_tdm, ctrl_stream_base) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_tdm, eot_pds_info) == 0x20);
static_assert(offsetof(struct pvr_laguna_fwif_cmd_tdm, flags) == 0x30);

#define PVR_LAGUNA_TDM_WORD_10			0x20U
#define PVR_LAGUNA_TDM_CTX_STORE_PER_CORE	0x180U
#define PVR_LAGUNA_TDM_FLAG_SINGLE_CORE		BIT(7)

/* DDK 25.3 Client CCB control structure size (32 bytes, RGXCreateCCB). */
#define PVR_LAGUNA_FWIF_CCCB_CTL_SIZE		32U

/*
 * DDK 25.3 Volcanic init config flags for Laguna (BVNC 71.2.2448.1212):
 *  - BIT(4):  POW_RASCALDUST (enable-firmware-managed-spu-power = 1)
 *  - BIT(6):  FBCDC_V3_1_EN (system FBCDC v3.1+ enabled)
 *  - BIT(10): pipelined datamasters init flag
 *  - 2 << 16: CTXSWITCH_PROFILE_MEDIUM
 * Note: BIT(2) (HWPERF_EN) stays clear while no HWPerf L1 buffer is allocated.
 */
#define PVR_LAGUNA_FWIF_INICFG_POW_RASCALDUST	BIT(4)
#define PVR_LAGUNA_FWIF_INICFG_FBCDC_V3_1_EN	BIT(6)
#define PVR_LAGUNA_FWIF_INICFG_PIPELINED_DM	BIT(10)
#define PVR_LAGUNA_FWIF_INICFG_DEFAULT		(PVR_LAGUNA_FWIF_INICFG_POW_RASCALDUST | \
						 PVR_LAGUNA_FWIF_INICFG_FBCDC_V3_1_EN | \
						 PVR_LAGUNA_FWIF_INICFG_PIPELINED_DM | \
						 (2U << 16))
#define PVR_LAGUNA_FWIF_OS_INICFG_DEFAULT	0x1fU
#define PVR_LAGUNA_ACTIVE_PM_LATENCY_MS		1U
#define PVR_LAGUNA_HWPERF_BVNC_FEATURE_FLAGS	0x0003c701U

/* DDK 25.3 OS-FW connection states in RGXFWIF_CONNECTION_CTL. */
#define PVR_LAGUNA_FW_CONN_OS_OFFLINE		0U
#define PVR_LAGUNA_FW_CONN_OS_READY		1U
#define PVR_LAGUNA_FW_CONN_OS_ACTIVE		2U

/* DDK 25.3 Volcanic MMU cache invalidation flags (_PrepareAndSubmitCacheCommand). */
#define PVR_LAGUNA_MMUCACHE_FLAGS_PT		0x1U
#define PVR_LAGUNA_MMUCACHE_FLAGS_PD		0x2U
#define PVR_LAGUNA_MMUCACHE_FLAGS_PC		0x4U
#define PVR_LAGUNA_MMUCACHE_FLAGS_CTX_ALL	0x800U
#define PVR_LAGUNA_MMUCACHE_FLAGS_INTERRUPT	0x4000000U

/* DDK 25.3 Volcanic Data Master IDs (matches RGXFWIF_DM). */
#define PVR_LAGUNA_DM_GP			0U
#define PVR_LAGUNA_DM_TDM			1U
#define PVR_LAGUNA_DM_GEOM			2U
#define PVR_LAGUNA_DM_3D			3U
#define PVR_LAGUNA_DM_CDM			4U
#define PVR_LAGUNA_DM_RAY			5U
#define PVR_LAGUNA_DM_MAX			9U

/* DDK 25.3 context compatibility flags. */
#define PVR_LAGUNA_CTX_COMPAT_HAS_DEFER_COUNT	BIT(1)

/* DDK 25.3 RGXFWIF_CLEANUP_TYPE (verified against RGXFWRequest*CleanUp). */
#define PVR_LAGUNA_CLEANUP_FWCOMMONCONTEXT	0U
#define PVR_LAGUNA_CLEANUP_HWRTDATA		1U
#ifdef CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41
#define PVR_LAGUNA_CLEANUP_HWRTDATA_AND_FL	2U
#define PVR_LAGUNA_CLEANUP_FREELIST		3U
#define PVR_LAGUNA_CLEANUP_ZSBUFFER		4U
#else
#define PVR_LAGUNA_CLEANUP_FREELIST		2U
#define PVR_LAGUNA_CLEANUP_ZSBUFFER		3U
#define PVR_LAGUNA_CLEANUP_HWRTDATA_AND_FL	4U
#endif

/* DDK 25.3 Volcanic 40-bit GPU execution heap bases passed in SYSINIT. */
#define PVR_LAGUNA_PDS_EXEC_BASE		0xDA00000000ULL
#define PVR_LAGUNA_USC_EXEC_BASE		0xE000000000ULL
#define PVR_LAGUNA_FBCDC_STATE_BASE		0xEC00000000ULL
#define PVR_LAGUNA_FBCDC_LARGE_STATE_BASE	0xEC40000000ULL
#define PVR_LAGUNA_PDS_INDIRECT_BASE		0xED00000000ULL
#define PVR_LAGUNA_TEXTURE_STATE_BASE		0xF000000000ULL

/* Laguna ARM arch-timer / GTC frequency (38.4 MHz). */
#define PVR_LAGUNA_GTC_FREQ_HZ			38400000U

/* Volcanic DXT-48-1536 SPU and RAC masks (2 SPUs, 2 RACs). */
#define PVR_LAGUNA_POW_UNITS_MASK		0x3U
#define PVR_LAGUNA_RAC_UNITS_MASK		0x3U

/* DDK 25.3 FW boot stage written to RGX_CR_SCRATCH14 (0x0870). */
#define PVR_LAGUNA_FW_BOOT_INIT_DONE		13U

/* Auxiliary FW structure sizes verified on ARM64 DDK 25.3 lga/production. */
#define PVR_LAGUNA_FWIF_HWRINFOBUF_SIZE		2464U
#define PVR_LAGUNA_FWIF_GPU_UTIL_FW_SIZE	10256U
#define PVR_LAGUNA_FWIF_HWPERFDATA_SIZE		40U
#define PVR_LAGUNA_FWIF_RUNTIME_HWPERFCFG_SIZE	(8 + 2 * sizeof(struct pvr_laguna_fwif_dma_addr))
#define PVR_LAGUNA_FWIF_HWPERF_CTL_SIZE		4096U
#define PVR_LAGUNA_FWIF_TRACE_BUF_DWORDS	4096U

/* DDK 25.3 HWRINFOBUF layout (2464 bytes total: 16x144 B records + 9 DMs). */
#define PVR_LAGUNA_HWRINFOBUF_MAX_ENTRIES	16U
#define PVR_LAGUNA_HWRINFOBUF_COUNTER_OFF	0x900U
#define PVR_LAGUNA_HWRINFOBUF_WRITE_IDX_OFF	0x904U
#define PVR_LAGUNA_HWRINFOBUF_LOCKUP_OFF	0x910U
#define PVR_LAGUNA_HWRINFOBUF_OVERRUN_OFF	0x934U
#define PVR_LAGUNA_HWRINFOBUF_REJECTED_OFF	0x958U

struct pvr_laguna_fwif_connection_ctl {
	u32 connection_fw_state;
	u32 connection_os_state;
	u32 alive_fw_token;
	u32 alive_os_token;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_connection_ctl) == 16);

struct pvr_laguna_fwif_ccb_ctl {
	u32 write_offset;
	u32 read_offset;
	u32 wrap_mask;
	u32 reserved;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_ccb_ctl) == 16);
static_assert(offsetof(struct pvr_laguna_fwif_ccb_ctl, read_offset) == 4);
static_assert(offsetof(struct pvr_laguna_fwif_ccb_ctl, wrap_mask) == 8);

struct pvr_laguna_fwif_osinit {
	u32 kernel_ccb_ctl;
	u32 kernel_ccb;
	u32 kernel_ccb_rtn_slots;
	u32 firmware_ccb_ctl;
	u32 firmware_ccb;
	u32 work_est_fw_ccb_ctl;
	u32 work_est_fw_ccb;
	u32 hwr_info_buf_ctl;
	u32 hwr_debug_dump_limit;
	u32 fw_os_data;
	u8 comp_checks[64];
	u8 multicore_info[8];
	u32 hwperf_data;
	u32 hwperf_runtime_cfg;
	u32 gpu_util_fw_ctl;
	u32 hwperf_ctl;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_osinit) == 128);
static_assert(offsetof(struct pvr_laguna_fwif_osinit, fw_os_data) == 0x24);
static_assert(offsetof(struct pvr_laguna_fwif_osinit, comp_checks) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_osinit, hwperf_data) == 0x70);
static_assert(offsetof(struct pvr_laguna_fwif_osinit, hwperf_ctl) == 0x7c);

struct pvr_laguna_fwif_dma_addr {
	u64 dev_addr;
#ifndef CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41
	u32 fw_addr;
	u32 pad_0c;
#endif
} __aligned(8);
#ifdef CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41
static_assert(sizeof(struct pvr_laguna_fwif_dma_addr) == 8);
#else
static_assert(sizeof(struct pvr_laguna_fwif_dma_addr) == 16);
static_assert(offsetof(struct pvr_laguna_fwif_dma_addr, fw_addr) == 8);
#endif

/* DDK 25.3 FW HWPerf data header (40 bytes, RGXSetupFirmware). */
struct pvr_laguna_fwif_hwperf_data {
	u32 ridx;
	u32 widx;
	u32 wrap_count;
	u32 buf_size;
	u32 drop_count;
	u32 reserved_14[3];
	u64 filter;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwperf_data) == PVR_LAGUNA_FWIF_HWPERFDATA_SIZE);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_data, buf_size) == 0x0c);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_data, filter) == 0x20);

/* DDK 25.3 FW HWPerf runtime config (40 bytes, META DMA addr at +0x18). */
struct pvr_laguna_fwif_hwperf_rtcfg {
	u64 reserved_00;
	struct pvr_laguna_fwif_dma_addr l1_buf_dma_addr;
	struct pvr_laguna_fwif_dma_addr hwperf_ctl_dma_addr;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwperf_rtcfg) ==
	      PVR_LAGUNA_FWIF_RUNTIME_HWPERFCFG_SIZE);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_rtcfg, l1_buf_dma_addr) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_hwperf_rtcfg, hwperf_ctl_dma_addr) ==
	      8 + sizeof(struct pvr_laguna_fwif_dma_addr));

struct pvr_laguna_fwif_opp {
	u32 voltage_uv;
	u32 frequency_hz;
	u32 level;
	u32 fabric_votes[3];
};

struct pvr_laguna_fwif_opp_info {
	struct pvr_laguna_fwif_opp opps[16];
	u32 min_opp;
	u32 max_opp;
};

static_assert(sizeof(struct pvr_laguna_fwif_opp) == 24);
static_assert(sizeof(struct pvr_laguna_fwif_opp_info) == 392);

struct pvr_laguna_fwif_sysinit {
	u64 fault_phys_addr;
	u64 pds_exec_base;
	u64 usc_exec_base;
	u64 fbcdc_state_table_base;
	u64 fbcdc_large_state_table_base;
	u64 texture_heap_base;
	u64 pds_indirect_heap_base;
	u64 customer_reg_base;
	u64 uvbrm_num_regions[2];
	u32 tpu_trilinear_frac_mask[5];
	u32 pad_64;
	u32 usrm_num_regions[5];
	u32 pad_7c;
	u64 clk_ctrl0;
	u64 clk_ctrl1;
	u32 clk_ctrl2;
	u32 filter_flags;
	u32 runtime_cfg;
	u32 trace_buf_ctl;
	u32 fw_sys_data;
	u32 reg_cfg;
	u32 counter_dump_buf;
	u32 counter_dump_size_dwords;
	u32 align_checks;
	u32 initial_core_clock_speed;
	u32 initial_soc_clock_speed;
	u32 initial_active_pm_latency_ms;
	u8 firmware_started;
	u8 pad_c1[3];
	u8 remap_tables[132];
	u32 marker_val;
	u32 firmware_started_timestamp;
	struct pvr_laguna_fwif_dma_addr coremem_data_store;
	u32 firmware_perf;
	u32 pad_after_perf;
	struct pvr_laguna_fwif_opp_info opp_info;
	u32 opp_reserved;
	u32 gpio_validation_mode;
	u8 bvnc_km_feature_flags[192];
#ifdef CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41
	u64 uvb_spill_mem_ctx_cat_base;
#endif
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_sysinit) == 952);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, clk_ctrl0) == 0x80);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, runtime_cfg) == 0x98);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, trace_buf_ctl) == 0x9c);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, fw_sys_data) == 0xa0);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, align_checks) == 0xb0);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, firmware_started) == 0xc0);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, marker_val) == 0x148);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, coremem_data_store) == 0x150);
#ifdef CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, firmware_perf) == 0x158);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, opp_info) == 0x160);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, gpio_validation_mode) == 0x2ec);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, bvnc_km_feature_flags) == 0x2f0);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, uvb_spill_mem_ctx_cat_base) == 0x3b0);
#else
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, firmware_perf) == 0x160);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, opp_info) == 0x168);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, gpio_validation_mode) == 0x2f4);
static_assert(offsetof(struct pvr_laguna_fwif_sysinit, bvnc_km_feature_flags) == 0x2f8);
#endif

struct pvr_laguna_fwif_osdata {
	u32 fw_os_config_flags;
	u8 reserved_04[0x22c];
	u32 interrupt_count;
	u32 kccb_cmds_executed;
	u32 power_sync;
	u8 reserved_23c[0x204];
#ifdef CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41
	u64 uvb_spill_mem_ctx_cat_base;
#endif
} __aligned(8);
#ifdef CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41
static_assert(offsetof(struct pvr_laguna_fwif_osdata, uvb_spill_mem_ctx_cat_base) == 0x440);
static_assert(sizeof(struct pvr_laguna_fwif_osdata) == 1096);
#else
static_assert(sizeof(struct pvr_laguna_fwif_osdata) == 1088);
#endif
static_assert(offsetof(struct pvr_laguna_fwif_osdata, interrupt_count) == 0x230);
static_assert(offsetof(struct pvr_laguna_fwif_osdata, kccb_cmds_executed) == 0x234);
static_assert(offsetof(struct pvr_laguna_fwif_osdata, power_sync) == 0x238);

#define PVR_LAGUNA_FWFAULTINFO_MAX		8U

struct pvr_laguna_fwif_fault_info {
	u64 cr_timer;
	u64 os_timer;
	u64 data;
	char assert_path[200];
	char assert_info[200];
	u32 line_num;
	u32 pad_1ac;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fault_info) == 0x1b0);
static_assert(offsetof(struct pvr_laguna_fwif_fault_info, assert_path) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_fault_info, assert_info) == 0xe0);
static_assert(offsetof(struct pvr_laguna_fwif_fault_info, line_num) == 0x1a8);

struct pvr_laguna_fwif_sysdata {
	u32 config_flags;
	u32 config_flags_ext;
	u32 pow_state;
	u8 reserved_0c[0x24];
	struct pvr_laguna_fwif_fault_info fault_info[PVR_LAGUNA_FWFAULTINFO_MAX];
	u32 fw_faults;
	u32 cr_poll_addr;
	u32 cr_poll_mask;
	u8 reserved_dbc[0x2c];
	u32 hwr_state_flags;
	u8 reserved_dec[0x144];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_sysdata) == 3888);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, pow_state) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, fault_info) == 0x30);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, fw_faults) == 0xdb0);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, cr_poll_addr) == 0xdb4);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, cr_poll_mask) == 0xdb8);
static_assert(offsetof(struct pvr_laguna_fwif_sysdata, hwr_state_flags) == 0xde8);

struct pvr_laguna_fwif_runtime_cfg {
	u32 active_pm_latency_ms;
	u32 reserved_04;
	u8 active_pm_latency_persistant;
	u8 pad_09[3];
	u32 core_clock_speed;
	u32 soc_clock_speed;
	u32 pow_units_state;
	u32 rac_units_state;
	u32 reserved_1c;
	u32 hcs_deadline_ms;
	u32 wdg_period_us;
	u8 reserved_28[0x70];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_runtime_cfg) == 152);
static_assert(offsetof(struct pvr_laguna_fwif_runtime_cfg, core_clock_speed) == 0x0c);
static_assert(offsetof(struct pvr_laguna_fwif_runtime_cfg, pow_units_state) == 0x14);
static_assert(offsetof(struct pvr_laguna_fwif_runtime_cfg, hcs_deadline_ms) == 0x20);

struct pvr_laguna_fwif_tracebuf_space {
	u32 trace_pointer;
	u32 wrap_count;
	u32 trace_buffer_fw_addr;
	u32 pad_0c;
	char assert_path[200];
	char assert_info[200];
	u32 assert_line;
	u32 assert_pad;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_tracebuf_space) == 424);

struct pvr_laguna_fwif_hwr_info {
	u32 data[8];
	u64 cr_timer;
	u64 os_timer;
	u32 frame_num;
	u32 pid;
	u32 active_hwr_cmd;
	u32 hwr_number;
	u32 cr_event_status;
	u32 recovery_flags;
	u32 hwr_type;
	u32 dm;
	u32 core_id;
	u32 pad_54;
	u64 cr_timer_start;
	u32 reserved_60[6];
	char proc_name[16];
	u32 cr_0768;
	u32 cr_0648;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwr_info) == 0x90);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, cr_event_status) == 0x40);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, recovery_flags) == 0x44);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, hwr_type) == 0x48);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, dm) == 0x4c);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, proc_name) == 0x78);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, cr_0768) == 0x88);
static_assert(offsetof(struct pvr_laguna_fwif_hwr_info, cr_0648) == 0x8c);

struct pvr_laguna_fwif_hwrinfobuf {
	struct pvr_laguna_fwif_hwr_info hwr_info[PVR_LAGUNA_HWRINFOBUF_MAX_ENTRIES];
	u32 hwr_counter;
	u32 write_index;
	u32 dd_req;
	u32 reserved_90c;
	u32 dm_lockup_cnt[PVR_LAGUNA_DM_MAX];
	u32 dm_overrun_cnt[PVR_LAGUNA_DM_MAX];
	u32 dm_rejected_cnt[PVR_LAGUNA_DM_MAX];
	u32 reserved_97c[PVR_LAGUNA_DM_MAX];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_hwrinfobuf) == PVR_LAGUNA_FWIF_HWRINFOBUF_SIZE);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, hwr_counter) ==
	      PVR_LAGUNA_HWRINFOBUF_COUNTER_OFF);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, write_index) ==
	      PVR_LAGUNA_HWRINFOBUF_WRITE_IDX_OFF);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, dm_lockup_cnt) ==
	      PVR_LAGUNA_HWRINFOBUF_LOCKUP_OFF);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, dm_overrun_cnt) ==
	      PVR_LAGUNA_HWRINFOBUF_OVERRUN_OFF);
static_assert(offsetof(struct pvr_laguna_fwif_hwrinfobuf, dm_rejected_cnt) ==
	      PVR_LAGUNA_HWRINFOBUF_REJECTED_OFF);

/* RGXFWIF_HWRTDATA, lga/production in DDK 25.3 and 26.1. */
struct pvr_laguna_fwif_hwrtdata {
	u64 catalogues[10];
	u64 pm_render_state;
	u32 freelists[2];
	u32 freelist_hwr_snapshot[2];
	u8 needs_reset;
	u32 flags;
	u32 state;
	struct {
		u32 render_target_index;
		u32 current_render_target;
		u32 valid_render_targets;
		u32 partial_renders;
		u32 active_render_targets;
		u32 max_rts;
		u32 flags;
	} __aligned(8) rta;
	u64 tail_ptrs;
	u32 owner_geom;

	/* Firmware cleanup counters occupy a dedicated cache line. */
	u64 cleanup_state __aligned(64);
} __aligned(64);

#define PVR_LAGUNA_HWRT_DISCARD_DUE_TO_HWR BIT(11)
#define PVR_LAGUNA_HWRT_UNUSED BIT(12)

static_assert(sizeof(struct pvr_laguna_fwif_hwrtdata) == 256);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata, pm_render_state) == 0x50);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata, freelists) == 0x58);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata, freelist_hwr_snapshot) == 0x60);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata, flags) == 0x6c);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata, state) == 0x70);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata, rta) == 0x78);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata, tail_ptrs) == 0x98);
static_assert(offsetof(struct pvr_laguna_fwif_hwrtdata, cleanup_state) == 0xc0);

/* RGXFWIF_FREELIST in the non-interactive Laguna production firmware. */
struct pvr_laguna_fwif_freelist {
	u64 freelist_dev_addr;
	u64 state_dev_addr;
	u64 last_grow_dev_addr;
	u32 max_pages;
	u32 grow_pages;
	u32 current_pages;
	u32 pad_24;
	u64 freelist_id;
	u8 grow_pending;
	u8 pad_31[3];
	u32 ready_pages;
	u32 freelist_flags;
	u8 update_pending;
	u8 pad_3d[3];
	u32 update_new_pages;
	u32 update_new_ready_pages;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_freelist) == 72);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, state_dev_addr) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, last_grow_dev_addr) == 0x10);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, max_pages) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, freelist_id) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, ready_pages) == 0x34);
static_assert(offsetof(struct pvr_laguna_fwif_freelist, update_new_pages) == 0x40);

/* RGX_PM_RENDERSTATE_BUFFER on DXT-48-1536, placed at a 256-byte stride. */
struct pvr_laguna_pm_render_state {
	u32 reserved0[2];
	u64 mlist_base;
	u32 reserved1[2];
	u64 vheap_base; /* Used by the 25.3 ABI. */
	u32 reserved2[38];
};
static_assert(sizeof(struct pvr_laguna_pm_render_state) == 184);
static_assert(offsetof(struct pvr_laguna_pm_render_state, mlist_base) == 8);
static_assert(offsetof(struct pvr_laguna_pm_render_state, vheap_base) == 24);

struct pvr_laguna_pm_freelist_state {
	u64 base_and_flags;
	u32 stack_top;
	u32 page_status;
	u32 mmu_page_status;
	u32 reserved[3];
};
static_assert(sizeof(struct pvr_laguna_pm_freelist_state) == 32);

struct pvr_laguna_fwif_tracebuf {
	u32 log_type;
	u32 pad_04;
	struct pvr_laguna_fwif_tracebuf_space tracebuf;
	u32 tracebuf_size_in_dwords;
	u32 tracebuf_flags;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_tracebuf) == 440);
static_assert(offsetof(struct pvr_laguna_fwif_tracebuf, tracebuf) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_tracebuf, tracebuf_size_in_dwords) == 0x1b0);

struct pvr_laguna_kccb_cmd_kick {
	u32 context_fw_addr;
	u32 cwoff_update;
	u32 cwrap_mask_update;
	u32 num_cleanup_ctl;
	u32 cleanup_ctl[3];
};

static_assert(sizeof(struct pvr_laguna_kccb_cmd_kick) == 28);

/* Production DDK 26.1 has no per-kick workload-estimation word. */
struct pvr_laguna_kccb_cmd_combined_kick {
	struct pvr_laguna_kccb_cmd_kick ta;
	struct pvr_laguna_kccb_cmd_kick frag;
};

static_assert(offsetof(struct pvr_laguna_kccb_cmd_combined_kick, frag) == 28);
static_assert(sizeof(struct pvr_laguna_kccb_cmd_combined_kick) == 56);

struct pvr_laguna_kccb_cmd_mmucache {
	u32 cache_flags;
	u32 mmu_cache_sync_fw_addr;
	u32 mmu_cache_sync_update_value;
};

static_assert(sizeof(struct pvr_laguna_kccb_cmd_mmucache) == 12);

struct pvr_laguna_kccb_cmd_cleanup {
	u32 cleanup_type;
	u32 resource_fw_addr;
};

struct pvr_laguna_kccb_cmd_freelist_grow {
	u32 freelist_fw_addr;
	u32 delta_pages;
	u32 new_pages;
	u32 ready_pages;
};
static_assert(sizeof(struct pvr_laguna_kccb_cmd_freelist_grow) == 16);

#define PVR_LAGUNA_RECONSTRUCT_MAX 12
#define PVR_LAGUNA_RECONSTRUCT_FAILED BIT_ULL(63)

struct pvr_laguna_kccb_cmd_fl_reconstruct {
	u32 freelist_count;
	u32 padding;
	u64 freelist_ids[PVR_LAGUNA_RECONSTRUCT_MAX];
};
static_assert(sizeof(struct pvr_laguna_kccb_cmd_fl_reconstruct) == 104);
static_assert(offsetof(struct pvr_laguna_kccb_cmd_fl_reconstruct, freelist_ids) == 8);

struct pvr_laguna_kccb_cmd_pow {
	u32 pow_type;
	u32 arg0;
	u32 arg1;
};

struct pvr_laguna_fwif_kccb_cmd {
	u32 cmd_type;
	u32 kccb_flags;
	union {
		struct pvr_laguna_kccb_cmd_kick kick;
		struct pvr_laguna_kccb_cmd_combined_kick combined;
		struct pvr_laguna_kccb_cmd_mmucache mmucache;
		struct pvr_laguna_kccb_cmd_cleanup cleanup;
		struct pvr_laguna_kccb_cmd_pow pow;
		struct pvr_laguna_kccb_cmd_freelist_grow fl_grow;
		struct pvr_laguna_kccb_cmd_fl_reconstruct fl_reconstruct;
		u8 raw[104];
	} data __aligned(8);
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_kccb_cmd) == 112);
static_assert(offsetof(struct pvr_laguna_fwif_kccb_cmd, data) == 8);

struct pvr_laguna_fwif_fwccb_zsbuf {
	u32 zs_buffer_id;
} __aligned(8);

/* Production FW reports device-wide freelist IDs, including the HWR epoch
 * in reconstruction requests. Each command carries at most 12 IDs.
 */
struct pvr_laguna_fwif_fwccb_fl_grow {
	u64 freelist_id;
} __aligned(8);

struct pvr_laguna_fwif_fwccb_fl_reconstruct {
	u32 freelist_count;
	u32 hwr_counter;
	u64 freelist_ids[PVR_LAGUNA_RECONSTRUCT_MAX];
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwccb_fl_reconstruct) == 104);
static_assert(offsetof(struct pvr_laguna_fwif_fwccb_fl_reconstruct, freelist_ids) == 8);

struct pvr_laguna_fwif_fwccb_ctx_reset {
	u32 server_common_context_id;
	u32 reset_reason;
	u32 dm;
	u32 reset_job_ref;
	u32 flags;
	u32 pad_14;
	u64 pc_address;
	u64 mmu_status[2];
} __aligned(8);

#define PVR_LAGUNA_FWCCB_STAT_PARTIAL_RENDERS 1U
struct pvr_laguna_fwif_fwccb_update_stats {
	u32 element_to_update;
	u32 pid_owner;
	s32 adjustment_value;
} __aligned(8);
static_assert(offsetof(struct pvr_laguna_fwif_fwccb_update_stats, pid_owner) == 4);
static_assert(offsetof(struct pvr_laguna_fwif_fwccb_update_stats, adjustment_value) == 8);

struct pvr_laguna_fwif_fwccb_coreclk {
	u32 core_clk_rate;
} __aligned(8);

struct pvr_laguna_fwif_fwccb_fw_pf {
	u64 fw_fault_addr;
} __aligned(8);

struct pvr_laguna_fwif_fwccb_cmd {
	u32 cmd_type;
	u32 fwccb_flags;
	union {
		struct pvr_laguna_fwif_fwccb_zsbuf zsbuf;
		struct pvr_laguna_fwif_fwccb_fl_grow fl_grow;
		struct pvr_laguna_fwif_fwccb_fl_reconstruct fl_reconstruct;
		struct pvr_laguna_fwif_fwccb_ctx_reset ctx_reset;
		struct pvr_laguna_fwif_fwccb_update_stats update_stats;
		struct pvr_laguna_fwif_fwccb_coreclk coreclk;
		struct pvr_laguna_fwif_fwccb_fw_pf fw_pf;
		u8 raw[104];
	} data __aligned(8);
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwccb_cmd) == 112);
static_assert(offsetof(struct pvr_laguna_fwif_fwccb_cmd, data) == 8);

/* DDK 25.3 Volcanic RGXFWIF_FWMEMCONTEXT (DUAL_MEMCTX enabled on 71.2.2448.1212). */
struct pvr_laguna_fwif_fwmemcontext {
	u64 pc_dev_paddr;
	u32 page_cat_base_reg_set;
	u32 breakpoint_addr;
	u32 bp_handler_addr;
	u32 breakpoint_ctl;
	u64 fbc_state_id_mask;
	u64 spill_addr;
	u32 fw_mem_ctx_flags;
	u8 cross_dm_wait_sync_update[PVR_LAGUNA_DM_MAX];
	u8 pad_35[3];
	u64 pc_pm_dev_paddr;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwmemcontext) == 64);
static_assert(offsetof(struct pvr_laguna_fwif_fwmemcontext, page_cat_base_reg_set) == 0x08);
static_assert(offsetof(struct pvr_laguna_fwif_fwmemcontext, fbc_state_id_mask) == 0x18);
static_assert(offsetof(struct pvr_laguna_fwif_fwmemcontext, fw_mem_ctx_flags) == 0x28);
static_assert(offsetof(struct pvr_laguna_fwif_fwmemcontext, pc_pm_dev_paddr) == 0x38);

/* DDK 25.3/26.1 suspend state for the single geometry core on Laguna. */
struct pvr_laguna_fwif_geomctx_state {
	u64 dce_cmd0;
	u32 dce_cmd1;
	u32 dce_write;
	u64 dce_draw[2];
	u64 enabled_units_mask;
	u32 gta_so_prim[4];
	u16 current_idx;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_geomctx_state) == 64);
static_assert(offsetof(struct pvr_laguna_fwif_geomctx_state, current_idx) == 56);

struct pvr_laguna_fwif_fragctx_state {
	u32 flags;
	/* One IPP resume register and two pipes per ISP, three ISPs on each of two SPUs. */
	u64 isp_store[1 + 2 * 3 * 2];
} __aligned(8);
static_assert(offsetof(struct pvr_laguna_fwif_fragctx_state, isp_store) == 8);
static_assert(sizeof(struct pvr_laguna_fwif_fragctx_state) == 112);

/* DDK 25.3 Volcanic RGXFWIF_COMPUTECTX_STATE. */
struct pvr_laguna_fwif_computectx_state {
	u32 ctx_state_flags;
	u32 pad_04;
	u64 enabled_units_mask;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_computectx_state) == 16);
static_assert(offsetof(struct pvr_laguna_fwif_computectx_state, enabled_units_mask) == 0x08);

/* DDK 25.3 Volcanic RGXFWIF_CDM_REGISTERS_CSWITCH (SUPPORT_TRUSTED_DEVICE). */
struct pvr_laguna_fwif_cdm_regs_cswitch {
	u64 cdm_context_pds0;
	u64 cdm_context_pds1;
	u64 cdm_terminate_pds;
	u64 cdm_terminate_pds1;
	u64 cdm_resume_pds0;
	u64 cdm_context_pds0_b;
	u64 cdm_resume_pds0_b;
	u64 cdm_context_secure_pds0;
	u64 cdm_context_secure_pds0_b;
	u64 cdm_resume_secure_pds0;
	u64 cdm_resume_secure_pds0_b;
	u64 reserved_58;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_cdm_regs_cswitch) == 96);

/* DDK 25.3 Volcanic RGXFWIF_FWCOMMONCONTEXT (488 bytes on lga/production). */
struct pvr_laguna_fwif_fwcommoncontext {
	u32 cccb_ctl_fw_addr;
	u32 cccb_fw_addr;
	struct pvr_laguna_fwif_dma_addr ccb_meta_dma_addr;
	u32 context_state_fw_addr;
	u32 fw_com_ctx_flags;
	s32 priority;
	u32 priority_seq_num;
	u32 rf_cmd_fw_addr;
	u32 compat_flags;
	s32 stats_num_stores;
	u32 pad_34;
	u32 buf_stalled_node[2];
	u64 cbuf_queue_ctrl_addr;
	u64 robustness_address;
	u32 max_deadline_ms;
	u8 read_offset_needs_reset;
	u8 pad_55[3];
	u32 waiting_node[2];
	u32 run_node[2];
	u32 last_failed_ufo[2];
	u32 fw_mem_context_fw_addr;
	u32 server_common_context_id;
	u32 pid;
	u32 pipelined_kicks;
	char proc_name[16];
	u32 defer_count;
	u8 cancel_and_flags[0x44];
	u32 uid;
	u32 cross_dm_update_cmd_offset;
	u32 cross_dm_task_cmd_offset;
	u32 work_est_ccb_submitted;
	u32 dm;
	u32 unpause_dm;
	union {
		struct {
			s32 oom_count;
			u8 oom_disabled;
			u64 dce_state_base;
			u64 ta_state_base;
		} geom;
		struct {
			s32 partial_render_count;
			u8 ipp_needs_reset;
			u8 secure_ipp_needs_reset;
			u64 ipp_context_addr;
			u64 secure_ipp_context_addr;
		} frag;
		struct {
			struct pvr_laguna_fwif_cdm_regs_cswitch ctxswitch_regs;
			u32 wgp_checksum[8];
		} comp;
		u8 raw[248];
	} dm_specific __aligned(8);
} __aligned(8);
/* Fixed bytes in the context plus the ABI-specific DMA descriptor. */
#define PVR_LAGUNA_CTX_OFFSET(n)	((n) + sizeof(struct pvr_laguna_fwif_dma_addr))
#define PVR_LAGUNA_FWCOMMONCONTEXT_SIZE	PVR_LAGUNA_CTX_OFFSET(472)
static_assert(sizeof(struct pvr_laguna_fwif_fwcommoncontext) == PVR_LAGUNA_FWCOMMONCONTEXT_SIZE);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, cccb_fw_addr) == 0x04);
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, context_state_fw_addr) ==
	      PVR_LAGUNA_CTX_OFFSET(0x8));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, priority) ==
	      PVR_LAGUNA_CTX_OFFSET(0x10));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, rf_cmd_fw_addr) ==
	      PVR_LAGUNA_CTX_OFFSET(0x18));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, compat_flags) ==
	      PVR_LAGUNA_CTX_OFFSET(0x1c));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, robustness_address) ==
	      PVR_LAGUNA_CTX_OFFSET(0x38));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, max_deadline_ms) ==
	      PVR_LAGUNA_CTX_OFFSET(0x40));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, run_node) ==
	      PVR_LAGUNA_CTX_OFFSET(0x50));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, fw_mem_context_fw_addr) ==
	      PVR_LAGUNA_CTX_OFFSET(0x60));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, server_common_context_id) ==
	      PVR_LAGUNA_CTX_OFFSET(0x64));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, pid) ==
	      PVR_LAGUNA_CTX_OFFSET(0x68));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, proc_name) ==
	      PVR_LAGUNA_CTX_OFFSET(0x70));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, uid) ==
	      PVR_LAGUNA_CTX_OFFSET(0xc8));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, dm) ==
	      PVR_LAGUNA_CTX_OFFSET(0xd8));
static_assert(offsetof(struct pvr_laguna_fwif_fwcommoncontext, dm_specific.comp.ctxswitch_regs) ==
	      PVR_LAGUNA_CTX_OFFSET(0xe0));

struct pvr_laguna_fwif_fwcomputecontext {
	struct pvr_laguna_fwif_fwcommoncontext cdm_context;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwcomputecontext) == PVR_LAGUNA_FWCOMMONCONTEXT_SIZE);

struct pvr_laguna_fwif_fwrendercontext {
	struct pvr_laguna_fwif_fwcommoncontext geom_context;
	struct pvr_laguna_fwif_fwcommoncontext frag_context;
} __aligned(8);
static_assert(offsetof(struct pvr_laguna_fwif_fwrendercontext,
		       geom_context.dm_specific.geom.dce_state_base) == PVR_LAGUNA_CTX_OFFSET(232));
static_assert(offsetof(struct pvr_laguna_fwif_fwrendercontext,
		       frag_context.dm_specific.frag.ipp_context_addr) ==
	      PVR_LAGUNA_FWCOMMONCONTEXT_SIZE + PVR_LAGUNA_CTX_OFFSET(232));
static_assert(sizeof(struct pvr_laguna_fwif_fwrendercontext) ==
	      2 * PVR_LAGUNA_FWCOMMONCONTEXT_SIZE);
static_assert(offsetof(struct pvr_laguna_fwif_fwrendercontext, frag_context) ==
	      PVR_LAGUNA_FWCOMMONCONTEXT_SIZE);

struct pvr_laguna_fwif_fwtransfercontext {
	struct pvr_laguna_fwif_fwcommoncontext tdm_context;
} __aligned(8);
static_assert(sizeof(struct pvr_laguna_fwif_fwtransfercontext) == PVR_LAGUNA_FWCOMMONCONTEXT_SIZE);

/* DDK 25.3 KM alignment check table (28 KM values + UM placeholder). */
#define PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT	28U
#define PVR_LAGUNA_ALIGN_CHECKS_UM_MAX		128U
#define PVR_LAGUNA_ALIGN_CHECKS_TOTAL_SIZE \
	((PVR_LAGUNA_ALIGN_CHECKS_KM_COUNT + PVR_LAGUNA_ALIGN_CHECKS_UM_MAX + 2U) * sizeof(u32))

#endif /* PVR_LAGUNA_FWIF_H */
