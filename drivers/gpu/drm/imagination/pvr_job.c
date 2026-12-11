// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#include "pvr_context.h"
#include "pvr_device.h"
#include "pvr_drv.h"
#include "pvr_gem.h"
#include "pvr_hwrt.h"
#include "pvr_job.h"
#include "pvr_laguna.h"
#include "pvr_mmu.h"
#include "pvr_power.h"
#include "pvr_rogue_heap_config.h"
#include "pvr_rogue_fwif.h"
#include "pvr_rogue_fwif_client.h"
#include "pvr_stream.h"
#include "pvr_stream_defs.h"
#include "pvr_sync.h"
#include "pvr_trace.h"
#include "pvr_vm.h"

#include <drm/drm_drv.h>
#include <drm/drm_exec.h>
#include <drm/drm_gem.h>
#include <linux/bitfield.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <uapi/drm/pvr_drm.h>

static void pvr_job_destroy(struct pvr_job *job)
{
	xa_erase(&job->pvr_dev->job_ids, job->id);

	pvr_hwrt_data_put(job->hwrt);

	WARN_ON(job->paired_job);
	pvr_job_put(job->group_full);

	pvr_queue_job_cleanup(job);
	pvr_job_release_pm_ref(job);
	/* Laguna free_job can hold the final reference after file close.
	 * Context teardown stops and drains the scheduler that called us.
	 */
	if (job->ctx && job->pvr_dev->laguna) {
		pvr_vm_job_put(job->ctx->vm_ctx);
		pvr_context_put_deferred(job->ctx);
	} else {
		pvr_context_put(job->ctx);
	}

	kfree(job->cmd);
	kfree(job);
}

static void pvr_job_retire_work(struct work_struct *work)
{
	struct pvr_job *job = container_of(work, struct pvr_job, retire_work);
	struct drm_device *drm = from_pvr_device(job->pvr_dev);

	pvr_job_destroy(job);
	drm_dev_put(drm);
}

static void pvr_job_release(struct kref *kref)
{
	struct pvr_job *job = container_of(kref, struct pvr_job, ref_count);
	struct pvr_device *dev = job->pvr_dev;

	if (dev->laguna && job->fw_published && !READ_ONCE(job->fw_retired)) {
		/* Hand ownership to the STOP path. The power controller must be
		 * able to attempt quiescence even if the scheduler cancelled the
		 * last user. The job still owns its ID, context, HWRT and BO refs.
		 */
		might_sleep();
		pvr_job_release_pm_ref(job);
		mutex_lock(&dev->kccb.ccb.lock);
		if (job->kick_epoch == dev->laguna->quiesce_epoch) {
			/* Bound retention to jobs already admitted. The regular
			 * restart budget still applies; an idle suspend also
			 * supplies quiescence if recovery was rate-limited.
			 */
			if (!dev->laguna->client_kicks_closed) {
				dev->laguna->client_kicks_closed = true;
				pvr_laguna_schedule_restart(dev);
			}
			drm_dev_get(from_pvr_device(dev));
			INIT_WORK(&job->retire_work, pvr_job_retire_work);
			list_add_tail(&job->retire_node, &dev->laguna->unretired_jobs);
			mutex_unlock(&dev->kccb.ccb.lock);
			return;
		}
		mutex_unlock(&dev->kccb.ccb.lock);
	}
	pvr_job_destroy(job);
}

/* Only after POW_OFF ACK, POW_OFF state and STOP ACK, with client kicks
 * still closed. Final puts can take VM and PM locks, so run them off the
 * reset/suspend call stack.
 */
void pvr_job_laguna_quiesced(struct pvr_device *dev)
{
	struct pvr_job *job, *next;
	LIST_HEAD(retired);

	mutex_lock(&dev->kccb.ccb.lock);
	dev->laguna->quiesce_epoch++;
	list_splice_init(&dev->laguna->unretired_jobs, &retired);
	mutex_unlock(&dev->kccb.ccb.lock);

	list_for_each_entry_safe(job, next, &retired, retire_node) {
		list_del(&job->retire_node);
		queue_work(dev->sched_wq, &job->retire_work);
	}
}

/**
 * pvr_job_put() - Release reference on job
 * @job: Target job.
 */
void
pvr_job_put(struct pvr_job *job)
{
	if (job)
		kref_put(&job->ref_count, pvr_job_release);
}

/**
 * pvr_job_process_stream() - Build job FW structure from stream
 * @pvr_dev: Device pointer.
 * @cmd_defs: Stream definition.
 * @stream: Pointer to command stream.
 * @stream_size: Size of command stream, in bytes.
 * @job: Pointer to job.
 *
 * The job owns the command buffer, including on a stream parsing error.
 *
 * Returns:
 *  * 0 on success,
 *  * -%ENOMEM on out of memory, or
 *  * -%EINVAL on malformed stream.
 */
static int
pvr_job_process_stream(struct pvr_device *pvr_dev, const struct pvr_stream_cmd_defs *cmd_defs,
		       void *stream, u32 stream_size, struct pvr_job *job)
{
	job->cmd = kzalloc(cmd_defs->dest_size, GFP_KERNEL);
	if (!job->cmd)
		return -ENOMEM;

	job->cmd_len = cmd_defs->dest_size;

	return pvr_stream_process(pvr_dev, cmd_defs, stream, stream_size, job->cmd);
}

static int pvr_fw_cmd_init(struct pvr_device *pvr_dev, struct pvr_job *job,
			   const struct pvr_stream_cmd_defs *stream_def,
			   u64 stream_userptr, u32 stream_len)
{
	void *stream;
	int err;

	stream = memdup_user(u64_to_user_ptr(stream_userptr), stream_len);
	if (IS_ERR(stream))
		return PTR_ERR(stream);

	err = pvr_job_process_stream(pvr_dev, stream_def, stream, stream_len, job);

	kfree(stream);
	return err;
}

static u32
convert_geom_flags(u32 in_flags)
{
	u32 out_flags = 0;

	if (in_flags & DRM_PVR_SUBMIT_JOB_GEOM_CMD_FIRST)
		out_flags |= ROGUE_GEOM_FLAGS_FIRSTKICK;
	if (in_flags & DRM_PVR_SUBMIT_JOB_GEOM_CMD_LAST)
		out_flags |= ROGUE_GEOM_FLAGS_LASTKICK;
	if (in_flags & DRM_PVR_SUBMIT_JOB_GEOM_CMD_SINGLE_CORE)
		out_flags |= ROGUE_GEOM_FLAGS_SINGLE_CORE;

	return out_flags;
}

static u32
convert_frag_flags(u32 in_flags)
{
	u32 out_flags = 0;

	if (in_flags & DRM_PVR_SUBMIT_JOB_FRAG_CMD_SINGLE_CORE)
		out_flags |= ROGUE_FRAG_FLAGS_SINGLE_CORE;
	if (in_flags & DRM_PVR_SUBMIT_JOB_FRAG_CMD_DEPTHBUFFER)
		out_flags |= ROGUE_FRAG_FLAGS_DEPTHBUFFER;
	if (in_flags & DRM_PVR_SUBMIT_JOB_FRAG_CMD_STENCILBUFFER)
		out_flags |= ROGUE_FRAG_FLAGS_STENCILBUFFER;
	if (in_flags & DRM_PVR_SUBMIT_JOB_FRAG_CMD_PREVENT_CDM_OVERLAP)
		out_flags |= ROGUE_FRAG_FLAGS_PREVENT_CDM_OVERLAP;
	if (in_flags & DRM_PVR_SUBMIT_JOB_FRAG_CMD_SCRATCHBUFFER)
		out_flags |= ROGUE_FRAG_FLAGS_SCRATCHBUFFER;
	if (in_flags & DRM_PVR_SUBMIT_JOB_FRAG_CMD_GET_VIS_RESULTS)
		out_flags |= ROGUE_FRAG_FLAGS_GET_VIS_RESULTS;
	if (in_flags & DRM_PVR_SUBMIT_JOB_FRAG_CMD_DISABLE_PIXELMERGE)
		out_flags |= ROGUE_FRAG_FLAGS_DISABLE_PIXELMERGE;

	return out_flags;
}

#define PVR_LAGUNA_FRAG_STREAM_BYTES	380U
#define PVR_LAGUNA_ZLS_STREAM_BYTES	(PVR_LAGUNA_FRAG_STREAM_BYTES + sizeof(u32) + 3 * sizeof(u64))
#define PVR_LAGUNA_FRAG1_ZLS_WORDS	(BIT(29) | BIT(0))
#define PVR_LAGUNA_GEOM_MAIN_BYTES	44U
#define PVR_LAGUNA_GEOM_STREAM_BYTES	(PVR_LAGUNA_GEOM_MAIN_BYTES + 3 * sizeof(u32))

/* LGA1 is the Mesa extension for BVNC 71.2.2448.1212. The main stream
 * ends at 44, followed by a type-1 header and two DWORD counts.
 */
static int pvr_laguna_pack_geom(struct pvr_job *job, void *stream, u32 len,
				struct pvr_laguna_cmd_ta *ta)
{
	const struct pvr_hwrt_data *rt = job->hwrt;
	const struct pvr_hwrt_dataset *set = rt->hwrt_dataset;
	struct rogue_fwif_cmd_geom decoded = {};
	u8 *wire = stream;
	u32 vertex_dw, other_dw;
	int err;

	if (!wire || len != PVR_LAGUNA_GEOM_STREAM_BYTES ||
	    get_unaligned_le32(wire) != PVR_LAGUNA_GEOM_MAIN_BYTES ||
	    get_unaligned_le32(wire + 44) != (BIT(29) | BIT(0)))
		return -EINVAL;

	vertex_dw = get_unaligned_le32(wire + 48);
	other_dw = get_unaligned_le32(wire + 52);
	if (vertex_dw > 63 * 64 || other_dw > 63 * 64)
		return -EINVAL;

	err = pvr_stream_process(job->pvr_dev, &pvr_cmd_geom_stream, stream,
				 PVR_LAGUNA_GEOM_MAIN_BYTES, &decoded);
	if (err)
		return err;

	/* CP4A sets bits 1 and 9 at 0xa1dd8/0xa1de8. ValidateDrawState
	 * (0x7dd54..0x7dd6c) sets bit 0 for negative-one-to-one depth clip.
	 */
	if (decoded.regs.te_psg != set->laguna_te_psg)
		return -EINVAL;
	if ((decoded.regs.ppp_ctrl & ~BIT(0)) != (BIT(9) | BIT(1)) ||
	    decoded.regs.vdm_context_resume_task0_size ||
	    decoded.regs.vdm_context_resume_task3_size || decoded.regs.view_idx)
		return -EOPNOTSUPP;

	memset(ta, 0, sizeof(*ta));
	pvr_fw_object_get_fw_addr(rt->fw_obj, &ta->shared.hwrt_data_fw_addr);
	ta->rgn_header = rt->data.rgn_header_dev_addr;
	ta->ctrl_stream = decoded.regs.vdm_ctrl_stream_base;
	ta->word_20 = 0x3b9ed528;
	if (set->max_rts > 1) {
		ta->rtc = rt->data.rtc_dev_addr;
		ta->rtc_slice = ta->rtc + 64 +
			(rt - set->data) * ALIGN(set->max_rts * sizeof(u16), 64);
	}
	ta->border_table = decoded.regs.tpu_border_colour_table;
	ta->yuv_csc = (ROGUE_GENERAL_HEAP_BASE + PVR_GENERAL_HEAP_YUV_CSC_OFFSET) >> 2;
	ta->vertex_shared = (u64)DIV_ROUND_UP(vertex_dw, 64) << 48;
	ta->other_shared = (u64)DIV_ROUND_UP(other_dw, 64) << 48;
	ta->sample_positions = set->common.multi_sample_ctl;
	ta->word_70 = 1;
	ta->ppp_ctrl = decoded.regs.ppp_ctrl;
	ta->screen_pixel_max = set->common.screen_pixel_max;
	ta->region_tpc_strides = set->laguna_region_stride << 16 | set->common.tpc_stride;
	ta->teaa = set->common.teaa;

	return 0;
}

#define PVR_LAGUNA_ZLSCTL_ZONLY		BIT(0)
#define PVR_LAGUNA_ZLSCTL_SLOAD		BIT(8)
#define PVR_LAGUNA_ZLSCTL_ZLOAD		BIT(9)
#define PVR_LAGUNA_ZLSCTL_SSTORE	BIT(12)
#define PVR_LAGUNA_ZLSCTL_ZSTORE	BIT(13)
#define PVR_LAGUNA_ZLSCTL_ZFORMAT	GENMASK(18, 17)

#define PVR_LAGUNA_ZLS_F32Z	0U
#define PVR_LAGUNA_ZLS_D24S8	1U
#define PVR_LAGUNA_ZLS_U16	2U
#define PVR_LAGUNA_ZLS_EXT	3U

/* The depth/stencil attachment of a Laguna fragment job, as decoded
 * from its ZLS state.
 */
struct pvr_laguna_zls {
	u32 zformat;
	bool depth;
	bool stencil;
};

/* One linear depth/stencil plane, its view shared by both aspects.
 * CP4A SetupZLSState (vulkan.powervr.so 0xa37b0) takes ZFORMAT from the
 * format, writes the image address as the depth base and the stencil
 * base for each aspect the format has (0 otherwise), and the view's
 * layer stride as both layer strides. Word 1 has inclusive limits. The
 * row pitch, layer stride and allocation dimensions belong to the image;
 * the render rectangle must fit both the image and the HWRT. Mesa uses
 * the pitch in pixels as the physical width of a linear plane, including
 * explicit modifier pitches that cross a power of two.
 *
 * With PVR_LAGUNA_QUIRK_ZLS_FORMATS every ZFORMAT is taken: F32Z (D32F
 * with depth, S8 with stencil only), D24S8 (D24S8, X8D24 without
 * stencil), U16 (D16) and EXT (D32S8). Without it only the shared D24S8
 * of PVR_LAGUNA_QUIRK_D24S8.
 *
 * Stock has no sample factor in these words: a multisampled image keeps
 * its 1x size and pitch, and ImageGetSubresourceInfo reserves
 * samples * bpp * width * height per layer, so the samples are part of
 * the layer stride only.
 *
 * Stock lays out every optimal depth/stencil image twiddled: word 0 bit 22
 * set, each axis padded to a power of two with its exact log2 in bits
 * 24..28 and 29..33, word 2 (the linear pitch) zero, and the samples of a
 * pixel interleaved in its texel, so the layer stride covers the padded
 * plane times samples * bpp. Test build: that form is taken as well.
 *
 * The ZLS stores a linear plane with its row pitch rounded up to 8
 * pixels, whatever word 2 says (r7diag-7: a 611-pixel plane programmed
 * with a 612-pixel pitch was stored at 616, 0x30b0 bytes past its end
 * into the next allocation). Stock aligns every depth/stencil pitch to 8
 * pixels, for every format and sample count, so the programmed pitch is
 * the stored one. Take only such a pitch; then the stride check below
 * covers what the store writes.
 */
#define PVR_LAGUNA_ZLS_PITCH_ALIGN	8
#define PVR_LAGUNA_ZLS_WORD0_TWIDDLED	BIT_ULL(22)

static int
pvr_laguna_validate_zls(struct pvr_device *pvr_dev, const struct rogue_fwif_cmd_frag *cmd,
			const u64 words[3], u32 screen_max, u32 aa_mode,
			struct pvr_laguna_zls *zls)
{
	const struct rogue_fwif_frag_regs *regs = &cmd->regs;
	u64 zbase = regs->isp_zload_store_base, sbase = regs->isp_stencil_load_store_base;
	u64 base = zbase ? zbase : sbase;
	u32 stride = cmd->zls_stride;
	u32 xmin = words[1] >> 48, xmax = (words[1] >> 32) & U16_MAX;
	u32 ymin = (words[1] >> 16) & U16_MAX, ymax = words[1] & U16_MAX;
	bool twiddled = words[0] & PVR_LAGUNA_ZLS_WORD0_TWIDDLED;
	u32 width_log = (words[0] >> 24) & 31;
	u32 pixels = twiddled ? 0 : ((words[2] >> 32) & U16_MAX) + 1;
	u32 height_log = (words[0] >> 29) & 31;
	u32 bytes_px, depth_max;

	/* ZFORMAT and the four LOAD/STORE enables; no resolve, no FBC. */
	if (regs->isp_zlsctl & ~(u64)(PVR_LAGUNA_ZLSCTL_ZFORMAT | PVR_LAGUNA_ZLSCTL_ZSTORE |
				      PVR_LAGUNA_ZLSCTL_SSTORE | PVR_LAGUNA_ZLSCTL_ZLOAD |
				      PVR_LAGUNA_ZLSCTL_SLOAD | PVR_LAGUNA_ZLSCTL_ZONLY))
		return -EINVAL;
	/* CP4A SetupTAKick sets the depth-only render bit when the pass has
	 * no colour attachment; that pass needs the colour attachments quirk.
	 */
	if ((regs->isp_zlsctl & PVR_LAGUNA_ZLSCTL_ZONLY) &&
	    (!pvr_device_has_uapi_quirk(pvr_dev, PVR_LAGUNA_QUIRK_COLOR_ATTACHMENTS) ||
	     memchr_inv(regs->pbe_word, 0, sizeof(regs->pbe_word))))
		return -EINVAL;

	zls->zformat = FIELD_GET(PVR_LAGUNA_ZLSCTL_ZFORMAT, regs->isp_zlsctl);
	zls->depth = zbase;
	zls->stencil = sbase;
	if ((zls->depth && zls->stencil && zbase != sbase) ||
	    ((zls->zformat != PVR_LAGUNA_ZLS_D24S8 || !zls->depth || !zls->stencil) &&
	     !pvr_device_has_uapi_quirk(pvr_dev, PVR_LAGUNA_QUIRK_ZLS_FORMATS)))
		return -EINVAL;

	switch (zls->zformat) {
	case PVR_LAGUNA_ZLS_F32Z:
		if (zls->depth == zls->stencil)
			return -EINVAL;
		bytes_px = zls->depth ? 4 : 1;
		depth_max = U32_MAX;
		break;
	case PVR_LAGUNA_ZLS_D24S8:
		if (!zls->depth)
			return -EINVAL;
		bytes_px = 4;
		depth_max = GENMASK(23, 0);
		break;
	case PVR_LAGUNA_ZLS_U16:
		if (!zls->depth || zls->stencil)
			return -EINVAL;
		bytes_px = 2;
		depth_max = U16_MAX;
		break;
	default:
		if (!zls->depth || !zls->stencil)
			return -EINVAL;
		bytes_px = 8;
		depth_max = U32_MAX;
		break;
	}

	if ((!zls->depth && (regs->isp_zlsctl & (PVR_LAGUNA_ZLSCTL_ZLOAD | PVR_LAGUNA_ZLSCTL_ZSTORE))) ||
	    (!zls->stencil && (regs->isp_zlsctl & (PVR_LAGUNA_ZLSCTL_SLOAD | PVR_LAGUNA_ZLSCTL_SSTORE))) ||
	    regs->isp_bgobjdepth > depth_max || (regs->isp_bgobjvals & ~GENMASK(7, 0)) != BIT(9))
		return -EINVAL;

	if (!IS_ALIGNED(base, 16) || !stride || stride != cmd->sls_stride ||
	    base < ROGUE_GENERAL_HEAP_BASE ||
	    base > ROGUE_GENERAL_HEAP_BASE + ROGUE_GENERAL_HEAP_SIZE - stride)
		return -EINVAL;

	if (twiddled) {
		/* Both axes padded to a power of two; no pitch. */
		if ((words[0] & ~(GENMASK_ULL(33, 24) | PVR_LAGUNA_ZLS_WORD0_TWIDDLED)) ||
		    words[2] || width_log > 15 || height_log > 15 ||
		    xmin > xmax || ymin > ymax || xmax > (screen_max & U16_MAX) ||
		    ymax > (screen_max >> 16) || xmax >= (1U << width_log) ||
		    ymax >= (1U << height_log) ||
		    ((u64)bytes_px << (width_log + height_log + aa_mode)) > stride)
			return -EINVAL;
		return 0;
	}

	if ((words[0] & ~GENMASK_ULL(33, 24)) || (words[2] & ~GENMASK_ULL(47, 32)) ||
	    !IS_ALIGNED(pixels, PVR_LAGUNA_ZLS_PITCH_ALIGN) || width_log != ilog2(pixels) ||
	    xmin > xmax || ymin > ymax || xmax > (screen_max & U16_MAX) ||
	    ymax > (screen_max >> 16) || xmax >= pixels || ilog2(ymax + 1) > height_log ||
	    ((u64)pixels * bytes_px * max_t(u64, 1ULL << height_log, ymax + 1) << aa_mode) > stride)
		return -EINVAL;

	return 0;
}

/* CP4A libsrv_um Setup3DCommand (0x62e00), ordinary single-view color
 * pass. Width and tile count are packed by Mesa. Stock allows a lower
 * tile count via the kick override, bounded by the HWRT's sample mode.
 * PVRSRVSetupTilesInFlight (0x53500) returns 0/1/2 for 2/4/8 dwords.
 * Mesa derives both USC width and pipe_width from that output-register
 * width; the stock command stores the helper result at +0x10.
 */
static int pvr_laguna_pack_frag(struct pvr_job *job, void *stream, u32 len,
				struct pvr_laguna_cmd_3d *out)
{
	const struct pvr_hwrt_data *rt = job->hwrt;
	const struct pvr_hwrt_dataset *set = rt->hwrt_dataset;
	const struct rogue_fwif_hwrtdata_common *common = &set->common;
	struct rogue_fwif_cmd_frag decoded = {};
	const struct rogue_fwif_frag_regs *regs = &decoded.regs;
	bool zls_ext = len == PVR_LAGUNA_ZLS_STREAM_BYTES;
	struct pvr_laguna_zls zls = {};
	u64 zls_words[3];
	u32 width, tiles, units, mode;
	int err;

	if (!stream || (len != PVR_LAGUNA_FRAG_STREAM_BYTES && !zls_ext) ||
	    get_unaligned_le32(stream) != PVR_LAGUNA_FRAG_STREAM_BYTES)
		return -EINVAL;
	if (zls_ext) {
		const u8 *ext = (const u8 *)stream + PVR_LAGUNA_FRAG_STREAM_BYTES;

		if (!pvr_device_has_uapi_quirk(job->pvr_dev, PVR_LAGUNA_QUIRK_D24S8) ||
		    get_unaligned_le32(ext) != PVR_LAGUNA_FRAG1_ZLS_WORDS)
			return -EINVAL;
		for (u32 i = 0; i < ARRAY_SIZE(zls_words); i++)
			zls_words[i] = get_unaligned_le64(ext + sizeof(u32) + i * sizeof(u64));
	}
	err = pvr_stream_process(job->pvr_dev, &pvr_cmd_frag_stream, stream,
				 PVR_LAGUNA_FRAG_STREAM_BYTES, &decoded);
	if (err)
		return err;

	/* The command carries a PBE state for each of eight colour
	 * attachments; CP4A QueueSubmit writes both background triples
	 * whether or not a pass has colour. Without the colour attachments
	 * quirk the ICD's partial-render reload covers colour attachment zero
	 * only, so exactly that one is taken.
	 */
	if (!pvr_device_has_uapi_quirk(job->pvr_dev, PVR_LAGUNA_QUIRK_COLOR_ATTACHMENTS) &&
	    (!memchr_inv(regs->pbe_word[0], 0, sizeof(regs->pbe_word[0])) ||
	     memchr_inv(&regs->pbe_word[1], 0, sizeof(regs->pbe_word) - sizeof(regs->pbe_word[0]))))
		return -EOPNOTSUPP;

	if (regs->isp_oclqry_base || regs->view_idx)
		return -EOPNOTSUPP;
	if (zls_ext) {
		err = pvr_laguna_validate_zls(job->pvr_dev, &decoded, zls_words,
					      common->screen_pixel_max, set->laguna_aa_mode, &zls);
		if (err)
			return err;
	} else if (regs->isp_zlsctl || regs->isp_zload_store_base ||
		   regs->isp_stencil_load_store_base || decoded.zls_stride || decoded.sls_stride ||
		   (regs->isp_bgobjvals & ~GENMASK(7, 0)) != BIT(9)) {
		return -EOPNOTSUPP;
	}

	/* The initial background and the SPM reload share the tag enable.
	 * A clear-only duplicate has no texture PDS code, data or shared
	 * registers. PDS heap offset zero is reserved for VDM sync. CP4A
	 * QueueSubmit (0x6fb70..0x6fb90) writes both triples to each
	 * command, with the SPM background starting at +0x1e0.
	 */
	if (!lower_32_bits(regs->pds_bgnd[0]) ||
	    !lower_32_bits(regs->pds_pr_bgnd[0]) || !upper_32_bits(regs->pds_pr_bgnd[0]) ||
	    !regs->pds_pr_bgnd[1] || !(regs->pds_pr_bgnd[2] & GENMASK_ULL(15, 0)) ||
	    !(regs->pds_pr_bgnd[2] >> 27))
		return -EOPNOTSUPP;

	width = regs->isp_xtp_pipe_enable;
	tiles = regs->isp_ctl >> 16;
	mode = regs->isp_ctl & 0xffff;
	if (width > 2 || width != regs->usc_pixel_output_ctrl ||
	    (mode != 0x7540 && mode != 0x7500))
		return -EINVAL;
	units = (2U << width) * (common->teaa ? 2 : 1);
	if (!tiles || tiles > min(4U, 32U / units - 1))
		return -EINVAL;

	/* An HWRT dataset with more than one sample needs LGA5 (render job
	 * init), and then the stream's AA mode must be the dataset's.
	 */
	if (regs->isp_aa != set->laguna_aa_mode &&
	    pvr_device_has_uapi_quirk(job->pvr_dev, PVR_LAGUNA_QUIRK_MULTISAMPLE))
		return -EINVAL;

	memset(out, 0, sizeof(*out));
	pvr_fw_object_get_fw_addr(rt->fw_obj, &out->shared.hwrt_data_fw_addr);
	out->pipe_width = width;
	out->isp_aa[0] = set->laguna_aa_mode;
	out->isp_aa[1] = set->laguna_aa_mode;
	/* SetupTAKick 0xa2340..0xa2350 ORs the background state into
	 * +0x38, and SetupZLSState ORs the stencil clear byte into it. The
	 * depth clear at +0x34 is a field of every command; without ZLS
	 * state ZFORMAT is F32Z, so it holds the binary32 clear depth that
	 * the attachment keeps in tile memory.
	 */
	out->background_control = regs->isp_bgobjvals;
	out->depth_clear = regs->isp_bgobjdepth;
	/* Ordinary triangles and clears with default upfront-depth hint. */
	out->isp_control[0] = 0x784000;
	out->isp_control[1] = out->isp_control[0];
	out->tiles_control[0] = regs->isp_ctl;
	out->tiles_control[1] = regs->isp_ctl;
	out->event_data = regs->event_pixel_pds_data;
	out->screen_pixel_max[0] = common->screen_pixel_max;
	out->screen_pixel_max[1] = common->screen_pixel_max;
	out->region_stride_bytes = set->laguna_region_stride << 12;
	out->merge_lower_x = common->isp_merge_lower_x;
	out->merge_lower_y = common->isp_merge_lower_y;
	out->merge_upper_x = common->isp_merge_upper_x;
	out->merge_upper_y = common->isp_merge_upper_y;
	out->merge_scale_x = common->isp_merge_scale_x;
	out->merge_scale_y = common->isp_merge_scale_y;
	out->rgn_header = rt->data.rgn_header_dev_addr;
	out->scissor = regs->isp_scissor_base;
	out->depth_bias[0] = regs->isp_dbias_base;
	out->depth_bias[1] = regs->isp_dbias_base;
	static_assert(sizeof(out->pbe) == sizeof(regs->pbe_word));
	memcpy(out->pbe, regs->pbe_word, sizeof(out->pbe));
	out->border_table = regs->tpu_border_colour_table;
	out->yuv_csc = (ROGUE_GENERAL_HEAP_BASE + PVR_GENERAL_HEAP_YUV_CSC_OFFSET) >> 2;
	memcpy(out->background, regs->pds_bgnd, sizeof(out->background));
	static_assert(sizeof(out->spm_background) == sizeof(regs->pds_pr_bgnd));
	memcpy(out->spm_background, regs->pds_pr_bgnd, sizeof(out->spm_background));
	out->sample_positions = common->multi_sample_ctl;
	out->flags = BIT(21); /* !kick.bit8 in Setup3DCommand, ordinary pass */
	if (zls_ext) {
		/* CP4A SetupZLSState sets kick bits 9 and 10 when the format
		 * has depth and stencil, even for a read-only aspect, and
		 * Setup3DCommand turns them into K9/K10. DBIAS_IS_INT follows
		 * an integer ZFORMAT; neither depends on ZSTORE. Setup3DCommand
		 * mirrors both load bases for stores.
		 */
		if (zls.depth)
			out->flags |= BIT(7);
		if (zls.stencil)
			out->flags |= BIT(8);
		if (zls.zformat == PVR_LAGUNA_ZLS_D24S8 || zls.zformat == PVR_LAGUNA_ZLS_U16)
			out->isp_control[0] |= BIT(11);
		out->isp_control[1] = out->isp_control[0];
		out->zls_control = regs->isp_zlsctl;
		out->depth_load_base = regs->isp_zload_store_base;
		out->depth_store_base = out->depth_load_base;
		out->stencil_load_base = regs->isp_stencil_load_store_base;
		out->stencil_store_base = out->stencil_load_base;
		memcpy(out->zls_words, zls_words, sizeof(zls_words));
		out->depth_layer_stride = decoded.zls_stride;
		out->stencil_layer_stride = decoded.sls_stride;
	}

	return 0;
}

static int pvr_laguna_render_job_init(struct pvr_job *job, struct drm_pvr_job *args)
{
	bool geom = job->type == DRM_PVR_JOB_TYPE_GEOMETRY;
	size_t size = geom ? sizeof(struct pvr_laguna_cmd_ta) : sizeof(struct pvr_laguna_cmd_3d);
	u32 wire_len = geom ? PVR_LAGUNA_GEOM_STREAM_BYTES : PVR_LAGUNA_FRAG_STREAM_BYTES;
	void *stream, *cmd;
	int err;

	/* CP4A attachment reload is implemented for a single layer, and for
	 * more than one sample only with the multisample quirk.
	 */
	if (job->hwrt->hwrt_dataset->max_rts != 1 ||
	    (job->hwrt->hwrt_dataset->laguna_aa_mode &&
	     !pvr_device_has_uapi_quirk(job->pvr_dev, PVR_LAGUNA_QUIRK_MULTISAMPLE)))
		return -EOPNOTSUPP;
	if (!geom && args->cmd_stream_len == PVR_LAGUNA_ZLS_STREAM_BYTES &&
	    pvr_device_has_uapi_quirk(job->pvr_dev, PVR_LAGUNA_QUIRK_D24S8))
		wire_len = PVR_LAGUNA_ZLS_STREAM_BYTES;
	if (args->cmd_stream_len != wire_len)
		return -EINVAL;

	stream = memdup_user(u64_to_user_ptr(args->cmd_stream), wire_len);
	if (IS_ERR(stream))
		return PTR_ERR(stream);

	cmd = kmalloc(size, GFP_KERNEL);
	if (!cmd) {
		kfree(stream);
		return -ENOMEM;
	}

	if (geom)
		err = pvr_laguna_pack_geom(job, stream, wire_len, cmd);
	else
		err = pvr_laguna_pack_frag(job, stream, wire_len, cmd);
	kfree(stream);
	if (err) {
		kfree(cmd);
		return err;
	}

	job->cmd = cmd;
	job->cmd_len = size;
	return 0;
}

static int
pvr_geom_job_fw_cmd_init(struct pvr_job *job,
			 struct drm_pvr_job *args)
{
	struct rogue_fwif_cmd_geom *cmd;
	int err;

	if (args->flags & ~DRM_PVR_SUBMIT_JOB_GEOM_CMD_FLAGS_MASK)
		return -EINVAL;

	if (job->ctx->type != DRM_PVR_CTX_TYPE_RENDER)
		return -EINVAL;

	if (!job->hwrt)
		return -EINVAL;

	job->fw_ccb_cmd_type = ROGUE_FWIF_CCB_CMD_TYPE_GEOM;
	if (job->pvr_dev->laguna && IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41)) {
		/* The native group contains one TA and one final 3D per slice.
		 * Split geometry and the single-core override need different
		 * firmware flags.
		 */
		if (args->flags != (DRM_PVR_SUBMIT_JOB_GEOM_CMD_FIRST |
				    DRM_PVR_SUBMIT_JOB_GEOM_CMD_LAST))
			return -EOPNOTSUPP;
		return pvr_laguna_render_job_init(job, args);
	}

	err = pvr_fw_cmd_init(job->pvr_dev, job, &pvr_cmd_geom_stream,
			      args->cmd_stream, args->cmd_stream_len);
	if (err)
		return err;

	cmd = job->cmd;
	cmd->cmd_shared.cmn.frame_num = 0;
	cmd->flags = convert_geom_flags(args->flags);
	pvr_fw_object_get_fw_addr(job->hwrt->fw_obj, &cmd->cmd_shared.hwrt_data_fw_addr);
	return 0;
}

static int
pvr_frag_job_fw_cmd_init(struct pvr_job *job,
			 struct drm_pvr_job *args)
{
	struct rogue_fwif_cmd_frag *cmd;
	int err;

	if (args->flags & ~DRM_PVR_SUBMIT_JOB_FRAG_CMD_FLAGS_MASK)
		return -EINVAL;

	if (job->ctx->type != DRM_PVR_CTX_TYPE_RENDER)
		return -EINVAL;

	if (!job->hwrt)
		return -EINVAL;

	job->fw_ccb_cmd_type = (args->flags & DRM_PVR_SUBMIT_JOB_FRAG_CMD_PARTIAL_RENDER) ?
			       ROGUE_FWIF_CCB_CMD_TYPE_FRAG_PR :
			       ROGUE_FWIF_CCB_CMD_TYPE_FRAG;
	if (job->pvr_dev->laguna && IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41)) {
		if (args->flags & ~DRM_PVR_SUBMIT_JOB_FRAG_CMD_PARTIAL_RENDER)
			return -EOPNOTSUPP;
		return pvr_laguna_render_job_init(job, args);
	}

	err = pvr_fw_cmd_init(job->pvr_dev, job, &pvr_cmd_frag_stream,
			      args->cmd_stream, args->cmd_stream_len);
	if (err)
		return err;

	cmd = job->cmd;
	cmd->cmd_shared.cmn.frame_num = 0;
	cmd->flags = convert_frag_flags(args->flags);
	pvr_fw_object_get_fw_addr(job->hwrt->fw_obj, &cmd->cmd_shared.hwrt_data_fw_addr);
	return 0;
}

static u32
convert_compute_flags(u32 in_flags)
{
	u32 out_flags = 0;

	if (in_flags & DRM_PVR_SUBMIT_JOB_COMPUTE_CMD_PREVENT_ALL_OVERLAP)
		out_flags |= ROGUE_COMPUTE_FLAG_PREVENT_ALL_OVERLAP;
	if (in_flags & DRM_PVR_SUBMIT_JOB_COMPUTE_CMD_SINGLE_CORE)
		out_flags |= ROGUE_COMPUTE_FLAG_SINGLE_CORE;

	return out_flags;
}

static int
pvr_compute_job_fw_cmd_init(struct pvr_job *job,
			    struct drm_pvr_job *args)
{
	struct rogue_fwif_cmd_compute *cmd;
	int err;

	if (args->flags & ~DRM_PVR_SUBMIT_JOB_COMPUTE_CMD_FLAGS_MASK)
		return -EINVAL;

	if (job->ctx->type != DRM_PVR_CTX_TYPE_COMPUTE)
		return -EINVAL;

	job->fw_ccb_cmd_type = ROGUE_FWIF_CCB_CMD_TYPE_CDM;
	err = pvr_fw_cmd_init(job->pvr_dev, job, &pvr_cmd_compute_stream,
			      args->cmd_stream, args->cmd_stream_len);
	if (err)
		return err;

	cmd = job->cmd;
	cmd->common.frame_num = 0;
	cmd->flags = convert_compute_flags(args->flags);
	if (job->pvr_dev->laguna)
		return pvr_laguna_translate_cmd_compute(job);

	return 0;
}

static u32
convert_transfer_flags(u32 in_flags)
{
	u32 out_flags = 0;

	if (in_flags & DRM_PVR_SUBMIT_JOB_TRANSFER_CMD_SINGLE_CORE)
		out_flags |= ROGUE_TRANSFER_FLAGS_SINGLE_CORE;

	return out_flags;
}

/* @size bytes from @addr lie inside one GPU mapping of the job's VM. */
static int
pvr_laguna_tdm_check_mapped(struct pvr_job *job, u64 addr, u64 size)
{
	struct pvr_gem_object *pvr_obj;
	u64 mapped_size;

	pvr_obj = pvr_vm_find_gem_object(job->ctx->vm_ctx, addr, NULL, &mapped_size);
	if (!pvr_obj)
		return -EINVAL;
	pvr_gem_object_put(pvr_obj);

	return mapped_size >= size ? 0 : -EINVAL;
}

/* PDS program info bits the TDM end-of-tile program may set (LGA6). */
#define PVR_LAGUNA_TDM_EOT_INFO_VALID	(GENMASK(6, 0) | GENMASK(21, 17) | GENMASK(31, 27))
#define PVR_LAGUNA_TDM_EOT_INFO_DATA	GENMASK(31, 27)

/* A transfer job on Laguna: the TDM stream of LGA6 into TQ_TDM. */
static int
pvr_laguna_tdm_job_fw_cmd_init(struct pvr_job *job, struct drm_pvr_job *args)
{
	struct pvr_device *pvr_dev = job->pvr_dev;
	const struct pvr_laguna_tdm_stream *in;
	struct pvr_laguna_fwif_cmd_tdm *out;
	u32 cores = 1, xpu_max_slaves, data_bytes;
	int err;

	if (!pvr_device_has_uapi_quirk(pvr_dev, PVR_LAGUNA_QUIRK_TDM))
		return -EOPNOTSUPP;

	job->fw_ccb_cmd_type = ROGUE_FWIF_CCB_CMD_TYPE_TQ_TDM;
	err = pvr_fw_cmd_init(pvr_dev, job, &pvr_laguna_cmd_tdm_stream,
			      args->cmd_stream, args->cmd_stream_len);
	if (err)
		return err;

	in = job->cmd;
	if (!(args->flags & DRM_PVR_SUBMIT_JOB_TRANSFER_CMD_SINGLE_CORE) &&
	    !PVR_FEATURE_VALUE(pvr_dev, xpu_max_slaves, &xpu_max_slaves))
		cores += xpu_max_slaves;
	data_bytes = FIELD_GET(PVR_LAGUNA_TDM_EOT_INFO_DATA, in->eot_pds_info) * 16;

	if (in->reserved || (in->eot_pds_info & ~PVR_LAGUNA_TDM_EOT_INFO_VALID) ||
	    !in->ctx_store_base || !IS_ALIGNED(in->ctx_store_base, 128) ||
	    !in->ctrl_stream_base || !IS_ALIGNED(in->ctrl_stream_base, 4) ||
	    !IS_ALIGNED(in->eot_pds_code, 16) || !IS_ALIGNED(in->eot_pds_data, 16))
		return -EINVAL;

	err = pvr_laguna_tdm_check_mapped(job, in->ctx_store_base,
					  (u64)PVR_LAGUNA_TDM_CTX_STORE_PER_CORE * cores);
	if (!err)
		err = pvr_laguna_tdm_check_mapped(job, in->ctrl_stream_base, sizeof(u32));
	if (!err)
		err = pvr_laguna_tdm_check_mapped(job, ROGUE_PDSCODEDATA_HEAP_BASE +
						  in->eot_pds_code, 16);
	if (!err)
		err = pvr_laguna_tdm_check_mapped(job, ROGUE_PDSCODEDATA_HEAP_BASE +
						  in->eot_pds_data, max(data_bytes, 16U));
	if (err)
		return err;

	out = kzalloc_obj(*out, GFP_KERNEL);
	if (!out)
		return -ENOMEM;

	out->frame_num = 0;
	out->ctx_store_base = in->ctx_store_base;
	out->word_10[0] = PVR_LAGUNA_TDM_WORD_10;
	out->word_10[1] = PVR_LAGUNA_TDM_WORD_10;
	out->ctrl_stream_base = in->ctrl_stream_base;
	out->eot_pds_info = in->eot_pds_info;
	out->eot_pds_code = in->eot_pds_code;
	out->eot_pds_data = in->eot_pds_data;
	if (args->flags & DRM_PVR_SUBMIT_JOB_TRANSFER_CMD_SINGLE_CORE)
		out->flags = PVR_LAGUNA_TDM_FLAG_SINGLE_CORE;

	kfree(job->cmd);
	job->cmd = out;
	job->cmd_len = sizeof(*out);

	return 0;
}

static int
pvr_transfer_job_fw_cmd_init(struct pvr_job *job,
			     struct drm_pvr_job *args)
{
	struct rogue_fwif_cmd_transfer *cmd;
	int err;

	if (args->flags & ~DRM_PVR_SUBMIT_JOB_TRANSFER_CMD_FLAGS_MASK)
		return -EINVAL;

	if (job->ctx->type != DRM_PVR_CTX_TYPE_TRANSFER_FRAG)
		return -EINVAL;

	/* The Rogue TQ_3D command does not exist on Laguna; TDM does. */
	if (job->pvr_dev->laguna)
		return pvr_laguna_tdm_job_fw_cmd_init(job, args);

	job->fw_ccb_cmd_type = ROGUE_FWIF_CCB_CMD_TYPE_TQ_3D;
	err = pvr_fw_cmd_init(job->pvr_dev, job, &pvr_cmd_transfer_stream,
			      args->cmd_stream, args->cmd_stream_len);
	if (err)
		return err;

	cmd = job->cmd;
	cmd->common.frame_num = 0;
	cmd->flags = convert_transfer_flags(args->flags);
	return 0;
}

static int
pvr_job_fw_cmd_init(struct pvr_job *job,
		    struct drm_pvr_job *args)
{
	switch (args->type) {
	case DRM_PVR_JOB_TYPE_GEOMETRY:
		return pvr_geom_job_fw_cmd_init(job, args);

	case DRM_PVR_JOB_TYPE_FRAGMENT:
		return pvr_frag_job_fw_cmd_init(job, args);

	case DRM_PVR_JOB_TYPE_COMPUTE:
		return pvr_compute_job_fw_cmd_init(job, args);

	case DRM_PVR_JOB_TYPE_TRANSFER_FRAG:
		return pvr_transfer_job_fw_cmd_init(job, args);

	default:
		return -EINVAL;
	}
}

/**
 * struct pvr_job_data - Helper container for pairing jobs with the
 * sync_ops supplied for them by the user.
 */
struct pvr_job_data {
	/** @job: Pointer to the job. */
	struct pvr_job *job;

	/** @sync_ops: Pointer to the sync_ops associated with @job. */
	struct drm_pvr_sync_op *sync_ops;

	/** @sync_op_count: Number of members of @sync_ops. */
	u32 sync_op_count;

	/* Previous users of this HWRT slice in the current submission. */
	struct pvr_job *previous_geom;
	struct pvr_job *previous_frag;

	/* The last user reserves space for all fences published on this HWRT. */
	u32 hwrt_fences;
};

static int index_job_hwrts(struct pvr_job_data *jobs, u32 count)
{
	DEFINE_XARRAY(last_user);
	int err = 0;

	for (u32 i = 0; i < count; i++) {
		struct pvr_job_data *cur = &jobs[i], *prev;

		if (!cur->job->hwrt)
			continue;

		prev = xa_store(&last_user, (unsigned long)cur->job->hwrt, cur, GFP_KERNEL);
		err = xa_err(prev);
		if (err)
			break;

		cur->hwrt_fences = 1;
		if (!prev)
			continue;

		cur->hwrt_fences += prev->hwrt_fences;
		prev->hwrt_fences = 0;
		cur->previous_geom = prev->previous_geom;
		cur->previous_frag = prev->previous_frag;
		if (prev->job->type == DRM_PVR_JOB_TYPE_GEOMETRY)
			cur->previous_geom = prev->job;
		else
			cur->previous_frag = prev->job;
	}

	xa_destroy(&last_user);
	return err;
}

static int add_slice_dependency(struct pvr_job *job, struct pvr_job *prev)
{
	if (!prev)
		return 0;

	/* pvr_sync_add_deps_to_job() records explicit native waits against
	 * the scheduled fence. The queue translates these into UFO waits,
	 * including FENCE_PR when a TA and PR are scheduled together.
	 */
	if (drm_sched_job_has_dependency(&job->base, &prev->base.s_fence->scheduled))
		return 0;

	return drm_sched_job_add_dependency(&job->base,
					    dma_fence_get(&prev->base.s_fence->finished));
}

/**
 * prepare_job_syncs() - Prepare all sync objects for a single job.
 * @pvr_file: PowerVR file.
 * @job_data: Precreated job and sync_ops array.
 * @signal_array: xarray to receive signal sync objects.
 *
 * Returns:
 *  * 0 on success, or
 *  * Any error code returned by pvr_sync_signal_array_collect_ops(),
 *    pvr_sync_add_deps_to_job(), drm_sched_job_add_resv_dependencies() or
 *    pvr_sync_signal_array_update_fences().
 */
static int
prepare_job_syncs(struct pvr_file *pvr_file,
		  struct pvr_job_data *job_data,
		  struct xarray *signal_array)
{
	struct dma_fence *finished_fence;
	int err = pvr_sync_signal_array_collect_ops(signal_array,
						    from_pvr_file(pvr_file),
						    job_data->sync_op_count,
						    job_data->sync_ops);

	if (err)
		return err;

	err = pvr_sync_add_deps_to_job(pvr_file, &job_data->job->base,
				       job_data->sync_op_count,
				       job_data->sync_ops, signal_array);
	if (err)
		return err;

	if (job_data->job->hwrt) {
		struct pvr_job *job = job_data->job;
		struct drm_gem_object *obj = gem_from_pvr_gem(job->hwrt->fw_obj->gem);
		bool slice_sync = job->pvr_dev->laguna &&
				  IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41);
		enum dma_resv_usage usage =
			dma_resv_usage_rw(slice_sync || job->type == DRM_PVR_JOB_TYPE_GEOMETRY);

		/* Hold the slice reservation from snapshot through publication. On
		 * ABI 41 a fragment also updates per-slice state, so even two
		 * fragment queues must respect each other's completion fences.
		 */
		err = drm_sched_job_add_resv_dependencies(&job->base, obj->resv, usage);
		if (err)
			return err;

		if (slice_sync) {
			err = add_slice_dependency(job, job_data->previous_geom);
			if (!err)
				err = add_slice_dependency(job, job_data->previous_frag);
			if (err)
				return err;
		}
	}

	/* We need to arm the job to get the job finished fence. */
	finished_fence = pvr_queue_job_arm(job_data->job);

	err = pvr_sync_signal_array_update_fences(signal_array,
						  job_data->sync_op_count,
						  job_data->sync_ops,
						  finished_fence);
	return err;
}

/**
 * prepare_job_syncs_for_each() - Prepare all sync objects for an array of jobs.
 * @pvr_file: PowerVR file.
 * @job_data: Array of precreated jobs and their sync_ops.
 * @job_count: Number of jobs.
 * @signal_array: xarray to receive signal sync objects.
 *
 * Returns:
 *  * 0 on success, or
 *  * Any error code returned by pvr_vm_bind_job_prepare_syncs().
 */
static int
prepare_job_syncs_for_each(struct pvr_file *pvr_file,
			   struct pvr_job_data *job_data,
			   u32 *job_count,
			   struct xarray *signal_array)
{
	for (u32 i = 0; i < *job_count; i++) {
		int err = prepare_job_syncs(pvr_file, &job_data[i],
					    signal_array);

		if (err) {
			*job_count = i;
			return err;
		}
	}

	return 0;
}

static struct pvr_job *
create_job(struct pvr_device *pvr_dev,
	   struct pvr_file *pvr_file,
	   struct drm_pvr_job *args)
{
	struct pvr_job *job = NULL;
	int err;

	if (!args->cmd_stream || !args->cmd_stream_len)
		return ERR_PTR(-EINVAL);

	/* Only admit native graphics on devices advertising the mandatory Mesa stream. */
	if (pvr_dev->laguna &&
	    (args->type == DRM_PVR_JOB_TYPE_GEOMETRY || args->type == DRM_PVR_JOB_TYPE_FRAGMENT) &&
	    !pvr_device_has_uapi_quirk(pvr_dev, PVR_LAGUNA_QUIRK_GEOM_SHARED_REGS))
		return ERR_PTR(-EOPNOTSUPP);

	if (args->type != DRM_PVR_JOB_TYPE_GEOMETRY &&
	    args->type != DRM_PVR_JOB_TYPE_FRAGMENT &&
	    (args->hwrt.set_handle || args->hwrt.data_index))
		return ERR_PTR(-EINVAL);

	job = kzalloc_obj(*job);
	if (!job)
		return ERR_PTR(-ENOMEM);

	kref_init(&job->ref_count);
	job->type = args->type;
	job->pvr_dev = pvr_dev;

	err = xa_alloc(&pvr_dev->job_ids, &job->id, job, xa_limit_32b, GFP_KERNEL);
	if (err)
		goto err_put_job;

	job->ctx = pvr_context_lookup(pvr_file, args->context_handle);
	if (!job->ctx) {
		err = -EINVAL;
		goto err_put_job;
	}

	if (pvr_dev->laguna)
		pvr_vm_job_get(job->ctx->vm_ctx);

	if (args->hwrt.set_handle) {
		job->hwrt = pvr_hwrt_data_lookup(pvr_file, args->hwrt.set_handle,
						 args->hwrt.data_index);
		if (!job->hwrt || (pvr_dev->laguna &&
				   job->ctx->vm_ctx != job->hwrt->pm_state.vm_ctx)) {
			err = -EINVAL;
			goto err_put_job;
		}
	}

	err = pvr_job_fw_cmd_init(job, args);
	if (err)
		goto err_put_job;

	err = pvr_queue_job_init(job, pvr_file->file->client_id);
	if (err)
		goto err_put_job;

	return job;

err_put_job:
	pvr_job_put(job);
	return ERR_PTR(err);
}

/**
 * pvr_job_data_fini() - Cleanup all allocs used to set up job submission.
 * @job_data: Job data array.
 * @job_count: Number of members of @job_data.
 */
static void
pvr_job_data_fini(struct pvr_job_data *job_data, u32 job_count)
{
	for (u32 i = 0; i < job_count; i++) {
		pvr_job_put(job_data[i].job);
		kvfree(job_data[i].sync_ops);
	}
}

/**
 * pvr_job_data_init() - Init an array of created jobs, associating them with
 * the appropriate sync_ops args, which will be copied in.
 * @pvr_dev: Target PowerVR device.
 * @pvr_file: Pointer to PowerVR file structure.
 * @job_args: Job args array copied from user.
 * @job_count: Number of members of @job_args.
 * @job_data_out: Job data array.
 */
static int pvr_job_data_init(struct pvr_device *pvr_dev,
			     struct pvr_file *pvr_file,
			     struct drm_pvr_job *job_args,
			     u32 *job_count,
			     struct pvr_job_data *job_data_out)
{
	int err = 0, i = 0;

	for (; i < *job_count; i++) {
		job_data_out[i].job =
			create_job(pvr_dev, pvr_file, &job_args[i]);
		err = PTR_ERR_OR_ZERO(job_data_out[i].job);

		if (err) {
			*job_count = i;
			job_data_out[i].job = NULL;
			goto err_cleanup;
		}

		err = PVR_UOBJ_GET_ARRAY(job_data_out[i].sync_ops,
					 &job_args[i].sync_ops);
		if (err) {
			*job_count = i;

			/* Ensure the job created above is also cleaned up. */
			i++;
			goto err_cleanup;
		}

		job_data_out[i].sync_op_count = job_args[i].sync_ops.count;

		trace_pvr_job_create(pvr_dev, job_data_out[i].job, job_data_out[i].sync_op_count);
	}

	return 0;

err_cleanup:
	pvr_job_data_fini(job_data_out, i);

	return err;
}

static void
push_jobs(struct pvr_job_data *job_data, u32 job_count)
{
	for (u32 i = 0; i < job_count; i++)
		pvr_queue_job_push(job_data[i].job);
}

static int
jobs_lock_all_objs(struct drm_exec *exec, struct pvr_job_data *job_data,
		   u32 job_count)
{
	for (u32 i = 0; i < job_count; i++) {
		struct pvr_job *job = job_data[i].job;

		/* Grab a lock on a the context, to guard against
		 * concurrent submission to the same queue.
		 */
		int err = drm_exec_lock_obj(exec,
					    gem_from_pvr_gem(job->ctx->fw_obj->gem));

		if (err)
			return err;

		if (job_data[i].hwrt_fences) {
			struct drm_gem_object *obj = gem_from_pvr_gem(job->hwrt->fw_obj->gem);

			err = drm_exec_prepare_obj(exec, obj, job_data[i].hwrt_fences);
			if (err)
				return err;
		}
	}

	return 0;
}

static int
prepare_job_resvs_for_each(struct drm_exec *exec, struct pvr_job_data *job_data,
			   u32 job_count)
{
	drm_exec_until_all_locked(exec) {
		int err = jobs_lock_all_objs(exec, job_data, job_count);

		drm_exec_retry_on_contention(exec);
		if (err)
			return err;
	}

	return 0;
}

static void
update_job_resvs(struct pvr_job *job)
{
	if (job->hwrt) {
		enum dma_resv_usage usage = job->type == DRM_PVR_JOB_TYPE_GEOMETRY ?
					    DMA_RESV_USAGE_WRITE : DMA_RESV_USAGE_READ;
		struct drm_gem_object *obj = gem_from_pvr_gem(job->hwrt->fw_obj->gem);

		dma_resv_add_fence(obj->resv, &job->base.s_fence->finished, usage);
	}
}

static void
update_job_resvs_for_each(struct pvr_job_data *job_data, u32 job_count)
{
	for (u32 i = 0; i < job_count; i++)
		update_job_resvs(job_data[i].job);
}

static bool can_combine_jobs(struct pvr_job *a, struct pvr_job *b)
{
	struct pvr_job *geom_job = a, *frag_job = b;

	/* Geometry and fragment jobs can be combined if they are queued to the
	 * same context and targeting the same HWRT.
	 */
	if (a->type != DRM_PVR_JOB_TYPE_GEOMETRY ||
	    b->type != DRM_PVR_JOB_TYPE_FRAGMENT ||
	    a->ctx != b->ctx ||
	    a->hwrt != b->hwrt)
		return false;

	/* We combine when we see an explicit geom -> frag dep. */
	return drm_sched_job_has_dependency(&frag_job->base,
					    &geom_job->base.s_fence->scheduled);
}

/* CP4A writes the same unshifted table addresses to TA and 3D. A
 * final batch has a PR companion and a full fragment for the same slice.
 * PR can have different PBE and event state; its tables must agree.
 */
static int pvr_laguna_finish_ta(struct pvr_job *geom, struct pvr_job *partial,
				     struct pvr_job *full)
{
	struct pvr_laguna_cmd_ta *ta = geom->cmd;
	const struct pvr_laguna_cmd_3d *pr = partial->cmd, *frag = full->cmd;

	if (partial->fw_ccb_cmd_type != ROGUE_FWIF_CCB_CMD_TYPE_FRAG_PR ||
	    full->fw_ccb_cmd_type != ROGUE_FWIF_CCB_CMD_TYPE_FRAG ||
	    full->ctx != geom->ctx || full->hwrt != geom->hwrt ||
	    !can_combine_jobs(geom, partial))
		return -EINVAL;
	/* PBE/EOT may differ. The Z/S aspect state is cloned by Stock. */
	if (pr->zls_control != frag->zls_control || pr->depth_clear != frag->depth_clear ||
	    pr->background_control != frag->background_control ||
	    pr->depth_load_base != frag->depth_load_base ||
	    pr->stencil_load_base != frag->stencil_load_base ||
	    pr->depth_layer_stride != frag->depth_layer_stride ||
	    pr->stencil_layer_stride != frag->stencil_layer_stride ||
	    pr->isp_control[0] != frag->isp_control[0] ||
	    (pr->flags ^ frag->flags) & (BIT(7) | BIT(8)) ||
	    memcmp(pr->zls_words, frag->zls_words, sizeof(pr->zls_words)))
		return -EINVAL;
	if (pr->scissor != frag->scissor || pr->depth_bias[0] != frag->depth_bias[0])
		return -EINVAL;

	/* CP4A RGXKickTA: +0x78 = (K & 3) == 3, +0x90 bits 0/1
	 * mark the first and final TA (0x60e9c, 0x60f14..24, 0x60fb8).
	 * Every supported group starts and finishes the slice in one kick.
	 */
	ta->word_78 = 1;
	ta->flags = BIT(0) | BIT(1);
	ta->scissor = frag->scissor;
	ta->depth_bias = frag->depth_bias[0];
	return 0;
}

static int pvr_laguna_prepare_render_groups(struct pvr_job_data *data, u32 *count)
{
	for (u32 i = 0; i < *count; i++) {
		struct pvr_job *job = data[i].job;

		if (job->type != DRM_PVR_JOB_TYPE_GEOMETRY && job->type != DRM_PVR_JOB_TYPE_FRAGMENT)
			continue;

		if (job->type != DRM_PVR_JOB_TYPE_GEOMETRY || *count - i < 3 ||
		    pvr_laguna_finish_ta(job, data[i + 1].job, data[i + 2].job)) {
			*count = i;
			return -EINVAL;
		}

		i += 2;
	}
	return 0;
}

/* Geometry prepare waits on the PR's external dependencies before the
 * combined kick. Keep the full job's own dependencies for drm_sched.
 * The combined submission already orders these two earlier members.
 */
static int pvr_laguna_add_full_waits(struct pvr_job *geom, struct pvr_job *pr,
				     struct pvr_job *full)
{
	struct dma_fence *f;
	unsigned long index;

	xa_for_each(&full->base.dependencies, index, f) {
		struct drm_sched_fence *sf = to_drm_sched_fence(f);
		int err;

		if (sf == geom->base.s_fence || sf == pr->base.s_fence)
			continue;

		err = drm_sched_job_add_dependency(&pr->base, dma_fence_get(f));
		if (err)
			return err;
	}

	/* A replacement in the same scheduler timeline must not hide the
	 * geometry dependency which orders the PR scheduler after this kick.
	 */
	return can_combine_jobs(geom, pr) ? 0 : -EINVAL;
}

static struct dma_fence *
get_last_queued_job_scheduled_fence(struct pvr_queue *queue,
				    struct pvr_job_data *job_data,
				    u32 cur_job_pos)
{
	/* We iterate over the current job array in reverse order to grab the
	 * last to-be-queued job targeting the same queue.
	 */
	for (u32 i = cur_job_pos; i > 0; i--) {
		struct pvr_job *job = job_data[i - 1].job;

		if (job->ctx == queue->ctx && job->type == queue->type)
			return dma_fence_get(&job->base.s_fence->scheduled);
	}

	/* If we didn't find any, we just return the last queued job scheduled
	 * fence attached to the queue.
	 */
	return dma_fence_get(queue->last_queued_job_scheduled_fence);
}

static int
pvr_jobs_link_geom_frag(struct pvr_job_data *job_data, u32 *job_count)
{
	for (u32 i = 0; i < *job_count; i++) {
		struct pvr_job *geom_job = job_data[i].job;
		struct pvr_job *frag_job;
		struct pvr_queue *frag_queue;
		struct dma_fence *f;

		/* A paired PR was consumed with its TA on the previous iteration.
		 * A standalone ABI-41 PR has no FENCE_PR UFO and cannot release
		 * a TA that is stalled waiting for a partial render.
		 */
		if (IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41) &&
		    geom_job->pvr_dev->laguna &&
		    geom_job->fw_ccb_cmd_type == ROGUE_FWIF_CCB_CMD_TYPE_FRAG_PR) {
			*job_count = i;
			return -EINVAL;
		}

		if (i == *job_count - 1)
			break;
		frag_job = job_data[i + 1].job;
		if (!can_combine_jobs(geom_job, frag_job))
			continue;

		/* The fragment job will be submitted by the geometry queue. We
		 * need to make sure it comes after all the other fragment jobs
		 * queued before it.
		 */
		if (IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41) && geom_job->pvr_dev->laguna) {
			int err = pvr_laguna_add_full_waits(geom_job, frag_job, job_data[i + 2].job);

			if (err) {
				*job_count = i;
				return err;
			}
		}

		frag_queue = pvr_context_get_queue_for_job(frag_job->ctx,
							   frag_job->type);
		f = get_last_queued_job_scheduled_fence(frag_queue, job_data,
							i);
		if (f) {
			int err = drm_sched_job_add_dependency(&geom_job->base,
							       f);
			if (err) {
				*job_count = i;
				return err;
			}
		}

		i++;
	}

	/* Install pair references only after all fallible dependency additions.
	 * An aborted batch never reaches the scheduler's paired-job cleanup.
	 */
	for (u32 i = 0; i < *job_count - 1; i++) {
		struct pvr_job *geom_job = job_data[i].job;
		struct pvr_job *frag_job = job_data[i + 1].job;

		if (!can_combine_jobs(geom_job, frag_job))
			continue;

		/* The KCCB slot will be reserved by the geometry job, so we can
		 * drop the KCCB fence on the fragment job.
		 */
		pvr_kccb_fence_put(frag_job->kccb_fence);
		frag_job->kccb_fence = NULL;

		geom_job->paired_job = frag_job;
		frag_job->paired_job = geom_job;

		/* The geometry job pvr_job structure is used when the fragment
		 * job is being prepared by the GPU scheduler. Have the fragment
		 * job hold a reference on the geometry job to prevent it being
		 * freed until the fragment job has finished with it.
		 */
		pvr_job_get(geom_job);

		if (IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41) && geom_job->pvr_dev->laguna) {
			struct pvr_job *full = job_data[i + 2].job;

			frag_job->group_full = pvr_job_get(full);
			full->paired_job = pvr_job_get(geom_job);
			pvr_kccb_fence_put(full->kccb_fence);
			full->kccb_fence = NULL;
			i++;
		}

		/* Skip the fragment job we just paired to the geometry job. */
		i++;
	}

	return 0;
}

/**
 * pvr_submit_jobs() - Submit jobs to the GPU
 * @pvr_dev: Target PowerVR device.
 * @pvr_file: Pointer to PowerVR file structure.
 * @args: Ioctl args.
 *
 * This initial implementation is entirely synchronous; on return the GPU will
 * be idle. This will not be the case for future implementations.
 *
 * Returns:
 *  * 0 on success,
 *  * -%EFAULT if arguments can not be copied from user space, or
 *  * -%EINVAL on invalid arguments, or
 *  * Any other error.
 */
int
pvr_submit_jobs(struct pvr_device *pvr_dev, struct pvr_file *pvr_file,
		struct drm_pvr_ioctl_submit_jobs_args *args)
{
	struct pvr_job_data *job_data = NULL;
	struct drm_pvr_job *job_args;
	struct xarray signal_array;
	u32 jobs_alloced = 0;
	struct drm_exec exec;
	int err;

	if (!args->jobs.count)
		return -EINVAL;

	if (pvr_dev->laguna && !pvr_laguna_fw_ready(pvr_dev))
		return -EOPNOTSUPP;

	err = PVR_UOBJ_GET_ARRAY(job_args, &args->jobs);
	if (err)
		return err;

	job_data = kvmalloc_objs(*job_data, args->jobs.count,
				 GFP_KERNEL | __GFP_ZERO);
	if (!job_data) {
		err = -ENOMEM;
		goto out_free;
	}

	err = pvr_job_data_init(pvr_dev, pvr_file, job_args, &args->jobs.count,
				job_data);
	if (err)
		goto out_free;

	jobs_alloced = args->jobs.count;

	/*
	 * Flush MMU if needed - this has been deferred until now to avoid
	 * overuse of this expensive operation.
	 */
	err = pvr_mmu_flush_exec(pvr_dev, false);
	if (err)
		goto out_job_data_cleanup;

	drm_exec_init(&exec, DRM_EXEC_INTERRUPTIBLE_WAIT | DRM_EXEC_IGNORE_DUPLICATES, 0);

	xa_init_flags(&signal_array, XA_FLAGS_ALLOC);

	err = index_job_hwrts(job_data, args->jobs.count);
	if (err)
		goto out_exec_fini;

	err = prepare_job_resvs_for_each(&exec, job_data, args->jobs.count);
	if (err)
		goto out_exec_fini;

	err = prepare_job_syncs_for_each(pvr_file, job_data, &args->jobs.count,
					 &signal_array);
	if (err)
		goto out_exec_fini;

	if (pvr_dev->laguna && IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41)) {
		err = pvr_laguna_prepare_render_groups(job_data, &args->jobs.count);
		if (err)
			goto out_exec_fini;
	}

	err = pvr_jobs_link_geom_frag(job_data, &args->jobs.count);
	if (err)
		goto out_exec_fini;

	/* Anything after that point must succeed because we start exposing job
	 * finished fences to the outside world.
	 */
	update_job_resvs_for_each(job_data, args->jobs.count);
	push_jobs(job_data, args->jobs.count);
	pvr_sync_signal_array_push_fences(&signal_array);
	err = 0;

out_exec_fini:
	drm_exec_fini(&exec);
	pvr_sync_signal_array_cleanup(&signal_array);

out_job_data_cleanup:
	pvr_job_data_fini(job_data, jobs_alloced);

out_free:
	kvfree(job_data);
	kvfree(job_args);

	return err;
}
