// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#include <drm/drm_drv.h>
#include <drm/drm_managed.h>
#include <drm/drm_print.h>
#include <drm/gpu_scheduler.h>
#include <linux/overflow.h>

#include "pvr_cccb.h"
#include "pvr_context.h"
#include "pvr_device.h"
#include "pvr_drv.h"
#include "pvr_hwrt.h"
#include "pvr_job.h"
#include "pvr_laguna.h"
#include "pvr_queue.h"
#include "pvr_trace.h"
#include "pvr_vm.h"
#include "pvr_vm_diag.h"
#include "pvr-gpu-timing.h"

#include "pvr_rogue_fwif_client.h"

#define MAX_DEADLINE_MS 30000
#define SCHED_TIMEOUT_PERIOD (2 * MAX_DEADLINE_MS)

#define CTX_COMPUTE_CCCB_SIZE_LOG2 15
#define CTX_FRAG_CCCB_SIZE_LOG2 15
#define CTX_GEOM_CCCB_SIZE_LOG2 15

/* An exported fence can drop its last context reference after platform
 * remove. That release can also be the last DRM put on this very queue,
 * so a DRM-managed action cannot synchronously destroy it either.
 */
static DEFINE_MUTEX(laguna_sched_lock);
static struct workqueue_struct *laguna_sched_wq;
#define CTX_TRANSFER_CCCB_SIZE_LOG2 15

static int get_xfer_ctx_state_size(struct pvr_device *pvr_dev)
{
	u32 num_isp_store_registers;

	if (PVR_HAS_FEATURE(pvr_dev, xe_memory_hierarchy)) {
		num_isp_store_registers = 1;
	} else {
		int err;

		err = PVR_FEATURE_VALUE(pvr_dev, num_isp_ipp_pipes, &num_isp_store_registers);
		if (WARN_ON(err))
			return err;
	}

	return struct_size_t(struct rogue_fwif_frag_ctx_state,
			     frag_reg_isp_store, num_isp_store_registers);
}

static int get_frag_ctx_state_size(struct pvr_device *pvr_dev)
{
	u32 num_isp_store_registers;
	int err;

	if (PVR_HAS_FEATURE(pvr_dev, xe_memory_hierarchy)) {
		err = PVR_FEATURE_VALUE(pvr_dev, num_raster_pipes, &num_isp_store_registers);
		if (WARN_ON(err))
			return err;

		if (PVR_HAS_FEATURE(pvr_dev, gpu_multicore_support)) {
			u32 xpu_max_slaves;

			err = PVR_FEATURE_VALUE(pvr_dev, xpu_max_slaves, &xpu_max_slaves);
			if (WARN_ON(err))
				return err;

			num_isp_store_registers *= (1 + xpu_max_slaves);
		}
	} else {
		err = PVR_FEATURE_VALUE(pvr_dev, num_isp_ipp_pipes, &num_isp_store_registers);
		if (WARN_ON(err))
			return err;
	}

	return struct_size_t(struct rogue_fwif_frag_ctx_state,
			     frag_reg_isp_store, num_isp_store_registers);
}

static int get_ctx_state_size(struct pvr_device *pvr_dev, enum drm_pvr_job_type type)
{
	switch (type) {
	case DRM_PVR_JOB_TYPE_GEOMETRY:
		if (pvr_dev->laguna)
			return sizeof(struct pvr_laguna_fwif_geomctx_state);
		return sizeof(struct rogue_fwif_geom_ctx_state);
	case DRM_PVR_JOB_TYPE_FRAGMENT:
		if (pvr_dev->laguna)
			return sizeof(struct pvr_laguna_fwif_fragctx_state);
		return get_frag_ctx_state_size(pvr_dev);
	case DRM_PVR_JOB_TYPE_COMPUTE:
		if (pvr_dev->laguna)
			return sizeof(struct pvr_laguna_fwif_computectx_state);
		return sizeof(struct rogue_fwif_compute_ctx_state);
	case DRM_PVR_JOB_TYPE_TRANSFER_FRAG:
		/* A Laguna TDM context has no context state: stock DDK 26.1
		 * (rgxtdmtransfer.c) passes no context state memdesc to
		 * FWCommonContextAllocate(), and RGXFWIF_FWTDMCONTEXT is the
		 * common context alone.
		 */
		if (pvr_dev->laguna)
			return 0;
		return get_xfer_ctx_state_size(pvr_dev);
	}

	WARN(1, "Invalid queue type");
	return -EINVAL;
}

static u32 get_ctx_offset(struct pvr_device *pvr_dev, enum drm_pvr_job_type type)
{
	if (pvr_dev->laguna) {
		switch (type) {
		case DRM_PVR_JOB_TYPE_GEOMETRY:
			return offsetof(struct pvr_laguna_fwif_fwrendercontext,
					geom_context);
		case DRM_PVR_JOB_TYPE_FRAGMENT:
			return offsetof(struct pvr_laguna_fwif_fwrendercontext,
					frag_context);
		case DRM_PVR_JOB_TYPE_COMPUTE:
			return offsetof(struct pvr_laguna_fwif_fwcomputecontext,
					cdm_context);
		case DRM_PVR_JOB_TYPE_TRANSFER_FRAG:
			return offsetof(struct pvr_laguna_fwif_fwtransfercontext,
					tdm_context);
		}
		return 0;
	}

	switch (type) {
	case DRM_PVR_JOB_TYPE_GEOMETRY:
		return offsetof(struct rogue_fwif_fwrendercontext, geom_context);
	case DRM_PVR_JOB_TYPE_FRAGMENT:
		return offsetof(struct rogue_fwif_fwrendercontext, frag_context);
	case DRM_PVR_JOB_TYPE_COMPUTE:
		return offsetof(struct rogue_fwif_fwcomputecontext, cdm_context);
	case DRM_PVR_JOB_TYPE_TRANSFER_FRAG:
		return offsetof(struct rogue_fwif_fwtransfercontext, tq_context);
	}

	return 0;
}

static const char *
pvr_queue_fence_get_driver_name(struct dma_fence *f)
{
	return PVR_DRIVER_NAME;
}

static void pvr_queue_fence_release_work(struct work_struct *w)
{
	struct pvr_queue_fence *fence = container_of(w, struct pvr_queue_fence, release_work);

	pvr_context_put(fence->queue->ctx);
	dma_fence_free(&fence->base);
}

static void pvr_queue_fence_release(struct dma_fence *f)
{
	struct pvr_queue_fence *fence = container_of(f, struct pvr_queue_fence, base);
	struct pvr_device *pvr_dev = fence->queue->ctx->pvr_dev;

	queue_work(pvr_dev->sched_wq, &fence->release_work);
}

static const char *
pvr_queue_job_fence_get_timeline_name(struct dma_fence *f)
{
	struct pvr_queue_fence *fence = container_of(f, struct pvr_queue_fence, base);

	switch (fence->queue->type) {
	case DRM_PVR_JOB_TYPE_GEOMETRY:
		return "geometry";

	case DRM_PVR_JOB_TYPE_FRAGMENT:
		return "fragment";

	case DRM_PVR_JOB_TYPE_COMPUTE:
		return "compute";

	case DRM_PVR_JOB_TYPE_TRANSFER_FRAG:
		return "transfer";
	}

	WARN(1, "Invalid queue type");
	return "invalid";
}

static const char *
pvr_queue_cccb_fence_get_timeline_name(struct dma_fence *f)
{
	struct pvr_queue_fence *fence = container_of(f, struct pvr_queue_fence, base);

	switch (fence->queue->type) {
	case DRM_PVR_JOB_TYPE_GEOMETRY:
		return "geometry-cccb";

	case DRM_PVR_JOB_TYPE_FRAGMENT:
		return "fragment-cccb";

	case DRM_PVR_JOB_TYPE_COMPUTE:
		return "compute-cccb";

	case DRM_PVR_JOB_TYPE_TRANSFER_FRAG:
		return "transfer-cccb";
	}

	WARN(1, "Invalid queue type");
	return "invalid";
}

static const struct dma_fence_ops pvr_queue_job_fence_ops = {
	.get_driver_name = pvr_queue_fence_get_driver_name,
	.get_timeline_name = pvr_queue_job_fence_get_timeline_name,
	.release = pvr_queue_fence_release,
};

/**
 * pvr_queue_fence_is_ufo_backed() - Check if a dma_fence is backed by a UFO.
 * @f: The dma_fence to check.
 *
 * Return:
 * * true if the dma_fence is backed by a UFO, or
 * * false otherwise.
 */
static inline bool
pvr_queue_fence_is_ufo_backed(struct dma_fence *f)
{
	/*
	 * Currently the only dma_fence backed by a UFO object is the job fence,
	 * e.g. pvr_job::done_fence, wrapped by a pvr_queue_fence object.
	 */
	return f && f->ops == &pvr_queue_job_fence_ops;
}

/**
 * to_pvr_queue_job_fence() - Return a pvr_queue_fence object if the fence is
 * already backed by a UFO.
 * @f: The dma_fence to turn into a pvr_queue_fence.
 *
 * This could be called on:
 * - a job fence directly, in which case it simply returns the containing pvr_queue_fence;
 * - a drm_sched_fence's scheduled or finished fence, in which case it will first try to follow
 *   the parent pointer to find the job fence (note that the parent pointer is initialized
 *   only after the run_job() callback is called on the drm_sched_fence's owning job);
 * - any other dma_fence, in which case it will return NULL.
 *
 * Return:
 *  * A non-NULL pvr_queue_fence object if the dma_fence is backed by a UFO, or
 *  * NULL otherwise.
 */
static struct pvr_queue_fence *
to_pvr_queue_job_fence(struct dma_fence *f)
{
	struct drm_sched_fence *sched_fence = to_drm_sched_fence(f);

	if (sched_fence)
		f = sched_fence->parent;

	if (pvr_queue_fence_is_ufo_backed(f))
		return container_of(f, struct pvr_queue_fence, base);

	return NULL;
}

static const struct dma_fence_ops pvr_queue_cccb_fence_ops = {
	.get_driver_name = pvr_queue_fence_get_driver_name,
	.get_timeline_name = pvr_queue_cccb_fence_get_timeline_name,
	.release = pvr_queue_fence_release,
};

/**
 * pvr_queue_fence_put() - Put wrapper for pvr_queue_fence objects.
 * @f: The dma_fence object to put.
 *
 * If the pvr_queue_fence has been initialized, we call dma_fence_put(),
 * otherwise we free the object with dma_fence_free(). This allows us
 * to do the right thing before and after pvr_queue_fence_init() had been
 * called.
 */
static void pvr_queue_fence_put(struct dma_fence *f)
{
	if (!f)
		return;

	if (WARN_ON(f->ops &&
		    f->ops != &pvr_queue_cccb_fence_ops &&
		    f->ops != &pvr_queue_job_fence_ops))
		return;

	/* If the fence hasn't been initialized yet, free the object directly. */
	if (f->ops)
		dma_fence_put(f);
	else
		dma_fence_free(f);
}

/**
 * pvr_queue_fence_alloc() - Allocate a pvr_queue_fence fence object
 *
 * Call this function to allocate job CCCB and done fences. This only
 * allocates the objects. Initialization happens when the underlying
 * dma_fence object is to be returned to drm_sched (in prepare_job() or
 * run_job()).
 *
 * Return:
 *  * A valid pointer if the allocation succeeds, or
 *  * NULL if the allocation fails.
 */
static struct dma_fence *
pvr_queue_fence_alloc(void)
{
	struct pvr_queue_fence *fence;

	fence = kzalloc_obj(*fence);
	if (!fence)
		return NULL;

	return &fence->base;
}

/**
 * pvr_queue_fence_init() - Initializes a pvr_queue_fence object.
 * @f: The fence to initialize
 * @queue: The queue this fence belongs to.
 * @fence_ops: The fence operations.
 * @fence_ctx: The fence context.
 *
 * Wrapper around dma_fence_init() that takes care of initializing the
 * pvr_queue_fence::queue field too.
 */
static void
pvr_queue_fence_init(struct dma_fence *f,
		     struct pvr_queue *queue,
		     const struct dma_fence_ops *fence_ops,
		     struct pvr_queue_fence_ctx *fence_ctx)
{
	struct pvr_queue_fence *fence = container_of(f, struct pvr_queue_fence, base);

	pvr_context_get(queue->ctx);
	fence->queue = queue;
	INIT_WORK(&fence->release_work, pvr_queue_fence_release_work);
	dma_fence_init(&fence->base, fence_ops,
		       &fence_ctx->lock, fence_ctx->id,
		       atomic64_inc_return(&fence_ctx->seqno));
}

/**
 * pvr_queue_cccb_fence_init() - Initializes a CCCB fence object.
 * @fence: The fence to initialize.
 * @queue: The queue this fence belongs to.
 *
 * Initializes a fence that can be used to wait for CCCB space.
 *
 * Should be called in the ::prepare_job() path, so the fence returned to
 * drm_sched is valid.
 */
static void
pvr_queue_cccb_fence_init(struct dma_fence *fence, struct pvr_queue *queue)
{
	pvr_queue_fence_init(fence, queue, &pvr_queue_cccb_fence_ops,
			     &queue->cccb_fence_ctx.base);
}

/**
 * pvr_queue_job_fence_init() - Initializes a job done fence object.
 * @fence: The fence to initialize.
 * @queue: The queue this fence belongs to.
 *
 * Initializes a fence that will be signaled when the GPU is done executing
 * a job.
 *
 * Should be called *before* the ::run_job() path, so the fence is initialised
 * before being placed in the pending_list.
 */
static void
pvr_queue_job_fence_init(struct dma_fence *fence, struct pvr_queue *queue)
{
	if (!fence->ops)
		pvr_queue_fence_init(fence, queue, &pvr_queue_job_fence_ops,
				     &queue->job_fence_ctx);
}

/**
 * pvr_queue_fence_ctx_init() - Queue fence context initialization.
 * @fence_ctx: The context to initialize
 */
static void
pvr_queue_fence_ctx_init(struct pvr_queue_fence_ctx *fence_ctx)
{
	spin_lock_init(&fence_ctx->lock);
	fence_ctx->id = dma_fence_context_alloc(1);
	atomic64_set(&fence_ctx->seqno, 0);
}

static u32 ufo_cmds_size(const struct pvr_cccb *cccb, u32 elem_count)
{
	/* We can pass at most ROGUE_FWIF_CCB_CMD_MAX_UFOS per UFO-related command. */
	u32 full_cmd_count = elem_count / ROGUE_FWIF_CCB_CMD_MAX_UFOS;
	u32 remaining_elems = elem_count % ROGUE_FWIF_CCB_CMD_MAX_UFOS;
	u32 size = full_cmd_count *
		   pvr_cccb_get_size_of_cmd_with_hdr_for(cccb,
							 ROGUE_FWIF_CCB_CMD_MAX_UFOS *
							 sizeof(struct rogue_fwif_ufo));

	if (remaining_elems) {
		size += pvr_cccb_get_size_of_cmd_with_hdr_for(cccb,
							      remaining_elems *
							      sizeof(struct rogue_fwif_ufo));
	}

	return size;
}

static bool uses_laguna_abi41(const struct pvr_cccb *cccb)
{
	return IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41) && cccb->laguna;
}

static u32 job_cmds_size(const struct pvr_cccb *cccb, struct pvr_job *job, u32 ufo_wait_count)
{
	u32 pr_fence_size = 0;
	u32 full_size = 0;

	if (job->group_full)
		full_size = pvr_cccb_get_size_of_cmd_with_hdr_for(cccb, job->group_full->cmd_len) +
			    ufo_cmds_size(cccb, 1);

	if (job->paired_job && job->type == DRM_PVR_JOB_TYPE_FRAGMENT) {
		if (uses_laguna_abi41(cccb))
			pr_fence_size = ufo_cmds_size(cccb, 1);
		else
			ufo_wait_count++;
	}

	/*
	 * Batch ordinary waits, then reserve the job payload and its completion update.
	 * ABI 41 puts the paired geometry wait in a separate PR command.
	 */
	return ufo_cmds_size(cccb, ufo_wait_count) + pr_fence_size + full_size +
	       pvr_cccb_get_size_of_cmd_with_hdr_for(cccb, job->cmd_len) +
	       ufo_cmds_size(cccb, 1);
}

static bool
is_paired_job_fence(struct dma_fence *fence, struct pvr_job *job)
{
	/* This assumes "fence" is one of "job"'s drm_sched_job::dependencies */
	return job->type == DRM_PVR_JOB_TYPE_FRAGMENT &&
	       job->paired_job &&
	       &job->paired_job->base.s_fence->scheduled == fence;
}

/* A scheduled native dependency may still need a wait in the client ring.
 * Keep the first hardware fence in case these waits themselves prevent the
 * sequence fitting. The job owns the dependencies throughout this check.
 */
static bool pvr_queue_job_fits(struct pvr_queue *queue, struct pvr_job *job,
			       struct dma_fence **wait)
{
	struct dma_fence *first = NULL, *fence;
	unsigned long index;
	u32 waits = 0, bytes;

	xa_for_each(&job->base.dependencies, index, fence) {
		struct pvr_queue_fence *native;

		if (is_paired_job_fence(fence, job))
			continue;

		native = to_pvr_queue_job_fence(fence);
		if (!native || dma_fence_is_signaled(&native->base))
			continue;

		if (!first)
			first = &native->base;
		/* Even the UFO payload alone would exceed the ring. */
		if (++waits > queue->cccb.size / sizeof(struct rogue_fwif_ufo))
			break;
	}

	bytes = job_cmds_size(&queue->cccb, job, waits);
	if (pvr_cccb_cmdseq_fits(&queue->cccb, bytes)) {
		job->cccb_bytes = bytes;
		return true;
	}

	/* Do not wait for space in an empty ring when wrapping this many
	 * native waits could exhaust it. Wait for one of the source jobs
	 * instead. The next prepare will omit its completed UFO.
	 */
	if (wait && first && !pvr_cccb_cmdseq_can_fit(&queue->cccb, bytes))
		*wait = dma_fence_get(first);
	return false;
}

/**
 * pvr_queue_get_job_cccb_fence() - Get the CCCB fence attached to a job.
 * @queue: The queue this job will be submitted to.
 * @job: The job to get the CCCB fence on.
 *
 * The CCCB fence is a synchronization primitive allowing us to delay job
 * submission until there's enough space in the CCCB to submit the job.
 *
 * Return:
 *  * NULL if there's enough space in the CCCB to submit this job, or
 *  * A valid dma_fence object otherwise.
 */
static struct dma_fence *
pvr_queue_get_job_cccb_fence(struct pvr_queue *queue, struct pvr_job *job)
{
	struct pvr_queue_fence *cccb_fence;
	struct dma_fence *wait = NULL;

	mutex_lock(&queue->cccb_fence_ctx.job_lock);
	/* An IRQ may already have admitted the job and dropped this fence. */
	if (!job->cccb_fence)
		goto out_unlock;

	/* Count remaining native dependencies and check if the job fits in the CCCB. */
	if (pvr_queue_job_fits(queue, job, &wait)) {
		pvr_queue_fence_put(job->cccb_fence);
		job->cccb_fence = NULL;
		goto out_unlock;
	}

	if (wait)
		goto out_unlock;

	/* There should be no job attached to the CCCB fence context:
	 * drm_sched_entity guarantees that jobs are submitted one at a time.
	 */
	if (WARN_ON(queue->cccb_fence_ctx.job))
		pvr_job_put(queue->cccb_fence_ctx.job);

	queue->cccb_fence_ctx.job = pvr_job_get(job);

	/* Initialize the fence before returning it. */
	cccb_fence = container_of(job->cccb_fence, struct pvr_queue_fence, base);
	if (!WARN_ON(cccb_fence->queue))
		pvr_queue_cccb_fence_init(job->cccb_fence, queue);
	wait = dma_fence_get(job->cccb_fence);

out_unlock:
	mutex_unlock(&queue->cccb_fence_ctx.job_lock);

	return wait;
}

static struct dma_fence *
pvr_queue_get_paired_frag_job_dep(struct pvr_job *job)
{
	struct pvr_job *frag_job = job->type == DRM_PVR_JOB_TYPE_GEOMETRY ?
				   job->paired_job : NULL;
	struct pvr_queue *frag_queue = frag_job ? frag_job->ctx->queues.fragment : NULL;
	struct dma_fence *f;
	unsigned long index;

	if (!frag_job)
		return NULL;

	/* Have the geometry job wait on the paired fragment job's dependencies as well. */
	xa_for_each(&frag_job->base.dependencies, index, f) {
		/* Skip already signaled fences. */
		if (dma_fence_is_signaled(f))
			continue;

		/*
		 * The paired job fence won't be signaled until both jobs have
		 * been submitted, so we can't wait on it to schedule them.
		 */
		if (f == &job->base.s_fence->scheduled)
			continue;

		return dma_fence_get(f);
	}

	/* Initialize the paired fragment job's done_fence, so we can signal it. */
	pvr_queue_job_fence_init(frag_job->done_fence, frag_queue);
	if (frag_job->group_full)
		pvr_queue_job_fence_init(frag_job->group_full->done_fence, frag_queue);

	return pvr_queue_get_job_cccb_fence(frag_queue, frag_job);
}

/* Entity kill also signals geom.scheduled, even if geometry never ran.
 * Give an unsubmitted fragment a valid failed fence before job_begin
 * exposes it to the IRQ's pending-list walk. Keep an earlier PM error.
 */
static void pvr_laguna_prepare_companion(struct pvr_job *job, struct pvr_queue *queue)
{
	if (READ_ONCE(job->paired_job->group_submitted))
		return;

	pvr_queue_job_fence_init(job->done_fence, queue);
	if (!dma_fence_is_signaled(job->done_fence)) {
		dma_fence_set_error(job->done_fence, -ECANCELED);
		dma_fence_signal(job->done_fence);
	}
}

/**
 * pvr_queue_prepare_job() - Return the next internal dependencies expressed as a dma_fence.
 * @sched_job: The job to query the next internal dependency on
 * @s_entity: The entity this job is queue on.
 *
 * After iterating over drm_sched_job::dependencies, drm_sched let the driver return
 * its own internal dependencies. We use this function to return our internal dependencies.
 */
static struct dma_fence *
pvr_queue_prepare_job(struct drm_sched_job *sched_job,
		      struct drm_sched_entity *s_entity)
{
	struct pvr_job *job = container_of(sched_job, struct pvr_job, base);
	struct pvr_queue *queue = container_of(s_entity, struct pvr_queue, entity);
	struct dma_fence *internal_dep = NULL;
	int idx;

	if (job->type == DRM_PVR_JOB_TYPE_FRAGMENT && job->paired_job) {
		if (uses_laguna_abi41(&queue->cccb)) {
			pvr_laguna_prepare_companion(job, queue);
			return NULL;
		}
		if (job->has_pm_ref)
			return NULL;
	}

	/*
	 * Initialize the done_fence, so we can signal it. This must be done
	 * here because otherwise by the time of run_job() the job will end up
	 * in the pending list without a valid fence.
	 */
	pvr_queue_job_fence_init(job->done_fence, queue);

	/* CCCB fence is used to make sure we have enough space in the CCCB to
	 * submit our commands.
	 */
	/* Unplug drains prepare as well as run_job: no new waiter can be
	 * installed after the disconnect sweep, and no ring is read after fini.
	 */
	if (job->pvr_dev->laguna && !drm_dev_enter(from_pvr_device(job->pvr_dev), &idx))
		return NULL;
	internal_dep = pvr_queue_get_job_cccb_fence(queue, job);

	if (!internal_dep)
		internal_dep = pvr_queue_get_paired_frag_job_dep(job);

	/* Claim one kernel-ring slot per kick, after both client rings and
	 * the paired fragment's dependencies are ready.
	 */
	if (!internal_dep && job->kccb_fence)
		internal_dep = pvr_kccb_reserve_slot(job->pvr_dev, job->kccb_fence);

	if (job->pvr_dev->laguna)
		drm_dev_exit(idx);
	return internal_dep;
}

/**
 * pvr_queue_update_active_state_locked() - Update the queue active state.
 * @queue: Queue to update the state on.
 *
 * Must be called with
 * pvr_device::queue::lock held.
 */
static void pvr_queue_update_active_state_locked(struct pvr_queue *queue)
{
	struct pvr_device *pvr_dev = queue->ctx->pvr_dev;

	lockdep_assert_held(&pvr_dev->queues.lock);

	/* The queue is temporary out of any list when it's being reset,
	 * we don't want a call to pvr_queue_update_active_state_locked()
	 * to re-insert it behind our back.
	 */
	if (list_empty(&queue->node))
		return;

	if (!atomic_read(&queue->in_flight_job_count))
		list_move_tail(&queue->node, &pvr_dev->queues.idle);
	else
		list_move_tail(&queue->node, &pvr_dev->queues.active);
}

static void pvr_queue_write_job_update(struct pvr_queue *queue, struct pvr_job *job)
{
	struct rogue_fwif_ufo update;

	pvr_cccb_write_command_with_header(&queue->cccb, job->fw_ccb_cmd_type,
					   job->cmd_len, job->cmd, job->id, job->id);
	pvr_fw_object_get_fw_addr(queue->timeline_ufo.fw_obj, &update.addr);
	update.value = job->done_fence->seqno;
	pvr_cccb_write_command_with_header(&queue->cccb, ROGUE_FWIF_CCB_CMD_TYPE_UPDATE,
					   sizeof(update), &update, 0, 0);
}

static void pvr_queue_submit_job_to_cccb(struct pvr_job *job)
{
	struct pvr_queue *queue = container_of(job->base.sched, struct pvr_queue, scheduler);
	struct rogue_fwif_ufo ufos[ROGUE_FWIF_CCB_CMD_MAX_UFOS];
	struct pvr_cccb *cccb = &queue->cccb;
	bool laguna_abi41 = uses_laguna_abi41(cccb);
	u32 wait_cmd = laguna_abi41 ? ROGUE_FWIF_CCB_CMD_TYPE_FENCE :
				      ROGUE_FWIF_CCB_CMD_TYPE_FENCE_PR;
	struct pvr_queue_fence *jfence;
	struct dma_fence *fence;
	unsigned long index;
	u32 ufo_count = 0;

	if (cccb->laguna)
		pvr_cccb_begin_cmdseq(cccb, job->cccb_bytes);

	xa_for_each(&job->base.dependencies, index, fence) {
		if (is_paired_job_fence(fence, job))
			continue;

		jfence = to_pvr_queue_job_fence(fence);
		if (!jfence)
			continue;

		/* Some dependencies might have been signaled since prepare_job() */
		if (dma_fence_is_signaled(&jfence->base))
			continue;

		pvr_fw_object_get_fw_addr(jfence->queue->timeline_ufo.fw_obj,
					  &ufos[ufo_count].addr);
		ufos[ufo_count++].value = jfence->base.seqno;

		if (ufo_count == ARRAY_SIZE(ufos)) {
			pvr_cccb_write_command_with_header(cccb, wait_cmd,
							   sizeof(ufos), ufos, 0, 0);
			ufo_count = 0;
		}
	}

	if (job->type == DRM_PVR_JOB_TYPE_FRAGMENT && job->paired_job) {
		/* The ABI-41 PR fence has exactly one UFO in the 3D CCB. */
		if (laguna_abi41 && ufo_count) {
			pvr_cccb_write_command_with_header(cccb, wait_cmd,
							   sizeof(ufos[0]) * ufo_count,
							   ufos, 0, 0);
			ufo_count = 0;
		}
		wait_cmd = ROGUE_FWIF_CCB_CMD_TYPE_FENCE_PR;
		/*
		 * The loop above will only process dependencies backed by a UFO i.e. with
		 * a valid parent fence assigned, but the paired job dependency won't have
		 * one until both jobs have been submitted. Access the parent fence directly
		 * here instead, submitting it last as partial render fence.
		 */
		jfence = to_pvr_queue_job_fence(job->paired_job->done_fence);
		if (!WARN_ON(!jfence)) {
			pvr_fw_object_get_fw_addr(jfence->queue->timeline_ufo.fw_obj,
						  &ufos[ufo_count].addr);
			ufos[ufo_count++].value = job->paired_job->done_fence->seqno;
		}
	}

	if (ufo_count) {
		pvr_cccb_write_command_with_header(cccb, wait_cmd,
						   sizeof(ufos[0]) * ufo_count, ufos, 0, 0);
	}

	if (job->type == DRM_PVR_JOB_TYPE_GEOMETRY && job->paired_job) {
		struct rogue_fwif_ufo *pr_fence;

		if (laguna_abi41) {
			struct pvr_laguna_cmd_ta *cmd = job->cmd;

			pr_fence = &cmd->pr_fence;
		} else {
			struct rogue_fwif_cmd_geom *cmd = job->cmd;

			pr_fence = &cmd->partial_render_geom_frag_fence;
		}

		/* The paired FENCE_PR waits for the next value of this same UFO. */
		pvr_fw_object_get_fw_addr(queue->timeline_ufo.fw_obj, &pr_fence->addr);
		pr_fence->value = job->done_fence->seqno - 1;
	}

	pvr_queue_write_job_update(queue, job);
	if (job->group_full)
		pvr_queue_write_job_update(queue, job->group_full);
}

/* queues.lock serializes the IRQ and a paired job catching up in run_job.
 * The reset path takes the queue off the active/idle lists before taking
 * exclusive ownership of pending jobs.
 */
#define LGA_TIMING_SOURCE 1
#include "gpu-timing-ring.inc"

void pvr_gpu_timing_init(void)
{
	timing_debugfs_init("laguna_gpu_job_timing");
}

void pvr_gpu_timing_fini(void)
{
	timing_debugfs_fini();
}

static void pvr_timing_job(const struct pvr_job *job, u32 kind, u64 time,
			   u64 a, u64 b, u64 c, int status)
{
	const struct dma_fence *f = &job->base.s_fence->finished;

	timing_emit(&(struct lga_timing_row) {
		.ns = time, .kind = kind, .context = f->context, .seqno = f->seqno,
		.vm = pvr_vm_diag_cookie(job->ctx->vm_ctx),
		.ctx_id = job->ctx->ctx_id, .job_type = job->type, .job_id = job->id,
		.cmd_type = job->fw_ccb_cmd_type,
		.a = a, .b = b, .c = c, .status = status,
	});
}

static void pvr_timing_publish(const struct pvr_job *job, const struct lga_timing_kick *kick,
			       u64 epoch)
{
	u64 ring = kick->slot | ((u64)kick->rd << 16) | ((u64)kick->next << 32);

	pvr_timing_job(job, LGA_JOB_PUBLISH, kick->ns, epoch, ring, kick->exec, 0);
}

static bool pvr_queue_complete_job(struct pvr_queue *queue, struct pvr_job *job, u32 seqno, bool catch_up)
{
	if (!job->fw_published || (s32)(seqno - lower_32_bits(job->done_fence->seqno)) < 0)
		return false;

	if (!dma_fence_is_signaled(job->done_fence)) {
		if (queue->ctx->pvr_dev->laguna) {
			if (job->done_fence->seqno > queue->host_signaled_seqno)
				WRITE_ONCE(job->fw_retired, true);
			else
				dma_fence_set_error(job->done_fence, -EIO);
			/* The firmware skipped or reset this job's work. */
			if (queue->reset_error_seqno &&
			    job->done_fence->seqno >= queue->reset_error_seqno)
				dma_fence_set_error(job->done_fence, -EIO);
		}
		if (queue->ctx->pvr_dev->laguna && timing_enabled())
			pvr_timing_job(job, LGA_JOB_TIMELINE, ktime_get_ns(), seqno,
				       job->done_fence->seqno, catch_up, job->done_fence->error);
		dma_fence_signal(job->done_fence);
		pvr_job_release_pm_ref(job);
		atomic_dec(&queue->in_flight_job_count);
	}
	return true;
}

static void pvr_laguna_check_paired_completion(struct pvr_job *job)
{
	struct pvr_device *dev = job->pvr_dev;
	struct pvr_queue *queue = job->ctx->queues.fragment;

	/* The combined kick can finish before drm_sched_job_begin() puts
	 * this fragment on pending_list. The only completion IRQ may have
	 * already inspected that list. Check the same FW timeline again.
	 */
	mutex_lock(&dev->queues.lock);
	if (!list_empty(&queue->node)) {
		pvr_queue_complete_job(queue, job, READ_ONCE(*queue->timeline_ufo.value), true);
		pvr_queue_update_active_state_locked(queue);
	}
	mutex_unlock(&dev->queues.lock);
}

static void pvr_queue_diag_group(struct pvr_job *job, bool published)
{
	pvr_vm_diag_kick(job, published);
	if (job->paired_job) {
		pvr_vm_diag_kick(job->paired_job, published);
		if (job->paired_job->group_full)
			pvr_vm_diag_kick(job->paired_job->group_full, published);
	}
}

/*
 * The client woff is private to the queue writer until the KCCB kick
 * publishes it. A rejected kick can therefore discard the entire group,
 * including wrap padding. G waits for the preceding fragment's scheduled
 * fence (signaled after run_job returns). The paired fragment in turn waits
 * for G.scheduled and blocks later writes from its entity until then.
 */
static int pvr_queue_publish_jobs(struct pvr_job *job)
{
	struct pvr_device *dev = job->pvr_dev;
	struct pvr_queue *queue = container_of(job->base.sched, struct pvr_queue, scheduler);
	struct pvr_job *frag = job->paired_job;
	struct pvr_queue *frag_queue = frag ? job->ctx->queues.fragment : NULL;
	u32 saved_woff = queue->cccb.write_offset;
	u32 saved_frag_woff = frag ? frag_queue->cccb.write_offset : 0;
	u32 ctx_addr = pvr_context_get_fw_addr(job->ctx);
	struct lga_timing_kick kick;
	struct lga_timing_kick *sample = dev->laguna && timing_enabled() ? &kick : NULL;
	int err;

	pvr_queue_submit_job_to_cccb(job);
	if (frag)
		pvr_queue_submit_job_to_cccb(frag);

	/* An IRQ may arrive as soon as the doorbell is written. Pair the
	 * publication with active-list insertion before it can inspect jobs.
	 */
	mutex_lock(&dev->queues.lock);
	pvr_queue_diag_group(job, false);
	if (frag)
		err = pvr_cccb_send_kccb_combined_kick(dev, &queue->cccb, &frag_queue->cccb,
						       ctx_addr + queue->ctx_offset,
						       ctx_addr + frag_queue->ctx_offset,
						       job->hwrt, !frag->group_full &&
						       frag->fw_ccb_cmd_type ==
						       ROGUE_FWIF_CCB_CMD_TYPE_FRAG_PR, &job->kick_epoch, sample);
	else
		err = pvr_cccb_send_kccb_kick(dev, &queue->cccb, ctx_addr + queue->ctx_offset,
					      job->hwrt, &job->kick_epoch, sample);
	if (err) {
		queue->cccb.write_offset = saved_woff;
		if (frag)
			frag_queue->cccb.write_offset = saved_frag_woff;
	} else {
		ktime_t now = ktime_get();

		job->fw_published = true;
		job->kick_time = now;
		atomic_inc(&queue->in_flight_job_count);
		pvr_queue_update_active_state_locked(queue);
		if (frag) {
			frag->fw_published = true;
			frag->kick_epoch = job->kick_epoch;
			frag->kick_time = now;
			if (frag->group_full) {
				frag->group_full->fw_published = true;
				frag->group_full->kick_epoch = job->kick_epoch;
				frag->group_full->kick_time = now;
			}
			atomic_add(frag->group_full ? 2 : 1, &frag_queue->in_flight_job_count);
			pvr_queue_update_active_state_locked(frag_queue);
		}
		if (sample) {
			pvr_timing_publish(job, sample, job->kick_epoch);
			if (frag) {
				pvr_timing_publish(frag, sample, job->kick_epoch);
				if (frag->group_full)
					pvr_timing_publish(frag->group_full, sample, job->kick_epoch);
			}
		}
		pvr_queue_diag_group(job, true);
	}
	mutex_unlock(&dev->queues.lock);
	return err;
}

/**
 * pvr_queue_submit_job() - Submit a job to the FW.
 * @sched_job: The job to submit.
 *
 * This function is called when all non-native dependencies have been met and
 * when the commands resulting from this job are guaranteed to fit in the CCCB.
 */
static struct dma_fence *pvr_queue_submit_job(struct drm_sched_job *sched_job)
{
	struct pvr_job *job = container_of(sched_job, struct pvr_job, base);
	struct pvr_device *pvr_dev = job->pvr_dev;
	int err;

	/* The fragment job is issued along the geometry job when we use combined
	 * geom+frag kicks. When we get there, we should simply return the
	 * done_fence that's been initialized earlier.
	 */
	if (job->paired_job && job->type == DRM_PVR_JOB_TYPE_FRAGMENT &&
	    job->done_fence->ops) {
		if (pvr_dev->laguna && IS_ENABLED(CONFIG_DRM_POWERVR_LAGUNA_FW_ABI_41) &&
		    !READ_ONCE(job->paired_job->group_submitted))
			return ERR_PTR(job->done_fence->error ?: -ECANCELED);
		if (pvr_dev->laguna)
			pvr_laguna_check_paired_completion(job);
		return dma_fence_get(job->done_fence);
	}

	/* The only kind of jobs that can be paired are geometry and fragment, and
	 * we bail out early if we see a fragment job that's paired with a geometry job.
	 * Paired jobs must also target the same context and point to the same HWRT.
	 */
	if (WARN_ON(job->paired_job &&
		    (job->type != DRM_PVR_JOB_TYPE_GEOMETRY ||
		     job->paired_job->type != DRM_PVR_JOB_TYPE_FRAGMENT ||
		     job->hwrt != job->paired_job->hwrt ||
		     job->ctx != job->paired_job->ctx)))
		return ERR_PTR(-EINVAL);

	err = pvr_job_get_pm_ref(job);
	if (err)
		goto err_cancel_slot;

	if (job->paired_job) {
		err = pvr_job_get_pm_ref(job->paired_job);
		if (err) {
			pvr_job_release_pm_ref(job);
			goto err_cancel_slot;
		}
	}

	if (job->paired_job && job->paired_job->group_full) {
		err = pvr_job_get_pm_ref(job->paired_job->group_full);
		if (err) {
			pvr_job_release_pm_ref(job->paired_job);
			pvr_job_release_pm_ref(job);
			goto err_cancel_slot;
		}
	}

	/* The reserved send below consumes the slot. */
	pvr_kccb_fence_put(job->kccb_fence);
	job->kccb_fence = NULL;

	if (job->paired_job && job->paired_job->group_full)
		pvr_laguna_demand_hint(pvr_dev);

	err = pvr_queue_publish_jobs(job);
	if (err) {
		pvr_job_release_pm_ref(job);
		if (job->paired_job) {
			pvr_job_release_pm_ref(job->paired_job);
			if (job->paired_job->group_full)
				pvr_job_release_pm_ref(job->paired_job->group_full);
		}
		goto err_companions;
	}

	trace_pvr_job_submit_fw(job);
	if (job->paired_job) {
		struct pvr_job *full = job->paired_job->group_full;

		trace_pvr_job_submit_fw(job->paired_job);
		if (full) {
			struct pvr_context *ctx = job->ctx;

			dma_fence_put(ctx->last_group_scheduled);
			ctx->last_group_scheduled = dma_fence_get(&full->base.s_fence->scheduled);
			WRITE_ONCE(job->group_submitted, true);
			trace_pvr_job_submit_fw(full);
		}
	}

	return dma_fence_get(job->done_fence);

err_cancel_slot:
	pvr_kccb_cancel_job_slot(pvr_dev, job->kccb_fence);
	job->kccb_fence = NULL;
err_companions:
	if (pvr_dev->laguna && timing_enabled()) {
		u64 time = ktime_get_ns();

		pvr_timing_job(job, LGA_JOB_REJECTED, time, 0, 0, 0, err);
		if (job->paired_job) {
			pvr_timing_job(job->paired_job, LGA_JOB_REJECTED, time, 0, 0, 0, err);
			if (job->paired_job->group_full)
				pvr_timing_job(job->paired_job->group_full, LGA_JOB_REJECTED,
					       time, 0, 0, 0, err);
		}
	}
	if (job->paired_job) {
		/* The paired scheduler takes this fence as its parent. There
		 * will be no fragment interrupt for an unsubmitted kick.
		 */
		dma_fence_set_error(job->paired_job->done_fence, err);
		dma_fence_signal(job->paired_job->done_fence);
		if (job->paired_job->group_full) {
			struct dma_fence *done = job->paired_job->group_full->done_fence;

			dma_fence_set_error(done, err);
			dma_fence_signal(done);
		}
	}
	return ERR_PTR(err);
}

static struct dma_fence *pvr_queue_run_job(struct drm_sched_job *sched_job)
{
	struct pvr_job *job = container_of(sched_job, struct pvr_job, base);
	struct pvr_device *dev = job->pvr_dev;
	struct dma_fence *f;
	int idx;

	if (!dev->laguna)
		return pvr_queue_submit_job(sched_job);
	if (drm_dev_enter(from_pvr_device(dev), &idx)) {
		if (timing_enabled())
			pvr_timing_job(job, LGA_JOB_DISPATCH, ktime_get_ns(), 0, 0, 0, 0);
		f = pvr_queue_submit_job(sched_job);
		drm_dev_exit(idx);
		return f;
	}

	/* A combined kick may already own the companion's PM reference
	 * and in-flight count. Its IRQ or timeout still owns completion.
	 */
	if (job->fw_published)
		return dma_fence_get(job->done_fence);
	pvr_kccb_cancel_job_slot(dev, job->kccb_fence);
	job->kccb_fence = NULL;
	return ERR_PTR(-ENODEV);
}

/* Return the CCCB waiter's reference to be put outside queues.lock. */
static struct pvr_job *pvr_queue_disconnect_waiter(struct pvr_queue *queue)
{
	struct pvr_job *job;

	mutex_lock(&queue->cccb_fence_ctx.job_lock);
	job = queue->cccb_fence_ctx.job;
	if (job) {
		queue->cccb_fence_ctx.job = NULL;
		dma_fence_set_error(job->cccb_fence, -ENODEV);
		dma_fence_signal(job->cccb_fence);
		pvr_queue_fence_put(job->cccb_fence);
		job->cccb_fence = NULL;
	}
	mutex_unlock(&queue->cccb_fence_ctx.job_lock);
	return job;
}

static void pvr_queue_disconnect_list(struct list_head *queues, struct list_head *cancelled)
{
	struct pvr_queue *queue;

	list_for_each_entry(queue, queues, node) {
		struct pvr_job *job = pvr_queue_disconnect_waiter(queue);

		/* The waiter reference prevents final put from using retire_node. */
		if (job)
			list_add_tail(&job->retire_node, cancelled);
	}
}

void pvr_queue_device_unplug(struct pvr_device *dev)
{
	struct pvr_job *job, *next;
	LIST_HEAD(cancelled);

	drm_dev_unplug(from_pvr_device(dev));
	pvr_laguna_demand_pause(dev, true);
	pvr_kccb_disconnect_waiters(dev);

	mutex_lock(&dev->queues.lock);
	pvr_queue_disconnect_list(&dev->queues.active, &cancelled);
	pvr_queue_disconnect_list(&dev->queues.idle, &cancelled);
	mutex_unlock(&dev->queues.lock);

	list_for_each_entry_safe(job, next, &cancelled, retire_node) {
		list_del_init(&job->retire_node);
		pvr_job_put(job);
	}
}

static void pvr_queue_stop(struct pvr_queue *queue, struct pvr_job *bad_job)
{
	drm_sched_stop(&queue->scheduler, bad_job ? &bad_job->base : NULL);
}

/* Do not mistake a host-forced update for firmware retirement, including
 * at the 32-bit wire wrap or for a companion not yet on pending_list.
 */
static void pvr_queue_force_timeline_locked(struct pvr_queue *queue)
{
	u64 seqno = atomic64_read(&queue->job_fence_ctx.seqno);

	lockdep_assert_held(&queue->ctx->pvr_dev->queues.lock);
	queue->host_signaled_seqno = seqno;
	WRITE_ONCE(*queue->timeline_ufo.value, lower_32_bits(seqno));
}

static void pvr_queue_start(struct pvr_queue *queue)
{
	struct pvr_job *job;

	/* Make sure we CPU-signal the UFO object, so other queues don't get
	 * blocked waiting on it.
	 */
	pvr_queue_force_timeline_locked(queue);

	list_for_each_entry(job, &queue->scheduler.pending_list, base.list) {
		if (dma_fence_is_signaled(job->done_fence)) {
			/* Jobs might have completed after drm_sched_stop() was called.
			 * In that case, re-assign the parent field to the done_fence.
			 */
			WARN_ON(job->base.s_fence->parent);
			job->base.s_fence->parent = dma_fence_get(job->done_fence);
		} else {
			/* If we had unfinished jobs, flag the entity as guilty so no
			 * new job can be submitted.
			 */
			atomic_set(&queue->ctx->faulty, 1);
		}
	}

	drm_sched_start(&queue->scheduler, 0);
}

/**
 * pvr_queue_timedout_job() - Handle a job timeout event.
 * @s_job: The job this timeout occurred on.
 *
 * FIXME: We don't do anything here to unblock the situation, we just stop+start
 * the scheduler, and re-assign parent fences in the middle.
 *
 * Return:
 *  *%DRM_GPU_SCHED_STAT_NO_HANG if the job fence has already been
 *   signaled, or
 *  *%DRM_GPU_SCHED_STAT_RESET otherwise.
 */
static enum drm_gpu_sched_stat
pvr_queue_timedout_job(struct drm_sched_job *s_job)
{
	struct drm_gpu_scheduler *sched = s_job->sched;
	struct pvr_queue *queue = container_of(sched, struct pvr_queue, scheduler);
	struct pvr_device *pvr_dev = queue->ctx->pvr_dev;
	struct pvr_job *job;
	u32 job_count = 0;

	if (dma_fence_is_signaled(s_job->s_fence->parent))
		return DRM_GPU_SCHED_STAT_NO_HANG;

	dev_err(sched->dev, "Job timeout\n");

	/* Before we stop the scheduler, make sure the queue is out of any list, so
	 * any call to pvr_queue_update_active_state_locked() that might happen
	 * until the scheduler is really stopped doesn't end up re-inserting the
	 * queue in the active list. This would cause
	 * pvr_queue_signal_done_fences() and drm_sched_stop() to race with each
	 * other when accessing the pending_list, since drm_sched_stop() doesn't
	 * grab the job_list_lock when modifying the list (it's assuming the
	 * only other accessor is the scheduler, and it's safe to not grab the
	 * lock since it's stopped).
	 */
	mutex_lock(&pvr_dev->queues.lock);
	list_del_init(&queue->node);
	mutex_unlock(&pvr_dev->queues.lock);

	drm_sched_stop(sched, s_job);

	if (pvr_dev->laguna) {
		int idx;

		if (drm_dev_enter(from_pvr_device(pvr_dev), &idx)) {
			pvr_laguna_dump_fw_state(pvr_dev, "job-timeout");
			drm_dev_exit(idx);
		}
		atomic_set(&queue->ctx->faulty, 1);
		mutex_lock(&pvr_dev->queues.lock);
		pvr_queue_force_timeline_locked(queue);
		mutex_unlock(&pvr_dev->queues.lock);

		list_for_each_entry(job, &sched->pending_list, base.list) {
			if (!dma_fence_is_signaled(job->done_fence)) {
				dma_fence_set_error(job->done_fence, -ETIMEDOUT);
				if (timing_enabled())
					pvr_timing_job(job, LGA_JOB_TIMEOUT, ktime_get_ns(), 0, 0, 0,
						       -ETIMEDOUT);
				dma_fence_signal(job->done_fence);
				if (job->fw_published) {
					pvr_job_release_pm_ref(job);
					atomic_dec(&queue->in_flight_job_count);
				}
			}
			job->base.s_fence->parent = dma_fence_get(job->done_fence);
		}

		mutex_lock(&pvr_dev->queues.lock);
		list_move_tail(&queue->node, &pvr_dev->queues.idle);
		/* The queue was invisible to the unplug sweep during TDR. */
		job = drm_dev_is_unplugged(from_pvr_device(pvr_dev)) ?
			pvr_queue_disconnect_waiter(queue) : NULL;
		mutex_unlock(&pvr_dev->queues.lock);
		pvr_job_put(job);

		drm_sched_start(sched, 0);
		if (drm_dev_enter(from_pvr_device(pvr_dev), &idx)) {
			if (pvr_laguna_needs_reset(pvr_dev))
				pvr_laguna_schedule_restart(pvr_dev);
			drm_dev_exit(idx);
		}
		return DRM_GPU_SCHED_STAT_RESET;
	}

	/* Re-assign job parent fences. */
	list_for_each_entry(job, &sched->pending_list, base.list) {
		job->base.s_fence->parent = dma_fence_get(job->done_fence);
		job_count++;
	}
	WARN_ON(atomic_read(&queue->in_flight_job_count) != job_count);

	/* Re-insert the queue in the proper list, and kick a queue processing
	 * operation if there were jobs pending.
	 */
	mutex_lock(&pvr_dev->queues.lock);
	if (!job_count) {
		list_move_tail(&queue->node, &pvr_dev->queues.idle);
	} else {
		atomic_set(&queue->in_flight_job_count, job_count);
		list_move_tail(&queue->node, &pvr_dev->queues.active);
		pvr_queue_process(queue);
	}
	mutex_unlock(&pvr_dev->queues.lock);

	drm_sched_start(sched, 0);

	return DRM_GPU_SCHED_STAT_RESET;
}

/**
 * pvr_queue_free_job() - Release the reference the scheduler had on a job object.
 * @sched_job: Job object to free.
 */
static void pvr_queue_free_job(struct drm_sched_job *sched_job)
{
	struct pvr_job *job = container_of(sched_job, struct pvr_job, base);

	drm_sched_job_cleanup(sched_job);

	if (job->type == DRM_PVR_JOB_TYPE_FRAGMENT && job->paired_job)
		pvr_job_put(job->paired_job);

	job->paired_job = NULL;
	pvr_job_put(job);
}

static const struct drm_sched_backend_ops pvr_queue_sched_ops = {
	.prepare_job = pvr_queue_prepare_job,
	.run_job = pvr_queue_run_job,
	.timedout_job = pvr_queue_timedout_job,
	.free_job = pvr_queue_free_job,
};

/**
 * pvr_queue_fence_is_native() - Check if a dma_fence is native to this driver.
 * @f: Fence to test.
 *
 * Check if the fence we're being passed is a drm_sched_fence that is coming from this driver.
 *
 * It may be a UFO-backed fence i.e. a fence that can be signaled or waited upon FW-side,
 * such as pvr_job::done_fence objects that are backed by the timeline UFO attached to the queue
 * they are pushed to.
 */
bool pvr_queue_fence_is_native(struct dma_fence *f)
{
	struct drm_sched_fence *sched_fence = f ? to_drm_sched_fence(f) : NULL;

	if (sched_fence &&
	    sched_fence->sched->ops == &pvr_queue_sched_ops)
		return true;

	return pvr_queue_fence_is_ufo_backed(f);
}

/**
 * pvr_queue_signal_done_fences() - Signal done fences.
 * @queue: Queue to check.
 *
 * Signal done fences of jobs whose seqno is less than the current value of
 * the UFO object attached to the queue.
 */
static void
pvr_queue_signal_done_fences(struct pvr_queue *queue)
{
	struct pvr_job *job, *tmp_job;
	u32 cur_seqno;

	spin_lock(&queue->scheduler.job_list_lock);
	cur_seqno = READ_ONCE(*queue->timeline_ufo.value);
	list_for_each_entry_safe(job, tmp_job, &queue->scheduler.pending_list, base.list) {
		if (!job->fw_published)
			continue;
		if (!pvr_queue_complete_job(queue, job, cur_seqno, false))
			break;
	}
	spin_unlock(&queue->scheduler.job_list_lock);
}

/**
 * pvr_queue_check_job_waiting_for_cccb_space() - Check if a job waiting for CCCB space
 * can be unblocked and pushed to the CCCB.
 * @queue: Queue to check
 *
 * If we have a job waiting for CCCB, and this job now fits in the CCCB, we signal
 * its CCCB fence, which should kick drm_sched.
 */
static void
pvr_queue_check_job_waiting_for_cccb_space(struct pvr_queue *queue)
{
	struct pvr_queue_fence *cccb_fence;
	struct pvr_job *job;

	mutex_lock(&queue->cccb_fence_ctx.job_lock);
	job = queue->cccb_fence_ctx.job;
	if (!job)
		goto out_unlock;

	/* If we have a job attached to the CCCB fence context, its CCCB fence
	 * shouldn't be NULL.
	 */
	if (WARN_ON(!job->cccb_fence)) {
		job = NULL;
		goto out_unlock;
	}

	/* If we get there, CCCB fence has to be initialized. */
	cccb_fence = container_of(job->cccb_fence, struct pvr_queue_fence, base);
	if (WARN_ON(!cccb_fence->queue)) {
		job = NULL;
		goto out_unlock;
	}

	/* Evict signaled dependencies before checking for CCCB space.
	 * If the job fits, signal the CCCB fence, this should unblock
	 * the drm_sched_entity.
	 */
	if (!pvr_queue_job_fits(queue, job, NULL)) {
		job = NULL;
		goto out_unlock;
	}

	dma_fence_signal(job->cccb_fence);
	pvr_queue_fence_put(job->cccb_fence);
	job->cccb_fence = NULL;
	queue->cccb_fence_ctx.job = NULL;

out_unlock:
	mutex_unlock(&queue->cccb_fence_ctx.job_lock);

	pvr_job_put(job);
}

/**
 * pvr_queue_process() - Process events that happened on a queue.
 * @queue: Queue to check
 *
 * Signal job fences and check if jobs waiting for CCCB space can be unblocked.
 */
void pvr_queue_process(struct pvr_queue *queue)
{
	lockdep_assert_held(&queue->ctx->pvr_dev->queues.lock);

	pvr_queue_check_job_waiting_for_cccb_space(queue);
	pvr_queue_signal_done_fences(queue);
	pvr_queue_update_active_state_locked(queue);
}

static u32 get_dm_type(struct pvr_queue *queue)
{
	switch (queue->type) {
	case DRM_PVR_JOB_TYPE_GEOMETRY:
		return PVR_FWIF_DM_GEOM;
	case DRM_PVR_JOB_TYPE_TRANSFER_FRAG:
	case DRM_PVR_JOB_TYPE_FRAGMENT:
		return PVR_FWIF_DM_FRAG;
	case DRM_PVR_JOB_TYPE_COMPUTE:
		return PVR_FWIF_DM_CDM;
	}

	return ~0;
}

/**
 * init_fw_context() - Initializes the queue part of a FW context.
 * @queue: Queue object to initialize the FW context for.
 * @fw_ctx_map: The FW context CPU mapping.
 *
 * FW contexts are containing various states, one of them being a per-queue state
 * that needs to be initialized for each queue being exposed by a context. This
 * function takes care of that.
 */
static void init_fw_context(struct pvr_queue *queue, void *fw_ctx_map)
{
	struct pvr_context *ctx = queue->ctx;
	struct pvr_fw_object *fw_mem_ctx_obj = pvr_vm_get_fw_mem_context(ctx->vm_ctx);
	struct rogue_fwif_fwcommoncontext *cctx_fw;
	struct pvr_cccb *cccb = &queue->cccb;

	if (ctx->pvr_dev->laguna) {
		pvr_laguna_init_fw_common_context(queue, fw_ctx_map);
		return;
	}

	cctx_fw = fw_ctx_map + queue->ctx_offset;
	cctx_fw->ccbctl_fw_addr = cccb->ctrl_fw_addr;
	cctx_fw->ccb_fw_addr = cccb->cccb_fw_addr;

	cctx_fw->dm = get_dm_type(queue);
	cctx_fw->priority = ctx->priority;
	cctx_fw->priority_seq_num = 0;
	cctx_fw->max_deadline_ms = MAX_DEADLINE_MS;
	cctx_fw->pid = task_tgid_nr(current);
	cctx_fw->server_common_context_id = ctx->ctx_id;

	pvr_fw_object_get_fw_addr(fw_mem_ctx_obj, &cctx_fw->fw_mem_context_fw_addr);

	pvr_fw_object_get_fw_addr(queue->reg_state_obj, &cctx_fw->context_state_addr);
}

/**
 * pvr_queue_cleanup_fw_context() - Wait for the FW context to be idle and clean it up.
 * @queue: Queue on FW context to clean up.
 *
 * Return:
 *  * 0 on success,
 *  * Any error returned by pvr_fw_structure_cleanup() otherwise.
 */
static int pvr_queue_cleanup_fw_context(struct pvr_queue *queue)
{
	if (!queue->ctx->fw_obj)
		return 0;

	return pvr_fw_structure_cleanup(queue->ctx->pvr_dev,
					ROGUE_FWIF_CLEANUP_FWCOMMONCONTEXT,
					queue->ctx->fw_obj, queue->ctx_offset);
}

/**
 * pvr_queue_job_init() - Initialize queue related fields in a pvr_job object.
 * @job: The job to initialize.
 * @drm_client_id: drm_file.client_id submitting the job
 *
 * Bind the job to a queue and allocate memory to guarantee pvr_queue_job_arm()
 * and pvr_queue_job_push() can't fail. We also make sure the context type is
 * valid and the job can fit in the CCCB.
 *
 * Return:
 *  * 0 on success, or
 *  * An error code if something failed.
 */
int pvr_queue_job_init(struct pvr_job *job, u64 drm_client_id)
{
	/* Fragment jobs need at least one native fence wait on the geometry job fence. */
	u32 min_native_dep_count = job->type == DRM_PVR_JOB_TYPE_FRAGMENT ? 1 : 0;
	struct pvr_queue *queue;
	int err;

	if (atomic_read(&job->ctx->faulty))
		return -EIO;

	queue = pvr_context_get_queue_for_job(job->ctx, job->type);
	if (!queue)
		return -EINVAL;

	if (!pvr_cccb_cmdseq_can_fit(&queue->cccb,
				     job_cmds_size(&queue->cccb, job, min_native_dep_count)))
		return -E2BIG;

	err = drm_sched_job_init(&job->base, &queue->entity, 1, THIS_MODULE, drm_client_id);
	if (err)
		return err;

	job->cccb_fence = pvr_queue_fence_alloc();
	job->kccb_fence = pvr_kccb_fence_alloc();
	job->done_fence = pvr_queue_fence_alloc();
	if (!job->cccb_fence || !job->kccb_fence || !job->done_fence)
		return -ENOMEM;

	return 0;
}

/**
 * pvr_queue_job_arm() - Arm a job object.
 * @job: The job to arm.
 *
 * Initializes fences and return the drm_sched finished fence so it can
 * be exposed to the outside world. Once this function is called, you should
 * make sure the job is pushed using pvr_queue_job_push(), or guarantee that
 * no one grabbed a reference to the returned fence. The latter can happen if
 * we do multi-job submission, and something failed when creating/initializing
 * a job. In that case, we know the fence didn't leave the driver, and we
 * can thus guarantee nobody will wait on an dead fence object.
 *
 * Return:
 *  * A dma_fence object.
 */
struct dma_fence *pvr_queue_job_arm(struct pvr_job *job)
{
	drm_sched_job_arm(&job->base);

	return &job->base.s_fence->finished;
}

/**
 * pvr_queue_job_cleanup() - Cleanup fence/scheduler related fields in the job object.
 * @job: The job to cleanup.
 *
 * Should be called in the job release path.
 */
void pvr_queue_job_cleanup(struct pvr_job *job)
{
	pvr_queue_fence_put(job->done_fence);
	pvr_queue_fence_put(job->cccb_fence);
	pvr_kccb_cancel_job_slot(job->pvr_dev, job->kccb_fence);

	if (job->base.s_fence)
		drm_sched_job_cleanup(&job->base);

	trace_pvr_job_done(job);
}

/**
 * pvr_queue_job_push() - Push a job to its queue.
 * @job: The job to push.
 *
 * Must be called after pvr_queue_job_init() and after all dependencies
 * have been added to the job. This will effectively queue the job to
 * the drm_sched_entity attached to the queue. We grab a reference on
 * the job object, so the caller is free to drop its reference when it's
 * done accessing the job object.
 */
void pvr_queue_job_push(struct pvr_job *job)
{
	struct pvr_queue *queue = container_of(job->base.sched, struct pvr_queue, scheduler);

	/* Keep track of the last queued job scheduled fence for combined submit. */
	dma_fence_put(queue->last_queued_job_scheduled_fence);
	queue->last_queued_job_scheduled_fence = dma_fence_get(&job->base.s_fence->scheduled);

	pvr_job_get(job);
	if (job->pvr_dev->laguna && timing_enabled())
		pvr_timing_job(job, LGA_JOB_ENQUEUE, ktime_get_ns(),
			       task_tgid_nr(current), atomic_read(&queue->in_flight_job_count), 0, 0);
	drm_sched_entity_push_job(&job->base);
}

static void reg_state_init(void *cpu_ptr, void *priv)
{
	struct pvr_queue *queue = priv;

	/* Laguna starts with zeroed DCE suspend registers. */
	if (queue->type == DRM_PVR_JOB_TYPE_GEOMETRY && !queue->ctx->pvr_dev->laguna) {
		struct rogue_fwif_geom_ctx_state *geom_ctx_state_fw = cpu_ptr;

		geom_ctx_state_fw->geom_core[0].geom_reg_vdm_call_stack_pointer_init =
			queue->callstack_addr;
	}
}

/**
 * pvr_queue_create() - Create a queue object.
 * @ctx: The context this queue will be attached to.
 * @type: The type of jobs being pushed to this queue.
 * @args: The arguments passed to the context creation function.
 * @fw_ctx_map: CPU mapping of the FW context object.
 *
 * Create a queue object that will be used to queue and track jobs.
 *
 * Return:
 *  * A valid pointer to a pvr_queue object, or
 *  * An error pointer if the creation/initialization failed.
 */
struct pvr_queue *pvr_queue_create(struct pvr_context *ctx,
				   enum drm_pvr_job_type type,
				   struct drm_pvr_ioctl_create_context_args *args,
				   void *fw_ctx_map)
{
	static const struct {
		u32 cccb_size;
		const char *name;
	} props[] = {
		[DRM_PVR_JOB_TYPE_GEOMETRY] = {
			.cccb_size = CTX_GEOM_CCCB_SIZE_LOG2,
			.name = "geometry",
		},
		[DRM_PVR_JOB_TYPE_FRAGMENT] = {
			.cccb_size = CTX_FRAG_CCCB_SIZE_LOG2,
			.name = "fragment"
		},
		[DRM_PVR_JOB_TYPE_COMPUTE] = {
			.cccb_size = CTX_COMPUTE_CCCB_SIZE_LOG2,
			.name = "compute"
		},
		[DRM_PVR_JOB_TYPE_TRANSFER_FRAG] = {
			.cccb_size = CTX_TRANSFER_CCCB_SIZE_LOG2,
			.name = "transfer_frag"
		},
	};
	struct pvr_device *pvr_dev = ctx->pvr_dev;
	const struct drm_sched_init_args sched_args = {
		.ops = &pvr_queue_sched_ops,
		.submit_wq = pvr_dev->sched_wq,
		.num_rqs = 1,
		.credit_limit = 64 * 1024,
		.hang_limit = 1,
		.timeout = msecs_to_jiffies(SCHED_TIMEOUT_PERIOD),
		.timeout_wq = pvr_dev->sched_wq,
		.name = "pvr-queue",
		.dev = pvr_dev->base.dev,
	};
	struct drm_gpu_scheduler *sched;
	struct pvr_queue *queue;
	int ctx_state_size, err;
	void *cpu_map;

	if (WARN_ON(type >= sizeof(props)))
		return ERR_PTR(-EINVAL);

	switch (ctx->type) {
	case DRM_PVR_CTX_TYPE_RENDER:
		if (type != DRM_PVR_JOB_TYPE_GEOMETRY &&
		    type != DRM_PVR_JOB_TYPE_FRAGMENT)
			return ERR_PTR(-EINVAL);
		break;
	case DRM_PVR_CTX_TYPE_COMPUTE:
		if (type != DRM_PVR_JOB_TYPE_COMPUTE)
			return ERR_PTR(-EINVAL);
		break;
	case DRM_PVR_CTX_TYPE_TRANSFER_FRAG:
		if (type != DRM_PVR_JOB_TYPE_TRANSFER_FRAG)
			return ERR_PTR(-EINVAL);
		break;
	default:
		return ERR_PTR(-EINVAL);
	}

	ctx_state_size = get_ctx_state_size(pvr_dev, type);
	if (ctx_state_size < 0)
		return ERR_PTR(ctx_state_size);

	queue = kzalloc_obj(*queue);
	if (!queue)
		return ERR_PTR(-ENOMEM);

	queue->type = type;
	queue->ctx_offset = get_ctx_offset(pvr_dev, type);
	queue->ctx = ctx;
	queue->callstack_addr = args->callstack_addr;
	sched = &queue->scheduler;
	INIT_LIST_HEAD(&queue->node);
	mutex_init(&queue->cccb_fence_ctx.job_lock);
	pvr_queue_fence_ctx_init(&queue->cccb_fence_ctx.base);
	pvr_queue_fence_ctx_init(&queue->job_fence_ctx);

	err = pvr_cccb_init(pvr_dev, &queue->cccb, props[type].cccb_size, props[type].name);
	if (err)
		goto err_free_queue;

	if (ctx_state_size) {
		err = pvr_fw_object_create(pvr_dev, ctx_state_size,
					   pvr_dev->laguna ? 0 : PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
					   reg_state_init, queue, &queue->reg_state_obj);
		if (err)
			goto err_cccb_fini;
	}

	init_fw_context(queue, fw_ctx_map);

	if (type != DRM_PVR_JOB_TYPE_GEOMETRY && type != DRM_PVR_JOB_TYPE_FRAGMENT &&
	    args->callstack_addr) {
		err = -EINVAL;
		goto err_release_reg_state;
	}

	cpu_map = pvr_fw_object_create_and_map(pvr_dev, sizeof(*queue->timeline_ufo.value),
					       PVR_BO_FW_FLAGS_DEVICE_UNCACHED,
					       NULL, NULL, &queue->timeline_ufo.fw_obj);
	if (IS_ERR(cpu_map)) {
		err = PTR_ERR(cpu_map);
		goto err_release_reg_state;
	}

	queue->timeline_ufo.value = cpu_map;

	err = drm_sched_init(&queue->scheduler, &sched_args);
	if (err)
		goto err_release_ufo;

	err = drm_sched_entity_init(&queue->entity,
				    DRM_SCHED_PRIORITY_KERNEL,
				    &sched, 1, &ctx->faulty);
	if (err)
		goto err_sched_fini;

	mutex_lock(&pvr_dev->queues.lock);
	list_add_tail(&queue->node, &pvr_dev->queues.idle);
	mutex_unlock(&pvr_dev->queues.lock);

	return queue;

err_sched_fini:
	drm_sched_fini(&queue->scheduler);

err_release_ufo:
	pvr_fw_object_unmap_and_destroy(queue->timeline_ufo.fw_obj);

err_release_reg_state:
	if (queue->reg_state_obj)
		pvr_fw_object_destroy(queue->reg_state_obj);

err_cccb_fini:
	pvr_cccb_fini(&queue->cccb);

err_free_queue:
	mutex_destroy(&queue->cccb_fence_ctx.job_lock);
	kfree(queue);

	return ERR_PTR(err);
}

void pvr_queue_device_pre_reset(struct pvr_device *pvr_dev)
{
	struct pvr_queue *queue;

	mutex_lock(&pvr_dev->queues.lock);
	list_for_each_entry(queue, &pvr_dev->queues.idle, node)
		pvr_queue_stop(queue, NULL);
	list_for_each_entry(queue, &pvr_dev->queues.active, node)
		pvr_queue_stop(queue, NULL);
	mutex_unlock(&pvr_dev->queues.lock);
}

void pvr_queue_device_post_reset(struct pvr_device *pvr_dev)
{
	struct pvr_queue *queue;

	mutex_lock(&pvr_dev->queues.lock);
	list_for_each_entry(queue, &pvr_dev->queues.active, node)
		pvr_queue_start(queue);
	list_for_each_entry(queue, &pvr_dev->queues.idle, node)
		pvr_queue_start(queue);
	mutex_unlock(&pvr_dev->queues.lock);
}

/* First unsignaled published job at or after @from in @queue, or NULL. */
static struct pvr_job *
pvr_queue_first_unsignaled(struct pvr_queue *queue, struct pvr_job *from)
{
	struct pvr_job *job;
	bool seen = !from;

	list_for_each_entry(job, &queue->scheduler.pending_list, base.list) {
		seen |= job == from;
		if (seen && job->fw_published && !dma_fence_is_signaled(job->done_fence))
			return job;
	}
	return NULL;
}

static struct pvr_job *pvr_queue_find_job_ref(struct pvr_queue *queue, u32 job_ref)
{
	struct pvr_job *job;

	list_for_each_entry(job, &queue->scheduler.pending_list, base.list) {
		if (job->fw_published && job->id == job_ref)
			return job;
	}
	return NULL;
}

/* A fragment job's partner in a PR group: the full render after a PR, or
 * the PR before a full render. Caller holds the queue's job_list_lock.
 */
static struct pvr_job *pvr_queue_pr_partner(struct pvr_queue *queue, struct pvr_job *job)
{
	struct pvr_job *other;

	if (job->fw_ccb_cmd_type == ROGUE_FWIF_CCB_CMD_TYPE_FRAG_PR)
		return job->group_full;

	list_for_each_entry(other, &queue->scheduler.pending_list, base.list) {
		if (other->group_full == job)
			return other;
	}
	return NULL;
}

/**
 * pvr_queue_copy_job_cmd() - Copy the FW command of a published job.
 * @ctx: Context of the job.
 * @job_ref: Job reference from a reset notification (the job's id).
 * @buf: Destination.
 * @len: Size of @buf; the job's command must have exactly this size.
 * @info: If not NULL, filled with what a reset dump reports about the job.
 *
 * Transfer contexts are searched in their transfer queue, render contexts
 * in their fragment queue.
 *
 * Return: true if a published job of @ctx with @job_ref was found and copied.
 */
bool pvr_queue_copy_job_cmd(struct pvr_context *ctx, u32 job_ref, void *buf, size_t len,
			    struct pvr_queue_dump_info *info)
{
	struct pvr_queue *queue;
	struct pvr_job *job, *other;
	bool found = false;

	if (ctx->type == DRM_PVR_CTX_TYPE_TRANSFER_FRAG)
		queue = ctx->queues.transfer;
	else if (ctx->type == DRM_PVR_CTX_TYPE_RENDER)
		queue = ctx->queues.fragment;
	else
		queue = NULL;
	if (!queue)
		return false;

	spin_lock(&queue->scheduler.job_list_lock);
	job = pvr_queue_find_job_ref(queue, job_ref);
	if (job && job->cmd_len == len) {
		memcpy(buf, job->cmd, len);
		found = true;
	}
	if (found && info) {
		memset(info, 0, sizeof(*info));
		info->cmd_type = job->fw_ccb_cmd_type;
		info->seqno = job->done_fence->seqno;
		info->done = dma_fence_is_signaled(job->done_fence);
		info->since_kick_us = ktime_us_delta(ktime_get(), job->kick_time);
		other = job->paired_job;
		if (other) {
			info->paired_id = other->id;
			info->paired_seqno = other->done_fence->seqno;
			info->paired_done = dma_fence_is_signaled(other->done_fence);
		}
		other = ctx->type == DRM_PVR_CTX_TYPE_RENDER ?
			pvr_queue_pr_partner(queue, job) : NULL;
		if (other) {
			info->partner_id = other->id;
			info->partner_seqno = other->done_fence->seqno;
			info->partner_done = dma_fence_is_signaled(other->done_fence);
			info->partner_published = other->fw_published;
		}
		if (job->hwrt) {
			const struct pvr_hwrt_dataset *set = job->hwrt->hwrt_dataset;

			info->hwrt = true;
			info->hwrt_common = set->common;
			info->hwrt_aa_mode = set->laguna_aa_mode;
			info->hwrt_region_stride = set->laguna_region_stride;
			info->hwrt_max_rts = set->max_rts;
		}
	}
	spin_unlock(&queue->scheduler.job_list_lock);

	return found;
}

/* Mark @queue's jobs from the done-fence seqno @seqno on. Keep an earlier mark. */
static void pvr_queue_mark_reset_locked(struct pvr_queue *queue, u64 seqno)
{
	lockdep_assert_held(&queue->ctx->pvr_dev->queues.lock);
	if (seqno && (!queue->reset_error_seqno || seqno < queue->reset_error_seqno))
		queue->reset_error_seqno = seqno;
}

/**
 * pvr_queue_context_reset() - Record a guilty firmware reset of a context.
 * @ctx: The context the firmware reset.
 * @job_ref: Job reference from the reset notification (the job's id).
 *
 * The firmware skips the guilty command and keeps processing the context's
 * client CCB, so every job's update UFO is still written and the jobs are
 * retired on the normal timeline path. Only record where the errors start:
 * the guilty job and every later job of the context end with -EIO when the
 * timeline reaches them. Nothing is signalled here.
 *
 * In the guilty job's queue the errors start at that job. In the other
 * queues of a render context they start at the job paired with it in a
 * combined kick: for a guilty geometry job its fragment job, for a guilty
 * fragment job the next geometry job after its partner. If the reference
 * matches no job in flight, every job of the context still in flight is
 * marked.
 */
void pvr_queue_context_reset(struct pvr_context *ctx, u32 job_ref)
{
	struct pvr_device *pvr_dev = ctx->pvr_dev;
	/* queues is a union: geometry is also the compute or transfer queue. */
	struct pvr_queue *geom = ctx->type == DRM_PVR_CTX_TYPE_RENDER ? ctx->queues.geometry : NULL;
	struct pvr_queue *frag = ctx->type == DRM_PVR_CTX_TYPE_RENDER ? ctx->queues.fragment : NULL;
	struct pvr_queue *queues[] = { ctx->queues.geometry, frag };
	struct pvr_queue *guilty_queue = NULL;
	struct pvr_job *guilty = NULL, *job;

	mutex_lock(&pvr_dev->queues.lock);
	for (u32 i = 0; i < ARRAY_SIZE(queues) && !guilty; i++) {
		if (!queues[i])
			continue;
		spin_lock(&queues[i]->scheduler.job_list_lock);
		guilty = pvr_queue_find_job_ref(queues[i], job_ref);
		if (guilty) {
			guilty_queue = queues[i];
			pvr_queue_mark_reset_locked(guilty_queue, guilty->done_fence->seqno);
		}
		spin_unlock(&queues[i]->scheduler.job_list_lock);
	}

	for (u32 i = 0; i < ARRAY_SIZE(queues); i++) {
		struct pvr_queue *queue = queues[i];

		if (!queue || queue == guilty_queue)
			continue;
		spin_lock(&queue->scheduler.job_list_lock);
		if (!guilty) {
			job = pvr_queue_first_unsignaled(queue, NULL);
		} else if (queue == frag && guilty_queue == geom) {
			/* Not paired: the fragment work waits on the geometry
			 * job and is not marked.
			 */
			job = guilty->paired_job;
			if (job && (!job->fw_published || dma_fence_is_signaled(job->done_fence)))
				job = NULL;
		} else if (queue == geom && guilty_queue == frag) {
			/* A fragment job (or ABI-41 full render) points at its
			 * geometry job. The marks start after it; if it already
			 * left the list, at the first geometry job in flight.
			 */
			struct pvr_job *partner = NULL;

			list_for_each_entry(job, &queue->scheduler.pending_list, base.list) {
				if (job == guilty->paired_job) {
					partner = job;
					break;
				}
			}
			if (!partner)
				job = pvr_queue_first_unsignaled(queue, NULL);
			else if (list_is_last(&partner->base.list, &queue->scheduler.pending_list))
				job = NULL;
			else
				job = pvr_queue_first_unsignaled(queue,
								 list_next_entry(partner, base.list));
		} else {
			job = NULL;
		}
		if (job)
			pvr_queue_mark_reset_locked(queue, job->done_fence->seqno);
		spin_unlock(&queue->scheduler.job_list_lock);
	}
	mutex_unlock(&pvr_dev->queues.lock);

	/* queues is a union: geometry is also the compute or transfer queue. */
	drm_info(from_pvr_device(pvr_dev),
		 "Laguna guilty reset ctx=%u type=%u job_ref=%u %s: -EIO from seqno %llu/%llu\n",
		 ctx->ctx_id, ctx->type, job_ref, guilty ? "in flight" : "not in flight",
		 ctx->queues.geometry ? ctx->queues.geometry->reset_error_seqno : 0,
		 frag ? frag->reset_error_seqno : 0);
}

/**
 * pvr_queue_kill() - Kill a queue.
 * @queue: The queue to kill.
 *
 * Kill the queue so no new jobs can be pushed. Should be called when the
 * context handle is destroyed. The queue object might last longer if jobs
 * are still in flight and holding a reference to the context this queue
 * belongs to.
 */
void pvr_queue_kill(struct pvr_queue *queue)
{
	drm_sched_entity_destroy(&queue->entity);
	dma_fence_put(queue->last_queued_job_scheduled_fence);
	queue->last_queued_job_scheduled_fence = NULL;
}

/**
 * pvr_queue_destroy() - Destroy a queue.
 * @queue: The queue to destroy.
 * @cleanup_queue_entity: Whether to cleanup the queue entity.
 *
 * Cleanup the queue and free the resources attached to it. Should be
 * called from the context release function.
 */
void pvr_queue_destroy(struct pvr_queue *queue, bool cleanup_queue_entity)
{
	if (!queue)
		return;

	mutex_lock(&queue->ctx->pvr_dev->queues.lock);
	list_del_init(&queue->node);
	mutex_unlock(&queue->ctx->pvr_dev->queues.lock);

	drm_sched_fini(&queue->scheduler);
	if (cleanup_queue_entity)
		drm_sched_entity_fini(&queue->entity);

	if (WARN_ON(queue->last_queued_job_scheduled_fence))
		dma_fence_put(queue->last_queued_job_scheduled_fence);

	pvr_queue_cleanup_fw_context(queue);

	pvr_fw_object_unmap_and_destroy(queue->timeline_ufo.fw_obj);
	if (queue->reg_state_obj)
		pvr_fw_object_destroy(queue->reg_state_obj);
	pvr_cccb_fini(&queue->cccb);
	mutex_destroy(&queue->cccb_fence_ctx.job_lock);
	kfree(queue);
}

/**
 * pvr_queue_device_init() - Device-level initialization of queue related fields.
 * @pvr_dev: The device to initialize.
 *
 * Initializes all fields related to queue management in pvr_device.
 *
 * Return:
 *  * 0 on success, or
 *  * An error code on failure.
 */
int pvr_queue_device_init(struct pvr_device *pvr_dev)
{
	int err;

	INIT_LIST_HEAD(&pvr_dev->queues.active);
	INIT_LIST_HEAD(&pvr_dev->queues.idle);
	err = drmm_mutex_init(from_pvr_device(pvr_dev), &pvr_dev->queues.lock);
	if (err)
		return err;

	if (pvr_dev->device_data->is_laguna) {
		mutex_lock(&laguna_sched_lock);
		if (!laguna_sched_wq)
			laguna_sched_wq = alloc_workqueue("powervr-laguna",
							  WQ_UNBOUND | WQ_FREEZABLE, 0);
		pvr_dev->sched_wq = laguna_sched_wq;
		mutex_unlock(&laguna_sched_lock);
	} else {
		pvr_dev->sched_wq = alloc_workqueue("powervr-sched", WQ_UNBOUND, 0);
	}
	if (!pvr_dev->sched_wq)
		return -ENOMEM;

	return 0;
}

/**
 * pvr_queue_device_fini() - Device-level cleanup of queue related fields.
 * @pvr_dev: The device to cleanup.
 *
 * Cleanup/free all queue-related resources attached to a pvr_device object.
 */
void pvr_queue_device_fini(struct pvr_device *pvr_dev)
{
	if (!pvr_dev->device_data->is_laguna)
		destroy_workqueue(pvr_dev->sched_wq);
}

void pvr_queue_module_fini(void)
{
	/* platform_driver_unregister() has drained probes. A Laguna device
	 * which could have published client fences already pins THIS_MODULE
	 * from its one-time secure staging claim.
	 */
	if (laguna_sched_wq)
		destroy_workqueue(laguna_sched_wq);
}
