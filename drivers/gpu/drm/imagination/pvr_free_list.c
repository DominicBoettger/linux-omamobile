// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2023 Imagination Technologies Ltd. */

#include "pvr_free_list.h"
#include "pvr_gem.h"
#include "pvr_hwrt.h"
#include "pvr_laguna.h"
#include "pvr_rogue_fwif.h"
#include "pvr_vm.h"

#include <drm/drm_gem.h>
#include <drm/drm_print.h>
#include <linux/pid.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/xarray.h>
#include <uapi/drm/pvr_drm.h>

#define FREE_LIST_ENTRY_SIZE sizeof(u32)

#define LAGUNA_SLC_LINE_SIZE 128U
#define LAGUNA_FL_BASE_ALIGNMENT 32U

#define FREE_LIST_MIN_PAGES 50
#define FREE_LIST_MIN_PAGES_BRN66011 40
#define FREE_LIST_MIN_PAGES_ROGUEXE 25

/**
 * pvr_get_free_list_min_pages() - Get minimum free list size for this device
 * @pvr_dev: Device pointer.
 *
 * Returns:
 *  * Minimum free list size, in PM physical pages.
 */
u32
pvr_get_free_list_min_pages(struct pvr_device *pvr_dev)
{
	u32 value;

	if (PVR_HAS_FEATURE(pvr_dev, roguexe)) {
		if (PVR_HAS_QUIRK(pvr_dev, 66011))
			value = FREE_LIST_MIN_PAGES_BRN66011;
		else
			value = FREE_LIST_MIN_PAGES_ROGUEXE;
	} else {
		value = FREE_LIST_MIN_PAGES;
	}

	return value;
}

/* Ready pages are a multiple of the PM table's base alignment. */
static u32
free_list_ready_pages(u32 pages, u32 threshold, u32 grow, u32 alignment)
{
	u32 ready = div_u64((u64)pages * threshold, 100);

	return round_down(min(ready, grow), alignment / FREE_LIST_ENTRY_SIZE);
}

static int
free_list_create_kernel_structure(struct pvr_file *pvr_file,
				  struct drm_pvr_ioctl_create_free_list_args *args,
				  struct pvr_free_list *free_list)
{
	struct pvr_gem_object *free_list_obj;
	struct pvr_vm_context *vm_ctx;
	u64 free_list_size;
	u64 required_size = (u64)args->max_num_pages * FREE_LIST_ENTRY_SIZE;
	u32 alignment = pvr_file->pvr_dev->laguna ? LAGUNA_FL_BASE_ALIGNMENT :
			ROGUE_BIF_PM_FREELIST_BASE_ADDR_ALIGNSIZE;
	u32 pages_per_align = alignment / FREE_LIST_ENTRY_SIZE;
	int err;

	if (args->grow_threshold > 100 ||
	    args->initial_num_pages > args->max_num_pages ||
	    args->grow_num_pages > args->max_num_pages ||
	    args->max_num_pages == 0 ||
	    (args->initial_num_pages < args->max_num_pages && !args->grow_num_pages) ||
	    (args->initial_num_pages == args->max_num_pages && args->grow_num_pages))
		return -EINVAL;

	if (!IS_ALIGNED(args->free_list_gpu_addr, alignment) ||
	    !IS_ALIGNED(args->initial_num_pages, pages_per_align) ||
	    !IS_ALIGNED(args->max_num_pages, pages_per_align) ||
	    !IS_ALIGNED(args->grow_num_pages, pages_per_align))
		return -EINVAL;

	if (pvr_file->pvr_dev->laguna) {
		u32 unbacked = args->max_num_pages - args->initial_num_pages;
		u32 entries_per_line = LAGUNA_SLC_LINE_SIZE / FREE_LIST_ENTRY_SIZE;

		if (!IS_ALIGNED(args->free_list_gpu_addr, LAGUNA_SLC_LINE_SIZE) ||
		    args->grow_num_pages > unbacked ||
		    args->initial_num_pages <= free_list_ready_pages(args->initial_num_pages,
					args->grow_threshold, args->grow_num_pages, alignment))
			return -EINVAL;

		/* Two lines are reserved before the PFNs. The exact table
		 * offset aligns the first backed entry to a cache line.
		 */
		required_size += 2 * LAGUNA_SLC_LINE_SIZE;
		free_list->pfn_offset = LAGUNA_SLC_LINE_SIZE +
			(entries_per_line - unbacked % entries_per_line) * FREE_LIST_ENTRY_SIZE;
	}

	vm_ctx = pvr_vm_context_lookup(pvr_file, args->vm_context_handle);
	if (!vm_ctx)
		return -EINVAL;

	if (pvr_file->pvr_dev->laguna) {
		void *map;

		err = pvr_vm_acquire_pm_range(vm_ctx, args->free_list_gpu_addr, required_size,
					      &free_list->pm_range);
		if (err)
			goto err_put_vm_context;

		free_list_obj = free_list->pm_range.obj;
		free_list->obj_offset = free_list->pm_range.offset;
		map = pvr_gem_object_vmap(free_list_obj);
		if (IS_ERR(map)) {
			err = PTR_ERR(map);
			pvr_vm_release_pm_range(&free_list->pm_range);
			goto err_put_vm_context;
		}
		free_list->laguna_state = map + free_list->obj_offset;
		free_list->owner = get_task_pid(current, PIDTYPE_TGID);
	} else {
		free_list_obj = pvr_vm_find_gem_object(vm_ctx, args->free_list_gpu_addr,
						       &free_list->obj_offset, &free_list_size);
		if (!free_list_obj ||
		    (free_list_obj->flags & DRM_PVR_BO_ALLOW_CPU_USERSPACE_ACCESS) ||
		    !(free_list_obj->flags & DRM_PVR_BO_PM_FW_PROTECT) ||
		    free_list_size < required_size) {
			if (free_list_obj)
				pvr_gem_object_put(free_list_obj);
			err = -EINVAL;
			goto err_put_vm_context;
		}
	}
	free_list->pvr_dev = pvr_file->pvr_dev;
	free_list->current_pages = 0;
	free_list->max_pages = args->max_num_pages;
	free_list->grow_pages = args->grow_num_pages;
	free_list->grow_threshold = args->grow_threshold;
	free_list->obj = free_list_obj;
	free_list->free_list_gpu_addr = args->free_list_gpu_addr;
	free_list->initial_num_pages = args->initial_num_pages;

	pvr_vm_context_put(vm_ctx);

	return 0;

err_put_vm_context:
	pvr_vm_context_put(vm_ctx);

	return err;
}

static void
free_list_destroy_kernel_structure(struct pvr_free_list *free_list)
{
	struct pvr_free_list_node *node, *next;

	WARN_ON(!list_empty(&free_list->hwrt_list));
	list_for_each_entry_safe(node, next, &free_list->mem_block_list, node) {
		list_del(&node->node);
		pvr_gem_object_put(node->mem_obj);
		kfree(node);
	}

	if (free_list->laguna_state) {
		pvr_gem_object_vunmap(free_list->obj);
		pvr_vm_release_pm_range(&free_list->pm_range);
	} else {
		pvr_gem_object_put(free_list->obj);
	}
	put_pid(free_list->owner);
}

/* A node owns its pinned, DMA-mapped GEM pages until freelist destruction. */
static void
free_list_write_pfns(struct pvr_free_list_node *node, u32 *dst)
{
	struct sg_table *sgt = node->mem_obj->base.sgt;
	struct sg_dma_page_iter dma_iter;
	u32 num_pages = node->num_pages;

	/* clang-format off */
	for_each_sgtable_dma_page(sgt, &dma_iter, 0) {
		dma_addr_t dma_addr = sg_page_iter_dma_address(&dma_iter);
		u64 dma_pfn = dma_addr >>
			       ROGUE_BIF_PM_PHYSICAL_PAGE_ALIGNSHIFT;

		BUILD_BUG_ON(ROGUE_BIF_PM_PHYSICAL_PAGE_SIZE > PAGE_SIZE);

		for (u32 dma_addr_offset = 0; dma_addr_offset < PAGE_SIZE;
		     dma_addr_offset += ROGUE_BIF_PM_PHYSICAL_PAGE_SIZE) {
			WARN_ON_ONCE(dma_pfn >> 32);

			*dst++ = (u32)dma_pfn;
			dma_pfn++;

			num_pages--;
			if (!num_pages)
				break;
		}

		if (!num_pages)
			break;
	}
	/* clang-format on */
	WARN_ON_ONCE(num_pages);
}

/* The persistent mapping starts at obj_offset, including for a VM submap. */
static u32 *
laguna_free_list_pfn_table(struct pvr_free_list *fl)
{
	return (void *)fl->laguna_state + fl->pfn_offset;
}

static void
laguna_free_list_set_state(struct pvr_free_list *fl, struct pvr_laguna_fwif_freelist *fw,
			   bool reconstruct)
{
	struct pvr_laguna_pm_freelist_state *state = fl->laguna_state;
	u64 table = fl->free_list_gpu_addr + fl->pfn_offset;
	u64 base = table + (u64)(fl->max_pages - fl->current_pages) * FREE_LIST_ENTRY_SIZE;
	struct pvr_free_list_node *node;

	lockdep_assert_held(&fl->lock);
	/* Firmware may have reordered or partially overwritten the stack. */
	list_for_each_entry(node, &fl->mem_block_list, node)
		free_list_write_pfns(node, laguna_free_list_pfn_table(fl) + node->start_page);

	if (!reconstruct) {
		memset(fw, 0, sizeof(*fw));
		memset(state, 0, sizeof(*state));
	}

	fw->freelist_dev_addr = table;
	fw->state_dev_addr = fl->free_list_gpu_addr;
	fw->last_grow_dev_addr = 0;
	fw->max_pages = fl->max_pages;
	fw->grow_pages = fl->grow_pages;
	fw->current_pages = fl->current_pages;
	fw->freelist_id = fl->fw_id;
	fw->grow_pending = 0;
	fw->ready_pages = fl->ready_pages;
	fw->update_pending = 0;
	fw->update_new_pages = 0;
	fw->update_new_ready_pages = 0;

	/* The low five bits and the final three words belong to hardware.
	 * Reconstruction preserves them.
	 */
	state->base_and_flags = base | (state->base_and_flags & (LAGUNA_FL_BASE_ALIGNMENT - 1));
	state->stack_top = fl->current_pages - 1;
	state->page_status = 0;
	state->mmu_page_status = 0;
	/* Publish the new stack state before notifying firmware. */
	wmb();
}

static void
free_list_fw_init(void *cpu_ptr, void *priv)
{
	struct pvr_free_list *free_list = priv;
	u32 ready_pages;

	if (free_list->pvr_dev->laguna) {
		/* Hard reset holds fw_objs.lock before acquiring the freelist lock. */
		mutex_lock(&free_list->lock);
		laguna_free_list_set_state(free_list, cpu_ptr, false);
		mutex_unlock(&free_list->lock);
	} else {
		struct rogue_fwif_freelist *fw_data = cpu_ptr;

		ready_pages = free_list_ready_pages(free_list->initial_num_pages,
						    free_list->grow_threshold,
						    free_list->grow_pages,
						    ROGUE_BIF_PM_FREELIST_BASE_ADDR_ALIGNSIZE);
		fw_data->max_pages = free_list->max_pages;
		fw_data->current_pages = free_list->initial_num_pages - ready_pages;
		fw_data->grow_pages = free_list->grow_pages;
		fw_data->ready_pages = ready_pages;
		fw_data->freelist_id = free_list->fw_id;
		fw_data->grow_pending = false;
		fw_data->current_stack_top = fw_data->current_pages - 1;
		fw_data->freelist_dev_addr = free_list->free_list_gpu_addr;
		fw_data->current_dev_addr =
			(fw_data->freelist_dev_addr +
			 ((fw_data->max_pages - fw_data->current_pages) *
			  FREE_LIST_ENTRY_SIZE)) &
			~((u64)ROGUE_BIF_PM_FREELIST_BASE_ADDR_ALIGNSIZE - 1);
	}
}

static int
free_list_create_fw_structure(struct pvr_file *pvr_file, struct pvr_free_list *free_list)
{
	struct pvr_device *pvr_dev = pvr_file->pvr_dev;
	size_t fw_size = pvr_dev->laguna ?
			 sizeof(struct pvr_laguna_fwif_freelist) :
			 sizeof(*free_list->fw_data);
	u64 fw_flags = pvr_dev->laguna ? 0 : PVR_BO_FW_FLAGS_DEVICE_UNCACHED;

	/* Keep the mapping for freelist reconstruction. */
	free_list->fw_data = pvr_fw_object_create_and_map(pvr_dev, fw_size,
							  fw_flags,
							  free_list_fw_init, free_list,
							  &free_list->fw_obj);
	if (IS_ERR(free_list->fw_data))
		return PTR_ERR(free_list->fw_data);

	return 0;
}

static void
free_list_destroy_fw_structure(struct pvr_free_list *free_list)
{
	pvr_fw_object_unmap_and_destroy(free_list->fw_obj);
}

static int
rogue_free_list_write_node(struct pvr_free_list *fl, struct pvr_free_list_node *node)
{
	void *map = pvr_gem_object_vmap(fl->obj);
	u32 *table;

	if (IS_ERR(map))
		return PTR_ERR(map);

	table = map + fl->obj_offset;
	free_list_write_pfns(node, table + node->start_page);
	wmb();
	pvr_gem_object_vunmap(fl->obj);
	return 0;
}

static int
pvr_free_list_grow_locked(struct pvr_free_list *free_list, u32 num_pages)
{
	struct pvr_device *pvr_dev = free_list->pvr_dev;
	struct pvr_free_list_node *free_list_node;
	u32 alignment = pvr_dev->laguna ? LAGUNA_FL_BASE_ALIGNMENT :
			ROGUE_BIF_PM_FREELIST_BASE_ADDR_ALIGNSIZE;
	int err;

	lockdep_assert_held(&free_list->lock);

	if (!num_pages || !IS_ALIGNED(num_pages, alignment / FREE_LIST_ENTRY_SIZE) ||
	    free_list->current_pages > free_list->max_pages ||
	    num_pages > free_list->max_pages - free_list->current_pages)
		return -EINVAL;

	free_list_node = kzalloc_obj(*free_list_node);
	if (!free_list_node)
		return -ENOMEM;

	free_list_node->num_pages = num_pages;

	free_list_node->mem_obj = pvr_gem_object_create(pvr_dev,
							(u64)num_pages <<
							ROGUE_BIF_PM_PHYSICAL_PAGE_ALIGNSHIFT,
							PVR_BO_FW_FLAGS_DEVICE_CACHED);
	if (IS_ERR(free_list_node->mem_obj)) {
		err = PTR_ERR(free_list_node->mem_obj);
		goto err_free;
	}

	free_list_node->start_page = free_list->max_pages - free_list->current_pages - num_pages;
	if (pvr_dev->laguna) {
		/* The init callback fills the initial stack with the descriptor. */
		if (free_list->fw_obj) {
			free_list_write_pfns(free_list_node, laguna_free_list_pfn_table(free_list) +
							     free_list_node->start_page);
			/* Make new PFNs visible before advertising the larger stack. */
			wmb();
		}
	} else {
		err = rogue_free_list_write_node(free_list, free_list_node);
		if (err)
			goto err_destroy_gem_object;
	}

	free_list->current_pages += num_pages;
	list_add_tail(&free_list_node->node, &free_list->mem_block_list);

	/*
	 * Reserve a number ready pages to allow the FW to process OOM quickly
	 * and asynchronously request a grow.
	 */
	free_list->ready_pages =
		free_list_ready_pages(free_list->current_pages, free_list->grow_threshold,
				      free_list->grow_pages, alignment);
	free_list->current_pages -= free_list->ready_pages;

	return 0;

err_destroy_gem_object:
	pvr_gem_object_put(free_list_node->mem_obj);

err_free:
	kfree(free_list_node);

	return err;
}

void pvr_free_list_grow_for_fw(struct pvr_free_list *free_list,
			       struct rogue_fwif_freelist_gs_data *resp)
{
	u32 grow_pages = 0;

	/* Since the FW made the request, it has already consumed the ready pages,
	 * update the host struct.
	 */
	mutex_lock(&free_list->lock);
	free_list->current_pages += free_list->ready_pages;
	free_list->ready_pages = 0;

	/* If the grow succeeds, update the grow_pages argument. */
	if (!pvr_free_list_grow_locked(free_list, free_list->grow_pages))
		grow_pages = free_list->grow_pages;

	/* Now prepare the response and send it back to the FW. */
	pvr_fw_object_get_fw_addr(free_list->fw_obj, &resp->freelist_fw_addr);
	resp->delta_pages = grow_pages;
	resp->new_pages = free_list->current_pages + free_list->ready_pages;
	resp->ready_pages = free_list->ready_pages;
	mutex_unlock(&free_list->lock);
}

void pvr_free_list_process_grow_req(struct pvr_device *pvr_dev,
				    struct rogue_fwif_fwccb_cmd_freelist_gs_data *req)
{
	struct pvr_free_list *free_list = pvr_free_list_lookup_id(pvr_dev, req->freelist_id);
	struct rogue_fwif_kccb_cmd resp_cmd = {
		.cmd_type = ROGUE_FWIF_KCCB_CMD_FREELIST_GROW_UPDATE,
	};
	struct rogue_fwif_freelist_gs_data *resp = &resp_cmd.cmd_data.free_list_gs_data;

	/* If we don't have a freelist registered for this ID, we can't do much. */
	if (WARN_ON(!free_list))
		return;

	pvr_free_list_grow_for_fw(free_list, resp);
	WARN_ON(pvr_kccb_send_cmd(pvr_dev, &resp_cmd, NULL));
	pvr_free_list_put(free_list);
}

static int pvr_free_list_reserve_id(struct pvr_free_list *fl)
{
	struct pvr_device *dev = fl->pvr_dev;
	u32 id;
	int err;

	if (dev->laguna) {
		/* A delayed firmware request must never match a recycled ID.
		 * Bit 63 is reserved to mark failed reconstruction replies.
		 */
		long last = atomic_long_fetch_add_unless(&dev->laguna->last_freelist_id,
							 1, LONG_MAX);

		if (last == LONG_MAX)
			return -ENOSPC;
		fl->fw_id = last + 1;
		return xa_insert(&dev->free_list_ids, fl->fw_id, NULL, GFP_KERNEL);
	}

	err = xa_alloc(&dev->free_list_ids, &id, NULL, xa_limit_32b, GFP_KERNEL);
	if (!err)
		fl->fw_id = id;
	return err;
}

/**
 * pvr_free_list_create() - Create a new free list and return an object pointer
 * @pvr_file: Pointer to pvr_file structure.
 * @args: Creation arguments from userspace.
 *
 * Return:
 *  * Pointer to new free_list, or
 *  * ERR_PTR(-%ENOMEM) on out of memory.
 */
struct pvr_free_list *
pvr_free_list_create(struct pvr_file *pvr_file,
		     struct drm_pvr_ioctl_create_free_list_args *args)
{
	struct pvr_free_list *free_list;
	int err;

	/* Create and fill out the kernel structure */
	free_list = kzalloc_obj(*free_list);

	if (!free_list)
		return ERR_PTR(-ENOMEM);

	kref_init(&free_list->ref_count);
	INIT_LIST_HEAD(&free_list->mem_block_list);
	INIT_LIST_HEAD(&free_list->hwrt_list);
	mutex_init(&free_list->lock);

	err = free_list_create_kernel_structure(pvr_file, args, free_list);
	if (err < 0)
		goto err_free;

	/* Reserve the firmware ID until its backing pages and descriptor are ready. */
	err = pvr_free_list_reserve_id(free_list);
	if (err)
		goto err_destroy_kernel_structure;

	mutex_lock(&free_list->lock);
	err = pvr_free_list_grow_locked(free_list, args->initial_num_pages);
	mutex_unlock(&free_list->lock);
	if (err)
		goto err_free_fw_id;

	err = free_list_create_fw_structure(pvr_file, free_list);
	if (err)
		goto err_free_fw_id;

	err = xa_err(xa_store(&pvr_file->pvr_dev->free_list_ids, free_list->fw_id,
			      free_list, GFP_KERNEL));
	if (err) {
		free_list_destroy_fw_structure(free_list);
		goto err_free_fw_id;
	}
	return free_list;

err_free_fw_id:
	xa_erase(&free_list->pvr_dev->free_list_ids, free_list->fw_id);

err_destroy_kernel_structure:
	free_list_destroy_kernel_structure(free_list);

err_free:
	mutex_destroy(&free_list->lock);
	kfree(free_list);

	return ERR_PTR(err);
}

static void
pvr_free_list_release(struct kref *ref_count)
{
	struct pvr_free_list *free_list =
		container_of(ref_count, struct pvr_free_list, ref_count);
	int err;

	xa_erase(&free_list->pvr_dev->free_list_ids, free_list->fw_id);

	err = pvr_fw_structure_cleanup(free_list->pvr_dev,
				       ROGUE_FWIF_CLEANUP_FREELIST,
				       free_list->fw_obj, 0);
	if (err == -EBUSY) {
		/* Flush the FWCCB to process any HWR or freelist reconstruction
		 * request that might keep the freelist busy, and try again.
		 */
		pvr_fwccb_process(free_list->pvr_dev);
		err = pvr_fw_structure_cleanup(free_list->pvr_dev,
					       ROGUE_FWIF_CLEANUP_FREELIST,
					       free_list->fw_obj, 0);
	}

	if (free_list->pvr_dev->laguna) {
		if (err)
			drm_warn(from_pvr_device(free_list->pvr_dev),
				 "Laguna freelist %lu cleanup failed (%d)\n",
				 free_list->fw_id, err);
	} else {
		WARN_ON(err);
	}

	free_list_destroy_fw_structure(free_list);
	free_list_destroy_kernel_structure(free_list);
	mutex_destroy(&free_list->lock);
	kfree(free_list);
}

/**
 * pvr_destroy_free_lists_for_file: Destroy any free lists associated with the
 * given file.
 * @pvr_file: Pointer to pvr_file structure.
 *
 * Removes all free lists associated with @pvr_file from the device free_list
 * list and drops initial references. Free lists will then be destroyed once
 * all outstanding references are dropped.
 */
void pvr_destroy_free_lists_for_file(struct pvr_file *pvr_file)
{
	struct pvr_free_list *free_list;
	unsigned long handle;

	xa_for_each(&pvr_file->free_list_handles, handle, free_list) {
		(void)free_list;
		pvr_free_list_put(xa_erase(&pvr_file->free_list_handles, handle));
	}
}

/**
 * pvr_free_list_put() - Release reference on free list
 * @free_list: Pointer to list to release reference on
 */
void
pvr_free_list_put(struct pvr_free_list *free_list)
{
	if (free_list)
		kref_put(&free_list->ref_count, pvr_free_list_release);
}

void pvr_free_list_add_hwrt(struct pvr_free_list *free_list, struct pvr_hwrt_data *hwrt_data)
{
	mutex_lock(&free_list->lock);

	list_add_tail(&hwrt_data->freelist_node, &free_list->hwrt_list);

	mutex_unlock(&free_list->lock);
}

void pvr_free_list_remove_hwrt(struct pvr_free_list *free_list, struct pvr_hwrt_data *hwrt_data)
{
	mutex_lock(&free_list->lock);

	list_del(&hwrt_data->freelist_node);

	mutex_unlock(&free_list->lock);
}

static int
pvr_free_list_reconstruct(struct pvr_free_list *free_list)
{
	struct pvr_device *pvr_dev = free_list->pvr_dev;
	struct pvr_free_list_node *free_list_node;
	struct rogue_fwif_freelist *fw_data;
	struct pvr_hwrt_data *hwrt_data;
	int err = 0;

	mutex_lock(&free_list->lock);

	if (pvr_dev->laguna) {
		laguna_free_list_set_state(free_list, (void *)free_list->fw_data, true);
	} else {
		list_for_each_entry(free_list_node, &free_list->mem_block_list, node) {
			err = rogue_free_list_write_node(free_list, free_list_node);
			if (err)
				goto out_unlock;
		}

		fw_data = free_list->fw_data;
		fw_data->current_stack_top = fw_data->current_pages - 1;
		fw_data->allocated_page_count = 0;
		fw_data->allocated_mmu_page_count = 0;
	}

	/* Reset the state of any associated HWRTs. */
	list_for_each_entry(hwrt_data, &free_list->hwrt_list, freelist_node) {
		void *ptr = pvr_fw_object_vmap(hwrt_data->fw_obj);

		if (IS_ERR(ptr)) {
			err = PTR_ERR(ptr);
			break;
		}

		if (pvr_dev->laguna) {
			struct pvr_laguna_fwif_hwrtdata *fw = ptr;

			fw->flags = (fw->flags | PVR_LAGUNA_HWRT_DISCARD_DUE_TO_HWR) &
				    ~HWRTDATA_HAS_LAST_GEOM;
		} else {
			struct rogue_fwif_hwrtdata *fw = ptr;

			fw->state = ROGUE_FWIF_RTDATA_STATE_HWR;
			fw->hwrt_data_flags &= ~HWRTDATA_HAS_LAST_GEOM;
		}

		pvr_fw_object_vunmap(hwrt_data->fw_obj);
	}

out_unlock:
	mutex_unlock(&free_list->lock);
	return err;
}

/* Snapshot all live freelists belonging to the requested owners before
 * rebuilding any of them. The single worker owns worker_node. No sleeping
 * allocations or final puts are needed under the XArray lock or reset_sem.
 */
void pvr_free_list_laguna_reconstruct(struct pvr_device *dev,
				      const struct pvr_laguna_fwif_fwccb_fl_reconstruct *req,
				      struct pvr_laguna_kccb_cmd_fl_reconstruct *reply,
				      struct list_head *worker_refs)
{
	struct pid *owners[PVR_LAGUNA_RECONSTRUCT_MAX];
	struct pvr_free_list *fl;
	unsigned long id;
	unsigned int i, nr = 0;

	reply->freelist_count = req->freelist_count;
	xa_lock(&dev->free_list_ids);
	for (i = 0; i < req->freelist_count; i++) {
		u64 requested = req->freelist_ids[i];

		reply->freelist_ids[i] = requested | PVR_LAGUNA_RECONSTRUCT_FAILED;
		if (requested > ULONG_MAX)
			continue;

		fl = xa_load(&dev->free_list_ids, requested);
		if (fl && kref_read(&fl->ref_count))
			owners[nr++] = fl->owner;
	}
	if (nr) {
		xa_for_each(&dev->free_list_ids, id, fl) {
			for (i = 0; i < nr; i++) {
				if (fl->owner != owners[i])
					continue;
				if (kref_get_unless_zero(&fl->ref_count))
					list_add_tail(&fl->worker_node, worker_refs);
				break;
			}
		}
	}
	xa_unlock(&dev->free_list_ids);

	list_for_each_entry(fl, worker_refs, worker_node) {
		if (pvr_free_list_reconstruct(fl)) {
			drm_err_ratelimited(from_pvr_device(dev),
					    "Failed to reconstruct Laguna freelist %lu\n",
					    fl->fw_id);
			continue;
		}
		for (i = 0; i < req->freelist_count; i++) {
			if (req->freelist_ids[i] == fl->fw_id)
				reply->freelist_ids[i] = fl->fw_id;
		}
	}
}

void
pvr_free_list_process_reconstruct_req(struct pvr_device *pvr_dev,
				struct rogue_fwif_fwccb_cmd_freelists_reconstruction_data *req)
{
	struct rogue_fwif_kccb_cmd resp_cmd = {
		.cmd_type = ROGUE_FWIF_KCCB_CMD_FREELISTS_RECONSTRUCTION_UPDATE,
	};
	struct rogue_fwif_freelists_reconstruction_data *resp =
		&resp_cmd.cmd_data.free_lists_reconstruction_data;
	u32 count = min_t(u32, req->freelist_count,
			  ARRAY_SIZE(req->freelist_ids));

	if (count != req->freelist_count) {
		drm_warn_once(from_pvr_device(pvr_dev),
			      "Requested reconstruction of %u freelists, limiting to %u\n",
			      req->freelist_count, count);
	}

	resp->freelist_count = count;
	for (u32 i = 0; i < count; i++) {
		struct pvr_free_list *fl = pvr_free_list_lookup_id(pvr_dev, req->freelist_ids[i]);

		resp->freelist_ids[i] = req->freelist_ids[i];
		if (!fl || pvr_free_list_reconstruct(fl))
			resp->freelist_ids[i] |= ROGUE_FWIF_FREELISTS_RECONSTRUCTION_FAILED_FLAG;
		pvr_free_list_put(fl);
	}

	WARN_ON(pvr_kccb_send_cmd(pvr_dev, &resp_cmd, NULL));
}
