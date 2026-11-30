/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google Tensor Aurora DSP (GXP) direct-mode scratchpad management API.
 *
 * Caller contract:
 * - Zero-initialize @region before its first gxp_scratchpad_init() call.
 * - DSP DMA MUST be quiescent while gxp_scratchpad_init() runs (fill + map).
 * - All lifecycle and sync functions (gxp_scratchpad_{init,acquire,release,
 *   dma_begin,dma_end,sync_for_cpu,sync_for_device,exit,exit_generation}())
 *   acquire a sleeping mutex and MUST be called from sleepable process context;
 *   hard-IRQ/softirq DMA completion handlers must defer
 *   gxp_scratchpad_dma_end() to a threaded IRQ or workqueue.
 * - Borrowed active mappings via gxp_scratchpad_acquire(region, &gen) MUST be
 *   matched 1:1 with gxp_scratchpad_release(region, gen) before teardown;
 *   acquire() grants exclusive single-owner access (returns -EBUSY if already
 *   borrowed or while @dma_inflight > 0).
 * - Hardware DMA submissions MUST be held under an active borrow and bracketed
 *   with gxp_scratchpad_dma_begin(region, gen) and
 *   gxp_scratchpad_dma_end(region, gen); dma_begin() rejects @cpu_owned (-EBUSY)
 *   and unborrowed state (-EINVAL), while teardown refuses (-EBUSY) while
 *   @active_users > 0 or @dma_inflight > 0.
 * - Callers MUST reserve both DT and @cfg->protected_ranges out of kernel
 *   buddy RAM (no-map / memblock_reserve); post-alloc physical checks are
 *   defense-in-depth and cannot prevent init_on_alloc=1 from touching unreserved
 *   buddy pages.
 * - Non-coherent page-array buffers (GXP_SCRATCHPAD_SOURCE_DMA) require active
 *   borrowers to bracket CPU accesses with gxp_scratchpad_sync_for_cpu()
 *   (sets @cpu_owned; repeated sync_for_cpu() while @cpu_owned returns -EBUSY)
 *   and gxp_scratchpad_sync_for_device() (permitted even while @closing so
 *   borrowers can hand ownership back before release(); repeated
 *   sync_for_device() while !@cpu_owned is a safe no-op).
 * - Concurrent/retryable teardown MUST use
 *   gxp_scratchpad_exit_generation(region, gen), which latches @closing so new
 *   acquire()/dma_begin()/sync_for_cpu() calls fail with -EBUSY
 *   (sync_for_device() remains permitted while @closing) and ignores stale
 *   generations (-ESTALE). Unversioned gxp_scratchpad_exit(region) is valid
 *   only for externally serialized single-shot teardown.
 * - Driver unbind/remove() paths MUST first exclude concurrent
 *   gxp_scratchpad_init() calls through unbind before starting teardown, then
 *   drain all active borrowers and inflight DMA completions and retry
 *   gxp_scratchpad_exit_generation() (or externally serialized
 *   gxp_scratchpad_exit()) until 0 is returned before remove() completes
 *   (preventing -ESTALE retry races or re-init before DMA/IOMMU teardown;
 *   get_device(dev) preserves struct device lifetime only, not post-unbind
 *   DMA/IOMMU configuration).
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#ifndef _LINUX_GXP_SCRATCHPAD_H
#define _LINUX_GXP_SCRATCHPAD_H

#include <linux/atomic.h>
#include <linux/compiler_attributes.h>
#include <linux/scatterlist.h>
#include <linux/types.h>

struct device;
struct page;

/**
 * enum gxp_work_mode - Runtime operating mode for Aurora DSP (GXP).
 * @GXP_WORK_MODE_MCU: Default MCU-managed scheduling mode.
 * @GXP_WORK_MODE_DIRECT: Bare-metal direct-mode ELF32 core execution.
 */
enum gxp_work_mode {
	GXP_WORK_MODE_MCU = 0,
	GXP_WORK_MODE_DIRECT = 1,
};

/**
 * enum gxp_scratchpad_source - Backing allocation provenance.
 * @GXP_SCRATCHPAD_SOURCE_NONE: Not initialized (e.g. MCU mode no-op).
 * @GXP_SCRATCHPAD_SOURCE_DT: Mapped from DT gxp-scratchpad-region phandle.
 * @GXP_SCRATCHPAD_SOURCE_COHERENT: Guarded DMA-coherent page-array fallback.
 * @GXP_SCRATCHPAD_SOURCE_DMA: Non-coherent streaming DMA page-array fallback
 *	requiring gxp_scratchpad_sync_for_{cpu,device}() around CPU accesses.
 */
enum gxp_scratchpad_source {
	GXP_SCRATCHPAD_SOURCE_NONE = 0,
	GXP_SCRATCHPAD_SOURCE_DT = 1,
	GXP_SCRATCHPAD_SOURCE_COHERENT = 2,
	GXP_SCRATCHPAD_SOURCE_DMA = 3,
};

/**
 * struct gxp_mem_range - Physical or device-IOVA exclusion window.
 * @base: Base physical or device address.
 * @size: Window size in bytes.
 */
struct gxp_mem_range {
	u64 base;
	u64 size;
};

/**
 * struct gxp_scratchpad_config - Explicit init policy for direct mode.
 * @work_mode: Operating mode (MCU vs direct).
 * @allow_coherent_fallback: Enable DMA-mapped fallback when DT omits
 *	gxp-scratchpad-region.
 * @fallback_size: Desired fallback size in bytes (0 uses module default).
 * @min_size: Minimum accepted scratchpad size in bytes (0 uses default).
 * @max_size: Maximum accepted scratchpad size in bytes (0 uses default).
 * @iova_window_base: Lower bound for DMA fallback handle (0 = unbounded unless
 *	@iova_window_size > 0).
 * @iova_window_size: Size of IOVA containment window (0 = lower-bound only if
 *	@iova_window_base != 0).
 * @protected_ranges: Array of CPU-physical protected ranges (must already be
 *	excluded from kernel buddy RAM; post-alloc checks cannot undo init_on_alloc).
 * @num_protected: Entry count in @protected_ranges.
 * @iova_protected_ranges: Array of device-IOVA protected ranges.
 * @num_iova_protected: Entry count in @iova_protected_ranges.
 */
struct gxp_scratchpad_config {
	enum gxp_work_mode work_mode;
	bool allow_coherent_fallback;
	size_t fallback_size;
	size_t min_size;
	size_t max_size;
	u64 iova_window_base;
	u64 iova_window_size;
	const struct gxp_mem_range *protected_ranges;
	size_t num_protected;
	const struct gxp_mem_range *iova_protected_ranges;
	size_t num_iova_protected;
};

/**
 * struct gxp_scratchpad_region - Active mapped direct-mode scratchpad state.
 * @dev: Owning device reference held for the region lifetime.
 * @vaddr: Kernel virtual address (WC memremap for DT, vmap for page-array
 *	fallback; NULL when inactive).
 * @phys_addr: Physical address for DT-backed mappings (0 for page fallback).
 * @dma_addr: Contiguous bidirectional DMA IOVA handle for page fallback.
 * @size: Mapped scratchpad byte length.
 * @source: Allocation provenance (none, DT, coherent, or streaming DMA).
 * @sgt: Mapped scatter-gather table backing the DMA fallback buffer.
 * @pages: Backing struct page array for DMA fallback teardown.
 * @nr_pages: Number of entries in @pages.
 * @generation: Non-zero monotonic generation stamped on each activation.
 * @active_users: Exclusive borrower count tracked via acquire/release.
 * @dma_inflight: Active device DMA flight count tracked via dma_begin/dma_end.
 * @contiguous_alloc: True if @pages came from alloc_pages_exact().
 * @res_requested: True if exclusive mem_region ownership was acquired.
 * @cpu_owned: True between sync_for_cpu() and sync_for_device()/release().
 * @closing: True once teardown has begun; blocks new acquire()/dma_begin()/sync_for_cpu().
 * @active: True when initialized and currently owned.
 */
struct gxp_scratchpad_region {
	struct device *dev;
	void *vaddr;
	phys_addr_t phys_addr;
	dma_addr_t dma_addr;
	size_t size;
	enum gxp_scratchpad_source source;
	struct sg_table sgt;
	struct page **pages;
	unsigned int nr_pages;
	u64 generation;
	atomic_t active_users;
	atomic_t dma_inflight;
	bool contiguous_alloc;
	bool res_requested;
	bool cpu_owned;
	bool closing;
	bool active;
};

int gxp_parse_work_mode(const char *mode, enum gxp_work_mode *out);

int gxp_scratchpad_init(struct device *dev,
			const struct gxp_scratchpad_config *cfg,
			struct gxp_scratchpad_region *region);

int gxp_scratchpad_acquire(struct gxp_scratchpad_region *region, u64 *gen_out);
void gxp_scratchpad_release(struct gxp_scratchpad_region *region, u64 gen);

int gxp_scratchpad_dma_begin(struct gxp_scratchpad_region *region, u64 gen);
void gxp_scratchpad_dma_end(struct gxp_scratchpad_region *region, u64 gen);

int gxp_scratchpad_sync_for_cpu(struct gxp_scratchpad_region *region, u64 gen);
int gxp_scratchpad_sync_for_device(struct gxp_scratchpad_region *region,
				   u64 gen);

__must_check int gxp_scratchpad_exit_generation(struct gxp_scratchpad_region *region,
						u64 gen);
/*
 * Only for externally serialized, single-shot teardown when no concurrent
 * retries or re-initializations are possible.
 */
__must_check int gxp_scratchpad_exit(struct gxp_scratchpad_region *region);

#endif /* _LINUX_GXP_SCRATCHPAD_H */
