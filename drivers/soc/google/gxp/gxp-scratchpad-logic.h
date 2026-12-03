/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Pure C11/kernel-safe policy and address-validation helpers for Aurora DSP
 * (GXP) direct-mode scratchpad provisioning.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#ifndef _GXP_SCRATCHPAD_LOGIC_H
#define _GXP_SCRATCHPAD_LOGIC_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/types.h>
#define GXP_U64_MAX U64_MAX
#else
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#ifndef u64
#define u64 unsigned long long
#endif
#ifndef u32
#define u32 unsigned int
#endif
#define GXP_U64_MAX (~0ULL)
#endif

#define GXP_SCRATCHPAD_DEFAULT_MIN_SIZE		(32U * 1024U)
#define GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE	(384U * 1024U)
#define GXP_SCRATCHPAD_DEFAULT_MAX_SIZE		(16U * 1024U * 1024U)
#define GXP_SCRATCHPAD_PAGE_SIZE		(4096U)
#define GXP_SCRATCHPAD_INIT_FILL_BYTE		0x66U

#define GXP_DT_EXPECTED_ADDR_CELLS		2U
#define GXP_DT_EXPECTED_SIZE_CELLS		2U

enum gxp_logic_work_mode {
	GXP_LOGIC_MODE_MCU = 0,
	GXP_LOGIC_MODE_DIRECT = 1,
};

enum gxp_logic_source {
	GXP_LOGIC_SOURCE_NONE = 0,
	GXP_LOGIC_SOURCE_DT = 1,
	GXP_LOGIC_SOURCE_COHERENT = 2,
};

enum gxp_logic_lifecycle_state {
	GXP_STATE_IDLE = 0,
	GXP_STATE_BUSY = 1,
	GXP_STATE_ACTIVE = 2,
};

struct gxp_logic_range {
	u64 base;
	u64 size;
};

struct gxp_scratchpad_policy {
	enum gxp_logic_work_mode work_mode;
	bool dt_present;
	u64 dt_base;
	u64 dt_size;
	bool allow_coherent_fallback;
	u64 fallback_size;
	u64 min_size;
	u64 max_size;
	u64 page_size;
	const struct gxp_logic_range *protected_ranges;
	size_t num_protected;
};

struct gxp_scratchpad_plan {
	enum gxp_logic_source source;
	u64 base;
	u64 size;
};

static inline bool gxp_logic_range_end(u64 base, u64 size, u64 *end_out)
{
	if (!size || base > GXP_U64_MAX - size)
		return false;
	*end_out = base + size;
	return true;
}

static inline bool gxp_logic_ranges_overlap(u64 a_base, u64 a_size,
					    u64 b_base, u64 b_size)
{
	u64 a_end;
	u64 b_end;

	if (!a_size || !b_size)
		return false;
	if (!gxp_logic_range_end(a_base, a_size, &a_end) ||
	    !gxp_logic_range_end(b_base, b_size, &b_end))
		return true;

	return a_base < b_end && b_base < a_end;
}

static inline int
gxp_dt_validate_reserved_cells(u32 parent_addr_cells, u32 parent_size_cells)
{
	if (parent_addr_cells != GXP_DT_EXPECTED_ADDR_CELLS ||
	    parent_size_cells != GXP_DT_EXPECTED_SIZE_CELLS)
		return -EINVAL;

	return 0;
}

static inline int
gxp_dt_reserved_rmem_matches(u64 rmem_base, u64 rmem_size,
			     u64 res_start, u64 res_size)
{
	if (!rmem_base || !rmem_size || !res_start || !res_size)
		return -EINVAL;
	if (rmem_base != res_start || rmem_size != res_size)
		return -EINVAL;

	return 0;
}

static inline int
gxp_scratchpad_validate_protected(const struct gxp_logic_range *protected_ranges,
				  size_t num_protected)
{
	size_t i;

	if (num_protected && !protected_ranges)
		return -EINVAL;

	for (i = 0; i < num_protected; i++) {
		u64 p_end;

		if (!protected_ranges[i].base || !protected_ranges[i].size)
			return -EINVAL;
		if (!gxp_logic_range_end(protected_ranges[i].base,
					 protected_ranges[i].size, &p_end))
			return -EINVAL;
	}

	return 0;
}

static inline int
gxp_scratchpad_validate_region(u64 base, u64 size, u64 min_size, u64 max_size,
			       u64 page_size,
			       const struct gxp_logic_range *protected_ranges,
			       size_t num_protected)
{
	u64 end;
	size_t i;
	int rc;

	if (!base || !size || !min_size || max_size < min_size)
		return -EINVAL;
	if (!page_size || (page_size & (page_size - 1)) != 0)
		return -EINVAL;
	if ((base & (page_size - 1)) != 0 || (size & (page_size - 1)) != 0)
		return -EINVAL;
	if (size < min_size || size > max_size)
		return -EINVAL;
	if (!gxp_logic_range_end(base, size, &end))
		return -EINVAL;

	rc = gxp_scratchpad_validate_protected(protected_ranges, num_protected);
	if (rc)
		return rc;

	for (i = 0; i < num_protected; i++) {
		if (gxp_logic_ranges_overlap(base, size,
					     protected_ranges[i].base,
					     protected_ranges[i].size))
			return -EACCES;
	}

	return 0;
}

static inline int
gxp_scratchpad_validate_iova(u64 addr, u64 size, u64 win_base, u64 win_size,
			     u64 page_size,
			     const struct gxp_logic_range *iova_protected,
			     size_t num_iova_protected)
{
	u64 addr_end;
	u64 win_end;
	size_t i;
	int rc;

	if (!addr || !size || !page_size || (page_size & (page_size - 1)) != 0)
		return -EINVAL;
	if ((addr & (page_size - 1)) != 0 || (size & (page_size - 1)) != 0)
		return -EINVAL;
	if (!gxp_logic_range_end(addr, size, &addr_end))
		return -EINVAL;

	if (win_size) {
		if (!gxp_logic_range_end(win_base, win_size, &win_end))
			return -EINVAL;
		if (addr < win_base || addr_end > win_end)
			return -EACCES;
	} else if (win_base && addr < win_base) {
		return -EACCES;
	}

	rc = gxp_scratchpad_validate_protected(iova_protected, num_iova_protected);
	if (rc)
		return rc;

	for (i = 0; i < num_iova_protected; i++) {
		if (gxp_logic_ranges_overlap(addr, size,
					     iova_protected[i].base,
					     iova_protected[i].size))
			return -EACCES;
	}

	return 0;
}

static inline int
gxp_scratchpad_plan_init(const struct gxp_scratchpad_policy *pol,
			 struct gxp_scratchpad_plan *plan)
{
	u64 min_sz;
	u64 max_sz;
	u64 pg_sz;
	int rc;

	if (!pol || !plan)
		return -EINVAL;

	plan->source = GXP_LOGIC_SOURCE_NONE;
	plan->base = 0;
	plan->size = 0;

	/* Preserve MCU-mode behavior untouched: scratchpad fallback is a no-op. */
	if (pol->work_mode == GXP_LOGIC_MODE_MCU)
		return 0;
	if (pol->work_mode != GXP_LOGIC_MODE_DIRECT)
		return -EINVAL;

	min_sz = pol->min_size ? pol->min_size : GXP_SCRATCHPAD_DEFAULT_MIN_SIZE;
	max_sz = pol->max_size ? pol->max_size : GXP_SCRATCHPAD_DEFAULT_MAX_SIZE;
	pg_sz = pol->page_size ? pol->page_size : GXP_SCRATCHPAD_PAGE_SIZE;

	rc = gxp_scratchpad_validate_protected(pol->protected_ranges,
					       pol->num_protected);
	if (rc)
		return rc;

	if (pol->dt_present) {
		rc = gxp_scratchpad_validate_region(pol->dt_base, pol->dt_size,
						    min_sz, max_sz, pg_sz,
						    pol->protected_ranges,
						    pol->num_protected);
		if (rc)
			return rc;

		plan->source = GXP_LOGIC_SOURCE_DT;
		plan->base = pol->dt_base;
		plan->size = pol->dt_size;
		return 0;
	}

	if (!pol->allow_coherent_fallback)
		return -ENODEV;

	if (!pg_sz || (pg_sz & (pg_sz - 1)) != 0 || max_sz < min_sz)
		return -EINVAL;
	if (!pol->fallback_size || (pol->fallback_size & (pg_sz - 1)) != 0 ||
	    pol->fallback_size < min_sz || pol->fallback_size > max_sz)
		return -EINVAL;

	plan->source = GXP_LOGIC_SOURCE_COHERENT;
	plan->base = 0;
	plan->size = pol->fallback_size;
	return 0;
}

/*
 * Retail execution-mode policy for TZPC-locked Aurora parts (google,gxp-mbu).
 *
 * Retail silicon boots Aurora in work_mode=mcu: GSA authenticates the MCU
 * firmware from a 0x5000-byte v2 "_pq" header and the Core 0 CSR block
 * (PA 0x38a04004) stays TZPC-isolated behind the secure MCU boot. A
 * non-secure AP access to that CSR on retail TrustZone raises an immediate
 * access-control warm reset, so work_mode=direct must fail closed on these
 * parts unless the integrator explicitly opts in on firmware that programs
 * the TZPC non-secure.
 */
#define GXP_RETAIL_CORE0_CSR_PA			0x38a04004ULL
#define GXP_MCU_GSA_PQ_HEADER_SIZE		0x5000U

static inline int
gxp_direct_mode_gate(enum gxp_logic_work_mode mode, bool retail_tzpc_locked,
		     bool allow_retail_direct)
{
	if (mode == GXP_LOGIC_MODE_MCU)
		return 0;
	if (mode != GXP_LOGIC_MODE_DIRECT)
		return -EINVAL;
	if (retail_tzpc_locked && !allow_retail_direct)
		return -EPERM;

	return 0;
}

#endif /* _GXP_SCRATCHPAD_LOGIC_H */
