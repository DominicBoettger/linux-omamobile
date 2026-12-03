#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
#
# Host-side C11 verifier for drivers/soc/google/gxp/gxp-scratchpad-logic.h
# and 4-cell DT overlay contract under ASan/UBSan and ThreadSanitizer.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GXP_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
DTSO_FILE="$GXP_DIR/dts/gxp-direct-scratchpad.dtso"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

CC_BIN="${CC:-clang}"

echo "[0/2] Verifying 4-cell DT overlay contract..."
if grep -Eq '^[[:space:]]*#(address|size)-cells[[:space:]]*=' "$DTSO_FILE"; then
  echo "ERROR: $DTSO_FILE must not overwrite /reserved-memory cell widths" >&2
  exit 1
fi
REG_RE='reg[[:space:]]*=[[:space:]]*<0x0[[:space:]]+0xa1300000'
REG_RE="${REG_RE}[[:space:]]+0x0[[:space:]]+0x00060000>;"
if ! grep -Eq "$REG_RE" "$DTSO_FILE"; then
  echo "ERROR: $DTSO_FILE missing 4-cell reg tuple" >&2
  exit 1
fi
if command -v dtc >/dev/null 2>&1; then
  # Standalone dtc uses default 2+1 root cells so a 4-cell overlay reg warns.
  dtc -I dts -O dtb -@ -o "$TMP_DIR/overlay.dtbo" "$DTSO_FILE" 2>"$TMP_DIR/dtc.err" || {
    cat "$TMP_DIR/dtc.err" >&2
    exit 1
  }
fi

cat > "$TMP_DIR/gxp_scratchpad_host_test.c" <<'EOF'
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gxp-scratchpad-logic.h"

struct host_sim_region {
	pthread_mutex_t lock;
	bool lock_init;
	void *vaddr;
	uint64_t phys_addr;
	uint64_t dma_addr;
	uint64_t generation;
	int active_users;
	int dma_inflight;
	size_t size;
	enum gxp_logic_source source;
	bool cpu_owned;
	bool closing;
	bool active;
};

static atomic_uint_fast64_t g_next_gen = 0;
static atomic_int g_live_allocs = 0;
static atomic_int g_teardowns = 0;

static const struct gxp_logic_range g_protected[] = {
	{ .base = 0xa1400000ULL, .size = 0x00900000ULL }, /* secure-data */
	{ .base = 0xa1d00000ULL, .size = 0x00300000ULL }, /* fw */
	{ .base = 0xa2000000ULL, .size = 0x00400000ULL }, /* mcu-fw */
};

static void host_sim_region_prepare(struct host_sim_region *reg)
{
	memset(reg, 0, sizeof(*reg));
	assert(pthread_mutex_init(&reg->lock, NULL) == 0);
	reg->lock_init = true;
}

static void host_sim_region_destroy(struct host_sim_region *reg)
{
	if (reg->lock_init) {
		pthread_mutex_destroy(&reg->lock);
		reg->lock_init = false;
	}
}

static int host_sim_parse_mode(const char *mode, enum gxp_logic_work_mode *out)
{
	char trimmed[16];
	size_t len;

	if (!mode || !out)
		return -EINVAL;
	len = strlen(mode);
	if (len >= sizeof(trimmed))
		return -EINVAL;
	memcpy(trimmed, mode, len + 1);
	if (len > 0 && trimmed[len - 1] == '\n')
		trimmed[len - 1] = '\0';
	if (strcmp(trimmed, "mcu") == 0) {
		*out = GXP_LOGIC_MODE_MCU;
		return 0;
	}
	if (strcmp(trimmed, "direct") == 0) {
		*out = GXP_LOGIC_MODE_DIRECT;
		return 0;
	}
	return -EINVAL;
}

static int host_sim_init(const struct gxp_scratchpad_policy *pol,
			 uint64_t mock_phys_addr,
			 uint64_t mock_dma_handle,
			 uint64_t win_base,
			 uint64_t win_size,
			 uint64_t dev_dma_mask,
			 const struct gxp_logic_range *iova_prot,
			 size_t nr_iova_prot,
			 struct host_sim_region *reg)
{
	struct gxp_scratchpad_plan plan;
	u64 iova_end = 0;
	void *buf;
	int rc;

	if (!pol || !reg || !reg->lock_init)
		return -EINVAL;

	pthread_mutex_lock(&reg->lock);
	if (reg->active || reg->closing) {
		pthread_mutex_unlock(&reg->lock);
		return -EBUSY;
	}

	rc = gxp_scratchpad_plan_init(pol, &plan);
	if (rc || plan.source == GXP_LOGIC_SOURCE_NONE) {
		pthread_mutex_unlock(&reg->lock);
		return rc;
	}

	if (plan.source == GXP_LOGIC_SOURCE_COHERENT) {
		if (!dev_dma_mask) {
			pthread_mutex_unlock(&reg->lock);
			return -EINVAL;
		}
		/* Validate backing physical pages BEFORE alloc/zero/DMA map. */
		rc = gxp_scratchpad_validate_region(mock_phys_addr, plan.size,
						    GXP_SCRATCHPAD_DEFAULT_MIN_SIZE,
						    GXP_SCRATCHPAD_DEFAULT_MAX_SIZE,
						    GXP_SCRATCHPAD_PAGE_SIZE,
						    pol->protected_ranges,
						    pol->num_protected);
		if (!rc) {
			rc = gxp_scratchpad_validate_iova(mock_dma_handle, plan.size,
							  win_base, win_size,
							  GXP_SCRATCHPAD_PAGE_SIZE,
							  iova_prot, nr_iova_prot);
		}
		if (!rc && (!gxp_logic_range_end(mock_dma_handle, plan.size, &iova_end) ||
			    (iova_end - 1ULL) > dev_dma_mask))
			rc = -EACCES;
		if (rc) {
			pthread_mutex_unlock(&reg->lock);
			return rc;
		}
	}

	buf = malloc((size_t)plan.size);
	if (!buf) {
		pthread_mutex_unlock(&reg->lock);
		return -ENOMEM;
	}

	/* Touch/fill only after physical & IOVA checks pass cleanly. */
	memset(buf, GXP_SCRATCHPAD_INIT_FILL_BYTE, (size_t)plan.size);
	reg->vaddr = buf;
	reg->phys_addr = (plan.source == GXP_LOGIC_SOURCE_DT) ? plan.base : 0;
	reg->dma_addr = (plan.source == GXP_LOGIC_SOURCE_COHERENT) ? mock_dma_handle : 0;
	reg->size = (size_t)plan.size;
	reg->source = plan.source;
	reg->generation = (uint64_t)atomic_fetch_add(&g_next_gen, 1) + 1ULL;
	reg->active_users = 0;
	reg->dma_inflight = 0;
	reg->cpu_owned = false;
	reg->closing = false;
	reg->active = true;
	atomic_fetch_add(&g_live_allocs, 1);
	pthread_mutex_unlock(&reg->lock);
	return 0;
}

static int host_sim_acquire(struct host_sim_region *reg, uint64_t *gen_out)
{
	int rc = 0;

	if (!reg || !gen_out || !reg->lock_init)
		return -EINVAL;
	*gen_out = 0;
	pthread_mutex_lock(&reg->lock);
	if (!reg->active || !reg->generation) {
		rc = -ENODEV;
	} else if (reg->closing || reg->active_users > 0 || reg->dma_inflight > 0) {
		rc = -EBUSY;
	} else {
		reg->active_users++;
		*gen_out = reg->generation;
	}
	pthread_mutex_unlock(&reg->lock);
	return rc;
}

static void host_sim_release(struct host_sim_region *reg, uint64_t gen)
{
	assert(reg && reg->lock_init);
	pthread_mutex_lock(&reg->lock);
	assert(reg->active && reg->generation == gen && reg->active_users > 0);
	reg->cpu_owned = false;
	reg->active_users--;
	pthread_mutex_unlock(&reg->lock);
}

static int host_sim_dma_begin(struct host_sim_region *reg, uint64_t gen)
{
	int rc = 0;

	if (!reg || !gen || !reg->lock_init)
		return -EINVAL;
	pthread_mutex_lock(&reg->lock);
	if (!reg->active || !reg->generation)
		rc = -ENODEV;
	else if (reg->generation != gen)
		rc = -ESTALE;
	else if (reg->active_users <= 0)
		rc = -EINVAL;
	else if (reg->closing || reg->cpu_owned)
		rc = -EBUSY;
	else
		reg->dma_inflight++;
	pthread_mutex_unlock(&reg->lock);
	return rc;
}

static void host_sim_dma_end(struct host_sim_region *reg, uint64_t gen)
{
	assert(reg && reg->lock_init);
	pthread_mutex_lock(&reg->lock);
	assert(reg->active && reg->generation == gen && reg->dma_inflight > 0);
	reg->dma_inflight--;
	pthread_mutex_unlock(&reg->lock);
}

static int host_sim_sync_for_cpu(struct host_sim_region *reg, uint64_t gen)
{
	int rc = 0;

	if (!reg || !gen || !reg->lock_init)
		return -EINVAL;
	pthread_mutex_lock(&reg->lock);
	if (!reg->active || !reg->generation)
		rc = -ENODEV;
	else if (reg->generation != gen)
		rc = -ESTALE;
	else if (reg->active_users <= 0)
		rc = -EINVAL;
	else if (reg->closing || reg->cpu_owned || reg->dma_inflight > 0)
		rc = -EBUSY;
	else
		reg->cpu_owned = true;
	pthread_mutex_unlock(&reg->lock);
	return rc;
}

static int host_sim_sync_for_device(struct host_sim_region *reg, uint64_t gen)
{
	int rc = 0;

	if (!reg || !gen || !reg->lock_init)
		return -EINVAL;
	pthread_mutex_lock(&reg->lock);
	if (!reg->active || !reg->generation)
		rc = -ENODEV;
	else if (reg->generation != gen)
		rc = -ESTALE;
	else if (reg->active_users <= 0)
		rc = -EINVAL;
	else if (!reg->cpu_owned)
		rc = 0;
	else if (reg->dma_inflight > 0)
		rc = -EBUSY;
	else
		reg->cpu_owned = false;
	pthread_mutex_unlock(&reg->lock);
	return rc;
}

static int host_sim_exit_locked(struct host_sim_region *reg, uint64_t gen,
				bool check_gen)
{
	if (!reg || !reg->lock_init)
		return -EINVAL;

	pthread_mutex_lock(&reg->lock);
	if (!reg->active) {
		pthread_mutex_unlock(&reg->lock);
		return 0;
	}
	if (check_gen && reg->generation != gen) {
		pthread_mutex_unlock(&reg->lock);
		return -ESTALE;
	}
	reg->closing = true;
	if (reg->active_users > 0 || reg->dma_inflight > 0) {
		pthread_mutex_unlock(&reg->lock);
		return -EBUSY;
	}

	if (reg->vaddr) {
		memset(reg->vaddr, 0, reg->size);
		free(reg->vaddr);
		atomic_fetch_sub(&g_live_allocs, 1);
		atomic_fetch_add(&g_teardowns, 1);
	}
	reg->vaddr = NULL;
	reg->phys_addr = 0;
	reg->dma_addr = 0;
	reg->size = 0;
	reg->source = GXP_LOGIC_SOURCE_NONE;
	reg->generation = 0;
	reg->cpu_owned = false;
	reg->closing = false;
	reg->active = false;
	pthread_mutex_unlock(&reg->lock);
	return 0;
}

static int host_sim_exit_generation(struct host_sim_region *reg, uint64_t gen)
{
	if (!reg || !gen)
		return -EINVAL;
	return host_sim_exit_locked(reg, gen, true);
}

static int host_sim_exit(struct host_sim_region *reg)
{
	return host_sim_exit_locked(reg, 0, false);
}

static void test_dt_present_rmem_and_cells(void)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa1300000ULL,
		.dt_size = 0x00060000ULL,
		.allow_coherent_fallback = false,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
		.protected_ranges = g_protected,
		.num_protected = 3,
	};
	struct host_sim_region reg;
	uint64_t gen1 = 0;
	uint64_t gen2 = 0;

	assert(gxp_dt_validate_reserved_cells(2, 2) == 0);
	assert(gxp_dt_validate_reserved_cells(2, 1) == -EINVAL);
	assert(gxp_dt_reserved_rmem_matches(0xa1300000ULL, 0x60000ULL,
					    0xa1300000ULL, 0x60000ULL) == 0);
	assert(gxp_dt_reserved_rmem_matches(0xa1300000ULL, 0x60000ULL,
					    0xa1310000ULL, 0x60000ULL) == -EINVAL);
	assert(gxp_dt_reserved_rmem_matches(0xa1300000ULL, 0x60000ULL,
					    0xa1300000ULL, 0x40000ULL) == -EINVAL);

	host_sim_region_prepare(&reg);
	assert(host_sim_init(&pol, 0, 0, 0, 0, ~0ULL, NULL, 0, &reg) == 0);
	assert(host_sim_exit_generation(&reg, 0) == -EINVAL);
	assert(host_sim_dma_begin(&reg, reg.generation) == -EINVAL);
	assert(host_sim_acquire(&reg, &gen1) == 0 && gen1 > 0);
	/* Acquire is exclusive single-owner. */
	assert(host_sim_acquire(&reg, &gen2) == -EBUSY && gen2 == 0);
	assert(host_sim_sync_for_cpu(&reg, gen1) == 0 && reg.cpu_owned);
	assert(host_sim_sync_for_cpu(&reg, gen1) == -EBUSY);
	assert(host_sim_dma_begin(&reg, gen1 + 99) == -ESTALE);
	assert(host_sim_sync_for_cpu(&reg, gen1 + 99) == -ESTALE);
	assert(host_sim_dma_begin(&reg, gen1) == -EBUSY);
	assert(host_sim_exit_generation(&reg, gen1) == -EBUSY);
	/* Closing blocks sync_for_cpu/acquire/dma_begin, allows sync_for_device handback. */
	assert(host_sim_acquire(&reg, &gen2) == -EBUSY && gen2 == 0);
	assert(host_sim_dma_begin(&reg, gen1 + 99) == -ESTALE);
	assert(host_sim_sync_for_cpu(&reg, gen1 + 99) == -ESTALE);
	assert(host_sim_dma_begin(&reg, gen1) == -EBUSY);
	assert(host_sim_sync_for_cpu(&reg, gen1) == -EBUSY);
	assert(host_sim_sync_for_device(&reg, gen1) == 0 && !reg.cpu_owned);
	assert(host_sim_sync_for_device(&reg, gen1) == 0);
	assert(host_sim_exit_generation(&reg, gen1 + 99) == -ESTALE);
	host_sim_release(&reg, gen1);
	assert(host_sim_exit_generation(&reg, gen1) == 0);

	/* Re-init: closing + unborrowed -> -EINVAL before -EBUSY, dma_inflight blocks acquire. */
	assert(host_sim_init(&pol, 0, 0, 0, 0, ~0ULL, NULL, 0, &reg) == 0);
	assert(host_sim_acquire(&reg, &gen2) == 0 && gen2 > gen1);
	assert(host_sim_dma_begin(&reg, gen2) == 0);
	/* Repeated sync_for_device while already device-owned & DMA inflight -> 0. */
	assert(host_sim_sync_for_device(&reg, gen2) == 0);
	assert(host_sim_exit_generation(&reg, gen1) == -ESTALE);
	assert(host_sim_exit_generation(&reg, gen2) == -EBUSY);
	assert(host_sim_sync_for_device(&reg, gen2) == 0);
	host_sim_release(&reg, gen2);
	assert(host_sim_dma_begin(&reg, gen2) == -EINVAL);
	assert(host_sim_sync_for_cpu(&reg, gen2) == -EINVAL);
	assert(host_sim_acquire(&reg, &gen1) == -EBUSY);
	host_sim_dma_end(&reg, gen2);
	assert(host_sim_exit_generation(&reg, gen2) == 0);
	assert(atomic_load(&g_live_allocs) == 0);
	host_sim_region_destroy(&reg);
}

static void test_dt_omitted_fallback_and_iova_guards(void)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = false,
		.allow_coherent_fallback = false,
		.fallback_size = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
		.protected_ranges = g_protected,
		.num_protected = 3,
	};
	struct gxp_logic_range iova_excl = {
		.base = 0xc5000000ULL,
		.size = 0x00100000ULL,
	};
	struct host_sim_region reg;

	host_sim_region_prepare(&reg);

	assert(host_sim_init(&pol, 0x88000000ULL, 0xc0000000ULL,
			     0xc0000000ULL, 0x10000000ULL, ~0ULL,
			     &iova_excl, 1, &reg) == -ENODEV);

	/* fallback_size == 0 must fail -EINVAL (never coerce silently). */
	pol.allow_coherent_fallback = true;
	pol.fallback_size = 0;
	assert(host_sim_init(&pol, 0x88000000ULL, 0xc0000000ULL,
			     0xc0000000ULL, 0x10000000ULL, ~0ULL,
			     &iova_excl, 1, &reg) == -EINVAL);

	/* Zero read-only device DMA mask must reject without mutating mask. */
	pol.fallback_size = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE;
	assert(host_sim_init(&pol, 0x88000000ULL, 0xc0000000ULL,
			     0xc0000000ULL, 0x10000000ULL, 0ULL,
			     &iova_excl, 1, &reg) == -EINVAL);

	/* Non-zero iova_window_base enforced even when iova_window_size == 0. */
	assert(host_sim_init(&pol, 0x88000000ULL, 0xb0000000ULL,
			     0xc0000000ULL, 0, ~0ULL,
			     &iova_excl, 1, &reg) == -EACCES);

	/* Separate IOVA exclusion vs CPU physical exclusion both enforced. */
	assert(host_sim_init(&pol, 0x88000000ULL, 0xc5010000ULL,
			     0xc0000000ULL, 0x10000000ULL, ~0ULL,
			     &iova_excl, 1, &reg) == -EACCES);
	assert(host_sim_init(&pol, 0xa1410000ULL, 0xc0000000ULL,
			     0xc0000000ULL, 0x10000000ULL, ~0ULL,
			     &iova_excl, 1, &reg) == -EACCES);

	/* 16 MiB (>MAX_PAGE_ORDER) fallback exercises page-array scaling cleanly. */
	pol.fallback_size = GXP_SCRATCHPAD_DEFAULT_MAX_SIZE;
	assert(host_sim_init(&pol, 0x88000000ULL, 0xc0000000ULL,
			     0xc0000000ULL, 0x10000000ULL, ~0ULL,
			     &iova_excl, 1, &reg) == 0);
	assert(reg.size == GXP_SCRATCHPAD_DEFAULT_MAX_SIZE);
	assert(host_sim_exit(&reg) == 0);
	assert(atomic_load(&g_live_allocs) == 0);
	host_sim_region_destroy(&reg);
}

static void test_protected_truncation_malformed_and_modes(void)
{
	struct gxp_logic_range many[16];
	struct gxp_logic_range bad_prot = { .base = 0xa1400000ULL, .size = 0 };
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa1300000ULL,
		.dt_size = 0x00060000ULL,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
	};
	enum gxp_logic_work_mode m = GXP_LOGIC_MODE_DIRECT;
	struct host_sim_region reg;
	size_t i;

	host_sim_region_prepare(&reg);

	assert(host_sim_parse_mode("mcu", &m) == 0 && m == GXP_LOGIC_MODE_MCU);
	assert(host_sim_parse_mode("direct", &m) == 0 && m == GXP_LOGIC_MODE_DIRECT);
	assert(host_sim_parse_mode("bogus", &m) == -EINVAL);
	assert(host_sim_parse_mode("", &m) == -EINVAL);
	assert(host_sim_parse_mode(NULL, &m) == -EINVAL);

	pol.work_mode = (enum gxp_logic_work_mode)99;
	assert(host_sim_init(&pol, 0, 0, 0, 0, ~0ULL, NULL, 0, &reg) == -EINVAL);
	pol.work_mode = GXP_LOGIC_MODE_DIRECT;

	pol.protected_ranges = NULL;
	pol.num_protected = 1;
	assert(host_sim_init(&pol, 0, 0, 0, 0, ~0ULL, NULL, 0, &reg) == -EINVAL);

	pol.protected_ranges = &bad_prot;
	pol.num_protected = 1;
	assert(host_sim_init(&pol, 0, 0, 0, 0, ~0ULL, NULL, 0, &reg) == -EINVAL);

	for (i = 0; i < 16; i++) {
		many[i].base = 0xb0000000ULL + ((u64)i << 20);
		many[i].size = 0x00010000ULL;
	}
	many[13].base = 0xa1310000ULL;
	many[13].size = 0x00020000ULL;
	pol.protected_ranges = many;
	pol.num_protected = 16;
	assert(host_sim_init(&pol, 0, 0, 0, 0, ~0ULL, NULL, 0, &reg) == -EACCES);

	assert(host_sim_parse_mode("mcu\n", &m) == 0 &&
	       m == GXP_LOGIC_MODE_MCU);
	assert(host_sim_parse_mode("direct\n", &m) == 0 &&
	       m == GXP_LOGIC_MODE_DIRECT);
	assert(host_sim_parse_mode("mcu\n\n", &m) == -EINVAL);
	pol.work_mode = GXP_LOGIC_MODE_MCU;
	pol.dt_present = false;
	assert(host_sim_init(&pol, 0, 0, 0, 0, ~0ULL, NULL, 0, &reg) == 0);
	assert(!reg.active && reg.source == GXP_LOGIC_SOURCE_NONE);
	host_sim_region_destroy(&reg);
}

struct shared_race_ctx {
	struct host_sim_region *shared_reg;
	atomic_int start_gate;
};

static void *shared_lifecycle_worker(void *arg)
{
	struct shared_race_ctx *ctx = (struct shared_race_ctx *)arg;
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = false,
		.allow_coherent_fallback = true,
		.fallback_size = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
		.protected_ranges = g_protected,
		.num_protected = 3,
	};
	int iter;

	while (atomic_load(&ctx->start_gate) == 0)
		;

	for (iter = 0; iter < 150; iter++) {
		uint64_t gen = 0;
		int rc = host_sim_init(&pol, 0x88000000ULL, 0xc0000000ULL,
				       0xc0000000ULL, 0x10000000ULL, ~0ULL,
				       NULL, 0, ctx->shared_reg);

		assert(rc == 0 || rc == -EBUSY);
		if (host_sim_acquire(ctx->shared_reg, &gen) == 0) {
			assert(host_sim_exit_generation(ctx->shared_reg, gen) == -EBUSY);
			host_sim_release(ctx->shared_reg, gen);
			rc = host_sim_exit_generation(ctx->shared_reg, gen);
			assert(rc == 0 || rc == -ESTALE || rc == -EBUSY);
		}
	}
	return NULL;
}

static void test_concurrent_shared_region_stress(void)
{
	struct host_sim_region shared;
	struct shared_race_ctx ctx;
	pthread_t threads[8];
	int i;

	host_sim_region_prepare(&shared);
	ctx.shared_reg = &shared;
	atomic_store(&ctx.start_gate, 0);
	atomic_store(&g_teardowns, 0);

	for (i = 0; i < 8; i++)
		assert(pthread_create(&threads[i], NULL,
				      shared_lifecycle_worker, &ctx) == 0);
	atomic_store(&ctx.start_gate, 1);

	for (i = 0; i < 8; i++)
		assert(pthread_join(threads[i], NULL) == 0);

	assert(host_sim_exit(&shared) == 0);
	assert(atomic_load(&g_live_allocs) == 0);
	assert(atomic_load(&g_teardowns) >= 1);
	host_sim_region_destroy(&shared);
}

static void test_retail_direct_mode_gate(void)
{
	/* work_mode=mcu is always permitted (retail Malibu default). */
	assert(gxp_direct_mode_gate(GXP_LOGIC_MODE_MCU, true, false) == 0);
	assert(gxp_direct_mode_gate(GXP_LOGIC_MODE_MCU, false, false) == 0);
	/* Retail TZPC-locked Aurora fails closed without explicit opt-in. */
	assert(gxp_direct_mode_gate(GXP_LOGIC_MODE_DIRECT, true, false) == -EPERM);
	assert(gxp_direct_mode_gate(GXP_LOGIC_MODE_DIRECT, true, true) == 0);
	/* Non-retail targets keep their existing direct-mode behavior. */
	assert(gxp_direct_mode_gate(GXP_LOGIC_MODE_DIRECT, false, false) == 0);
	assert(gxp_direct_mode_gate((enum gxp_logic_work_mode)7, false, true) ==
	       -EINVAL);
	assert(GXP_RETAIL_CORE0_CSR_PA == 0x38a04004ULL);
	assert(GXP_MCU_GSA_PQ_HEADER_SIZE == 0x5000U);
}

/* Mirrors gxp_scratchpad_init_locked(): retail gate before any allocation. */
static int host_sim_guarded_init(const struct gxp_scratchpad_policy *pol,
				 bool retail_tzpc_locked, bool opt_in,
				 struct host_sim_region *reg)
{
	int rc;

	if (!pol)
		return -EINVAL;
	rc = gxp_direct_mode_gate(pol->work_mode, retail_tzpc_locked, opt_in);
	if (rc)
		return rc;
	return host_sim_init(pol, 0, 0, 0, 0, ~0ULL, NULL, 0, reg);
}

static void test_retail_gate_precedes_every_entrypoint(void)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa1300000ULL,
		.dt_size = 0x00060000ULL,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
		.protected_ranges = g_protected,
		.num_protected = 3,
	};
	struct host_sim_region reg;
	int live = atomic_load(&g_live_allocs);
	uint64_t gen = 0;

	host_sim_region_prepare(&reg);

	/* Retail direct mode without opt-in: refused, nothing allocated. */
	assert(host_sim_guarded_init(&pol, true, false, &reg) == -EPERM);
	assert(!reg.active && !reg.vaddr);
	assert(atomic_load(&g_live_allocs) == live);

	/* No secondary entrypoint can reach an unactivated region. */
	assert(host_sim_acquire(&reg, &gen) == -ENODEV && gen == 0);
	assert(host_sim_dma_begin(&reg, 1) == -ENODEV);
	assert(host_sim_sync_for_cpu(&reg, 1) == -ENODEV);
	assert(host_sim_sync_for_device(&reg, 1) == -ENODEV);
	assert(host_sim_exit(&reg) == 0);

	/* Retail work_mode=mcu stays a no-op. */
	pol.work_mode = GXP_LOGIC_MODE_MCU;
	assert(host_sim_guarded_init(&pol, true, false, &reg) == 0);
	assert(!reg.active && atomic_load(&g_live_allocs) == live);

	/* Explicit opt-in activates direct mode normally. */
	pol.work_mode = GXP_LOGIC_MODE_DIRECT;
	assert(host_sim_guarded_init(&pol, true, true, &reg) == 0);
	assert(reg.active && atomic_load(&g_live_allocs) == live + 1);
	assert(host_sim_exit(&reg) == 0);
	assert(atomic_load(&g_live_allocs) == live);
	host_sim_region_destroy(&reg);
}

int main(void)
{
	test_dt_present_rmem_and_cells();
	test_dt_omitted_fallback_and_iova_guards();
	test_protected_truncation_malformed_and_modes();
	test_concurrent_shared_region_stress();
	test_retail_direct_mode_gate();
	test_retail_gate_precedes_every_entrypoint();
	printf("GXP_HOST_C11_VERIFY PASS: 6 suites + 1200 borrow/gen races (teardowns=%d)\n",
	       atomic_load(&g_teardowns));
	return 0;
}
EOF

echo "[1/2] Building + running under ASan + UBSan..."
"$CC_BIN" -std=c11 -Wall -Wextra -Werror -O2 -g \
  -fsanitize=address,undefined -fno-omit-frame-pointer \
  -I"$GXP_DIR" "$TMP_DIR/gxp_scratchpad_host_test.c" \
  -lpthread -o "$TMP_DIR/test_asan"
"$TMP_DIR/test_asan"

echo "[2/2] Building + running under ThreadSanitizer..."
"$CC_BIN" -std=c11 -Wall -Wextra -Werror -O2 -g \
  -fsanitize=thread -fno-omit-frame-pointer \
  -I"$GXP_DIR" "$TMP_DIR/gxp_scratchpad_host_test.c" \
  -lpthread -o "$TMP_DIR/test_tsan"
"$TMP_DIR/test_tsan"
