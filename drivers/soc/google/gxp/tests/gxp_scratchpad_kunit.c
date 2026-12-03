// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for Google Tensor GXP direct-mode scratchpad provisioning.
 *
 * Included by gxp-scratchpad.c when CONFIG_GOOGLE_GXP_KUNIT_TEST=y.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/gxp/gxp-scratchpad.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/string.h>

static const struct gxp_logic_range test_protected[] = {
	{ .base = 0xa1400000ULL, .size = 0x00900000ULL }, /* secure-data */
	{ .base = 0xa1d00000ULL, .size = 0x00300000ULL }, /* fw */
	{ .base = 0xa2000000ULL, .size = 0x00400000ULL }, /* mcu-fw */
};

static void gxp_kunit_test_dt_present_and_rmem_match(struct kunit *test)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa1300000ULL,
		.dt_size = 0x00060000ULL,
		.allow_coherent_fallback = false,
		.page_size = PAGE_SIZE,
		.protected_ranges = test_protected,
		.num_protected = ARRAY_SIZE(test_protected),
	};
	struct gxp_scratchpad_plan plan = { };

	KUNIT_EXPECT_EQ(test, gxp_dt_validate_reserved_cells(2, 2), 0);
	KUNIT_EXPECT_EQ(test, gxp_dt_validate_reserved_cells(2, 1), -EINVAL);
	KUNIT_EXPECT_EQ(test,
			gxp_dt_reserved_rmem_matches(0xa1300000ULL, 0x60000ULL,
						     0xa1300000ULL, 0x60000ULL),
			0);
	KUNIT_EXPECT_EQ(test,
			gxp_dt_reserved_rmem_matches(0xa1300000ULL, 0x60000ULL,
						     0xa1310000ULL, 0x60000ULL),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			gxp_dt_reserved_rmem_matches(0xa1300000ULL, 0x60000ULL,
						     0xa1300000ULL, 0x40000ULL),
			-EINVAL);

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), 0);
	KUNIT_EXPECT_EQ(test, plan.source, GXP_LOGIC_SOURCE_DT);
	KUNIT_EXPECT_EQ(test, plan.base, 0xa1300000ULL);
	KUNIT_EXPECT_EQ(test, plan.size, 0x00060000ULL);
}

static void gxp_kunit_test_dt_omitted_fallback_and_bounds(struct kunit *test)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = false,
		.allow_coherent_fallback = false,
		.fallback_size = 0x00060000ULL,
		.page_size = PAGE_SIZE,
		.protected_ranges = test_protected,
		.num_protected = ARRAY_SIZE(test_protected),
	};
	struct gxp_scratchpad_plan plan = { };

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), -ENODEV);
	KUNIT_EXPECT_EQ(test, plan.source, GXP_LOGIC_SOURCE_NONE);

	/* fallback_size == 0 must fail -EINVAL, never coerce silently. */
	pol.allow_coherent_fallback = true;
	pol.fallback_size = 0;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), -EINVAL);

	/* Multi-order page-array fallback up to 16 MiB must plan cleanly. */
	pol.fallback_size = GXP_SCRATCHPAD_DEFAULT_MAX_SIZE;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), 0);
	KUNIT_EXPECT_EQ(test, plan.source, GXP_LOGIC_SOURCE_COHERENT);
	KUNIT_EXPECT_EQ(test, plan.size, (u64)GXP_SCRATCHPAD_DEFAULT_MAX_SIZE);

	/* Enforce non-zero iova_window_base even when iova_window_size == 0. */
	KUNIT_EXPECT_EQ(test,
			gxp_scratchpad_validate_iova(0x80000000ULL, 0x60000ULL,
						     0xc0000000ULL, 0,
						     PAGE_SIZE, test_protected,
						     ARRAY_SIZE(test_protected)),
			-EACCES);
	KUNIT_EXPECT_EQ(test,
			gxp_scratchpad_validate_iova(0xc0000000ULL, 0x60000ULL,
						     0xc0000000ULL, 0,
						     PAGE_SIZE, test_protected,
						     ARRAY_SIZE(test_protected)),
			0);
	KUNIT_EXPECT_EQ(test,
			gxp_scratchpad_validate_iova(0ULL, 0x60000ULL,
						     0, 0, PAGE_SIZE, NULL, 0),
			-EINVAL);
}

static void gxp_kunit_test_protected_validation_and_many(struct kunit *test)
{
	struct gxp_logic_range many[12];
	struct gxp_logic_range bad = { .base = 0xa1400000ULL, .size = 0 };
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa1300000ULL,
		.dt_size = 0x00060000ULL,
		.page_size = PAGE_SIZE,
	};
	struct gxp_scratchpad_plan plan = { };
	size_t i;

	pol.protected_ranges = NULL;
	pol.num_protected = 1;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), -EINVAL);

	pol.protected_ranges = &bad;
	pol.num_protected = 1;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), -EINVAL);

	/* >8 protected ranges (no silent truncation): 12th entry overlaps. */
	for (i = 0; i < 11; i++) {
		many[i].base = 0xb0000000ULL + ((u64)i << 20);
		many[i].size = 0x00010000ULL;
	}
	many[11].base = 0xa1320000ULL;
	many[11].size = 0x00010000ULL;

	pol.protected_ranges = many;
	pol.num_protected = ARRAY_SIZE(many);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), -EACCES);

	pol.dt_base = 0;
	pol.protected_ranges = test_protected;
	pol.num_protected = ARRAY_SIZE(test_protected);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), -EINVAL);
}

static void gxp_kunit_test_strict_mode_generation_and_borrow(struct kunit *test)
{
	struct gxp_scratchpad_config cfg = {
		.work_mode = GXP_WORK_MODE_MCU,
		.allow_coherent_fallback = true,
	};
	struct gxp_scratchpad_region region = { };
	enum gxp_work_mode parsed = GXP_WORK_MODE_DIRECT;
	u64 gen = 0;

	KUNIT_EXPECT_EQ(test, gxp_parse_work_mode("mcu", &parsed), 0);
	KUNIT_EXPECT_EQ(test, parsed, GXP_WORK_MODE_MCU);
	KUNIT_EXPECT_EQ(test, gxp_parse_work_mode("direct\n", &parsed), 0);
	KUNIT_EXPECT_EQ(test, parsed, GXP_WORK_MODE_DIRECT);
	KUNIT_EXPECT_EQ(test, gxp_parse_work_mode("invalid", &parsed), -EINVAL);
	KUNIT_EXPECT_EQ(test, gxp_parse_work_mode("", &parsed), -EINVAL);
	KUNIT_EXPECT_EQ(test, gxp_parse_work_mode(NULL, &parsed), -EINVAL);

	cfg.work_mode = (enum gxp_work_mode)99;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_init(NULL, &cfg, &region), -EINVAL);

	cfg.work_mode = GXP_WORK_MODE_MCU;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_init(NULL, &cfg, &region), 0);
	KUNIT_EXPECT_EQ(test, region.source, GXP_SCRATCHPAD_SOURCE_NONE);
	KUNIT_EXPECT_FALSE(test, region.active);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_acquire(&region, &gen), -ENODEV);

	/* Generation + borrow guard prevents stale or mid-borrow teardown. */
	region.active = true;
	region.generation = 42;
	region.size = 0x1000;
	atomic_set(&region.active_users, 0);
	atomic_set(&region.dma_inflight, 0);
	region.cpu_owned = false;

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_init(NULL, &cfg, &region), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_exit_generation(&region, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 42), -EINVAL);

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_acquire(&region, &gen), 0);
	KUNIT_EXPECT_EQ(test, gen, 42ULL);
	/* Acquire is exclusive single-owner. */
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_acquire(&region, &gen), -EBUSY);

	/* CPU ownership blocks DMA & repeat sync_for_cpu; closing allows handback. */
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 42), 0);
	KUNIT_EXPECT_TRUE(test, region.cpu_owned);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 42), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 41), -ESTALE);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 41), -ESTALE);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 42), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_exit_generation(&region, 41), -ESTALE);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_exit_generation(&region, 42), -EBUSY);
	KUNIT_EXPECT_TRUE(test, region.closing);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_acquire(&region, &gen), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 41), -ESTALE);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 41), -ESTALE);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 42), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 42), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_device(&region, 42), 0);
	KUNIT_EXPECT_FALSE(test, region.cpu_owned);
	/* Repeated sync_for_device while already device-owned is a no-op. */
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_device(&region, 42), 0);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 42), -EBUSY);

	gxp_scratchpad_release(&region, 42);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_exit_generation(&region, 42), 0);
	KUNIT_EXPECT_FALSE(test, region.active);
	KUNIT_EXPECT_FALSE(test, region.closing);
	KUNIT_EXPECT_EQ(test, region.generation, 0ULL);

	/* Second generation: unborrowed dma_begin/sync_for_cpu while closing -> -EINVAL. */
	region.active = true;
	region.generation = 43;
	region.size = 0x1000;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_acquire(&region, &gen), 0);
	KUNIT_EXPECT_EQ(test, gen, 43ULL);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 43), 0);
	KUNIT_EXPECT_TRUE(test, region.cpu_owned);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 43), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 41), -ESTALE);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 43), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_device(&region, 43), 0);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_device(&region, 43), 0);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 43), 0);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 43), -EBUSY);
	/* Repeated sync_for_device while already device-owned & DMA inflight -> 0. */
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_device(&region, 43), 0);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_exit_generation(&region, 43), -EBUSY);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_device(&region, 43), 0);
	gxp_scratchpad_release(&region, 43);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 43), -EINVAL);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 43), -EINVAL);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_acquire(&region, &gen), -EBUSY);
	gxp_scratchpad_dma_end(&region, 43);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_exit_generation(&region, 43), 0);

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_exit(&region), 0);
	KUNIT_EXPECT_EQ(test, region.source, GXP_SCRATCHPAD_SOURCE_NONE);
}

static void gxp_kunit_test_retail_direct_mode_gate(struct kunit *test)
{
	/* work_mode=mcu is always permitted (retail Malibu default). */
	KUNIT_EXPECT_EQ(test,
			gxp_direct_mode_gate(GXP_LOGIC_MODE_MCU, true, false), 0);
	KUNIT_EXPECT_EQ(test,
			gxp_direct_mode_gate(GXP_LOGIC_MODE_MCU, false, false), 0);

	/* Retail TZPC-locked Aurora fails closed without explicit opt-in. */
	KUNIT_EXPECT_EQ(test,
			gxp_direct_mode_gate(GXP_LOGIC_MODE_DIRECT, true, false),
			-EPERM);
	KUNIT_EXPECT_EQ(test,
			gxp_direct_mode_gate(GXP_LOGIC_MODE_DIRECT, true, true), 0);

	/* Non-retail targets keep their existing direct-mode behavior. */
	KUNIT_EXPECT_EQ(test,
			gxp_direct_mode_gate(GXP_LOGIC_MODE_DIRECT, false, false),
			0);
	KUNIT_EXPECT_EQ(test,
			gxp_direct_mode_gate((enum gxp_logic_work_mode)7, false,
					     true),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, GXP_RETAIL_CORE0_CSR_PA, 0x38a04004ULL);
	KUNIT_EXPECT_EQ(test, GXP_MCU_GSA_PQ_HEADER_SIZE, 0x5000U);
}

/*
 * gxp_scratchpad_init() is the only entrypoint that maps or allocates
 * direct-mode memory, and it runs gxp_check_direct_mode_allowed() first.
 * Every other exported call must refuse a region it has not activated.
 */
static void gxp_kunit_test_inactive_region_entrypoints(struct kunit *test)
{
	struct gxp_scratchpad_config cfg = { .work_mode = GXP_WORK_MODE_DIRECT };
	struct gxp_scratchpad_region region;
	u64 gen = 0;

	memset(&region, 0, sizeof(region));

	/* Direct mode with no device is rejected before the retail guard. */
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_init(NULL, &cfg, &region), -EINVAL);
	KUNIT_EXPECT_FALSE(test, region.active);

	/* work_mode=mcu is a no-op that never activates the region. */
	cfg.work_mode = GXP_WORK_MODE_MCU;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_init(NULL, &cfg, &region), 0);
	KUNIT_EXPECT_FALSE(test, region.active);
	KUNIT_EXPECT_EQ(test, region.source, GXP_SCRATCHPAD_SOURCE_NONE);

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_acquire(&region, &gen), -ENODEV);
	KUNIT_EXPECT_EQ(test, gen, 0ULL);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_dma_begin(&region, 1), -ENODEV);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_cpu(&region, 1), -ENODEV);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_sync_for_device(&region, 1), -ENODEV);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_exit(&region), 0);
	KUNIT_EXPECT_FALSE(test, region.active);
	KUNIT_EXPECT_NULL(test, region.vaddr);
}

static const char gxp_kunit_mbu_compatible[] = "google,gxp-mbu";

/*
 * Build a minimal static-lifetime OF node carrying the retail compatible,
 * optionally with the google,allow-retail-direct-mode boolean property.
 */
static struct device_node *gxp_kunit_mbu_node(struct kunit *test, bool opt_in)
{
	struct property *compat;
	struct device_node *np;

	np = kunit_kzalloc(test, sizeof(*np), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, np);
	compat = kunit_kzalloc(test, sizeof(*compat), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, compat);

	compat->name = "compatible";
	compat->value = (void *)gxp_kunit_mbu_compatible;
	compat->length = sizeof(gxp_kunit_mbu_compatible);

	if (opt_in) {
		struct property *allow;

		allow = kunit_kzalloc(test, sizeof(*allow), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, allow);
		allow->name = "google,allow-retail-direct-mode";
		compat->next = allow;
	}

	np->name = "gxp";
	np->full_name = "gxp@388a0000";
	np->properties = compat;
	of_node_init(np);

	return np;
}

/*
 * Drive the exported gxp_scratchpad_init() with a device whose OF node
 * carries the retail google,gxp-mbu compatible. Without an opt-in, the
 * retail guard must refuse work_mode=direct with -EPERM and leave the
 * region inactive. With the DT opt-in, init must get past the guard; it
 * then fails in the policy step because the node describes no scratchpad
 * region and the coherent fallback is disabled, so nothing is mapped.
 */
static void gxp_kunit_test_retail_init_refuses_direct(struct kunit *test)
{
	struct gxp_scratchpad_config cfg = {
		.work_mode = GXP_WORK_MODE_DIRECT,
		.allow_coherent_fallback = false,
	};
	bool saved_opt_in = allow_retail_direct_mode;
	struct gxp_scratchpad_region region;
	struct device_node *np;
	struct device *dev;
	u64 gen = 0;
	int rc;

	dev = kunit_device_register(test, "gxp-mbu-retail");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	/* Retail node, no DT opt-in, module parameter off. */
	np = gxp_kunit_mbu_node(test, false);
	KUNIT_EXPECT_GT(test, of_device_is_compatible(np, "google,gxp-mbu"), 0);
	KUNIT_EXPECT_FALSE(test,
			   of_property_read_bool(np, "google,allow-retail-direct-mode"));

	memset(&region, 0, sizeof(region));
	allow_retail_direct_mode = false;
	device_set_node(dev, of_fwnode_handle(np));
	rc = gxp_scratchpad_init(dev, &cfg, &region);
	device_set_node(dev, NULL);
	allow_retail_direct_mode = saved_opt_in;

	KUNIT_EXPECT_EQ(test, rc, -EPERM);
	KUNIT_EXPECT_FALSE(test, region.active);
	KUNIT_EXPECT_FALSE(test, region.closing);
	KUNIT_EXPECT_EQ(test, region.source, GXP_SCRATCHPAD_SOURCE_NONE);
	KUNIT_EXPECT_NULL(test, region.vaddr);
	KUNIT_EXPECT_EQ(test, region.generation, 0ULL);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_acquire(&region, &gen), -ENODEV);
	KUNIT_EXPECT_EQ(test, gen, 0ULL);

	/* Same retail node with the DT opt-in: the guard no longer refuses. */
	np = gxp_kunit_mbu_node(test, true);
	KUNIT_EXPECT_TRUE(test,
			  of_property_read_bool(np, "google,allow-retail-direct-mode"));

	memset(&region, 0, sizeof(region));
	allow_retail_direct_mode = false;
	device_set_node(dev, of_fwnode_handle(np));
	rc = gxp_scratchpad_init(dev, &cfg, &region);
	device_set_node(dev, NULL);
	allow_retail_direct_mode = saved_opt_in;

	KUNIT_EXPECT_NE(test, rc, -EPERM);
	KUNIT_EXPECT_EQ(test, rc, -ENODEV);
	KUNIT_EXPECT_FALSE(test, region.active);
	KUNIT_EXPECT_NULL(test, region.vaddr);
}

static struct kunit_case gxp_scratchpad_kunit_cases[] = {
	KUNIT_CASE(gxp_kunit_test_dt_present_and_rmem_match),
	KUNIT_CASE(gxp_kunit_test_dt_omitted_fallback_and_bounds),
	KUNIT_CASE(gxp_kunit_test_protected_validation_and_many),
	KUNIT_CASE(gxp_kunit_test_strict_mode_generation_and_borrow),
	KUNIT_CASE(gxp_kunit_test_retail_direct_mode_gate),
	KUNIT_CASE(gxp_kunit_test_inactive_region_entrypoints),
	KUNIT_CASE(gxp_kunit_test_retail_init_refuses_direct),
	{}
};

static struct kunit_suite gxp_scratchpad_kunit_suite = {
	.name = "gxp_scratchpad",
	.test_cases = gxp_scratchpad_kunit_cases,
};

kunit_test_suites(&gxp_scratchpad_kunit_suite);
