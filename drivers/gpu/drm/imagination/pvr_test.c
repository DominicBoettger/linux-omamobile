// SPDX-License-Identifier: GPL-2.0-only OR MIT
/* Copyright (c) 2025 Imagination Technologies Ltd. */

#include "pvr_device.h"
#include "pvr_laguna.h"
#include "pvr_rogue_heap_config.h"
#include "pvr_vm.h"

#include <linux/errno.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include <linux/types.h>

#include <kunit/test.h>
#include <kunit/visibility.h>

static void decode_gpuid_string(struct kunit *test)
{
	const struct pvr_gpu_id bad_gpuid = { 0xdead, 0xbeef, 0xcafe, 0xface };
	const u64 packed_bad_gpuid = pvr_gpu_id_to_packed_bvnc(&bad_gpuid);

#define GPUID_TEST_CASE(str_, err_, value_)					\
	do {									\
		struct pvr_gpu_id _gpuid_out = bad_gpuid;			\
		int _err;							\
		_err = pvr_gpuid_decode_string(NULL, str_, &_gpuid_out);	\
		KUNIT_EXPECT_EQ(test, _err, err_);				\
		KUNIT_EXPECT_EQ(test,						\
				pvr_gpu_id_to_packed_bvnc(&_gpuid_out),		\
				value_);					\
	} while (0)

#define GPUID_TEST_CASE_OK(str_, b_, v_, n_, c_) \
	GPUID_TEST_CASE(str_, 0, PVR_PACKED_BVNC(b_, v_, n_, c_))

#define GPUID_TEST_CASE_INVAL(str_) \
	GPUID_TEST_CASE(str_, -EINVAL, packed_bad_gpuid)

	GPUID_TEST_CASE_OK("12.34.56.78", 12, 34, 56, 78);
	GPUID_TEST_CASE_OK("0.0.0.0", 0, 0, 0, 0);

	GPUID_TEST_CASE_INVAL("");
	GPUID_TEST_CASE_INVAL("42.foobar-invalid.gpuid.bvnc");

	/* String longer than PVR_GPUID_STRING_MAX_LENGTH. */
	GPUID_TEST_CASE_INVAL("12.34.56.789012345678901234567890123456");

	/* Single value overflowing u16. */
	GPUID_TEST_CASE_INVAL("12.34.56.999999");

	/* Wrong number of parts and/or dots. */
	GPUID_TEST_CASE_INVAL("12.34.56.78.90");
	GPUID_TEST_CASE_INVAL("12.34.56..78");
	GPUID_TEST_CASE_INVAL("12.34..56");
	GPUID_TEST_CASE_INVAL("12.34.56");

#undef GPUID_TEST_CASE_INVAL
#undef GPUID_TEST_CASE_OK
#undef GPUID_TEST_CASE
}

static void heap_range_limits(struct kunit *test)
{
	struct pvr_device *dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	const u64 start = ROGUE_GENERAL_HEAP_BASE;
	const u64 size = ROGUE_GENERAL_HEAP_SIZE;

	KUNIT_ASSERT_NOT_NULL(test, dev);
	KUNIT_EXPECT_NOT_NULL(test, pvr_find_heap_containing(dev, start, size));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, start, 0));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, start + 1, size));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, start, U64_MAX));

	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, ROGUE_RGNHDR_HEAP_BASE, 1));
	dev->quirks.has_brn63142 = true;
	KUNIT_EXPECT_NOT_NULL(test, pvr_find_heap_containing(dev, ROGUE_RGNHDR_HEAP_BASE, 1));
}

static void laguna_heap_ranges(struct kunit *test)
{
	struct pvr_device *dev = kunit_kzalloc(test, sizeof(*dev), GFP_KERNEL);
	const u64 texture = PVR_LAGUNA_TEXTURE_STATE_BASE;
	const u64 pds = PVR_LAGUNA_PDS_INDIRECT_BASE;
	const u64 dce = 0xeb00000000ULL;

	KUNIT_ASSERT_NOT_NULL(test, dev);
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, pds, SZ_16M));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, dce, SZ_4G));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, texture + SZ_64K, 1));

	dev->laguna = kunit_kzalloc(test, sizeof(*dev->laguna), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dev->laguna);
	KUNIT_EXPECT_NOT_NULL(test, pvr_find_heap_containing(dev, pds, SZ_16M));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, pds, SZ_16M + 1));
	KUNIT_EXPECT_NOT_NULL(test, pvr_find_heap_containing(dev, dce, SZ_4G));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, dce, SZ_4G + 1));

	/* The first 64 KiB of the texture heap are reserved. */
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, texture, SZ_64K));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, texture + SZ_64K - 1, 2));
	KUNIT_EXPECT_NOT_NULL(test, pvr_find_heap_containing(dev, texture + SZ_64K,
							     SZ_4G - SZ_64K));
	KUNIT_EXPECT_NULL(test, pvr_find_heap_containing(dev, texture + SZ_4G - 1, 2));
}

static struct kunit_case pvr_tests_cases[] = {
	KUNIT_CASE(decode_gpuid_string),
	KUNIT_CASE(heap_range_limits),
	KUNIT_CASE(laguna_heap_ranges),
	{},
};

static struct kunit_suite pvr_tests_suite = {
	.name = "pvr_tests",
	.test_cases = pvr_tests_cases,
};
kunit_test_suite(pvr_tests_suite);

MODULE_AUTHOR("Imagination Technologies Ltd.");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_DESCRIPTION("pvr kunit tests");
MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
