// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room direct-mode scratchpad provisioning and guarded DMA-mapped
 * page-array fallback for Google Tensor Aurora DSP (GXP).
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/dma-direct.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/gfp.h>
#include <linux/gxp/gxp-scratchpad.h>
#include <linux/highmem.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iommu-dma.h>
#include <linux/ioport.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/mmzone.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/vmalloc.h>

#include "gxp-scratchpad-logic.h"

static DEFINE_MUTEX(gxp_scratchpad_lifecycle_lock);
static atomic64_t gxp_scratchpad_next_gen = ATOMIC64_INIT(0);

static char gxp_work_mode_buf[16] = "mcu";
static enum gxp_work_mode gxp_work_mode_val = GXP_WORK_MODE_MCU;

static bool scratchpad_fallback = true;
module_param(scratchpad_fallback, bool, 0444);
MODULE_PARM_DESC(scratchpad_fallback,
		 "Allow guarded DMA scratchpad fallback in direct mode");

static bool allow_retail_direct_mode;
module_param(allow_retail_direct_mode, bool, 0444);
MODULE_PARM_DESC(allow_retail_direct_mode,
		 "Permit work_mode=direct on retail TZPC-locked Aurora (default: false)");

/* Retail parts whose TZPC keeps the Aurora Core 0 CSR block secure-only. */
static const char *const gxp_retail_tzpc_compatibles[] = {
	"google,gxp-mbu",
};

static unsigned long gxp_fallback_size_val = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE;

static const char *const gxp_protected_dt_props[] = {
	"gxp-secure-data-region",
	"gxp-mcu-fw-region",
	"gxp-fw-region",
};

int gxp_parse_work_mode(const char *mode, enum gxp_work_mode *out)
{
	char trimmed[16];
	ssize_t len;

	if (!mode || !out)
		return -EINVAL;

	len = strscpy(trimmed, mode, sizeof(trimmed));
	if (len < 0)
		return -EINVAL;
	if (len > 0 && trimmed[len - 1] == '\n')
		trimmed[len - 1] = '\0';

	if (strcmp(trimmed, "mcu") == 0) {
		*out = GXP_WORK_MODE_MCU;
		return 0;
	}
	if (strcmp(trimmed, "direct") == 0) {
		*out = GXP_WORK_MODE_DIRECT;
		return 0;
	}

	return -EINVAL;
}
EXPORT_SYMBOL_GPL(gxp_parse_work_mode);

static int gxp_param_work_mode_set(const char *val, const struct kernel_param *kp)
{
	enum gxp_work_mode parsed;
	int rc;

	(void)kp;
	rc = gxp_parse_work_mode(val, &parsed);
	if (rc)
		return rc;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	strscpy(gxp_work_mode_buf,
		parsed == GXP_WORK_MODE_DIRECT ? "direct" : "mcu",
		sizeof(gxp_work_mode_buf));
	gxp_work_mode_val = parsed;
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return 0;
}

static int gxp_param_work_mode_get(char *buffer, const struct kernel_param *kp)
{
	int rc;

	(void)kp;
	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	rc = sysfs_emit(buffer, "%s\n", gxp_work_mode_buf);
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return rc;
}

static const struct kernel_param_ops gxp_work_mode_ops = {
	.set = gxp_param_work_mode_set,
	.get = gxp_param_work_mode_get,
};

module_param_cb(work_mode, &gxp_work_mode_ops, NULL, 0444);
MODULE_PARM_DESC(work_mode, "Aurora DSP work mode: mcu (default) or direct");

static int gxp_param_fallback_size_set(const char *val,
				       const struct kernel_param *kp)
{
	unsigned long parsed;
	int rc;

	(void)kp;
	if (!val)
		return -EINVAL;

	rc = kstrtoul(val, 0, &parsed);
	if (rc)
		return rc;
	if (!parsed || !PAGE_ALIGNED(parsed) ||
	    parsed < GXP_SCRATCHPAD_DEFAULT_MIN_SIZE ||
	    parsed > GXP_SCRATCHPAD_DEFAULT_MAX_SIZE)
		return -EINVAL;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	gxp_fallback_size_val = parsed;
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return 0;
}

static int gxp_param_fallback_size_get(char *buffer,
				       const struct kernel_param *kp)
{
	int rc;

	(void)kp;
	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	rc = sysfs_emit(buffer, "%lu\n", gxp_fallback_size_val);
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return rc;
}

static const struct kernel_param_ops gxp_fallback_size_ops = {
	.set = gxp_param_fallback_size_set,
	.get = gxp_param_fallback_size_get,
};

module_param_cb(scratchpad_fallback_size, &gxp_fallback_size_ops, NULL, 0444);
MODULE_PARM_DESC(scratchpad_fallback_size,
		 "Direct-mode DMA scratchpad fallback size in bytes");

static int gxp_parse_single_dt_reg_node(struct device_node *parent_dt,
					const char *prop,
					bool required,
					struct device_node **np_out,
					struct resource *res_out)
{
	struct device_node *np;
	struct resource extra;
	int addr_cells;
	int size_cells;
	int reg_len = 0;
	int count;
	int rc;

	*np_out = NULL;
	if (!of_property_present(parent_dt, prop))
		return required ? -EINVAL : -ENOENT;

	count = of_count_phandle_with_args(parent_dt, prop, NULL);
	if (count != 1)
		return -EINVAL;

	np = of_parse_phandle(parent_dt, prop, 0);
	if (!np)
		return -EINVAL;

	addr_cells = of_n_addr_cells(np);
	size_cells = of_n_size_cells(np);
	if (addr_cells <= 0 || size_cells <= 0 ||
	    !of_get_property(np, "reg", &reg_len) ||
	    reg_len != (addr_cells + size_cells) * (int)sizeof(__be32)) {
		of_node_put(np);
		return -EINVAL;
	}

	rc = of_address_to_resource(np, 0, res_out);
	if (rc || !res_out->start || !resource_size(res_out)) {
		of_node_put(np);
		return -EINVAL;
	}

	if (of_address_to_resource(np, 1, &extra) == 0) {
		of_node_put(np);
		return -EINVAL;
	}

	*np_out = np;
	return 0;
}

static int gxp_collect_protected_ranges(struct device *dev,
					const struct gxp_scratchpad_config *cfg,
					struct gxp_logic_range **out_ptr,
					size_t *out_count)
{
	struct gxp_logic_range *ranges;
	size_t total_slots = ARRAY_SIZE(gxp_protected_dt_props);
	size_t count = 0;
	size_t i;

	*out_ptr = NULL;
	*out_count = 0;

	if (cfg) {
		if (cfg->num_protected && !cfg->protected_ranges)
			return -EINVAL;
		if (cfg->num_protected > SIZE_MAX - total_slots)
			return -EINVAL;
		total_slots += cfg->num_protected;
	}

	ranges = kcalloc(total_slots, sizeof(*ranges), GFP_KERNEL);
	if (!ranges)
		return -ENOMEM;

	if (cfg && cfg->protected_ranges) {
		for (i = 0; i < cfg->num_protected; i++) {
			ranges[count].base = cfg->protected_ranges[i].base;
			ranges[count].size = cfg->protected_ranges[i].size;
			count++;
		}
	}

	/*
	 * Caller-supplied cfg->protected_ranges must likewise be excluded from
	 * the kernel buddy allocator (no-map / memblock_reserve); post-alloc
	 * page checks are defense-in-depth and cannot prevent init_on_alloc=1
	 * from zeroing memory left in buddy RAM.
	 */
	if (dev && dev->of_node) {
		for (i = 0; i < ARRAY_SIZE(gxp_protected_dt_props); i++) {
			struct device_node *np = NULL;
			struct reserved_mem *rmem;
			struct resource res;
			int rc;

			rc = gxp_parse_single_dt_reg_node(dev->of_node,
							  gxp_protected_dt_props[i],
							  false, &np, &res);
			if (rc == -ENOENT)
				continue;
			if (rc) {
				kfree(ranges);
				return rc;
			}
			if (!of_property_present(np, "no-map")) {
				of_node_put(np);
				kfree(ranges);
				return -EINVAL;
			}
			rmem = of_reserved_mem_lookup(np);
			of_node_put(np);
			if (!rmem ||
			    gxp_dt_reserved_rmem_matches((u64)rmem->base,
							 (u64)rmem->size,
							 (u64)res.start,
							 (u64)resource_size(&res))) {
				kfree(ranges);
				return -EINVAL;
			}

			ranges[count].base = (u64)rmem->base;
			ranges[count].size = (u64)rmem->size;
			count++;
		}
	}

	if (gxp_scratchpad_validate_protected(ranges, count)) {
		kfree(ranges);
		return -EINVAL;
	}

	*out_ptr = ranges;
	*out_count = count;
	return 0;
}

static int gxp_lookup_dt_scratchpad(struct device *dev, u64 *base, u64 *size)
{
	struct device_node *parent = NULL;
	struct device_node *np = NULL;
	struct reserved_mem *rmem;
	struct resource res;
	int addr_cells;
	int size_cells;
	bool is_rmem_parent;
	int rc;

	if (!dev || !dev->of_node)
		return -ENOENT;

	rc = gxp_parse_single_dt_reg_node(dev->of_node, "gxp-scratchpad-region",
					  false, &np, &res);
	if (rc)
		return rc;

	if (!of_device_is_available(np)) {
		of_node_put(np);
		return -ENODEV;
	}

	parent = of_get_parent(np);
	if (!parent) {
		of_node_put(np);
		return -EINVAL;
	}
	is_rmem_parent = of_node_name_eq(parent, "reserved-memory");
	addr_cells = of_n_addr_cells(np);
	size_cells = of_n_size_cells(np);
	of_node_put(parent);
	if (!is_rmem_parent || addr_cells <= 0 || size_cells <= 0 ||
	    gxp_dt_validate_reserved_cells((u32)addr_cells, (u32)size_cells)) {
		of_node_put(np);
		return -EINVAL;
	}

	if (!of_property_present(np, "no-map")) {
		of_node_put(np);
		return -EINVAL;
	}

	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem ||
	    gxp_dt_reserved_rmem_matches((u64)rmem->base, (u64)rmem->size,
					 (u64)res.start,
					 (u64)resource_size(&res)))
		return -EINVAL;

	*base = (u64)rmem->base;
	*size = (u64)rmem->size;
	return 0;
}

static int gxp_validate_page_phys(struct page *page, size_t len,
				  const struct gxp_logic_range *phys_prot,
				  size_t nr_phys_prot)
{
	u64 pa = (u64)page_to_phys(page);
	size_t i;

	if (!pa || !len)
		return -EINVAL;

	for (i = 0; i < nr_phys_prot; i++) {
		if (gxp_logic_ranges_overlap(pa, (u64)len,
					     phys_prot[i].base,
					     phys_prot[i].size))
			return -EACCES;
	}

	return 0;
}

static void gxp_free_fallback_pages(struct page **pages, unsigned int nr_pages,
				    size_t size, bool contiguous_alloc)
{
	unsigned int i;

	if (!pages)
		return;

	if (contiguous_alloc) {
		if (nr_pages && pages[0])
			free_pages_exact(page_address(pages[0]), size);
	} else {
		for (i = 0; i < nr_pages; i++) {
			if (pages[i])
				__free_page(pages[i]);
		}
	}

	kfree(pages);
}

static int gxp_alloc_unzeroed_pages(size_t size, gfp_t gfp_flags,
				    bool allow_discontig,
				    const struct gxp_logic_range *phys_prot,
				    size_t nr_phys_prot,
				    struct page ***pages_out,
				    unsigned int *nr_pages_out,
				    bool *contiguous_out)
{
	size_t nr_pages_sz;
	unsigned int nr_pages;
	struct page **pages;
	void *contig_buf = NULL;
	unsigned int i;
	int rc;

	if (!size || !PAGE_ALIGNED(size) || size > UINT_MAX)
		return -EINVAL;

	nr_pages_sz = size >> PAGE_SHIFT;
	if (!nr_pages_sz || nr_pages_sz > UINT_MAX)
		return -EINVAL;
	nr_pages = (unsigned int)nr_pages_sz;

	pages = kcalloc(nr_pages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return -ENOMEM;

	if (get_order(size) <= MAX_PAGE_ORDER)
		contig_buf = alloc_pages_exact(size, gfp_flags);

	if (contig_buf) {
		struct page *head = virt_to_page(contig_buf);

		rc = gxp_validate_page_phys(head, size, phys_prot, nr_phys_prot);
		if (rc) {
			free_pages_exact(contig_buf, size);
			kfree(pages);
			return rc;
		}
		for (i = 0; i < nr_pages; i++)
			pages[i] = head + i;
		*pages_out = pages;
		*nr_pages_out = nr_pages;
		*contiguous_out = true;
		return 0;
	}

	if (!allow_discontig) {
		kfree(pages);
		return -ENOMEM;
	}

	for (i = 0; i < nr_pages; i++) {
		struct page *p = alloc_page(gfp_flags);

		if (!p) {
			gxp_free_fallback_pages(pages, nr_pages, size, false);
			return -ENOMEM;
		}
		rc = gxp_validate_page_phys(p, PAGE_SIZE, phys_prot,
					    nr_phys_prot);
		if (rc) {
			__free_page(p);
			gxp_free_fallback_pages(pages, nr_pages, size, false);
			return rc;
		}
		pages[i] = p;
	}

	*pages_out = pages;
	*nr_pages_out = nr_pages;
	*contiguous_out = false;
	return 0;
}

static int gxp_check_dma_mask_readonly(struct device *dev,
				       const struct gxp_scratchpad_config *cfg,
				       u64 alloc_size,
				       bool iommu_dma,
				       gfp_t *gfp_dma32_out,
				       u64 *dma_mask_out)
{
	u64 dev_mask;
	u64 min_end;
	u64 win_end;

	if (!dev->dma_mask || !*dev->dma_mask)
		return -EINVAL;

	dev_mask = dev->bus_dma_limit ?
		   min_not_zero(*dev->dma_mask, dev->bus_dma_limit) :
		   *dev->dma_mask;

	if (cfg && cfg->iova_window_size) {
		if (!gxp_logic_range_end(cfg->iova_window_base,
					 cfg->iova_window_size, &win_end))
			return -EINVAL;
		if (cfg->iova_window_size < alloc_size ||
		    !gxp_logic_range_end(cfg->iova_window_base, alloc_size,
					 &min_end) ||
		    (min_end - 1ULL) > dev_mask)
			return -EINVAL;
	} else if (cfg && cfg->iova_window_base) {
		if (!gxp_logic_range_end(cfg->iova_window_base, alloc_size,
					 &min_end) ||
		    (min_end - 1ULL) > dev_mask)
			return -EINVAL;
	}

	*gfp_dma32_out = (!iommu_dma && dev_mask <= U32_MAX) ?
			 GFP_DMA32 : 0;
	*dma_mask_out = dev_mask;
	return 0;
}

static void gxp_reset_region_fields(struct gxp_scratchpad_region *region)
{
	region->dev = NULL;
	region->vaddr = NULL;
	region->phys_addr = 0;
	region->dma_addr = 0;
	region->size = 0;
	region->source = GXP_SCRATCHPAD_SOURCE_NONE;
	memset(&region->sgt, 0, sizeof(region->sgt));
	region->pages = NULL;
	region->nr_pages = 0;
	region->generation = 0;
	atomic_set(&region->active_users, 0);
	atomic_set(&region->dma_inflight, 0);
	region->contiguous_alloc = false;
	region->res_requested = false;
	region->cpu_owned = false;
	region->closing = false;
	region->active = false;
}

static bool gxp_retail_tzpc_locked(const struct device_node *np)
{
	size_t i;

	if (!np)
		return false;

	for (i = 0; i < ARRAY_SIZE(gxp_retail_tzpc_compatibles); i++) {
		if (of_device_is_compatible(np, gxp_retail_tzpc_compatibles[i]))
			return true;
	}

	return false;
}

static int gxp_check_direct_mode_allowed(struct device *dev)
{
	const struct device_node *np = dev->of_node;
	bool locked = gxp_retail_tzpc_locked(np);
	bool opt_in = allow_retail_direct_mode ||
		      (np && of_property_read_bool(np, "google,allow-retail-direct-mode"));
	int rc;

	rc = gxp_direct_mode_gate(GXP_LOGIC_MODE_DIRECT, locked, opt_in);
	if (rc) {
		dev_err(dev,
			"work_mode=direct refused on retail Aurora (%pOF): TZPC keeps Core 0 CSR (PA %#llx) secure-only and AP access triggers an access-control reset; use work_mode=mcu or opt in via allow_retail_direct_mode / google,allow-retail-direct-mode on non-secure TZPC firmware\n",
			np, GXP_RETAIL_CORE0_CSR_PA);
		return rc;
	}

	if (locked)
		dev_warn(dev,
			 "work_mode=direct explicitly enabled on retail Aurora; firmware must program TZPC non-secure for Core 0 CSR (PA %#llx)\n",
			 GXP_RETAIL_CORE0_CSR_PA);

	return 0;
}

static int gxp_scratchpad_init_locked(struct device *dev,
				      const struct gxp_scratchpad_config *cfg,
				      struct gxp_scratchpad_region *region)
{
	struct gxp_logic_range *phys_prot = NULL;
	struct gxp_logic_range *iova_prot = NULL;
	struct gxp_scratchpad_policy pol = { };
	struct gxp_scratchpad_plan plan = { };
	struct iommu_domain *dom = NULL;
	struct page **pages = NULL;
	unsigned int nr_pages = 0;
	bool contiguous_alloc = false;
	bool iommu_dma = false;
	size_t nr_phys_prot = 0;
	size_t nr_iova_prot = 0;
	dma_addr_t dma_handle = 0;
	gfp_t gfp_dma32 = 0;
	u64 dev_dma_mask = 0;
	u64 iova_end = 0;
	void *vaddr = NULL;
	int dt_rc;
	int rc;

	if (!region)
		return -EINVAL;
	if (region->active || region->closing)
		return -EBUSY;

	gxp_reset_region_fields(region);

	if (cfg) {
		if (cfg->work_mode != GXP_WORK_MODE_MCU &&
		    cfg->work_mode != GXP_WORK_MODE_DIRECT)
			return -EINVAL;
		pol.work_mode = (cfg->work_mode == GXP_WORK_MODE_DIRECT) ?
				GXP_LOGIC_MODE_DIRECT : GXP_LOGIC_MODE_MCU;
		pol.allow_coherent_fallback = cfg->allow_coherent_fallback;
		pol.fallback_size = cfg->fallback_size ?
				    cfg->fallback_size : gxp_fallback_size_val;
		pol.min_size = cfg->min_size;
		pol.max_size = cfg->max_size;
	} else {
		pol.work_mode = (gxp_work_mode_val == GXP_WORK_MODE_DIRECT) ?
				GXP_LOGIC_MODE_DIRECT : GXP_LOGIC_MODE_MCU;
		pol.allow_coherent_fallback = scratchpad_fallback;
		pol.fallback_size = gxp_fallback_size_val;
	}

	if (pol.work_mode == GXP_LOGIC_MODE_MCU)
		return 0;

	if (!dev)
		return -EINVAL;

	rc = gxp_check_direct_mode_allowed(dev);
	if (rc)
		return rc;

	if (cfg && cfg->num_iova_protected) {
		size_t i;

		if (!cfg->iova_protected_ranges)
			return -EINVAL;
		iova_prot = kcalloc(cfg->num_iova_protected, sizeof(*iova_prot),
				    GFP_KERNEL);
		if (!iova_prot)
			return -ENOMEM;
		for (i = 0; i < cfg->num_iova_protected; i++) {
			iova_prot[i].base = cfg->iova_protected_ranges[i].base;
			iova_prot[i].size = cfg->iova_protected_ranges[i].size;
		}
		nr_iova_prot = cfg->num_iova_protected;
		rc = gxp_scratchpad_validate_protected(iova_prot, nr_iova_prot);
		if (rc)
			goto out_free_prot;
	}

	rc = gxp_collect_protected_ranges(dev, cfg, &phys_prot, &nr_phys_prot);
	if (rc)
		goto out_free_prot;

	dt_rc = gxp_lookup_dt_scratchpad(dev, &pol.dt_base, &pol.dt_size);
	if (dt_rc != 0 && dt_rc != -ENOENT) {
		rc = dt_rc;
		goto out_free_prot;
	}

	pol.dt_present = (dt_rc == 0);
	pol.page_size = PAGE_SIZE;
	pol.protected_ranges = phys_prot;
	pol.num_protected = nr_phys_prot;

	rc = gxp_scratchpad_plan_init(&pol, &plan);
	if (rc) {
		dev_err(dev, "direct-mode scratchpad policy rejected (%d)\n", rc);
		goto out_free_prot;
	}

	if (plan.source == GXP_LOGIC_SOURCE_DT) {
		if (!request_mem_region((resource_size_t)plan.base,
					(resource_size_t)plan.size,
					"gxp-scratchpad")) {
			rc = -EBUSY;
			goto out_free_prot;
		}
		vaddr = memremap((resource_size_t)plan.base, (size_t)plan.size,
				 MEMREMAP_WC);
		if (!vaddr) {
			release_mem_region((resource_size_t)plan.base,
					   (resource_size_t)plan.size);
			dev_err(dev, "failed to memremap gxp-scratchpad-region\n");
			rc = -ENOMEM;
			goto out_free_prot;
		}
		memset(vaddr, GXP_SCRATCHPAD_INIT_FILL_BYTE, (size_t)plan.size);
		/* Order WC initialization writes before publishing region. */
		wmb();

		region->dev = get_device(dev);
		region->vaddr = vaddr;
		region->phys_addr = (phys_addr_t)plan.base;
		region->size = (size_t)plan.size;
		region->source = GXP_SCRATCHPAD_SOURCE_DT;
		region->generation = (u64)atomic64_inc_return(&gxp_scratchpad_next_gen);
		atomic_set(&region->active_users, 0);
		atomic_set(&region->dma_inflight, 0);
		region->res_requested = true;
		region->active = true;
		rc = 0;
		goto out_free_prot;
	}

	if (plan.size > INT_MAX || plan.size > UINT_MAX ||
	    !PAGE_ALIGNED(plan.size)) {
		rc = -EINVAL;
		goto out_free_prot;
	}

	if (get_dma_ops(dev)) {
		rc = -EOPNOTSUPP;
		goto out_free_prot;
	}
	dom = iommu_get_domain_for_dev(dev);
	iommu_dma = use_dma_iommu(dev);
	if (iommu_dma) {
		if (!dom || !iommu_is_dma_domain(dom)) {
			rc = -EINVAL;
			goto out_free_prot;
		}
	} else if (dom && dom->type != IOMMU_DOMAIN_IDENTITY) {
		rc = -EOPNOTSUPP;
		goto out_free_prot;
	}

	rc = gxp_check_dma_mask_readonly(dev, cfg, plan.size, iommu_dma,
					 &gfp_dma32, &dev_dma_mask);
	if (rc) {
		dev_err(dev, "invalid DMA mask for fallback (%d)\n", rc);
		goto out_free_prot;
	}

	rc = gxp_alloc_unzeroed_pages((size_t)plan.size,
				      GFP_KERNEL | __GFP_NOWARN | gfp_dma32,
				      iommu_dma, phys_prot, nr_phys_prot,
				      &pages, &nr_pages, &contiguous_alloc);
	if (rc)
		goto out_free_prot;

	vaddr = vmap(pages, nr_pages, VM_MAP, PAGE_KERNEL);
	if (!vaddr) {
		gxp_free_fallback_pages(pages, nr_pages, (size_t)plan.size,
					contiguous_alloc);
		rc = -ENOMEM;
		goto out_free_prot;
	}

	/*
	 * DSP DMA must be quiescent during init. Fill unzeroed scratchpad
	 * pages and flush vmap aliases before DMA mapping.
	 */
	memset(vaddr, GXP_SCRATCHPAD_INIT_FILL_BYTE, (size_t)plan.size);
	flush_kernel_vmap_range(vaddr, (int)plan.size);

	{
		struct scatterlist *sg;
		unsigned int sgi;
		unsigned int max_seg = dma_get_max_seg_size(dev);
		dma_addr_t expected_dma = 0;
		size_t total_dma_len = 0;

		rc = sg_alloc_table_from_pages_segment(&region->sgt, pages,
						       nr_pages, 0,
						       (size_t)plan.size,
						       max_seg ? max_seg : UINT_MAX,
						       GFP_KERNEL);
		if (rc)
			goto out_unmap_vmap;

		rc = dma_map_sgtable(dev, &region->sgt, DMA_BIDIRECTIONAL, 0);
		if (rc) {
			sg_free_table(&region->sgt);
			memset(&region->sgt, 0, sizeof(region->sgt));
			goto out_unmap_vmap;
		}

		if (!region->sgt.nents ||
		    (!iommu_dma && !contiguous_alloc)) {
			rc = -EINVAL;
			goto out_unmap_dma;
		}
		if (!iommu_dma && max_seg >= plan.size &&
		    region->sgt.nents != 1) {
			rc = -EINVAL;
			goto out_unmap_dma;
		}

		for_each_sgtable_dma_sg(&region->sgt, sg, sgi) {
			unsigned int seg_len = sg_dma_len(sg);

			if (!seg_len || (max_seg && seg_len > max_seg) ||
			    seg_len > (size_t)plan.size - total_dma_len) {
				rc = -EINVAL;
				goto out_unmap_dma;
			}
			if (sgi == 0) {
				dma_handle = sg_dma_address(sg);
				expected_dma = dma_handle;
			} else if (sg_dma_address(sg) != expected_dma) {
				rc = -EINVAL;
				goto out_unmap_dma;
			}
			expected_dma += seg_len;
			total_dma_len += seg_len;
		}
		if (total_dma_len != (size_t)plan.size) {
			rc = -EINVAL;
			goto out_unmap_dma;
		}

		rc = gxp_scratchpad_validate_iova((u64)dma_handle, plan.size,
						  cfg ? cfg->iova_window_base : 0,
						  cfg ? cfg->iova_window_size : 0,
						  PAGE_SIZE, iova_prot,
						  nr_iova_prot);
		if (!rc && (!gxp_logic_range_end((u64)dma_handle, plan.size,
						 &iova_end) ||
			    (iova_end - 1ULL) > dev_dma_mask))
			rc = -EACCES;
		if (rc) {
			dev_err(dev,
				"fallback DMA handle violated protection/IOVA guard (%d)\n",
				rc);
			goto out_unmap_dma;
		}

		/* Reject SWIOTLB bounce buffering on both direct/passthrough and iommu-dma. */
		if (!iommu_dma) {
			size_t off = 0;

			for_each_sgtable_dma_sg(&region->sgt, sg, sgi) {
				dma_addr_t seg_dma = sg_dma_address(sg);
				size_t seg_len = sg_dma_len(sg);
				size_t end_off = off + seg_len;
				unsigned int p;

				if (!PAGE_ALIGNED(seg_len)) {
					rc = -EINVAL;
					goto out_unmap_dma;
				}
				for (p = (unsigned int)(off >> PAGE_SHIFT);
				     p < (unsigned int)(end_off >> PAGE_SHIFT);
				     p++) {
					dma_addr_t page_dma = seg_dma +
						((dma_addr_t)p << PAGE_SHIFT) -
						(dma_addr_t)off;

					if (page_dma !=
					    phys_to_dma(dev, page_to_phys(pages[p]))) {
						rc = -EINVAL;
						goto out_unmap_dma;
					}
				}
				off = end_off;
			}
		} else {
			unsigned int p;

			for (p = 0; p < nr_pages; p++) {
				dma_addr_t page_iova = dma_handle +
					((dma_addr_t)p << PAGE_SHIFT);

				if (iommu_iova_to_phys(dom, page_iova) !=
				    page_to_phys(pages[p])) {
					rc = -EINVAL;
					goto out_unmap_dma;
				}
			}
		}
	}

	region->dev = get_device(dev);
	region->vaddr = vaddr;
	region->dma_addr = dma_handle;
	region->size = (size_t)plan.size;
	region->source = dev_is_dma_coherent(dev) ?
			 GXP_SCRATCHPAD_SOURCE_COHERENT :
			 GXP_SCRATCHPAD_SOURCE_DMA;
	region->pages = pages;
	region->nr_pages = nr_pages;
	region->contiguous_alloc = contiguous_alloc;
	region->generation = (u64)atomic64_inc_return(&gxp_scratchpad_next_gen);
	atomic_set(&region->active_users, 0);
	atomic_set(&region->dma_inflight, 0);
	region->active = true;
	rc = 0;
	goto out_free_prot;

out_unmap_dma:
	dma_unmap_sgtable(dev, &region->sgt, DMA_BIDIRECTIONAL, 0);
	sg_free_table(&region->sgt);
	memset(&region->sgt, 0, sizeof(region->sgt));
out_unmap_vmap:
	invalidate_kernel_vmap_range(vaddr, (int)plan.size);
	memzero_explicit(vaddr, (size_t)plan.size);
	vunmap(vaddr);
	gxp_free_fallback_pages(pages, nr_pages, (size_t)plan.size,
				contiguous_alloc);

out_free_prot:
	kfree(phys_prot);
	kfree(iova_prot);
	return rc;
}

int gxp_scratchpad_init(struct device *dev,
			const struct gxp_scratchpad_config *cfg,
			struct gxp_scratchpad_region *region)
{
	int rc;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	rc = gxp_scratchpad_init_locked(dev, cfg, region);
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return rc;
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_init);

static void gxp_sync_for_device_locked(struct gxp_scratchpad_region *region)
{
	if (!region->cpu_owned)
		return;

	if (region->source == GXP_SCRATCHPAD_SOURCE_DMA &&
	    region->dev && region->sgt.sgl) {
		if (region->vaddr && region->size <= INT_MAX)
			flush_kernel_vmap_range(region->vaddr,
						(int)region->size);
		dma_sync_sgtable_for_device(region->dev, &region->sgt,
					    DMA_BIDIRECTIONAL);
	}
	region->cpu_owned = false;
}

int gxp_scratchpad_acquire(struct gxp_scratchpad_region *region, u64 *gen_out)
{
	int rc = 0;

	if (!region || !gen_out)
		return -EINVAL;

	*gen_out = 0;
	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	if (!region->active || !region->generation) {
		rc = -ENODEV;
	} else if (region->closing || atomic_read(&region->active_users) > 0 ||
		   atomic_read(&region->dma_inflight) > 0) {
		rc = -EBUSY;
	} else {
		atomic_inc(&region->active_users);
		*gen_out = region->generation;
	}
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return rc;
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_acquire);

void gxp_scratchpad_release(struct gxp_scratchpad_region *region, u64 gen)
{
	if (!region)
		return;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	if (WARN_ON_ONCE(!region->active || region->generation != gen ||
			 atomic_read(&region->active_users) <= 0)) {
		mutex_unlock(&gxp_scratchpad_lifecycle_lock);
		return;
	}
	if (region->cpu_owned)
		gxp_sync_for_device_locked(region);
	atomic_dec(&region->active_users);
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_release);

int gxp_scratchpad_dma_begin(struct gxp_scratchpad_region *region, u64 gen)
{
	int rc = 0;

	if (!region || !gen)
		return -EINVAL;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	if (!region->active || !region->generation)
		rc = -ENODEV;
	else if (region->generation != gen)
		rc = -ESTALE;
	else if (atomic_read(&region->active_users) <= 0)
		rc = -EINVAL;
	else if (region->closing || region->cpu_owned)
		rc = -EBUSY;
	else
		atomic_inc(&region->dma_inflight);
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return rc;
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_dma_begin);

void gxp_scratchpad_dma_end(struct gxp_scratchpad_region *region, u64 gen)
{
	if (!region)
		return;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	if (WARN_ON_ONCE(!region->active || region->generation != gen ||
			 atomic_read(&region->dma_inflight) <= 0)) {
		mutex_unlock(&gxp_scratchpad_lifecycle_lock);
		return;
	}
	atomic_dec(&region->dma_inflight);
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_dma_end);

int gxp_scratchpad_sync_for_cpu(struct gxp_scratchpad_region *region, u64 gen)
{
	int rc = 0;

	if (!region || !gen)
		return -EINVAL;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	if (!region->active || !region->generation) {
		rc = -ENODEV;
	} else if (region->generation != gen) {
		rc = -ESTALE;
	} else if (atomic_read(&region->active_users) <= 0) {
		rc = -EINVAL;
	} else if (region->closing || region->cpu_owned ||
		   atomic_read(&region->dma_inflight) > 0) {
		rc = -EBUSY;
	} else {
		if (region->source == GXP_SCRATCHPAD_SOURCE_DMA &&
		    region->dev && region->sgt.sgl) {
			dma_sync_sgtable_for_cpu(region->dev, &region->sgt,
						 DMA_BIDIRECTIONAL);
			if (region->vaddr && region->size <= INT_MAX)
				invalidate_kernel_vmap_range(region->vaddr,
							     (int)region->size);
		}
		region->cpu_owned = true;
	}
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return rc;
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_sync_for_cpu);

int gxp_scratchpad_sync_for_device(struct gxp_scratchpad_region *region, u64 gen)
{
	int rc = 0;

	if (!region || !gen)
		return -EINVAL;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	/* Allow active borrowers to hand ownership back even while closing. */
	if (!region->active || !region->generation)
		rc = -ENODEV;
	else if (region->generation != gen)
		rc = -ESTALE;
	else if (atomic_read(&region->active_users) <= 0)
		rc = -EINVAL;
	else if (!region->cpu_owned)
		rc = 0;
	else if (atomic_read(&region->dma_inflight) > 0)
		rc = -EBUSY;
	else
		gxp_sync_for_device_locked(region);
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);
	return rc;
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_sync_for_device);

static int gxp_scratchpad_exit_locked(struct gxp_scratchpad_region *region,
				      u64 gen, bool check_gen)
{
	struct device *owned_dev = NULL;

	if (!region)
		return -EINVAL;

	mutex_lock(&gxp_scratchpad_lifecycle_lock);
	if (!region->active) {
		gxp_reset_region_fields(region);
		mutex_unlock(&gxp_scratchpad_lifecycle_lock);
		return 0;
	}

	if (check_gen && region->generation != gen) {
		mutex_unlock(&gxp_scratchpad_lifecycle_lock);
		return -ESTALE;
	}

	region->closing = true;
	if (atomic_read(&region->active_users) > 0 ||
	    atomic_read(&region->dma_inflight) > 0) {
		mutex_unlock(&gxp_scratchpad_lifecycle_lock);
		return -EBUSY;
	}

	owned_dev = region->dev;

	if (region->source == GXP_SCRATCHPAD_SOURCE_DT) {
		if (region->vaddr) {
			memzero_explicit(region->vaddr, region->size);
			/* Order WC wipe before releasing mapping ownership. */
			wmb();
			memunmap(region->vaddr);
		}
		if (region->res_requested && region->phys_addr && region->size)
			release_mem_region((resource_size_t)region->phys_addr,
					   (resource_size_t)region->size);
	} else if ((region->source == GXP_SCRATCHPAD_SOURCE_COHERENT ||
		    region->source == GXP_SCRATCHPAD_SOURCE_DMA) &&
		   owned_dev) {
		/* Unmap DMA before invalidating/zeroing vmap lines. */
		if (region->sgt.sgl) {
			dma_unmap_sgtable(owned_dev, &region->sgt,
					  DMA_BIDIRECTIONAL, 0);
			sg_free_table(&region->sgt);
		}
		if (region->vaddr) {
			if (region->size <= INT_MAX)
				invalidate_kernel_vmap_range(region->vaddr,
							     (int)region->size);
			memzero_explicit(region->vaddr, region->size);
			vunmap(region->vaddr);
		}
		gxp_free_fallback_pages(region->pages, region->nr_pages,
					region->size, region->contiguous_alloc);
	}

	gxp_reset_region_fields(region);
	mutex_unlock(&gxp_scratchpad_lifecycle_lock);

	if (owned_dev)
		put_device(owned_dev);
	return 0;
}

int gxp_scratchpad_exit_generation(struct gxp_scratchpad_region *region, u64 gen)
{
	if (!region || !gen)
		return -EINVAL;

	return gxp_scratchpad_exit_locked(region, gen, true);
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_exit_generation);

int gxp_scratchpad_exit(struct gxp_scratchpad_region *region)
{
	return gxp_scratchpad_exit_locked(region, 0, false);
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_exit);

#ifdef CONFIG_GOOGLE_GXP_KUNIT_TEST
#include "tests/gxp_scratchpad_kunit.c"
#endif

MODULE_LICENSE("GPL");
MODULE_AUTHOR("FreeSilicon Contributors");
MODULE_DESCRIPTION("Google Tensor Aurora DSP (GXP) direct-mode scratchpad support");
