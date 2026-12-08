/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __RANGO_IOMMU_LEDGER_H
#define __RANGO_IOMMU_LEDGER_H

#include <linux/mutex.h>

struct iommu_domain;

struct rango_iommu_range {
	unsigned long iova;
	size_t size;
};

struct rango_iommu_ledger {
	struct mutex lock;
	struct iommu_domain *domain;
	struct rango_iommu_range ranges[MAX_CP_SHMEM];
	unsigned long active;
	unsigned long ever;
	unsigned long failed_unmap;
	bool fault;
};

#endif
