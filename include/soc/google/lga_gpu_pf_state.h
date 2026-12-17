/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026 Ryan Saari <ryan@smokyproduct.co> */
#ifndef _SOC_GOOGLE_LGA_GPU_PF_STATE_H
#define _SOC_GOOGLE_LGA_GPU_PF_STATE_H

#include <linux/errno.h>

struct device;

#if IS_REACHABLE(CONFIG_GOOGLE_LGA_GPU_PF_STATE)
int lga_gpu_pf_state_populate_opps(struct device *consumer_dev);
#else
static inline int lga_gpu_pf_state_populate_opps(struct device *consumer_dev)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _SOC_GOOGLE_LGA_GPU_PF_STATE_H */
