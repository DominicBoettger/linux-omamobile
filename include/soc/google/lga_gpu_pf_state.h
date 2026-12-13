/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SOC_GOOGLE_LGA_GPU_PF_STATE_H
#define _SOC_GOOGLE_LGA_GPU_PF_STATE_H

#include <linux/errno.h>
#include <linux/types.h>

struct device;

struct lga_gpu_fw_voltages {
	u32 uv_by_level[32];
};

#if IS_REACHABLE(CONFIG_GOOGLE_LGA_GPU_PF_STATE)
int lga_gpu_pf_state_populate_opps(struct device *consumer_dev);
int lga_gpu_pf_state_populate_fw_opps(struct device *consumer_dev,
				      struct lga_gpu_fw_voltages *voltages);
#else
static inline int lga_gpu_pf_state_populate_opps(struct device *consumer_dev)
{
	return -EOPNOTSUPP;
}

static inline int lga_gpu_pf_state_populate_fw_opps(struct device *consumer_dev,
						    struct lga_gpu_fw_voltages *voltages)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _SOC_GOOGLE_LGA_GPU_PF_STATE_H */
