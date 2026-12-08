/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RANGO_S5910_STOP_H
#define RANGO_S5910_STOP_H

#include <linux/types.h>

struct device;

struct s5910_stop_result {
	u8 written;
	u8 verified;
};

int s5910_rango_shutdown_checked(struct device *dev, u64 deadline_ns,
				struct s5910_stop_result *result);

#endif
