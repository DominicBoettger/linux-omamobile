/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __RANGO_CRASH_GPIO_H
#define __RANGO_CRASH_GPIO_H

#include <linux/types.h>

struct modem_ctl;

struct rango_crash_gpio_result {
	u16 written;
	u16 low[2];
	u16 high[2];
	u16 invalid[2];
};

int rango_crash_gpio_check(struct modem_ctl *mc, u64 deadline_ns);
int rango_crash_gpio_poweroff_tail(struct modem_ctl *mc, u64 deadline_ns,
				 struct rango_crash_gpio_result *result);

#endif
