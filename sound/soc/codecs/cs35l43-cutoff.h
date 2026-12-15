/* SPDX-License-Identifier: GPL-2.0 */
/*
 * cs35l43-cutoff.h -- independent reset cutoff for the Rango amplifier pair
 */

#ifndef __CS35L43_CUTOFF_H__
#define __CS35L43_CUTOFF_H__

#include <linux/types.h>

struct gpio_desc;

int cs35l43_cutoff_init(void);
void cs35l43_cutoff_exit(void);
int cs35l43_cutoff_arm(struct gpio_desc *reset, u64 deadline_ns);
int cs35l43_cutoff_guard(struct gpio_desc *reset, u64 generation, u64 deadline_ns);
int cs35l43_cutoff_live(u64 generation, u64 since);
int cs35l43_cutoff_renew(u64 generation, u64 begin, u64 span);
void cs35l43_cutoff_stopping(u64 span);
int cs35l43_cutoff_disarm(u64 limit);
void cs35l43_cutoff_fire(const char *reason);
void cs35l43_cutoff_trip(const char *reason);
int cs35l43_cutoff_set_reset(struct gpio_desc *reset);
bool cs35l43_cutoff_armed(void);
bool cs35l43_cutoff_latched(void);

#endif /* __CS35L43_CUTOFF_H__ */
