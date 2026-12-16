/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Maxim MAX77779 fuel gauge core interface.
 */

#ifndef __MAX77779_BATTERY_H
#define __MAX77779_BATTERY_H

#include <linux/types.h>

struct device;
struct regmap;
struct regmap_config;

struct max77779_battery_bus_ops {
	bool rsense_required;
	int (*read_fw_rev)(struct device *dev, u8 *rev, u8 *sub_rev);
	struct regmap *(*alloc_nvm_regmap)(struct device *dev, void **ctx);
	void (*free_nvm_regmap)(struct regmap *nvm, void *ctx);
};

extern const struct regmap_config max77779_regmap;
extern const struct regmap_config max77779_spmi_regmap;
extern const struct regmap_config max77779_nvm_regmap;

int max77779_battery_probe(struct device *dev, struct regmap *map,
			   const struct max77779_battery_bus_ops *bus_ops);

#endif /* __MAX77779_BATTERY_H */
