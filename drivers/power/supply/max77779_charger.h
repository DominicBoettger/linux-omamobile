/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Maxim MAX77779 battery charger core & Laguna SPMI policy interface.
 */

#ifndef __MAX77779_CHARGER_H
#define __MAX77779_CHARGER_H

#include <linux/types.h>

struct device;
struct regmap;
struct regmap_config;

struct max77779_charger_laguna_ops {
	void *tcpc;
	int (*set_tcpc_isolated)(void *tcpc, bool isolate);
};

extern const struct regmap_config max77779_charger_regmap;
extern const struct regmap_config max77779_charger_spmi_regmap;
extern const struct regmap_config max77779_charger_laguna_regmap;

int max77779_charger_probe(struct device *dev, struct regmap *map);
void max77779_charger_shutdown(struct device *dev);

int max77779_charger_laguna_probe(struct device *dev, struct regmap *map,
				  const struct max77779_charger_laguna_ops *ops);
void max77779_charger_laguna_shutdown(struct device *dev);

#endif /* __MAX77779_CHARGER_H */
