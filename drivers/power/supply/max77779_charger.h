/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Maxim MAX77779 battery charger core interface.
 */

#ifndef __MAX77779_CHARGER_H
#define __MAX77779_CHARGER_H

struct device;
struct regmap;
struct regmap_config;

extern const struct regmap_config max77779_charger_regmap;
extern const struct regmap_config max77779_charger_spmi_regmap;

int max77779_charger_probe(struct device *dev, struct regmap *map);
void max77779_charger_shutdown(struct device *dev);

#endif /* __MAX77779_CHARGER_H */
