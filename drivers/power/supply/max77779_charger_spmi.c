// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPMI transport driver for the Maxim MAX77779 battery charger.
 */

#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#include "max77779_charger.h"

static int max77779_charger_spmi_probe(struct spmi_device *sdev)
{
	struct regmap *map;

	map = devm_regmap_init_spmi_ext(sdev, &max77779_charger_spmi_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return max77779_charger_probe(&sdev->dev, map);
}

static void max77779_charger_spmi_shutdown(struct spmi_device *sdev)
{
	max77779_charger_shutdown(&sdev->dev);
}

static const struct of_device_id max77779_charger_spmi_of_match[] = {
	{ .compatible = "maxim,max77779-charger-spmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_charger_spmi_of_match);

static struct spmi_driver max77779_charger_spmi_driver = {
	.driver = {
		.name = "max77779-charger-spmi",
		.of_match_table = max77779_charger_spmi_of_match,
	},
	.probe = max77779_charger_spmi_probe,
	.shutdown = max77779_charger_spmi_shutdown,
};
module_spmi_driver(max77779_charger_spmi_driver);

MODULE_DESCRIPTION("Maxim MAX77779 battery charger SPMI driver");
MODULE_LICENSE("GPL");
