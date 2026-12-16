// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPMI transport driver for the Maxim MAX77779 battery charger.
 */

#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spmi.h>
#include <linux/usb/maxim_tcpc_spmi.h>

#include "max77779_charger.h"

#define MAX77779_CHG_CNFG_00		0xbc
#define MAX77779_CHG_CNFG_06		0xc2
#define MAX77779_CHG_CNFG_09		0xc5
#define MAX77779_CHG_CNFG_12		0xc8

static bool max77779_charger_is_laguna(struct device *dev)
{
	return of_machine_is_compatible("google,lga") ||
	       device_property_present(dev, "#cooling-cells");
}

static void max77779_charger_spmi_local_isolate(struct regmap *map)
{
	/* Keep local charger isolated even while waiting on TCPC provider. */
	regmap_update_bits(map, MAX77779_CHG_CNFG_00, 0x0f, 0x04);
	regmap_update_bits(map, MAX77779_CHG_CNFG_09, 0x7f, 0x00);
	if (!regmap_update_bits(map, MAX77779_CHG_CNFG_06, 0x0c, 0x0c)) {
		regmap_update_bits(map, MAX77779_CHG_CNFG_12, 0x20, 0x00);
		regmap_update_bits(map, MAX77779_CHG_CNFG_06, 0x0c, 0x00);
	}
}

static int max77779_charger_spmi_set_tcpc_isolated(void *tcpc, bool isolate)
{
	return maxim_tcpc_spmi_set_isolated(tcpc, isolate);
}

static int max77779_charger_spmi_probe(struct spmi_device *sdev)
{
	struct max77779_charger_laguna_ops *ops;
	struct device_node *tcpc_np;
	struct maxim_tcpc_spmi *tcpc = NULL;
	struct regmap *map;

	if (!max77779_charger_is_laguna(&sdev->dev)) {
		map = devm_regmap_init_spmi_ext(sdev,
						&max77779_charger_spmi_regmap);
		if (IS_ERR(map))
			return PTR_ERR(map);
		return max77779_charger_probe(&sdev->dev, map);
	}

	map = devm_regmap_init_spmi_ext(sdev, &max77779_charger_laguna_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ops = devm_kzalloc(&sdev->dev, sizeof(*ops), GFP_KERNEL);
	if (!ops)
		return -ENOMEM;

	tcpc_np = of_parse_phandle(sdev->dev.of_node, "maxim,tcpc", 0);
	if (tcpc_np) {
		tcpc = maxim_tcpc_spmi_get(&sdev->dev, tcpc_np);
		of_node_put(tcpc_np);
		if (IS_ERR(tcpc)) {
			if (PTR_ERR(tcpc) == -EPROBE_DEFER)
				max77779_charger_spmi_local_isolate(map);
			return dev_err_probe(&sdev->dev, PTR_ERR(tcpc),
					     "failed to acquire MAX77779 TCPC isolation owner\n");
		}
		ops->tcpc = tcpc;
		ops->set_tcpc_isolated = max77779_charger_spmi_set_tcpc_isolated;
	} else {
		return dev_err_probe(&sdev->dev, -EINVAL,
				     "maxim,tcpc is required on Laguna for USB-C overheat isolation\n");
	}

	return max77779_charger_laguna_probe(&sdev->dev, map, ops);
}

static void max77779_charger_spmi_shutdown(struct spmi_device *sdev)
{
	if (max77779_charger_is_laguna(&sdev->dev))
		max77779_charger_laguna_shutdown(&sdev->dev);
	else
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

MODULE_DESCRIPTION("MAX77779 battery charger SPMI driver");
MODULE_LICENSE("GPL");
