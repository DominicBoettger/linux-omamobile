// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPMI transport driver for the MAX77779 fuel gauge.
 */

#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#include "max77779_battery.h"

/* The PMIC function of the same chip, at a sibling SPMI USID */
#define MAX77779_PMIC_FW_REV		0x62
#define MAX77779_PMIC_FW_SUB_REV	0x63

static int max77779_battery_spmi_read_fw_rev(struct device *dev, u8 *rev,
					     u8 *sub_rev)
{
	struct spmi_device *pmic_sdev = NULL;
	struct device_node *parent_np;
	struct device_node *child;
	int ret;

	parent_np = of_get_parent(dev->of_node);
	if (!parent_np)
		return -ENODEV;

	for_each_available_child_of_node(parent_np, child) {
		if (of_device_is_compatible(child, "maxim,max77779-pmic-spmi")) {
			pmic_sdev = spmi_find_device_by_of_node(child);
			of_node_put(child);
			break;
		}
	}
	of_node_put(parent_np);
	if (!pmic_sdev)
		return -ENODEV;

	ret = spmi_ext_register_read(pmic_sdev, MAX77779_PMIC_FW_REV, rev, 1);
	if (!ret)
		ret = spmi_ext_register_read(pmic_sdev, MAX77779_PMIC_FW_SUB_REV,
					     sub_rev, 1);
	spmi_device_put(pmic_sdev);
	return ret;
}

static const struct max77779_battery_bus_ops max77779_battery_spmi_ops = {
	.rsense_required = false,
	.read_fw_rev = max77779_battery_spmi_read_fw_rev,
};

static int max77779_battery_spmi_probe(struct spmi_device *sdev)
{
	struct regmap *map;

	map = devm_regmap_init_spmi_ext(sdev, &max77779_spmi_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return max77779_battery_probe(&sdev->dev, map,
				      &max77779_battery_spmi_ops);
}

static const struct of_device_id max77779_battery_spmi_of_match[] = {
	{ .compatible = "maxim,max77779-fg-spmi" },
	{}
};
MODULE_DEVICE_TABLE(of, max77779_battery_spmi_of_match);

static struct spmi_driver max77779_battery_spmi_driver = {
	.driver = {
		.name = "max77779-battery-spmi",
		.of_match_table = max77779_battery_spmi_of_match,
	},
	.probe = max77779_battery_spmi_probe,
};
module_spmi_driver(max77779_battery_spmi_driver);

MODULE_DESCRIPTION("MAX77779 fuel gauge SPMI driver");
MODULE_LICENSE("GPL");
