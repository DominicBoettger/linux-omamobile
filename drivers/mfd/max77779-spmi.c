// SPDX-License-Identifier: GPL-2.0-only
//
// SPMI transport driver for the Maxim MAX77779 PMIC block

#include <linux/device.h>
#include <linux/err.h>
#include <linux/mfd/max77779.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of_irq.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

static int max77779_pmic_spmi_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct regmap *map;
	int irq = 0;

	if (device_property_present(dev, "interrupts") ||
	    device_property_present(dev, "interrupts-extended")) {
		irq = of_irq_get(dev->of_node, 0);
		if (irq <= 0)
			return dev_err_probe(dev, irq ?: -EINVAL,
					     "can't get the PMIC interrupt\n");
	}

	map = devm_regmap_init_spmi_ext(sdev, &max77779_pmic_spmi_regmap_config);
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map), "can't init the regmap\n");

	return max77779_pmic_probe(dev, map, irq);
}

static const struct of_device_id max77779_pmic_spmi_of_match[] = {
	{ .compatible = "maxim,max77779-pmic-spmi" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_pmic_spmi_of_match);

static struct spmi_driver max77779_pmic_spmi_driver = {
	.driver = {
		.name = "max77779-pmic-spmi",
		.of_match_table = max77779_pmic_spmi_of_match,
	},
	.probe = max77779_pmic_spmi_probe,
};
module_spmi_driver(max77779_pmic_spmi_driver);

MODULE_DESCRIPTION("Maxim MAX77779 PMIC block SPMI driver");
MODULE_LICENSE("GPL");
