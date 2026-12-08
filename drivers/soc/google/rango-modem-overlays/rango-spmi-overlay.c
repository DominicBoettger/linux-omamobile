// SPDX-License-Identifier: GPL-2.0-only
#define pr_fmt(fmt) "rango-spmi-overlay: " fmt

#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>

#include "rango-spmi-overlay-data.h"

static bool __init node_has_state(const char *path, bool enabled)
{
	struct device_node *node = of_find_node_by_path(path);
	bool matches = node && of_device_is_available(node) == enabled;

	of_node_put(node);
	return matches;
}

static int __init rango_spmi_overlay_init(void)
{
	struct device_node *symbols;
	const char *symbol_path;
	int overlay_id;
	int ret;

	if (!of_machine_is_compatible("google,lga-rango") ||
	    !node_has_state("/spmi-bitbang", false) ||
	    !node_has_state("/cpif", false) ||
	    !node_has_state("/cp-shmem", false) ||
	    !node_has_state("/soc/pcie@c500000", false) ||
	    !node_has_state("/soc/pinctrl@3be00000", true) ||
	    !node_has_state("/soc/interrupt-controller@3bd60000", true))
		return -ENODEV;

	symbols = of_find_node_by_path("/__symbols__");
	if (!symbols)
		return -ENOENT;

	ret = of_property_read_string(symbols, "s5910_bb", &symbol_path);
	if (!ret && strcmp(symbol_path, "/spmi-bitbang"))
		ret = -EINVAL;
	of_node_put(symbols);
	if (ret)
		return ret;

	ret = of_overlay_fdt_apply(spmi_overlay, sizeof(spmi_overlay), &overlay_id, NULL);
	if (ret) {
		if (overlay_id && of_overlay_remove(&overlay_id))
			pr_err("could not revert the failed overlay, reboot required\n");
		return ret;
	}

	pr_info("enabled /spmi-bitbang until reboot\n");
	return 0;
}
module_init(rango_spmi_overlay_init);

MODULE_DESCRIPTION("Temporary S5400i sideband probe overlay for Rango");
MODULE_LICENSE("GPL");
