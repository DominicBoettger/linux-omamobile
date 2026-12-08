// SPDX-License-Identifier: GPL-2.0-only
#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "rango-pcie-provider-data.h"

static bool __init node_has_state(const char *path, bool enabled)
{
	struct device_node *node = of_find_node_by_path(path);
	bool matches = node && of_device_is_available(node) == enabled;

	of_node_put(node);
	return matches;
}

static bool __init node_bound_to(const char *path, const char *driver)
{
	struct device_node *node = of_find_node_by_path(path);
	struct platform_device *pdev;
	bool bound;

	if (!node)
		return false;
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return false;

	device_lock(&pdev->dev);
	bound = device_is_bound(&pdev->dev) && pdev->dev.driver &&
		!strcmp(pdev->dev.driver->name, driver);
	device_unlock(&pdev->dev);
	platform_device_put(pdev);
	return bound;
}

static int __init rango_pcie_provider_init(void)
{
	static const char * const provider_nodes[] = {
		"/soc/pinctrl@c580000",
		"/soc/interrupt-controller@c253000",
		"/soc/interrupt-controller@c253020",
		"/soc/pcie@c500000",
	};
	struct device_node *symbols;
	const char *symbol_path;
	int overlay_id = 0;
	int ret;
	int i;

	if (!of_machine_is_compatible("google,lga-rango") ||
	    !node_has_state("/spmi-bitbang", true) ||
	    !node_has_state("/cp-shmem", true) ||
	    !node_has_state("/cpif", true) ||
	    !node_has_state("/soc/pinctrl@6480000", true))
		return -ENODEV;

	for (i = 0; i < ARRAY_SIZE(provider_nodes); i++) {
		if (!node_has_state(provider_nodes[i], false))
			return -EALREADY;
	}
	if (!node_bound_to("/spmi-bitbang", "spmi-bitbang") ||
	    !node_bound_to("/cp-shmem", "cp_shmem") ||
	    !node_bound_to("/cpif", "cp_interface"))
		return -ENODEV;

	/* Confirm the overlay target resolves to the intended Rango S5910 node. */
	symbols = of_find_node_by_path("/__symbols__");
	if (!symbols)
		return -ENOENT;
	ret = of_property_read_string(symbols, "pcie0", &symbol_path);
	if (!ret && strcmp(symbol_path, "/soc/pcie@c500000"))
		ret = -EINVAL;
	of_node_put(symbols);
	if (ret)
		return ret;

	ret = of_overlay_fdt_apply(rango_pcie_provider_overlay,
				   sizeof(rango_pcie_provider_overlay),
				   &overlay_id, NULL);
	if (ret) {
		if (overlay_id && of_overlay_remove(&overlay_id))
			pr_err("could not revert the failed overlay; reboot required\n");
		return ret;
	}

	pr_info("enabled HSION PCIe0 providers until reboot; CP power-on not requested\n");
	return 0;
}
module_init(rango_pcie_provider_init);

MODULE_DESCRIPTION("Enable Rango PCIe0 root-complex providers without CP start");
MODULE_LICENSE("GPL");
