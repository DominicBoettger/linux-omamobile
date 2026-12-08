// SPDX-License-Identifier: GPL-2.0-only
#include "overlay-probe.h"
#include "cpif-interface-data.h"

static bool __init cp_shmem_bound(void)
{
	struct device_node *node = of_find_node_by_path("/cp-shmem");
	struct platform_device *pdev;
	bool bound;

	if (!node)
		return false;
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return false;

	device_lock(&pdev->dev);
	bound = device_is_bound(&pdev->dev) &&
		!strcmp(pdev->dev.driver->name, "cp_shmem");
	device_unlock(&pdev->dev);
	platform_device_put(pdev);
	return bound;
}

static int __init rango_cpif_interface_init(void)
{
	if (!spmi_probe_ready() || !node_has_state("/soc/pinctrl@6480000", true) ||
	    !cp_shmem_bound())
		return -ENODEV;

	return apply_test_overlay(overlay, sizeof(overlay));
}
module_init(rango_cpif_interface_init);

MODULE_DESCRIPTION("Enable the Rango CPIF device with modem PCIe disabled");
MODULE_LICENSE("GPL");
