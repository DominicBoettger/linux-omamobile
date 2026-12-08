// SPDX-License-Identifier: GPL-2.0-only
#ifndef RANGO_CPIF_OVERLAY_PROBE_H
#define RANGO_CPIF_OVERLAY_PROBE_H

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/init.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

static bool __init node_has_state(const char *path, bool enabled)
{
	struct device_node *node = of_find_node_by_path(path);
	bool matches = node && of_device_is_available(node) == enabled;

	of_node_put(node);
	return matches;
}

static bool __init spmi_probe_ready(void)
{
	return of_machine_is_compatible("google,lga-rango") &&
	       node_has_state("/spmi-bitbang", true) &&
	       node_has_state("/cpif", false) &&
	       node_has_state("/soc/pcie@c500000", false);
}

static int __init apply_test_overlay(const unsigned char *data, size_t size)
{
	int overlay_id;
	int ret;

	ret = of_overlay_fdt_apply(data, size, &overlay_id, NULL);
	if (ret) {
		if (overlay_id && of_overlay_remove(&overlay_id))
			pr_err("could not revert the failed overlay, reboot required\n");
		return ret;
	}

	pr_info("applied test overlay until reboot\n");
	return 0;
}

#endif
