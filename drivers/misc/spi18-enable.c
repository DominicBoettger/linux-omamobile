// SPDX-License-Identifier: GPL-2.0-only
/*
 * Late enable of the Rango SPI18 controller (audio bring-up M1, retry).
 *
 * Why this exists: a probe fault of the SPI18 controller at boot costs slot-B
 * retries and can end in the rescue when nobody is at the phone. The flashed
 * DTB therefore carries the complete node (clocks, CLI1 mode block, pin
 * groups, both amplifier children) with status = "disabled", and this module
 * flips that one property after the boot is up. If the probe then faults, the
 * next boot is the normal one again.
 *
 * It uses a device-tree changeset, not an overlay: a changeset changes exactly
 * one property and goes through the regular kernel path
 * (CONFIG_OF_DYNAMIC=y: of_reconfig_get_state_change() reports
 * disabled -> okay as OF_RECONFIG_CHANGE_ADD, of_platform_notify() creates the
 * platform device under the already populated /soc). Reverting the changeset
 * removes it again. of_platform_device_create() alone would not work, because
 * it returns NULL for a disabled node.
 *
 * Safety: the module refuses to touch a node that does not look like the one it
 * was written for - google,spi, status disabled, a pinctrl-0 entry under the
 * CLI1 mode block, and that block present and available. After applying it
 * reports whether the platform driver really bound, because
 * of_changeset_apply() returns 0 even when the probe fails later
 * (-EPROBE_DEFER and friends).
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#define SPI18_PATH		"/soc/spi@db13000"
#define CLI1_PATH		"/soc/pinctrl@db10000"
#define SPI18_DRIVER		"dw_spi_mmio"

static struct of_changeset cs;
static struct device_node *spi18;

/* "pinctrl-0" holds several states; exactly one of them must be under CLI1. */
static int spi18_enable_conf_under(void)
{
	struct device_node *cli1, *conf;
	int i, found = 0;

	cli1 = of_find_node_by_path(CLI1_PATH);
	if (!cli1 || !of_device_is_available(cli1)) {
		pr_err("spi18-enable: %s missing or unavailable\n", CLI1_PATH);
		of_node_put(cli1);
		return -ENODEV;
	}

	for (i = 0; (conf = of_parse_phandle(spi18, "pinctrl-0", i)); i++) {
		if (conf->parent == cli1)
			found++;
		of_node_put(conf);
	}
	of_node_put(cli1);

	if (found != 1) {
		pr_err("spi18-enable: %s pinctrl-0 has %d states under %s, expected 1\n",
		       SPI18_PATH, found, CLI1_PATH);
		return -EINVAL;
	}
	return 0;
}

static void spi18_enable_report(void)
{
	struct platform_device *pdev;
	struct device *dev;
	const char *driver = "none";

	pdev = of_find_device_by_node(spi18);
	if (!pdev) {
		pr_info("spi18-enable: SPI18_DEVICE=none DRIVER=none\n");
		return;
	}
	dev = &pdev->dev;
	if (dev->driver && dev->driver->name)
		driver = dev->driver->name;
	pr_info("spi18-enable: SPI18_DEVICE=%s DRIVER=%s\n", dev_name(dev), driver);
	put_device(dev);
}

static int __init spi18_enable_init(void)
{
	const char *status;
	int ret;

	spi18 = of_find_node_by_path(SPI18_PATH);
	if (!spi18) {
		pr_err("spi18-enable: %s not found\n", SPI18_PATH);
		return -ENODEV;
	}

	if (!of_device_is_compatible(spi18, "google,spi")) {
		pr_err("spi18-enable: %s is not google,spi\n", SPI18_PATH);
		ret = -EINVAL;
		goto err_put;
	}

	if (of_property_read_string(spi18, "status", &status) ||
	    strcmp(status, "disabled")) {
		pr_err("spi18-enable: %s is not disabled\n", SPI18_PATH);
		ret = -EINVAL;
		goto err_put;
	}

	ret = spi18_enable_conf_under();
	if (ret)
		goto err_put;

	of_changeset_init(&cs);
	ret = of_changeset_update_prop_string(&cs, spi18, "status", "okay");
	if (ret) {
		pr_err("spi18-enable: update_prop_string failed: %d\n", ret);
		goto err_destroy;
	}
	ret = of_changeset_apply(&cs);
	if (ret) {
		pr_err("spi18-enable: changeset apply failed: %d\n", ret);
		goto err_destroy;
	}

	/* The apply returns 0 even if the probe fails, so report the binding. */
	spi18_enable_report();
	return 0;

err_destroy:
	of_changeset_destroy(&cs);
err_put:
	of_node_put(spi18);
	spi18 = NULL;
	return ret;
}

static void __exit spi18_enable_exit(void)
{
	if (!spi18)
		return;
	of_changeset_revert(&cs);
	of_changeset_destroy(&cs);
	of_node_put(spi18);
	spi18 = NULL;
	pr_info("spi18-enable: reverted, %s disabled again\n", SPI18_PATH);
}

module_init(spi18_enable_init);
module_exit(spi18_enable_exit);

MODULE_DESCRIPTION("Late enable of the Rango SPI18 controller (audio M1, test only)");
MODULE_LICENSE("GPL");
