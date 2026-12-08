// SPDX-License-Identifier: GPL-2.0-only
#include "overlay-probe.h"
#include "cpif-memory-data.h"

static int __init rango_cpif_memory_init(void)
{
	if (!spmi_probe_ready() || !node_has_state("/cp-shmem", false) ||
	    !node_has_state("/soc/pinctrl@6480000", false))
		return -ENODEV;

	return apply_test_overlay(overlay, sizeof(overlay));
}
module_init(rango_cpif_memory_init);

MODULE_DESCRIPTION("Enable CPIF shared memory and GPIO provider for the Rango probe test");
MODULE_LICENSE("GPL");
