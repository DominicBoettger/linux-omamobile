/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_RANGO_REBOOT_H
#define _LINUX_RANGO_REBOOT_H

#include <linux/errno.h>

#ifdef CONFIG_SPMI_SMARTDV
int rango_reboot_prepare(const char *cmd);
#else
static inline int rango_reboot_prepare(const char *cmd)
{
	return -EOPNOTSUPP;
}
#endif

#endif
