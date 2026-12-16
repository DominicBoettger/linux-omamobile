/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright 2023-2025 Google LLC */
/*
 * Serialized CC/VBUS isolation interface for the Maxim MAX77779 SPMI TCPC.
 */

#ifndef __LINUX_USB_MAXIM_TCPC_SPMI_H
#define __LINUX_USB_MAXIM_TCPC_SPMI_H

#include <linux/err.h>
#include <linux/types.h>

struct device;
struct device_node;
struct maxim_tcpc_spmi;

#if IS_ENABLED(CONFIG_TYPEC_TCPCI_MAXIM_SPMI)
struct maxim_tcpc_spmi *maxim_tcpc_spmi_get(struct device *consumer,
					    struct device_node *np);
int maxim_tcpc_spmi_set_isolated(struct maxim_tcpc_spmi *tcpc, bool isolate);
#else
static inline struct maxim_tcpc_spmi *
maxim_tcpc_spmi_get(struct device *consumer, struct device_node *np)
{
	return ERR_PTR(-ENODEV);
}

static inline int
maxim_tcpc_spmi_set_isolated(struct maxim_tcpc_spmi *tcpc, bool isolate)
{
	return -ENODEV;
}
#endif

#endif /* __LINUX_USB_MAXIM_TCPC_SPMI_H */
