/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Root Complex control interface for Google Laguna (Tensor G5) PCIe ports.
 */

#ifndef _LINUX_PCIE_GOOGLE_IF_H
#define _LINUX_PCIE_GOOGLE_IF_H

#include <linux/errno.h>
#include <linux/types.h>

struct device;
struct pci_dev;

struct device_driver;
struct module;

#define RANGO_PCIE_MAX_RPM_DEVICES	16

enum rango_pcie_rpm_action {
	RANGO_PCIE_RPM_CAPTURE,
	RANGO_PCIE_RPM_SEAL,
	RANGO_PCIE_RPM_RECHECK,
	RANGO_PCIE_RPM_PREFLIGHT,
	RANGO_PCIE_RPM_ACCOUNT_PREFLIGHT,
	RANGO_PCIE_RPM_ACCOUNT_SEAL,
	RANGO_PCIE_RPM_ACCOUNT_RECHECK,
	RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN,
	RANGO_PCIE_RPM_ACCOUNT_CONTAIN_DOWN,
	RANGO_PCIE_RPM_ACCOUNT_CONTAIN_RECHECK,
};

/* Caller owns the initialized snapshot and the binding fence. */
struct rango_pcie_rpm_topology {
	struct device *devs[RANGO_PCIE_MAX_RPM_DEVICES];
	const struct device_driver *drivers[RANGO_PCIE_MAX_RPM_DEVICES];
	struct module *owners[RANGO_PCIE_MAX_RPM_DEVICES];
	unsigned int count;
	unsigned int pm_blocker_index;
	int pm_blocker_usage;
	int pm_blocker_children;
	bool pm_blocker_sampled;
	bool pm_blocker_pci_probe_ref;
	bool pm_blocker_forbid_ref;
	bool accounted_preflight;
	bool accounted_sealed;
	u16 sealed_active_mask;
	u8 expected_refs[RANGO_PCIE_MAX_RPM_DEVICES];
};

#define GPCIE_NUM_LINK_SPEEDS	4

enum google_pcie_callback_type {
	GPCIE_CB_CPL_TIMEOUT,
	GPCIE_CB_LINK_DOWN,
	GPCIE_CB_FATAL_ERR,
	GPCIE_CB_UNKNOWN,
};

struct google_pcie_power_stats {
	u64 count;
	u64 duration;
	u64 last_entry_ms;
};

struct google_pcie_link_duration_stats {
	int last_link_speed;
	struct link_entry {
		u64 count;
		u64 duration;
		u64 last_entry_ts;
	} speed[GPCIE_NUM_LINK_SPEEDS];
};

struct google_pcie_link_stats {
	u64 link_up_failure_count;
	u64 link_recovery_failure_count;
	u64 link_down_irq_count;
	u64 complete_timeout_irq_count;
	u64 link_up_time_avg;
};

typedef void (*google_pcie_callback_func)(enum google_pcie_callback_type type,
					  void *priv);

#if IS_ENABLED(CONFIG_PCIE_GOOGLE_LGA) || defined(__PCIE_GOOGLE_LGA_IMPL)

int google_pcie_rc_poweron(int num);
int google_pcie_rc_poweroff(int num);
int google_pcie_rango_poweroff_bound(struct device *dev, u64 deadline_ns);
int google_pcie_rango_relink_poweroff(struct device *dev, struct pci_dev *ep,
				     bool crash_reset, u64 deadline_ns);
int google_pcie_rango_relink_poweron(struct device *dev, struct pci_dev *ep,
				     bool boot_rom, u64 msi_addr, u64 deadline_ns);
int google_pcie_rango_get_stop_devices(struct pci_dev **endpoint, struct device **provider);
int google_pcie_rango_stop_gate(struct device *dev, bool freeze);
int google_pcie_rango_check_isolated(struct device *dev);
int google_pcie_rango_rpm_topology(struct device *provider, struct pci_dev *ep,
				   struct rango_pcie_rpm_topology *topology,
				   enum rango_pcie_rpm_action action, u64 deadline_ns);
void google_pcie_rango_rpm_put(struct rango_pcie_rpm_topology *topology);

int google_pcie_rango_mask_msi(struct device *dev, struct pci_dev *ep, u64 deadline_ns,
				u32 *target, u32 *readback);
void google_pcie_rc_prepare_for_forced_poweroff(int num);
int google_pcie_poweron_withspeed(int num, unsigned int speed);
int google_pcie_set_msi_ctrl_addr(int num, u64 msi_ctrl_addr);
int google_pcie_link_state(int num);
int google_pcie_link_status(int num);
int google_pcie_inbound_atu_cfg(int ch_num, unsigned long long src_addr,
				unsigned long long dst_addr,
				unsigned long size, int atu_index);
int google_pcie_get_max_link_speed(int num);
int google_pcie_get_max_link_width(int num);
int google_pcie_rc_change_link_speed(int num, unsigned int speed);
int google_pcie_register_callback(int num, google_pcie_callback_func cb_func,
				  void *priv);
int google_pcie_unregister_callback(int num);
void google_pcie_dump_debug(int num);
bool google_pcie_is_link_down(int num);
bool google_pcie_is_cpl_timeout(int num);

#else /* !CONFIG_PCIE_GOOGLE_LGA */

static inline int google_pcie_rc_poweron(int num)
{
	return -ENODEV;
}

static inline int google_pcie_rc_poweroff(int num)
{
	return -ENODEV;
}

static inline int google_pcie_rango_stop_gate(struct device *dev, bool freeze)
{
	return -ENODEV;
}

static inline int google_pcie_rango_check_isolated(struct device *dev)
{
	return -EOPNOTSUPP;
}

static inline int google_pcie_rango_poweroff_bound(struct device *dev, u64 deadline_ns)
{
	return -EOPNOTSUPP;
}

static inline int google_pcie_rango_relink_poweroff(struct device *dev, struct pci_dev *ep,
						    bool crash_reset, u64 deadline_ns)
{
	return -EOPNOTSUPP;
}

static inline int google_pcie_rango_relink_poweron(struct device *dev, struct pci_dev *ep,
						   bool boot_rom, u64 msi_addr, u64 deadline_ns)
{
	return -EOPNOTSUPP;
}

static inline int google_pcie_rango_get_stop_devices(struct pci_dev **endpoint,
						     struct device **provider)
{
	return -EOPNOTSUPP;
}

static inline int google_pcie_rango_rpm_topology(struct device *provider, struct pci_dev *ep,
						 struct rango_pcie_rpm_topology *topology,
						 enum rango_pcie_rpm_action action, u64 deadline_ns)
{
	return -EOPNOTSUPP;
}

static inline void google_pcie_rango_rpm_put(struct rango_pcie_rpm_topology *topology)
{
}

static inline int google_pcie_rango_mask_msi(struct device *dev, struct pci_dev *ep,
						u64 deadline_ns, u32 *target, u32 *readback)
{
	return -ENODEV;
}

static inline void google_pcie_rc_prepare_for_forced_poweroff(int num)
{
}

static inline int google_pcie_poweron_withspeed(int num, unsigned int speed)
{
	return -ENODEV;
}

static inline int google_pcie_set_msi_ctrl_addr(int num, u64 msi_ctrl_addr)
{
	return -ENODEV;
}

static inline int google_pcie_link_state(int num)
{
	return -ENODEV;
}

static inline int google_pcie_link_status(int num)
{
	return -ENODEV;
}

static inline int google_pcie_inbound_atu_cfg(int ch_num,
					      unsigned long long src_addr,
					      unsigned long long dst_addr,
					      unsigned long size, int atu_index)
{
	return -ENODEV;
}

static inline int google_pcie_get_max_link_speed(int num)
{
	return -ENODEV;
}

static inline int google_pcie_get_max_link_width(int num)
{
	return -ENODEV;
}

static inline int google_pcie_rc_change_link_speed(int num, unsigned int speed)
{
	return -ENODEV;
}

static inline int google_pcie_register_callback(int num,
						google_pcie_callback_func cb_func,
						void *priv)
{
	return -ENODEV;
}

static inline int google_pcie_unregister_callback(int num)
{
	return -ENODEV;
}

static inline void google_pcie_dump_debug(int num)
{
}

static inline bool google_pcie_is_link_down(int num)
{
	return false;
}

static inline bool google_pcie_is_cpl_timeout(int num)
{
	return false;
}

#endif /* CONFIG_PCIE_GOOGLE_LGA */

#endif /* _LINUX_PCIE_GOOGLE_IF_H */
