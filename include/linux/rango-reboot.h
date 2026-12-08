/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_RANGO_REBOOT_H
#define _LINUX_RANGO_REBOOT_H

#include <linux/errno.h>
#include <linux/types.h>

struct device;
struct pci_bus;

#ifdef CONFIG_SPMI_SMARTDV
int rango_modem_probe_begin(struct device *device, bool matched, bool *tracked);
void rango_modem_probe_end(bool tracked);
/* A NULL device scopes a bus-wide PCI rescan to the Rango host. */
int rango_cp_user_change_begin(const struct device *device, bool *tracked);
void rango_cp_user_change_end(bool tracked);
/* Covers the lifetime of a teardown path whose API cannot decline removal. */
bool rango_cp_teardown_begin(const struct device *device);
bool rango_cp_teardown_begin_pci_bus(struct pci_bus *bus);
void rango_cp_teardown_end(bool tracked);
int rango_cp_pcie_event_begin(const struct device *device, bool *tracked);
void rango_cp_pcie_event_end(bool tracked);
int rango_cp_topology_change_begin(bool *tracked);
void rango_cp_topology_change_end(bool tracked, bool uncertain);
void rango_cp_stop_watchdog_bark(void);
int rango_reboot_prepare(const char *cmd, u64 *verified_generation);
void rango_cp_stop_shutdown_enter(u64 generation);
void rango_cp_stop_shutdown_leave(u64 generation);
u64 rango_cp_stop_shutdown_generation(const struct device *device);
bool rango_cp_stop_skip_pci_shutdown(struct device *device);
bool rango_cp_modem_device(const struct device *device);
bool rango_cp_modem_supplier_target(const struct device *device);
bool rango_cp_has_linked_modem_consumer(const struct device *supplier);
#else
static inline int rango_modem_probe_begin(struct device *device, bool matched, bool *tracked)
{
	*tracked = false;
	return 0;
}

static inline void rango_modem_probe_end(bool tracked) {}

static inline int rango_cp_user_change_begin(const struct device *device, bool *tracked)
{
	*tracked = false;
	return 0;
}

static inline void rango_cp_user_change_end(bool tracked) {}

static inline bool rango_cp_teardown_begin(const struct device *device) { return false; }
static inline bool rango_cp_teardown_begin_pci_bus(struct pci_bus *bus) { return false; }
static inline void rango_cp_teardown_end(bool tracked) {}

static inline int rango_cp_pcie_event_begin(const struct device *device, bool *tracked)
{
	*tracked = false;
	return 0;
}

static inline void rango_cp_pcie_event_end(bool tracked) {}

static inline int rango_cp_topology_change_begin(bool *tracked)
{
	*tracked = false;
	return 0;
}

static inline void rango_cp_topology_change_end(bool tracked, bool uncertain) {}

static inline void rango_cp_stop_watchdog_bark(void) {}

static inline int rango_reboot_prepare(const char *cmd, u64 *verified_generation)
{
	*verified_generation = 0;
	return -EOPNOTSUPP;
}

static inline void rango_cp_stop_shutdown_enter(u64 generation) {}
static inline void rango_cp_stop_shutdown_leave(u64 generation) {}

static inline u64 rango_cp_stop_shutdown_generation(const struct device *device)
{
	return 0;
}

static inline bool rango_cp_stop_skip_pci_shutdown(struct device *device)
{
	return false;
}
#endif

enum rango_rpm_pci_probe_event {
	RANGO_PCI_REF_BEGIN,
	RANGO_PCI_REF_RETAINED,
	RANGO_PCI_REF_BOUND,
	RANGO_PCI_REF_CLEAR,
};

struct rango_rpm_readiness {
	int usage;
	int active_children;
	bool sampled;
	bool pci_probe_ref;
	bool forbid_ref;
	bool active;
};

enum rango_rpm_accounted_action {
	RANGO_RPM_ACCOUNT_PREFLIGHT,
	RANGO_RPM_ACCOUNT_SEAL,
	RANGO_RPM_ACCOUNT_RECHECK,
	RANGO_RPM_ACCOUNT_RELINK_DOWN,
};

enum rango_rpm_accounted_role {
	RANGO_RPM_ACCOUNT_MEMBER,
	RANGO_RPM_ACCOUNT_PCI_DRIVER,
	RANGO_RPM_ACCOUNT_PROVIDER,
};

#define RANGO_RPM_REF_PCI	1
#define RANGO_RPM_REF_FORBID	2

struct rango_rpm_accounting {
	enum rango_rpm_accounted_action action;
	enum rango_rpm_accounted_role role;
	unsigned int active_children;
	u8 expected_refs;
};

#if defined(CONFIG_PM) && defined(CONFIG_SPMI_SMARTDV)
/* These callbacks record a PCI core acquisition; they never put a PM reference. */
void rango_rpm_pci_probe(struct device *device, enum rango_rpm_pci_probe_event event);
/* Seal after verified physical off, or recheck an already sealed device. */
int rango_rpm_fence(struct device *device, bool seal, u64 deadline_ns);
bool rango_rpm_shutdown_sealed(struct device *device);
int rango_rpm_preflight(struct device *device, bool drop_provider_ref, u64 deadline_ns,
			 struct rango_rpm_readiness *readiness);
int rango_rpm_accounted(struct device *device, const struct rango_rpm_accounting *account,
			u64 deadline_ns, struct rango_rpm_readiness *readiness);
#else
static inline void rango_rpm_pci_probe(struct device *device, enum rango_rpm_pci_probe_event event)
{
}

static inline int rango_rpm_fence(struct device *device, bool seal, u64 deadline_ns)
{
	return -EOPNOTSUPP;
}

static inline int rango_rpm_preflight(struct device *device, bool drop_provider_ref,
				      u64 deadline_ns, struct rango_rpm_readiness *readiness)
{
	*readiness = (struct rango_rpm_readiness) {};
	return -EOPNOTSUPP;
}

static inline bool rango_rpm_shutdown_sealed(struct device *device)
{
	return false;
}

static inline int rango_rpm_accounted(struct device *device,
				       const struct rango_rpm_accounting *account,
				       u64 deadline_ns, struct rango_rpm_readiness *readiness)
{
	*readiness = (struct rango_rpm_readiness) {};
	return -EOPNOTSUPP;
}
#endif

#endif
