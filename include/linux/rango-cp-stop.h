/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_RANGO_CP_STOP_H
#define _LINUX_RANGO_CP_STOP_H

#include <linux/bits.h>
#include <linux/types.h>
#include <uapi/linux/rango-cp-stop.h>

struct device;
struct module;
struct pci_dev;
struct task_struct;

#define RANGO_CP_PROVEN_GPIO		BIT(0)
#define RANGO_CP_PROVEN_PRODUCERS	BIT(1)
#define RANGO_CP_PROVEN_PCIE		BIT(2)
#define RANGO_CP_PROVEN_DMA		BIT(3)
#define RANGO_CP_PROVEN_RFS_RELEASE	BIT(4)
#define RANGO_CP_PROVEN_ONLINE_RFS	BIT(5)
#define RANGO_CP_PROVEN_CRASH_RFS	BIT(6)
#define RANGO_CP_PROVEN_BINDING_FENCE	BIT(7)

struct rango_cp_stop_ticket {
	u64 generation;
	u64 deadline_boottime_ns;
};

struct rango_cp_measure_ops {
	int (*run)(struct device *device, const struct rango_cp_stop_ticket *ticket, void *data);
	void (*abort)(struct device *device, const struct rango_cp_stop_ticket *ticket, void *data);
};

struct rango_cp_rfs_owner {
	int pidfd;
	unsigned int exe_fd;
	unsigned int rfs_fd;
};

/* A single kernel-owned stop. May sleep. The device and module stay pinned. */
int rango_cp_stop_begin(struct device *device, struct module *module,
			enum rango_cp_stop_origin origin, struct rango_cp_stop_ticket *ticket);

/* Synchronous CPIF measurement. Both callbacks run with device_lock held. */
int rango_cp_stop_run_measurement(struct device *device, struct module *module,
				  const struct rango_cp_measure_ops *ops, void *data,
				  struct rango_cp_stop_ticket *ticket);
int rango_cp_stop_check_measurement(struct device *device,
				    const struct rango_cp_stop_ticket *ticket);
/* Caller holds device_lock when reading the measured receipt. */
int rango_cp_stop_read_measured(struct device *device, const struct rango_cp_stop_ticket *ticket,
			       struct rango_cp_stop_status *status);
/* Revocation touches only the boot-wide ticket and VFS observer. */
int rango_cp_stop_forget_measured(struct device *device, const struct rango_cp_stop_ticket *ticket);
int rango_cp_stop_signal_rfs(struct device *device, const struct rango_cp_stop_ticket *ticket,
			     struct task_struct *task, unsigned int fd,
			     int (*check)(struct device *, struct task_struct *, unsigned int, u64));
/*
 * Claim only within the trusted synchronous measurement. The callback may
 * take the task/FD spinlocks, never sleep, and cannot retain the RFS file.
 * The controller independently pins the executable contents and invocation.
 * A successful call transfers one task reference to the witness owner.
 */
int rango_cp_stop_claim_rfs(struct device *device, const struct rango_cp_stop_ticket *ticket,
			    const struct rango_cp_rfs_owner *owner,
			    int (*claim)(struct device *device, struct task_struct *task,
					 unsigned int rfs_fd, u64 generation),
			    struct task_struct **held_task);

/* Crash stop only, after read-only preflight and before closing producers. */
int rango_cp_stop_hold_pcie_events(struct device *device, u64 generation);

/*
 * The crash-stop caller has verified the off cohort and holds the binding
 * fence. Preserve the exact root port and endpoint through the transition.
 */
int rango_cp_stop_pin_pci_shutdown(struct device *device, u64 generation,
				   struct pci_dev *root, struct pci_dev *endpoint);

/* Before publishing, close producers and exclude unbind through shutdown. */
int rango_cp_stop_publish(struct device *device, u64 generation, u32 proven,
			  int (*revalidate)(struct device *device, u64 generation,
					    u64 deadline_boottime_ns));

/* Call before releasing a producer, binding, or observation. IRQ-safe. */
int rango_cp_stop_invalidate(struct device *device, u64 generation, int error);

/* Called under system_transition_mutex and rsbm_lock, before any SPMI access. */
int rango_cp_stop_reboot_begin(bool has_client, u64 *committed_generation);
int rango_cp_stop_reboot_confirm(u64 generation);

#endif
