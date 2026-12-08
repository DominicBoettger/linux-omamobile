/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RANGO_CRASH_STOP_H
#define RANGO_CRASH_STOP_H

#include <linux/rango-cp-stop.h>
#include <linux/types.h>

#include "rango-crash-gpio.h"
#include "rango-s5910-stop.h"

struct device;
struct modem_ctl;
struct pci_dev;
struct rango_pcie_rpm_topology;
struct task_struct;
struct rango_crash_session;

enum rango_crash_stop_step {
	RANGO_STOP_ADMISSION,
	RANGO_STOP_DRAIN,
	RANGO_STOP_MSI,
	RANGO_STOP_NRESET,
	RANGO_STOP_S5910,
	RANGO_STOP_PCIE,
	RANGO_STOP_IOMMU,
	RANGO_STOP_GPIO,
	RANGO_STOP_RECHECK,
	RANGO_STOP_MEASURED,
	RANGO_STOP_RPM_CAPTURE,
	RANGO_STOP_RPM_SEAL,
	RANGO_STOP_RPM_RECHECK,
	RANGO_STOP_RFS_OFF,
	RANGO_STOP_RPM_PREFLIGHT,
	RANGO_STOP_PCIE_EVENT_HOLD,
	RANGO_STOP_PCIE_SHUTDOWN_PIN,
	RANGO_STOP_PCIE_CONTAIN,
	RANGO_STOP_CONTAINED,
};

enum rango_crash_pm_policy {
	RANGO_CRASH_PM_STRICT,
	RANGO_CRASH_PM_ACCOUNTED,
};

/* Caller holds the measurement ticket and has claimed the exact RFS file. */
struct rango_crash_guard {
	struct task_struct *rfs_task;
	u64 generation;
	unsigned int rfs_fd;
	enum rango_crash_pm_policy pm_policy;
	int (*recheck)(const struct rango_crash_guard *guard, struct modem_ctl *mc,
		       struct pci_dev *ep, struct device *provider);
};

struct rango_crash_stop_result {
	enum rango_crash_stop_step step;
	enum rango_crash_pm_policy pm_policy;
	u32 msi_target, msi_readback;
	/* Original DMA error if the physical stop did not earn a receipt. */
	int iommu_status;
	bool nreset_low;
	struct s5910_stop_result s5910;
	struct rango_crash_gpio_result gpio;
};

#include "rango-cp4a-run.h"
#include "rango-cp4a-bl2.h"

/* The caller owns the measurement ticket and has claimed its exact RFS fd.
 * bl2 must be the same owner's verified on-device preparation proof.
 * Storage and its raw selected cells are private to the kernel caller.
 */
struct rango_cp4a_ticket_request {
	struct rango_cp4a_ring *rx;
	const struct rango_cp_stop_ticket *ticket;
	const struct rango_crash_guard *guard;
	struct modem_ctl *mc;
	struct pci_dev *ep;
	struct device *provider;
	struct rango_cp4a_bl2_proof *bl2;
	/* Optional immutable kernel buffers for the built-in preparation. */
	const struct rango_cp4a_boot_images *boot_images;
	/* Set by the ticket runner for the duration of preparation and stop. */
	struct rango_pcie_rpm_topology *prepare_topology;
	enum cp4a_prefix_target target;
	u64 capture_deadline_ns;
	/* Optional private preparation for the same ticket. Mark the first CP
	 * side effect before it can happen, and leave the RFS claim held.
	 */
	int (*prepare)(struct rango_cp4a_ticket_request *request, u64 deadline_ns,
		       bool *changed);
	struct rango_cp4a_run_result capture;
	struct rango_crash_stop_result stop;
};

int rango_crash_capture_ticket(struct rango_cp4a_ticket_request *request);

struct rango_crash_measurement {
	struct rango_cp_stop_ticket ticket;
	struct rango_crash_stop_result result;
	struct task_struct *rfs_task;
};

#define RANGO_CRASH_COOKIE_BYTES 16

struct rango_crash_session_key {
	u8 session[RANGO_CRASH_COOKIE_BYTES];
	u8 request[RANGO_CRASH_COOKIE_BYTES];
};

struct rango_crash_session_reply {
	struct rango_cp_stop_ticket ticket;
	struct rango_crash_stop_result stop;
	u64 begun_ns, held_ns, off_ns, closed_ns, released_ns;
	unsigned int rfs_fd;
	bool physical_off;
};

int rango_crash_stop_measure(struct modem_ctl *mc, struct pci_dev *ep,
			     struct device *provider, const struct rango_crash_guard *guard,
			     struct rango_pcie_rpm_topology *topology, u64 deadline_ns,
			     struct rango_crash_stop_result *result);

/*
 * The controller supplies pinned EP/provider objects and independently
 * verifies the invocation and executable contents. Success transfers the
 * RFS owner's task reference until receipt or abort. No control ABI here.
 */
int rango_crash_measure_pidfd(struct device *device, struct modem_ctl *expected,
			      struct pci_dev *ep, struct device *provider,
			      const struct rango_cp_rfs_owner *owner,
			      enum rango_crash_pm_policy policy,
			      int (*recheck)(const struct rango_crash_guard *, struct modem_ctl *,
					     struct pci_dev *, struct device *),
			      struct rango_crash_measurement *measurement);

/* Kernel-only, under the same pidfd/RFS and measurement-ticket authority. */
int rango_crash_measure_pidfd_capture(struct device *device, struct modem_ctl *expected,
			      struct pci_dev *ep, struct device *provider,
			      const struct rango_cp_rfs_owner *owner,
			      enum rango_crash_pm_policy policy,
			      int (*recheck)(const struct rango_crash_guard *, struct modem_ctl *,
					     struct pci_dev *, struct device *),
			      struct rango_crash_measurement *measurement,
				      struct rango_cp4a_ticket_request *capture);

/* Internal transport boundary. No user entry point or reboot admission. */
int rango_crash_session_open(struct device *device, struct pci_dev *ep, struct device *provider,
			     enum rango_crash_pm_policy policy,
			     int (*recheck)(const struct rango_crash_guard *, struct modem_ctl *,
					    struct pci_dev *, struct device *),
			     struct rango_crash_session **session,
			     u8 session_id[RANGO_CRASH_COOKIE_BYTES]);
int rango_crash_session_measure(struct rango_crash_session *session,
				const struct rango_crash_session_key *key,
				const struct rango_cp_rfs_owner *owner,
				struct rango_crash_session_reply *reply);
int rango_crash_session_query(struct rango_crash_session *session,
			      const struct rango_crash_session_key *key, u64 generation,
			      struct rango_crash_session_reply *reply);
int rango_crash_session_read_off(struct rango_crash_session *session,
				 const struct rango_crash_session_key *key, u64 generation,
				 struct rango_crash_session_reply *reply);
int rango_crash_session_signal_rfs(struct rango_crash_session *session,
				   const struct rango_crash_session_key *key, u64 generation);
int rango_crash_session_finish(struct rango_crash_session *session,
			       const struct rango_crash_session_key *key);
int rango_crash_session_dispose(struct rango_crash_session *session);
/* For the transport's last reference only. Never dispatches physical work. */
int rango_crash_session_abandon(struct rango_crash_session *session);
void rango_crash_transport_expose(struct modem_ctl *mc);

#endif
