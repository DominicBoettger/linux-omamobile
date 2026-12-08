// SPDX-License-Identifier: GPL-2.0-only
/* Measurement-only ordered physical stop for a fenced Rango crash. */

#include <linux/capability.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/pcie_google_if.h>
#include <linux/pid_namespace.h>
#include <linux/random.h>
#include <linux/rango-cp-stop.h>
#include <linux/sched/task.h>
#include <linux/slab.h>

#include "modem_prj.h"
#include "modem_ctrl.h"
#include "link_device.h"
#include "s51xx_pcie.h"
#include "rango-crash-stop.h"
#include "rango-rfs-witness.h"

#if defined(PIXEL_IOMMU) && IS_REACHABLE(CONFIG_S5910)
static bool rango_same_crash(struct modem_ctl *mc, struct pci_dev *ep)
{
	return READ_ONCE(mc->phone_state) == STATE_CRASH_EXIT &&
	       !READ_ONCE(mc->device_reboot) && READ_ONCE(mc->s51xx_pdev) == ep;
}

static int rango_measure_check(struct modem_ctl *mc, const struct rango_crash_guard *guard,
				u64 deadline_ns)
{
	const struct rango_cp_stop_ticket ticket = {
		.generation = guard->generation,
		.deadline_boottime_ns = deadline_ns,
	};

	return rango_cp_stop_check_measurement(mc->dev, &ticket);
}

static int rango_measure_endpoint_lock(struct modem_ctl *mc, struct pci_dev *ep)
{
	if (!device_trylock(&ep->dev))
		return -EAGAIN;
	if (!device_is_registered(&ep->dev) || ep->driver != &mc->pci_driver ||
	    ep != READ_ONCE(mc->s51xx_pdev)) {
		device_unlock(&ep->dev);
		return -ESTALE;
	}
	return 0;
}

static int rango_crash_recheck(struct modem_ctl *mc, struct pci_dev *ep,
			       struct device *provider, const struct rango_crash_guard *guard,
			       u64 deadline_ns)
{
	int ret;

	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	ret = rango_measure_check(mc, guard, deadline_ns);
	if (ret)
		return ret;
	if (!rango_same_crash(mc, ep))
		return -ESTALE;
	ret = guard->recheck(guard, mc, ep, provider);
	if (ret)
		return ret;
	if (!rango_same_crash(mc, ep))
		return -ESTALE;
	ret = rango_rfs_check_held(mc, guard->rfs_task, guard->rfs_fd, guard->generation);
	if (ret)
		return ret;

	return rango_measure_check(mc, guard, deadline_ns);
}

static int rango_stop_hold_nreset(struct modem_ctl *mc, u64 deadline_ns)
{
	struct gpio_desc *desc = mc->cp_gpio[CP_GPIO_AP2CP_NRESET].desc;
	int ret;

	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	ret = gpiod_set_raw_value_cansleep(desc, 0);
	if (ret)
		return ret;
	usleep_range(50000, 52000);
	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	ret = gpiod_get_raw_value_cansleep(desc);
	return ret > 0 ? -EIO : ret;
}

/* 50 ms reset hold, 1 s S5910 wait and 110 ms GPIO tail. */
#define RANGO_STOP_MIN_NS ((50 + 1000 + 110) * NSEC_PER_MSEC)

static bool rango_stop_has_budget(u64 deadline_ns)
{
	u64 now = ktime_get_boottime_ns();

	return deadline_ns > now && deadline_ns - now > RANGO_STOP_MIN_NS;
}

static int rango_crash_stop_locked(struct modem_ctl *mc, struct pci_dev *ep,
				   struct device *provider, const struct rango_crash_guard *guard,
				   struct rango_pcie_rpm_topology *topology, u64 deadline_ns,
				   bool already_down, bool allow_dma_containment,
				   struct rango_crash_stop_result *result)
{
	bool accounted = guard->pm_policy == RANGO_CRASH_PM_ACCOUNTED;
	unsigned long flags;
	int ret;

	if (mc->rango_crash_stop_attempted)
		return -EALREADY;

	ret = rango_crash_recheck(mc, ep, provider, guard, deadline_ns);
	if (ret)
		return ret;
	ret = rango_crash_gpio_check(mc, deadline_ns);
	if (ret)
		return ret;
	ret = rango_measure_endpoint_lock(mc, ep);
	if (ret)
		return ret;
	ret = s51xx_rango_iommu_started(mc, ep);
	device_unlock(&ep->dev);
	if (ret) {
		/* The scoped ticket already proved ownership before preparation.
		 * A now-tainted ledger must not prevent the electrical stop.
		 */
		if (!allow_dma_containment || ret != -EUCLEAN)
			return ret;
		result->iommu_status = ret;
	}

	if (!rango_stop_has_budget(deadline_ns))
		return -ETIMEDOUT;
	if (already_down) {
		result->step = RANGO_STOP_RPM_PREFLIGHT;
		ret = google_pcie_rango_rpm_topology(provider, ep, topology,
						    RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN, deadline_ns);
	} else {
		result->step = RANGO_STOP_RPM_CAPTURE;
		ret = google_pcie_rango_rpm_topology(provider, ep, topology, RANGO_PCIE_RPM_CAPTURE,
						    deadline_ns);
		if (ret)
			return ret;

		result->step = RANGO_STOP_RPM_PREFLIGHT;
		ret = google_pcie_rango_rpm_topology(provider, ep, topology,
						    accounted ? RANGO_PCIE_RPM_ACCOUNT_PREFLIGHT :
								RANGO_PCIE_RPM_PREFLIGHT,
						    deadline_ns);
	}
	if (ret)
		return ret;

	result->step = RANGO_STOP_PCIE_EVENT_HOLD;
	if (!rango_stop_has_budget(deadline_ns))
		return -ETIMEDOUT;
	ret = rango_crash_recheck(mc, ep, provider, guard, deadline_ns);
	if (ret)
		return ret;
	ret = rango_cp_stop_hold_pcie_events(mc->dev, guard->generation);
	if (ret)
		return ret;

	result->step = RANGO_STOP_DRAIN;
	ret = s5100_rango_close_rx(mc, deadline_ns);
	if (ret)
		return ret;
	ret = rango_crash_recheck(mc, ep, provider, guard, deadline_ns);
	if (ret)
		return ret;

	if (!rango_stop_has_budget(deadline_ns))
		return -ETIMEDOUT;

	if (already_down) {
		result->step = RANGO_STOP_PCIE_CONTAIN;
		/* Fence publication can precede a late timeout. */
		mc->rango_crash_stop_attempted = true;
		ret = google_pcie_rango_rpm_topology(provider, ep, topology,
						    RANGO_PCIE_RPM_ACCOUNT_CONTAIN_DOWN, deadline_ns);
	} else {
		result->step = RANGO_STOP_MSI;
		ret = rango_measure_endpoint_lock(mc, ep);
		if (ret)
			return ret;
		ret = rango_measure_check(mc, guard, deadline_ns);
		if (ret) {
			device_unlock(&ep->dev);
			return ret;
		}
		ret = google_pcie_rango_mask_msi(provider, ep, deadline_ns,
						&result->msi_target, &result->msi_readback);
		device_unlock(&ep->dev);
		/* A target marks the write attempt, even if its readback failed. */
		if (!ret || result->msi_target || ret == -ESTALE || ret == -EUCLEAN || ret == -EALREADY)
			mc->rango_crash_stop_attempted = true;
	}
	if (ret)
		return ret;

	result->step = RANGO_STOP_NRESET;
	ret = rango_measure_check(mc, guard, deadline_ns);
	if (ret)
		return ret;
	ret = rango_stop_hold_nreset(mc, deadline_ns);
	if (ret)
		return ret;
	result->nreset_low = true;

	result->step = RANGO_STOP_S5910;
	ret = rango_measure_check(mc, guard, deadline_ns);
	if (ret)
		return ret;
	ret = s5910_rango_shutdown_checked(mc->s5910_dev, deadline_ns, &result->s5910);
	if (ret)
		return ret;

	result->step = RANGO_STOP_PCIE;
	ret = rango_crash_recheck(mc, ep, provider, guard, deadline_ns);
	if (ret)
		return ret;
	if (already_down) {
		ret = google_pcie_rango_rpm_topology(provider, ep, topology,
						    RANGO_PCIE_RPM_ACCOUNT_CONTAIN_RECHECK, deadline_ns);
	} else {
		ret = google_pcie_rango_poweroff_bound(provider, deadline_ns);
		if (ret)
			return ret;
		ret = accounted ? google_pcie_rango_check_isolated(provider) :
				  google_pcie_rango_stop_gate(provider, true);
	}
	if (ret)
		return ret;

	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	mc->pcie_powered_on = false;
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	if (!already_down) {
		result->step = RANGO_STOP_RPM_SEAL;
		ret = google_pcie_rango_rpm_topology(provider, ep, topology,
						    accounted ? RANGO_PCIE_RPM_ACCOUNT_SEAL :
								RANGO_PCIE_RPM_SEAL,
						    deadline_ns);
		if (ret)
			return ret;
	}

	if (!result->iommu_status) {
		result->step = RANGO_STOP_IOMMU;
		ret = rango_measure_endpoint_lock(mc, ep);
		if (ret)
			return ret;
		ret = rango_measure_check(mc, guard, deadline_ns);
		if (!ret) {
			ret = reset_iommu_mapping(mc);
			if (!ret)
				ret = s51xx_rango_iommu_empty(mc, ep, deadline_ns);
			if (allow_dma_containment)
				result->iommu_status = ret;
		}
		device_unlock(&ep->dev);
		if (ret && !result->iommu_status)
			return ret;
	}

	result->step = RANGO_STOP_GPIO;
	ret = result->iommu_status ? rango_crash_recheck(mc, ep, provider, guard, deadline_ns) :
				    rango_measure_check(mc, guard, deadline_ns);
	if (ret)
		return ret;
	ret = rango_crash_gpio_poweroff_tail(mc, deadline_ns, &result->gpio);
	if (ret)
		return ret;

	result->step = RANGO_STOP_RECHECK;
	if (already_down) {
		ret = rango_crash_recheck(mc, ep, provider, guard, deadline_ns);
		if (ret)
			return ret;
		ret = google_pcie_rango_rpm_topology(provider, ep, topology,
						    RANGO_PCIE_RPM_ACCOUNT_CONTAIN_RECHECK, deadline_ns);
		if (ret)
			return ret;

		/* Preserve the physical observations, but only the measured
		 * stop can produce a file-release receipt.
		 */
		result->step = RANGO_STOP_CONTAINED;
		return result->iommu_status ?: -EHOSTDOWN;
	}
	ret = accounted ? google_pcie_rango_check_isolated(provider) :
			  google_pcie_rango_stop_gate(provider, false);
	if (ret)
		return ret;
	ret = rango_crash_recheck(mc, ep, provider, guard, deadline_ns);
	if (ret)
		return ret;
	result->step = RANGO_STOP_RPM_RECHECK;
	ret = google_pcie_rango_rpm_topology(provider, ep, topology,
					    accounted ? RANGO_PCIE_RPM_ACCOUNT_RECHECK :
							RANGO_PCIE_RPM_RECHECK,
					    deadline_ns);
	if (ret)
		return ret;

	if (result->iommu_status) {
		result->step = RANGO_STOP_CONTAINED;
		return result->iommu_status;
	}

	result->step = RANGO_STOP_RFS_OFF;
	ret = rango_crash_recheck(mc, ep, provider, guard, deadline_ns);
	if (ret)
		return ret;

	ret = rango_rfs_record_off(mc, guard->rfs_task, guard->rfs_fd, guard->generation);
	if (ret)
		return ret;
	if (!rango_same_crash(mc, ep))
		ret = -ESTALE;
	else
		ret = rango_measure_check(mc, guard, deadline_ns);
	if (ret) {
		rango_rfs_abort(mc, guard->generation);
		return ret;
	}

	result->step = RANGO_STOP_MEASURED;
	return 0;
}
#endif

int rango_crash_stop_measure(struct modem_ctl *mc, struct pci_dev *ep,
			     struct device *provider, const struct rango_crash_guard *guard,
			     struct rango_pcie_rpm_topology *topology, u64 deadline_ns,
			     struct rango_crash_stop_result *result)
{
	int ret;

	if (!result)
		return -EINVAL;
	*result = (struct rango_crash_stop_result) {};

#if defined(PIXEL_IOMMU) && IS_REACHABLE(CONFIG_S5910)
	if (!mc || !mc->dev || !ep || !provider || !guard || !guard->recheck ||
	    !guard->rfs_task || !guard->generation || !topology || topology->count ||
	    (unsigned int)guard->pm_policy > RANGO_CRASH_PM_ACCOUNTED)
		return -EINVAL;
	result->pm_policy = guard->pm_policy;
	if (mc->variant != MODEM_SEC_5400 || mc->pcie_ch_num || !mc->s5910_dev ||
	    !mc->rx_gate.enabled || !of_machine_is_compatible("google,lga-rango") ||
	    IS_ENABLED(CONFIG_CP_WRESET_WA))
		return -EOPNOTSUPP;

	if (!mutex_trylock(&mc->rango_crash_stop_lock))
		return -EAGAIN;
	ret = rango_crash_stop_locked(mc, ep, provider, guard, topology, deadline_ns, false, false, result);
	if (ret)
		google_pcie_rango_rpm_put(topology);
	mutex_unlock(&mc->rango_crash_stop_lock);
#else
	ret = -EOPNOTSUPP;
#endif
	return ret;
}

#if defined(PIXEL_IOMMU) && IS_REACHABLE(CONFIG_S5910)
static int rango_capture_stop_preflight(struct rango_cp4a_ticket_request *request,
				       u64 deadline_ns, bool retain)
{
	struct rango_pcie_rpm_topology temporary = {};
	struct rango_pcie_rpm_topology *topology = retain ? request->prepare_topology : &temporary;
	struct modem_ctl *mc = request->mc;
	int ret;

	ret = rango_crash_gpio_check(mc, deadline_ns);
	if (ret)
		return ret;
	ret = rango_measure_endpoint_lock(mc, request->ep);
	if (ret)
		return ret;
	ret = s51xx_rango_iommu_started(mc, request->ep);
	device_unlock(&request->ep->dev);
	if (ret)
		return ret;
	ret = google_pcie_rango_rpm_topology(request->provider, request->ep, topology,
					    RANGO_PCIE_RPM_CAPTURE, deadline_ns);
	if (!ret)
		ret = google_pcie_rango_rpm_topology(request->provider, request->ep, topology,
						    RANGO_PCIE_RPM_ACCOUNT_PREFLIGHT, deadline_ns);
	if (!retain || ret)
		google_pcie_rango_rpm_put(topology);
	return ret;
}

static int rango_capture_prepare_boot(struct rango_cp4a_ticket_request *request, u64 deadline_ns,
				      bool *changed)
{
	const struct rango_cp4a_boot_images *images = request->boot_images;
	struct rango_pcie_rpm_topology *topology = request->prepare_topology;
	struct modem_ctl *mc = request->mc;
	struct mem_link_device *mld = READ_ONCE(mc->mdm_data->mld);
	struct rango_cp4a_bl2_proof *proof = request->bl2;
	struct device *provider = request->provider;
	int ret;

	if (!mld || !topology || !topology->accounted_preflight)
		return -ESTALE;
	ret = rango_cp4a_bl2_check_images(images);
	if (!ret)
		ret = rango_cp4a_ring_preflight(mld, deadline_ns);
	if (ret)
		return ret;
	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	ret = rango_dump_rx_reserve_prepare(mld);
	if (ret)
		return ret;

	/* The reservation is one-way. The ticket now owns the terminal stop. */
	*changed = true;
	ret = rango_cp_stop_hold_pcie_events(mc->dev, request->guard->generation);
	if (!ret)
		ret = s5100_rango_close_rx(mc, deadline_ns);
	if (!ret)
		ret = rango_cp4a_bl2_begin(proof, mld, request->ep, deadline_ns);
	if (!ret)
		ret = s5100_rango_clear_first_stage(proof, changed);
	if (!ret)
		ret = s5100_rango_drop_dump_link(proof, provider, topology, changed);
	if (!ret)
		ret = s5100_rango_warm_dump_reset(proof, provider, topology, changed);
	if (!ret)
		ret = rango_link_prepare_dump(mld, mc->bootd, deadline_ns);
	if (!ret)
		ret = s5100_rango_restore_dump_link(proof, provider, topology, changed);
	if (!ret)
		ret = rango_cp4a_bl2_submit_image(proof, images->bl1, images->bl1_size, changed);
	if (!ret)
		ret = s5100_rango_check_dump_stage(proof, true);
	if (!ret)
		ret = rango_cp4a_bl2_submit_image(proof, images->bl2, images->bl2_size, changed);
	if (!ret)
		ret = s5100_rango_check_dump_stage(proof, false);
	if (!ret)
		ret = s5100_rango_clear_dump_stage(proof, changed);
	if (!ret)
		ret = s5100_rango_drop_dump_link(proof, provider, topology, changed);
	if (!ret)
		ret = s5100_rango_restore_dump_link(proof, provider, topology, changed);
	if (ret)
		return ret;

	for (;;) {
		u64 now;

		ret = rango_cp4a_bl2_settle(proof);
		if (ret != -EAGAIN)
			return ret;
		now = ktime_get_boottime_ns();
		if (deadline_ns <= now || deadline_ns - now <= 11 * NSEC_PER_MSEC)
			return -ETIMEDOUT;
		usleep_range(10000, 11000);
	}
}

static int rango_capture_prepare(void *data, u64 deadline_ns, bool *changed)
{
	struct rango_cp4a_ticket_request *request = data;

	if (deadline_ns != request->capture_deadline_ns)
		return -ESTALE;
	if (request->boot_images)
		return rango_capture_prepare_boot(request, deadline_ns, changed);
	return request->prepare(request, deadline_ns, changed);
}

static int rango_capture_validate(void *data, enum rango_cp4a_run_phase phase)
{
	struct rango_cp4a_ticket_request *request = data;
	struct modem_ctl *mc = request->mc;
	const struct rango_crash_guard *guard = request->guard;
	const struct rango_cp_stop_ticket *ticket = request->ticket;
	int ret;

	if (phase != RANGO_CP4A_STOP_RETURN) {
		ret = rango_crash_recheck(mc, request->ep, request->provider, guard,
					 ticket->deadline_boottime_ns);
		if (ret || phase == RANGO_CP4A_STOP_ENTRY)
			return ret;
		if (phase == RANGO_CP4A_PREPARE)
			return rango_capture_stop_preflight(request, request->capture_deadline_ns, true);

		if (request->bl2->mld != READ_ONCE(mc->mdm_data->mld) ||
		    request->bl2->ep != request->ep)
			return -ESTALE;
		ret = rango_cp4a_bl2_validate(request->bl2);
		if (ret || phase != RANGO_CP4A_CAPTURE_ENTRY)
			return ret;
		return rango_capture_stop_preflight(request, request->capture_deadline_ns, false);
	}

	if (request->stop.step != RANGO_STOP_MEASURED || !rango_same_crash(mc, request->ep))
		return -ESTALE;
	ret = rango_cp_stop_check_measurement(mc->dev, ticket);
	if (ret)
		return ret;
	return google_pcie_rango_check_isolated(request->provider);
}

static int rango_capture_stop(void *data, u64 deadline_ns)
{
	struct rango_cp4a_ticket_request *request = data;
	struct rango_pcie_rpm_topology topology = {};
	int ret;

	if (deadline_ns != request->ticket->deadline_boottime_ns)
		return -ESTALE;
	if (request->capture.preparation_changed && request->prepare_topology &&
	    request->prepare_topology->accounted_preflight) {
		bool already_down =
			!google_pcie_rango_rpm_topology(request->provider, request->ep,
						       request->prepare_topology,
						       RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN, deadline_ns);
		struct rango_pcie_rpm_topology *stop_topology =
			already_down ? request->prepare_topology : &topology;

		if (!mutex_trylock(&request->mc->rango_crash_stop_lock))
			return -EAGAIN;
		request->stop.pm_policy = request->guard->pm_policy;
		ret = rango_crash_stop_locked(request->mc, request->ep, request->provider,
					      request->guard, stop_topology, deadline_ns,
					      already_down, true, &request->stop);
		mutex_unlock(&request->mc->rango_crash_stop_lock);
		google_pcie_rango_rpm_put(&topology);
		return ret;
	}
	ret = rango_crash_stop_measure(request->mc, request->ep, request->provider,
				       request->guard, &topology, deadline_ns, &request->stop);
	google_pcie_rango_rpm_put(&topology);
	return ret;
}
#endif

int rango_crash_capture_ticket(struct rango_cp4a_ticket_request *request)
{
#if defined(PIXEL_IOMMU) && IS_REACHABLE(CONFIG_S5910)
	struct rango_cp4a_run_ops ops = {
		.validate = rango_capture_validate,
		.stop = rango_capture_stop,
	};
	struct rango_pcie_rpm_topology prepare_topology = {};
	struct modem_ctl *mc;
	struct mem_link_device *mld;
	bool prepare;
	u64 deadline_ns;
	int ret;

	if (!request)
		return -EINVAL;
	request->capture = (struct rango_cp4a_run_result) { .stop_status = -ECANCELED };
	request->stop = (struct rango_crash_stop_result) {};
	request->prepare_topology = NULL;
	if (request->prepare && request->boot_images)
		return -EINVAL;
	prepare = request->prepare || request->boot_images;
	if (!request->rx || !request->mc || !request->mc->dev || !request->ep ||
	    !request->provider || !request->ticket || !request->guard ||
	    !request->guard->recheck || !request->guard->rfs_task || !request->bl2 ||
	    request->guard->generation != request->ticket->generation ||
	    request->guard->pm_policy != RANGO_CRASH_PM_ACCOUNTED)
		return -EINVAL;
	if (request->rx->mld)
		return -EALREADY;
	mc = request->mc;
	device_lock_assert(mc->dev);
	mld = READ_ONCE(mc->mdm_data->mld);
	if (prepare) {
		if (request->bl2->mld || request->bl2->phase != RANGO_BL2_IDLE)
			return -EALREADY;
		ops.prepare = rango_capture_prepare;
	} else if (request->bl2->mld != mld || request->bl2->ep != request->ep) {
		return -ESTALE;
	}
	if (!mld || !mld->rango_dump_rx_gate_enabled || mc->variant != MODEM_SEC_5400 ||
	    mc->pcie_ch_num || !mc->s5910_dev || !mc->rx_gate.enabled ||
	    IS_ENABLED(CONFIG_CP_WRESET_WA))
		return -EOPNOTSUPP;
	deadline_ns = request->ticket->deadline_boottime_ns;
	if (request->capture_deadline_ns >= deadline_ns ||
	    deadline_ns - request->capture_deadline_ns <= RANGO_STOP_MIN_NS ||
	    ktime_get_boottime_ns() >= request->capture_deadline_ns)
		return -ETIMEDOUT;

	/* Without preparation the caller already supplied a verified BL2 proof. */
	if (!prepare) {
		ret = rango_capture_validate(request, RANGO_CP4A_CAPTURE);
		if (ret)
			return ret;
		ret = rango_capture_stop_preflight(request, deadline_ns, false);
		if (ret)
			return ret;
	}

	if (prepare)
		request->prepare_topology = &prepare_topology;
	ret = rango_cp4a_run(request->rx, mld, request->target, request->capture_deadline_ns,
			     deadline_ns, &ops, request, &request->capture);
	if (request->boot_images)
		rango_dump_rx_finish_prepare(mld);
	request->prepare_topology = NULL;
	if (prepare_topology.count)
		google_pcie_rango_rpm_put(&prepare_topology);
	/* Preserve the real RFS OFF receipt even after an unsuccessful capture. */
	return request->capture.stop_completed ? 0 : ret;
#else
	return -EOPNOTSUPP;
#endif
}

struct rango_crash_session {
	struct mutex lock;
	struct task_struct *controller;
	struct device *device, *provider;
	struct pci_dev *ep;
	const struct device_driver *driver;
	struct modem_ctl *mc;
	enum rango_crash_pm_policy policy;
	int (*recheck)(const struct rango_crash_guard *, struct modem_ctl *,
		       struct pci_dev *, struct device *);
	u8 id[RANGO_CRASH_COOKIE_BYTES];
	u8 request[RANGO_CRASH_COOKIE_BYTES];
	unsigned int rfs_fd;
	struct rango_crash_measurement measurement;
	bool started, release_attempted, release_observed, finished;
	int finish_ret;
};

static bool rango_session_authorized(void)
{
	return capable(CAP_SYS_BOOT) && task_active_pid_ns(current) == &init_pid_ns;
}

int rango_crash_session_open(struct device *device, struct pci_dev *ep, struct device *provider,
			     enum rango_crash_pm_policy policy,
			     int (*recheck)(const struct rango_crash_guard *, struct modem_ctl *,
					    struct pci_dev *, struct device *),
			     struct rango_crash_session **session,
			     u8 session_id[RANGO_CRASH_COOKIE_BYTES])
{
	struct rango_crash_session *state;
	int ret;

	if (!session || !session_id)
		return -EINVAL;
	*session = NULL;
	memset(session_id, 0, RANGO_CRASH_COOKIE_BYTES);
	if (!device || !ep || !provider || !recheck || (unsigned int)policy > RANGO_CRASH_PM_ACCOUNTED)
		return -EINVAL;
	if (!rango_session_authorized())
		return -EPERM;
	if (!of_machine_is_compatible("google,lga-rango"))
		return -EOPNOTSUPP;
	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return -ENOMEM;
	ret = -EAGAIN;
	if (!device_trylock(device))
		goto free;
	ret = -ENODEV;
	if (!device_is_registered(device) || !device_is_bound(device) ||
	    device->driver->owner != THIS_MODULE || strcmp(device->driver->name, "cp_interface"))
		goto unlock_device;
	state->mc = dev_get_drvdata(device);
	if (!state->mc || state->mc->dev != device)
		goto unlock_device;

	mutex_init(&state->lock);
	state->device = get_device(device);
	state->provider = get_device(provider);
	state->ep = pci_dev_get(ep);
	state->driver = device->driver;
	state->policy = policy;
	state->recheck = recheck;
	get_task_struct(current);
	state->controller = current;
	get_random_bytes(state->id, sizeof(state->id));
	if (!memchr_inv(state->id, 0, sizeof(state->id)))
		state->id[0] = 1;
	memcpy(session_id, state->id, RANGO_CRASH_COOKIE_BYTES);
	*session = state;
	device_unlock(device);
	return 0;

unlock_device:
	device_unlock(device);
free:
	kfree(state);
	return ret;
}

static int rango_crash_session_enter(struct rango_crash_session *session,
				     const struct rango_crash_session_key *key)
{
	if (!session || !key || !memchr_inv(key->request, 0, sizeof(key->request)))
		return -EINVAL;
	if (!rango_session_authorized() || current != session->controller)
		return -EPERM;
	if (memcmp(session->id, key->session, sizeof(session->id)))
		return -ESTALE;
	if (!mutex_trylock(&session->lock))
		return -EAGAIN;
	if (session->started && memcmp(session->request, key->request, sizeof(session->request))) {
		mutex_unlock(&session->lock);
		return -ESTALE;
	}
	return 0;
}

static bool rango_crash_session_bound(const struct rango_crash_session *session)
{
	struct device *device = session->device;

	device_lock_assert(device);
	return device_is_registered(device) && device_is_bound(device) &&
	       device->driver == session->driver && dev_get_drvdata(device) == session->mc;
}

static int rango_crash_session_receipt(struct rango_crash_session *session, bool require_release,
				       struct rango_crash_session_reply *reply)
{
	const struct rango_cp_stop_ticket *ticket = &session->measurement.ticket;
	struct rango_cp_stop_status status;
	struct rango_rfs_receipt rfs;
	int ret;

	if (!rango_crash_session_bound(session) || !session->measurement.rfs_task)
		return -ESTALE;
	ret = rango_cp_stop_read_measured(session->device, ticket, &status);
	if (ret)
		return ret;

	ret = rango_rfs_read_receipt(session->mc, ticket->generation, &rfs);
	if (ret && (require_release || ret != -EAGAIN || rfs.state != RANGO_RFS_OFF))
		return ret;
	ret = rango_cp_stop_read_measured(session->device, ticket, &status);
	if (ret)
		return ret;
	if (rfs.fd != session->rfs_fd || rfs.held_ns < status.begun_boottime_ns ||
	    rfs.off_ns < rfs.held_ns ||
	    rfs.off_ns >= status.expires_boottime_ns ||
	    (rfs.state == RANGO_RFS_RELEASED &&
	     (rfs.closed_ns < rfs.off_ns || rfs.released_ns < rfs.closed_ns ||
	      rfs.released_ns >= status.expires_boottime_ns)))
		return -ESTALE;

	reply->ticket = *ticket;
	reply->begun_ns = status.begun_boottime_ns;
	reply->rfs_fd = rfs.fd;
	reply->held_ns = rfs.held_ns;
	reply->off_ns = rfs.off_ns;
	reply->closed_ns = rfs.closed_ns;
	reply->released_ns = rfs.released_ns;
	reply->stop = session->measurement.result;
	reply->physical_off = true;
	return 0;
}

int rango_crash_session_measure(struct rango_crash_session *session,
				const struct rango_crash_session_key *key,
				const struct rango_cp_rfs_owner *owner,
				struct rango_crash_session_reply *reply)
{
	int ret;

	if (!reply || !owner)
		return -EINVAL;
	*reply = (struct rango_crash_session_reply) {};
	ret = rango_crash_session_enter(session, key);
	if (ret)
		return ret;
	if (session->started || session->finished) {
		ret = -EALREADY;
		goto out;
	}
	memcpy(session->request, key->request, sizeof(session->request));
	session->rfs_fd = owner->rfs_fd;
	session->started = true;
	ret = rango_crash_measure_pidfd(session->device, session->mc, session->ep, session->provider,
				       owner, session->policy, session->recheck, &session->measurement);
	reply->ticket = session->measurement.ticket;
	reply->stop = session->measurement.result;
	reply->physical_off = !ret;
	if (!ret) {
		ret = -EAGAIN;
		if (device_trylock(session->device)) {
			ret = rango_crash_session_receipt(session, false, reply);
			device_unlock(session->device);
		}
	}
out:
	mutex_unlock(&session->lock);
	return ret;
}

static int rango_crash_session_read(struct rango_crash_session *session,
				    const struct rango_crash_session_key *key, u64 generation,
				    bool require_release, struct rango_crash_session_reply *reply)
{
	int ret;

	if (!reply)
		return -EINVAL;
	*reply = (struct rango_crash_session_reply) {};
	ret = rango_crash_session_enter(session, key);
	if (ret)
		return ret;
	ret = -ESTALE;
	if (session->measurement.rfs_task && !session->finished && generation &&
	    generation == session->measurement.ticket.generation) {
		ret = -EAGAIN;
		if (device_trylock(session->device)) {
			ret = rango_crash_session_receipt(session, require_release, reply);
			if (!ret && require_release)
				session->release_observed = true;
			device_unlock(session->device);
		}
	}
	mutex_unlock(&session->lock);
	return ret;
}

int rango_crash_session_query(struct rango_crash_session *session,
			      const struct rango_crash_session_key *key, u64 generation,
			      struct rango_crash_session_reply *reply)
{
	return rango_crash_session_read(session, key, generation, true, reply);
}

int rango_crash_session_read_off(struct rango_crash_session *session,
				 const struct rango_crash_session_key *key, u64 generation,
				 struct rango_crash_session_reply *reply)
{
	return rango_crash_session_read(session, key, generation, false, reply);
}

static int rango_crash_check_release(struct device *device, struct task_struct *task,
				    unsigned int fd, u64 generation)
{
	return rango_rfs_check_off(dev_get_drvdata(device), task, fd, generation);
}

int rango_crash_session_signal_rfs(struct rango_crash_session *session,
				   const struct rango_crash_session_key *key, u64 generation)
{
	int ret;

	ret = rango_crash_session_enter(session, key);
	if (ret)
		return ret;
	if (session->release_attempted) {
		ret = -EALREADY;
		goto out;
	}
	ret = -ESTALE;
	if (session->finished || !session->measurement.rfs_task || !generation ||
	    generation != session->measurement.ticket.generation)
		goto out;
	session->release_attempted = true;
	ret = -EAGAIN;
	if (!device_trylock(session->device))
		goto out;
	ret = -ESTALE;
	if (rango_crash_session_bound(session))
		ret = rango_cp_stop_signal_rfs(session->device, &session->measurement.ticket,
					      session->measurement.rfs_task, session->rfs_fd,
					      rango_crash_check_release);
	device_unlock(session->device);
out:
	mutex_unlock(&session->lock);
	return ret;
}

int rango_crash_session_finish(struct rango_crash_session *session,
			       const struct rango_crash_session_key *key)
{
	struct rango_crash_session_reply receipt;
	int ret;

	ret = rango_crash_session_enter(session, key);
	if (ret)
		return ret;
	if (session->finished) {
		ret = session->finish_ret;
		goto out;
	}
	if (session->measurement.rfs_task) {
		ret = -EAGAIN;
		if (!device_trylock(session->device))
			goto out;
		ret = rango_crash_session_receipt(session, true, &receipt);
		if (ret) {
			if (rango_crash_session_bound(session))
				rango_rfs_abort(session->mc, session->measurement.ticket.generation);
			if (rango_cp_stop_forget_measured(session->device, &session->measurement.ticket)) {
				device_unlock(session->device);
				ret = -ESTALE;
				goto out;
			}
		}
		device_unlock(session->device);
		put_task_struct(session->measurement.rfs_task);
		session->measurement.rfs_task = NULL;
	}
	if (!session->started)
		memcpy(session->request, key->request, sizeof(session->request));
	session->started = true;
	session->finished = true;
	session->finish_ret = session->release_observed ? ret : 0;
	ret = session->finish_ret;
out:
	mutex_unlock(&session->lock);
	return ret;
}

int rango_crash_session_dispose(struct rango_crash_session *session)
{
	/* Transport owns the last reference. An unfinished session stays held. */
	if (!session)
		return -EINVAL;
	if (session->started && !session->finished)
		return -EBUSY;
	put_task_struct(session->controller);
	pci_dev_put(session->ep);
	put_device(session->provider);
	put_device(session->device);
	kfree(session);
	return 0;
}

int rango_crash_session_abandon(struct rango_crash_session *session)
{
	int ret;

	/* The last file reference excludes every MEASURE/QUERY/FINISH. */
	if (session->measurement.rfs_task) {
		if (device_trylock(session->device)) {
			if (rango_crash_session_bound(session))
				rango_rfs_abort(session->mc, session->measurement.ticket.generation);
			device_unlock(session->device);
		}
		ret = rango_cp_stop_forget_measured(session->device, &session->measurement.ticket);
		if (ret)
			return ret;
		put_task_struct(session->measurement.rfs_task);
		session->measurement.rfs_task = NULL;
	}
	session->finished = true;
	return rango_crash_session_dispose(session);
}

struct rango_measurement_context {
	struct modem_ctl *expected;
	struct pci_dev *ep;
	struct device *provider;
	const struct rango_cp_rfs_owner *owner;
	struct rango_crash_guard guard;
	struct rango_crash_measurement *measurement;
	struct rango_cp4a_ticket_request *capture;
};

static int rango_measure_claim(struct device *device, struct task_struct *task,
			       unsigned int fd, u64 generation)
{
	return rango_rfs_claim(dev_get_drvdata(device), task, fd, generation);
}

static int rango_measure_pidfd_run(struct device *device, const struct rango_cp_stop_ticket *ticket,
				  void *data)
{
	struct rango_measurement_context *context = data;
	struct modem_ctl *mc = dev_get_drvdata(device);
	struct rango_crash_measurement *measurement = context->measurement;
	struct rango_crash_guard *guard = &context->guard;
	struct rango_pcie_rpm_topology topology = {};
	int ret;

	if (mc != context->expected || mc->dev != device || mc->variant != MODEM_SEC_5400 ||
	    READ_ONCE(mc->phone_state) != STATE_CRASH_EXIT || READ_ONCE(mc->device_reboot) ||
	    READ_ONCE(mc->s51xx_pdev) != context->ep)
		return -ESTALE;

	guard->generation = ticket->generation;
	guard->rfs_fd = context->owner->rfs_fd;
	ret = rango_cp_stop_claim_rfs(device, ticket, context->owner, rango_measure_claim,
				     &guard->rfs_task);
	if (ret)
		return ret;

	if (context->capture) {
		struct rango_cp4a_ticket_request *capture = context->capture;

		capture->ticket = ticket;
		capture->guard = guard;
		capture->mc = mc;
		capture->ep = context->ep;
		capture->provider = context->provider;
		ret = rango_crash_capture_ticket(capture);
		measurement->result = capture->stop;
		capture->ticket = NULL;
		capture->guard = NULL;
		return ret;
	}

	ret = rango_crash_stop_measure(mc, context->ep, context->provider, guard, &topology,
				       ticket->deadline_boottime_ns, &measurement->result);
	google_pcie_rango_rpm_put(&topology);
	return ret;
}

static void rango_measure_pidfd_abort(struct device *device,
				     const struct rango_cp_stop_ticket *ticket, void *data)
{
	struct rango_measurement_context *context = data;

	if (context->guard.rfs_task)
		rango_rfs_abort(dev_get_drvdata(device), ticket->generation);
}

static int rango_crash_measure_pidfd_mode(struct device *device, struct modem_ctl *expected,
			      struct pci_dev *ep, struct device *provider,
			      const struct rango_cp_rfs_owner *owner,
			      enum rango_crash_pm_policy policy,
			      int (*recheck)(const struct rango_crash_guard *, struct modem_ctl *,
					     struct pci_dev *, struct device *),
			      struct rango_crash_measurement *measurement,
					   struct rango_cp4a_ticket_request *capture)
{
	static const struct rango_cp_measure_ops ops = {
		.run = rango_measure_pidfd_run,
		.abort = rango_measure_pidfd_abort,
	};
	struct rango_measurement_context context = {
		.expected = expected,
		.ep = ep,
		.provider = provider,
		.owner = owner,
		.guard = { .recheck = recheck, .pm_policy = policy },
		.measurement = measurement,
		.capture = capture,
	};
	int ret;

	if (!measurement)
		return -EINVAL;
	*measurement = (struct rango_crash_measurement) {};
	if (!device || !expected || !ep || !provider || !owner || !recheck ||
	    (unsigned int)policy > RANGO_CRASH_PM_ACCOUNTED)
		return -EINVAL;
	if (!IS_REACHABLE(CONFIG_S5910) || IS_ENABLED(CONFIG_CP_WRESET_WA))
		return -EOPNOTSUPP;

	ret = rango_cp_stop_run_measurement(device, THIS_MODULE, &ops, &context, &measurement->ticket);
	if (!ret)
		measurement->rfs_task = context.guard.rfs_task;
	else if (context.guard.rfs_task)
		put_task_struct(context.guard.rfs_task);
	return ret;
}

int rango_crash_measure_pidfd(struct device *device, struct modem_ctl *expected,
			      struct pci_dev *ep, struct device *provider,
			      const struct rango_cp_rfs_owner *owner,
			      enum rango_crash_pm_policy policy,
			      int (*recheck)(const struct rango_crash_guard *, struct modem_ctl *,
					     struct pci_dev *, struct device *),
			      struct rango_crash_measurement *measurement)
{
	return rango_crash_measure_pidfd_mode(device, expected, ep, provider, owner, policy,
					    recheck, measurement, NULL);
}

int rango_crash_measure_pidfd_capture(struct device *device, struct modem_ctl *expected,
			      struct pci_dev *ep, struct device *provider,
			      const struct rango_cp_rfs_owner *owner,
			      enum rango_crash_pm_policy policy,
			      int (*recheck)(const struct rango_crash_guard *, struct modem_ctl *,
					     struct pci_dev *, struct device *),
			      struct rango_crash_measurement *measurement,
				      struct rango_cp4a_ticket_request *capture)
{
	if (!capture || policy != RANGO_CRASH_PM_ACCOUNTED)
		return -EINVAL;
	return rango_crash_measure_pidfd_mode(device, expected, ep, provider, owner, policy,
					    recheck, measurement, capture);
}
