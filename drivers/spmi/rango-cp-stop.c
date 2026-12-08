// SPDX-License-Identifier: GPL-2.0-only
/* Rango CP stop generation and one-shot RSBM admission. */

#include <linux/capability.h>
#include <linux/device.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/mmap_lock.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/pid.h>
#include <linux/pid_namespace.h>
#include <linux/random.h>
#include <linux/rango-cp-stop.h>
#include <linux/rango-fd-watch.h>
#include <linux/rango-reboot.h>
#include <linux/sched.h>
#include <linux/sched/mm.h>
#include <linux/sched/signal.h>
#include <linux/sched/task.h>
#include <linux/spinlock.h>
#include <linux/suspend.h>
#include <linux/uaccess.h>
#include <uapi/linux/pidfd.h>

#define STOP_NS (15ULL * NSEC_PER_SEC)
#define SEAL_NS (90ULL * NSEC_PER_SEC)
#define ARM_NS  (5ULL * NSEC_PER_SEC)

static DEFINE_SPINLOCK(stop_lock);
static struct rango_cp_stop_status stop = { .abi = RANGO_CP_STOP_ABI };
/* One attempt per boot. These references survive failure and commit. */
static struct device *stop_device;
static struct task_struct *armed_task;
static struct task_struct *measure_task;
static bool measure_only;
static int (*stop_revalidate)(struct device *device, u64 generation, u64 deadline_boottime_ns);
static bool system_sleep;
static bool watchdog_barked;
static bool stop_interface_ready;
static unsigned int probes_in_flight;
static unsigned int sysfs_changes_in_flight;
static unsigned int teardowns_in_flight;
static unsigned int pcie_events_in_flight;
static unsigned int topology_changes_in_flight;
static bool topology_change_uncertain;
static bool pcie_event_count_lost;
static bool pcie_events_held;
static bool teardown_count_lost;
static bool teardown_before_confirm;
static bool reboot_confirmed;
static u64 shutdown_generation;
static struct device *shutdown_pci_root, *shutdown_pci_endpoint;
static const struct device_driver *shutdown_root_driver, *shutdown_endpoint_driver;

static bool stop_active(void)
{
	return stop.phase >= RANGO_CP_STOPPING && stop.phase <= RANGO_CP_ARMED;
}

static void stop_fail(int error)
{
	stop.phase = RANGO_CP_FAILED;
	stop.error = error;
}

static void stop_expire(u64 now)
{
	if (stop_active() && now >= stop.expires_boottime_ns)
		stop_fail(-ETIMEDOUT);
}

static bool rango_modem_node(const struct device_node *node)
{
	u32 domain;

	return of_device_is_compatible(node, "samsung,exynos-cp") ||
	       (of_device_is_compatible(node, "google,lga-pcie") &&
		(of_property_read_u32(node, "linux,pci-domain", &domain) || !(u16)domain));
}

static bool rango_modem_probe_tree(const struct device *device)
{
	const struct device *ancestor;

	/* Root ports and endpoints may have no OF node of their own. */
	for (ancestor = device; ancestor; ancestor = ancestor->parent)
		if (rango_modem_node(ancestor->of_node))
			return true;
	return false;
}

bool rango_cp_modem_supplier_target(const struct device *device)
{
	if (rango_modem_node(device->of_node))
		return true;
#if IS_ENABLED(CONFIG_PCI)
	if (dev_is_pci(device))
		return !pci_domain_nr(to_pci_dev(device)->bus);
	/* A port service has neither a PCI device nor a dedicated OF node. */
	if (device->bus && !strcmp(device->bus->name, "pci_express"))
		return true;
#endif
	return false;
}

bool rango_cp_modem_device(const struct device *device)
{
	return (of_machine_is_compatible("google,lga-rango") ||
		READ_ONCE(stop_interface_ready)) &&
	       rango_modem_probe_tree(device);
}

int rango_modem_probe_begin(struct device *device, bool matched, bool *tracked)
{
	unsigned long flags;
	int ret = 0;

	*tracked = false;
	if (!rango_cp_modem_device(device))
		return 0;

	spin_lock_irqsave(&stop_lock, flags);
	if (matched && stop.phase == RANGO_CP_UNTOUCHED)
		stop.phase = RANGO_CP_PROBED;
	if (stop.phase <= RANGO_CP_PROBED) {
		probes_in_flight++;
		*tracked = true;
	} else {
		if (stop_active())
			stop_fail(-ESTALE);
		ret = -EBUSY;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

void rango_modem_probe_end(bool tracked)
{
	unsigned long flags;

	if (!tracked)
		return;

	spin_lock_irqsave(&stop_lock, flags);
	if (!WARN_ON_ONCE(!probes_in_flight))
		probes_in_flight--;
	spin_unlock_irqrestore(&stop_lock, flags);
}

/*
 * These sysfs producers can return an error before they acquire any
 * driver or runtime PM lock. The counter covers the full operation.
 */
int rango_cp_user_change_begin(const struct device *device, bool *tracked)
{
	unsigned long flags;
	int ret = 0;

	*tracked = false;
	if ((device && !rango_modem_probe_tree(device)) ||
	    !of_machine_is_compatible("google,lga-rango"))
		return 0;

	spin_lock_irqsave(&stop_lock, flags);
	if (stop.phase > RANGO_CP_PROBED || sysfs_changes_in_flight == UINT_MAX) {
		ret = -EBUSY;
	} else {
		sysfs_changes_in_flight++;
		*tracked = true;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

void rango_cp_user_change_end(bool tracked)
{
	unsigned long flags;

	if (!tracked)
		return;

	spin_lock_irqsave(&stop_lock, flags);
	if (!WARN_ON_ONCE(!sysfs_changes_in_flight))
		sysfs_changes_in_flight--;
	spin_unlock_irqrestore(&stop_lock, flags);
}

/*
 * Void removal APIs must still perform their requested teardown. Revoke a
 * pending resident admission before the operation starts, and exclude new
 * admissions until the entire removal has unwound.
 */
static bool rango_cp_teardown_track(const struct device *device, bool modem_bus)
{
	unsigned long flags;
	bool affected, tracked = false;

	if (!of_machine_is_compatible("google,lga-rango") && !READ_ONCE(stop_interface_ready))
		return false;
	affected = modem_bus || rango_cp_modem_supplier_target(device) ||
		   rango_cp_has_linked_modem_consumer(device);

	spin_lock_irqsave(&stop_lock, flags);
	if (affected && (stop_active() || stop.phase == RANGO_CP_MEASURED))
		stop_fail(-ESTALE);
	else if (affected && stop.phase == RANGO_CP_COMMITTED && !reboot_confirmed)
		teardown_before_confirm = true;
	if (WARN_ON_ONCE(teardowns_in_flight == UINT_MAX))
		teardown_count_lost = true;
	else {
		teardowns_in_flight++;
		tracked = true;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return tracked;
}

bool rango_cp_teardown_begin(const struct device *device)
{
	return rango_cp_teardown_track(device, false);
}

bool rango_cp_teardown_begin_pci_bus(struct pci_bus *bus)
{
#if IS_ENABLED(CONFIG_PCI)
	return rango_cp_teardown_track(&bus->dev, !pci_domain_nr(bus));
#else
	return false;
#endif
}

void rango_cp_teardown_end(bool tracked)
{
	unsigned long flags;

	if (!tracked)
		return;

	spin_lock_irqsave(&stop_lock, flags);
	if (WARN_ON_ONCE(!teardowns_in_flight))
		teardown_count_lost = true;
	else
		teardowns_in_flight--;
	spin_unlock_irqrestore(&stop_lock, flags);
}

/*
 * Recovery and native PME work can change PCI state without going through
 * CPIF, userspace or the runtime-resume gate. Serialize the entire callback
 * with the producer cutoff. Once claimed, it is one-way for a crash stop.
 */
int rango_cp_pcie_event_begin(const struct device *device, bool *tracked)
{
	unsigned long flags;
	int ret = 0;

	*tracked = false;
	if (!rango_cp_modem_device(device))
		return 0;

	spin_lock_irqsave(&stop_lock, flags);
	if (pcie_events_held) {
		ret = -ESHUTDOWN;
	} else if (WARN_ON_ONCE(pcie_events_in_flight == UINT_MAX)) {
		pcie_event_count_lost = true;
		ret = -EOVERFLOW;
	} else {
		/* Recovery owns a new hardware state before the cutoff. */
		if (stop.phase == RANGO_CP_STOPPING && stop.origin == RANGO_CP_STOP_CRASH_EXIT)
			stop_fail(-ESTALE);
		pcie_events_in_flight++;
		*tracked = true;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

void rango_cp_pcie_event_end(bool tracked)
{
	unsigned long flags;

	if (!tracked)
		return;

	spin_lock_irqsave(&stop_lock, flags);
	if (WARN_ON_ONCE(!pcie_events_in_flight))
		pcie_event_count_lost = true;
	else
		pcie_events_in_flight--;
	spin_unlock_irqrestore(&stop_lock, flags);
}

/*
 * A live OF write or driver-core reparent can change the topology without
 * passing through teardown. Include the supplier graph by accounting for
 * these operations through their final notification or unwind on Rango.
 */
int rango_cp_topology_change_begin(bool *tracked)
{
	bool board = of_machine_is_compatible("google,lga-rango");
	unsigned long flags;
	int ret = 0;

	*tracked = false;
	spin_lock_irqsave(&stop_lock, flags);
	/* Keep tracking even across a write to the root compatible property. */
	if (!board && !stop_interface_ready)
		goto out;
	stop_expire(ktime_get_boottime_ns());
	if (stop_active() || stop.phase == RANGO_CP_COMMITTED || pcie_events_held ||
	    topology_changes_in_flight == UINT_MAX) {
		ret = -EBUSY;
	} else {
		topology_changes_in_flight++;
		*tracked = true;
	}
out:
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

void rango_cp_topology_change_end(bool tracked, bool uncertain)
{
	unsigned long flags;

	if (!tracked)
		return;

	spin_lock_irqsave(&stop_lock, flags);
	if (WARN_ON_ONCE(!topology_changes_in_flight))
		topology_change_uncertain = true;
	else
		topology_changes_in_flight--;
	topology_change_uncertain |= uncertain;
	spin_unlock_irqrestore(&stop_lock, flags);
}

static int rango_cp_stop_begin_common(struct device *device, struct module *module,
				       enum rango_cp_stop_origin origin, bool measurement,
				       struct rango_cp_stop_ticket *ticket)
{
	u64 cookie = get_random_u64() ?: 1;
	unsigned long flags;
	int ret = -EBUSY;

	if (!device || !module || !ticket ||
	    !of_machine_is_compatible("google,lga-rango") ||
	    !of_device_is_compatible(device->of_node, "samsung,exynos-cp") ||
	    (origin != RANGO_CP_STOP_ONLINE && origin != RANGO_CP_STOP_CRASH_EXIT))
		return -EINVAL;

	spin_lock_irqsave(&stop_lock, flags);
	if (watchdog_barked) {
		ret = -EHOSTDOWN;
	} else if (stop_interface_ready && stop.phase == RANGO_CP_PROBED && !probes_in_flight &&
		   !sysfs_changes_in_flight && !topology_changes_in_flight && !topology_change_uncertain &&
		   !teardowns_in_flight && !teardown_count_lost &&
		   (origin != RANGO_CP_STOP_CRASH_EXIT ||
		    (!pcie_events_in_flight && !pcie_event_count_lost)) &&
		   !system_sleep && try_module_get(module)) {
		stop_device = get_device(device);
		measure_only = measurement;
		measure_task = measurement ? current : NULL;
		stop.generation = cookie;
		stop.origin = origin;
		stop.begun_boottime_ns = ktime_get_boottime_ns();
		stop.expires_boottime_ns = stop.begun_boottime_ns + STOP_NS;
		stop.phase = RANGO_CP_STOPPING;
		ticket->generation = cookie;
		ticket->deadline_boottime_ns = stop.expires_boottime_ns;
		ret = 0;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

int rango_cp_stop_begin(struct device *device, struct module *module,
			enum rango_cp_stop_origin origin, struct rango_cp_stop_ticket *ticket)
{
	return rango_cp_stop_begin_common(device, module, origin, false, ticket);
}
EXPORT_SYMBOL_GPL(rango_cp_stop_begin);

static bool rango_cp_measure_ticket_matches(struct device *device,
					    const struct rango_cp_stop_ticket *ticket)
{
	lockdep_assert_held(&stop_lock);
	return measure_only && device == stop_device && ticket->generation &&
	       ticket->generation == stop.generation &&
	       ticket->deadline_boottime_ns == stop.expires_boottime_ns;
}

static int rango_cp_measure_status(struct device *device, const struct rango_cp_stop_ticket *ticket)
{
	lockdep_assert_held(&stop_lock);
	stop_expire(ktime_get_boottime_ns());
	if (!rango_cp_measure_ticket_matches(device, ticket))
		return -ESTALE;
	if (measure_task != current)
		return -EPERM;
	if (stop.phase != RANGO_CP_STOPPING)
		return stop.error ?: -ESTALE;
	return 0;
}

int rango_cp_stop_check_measurement(struct device *device,
				    const struct rango_cp_stop_ticket *ticket)
{
	unsigned long flags;
	int ret;

	if (!device || !ticket)
		return -EINVAL;
	device_lock_assert(device);
	spin_lock_irqsave(&stop_lock, flags);
	ret = rango_cp_measure_status(device, ticket);
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_check_measurement);

int rango_cp_stop_read_measured(struct device *device, const struct rango_cp_stop_ticket *ticket,
			       struct rango_cp_stop_status *status)
{
	unsigned long flags;
	int ret = -ESTALE;

	if (!device || !ticket || !status)
		return -EINVAL;
	*status = (struct rango_cp_stop_status) {};
	device_lock_assert(device);
	spin_lock_irqsave(&stop_lock, flags);
	if (rango_cp_measure_ticket_matches(device, ticket)) {
		if (stop.phase != RANGO_CP_MEASURED || teardown_count_lost)
			ret = stop.error ?: -ESTALE;
		else if (ktime_get_boottime_ns() >= stop.expires_boottime_ns)
			ret = -ETIMEDOUT;
		else {
			*status = stop;
			ret = 0;
		}
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_read_measured);

int rango_cp_stop_forget_measured(struct device *device, const struct rango_cp_stop_ticket *ticket)
{
	unsigned long flags;
	int ret = -ESTALE;

	if (!device || !ticket)
		return -EINVAL;
	/* Close may revoke the ticket while a device teardown holds device_lock. */
	spin_lock_irqsave(&stop_lock, flags);
	if (rango_cp_measure_ticket_matches(device, ticket) &&
	    (stop.phase == RANGO_CP_MEASURED || stop.phase == RANGO_CP_FAILED)) {
		if (stop.phase == RANGO_CP_MEASURED)
			stop_fail(-ESTALE);
		ret = 0;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	if (!ret)
		rango_fd_watch_disarm_generation(ticket->generation);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_forget_measured);

int rango_cp_stop_signal_rfs(struct device *device, const struct rango_cp_stop_ticket *ticket,
			     struct task_struct *task, unsigned int fd,
			     int (*check)(struct device *, struct task_struct *, unsigned int, u64))
{
	struct rango_cp_stop_status status;
	int ret;

	if (!task || !check || task == current)
		return -EINVAL;
	if (!capable(CAP_SYS_BOOT) || task_active_pid_ns(current) != &init_pid_ns)
		return -EPERM;
	ret = rango_cp_stop_read_measured(device, ticket, &status);
	if (ret)
		return ret;
	if (!mutex_trylock(&task->signal->cred_guard_mutex))
		return -EAGAIN;
	/* A committed exec sets owner_changed before dropping cred_guard_mutex. */
	ret = check(device, task, fd, ticket->generation);
	if (!ret)
		ret = rango_cp_stop_read_measured(device, ticket, &status);
	if (!ret) {
		if (READ_ONCE(task->flags) & PF_EXITING)
			ret = -ESRCH;
		else
			ret = group_send_sig_info(SIGTERM, SEND_SIG_NOINFO, task, PIDTYPE_TGID);
	}
	mutex_unlock(&task->signal->cred_guard_mutex);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_signal_rfs);

int rango_cp_stop_claim_rfs(struct device *device, const struct rango_cp_stop_ticket *ticket,
			    const struct rango_cp_rfs_owner *owner,
			    int (*claim)(struct device *device, struct task_struct *task,
					 unsigned int rfs_fd, u64 generation),
			    struct task_struct **held_task)
{
	struct task_struct *task;
	struct file *actual, *expected;
	struct mm_struct *mm;
	unsigned int flags;
	struct fd exe;
	int ret;

	if (!held_task)
		return -EINVAL;
	*held_task = NULL;
	if (!owner || owner->pidfd < 0 || !claim)
		return -EINVAL;
	if (!capable(CAP_SYS_BOOT) || task_active_pid_ns(current) != &init_pid_ns)
		return -EPERM;
	ret = rango_cp_stop_check_measurement(device, ticket);
	if (ret)
		return ret;

	exe = fdget(owner->exe_fd);
	if (fd_empty(exe))
		return -EBADF;
	expected = fd_file(exe);
	if (!S_ISREG(file_inode(expected)->i_mode) ||
	    !(expected->f_mode & FMODE_READ) || (expected->f_mode & FMODE_WRITE)) {
		ret = -EINVAL;
		goto put_exe;
	}

	task = pidfd_get_task(owner->pidfd, &flags);
	if (IS_ERR(task)) {
		ret = PTR_ERR(task);
		goto put_exe;
	}
	/* rfsd runs inside the modem profile's private PID namespace. */
	if (task == current || (flags & PIDFD_THREAD)) {
		ret = -EINVAL;
		goto put_task;
	}
	ret = -EAGAIN;
	if (!mutex_trylock(&task->signal->cred_guard_mutex))
		goto put_task;

	/* Exec changes the watched slot before taking exec_update_lock. */
	mm = get_task_mm(task);
	if (!mm) {
		ret = -ESRCH;
		goto unlock_exec;
	}
	/* Also serialize PR_SET_MM_EXE_FILE, which uses mmap_write_lock. */
	if (!mmap_read_trylock(mm))
		goto put_mm;
	actual = get_mm_exe_file(mm);
	if (!actual || (READ_ONCE(task->flags) & PF_EXITING) ||
	    !path_equal(&actual->f_path, &expected->f_path)) {
		ret = -ESTALE;
	} else {
		ret = rango_cp_stop_check_measurement(device, ticket);
		if (!ret)
			ret = claim(device, task, owner->rfs_fd, ticket->generation);
	}
	mmap_read_unlock(mm);
	if (actual)
		fput(actual);
put_mm:
	mmput_async(mm);
unlock_exec:
	mutex_unlock(&task->signal->cred_guard_mutex);
put_task:
	if (ret)
		put_task_struct(task);
	else
		*held_task = task;
put_exe:
	fdput(exe);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_claim_rfs);

int rango_cp_stop_run_measurement(struct device *device, struct module *module,
				  const struct rango_cp_measure_ops *ops, void *data,
				  struct rango_cp_stop_ticket *ticket)
{
	unsigned long flags;
	int ret, status;

	if (!ticket)
		return -EINVAL;
	*ticket = (struct rango_cp_stop_ticket) {};
	if (!device || !module || !ops || !ops->run || !ops->abort)
		return -EINVAL;
	if (!device_trylock(device))
		return -EAGAIN;
	if (!device_is_registered(device) || !device_is_bound(device) ||
	    device->driver->owner != module || strcmp(device->driver->name, "cp_interface")) {
		ret = -ENODEV;
		goto unlock_device;
	}

	ret = rango_cp_stop_begin_common(device, module, RANGO_CP_STOP_CRASH_EXIT, true, ticket);
	if (ret)
		goto unlock_device;

	ret = ops->run(device, ticket, data);
	spin_lock_irqsave(&stop_lock, flags);
	status = rango_cp_measure_status(device, ticket);
	if (status)
		ret = status;
	else if (ret || !pcie_events_held)
		ret = ret < 0 ? ret : -ENODATA;
	if (ret) {
		if (stop.phase == RANGO_CP_STOPPING)
			stop_fail(ret);
	} else {
		stop.phase = RANGO_CP_MEASURED;
	}
	measure_task = NULL;
	spin_unlock_irqrestore(&stop_lock, flags);

	if (ret)
		ops->abort(device, ticket, data);
unlock_device:
	device_unlock(device);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_run_measurement);

int rango_cp_stop_hold_pcie_events(struct device *device, u64 generation)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&stop_lock, flags);
	stop_expire(ktime_get_boottime_ns());
	if (!device || !generation || device != stop_device || generation != stop.generation ||
	    stop.phase != RANGO_CP_STOPPING || stop.origin != RANGO_CP_STOP_CRASH_EXIT) {
		ret = -ESTALE;
	} else if (measure_only && measure_task != current) {
		ret = -EPERM;
	} else if (pcie_events_in_flight || pcie_event_count_lost) {
		ret = -EBUSY;
	} else {
		pcie_events_held = true;
		ret = 0;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_hold_pcie_events);

int rango_cp_stop_pin_pci_shutdown(struct device *device, u64 generation,
				   struct pci_dev *root, struct pci_dev *endpoint)
{
#if IS_ENABLED(CONFIG_PCI)
	const struct device_driver *root_driver, *endpoint_driver;
	unsigned long flags;
	int ret = -ESTALE;

	if (!device || !generation || !root || !endpoint || !root->bus || !endpoint->bus)
		return -EINVAL;
	if (root == endpoint || root->bus->parent || pci_domain_nr(root->bus) != 0 ||
	    !pci_is_pcie(root) || pci_pcie_type(root) != PCI_EXP_TYPE_ROOT_PORT ||
	    endpoint->vendor != PCI_VENDOR_ID_SAMSUNG || root->devfn || endpoint->devfn ||
	    root->subordinate != endpoint->bus || endpoint->bus->parent != root->bus ||
	    endpoint->bus->self != root ||
	    !rango_cp_modem_device(&root->dev) || !rango_cp_modem_device(&endpoint->dev))
		return -EINVAL;

	/* Caller holds the established binding fence through reboot. */
	root_driver = READ_ONCE(root->dev.driver);
	endpoint_driver = READ_ONCE(endpoint->dev.driver);
	if (!root_driver || strcmp(root_driver->name, "pcieport") ||
	    !endpoint_driver || strcmp(endpoint_driver->name, "s51xx") ||
	    !device_is_registered(&root->dev) || !device_is_registered(&endpoint->dev) ||
	    !rango_rpm_shutdown_sealed(&root->dev) || !rango_rpm_shutdown_sealed(&endpoint->dev))
		return -ESTALE;

	spin_lock_irqsave(&stop_lock, flags);
	stop_expire(ktime_get_boottime_ns());
	if (device == stop_device && generation == stop.generation &&
	    stop.phase == RANGO_CP_STOPPING && stop.origin == RANGO_CP_STOP_CRASH_EXIT) {
		if (measure_only) {
			ret = -EOPNOTSUPP;
		} else if (shutdown_pci_root) {
			ret = -EALREADY;
		} else {
			shutdown_pci_root = get_device(&root->dev);
			shutdown_pci_endpoint = get_device(&endpoint->dev);
			shutdown_root_driver = root_driver;
			shutdown_endpoint_driver = endpoint_driver;
			ret = 0;
		}
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}
EXPORT_SYMBOL_GPL(rango_cp_stop_pin_pci_shutdown);

int rango_cp_stop_publish(struct device *device, u64 generation, u32 proven,
			  int (*revalidate)(struct device *device, u64 generation,
					    u64 deadline_boottime_ns))
{
	u32 required = RANGO_CP_PROVEN_GPIO | RANGO_CP_PROVEN_PRODUCERS |
		       RANGO_CP_PROVEN_PCIE | RANGO_CP_PROVEN_DMA | RANGO_CP_PROVEN_RFS_RELEASE |
		       RANGO_CP_PROVEN_BINDING_FENCE;
	unsigned long flags;
	u64 now;
	int ret = -ESTALE;

	spin_lock_irqsave(&stop_lock, flags);
	now = ktime_get_boottime_ns();
	stop_expire(now);
	if (stop_device != device || stop.generation != generation)
		goto unlock;
	if (measure_only) {
		ret = -EOPNOTSUPP;
		goto unlock;
	}
	if (stop.phase != RANGO_CP_STOPPING) {
		ret = stop.error ?: -ESTALE;
		goto unlock;
	}
	required |= stop.origin == RANGO_CP_STOP_ONLINE ? RANGO_CP_PROVEN_ONLINE_RFS :
							 RANGO_CP_PROVEN_CRASH_RFS;
	if (proven != required || !revalidate ||
	    (stop.origin == RANGO_CP_STOP_CRASH_EXIT && (!pcie_events_held || !shutdown_pci_root))) {
		ret = -ENODATA;
		stop_fail(ret);
		goto unlock;
	}
	stop_revalidate = revalidate;
	stop.sealed_boottime_ns = now;
	stop.expires_boottime_ns = now + SEAL_NS;
	stop.phase = RANGO_CP_SEALED;
	ret = 0;
unlock:
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_publish);

int rango_cp_stop_invalidate(struct device *device, u64 generation, int error)
{
	unsigned long flags;
	int ret = -ESTALE;

	spin_lock_irqsave(&stop_lock, flags);
	if (device && device == stop_device && generation == stop.generation) {
		if (stop.phase == RANGO_CP_COMMITTED) {
			ret = -EBUSY;
		} else {
			if (stop_active() || stop.phase == RANGO_CP_MEASURED)
				stop_fail(error < 0 ? error : -ESTALE);
			ret = 0;
		}
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_invalidate);

void rango_cp_stop_watchdog_bark(void)
{
	unsigned long flags;

	if (!of_machine_is_compatible("google,lga-rango"))
		return;
	spin_lock_irqsave(&stop_lock, flags);
	watchdog_barked = true;
	if (stop_active() || stop.phase == RANGO_CP_MEASURED)
		stop_fail(-EHOSTDOWN);
	else if (stop.phase <= RANGO_CP_PROBED)
		stop.error = -EHOSTDOWN;
	spin_unlock_irqrestore(&stop_lock, flags);
}
EXPORT_SYMBOL_GPL(rango_cp_stop_watchdog_bark);

static void stop_get(struct rango_cp_stop_status *status)
{
	unsigned long flags;

	spin_lock_irqsave(&stop_lock, flags);
	stop_expire(ktime_get_boottime_ns());
	*status = stop;
	spin_unlock_irqrestore(&stop_lock, flags);
}

static int stop_arm(u64 generation)
{
	unsigned long flags;
	u64 now;
	int ret = -ESTALE;

	spin_lock_irqsave(&stop_lock, flags);
	now = ktime_get_boottime_ns();
	stop_expire(now);
	if (!generation || generation != stop.generation)
		goto unlock;
	if (measure_only) {
		ret = -EOPNOTSUPP;
		goto unlock;
	}
	if (stop.phase != RANGO_CP_SEALED) {
		ret = stop.error ?: -EBUSY;
		goto unlock;
	}
	armed_task = get_task_struct(current);
	stop.expires_boottime_ns = min(stop.expires_boottime_ns, now + ARM_NS);
	stop.phase = RANGO_CP_ARMED;
	ret = 0;
unlock:
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

int rango_cp_stop_reboot_begin(bool has_client, u64 *committed_generation)
{
	int (*revalidate)(struct device *device, u64 generation, u64 deadline_boottime_ns);
	struct device *device;
	unsigned long flags;
	u64 generation, deadline;
	int ret = -EBUSY;

	*committed_generation = 0;
	spin_lock_irqsave(&stop_lock, flags);
	stop_expire(ktime_get_boottime_ns());
	if (watchdog_barked) {
		ret = -EHOSTDOWN;
		goto unlock;
	}
	if (system_sleep || probes_in_flight || sysfs_changes_in_flight ||
	    topology_changes_in_flight || topology_change_uncertain ||
	    teardowns_in_flight || teardown_count_lost)
		goto unlock;
	if (stop.phase == RANGO_CP_UNTOUCHED) {
		if (!has_client) {
			ret = -ENODEV;
		} else {
			stop.phase = RANGO_CP_COMMITTED;
			ret = 0;
		}
		goto unlock;
	}
	if (stop.phase != RANGO_CP_ARMED || armed_task != current)
		goto unlock;

	device = stop_device;
	generation = stop.generation;
	deadline = stop.expires_boottime_ns;
	revalidate = stop_revalidate;
	spin_unlock_irqrestore(&stop_lock, flags);
	/* Publisher pins its device/module and keeps producers closed here. */
	ret = has_client ? revalidate(device, generation, deadline) : -ENODEV;
	spin_lock_irqsave(&stop_lock, flags);
	stop_expire(ktime_get_boottime_ns());
	if (stop.phase != RANGO_CP_ARMED || stop.generation != generation) {
		ret = stop.error ?: -ESTALE;
	} else if (ret) {
		ret = ret < 0 ? ret : -EIO;
		stop_fail(ret);
	} else if (teardowns_in_flight || teardown_count_lost) {
		ret = -EBUSY;
	} else {
		stop.phase = RANGO_CP_COMMITTED;
		*committed_generation = generation;
	}
unlock:
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

/*
 * The first commit consumes the ticket before SPMI. A direct teardown
 * which raced or even completed during SPMI still vetoes dispatch after
 * readback, while the PMIC reason can be restored.
 */
int rango_cp_stop_reboot_confirm(u64 generation)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&stop_lock, flags);
	if (reboot_confirmed) {
		ret = -EALREADY;
	} else if (stop.phase != RANGO_CP_COMMITTED || stop.generation != generation ||
		   (generation && armed_task != current)) {
		ret = -ESTALE;
	} else if (watchdog_barked) {
		ret = -EHOSTDOWN;
	} else if (teardown_before_confirm || teardown_count_lost) {
		ret = -ESTALE;
	} else if (generation && ktime_get_boottime_ns() >= stop.expires_boottime_ns) {
		ret = -ETIMEDOUT;
	} else {
		reboot_confirmed = true;
		ret = 0;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

/*
 * Only the RESTART2 syscall calls enter, after verified RSBM readback.
 * Limit the permission to the synchronous kernel_restart() invocation.
 */
void rango_cp_stop_shutdown_enter(u64 generation)
{
	unsigned long flags;

	lockdep_assert_held(&system_transition_mutex);
	if (!generation)
		return;

	spin_lock_irqsave(&stop_lock, flags);
	if (reboot_confirmed && stop.phase == RANGO_CP_COMMITTED && stop.origin == RANGO_CP_STOP_CRASH_EXIT &&
	    stop_device && stop.generation == generation && armed_task == current)
		shutdown_generation = generation;
	spin_unlock_irqrestore(&stop_lock, flags);
}

void rango_cp_stop_shutdown_leave(u64 generation)
{
	unsigned long flags;

	lockdep_assert_held(&system_transition_mutex);
	if (!generation)
		return;

	spin_lock_irqsave(&stop_lock, flags);
	if (shutdown_generation == generation && armed_task == current)
		shutdown_generation = 0;
	spin_unlock_irqrestore(&stop_lock, flags);
}

u64 rango_cp_stop_shutdown_generation(const struct device *device)
{
	unsigned long flags;
	u64 generation = 0;

	spin_lock_irqsave(&stop_lock, flags);
	if (device && device == stop_device && stop.phase == RANGO_CP_COMMITTED &&
	    shutdown_generation == stop.generation && armed_task == current)
		generation = shutdown_generation;
	spin_unlock_irqrestore(&stop_lock, flags);
	return generation;
}
EXPORT_SYMBOL_GPL(rango_cp_stop_shutdown_generation);

bool rango_cp_stop_skip_pci_shutdown(struct device *device)
{
	const struct device_driver *driver = NULL;
	unsigned long flags;

	if (!device)
		return false;

	/* Called with device_lock already held by device_shutdown(). */
	spin_lock_irqsave(&stop_lock, flags);
	if (shutdown_generation && shutdown_generation == stop.generation &&
	    stop.phase == RANGO_CP_COMMITTED && stop.origin == RANGO_CP_STOP_CRASH_EXIT &&
	    armed_task == current) {
		if (device == shutdown_pci_root)
			driver = shutdown_root_driver;
		else if (device == shutdown_pci_endpoint)
			driver = shutdown_endpoint_driver;
	}
	spin_unlock_irqrestore(&stop_lock, flags);

	return driver && READ_ONCE(device->driver) == driver && rango_rpm_shutdown_sealed(device);
}

static int stop_pm_notify(struct notifier_block *nb, unsigned long mode, void *data)
{
	unsigned long flags;
	int ret = NOTIFY_OK;

	spin_lock_irqsave(&stop_lock, flags);
	switch (mode) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		if (stop_active())
			stop_fail(-ESTALE);
		if (stop.phase == RANGO_CP_FAILED || stop.phase == RANGO_CP_COMMITTED ||
		    stop.phase == RANGO_CP_MEASURED)
			ret = NOTIFY_BAD;
		else
			system_sleep = true;
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		system_sleep = false;
		break;
	}
	spin_unlock_irqrestore(&stop_lock, flags);
	return ret;
}

static long stop_ioctl(struct file *file, unsigned int command, unsigned long arg)
{
	void __user *user = (void __user *)arg;
	struct rango_cp_stop_status status;
	u64 generation;

	if (!capable(CAP_SYS_BOOT) || task_active_pid_ns(current) != &init_pid_ns)
		return -EPERM;
	switch (command) {
	case RANGO_CP_STOP_GET:
		stop_get(&status);
		return copy_to_user(user, &status, sizeof(status)) ? -EFAULT : 0;
	case RANGO_CP_STOP_ARM:
		if (copy_from_user(&generation, user, sizeof(generation)))
			return -EFAULT;
		return stop_arm(generation);
	default:
		return -ENOTTY;
	}
}

static const struct file_operations stop_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = stop_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static struct miscdevice stop_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "rango-cp-stop",
	.fops = &stop_fops,
	.mode = 0600,
};

static struct notifier_block stop_pm_nb = { .notifier_call = stop_pm_notify };

static int __init stop_init(void)
{
	unsigned long flags;
	int ret;

	if (!of_machine_is_compatible("google,lga-rango"))
		return 0;
	ret = register_pm_notifier(&stop_pm_nb);
	if (ret)
		return ret;
	ret = misc_register(&stop_misc);
	if (ret)
		unregister_pm_notifier(&stop_pm_nb);
	else {
		spin_lock_irqsave(&stop_lock, flags);
		stop_interface_ready = true;
		spin_unlock_irqrestore(&stop_lock, flags);
	}
	return ret;
}
device_initcall(stop_init);
