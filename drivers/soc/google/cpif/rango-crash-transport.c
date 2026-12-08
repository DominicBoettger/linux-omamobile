// SPDX-License-Identifier: GPL-2.0-only
/* Opt-in one-shot Rango crash-stop measurement, without reboot admission. */
#include <linux/capability.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/pcie_google_if.h>
#include <linux/pid_namespace.h>
#include <linux/sched/task.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <uapi/linux/rango-crash-measure.h>

#include "modem_prj.h"
#include "rango-crash-stop.h"

static_assert(RANGO_CRASH_COOKIE_BYTES == RANGO_CRASH_MEASURE_COOKIE);
static_assert(sizeof(struct rango_crash_measure_info) == 32);
static_assert(sizeof(struct rango_crash_measure_io) == 120);
static_assert((int)RANGO_CRASH_IO_STRICT == (int)RANGO_CRASH_PM_STRICT);
static_assert((int)RANGO_CRASH_IO_ACCOUNTED == (int)RANGO_CRASH_PM_ACCOUNTED);

static bool rango_stop_measure_transport;
module_param(rango_stop_measure_transport, bool, 0444);
MODULE_PARM_DESC(rango_stop_measure_transport, "Expose the Rango crash-stop measurement interface");

struct rango_measure_file {
	struct mutex lock;
	struct device *device;
	struct task_struct *opener;
	struct rango_crash_session *session;
	struct rango_crash_measure_info info;
};

static bool rango_measure_authorized(void)
{
	return capable(CAP_SYS_BOOT) && task_active_pid_ns(current) == &init_pid_ns;
}

static int rango_measure_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct rango_measure_file *state;

	if (!rango_measure_authorized() || !(file->f_mode & FMODE_READ) ||
	    !(file->f_mode & FMODE_WRITE))
		return -EPERM;
	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return -ENOMEM;
	/* misc_open holds its registration mutex. Take no device lock here. */
	state->device = get_device(misc->parent);
	get_task_struct(current);
	state->opener = current;
	mutex_init(&state->lock);
	file->private_data = state;
	return 0;
}

static int rango_measure_release(struct inode *inode, struct file *file)
{
	struct rango_measure_file *state = file->private_data;
	int ret;

	/* fput owns the last reference. No active ioctl can use this state. */
	if (state->session) {
		ret = rango_crash_session_abandon(state->session);
		if (ret)
			dev_err(state->device, "Rango measurement close could not disarm: %d\n", ret);
	}
	put_task_struct(state->opener);
	put_device(state->device);
	kfree(state);
	return 0;
}

static int rango_measure_guard(const struct rango_crash_guard *guard, struct modem_ctl *mc,
			       struct pci_dev *ep, struct device *provider)
{
	if (!device_is_registered(provider) || READ_ONCE(mc->s51xx_pdev) != ep ||
	    !READ_ONCE(mc->s5910_dev))
		return -ESTALE;
	return 0;
}

static int rango_measure_info(struct rango_measure_file *state, void __user *user)
{
	struct rango_crash_measure_info request;
	struct device *provider;
	struct pci_dev *ep;
	int ret;

	if (copy_from_user(&request, user, sizeof(request)))
		return -EFAULT;
	if (request.abi != RANGO_CRASH_MEASURE_ABI || request.policy > RANGO_CRASH_PM_ACCOUNTED ||
	    memchr_inv(request.reserved, 0, sizeof(request.reserved)))
		return -EINVAL;
	if (state->session) {
		if (request.policy != state->info.policy)
			return -EBUSY;
	} else {
		ret = google_pcie_rango_get_stop_devices(&ep, &provider);
		if (ret)
			return ret;
		ret = rango_crash_session_open(state->device, ep, provider, request.policy,
					      rango_measure_guard, &state->session, state->info.session);
		pci_dev_put(ep);
		put_device(provider);
		if (ret)
			return ret;
		state->info.abi = RANGO_CRASH_MEASURE_ABI;
		state->info.policy = request.policy;
	}
	return copy_to_user(user, &state->info, sizeof(state->info)) ? -EFAULT : 0;
}

static unsigned int rango_measure_outcome(int ret, const struct rango_crash_session_reply *reply)
{
	if (ret == -EAGAIN && reply->physical_off && reply->ticket.generation)
		return RANGO_CRASH_IO_OFF_PENDING;
	return ret ? RANGO_CRASH_IO_FAILED : RANGO_CRASH_IO_OFF;
}

static int rango_measure_operation(struct rango_measure_file *state, unsigned int command,
				   void __user *user)
{
	struct rango_crash_session_reply reply = {};
	struct rango_crash_measure_io io;
	struct rango_crash_session_key key;
	struct rango_cp_rfs_owner owner;
	unsigned int outcome;
	int ret;

	if (!state->session)
		return -ENXIO;
	if (copy_from_user(&io, user, sizeof(io)))
		return -EFAULT;
	if (io.flags || io.reserved)
		return -EINVAL;
	memcpy(key.session, io.session, sizeof(key.session));
	memcpy(key.request, io.request, sizeof(key.request));

	switch (command) {
	case RANGO_CRASH_MEASURE_ONCE:
		if (io.generation)
			return -EINVAL;
		owner = (struct rango_cp_rfs_owner){
			.pidfd = io.pidfd, .exe_fd = io.executable_fd, .rfs_fd = io.rfs_fd,
		};
		ret = rango_crash_session_measure(state->session, &key, &owner, &reply);
		outcome = rango_measure_outcome(ret, &reply);
		break;
	case RANGO_CRASH_MEASURE_READ_OFF:
		ret = rango_crash_session_read_off(state->session, &key, io.generation, &reply);
		if (ret)
			return ret;
		outcome = RANGO_CRASH_IO_OFF;
		break;
	case RANGO_CRASH_MEASURE_QUERY:
		ret = rango_crash_session_query(state->session, &key, io.generation, &reply);
		if (ret)
			return ret;
		outcome = RANGO_CRASH_IO_RELEASED;
		break;
	case RANGO_CRASH_MEASURE_SIGNAL_RFS:
		ret = rango_crash_session_signal_rfs(state->session, &key, io.generation);
		if (ret)
			return ret;
		reply.ticket.generation = io.generation;
		outcome = RANGO_CRASH_IO_RFS_SIGNALLED;
		break;
	case RANGO_CRASH_MEASURE_FINISH:
		if (io.generation)
			return -EINVAL;
		ret = rango_crash_session_finish(state->session, &key);
		if (ret)
			return ret;
		outcome = RANGO_CRASH_IO_FINISHED;
		break;
	default:
		return -ENOTTY;
	}

	io = (struct rango_crash_measure_io) {
		.generation = reply.ticket.generation,
		.deadline_ns = reply.ticket.deadline_boottime_ns,
		.begun_ns = reply.begun_ns,
		.held_ns = reply.held_ns,
		.off_ns = reply.off_ns,
		.closed_ns = reply.closed_ns,
		.released_ns = reply.released_ns,
		.rfs_fd = reply.rfs_fd,
		.stage = reply.stop.step,
		.outcome = outcome,
		.rc = ret,
		.flags = reply.physical_off ? RANGO_CRASH_IO_PHYSICAL_OFF : 0,
	};
	memcpy(io.session, key.session, sizeof(io.session));
	memcpy(io.request, key.request, sizeof(io.request));
	return copy_to_user(user, &io, sizeof(io)) ? -EFAULT : 0;
}

static long rango_measure_ioctl(struct file *file, unsigned int command, unsigned long arg)
{
	struct rango_measure_file *state = file->private_data;
	void __user *user = (void __user *)arg;
	int ret;

	if (!rango_measure_authorized() || current != state->opener)
		return -EPERM;
	if (!mutex_trylock(&state->lock))
		return -EAGAIN;
	switch (command) {
	case RANGO_CRASH_MEASURE_INFO:
		ret = rango_measure_info(state, user);
		break;
	case RANGO_CRASH_MEASURE_ONCE:
	case RANGO_CRASH_MEASURE_READ_OFF:
	case RANGO_CRASH_MEASURE_QUERY:
	case RANGO_CRASH_MEASURE_SIGNAL_RFS:
	case RANGO_CRASH_MEASURE_FINISH:
		ret = rango_measure_operation(state, command, user);
		break;
	default:
		ret = -ENOTTY;
	}
	mutex_unlock(&state->lock);
	return ret;
}

static const struct file_operations rango_measure_fops = {
	.owner = THIS_MODULE,
	.open = rango_measure_open,
	.release = rango_measure_release,
	.unlocked_ioctl = rango_measure_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void rango_measure_unregister(void *data)
{
	misc_deregister(data);
}

void rango_crash_transport_expose(struct modem_ctl *mc)
{
	struct miscdevice *misc;
	int ret;

	if (!rango_stop_measure_transport || !mc->user_gate.enabled || !mc->rx_gate.enabled ||
	    mc->variant != MODEM_SEC_5400)
		return;
	misc = devm_kzalloc(mc->dev, sizeof(*misc), GFP_KERNEL);
	if (!misc)
		return;
	*misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "rango-crash-measure",
		.fops = &rango_measure_fops,
		.parent = mc->dev,
		.mode = 0600,
	};
	ret = misc_register(misc);
	if (!ret)
		ret = devm_add_action_or_reset(mc->dev, rango_measure_unregister, misc);
	if (ret)
		dev_warn(mc->dev, "failed to expose Rango crash measurement: %d\n", ret);
}
