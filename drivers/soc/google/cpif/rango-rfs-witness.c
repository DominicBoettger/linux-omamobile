// SPDX-License-Identifier: GPL-2.0-only

#include <linux/fdtable.h>
#include <linux/fs.h>
#include <linux/ktime.h>
#include <linux/rango-fd-watch.h>
#include <linux/sched/task.h>

#include "modem_prj.h"
#include "rango-rfs-witness.h"

enum rango_rfs_check {
	RANGO_RFS_CLAIM,
	RANGO_RFS_CHECK,
	RANGO_RFS_RECORD_OFF,
	RANGO_RFS_CHECK_OFF,
};

static bool rango_is_rfs0(struct io_device *iod)
{
	/* d120 Rango's exact SIT RFS channel is an IPC character device. */
	return iod && iod->io_typ == IODEV_IPC && iod->ch == EXYNOS_CH_ID_RFS_0 &&
	       !strcmp(iod->name, "umts_rfs0");
}

static bool rango_rfs_file_matches(struct modem_ctl *mc, struct file *file)
{
	struct io_device *iod;

	if (!file || file->f_op != get_ipc_io_fops())
		return false;
	iod = file->private_data;
	return rango_is_rfs0(iod) && iod->mc == mc && atomic_read(&iod->opened) == 1;
}

/*
 * Caller holds the task and CPIF binding for the life of this witness,
 * and independently verifies real rfsd identity and the unit invocation.
 * This holds neither a struct file reference nor the daemon's FD open.
 */
static int rango_rfs_check_slot(struct modem_ctl *mc, struct task_struct *task,
				unsigned int fd, u64 generation, enum rango_rfs_check phase)
{
	struct rango_rfs_witness *witness;
	struct rango_rfs_receipt *receipt;
	struct rango_fd_watch_sample sample;
	struct files_struct *files;
	struct file *file = NULL;
	unsigned long flags;
	int ret = 0;

	if (!mc || !task || !generation)
		return -EINVAL;
	if (!mc->user_gate.enabled)
		return -EOPNOTSUPP;

	witness = &mc->rango_rfs;
	receipt = &witness->receipt;
	task_lock(task);
	files = task->files;
	if (files) {
		spin_lock(&files->file_lock);
		file = files_lookup_fd_locked(files, fd);
	}

	spin_lock_irqsave(&witness->lock, flags);
	if (phase == RANGO_RFS_CLAIM) {
		if (receipt->state != RANGO_RFS_UNUSED) {
			ret = -EALREADY;
		} else if (!rango_rfs_file_matches(mc, file)) {
			ret = -ENODEV;
		} else if (!(ret = rango_fd_watch_arm(task, files, fd, file, generation))) {
			witness->task = task;
			witness->owner = files;
			witness->file = file;
			receipt->generation = generation;
			receipt->fd = fd;
			receipt->held_ns = ktime_get_boottime_ns();
			receipt->state = RANGO_RFS_HELD;
		}
	} else if (receipt->generation != generation || receipt->fd != fd ||
		   witness->task != task ||
		   receipt->state != (phase == RANGO_RFS_CHECK_OFF ? RANGO_RFS_OFF : RANGO_RFS_HELD)) {
		ret = -ESTALE;
	} else if (files != witness->owner || file != witness->file ||
		   !rango_rfs_file_matches(mc, file) ||
		   rango_fd_watch_sample(files, fd, file, generation, &sample) ||
		   sample.detached || sample.owner_changed) {
		receipt->state = RANGO_RFS_INVALID;
		ret = -ESTALE;
	} else if (phase == RANGO_RFS_RECORD_OFF) {
		receipt->state = RANGO_RFS_OFF;
		receipt->off_ns = ktime_get_boottime_ns();
	}
	spin_unlock_irqrestore(&witness->lock, flags);
	if (files)
		spin_unlock(&files->file_lock);
	task_unlock(task);
	return ret;
}

int rango_rfs_claim(struct modem_ctl *mc, struct task_struct *task,
		    unsigned int fd, u64 generation)
{
	return rango_rfs_check_slot(mc, task, fd, generation, RANGO_RFS_CLAIM);
}

int rango_rfs_check_held(struct modem_ctl *mc, struct task_struct *task,
			unsigned int fd, u64 generation)
{
	return rango_rfs_check_slot(mc, task, fd, generation, RANGO_RFS_CHECK);
}

/* Only the dedicated stop caller can attest its completed physical stop. */
int rango_rfs_record_off(struct modem_ctl *mc, struct task_struct *task,
			unsigned int fd, u64 generation)
{
	return rango_rfs_check_slot(mc, task, fd, generation, RANGO_RFS_RECORD_OFF);
}

int rango_rfs_check_off(struct modem_ctl *mc, struct task_struct *task,
			unsigned int fd, u64 generation)
{
	return rango_rfs_check_slot(mc, task, fd, generation, RANGO_RFS_CHECK_OFF);
}

int rango_rfs_read_receipt(struct modem_ctl *mc, u64 generation,
			  struct rango_rfs_receipt *receipt)
{
	struct rango_rfs_witness *witness;
	unsigned long flags;
	int ret;

	if (!mc || !receipt || !generation)
		return -EINVAL;
	*receipt = (struct rango_rfs_receipt) {};
	if (!mc->user_gate.enabled)
		return -EOPNOTSUPP;
	witness = &mc->rango_rfs;
	spin_lock_irqsave(&witness->lock, flags);
	if (witness->receipt.generation != generation) {
		ret = -ESTALE;
	} else {
		*receipt = witness->receipt;
		ret = receipt->state == RANGO_RFS_RELEASED ? 0 :
		      receipt->state == RANGO_RFS_INVALID ? -ESTALE : -EAGAIN;
	}
	spin_unlock_irqrestore(&witness->lock, flags);
	return ret;
}

/* Under witness->lock. None of these borrowed pointers is dereferenced. */
static void rango_rfs_disarm(struct rango_rfs_witness *witness)
{
	rango_fd_watch_disarm(witness->owner, witness->receipt.fd, witness->file,
			     witness->receipt.generation);
	witness->task = NULL;
	witness->owner = NULL;
	witness->file = NULL;
}

void rango_rfs_abort(struct modem_ctl *mc, u64 generation)
{
	struct rango_rfs_witness *witness;
	unsigned long flags;

	if (!mc || !mc->user_gate.enabled || !generation)
		return;
	witness = &mc->rango_rfs;
	spin_lock_irqsave(&witness->lock, flags);
	if (witness->receipt.generation == generation && witness->file) {
		witness->receipt.state = RANGO_RFS_INVALID;
		rango_rfs_disarm(witness);
	}
	spin_unlock_irqrestore(&witness->lock, flags);
}

void rango_rfs_release(struct io_device *iod, struct file *file)
{
	struct rango_rfs_witness *witness;
	struct rango_rfs_receipt *receipt;
	struct rango_fd_watch_sample sample;
	unsigned long flags;

	if (!rango_is_rfs0(iod) || !iod->mc->user_gate.enabled)
		return;

	witness = &iod->mc->rango_rfs;
	receipt = &witness->receipt;
	spin_lock_irqsave(&witness->lock, flags);
	if (witness->file == file) {
		if (receipt->state == RANGO_RFS_OFF &&
		    !rango_fd_watch_sample(witness->owner, receipt->fd, file,
					   receipt->generation, &sample) &&
		    sample.detached && !sample.owner_changed && sample.detached_ns >= receipt->off_ns &&
		    !atomic_read(&iod->opened)) {
			receipt->closed_ns = sample.detached_ns;
			receipt->released_ns = ktime_get_boottime_ns();
			receipt->state = RANGO_RFS_RELEASED;
		} else {
			receipt->state = RANGO_RFS_INVALID;
		}
		rango_rfs_disarm(witness);
	}
	spin_unlock_irqrestore(&witness->lock, flags);
}
