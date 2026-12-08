/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RANGO_RFS_WITNESS_H
#define RANGO_RFS_WITNESS_H

#include <linux/spinlock.h>
#include <linux/types.h>

struct file;
struct files_struct;
struct io_device;
struct modem_ctl;
struct task_struct;

enum rango_rfs_state {
	RANGO_RFS_UNUSED,
	RANGO_RFS_HELD,
	RANGO_RFS_OFF,
	RANGO_RFS_RELEASED,
	RANGO_RFS_INVALID,
};

struct rango_rfs_receipt {
	u64 generation;
	u64 held_ns, off_ns, closed_ns, released_ns;
	unsigned int fd;
	enum rango_rfs_state state;
};

struct rango_rfs_witness {
	spinlock_t lock;
	struct rango_rfs_receipt receipt;
	struct task_struct *task;
	struct files_struct *owner;
	struct file *file;
};

int rango_rfs_claim(struct modem_ctl *mc, struct task_struct *task,
		    unsigned int fd, u64 generation);
int rango_rfs_check_held(struct modem_ctl *mc, struct task_struct *task,
			unsigned int fd, u64 generation);
int rango_rfs_record_off(struct modem_ctl *mc, struct task_struct *task,
			unsigned int fd, u64 generation);
int rango_rfs_check_off(struct modem_ctl *mc, struct task_struct *task,
			unsigned int fd, u64 generation);
int rango_rfs_read_receipt(struct modem_ctl *mc, u64 generation,
			  struct rango_rfs_receipt *receipt);
void rango_rfs_abort(struct modem_ctl *mc, u64 generation);
void rango_rfs_release(struct io_device *iod, struct file *file);

#endif
