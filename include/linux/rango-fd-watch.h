/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RANGO_FD_WATCH_H
#define RANGO_FD_WATCH_H

#include <linux/types.h>

struct task_struct;
struct files_struct;
struct file;

struct rango_fd_watch_sample {
	u64 detached_ns;
	bool detached;
	bool owner_changed;
};

int rango_fd_watch_arm(struct task_struct *task, struct files_struct *files,
		       unsigned int fd, struct file *file, u64 generation);
int rango_fd_watch_sample(struct files_struct *files, unsigned int fd,
			  struct file *file, u64 generation,
			  struct rango_fd_watch_sample *sample);
void rango_fd_watch_disarm(struct files_struct *files, unsigned int fd,
			   struct file *file, u64 generation);
/* Only the measurement owner can reach this through its exact stop ticket. */
void rango_fd_watch_disarm_generation(u64 generation);
void rango_fd_watch_owner_change(struct task_struct *tsk, struct files_struct *old);
void rango_fd_watch_exec(struct task_struct *tsk);

#endif
