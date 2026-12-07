/* SPDX-License-Identifier: GPL-2.0-only */
/* Compile one private recorder into each of the two modules. */
#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/jump_label.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "gpu-timing-wire.h"

#define LGA_TIMING_CAPACITY 16384

struct lga_timing_dump {
	u32 version, row_size, count, source;
	u64 dropped, start_ns, stop_ns;
	struct lga_timing_row rows[];
};

static_assert(sizeof(struct lga_timing_row) == 80);
static_assert(offsetof(struct lga_timing_dump, rows) == 40);

static DEFINE_STATIC_KEY_FALSE(timing_key);
static DEFINE_SPINLOCK(timing_lock);
static DEFINE_MUTEX(timing_control_lock);
static struct lga_timing_row *timing_rows;
static struct dentry *timing_dir;
static u64 timing_start, timing_stop, timing_dropped;
static unsigned int timing_count;
static bool timing_active;

#if LGA_TIMING_SOURCE == 2
/* Last existing PFSM observation. The boot need not request an OPP after arm. */
static struct lga_timing_row timing_last_pf;
#endif

static __always_inline bool timing_enabled(void)
{
	return static_branch_unlikely(&timing_key);
}

static void timing_append_locked(const struct lga_timing_row *row)
{
	if (!timing_active || row->ns < timing_start)
		return;
	if (timing_count == LGA_TIMING_CAPACITY) {
		timing_dropped++;
		return;
	}
	timing_rows[timing_count++] = *row;
}

static void timing_emit(const struct lga_timing_row *row)
{
	unsigned long flags;

	spin_lock_irqsave(&timing_lock, flags);
	timing_append_locked(row);
	spin_unlock_irqrestore(&timing_lock, flags);
}

static void timing_stop_locked(void)
{
	unsigned long flags;

	if (!timing_active)
		return;
	spin_lock_irqsave(&timing_lock, flags);
	timing_active = false;
	timing_stop = ktime_get_ns();
	spin_unlock_irqrestore(&timing_lock, flags);
	static_branch_disable(&timing_key);
}

static ssize_t timing_control_write(struct file *file, const char __user *data,
				    size_t count, loff_t *offset)
{
	char cmd[16];
	unsigned long flags;
	int ret = 0;

	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, data, count))
		return -EFAULT;
	cmd[count] = 0;
	mutex_lock(&timing_control_lock);
	if (sysfs_streq(cmd, "start")) {
		if (timing_active) {
			ret = -EBUSY;
			goto out;
		}
		if (!timing_rows) {
			timing_rows = kvcalloc(LGA_TIMING_CAPACITY, sizeof(*timing_rows), GFP_KERNEL);
			if (!timing_rows) {
				ret = -ENOMEM;
				goto out;
			}
		}
		spin_lock_irqsave(&timing_lock, flags);
		timing_count = 0;
		timing_dropped = 0;
		timing_start = ktime_get_ns();
		timing_stop = 0;
		timing_active = true;
#if LGA_TIMING_SOURCE == 2
		{
			struct lga_timing_row baseline = timing_last_pf;

			baseline.ns = timing_start;
			baseline.job_type = timing_last_pf.kind;
			baseline.kind = LGA_PFSM_BASELINE;
			baseline.c = timing_last_pf.ns; /* Original observation time */
			timing_append_locked(&baseline);
		}
#endif
		spin_unlock_irqrestore(&timing_lock, flags);
		static_branch_enable(&timing_key);
	} else if (sysfs_streq(cmd, "stop")) {
		timing_stop_locked();
	} else {
		ret = -EINVAL;
	}
out:
	mutex_unlock(&timing_control_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations timing_control_fops = {
	.owner = THIS_MODULE,
	.write = timing_control_write,
};

static int timing_snapshot_open(struct inode *inode, struct file *file)
{
	struct lga_timing_dump *dump;
	int ret = 0;

	mutex_lock(&timing_control_lock);
	if (timing_active) {
		ret = -EBUSY;
		goto out;
	}
	dump = kvmalloc(struct_size(dump, rows, timing_count), GFP_KERNEL);
	if (!dump) {
		ret = -ENOMEM;
		goto out;
	}
	*dump = (struct lga_timing_dump) {
		.version = 1, .row_size = sizeof(*dump->rows), .count = timing_count,
		.source = LGA_TIMING_SOURCE, .dropped = timing_dropped,
		.start_ns = timing_start, .stop_ns = timing_stop,
	};
	if (timing_count)
		memcpy(dump->rows, timing_rows, flex_array_size(dump, rows, timing_count));
	file->private_data = dump;
out:
	mutex_unlock(&timing_control_lock);
	return ret;
}

static ssize_t timing_snapshot_read(struct file *file, char __user *data,
				    size_t count, loff_t *offset)
{
	struct lga_timing_dump *dump = file->private_data;

	return simple_read_from_buffer(data, count, offset, dump, struct_size(dump, rows, dump->count));
}

static int timing_snapshot_release(struct inode *inode, struct file *file)
{
	kvfree(file->private_data);
	return 0;
}

static const struct file_operations timing_snapshot_fops = {
	.owner = THIS_MODULE,
	.open = timing_snapshot_open,
	.read = timing_snapshot_read,
	.release = timing_snapshot_release,
	.llseek = default_llseek,
};

static void timing_debugfs_init(const char *name)
{
	timing_dir = debugfs_create_dir(name, NULL);
	if (IS_ERR(timing_dir))
		return;
	debugfs_create_file("control", 0200, timing_dir, NULL, &timing_control_fops);
	debugfs_create_file("snapshot", 0400, timing_dir, NULL, &timing_snapshot_fops);
}

static void timing_debugfs_fini(void)
{
	debugfs_remove_recursive(timing_dir);
	mutex_lock(&timing_control_lock);
	timing_stop_locked();
	kvfree(timing_rows);
	timing_rows = NULL;
	timing_count = 0;
	mutex_unlock(&timing_control_lock);
}
