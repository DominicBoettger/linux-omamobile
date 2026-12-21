// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm ultrasonic under-display fingerprint sensor: application
 * processor side
 *
 * On the Google Pixel 9, 9 Pro and 9 Pro XL the Qualcomm 3D Sonic sensor is
 * driven by a trusted application in Trusty (qfs.app): the secure world owns
 * the SPI bus, captures and matches. Linux only sees the sensor's IPC line
 * and the touchscreen. This driver gives the vendor fingerprint service
 * (qfp-daemon) the interface of Qualcomm's GPL qbt_handler driver, as Google
 * ships it for these phones (google-modules/fingerprint/qcom/qfs4008):
 *
 *  - /dev/qbt_ipc: one int (enum qbt_fw_event) per read, FW_EVENT_IPC for
 *    every falling edge of the IPC line;
 *  - /dev/qbt_fd: struct qbt_fd_buf per read, the touches that start, move
 *    in or leave the sensor's area, taken from the touchscreen by an input
 *    handler, and finger down/up from the optional finger-detect line;
 *  - one open at a time per node, as the vendor driver;
 *  - the QBT_* ioctls on either node, and a "qbt_key_input" input device for
 *    the key events the service injects.
 *
 * The vendor driver connects its input handler to the touchscreen whose
 * "uniq" is "google_touchscreen"; here the touchscreen is the device whose
 * parent is the "touchscreen" phandle of the node, or, without one, the
 * first direct multitouch device.
 *
 * Coordinates are scaled as the vendor driver does: the service sets an area
 * whose left + right is the display width, and touch X and Y are both scaled
 * by display width / touchscreen width.
 *
 * A successful read returns 0, not the number of bytes copied: the vendor
 * driver returns copy_to_user()'s remainder, and the service is written
 * against that.
 *
 * Based on Google's qbt_handler driver
 * (google-modules/fingerprint/qcom/qfs4008):
 * Copyright (c) 2016-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/cdev.h>
#include <linux/compat.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/kfifo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/time64.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define QBT_DEV_NAME		"qbt"
#define QBT_INPUT_NAME		"qbt_key_input"
#define QBT_MINOR_FD		0
#define QBT_MINOR_IPC		1
#define QBT_MINORS		2

/* Userspace ABI of the vendor driver (qbt_handler.h); plain numbers. */
#define QBT_IS_WUHB_CONNECTED		100
#define QBT_SEND_KEY_EVENT		101
#define QBT_ENABLE_IPC			102
#define QBT_DISABLE_IPC			103
#define QBT_ENABLE_FD			104
#define QBT_DISABLE_FD			105
#define QBT_CONFIGURE_TOUCH_FD		106
#define QBT_ACQUIRE_WAKELOCK		107
#define QBT_RELEASE_WAKELOCK		108
#define QBT_GET_TOUCH_FD_VERSION	109
#define QBT_CONFIGURE_TOUCH_FD_V2	110
#define QBT_INTR2_TEST			111
#define QBT_CONFIGURE_TOUCH_FD_V3	112
#define QBT_LPTW_TOUCH			1000

#define QBT_TOUCH_FD_VERSION_2		2
#define QBT_TOUCH_FD_VERSION		3
#define QBT_LPTW_FINGER_ID		(-1)

enum qbt_finger_event {
	QBT_EVENT_FINGER_UP,
	QBT_EVENT_FINGER_DOWN,
	QBT_EVENT_FINGER_MOVE,
};

enum qbt_fw_event {
	FW_EVENT_FINGER_DOWN = 1,
	FW_EVENT_FINGER_UP = 2,
	FW_EVENT_IPC = 3,
};

struct qbt_wuhb_connected_status {
	bool is_wuhb_connected;
};

struct qbt_key_event {
	int key;
	int value;
};

struct qbt_touch_fd_version {
	int version;
};

/* v2 is v3 without its last member */
struct qbt_touch_config_v3 {
	struct qbt_touch_fd_version version;
	bool touch_fd_enable;
	bool rad_filter_enable;
	int left;
	int top;
	int right;
	int bottom;
	int rad_x;
	int rad_y;
	bool intr2_enable;
};

#define QBT_TOUCH_CONFIG_V2_SIZE \
	offsetof(struct qbt_touch_config_v3, intr2_enable)

struct qbt_intr2_test {
	__s32 state;
};

struct qbt_test_touch {
	int x;
	int y;
	int state;
};

/* What a read of /dev/qbt_fd returns (vendor struct fd_userspace_buf) */
#define QBT_MAX_FD_EVENTS	128

struct qbt_fd_event {
	struct timespec64 timestamp;
	int x;
	int y;
	int id;
	int state;		/* enum qbt_finger_event */
	bool touch_valid;
};

struct qbt_fd_buf {
	u32 num_events;
	struct qbt_fd_event events[QBT_MAX_FD_EVENTS];
};

#define QBT_MAX_IPC_EVENTS	128
#define QBT_MAX_SLOTS		10
#define QBT_WAKE_HOLD_MS	500

struct qbt_slot {
	int id;			/* tracking id, -1: up */
	int last_id;		/* id at the previous frame */
	int x, y;		/* display coordinates */
	bool updated;
	bool in;		/* reported down, not yet up */
	int down_x, down_y;	/* where the last reported event was */
};

struct qbt {
	struct device *dev;
	struct cdev cdev;
	dev_t devt;
	struct device *nodes[QBT_MINORS];
	struct input_dev *keys;
	struct input_handler handler;
	struct device_node *touch_np;	/* NULL: first direct MT device */
	struct gpio_desc *ipc_gpio;
	struct gpio_desc *fd_gpio;	/* optional finger-detect line */
	struct gpio_desc *intr2_gpio;	/* optional, high while a finger is down */
	int ipc_irq;
	int fd_irq;

	struct mutex lock;		/* ioctls, irq enables, wakelock */
	bool ipc_enabled;
	bool fd_enabled;
	unsigned int wakelocks;		/* QBT_ACQUIRE_WAKELOCK count */
	unsigned long open_mask;	/* BIT(minor): node is open */
	int fd_gpio_state;		/* last reported, -1: none yet */

	wait_queue_head_t ipc_wait;
	DECLARE_KFIFO(ipc_fifo, int, QBT_MAX_IPC_EVENTS);
	spinlock_t ipc_lock;		/* ipc_fifo */

	wait_queue_head_t fd_wait;
	DECLARE_KFIFO(fd_fifo, struct qbt_fd_event, QBT_MAX_FD_EVENTS);
	struct qbt_fd_buf *fd_buf;	/* read scratch, under fd_read_lock */
	struct mutex fd_read_lock;

	/* touch state: under touch_lock (input events come in atomic context) */
	spinlock_t touch_lock;
	struct qbt_touch_config_v3 config;
	int touch_width;
	int cur_slot;
	struct qbt_slot slots[QBT_MAX_SLOTS];
	bool any_down;
};

static struct class *qbt_class;

/* IPC events */

static void qbt_ipc_push(struct qbt *qbt, int ev)
{
	unsigned long flags;

	spin_lock_irqsave(&qbt->ipc_lock, flags);
	if (!kfifo_put(&qbt->ipc_fifo, ev))
		dev_warn_ratelimited(qbt->dev, "IPC event queue full\n");
	spin_unlock_irqrestore(&qbt->ipc_lock, flags);
	wake_up_interruptible(&qbt->ipc_wait);
}

static irqreturn_t qbt_ipc_irq(int irq, void *data)
{
	struct qbt *qbt = data;

	pm_wakeup_dev_event(qbt->dev, QBT_WAKE_HOLD_MS, false);
	qbt_ipc_push(qbt, FW_EVENT_IPC);

	return IRQ_HANDLED;
}

/* Touch events: touch_lock held */

static void qbt_fd_push(struct qbt *qbt, int id, int x, int y, int state,
			bool touch_valid)
{
	struct qbt_fd_event ev = {
		.timestamp = ktime_to_timespec64(ktime_get()),
		.x = x,
		.y = y,
		.id = id,
		.state = state,
		.touch_valid = touch_valid,
	};

	if (!kfifo_put(&qbt->fd_fifo, ev))
		dev_warn_ratelimited(qbt->dev, "touch event queue full\n");
}

/* The finger-detect line: an untouched event with only the state */
static irqreturn_t qbt_fd_irq(int irq, void *data)
{
	struct qbt *qbt = data;
	unsigned long flags;
	int state = gpiod_get_value_cansleep(qbt->fd_gpio);

	if (state < 0)
		return IRQ_HANDLED;
	state = state ? QBT_EVENT_FINGER_DOWN : QBT_EVENT_FINGER_UP;

	spin_lock_irqsave(&qbt->touch_lock, flags);
	if (state == qbt->fd_gpio_state) {
		spin_unlock_irqrestore(&qbt->touch_lock, flags);
		return IRQ_HANDLED;
	}
	qbt->fd_gpio_state = state;
	qbt_fd_push(qbt, 0, 0, 0, state, false);
	spin_unlock_irqrestore(&qbt->touch_lock, flags);

	pm_wakeup_dev_event(qbt->dev, QBT_WAKE_HOLD_MS, false);
	wake_up_interruptible(&qbt->fd_wait);

	return IRQ_HANDLED;
}

/*
 * The small area is the sensor's as configured; a finger leaves the large
 * one, grown by a quarter of the size on each side. The vendor driver sets
 * the large area only for a V3 configuration; here V2 gets it too.
 */
static bool qbt_in_area(const struct qbt_touch_config_v3 *c, int x, int y,
			bool large)
{
	int dx = large ? (c->right - c->left) / 4 : 0;
	int dy = large ? (c->bottom - c->top) / 4 : 0;

	return x >= c->left - dx && x <= c->right + dx &&
	       y >= c->top - dy && y <= c->bottom + dy;
}

static bool qbt_moved_enough(const struct qbt_touch_config_v3 *c,
			     const struct qbt_slot *s)
{
	if (!c->rad_filter_enable)
		return true;

	return abs(s->x - s->down_x) > c->rad_x ||
	       abs(s->y - s->down_y) > c->rad_y;
}

static void qbt_touch_frame(struct qbt *qbt)
{
	const struct qbt_touch_config_v3 *c = &qbt->config;
	bool any_down = false, queued = false;
	int i, state;

	for (i = 0; i < QBT_MAX_SLOTS; i++) {
		struct qbt_slot *s = &qbt->slots[i];

		if (s->updated) {
			int last_id = s->last_id;

			s->updated = false;
			s->last_id = s->id;
			if (!s->in) {
				if (s->id < 0 || !qbt_in_area(c, s->x, s->y, false))
					continue;
				s->in = true;
				state = QBT_EVENT_FINGER_DOWN;
			} else if (s->id < 0 ||
				   !qbt_in_area(c, s->x, s->y, true)) {
				s->in = false;
				state = QBT_EVENT_FINGER_UP;
			} else if (s->id != last_id) {
				/* a new contact with no lift between */
				state = QBT_EVENT_FINGER_DOWN;
			} else if (qbt_moved_enough(c, s)) {
				state = QBT_EVENT_FINGER_MOVE;
			} else {
				goto next;
			}

			s->down_x = s->x;
			s->down_y = s->y;
			if (c->touch_fd_enable) {
				qbt_fd_push(qbt, i, s->x, s->y, state, true);
				queued = true;
			}
		}
next:
		any_down |= s->in;
	}

	if (c->intr2_enable && qbt->intr2_gpio && any_down != qbt->any_down)
		gpiod_set_value(qbt->intr2_gpio, any_down);
	qbt->any_down = any_down;

	if (queued) {
		pm_wakeup_dev_event(qbt->dev, QBT_WAKE_HOLD_MS, false);
		wake_up_interruptible(&qbt->fd_wait);
	}
}

static int qbt_scale(struct qbt *qbt, int value)
{
	int display_width = qbt->config.left + qbt->config.right;

	if (qbt->touch_width <= 0 || display_width <= 0)
		return value;

	return abs((int)div_s64((s64)value * display_width, qbt->touch_width));
}

static void qbt_touch_event(struct input_handle *handle, unsigned int type,
			    unsigned int code, int value)
{
	struct qbt *qbt = handle->private;
	struct qbt_slot *s;
	unsigned long flags;

	spin_lock_irqsave(&qbt->touch_lock, flags);
	if (!qbt->fd_enabled ||
	    !(qbt->config.touch_fd_enable || qbt->config.intr2_enable))
		goto out;

	if (type == EV_SYN && code == SYN_REPORT) {
		qbt_touch_frame(qbt);
		goto out;
	}
	if (type != EV_ABS)
		goto out;

	if (code == ABS_MT_SLOT) {
		qbt->cur_slot = value;
		goto out;
	}
	if (qbt->cur_slot < 0 || qbt->cur_slot >= QBT_MAX_SLOTS)
		goto out;
	s = &qbt->slots[qbt->cur_slot];

	switch (code) {
	case ABS_MT_TRACKING_ID:
		s->id = value;
		break;
	case ABS_MT_POSITION_X:
		s->x = qbt_scale(qbt, value);
		break;
	case ABS_MT_POSITION_Y:
		/* the vendor driver scales Y by the width too */
		s->y = qbt_scale(qbt, value);
		break;
	default:
		goto out;
	}
	s->updated = true;
out:
	spin_unlock_irqrestore(&qbt->touch_lock, flags);
}

static void qbt_touch_reset(struct qbt *qbt)
{
	int i;

	qbt->cur_slot = 0;
	for (i = 0; i < QBT_MAX_SLOTS; i++)
		qbt->slots[i] = (struct qbt_slot){ .id = -1, .last_id = -1 };
	qbt->any_down = false;
}

static bool qbt_touch_match(struct input_handler *handler,
			    struct input_dev *dev)
{
	struct qbt *qbt = handler->private;

	if (!test_bit(ABS_MT_POSITION_X, dev->absbit) ||
	    !test_bit(ABS_MT_POSITION_Y, dev->absbit) ||
	    !test_bit(ABS_MT_TRACKING_ID, dev->absbit))
		return false;

	if (qbt->touch_np)
		return dev->dev.parent && dev->dev.parent->of_node == qbt->touch_np;

	return test_bit(INPUT_PROP_DIRECT, dev->propbit);
}

static int qbt_touch_connect(struct input_handler *handler,
			     struct input_dev *dev,
			     const struct input_device_id *id)
{
	struct qbt *qbt = handler->private;
	struct input_handle *handle;
	unsigned long flags;
	int ret;

	handle = kzalloc_obj(*handle, GFP_KERNEL);
	if (!handle)
		return -ENOMEM;
	handle->dev = dev;
	handle->handler = handler;
	handle->name = QBT_DEV_NAME "_touch";
	handle->private = qbt;

	ret = input_register_handle(handle);
	if (ret)
		goto err_free;
	ret = input_open_device(handle);
	if (ret)
		goto err_unregister;

	spin_lock_irqsave(&qbt->touch_lock, flags);
	qbt->touch_width = input_abs_get_max(dev, ABS_MT_POSITION_X) + 1;
	qbt_touch_reset(qbt);
	spin_unlock_irqrestore(&qbt->touch_lock, flags);
	dev_info(qbt->dev, "touch from %s (width %d)\n", dev->name,
		 qbt->touch_width);

	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return ret;
}

static void qbt_touch_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id qbt_touch_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_ABS) },
	},
	{ },
};

/* Character devices */

static struct qbt *qbt_from_file(struct file *file)
{
	return container_of(file_inode(file)->i_cdev, struct qbt, cdev);
}

static int qbt_open(struct inode *inode, struct file *file)
{
	struct qbt *qbt = qbt_from_file(file);

	if (test_and_set_bit(iminor(inode), &qbt->open_mask))
		return -EBUSY;

	return stream_open(inode, file);
}

static int qbt_release(struct inode *inode, struct file *file)
{
	struct qbt *qbt = qbt_from_file(file);

	mutex_lock(&qbt->lock);
	/* as the vendor driver: a close drops the service's wakelock */
	if (qbt->wakelocks) {
		pm_relax(qbt->dev);
		qbt->wakelocks = 0;
	}
	mutex_unlock(&qbt->lock);
	clear_bit(iminor(inode), &qbt->open_mask);

	return 0;
}

static ssize_t qbt_read(struct file *file, char __user *buf, size_t count,
			loff_t *ppos)
{
	struct qbt *qbt = qbt_from_file(file);
	unsigned int minor = iminor(file_inode(file));
	unsigned long flags;
	ssize_t ret;
	int ev;

	if (minor == QBT_MINOR_IPC) {
		if (count < sizeof(ev))
			return -EINVAL;
		for (;;) {
			spin_lock_irqsave(&qbt->ipc_lock, flags);
			ret = kfifo_get(&qbt->ipc_fifo, &ev);
			spin_unlock_irqrestore(&qbt->ipc_lock, flags);
			if (ret)
				break;
			if (file->f_flags & O_NONBLOCK)
				return -EAGAIN;
			ret = wait_event_interruptible(qbt->ipc_wait,
						       !kfifo_is_empty(&qbt->ipc_fifo));
			if (ret)
				return ret;
		}
		return copy_to_user(buf, &ev, sizeof(ev)) ? -EFAULT : 0;
	}

	if (count < sizeof(*qbt->fd_buf))
		return -EINVAL;
	if (mutex_lock_interruptible(&qbt->fd_read_lock))
		return -ERESTARTSYS;
	for (;;) {
		spin_lock_irqsave(&qbt->touch_lock, flags);
		qbt->fd_buf->num_events =
			kfifo_out(&qbt->fd_fifo, qbt->fd_buf->events,
				  QBT_MAX_FD_EVENTS);
		spin_unlock_irqrestore(&qbt->touch_lock, flags);
		if (qbt->fd_buf->num_events)
			break;
		if (file->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out;
		}
		ret = wait_event_interruptible(qbt->fd_wait,
					       !kfifo_is_empty(&qbt->fd_fifo));
		if (ret)
			goto out;
	}
	ret = copy_to_user(buf, qbt->fd_buf, sizeof(*qbt->fd_buf)) ? -EFAULT : 0;
	memset(qbt->fd_buf, 0, sizeof(*qbt->fd_buf));
out:
	mutex_unlock(&qbt->fd_read_lock);
	return ret;
}

static __poll_t qbt_poll(struct file *file, poll_table *wait)
{
	struct qbt *qbt = qbt_from_file(file);

	if (iminor(file_inode(file)) == QBT_MINOR_IPC) {
		poll_wait(file, &qbt->ipc_wait, wait);
		return kfifo_is_empty(&qbt->ipc_fifo) ? 0 : EPOLLIN | EPOLLRDNORM;
	}
	poll_wait(file, &qbt->fd_wait, wait);
	return kfifo_is_empty(&qbt->fd_fifo) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static void qbt_irq_set(int irq, bool *enabled, bool enable)
{
	if (*enabled == enable)
		return;
	if (irq > 0) {
		if (enable) {
			enable_irq(irq);
			enable_irq_wake(irq);
		} else {
			disable_irq_wake(irq);
			disable_irq(irq);
		}
	}
	*enabled = enable;
}

static void qbt_set_fd(struct qbt *qbt, bool enable)
{
	unsigned long flags;
	bool cur = qbt->fd_enabled;

	/* fd_enabled gates the touch handler too: flip it under touch_lock */
	qbt_irq_set(qbt->fd_irq, &cur, enable);
	spin_lock_irqsave(&qbt->touch_lock, flags);
	/* touches seen while disabled were not tracked: start clean */
	if (cur && !qbt->fd_enabled)
		qbt_touch_reset(qbt);
	qbt->fd_enabled = cur;
	spin_unlock_irqrestore(&qbt->touch_lock, flags);
}

static void qbt_report_key(struct qbt *qbt, const struct qbt_key_event *key)
{
	if (key->key <= 0 || key->key > KEY_MAX ||
	    !test_bit(key->key, qbt->keys->keybit))
		return;
	input_report_key(qbt->keys, key->key, !!key->value);
	input_sync(qbt->keys);
}

/* V2 and V3 alike: the version field, not the command, sets the size */
static int qbt_configure(struct qbt *qbt, void __user *uarg)
{
	struct qbt_touch_config_v3 c = {};
	unsigned long flags;

	if (copy_from_user(&c.version, uarg, sizeof(c.version)))
		return -EFAULT;
	switch (c.version.version) {
	case QBT_TOUCH_FD_VERSION_2:
		if (copy_from_user(&c, uarg, QBT_TOUCH_CONFIG_V2_SIZE))
			return -EFAULT;
		c.intr2_enable = c.touch_fd_enable;
		break;
	case QBT_TOUCH_FD_VERSION:
		if (copy_from_user(&c, uarg, sizeof(c)))
			return -EFAULT;
		break;
	default:
		return -EINVAL;
	}
	if (c.right < c.left || c.bottom < c.top || c.rad_x < 0 || c.rad_y < 0)
		return -EINVAL;

	spin_lock_irqsave(&qbt->touch_lock, flags);
	qbt->config = c;
	qbt_touch_reset(qbt);
	spin_unlock_irqrestore(&qbt->touch_lock, flags);
	if (!c.intr2_enable && qbt->intr2_gpio)
		gpiod_set_value_cansleep(qbt->intr2_gpio, 0);

	dev_dbg(qbt->dev, "area %d,%d-%d,%d fd %d radius %d (%d,%d) intr2 %d\n",
		c.left, c.top, c.right, c.bottom, c.touch_fd_enable,
		c.rad_filter_enable, c.rad_x, c.rad_y, c.intr2_enable);

	return 0;
}

static void qbt_lptw_touch(struct qbt *qbt, const struct qbt_test_touch *t)
{
	unsigned long flags;
	int state;

	switch (t->state) {
	case QBT_EVENT_FINGER_UP:
	case QBT_EVENT_FINGER_DOWN:
	case QBT_EVENT_FINGER_MOVE:
		state = t->state;
		break;
	default:
		return;
	}

	/* scaled as touches, with an id that marks it as a lock-screen tap */
	spin_lock_irqsave(&qbt->touch_lock, flags);
	qbt_fd_push(qbt, QBT_LPTW_FINGER_ID, qbt_scale(qbt, t->x),
		    qbt_scale(qbt, t->y), state, true);
	spin_unlock_irqrestore(&qbt->touch_lock, flags);
	wake_up_interruptible(&qbt->fd_wait);
}

static long qbt_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qbt *qbt = qbt_from_file(file);
	void __user *uarg = (void __user *)arg;
	struct qbt_wuhb_connected_status wuhb = {};
	struct qbt_touch_fd_version ver = { QBT_TOUCH_FD_VERSION };
	struct qbt_key_event key;
	struct qbt_intr2_test t2;
	struct qbt_test_touch tt;
	long ret = 0;

	mutex_lock(&qbt->lock);
	switch (cmd) {
	case QBT_IS_WUHB_CONNECTED:
		wuhb.is_wuhb_connected = !!qbt->fd_gpio;
		if (copy_to_user(uarg, &wuhb, sizeof(wuhb)))
			ret = -EFAULT;
		break;
	case QBT_SEND_KEY_EVENT:
		if (copy_from_user(&key, uarg, sizeof(key)))
			ret = -EFAULT;
		else
			qbt_report_key(qbt, &key);
		break;
	case QBT_ENABLE_IPC:
		qbt_irq_set(qbt->ipc_irq, &qbt->ipc_enabled, true);
		break;
	case QBT_DISABLE_IPC:
		qbt_irq_set(qbt->ipc_irq, &qbt->ipc_enabled, false);
		break;
	case QBT_ENABLE_FD:
		qbt_set_fd(qbt, true);
		break;
	case QBT_DISABLE_FD:
		qbt_set_fd(qbt, false);
		break;
	case QBT_GET_TOUCH_FD_VERSION:
		if (copy_to_user(uarg, &ver, sizeof(ver)))
			ret = -EFAULT;
		break;
	case QBT_CONFIGURE_TOUCH_FD_V2:
	case QBT_CONFIGURE_TOUCH_FD_V3:
		ret = qbt_configure(qbt, uarg);
		break;
	case QBT_ACQUIRE_WAKELOCK:
		if (!qbt->wakelocks++)
			pm_stay_awake(qbt->dev);
		break;
	case QBT_RELEASE_WAKELOCK:
		if (qbt->wakelocks && !--qbt->wakelocks)
			pm_relax(qbt->dev);
		break;
	case QBT_INTR2_TEST:
		if (copy_from_user(&t2, uarg, sizeof(t2)))
			ret = -EFAULT;
		else if (qbt->intr2_gpio)
			gpiod_set_value_cansleep(qbt->intr2_gpio, !!t2.state);
		break;
	case QBT_LPTW_TOUCH:
		if (copy_from_user(&tt, uarg, sizeof(tt)))
			ret = -EFAULT;
		else
			qbt_lptw_touch(qbt, &tt);
		break;
	case QBT_CONFIGURE_TOUCH_FD:	/* v1: refused by the vendor driver too */
		ret = -EINVAL;
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&qbt->lock);

	return ret;
}

static const struct file_operations qbt_fops = {
	.owner = THIS_MODULE,
	.open = qbt_open,
	.release = qbt_release,
	.read = qbt_read,
	.poll = qbt_poll,
	.unlocked_ioctl = qbt_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/* Probe */

static int qbt_request_irq(struct qbt *qbt, struct gpio_desc *gpio,
			   irq_handler_t thread, unsigned long trigger,
			   const char *name)
{
	int irq = gpiod_to_irq(gpio);
	int ret;

	if (irq < 0)
		return dev_err_probe(qbt->dev, irq, "no IRQ for the %s line\n", name);
	ret = devm_request_threaded_irq(qbt->dev, irq, NULL, thread,
					trigger | IRQF_ONESHOT | IRQF_NO_AUTOEN,
					name, qbt);
	if (ret)
		return dev_err_probe(qbt->dev, ret, "failed to request %s IRQ\n", name);

	return irq;
}

static void qbt_cleanup(void *data)
{
	struct qbt *qbt = data;
	int i;

	for (i = QBT_MINORS - 1; i >= 0; i--)
		if (!IS_ERR_OR_NULL(qbt->nodes[i]))
			device_destroy(qbt_class, MKDEV(MAJOR(qbt->devt), i));
	cdev_del(&qbt->cdev);
	unregister_chrdev_region(qbt->devt, QBT_MINORS);
}

static void qbt_unregister_handler(void *data)
{
	struct qbt *qbt = data;

	input_unregister_handler(&qbt->handler);
	of_node_put(qbt->touch_np);
}

static void qbt_relax(void *data)
{
	struct qbt *qbt = data;

	if (qbt->wakelocks)
		pm_relax(qbt->dev);
}

static const unsigned int qbt_keys[] = { KEY_HOME, KEY_POWER, KEY_CAMERA,
					 KEY_WAKEUP };

static int qbt_probe(struct platform_device *pdev)
{
	static const char * const names[QBT_MINORS] = { "%s_fd", "%s_ipc" };
	struct device *dev = &pdev->dev;
	struct qbt *qbt;
	unsigned int i;
	int ret;

	qbt = devm_kzalloc(dev, sizeof(*qbt), GFP_KERNEL);
	if (!qbt)
		return -ENOMEM;
	qbt->fd_buf = devm_kzalloc(dev, sizeof(*qbt->fd_buf), GFP_KERNEL);
	if (!qbt->fd_buf)
		return -ENOMEM;
	qbt->dev = dev;
	mutex_init(&qbt->lock);
	mutex_init(&qbt->fd_read_lock);
	spin_lock_init(&qbt->ipc_lock);
	spin_lock_init(&qbt->touch_lock);
	init_waitqueue_head(&qbt->ipc_wait);
	init_waitqueue_head(&qbt->fd_wait);
	INIT_KFIFO(qbt->ipc_fifo);
	INIT_KFIFO(qbt->fd_fifo);
	qbt_touch_reset(qbt);
	qbt->fd_gpio_state = -1;

	/* The sensor's 1.8 V; stock keeps it always on (S2MPG15 LDO22S). */
	ret = devm_regulator_get_enable_optional(dev, "vdd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable vdd supply\n");

	qbt->ipc_gpio = devm_gpiod_get(dev, "ipc", GPIOD_IN);
	if (IS_ERR(qbt->ipc_gpio))
		return dev_err_probe(dev, PTR_ERR(qbt->ipc_gpio),
				     "failed to get IPC GPIO\n");
	qbt->fd_gpio = devm_gpiod_get_optional(dev, "finger-detect", GPIOD_IN);
	if (IS_ERR(qbt->fd_gpio))
		return dev_err_probe(dev, PTR_ERR(qbt->fd_gpio),
				     "failed to get finger-detect GPIO\n");
	qbt->intr2_gpio = devm_gpiod_get_optional(dev, "intr2", GPIOD_OUT_LOW);
	if (IS_ERR(qbt->intr2_gpio))
		return dev_err_probe(dev, PTR_ERR(qbt->intr2_gpio),
				     "failed to get INTR2 GPIO\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	qbt->ipc_irq = qbt_request_irq(qbt, qbt->ipc_gpio, qbt_ipc_irq,
				       IRQF_TRIGGER_FALLING, "qbt-ipc");
	if (qbt->ipc_irq < 0)
		return qbt->ipc_irq;
	if (qbt->fd_gpio) {
		qbt->fd_irq = qbt_request_irq(qbt, qbt->fd_gpio, qbt_fd_irq,
					      IRQF_TRIGGER_RISING |
					      IRQF_TRIGGER_FALLING, "qbt-fd");
		if (qbt->fd_irq < 0)
			return qbt->fd_irq;
	}

	qbt->keys = devm_input_allocate_device(dev);
	if (!qbt->keys)
		return -ENOMEM;
	qbt->keys->name = QBT_INPUT_NAME;
	qbt->keys->id.version = 0x0100;
	for (i = 0; i < ARRAY_SIZE(qbt_keys); i++)
		input_set_capability(qbt->keys, EV_KEY, qbt_keys[i]);
	ret = input_register_device(qbt->keys);
	if (ret)
		return ret;

	ret = alloc_chrdev_region(&qbt->devt, 0, QBT_MINORS, QBT_DEV_NAME);
	if (ret)
		return ret;
	cdev_init(&qbt->cdev, &qbt_fops);
	qbt->cdev.owner = THIS_MODULE;
	ret = cdev_add(&qbt->cdev, qbt->devt, QBT_MINORS);
	if (ret) {
		unregister_chrdev_region(qbt->devt, QBT_MINORS);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, qbt_cleanup, qbt);
	if (ret)
		return ret;
	for (i = 0; i < QBT_MINORS; i++) {
		qbt->nodes[i] = device_create(qbt_class, dev,
					      MKDEV(MAJOR(qbt->devt), i), qbt,
					      names[i], QBT_DEV_NAME);
		if (IS_ERR(qbt->nodes[i]))
			return PTR_ERR(qbt->nodes[i]);
	}

	ret = devm_add_action_or_reset(dev, qbt_relax, qbt);
	if (ret)
		return ret;

	qbt->touch_np = of_parse_phandle(dev->of_node, "touchscreen", 0);
	qbt->handler.name = QBT_DEV_NAME "_touch";
	qbt->handler.event = qbt_touch_event;
	qbt->handler.match = qbt_touch_match;
	qbt->handler.connect = qbt_touch_connect;
	qbt->handler.disconnect = qbt_touch_disconnect;
	qbt->handler.id_table = qbt_touch_ids;
	qbt->handler.private = qbt;
	ret = input_register_handler(&qbt->handler);
	if (ret) {
		of_node_put(qbt->touch_np);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, qbt_unregister_handler, qbt);
	if (ret)
		return ret;

	dev_info(dev, "IPC irq %d, finger-detect %s, intr2 %s\n", qbt->ipc_irq,
		 qbt->fd_gpio ? "yes" : "no", qbt->intr2_gpio ? "yes" : "no");

	return 0;
}

static const struct of_device_id qbt_of_match[] = {
	{ .compatible = "qcom,qbt-handler" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, qbt_of_match);

static struct platform_driver qbt_driver = {
	.probe = qbt_probe,
	.driver = {
		.name = "qcom-qbt",
		.of_match_table = qbt_of_match,
		/* an open /dev/qbt_* would outlive an unbound device */
		.suppress_bind_attrs = true,
	},
};

static int __init qbt_init(void)
{
	int ret;

	qbt_class = class_create(QBT_DEV_NAME);
	if (IS_ERR(qbt_class))
		return PTR_ERR(qbt_class);
	ret = platform_driver_register(&qbt_driver);
	if (ret)
		class_destroy(qbt_class);

	return ret;
}
module_init(qbt_init);

static void __exit qbt_exit(void)
{
	platform_driver_unregister(&qbt_driver);
	class_destroy(qbt_class);
}
module_exit(qbt_exit);

MODULE_DESCRIPTION("Qualcomm ultrasonic fingerprint sensor (AP side)");
MODULE_LICENSE("GPL");
