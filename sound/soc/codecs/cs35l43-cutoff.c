// SPDX-License-Identifier: GPL-2.0
/*
 * cs35l43-cutoff.c -- independent reset cutoff for the Rango amplifier pair
 *
 * Both Rango amplifiers share one reset line. Before the pair is powered
 * up, the driver arms this cutoff with an absolute CLOCK_BOOTTIME deadline
 * that covers the whole transition including the paired shutdown. If the
 * driver has not proven both sides off and paused by then, the cutoff
 * drives the reset line low on its own and latches.
 *
 * The expiry path takes none of the driver's locks, issues no SPI transfer
 * and allocates nothing: the hrtimer only claims the FIRING state and
 * queues work on a worker thread created at module load. The worker only
 * drives and samples the GPIO. Disarming never waits for the worker.
 *
 * The cutoff is one-shot per module load. Once armed, it either ends in
 * DONE (verified off before the deadline) or in LATCHED. A latched cutoff
 * keeps the reset descriptor and a reference on this module, so the line
 * is never released or pulsed high again before the next boot.
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>

#include "cs35l43-cutoff.h"

enum cs35l43_cutoff_state {
	CUTOFF_IDLE,
	CUTOFF_ARMED,
	CUTOFF_DONE,
	CUTOFF_FIRING,
	CUTOFF_LATCHED,
};

static struct {
	atomic_t state;
	/* Written before ARMED is published, read only after observing it. */
	struct gpio_desc *reset;
	u64 deadline;
	/* Written only by the caller that won the claim of FIRING. */
	const char *reason;
	int result;

	struct hrtimer timer;
	struct kthread_worker *worker;
	struct kthread_work work;
	struct completion fired;

	/* Orders arming against the start of a system sleep transition. */
	spinlock_t pm_lock;
	bool pm_blocked;
	struct notifier_block pm_nb;
} cutoff;

static bool cutoff_claim(const char *reason)
{
	if (atomic_cmpxchg(&cutoff.state, CUTOFF_ARMED, CUTOFF_FIRING) != CUTOFF_ARMED)
		return false;
	cutoff.reason = reason;
	kthread_queue_work(cutoff.worker, &cutoff.work);
	return true;
}

static void cutoff_work(struct kthread_work *work)
{
	struct gpio_desc *reset = cutoff.reset;
	int ret;

	/* Drive first. Diagnostics must not delay the edge. */
	ret = gpiod_set_raw_value_cansleep(reset, 0);
	if (!ret) {
		ret = gpiod_get_direction(reset);
		if (ret == GPIO_LINE_DIRECTION_OUT)
			ret = gpiod_get_raw_value_cansleep(reset);
		else if (ret >= 0)
			ret = -EIO;
		if (ret > 0)
			ret = -EIO;
	}
	cutoff.result = ret;
	atomic_set_release(&cutoff.state, CUTOFF_LATCHED);
	complete_all(&cutoff.fired);

	if (ret)
		pr_crit("cs35l43: reset cutoff fired (%s), reset low unverified: %d\n",
			cutoff.reason, ret);
	else
		pr_crit("cs35l43: reset cutoff fired (%s), reset low verified, latched\n",
			cutoff.reason);
}

static enum hrtimer_restart cutoff_expired(struct hrtimer *timer)
{
	cutoff_claim("deadline");
	return HRTIMER_NORESTART;
}

/*
 * A sleep transition must never start with the cutoff armed or firing.
 * Fire an armed cutoff and wait for the edge before the transition goes
 * on; refuse the transition if the edge cannot be verified.
 */
static int cutoff_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	unsigned long flags;
	int state;

	switch (action) {
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
	case PM_SUSPEND_PREPARE:
		spin_lock_irqsave(&cutoff.pm_lock, flags);
		cutoff.pm_blocked = true;
		cutoff_claim("system sleep");
		spin_unlock_irqrestore(&cutoff.pm_lock, flags);

		state = atomic_read_acquire(&cutoff.state);
		if (state == CUTOFF_FIRING || state == CUTOFF_LATCHED) {
			wait_for_completion(&cutoff.fired);
			if (cutoff.result)
				return notifier_from_errno(cutoff.result);
		}
		return NOTIFY_OK;
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
	case PM_POST_SUSPEND:
		spin_lock_irqsave(&cutoff.pm_lock, flags);
		cutoff.pm_blocked = false;
		spin_unlock_irqrestore(&cutoff.pm_lock, flags);
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

/**
 * cs35l43_cutoff_arm() - arm the cutoff before powering up the pair
 * @reset: the pair's reset descriptor, verified as output and high
 * @deadline_ns: absolute CLOCK_BOOTTIME deadline covering the transition
 *		 and the verified paired shutdown
 *
 * Return: 0 if armed, -EALREADY if the cutoff was already used since the
 * module was loaded, -EIO if it is latched, -EBUSY during a system sleep
 * transition, -ETIME if the deadline has already passed.
 */
int cs35l43_cutoff_arm(struct gpio_desc *reset, u64 deadline_ns)
{
	unsigned long flags;
	int ret = 0;

	if (!reset)
		return -EINVAL;

	spin_lock_irqsave(&cutoff.pm_lock, flags);
	if (cutoff.pm_blocked) {
		ret = -EBUSY;
	} else if (atomic_read(&cutoff.state) != CUTOFF_IDLE) {
		ret = cs35l43_cutoff_latched() ? -EIO : -EALREADY;
	} else if (ktime_get_boottime_ns() >= deadline_ns) {
		ret = -ETIME;
	} else {
		__module_get(THIS_MODULE);
		cutoff.reset = reset;
		cutoff.deadline = deadline_ns;
		atomic_set_release(&cutoff.state, CUTOFF_ARMED);
		hrtimer_start(&cutoff.timer, ns_to_ktime(deadline_ns), HRTIMER_MODE_ABS_HARD);
	}
	spin_unlock_irqrestore(&cutoff.pm_lock, flags);

	return ret;
}

/**
 * cs35l43_cutoff_disarm() - disarm after both sides were verified off
 *
 * Only call this after the paired shutdown verified both amplifiers off
 * and paused without any error. It never waits for the worker. At or after
 * the deadline it fires the cutoff itself, even if the timer is late.
 *
 * Return: 0 if disarmed, -ETIMEDOUT if the cutoff fired or was claimed.
 */
int cs35l43_cutoff_disarm(void)
{
	if (atomic_read_acquire(&cutoff.state) != CUTOFF_ARMED)
		return -ETIMEDOUT;
	if (ktime_get_boottime_ns() >= cutoff.deadline) {
		cutoff_claim("late disarm");
		return -ETIMEDOUT;
	}
	if (atomic_cmpxchg(&cutoff.state, CUTOFF_ARMED, CUTOFF_DONE) != CUTOFF_ARMED)
		return -ETIMEDOUT;

	/* An expiry running now cannot claim DONE. */
	hrtimer_try_to_cancel(&cutoff.timer);
	module_put(THIS_MODULE);
	return 0;
}

/**
 * cs35l43_cutoff_fire() - fire an armed cutoff now
 * @reason: static string for the log
 *
 * Non-blocking and lock-free; a no-op unless the cutoff is armed.
 */
void cs35l43_cutoff_fire(const char *reason)
{
	cutoff_claim(reason);
}

/**
 * cs35l43_cutoff_holds() - whether the cutoff owns the reset descriptor
 * @reset: descriptor to check
 *
 * The owner of the shared reset must not release @reset while this holds.
 */
bool cs35l43_cutoff_holds(const struct gpio_desc *reset)
{
	int state = atomic_read_acquire(&cutoff.state);

	return (state == CUTOFF_ARMED || state == CUTOFF_FIRING ||
		state == CUTOFF_LATCHED) && cutoff.reset == reset;
}

bool cs35l43_cutoff_latched(void)
{
	int state = atomic_read_acquire(&cutoff.state);

	return state == CUTOFF_FIRING || state == CUTOFF_LATCHED;
}

int cs35l43_cutoff_init(void)
{
	struct kthread_worker *worker;
	int ret;

	atomic_set(&cutoff.state, CUTOFF_IDLE);
	init_completion(&cutoff.fired);
	spin_lock_init(&cutoff.pm_lock);
	kthread_init_work(&cutoff.work, cutoff_work);
	hrtimer_setup(&cutoff.timer, cutoff_expired, CLOCK_BOOTTIME, HRTIMER_MODE_ABS_HARD);

	worker = kthread_run_worker(0, "cs35l43-cutoff");
	if (IS_ERR(worker))
		return PTR_ERR(worker);
	sched_set_fifo(worker->task);
	cutoff.worker = worker;

	cutoff.pm_nb.notifier_call = cutoff_pm_notify;
	ret = register_pm_notifier(&cutoff.pm_nb);
	if (ret) {
		kthread_destroy_worker(worker);
		cutoff.worker = NULL;
	}
	return ret;
}

/* An armed or latched cutoff holds a module reference, so it is unused here. */
void cs35l43_cutoff_exit(void)
{
	int state = atomic_read(&cutoff.state);

	WARN_ON(state != CUTOFF_IDLE && state != CUTOFF_DONE);
	unregister_pm_notifier(&cutoff.pm_nb);
	hrtimer_cancel(&cutoff.timer);
	kthread_destroy_worker(cutoff.worker);
}
