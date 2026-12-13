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
 * Each window is armed from IDLE with its own absolute deadline that is
 * never extended. It ends either in IDLE again (verified off before the
 * deadline; the timer is cancelled synchronously first, so an expiry of
 * an earlier window can never meet a later one) or in LATCHED. The pair's
 * owner hands the reset descriptor over at join, so a fault outside a
 * window can trip the cutoff too. A latched cutoff keeps the reset
 * descriptor and a reference on this module, so the line is never
 * released or pulsed high again before the next boot. It also refuses
 * system sleep: a verified edge does not show that the line and both
 * amplifiers stay in reset across a sleep transition.
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/irqflags.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>

#include "cs35l43-cutoff.h"

/* Bound for a sleep transition waiting on a firing edge, then it is refused. */
#define CUTOFF_PM_WAIT_MS	100

enum cs35l43_cutoff_state {
	CUTOFF_IDLE,
	CUTOFF_ARMED,
	CUTOFF_DISARMING,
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

	/*
	 * Orders arming against the start of a system sleep transition and
	 * a trip from IDLE against the owner taking the descriptor back.
	 */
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

/*
 * Fire from IDLE, ARMED or DISARMING. The module reference taken with the
 * descriptor keeps the line owned; IDLE is claimed under pm_lock so that
 * the owner cannot take the descriptor back at the same time.
 */
static void cutoff_trip(const char *reason)
{
	unsigned long flags;
	int state;

	for (;;) {
		state = atomic_read_acquire(&cutoff.state);
		switch (state) {
		case CUTOFF_ARMED:
		case CUTOFF_DISARMING:
			if (atomic_cmpxchg(&cutoff.state, state, CUTOFF_FIRING) != state)
				continue;
			cutoff.reason = reason;
			kthread_queue_work(cutoff.worker, &cutoff.work);
			return;
		case CUTOFF_IDLE:
			spin_lock_irqsave(&cutoff.pm_lock, flags);
			if (!cutoff.reset) {
				spin_unlock_irqrestore(&cutoff.pm_lock, flags);
				return;
			}
			if (atomic_cmpxchg(&cutoff.state, CUTOFF_IDLE, CUTOFF_FIRING) !=
			    CUTOFF_IDLE) {
				spin_unlock_irqrestore(&cutoff.pm_lock, flags);
				continue;
			}
			cutoff.reason = reason;
			kthread_queue_work(cutoff.worker, &cutoff.work);
			spin_unlock_irqrestore(&cutoff.pm_lock, flags);
			return;
		default:
			return;
		}
	}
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
 * A sleep transition must never start with the cutoff armed, firing or
 * latched. Fire an armed cutoff, wait a bounded time for the edge, and
 * refuse the transition in every case where the cutoff was used without a
 * verified shutdown: the edge does not prove retention across sleep.
 */
static int cutoff_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	unsigned long flags;
	int state, ret;

	switch (action) {
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
	case PM_SUSPEND_PREPARE:
		spin_lock_irqsave(&cutoff.pm_lock, flags);
		cutoff.pm_blocked = true;
		cutoff_claim("system sleep");
		spin_unlock_irqrestore(&cutoff.pm_lock, flags);

		state = atomic_read_acquire(&cutoff.state);
		/* A disarm deciding on another CPU: refuse rather than wait for it. */
		if (state == CUTOFF_DISARMING)
			return notifier_from_errno(-EBUSY);
		if (state != CUTOFF_FIRING && state != CUTOFF_LATCHED)
			return NOTIFY_OK;
		if (!wait_for_completion_timeout(&cutoff.fired,
						 msecs_to_jiffies(CUTOFF_PM_WAIT_MS)))
			ret = -ETIMEDOUT;
		else
			ret = cutoff.result ?: -EBUSY;
		return notifier_from_errno(ret);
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
 * Return: 0 if armed, -EINVAL if @reset is not the descriptor handed over
 * at join, -EIO if latched, -EBUSY during a system sleep transition or
 * while another window is open, -ETIME if the deadline has already passed.
 */
int cs35l43_cutoff_arm(struct gpio_desc *reset, u64 deadline_ns)
{
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&cutoff.pm_lock, flags);
	if (!reset || reset != cutoff.reset) {
		ret = -EINVAL;
	} else if (cutoff.pm_blocked) {
		ret = -EBUSY;
	} else if (atomic_read(&cutoff.state) != CUTOFF_IDLE) {
		ret = cs35l43_cutoff_latched() ? -EIO : -EBUSY;
	} else if (ktime_get_boottime_ns() >= deadline_ns) {
		ret = -ETIME;
	} else {
		cutoff.deadline = deadline_ns;
		atomic_set_release(&cutoff.state, CUTOFF_ARMED);
		hrtimer_start(&cutoff.timer, ns_to_ktime(deadline_ns), HRTIMER_MODE_ABS_HARD);
	}
	spin_unlock_irqrestore(&cutoff.pm_lock, flags);

	return ret;
}

/**
 * cs35l43_cutoff_disarm() - disarm after both sides were verified off
 * @limit: an earlier BOOTTIME limit than the armed deadline, or U64_MAX
 *
 * Only call this after the paired shutdown verified both amplifiers off
 * and paused without any error, from process context. It never waits for
 * the worker. The time is sampled only after the cutoff is exclusively
 * taken, so a disarm that is delayed past the deadline or @limit fires the
 * cutoff itself, even if the timer is late. A trip while deciding wins.
 * The timer is cancelled synchronously before IDLE is published, so no
 * expiry of this window can run once a later window is armed.
 *
 * Return: 0 if disarmed, -ETIMEDOUT if the cutoff fired or was claimed.
 */
int cs35l43_cutoff_disarm(u64 limit)
{
	unsigned long flags;
	bool done;

	might_sleep();
	local_irq_save(flags);
	if (atomic_cmpxchg(&cutoff.state, CUTOFF_ARMED, CUTOFF_DISARMING) != CUTOFF_ARMED) {
		local_irq_restore(flags);
		return -ETIMEDOUT;
	}
	done = ktime_get_boottime_ns() < min(limit, cutoff.deadline);
	if (!done && atomic_cmpxchg(&cutoff.state, CUTOFF_DISARMING, CUTOFF_FIRING) ==
		     CUTOFF_DISARMING) {
		cutoff.reason = "late disarm";
		kthread_queue_work(cutoff.worker, &cutoff.work);
	}
	local_irq_restore(flags);
	if (!done)
		return -ETIMEDOUT;

	/*
	 * Stay DISARMING while the timer is cancelled: an expiry running now
	 * claims nothing, and a trip meanwhile still wins.
	 */
	hrtimer_cancel(&cutoff.timer);
	if (atomic_cmpxchg(&cutoff.state, CUTOFF_DISARMING, CUTOFF_IDLE) != CUTOFF_DISARMING)
		return -ETIMEDOUT;
	return 0;
}

/**
 * cs35l43_cutoff_set_reset() - hand the pair's reset descriptor over or back
 * @reset: the verified-high descriptor at join, or NULL at the last leave
 *
 * Handing a descriptor over takes a reference on this module, which is
 * given back only when it is successfully taken back. A latched cutoff
 * therefore keeps the module, and the line low, until reboot; the module
 * cannot be unloaded while the pair owns the line.
 *
 * Return: 0, -ENODEV if the module is going away, -EBUSY if a descriptor
 * is already handed over or the cutoff is not idle (it then keeps the line).
 */
int cs35l43_cutoff_set_reset(struct gpio_desc *reset)
{
	struct gpio_desc *prev;
	unsigned long flags;
	int ret = 0;

	if (reset && !try_module_get(THIS_MODULE))
		return -ENODEV;

	spin_lock_irqsave(&cutoff.pm_lock, flags);
	if (atomic_read(&cutoff.state) != CUTOFF_IDLE || (reset && cutoff.reset)) {
		ret = -EBUSY;
	} else {
		prev = cutoff.reset;
		cutoff.reset = reset;
		reset = prev;
	}
	spin_unlock_irqrestore(&cutoff.pm_lock, flags);

	/*
	 * A failed handover drops its own reference; a successful take-back
	 * leaves the previous descriptor in @reset and drops the handover's.
	 */
	if (reset)
		module_put(THIS_MODULE);
	return ret;
}

/**
 * cs35l43_cutoff_fire() - fire an armed cutoff now
 * @reason: static string for the log
 *
 * Non-blocking and lock-free; a no-op unless the cutoff is armed. Use it
 * where the pair is known to be off outside a window, such as a stream
 * stop that only ends the current window.
 */
void cs35l43_cutoff_fire(const char *reason)
{
	cutoff_claim(reason);
}

/**
 * cs35l43_cutoff_trip() - fire now, inside or outside a window
 * @reason: static string for the log
 *
 * For faults: fires from IDLE, ARMED or DISARMING and latches. Non-blocking.
 */
void cs35l43_cutoff_trip(const char *reason)
{
	cutoff_trip(reason);
}

/**
 * cs35l43_cutoff_armed() - whether the pair may still be changed
 *
 * True only while the cutoff is armed and its deadline has not passed.
 * Check it before every change to the amplifiers after arming.
 */
bool cs35l43_cutoff_armed(void)
{
	/* Time first: a claim while the time is sampled is still seen. */
	u64 now = ktime_get_boottime_ns();

	return atomic_read_acquire(&cutoff.state) == CUTOFF_ARMED && now < cutoff.deadline;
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

/* A handed-over descriptor holds a module reference, so it is unused here. */
void cs35l43_cutoff_exit(void)
{
	WARN_ON(atomic_read(&cutoff.state) != CUTOFF_IDLE);
	unregister_pm_notifier(&cutoff.pm_nb);
	hrtimer_cancel(&cutoff.timer);
	kthread_destroy_worker(cutoff.worker);
}
