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
 *
 * A stream of unbounded length uses the guarded mode instead of a fixed
 * window. It is armed in STARTING with an absolute deadline before PUP.
 * Once the driver has confirmed both amplifiers on, it moves to LIVE, and
 * from then on only cs35l43_cutoff_renew() may move the deadline forward:
 * for the stream's generation, from a pair sample that began after the
 * previous renewal's, while the current deadline has not passed, to at
 * most the sample's begin plus its freshness span. A stuck sample, a
 * stuck bus or a stopped guard therefore lets the deadline pass. A stop
 * moves to STOPPING first, which ends every renewal, and brings the timer
 * forward to the shortened deadline itself. Only the verified paired
 * shutdown may disarm. The deadline, the phase and the timer are changed
 * only under guard_lock, so a renewal can never re-arm the timer to a
 * later expiry after a stop has shortened it.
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

enum cs35l43_cutoff_phase {
	GUARD_OFF,		/* a fixed window, or idle */
	GUARD_STARTING,		/* before the confirmed amplifier pair */
	GUARD_LIVE,		/* renewals allowed */
	GUARD_STOPPING,		/* no renewal; the deadline only shortens */
};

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
	/* Changed under guard_lock once armed; only renewals move it later. */
	u64 deadline;

	/* The guarded mode; the expiry decides under it as well. */
	raw_spinlock_t guard_lock;
	enum cs35l43_cutoff_phase phase;
	u64 generation;
	u64 floor;
	u64 last_begin;
	u64 armed_at;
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

/*
 * The timer is only ever started under guard_lock with the deadline
 * current at that moment. A renewal that moved the deadline later
 * restarted it; this expiry then only sees the deadline ahead and leaves
 * the restarted timer alone.
 */
static enum hrtimer_restart cutoff_expired(struct hrtimer *timer)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&cutoff.guard_lock, flags);
	if (ktime_get_boottime_ns() >= READ_ONCE(cutoff.deadline))
		cutoff_claim("deadline");
	raw_spin_unlock_irqrestore(&cutoff.guard_lock, flags);
	return HRTIMER_NORESTART;
}

/*
 * A sleep transition must never start with the cutoff armed, firing or
 * latched. A guarded stream refuses it and keeps playing, as does a disarm
 * in progress: the robust PM chain does not call a failed notifier back,
 * so nothing is blocked for those.
 * Otherwise fire an armed window, wait a bounded time for the edge, and
 * refuse the transition in every case where the cutoff was used without a
 * verified shutdown: the edge does not prove retention across sleep.
 */
static int cutoff_pm_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	unsigned long flags;
	bool busy;
	int state, ret;

	switch (action) {
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
	case PM_SUSPEND_PREPARE:
		spin_lock_irqsave(&cutoff.pm_lock, flags);
		/*
		 * A guarded stream or a disarm deciding on another CPU refuses
		 * the transition before anything is blocked: a failed notifier
		 * is not called back, so pm_blocked would never be cleared.
		 */
		raw_spin_lock(&cutoff.guard_lock);
		state = atomic_read(&cutoff.state);
		busy = state == CUTOFF_DISARMING ||
		       (state == CUTOFF_ARMED && cutoff.phase != GUARD_OFF);
		if (busy) {
			raw_spin_unlock(&cutoff.guard_lock);
			spin_unlock_irqrestore(&cutoff.pm_lock, flags);
			return notifier_from_errno(-EBUSY);
		}
		/* Still under guard_lock: a disarm cannot decide in between. */
		cutoff.pm_blocked = true;
		cutoff_claim("system sleep");
		raw_spin_unlock(&cutoff.guard_lock);
		spin_unlock_irqrestore(&cutoff.pm_lock, flags);

		state = atomic_read_acquire(&cutoff.state);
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
static int cutoff_arm(struct gpio_desc *reset, u64 deadline_ns,
		      enum cs35l43_cutoff_phase phase, u64 generation)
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
		raw_spin_lock(&cutoff.guard_lock);
		WRITE_ONCE(cutoff.deadline, deadline_ns);
		cutoff.phase = phase;
		cutoff.generation = generation;
		cutoff.last_begin = 0;
		cutoff.armed_at = ktime_get_boottime_ns();
		atomic_set_release(&cutoff.state, CUTOFF_ARMED);
		hrtimer_start(&cutoff.timer, ns_to_ktime(deadline_ns), HRTIMER_MODE_ABS_HARD);
		raw_spin_unlock(&cutoff.guard_lock);
	}
	spin_unlock_irqrestore(&cutoff.pm_lock, flags);

	return ret;
}

int cs35l43_cutoff_arm(struct gpio_desc *reset, u64 deadline_ns)
{
	return cutoff_arm(reset, deadline_ns, GUARD_OFF, 0);
}

/**
 * cs35l43_cutoff_guard() - arm the guarded mode before powering up the pair
 * @reset: as for cs35l43_cutoff_arm()
 * @generation: the stream generation the guard belongs to
 * @deadline_ns: absolute CLOCK_BOOTTIME deadline for the start, up to the
 *		 confirmed amplifier pair, independent of any later renewal
 *
 * Return: as cs35l43_cutoff_arm().
 */
int cs35l43_cutoff_guard(struct gpio_desc *reset, u64 generation, u64 deadline_ns)
{
	return cutoff_arm(reset, deadline_ns, GUARD_STARTING, generation);
}

/**
 * cs35l43_cutoff_live() - the amplifier pair of @generation is confirmed on
 * @generation: the generation given to cs35l43_cutoff_guard()
 * @since: BOOTTIME before the first read of the sample that confirmed the
 *	pair; no renewal may use a sample that began earlier
 *
 * Return: 0, -ECANCELED if the cutoff is not armed in STARTING for
 * @generation or its start deadline has passed, or -ESTALE if @since lies
 * before the arm or in the future.
 */
int cs35l43_cutoff_live(u64 generation, u64 since)
{
	unsigned long flags;
	int ret = -ECANCELED;

	raw_spin_lock_irqsave(&cutoff.guard_lock, flags);
	if (atomic_read_acquire(&cutoff.state) == CUTOFF_ARMED &&
	    cutoff.phase == GUARD_STARTING && cutoff.generation == generation &&
	    ktime_get_boottime_ns() < cutoff.deadline) {
		if (since < cutoff.armed_at || since > ktime_get_boottime_ns()) {
			ret = -ESTALE;
		} else {
			cutoff.phase = GUARD_LIVE;
			/* No sample that began before the confirming one may renew. */
			cutoff.floor = since;
			cutoff.last_begin = 0;
			ret = 0;
		}
	}
	raw_spin_unlock_irqrestore(&cutoff.guard_lock, flags);
	return ret;
}

/**
 * cs35l43_cutoff_renew() - move the deadline forward after a fresh pair sample
 * @generation: the stream generation the sample belongs to
 * @begin: BOOTTIME taken before the first read of the sample
 * @span: how long the sample stays fresh
 *
 * The sample must have begun no earlier than the confirmed pair, after the
 * previous renewal's sample (equal is late) and not in the future; the
 * current deadline must not have passed and the sample must still be
 * fresh now. The deadline becomes at most @begin + @span and
 * never moves earlier here.
 *
 * Return: 0, -ECANCELED if not LIVE for @generation (a stop or a trip came
 * first), -ESTALE for a sample not newer than the confirmed pair or the
 * last renewal, or from the future, -ETIME if the
 * deadline or the sample's freshness has passed.
 */
int cs35l43_cutoff_renew(u64 generation, u64 begin, u64 span)
{
	unsigned long flags;
	u64 now, limit;
	int ret = 0;

	raw_spin_lock_irqsave(&cutoff.guard_lock, flags);
	now = ktime_get_boottime_ns();
	limit = begin + span;
	if (atomic_read_acquire(&cutoff.state) != CUTOFF_ARMED ||
	    cutoff.phase != GUARD_LIVE || cutoff.generation != generation) {
		ret = -ECANCELED;
	} else if (begin < cutoff.floor || begin <= cutoff.last_begin || begin > now) {
		ret = -ESTALE;
	} else if (now >= cutoff.deadline || now >= limit || limit < begin) {
		ret = -ETIME;
	} else {
		cutoff.last_begin = begin;
		if (limit > cutoff.deadline) {
			WRITE_ONCE(cutoff.deadline, limit);
			hrtimer_start(&cutoff.timer, ns_to_ktime(limit), HRTIMER_MODE_ABS_HARD);
		}
	}
	raw_spin_unlock_irqrestore(&cutoff.guard_lock, flags);
	return ret;
}

/**
 * cs35l43_cutoff_stopping() - a controlled stop of the guarded stream begins
 * @span: time allowed from now for the verified paired shutdown
 *
 * Ends renewals before the caller cancels its guard or takes any lock the
 * guard needs, and brings the timer forward to min(deadline, now + @span).
 * Never extends. A no-op unless armed in STARTING or LIVE.
 */
void cs35l43_cutoff_stopping(u64 span)
{
	unsigned long flags;
	u64 limit;

	raw_spin_lock_irqsave(&cutoff.guard_lock, flags);
	if (atomic_read_acquire(&cutoff.state) == CUTOFF_ARMED &&
	    (cutoff.phase == GUARD_STARTING || cutoff.phase == GUARD_LIVE)) {
		cutoff.phase = GUARD_STOPPING;
		limit = ktime_get_boottime_ns() + span;
		if (limit < cutoff.deadline) {
			WRITE_ONCE(cutoff.deadline, limit);
			hrtimer_start(&cutoff.timer, ns_to_ktime(limit), HRTIMER_MODE_ABS_HARD);
		}
	}
	raw_spin_unlock_irqrestore(&cutoff.guard_lock, flags);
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
	raw_spin_lock_irqsave(&cutoff.guard_lock, flags);
	if (atomic_cmpxchg(&cutoff.state, CUTOFF_ARMED, CUTOFF_DISARMING) != CUTOFF_ARMED) {
		raw_spin_unlock_irqrestore(&cutoff.guard_lock, flags);
		return -ETIMEDOUT;
	}
	/* A guarded stream disarms only from a stop, never while LIVE. */
	done = ktime_get_boottime_ns() < min(limit, cutoff.deadline) &&
	       (cutoff.phase == GUARD_OFF || cutoff.phase == GUARD_STOPPING);
	if (!done && atomic_cmpxchg(&cutoff.state, CUTOFF_DISARMING, CUTOFF_FIRING) ==
		     CUTOFF_DISARMING) {
		cutoff.reason = "late disarm";
		kthread_queue_work(cutoff.worker, &cutoff.work);
	}
	raw_spin_unlock_irqrestore(&cutoff.guard_lock, flags);
	if (!done)
		return -ETIMEDOUT;

	/*
	 * Stay DISARMING while the timer is cancelled: an expiry running now
	 * claims nothing, and a trip meanwhile still wins.
	 */
	hrtimer_cancel(&cutoff.timer);
	raw_spin_lock_irqsave(&cutoff.guard_lock, flags);
	cutoff.phase = GUARD_OFF;
	raw_spin_unlock_irqrestore(&cutoff.guard_lock, flags);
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
 * stop that only ends the current window. A controlled stop of a guarded
 * stream uses cs35l43_cutoff_stopping() instead.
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

	return atomic_read_acquire(&cutoff.state) == CUTOFF_ARMED &&
	       now < READ_ONCE(cutoff.deadline);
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
	raw_spin_lock_init(&cutoff.guard_lock);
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
