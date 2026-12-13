// SPDX-License-Identifier: GPL-2.0
/*
 * cs35l43-tone.c -- watch for the Rango test tone window
 *
 * The reset cutoff (cs35l43-cutoff.c) bounds the whole powered trial with
 * one absolute deadline. This watch adds the shorter obligations of the
 * single test tone: the paired amplifier sequence, fresh microphone and
 * EP1 progress, the fixed tone schedule and the paired shutdown. Whenever
 * the earliest open obligation passes, it fires the cutoff.
 *
 * Producers (the card's EP1 and capture paths, and the codec's amplifier
 * sequence) report events under a raw spinlock that covers only this
 * bookkeeping; no bus transfer, sample copy or stream lock is taken under
 * it. Every event first checks the obligation that was open before it. An
 * event at or after that limit fails, and only real progress moves a
 * producer's own limit. The published limit is the minimum over all open
 * obligations.
 *
 * The timer is the only part that does not depend on any producer making
 * progress, including a codec blocked in an SPI transfer. It reads only the
 * published limit, the trip flag and the stream generation, takes no lock
 * and calls the lock-free cs35l43_cutoff_fire(). It re-arms itself at the
 * earlier of the limit and 100 us from now; events never program it, so
 * no event can race the callback into a later expiry. A shortened limit is
 * therefore recognized within 100 us plus timer latency. This bounds
 * detection, not the physical reset edge.
 *
 * The watch runs once per window and only while the cutoff is armed: it
 * starts right after a successful arm, before the first PUP, and
 * cs35l43_tone_close() stops it before the cutoff may be disarmed. The
 * card's next run, once every stream of the last one is closed and its
 * pump joined, makes it ready for the next window; a trip never resets,
 * the cutoff has latched.
 */

#include <linux/atomic.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/hrtimer.h>
#include <linux/minmax.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>

#include "cs35l43-cutoff.h"
#include "cs35l43-tone.h"

#define TONE_MS			1000000ULL
/* Amplifier sequence from the pre-PUP arm sample (t0) and from t0. */
#define TONE_T0_NS		(30 * TONE_MS)
#define TONE_RIGHT_NS		4500000ULL
#define TONE_BOTH_NS		8500000ULL
#define TONE_SLOT_NS		(5 * TONE_MS)
/* Progress limits from the silent v22e duplex trace (C-TRACE.md). */
#define TONE_PDM_NS		(10 * TONE_MS)
#define TONE_EP1_NS		(20 * TONE_MS)
#define TONE_AGE_NS		TONE_MS
#define TONE_FIRST_NS		(60 * TONE_MS)
#define TONE_END_NS		(563 * TONE_MS)
#define TONE_OFF_NS		(5 * TONE_MS)
#define TONE_OFF_ABS_NS		(670 * TONE_MS)
#define TONE_FINAL_NS		(690 * TONE_MS)
#define TONE_POLL_NS		100000ULL

#define TONE_LEAD		(7 * CS35L43_TONE_PERIOD)
#define TONE_RING		(8 * CS35L43_TONE_PERIOD)
#define TONE_TARGET		(CS35L43_TONE_FRAMES + CS35L43_TONE_TAIL)
/* One quantum plus 2 ms, as frames * 1e6 against 48 frames per ms. */
#define TONE_BURST		(576LL * 1000000)

enum tone_phase {
	TONE_ARMED,		/* watch running, before t0 */
	TONE_LEFT,		/* t0 taken, until the right write returns */
	TONE_RIGHT_DONE,	/* until both outputs are confirmed */
	TONE_SLOTS,		/* fixed 5 ms pair slots */
};

static struct {
	raw_spinlock_t lock;
	struct hrtimer timer;
	atomic64_t *generation;
	/* Read by the timer without the lock. */
	atomic64_t limit;
	atomic_t trip;
	u64 epoch;

	/* Before the watch runs, a bad event only makes start refuse. */
	bool live, done, broken;
	enum tone_phase phase;
	u64 arm, t0, pair_due;

	/* EP1 consumption, in frames since prepare. */
	u64 rd, read_begin, read_at, advanced;
	/* EP1 publication, in frames since prepare. */
	u64 wr, wrote;
	bool pending, pending_tone;
	unsigned int pending_index;
	/* Tone schedule. */
	u64 base, marker, tail, off_due, off;
	s64 lower, upper;
	/* Microphone delivery. */
	u64 captured, pdm_begin;
	/* The card ends the capture at this BOOTTIME; 0 while none runs. */
	u64 capture_end;
} tone;

static void tone_trip(const char *reason)
{
	atomic_set(&tone.trip, 1);
	cs35l43_cutoff_fire(reason);
}

static enum hrtimer_restart tone_expired(struct hrtimer *timer)
{
	u64 limit = atomic64_read(&tone.limit);
	u64 now = ktime_get_boottime_ns();

	if (atomic_read(&tone.trip))
		return HRTIMER_NORESTART;
	if (now >= limit || atomic64_read(tone.generation) != READ_ONCE(tone.epoch)) {
		tone_trip("tone watch");
		return HRTIMER_NORESTART;
	}
	hrtimer_set_expires(timer, ns_to_ktime(min(limit, now + TONE_POLL_NS)));
	return HRTIMER_RESTART;
}

/* The earliest open obligation. Called with the lock held. */
static u64 tone_due(void)
{
	u64 due = tone.arm + TONE_FINAL_NS;

	if (tone.off)
		return due;
	/* The microphone stays an obligation until the verified off. */
	due = min(due, tone.pdm_begin + TONE_PDM_NS);
	if (tone.tail)
		return min(due, tone.off_due);
	due = min(due, tone.pair_due);
	due = min(due, tone.advanced + TONE_EP1_NS);
	due = min(due, tone.wrote + TONE_EP1_NS);
	return min(due, tone.arm + (tone.marker ? TONE_END_NS : TONE_FIRST_NS));
}

/* Fail at or after the obligation that was open before this event. */
static int tone_fail(void)
{
	tone_trip("tone obligation");
	return -ETIMEDOUT;
}

static int tone_live_check(u64 now)
{
	if (atomic_read(&tone.trip))
		return -ECANCELED;
	if (now >= atomic64_read(&tone.limit) ||
	    atomic64_read(tone.generation) != tone.epoch || !cs35l43_cutoff_armed())
		return tone_fail();
	return 0;
}

static int tone_publish(u64 now)
{
	u64 due = tone_due();

	if (now >= due)
		return tone_fail();
	atomic64_set(&tone.limit, due);
	return 0;
}

static int tone_read(u64 now, u64 before, u64 frames)
{
	s64 lo, hi;

	if (frames < tone.rd || frames > tone.wr)
		return -EIO;
	if (tone.live) {
		if (before > now || now - before > TONE_AGE_NS || before < tone.read_at ||
		    (frames != tone.rd && frames - tone.rd != CS35L43_TONE_PERIOD))
			return -EIO;
		if (tone.marker && !tone.tail) {
			if (frames > tone.base + TONE_TARGET)
				return -EIO;
			lo = (s64)(frames - tone.base) * 1000000 - 48 * (s64)(now - tone.arm);
			hi = (s64)(frames - tone.base) * 1000000 - 48 * (s64)(before - tone.arm);
			if (lo - tone.upper > TONE_BURST || tone.lower - hi > TONE_BURST)
				return -EIO;
			tone.lower = max(tone.lower, lo);
			tone.upper = min(tone.upper, hi);
			if (frames == tone.base + TONE_TARGET) {
				tone.tail = now;
				tone.off_due = min3(tone.pair_due, now + TONE_OFF_NS,
						    tone.arm + TONE_OFF_ABS_NS);
			}
		}
	}
	if (frames > tone.rd)
		tone.advanced = now;
	tone.rd = frames;
	tone.read_begin = before;
	tone.read_at = now;
	return 0;
}

/* Return the first tone frame index plus one, or zero for silence. */
static int tone_reserve(u64 now, u64 frames)
{
	if (tone.pending)
		return -EIO;
	tone.pending = true;
	tone.pending_tone = false;
	tone.pending_index = 0;
	if (!tone.live)
		return 0;
	if (frames != CS35L43_TONE_PERIOD)
		return -EIO;
	if (tone.phase != TONE_SLOTS || tone.tail)
		return 0;
	if (tone.marker) {
		if (tone.wr - tone.base >= CS35L43_TONE_FRAMES)
			return 0;
		tone.pending_tone = true;
		tone.pending_index = tone.wr - tone.base + 1;
		return tone.pending_index;
	}
	/* The first tone write enters a ring holding exactly seven periods. */
	if (tone.wr - tone.rd != TONE_LEAD || now - tone.read_begin > TONE_AGE_NS)
		return 0;
	tone.pending_tone = true;
	tone.pending_index = 1;
	return 1;
}

/*
 * Right before the ring write of a granted tone period: the watch must
 * still be live with exactly this grant pending, and the first tone
 * period still needs a read at most 1 ms old. Anything else fires.
 */
static int tone_write_tone(u64 now, u64 index)
{
	int ret;

	if (!tone.live || tone.off || tone.done)
		return -ECANCELED;
	ret = tone_live_check(now);
	if (ret)
		return ret;
	if (!tone.pending || !tone.pending_tone || index != tone.pending_index ||
	    (!tone.marker && now - tone.read_begin > TONE_AGE_NS))
		return tone_fail();
	return 0;
}

static int tone_commit(u64 now, u64 before, u64 frames)
{
	if (!tone.pending || frames <= tone.wr)
		return -EIO;
	if (tone.live) {
		if (frames - tone.wr != CS35L43_TONE_PERIOD || frames - tone.rd > TONE_RING ||
		    before > now || now - before > TONE_AGE_NS)
			return -EIO;
		if (tone.pending_tone && !tone.marker) {
			if (now - tone.read_begin > TONE_AGE_NS)
				return -EIO;
			tone.marker = now;
			tone.base = tone.wr;
			tone.lower = (s64)(tone.rd - tone.base) * 1000000 -
				     48 * (s64)(tone.read_at - tone.arm);
			tone.upper = (s64)(tone.rd - tone.base) * 1000000 -
				     48 * (s64)(tone.read_begin - tone.arm);
		}
		if (tone.marker &&
		    tone.pending_tone != (tone.wr - tone.base < CS35L43_TONE_FRAMES))
			return -EIO;
	}
	tone.wr = frames;
	tone.wrote = now;
	tone.pending = false;
	return 0;
}

static int tone_pdm(u64 before, u64 frames)
{
	/* A late delivery is rejected before it may refresh the limit. */
	if (frames <= tone.captured || (tone.live && (before < tone.pdm_begin ||
	    before - tone.pdm_begin >= TONE_PDM_NS)))
		return -EIO;
	tone.captured = frames;
	tone.pdm_begin = before;
	return 0;
}

/* A new card run restarts the accounting. */
static void tone_reset(void)
{
	tone.done = false;
	tone.phase = TONE_ARMED;
	tone.arm = tone.t0 = tone.pair_due = 0;
	tone.base = tone.marker = tone.tail = tone.off_due = tone.off = 0;
	tone.lower = tone.upper = 0;
	tone.pending_index = 0;
	tone.rd = tone.read_begin = tone.read_at = tone.advanced = 0;
	tone.wr = tone.wrote = 0;
	tone.pending = tone.pending_tone = false;
	tone.captured = tone.pdm_begin = 0;
	tone.broken = false;
}

/**
 * cs35l43_tone_event() - report one card event to the tone watch
 * @event: what happened
 * @before: BOOTTIME taken before the ring access (READ, COMMIT, PDM)
 * @frames: absolute frame count of the event's stream, the frames about
 *	    to be published (RESERVE), or the grant RESERVE returned (WRITE)
 *
 * Never blocks and never waits for the codec.
 *
 * Return: for RESERVE, zero for silence or the first tone frame index plus
 * one; otherwise zero. A negative error means the stream must stop now: the
 * watch has already fired the cutoff.
 */
int cs35l43_tone_event(enum cs35l43_tone_event event, u64 before, u64 frames)
{
	unsigned long flags;
	u64 now;
	int ret;

	raw_spin_lock_irqsave(&tone.lock, flags);
	now = ktime_get_boottime_ns();
	/*
	 * Only a new run restarts the accounting: after a stop the capture
	 * pump may still deliver until its stream is closed and joined.
	 */
	if (event == CS35L43_TONE_BEGIN) {
		if (tone.live) {
			ret = tone_fail();
		} else {
			if (!atomic_read(&tone.trip))
				tone_reset();
			tone.capture_end = 0;
			ret = 0;
		}
		goto out;
	}
	if (event == CS35L43_TONE_CAPTURE) {
		tone.capture_end = frames;
		/* A capture ending inside an open window fails it. */
		ret = !frames && tone.live && !tone.off ? tone_fail() : 0;
		goto out;
	}
	/* A granted tone period is checked even after the watch ended. */
	if (event == CS35L43_TONE_WRITE && frames) {
		ret = tone_write_tone(now, frames);
		if (!ret)
			ret = tone_publish(now) ? -ETIMEDOUT : 0;
		goto out;
	}
	if (tone.done) {
		ret = 0;
		goto out;
	}
	if (tone.live && !tone.off) {
		ret = tone_live_check(now);
		if (ret)
			goto out;
	}

	switch (event) {
	case CS35L43_TONE_READ:
		ret = tone_read(now, before, frames);
		break;
	case CS35L43_TONE_RESERVE:
		ret = tone_reserve(now, frames);
		break;
	case CS35L43_TONE_WRITE:
		/* Right before the ring write of silence: still pending. */
		ret = tone.pending && !tone.pending_tone ? 0 : -EIO;
		break;
	case CS35L43_TONE_COMMIT:
		ret = tone_commit(now, before, frames);
		break;
	case CS35L43_TONE_PDM:
		ret = tone_pdm(before, frames);
		break;
	case CS35L43_TONE_CLOSE:
		/* A stream stop while the tone is pending ends it as a failure. */
		if (!tone.live) {
			ret = 0;
			goto out;
		}
		ret = -ECANCELED;
		break;
	default:
		ret = -EIO;
		break;
	}

	if (!tone.live) {
		if (ret < 0)
			tone.broken = true;
		ret = max(ret, 0);
	} else if (tone.off) {
		/* After the verified off only zeros are published. */
		ret = 0;
	} else if (ret < 0) {
		ret = tone_fail();
	} else if (tone_publish(now)) {
		ret = -ETIMEDOUT;
	}
out:
	raw_spin_unlock_irqrestore(&tone.lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(cs35l43_tone_event);

/*
 * Fresh microphone, EP1 read and EP1 write progress, nothing pending, and
 * the capture runs past the latest end of a window starting at @start.
 */
static bool tone_ready_locked(u64 now, u64 start)
{
	return !tone.live && !tone.done && !tone.broken && !tone.pending &&
	       !atomic_read(&tone.trip) &&
	       tone.capture_end > max(start, now) + TONE_FINAL_NS &&
	       tone.pdm_begin && now < tone.pdm_begin + TONE_PDM_NS &&
	       tone.advanced && now < tone.advanced + TONE_EP1_NS &&
	       tone.wrote && now < tone.wrote + TONE_EP1_NS;
}

/**
 * cs35l43_tone_ready() - whether a window could start at @start
 * @start: the latest BOOTTIME the window's cutoff would be armed
 *
 * Checked at the arm and again right before the cutoff is armed, so that
 * a missing card stream or an ending capture refuses the window instead
 * of latching the reset line.
 */
int cs35l43_tone_ready(u64 start)
{
	unsigned long flags;
	bool ready;

	raw_spin_lock_irqsave(&tone.lock, flags);
	ready = tone_ready_locked(ktime_get_boottime_ns(), start);
	raw_spin_unlock_irqrestore(&tone.lock, flags);
	return ready ? 0 : -EAGAIN;
}

/**
 * cs35l43_tone_start() - start the watch right after the cutoff was armed
 * @arm: the pre-PUP BOOTTIME sample the cutoff deadline was derived from
 * @generation: the stream generation; any change fires the cutoff
 *
 * Requires fresh microphone, EP1 read and EP1 write progress already
 * reported in this generation.
 */
int cs35l43_tone_start(u64 arm, atomic64_t *generation)
{
	unsigned long flags;
	int ret = 0;

	raw_spin_lock_irqsave(&tone.lock, flags);
	if (!tone_ready_locked(ktime_get_boottime_ns(), arm)) {
		ret = -EBUSY;
		goto out;
	}
	tone.arm = arm;
	tone.generation = generation;
	tone.epoch = atomic64_read(generation);
	tone.phase = TONE_ARMED;
	tone.pair_due = arm + TONE_T0_NS;
	if (tone_publish(ktime_get_boottime_ns())) {
		ret = -ETIMEDOUT;
		goto out;
	}
	tone.live = true;
	hrtimer_start(&tone.timer, ns_to_ktime(ktime_get_boottime_ns() + TONE_POLL_NS),
		      HRTIMER_MODE_ABS_HARD);
out:
	raw_spin_unlock_irqrestore(&tone.lock, flags);
	return ret;
}

/**
 * cs35l43_tone_step() - commit one step of the paired amplifier sequence
 * @step: the step that just completed
 * @begin: for CS35L43_TONE_T0 the time of t0, for CS35L43_TONE_SLOT the
 *	   time the pair sample began
 *
 * Return: 0, 1 once the tone's tail has been consumed (switch off now and
 * commit no further step), or a negative error after which the cutoff fired.
 */
int cs35l43_tone_step(enum cs35l43_tone_step step, u64 begin)
{
	unsigned long flags;
	u64 now;
	int ret;

	raw_spin_lock_irqsave(&tone.lock, flags);
	now = ktime_get_boottime_ns();
	if (!tone.live || tone.off) {
		ret = -EINVAL;
		goto fail;
	}
	ret = tone_live_check(now);
	if (ret)
		goto out;
	if (tone.tail) {
		ret = 1;
		goto out;
	}
	switch (step) {
	case CS35L43_TONE_T0:
		if (tone.phase != TONE_ARMED || begin < tone.arm || begin > now)
			goto bad;
		tone.phase = TONE_LEFT;
		tone.t0 = begin;
		tone.pair_due = begin + TONE_RIGHT_NS;
		break;
	case CS35L43_TONE_RIGHT:
		if (tone.phase != TONE_LEFT)
			goto bad;
		tone.phase = TONE_RIGHT_DONE;
		tone.pair_due = tone.t0 + TONE_BOTH_NS;
		break;
	case CS35L43_TONE_ANCHOR:
		if (tone.phase != TONE_RIGHT_DONE)
			goto bad;
		tone.phase = TONE_SLOTS;
		tone.pair_due = now + TONE_SLOT_NS;
		break;
	case CS35L43_TONE_SLOT:
		/* Exactly the next slot: the sample began inside it. */
		if (tone.phase != TONE_SLOTS || begin < tone.pair_due - TONE_SLOT_NS ||
		    begin > now)
			goto bad;
		tone.pair_due += TONE_SLOT_NS;
		break;
	default:
		goto bad;
	}
	ret = tone_publish(now);
	goto out;
bad:
	ret = -EIO;
fail:
	if (tone.live && !tone.off)
		ret = tone_fail();
out:
	raw_spin_unlock_irqrestore(&tone.lock, flags);
	return ret;
}

/**
 * cs35l43_tone_slot() - the window of the next pair slot
 * @start: earliest time a sample counting for the slot may begin
 * @end: the slot's end, before which the sample must be committed
 *
 * Return: 0, 1 once the tail has been consumed, or a negative error.
 */
int cs35l43_tone_slot(u64 *start, u64 *end)
{
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&tone.lock, flags);
	if (!tone.live || tone.off || tone.phase != TONE_SLOTS) {
		ret = -EINVAL;
	} else {
		ret = tone_live_check(ktime_get_boottime_ns());
		if (!ret && tone.tail)
			ret = 1;
		*start = tone.pair_due - TONE_SLOT_NS;
		*end = tone.pair_due;
	}
	raw_spin_unlock_irqrestore(&tone.lock, flags);
	return ret;
}

/**
 * cs35l43_tone_check() - check between two bus transfers
 *
 * Return: 0 while the watch is idle or all obligations hold, 1 from the
 * consumed tail until both outputs are reported off, or a negative error
 * once an obligation passed (the cutoff has fired).
 */
int cs35l43_tone_check(void)
{
	unsigned long flags;
	int ret = 0;

	raw_spin_lock_irqsave(&tone.lock, flags);
	if (atomic_read(&tone.trip))
		ret = -ECANCELED;
	else if (tone.live && !tone.off) {
		ret = tone_live_check(ktime_get_boottime_ns());
		if (!ret && tone.tail)
			ret = 1;
	}
	raw_spin_unlock_irqrestore(&tone.lock, flags);
	return ret;
}

/**
 * cs35l43_tone_cleared() - both outputs cleared and read back off
 * @at: BOOTTIME after the second readback
 *
 * Only a consumed tail ends the tone regularly. Any other shutdown is a
 * failure and fires the cutoff.
 */
int cs35l43_tone_cleared(u64 at)
{
	unsigned long flags;
	u64 now;
	int ret;

	raw_spin_lock_irqsave(&tone.lock, flags);
	now = ktime_get_boottime_ns();
	if (!tone.live || tone.off) {
		ret = -EINVAL;
		goto out;
	}
	ret = tone_live_check(now);
	if (ret)
		goto out;
	if (!tone.tail || at < tone.tail || at > now) {
		ret = tone_fail();
		goto out;
	}
	tone.off = at;
	ret = tone_publish(now);
out:
	raw_spin_unlock_irqrestore(&tone.lock, flags);
	return ret;
}

/**
 * cs35l43_tone_close() - stop the watch right before the cutoff is disarmed
 * @ret: the trial's result so far
 * @final: set to the final limit, which the disarm itself must still meet
 *
 * Must be called on every path once the cutoff is armed, also when the watch
 * never started. Return: 0 only for a regular end before the final limit;
 * otherwise the cutoff has been fired.
 */
int cs35l43_tone_close(int ret, u64 *final)
{
	unsigned long flags;
	bool clean;

	raw_spin_lock_irqsave(&tone.lock, flags);
	*final = tone.arm + TONE_FINAL_NS;
	clean = !ret && tone.live && tone.off && !atomic_read(&tone.trip) &&
		ktime_get_boottime_ns() < atomic64_read(&tone.limit);
	tone.live = false;
	tone.done = true;
	raw_spin_unlock_irqrestore(&tone.lock, flags);

	hrtimer_cancel(&tone.timer);
	/* The timer may have tripped between the check and the cancel. */
	if (clean && !atomic_read(&tone.trip))
		return 0;
	tone_trip("tone unverified");
	return ret ?: -ECANCELED;
}

void cs35l43_tone_init(void)
{
	raw_spin_lock_init(&tone.lock);
	atomic64_set(&tone.limit, 0);
	atomic_set(&tone.trip, 0);
	hrtimer_setup(&tone.timer, tone_expired, CLOCK_BOOTTIME, HRTIMER_MODE_ABS_HARD);
}

void cs35l43_tone_exit(void)
{
	hrtimer_cancel(&tone.timer);
}
