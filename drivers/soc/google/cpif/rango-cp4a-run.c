/* SPDX-License-Identifier: GPL-2.0 */
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/sched/signal.h>
#include "rango-cp4a-run.h"

#define RANGO_CP4A_RESPONSE_NS (2ULL * NSEC_PER_SEC)

static int rango_cp4a_before(const struct rango_cp4a_run_ops *ops, void *ctx,
			     u64 deadline_ns, enum rango_cp4a_run_phase phase)
{
	if (fatal_signal_pending(current))
		return -EINTR;
	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	return ops->validate(ctx, phase);
}

static int rango_cp4a_capture_ready(const struct rango_cp4a_run_ops *ops, void *ctx,
				     u64 deadline_ns)
{
	return rango_cp4a_before(ops, ctx, deadline_ns, RANGO_CP4A_CAPTURE);
}

static int rango_cp4a_receive_window(struct rango_cp4a_ring *rx,
				      const struct rango_cp4a_run_ops *ops, void *ctx)
{
	u64 deadline_ns = rx->wire.deadline_ns;
	u64 response_ns;
	int ret;

	ret = rango_cp4a_capture_ready(ops, ctx, deadline_ns);
	if (ret)
		return ret;
	ret = rango_cp4a_ring_request_ack(rx);
	if (ret)
		return ret;
	response_ns = ktime_get_boottime_ns() + RANGO_CP4A_RESPONSE_NS;

	for (;;) {
		unsigned int before = rx->wire.ring_bytes;
		bool waiting_reply = rx->wire.phase == CP4A_PREFIX_ACK ||
				     rx->wire.phase == CP4A_PREFIX_REASON;

		ret = rango_cp4a_capture_ready(ops, ctx, deadline_ns);
		if (ret)
			return ret;
		if (waiting_reply && ktime_get_boottime_ns() >= response_ns)
			return -ETIMEDOUT;
		ret = rango_cp4a_ring_pump(rx);
		if (ret && ret != -EAGAIN)
			return ret;
		if (waiting_reply && ktime_get_boottime_ns() >= response_ns)
			return -ETIMEDOUT;
		if (rx->wire.phase == CP4A_PREFIX_COMPLETE)
			return rango_cp4a_capture_ready(ops, ctx, deadline_ns);
		if (rx->wire.phase == CP4A_PREFIX_REASON_REQUEST) {
			ret = rango_cp4a_capture_ready(ops, ctx, deadline_ns);
			if (ret)
				return ret;
			ret = rango_cp4a_ring_request_reason(rx);
			if (ret)
				return ret;
			response_ns = ktime_get_boottime_ns() + RANGO_CP4A_RESPONSE_NS;
		}

		if (before == rx->wire.ring_bytes)
			usleep_range(1000, 2000);
		else
			cond_resched();
	}
}

static int rango_cp4a_run_stop(const struct rango_cp4a_run_ops *ops, void *ctx,
			       u64 deadline, struct rango_cp4a_run_result *result)
{
	int ret;

	if (ktime_get_boottime_ns() >= deadline)
		return -ETIMEDOUT;
	ret = ops->validate(ctx, RANGO_CP4A_STOP_ENTRY);
	if (ret)
		return ret;
	result->stop_entry_ns = ktime_get_boottime_ns();
	if (result->stop_entry_ns >= deadline) {
		result->stop_entry_ns = 0;
		return -ETIMEDOUT;
	}

	result->stop_attempted = true;
	ret = ops->stop(ctx, deadline);
	result->stop_return_ns = ktime_get_boottime_ns();
	if (ret)
		return ret;
	if (result->stop_return_ns >= deadline)
		return -ETIMEDOUT;
	ret = ops->validate(ctx, RANGO_CP4A_STOP_RETURN);
	if (ret)
		return ret;
	if (ktime_get_boottime_ns() >= deadline)
		return -ETIMEDOUT;

	result->stop_completed = true;
	return 0;
}

int rango_cp4a_run(struct rango_cp4a_ring *rx, struct mem_link_device *mld,
		   enum cp4a_prefix_target target, u64 capture_deadline_ns,
		   u64 stop_deadline_ns, const struct rango_cp4a_run_ops *ops,
		   void *ctx, struct rango_cp4a_run_result *result)
{
	int ret;

	*result = (struct rango_cp4a_run_result) { .stop_status = -ECANCELED };
	if (!ops || !ops->validate || !ops->stop || stop_deadline_ns <= capture_deadline_ns) {
		ret = -EINVAL;
		goto unclaimed;
	}
	if (ops->prepare) {
		ret = rango_cp4a_before(ops, ctx, capture_deadline_ns, RANGO_CP4A_PREPARE);
		if (ret)
			goto unclaimed;
		/* Admission may have consumed the remaining time or observed a signal. */
		if (fatal_signal_pending(current)) {
			ret = -EINTR;
			goto unclaimed;
		}
		if (ktime_get_boottime_ns() >= capture_deadline_ns) {
			ret = -ETIMEDOUT;
			goto unclaimed;
		}
		ret = ops->prepare(ctx, capture_deadline_ns, &result->preparation_changed);
		if (ret)
			goto unclaimed;
		if (!result->preparation_changed) {
			ret = -EPROTO;
			goto unclaimed;
		}
		ret = rango_cp4a_before(ops, ctx, capture_deadline_ns, RANGO_CP4A_CAPTURE_ENTRY);
		if (ret)
			goto unclaimed;
	}

	ret = rango_cp4a_capture_ready(ops, ctx, capture_deadline_ns);
	if (ret)
		goto unclaimed;
	ret = rango_cp4a_ring_begin(rx, mld, target, capture_deadline_ns);
	if (ret)
		goto unclaimed;

	result->claimed = true;
	result->capture_status = rango_cp4a_receive_window(rx, ops, ctx);
	result->capture_end_ns = ktime_get_boottime_ns();
	result->last_rx_phase = rx->wire.phase;
	result->ram_bytes = rx->wire.ram_bytes;
	result->ring_bytes = rx->wire.ring_bytes;
	if (result->capture_status)
		rx->wire.phase = CP4A_PREFIX_FAILED;

	goto stop;

unclaimed:
	result->capture_status = ret;
	if (!result->preparation_changed)
		return ret;
stop:
	result->stop_status = rango_cp4a_run_stop(ops, ctx, stop_deadline_ns, result);
	return result->stop_status ?: result->capture_status;
}
