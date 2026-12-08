/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef RANGO_USER_GATE_H
#define RANGO_USER_GATE_H

#include <linux/cleanup.h>
#include <linux/limits.h>
#include <linux/spinlock.h>

struct rango_user_gate {
	spinlock_t lock;
	unsigned int in_flight;
	bool enabled;
	bool closed;
};

static inline struct rango_user_gate *rango_user_enter(struct rango_user_gate *gate)
{
	unsigned long flags;
	bool admitted;

	if (!gate || !gate->enabled)
		return gate;

	spin_lock_irqsave(&gate->lock, flags);
	admitted = !gate->closed && gate->in_flight != UINT_MAX;
	if (admitted)
		gate->in_flight++;
	spin_unlock_irqrestore(&gate->lock, flags);
	return admitted ? gate : NULL;
}

static inline void rango_user_leave(struct rango_user_gate *gate)
{
	unsigned long flags;

	if (!gate || !gate->enabled)
		return;

	spin_lock_irqsave(&gate->lock, flags);
	gate->in_flight--;
	spin_unlock_irqrestore(&gate->lock, flags);
}

DEFINE_CLASS(rango_user, struct rango_user_gate *, rango_user_leave(_T),
	     rango_user_enter(gate), struct rango_user_gate *gate);

/* One-way close. A later call can observe a drained gate. */
static inline int rango_user_close(struct rango_user_gate *gate)
{
	unsigned long flags;
	int ret;

	if (!gate->enabled)
		return -EOPNOTSUPP;

	spin_lock_irqsave(&gate->lock, flags);
	gate->closed = true;
	ret = gate->in_flight ? -EAGAIN : 0;
	spin_unlock_irqrestore(&gate->lock, flags);
	return ret;
}

#endif
