/* SPDX-License-Identifier: GPL-2.0 */
#ifndef RANGO_CP4A_RUN_H
#define RANGO_CP4A_RUN_H

#include "rango-cp4a-ring.h"

enum rango_cp4a_run_phase {
	RANGO_CP4A_CAPTURE,
	RANGO_CP4A_STOP_ENTRY,
	RANGO_CP4A_STOP_RETURN,
	RANGO_CP4A_PREPARE,
	RANGO_CP4A_CAPTURE_ENTRY,
};

/* The caller holds the bound CPIF device lock for the synchronous run.
 * validate checks the protected provider/endpoint and the nominated post-reset
 * BL2 session. stop is required and may report zero only with its own
 * completion evidence. It must leave the receive fence held.
 */
struct rango_cp4a_run_ops {
	int (*validate)(void *ctx, enum rango_cp4a_run_phase phase);
	int (*stop)(void *ctx, u64 deadline_ns);
	/* Set changed before the first CP side effect, even if it then fails. */
	int (*prepare)(void *ctx, u64 deadline_ns, bool *changed);
};

struct rango_cp4a_run_result {
	bool preparation_changed;
	bool claimed;
	bool stop_attempted;
	bool stop_completed;
	int capture_status;
	int stop_status;
	u64 capture_end_ns;
	u64 stop_entry_ns;
	u64 stop_return_ns;
	enum cp4a_prefix_phase last_rx_phase;
	unsigned int ram_bytes;
	unsigned int ring_bytes;
};

int rango_cp4a_run(struct rango_cp4a_ring *rx, struct mem_link_device *mld,
		   enum cp4a_prefix_target target, u64 capture_deadline_ns,
		   u64 stop_deadline_ns, const struct rango_cp4a_run_ops *ops,
		   void *ctx, struct rango_cp4a_run_result *result);

#endif
