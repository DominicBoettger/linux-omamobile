/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef LGA_GPU_TIMING_WIRE_H
#define LGA_GPU_TIMING_WIRE_H

#include <linux/types.h>

enum lga_timing_kind {
	LGA_JOB_ENQUEUE = 1,
	LGA_JOB_DISPATCH,
	LGA_JOB_PUBLISH,
	LGA_JOB_TIMELINE,
	LGA_JOB_TIMEOUT,
	LGA_JOB_REJECTED,
	LGA_PFSM_BASELINE = 16,
	LGA_PFSM_ACK,
	LGA_PFSM_OBSERVED,
	LGA_PFSM_DEFERRED,
	LGA_PFSM_UNAVAILABLE,
};

/* No pointers or implicit padding on the wire. CLOCK_MONOTONIC throughout. */
struct lga_timing_row {
	u64 ns, context, seqno, vm, a, b, c;
	u32 kind, ctx_id, job_type, job_id;
	s32 status;
	u32 cmd_type;
};

struct lga_timing_kick {
	u64 ns;
	u32 slot, rd, next, exec;
};

#endif
