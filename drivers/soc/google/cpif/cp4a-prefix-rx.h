/* SPDX-License-Identifier: GPL-2.0 */
#ifndef CP4A_PREFIX_RX_H
#define CP4A_PREFIX_RX_H

enum cp4a_prefix_target {
	CP4A_PREFIX_LOGGER,
	CP4A_PREFIX_STAGE,
};

enum cp4a_prefix_phase {
	CP4A_PREFIX_UNARMED,
	CP4A_PREFIX_ACK,
	CP4A_PREFIX_REASON_REQUEST,
	CP4A_PREFIX_REASON,
	CP4A_PREFIX_STREAM,
	CP4A_PREFIX_COMPLETE,
	CP4A_PREFIX_FAILED,
};

enum cp4a_prefix_cell {
	CP4A_CELL_ACK,
	CP4A_CELL_REASON,
	CP4A_CELL_LOG_GATE,
	CP4A_CELL_LOG,
	CP4A_CELL_STAGE,
};

struct cp4a_prefix_rx {
	enum cp4a_prefix_target target;
	enum cp4a_prefix_phase phase;
	unsigned long long deadline_ns;
	unsigned int ram_bytes;
	unsigned int ring_bytes;
};

/*
 * All callbacks except now_ns return 0 on success. All buffers belong
 * to the same serialized receive owner. save stages private data, never
 * publishes or queues it. credit advances the validated tail from this
 * snapshot once, or returns an error without advancing it.
 */
struct cp4a_prefix_ops {
	int (*read)(void *ctx, unsigned int from, unsigned char *dst,
		    unsigned int length);
	int (*save)(void *ctx, enum cp4a_prefix_cell cell, unsigned int to,
		    unsigned int from, unsigned int length);
	int (*credit)(void *ctx, unsigned int length);
	unsigned long long (*now_ns)(void *ctx);
};

int cp4a_prefix_arm(struct cp4a_prefix_rx *rx, enum cp4a_prefix_target target,
		    unsigned long long now_ns, unsigned long long deadline_ns);
int cp4a_prefix_allow_reason(struct cp4a_prefix_rx *rx, unsigned long long now_ns);

/* One frame per call. Returns credited bytes, zero for wait or terminal. */
unsigned int cp4a_prefix_receive(struct cp4a_prefix_rx *rx,
				 const struct cp4a_prefix_ops *ops, void *ctx,
				 unsigned int available);
#endif
