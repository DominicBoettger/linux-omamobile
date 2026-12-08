/* SPDX-License-Identifier: GPL-2.0 */
#ifndef RANGO_CP4A_RING_H
#define RANGO_CP4A_RING_H

#include "cp4a-prefix-rx.h"

struct mem_link_device;
struct legacy_ipc_device;

struct rango_cp4a_ring {
	struct cp4a_prefix_rx wire;
	struct mem_link_device *mld;
	struct legacy_ipc_device *dev;
	bool ack_sent;
	unsigned int sent_head;
	u8 ack[4];
	u8 reason[129];
	u8 log_gate;
	u8 log[0xc64d];
	u8 stage[4];
};

/* The caller holds the bound CPIF device lock and protects the provider.
 * Supply zeroed private storage. Only the same session may drive its ring.
 */
int rango_cp4a_ring_preflight(struct mem_link_device *mld, u64 deadline_ns);
int rango_cp4a_ring_begin(struct rango_cp4a_ring *rx, struct mem_link_device *mld,
			 enum cp4a_prefix_target target, u64 deadline_ns);
int rango_cp4a_ring_request_ack(struct rango_cp4a_ring *rx);
int rango_cp4a_ring_request_reason(struct rango_cp4a_ring *rx);
int rango_cp4a_ring_pump(struct rango_cp4a_ring *rx);

#endif
