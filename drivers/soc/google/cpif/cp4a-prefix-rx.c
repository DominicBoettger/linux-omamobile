/* SPDX-License-Identifier: GPL-2.0 */
#include "cp4a-prefix-rx.h"

#define SIT_HEADER 12U
#define CMD_HEADER 4U
#define DUMP_HEADER 24U
#define STREAM_FRAME 4096U
#define STREAM_DATA (STREAM_FRAME - DUMP_HEADER)
#define CP4A_DUMP_SIZE 0x20023800U
#define LEGACY_RING_SIZE 0x200000U
#define LOG_GATE 0x03b22640U
#define LOG_START 0x0504e984U
#define LOG_SIZE (0xc60dU + 0x40U)
#define STAGE_START 0x0d6058b4U
#define STAGE_SIZE 4U

static unsigned int le16(const unsigned char *data)
{
	return data[0] | ((unsigned int)data[1] << 8);
}

static unsigned int le32(const unsigned char *data)
{
	return le16(data) | (le16(data + 2) << 16);
}

int cp4a_prefix_arm(struct cp4a_prefix_rx *rx, enum cp4a_prefix_target target,
		    unsigned long long now_ns, unsigned long long deadline_ns)
{
	if (rx->phase != CP4A_PREFIX_UNARMED ||
	    (target != CP4A_PREFIX_LOGGER && target != CP4A_PREFIX_STAGE) ||
	    now_ns >= deadline_ns)
		return -1;

	rx->target = target;
	rx->deadline_ns = deadline_ns;
	rx->ram_bytes = 0;
	rx->ring_bytes = 0;
	rx->phase = CP4A_PREFIX_ACK;
	return 0;
}

int cp4a_prefix_allow_reason(struct cp4a_prefix_rx *rx, unsigned long long now_ns)
{
	if (rx->phase != CP4A_PREFIX_REASON_REQUEST)
		return -1;
	if (now_ns >= rx->deadline_ns) {
		rx->phase = CP4A_PREFIX_FAILED;
		return -1;
	}

	rx->phase = CP4A_PREFIX_REASON;
	return 0;
}

static int save_overlap(const struct cp4a_prefix_ops *ops, void *ctx,
			enum cp4a_prefix_cell cell, unsigned int start,
			unsigned int length, unsigned int offset)
{
	unsigned int first = start > offset ? start : offset;
	unsigned int next = offset + STREAM_DATA;
	unsigned int end = start + length < next ? start + length : next;

	if (first >= end)
		return 0;

	return ops->save(ctx, cell, first - start, DUMP_HEADER + first - offset,
			 end - first);
}

static int save_stream(const struct cp4a_prefix_rx *rx,
		       const struct cp4a_prefix_ops *ops, void *ctx)
{
	if (rx->target == CP4A_PREFIX_STAGE)
		return save_overlap(ops, ctx, CP4A_CELL_STAGE, STAGE_START,
				    STAGE_SIZE, rx->ram_bytes);
	if (save_overlap(ops, ctx, CP4A_CELL_LOG_GATE, LOG_GATE, 1, rx->ram_bytes))
		return -1;
	return save_overlap(ops, ctx, CP4A_CELL_LOG, LOG_START, LOG_SIZE,
			    rx->ram_bytes);
}

unsigned int cp4a_prefix_receive(struct cp4a_prefix_rx *rx,
				 const struct cp4a_prefix_ops *ops, void *ctx,
				 unsigned int available)
{
	unsigned char header[DUMP_HEADER];
	enum cp4a_prefix_phase next;
	unsigned int length, body, padded, kind, ram_bytes = rx->ram_bytes;
	unsigned int end;

	if (rx->phase == CP4A_PREFIX_UNARMED || rx->phase == CP4A_PREFIX_COMPLETE ||
	    rx->phase == CP4A_PREFIX_FAILED)
		return 0;
	if (ops->now_ns(ctx) >= rx->deadline_ns || available >= LEGACY_RING_SIZE)
		goto failed;
	if (available == 0)
		return 0;
	if (rx->phase == CP4A_PREFIX_REASON_REQUEST ||
	    available < SIT_HEADER + CMD_HEADER ||
	    ops->read(ctx, 0, header, SIT_HEADER + CMD_HEADER))
		goto failed;
	if (le16(header) != 0xabcd || header[8] != 0xf1)
		goto failed;

	length = le16(header + 6);
	body = le16(header + SIT_HEADER + 2);
	padded = (length + 7U) & ~7U;
	if (length != SIT_HEADER + CMD_HEADER + body || padded > available)
		goto failed;

	kind = le16(header + SIT_HEADER);
	switch (rx->phase) {
	case CP4A_PREFIX_ACK:
		if (kind != 0xc00d || body != 0 ||
		    ops->save(ctx, CP4A_CELL_ACK, 0, SIT_HEADER, CMD_HEADER))
			goto failed;
		next = CP4A_PREFIX_REASON_REQUEST;
		break;
	case CP4A_PREFIX_REASON:
		if (kind != 0xc200 || body <= 8 || body > 125 ||
		    ops->read(ctx, SIT_HEADER + CMD_HEADER, header + SIT_HEADER + CMD_HEADER, 8) ||
		    le32(header + 16) != CP4A_DUMP_SIZE || le32(header + 20) != body - 8 ||
		    ops->save(ctx, CP4A_CELL_REASON, 0, SIT_HEADER, CMD_HEADER + body))
			goto failed;
		next = CP4A_PREFIX_STREAM;
		break;
	case CP4A_PREFIX_STREAM:
		if (kind != 0xc20b || length != STREAM_FRAME ||
		    ops->read(ctx, SIT_HEADER + CMD_HEADER, header + SIT_HEADER + CMD_HEADER, 8) ||
		    le32(header + 16) != CP4A_DUMP_SIZE || le32(header + 20) != ram_bytes ||
		    save_stream(rx, ops, ctx))
			goto failed;

		ram_bytes += STREAM_DATA;
		end = rx->target == CP4A_PREFIX_STAGE ? STAGE_START + STAGE_SIZE :
			LOG_START + LOG_SIZE;
		next = ram_bytes >= end ? CP4A_PREFIX_COMPLETE : CP4A_PREFIX_STREAM;
		break;
	default:
		goto failed;
	}

	if (ops->now_ns(ctx) >= rx->deadline_ns || ops->credit(ctx, padded))
		goto failed;
	rx->ring_bytes += padded;
	rx->ram_bytes = ram_bytes;
	rx->phase = next;
	return padded;

failed:
	rx->phase = CP4A_PREFIX_FAILED;
	return 0;
}
