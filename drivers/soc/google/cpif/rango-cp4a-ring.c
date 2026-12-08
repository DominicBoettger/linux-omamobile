/* SPDX-License-Identifier: GPL-2.0 */
#include <linux/ktime.h>
#include <linux/of.h>
#include <linux/shm_ipc.h>
#include "modem_prj.h"
#include "modem_utils.h"
#include "link_device.h"
#include "rango-cp4a-ring.h"

#define RANGO_IPC_BASE 0xea400000UL
#define RANGO_IPC_SIZE SZ_8M
#define RANGO_TX_HEAD 0x18U
#define RANGO_TX_TAIL 0x1cU
#define RANGO_TX_OFFSET 0x3000U
#define RANGO_TX_SIZE 0x1fd000U
#define RANGO_RAW_HEAD 0x20U
#define RANGO_RAW_TAIL 0x24U
#define RANGO_RAW_OFFSET SZ_2M
#define RANGO_RAW_SIZE SZ_2M
#define RANGO_CP4A_BATCH 8
#define RANGO_CP4A_REQUEST_BYTES (EXYNOS_HEADER_SIZE + 4)

struct rango_cp4a_snapshot {
	struct rango_cp4a_ring *rx;
	unsigned int tail;
	unsigned int available;
};

static bool rango_cp4a_expected_map(struct mem_link_device *mld,
				     struct legacy_ipc_device *dev)
{
	struct modem_data *md = mld->link_dev.mdm_data;

	return md && md->cp_num == 0 && !md->legacy_raw_rx_buffer_cached &&
		mld->base && mld->size == RANGO_IPC_SIZE &&
		cp_shmem_get_base(0, SHMEM_IPC) == RANGO_IPC_BASE &&
		dev && get_rxq_buff_size(dev) == RANGO_RAW_SIZE &&
		get_txq_buff_size(dev) == RANGO_TX_SIZE &&
		dev->txq.head == (void __iomem *)(mld->base + RANGO_TX_HEAD) &&
		dev->txq.tail == (void __iomem *)(mld->base + RANGO_TX_TAIL) &&
		get_txq_buff(dev) == (char *)(mld->base + RANGO_TX_OFFSET) &&
		dev->rxq.head == (void __iomem *)(mld->base + RANGO_RAW_HEAD) &&
		dev->rxq.tail == (void __iomem *)(mld->base + RANGO_RAW_TAIL) &&
		get_rxq_buff(dev) == (char *)(mld->base + RANGO_RAW_OFFSET);
}

static bool rango_cp4a_bound(struct mem_link_device *mld)
{
	struct link_device *ld = &mld->link_dev;
	struct modem_ctl *mc = READ_ONCE(ld->mc);
	struct io_device *iod;

	device_lock_assert(ld->dev);
	if (!mld->rango_dump_rx_gate_enabled || !mc || mc->variant != MODEM_SEC_5400 ||
	    READ_ONCE(mc->phone_state) != STATE_CRASH_EXIT || !READ_ONCE(mc->pcie_powered_on))
		return false;
	iod = mc->bootd;
	return iod && iod->format == IPC_BOOT && iod->ch == 0xf1 &&
		iod->link_header && get_current_link(iod) == ld;
}

static bool rango_cp4a_session_valid(struct rango_cp4a_ring *rx)
{
	return rango_cp4a_bound(rx->mld) &&
		atomic_read(&rx->mld->rango_dump_rx_users) == -1 &&
		rx->dev == rx->mld->legacy_link_dev.dev[IPC_MAP_NORM_RAW] &&
		rango_cp4a_expected_map(rx->mld, rx->dev);
}

static int rango_cp4a_copy(void *ctx, unsigned int from, u8 *dst, unsigned int length)
{
	struct rango_cp4a_snapshot *snapshot = ctx;
	unsigned int start;

	if (from > snapshot->available || length > snapshot->available - from)
		return -EINVAL;
	start = circ_new_ptr(RANGO_RAW_SIZE, snapshot->tail, from);
	circ_read(dst, get_rxq_buff(snapshot->rx->dev), RANGO_RAW_SIZE, start, length);
	return 0;
}

static int rango_cp4a_save(void *ctx, enum cp4a_prefix_cell cell, unsigned int to,
			   unsigned int from, unsigned int length)
{
	struct rango_cp4a_ring *rx = ((struct rango_cp4a_snapshot *)ctx)->rx;
	u8 *dst;
	unsigned int size;

	switch (cell) {
	case CP4A_CELL_ACK:
		dst = rx->ack;
		size = sizeof(rx->ack);
		break;
	case CP4A_CELL_REASON:
		dst = rx->reason;
		size = sizeof(rx->reason);
		break;
	case CP4A_CELL_LOG_GATE:
		dst = &rx->log_gate;
		size = sizeof(rx->log_gate);
		break;
	case CP4A_CELL_LOG:
		dst = rx->log;
		size = sizeof(rx->log);
		break;
	case CP4A_CELL_STAGE:
		dst = rx->stage;
		size = sizeof(rx->stage);
		break;
	default:
		return -EINVAL;
	}

	if (to > size || length > size - to)
		return -EINVAL;
	return rango_cp4a_copy(ctx, from, dst + to, length);
}

static int rango_cp4a_credit(void *ctx, unsigned int length)
{
	struct rango_cp4a_snapshot *snapshot = ctx;
	struct rango_cp4a_ring *rx = snapshot->rx;

	if (!rango_cp4a_session_valid(rx) || length > snapshot->available ||
	    get_rxq_tail(rx->dev) != snapshot->tail)
		return -ESTALE;

	/* Complete payload loads before returning these bytes to the producer. */
	mb();
	set_rxq_tail(rx->dev, circ_new_ptr(RANGO_RAW_SIZE, snapshot->tail, length));
	return 0;
}

static unsigned long long rango_cp4a_now(void *ctx)
{
	return ktime_get_boottime_ns();
}

static const struct cp4a_prefix_ops rango_cp4a_ops = {
	.read = rango_cp4a_copy,
	.save = rango_cp4a_save,
	.credit = rango_cp4a_credit,
	.now_ns = rango_cp4a_now,
};

int rango_cp4a_ring_preflight(struct mem_link_device *mld, u64 deadline_ns)
{
	struct legacy_ipc_device *dev = mld->legacy_link_dev.dev[IPC_MAP_NORM_RAW];
	struct device_node *np;
	u64 now = ktime_get_boottime_ns();
	u32 cached;
	int ret;

	if (!rango_cp4a_bound(mld) || !rango_cp4a_expected_map(mld, dev))
		return -ESTALE;
	if (deadline_ns <= now || deadline_ns - now > 90 * NSEC_PER_SEC)
		return -EINVAL;

	np = of_find_node_by_path("/cp-shmem/regions/ipc");
	if (!np)
		return -ENODEV;
	ret = of_property_read_u32(np, "region,cached", &cached);
	of_node_put(np);
	if (ret || cached != 1)
		return -EINVAL;

	return ktime_get_boottime_ns() < deadline_ns ? 0 : -ETIMEDOUT;
}

int rango_cp4a_ring_begin(struct rango_cp4a_ring *rx, struct mem_link_device *mld,
			 enum cp4a_prefix_target target, u64 deadline_ns)
{
	struct cp4a_prefix_rx wire = { };
	int ret;

	if (rx->mld)
		return -ESTALE;
	ret = rango_cp4a_ring_preflight(mld, deadline_ns);
	if (ret)
		return ret;
	if (cp4a_prefix_arm(&wire, target, ktime_get_boottime_ns(), deadline_ns))
		return -EINVAL;
	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	ret = rango_dump_rx_take(mld);
	if (ret)
		return ret;
	rx->mld = mld;
	rx->dev = mld->legacy_link_dev.dev[IPC_MAP_NORM_RAW];
	rx->wire = wire;
	return 0;
}

static bool rango_cp4a_empty_rx(const struct rango_cp4a_ring *rx)
{
	unsigned int head = get_rxq_head(rx->dev);
	unsigned int tail = get_rxq_tail(rx->dev);

	return circ_valid(RANGO_RAW_SIZE, head, tail) && head == tail && !(tail & 7U);
}

static int rango_cp4a_request(struct rango_cp4a_ring *rx, u16 command)
{
	struct link_device *ld = &rx->mld->link_dev;
	struct legacy_ipc_device *dev = rx->dev;
	u8 frame[RANGO_CP4A_REQUEST_BYTES] __aligned(2) = { };
	unsigned int head, tail;
	u64 now;
	u16 cfg;

	if (!rango_cp4a_session_valid(rx))
		return -ESTALE;
	now = ktime_get_boottime_ns();
	if (now >= rx->wire.deadline_ns)
		return -ETIMEDOUT;
	if (!rango_cp4a_empty_rx(rx))
		return -EPROTO;
	head = get_txq_head(dev);
	tail = get_txq_tail(dev);
	if (!circ_valid(RANGO_TX_SIZE, head, tail) || head != tail || (head & 7U))
		return -EPROTO;

	cfg = exynos_build_fr_config(ld->mc->bootd, ld, 4);
	exynos_build_header(ld->mc->bootd, ld, frame, cfg, 0, 4);
	frame[EXYNOS_HEADER_SIZE] = command;
	frame[EXYNOS_HEADER_SIZE + 1] = command >> 8;

	/* Stage the request without publishing it, then check RX immediately
	 * before publishing the TX head. No retries after an uncertain send.
	 */
	circ_write(get_txq_buff(dev), frame, RANGO_TX_SIZE, head, sizeof(frame));
	if (!rango_cp4a_session_valid(rx) || get_txq_head(dev) != head ||
	    get_txq_tail(dev) != tail)
		return -ESTALE;
	if (ktime_get_boottime_ns() >= rx->wire.deadline_ns)
		return -ETIMEDOUT;
	if (!rango_cp4a_empty_rx(rx))
		return -EPROTO;
	mb();
	rx->sent_head = circ_new_ptr(RANGO_TX_SIZE, head, sizeof(frame));
	set_txq_head(dev, rx->sent_head);
	return 0;
}

int rango_cp4a_ring_request_ack(struct rango_cp4a_ring *rx)
{
	int ret;

	if (!rx->mld || rx->wire.phase != CP4A_PREFIX_ACK || rx->ack_sent)
		return -EINVAL;
	ret = rango_cp4a_request(rx, 0xa00d);
	if (ret)
		rx->wire.phase = CP4A_PREFIX_FAILED;
	else
		rx->ack_sent = true;
	return ret;
}

int rango_cp4a_ring_request_reason(struct rango_cp4a_ring *rx)
{
	int ret;

	if (!rx->mld || rx->wire.phase != CP4A_PREFIX_REASON_REQUEST)
		return -EINVAL;
	ret = rango_cp4a_request(rx, 0xa200);
	if (ret) {
		rx->wire.phase = CP4A_PREFIX_FAILED;
		return ret;
	}

	/* The adapter is serialized. Parse C200 only after publishing A200. */
	return cp4a_prefix_allow_reason(&rx->wire, ktime_get_boottime_ns()) ? -ETIMEDOUT : 0;
}

int rango_cp4a_ring_pump(struct rango_cp4a_ring *rx)
{
	struct rango_cp4a_snapshot snapshot = { .rx = rx };
	int i;

	if (!rx->mld)
		return -EINVAL;
	if (rx->wire.phase == CP4A_PREFIX_FAILED)
		return -EPROTO;
	if (!rx->ack_sent || rx->wire.phase == CP4A_PREFIX_REASON_REQUEST)
		return -EAGAIN;

	for (i = 0; i < RANGO_CP4A_BATCH; i++) {
		unsigned int head, credited;

		if (rx->wire.phase == CP4A_PREFIX_COMPLETE || rx->wire.phase == CP4A_PREFIX_FAILED)
			break;
		if (!rango_cp4a_session_valid(rx))
			goto failed;
		if (rx->wire.phase == CP4A_PREFIX_ACK || rx->wire.phase == CP4A_PREFIX_REASON) {
			unsigned int tail = get_txq_tail(rx->dev);
			unsigned int previous = circ_new_ptr(RANGO_TX_SIZE, rx->sent_head,
						    RANGO_TX_SIZE - RANGO_CP4A_REQUEST_BYTES);

			if (ktime_get_boottime_ns() >= rx->wire.deadline_ns) {
				rx->wire.phase = CP4A_PREFIX_FAILED;
				return -ETIMEDOUT;
			}
			if (get_txq_head(rx->dev) != rx->sent_head ||
			    (tail != previous && tail != rx->sent_head))
				goto failed;
			if (tail == previous)
				return -EAGAIN;
		}

		head = get_rxq_head(rx->dev);
		snapshot.tail = get_rxq_tail(rx->dev);
		if (!circ_valid(RANGO_RAW_SIZE, head, snapshot.tail) ||
		    ((head | snapshot.tail) & 7U))
			goto failed;
		snapshot.available = circ_get_usage(RANGO_RAW_SIZE, head, snapshot.tail);
		/* Observe the producer head before fetching the frame it published. */
		dma_rmb();
		credited = cp4a_prefix_receive(&rx->wire, &rango_cp4a_ops, &snapshot,
					       snapshot.available);
		if (!credited || rx->wire.phase == CP4A_PREFIX_REASON_REQUEST)
			break;
	}

	return rx->wire.phase == CP4A_PREFIX_FAILED ? -EPROTO : 0;

failed:
	rx->wire.phase = CP4A_PREFIX_FAILED;
	return -ESTALE;
}
