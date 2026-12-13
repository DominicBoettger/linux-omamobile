// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G5 (Laguna) IRM bandwidth voting.
 *
 * Memory clients on Laguna request bandwidth by writing their needs into a
 * client window of the IRM block and committing it. Firmware arbitrates the
 * votes of all clients and confirms each commit with a message from the
 * Central Power Manager (CPM). This provider owns one client window and
 * exposes it as an interconnect: a read and a write master towards memory,
 * each with a default and a real-time path tag.
 *
 * A client window holds two banks, memory (GMC) and system cache (GSLC).
 * Each bank takes read and write average, real-time and peak bandwidth in
 * decimal MB/s, followed by latency fields that are left unwritten here.
 * The provider votes the memory bank and keeps the system cache bank at
 * zero.
 */

#include <dt-bindings/interconnect/google,lga-irm.h>
#include <linux/bitops.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interconnect-provider.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/init.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <soc/google/goog_mba_cpm_iface.h>

/* CPM source that delivers IRM commit completions. */
#define LGA_IRM_CPM_SRC_ID		8

#define LGA_IRM_BANK_GMC		0x00
#define LGA_IRM_BANK_GSLC		0x20
#define LGA_IRM_RD_AVG			0x00
#define LGA_IRM_WR_AVG			0x04
#define LGA_IRM_RD_RT			0x08
#define LGA_IRM_WR_RT			0x0c
#define LGA_IRM_RD_PEAK			0x10
#define LGA_IRM_WR_PEAK			0x14
#define LGA_IRM_CTRL			0x40
#define LGA_IRM_CTRL_COMMIT		1

#define LGA_IRM_BW_MAX_MBPS		65535U
#define LGA_IRM_BUSY_POLL_US		5
#define LGA_IRM_BUSY_TIMEOUT_US		10000
#define LGA_IRM_ACK_TIMEOUT_MS		1000

enum lga_irm_state {
	LGA_IRM_IDLE,		/* hardware holds the last confirmed vote */
	LGA_IRM_DIRTY,		/* banks may be partly written, nothing in flight */
	LGA_IRM_PENDING,	/* a commit waits for its completion */
	LGA_IRM_STALE,		/* a commit timed out, its completion may follow */
};

struct lga_irm_bw {
	u32 avg;
	u32 peak;
	u32 rt;
};

struct lga_irm_vote {
	u32 rd_avg, wr_avg, rd_rt, wr_rt, rd_peak, wr_peak;
};

struct lga_irm {
	struct device *dev;
	void __iomem *base;
	struct icc_provider provider;
	struct cpm_iface_client *client;
	u32 ack_mask;

	spinlock_t state_lock; /* state against the completion callback */
	enum lga_irm_state state;
	struct completion done;
	unsigned long stray_acks;
	bool resynced;

	struct lga_irm_bw bw[2]; /* LGA_IRM_MASTER_READ, LGA_IRM_MASTER_WRITE */
	struct lga_irm_vote confirmed;
};

static struct lga_irm *to_lga_irm(struct icc_provider *provider)
{
	return container_of(provider, struct lga_irm, provider);
}

static void lga_irm_rx(u32 context, void *msg, void *priv)
{
	struct cpm_iface_payload *payload = msg;
	struct lga_irm *irm = priv;
	unsigned long flags;

	/* The completion carries a client bit mask; it expects no reply. */
	if (!(payload->payload[1] & irm->ack_mask))
		return;

	spin_lock_irqsave(&irm->state_lock, flags);
	switch (irm->state) {
	case LGA_IRM_PENDING:
		complete(&irm->done);
		break;
	case LGA_IRM_STALE:
		/*
		 * The timed-out commit completed late. Nothing is in flight any
		 * more, but which vote it applied is not known.
		 */
		irm->state = LGA_IRM_DIRTY;
		irm->resynced = true;
		break;
	default:
		irm->stray_acks++;
		break;
	}
	spin_unlock_irqrestore(&irm->state_lock, flags);
}

static void lga_irm_set_state(struct lga_irm *irm, enum lga_irm_state state)
{
	unsigned long flags;

	spin_lock_irqsave(&irm->state_lock, flags);
	irm->state = state;
	reinit_completion(&irm->done);
	spin_unlock_irqrestore(&irm->state_lock, flags);
}

static enum lga_irm_state lga_irm_get_state(struct lga_irm *irm)
{
	enum lga_irm_state state;
	unsigned long flags;

	spin_lock_irqsave(&irm->state_lock, flags);
	state = irm->state;
	spin_unlock_irqrestore(&irm->state_lock, flags);
	return state;
}

/*
 * Settle a commit whose wait ended. A completion that raced with the
 * timeout still counts; otherwise the commit stays outstanding.
 */
static bool lga_irm_settle(struct lga_irm *irm, bool waited)
{
	unsigned long flags;
	bool done;

	spin_lock_irqsave(&irm->state_lock, flags);
	done = waited || completion_done(&irm->done);
	irm->state = done ? LGA_IRM_IDLE : LGA_IRM_STALE;
	reinit_completion(&irm->done);
	spin_unlock_irqrestore(&irm->state_lock, flags);
	return done;
}

static int lga_irm_wait_idle(struct lga_irm *irm)
{
	u32 ctrl;

	return readl_poll_timeout(irm->base + LGA_IRM_CTRL, ctrl, !ctrl,
				  LGA_IRM_BUSY_POLL_US, LGA_IRM_BUSY_TIMEOUT_US);
}

static void lga_irm_write_bank(struct lga_irm *irm, u32 bank,
			       const struct lga_irm_vote *v)
{
	void __iomem *b = irm->base + bank;

	writel(v->rd_avg, b + LGA_IRM_RD_AVG);
	writel(v->wr_avg, b + LGA_IRM_WR_AVG);
	writel(v->rd_rt, b + LGA_IRM_RD_RT);
	writel(v->wr_rt, b + LGA_IRM_WR_RT);
	writel(v->rd_peak, b + LGA_IRM_RD_PEAK);
	writel(v->wr_peak, b + LGA_IRM_WR_PEAK);
}

static int lga_irm_commit(struct lga_irm *irm, const struct lga_irm_vote *v)
{
	static const struct lga_irm_vote zero;
	enum lga_irm_state state;
	unsigned long left;
	int ret;

	state = lga_irm_get_state(irm);
	if (state == LGA_IRM_STALE) {
		/*
		 * A completion for the timed-out commit could still arrive
		 * and would confirm a new one by mistake. Refuse every commit,
		 * including the core's rollback, until it has arrived.
		 */
		return -EBUSY;
	}
	if (state == LGA_IRM_IDLE && !memcmp(v, &irm->confirmed, sizeof(*v)))
		return 0;
	if (irm->resynced) {
		dev_info(irm->dev, "late completion arrived, voting resumes\n");
		irm->resynced = false;
	}

	/* Until the commit is written, a failure leaves nothing in flight. */
	lga_irm_set_state(irm, LGA_IRM_DIRTY);

	ret = lga_irm_wait_idle(irm);
	if (ret)
		goto err_busy;
	lga_irm_write_bank(irm, LGA_IRM_BANK_GMC, v);

	ret = lga_irm_wait_idle(irm);
	if (ret)
		goto err_busy;
	lga_irm_write_bank(irm, LGA_IRM_BANK_GSLC, &zero);

	lga_irm_set_state(irm, LGA_IRM_PENDING);
	writel(LGA_IRM_CTRL_COMMIT, irm->base + LGA_IRM_CTRL);
	left = wait_for_completion_timeout(&irm->done,
					   msecs_to_jiffies(LGA_IRM_ACK_TIMEOUT_MS));
	if (!lga_irm_settle(irm, left)) {
		dev_err(irm->dev,
			"bandwidth commit timed out, voting blocked until its completion arrives\n");
		return -ETIMEDOUT;
	}

	irm->confirmed = *v;
	return 0;

err_busy:
	dev_err_ratelimited(irm->dev, "IRM client busy, commit not issued: %d\n",
			    ret);
	return ret;
}

static u32 lga_irm_kbps_to_mbps(u32 kbps)
{
	return min_t(u64, DIV_ROUND_UP_ULL((u64)kbps, 1000), LGA_IRM_BW_MAX_MBPS);
}

static u32 lga_irm_add_sat(u32 a, u32 b)
{
	return min_t(u64, (u64)a + b, U32_MAX);
}

static void lga_irm_pre_aggregate(struct icc_node *node)
{
	struct lga_irm_bw *bw = node->data;

	if (bw)
		*bw = (struct lga_irm_bw){ };
}

static int lga_irm_aggregate(struct icc_node *node, u32 tag, u32 avg_bw,
			     u32 peak_bw, u32 *agg_avg, u32 *agg_peak)
{
	struct lga_irm_bw *bw = node->data;

	if (bw) {
		if (tag & LGA_IRM_TAG_REAL_TIME) {
			bw->rt = max(bw->rt, peak_bw);
		} else {
			bw->avg = lga_irm_add_sat(bw->avg, avg_bw);
			bw->peak = max(bw->peak, peak_bw);
		}
	}

	*agg_avg = lga_irm_add_sat(*agg_avg, avg_bw);
	*agg_peak = max(*agg_peak, peak_bw);
	return 0;
}

/* Commit the complete snapshot of both masters, never a partial one. */
static int lga_irm_set(struct icc_node *src, struct icc_node *dst)
{
	struct lga_irm *irm = to_lga_irm(src->provider);
	const struct lga_irm_bw *rd = &irm->bw[LGA_IRM_MASTER_READ];
	const struct lga_irm_bw *wr = &irm->bw[LGA_IRM_MASTER_WRITE];
	struct lga_irm_vote v = {
		.rd_avg = lga_irm_kbps_to_mbps(rd->avg),
		.wr_avg = lga_irm_kbps_to_mbps(wr->avg),
		.rd_rt = lga_irm_kbps_to_mbps(rd->rt),
		.wr_rt = lga_irm_kbps_to_mbps(wr->rt),
		.rd_peak = lga_irm_kbps_to_mbps(rd->peak),
		.wr_peak = lga_irm_kbps_to_mbps(wr->peak),
	};

	return lga_irm_commit(irm, &v);
}

/* Nothing is voted at boot until a consumer asks. */
static int lga_irm_get_bw(struct icc_node *node, u32 *avg, u32 *peak)
{
	*avg = 0;
	*peak = 0;
	return 0;
}

static struct icc_node_data *lga_irm_xlate(const struct of_phandle_args *spec,
					   void *data)
{
	struct icc_node_data *ndata;
	struct icc_node *node;

	if (spec->args_count != 2 ||
	    spec->args[1] & ~LGA_IRM_TAG_REAL_TIME)
		return ERR_PTR(-EINVAL);

	node = of_icc_xlate_onecell(spec, data);
	if (IS_ERR(node))
		return ERR_CAST(node);

	ndata = kzalloc_obj(*ndata);
	if (!ndata)
		return ERR_PTR(-ENOMEM);

	ndata->node = node;
	ndata->tag = spec->args[1];
	return ndata;
}

static int lga_irm_probe(struct platform_device *pdev)
{
	static const char * const names[] = {
		[LGA_IRM_MASTER_READ] = "read",
		[LGA_IRM_MASTER_WRITE] = "write",
		[LGA_IRM_SLAVE_MEMORY] = "memory",
	};
	struct device *dev = &pdev->dev;
	struct icc_onecell_data *cells;
	struct lga_irm *irm;
	u32 ack_bit;
	int i, ret;

	ret = of_property_read_u32(dev->of_node, "google,ack-bit", &ack_bit);
	if (ret || ack_bit > 31)
		return dev_err_probe(dev, ret ?: -EINVAL,
				     "invalid google,ack-bit\n");

	cells = devm_kzalloc(dev, struct_size(cells, nodes, ARRAY_SIZE(names)),
			     GFP_KERNEL);
	if (!cells)
		return -ENOMEM;
	cells->num_nodes = ARRAY_SIZE(names);

	/*
	 * The completion callback can run after its CPM client is freed, so
	 * once the client exists the state it uses is never freed.
	 */
	irm = kzalloc_obj(*irm);
	if (!irm)
		return -ENOMEM;

	irm->dev = dev;
	irm->ack_mask = BIT(ack_bit);
	spin_lock_init(&irm->state_lock);
	init_completion(&irm->done);
	irm->state = LGA_IRM_IDLE;

	irm->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(irm->base)) {
		ret = PTR_ERR(irm->base);
		goto err_free;
	}

	irm->provider.dev = dev;
	irm->provider.set = lga_irm_set;
	irm->provider.pre_aggregate = lga_irm_pre_aggregate;
	irm->provider.aggregate = lga_irm_aggregate;
	irm->provider.get_bw = lga_irm_get_bw;
	irm->provider.xlate_extended = lga_irm_xlate;
	irm->provider.data = cells;
	icc_provider_init(&irm->provider);

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct icc_node *node = icc_node_create_dyn();

		if (IS_ERR(node)) {
			ret = PTR_ERR(node);
			goto err_nodes;
		}
		node->name = devm_kasprintf(dev, GFP_KERNEL, "%s-%s",
					    dev_name(dev), names[i]);
		if (i != LGA_IRM_SLAVE_MEMORY)
			node->data = &irm->bw[i];
		icc_node_add(node, &irm->provider);
		cells->nodes[i] = node;
	}

	for (i = LGA_IRM_MASTER_READ; i <= LGA_IRM_MASTER_WRITE; i++) {
		ret = icc_link_nodes(cells->nodes[i],
				     &cells->nodes[LGA_IRM_SLAVE_MEMORY]);
		if (ret)
			goto err_nodes;
	}

	irm->client = cpm_iface_request_client(dev, LGA_IRM_CPM_SRC_ID,
					       lga_irm_rx, irm);
	if (IS_ERR(irm->client)) {
		ret = dev_err_probe(dev, PTR_ERR(irm->client),
				    "failed to request CPM client\n");
		goto err_nodes;
	}

	ret = icc_provider_register(&irm->provider);
	if (ret) {
		cpm_iface_free_client(irm->client);
		icc_nodes_remove(&irm->provider);
		/* irm stays allocated: the callback may still be running. */
		return ret;
	}

	return 0;

err_nodes:
	icc_nodes_remove(&irm->provider);
err_free:
	kfree(irm);
	return ret;
}

static const struct of_device_id lga_irm_of_match[] = {
	{ .compatible = "google,lga-irm" },
	{ }
};

static struct platform_driver lga_irm_driver = {
	.probe = lga_irm_probe,
	.driver = {
		.name = "google-lga-irm",
		.of_match_table = lga_irm_of_match,
		.sync_state = icc_sync_state,
		/*
		 * The CPM interface can still be running the completion
		 * callback after the client is freed, so the provider stays
		 * bound once probed.
		 */
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(lga_irm_driver);
