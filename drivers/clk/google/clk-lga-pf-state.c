// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Laguna (Tensor G5) CPM PF-state clock.
 *
 * Some Laguna clock domains (for example the display controller core) run
 * at a performance level selected by the Central Power Manager (CPM). The
 * levels and their rates are discovered through the CPM power-block
 * service. A rate is requested by sending the level of the exact operating
 * point to the CPM LPCM service, and the live level is read back the same
 * way.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/string.h>
#include <linux/types.h>
#include <soc/google/goog_cpm_service_ids.h>
#include <soc/google/goog_mba_cpm_iface.h>

#define LGA_PF_MAX_DOMAINS		48U
#define LGA_PF_MAX_OPPS			32U
#define LGA_PF_MBOX_TIMEOUT_MS		3000U
#define LGA_PF_BUSY_RETRIES		2U

#define LGA_PWRBLK_CMD_GET_NUM_DOMAINS	0x0003U
#define LGA_PWRBLK_CMD_GET_DOM_INFO	0x0103U
#define LGA_PWRBLK_CMD_GET_OPPS		0x0203U
#define LGA_PWRBLK_CMD_MASK		GENMASK(15, 0)
#define LGA_PWRBLK_DOM_MASK		GENMASK(23, 16)
#define LGA_PWRBLK_PAIR_MASK		GENMASK(31, 24)
#define LGA_PWRBLK_COUNT_MASK		GENMASK(7, 0)

#define LGA_OPP_FREQ_MASK		GENMASK(13, 0)
#define LGA_OPP_ENABLE_BIT		BIT(14)
#define LGA_OPP_VALID_BIT		BIT(30)
#define LGA_OPP_FLAGS_MASK		(LGA_OPP_ENABLE_BIT | LGA_OPP_VALID_BIT)

#define LGA_LPCM_CMD_SET_PF_STATE	0x00U
#define LGA_LPCM_CMD_GET_PF_STATE	0x03U
#define LGA_LPCM_CMD_MASK		GENMASK(7, 0)
#define LGA_LPCM_ID_MASK		GENMASK(15, 8)
#define LGA_LPCM_LEVEL_MASK		GENMASK(23, 16)
#define LGA_LPCM_RESP_LEVEL_MASK	GENMASK(15, 8)

struct lga_pf_opp {
	unsigned long rate;
	u8 level;
};

struct lga_pf_clk {
	struct clk_hw hw;
	struct device *dev;
	struct cpm_iface_client *client;
	struct mutex lock; /* serializes CPM requests and the cached level */
	const char *domain_name;
	u32 lpcm_id;
	unsigned int nr_opps;
	struct lga_pf_opp opps[LGA_PF_MAX_OPPS];
	unsigned long cur_rate;
};

static struct lga_pf_clk *to_lga_pf_clk(struct clk_hw *hw)
{
	return container_of(hw, struct lga_pf_clk, hw);
}

static int lga_pf_send(struct lga_pf_clk *pf, u8 dst, u32 word0,
		       struct cpm_iface_payload *resp)
{
	struct cpm_iface_payload req_msg = { .payload = { word0, 0, 0 } };
	struct cpm_iface_req req = {
		.msg_type = REQUEST_MSG,
		.req_msg = &req_msg,
		.resp_msg = resp,
		.dst_id = dst,
		.tout_ms = LGA_PF_MBOX_TIMEOUT_MS,
	};

	memset(resp, 0, sizeof(*resp));
	return cpm_send_message(pf->client, &req);
}

/* LPCM requests answer with a nonzero first word while the CPM is busy. */
static int lga_pf_send_lpcm(struct lga_pf_clk *pf, u32 word0,
			    struct cpm_iface_payload *resp)
{
	unsigned int attempt;
	int ret;

	for (attempt = 0; attempt < LGA_PF_BUSY_RETRIES; attempt++) {
		ret = lga_pf_send(pf, CPM_COMMON_LPCM_SERVICE, word0, resp);
		if (ret)
			return ret;
		if (!resp->payload[0])
			return 0;
		usleep_range(50, 100);
	}

	return -EIO;
}

static const struct lga_pf_opp *lga_pf_find_rate(const struct lga_pf_clk *pf,
						 unsigned long rate)
{
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++)
		if (pf->opps[i].rate == rate)
			return &pf->opps[i];
	return NULL;
}

static const struct lga_pf_opp *lga_pf_find_level(const struct lga_pf_clk *pf,
						  u8 level)
{
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++)
		if (pf->opps[i].level == level)
			return &pf->opps[i];
	return NULL;
}

static int lga_pf_read_rate(struct lga_pf_clk *pf, unsigned long *rate)
{
	struct cpm_iface_payload resp;
	const struct lga_pf_opp *opp;
	u8 level;
	int ret;

	ret = lga_pf_send_lpcm(pf, FIELD_PREP(LGA_LPCM_ID_MASK, pf->lpcm_id) |
				   FIELD_PREP(LGA_LPCM_CMD_MASK,
					      LGA_LPCM_CMD_GET_PF_STATE),
			       &resp);
	if (ret)
		return ret;

	level = FIELD_GET(LGA_LPCM_RESP_LEVEL_MASK, resp.payload[1]);
	opp = lga_pf_find_level(pf, level);
	if (!opp)
		return -EINVAL;

	*rate = opp->rate;
	return 0;
}

static unsigned long lga_pf_recalc_rate(struct clk_hw *hw,
					unsigned long parent_rate)
{
	struct lga_pf_clk *pf = to_lga_pf_clk(hw);
	unsigned long rate;
	int ret;

	mutex_lock(&pf->lock);
	ret = lga_pf_read_rate(pf, &rate);
	if (!ret)
		pf->cur_rate = rate;
	rate = pf->cur_rate;
	mutex_unlock(&pf->lock);

	/* The cached rate is only the last request, not the live level. */
	if (ret)
		dev_warn_ratelimited(pf->dev,
				     "%s: level read failed: %d, reporting %lu Hz from cache\n",
				     pf->domain_name, ret, rate);
	return rate;
}

/* Round up to the lowest operating point that meets the request. */
static int lga_pf_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	struct lga_pf_clk *pf = to_lga_pf_clk(hw);
	unsigned long best = 0, top = 0;
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++) {
		unsigned long f = pf->opps[i].rate;

		if (f > top)
			top = f;
		if (f >= req->rate && (!best || f < best))
			best = f;
	}

	req->rate = best ? best : top;
	return 0;
}

static int lga_pf_set_rate(struct clk_hw *hw, unsigned long rate,
			   unsigned long parent_rate)
{
	struct lga_pf_clk *pf = to_lga_pf_clk(hw);
	struct cpm_iface_payload resp;
	const struct lga_pf_opp *opp;
	int ret;

	opp = lga_pf_find_rate(pf, rate);
	if (!opp)
		return -EINVAL;

	mutex_lock(&pf->lock);
	ret = lga_pf_send_lpcm(pf, FIELD_PREP(LGA_LPCM_LEVEL_MASK, opp->level) |
				   FIELD_PREP(LGA_LPCM_ID_MASK, pf->lpcm_id) |
				   FIELD_PREP(LGA_LPCM_CMD_MASK,
					      LGA_LPCM_CMD_SET_PF_STATE),
			       &resp);
	if (!ret)
		pf->cur_rate = rate;
	mutex_unlock(&pf->lock);

	if (ret)
		dev_err_ratelimited(pf->dev, "%s: level %u request failed: %d\n",
				    pf->domain_name, opp->level, ret);
	return ret;
}

static const struct clk_ops lga_pf_clk_ops = {
	.recalc_rate = lga_pf_recalc_rate,
	.determine_rate = lga_pf_determine_rate,
	.set_rate = lga_pf_set_rate,
};

/*
 * The power-block service lists the operating points of each CPM domain by
 * index. Keep that index as the level. Entries without either flag are
 * absent; valid entries without the enable flag are disabled for this part.
 */
static int lga_pf_query_opps(struct lga_pf_clk *pf)
{
	struct cpm_iface_payload resp;
	unsigned int nr_domains, dom, pair, slot, nr;
	char name[9];
	int ret;

	ret = lga_pf_send(pf, CPM_COMMON_PWRBLK_SERVICE,
			  LGA_PWRBLK_CMD_GET_NUM_DOMAINS, &resp);
	if (ret)
		return ret;

	nr_domains = min(FIELD_GET(LGA_PWRBLK_COUNT_MASK, resp.payload[0]),
			 LGA_PF_MAX_DOMAINS);

	for (dom = 0; dom < nr_domains; dom++) {
		ret = lga_pf_send(pf, CPM_COMMON_PWRBLK_SERVICE,
				  FIELD_PREP(LGA_PWRBLK_CMD_MASK,
					     LGA_PWRBLK_CMD_GET_DOM_INFO) |
				  FIELD_PREP(LGA_PWRBLK_DOM_MASK, dom), &resp);
		if (ret)
			return ret;

		memcpy(name, &resp.payload[1], 8);
		name[8] = '\0';
		if (strcmp(name, pf->domain_name))
			continue;

		nr = min(FIELD_GET(LGA_PWRBLK_COUNT_MASK, resp.payload[0]),
			 LGA_PF_MAX_OPPS);
		for (pair = 0; pair < nr; pair += 2) {
			ret = lga_pf_send(pf, CPM_COMMON_PWRBLK_SERVICE,
					  FIELD_PREP(LGA_PWRBLK_CMD_MASK,
						     LGA_PWRBLK_CMD_GET_OPPS) |
					  FIELD_PREP(LGA_PWRBLK_DOM_MASK, dom) |
					  FIELD_PREP(LGA_PWRBLK_PAIR_MASK, pair),
					  &resp);
			if (ret)
				return ret;

			for (slot = 0; slot < 2 && pair + slot < nr; slot++) {
				u32 raw = resp.payload[1 + slot];
				u32 mhz = FIELD_GET(LGA_OPP_FREQ_MASK, raw);

				if (!(raw & LGA_OPP_FLAGS_MASK) || !mhz)
					continue;
				dev_dbg(pf->dev, "%s level %u: %u MHz%s\n",
					pf->domain_name, pair + slot, mhz,
					raw & LGA_OPP_ENABLE_BIT ? "" :
					" (disabled)");
				if (!(raw & LGA_OPP_ENABLE_BIT))
					continue;
				pf->opps[pf->nr_opps].rate = mhz * 1000000UL;
				pf->opps[pf->nr_opps].level = pair + slot;
				pf->nr_opps++;
			}
		}
		return pf->nr_opps ? 0 : -ENODEV;
	}

	return -ENODEV;
}

static void lga_pf_free_client(void *client)
{
	cpm_iface_free_client(client);
}

static int lga_pf_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.ops = &lga_pf_clk_ops,
		/* Other CPM clients can change the level. */
		.flags = CLK_GET_RATE_NOCACHE,
	};
	struct lga_pf_clk *pf;
	unsigned int i;
	int ret;

	pf = devm_kzalloc(dev, sizeof(*pf), GFP_KERNEL);
	if (!pf)
		return -ENOMEM;

	pf->dev = dev;
	ret = devm_mutex_init(dev, &pf->lock);
	if (ret)
		return ret;

	ret = of_property_read_string(dev->of_node, "google,domain-name",
				      &pf->domain_name);
	if (ret)
		return dev_err_probe(dev, ret, "missing google,domain-name\n");

	ret = of_property_read_u32(dev->of_node, "google,lpcm-id", &pf->lpcm_id);
	if (ret)
		return dev_err_probe(dev, ret, "missing google,lpcm-id\n");
	if (pf->lpcm_id > FIELD_MAX(LGA_LPCM_ID_MASK))
		return dev_err_probe(dev, -EINVAL, "invalid google,lpcm-id\n");

	pf->client = cpm_iface_request_client(dev, 0, NULL, NULL);
	if (IS_ERR(pf->client))
		return dev_err_probe(dev, PTR_ERR(pf->client),
				     "failed to request CPM client\n");
	ret = devm_add_action_or_reset(dev, lga_pf_free_client, pf->client);
	if (ret)
		return ret;

	ret = lga_pf_query_opps(pf);
	if (ret)
		return dev_err_probe(dev, ret, "no operating points for %s\n",
				     pf->domain_name);

	ret = lga_pf_read_rate(pf, &pf->cur_rate);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read %s level\n",
				     pf->domain_name);

	init.name = devm_kasprintf(dev, GFP_KERNEL, "%s-pf-state",
				   pf->domain_name);
	if (!init.name)
		return -ENOMEM;
	pf->hw.init = &init;

	ret = devm_clk_hw_register(dev, &pf->hw);
	if (ret)
		return ret;

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &pf->hw);
	if (ret)
		return ret;

	for (i = 0; i < pf->nr_opps; i++)
		dev_info(dev, "%s level %u: %lu MHz\n", pf->domain_name,
			 pf->opps[i].level, pf->opps[i].rate / 1000000UL);
	dev_info(dev, "%s PF-state clock at %lu MHz\n", pf->domain_name,
		 pf->cur_rate / 1000000UL);
	return 0;
}

static const struct of_device_id lga_pf_clk_of_match[] = {
	{ .compatible = "google,lga-pf-state-clock" },
	{ }
};
MODULE_DEVICE_TABLE(of, lga_pf_clk_of_match);

static struct platform_driver lga_pf_clk_driver = {
	.probe = lga_pf_clk_probe,
	.driver = {
		.name = "google-lga-pf-state-clock",
		.of_match_table = lga_pf_clk_of_match,
	},
};
module_platform_driver(lga_pf_clk_driver);

MODULE_DESCRIPTION("Google Laguna CPM PF-state clock");
MODULE_LICENSE("GPL");
