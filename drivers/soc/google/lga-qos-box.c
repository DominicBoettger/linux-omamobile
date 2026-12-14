// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G5 (Laguna) bus master QoS box.
 *
 * A QoS box maps a bus master's traffic to fabric virtual channels, limits
 * its outstanding read and write transactions and throttles them per
 * level. It holds two policies of the same layout, the active (default)
 * policy and the null policy. The display controller's ports need their boxes configured so
 * that its real-time reads keep their share of the fabric while other
 * masters (the GPU) wake up and load it.
 *
 * The configuration is written, committed and read back at probe. The box
 * sits in its master's power domain: after that domain powers on again
 * the box is checked and, if it no longer holds its configuration,
 * written again and read back.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>

#define LGA_QOS_BOX_COMMIT		0x04
#define LGA_QOS_BOX_COMMIT_LOAD		0x31
#define LGA_QOS_BOX_COMMIT_APPLY	0x01
#define LGA_QOS_BOX_VC_MAP0		0x08
#define LGA_QOS_BOX_VC_MAP1		0x0c
/* Two policy banks of 25 words: the active policy and the null policy. */
#define LGA_QOS_BOX_POLICY_WORDS	25
#define LGA_QOS_BOX_DEFAULT_POLICY	0x10
#define LGA_QOS_BOX_NULL_POLICY		0x13c
/* Word offsets inside a policy bank. */
#define LGA_QOS_BOX_OVERRIDE		0x00
#define LGA_QOS_BOX_MO_ENABLE		0x1c
#define LGA_QOS_BOX_THROTTLE_RD		0x20
#define LGA_QOS_BOX_THROTTLE_WR		0x24

#define LGA_QOS_BOX_ARQOS_OVRD_EN	BIT(0)
#define LGA_QOS_BOX_AWQOS_OVRD_EN	BIT(8)

struct lga_qos_box {
	struct device *dev;
	void __iomem *base;
	struct notifier_block genpd_nb;
	u32 policy[2][LGA_QOS_BOX_POLICY_WORDS];
	u32 vc_map[2];
	unsigned int rewrite_errors;
	bool rewrite_logged;
};

static const unsigned int lga_qos_box_bank[2] = {
	LGA_QOS_BOX_DEFAULT_POLICY, LGA_QOS_BOX_NULL_POLICY,
};

static void lga_qos_box_write(struct lga_qos_box *box)
{
	unsigned int b, i;

	writel(box->vc_map[0], box->base + LGA_QOS_BOX_VC_MAP0);
	writel(box->vc_map[1], box->base + LGA_QOS_BOX_VC_MAP1);
	for (b = 0; b < 2; b++)
		for (i = 0; i < LGA_QOS_BOX_POLICY_WORDS; i++)
			writel(box->policy[b][i],
			       box->base + lga_qos_box_bank[b] + i * sizeof(u32));
	/* Load both banks, then apply, with a 1 us wait after each step. */
	writel(LGA_QOS_BOX_COMMIT_LOAD, box->base + LGA_QOS_BOX_COMMIT);
	udelay(1);
	writel(LGA_QOS_BOX_COMMIT_APPLY, box->base + LGA_QOS_BOX_COMMIT);
	udelay(1);
}

static bool lga_qos_box_matches(struct lga_qos_box *box)
{
	unsigned int b, i;

	if (readl(box->base + LGA_QOS_BOX_VC_MAP0) != box->vc_map[0] ||
	    readl(box->base + LGA_QOS_BOX_VC_MAP1) != box->vc_map[1])
		return false;
	for (b = 0; b < 2; b++)
		for (i = 0; i < LGA_QOS_BOX_POLICY_WORDS; i++)
			if (readl(box->base + lga_qos_box_bank[b] + i * sizeof(u32)) !=
			    box->policy[b][i])
				return false;
	return true;
}

static int lga_qos_box_genpd_notify(struct notifier_block *nb,
				    unsigned long action, void *data)
{
	struct lga_qos_box *box = container_of(nb, struct lga_qos_box, genpd_nb);

	if (action != GENPD_NOTIFY_ON || lga_qos_box_matches(box))
		return NOTIFY_OK;

	/*
	 * A power-on notification also follows an aborted power-off, so a
	 * mismatch here is reported as such, not as lost retention.
	 */
	lga_qos_box_write(box);
	if (!lga_qos_box_matches(box)) {
		box->rewrite_errors++;
		dev_err(box->dev,
			"configuration mismatch at power-on, rewrite failed (%u)\n",
			box->rewrite_errors);
		return NOTIFY_OK;
	}
	if (!box->rewrite_logged) {
		box->rewrite_logged = true;
		dev_info(box->dev,
			 "configuration mismatch at power-on, rewrite verified\n");
	}
	return NOTIFY_OK;
}

/* One policy bank from its child node ("default-policy", "null-policy"). */
static int lga_qos_box_parse_policy(struct lga_qos_box *box, const char *name,
				    u32 *policy)
{
	struct device_node *np;
	u32 mo = 0, throttle[2] = { 0, 0 }, ovrd = 0;
	int ret;

	np = of_get_child_by_name(box->dev->of_node, name);
	if (!np)
		return dev_err_probe(box->dev, -EINVAL, "no %s\n", name);

	ret = of_property_read_u32(np, "google,mo-limit-enable", &mo);
	if ((ret && ret != -EINVAL) || mo > 3) {
		ret = dev_err_probe(box->dev, -EINVAL,
				    "bad %s google,mo-limit-enable\n", name);
		goto out;
	}
	ret = of_property_read_u32_array(np, "google,throttle", throttle, 2);
	if (ret && ret != -EINVAL) {
		ret = dev_err_probe(box->dev, ret, "bad %s google,throttle\n", name);
		goto out;
	}
	if (of_property_read_bool(np, "google,arqos-override-enable"))
		ovrd |= LGA_QOS_BOX_ARQOS_OVRD_EN;
	if (of_property_read_bool(np, "google,awqos-override-enable"))
		ovrd |= LGA_QOS_BOX_AWQOS_OVRD_EN;

	policy[LGA_QOS_BOX_OVERRIDE / sizeof(u32)] = ovrd;
	policy[LGA_QOS_BOX_MO_ENABLE / sizeof(u32)] = mo;
	policy[LGA_QOS_BOX_THROTTLE_RD / sizeof(u32)] = throttle[0];
	policy[LGA_QOS_BOX_THROTTLE_WR / sizeof(u32)] = throttle[1];
	ret = 0;
out:
	of_node_put(np);
	return ret;
}

static int lga_qos_box_parse(struct lga_qos_box *box)
{
	int ret;

	ret = of_property_read_u32_array(box->dev->of_node, "google,vc-map",
					 box->vc_map, 2);
	if (ret)
		return dev_err_probe(box->dev, ret, "no google,vc-map\n");
	ret = lga_qos_box_parse_policy(box, "default-policy", box->policy[0]);
	if (ret)
		return ret;
	return lga_qos_box_parse_policy(box, "null-policy", box->policy[1]);
}

static void lga_qos_box_remove_notifier(void *data)
{
	dev_pm_genpd_remove_notifier(data);
}

static int lga_qos_box_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct lga_qos_box *box;
	int ret;

	box = devm_kzalloc(dev, sizeof(*box), GFP_KERNEL);
	if (!box)
		return -ENOMEM;
	box->dev = dev;

	box->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(box->base))
		return PTR_ERR(box->base);

	ret = lga_qos_box_parse(box);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/*
	 * Hold the domain on while the notifier is added and the box is
	 * written, so no power-off/on goes unobserved.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power domain did not come up\n");

	box->genpd_nb.notifier_call = lga_qos_box_genpd_notify;
	ret = dev_pm_genpd_add_notifier(dev, &box->genpd_nb);
	if (ret) {
		dev_err_probe(dev, ret, "no power domain notifier\n");
		goto out_put;
	}
	ret = devm_add_action_or_reset(dev, lga_qos_box_remove_notifier, dev);
	if (ret)
		goto out_put;

	lga_qos_box_write(box);
	if (!lga_qos_box_matches(box))
		ret = dev_err_probe(dev, -EIO, "configuration does not read back\n");
out_put:
	pm_runtime_put(dev);
	return ret;
}

static const struct of_device_id lga_qos_box_of_match[] = {
	{ .compatible = "google,lga-qos-box" },
	{ }
};
MODULE_DEVICE_TABLE(of, lga_qos_box_of_match);

static struct platform_driver lga_qos_box_driver = {
	.probe = lga_qos_box_probe,
	.driver = {
		.name = "google-lga-qos-box",
		.of_match_table = lga_qos_box_of_match,
	},
};
module_platform_driver(lga_qos_box_driver);

MODULE_DESCRIPTION("Google Tensor G5 (Laguna) bus master QoS box");
MODULE_LICENSE("GPL");
