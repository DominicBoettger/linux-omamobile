// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google CPM mailbox interrupt controller driver.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <soc/google/goog_cpm_service_ids.h>
#include <soc/google/goog_mba_cpm_iface.h>

#define CPM_IRQ_COUNT			512
#define CPM_IRQ_MBOX_TIMEOUT_MS		1000

#define CPM_IRQ_CMD_SET_MASK		0x3
#define CPM_IRQ_CMD_SET_TYPE		0x5

#define CPM_IRQ_MSG_CMD_MASK		GENMASK(31, 24)
#define CPM_IRQ_MSG_ARG_MASK		GENMASK(15, 8)
#define CPM_IRQ_MSG_NUM_MASK		GENMASK(7, 0)
#define CPM_IRQ_RSP_STATUS_MASK		GENMASK(31, 24)

struct cpm_irq_priv {
	struct device *dev;
	struct cpm_iface_client *client;
	struct irq_domain *domain;
	u32 dst_channel;
	u32 service_id;
	struct mutex bus_lock;
	DECLARE_BITMAP(masked, CPM_IRQ_COUNT);
	DECLARE_BITMAP(mask_dirty, CPM_IRQ_COUNT);
	DECLARE_BITMAP(type_dirty, CPM_IRQ_COUNT);
	u8 type[CPM_IRQ_COUNT];
};

static void cpm_irq_rx_callback(u32 context, void *msg, void *priv_data)
{
	struct cpm_irq_priv *priv = priv_data;
	struct cpm_iface_payload *payload = msg;
	u32 hwirq;
	int ret;

	if (!payload)
		return;

	hwirq = le32_to_cpu(payload->payload[0]);
	ret = generic_handle_domain_irq_safe(priv->domain, hwirq);
	if (ret)
		dev_err(priv->dev, "failed to dispatch cpm hwirq %u: %d\n", hwirq, ret);
}

static void cpm_irq_mask(struct irq_data *d)
{
	struct cpm_irq_priv *priv = irq_data_get_irq_chip_data(d);

	set_bit(d->hwirq, priv->masked);
	set_bit(d->hwirq, priv->mask_dirty);
}

static void cpm_irq_unmask(struct irq_data *d)
{
	struct cpm_irq_priv *priv = irq_data_get_irq_chip_data(d);

	clear_bit(d->hwirq, priv->masked);
	set_bit(d->hwirq, priv->mask_dirty);
}

static int cpm_irq_set_type(struct irq_data *d, unsigned int flow_type)
{
	struct cpm_irq_priv *priv = irq_data_get_irq_chip_data(d);

	if (d->hwirq >= CPM_IRQ_COUNT)
		return -EINVAL;

	if (flow_type > 0xf)
		return -EINVAL;

	if (priv->type[d->hwirq] == (u8)flow_type)
		return 0;

	priv->type[d->hwirq] = (u8)flow_type;
	set_bit(d->hwirq, priv->type_dirty);

	return 0;
}

static void cpm_irq_bus_lock(struct irq_data *d)
{
	struct cpm_irq_priv *priv = irq_data_get_irq_chip_data(d);

	mutex_lock(&priv->bus_lock);
}

static int cpm_irq_send_cmd(struct cpm_irq_priv *priv, u8 cmd, u8 arg, u32 hwirq)
{
	struct cpm_iface_payload req_msg = {};
	struct cpm_iface_payload resp_msg = {};
	struct cpm_iface_req req = {
		.msg_type = REQUEST_MSG,
		.req_msg = &req_msg,
		.resp_msg = &resp_msg,
		.dst_id = priv->dst_channel,
		.tout_ms = CPM_IRQ_MBOX_TIMEOUT_MS,
	};
	u32 status;
	int ret;

	req_msg.payload[0] = cpu_to_le32(
		FIELD_PREP(CPM_IRQ_MSG_CMD_MASK, cmd) |
		FIELD_PREP(CPM_IRQ_MSG_ARG_MASK, arg) |
		FIELD_PREP(CPM_IRQ_MSG_NUM_MASK, hwirq));

	/* Rango RTC SET_MASK has no observed service reply. Wait for TX. */
	if (cmd == CPM_IRQ_CMD_SET_MASK && !hwirq &&
	    priv->service_id == CPM_AP_NS_IRQ_SERVICE &&
	    priv->dst_channel == CPM_AP_NS_IRQ_SERVICE &&
	    of_machine_is_compatible("google,lga-rango")) {
		req.msg_type = ONEWAY_MSG;
		req.resp_msg = NULL;
	}

	ret = cpm_send_message(priv->client, &req);
	if (ret) {
		dev_err(priv->dev, "cpm irq cmd %u hwirq %u send failed: %d\n",
			cmd, hwirq, ret);
		return ret;
	}

	if (req.msg_type == ONEWAY_MSG)
		return 0;

	status = FIELD_GET(CPM_IRQ_RSP_STATUS_MASK, le32_to_cpu(resp_msg.payload[0]));
	if (status) {
		dev_err(priv->dev, "cpm irq cmd %u hwirq %u status %u\n",
			cmd, hwirq, status);
		return -EIO;
	}

	return 0;
}

/*
 * Bring the CPM up to date. Failed transfers stay dirty, for the
 * next call and for cpm_irq_suspend(): the irq core cannot be told.
 */
static int cpm_irq_sync(struct cpm_irq_priv *priv, u32 hwirq)
{
	int mask_ret = 0, type_ret = 0;

	lockdep_assert_held(&priv->bus_lock);

	if (test_bit(hwirq, priv->mask_dirty)) {
		mask_ret = cpm_irq_send_cmd(priv, CPM_IRQ_CMD_SET_MASK,
					    test_bit(hwirq, priv->masked) ? 1 : 0,
					    hwirq);
		if (!mask_ret)
			clear_bit(hwirq, priv->mask_dirty);
	}

	if (test_bit(hwirq, priv->type_dirty)) {
		type_ret = cpm_irq_send_cmd(priv, CPM_IRQ_CMD_SET_TYPE,
					    priv->type[hwirq], hwirq);
		if (!type_ret)
			clear_bit(hwirq, priv->type_dirty);
	}

	return mask_ret ?: type_ret;
}

static void cpm_irq_bus_sync_unlock(struct irq_data *d)
{
	struct cpm_irq_priv *priv = irq_data_get_irq_chip_data(d);

	cpm_irq_sync(priv, d->hwirq);
	mutex_unlock(&priv->bus_lock);
}

/* An interrupt the CPM does not know to be in use could not end the sleep. */
static int cpm_irq_suspend(struct device *dev)
{
	struct cpm_irq_priv *priv = dev_get_drvdata(dev);
	u32 hwirq;
	int ret = 0;

	mutex_lock(&priv->bus_lock);
	for (hwirq = 0; hwirq < CPM_IRQ_COUNT; hwirq++) {
		if (test_bit(hwirq, priv->masked) &&
		    !test_bit(hwirq, priv->mask_dirty))
			continue;

		ret = cpm_irq_sync(priv, hwirq);
		if (ret) {
			dev_err(dev, "cpm hwirq %u is not set up, refusing to sleep\n",
				hwirq);
			break;
		}
	}
	mutex_unlock(&priv->bus_lock);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(cpm_irq_pm_ops, cpm_irq_suspend, NULL);

static struct irq_chip cpm_irq_chip = {
	.name			= "cpm-irq",
	.irq_mask		= cpm_irq_mask,
	.irq_unmask		= cpm_irq_unmask,
	.irq_set_type		= cpm_irq_set_type,
	.irq_bus_lock		= cpm_irq_bus_lock,
	.irq_bus_sync_unlock	= cpm_irq_bus_sync_unlock,
	.flags			= IRQCHIP_SKIP_SET_WAKE,
};

static int cpm_irq_domain_map(struct irq_domain *domain, unsigned int virq,
			      irq_hw_number_t hwirq)
{
	struct cpm_irq_priv *priv = domain->host_data;

	irq_set_chip_data(virq, priv);
	irq_set_chip_and_handler(virq, &cpm_irq_chip, handle_simple_irq);

	return 0;
}

static const struct irq_domain_ops cpm_irq_domain_ops = {
	.map	= cpm_irq_domain_map,
	.xlate	= irq_domain_xlate_twocell,
};

static void cpm_irq_free_client(void *data)
{
	struct cpm_irq_priv *priv = data;

	if (!IS_ERR_OR_NULL(priv->client)) {
		cpm_iface_free_client(priv->client);
		priv->client = NULL;
	}
}

static void cpm_irq_remove_domain(void *data)
{
	struct cpm_irq_priv *priv = data;

	if (priv->domain) {
		irq_domain_remove(priv->domain);
		priv->domain = NULL;
	}
}

static int cpm_irq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct cpm_irq_priv *priv;
	int ret;

	if (!dev->of_node)
		return -ENODEV;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->dst_channel = CPM_AP_NS_IRQ_SERVICE;
	priv->service_id = CPM_AP_NS_IRQ_SERVICE;
	of_property_read_u32(dev->of_node, "mba-dest-channel", &priv->dst_channel);
	of_property_read_u32(dev->of_node, "mba-dest-service-id", &priv->service_id);
	mutex_init(&priv->bus_lock);
	bitmap_fill(priv->masked, CPM_IRQ_COUNT);
	platform_set_drvdata(pdev, priv);

	priv->client = cpm_iface_request_client(dev, priv->service_id,
						cpm_irq_rx_callback, priv);
	if (IS_ERR(priv->client)) {
		ret = PTR_ERR(priv->client);
		priv->client = NULL;
		return dev_err_probe(dev, ret, "failed to request CPM client\n");
	}

	ret = devm_add_action_or_reset(dev, cpm_irq_free_client, priv);
	if (ret)
		return ret;

	priv->domain = irq_domain_create_linear(of_fwnode_handle(dev->of_node),
						CPM_IRQ_COUNT,
						&cpm_irq_domain_ops, priv);
	if (!priv->domain)
		return -ENOMEM;

	return devm_add_action_or_reset(dev, cpm_irq_remove_domain, priv);
}

static const struct of_device_id cpm_irq_of_match[] = {
	{ .compatible = "google,cpm-irq" },
	{}
};
MODULE_DEVICE_TABLE(of, cpm_irq_of_match);

static struct platform_driver cpm_irq_driver = {
	.probe = cpm_irq_probe,
	.driver = {
		.name = "google-cpm-irq",
		.of_match_table = cpm_irq_of_match,
		.pm = pm_sleep_ptr(&cpm_irq_pm_ops),
	},
};
module_platform_driver(cpm_irq_driver);

MODULE_DESCRIPTION("Google CPM mailbox interrupt controller driver");
MODULE_LICENSE("GPL");
