// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTC driver for Dialog Semiconductor DA9188 / DA9189 PMICs over Google CPM MBA.
 */

#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/mfd/da9188.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/rtc.h>
#include <soc/google/goog_cpm_service_ids.h>

/* 2020-01-01 00:00:00 UTC */
#define DA9188_RTC_EPOCH_SEC	0x5e0be100ULL

struct da9188_rtc {
	struct device *dev;
	struct rtc_device *rtc;
	struct da9188_mbox mbox;
	u32 dst_channel;
};

static int da9188_rtc_mb_cmd(struct da9188_rtc *priv, enum da9188_mb_rtc_cmd cmd,
			     const struct da9188_mbox_data *req_data,
			     struct da9188_mbox_data *resp_data)
{
	return da9188_mbox_xfer(priv->dev, &priv->mbox, priv->dst_channel,
				DA9188_MB_TARGET_RTC, cmd, 0,
				req_data, resp_data);
}

static int da9188_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);
	struct da9188_mbox_data resp_data = {};
	time64_t secs;
	int ret;

	ret = da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_GET_IS_NONCE_VALID,
				NULL, &resp_data);
	if (ret)
		return ret;

	if (!resp_data.data[0])
		return -EINVAL;

	ret = da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_GET_TIME, NULL, &resp_data);
	if (ret)
		return ret;

	secs = (time64_t)resp_data.data[0] + DA9188_RTC_EPOCH_SEC;
	rtc_time64_to_tm(secs, tm);

	return 0;
}

static int da9188_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);
	struct da9188_mbox_data req_data = {};
	time64_t secs = rtc_tm_to_time64(tm);
	int ret;

	if (secs < (time64_t)DA9188_RTC_EPOCH_SEC) {
		dev_err(dev, "time %lld precedes DA9188 RTC epoch\n", secs);
		return -EINVAL;
	}

	req_data.data[0] = (u32)(secs - DA9188_RTC_EPOCH_SEC);
	ret = da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_SET_TIME, &req_data, NULL);
	if (ret)
		return ret;

	return da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_SET_NONCE_TO_VALID,
				 NULL, NULL);
}

static int da9188_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);
	struct da9188_mbox_data resp_data = {};
	time64_t secs;
	int ret;

	ret = da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_GET_ALARM, NULL, &resp_data);
	if (ret)
		return ret;

	alrm->enabled = !!resp_data.data[0];
	secs = (time64_t)resp_data.data[1] + DA9188_RTC_EPOCH_SEC;
	rtc_time64_to_tm(secs, &alrm->time);

	return 0;
}

static int da9188_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);
	struct da9188_mbox_data req_data = {};
	time64_t secs = rtc_tm_to_time64(&alrm->time);

	if (secs < (time64_t)DA9188_RTC_EPOCH_SEC) {
		dev_err(dev, "alarm time %lld precedes DA9188 RTC epoch\n", secs);
		return -EINVAL;
	}

	req_data.data[0] = alrm->enabled ? 1 : 0;
	req_data.data[1] = (u32)(secs - DA9188_RTC_EPOCH_SEC);

	return da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_SET_ALARM, &req_data, NULL);
}

static int da9188_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);
	struct da9188_mbox_data req_data = {};

	req_data.data[0] = enabled ? 1 : 0;

	return da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_SET_ALARM_IRQ_ENABLE,
				 &req_data, NULL);
}

static const struct rtc_class_ops da9188_rtc_ops = {
	.read_time		= da9188_rtc_read_time,
	.set_time		= da9188_rtc_set_time,
	.read_alarm		= da9188_rtc_read_alarm,
	.set_alarm		= da9188_rtc_set_alarm,
	.alarm_irq_enable	= da9188_rtc_alarm_irq_enable,
};

static irqreturn_t da9188_rtc_irq_handler(int irq, void *data)
{
	struct da9188_rtc *priv = data;

	if (priv->rtc)
		rtc_update_irq(priv->rtc, 1, RTC_IRQF | RTC_AF);

	return IRQ_HANDLED;
}

static int da9188_rtc_ensure_valid_nonce(struct da9188_rtc *priv)
{
	struct da9188_mbox_data data = {};
	int ret;

	ret = da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_GET_IS_NONCE_VALID,
				NULL, &data);
	if (ret || data.data[0])
		return ret;

	data.data[0] = 0;
	ret = da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_SET_TIME, &data, NULL);
	if (ret)
		return ret;

	return da9188_rtc_mb_cmd(priv, DA9188_RTC_CMD_SET_NONCE_TO_VALID,
				 NULL, NULL);
}

static int da9188_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct da9188_rtc *priv;
	int irq, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->dst_channel = CPM_COMMON_PMIC_SERVICE;
	of_property_read_u32(dev->of_node, "mba-dest-channel", &priv->dst_channel);
	platform_set_drvdata(pdev, priv);

	ret = da9188_devm_mbox_request(dev, &priv->mbox);
	if (ret)
		return ret;

	ret = da9188_rtc_ensure_valid_nonce(priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize RTC nonce\n");

	priv->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(priv->rtc))
		return PTR_ERR(priv->rtc);

	priv->rtc->ops = &da9188_rtc_ops;
	priv->rtc->range_min = DA9188_RTC_EPOCH_SEC;
	priv->rtc->range_max = U32_MAX;

	irq = platform_get_irq_optional(pdev, 0);
	if (irq < 0 && irq != -ENXIO)
		return irq;

	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL,
						da9188_rtc_irq_handler,
						IRQF_ONESHOT, "da9188-rtc", priv);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request rtc alarm irq\n");

		if (of_property_read_bool(dev->of_node, "wakeup-source")) {
			ret = devm_device_init_wakeup(dev);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to init wakeup\n");

			ret = devm_pm_set_wake_irq(dev, irq);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to set wake irq\n");
		}
	} else {
		clear_bit(RTC_FEATURE_ALARM, priv->rtc->features);
	}

	return devm_rtc_register_device(priv->rtc);
}

static const struct platform_device_id da9188_rtc_id_table[] = {
	{ "da9188-rtc", 0 },
	{}
};
MODULE_DEVICE_TABLE(platform, da9188_rtc_id_table);

static const struct of_device_id da9188_rtc_of_match[] = {
	{ .compatible = "google,da9188-rtc" },
	{}
};
MODULE_DEVICE_TABLE(of, da9188_rtc_of_match);

static struct platform_driver da9188_rtc_driver = {
	.probe		= da9188_rtc_probe,
	.id_table	= da9188_rtc_id_table,
	.driver = {
		.name		= "da9188-rtc",
		.of_match_table	= da9188_rtc_of_match,
	},
};
module_platform_driver(da9188_rtc_driver);

MODULE_DESCRIPTION("DA9188 / DA9189 PMIC RTC driver");
MODULE_LICENSE("GPL");
