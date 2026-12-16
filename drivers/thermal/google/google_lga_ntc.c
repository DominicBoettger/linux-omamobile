// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright 2023 Google LLC
 * Google Laguna (Tensor G5) CPM board NTC thermistor driver.
 *
 * Reads the eight physical board NTC thermistor channels (0..7) managed by
 * the Central Power Manager (CPM) firmware over goog_mba_cpm_iface and
 * exposes them as standard OF thermal zones.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>
#include <soc/google/goog_cpm_service_ids.h>
#include <soc/google/goog_mba_cpm_iface.h>

/*
 * Board NTC channels 0..7:
 * 0=rfpa, 1=quiet, 2=charging, 3=usb_pwr, 4=flash, 5=disp0, 6=north, 7=soc
 */
#define LGA_NTC_MAX_SENSORS		8
#define LGA_NTC_MBOX_TIMEOUT_MS		3000

#define LGA_NTC_MSG_ENABLE		0x0008
#define LGA_NTC_MSG_READ_TEMP		0x0009
#define LGA_NTC_MSG_CMD_MASK		GENMASK(7, 0)
#define LGA_NTC_MSG_CH_MASK		GENMASK(23, 16)

#define LGA_NTC_RESP_STATUS_MASK	GENMASK(31, 24)
#define LGA_NTC_RESP_ADC_MASK		GENMASK(15, 0)

struct lga_ntc_adc_point {
	u32 adc;
	s32 temp_mc;
};

/*
 * Monotonically decreasing 16-bit NTC divider ADC counts mapped to
 * millidegrees Celsius for board thermistor conversion.
 */
static const struct lga_ntc_adc_point lga_ntc_adc_table[] = {
	{ 63500, -23000 },
	{ 61000, -10000 },
	{ 58000,  -1000 },
	{ 57000,   2000 },
	{ 52000,  12000 },
	{ 47000,  20000 },
	{ 33000,  40000 },
	{ 26000,  50000 },
	{ 20000,  61000 },
	{ 18000,  64000 },
	{ 15000,  71000 },
	{ 10000,  86000 },
	{  2900, 132000 },
};

struct lga_ntc;

struct lga_ntc_sensor {
	struct lga_ntc *ntc;
	u8 id;
};

struct lga_ntc {
	struct cpm_iface_client *client;
	struct lga_ntc_sensor sensors[LGA_NTC_MAX_SENSORS];
};

static int lga_ntc_adc_to_temp_mc(u32 adc)
{
	unsigned int i;

	if (adc >= lga_ntc_adc_table[0].adc)
		return lga_ntc_adc_table[0].temp_mc;

	for (i = 1; i < ARRAY_SIZE(lga_ntc_adc_table); i++) {
		const struct lga_ntc_adc_point *hi = &lga_ntc_adc_table[i - 1];
		const struct lga_ntc_adc_point *lo = &lga_ntc_adc_table[i];

		if (adc >= lo->adc) {
			s64 span_adc = (s64)hi->adc - lo->adc;
			s64 span_temp = (s64)lo->temp_mc - hi->temp_mc;
			s64 delta = (s64)hi->adc - adc;

			return hi->temp_mc +
			       div_s64(delta * span_temp, span_adc);
		}
	}

	return lga_ntc_adc_table[ARRAY_SIZE(lga_ntc_adc_table) - 1].temp_mc;
}

static int lga_ntc_send_cmd(struct lga_ntc *ntc, u8 cmd, u8 ch, u32 *adc_out)
{
	struct cpm_iface_payload req_msg = {
		.payload = {
			FIELD_PREP(LGA_NTC_MSG_CMD_MASK, cmd) |
			FIELD_PREP(LGA_NTC_MSG_CH_MASK, ch),
			0,
			0,
		},
	};
	struct cpm_iface_payload resp_msg = {};
	struct cpm_iface_req req = {
		.msg_type = REQUEST_MSG,
		.req_msg = &req_msg,
		.resp_msg = &resp_msg,
		.dst_id = CPM_COMMON_THERMAL_V2_SERVICE,
		.tout_ms = LGA_NTC_MBOX_TIMEOUT_MS,
	};
	int ret, status;

	ret = cpm_send_message(ntc->client, &req);
	if (ret)
		return ret;

	status = (s8)FIELD_GET(LGA_NTC_RESP_STATUS_MASK, resp_msg.payload[0]);
	if (status)
		return status < 0 ? status : -EIO;

	if (adc_out)
		*adc_out = FIELD_GET(LGA_NTC_RESP_ADC_MASK, resp_msg.payload[1]);

	return 0;
}

static int lga_ntc_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct lga_ntc_sensor *sensor = thermal_zone_device_priv(tz);
	u32 adc = 0;
	int ret;

	ret = lga_ntc_send_cmd(sensor->ntc, LGA_NTC_MSG_READ_TEMP,
			       sensor->id, &adc);
	if (ret)
		return ret;

	*temp = lga_ntc_adc_to_temp_mc(adc);
	return 0;
}

static const struct thermal_zone_device_ops lga_ntc_ops = {
	.get_temp = lga_ntc_get_temp,
};

static void lga_ntc_free_client(void *data)
{
	cpm_iface_free_client(data);
}

static int lga_ntc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct cpm_iface_client *client;
	struct lga_ntc *ntc;
	unsigned int i;
	int ret;

	ntc = devm_kzalloc(dev, sizeof(*ntc), GFP_KERNEL);
	if (!ntc)
		return -ENOMEM;

	client = cpm_iface_request_client(dev, 0, NULL, NULL);
	if (IS_ERR(client))
		return dev_err_probe(dev, PTR_ERR(client),
				     "failed to request CPM client\n");

	ret = devm_add_action_or_reset(dev, lga_ntc_free_client, client);
	if (ret)
		return ret;

	ntc->client = client;

	ret = lga_ntc_send_cmd(ntc, LGA_NTC_MSG_ENABLE, 0, NULL);
	if (ret)
		dev_warn(dev, "CPM NTC enable returned %d; continuing fail-closed\n",
			 ret);

	for (i = 0; i < LGA_NTC_MAX_SENSORS; i++) {
		struct thermal_zone_device *tzd;

		ntc->sensors[i].ntc = ntc;
		ntc->sensors[i].id = i;

		tzd = devm_thermal_of_zone_register(dev, i, &ntc->sensors[i],
						    &lga_ntc_ops);
		if (IS_ERR(tzd)) {
			if (PTR_ERR(tzd) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tzd),
					     "failed to register NTC zone %u\n",
					     i);
		}
	}

	return 0;
}

static const struct of_device_id lga_ntc_of_match[] = {
	{ .compatible = "google,lga-ntc" },
	{ }
};
MODULE_DEVICE_TABLE(of, lga_ntc_of_match);

static struct platform_driver lga_ntc_driver = {
	.probe = lga_ntc_probe,
	.driver = {
		.name = "google-lga-ntc",
		.of_match_table = lga_ntc_of_match,
	},
};
module_platform_driver(lga_ntc_driver);

MODULE_AUTHOR("Ryan Saari <ryan@smokyproduct.co>");
MODULE_DESCRIPTION("Google Laguna (Tensor G5) CPM board NTC thermistor driver");
MODULE_LICENSE("GPL");
