// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Laguna (Tensor G5) CPM Thermal Management Unit (TMU) driver.
 *
 * Queries on-die thermal zone temperatures from the Central Power Manager
 * (CPM) firmware over the CPM mailbox interface without accessing TMU MMIO
 * registers directly or installing vendor hooks.
 *
 * The CPM also caps the CPU clusters by itself when the die gets hot. It
 * sends a notice then and keeps the cap of each cluster in shared memory,
 * from where it goes to the scheduler as hardware pressure.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/sched/topology.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>
#include <soc/google/goog_cpm_service_ids.h>
#include <soc/google/goog_mba_cpm_iface.h>

/* Sensor IDs: 0=BIG, 1=BIG_MID, 2=MID, 3=LITTLE, 4=GPU, 5=TPU, 6=AUR, 7=ISP, 8=MEM, 9=AOC */
#define LGA_TMU_MAX_SENSORS		10
#define LGA_TMU_MBOX_TIMEOUT_MS		3000

#define LGA_TMU_MSG_GET_TEMP		0x0001
#define LGA_TMU_MSG_GET_SECTION		0x000c
#define LGA_TMU_MSG_GET_POWER_TABLE	0x000e
#define LGA_TMU_MSG_CMD_MASK		GENMASK(15, 0)
#define LGA_TMU_MSG_ARG_MASK		GENMASK(15, 8)
#define LGA_TMU_MSG_TZID_MASK		GENMASK(23, 16)

#define LGA_TMU_RESP_STATUS_MASK	GENMASK(31, 24)
#define LGA_TMU_RESP_TEMP_MASK		GENMASK(7, 0)
#define LGA_TMU_RESP_VERSION_MASK	GENMASK(15, 8)

/* Notices of the CPM: the service they go to, and their type. */
#define LGA_TMU_NOTICE_SRC_ID		0x6f
#define LGA_TMU_NOTICE_TYPE_MASK	GENMASK(7, 0)

enum lga_tmu_notice {
	LGA_TMU_NOTICE_OTHER,
	LGA_TMU_NOTICE_CLOCK_CAP,	/* GPU and TPU: maximum clock */
	LGA_TMU_NOTICE_NTC,		/* board thermistors */
	LGA_TMU_NOTICE_PRESSURE,	/* CPU clusters: the caps have changed */
	LGA_TMU_NOTICE_COUNT,
};

static const char * const lga_tmu_notice_names[LGA_TMU_NOTICE_COUNT] = {
	[LGA_TMU_NOTICE_OTHER] = "other",
	[LGA_TMU_NOTICE_CLOCK_CAP] = "clock_cap",
	[LGA_TMU_NOTICE_NTC] = "ntc",
	[LGA_TMU_NOTICE_PRESSURE] = "pressure",
};

/*
 * The shared memory section with the caps of the CPU clusters: their number,
 * then for each its sensor ID, the steps taken down from the highest
 * frequency, and whether the CPM is regulating it now.
 */
#define LGA_TMU_PRESSURE_SECTION	3
#define LGA_TMU_PRESSURE_VERSION	0
#define LGA_TMU_PRESSURE_ACTIVE_MS	100
#define LGA_TMU_PRESSURE_IDLE_MS	2500

struct lga_tmu_cap {
	u8 id;
	u8 steps;
	u8 active;
} __packed;

/* First CPU of each cluster, by sensor ID. */
static const unsigned int lga_tmu_cluster_cpu[] = { 7, 5, 2, 0 };

struct lga_tmu_pressure {
	u8 nr_clusters;
	struct lga_tmu_cap caps[ARRAY_SIZE(lga_tmu_cluster_cpu)];
} __packed;

struct lga_tmu;

struct lga_tmu_sensor {
	struct lga_tmu *tmu;
	u8 id;
	bool no_sample_logged;
};

struct lga_tmu {
	struct cpm_iface_client *client;
	struct lga_tmu_sensor sensors[LGA_TMU_MAX_SENSORS];
	struct device *dev;
	struct delayed_work pressure_work;
	void __iomem *pressure;
	unsigned int nr_levels[ARRAY_SIZE(lga_tmu_cluster_cpu)];
	unsigned long cap_error_logged;
	atomic_t notices[LGA_TMU_NOTICE_COUNT];
};

/* Send one request to the thermal service and wait for its answer. */
static int lga_tmu_request(struct lga_tmu *tmu, u32 msg,
			   struct cpm_iface_payload *resp_msg)
{
	struct cpm_iface_payload req_msg = {
		.payload = { msg, 0, 0 },
	};
	struct cpm_iface_req req = {
		.msg_type = REQUEST_MSG,
		.req_msg = &req_msg,
		.resp_msg = resp_msg,
		.dst_id = CPM_COMMON_THERMAL_V2_SERVICE,
		.tout_ms = LGA_TMU_MBOX_TIMEOUT_MS,
	};

	return cpm_send_message(tmu->client, &req);
}

/* The status byte of an answer is the firmware's own, not a Linux errno. */
static int lga_tmu_resp_status(const struct cpm_iface_payload *resp_msg)
{
	return (s8)FIELD_GET(LGA_TMU_RESP_STATUS_MASK, resp_msg->payload[0]);
}

static int lga_tmu_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct lga_tmu_sensor *sensor = thermal_zone_device_priv(tz);
	struct cpm_iface_payload resp_msg = {};
	int ret, status;

	ret = lga_tmu_request(sensor->tmu,
			      FIELD_PREP(LGA_TMU_MSG_CMD_MASK, LGA_TMU_MSG_GET_TEMP) |
			      FIELD_PREP(LGA_TMU_MSG_TZID_MASK, sensor->id),
			      &resp_msg);
	if (ret == -ENODATA) {
		*temp = THERMAL_TEMP_INVALID;
		return 0;
	}
	if (ret)
		return ret;

	status = lga_tmu_resp_status(&resp_msg);

	/*
	 * Any non-zero status means the firmware has no sample for this
	 * sensor now. Report a missing sample rather than an error: the
	 * thermal core then keeps polling instead of backing off and
	 * disabling the zone. The temperature byte of such a response is
	 * not used. Transport failures above stay errors.
	 */
	if (status) {
		if (!sensor->no_sample_logged) {
			dev_info(thermal_zone_device(tz),
				 "sensor %u has no sample (CPM status %d), continuing to poll\n",
				 sensor->id, status);
			sensor->no_sample_logged = true;
		}
		*temp = THERMAL_TEMP_INVALID;
		return 0;
	}

	*temp = FIELD_GET(LGA_TMU_RESP_TEMP_MASK, resp_msg.payload[1]) * 1000;
	return 0;
}

static const struct thermal_zone_device_ops lga_tmu_ops = {
	.get_temp = lga_tmu_get_temp,
};

static void lga_tmu_apply_cap(struct lga_tmu *tmu, const struct lga_tmu_cap *cap)
{
	struct cpufreq_frequency_table *pos;
	struct cpufreq_policy *policy;
	unsigned int nr_freqs = 0;

	if (cap->id >= ARRAY_SIZE(lga_tmu_cluster_cpu)) {
		dev_warn_once(tmu->dev, "cap for unknown cluster %u\n", cap->id);
		return;
	}

	/* Not there yet, or the whole cluster is offline. */
	policy = cpufreq_cpu_get(lga_tmu_cluster_cpu[cap->id]);
	if (!policy)
		return;

	cpufreq_for_each_valid_entry(pos, policy->freq_table)
		nr_freqs++;

	if (tmu->nr_levels[cap->id] < nr_freqs || cap->steps >= nr_freqs) {
		if (!test_and_set_bit(cap->id, &tmu->cap_error_logged))
			dev_warn(tmu->dev,
				 "cluster %u: cap of %u steps, %u levels for %u frequencies\n",
				 cap->id, cap->steps, tmu->nr_levels[cap->id],
				 nr_freqs);
		goto out_put_policy;
	}

	/* The table ascends, the steps count down from its end. */
	nr_freqs -= cap->steps;
	cpufreq_for_each_valid_entry(pos, policy->freq_table) {
		if (!--nr_freqs)
			break;
	}
	arch_update_hw_pressure(policy->related_cpus, pos->frequency);

out_put_policy:
	cpufreq_cpu_put(policy);
}

static void lga_tmu_pressure_work(struct work_struct *work)
{
	struct lga_tmu *tmu = container_of(to_delayed_work(work), struct lga_tmu,
					   pressure_work);
	unsigned int delay_ms = LGA_TMU_PRESSURE_IDLE_MS;
	struct lga_tmu_pressure now;
	void __iomem *pressure;
	unsigned int i;

	/* Pairs with lga_tmu_pressure_init(): nr_levels[] is complete. */
	pressure = smp_load_acquire(&tmu->pressure);
	if (!pressure)
		return;

	memcpy_fromio(&now, pressure, sizeof(now));
	if (now.nr_clusters != ARRAY_SIZE(now.caps)) {
		dev_warn_once(tmu->dev, "caps for %u clusters, expected %zu\n",
			      now.nr_clusters, ARRAY_SIZE(now.caps));
	} else {
		for (i = 0; i < ARRAY_SIZE(now.caps); i++) {
			lga_tmu_apply_cap(tmu, &now.caps[i]);
			if (now.caps[i].active)
				delay_ms = LGA_TMU_PRESSURE_ACTIVE_MS;
		}
	}

	queue_delayed_work(system_freezable_wq, &tmu->pressure_work,
			   msecs_to_jiffies(delay_ms));
}

static int lga_tmu_pressure_init(struct lga_tmu *tmu)
{
	struct cpm_iface_payload resp = {};
	void __iomem *base;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(tmu->nr_levels); i++) {
		ret = lga_tmu_request(tmu,
				      FIELD_PREP(LGA_TMU_MSG_CMD_MASK,
						 LGA_TMU_MSG_GET_POWER_TABLE) |
				      FIELD_PREP(LGA_TMU_MSG_TZID_MASK, i),
				      &resp);
		if (!ret && lga_tmu_resp_status(&resp))
			ret = -EIO;
		if (ret)
			return ret;
		/* The answer holds the last level, counted from 0. */
		tmu->nr_levels[i] = resp.payload[2] + 1;
	}

	ret = lga_tmu_request(tmu,
			      FIELD_PREP(LGA_TMU_MSG_CMD_MASK, LGA_TMU_MSG_GET_SECTION) |
			      FIELD_PREP(LGA_TMU_MSG_ARG_MASK, LGA_TMU_PRESSURE_SECTION),
			      &resp);
	if (!ret && lga_tmu_resp_status(&resp))
		ret = -EIO;
	if (ret)
		return ret;

	if (FIELD_GET(LGA_TMU_RESP_VERSION_MASK, resp.payload[0]) != LGA_TMU_PRESSURE_VERSION)
		return -EOPNOTSUPP;
	if (!resp.payload[1] || resp.payload[2] < sizeof(struct lga_tmu_pressure))
		return -EINVAL;

	base = ioremap(resp.payload[1], resp.payload[2]);
	if (!base)
		return -ENOMEM;

	/* Pairs with lga_tmu_pressure_work(), which a notice may run any time. */
	smp_store_release(&tmu->pressure, base);
	mod_delayed_work(system_freezable_wq, &tmu->pressure_work, 0);
	return 0;
}

/* After the client is gone: the work first, then what it reads. */
static void lga_tmu_pressure_stop(void *data)
{
	struct lga_tmu *tmu = data;

	disable_delayed_work_sync(&tmu->pressure_work);
	if (tmu->pressure)
		iounmap(tmu->pressure);
}

/* Called from the mailbox interrupt. */
static void lga_tmu_notice(u32 context, void *msg, void *data)
{
	const struct cpm_iface_payload *notice = msg;
	u32 type = FIELD_GET(LGA_TMU_NOTICE_TYPE_MASK, notice->payload[0]);
	struct lga_tmu *tmu = data;

	if (type >= LGA_TMU_NOTICE_COUNT)
		type = LGA_TMU_NOTICE_OTHER;

	if (atomic_inc_return(&tmu->notices[type]) == 1 &&
	    type != LGA_TMU_NOTICE_PRESSURE)
		dev_warn(tmu->dev, "unhandled CPM notice (%s): %#x %#x %#x\n",
			 lga_tmu_notice_names[type], notice->payload[0],
			 notice->payload[1], notice->payload[2]);

	if (type == LGA_TMU_NOTICE_PRESSURE)
		mod_delayed_work(system_freezable_wq, &tmu->pressure_work, 0);
}

static void lga_tmu_remove_debugfs(void *data)
{
	debugfs_remove_recursive(data);
}

static int lga_tmu_debugfs_init(struct lga_tmu *tmu)
{
	struct dentry *dir = debugfs_create_dir("google-lga-tmu", NULL);
	unsigned int i;

	for (i = 0; i < LGA_TMU_NOTICE_COUNT; i++)
		debugfs_create_atomic_t(lga_tmu_notice_names[i], 0400, dir,
					&tmu->notices[i]);

	return devm_add_action_or_reset(tmu->dev, lga_tmu_remove_debugfs, dir);
}

static void lga_tmu_free_client(void *data)
{
	cpm_iface_free_client(data);
}

static int lga_tmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct cpm_iface_client *client;
	struct lga_tmu *tmu;
	unsigned int i;
	int ret;

	tmu = devm_kzalloc(dev, sizeof(*tmu), GFP_KERNEL);
	if (!tmu)
		return -ENOMEM;

	tmu->dev = dev;

	/* Before the client, so that it is undone after it. */
	INIT_DELAYED_WORK(&tmu->pressure_work, lga_tmu_pressure_work);
	ret = devm_add_action_or_reset(dev, lga_tmu_pressure_stop, tmu);
	if (ret)
		return ret;

	client = cpm_iface_request_client(dev, LGA_TMU_NOTICE_SRC_ID,
					  lga_tmu_notice, tmu);
	if (IS_ERR(client))
		return dev_err_probe(dev, PTR_ERR(client),
				     "failed to request CPM client\n");

	ret = devm_add_action_or_reset(dev, lga_tmu_free_client, client);
	if (ret)
		return ret;

	tmu->client = client;

	for (i = 0; i < LGA_TMU_MAX_SENSORS; i++) {
		struct thermal_zone_device *tzd;

		tmu->sensors[i].tmu = tmu;
		tmu->sensors[i].id = i;

		tzd = devm_thermal_of_zone_register(dev, i, &tmu->sensors[i],
						    &lga_tmu_ops);
		if (IS_ERR(tzd)) {
			if (PTR_ERR(tzd) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tzd),
					     "failed to register thermal zone %u\n",
					     i);
		}
	}

	/* The temperatures do not depend on it. */
	ret = lga_tmu_pressure_init(tmu);
	if (ret)
		dev_warn(dev, "no CPU caps from the CPM (%d)\n", ret);

	return lga_tmu_debugfs_init(tmu);
}

static const struct of_device_id lga_tmu_of_match[] = {
	{ .compatible = "google,lga-tmu" },
	{ }
};
MODULE_DEVICE_TABLE(of, lga_tmu_of_match);

static struct platform_driver lga_tmu_driver = {
	.probe = lga_tmu_probe,
	.driver = {
		.name = "google-lga-tmu",
		.of_match_table = lga_tmu_of_match,
	},
};
module_platform_driver(lga_tmu_driver);

MODULE_AUTHOR("Bobby Bones <saariuscrypto@gmail.com>");
MODULE_DESCRIPTION("Google Laguna (Tensor G5) CPM thermal sensor driver");
MODULE_LICENSE("GPL");
