// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2010 Samsung Electronics.
 *
 */

#include <linux/init.h>
#include <linux/irq.h>
#include <linux/hardirq.h>
#include <linux/interrupt.h>
#include <linux/gpio.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/file.h>
#include <linux/of.h>
#include <linux/gpio/consumer.h>
#include <linux/clk.h>
#include <linux/pci.h>
#include <linux/regulator/consumer.h>
#include <soc/google/modem_notifier.h>
#include <linux/reboot.h>
#include <linux/rtc.h>
#include <linux/suspend.h>
#include <linux/time.h>
#include <linux/timer.h>
#include <linux/panic_notifier.h>
#if IS_ENABLED(CONFIG_S5910)
#include <linux/s5910.h>
#endif
#if IS_REACHABLE(CONFIG_CP_PMIC)
#include <soc/google/cp_pmic.h>
#endif

#include <linux/shm_ipc.h>

#include "modem_prj.h"
#include "modem_utils.h"
#include "modem_ctrl.h"
#include "link_device.h"
#include "link_device_memory.h"
#include "s51xx_pcie.h"
#include "modem_variation.h"
#include "rango-cp4a-bl2.h"

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
#include "link_device_pcie_iommu.h"
#endif
#if IS_ENABLED(CONFIG_CP_LCD_NOTIFIER)
#include "../../../video/fbdev/exynos/dpu30/decon.h"
static int s5100_lcd_notifier(struct notifier_block *notifier,
		unsigned long event, void *v);
#endif /* CONFIG_CP_LCD_NOTIFIER */

#define msecs_to_loops(t) (loops_per_jiffy / 1000 * HZ * t)

#define RUNTIME_PM_AFFINITY_CORE 2

#define CRASH_WAKELOCK_TIMEOUT_MS	10000

#define DEFAULT_TP_THRESHOLD		500 /* Mbps */
#define DEFAULT_TP_HYSTERESIS		200 /* Mbps */

#define PCIE_TIMEOUT_MS			1000
#define LINK_SPEED_GEN1			1

#define CPIF_TIME_AND_CHECK(op_name, timeout_ms, code_block) \
	do { \
		ktime_t start_time, end_time; \
		s64 duration_ns; \
		start_time = ktime_get(); \
		code_block; \
		end_time = ktime_get(); \
		duration_ns = ktime_to_ns(ktime_sub(end_time, start_time)); \
		if (duration_ns > (s64)(timeout_ms) * NSEC_PER_MSEC) \
			mif_err("%s execution time %lld ms exceeded %d ms\n", \
				(op_name), duration_ns / NSEC_PER_MSEC, (timeout_ms)); \
	} while (0)

static struct modem_ctl *g_mc;

static int s5100_poweroff_pcie(struct modem_ctl *mc, bool force_off);

static int s5100_reboot_handler(struct notifier_block *nb,
				    unsigned long l, void *p)
{
	struct modem_ctl *mc = container_of(nb, struct modem_ctl, reboot_nb);

	mif_info("Now is device rebooting..\n");

	mutex_lock(&mc->pcie_check_lock);
	mc->device_reboot = true;
	mutex_unlock(&mc->pcie_check_lock);

	return 0;
}

static void print_mc_state(struct modem_ctl *mc)
{
	struct rtc_time rt;
	int pwr = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], false);
	int reset = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], false);
	int pshold = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_PS_HOLD], false);

	int ap_wakeup = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], false);
	int cp_wakeup;

	if (mc->variant == MODEM_SEC_5400 && in_hardirq())
		cp_wakeup = -1;
	else
		cp_wakeup = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], false);

	int dump = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], false);
	int ap_status = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], false);
	int phone_active = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], false);
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	int wrst = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N], false);

	rt = rtc_ktime_to_tm(ktime_get_real());
	logbuffer_log(mc->log,
		"%ptRs %s: %ps:GPIO pwr:%d rst:%d phd:%d c2aw:%d a2cw:%d dmp:%d ap_act:%d cp_act:%d wrst:%d",
		&rt, mc->name, CALLER, pwr, reset, pshold, ap_wakeup, cp_wakeup, dump,
		ap_status, phone_active, wrst);
	cpif_trace_lines(mc, CPIF_LINE(pwr, 0) | CPIF_LINE(reset, 1) | CPIF_LINE(pshold, 2) |
			 CPIF_LINE(ap_wakeup, 3) | CPIF_LINE(cp_wakeup, 4) | CPIF_LINE(dump, 5) |
			 CPIF_LINE(ap_status, 6) | CPIF_LINE(phone_active, 7) | CPIF_LINE(wrst, 8));
#else
	rt = rtc_ktime_to_tm(ktime_get_real());
	logbuffer_log(mc->log,
		"%ptRs %s: %ps:GPIO pwr:%d rst:%d phd:%d c2aw:%d a2cw:%d dmp:%d ap_act:%d cp_act:%d",
		&rt, mc->name, CALLER, pwr, reset, pshold, ap_wakeup, cp_wakeup, dump,
		ap_status, phone_active);
	cpif_trace_lines(mc, CPIF_LINE(pwr, 0) | CPIF_LINE(reset, 1) | CPIF_LINE(pshold, 2) |
			 CPIF_LINE(ap_wakeup, 3) | CPIF_LINE(cp_wakeup, 4) | CPIF_LINE(dump, 5) |
			 CPIF_LINE(ap_status, 6) | CPIF_LINE(phone_active, 7) | CPIF_LINE(-1, 8));
#endif
}

static void print_msi_space(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	void __iomem *msi_address = mld->msi_reg_base;
	int i;

	if (!msi_address)
		return;

	logbuffer_log(mc->log, "<%ps> offset: 0 4 8 C\n", CALLER);
	for (i = 0x30; i < 0x50; i += 0x10) {
		logbuffer_log(mc->log,
			"MSI %04x: %08x %08x %08x %08x\n",
			i,
			ioread32(msi_address + i + 0x0),
			ioread32(msi_address + i + 0x4),
			ioread32(msi_address + i + 0x8),
			ioread32(msi_address + i + 0xC));
	}
}

static void print_ep_config_space(struct modem_ctl *mc)
{
	int i;
	u32 val1, val2, val3, val4;

	if (!mc->s51xx_pdev)
		return;

	logbuffer_log(mc->log, "<%ps> offset: 0 4 8 C\n", CALLER);
	for (i = 0x100; i < 0x120; i += 0x10) {
		pci_read_config_dword(mc->s51xx_pdev, i, &val1);
		pci_read_config_dword(mc->s51xx_pdev, i + 0x4, &val2);
		pci_read_config_dword(mc->s51xx_pdev, i + 0x8, &val3);
		pci_read_config_dword(mc->s51xx_pdev, i + 0xC, &val4);
		logbuffer_log(mc->log, "EP_CFG %04x: %08x %08x %08x %08x\n",
			i, val1, val2, val3, val4);
	}
}

static void print_doorbell_region(struct modem_ctl *mc)
{
	struct s51xx_pcie *s51xx_pcie;
	u32 i;

	if (!mc->s51xx_pdev)
		return;

	s51xx_pcie = pci_get_drvdata(mc->s51xx_pdev);
	if (!s51xx_pcie || !s51xx_pcie->doorbell_addr)
		return;

	logbuffer_log(mc->log, "doorbell_addr = %#lx (PHYSICAL %#lx)\n",
		(unsigned long)s51xx_pcie->doorbell_addr,
		(unsigned long)s51xx_pcie->dbaddr_base);

	logbuffer_log(mc->log, "<%ps> offset: 0 4 8 C\n", CALLER);
	for (i = 0x9200; i < 0x9280; i += 0x10) {
		logbuffer_log(mc->log,
			"DB %04x: %08x %08x %08x %08x\n",
			i,
			ioread32(s51xx_pcie->doorbell_addr + i + 0x0),
			ioread32(s51xx_pcie->doorbell_addr + i + 0x4),
			ioread32(s51xx_pcie->doorbell_addr + i + 0x8),
			ioread32(s51xx_pcie->doorbell_addr + i + 0xC));
	}
}

static void ap2cp_wakeup_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, ap2cp_wakeup_work);

	CLASS(rango_user, work_scope)(&mc->work_gate);

	if (!work_scope)
		return;

	s5100_try_gpio_cp_wakeup(mc);
}

static void pcie_clean_dislink(struct modem_ctl *mc)
{
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	if (mc->pcie_voice_call_on) {
		modem_notify_event(MODEM_EVENT_RESET, mc);
		mc->pcie_voice_call_on = false;
	} else {
		modem_notify_event(MODEM_EVENT_OFFLINE, mc);
	}
#endif

	if (mc->pcie_powered_on)
		s5100_poweroff_pcie(mc, true);

	if (!mc->pcie_powered_on)
		mif_err("Link is disconnected!!!\n");
}

static void cp2ap_wakeup_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, wakeup_work);
	static ktime_t cp2ap_wakeup_time;
	unsigned long flags;

	CLASS(rango_user, work_scope)(&mc->work_gate);

	if (!work_scope)
		return;

	if (mc->phone_state == STATE_CRASH_EXIT)
		return;

	cp2ap_wakeup_time = ktime_get_boottime();

	spin_lock_irqsave(&mc->power_stats_lock, flags);
	if (mc->cp_power_stats.suspended) {
		mc->cp_power_stats.last_exit_timestamp_usec = ktime_to_us(cp2ap_wakeup_time);
		mc->cp_power_stats.duration_usec += (mc->cp_power_stats.last_exit_timestamp_usec -
				mc->cp_power_stats.last_entry_timestamp_usec);
	}
	mc->cp_power_stats.suspended = false;
	spin_unlock_irqrestore(&mc->power_stats_lock, flags);

	s5100_poweron_pcie(mc, LINK_MODE_ADAPTIVE_SPEED_BOOTED);
}

static void cp2ap_suspend_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, suspend_work);
	static ktime_t cp2ap_suspend_time;
	unsigned long flags;

	CLASS(rango_user, work_scope)(&mc->work_gate);

	if (!work_scope)
		return;

	if (mc->phone_state == STATE_CRASH_EXIT)
		return;

	cp2ap_suspend_time = ktime_get_boottime();

	spin_lock_irqsave(&mc->power_stats_lock, flags);
	if (!mc->cp_power_stats.suspended) {
		mc->cp_power_stats.last_entry_timestamp_usec = ktime_to_us(cp2ap_suspend_time);
		mc->cp_power_stats.count++;
	}
	mc->cp_power_stats.suspended = true;
	spin_unlock_irqrestore(&mc->power_stats_lock, flags);

	s5100_poweroff_pcie(mc, false);
}

static ssize_t power_stats_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	ssize_t count = 0;
	unsigned long flags;
	u64 adjusted_duration_usec = mc->cp_power_stats.duration_usec;

	spin_lock_irqsave(&mc->power_stats_lock, flags);
	if (mc->cp_power_stats.suspended) {
		u64 now_usec = ktime_to_us(ktime_get_boottime());
		adjusted_duration_usec += now_usec -
			mc->cp_power_stats.last_entry_timestamp_usec;
	}

	count += scnprintf(&buf[count], PAGE_SIZE - count, "SLEEP:\n");
	count += scnprintf(&buf[count], PAGE_SIZE - count, " count: 0x%llx\n",
		mc->cp_power_stats.count);
	count += scnprintf(&buf[count], PAGE_SIZE - count, " duration_usec: 0x%llx\n",
		adjusted_duration_usec);
	count += scnprintf(&buf[count], PAGE_SIZE - count, " last_entry_timestamp_usec: 0x%llx\n",
		mc->cp_power_stats.last_entry_timestamp_usec);
	count += scnprintf(&buf[count], PAGE_SIZE - count, " last_exit_timestamp_usec: 0x%llx\n",
		mc->cp_power_stats.last_exit_timestamp_usec);
	spin_unlock_irqrestore(&mc->power_stats_lock, flags);

	return count;
}

#define MAX_PCIE_EVENT_HISTORY 10
static int pcie_linkdown_history[MAX_PCIE_EVENT_HISTORY];
static int pcie_linkdown_count;
static int pcie_cto_history[MAX_PCIE_EVENT_HISTORY];
static int pcie_cto_count;
static ssize_t pcie_event_stats_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	ssize_t count = 0, i = 0;

	count += scnprintf(&buf[count], PAGE_SIZE - count,
		"Total linkdown retries: %d\n",
		mc->pcie_linkdown_retry_cnt_all);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
		"Total CPL timeout retries: %d\n",
		mc->pcie_cto_retry_cnt_all);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
		"Previous linkdown retries: %d\n",
		mc->pcie_linkdown_retry_cnt);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
		"Previous CPL timeout retries: %d\n",
		mc->pcie_cto_retry_cnt);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
		"Previous %d linkdown retries:",
		MAX_PCIE_EVENT_HISTORY);
	for (i = 0; i < MAX_PCIE_EVENT_HISTORY; i++) {
		count += scnprintf(&buf[count], PAGE_SIZE - count, " %d",
			pcie_linkdown_history[i]);
	}
	count += scnprintf(&buf[count], PAGE_SIZE - count,
		"\nTotal linkdown retries recorded: %d\n",
		pcie_linkdown_count);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
		"Previous %d CPL timeout retries:", MAX_PCIE_EVENT_HISTORY);
	for (i = 0; i < MAX_PCIE_EVENT_HISTORY; i++) {
		count += scnprintf(&buf[count], PAGE_SIZE - count, " %d",
			pcie_cto_history[i]);
	}
	count += scnprintf(&buf[count], PAGE_SIZE - count,
			"\nTotal CPL timeout retries recorded: %d\n",
			pcie_cto_count);

	if (mc->variant == MODEM_SEC_5400) {
		for (i = 0; i < NUM_ENABLED_MSI; i++) {
			count += scnprintf(&buf[count], PAGE_SIZE - count,
					   "MSI%zu missed: %d\n", i, mc->msi_missed[i]);
		}
	}

	return count;
}

static DEVICE_ATTR_RO(power_stats);
static DEVICE_ATTR_RO(pcie_event_stats);

static struct attribute *modem_attrs[] = {
	&dev_attr_power_stats.attr,
	&dev_attr_pcie_event_stats.attr,
	NULL,
};

static const struct attribute_group modem_group = {
	.attrs = modem_attrs,
	.name = "modem",
};

static ssize_t tp_threshold_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", mc->tp_threshold);
}

static ssize_t tp_threshold_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	u32 threshold;
	struct modem_ctl *mc = dev_get_drvdata(dev);

	if (kstrtou32(buf, 10, &threshold))
		return -EINVAL;

	dev_info(dev, "Dynamic PCIe link speed: Change threshold to %uMbps\n",
		 threshold);
	mc->tp_threshold = threshold;

	return count;
}

static ssize_t tp_hysteresis_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", mc->tp_hysteresis);
}

static ssize_t tp_hysteresis_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	u32 hysteresis;
	struct modem_ctl *mc = dev_get_drvdata(dev);

	if (kstrtou32(buf, 10, &hysteresis))
		return -EINVAL;

	dev_info(dev, "Dynamic PCIe link speed: Change hysteresis to %uMbps\n",
		 hysteresis);
	mc->tp_hysteresis = hysteresis;

	return count;
}

static ssize_t dynamic_spd_enable_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", mc->pcie_dynamic_spd_enabled);
}

static ssize_t dynamic_spd_enable_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	u32 enable;
	struct modem_ctl *mc = dev_get_drvdata(dev);

	if (kstrtou32(buf, 10, &enable))
		return -EINVAL;

	dev_info(dev, "Dynamic PCIe link speed is %s\n",
		 enable ? "enabled" : "not enabled");
	mc->pcie_dynamic_spd_enabled = enable;

	return count;
}

static DEVICE_ATTR_RW(tp_threshold);
static DEVICE_ATTR_RW(tp_hysteresis);
static DEVICE_ATTR_RW(dynamic_spd_enable);

static struct attribute *dynamic_pcie_spd_attrs[] = {
	&dev_attr_tp_threshold.attr,
	&dev_attr_tp_hysteresis.attr,
	&dev_attr_dynamic_spd_enable.attr,
	NULL,
};

static const struct attribute_group dynamic_pcie_spd_group = {
	.attrs = dynamic_pcie_spd_attrs,
	.name = "dynamic_pcie_spd",
};

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
static void voice_call_on_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, call_on_work);

	CLASS(rango_user, work_scope)(&mc->work_gate);

	if (!work_scope)
		return;

	mutex_lock(&mc->pcie_check_lock);
	if (!mc->pcie_voice_call_on)
		goto exit;

	if (mc->pcie_powered_on &&
			(s51xx_check_pcie_link_status(mc->pcie_ch_num) != 0)) {
		if (cpif_wake_lock_active(mc->ws)) {
			mif_info("voice call on release wakelock\n");
			cpif_wake_unlock(mc->ws);
		}
	}

exit:
	mif_info("wakelock active = %d, voice status = %d\n",
		cpif_wake_lock_active(mc->ws), mc->pcie_voice_call_on);
	mutex_unlock(&mc->pcie_check_lock);
}

static void voice_call_off_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, call_off_work);

	CLASS(rango_user, work_scope)(&mc->work_gate);

	if (!work_scope)
		return;

	mutex_lock(&mc->pcie_check_lock);
	if (mc->pcie_voice_call_on)
		goto exit;

	if (mc->pcie_powered_on &&
			(s51xx_check_pcie_link_status(mc->pcie_ch_num) != 0)) {
		if (!cpif_wake_lock_active(mc->ws)) {
			mif_info("voice call off acquire wakelock\n");
			cpif_wake_lock(mc->ws);
		}
	}

exit:
	mif_info("wakelock active = %d, voice status = %d\n",
		cpif_wake_lock_active(mc->ws), mc->pcie_voice_call_on);
	mutex_unlock(&mc->pcie_check_lock);
}
#endif

/* It means initial GPIO level. */
static int check_link_order = 1;
static irqreturn_t ap_wakeup_handler(int irq, void *data)
{
	struct modem_ctl *mc = data;
	int gpio_val;
	unsigned long flags;

	CLASS(rango_user, irq_scope)(&mc->rx_gate);

	if (!irq_scope) {
		mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);
		return IRQ_HANDLED;
	}

	gpio_val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], true);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	if (mc->mdm_data->mif_off_during_volte) {
		int wrst_gpio_val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N], true);
		bool unlock = !!wrst_gpio_val;

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
		unlock = unlock || !mc->pcie_voice_call_on;
#endif
		/* To avoid holding on to the wakesource in case of a race condition */
		if (unlock)
			cpif_wake_unlock(mc->ws_wrst);
	}
#endif

	if (mc->device_reboot) {
		mif_err("skip : device is rebooting..!!!\n");
		return IRQ_HANDLED;
	}

	if (gpio_val == check_link_order)
		mif_err("cp2ap_wakeup val is the same with before : %d\n", gpio_val);
	check_link_order = gpio_val;

	spin_lock_irqsave(&mc->pcie_pm_lock, flags);
	if (mc->pcie_pm_suspended) {
		if (gpio_val == 1) {
			/* try to block system suspend */
			if (!cpif_wake_lock_active(mc->ws))
				cpif_wake_lock(mc->ws);
		}

		mif_err("cp2ap_wakeup work pending. gpio_val : %d\n", gpio_val);
		mc->pcie_pm_resume_wait = true;
		mc->pcie_pm_resume_gpio_val = gpio_val;

		spin_unlock_irqrestore(&mc->pcie_pm_lock, flags);
		return IRQ_HANDLED;
	}
	spin_unlock_irqrestore(&mc->pcie_pm_lock, flags);

	mc->apwake_irq_chip->irq_set_type(
		irq_get_irq_data(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num),
		(gpio_val == 1 ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH));
	mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	queue_work_on(RUNTIME_PM_AFFINITY_CORE, mc->wakeup_wq,
			(gpio_val == 1 ? &mc->wakeup_work : &mc->suspend_work));

	return IRQ_HANDLED;
}

static irqreturn_t cp_active_handler(int irq, void *data)
{
	struct modem_ctl *mc = data;
	struct link_device *ld;
	struct mem_link_device *mld;
	int cp_active;
	enum modem_state old_state;
	enum modem_state new_state;
	struct legacy_link_device *bl;
	struct legacy_ipc_device *ipc_dev;
	int i;

	CLASS(rango_user, irq_scope)(mc ? &mc->rx_gate : NULL);

	if (mc == NULL) {
		mif_err_limited("modem_ctl is NOT initialized - IGNORING interrupt\n");
		disable_irq_nosync(irq);
		return IRQ_HANDLED;
	}

	if (!irq_scope) {
		mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
		return IRQ_HANDLED;
	}

	ld = get_current_link(mc->iod);
	mld = to_mem_link_device(ld);

	if (mc->s51xx_pdev == NULL) {
		mif_err_limited("S5100 is NOT initialized - IGNORING interrupt\n");
		goto irq_done;
	}

	if (mc->phone_state != STATE_ONLINE) {
		mif_err_limited("Phone_state is NOT ONLINE - IGNORING interrupt\n");
		goto irq_done;
	}

	print_mc_state(mc);

	cp_active = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], true);
	if (cp_active == 0) {
		cpif_trace_init_end(mld, CPIF_TRACE_ACTIVE_LOW, 0);
		cpif_trace_msi_residual(mld, CPIF_MSI_ACTIVE_LOW);
		cpif_bootlog_snapshot(mld, CPIF_BOOTLOG_PHONE_ACTIVE_LOW);
	}
	mif_err("[PHONE_ACTIVE Handler] state:%s cp_active:%d\n",
			cp_state_str(mc->phone_state), cp_active);

	if (cp_active == 1)
		mif_err("ERROR - cp_active is not low, state:%s cp_active:%d\n",
				cp_state_str(mc->phone_state), cp_active);

	if (timer_pending(&mld->crash_ack_timer))
		timer_delete(&mld->crash_ack_timer);

	mif_stop_logging();

	old_state = mc->phone_state;
	new_state = STATE_CRASH_EXIT;

	if (ld->crash_reason.type == CRASH_REASON_NONE)
		ld->crash_reason.type = CRASH_REASON_CP_ACT_CRASH;

	mc->s5100_cp_reset_required = false;
	mif_info("Set s5100_cp_reset_required to 0\n");

	if (old_state != new_state) {
		mif_err("new_state = %s\n", cp_state_str(new_state));

		if (old_state == STATE_ONLINE)
			modem_notify_event(MODEM_EVENT_EXIT, mc);

		change_modem_state(mc, new_state);
	}

	bl = &mld->legacy_link_dev;

	for (i = 0; i < IPC_MAP_MAX; i++) {
		ipc_dev = bl->dev[i];
		mif_info("%s TX: head:%d tail:%d, RX: head: %d tail:%d\n",
			ipc_dev->name, get_txq_head(ipc_dev), get_txq_tail(ipc_dev),
			get_rxq_head(ipc_dev), get_rxq_tail(ipc_dev));
	}

	atomic_set(&mld->forced_cp_crash, 0);

irq_done:
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	return IRQ_HANDLED;
}

#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
static irqreturn_t cp_wrst_handler(int irq, void *data)
{
	struct modem_ctl *mc = data;
	int gpio_val;

	CLASS(rango_user, irq_scope)(&mc->rx_gate);

	if (!irq_scope) {
		mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);
		return IRQ_HANDLED;
	}

	gpio_val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N], true);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);

	if (gpio_val == 0) {
		logbuffer_log(mc->log, "acquire wrst lock\n");
		cpif_wake_lock(mc->ws_wrst);
	} else {
		logbuffer_log(mc->log, "release wrst lock\n");
		cpif_wake_unlock(mc->ws_wrst);
	}

	mc->cp_wrst_irq_chip->irq_set_type(
		irq_get_irq_data(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num),
		(gpio_val == 1 ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH));
	mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);

	return IRQ_HANDLED;
}

static int register_cp_wrst_interrupt(struct modem_ctl *mc)
{
	int ret;

	if (mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].registered)
		return 0;

	mif_info("Register CP_WRST interrupt.\n");
	mif_init_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N],
		     mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num,
		     "cp_wrst", IRQF_TRIGGER_LOW);

	ret = mif_request_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N],
			cp_wrst_handler, mc);
	if (ret)
		mif_err("%s: ERR! request_irq(%s#%d) fail (%d)\n",
			mc->name, mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].name,
			mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num, ret);

	return ret;
}
#endif

static int register_phone_active_interrupt(struct modem_ctl *mc)
{
	int ret;

	if (mc == NULL)
		return -EINVAL;

	if (mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE].registered)
		return 0;

	mif_info("Register PHONE ACTIVE interrupt.\n");
	mif_init_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE],
		     mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE].num,
		     "phone_active", IRQF_TRIGGER_LOW);

	ret = mif_request_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE], cp_active_handler, mc);
	if (ret) {
		mif_err("%s: ERR! request_irq(%s#%d) fail (%d)\n",
			mc->name, mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE].name,
			mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE].num, ret);
		return ret;
	}

	return ret;
}

static int register_cp2ap_wakeup_interrupt(struct modem_ctl *mc)
{
	int ret;

	if (mc == NULL)
		return -EINVAL;

	if (mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].registered) {
		mif_info("Set IRQF_TRIGGER_LOW to cp2ap_wakeup gpio\n");
		check_link_order = 1;
		ret = mc->apwake_irq_chip->irq_set_type(
				irq_get_irq_data(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num),
				IRQF_TRIGGER_LOW);
		return ret;
	}

	mif_info("Register CP2AP WAKEUP interrupt.\n");
	mif_init_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP],
		     mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num,
		     "cp2ap_wakeup", IRQF_TRIGGER_LOW);

	ret = mif_request_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP], ap_wakeup_handler, mc);
	if (ret) {
		mif_err("%s: ERR! request_irq(%s#%d) fail (%d)\n",
			mc->name, mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].name,
			mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num, ret);
		return ret;
	}

	return ret;
}

static int ds_detect = 2;
module_param(ds_detect, int, 0664);
MODULE_PARM_DESC(ds_detect, "Dual SIM detect");

static ssize_t ds_detect_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", ds_detect);
}

static ssize_t ds_detect_store(struct device *dev,
		struct device_attribute *attr,
		const char *buf, size_t count)
{
	int ret;
	int value;

	ret = kstrtoint(buf, 0, &value);
	if (ret != 0) {
		mif_err("invalid value:%d with %d\n", value, ret);
		return -EINVAL;
	}

	ds_detect = value;
	mif_info("set ds_detect: %d\n", ds_detect);

	return count;
}
static DEVICE_ATTR_RW(ds_detect);

static struct attribute *sim_attrs[] = {
	&dev_attr_ds_detect.attr,
	NULL,
};

static const struct attribute_group sim_group = {
	.attrs = sim_attrs,
	.name = "sim",
};

static ssize_t s5100_wake_lock_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", cpif_wake_lock_active(mc->ws));
}

static ssize_t s5100_wake_lock_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	long op_num;

	if (kstrtol(buf, 0, &op_num))
		return -EINVAL;

	if (op_num)
		cpif_wake_lock(mc->ws);
	else
		cpif_wake_unlock(mc->ws);

	return count;
}

static ssize_t s5100_wrst_wake_lock_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", cpif_wake_lock_active(mc->ws_wrst));
}

static ssize_t s5100_wrst_wake_lock_store(struct device *dev,
		struct device_attribute *attr, const char *buf, size_t count)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	long op_num;

	if (kstrtol(buf, 0, &op_num))
		return -EINVAL;

	if (op_num)
		cpif_wake_lock(mc->ws_wrst);
	else
		cpif_wake_unlock(mc->ws_wrst);

	return count;
}

DEVICE_ATTR_RW(s5100_wake_lock);
DEVICE_ATTR_RW(s5100_wrst_wake_lock);

static int get_ds_detect(void)
{
	if (ds_detect > 2 || ds_detect < 1)
		ds_detect = 2;

	mif_info("Dual SIM detect = %d\n", ds_detect);
	return ds_detect - 1;
}

static int init_control_messages(struct modem_ctl *mc)
{
	struct modem_data *modem = mc->mdm_data;
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ds_det;

	if (modem->offset_cmsg_offset)
		iowrite32(modem->cmsg_offset, mld->cmsg_offset);
	if (modem->offset_srinfo_offset)
		iowrite32(modem->srinfo_offset, mld->srinfo_offset);
	if (ld->capability_check && modem->offset_capability_offset)
		iowrite32(modem->capability_offset, mld->capability_offset);

	set_ctrl_msg(&mld->ap2cp_united_status, 0);
	set_ctrl_msg(&mld->cp2ap_united_status, 0);

	if (ld->capability_check) {
		int part;

		for (part = 0; part < AP_CP_CAP_PARTS; part++) {
			iowrite32(0, mld->ap_capability_offset[part]);
			iowrite32(0, mld->cp_capability_offset[part]);
		}
	}

	ds_det = get_ds_detect();
	if (ds_det < 0) {
		mif_err("ds_det error:%d\n", ds_det);
		return -EINVAL;
	}

	update_ctrl_msg(&mld->ap2cp_united_status, ds_det, mc->sbi_ds_det_mask,
			mc->sbi_ds_det_pos);
	mif_info("ds_det:%d\n", ds_det);

	return 0;
}

static void set_pcie_msi_int(struct link_device *ld, bool enabled)
{
	struct mem_link_device *mld = to_mem_link_device(ld);
	int irq;
	bool *irq_wake;
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	struct pktproc_adaptor *ppa = &mld->pktproc;
	unsigned int q_idx = 0;
#endif

	if (!mld->msi_irq_base)
		return;

	irq = mld->msi_irq_base;
	irq_wake = &mld->msi_irq_base_wake;

	do {
		if (enabled) {
			int err;

			if (!mld->msi_irq_enabled)
				enable_irq(irq);

			if (!*irq_wake) {
				err = enable_irq_wake(irq);
				*irq_wake = !err;
			}
		} else {
			if (mld->msi_irq_enabled)
				disable_irq(irq);

			if (*irq_wake) {
				disable_irq_wake(irq);
				*irq_wake = false;
			}
		}

		irq = 0;
#if IS_ENABLED(CONFIG_CP_PKTPROC)
		if (q_idx < ppa->num_queue) {
			struct pktproc_queue *q = ppa->q[q_idx];

			irq = q->irq;
			irq_wake = &q->msi_irq_wake;
			q_idx++;
		}
#endif
	} while (irq);

	mld->msi_irq_enabled = enabled;
}

/*
 * The packet processor's rings are in DRAM and survive the link going
 * down, but the MSI controller is reset with it, so a queue the modem
 * filled around a link power-down can be left without its interrupt.
 * Once the link is back, run each exclusive queue's handler once: it only
 * schedules NAPI, which finds the ring empty if nothing came.
 */
static void pktproc_kick_rx_queues(struct mem_link_device *mld)
{
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	struct pktproc_adaptor *ppa = &mld->pktproc;
	unsigned int i;

	if (!pktproc_check_support(ppa) || !ppa->use_exclusive_irq)
		return;

	local_bh_disable();	/* NAPI runs at local_bh_enable() */
	for (i = 0; i < ppa->num_queue; i++) {
		struct pktproc_queue *q = ppa->q[i];

		if (q && q->irq && pktproc_check_active(ppa, i))
			q->irq_handler(q->irq, q);
	}
	local_bh_enable();
#endif
}

static void s51xx_pci_free_irq(struct link_device *ld)
{
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct modem_ctl *mc = ld->mc;

	if (!mc->s51xx_pdev)
		return;

	cpif_trace_msi_disarm(mld);
	while (mc->irq_offset > 0) {
		mc->irq_offset--;
#if IS_ENABLED(CONFIG_CP_PKTPROC)
		if (mld->pktproc.use_exclusive_irq &&
		    mc->irq_offset >= DEFAULT_MSI_VEC_NUM) {
			int idx = mc->irq_offset - DEFAULT_MSI_VEC_NUM;

			pci_free_irq(mc->s51xx_pdev, mc->irq_offset,
				     mld->pktproc.q[idx]);
			if (mld->pktproc.q[idx])
				mld->pktproc.q[idx]->irq = 0;
			continue;
		}
#endif
		pci_free_irq(mc->s51xx_pdev, mc->irq_offset, mld);
	}
	pci_free_irq_vectors(mc->s51xx_pdev);
}

static int request_pcie_int(struct link_device *ld, struct platform_device *pdev)
{
#define DOORBELL_INT_MASK(x)	((x) | 0x10000)

	static struct lock_class_key lock_class, request_class;
	int ret, base_irq;
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct device *dev = &pdev->dev;
	struct modem_ctl *mc = ld->mc;
	struct modem_data *modem = mc->mdm_data;

	/* Doorbell */
	mld->intval_ap2cp_msg = DOORBELL_INT_MASK(modem->mbx->int_ap2cp_msg);
	mld->intval_ap2cp_pcie_link_ack = DOORBELL_INT_MASK(modem->mbx->int_ap2cp_pcie_link_ack);

	if (mc->variant == MODEM_SEC_5400) {
		int int_num = DEFAULT_MSI_VEC_NUM;

#if IS_ENABLED(CONFIG_CP_PKTPROC)
		if (mld->pktproc.use_exclusive_irq)
			int_num += mld->pktproc.num_queue;
#endif
		base_irq = s51xx_pcie_request_msi_int(mc->s51xx_pdev, int_num,
						      mld->pktproc.use_exclusive_irq);
		if (base_irq <= 0) {
			mc->irq_offset = -1;
			mif_err("Can't get MSI IRQ!!!\n");
			return -EFAULT;
		}
		base_irq = pci_irq_vector(mc->s51xx_pdev, 0);
		mif_info("MSI base_irq(%d) vectors(%d)\n", base_irq, int_num);

		mc->irq_offset = 0;
		ret = pci_request_irq(mc->s51xx_pdev, mc->irq_offset,
				      shmem_irq_handler, NULL, mld,
				      "mif_cp2ap_msg");
		if (ret) {
			mif_err("Can't request cp2ap_msg interrupt!!!\n");
			goto err_free_5400_irq;
		}
		mc->irq_offset++;

		ret = pci_request_irq(mc->s51xx_pdev, mc->irq_offset,
				      shmem_tx_state_handler, NULL, mld,
				      "mif_cp2ap_status");
		if (ret) {
			mif_err("Can't request cp2ap_status interrupt!!!\n");
			goto err_free_5400_irq;
		}
		mc->irq_offset++;

#if IS_ENABLED(CONFIG_CP_PKTPROC)
		if (mld->pktproc.use_exclusive_irq) {
			struct pktproc_adaptor *ppa = &mld->pktproc;
			unsigned int i;

			for (i = 0; i < ppa->num_queue; i++) {
				struct pktproc_queue *q = ppa->q[i];

				q->irq = pci_irq_vector(mc->s51xx_pdev, mc->irq_offset);
				ret = pci_request_irq(mc->s51xx_pdev, mc->irq_offset,
						      q->irq_handler, NULL, q,
						      "google-pcie-msi%u", i + 1);
				if (ret) {
					mif_err("pci_request_irq pktproc q[%u] err:%d\n",
						i, ret);
					q->irq = 0;
					goto err_free_5400_irq;
				}
				mc->irq_offset++;
			}
		}
#endif
		cpif_trace_msi_arm(mld, mc->s51xx_pdev, mc->irq_offset);
		goto out_enable_msi;

err_free_5400_irq:
		s51xx_pci_free_irq(ld);
		mc->irq_offset = -1;
		return -EIO;
	}

	/* S5300 (gs201) path */
	{
		int irq_offset = 0;

		base_irq = s51xx_pcie_request_msi_int(mc->s51xx_pdev, 4, false);
		if (base_irq <= 0) {
			mif_err("Can't get MSI IRQ!!!\n");
			return -EFAULT;
		}
		mif_info("MSI base_irq(%d)\n", base_irq);

		irq_set_lockdep_class(base_irq, &lock_class, &request_class);

		ret = devm_request_irq(dev, base_irq + irq_offset, shmem_irq_handler,
				       IRQF_SHARED, "mif_cp2ap_msg", mld);
		if (ret) {
			mif_err("Can't request cp2ap_msg interrupt!!!\n");
			return -EIO;
		}
		irq_offset++;

		ret = devm_request_irq(dev, base_irq + irq_offset, shmem_tx_state_handler,
				       IRQF_SHARED, "mif_cp2ap_status", mld);
		if (ret) {
			mif_err("Can't request cp2ap_status interrupt!!!\n");
			return -EIO;
		}
		irq_offset++;

#if IS_ENABLED(CONFIG_CP_PKTPROC)
		if (mld->pktproc.use_exclusive_irq) {
			struct pktproc_adaptor *ppa = &mld->pktproc;
			unsigned int i;

			for (i = 0; i < ppa->num_queue; i++) {
				struct pktproc_queue *q = ppa->q[i];

				ret = pcie_register_separated_msi_vector(mc->pcie_ch_num,
									 q->irq_handler, q,
									 &q->irq);
				if (ret < 0) {
					mif_err("register_separated_msi_vector for pktproc q[%u] err:%d\n",
						i, ret);
					q->irq = 0;
					return -EIO;
				}
			}
		}
#endif
	}

out_enable_msi:
	mld->msi_irq_base = base_irq;
	mld->msi_irq_enabled = true;
	set_pcie_msi_int(ld, true);

	return base_irq;
}

/*
 * Undo request_pcie_int() for the endpoint's own MSI vectors, which go
 * with the endpoint: s51xx_pcie_remove() calls this before it gives them
 * back. On gs201, the packet queues' vectors are the controller's and stay.
 */
void s5100_free_pcie_int(struct modem_ctl *mc)
{
	struct link_device *ld = mc->iod ? get_current_link(mc->iod) : NULL;
	struct mem_link_device *mld;
	int irq;

	if (!ld)
		return;
	mld = to_mem_link_device(ld);
	irq = mld->msi_irq_base;
	if (!irq)
		return;

	if (mld->msi_irq_base_wake) {
		disable_irq_wake(irq);
		mld->msi_irq_base_wake = false;
	}
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	if (mc->variant == MODEM_SEC_5400 && mld->pktproc.use_exclusive_irq) {
		unsigned int i;

		for (i = 0; i < mld->pktproc.num_queue; i++) {
			struct pktproc_queue *q = mld->pktproc.q[i];

			if (q && q->msi_irq_wake && q->irq) {
				disable_irq_wake(q->irq);
				q->msi_irq_wake = false;
			}
		}
	}
#endif
	if (mc->variant == MODEM_SEC_5400) {
		s51xx_pci_free_irq(ld);
	} else {
		devm_free_irq(mc->dev, irq + 1, mld);	/* mif_cp2ap_status */
		devm_free_irq(mc->dev, irq, mld);	/* mif_cp2ap_msg */
	}
	mld->msi_irq_base = 0;
}

static int register_pcie(struct link_device *ld)
{
	struct modem_ctl *mc = ld->mc;
	struct platform_device *pdev = to_platform_device(mc->dev);
	static int is_registered;
	struct mem_link_device *mld = to_mem_link_device(ld);
	u32 cp_num = ld->mdm_data->cp_num;
	int err;

#if IS_ENABLED(CONFIG_GS_S2MPU)
	u32 shmem_idx;
	int ret;
	struct device_node *s2mpu_dn;
#endif
	mif_info("CP EP driver initialization start.\n");

	/* The root complex has to power on before the endpoint can probe. */
	cpif_pcie_set_google(mc->variant == MODEM_SEC_5400);

	if (!mld->msi_reg_base && (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE))
		mld->msi_reg_base = cp_shmem_get_region(cp_num, SHMEM_MSI);

#if IS_ENABLED(CONFIG_GS_S2MPU)

	s2mpu_dn = of_parse_phandle(mc->dev->of_node, "s2mpu", 0);
	if (!s2mpu_dn) {
		mif_err("Failed to find s2mpu from device tree\n");
		return -EINVAL;
	}

	mc->s2mpu = s2mpu_fwnode_to_info(&s2mpu_dn->fwnode);
	of_node_put(s2mpu_dn);
	if (!mc->s2mpu) {
		mif_err("Failed to get S2MPU\n");
		return -EPROBE_DEFER;
	}

	for (shmem_idx = 0 ; shmem_idx < MAX_CP_SHMEM ; shmem_idx++) {
		if (shmem_idx == SHMEM_MSI && !(mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE))
			continue;

		if (cp_shmem_get_base(cp_num, shmem_idx)) {
			ret =  s2mpu_open(mc->s2mpu,
					  cp_shmem_get_base(cp_num, shmem_idx),
					  cp_shmem_get_size(cp_num, shmem_idx),
					  DMA_BIDIRECTIONAL);
			if (ret) {
				mif_err("S2MPU open failed error=%d\n", ret);
				return -EINVAL;
			}
		}
	}

	/* Also setup AoC window for voice calls */
	ret =  s2mpu_open(mc->s2mpu,
			  AOC_PCIE_WINDOW_START, AOC_PCIE_WINDOW_SIZE,
			  DMA_BIDIRECTIONAL);

	if (ret) {
		mif_err("S2MPU AoC open failed error=%d\n", ret);
		return -EINVAL;
	}

#endif

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
	cpif_pcie_iommu_enable_regions(mld);
#endif

	msleep(200);

	err = s5100_poweron_pcie(mc, LINK_MODE_MIN_SPEED_BOOTING);
	if (err)
		return err;

	if (is_registered == 0) {
		/* initialize the pci_dev for modem_ctl */
		mif_info("s51xx_pcie_init start\n");
		err = s51xx_pcie_init(mc);
		if (err || !mc->s51xx_pdev) {
			mif_err("s51xx_pdev is NULL. Check if CP wake up is done.\n");
			return err ?: -ENODEV;
		}

		err = request_pcie_int(ld, pdev);
		if (err < 0) {
			mif_err("request_pcie_int fail (%d)\n", err);
			return err;
		}
		first_save_s51xx_status(mc->s51xx_pdev);

		is_registered = 1;
	} else {
		if (mc->phone_state == STATE_CRASH_RESET) {
			print_msi_register(mc->s51xx_pdev);
			enable_irq(mld->msi_irq_base);
		}
	}

	print_msi_register(mc->s51xx_pdev);
	mc->pcie_registered = true;

	mif_info("CP EP driver initialization end.\n");

	return 0;
}

#if IS_REACHABLE(CONFIG_S5910)
static void gpio_power_off_cp_with_s5910_on(struct modem_ctl *mc)
{
#if IS_ENABLED(CONFIG_CP_WRESET_WA)
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 50);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 0, 0);
#else
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 0);

	/* Turn on S5910 clock buffer after AP resets CP */
	if (mc->cp_ever_powered_on && mc->s5910_dev) {
		udelay(10);
		s5910_check_lpm_mode(mc->s5910_dev);
		s5910_turn_on_sequence(mc->s5910_dev);
		udelay(200);
		s5910_check_lpm_mode(mc->s5910_dev);
	}
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 0, 30);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 0, 50);
#endif
}
#endif

static void gpio_power_off_cp(struct modem_ctl *mc)
{
#if IS_ENABLED(CONFIG_CP_WRESET_WA)
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 50);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 0, 0);
#else
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 0, 30);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 0, 50);
#endif
}

static void gpio_power_offon_cp(struct modem_ctl *mc)
{
#if IS_REACHABLE(CONFIG_S5910)
	if (mc->s5910_dev)
		gpio_power_off_cp_with_s5910_on(mc);
	else
		gpio_power_off_cp(mc);
#else
	gpio_power_off_cp(mc);
#endif

#if IS_ENABLED(CONFIG_CP_WRESET_WA)
	udelay(50);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 1, 50);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 1, 50);
#else
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 1, 0);
#endif
}

static void gpio_power_wreset_cp(struct modem_ctl *mc)
{
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	int i = 0, val;

	mif_info("warm reset sequence start\n");
	val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N],
		false);
	if (!val)
		mif_err("cp2ap_cp_wrst level is low before warm reset\n");

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 1, 5);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 0, 0);
	if (!val)
		udelay(1000);

	while (i++ < 20) {
		if (!mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N],
				false))
			break;
		mif_info("Wait for cp2ap_cp_wrst pulled to low\n");
		usleep_range(1000, 1100);
	}

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 0, 5);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 1, 45);

	mif_info("warm reset sequence end\n");
#endif
}

static void gpio_power_preset_cp(struct modem_ctl *mc)
{
	print_mc_state(mc);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N], 0, 50);
	print_mc_state(mc);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N], 1, 50);
	print_mc_state(mc);
}

static void s5100_clear_boot_msi_fields(struct mem_link_device *mld, u32 *boot_stage,
					u32 *sub_boot_stage)
{
	CLEAR_MSI_REG_FIELD(mld, boot_stage);
	*boot_stage = ioread32(mld->msi_reg_base +
		offsetof(struct msi_reg_type, boot_stage));
	CLEAR_MSI_REG_FIELD(mld, sub_boot_stage);
	*sub_boot_stage = ioread32(mld->msi_reg_base +
		offsetof(struct msi_reg_type, sub_boot_stage));

	CLEAR_MSI_REG_FIELD(mld, flag_cafe);
	CLEAR_MSI_REG_FIELD(mld, otp_version);
	CLEAR_MSI_REG_FIELD(mld, db_loop_cnt);
	CLEAR_MSI_REG_FIELD(mld, db_received);
	CLEAR_MSI_REG_FIELD(mld, boot_size);
}

static void clear_boot_stage(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	u32 boot_stage, sub_boot_stage;

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		if (!mld->msi_reg_base) {
			u32 cp_num = ld->mdm_data->cp_num;
			mld->msi_reg_base = cp_shmem_get_region(cp_num, SHMEM_MSI);
			if (!mld->msi_reg_base) {
				mif_err("Failed to get valid msi reg base.\n");
				return;
			}
		}

		s5100_clear_boot_msi_fields(mld, &boot_stage, &sub_boot_stage);

		mif_info("Clear boot_stage, sub_boot_stage to %X, %X\n",
			 boot_stage, sub_boot_stage);
	}
}

static int power_on_cp(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct modem_data __maybe_unused *modem = mc->mdm_data;
	struct mem_link_device *mld = to_mem_link_device(ld);

	mif_info("%s: +++\n", mc->name);

	clear_boot_stage(mc);

	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	drain_workqueue(mc->wakeup_wq);

	print_mc_state(mc);

	if (!cpif_wake_lock_active(mc->ws))
		cpif_wake_lock(mc->ws);

	if (mc->phone_state != STATE_OFFLINE) {
		change_modem_state(mc, STATE_RESET);
		msleep(STATE_RESET_INTERVAL_MS);
	}
	change_modem_state(mc, STATE_OFFLINE);

	pcie_clean_dislink(mc);

	mc->pcie_registered = false;

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);
	/*
	 * Probe drives every AP2CP line low, which leaves the active-low
	 * partial reset asserted. The S5400 vendor driver releases it here,
	 * before the power-on sequence, so the CP takes a full cold boot.
	 * The S5300 has no such line.
	 */
	if (mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N].valid)
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N], 1, 0);

	/* Clear shared memory */
	init_ctrl_msg(&mld->ap2cp_msg);
	init_ctrl_msg(&mld->cp2ap_msg);

	print_mc_state(mc);
	gpio_power_offon_cp(mc);
	mif_info("GPIO status after S5100 Power on\n");
	print_mc_state(mc);

	mif_info("---\n");

	return 0;
}

/*
 * Every modem power-off is followed by a recovered UFS error on gs201 here
 * (MODEM-PLAN.md M2.5), so the modem stays on once it is up: a power-off
 * request from cbd (IOCTL_POWER_OFF) is refused unless allow_poweroff=1.
 * Shutdown and crash recovery still power it off, as stock does.
 */
static bool allow_poweroff;
module_param(allow_poweroff, bool, 0644);
MODULE_PARM_DESC(allow_poweroff, "Let cbd power the modem off (default: off, the modem stays on until shutdown)");

static int power_off_cp(struct modem_ctl *mc)
{
	mif_info("%s: +++\n", mc->name);

	if (mc->phone_state == STATE_OFFLINE)
		goto exit;

	if (mc->variant != MODEM_SEC_5400 && !allow_poweroff) {
		mif_err("%s: power off refused, the modem stays on (allow_poweroff=0)\n",
			mc->name);
		goto exit;
	}

	change_modem_state(mc, STATE_OFFLINE);

	pcie_clean_dislink(mc);

	gpio_power_off_cp(mc);
	print_mc_state(mc);

exit:
	mif_info("---\n");

	return 0;
}

static int power_shutdown_cp(struct modem_ctl *mc)
{
	int i;

	mif_err("%s: +++\n", mc->name);

	if (mc->phone_state == STATE_OFFLINE)
		goto exit;

	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	drain_workqueue(mc->wakeup_wq);

	/* wait for cp_active for 3 seconds */
	for (i = 0; i < 150; i++) {
		if (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], false) == 1) {
			mif_err("PHONE_ACTIVE pin is HIGH...\n");
			break;
		}
		msleep(20);
	}

#if IS_REACHABLE(CONFIG_S5910)
	if (mc->s5910_dev) {
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 50);
		s5910_shutdown_sequence(mc->s5910_dev);
	}
#endif

	if (mc->variant == MODEM_SEC_5400) {
		cpif_trace_pcie_power(mc);
		CPIF_TIME_AND_CHECK("pcie_poweroff", PCIE_TIMEOUT_MS,
			pcie_poweroff(mc->pcie_ch_num);
		);
	}

	gpio_power_off_cp(mc);
	print_mc_state(mc);

	if (mc->variant != MODEM_SEC_5400)
		pcie_clean_dislink(mc);

exit:
	mif_err("---\n");
	return 0;
}

static int power_reset_partial_cp(struct modem_ctl *mc)
{
	struct s51xx_pcie *s51xx_pcie = NULL;
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);

	if (ld->sbd_ipc && hrtimer_active(&mld->sbd_print_timer))
		hrtimer_cancel(&mld->sbd_print_timer);

	mif_info("%s: +++\n", mc->name);

	mc->phone_state = STATE_CRASH_EXIT;
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);
	drain_workqueue(mc->wakeup_wq);
	pcie_clean_dislink(mc);

	if (mc->s51xx_pdev != NULL)
		s51xx_pcie = pci_get_drvdata(mc->s51xx_pdev);

	if (s51xx_pcie && s51xx_pcie->link_status == 1) {
		mif_info("link_satus:%d\n", s51xx_pcie->link_status);
		s51xx_pcie_save_state(mc->s51xx_pdev);
		pcie_clean_dislink(mc);
	}

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);

	mif_info("s5100_cp_reset_required:%d\n", mc->s5100_cp_reset_required);
	if (mc->s5100_cp_reset_required)
		gpio_power_offon_cp(mc);
	else
		gpio_power_preset_cp(mc);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	print_mc_state(mc);

	mif_info("---\n");
	return 0;
}

static int power_reset_dump_cp(struct modem_ctl *mc, bool silent)
{
	struct s51xx_pcie *s51xx_pcie = NULL;
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);

	mif_info("%s: +++\n", mc->name);

	clear_boot_stage(mc);

	if (ld->sbd_ipc && hrtimer_active(&mld->sbd_print_timer))
		hrtimer_cancel(&mld->sbd_print_timer);

	mc->phone_state = STATE_CRASH_EXIT;
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during modem crash, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	drain_workqueue(mc->wakeup_wq);
	pcie_clean_dislink(mc);

	if (mc->s51xx_pdev != NULL)
		s51xx_pcie = pci_get_drvdata(mc->s51xx_pdev);

	if (s51xx_pcie && s51xx_pcie->link_status == 1) {
		mif_info("link_satus:%d\n", s51xx_pcie->link_status);
		s51xx_pcie_save_state(mc->s51xx_pdev);
		pcie_clean_dislink(mc);
	}

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_GPIO_WA)
	if (mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 1, 10))
		mif_gpio_toggle_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 50);
#else
	if (silent)
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);
	else
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 1, 0);
#endif

	mif_info("s5100_cp_reset_required:%d\n", mc->s5100_cp_reset_required);
	if (mc->s5100_cp_reset_required)
		gpio_power_offon_cp(mc);
	else
		gpio_power_wreset_cp(mc);

#if IS_REACHABLE(CONFIG_CP_PMIC)
	if (mc->pmic_dev) {
		int otp_version = pmic_get_otp(mc->pmic_dev);

		if (otp_version < 0)
			mif_info("PMIC OTP Version read fail\n");
		else
			mif_info("PMIC OTP Version %#x\n", otp_version);

		pmic_warm_reset_sequence(mc->pmic_dev);
	}
#endif

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	print_mc_state(mc);

	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after modem crash\n");
		cpif_wake_unlock(mc->ws);
	}

	mif_info("---\n");

	return 0;
}

static int power_reset_warm_cp(struct modem_ctl *mc)
{
	struct s51xx_pcie *s51xx_pcie = NULL;
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);

	if (ld->sbd_ipc && hrtimer_active(&mld->sbd_print_timer))
		hrtimer_cancel(&mld->sbd_print_timer);

	mif_info("%s: +++\n", mc->name);

	mc->phone_state = STATE_CRASH_EXIT;
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during modem power reset, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	drain_workqueue(mc->wakeup_wq);

	if (mc->phone_state != STATE_OFFLINE) {
		change_modem_state(mc, STATE_RESET);
		msleep(STATE_RESET_INTERVAL_MS);
	}
	change_modem_state(mc, STATE_OFFLINE);

	pcie_clean_dislink(mc);

	if (mc->s51xx_pdev != NULL)
		s51xx_pcie = pci_get_drvdata(mc->s51xx_pdev);

	if (s51xx_pcie && s51xx_pcie->link_status == 1) {
		mif_info("link_satus:%d\n", s51xx_pcie->link_status);
		s51xx_pcie_save_state(mc->s51xx_pdev);
		pcie_clean_dislink(mc);
	}

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);

	mif_info("s5100_cp_reset_required:%d\n", mc->s5100_cp_reset_required);
	if (mc->s5100_cp_reset_required)
		gpio_power_offon_cp(mc);
	else
		gpio_power_wreset_cp(mc);

#if IS_REACHABLE(CONFIG_CP_PMIC)
	if (mc->pmic_dev) {
		int otp_version = pmic_get_otp(mc->pmic_dev);

		if (otp_version < 0)
			mif_info("PMIC OTP Version read fail\n");
		else
			mif_info("PMIC OTP Version %#x\n", otp_version);

		pmic_warm_reset_sequence(mc->pmic_dev);
	}
#endif

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	print_mc_state(mc);

	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after modem power reset!\n");
		cpif_wake_unlock(mc->ws);
	}

	mif_info("---\n");
	return 0;
}

static int power_reset_cp(struct modem_ctl *mc)
{
	struct s51xx_pcie *s51xx_pcie = NULL;
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);

	mif_info("%s: +++\n", mc->name);

	if (ld->sbd_ipc && hrtimer_active(&mld->sbd_print_timer))
		hrtimer_cancel(&mld->sbd_print_timer);

	mc->phone_state = STATE_OFFLINE;
	pcie_clean_dislink(mc);

	if (mc->s51xx_pdev != NULL)
		s51xx_pcie = pci_get_drvdata(mc->s51xx_pdev);

	if (s51xx_pcie && s51xx_pcie->link_status == 1) {
		/* save_s5100_status(); */
		mif_info("link_satus:%d\n", s51xx_pcie->link_status);
		pcie_clean_dislink(mc);
	}

	gpio_power_offon_cp(mc);
	print_mc_state(mc);

	mif_info("---\n");

	return 0;
}

static int silent_reset_cp(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;

	mif_info("%s: +++\n", mc->name);

	if (!cpif_wake_lock_active(mc->ws))
		cpif_wake_lock(mc->ws);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);

	/* Clear shared memory */
	init_ctrl_msg(&mld->ap2cp_msg);
	init_ctrl_msg(&mld->cp2ap_msg);

	if (init_control_messages(mc))
		mif_err("Failed to initialize control messages\n");

	/* 2cp dump WA */
	if (timer_pending(&mld->crash_ack_timer))
		timer_delete(&mld->crash_ack_timer);
	atomic_set(&mld->forced_cp_crash, 0);

	mif_info("Set link mode to LINK_MODE_BOOT.\n");

	if (ld->link_prepare_normal_boot)
		ld->link_prepare_normal_boot(ld, mc->bootd);

	change_modem_state(mc, STATE_BOOTING);
	mc->phone_state = STATE_BOOTING;

	if (ld->link_start_normal_boot) {
		mif_info("link_start_normal_boot\n");
		ld->link_start_normal_boot(ld, mc->iod);
	}

	ret = modem_ctrl_check_offset_data(mc);
	if (ret) {
		mif_err("modem_ctrl_check_offset_data() error:%d\n", ret);
		return ret;
	}

	mif_info("---\n");

	return 0;
}

static int check_cp_status(struct modem_ctl *mc, unsigned int count, bool check_msi)
{
#define STATUS_NAME(msi) (msi ? "boot_stage" : "CP2AP_WAKEUP")

	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	bool check_done = false;
	int cnt = 0;
	int val;

	do {
		if (check_msi) {
			val = (int)ioread32(mld->msi_reg_base +
				offsetof(struct msi_reg_type, boot_stage));
			if (((mc->variant == MODEM_SEC_5400) &&
			     (val == BOOT_STAGE_5400_DONE_MASK)) ||
			    ((mc->variant == MODEM_SEC_5300) &&
			     (val == BOOT_STAGE_5300_DONE_MASK))) {
				check_done = true;
				break;
			}
		} else {
			val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], false);
			if (val == 1) {
				check_done = true;
				break;
			}
		}

		mif_info_limited("%s == 0x%X (cnt %d)\n", STATUS_NAME(check_msi), val, cnt);
		msleep(20);
	} while (++cnt < count);

	if (!check_done) {
		mif_err("ERR! %s == 0x%X (cnt %d)\n", STATUS_NAME(check_msi), val, cnt);
		return -EFAULT;
	}

	mif_info("%s == 0x%X (cnt %d)\n", STATUS_NAME(check_msi), val, cnt);
	if (cnt == 0)
		msleep(20);

	return 0;
}

static int rango_dump_stage_wait(struct rango_cp4a_bl2_proof *proof,
				const struct mem_link_device *mld, bool check_bl1,
				unsigned int min_us, unsigned int max_us)
{
	u64 now;
	int ret;

	ret = rango_cp4a_bl2_check_poll(proof, mld, check_bl1);
	if (ret)
		return ret;
	now = ktime_get_boottime_ns();
	if (now >= proof->deadline_ns ||
	    proof->deadline_ns - now <= (u64)max_us * NSEC_PER_USEC)
		return -ETIMEDOUT;
	usleep_range(min_us, max_us);
	return rango_cp4a_bl2_check_poll(proof, mld, check_bl1);
}

static int check_boot_status_scoped(struct modem_ctl *mc, struct mem_link_device *mld,
				    unsigned int count, bool check_bl1,
				    struct rango_cp4a_bl2_proof *proof)
{
	const u32 expected = check_bl1 ? BOOT_STAGE_BL1_DOWNLOAD_DONE_MASK :
					 BOOT_STAGE_5400_DONE_MASK;
	bool check_done = false;
	unsigned int cnt = 0;
	u32 val, otp_ver, sub_boot_stage;
	int ret;

	do {
		/* Ensure that CP updates the value, within the private prep deadline. */
		if (proof) {
			ret = rango_dump_stage_wait(proof, mld, check_bl1, 20000, 20500);
			if (ret)
				return ret;
		} else {
			msleep(20);
		}

		val = ioread32(mld->msi_reg_base +
			offsetof(struct msi_reg_type, boot_stage));
		if (proof) {
			if (val != expected)
				continue;
			/* Bind the evidence to this accepted sample, before any reread. */
			if (!cnt) {
				ret = rango_dump_stage_wait(proof, mld, check_bl1, 10000, 10500);
				if (ret)
					return ret;
			}
			return rango_cp4a_bl2_note(proof, check_bl1 ? RANGO_BL2_DONE1 :
						  RANGO_BL2_DONE2, &val);
		}
		otp_ver = ioread32(mld->msi_reg_base +
			offsetof(struct msi_reg_type, otp_version));
		sub_boot_stage = ioread32(mld->msi_reg_base +
			offsetof(struct msi_reg_type, sub_boot_stage));
		mif_info_limited("boot_stage: %X sub_boot_stage: %X otp_version: %X (cnt %u)\n",
			val, sub_boot_stage, otp_ver, cnt);
		if (val == expected) {
			check_done = true;
			break;
		}
	} while (++cnt < count);

	if (proof)
		return -ETIMEDOUT;
	if (!check_done) {
		mif_err("ERR! boot_stage == 0x%X (cnt %u)\n", val, cnt);
		goto status_error;
	}

	mif_info("boot_stage == 0x%X (cnt %u)\n", val, cnt);
	if (cnt == 0)
		msleep(10);

	return 0;

status_error:
	print_msi_space(mc);
	if (mc->pcie_powered_on && pcie_check_link_status(mc->pcie_ch_num)) {
		print_ep_config_space(mc);
		print_doorbell_region(mc);
	}
	return -EFAULT;
}

static int check_boot_status(struct modem_ctl *mc, unsigned int count, bool check_bl1)
{
	struct link_device *ld = get_current_link(mc->bootd);

	return check_boot_status_scoped(mc, to_mem_link_device(ld), count, check_bl1, NULL);
}

int s5100_rango_check_dump_stage(struct rango_cp4a_bl2_proof *proof, bool check_bl1)
{
	struct modem_ctl *mc;
	struct link_device *ld;
	int ret;

	if (!proof)
		return -EINVAL;
	ret = rango_cp4a_bl2_check_poll(proof, proof->mld, check_bl1);
	if (ret)
		return ret;
	mc = proof->mc;
	ld = mc->bootd ? get_current_link(mc->bootd) : NULL;
	if (ld != &proof->mld->link_dev)
		ret = -ESTALE;
	else
		ret = check_boot_status_scoped(mc, proof->mld, 200, check_bl1, proof);
	if (ret)
		proof->phase = RANGO_BL2_FAILED;
	return ret;
}

#ifdef PIXEL_IOMMU
static int s5100_rango_relink_has_time(const struct rango_cp4a_bl2_proof *proof, u64 needed_ns)
{
	u64 now = ktime_get_boottime_ns();

	if (now >= proof->deadline_ns || proof->deadline_ns - now <= needed_ns)
		return -ETIMEDOUT;
	return 0;
}
#endif

#if defined(PIXEL_IOMMU) && IS_REACHABLE(CONFIG_CP_PMIC)
static int s5100_rango_reset_line(const struct rango_cp4a_bl2_proof *proof,
				 struct gpio_desc *desc, int value, unsigned int delay_us)
{
	unsigned int tolerance = delay_us ? 1000 : 0;
	int initial, ret;

	ret = s5100_rango_relink_has_time(proof, (u64)(delay_us + tolerance) * NSEC_PER_USEC);
	if (ret)
		return ret;
	initial = gpiod_get_raw_value_cansleep(desc);
	if (initial < 0)
		return initial;
	ret = gpiod_set_raw_value_cansleep(desc, value);
	if (ret)
		return ret;
	if (delay_us && initial != value) {
		ret = s5100_rango_relink_has_time(proof, (u64)(delay_us + tolerance) * NSEC_PER_USEC);
		if (ret)
			return ret;
		usleep_range(delay_us, delay_us + tolerance);
	}
	ret = gpiod_get_raw_value_cansleep(desc);
	if (ret != value)
		return ret < 0 ? ret : -EIO;
	return s5100_rango_relink_has_time(proof, 0);
}
#endif

int s5100_rango_warm_dump_reset(struct rango_cp4a_bl2_proof *proof, struct device *provider,
			       struct rango_pcie_rpm_topology *topology, bool *changed)
{
#if defined(PIXEL_IOMMU) && IS_REACHABLE(CONFIG_CP_PMIC)
	enum { DUMP_NOTI, PM_WRST, AP_WRST, CP_WRST, AP_ACTIVE };
	const unsigned int lines[] = {
		[DUMP_NOTI] = CP_GPIO_AP2CP_DUMP_NOTI,
		[PM_WRST] = CP_GPIO_AP2CP_PM_WRST_N,
		[AP_WRST] = CP_GPIO_AP2CP_CP_WRST_N,
		[CP_WRST] = CP_GPIO_CP2AP_CP_WRST_N,
		[AP_ACTIVE] = CP_GPIO_AP2CP_AP_ACTIVE,
	};
	struct gpio_desc *desc[ARRAY_SIZE(lines)];
	struct modem_ctl *mc;
	unsigned int i;
	int ret;

	if (!proof || !provider || !topology || !changed || !topology->count ||
	    !topology->accounted_preflight || topology->devs[0] != provider)
		return -EINVAL;
	ret = rango_cp4a_bl2_check_msi(proof, proof->mld, RANGO_BL2_INITIAL_DOWN);
	if (ret)
		return ret;
	mc = proof->mc;
	if (IS_ENABLED(CONFIG_CP_WRESET_WA) || IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_GPIO_WA) ||
	    READ_ONCE(mc->s5100_cp_reset_required) || !mc->pmic_dev)
		return -EOPNOTSUPP;
	if (!mutex_trylock(&mc->pcie_onoff_lock))
		return -EAGAIN;
	if (!mutex_trylock(&mc->pcie_check_lock)) {
		ret = -EAGAIN;
		goto unlock_onoff;
	}

	ret = -ESTALE;
	if (!cpif_pcie_is_google() || READ_ONCE(mc->pcie_powered_on) || !mc->bootd ||
	    get_current_link(mc->bootd) != &proof->mld->link_dev)
		goto unlock_check;
	ret = google_pcie_rango_rpm_topology(provider, proof->ep, topology,
					     RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN, proof->deadline_ns);
	if (ret)
		goto unlock_check;

	for (i = 0; i < ARRAY_SIZE(lines); i++) {
		desc[i] = mc->cp_gpio[lines[i]].desc;
		if (!mc->cp_gpio[lines[i]].valid || IS_ERR_OR_NULL(desc[i])) {
			ret = -ENXIO;
			goto unlock_check;
		}
		ret = gpiod_get_direction(desc[i]);
		if (ret != (i == CP_WRST)) {
			ret = ret < 0 ? ret : -EOPNOTSUPP;
			goto unlock_check;
		}
	}

	ret = gpiod_get_raw_value_cansleep(desc[AP_WRST]);
	if (ret != 1) {
		ret = ret < 0 ? ret : -EIO;
		goto unlock_check;
	}
	ret = rango_cp4a_bl2_check_msi(proof, proof->mld, RANGO_BL2_INITIAL_DOWN);
	if (ret)
		goto unlock_check;
	/* The programmed delays alone can consume 20 poll intervals + 55 ms. */
	ret = s5100_rango_relink_has_time(proof, 80ULL * NSEC_PER_MSEC);
	if (ret)
		goto unlock_check;

	*changed = true;
	ret = s5100_rango_reset_line(proof, desc[DUMP_NOTI], 1, 0);
	if (!ret)
		ret = s5100_rango_reset_line(proof, desc[PM_WRST], 1, 5000);
	if (!ret)
		ret = s5100_rango_reset_line(proof, desc[AP_WRST], 0, 0);
	if (ret)
		goto unlock_check;

	proof->cp_wrst_low_seen = false;
	for (i = 0; i < 20; i++) {
		int level = gpiod_get_raw_value_cansleep(desc[CP_WRST]);

		if (level < 0) {
			ret = level;
			goto unlock_check;
		}
		if (level == 0) {
			proof->cp_wrst_low_seen = true;
			break;
		}
		ret = s5100_rango_relink_has_time(proof, 1100ULL * NSEC_PER_USEC);
		if (ret)
			goto unlock_check;
		usleep_range(1000, 1100);
	}

	/* A low CP mirror is an observation. The recorded C200 warm case
	 * exhausted these polls and still completed the subsequent BL1.
	 */
	ret = s5100_rango_reset_line(proof, desc[PM_WRST], 0, 5000);
	if (!ret)
		ret = s5100_rango_reset_line(proof, desc[AP_WRST], 1, 45000);
	if (!ret)
		ret = pmic_rango_warm_reset_checked(mc->pmic_dev, proof->deadline_ns);
	if (!ret)
		ret = s5100_rango_reset_line(proof, desc[AP_ACTIVE], 1, 0);
	if (ret)
		goto unlock_check;
	ret = google_pcie_rango_rpm_topology(provider, proof->ep, topology,
					     RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN, proof->deadline_ns);
	if (!ret)
		ret = rango_cp4a_bl2_check_msi(proof, proof->mld, RANGO_BL2_INITIAL_DOWN);
	if (!ret)
		proof->phase = RANGO_BL2_WARM_RESET;

unlock_check:
	mutex_unlock(&mc->pcie_check_lock);
unlock_onoff:
	mutex_unlock(&mc->pcie_onoff_lock);
	if (ret)
		proof->phase = RANGO_BL2_FAILED;
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}

int s5100_rango_drop_dump_link(struct rango_cp4a_bl2_proof *proof, struct device *provider,
			      struct rango_pcie_rpm_topology *topology, bool *changed)
{
#ifdef PIXEL_IOMMU
	struct mem_link_device *mld;
	struct modem_ctl *mc;
	struct gpio_desc *ap_wake;
	enum rango_cp4a_bl2_phase expected;
	unsigned long flags;
	bool initial;
	int ret;

	if (!proof || !provider || !topology || !changed || !topology->count ||
	    !topology->accounted_preflight || topology->devs[0] != provider)
		return -EINVAL;

	mld = proof->mld;
	initial = proof->phase == RANGO_BL2_CLEAR1;
	expected = initial ? RANGO_BL2_CLEAR1 : RANGO_BL2_CLEAR2;
	ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
	if (ret)
		return ret;
	mc = proof->mc;
	if (!mutex_trylock(&mc->pcie_onoff_lock))
		return -EAGAIN;
	if (!mutex_trylock(&mc->pcie_check_lock)) {
		ret = -EAGAIN;
		goto unlock_onoff;
	}

	ret = -ENOLINK;
	if (!cpif_pcie_is_google() || !mc->bootd || get_current_link(mc->bootd) != &mld->link_dev ||
	    !READ_ONCE(mc->pcie_registered) || !READ_ONCE(mc->pcie_powered_on) ||
	    (!initial && s51xx_check_pcie_link_status(mc->pcie_ch_num) != 1))
		goto unlock_check;
	ap_wake = mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP].desc;
	if (!mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP].valid || IS_ERR_OR_NULL(ap_wake)) {
		ret = -ENXIO;
		goto unlock_check;
	}
	if (!initial) {
		ret = s5100_rango_relink_has_time(proof, (PCIE_TIMEOUT_MS + 37ULL) * NSEC_PER_MSEC);
		if (ret)
			goto unlock_check;

		/* Match the stock dislink settle before testing the pending TX and wake. */
		usleep_range(30000, 31000);
		ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
		if (ret)
			goto unlock_check;
		ret = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], false);
		if (ret > 0)
			ret = -EBUSY;
		if (ret)
			goto unlock_check;

		spin_lock_irqsave(&mc->pcie_tx_lock, flags);
		ret = mc->reserve_doorbell_int || check_mem_link_tx_pending(mld) ? -EBUSY : 0;
		spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);
		if (ret)
			goto unlock_check;
	}
	ret = s5100_rango_relink_has_time(proof, (PCIE_TIMEOUT_MS + 6ULL) * NSEC_PER_MSEC);
	if (ret)
		goto unlock_check;

	*changed = true;
	set_pcie_msi_int(&mld->link_dev, false);
	ret = s5100_rango_relink_has_time(proof, (PCIE_TIMEOUT_MS + 6ULL) * NSEC_PER_MSEC);
	if (ret)
		goto unlock_check;
	ret = gpiod_set_raw_value_cansleep(ap_wake, 0);
	if (ret)
		goto unlock_check;
	usleep_range(5000, 6000);
	ret = gpiod_get_raw_value_cansleep(ap_wake);
	if (ret > 0)
		ret = -EIO;
	if (ret)
		goto unlock_check;
	ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
	if (ret)
		goto unlock_check;
	ret = s5100_rango_relink_has_time(proof, PCIE_TIMEOUT_MS * (u64)NSEC_PER_MSEC);
	if (ret)
		goto unlock_check;

	ret = google_pcie_rango_relink_poweroff(provider, proof->ep, initial, proof->deadline_ns);
	if (ret)
		goto unlock_check;
	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	WRITE_ONCE(mc->pcie_powered_on, false);
	reinit_completion(&mc->pcie_power_on_cmpl);
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	ret = google_pcie_rango_rpm_topology(provider, proof->ep, topology,
					     RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN, proof->deadline_ns);
	if (!ret)
		ret = s51xx_rango_iommu_drop_for_relink(mc, proof->ep, proof->deadline_ns);
	if (!ret && initial) {
		ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
		if (!ret)
			proof->phase = RANGO_BL2_INITIAL_DOWN;
	}
unlock_check:
	mutex_unlock(&mc->pcie_check_lock);
unlock_onoff:
	mutex_unlock(&mc->pcie_onoff_lock);
	if (ret) {
		proof->phase = RANGO_BL2_FAILED;
		return ret;
	}

	if (initial)
		return 0;
	return rango_cp4a_bl2_wait_wakeup(proof, provider, topology);
#else
	return -EOPNOTSUPP;
#endif
}

int s5100_rango_restore_dump_link(struct rango_cp4a_bl2_proof *proof, struct device *provider,
				 struct rango_pcie_rpm_topology *topology, bool *changed)
{
#ifdef PIXEL_IOMMU
	struct mem_link_device *mld;
	struct modem_ctl *mc;
	struct gpio_desc *ap_wake;
	enum rango_cp4a_bl2_phase expected, done;
	unsigned long flags;
	bool boot_rom;
	int ret;

	if (!proof || !provider || !topology || !changed || !topology->count ||
	    !topology->accounted_preflight || topology->devs[0] != provider)
		return -EINVAL;
	mld = proof->mld;
	boot_rom = proof->phase == RANGO_BL2_WARM_RESET;
	expected = boot_rom ? RANGO_BL2_WARM_RESET : RANGO_BL2_WAKE;
	done = boot_rom ? RANGO_BL2_ROM_READY : RANGO_BL2_RELINKED;
	ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
	if (ret)
		return ret;
	mc = proof->mc;
	if (!mutex_trylock(&mc->pcie_onoff_lock))
		return -EAGAIN;
	if (!mutex_trylock(&mc->pcie_check_lock)) {
		ret = -EAGAIN;
		goto unlock_onoff;
	}

	ret = -ESTALE;
	if (!cpif_pcie_is_google() || !mc->bootd || get_current_link(mc->bootd) != &mld->link_dev ||
	    !READ_ONCE(mc->pcie_registered) || READ_ONCE(mc->pcie_powered_on) ||
	    READ_ONCE(mc->rango_iommu_fault) || !mld->msi_irq_base || mld->msi_irq_enabled)
		goto unlock_check;
	ret = google_pcie_rango_rpm_topology(provider, proof->ep, topology,
					     RANGO_PCIE_RPM_ACCOUNT_RELINK_DOWN, proof->deadline_ns);
	if (ret)
		goto unlock_check;
	if (boot_rom) {
		/* The dump-ring owner must publish the stock magic before
		 * ROM is powered. Match register_pcie's stock settle.
		 */
		ret = -ENODATA;
		if (!mld->dpram_magic || !mld->legacy_link_dev.magic ||
		    ioread32(mld->legacy_link_dev.magic) != mld->link_dev.magic_dump)
			goto unlock_check;
		ret = s5100_rango_relink_has_time(proof, (PCIE_TIMEOUT_MS + 201ULL) * NSEC_PER_MSEC);
		if (ret)
			goto unlock_check;
		usleep_range(200000, 201000);
		*changed = true;
	} else {
		ret = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], false);
		if (ret != 1) {
			ret = ret < 0 ? ret : -EAGAIN;
			goto unlock_check;
		}
		ap_wake = mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP].desc;
		if (!mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP].valid || IS_ERR_OR_NULL(ap_wake)) {
			ret = -ENXIO;
			goto unlock_check;
		}
		ret = s5100_rango_relink_has_time(proof, (PCIE_TIMEOUT_MS + 6ULL) * NSEC_PER_MSEC);
		if (ret)
			goto unlock_check;

		*changed = true;
		ret = gpiod_set_raw_value_cansleep(ap_wake, 1);
		if (ret)
			goto unlock_check;
		usleep_range(5000, 6000);
		ret = gpiod_get_raw_value_cansleep(ap_wake);
		if (ret != 1) {
			ret = ret < 0 ? ret : -EIO;
			goto unlock_check;
		}
	}
	ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
	if (ret)
		goto unlock_check;
	ret = s5100_rango_relink_has_time(proof, PCIE_TIMEOUT_MS * (u64)NSEC_PER_MSEC);
	if (ret)
		goto unlock_check;

	ret = google_pcie_rango_relink_poweron(provider, proof->ep, boot_rom, shm_get_msi_base(),
					       proof->deadline_ns);
	if (ret)
		goto unlock_check;
	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	WRITE_ONCE(mc->pcie_powered_on, true);
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	if (!device_trylock(&proof->ep->dev)) {
		ret = -EAGAIN;
		goto unlock_check;
	}
	if (!device_is_registered(&proof->ep->dev) || proof->ep->driver != &mc->pci_driver ||
	    proof->ep != READ_ONCE(mc->s51xx_pdev)) {
		ret = -ESTALE;
	} else {
		ret = s51xx_rango_iommu_restore_relink(mc, boot_rom, proof->deadline_ns);
		if (!ret)
			ret = s51xx_rango_restore_relink(proof->ep, boot_rom, proof->deadline_ns);
	}
	device_unlock(&proof->ep->dev);
	if (ret)
		goto unlock_check;

	ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
	if (ret)
		goto unlock_check;
	/* The reserved dump-ring path and the ROM acceptance both poll. */
	if (!boot_rom && !rango_dump_rx_prepared_by_current(mld))
		set_pcie_msi_int(&mld->link_dev, true);
	ret = rango_cp4a_bl2_note(proof, done, NULL);
	if (!ret && !boot_rom && !rango_dump_rx_prepared_by_current(mld))
		complete_all(&mc->pcie_power_on_cmpl);
unlock_check:
	mutex_unlock(&mc->pcie_check_lock);
unlock_onoff:
	mutex_unlock(&mc->pcie_onoff_lock);
	if (ret)
		proof->phase = RANGO_BL2_FAILED;
	return ret;
#else
	return -EOPNOTSUPP;
#endif
}

int s5100_rango_clear_first_stage(struct rango_cp4a_bl2_proof *proof, bool *changed)
{
	u32 cleared, sub_stage;
	int ret;

	if (!proof || !changed)
		return -EINVAL;
	ret = rango_cp4a_bl2_check_msi(proof, proof->mld, RANGO_BL2_IDLE);
	if (ret)
		return ret;
	if (!(proof->mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE))
		return -EOPNOTSUPP;

	*changed = true;
	s5100_clear_boot_msi_fields(proof->mld, &cleared, &sub_stage);
	if (sub_stage) {
		proof->phase = RANGO_BL2_FAILED;
		return -EBADMSG;
	}
	return rango_cp4a_bl2_note(proof, RANGO_BL2_CLEAR1, &cleared);
}

static u32 s5100_clear_download_stage(struct mem_link_device *mld)
{
	void __iomem *stage = mld->msi_reg_base + offsetof(struct msi_reg_type, boot_stage);

	iowrite32(0, stage);
	return ioread32(stage);
}

int s5100_rango_clear_dump_stage(struct rango_cp4a_bl2_proof *proof, bool *changed)
{
	struct modem_ctl *mc;
	u32 cleared;
	int ret;

	if (!proof || !changed)
		return -EINVAL;
	ret = rango_cp4a_bl2_check_msi(proof, proof->mld, RANGO_BL2_DONE2);
	if (ret)
		return ret;

	mc = proof->mc;
	if (!mc->bootd || get_current_link(mc->bootd) != &proof->mld->link_dev)
		return -ESTALE;

	*changed = true;
	cleared = s5100_clear_download_stage(proof->mld);
	return rango_cp4a_bl2_note(proof, RANGO_BL2_CLEAR2, &cleared);
}

static void s5100_publish_boot_img(struct mem_link_device *mld, unsigned long addr, u32 size)
{
	iowrite32(PADDR_LO(addr),
		  mld->msi_reg_base + offsetof(struct msi_reg_type, img_addr_lo));
	iowrite32(PADDR_HI(addr),
		  mld->msi_reg_base + offsetof(struct msi_reg_type, img_addr_hi));
	iowrite32(size, mld->msi_reg_base + offsetof(struct msi_reg_type, img_size));
}

/* The caller holds the map lock from the verified copy through this write. */
int s5100_rango_kick_dump_image(struct rango_cp4a_bl2_proof *proof, bool bl1,
			       u32 offset, u32 size)
{
	struct mem_link_device *mld = proof->mld;
	struct modem_ctl *mc = proof->mc;
	struct s51xx_pcie *pcie;
	enum rango_cp4a_bl2_phase expected = bl1 ? RANGO_BL2_ROM_READY : RANGO_BL2_DONE1;
	u16 command;
	int ret;

	lockdep_assert_held(&mld->vmap_lock);
	ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
	if (ret)
		return ret;
	if (!mutex_trylock(&mc->pcie_onoff_lock))
		return -EAGAIN;
	if (!mutex_trylock(&mc->pcie_check_lock)) {
		ret = -EAGAIN;
		goto unlock_onoff;
	}

	ret = -ENOLINK;
	pcie = pci_get_drvdata(proof->ep);
	if (!cpif_pcie_is_google() || !mc->bootd ||
	    get_current_link(mc->bootd) != &mld->link_dev ||
	    !READ_ONCE(mc->pcie_registered) || !READ_ONCE(mc->pcie_powered_on) ||
	    !pcie || !READ_ONCE(pcie->link_status) || !pcie->doorbell_addr ||
	    pcie_get_cpl_timeout_state(mc->pcie_ch_num) ||
	    pcie_get_sudden_linkdown_state(mc->pcie_ch_num) ||
	    s51xx_check_pcie_link_status(mc->pcie_ch_num) != 1)
		goto unlock_check;

	if (pci_read_config_word(proof->ep, PCI_COMMAND, &command) ||
	    command == U16_MAX ||
	    (command & (PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER)) !=
			(PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER)) {
		ret = -EIO;
		goto unlock_check;
	}

	ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
	if (ret)
		goto unlock_check;
	s5100_publish_boot_img(mld, cp_shmem_get_base(0, SHMEM_IPC) + offset, size);
	if (ktime_get_boottime_ns() >= proof->deadline_ns) {
		ret = -ETIMEDOUT;
		goto unlock_check;
	}

	iowrite32(mld->intval_ap2cp_msg, pcie->doorbell_addr);
	if (ioread32(pcie->doorbell_addr) == U32_MAX) {
		ret = -EIO;
		goto unlock_check;
	}

	ret = rango_cp4a_bl2_check_msi(proof, mld, expected);
unlock_check:
	mutex_unlock(&mc->pcie_check_lock);
unlock_onoff:
	mutex_unlock(&mc->pcie_onoff_lock);
	return ret;
}

static int set_cp_rom_boot_img(struct mem_link_device *mld)
{
	struct link_device *ld = &mld->link_dev;
	struct modem_ctl *mc = ld->mc;
	struct modem_data *modem = mc->mdm_data;
	unsigned long boot_img_addr;

	if (!(mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)) {
		mif_err("Invalid attr:0x%lx\n", mld->attrs);
		return -EPERM;
	}

	if (!mld->msi_reg_base) {
		mif_err("MSI region is not assigned yet\n");
		return -EINVAL;
	}

	boot_img_addr = cp_shmem_get_base(modem->cp_num, SHMEM_IPC) + mld->boot_img_offset;

	s5100_publish_boot_img(mld, boot_img_addr, mld->boot_img_size);

	mif_info("boot_img addr:0x%lX size:0x%X\n", boot_img_addr, mld->boot_img_size);

	s51xx_pcie_send_doorbell_int(mc->s51xx_pdev, mld->intval_ap2cp_msg);

	return 0;
}

static void debug_cp_rom_boot_img(struct mem_link_device *mld)
{
	unsigned char str[64 * 3];
	u8 __iomem *img_base;
	u32 img_size;

	if (!(mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)) {
		mif_err("Invalid attr:0x%lx\n", mld->attrs);
		return;
	}

	img_base = mld->base + mld->boot_img_offset;
	img_size = ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, img_size));

	mif_err("boot_stage:0x%X err_report:0x%X img_lo:0x%X img_hi:0x%X img_size:0x%X\n",
		ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, boot_stage)),
		ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, err_report)),
		ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, img_addr_lo)),
		ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, img_addr_hi)),
		img_size);

	if (img_size > 64)
		img_size = 64;

	dump2hex(str, (img_size ? img_size * 3 : 1), img_base, img_size);
	mif_err("img_content:%s\n", str);
}

static int start_normal_boot(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;

	mif_info("+++\n");

	if (init_control_messages(mc))
		mif_err("Failed to initialize control messages\n");

	/* 2cp dump WA */
	if (timer_pending(&mld->crash_ack_timer))
		timer_delete(&mld->crash_ack_timer);
	atomic_set(&mld->forced_cp_crash, 0);

	mif_info("Set link mode to LINK_MODE_BOOT.\n");

	if (ld->link_prepare_normal_boot)
		ld->link_prepare_normal_boot(ld, mc->bootd);

	change_modem_state(mc, STATE_BOOTING);

	mif_info("Disable phone actvie interrupt.\n");
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mc->phone_state = STATE_BOOTING;

	if (ld->link_start_normal_boot) {
		mif_info("link_start_normal_boot\n");
		ld->link_start_normal_boot(ld, mc->iod);
	}

	ret = modem_ctrl_check_offset_data(mc);
	if (ret) {
		mif_err("modem_ctrl_check_offset_data() error:%d\n", ret);
		return ret;
	}

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		/*
		 * Without the endpoint the ROM is never told where its boot
		 * image is, and boot_stage stays 0: fail now rather than
		 * polling it for 200 rounds with the link up.
		 */
		ret = register_pcie(ld);
		if (ret < 0) {
			mif_err("ERR! no PCIe endpoint for the ROM boot (err %d)\n", ret);
			goto status_error;
		}
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_cp_status(mc, 200, true);
		if (ret < 0)
			goto status_error;

		s5100_poweroff_pcie(mc, false);

		ret = check_cp_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		ret = s5100_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	} else {
		ret = check_cp_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		ret = register_pcie(ld);
		if (ret < 0)
			goto status_error;
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		if (cpif_wake_lock_active(mc->ws))
			cpif_wake_unlock(mc->ws);

		return ret;
	}

	mif_info("---\n");
	return 0;
}

static int complete_normal_boot(struct modem_ctl *mc)
{
	int err = 0;
	unsigned long remain;
#if IS_ENABLED(CONFIG_CP_LCD_NOTIFIER)
	int __maybe_unused ret;
	struct modem_data __maybe_unused *modem = mc->mdm_data;
	struct mem_link_device __maybe_unused *mld = modem->mld;
#endif

	mif_info("+++\n");

	reinit_completion(&mc->init_cmpl);
	remain = wait_for_completion_timeout(&mc->init_cmpl, MIF_INIT_TIMEOUT);
	if (remain == 0) {
		mif_err("T-I-M-E-O-U-T\n");
		err = -EAGAIN;
		goto exit;
	}

	if (mc->variant != MODEM_SEC_5400 && mc->s51xx_pdev)
		s51xx_pcie_l1ss_ctrl(1, pci_get_drvdata(mc->s51xx_pdev));

	/* Read cp_active before enabling irq */
	mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], true);

	err = register_phone_active_interrupt(mc);
	if (err)
		mif_err("Err: register_phone_active_interrupt:%d\n", err);
	mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	err = register_cp2ap_wakeup_interrupt(mc);
	if (err)
		mif_err("Err: register_cp2ap_wakeup_interrupt:%d\n", err);
	mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	if (mc->mdm_data->mif_off_during_volte) {
		register_cp_wrst_interrupt(mc);
		mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);
	}
#endif

	print_mc_state(mc);

	mc->device_reboot = false;
	mc->cp_ever_powered_on = true;

	change_modem_state(mc, STATE_ONLINE);

	print_mc_state(mc);

#if IS_ENABLED(CONFIG_CP_LCD_NOTIFIER)
	if (mc->lcd_notifier.notifier_call == NULL) {
		mif_info("Register lcd notifier\n");
		mc->lcd_notifier.notifier_call = s5100_lcd_notifier;
		ret = register_lcd_status_notifier(&mc->lcd_notifier);
		if (ret) {
			mif_err("failed to register LCD notifier\n");
			return ret;
		}
	}
#endif /* CONFIG_CP_LCD_NOTIFIER */

	mif_info("---\n");

exit:
	return err;
}

static int start_normal_boot_bl1(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;

	mif_info("+++\n");

	if (init_control_messages(mc))
		mif_err("Failed to initialize control messages\n");

	/* 2cp dump WA */
	if (timer_pending(&mld->crash_ack_timer))
		timer_delete(&mld->crash_ack_timer);
	atomic_set(&mld->forced_cp_crash, 0);

	mif_info("Set link mode to LINK_MODE_BOOT.\n");

	if (ld->link_prepare_normal_boot)
		ld->link_prepare_normal_boot(ld, mc->bootd);

	change_modem_state(mc, STATE_BOOTING);

	mif_info("Disable phone active interrupt.\n");
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mc->phone_state = STATE_BOOTING;

	if (ld->link_start_normal_boot) {
		mif_info("link_start_normal_boot\n");
		ld->link_start_normal_boot(ld, mc->iod);
	}

	ret = modem_ctrl_check_offset_data(mc);
	if (ret) {
		mif_err("modem_ctrl_check_offset_data() error:%d\n", ret);
		return ret;
	}

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		ret = register_pcie(ld);
		if (ret < 0)
			goto status_error;
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_boot_status(mc, 200, true);
		if (ret < 0)
			goto status_error;
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		if (cpif_wake_lock_active(mc->ws))
			cpif_wake_unlock(mc->ws);

		return ret;
	}

	mif_info("---\n");
	return 0;
}

static int start_normal_boot_bootloader(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;
	int val;

	mif_info("+++\n");

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_boot_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		val = (int)s5100_clear_download_stage(mld);
		mif_info("Clear boot_stage == 0x%X\n", val);

		s5100_poweroff_pcie(mc, false);

		ret = check_cp_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		ret = s5100_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		if (cpif_wake_lock_active(mc->ws))
			cpif_wake_unlock(mc->ws);

		return ret;
	}

	mif_info("---\n");
	return 0;
}

static int trigger_cp_crash_internal(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	u32 crash_type;
	char reason[CP_CRASH_INFO_SIZE] = "Forced crash call";

	if (ld->crash_reason.type == CRASH_REASON_NONE)
		ld->crash_reason.type = CRASH_REASON_MIF_FORCED;
	crash_type = ld->crash_reason.type;

	if (strlen(ld->crash_reason.string) > 0) {
		scnprintf(reason, CP_CRASH_INFO_SIZE, "Forced crash call by %s",
				ld->crash_reason.string);
	}


	mif_err("+++\n");

	if (mc->device_reboot) {
		mif_err("skip cp crash : device is rebooting..!!!\n");
		goto exit;
	}

	print_mc_state(mc);
	pcie_print_rc_msi_register(mc->pcie_ch_num);

	if (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], true) == 1) {
#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_GPIO_WA)
		if (atomic_inc_return(&mc->dump_toggle_issued) > 1) {
			atomic_dec(&mc->dump_toggle_issued);
			goto exit;
		}

		if (mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 1, 10))
			mif_gpio_toggle_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 50);

		atomic_dec(&mc->dump_toggle_issued);
#else
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 1, 0);
#endif

	} else {
		mif_err("do not need to set dump_noti\n");
	}

	ld->link_trigger_cp_crash(mld, crash_type, reason);

exit:
	mif_err("---\n");
	return 0;
}

static void trigger_cp_crash_work(struct work_struct *ws)
{
	struct modem_ctl *mc = container_of(ws, struct modem_ctl, crash_work);

	CLASS(rango_user, work_scope)(&mc->work_gate);

	if (!work_scope)
		return;

	trigger_cp_crash_internal(mc);
}

static int trigger_cp_crash(struct modem_ctl *mc)
{
	queue_work(mc->crash_wq, &mc->crash_work);
	return 0;
}

int s5100_force_crash_exit_ext(enum crash_type type)
{
	struct link_device *ld = get_current_link(g_mc->bootd);

	ld->crash_reason.type = type;

	if (g_mc)
		g_mc->ops.trigger_cp_crash(g_mc);

	return 0;
}

static int s5100_force_crash_exit_ext_reason(const char *buf)
{
	struct link_device *ld = get_current_link(g_mc->bootd);

	if (strlen(buf) > 0)
		strscpy(ld->crash_reason.string, buf, CP_CRASH_INFO_SIZE);

	return s5100_force_crash_exit_ext(CRASH_REASON_MIF_FORCED);
}

static int s5100_force_crash_notifier(struct notifier_block *nb,
		unsigned long action, void *nb_data)
{
	const char *buf = nb_data;

	return s5100_force_crash_exit_ext_reason(buf);
}

static int s5100_send_panic_noti_ext(void)
{
	struct modem_data *modem;

	if (g_mc) {
		modem = g_mc->mdm_data;
		if (modem->mld) {
			mif_err("Send CMD_KERNEL_PANIC message to CP\n");
			send_ipc_irq(modem->mld, cmd2int(CMD_KERNEL_PANIC));
		}
	}

	return 0;
}

static int start_dump_boot(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int err = 0;

	mif_err("+++\n");

	/* Change phone state to CRASH_EXIT */
	mc->phone_state = STATE_CRASH_EXIT;

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during modem crash, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	if (!ld->link_start_dump_boot) {
		mif_err("%s: link_start_dump_boot is null\n", ld->name);
		err = -EFAULT;
		goto error;
	}

	err = ld->link_start_dump_boot(ld, mc->bootd);
	if (err)
		goto error;

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	/* do not handle cp2ap_wakeup irq during dump process */
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		err = register_pcie(ld);
		if (err < 0) {
			mif_err("ERR! no PCIe endpoint for the ROM boot (err %d)\n", err);
			goto status_error;
		}
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		err = check_cp_status(mc, 200, true);
		if (err < 0)
			goto status_error;

		s5100_poweroff_pcie(mc, false);

		err = check_cp_status(mc, 200, false);
		if (err < 0)
			goto status_error;

		err = s5100_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	} else {
		err = check_cp_status(mc, 200, false);
		if (err < 0)
			goto status_error;

		err = register_pcie(ld);
		if (err < 0)
			goto status_error;
	}

status_error:
	if (err < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", err);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		goto error;
	}

	mif_err("---\n");
error:
	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after modem crash!\n");
		cpif_wake_unlock(mc->ws);
	}

	return err;
}

static int start_dump_boot_bl1(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;

	mif_err("+++\n");

	mc->phone_state = STATE_CRASH_EXIT;

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during modem crash, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	if (!ld->link_start_dump_boot) {
		mif_err("%s: link_start_dump_boot is null\n", ld->name);
		ret = -EFAULT;
		goto error;
	}

	ret = ld->link_start_dump_boot(ld, mc->bootd);
	if (ret)
		goto error;

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		ret = register_pcie(ld);
		if (ret < 0)
			goto status_error;
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_boot_status(mc, 200, true);
		if (ret < 0)
			goto status_error;
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
	}
error:
	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after modem crash!\n");
		cpif_wake_unlock(mc->ws);
	}

	mif_err("---\n");
	return ret;
}

static int start_dump_boot_bootloader(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;
	int val;

	mif_err("+++\n");

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_boot_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		val = (int)s5100_clear_download_stage(mld);
		mif_info("Clear boot_stage == 0x%X\n", val);

		s5100_poweroff_pcie(mc, false);

		ret = check_cp_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		ret = s5100_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		return ret;
	}

	mif_err("---\n");
	return ret;
}

static int start_dump_boot_partial(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int err = 0;

	mif_err("+++\n");

	if (ld->link_prepare_normal_boot)
		ld->link_prepare_normal_boot(ld, mc->bootd);

	change_modem_state(mc, STATE_BOOTING);
	mif_info("Disable phone active interrupt.\n");
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);

	mc->phone_state = STATE_BOOTING;

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during partial reset, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	if (!ld->link_start_partial_boot) {
		mif_err("%s: link_start_partial_boot is null\n", ld->name);
		err = -EFAULT;
		goto error;
	}

	err = ld->link_start_partial_boot(ld, mc->bootd);
	if (err)
		goto error;

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		err = check_cp_status(mc, 200, false);
		if (err < 0)
			goto status_error;

		err = s5100_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	} else {
		mif_err("ERR! LINK_ATTR_XMIT_BTDLR_PCIE is not set\n");
		err = -EFAULT;
		goto error;
	}

status_error:
	if (err < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", err);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
	}

error:
	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after partial reset!\n");
		cpif_wake_unlock(mc->ws);
	}

	mif_err("---\n");
	return err;
}

static int s5100_poweroff_pcie(struct modem_ctl *mc, bool force_off)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	bool force_crash = false;
	bool in_pcie_recovery = false;
	unsigned long flags;

	mutex_lock(&mc->pcie_onoff_lock);
	mutex_lock(&mc->pcie_check_lock);
	mif_debug("+++\n");

	if (!mc->pcie_powered_on &&
			(s51xx_check_pcie_link_status(mc->pcie_ch_num) == 0)) {
		mif_info("Skip pci power off: already powered off\n");
		goto exit;
	}

	if (pcie_get_sudden_linkdown_state(mc->pcie_ch_num) ||
	    pcie_get_cpl_timeout_state(mc->pcie_ch_num))
		force_off = true;

	/* CP reads Tx RP (or tail) after CP2AP_WAKEUP = 1.
	 * skip pci power off if CP2AP_WAKEUP = 1 or Tx pending.
	 */
	if (!force_off) {
		spin_lock_irqsave(&mc->pcie_tx_lock, flags);
		/* wait Tx done if it is running */
		spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);
		msleep(30);
		if (check_mem_link_tx_pending(mld) ||
			mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], true) == 1) {
			mif_info("Skip pci power off: condition not met\n");
			goto exit;
		}
	}

	set_pcie_msi_int(ld, false);

	if (mc->device_reboot) {
		mif_info("Skip pci power off: device is rebooting\n");
		goto exit;
	}

	/* recovery status is not valid after PCI link down requests from CP */
	if (mc->pcie_linkdown_retry_cnt > 0) {
		mif_info("clear linkdown_retry_cnt(%d)..!!!\n", mc->pcie_linkdown_retry_cnt);
		pcie_linkdown_history[pcie_linkdown_count++ \
			% MAX_PCIE_EVENT_HISTORY] = mc->pcie_linkdown_retry_cnt;
		mc->pcie_linkdown_retry_cnt = 0;
	}

	if (mc->pcie_cto_retry_cnt > 0) {
		mif_info("clear cto_retry_cnt(%d)..!!!\n", mc->pcie_cto_retry_cnt);
		pcie_cto_history[pcie_cto_count++ % MAX_PCIE_EVENT_HISTORY] \
			= mc->pcie_cto_retry_cnt;
		mc->pcie_cto_retry_cnt = 0;
	}

	if (pcie_get_sudden_linkdown_state(mc->pcie_ch_num)) {
		pcie_set_sudden_linkdown_state(mc->pcie_ch_num, false);
		in_pcie_recovery = true;
	}

	if (pcie_get_cpl_timeout_state(mc->pcie_ch_num)) {
		pcie_set_cpl_timeout_state(mc->pcie_ch_num, false);
		in_pcie_recovery = true;
	}

	if (mc->variant == MODEM_SEC_5400 &&
	    s51xx_check_pcie_link_status(mc->pcie_ch_num))
		pcie_check_pending_msi(mc);

	mc->pcie_powered_on = false;
	reinit_completion(&mc->pcie_power_on_cmpl);

	if (mc->s51xx_pdev != NULL && (mc->phone_state == STATE_ONLINE ||
				mc->phone_state == STATE_BOOTING)) {
		mif_debug("save s5100_status - phone_state:%d\n",
				mc->phone_state);
		s51xx_pcie_save_state(mc->s51xx_pdev);
	} else
		mif_debug("ignore save_s5100_status - phone_state:%d\n",
				mc->phone_state);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 0, 5);
	print_mc_state(mc);

	cpif_trace_pcie_power(mc);
	CPIF_TIME_AND_CHECK("pcie_poweroff", PCIE_TIMEOUT_MS,
		pcie_poweroff(mc->pcie_ch_num);
	);

	if (mc->variant == MODEM_SEC_5400)
		reset_iommu_mapping(mc);

	if (cpif_wake_lock_active(mc->ws))
		cpif_wake_unlock(mc->ws);

exit:
	mif_debug("---\n");
	mutex_unlock(&mc->pcie_check_lock);
	mutex_unlock(&mc->pcie_onoff_lock);

	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	if (in_pcie_recovery && !mc->reserve_doorbell_int && check_mem_link_tx_pending(mld))
		mc->reserve_doorbell_int = true;

	if ((mc->s51xx_pdev != NULL) && !mc->device_reboot && mc->reserve_doorbell_int) {
		mif_debug("DBG: doorbell_reserved = %d\n", mc->reserve_doorbell_int);
		if (mc->pcie_powered_on) {
			mc->reserve_doorbell_int = false;
			if (s51xx_pcie_send_doorbell_int(mc->s51xx_pdev,
						mld->intval_ap2cp_msg) != 0)
				force_crash = true;
		} else {
			if (mc->variant == MODEM_SEC_5400 && mc->ap2cp_wakeup_wq)
				queue_work(mc->ap2cp_wakeup_wq, &mc->ap2cp_wakeup_work);
			else
				s5100_try_gpio_cp_wakeup(mc);
		}
	}
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	if (unlikely(force_crash))
		s5100_force_crash_exit_ext(CRASH_REASON_PCIE_DOORBELL_FAILURE_POWEROFF);

	return 0;
}

int s5100_poweron_pcie(struct modem_ctl *mc, enum link_mode mode)
{
	struct link_device *ld;
	struct mem_link_device *mld;
	bool acquired_wake_lock = false;
	bool force_crash = false;
	unsigned long flags;
	bool boot_on = (mode == LINK_MODE_MIN_SPEED_BOOTING);
	int speed, width, ret;

	if (mc == NULL) {
		mif_err("Skip pci power on: mc is NULL\n");
		return 0;
	}

	ld = get_current_link(mc->iod);
	mld = to_mem_link_device(ld);

	if (mc->phone_state == STATE_OFFLINE) {
		mif_info("Skip pci power on: phone_state is OFFLINE\n");
		return 0;
	}

	mutex_lock(&mc->pcie_onoff_lock);
	mutex_lock(&mc->pcie_check_lock);
	mif_debug("+++ mode: %d\n", mode);
	if (READ_ONCE(mc->rango_iommu_fault)) {
		ret = -EUCLEAN;
		goto mapping_failed;
	}
	if (mc->pcie_powered_on &&
			(s51xx_check_pcie_link_status(mc->pcie_ch_num) != 0)) {
		mif_info("Skip pci power on: already powered on\n");
		goto exit;
	}

	if (!boot_on &&
	    mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], true) == 0) {
		mif_info("Skip pci power on: condition not met\n");
		goto exit;
	}

	if (mc->device_reboot) {
		mif_info("Skip pci power on: device is rebooting\n");
		goto exit;
	}

	if (!cpif_wake_lock_active(mc->ws)) {
		cpif_wake_lock(mc->ws);
		acquired_wake_lock = true;
	}

	if (!boot_on)
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 1, 5);

	if (!boot_on && mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], true) == 0)
		mif_err("Cannot set AP2CP_WAKEUP\n");

	print_mc_state(mc);

	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	/* wait Tx done if it is running */
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	if (pcie_get_sudden_linkdown_state(mc->pcie_ch_num)) {
		cpif_trace_pcie_power(mc);
		pcie_set_ready_cto_recovery(mc->pcie_ch_num);
	}

	if (pcie_get_cpl_timeout_state(mc->pcie_ch_num)) {
		cpif_trace_pcie_power(mc);
		pcie_set_ready_cto_recovery(mc->pcie_ch_num);
	}

	pcie_set_msi_ctrl_addr(mc->pcie_ch_num, shm_get_msi_base());

	if (mc->variant == MODEM_SEC_5400) {
		if (mode == LINK_MODE_MIN_SPEED_BOOTING) {
			speed = LINK_SPEED_GEN1;
			width = 1;
		} else {
			speed = pcie_get_max_link_speed(mc->pcie_ch_num);
			width = pcie_get_max_link_width(mc->pcie_ch_num);
		}
	} else {
		speed = boot_on ? 1 : 3;
		width = boot_on ? 1 : 2;
	}

	cpif_trace_pcie_power(mc);
	CPIF_TIME_AND_CHECK("pcie_poweron", PCIE_TIMEOUT_MS,
		ret = pcie_poweron(mc->pcie_ch_num, speed, width);
	);
	if (ret != 0) {
		if (boot_on) {
			mif_err("PCIe gen1 linkup with CP ROM failed.\n");
			logbuffer_log(mc->log, "PCIe gen1 linkup with CP ROM failed.");
		}
		goto exit;
	}

	if (mc->variant == MODEM_SEC_5400 &&
	    (mode == LINK_MODE_ADAPTIVE_SPEED_BOOTED) && mc->pcie_dynamic_spd_enabled)
		pcie_change_link_speed(mc->pcie_ch_num, LINK_SPEED_GEN1);

	if (mc->variant == MODEM_SEC_5400) {
		ret = setup_iommu_mapping(mc, boot_on);
		if (ret && READ_ONCE(mc->rango_iommu_fault))
			goto mapping_failed;
	}

	if (boot_on)
		mif_info("PCIe gen1 linkup with CP ROM succeed.\n");

	if (boot_on)
		mc->l1ss_disable = true;
	else if (mc->phone_state == STATE_ONLINE)
		mc->l1ss_disable = false;

	mc->pcie_powered_on = true;
	complete_all(&mc->pcie_power_on_cmpl);

	if (mc->s51xx_pdev != NULL) {
		s51xx_pcie_restore_state(mc->s51xx_pdev, boot_on, mc->variant);

		/* DBG: check MSI sfr setting values */
		print_msi_register(mc->s51xx_pdev);
	} else {
		mif_err("DBG: MSI sfr not set up, yet(s5100_pdev is NULL)");
	}

	set_pcie_msi_int(ld, true);
	pktproc_kick_rx_queues(mld);

	if ((mc->s51xx_pdev != NULL) && mc->pcie_registered && (mc->phone_state != STATE_CRASH_EXIT)) {
		/* DBG */
		logbuffer_log(mc->log, "DBG: doorbell: pcie_registered = %d",
				mc->pcie_registered);
		if (s51xx_pcie_send_doorbell_int(mc->s51xx_pdev,
						 mld->intval_ap2cp_pcie_link_ack) != 0) {
			/* DBG */
			mif_err("DBG: s5100pcie_send_doorbell_int() func. is failed !!!\n");
			s5100_force_crash_exit_ext(CRASH_REASON_PCIE_DOORBELL_FAILURE_POWERON);
		}
	}

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	if (mc->pcie_voice_call_on && (mc->phone_state != STATE_CRASH_EXIT)) {
		if (cpif_wake_lock_active(mc->ws))
			cpif_wake_unlock(mc->ws);

		mif_info("wakelock active = %d, voice status = %d\n",
			cpif_wake_lock_active(mc->ws), mc->pcie_voice_call_on);
	}
#endif

exit:
	if (mc->variant == MODEM_SEC_5400 &&
	    (pcie_get_sudden_linkdown_state(mc->pcie_ch_num) ||
	     pcie_get_cpl_timeout_state(mc->pcie_ch_num))) {
		cpif_trace_pcie_power(mc);
		pcie_set_ready_cto_recovery(mc->pcie_ch_num);
	}

	mif_debug("---\n");
	mutex_unlock(&mc->pcie_check_lock);
	mutex_unlock(&mc->pcie_onoff_lock);

	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	if ((mc->s51xx_pdev != NULL) && mc->pcie_powered_on && mc->reserve_doorbell_int) {
		logbuffer_log(mc->log, "DBG: doorbell: doorbell_reserved = %d", \
				mc->reserve_doorbell_int);
		mc->reserve_doorbell_int = false;
		if (s51xx_pcie_send_doorbell_int(mc->s51xx_pdev, mld->intval_ap2cp_msg) != 0)
			force_crash = true;
	}
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	if (unlikely(force_crash))
		s5100_force_crash_exit_ext(CRASH_REASON_PCIE_DOORBELL_FAILURE_POWERON);

	return 0;

mapping_failed:
	/* Leave hardware for the separately checked stop, without a link ACK. */
	mif_err("Rango IOVA fault, link bring-up blocked: %d\n", ret);
	if (acquired_wake_lock)
		cpif_wake_unlock(mc->ws);
	mutex_unlock(&mc->pcie_check_lock);
	mutex_unlock(&mc->pcie_onoff_lock);
	return ret;
}

/*
 * Close only the listed CPIF workers and TX timer bodies. The caller
 * pins this CPIF binding and separately closes IRQ, NAPI, PM and RFS.
 */
int s5100_rango_close_async(struct modem_ctl *mc, u64 deadline_ns)
{
	struct mem_link_device *mld;
	struct link_device *ld;
	int ret = -EAGAIN;

	if (!mc || !mc->work_gate.enabled || mc->pcie_ch_num || !mc->bootd)
		return -EOPNOTSUPP;

	ld = get_current_link(mc->bootd);
	if (!ld || ld->mc != mc || ld->link_type != LINKDEV_PCIE || ld->sbd_ipc)
		return -EOPNOTSUPP;
	mld = to_mem_link_device(ld);

	if (!mutex_trylock(&mc->rango_work_stop_lock))
		return -EAGAIN;

	if (ktime_get_boottime_ns() >= deadline_ns) {
		ret = -ETIMEDOUT;
		goto out;
	}
	ret = rango_user_close(&mc->user_gate);
	if (ret)
		goto out;

	ret = rango_user_close(&mc->work_gate);
	if (!mc->rango_work_disabled) {
		disable_work(&mc->wakeup_work);
		disable_work(&mc->suspend_work);
		disable_work(&mc->ap2cp_wakeup_work);
		disable_work(&mc->crash_work);
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
		disable_work(&mc->call_on_work);
		disable_work(&mc->call_off_work);
#endif
		disable_work(&mld->page_reclaim_work);
		disable_delayed_work(&mld->bootdump_rx_dwork);
		mc->rango_work_disabled = true;
	}
	if (ret)
		goto out;

	if (hrtimer_try_to_cancel(&mld->tx_timer) < 0)
		ret = -EAGAIN;
#if IS_ENABLED(CONFIG_CP_PKTPROC_UL)
	if (hrtimer_try_to_cancel(&mld->pktproc_tx_timer) < 0)
		ret = -EAGAIN;
#endif
out:
	if (ktime_get_boottime_ns() >= deadline_ns)
		ret = -ETIMEDOUT;
	mutex_unlock(&mc->rango_work_stop_lock);
	return ret;
}

/*
 * Close CPIF receive and event callback bodies after TX/work drains.
 * Still requires hardware IRQ verification, source closure and device pins.
 */
int s5100_rango_close_rx(struct modem_ctl *mc, u64 deadline_ns)
{
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	struct mem_link_device *mld;
#endif
	int ret;

	ret = s5100_rango_close_async(mc, deadline_ns);
	if (ret)
		return ret;

#if IS_ENABLED(CONFIG_CP_PKTPROC)
	mld = to_mem_link_device(get_current_link(mc->bootd));
	if (READ_ONCE(mld->pktproc.perftest.test_run))
		return -EBUSY;
#endif
	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;

	ret = rango_user_close(&mc->rx_gate);
	if (ret)
		return ktime_get_boottime_ns() < deadline_ns ? ret : -ETIMEDOUT;

	/* No admitted GPIO handler can re-enable a line after this pass. */
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);
#endif

	return ktime_get_boottime_ns() < deadline_ns ? 0 : -ETIMEDOUT;
}

void s5100_set_pcie_irq_affinity(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	struct pktproc_adaptor *ppa = &mld->pktproc;
	unsigned int num_queue = 1;
	unsigned int i;

	if (ppa->use_exclusive_irq)
		num_queue = ppa->num_queue;

	for (i = 0; i < num_queue; i++) {
		/* no queues without the packet processor in the device tree */
		if (!ppa->q[i] || !ppa->q[i]->irq)
			break;

		irq_set_affinity_hint(ppa->q[i]->irq, cpumask_of(mld->msi_irq_q_cpu[i]));
	}
#endif

	if (mld->msi_irq_base)
		irq_set_affinity_hint(mld->msi_irq_base, cpumask_of(mld->msi_irq_base_cpu));
}

int s5100_set_outbound_atu(struct modem_ctl *mc, struct cp_btl *btl, loff_t *pos, u32 map_size)
{
	int ret = 0;
	u32 atu_grp = (*pos) / map_size;

	if (atu_grp != btl->last_pcie_atu_grp) {
		ret = pcie_set_outbound_atu(
			mc->pcie_ch_num, btl->mem.cp_p_base, (atu_grp * map_size), map_size);
		btl->last_pcie_atu_grp = atu_grp;
	}

	return ret;
}

static int suspend_cp(struct modem_ctl *mc)
{
	if (!mc)
		return 0;

	do {
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
		if (mc->pcie_voice_call_on)
			break;
#endif

		if (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], true) == 1) {
			mif_info("abort suspend\n");
			return -EBUSY;
		}

		if (mc->cp_ever_powered_on && (mc->phone_state != STATE_ONLINE)) {
			mif_info("Abort suspend since CP state (%s) is not ONLINE\n",
				 cp_state_str(mc->phone_state));
			return -EBUSY;
		}
	} while (0);

#if !IS_ENABLED(CONFIG_CP_LCD_NOTIFIER)
	modem_ctrl_set_kerneltime(mc);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 0, 0);
	mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], true);
#endif

	return 0;
}

static int resume_cp(struct modem_ctl *mc)
{
#if IS_ENABLED(CONFIG_GS_S2MPU)
	int ret;
#endif
	if (!mc)
		return 0;

	s5100_set_pcie_irq_affinity(mc);

#if IS_ENABLED(CONFIG_GS_S2MPU)

	if (!mc->s2mpu)
		return 0;

	ret =  s2mpu_restore(mc->s2mpu);
	if (ret) {
		mif_err("S2MPU restore failed error=%d\n", ret);
		return -EINVAL;
	}
#endif

#if !IS_ENABLED(CONFIG_CP_LCD_NOTIFIER)
	modem_ctrl_set_kerneltime(mc);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], true);
#endif

	return 0;
}

static int s5100_pm_notifier(struct notifier_block *notifier,
				       unsigned long pm_event, void *v)
{
	struct modem_ctl *mc;
	unsigned long flags;
	int gpio_val;

	mc = container_of(notifier, struct modem_ctl, pm_notifier);

	switch (pm_event) {
	case PM_SUSPEND_PREPARE:
		mif_info("Suspend prepare\n");

		spin_lock_irqsave(&mc->pcie_pm_lock, flags);
		mc->pcie_pm_suspended = true;
		spin_unlock_irqrestore(&mc->pcie_pm_lock, flags);
		break;
	case PM_POST_SUSPEND:
		mif_info("Resume done\n");

		spin_lock_irqsave(&mc->pcie_pm_lock, flags);
		mc->pcie_pm_suspended = false;
		if (mc->pcie_pm_resume_wait) {
			mc->pcie_pm_resume_wait = false;
			gpio_val = mc->pcie_pm_resume_gpio_val;

			mif_err("cp2ap_wakeup work resume. gpio_val : %d\n", gpio_val);

			mc->apwake_irq_chip->irq_set_type(
				irq_get_irq_data(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num),
				(gpio_val == 1 ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH));
			mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

			queue_work_on(RUNTIME_PM_AFFINITY_CORE, mc->wakeup_wq,
				(gpio_val == 1 ? &mc->wakeup_work : &mc->suspend_work));
		}
		spin_unlock_irqrestore(&mc->pcie_pm_lock, flags);
		break;
	default:
		mif_info("pm_event %lu\n", pm_event);
		break;
	}

	return NOTIFY_OK;
}

int s5100_try_gpio_cp_wakeup(struct modem_ctl *mc)
{
	if ((mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], false) == 0) &&
	    (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], false) == 0) &&
	    (s51xx_check_pcie_link_status(mc->pcie_ch_num) == 0)) {
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 1, 0);
		print_mc_state(mc);
		return 0;
	}
	return -EPERM;
}

static void s5100_get_ops(struct modem_ctl *mc)
{
	mc->ops.power_on = power_on_cp;
	mc->ops.power_off = power_off_cp;
	mc->ops.power_shutdown = power_shutdown_cp;
	mc->ops.power_reset = power_reset_cp;
	mc->ops.power_reset_dump = power_reset_dump_cp;
	mc->ops.silent_reset = silent_reset_cp;
	mc->ops.power_reset_partial = power_reset_partial_cp;
	mc->ops.power_reset_warm = power_reset_warm_cp;

	mc->ops.start_normal_boot = start_normal_boot;
	mc->ops.complete_normal_boot = complete_normal_boot;
	mc->ops.start_normal_boot_bl1 = start_normal_boot_bl1;
	mc->ops.start_normal_boot_bootloader = start_normal_boot_bootloader;

	mc->ops.start_dump_boot = start_dump_boot;
	mc->ops.start_dump_boot_bl1 = start_dump_boot_bl1;
	mc->ops.start_dump_boot_bootloader = start_dump_boot_bootloader;
	mc->ops.start_dump_boot_partial = start_dump_boot_partial;
	mc->ops.trigger_cp_crash = trigger_cp_crash;

	mc->ops.suspend = suspend_cp;
	mc->ops.resume = resume_cp;
}

/*
 * The modem's lines: in Google's device tree they are in this node; on
 * gs201 boards here they are in the modem node under the PCIe link
 * ("samsung,s5300-modem"), which the link driver uses while CPIF is not
 * running and which an overlay disables for it when CPIF runs. That node
 * is used whatever its status; this node's own lines win.
 */
static struct device_node *cp_lines_node(struct device_node *np)
{
	struct device_node *modem;

	if (of_property_present(np, "ap2cp-wakeup-gpios"))
		return of_node_get(np);
	modem = of_find_compatible_node(NULL, NULL, "samsung,s5300-modem");
	return modem ?: of_node_get(np);
}

static int s5100_get_pdata(struct modem_ctl *mc, struct modem_data *pdata)
{
	struct platform_device *pdev = to_platform_device(mc->dev);
	struct device_node *np = pdev->dev.of_node;
	struct device_node *lines;
	unsigned int i;

	/* label */
	mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR].label = "AP2CP_CP_PWR";
	mc->cp_gpio[CP_GPIO_AP2CP_NRESET].label = "AP2CP_NRESET";
	mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP].label = "AP2CP_WAKEUP";
	mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI].label = "AP2CP_DUMP_NOTI";
	mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE].label = "AP2CP_AP_ACTIVE";
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N].label = "AP2CP_CP_WRST_N";
	mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N].label = "CP2AP_CP_WRST_N";
	mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N].label = "AP2CP_PM_WRST_N";
#endif
	mc->cp_gpio[CP_GPIO_CP2AP_PS_HOLD].label = "CP2AP_PS_HOLD";
	mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP].label = "CP2AP_WAKEUP";
	mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE].label = "CP2AP_CP_ACTIVE";

	/* node name */
	mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR].node_name = "ap2cp-cp-pwr-on";
	mc->cp_gpio[CP_GPIO_AP2CP_NRESET].node_name = "ap2cp-nreset";
	mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP].node_name = "ap2cp-wakeup";
	mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI].node_name = "ap2cp-dump-noti";
	mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE].node_name = "ap2cp-pda-active";
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N].node_name = "ap2cp-cp-wrst";
	mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N].node_name = "cp2ap-cp-wrst";
	mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N].node_name = "ap2cp-pm-wrst";
#endif
	mc->cp_gpio[CP_GPIO_CP2AP_PS_HOLD].node_name = "cp2ap-ps-hold";
	mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP].node_name = "cp2ap-wakeup";
	mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE].node_name = "cp2ap-phone-active";

	/* irq */
	mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP].irq_type = CP_GPIO_IRQ_CP2AP_WAKEUP;
	mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE].irq_type = CP_GPIO_IRQ_CP2AP_CP_ACTIVE;
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	if (pdata->mif_off_during_volte)
		mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N].irq_type = CP_GPIO_IRQ_CP2AP_CP_WRST_N;
#endif

	/*
	 * gpio: "<node_name>-gpios", raw levels as Google's legacy GPIO
	 * numbers gave; outputs start low, as on stock. From the modem node
	 * the board describes (cp_lines_node()), or from this node.
	 */
	mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N].label = "AP2CP_PARTIAL_RST_N";
	mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N].node_name = "ap2cp-partial-rst-n";

	lines = cp_lines_node(np);
	for (i = 0; i < CP_GPIO_MAX; i++) {
		struct gpio_desc *desc;

		if (!mc->cp_gpio[i].node_name)
			continue;
		desc = devm_fwnode_gpiod_get(&pdev->dev, of_fwnode_handle(lines),
					     mc->cp_gpio[i].node_name, GPIOD_ASIS,
					     mc->cp_gpio[i].label);
		if (PTR_ERR(desc) == -ENOENT)
			continue;
		if (IS_ERR(desc)) {
			of_node_put(lines);
			return dev_err_probe(&pdev->dev, PTR_ERR(desc), "%s\n",
					     mc->cp_gpio[i].label);
		}

		mc->cp_gpio[i].desc = desc;
		mc->cp_gpio[i].valid = true;
		gpiod_set_consumer_name(desc, mc->cp_gpio[i].label);

		if (!strncmp(mc->cp_gpio[i].label, "AP2CP", 5))
			gpiod_direction_output_raw(desc, 0);
		else
			gpiod_direction_input(desc);

		if (mc->cp_gpio[i].irq_type != CP_GPIO_IRQ_NONE) {
			mc->cp_gpio_irq[mc->cp_gpio[i].irq_type].num =
				gpiod_to_irq(desc);

			if (i == CP_GPIO_CP2AP_CP_ACTIVE) {
				mc->cp_gpio_irq[mc->cp_gpio[i].irq_type].not_alive =
					pdata->cp2ap_active_not_alive;
			}
		}
	}

	of_node_put(lines);

	/* validate */
	for (i = 0; i < CP_GPIO_MAX; i++) {
		if (!mc->cp_gpio[i].valid) {
			if (i == CP_GPIO_AP2CP_PARTIAL_RST_N &&
			    mc->variant != MODEM_SEC_5400)
				continue;
			mif_err("Missing some of GPIOs %s\n",
				mc->cp_gpio[i].node_name);
			return -EINVAL;
		}
	}

	/* Get PCIe Channel Number */
	mif_dt_read_u32(np, "pci_ch_num", mc->pcie_ch_num);
	mif_info("PCIe Channel Number:%d\n", mc->pcie_ch_num);

	mc->sbi_crash_type_mask = pdata->sbi_crash_type_mask;
	mc->sbi_crash_type_pos = pdata->sbi_crash_type_pos;

	mc->sbi_ds_det_mask = pdata->sbi_ds_det_mask;
	mc->sbi_ds_det_pos = pdata->sbi_ds_det_pos;

	mc->pcie_dynamic_spd_enabled = of_property_read_bool(np, "use-dynamic-link-spd");
	if (of_property_read_u32(np, "tp-threshold", &mc->tp_threshold))
		mc->tp_threshold = DEFAULT_TP_THRESHOLD;
	if (of_property_read_u32(np, "tp-hysteresis", &mc->tp_hysteresis))
		mc->tp_hysteresis = DEFAULT_TP_HYSTERESIS;

	mif_info("PCIe dynamic link speed: enable=%d, threshold=%u, hysteresis=%u\n",
		 mc->pcie_dynamic_spd_enabled, mc->tp_threshold, mc->tp_hysteresis);

	return 0;
}

static int s5100_wait_for_pcie_power(struct modem_ctl *mc)
{
	unsigned long timeout = msecs_to_jiffies(PCIE_TIMEOUT_MS);

	if (mc->pcie_powered_on)
		return 0;

	if (!wait_for_completion_timeout(&mc->pcie_power_on_cmpl, timeout)) {
		mif_err("Timeout waiting for modem PCIe to power on\n");
		return -ETIMEDOUT;
	}

	return 0;
}

static int send_panic_to_cp_notifier(struct notifier_block *nb,
		unsigned long action, void *nb_data)
{
	s5100_send_panic_noti_ext();
	return NOTIFY_DONE;
}

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
static int s5100_call_state_notifier(struct notifier_block *nb,
		unsigned long action, void *nb_data)
{
	struct modem_ctl *mc = container_of(nb, struct modem_ctl, call_state_nb);

	mif_info("call event = %lu\n", action);
	switch (action) {
	case MODEM_VOICE_CALL_OFF:
		mc->pcie_voice_call_on = false;
		if (mc->mdm_data->mif_off_during_volte) {
			mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);
			synchronize_irq(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num);
			cpif_wake_unlock(mc->ws_wrst);
			logbuffer_log(mc->log, "released wrst wakelock after voice call");
		}
		queue_work_on(RUNTIME_PM_AFFINITY_CORE, mc->wakeup_wq,
			&mc->call_off_work);
		break;
	case MODEM_VOICE_CALL_ON:
		if (s5100_wait_for_pcie_power(mc))
			return NOTIFY_BAD;

		mc->pcie_voice_call_on = true;
		if (mc->mdm_data->mif_off_during_volte)
			mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);
		queue_work_on(RUNTIME_PM_AFFINITY_CORE, mc->wakeup_wq,
			&mc->call_on_work);
		break;
	default:
		mif_err("undefined call event = %lu\n", action);
		break;
	}

	return NOTIFY_DONE;
}
#endif

#if IS_ENABLED(CONFIG_CP_LCD_NOTIFIER)
static int s5100_lcd_notifier(struct notifier_block *notifier,
		unsigned long event, void *v)
{
	struct modem_ctl *mc =
		container_of(notifier, struct modem_ctl, lcd_notifier);

	switch (event) {
	case LCD_OFF:
		mif_info("LCD_OFF Notification\n");
		modem_ctrl_set_kerneltime(mc);
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 0, 0);
		mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], true);
		break;

	case LCD_ON:
		mif_info("LCD_ON Notification\n");
		modem_ctrl_set_kerneltime(mc);
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
		mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], true);
		break;

	default:
		mif_info("lcd_event %ld\n", event);
		break;
	}

	return NOTIFY_OK;
}
#endif /* CONFIG_CP_LCD_NOTIFIER */

int s5100_init_modemctl_device(struct modem_ctl *mc, struct modem_data *pdata)
{
	int ret = 0;
	struct platform_device *pdev = to_platform_device(mc->dev);

	g_mc = mc;

	s5100_get_ops(mc);
	if (s5100_get_pdata(mc, pdata)) {
		mif_err("DT error: failed to parse\n");
		ret = -EINVAL;
		goto err_dt_parse;
	}
	dev_set_drvdata(mc->dev, mc);

	mc->ws = cpif_wake_lock_register(&pdev->dev, "s5100_wake_lock");
	if (mc->ws == NULL) {
		mif_err("s5100_wake_lock: wakeup_source_register fail\n");
		ret = -EINVAL;
		goto err_wake_lock_register;
	}

	if (pdata->mif_off_during_volte) {
		mc->ws_wrst = cpif_wake_lock_register(&pdev->dev, "s5100_wrst_wake_lock");
		if (mc->ws_wrst == NULL) {
			mif_err("s5100_wake_lock: wakeup_source_register fail\n");
			ret = -EINVAL;
			goto err_wake_lock_register;
		}
	}

	mutex_init(&mc->pcie_onoff_lock);
	mutex_init(&mc->pcie_check_lock);
	spin_lock_init(&mc->pcie_tx_lock);
	spin_lock_init(&mc->pcie_pm_lock);
	spin_lock_init(&mc->power_stats_lock);
#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_GPIO_WA)
	atomic_set(&mc->dump_toggle_issued, 0);
#endif

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 0);

	mif_info("Register GPIO interrupts\n");
	mc->apwake_irq_chip = irq_get_chip(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num);
	if (mc->apwake_irq_chip == NULL) {
		mif_err("Can't get irq_chip structure!!!!\n");
		ret = -EINVAL;
		goto err_irq_get_chip;
	}

	if (pdata->mif_off_during_volte) {
		mc->cp_wrst_irq_chip = irq_get_chip(
			mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num);
		if (mc->cp_wrst_irq_chip == NULL) {
			mif_err("Can't get irq_chip structure!!!!\n");
			ret = -EINVAL;
			goto err_irq_get_chip;
		}
	}

	mc->wakeup_wq = create_singlethread_workqueue("cp2ap_wakeup_wq");
	if (!mc->wakeup_wq) {
		mif_err("%s: ERR! fail to create wakeup_wq\n", mc->name);
		ret = -EINVAL;
		goto err_irq_get_chip;
	}
	INIT_WORK(&mc->wakeup_work, cp2ap_wakeup_work);
	INIT_WORK(&mc->suspend_work, cp2ap_suspend_work);

	mc->ap2cp_wakeup_wq = create_singlethread_workqueue("ap2cp_wakeup_wq");
	if (!mc->ap2cp_wakeup_wq) {
		mif_err("%s: ERR! fail to create ap2cp_wakeup_wq\n", mc->name);
		ret = -EINVAL;
		goto err_ap2cp_wq;
	}
	INIT_WORK(&mc->ap2cp_wakeup_work, ap2cp_wakeup_work);

	mc->crash_wq = create_singlethread_workqueue("trigger_cp_crash_wq");
	if (!mc->crash_wq) {
		mif_err("%s: ERR! fail to create crash_wq\n", mc->name);
		ret = -EINVAL;
		goto err_crash_wq;
	}
	INIT_WORK(&mc->crash_work, trigger_cp_crash_work);

	mc->reboot_nb.notifier_call = s5100_reboot_handler;
	register_reboot_notifier(&mc->reboot_nb);

	/* Register PM notifier_call */
	mc->pm_notifier.notifier_call = s5100_pm_notifier;
	ret = register_pm_notifier(&mc->pm_notifier);
	if (ret) {
		mif_err("failed to register PM notifier_call\n");
		goto err_pm_notifier;
	}

	/* Register panic notifier_call*/
	mc->send_panic_nb.notifier_call = send_panic_to_cp_notifier;
	ret = atomic_notifier_chain_register(&panic_notifier_list, &mc->send_panic_nb);
	if (ret < 0) {
		mif_err("failed to register panic notifier_call\n");
		goto err_panic_notifier;
	}

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	INIT_WORK(&mc->call_on_work, voice_call_on_work);
	INIT_WORK(&mc->call_off_work, voice_call_off_work);

	mc->call_state_nb.notifier_call = s5100_call_state_notifier;
	ret = register_modem_voice_call_event_notifier(&mc->call_state_nb);
	if (ret < 0) {
		mif_err("failed to register modem voice call event notifier_call\n");
		goto err_modem_vce_notifier;
	}
#endif

	mc->force_crash_nb.notifier_call = s5100_force_crash_notifier;
	ret = register_modem_force_crash_handler(&mc->force_crash_nb);
	if (ret < 0) {
		mif_err("failed to register forced crash notifier: %d\n", ret);
		goto err_force_crash_notifier;
	}

	if (sysfs_create_group(&pdev->dev.kobj, &dynamic_pcie_spd_group))
		mif_err("failed to create sysfs node for dynamic_pcie_spd\n");

	if (sysfs_create_group(&pdev->dev.kobj, &sim_group))
		mif_err("failed to create sysfs node related sim\n");

	if (sysfs_create_group(&pdev->dev.kobj, &modem_group))
		mif_err("failed to create sysfs node related modem\n");

	ret = device_create_file(&pdev->dev, &dev_attr_s5100_wake_lock);
	if (ret) {
		mif_err("%s: couldn't create s5100_wake_lock(%d)\n", __func__, ret);
		goto err_dev_create_file;
	}

	ret = device_create_file(&pdev->dev, &dev_attr_s5100_wrst_wake_lock);
	if (ret) {
		mif_err("%s: couldn't create s5100_wrst_wake_lock(%d)\n", __func__, ret);
		goto err_dev_create_file;
	}

	return 0;

err_dev_create_file:
	sysfs_remove_group(&pdev->dev.kobj, &modem_group);
	sysfs_remove_group(&pdev->dev.kobj, &sim_group);
	sysfs_remove_group(&pdev->dev.kobj, &dynamic_pcie_spd_group);
	unregister_modem_force_crash_handler(&mc->force_crash_nb);
err_force_crash_notifier:
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	unregister_modem_voice_call_event_notifier(&mc->call_state_nb);
err_modem_vce_notifier:
#endif
	atomic_notifier_chain_unregister(&panic_notifier_list, &mc->send_panic_nb);
err_panic_notifier:
	unregister_pm_notifier(&mc->pm_notifier);
err_pm_notifier:
	unregister_reboot_notifier(&mc->reboot_nb);
	destroy_workqueue(mc->crash_wq);
err_crash_wq:
	destroy_workqueue(mc->ap2cp_wakeup_wq);
err_ap2cp_wq:
	destroy_workqueue(mc->wakeup_wq);
err_irq_get_chip:
	cpif_wake_lock_unregister(mc->ws);
	if (pdata->mif_off_during_volte)
		cpif_wake_lock_unregister(mc->ws_wrst);
err_wake_lock_register:
err_dt_parse:
	g_mc = NULL;
	return ret;
}

void s5100_uninit_modemctl_device(struct modem_ctl *mc, struct modem_data *pdata)
{
	struct device *dev = mc->dev;

	device_remove_file(dev, &dev_attr_s5100_wake_lock);
	sysfs_remove_group(&dev->kobj, &modem_group);
	sysfs_remove_group(&dev->kobj, &sim_group);
	sysfs_remove_group(&dev->kobj, &dynamic_pcie_spd_group);
	unregister_modem_force_crash_handler(&mc->force_crash_nb);
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	unregister_modem_voice_call_event_notifier(&mc->call_state_nb);
#endif
	atomic_notifier_chain_unregister(&panic_notifier_list, &mc->send_panic_nb);
	unregister_pm_notifier(&mc->pm_notifier);
	unregister_reboot_notifier(&mc->reboot_nb);
	destroy_workqueue(mc->crash_wq);
	destroy_workqueue(mc->ap2cp_wakeup_wq);
	destroy_workqueue(mc->wakeup_wq);
	mutex_destroy(&mc->pcie_check_lock);
	mutex_destroy(&mc->pcie_onoff_lock);
	cpif_wake_lock_unregister(mc->ws);
	if (pdata->mif_off_during_volte)
		cpif_wake_lock_unregister(mc->ws_wrst);
	g_mc = NULL;
}
