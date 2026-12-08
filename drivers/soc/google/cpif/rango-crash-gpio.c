// SPDX-License-Identifier: GPL-2.0-only
/* Checked GPIO tail for a quiesced Rango S5400i crash stop. */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/ktime.h>
#include <linux/of.h>

#include "modem_prj.h"
#include "rango-crash-gpio.h"

#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
enum rango_off_line {
	RANGO_WAKE, RANGO_NRESET, RANGO_CP_WRST, RANGO_PWR, RANGO_PM_WRST,
	RANGO_PHONE_ACTIVE, RANGO_PS_HOLD, RANGO_CP_WAKE, RANGO_WRST_IN,
};

static const u8 rango_stop_lines[] = {
	[RANGO_WAKE] = CP_GPIO_AP2CP_WAKEUP,
	[RANGO_NRESET] = CP_GPIO_AP2CP_NRESET,
	[RANGO_CP_WRST] = CP_GPIO_AP2CP_CP_WRST_N,
	[RANGO_PWR] = CP_GPIO_AP2CP_CP_PWR,
	[RANGO_PM_WRST] = CP_GPIO_AP2CP_PM_WRST_N,
	[RANGO_PHONE_ACTIVE] = CP_GPIO_CP2AP_CP_ACTIVE,
	[RANGO_PS_HOLD] = CP_GPIO_CP2AP_PS_HOLD,
	[RANGO_CP_WAKE] = CP_GPIO_CP2AP_WAKEUP,
	[RANGO_WRST_IN] = CP_GPIO_CP2AP_CP_WRST_N,
};

static int rango_crash_gpio_sample(struct modem_ctl *mc, u64 deadline_ns,
				   struct rango_crash_gpio_result *result, unsigned int row)
{
	unsigned int i;
	int value;

	for (i = 0; i < ARRAY_SIZE(rango_stop_lines); i++) {
		if (ktime_get_boottime_ns() >= deadline_ns)
			return -ETIMEDOUT;
		value = gpiod_get_raw_value_cansleep(mc->cp_gpio[rango_stop_lines[i]].desc);
		if (value == 0)
			result->low[row] |= BIT(i);
		else if (value == 1)
			result->high[row] |= BIT(i);
		else {
			result->invalid[row] |= BIT(i);
			return value < 0 ? value : -EIO;
		}
	}
	return 0;
}
#endif

int rango_crash_gpio_check(struct modem_ctl *mc, u64 deadline_ns)
{
#if IS_ENABLED(CONFIG_CP_WRESET_WA)
	return -EOPNOTSUPP;
#else
	unsigned int i;
	int ret;

	if (!mc || mc->variant != MODEM_SEC_5400 || mc->pcie_ch_num ||
	    !of_machine_is_compatible("google,lga-rango"))
		return -EOPNOTSUPP;

	for (i = 0; i < ARRAY_SIZE(rango_stop_lines); i++) {
		struct cpif_gpio *gpio = &mc->cp_gpio[rango_stop_lines[i]];
		int expected_direction = i >= RANGO_PHONE_ACTIVE;

		if (!gpio->valid || IS_ERR_OR_NULL(gpio->desc))
			return -ENODEV;
		if (ktime_get_boottime_ns() >= deadline_ns)
			return -ETIMEDOUT;
		ret = gpiod_get_direction(gpio->desc);
		if (ret != expected_direction)
			return ret < 0 ? ret : -EINVAL;
	}
	return 0;
#endif
}

/*
 * This prototype is not a stop responder. A future caller must already own the
 * crash transaction, exclude CPIF/PCI producers and binding changes, and
 * have proved the controller/DMA off before executing the GPIO tail. Keep the
 * fence held on any error, including if only some outputs changed.
 */
int rango_crash_gpio_poweroff_tail(struct modem_ctl *mc, u64 deadline_ns,
				 struct rango_crash_gpio_result *result)
{
#if IS_ENABLED(CONFIG_CP_WRESET_WA)
	return -EOPNOTSUPP;
#else
	u64 now = ktime_get_boottime_ns();
	unsigned int i, row;
	int ret;

	if (!mc || !result)
		return -EINVAL;
	*result = (struct rango_crash_gpio_result) {};
	if (mc->variant != MODEM_SEC_5400 || mc->pcie_ch_num != 0 ||
	    !of_machine_is_compatible("google,lga-rango"))
		return -EOPNOTSUPP;
	if (READ_ONCE(mc->phone_state) != STATE_CRASH_EXIT ||
	    READ_ONCE(mc->pcie_powered_on) || READ_ONCE(mc->device_reboot))
		return -EBUSY;

	/* The 30 ms, 50 ms and observation intervals need 100–106 ms plus readback time. */
	if (now >= deadline_ns || deadline_ns - now < 110 * NSEC_PER_MSEC)
		return -ETIMEDOUT;

	ret = rango_crash_gpio_check(mc, deadline_ns);
	if (ret)
		return ret;

	for (i = RANGO_WAKE; i <= RANGO_PM_WRST; i++) {
		if (ktime_get_boottime_ns() >= deadline_ns)
			return -ETIMEDOUT;
		/* Do not pulse AP_WAKE after producer closure. */
		ret = gpiod_set_raw_value_cansleep(mc->cp_gpio[rango_stop_lines[i]].desc, 0);
		if (ret)
			return ret < 0 ? ret : -EIO;
		result->written |= BIT(i);
		if (i == RANGO_PWR)
			usleep_range(30000, 32000);
		else if (i == RANGO_PM_WRST)
			usleep_range(50000, 52000);
	}

	for (row = 0; row < ARRAY_SIZE(result->low); row++) {
		if (row)
			usleep_range(20000, 22000);
		ret = rango_crash_gpio_sample(mc, deadline_ns, result, row);
		if (ret)
			return ret;
		/* CP-to-AP WRST is an observation without an expected level. */
		if (result->high[row] & GENMASK(RANGO_CP_WAKE, RANGO_WAKE))
			return -EIO;
	}

	if (ktime_get_boottime_ns() >= deadline_ns)
		return -ETIMEDOUT;
	if (READ_ONCE(mc->phone_state) != STATE_CRASH_EXIT ||
	    READ_ONCE(mc->pcie_powered_on) || READ_ONCE(mc->device_reboot))
		return -ESTALE;
	return 0;
#endif
}
