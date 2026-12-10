// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cirrus CS35L43 speaker amplifier identification probe (audio bring-up M1).
 *
 * This is a test driver, not a codec driver: it exists to prove the board's
 * SPI18 wiring, the two chip selects, the shared reset line and the supplies
 * for Rango's two CS35L43 amplifiers, and to read the device ID that the
 * silicon reports.
 *
 * Safety: it never writes a register. The only output it drives is the reset
 * GPIO, the amplifier stays in reset at the end of the probe, VA and VP are
 * disabled again, and no clock is present on its audio serial port because
 * the AoC's TDM0 rises only after a separate, reviewed step. No DSP firmware
 * is requested, no DAPM route is enabled, the boost converter is not started.
 *
 * Shared lines: both amplifiers use the same reset line (GPIO_ACTIVE_HIGH in
 * the device tree, so logical 1 releases reset and logical 0 asserts it) and
 * the same interrupt line. The probe therefore requests the reset GPIO
 * NONEXCLUSIVE, and a reset driven by one instance also resets the other.
 * For this probe that is harmless: every probe ends with both in reset. The
 * real codec driver cannot simply share it and must solve the same question
 * (one reset owner, or a shared helper) before it can bind both amps.
 *
 * Expected DEVID for a CS35L43 is 0x35a43 (family 0x35a43 in bits 15..0 of
 * CS35L43_DEVID); the value is printed, not enforced, so a different
 * revision or a wrong strap is visible in the log. A read failure (-EIO,
 * 0xffffffff) is the real failure and is reported as such.
 *
 * Reference dump (audio M2): after the IDs the probe reads every register
 * that regmap debugfs prints for the codec driver, minus the DSP memories
 * (cs35l43-id-regs.h, generated from the codec's readable/precious tables),
 * and logs each as "REF <addr>=<value>". That is the state of the part right
 * after reset, in the same boot, before the codec driver binds; the M2 run
 * compares the codec's debugfs dump against it. Still reads only.
 *
 * Enabled only through CONFIG_CS35L43_ID; the driver is removed again once
 * the real codec driver (sound/soc/codecs/cs35l43) has taken over the nodes.
 */

#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

/* From cs35l43.h: DEVID sits at 0x0, REVID at 0x4 (same layout as cs35l41). */
#define CS35L43_DEVID_REG	0x00000000
#define CS35L43_REVID_REG	0x00000004

#include "cs35l43-id-regs.h"

/*
 * Same bus view as cs35l41_regmap_spi(): 32-bit address, 32-bit data, and the
 * 16 pad bits the part clocks between address and data on a read. Without
 * pad_bits every read is shifted by two bytes.
 */
static const struct regmap_config cs35l43_id_regmap_config = {
	.name = "cs35l43-id",
	.reg_bits = 32,
	.val_bits = 32,
	.pad_bits = 16,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0x3804fe8,	/* CS35L43_DSP1_PMEM_5114, as the codec */
	.cache_type = REGCACHE_NONE,
};

struct cs35l43_id {
	struct device *dev;
	struct gpio_desc *reset;
	struct regulator *va;
	struct regulator *vp;
};

static int cs35l43_id_read_ids(struct cs35l43_id *id, struct regmap *map,
			       const char *name)
{
	unsigned int devid = 0, revid = 0;
	unsigned int i;
	int ret;

	/* release reset, the data sheet asks for >= 2 ms after the pulse */
	gpiod_set_value_cansleep(id->reset, 1);
	usleep_range(2000, 3000);

	ret = regmap_read(map, CS35L43_DEVID_REG, &devid);
	if (ret) {
		dev_err(id->dev, "%s: DEVID read failed: %d\n", name, ret);
		goto out;
	}
	ret = regmap_read(map, CS35L43_REVID_REG, &revid);
	if (ret) {
		dev_err(id->dev, "%s: REVID read failed: %d\n", name, ret);
		goto out;
	}

	dev_info(id->dev, "%s: DEVID=0x%06x REVID=0x%06x%s\n", name,
		 devid, revid,
		 (devid & 0xffff) == 0x5a43 ? " (CS35L43)" : " (unexpected)");

	/* the reference for the codec's dump: reads only, failures logged */
	for (i = 0; i < ARRAY_SIZE(cs35l43_id_ref_regs); i++) {
		unsigned int val;

		if (regmap_read(map, cs35l43_id_ref_regs[i], &val))
			dev_info(id->dev, "REF %07x=XXXXXXXX\n",
				 cs35l43_id_ref_regs[i]);
		else
			dev_info(id->dev, "REF %07x=%08x\n",
				 cs35l43_id_ref_regs[i], val);
	}
	dev_info(id->dev, "REF_DONE %zu\n", ARRAY_SIZE(cs35l43_id_ref_regs));
out:
	/* always back into reset: nothing may stay enabled */
	gpiod_set_value_cansleep(id->reset, 0);
	return ret;
}

static int cs35l43_id_probe(struct spi_device *spi)
{
	struct cs35l43_id *id;
	struct regmap *map;
	int ret;

	id = devm_kzalloc(&spi->dev, sizeof(*id), GFP_KERNEL);
	if (!id)
		return -ENOMEM;
	id->dev = &spi->dev;

	/*
	 * GPIOD_OUT_LOW drives the line low, which is reset asserted with the
	 * DT's GPIO_ACTIVE_HIGH. Non-exclusive: the second amplifier shares the
	 * same line.
	 */
	id->reset = devm_gpiod_get_optional(&spi->dev, "reset",
					    GPIOD_OUT_LOW |
					    GPIOD_FLAGS_BIT_NONEXCLUSIVE);
	if (IS_ERR(id->reset))
		return dev_err_probe(&spi->dev, PTR_ERR(id->reset),
				     "reset GPIO\n");
	if (!id->reset)
		return dev_err_probe(&spi->dev, -ENODEV,
				     "no reset GPIO, refusing to touch the amplifier\n");

	id->va = devm_regulator_get_optional(&spi->dev, "VA");
	if (IS_ERR(id->va))
		return dev_err_probe(&spi->dev, PTR_ERR(id->va), "VA supply\n");
	id->vp = devm_regulator_get_optional(&spi->dev, "VP");
	if (IS_ERR(id->vp))
		return dev_err_probe(&spi->dev, PTR_ERR(id->vp), "VP supply\n");

	if (id->va) {
		ret = regulator_enable(id->va);
		if (ret)
			return dev_err_probe(&spi->dev, ret, "VA enable\n");
		dev_info(&spi->dev, "VA=%d uV\n", regulator_get_voltage(id->va));
	}
	if (id->vp) {
		ret = regulator_enable(id->vp);
		if (ret) {
			if (id->va)
				regulator_disable(id->va);
			return dev_err_probe(&spi->dev, ret, "VP enable\n");
		}
	}

	map = devm_regmap_init_spi(spi, &cs35l43_id_regmap_config);
	if (IS_ERR(map)) {
		ret = PTR_ERR(map);
		if (id->vp)
			regulator_disable(id->vp);
		if (id->va)
			regulator_disable(id->va);
		return ret;
	}

	ret = cs35l43_id_read_ids(id, map, dev_name(&spi->dev));
	if (!ret)
		dev_info(&spi->dev, "identified, left in reset\n");

	/* Nothing may stay enabled, not even after a successful probe. */
	if (id->vp)
		regulator_disable(id->vp);
	if (id->va)
		regulator_disable(id->va);
	return ret;
}

static const struct of_device_id cs35l43_id_of_match[] = {
	{ .compatible = "cirrus,cs35l43" },
	{ }
};
MODULE_DEVICE_TABLE(of, cs35l43_id_of_match);

/*
 * The chip is instantiated from the device tree. The SPI core strips the
 * vendor prefix from the of_match compatible and looks the remainder up in
 * this table (__spi_register_driver), so the entry has to be "cs35l43" - that
 * also silences the "no spi_device_id" warning.
 */
static const struct spi_device_id cs35l43_id_spi_ids[] = {
	{ "cs35l43", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, cs35l43_id_spi_ids);

static struct spi_driver cs35l43_id_driver = {
	.driver = {
		.name = "cs35l43-id",
		.of_match_table = cs35l43_id_of_match,
	},
	.probe = cs35l43_id_probe,
	.id_table = cs35l43_id_spi_ids,
};
module_spi_driver(cs35l43_id_driver);

MODULE_DESCRIPTION("Cirrus CS35L43 chip-ID and reference-dump probe (audio M1/M2, test only)");
MODULE_LICENSE("GPL");
