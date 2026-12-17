// SPDX-License-Identifier: GPL-2.0

/*
 * cs35l43-spi.c -- CS35L43 SPI driver
 *
 * Copyright 2017 Cirrus Logic, Inc.
 *
 * Author:	David Rhodes	<david.rhodes@cirrus.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 */

#include <linux/spi/spi.h>
#include "cs35l43.h"

static const struct regmap_config cs35l43_regmap_spi = {
	.reg_bits = 32,
	.val_bits = 32,
	.pad_bits = 16,
	.reg_stride = 4,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = CS35L43_DSP1_PMEM_5114,
	.reg_defaults = cs35l43_reg,
	.num_reg_defaults = CS35L43_NUM_DEFAULTS,
	.volatile_reg = cs35l43_volatile_reg,
	.readable_reg = cs35l43_readable_reg,
	.writeable_reg = cs35l43_writeable_reg,
	.precious_reg = cs35l43_precious_reg,
	.cache_type = REGCACHE_RBTREE,
};

static int cs35l43_limit_spi_clock(struct cs35l43_private *cs35l43, bool state)
{
	struct spi_device *spi = to_spi_device(cs35l43->dev);

	spi->max_speed_hz = cs35l43->max_spi_freq;
	if (state)
		spi->max_speed_hz = min_t(u32, spi->max_speed_hz, CS35L43_SPI_MAX_FREQ_NO_PLL);

	return spi_setup(spi);
}

static void cs35l43_restore_speed(void *data)
{
	struct cs35l43_private *amp = data;
	int ret;

	ret = cs35l43_limit_spi_clock(amp, false);
	if (ret)
		dev_err(amp->dev, "Failed to restore SPI speed: %d\n", ret);
}

int cs35l43_spi_init(struct spi_device *spi, struct cs35l43_private *amp)
{
	int ret;

	amp->regmap = devm_regmap_init_spi(spi, &cs35l43_regmap_spi);
	if (IS_ERR(amp->regmap))
		return dev_err_probe(&spi->dev, PTR_ERR(amp->regmap), "Failed to set up regmap\n");

	amp->dev = &spi->dev;
	amp->irq = spi->irq;
	amp->max_spi_freq = spi->max_speed_hz;
	amp->limit_spi_clock = cs35l43_limit_spi_clock;

	ret = devm_add_action(&spi->dev, cs35l43_restore_speed, amp);
	if (ret)
		return ret;

	return cs35l43_limit_spi_clock(amp, true);
}
