// SPDX-License-Identifier: GPL-2.0

/*
 * CS35L43 ASP configuration
 *
 * Copyright 2021 Cirrus Logic, Inc.
 *
 * Author:	David Rhodes	<david.rhodes@cirrus.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 */

#include <sound/pcm_params.h>
#include "cs35l43.h"

static int cs35l43_set_dai_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct cs35l43_private *amp = snd_soc_component_get_drvdata(dai->component);

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC ||
	    (fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_DSP_A ||
	    (fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	guard(mutex)(&cs35l43_pair_lock);
	return cs35l43_tdm_update(amp, "fmt", CS35L43_ASP_CONTROL2,
				  CS35L43_ASP_FMT_MASK | CS35L43_ASP_BCLK_INV_MASK |
				  CS35L43_ASP_FSYNC_INV_MASK, 0);
}

static int cs35l43_set_tdm_slot(struct snd_soc_dai *dai, unsigned int tx_mask,
				unsigned int rx_mask, int slots, int width)
{
	struct cs35l43_private *amp = snd_soc_component_get_drvdata(dai->component);

	/*
	 * ASoC indexes tx_mask by PLAYBACK and rx_mask by CAPTURE. Both
	 * amplifiers listen to slots 0 and 1 of the four-slot frame.
	 */
	if (tx_mask != GENMASK(1, 0) || rx_mask || slots != 4 || width != 32)
		return -EINVAL;

	guard(mutex)(&cs35l43_pair_lock);
	amp->slot_width = width;
	return 0;
}

static int cs35l43_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	struct cs35l43_private *amp = snd_soc_component_get_drvdata(dai->component);

	guard(mutex)(&cs35l43_pair_lock);
	if (substream->stream != SNDRV_PCM_STREAM_PLAYBACK ||
	    params_channels(params) != 2 || params_rate(params) != 48000 ||
	    params_format(params) != SNDRV_PCM_FORMAT_S32_LE || amp->slot_width != 32)
		return -EINVAL;

	return cs35l43_tdm_update(amp, "hw_params", CS35L43_GLOBAL_SAMPLE_RATE,
				  CS35L43_GLOBAL_FS_MASK, 0x03) ?:
	       cs35l43_tdm_update(amp, "hw_params", CS35L43_ASP_CONTROL2,
				  CS35L43_ASP_RX_WIDTH_MASK, 32 << CS35L43_ASP_RX_WIDTH_SHIFT) ?:
	       cs35l43_tdm_update(amp, "hw_params", CS35L43_ASP_DATA_CONTROL5,
				  CS35L43_ASP_RX_WL_MASK, 32);
}

static const struct snd_soc_dai_ops cs35l43_ops = {
	.set_fmt = cs35l43_set_dai_fmt,
	.hw_params = cs35l43_hw_params,
	.set_tdm_slot = cs35l43_set_tdm_slot,
};

struct snd_soc_dai_driver cs35l43_dai = {
	.name = "cs35l43-pcm",
	.playback = {
		.stream_name = "AMP Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &cs35l43_ops,
};
