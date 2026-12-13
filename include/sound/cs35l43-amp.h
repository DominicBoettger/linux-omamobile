/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOUND_CS35L43_AMP_H
#define __SOUND_CS35L43_AMP_H

struct snd_soc_component;

#if IS_REACHABLE(CONFIG_SND_SOC_CS35L43)
int cs35l43_zero_tdm_clock(struct snd_soc_component *component, bool running);
#else
static inline int cs35l43_zero_tdm_clock(struct snd_soc_component *component, bool running)
{
	return -ENODEV;
}
#endif

#endif
