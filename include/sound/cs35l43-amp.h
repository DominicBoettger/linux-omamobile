/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOUND_CS35L43_AMP_H
#define __SOUND_CS35L43_AMP_H

#include <linux/errno.h>
#include <linux/types.h>

struct snd_soc_component;

/*
 * The card drives the speaker pair's clock and reports the playback
 * EP1 stream to the codec's stream guard: each prepare begins a new epoch,
 * then every ring read and write reports its absolute frame total with the
 * BOOTTIME taken before the access, and every lost position or failed
 * write reports a fault before the stream stops.
 */
#if IS_REACHABLE(CONFIG_SND_SOC_CS35L43)
int cs35l43_set_tdm_clock(struct snd_soc_component *component, bool running);
void cs35l43_ep1_begin(u64 epoch, u64 second);
void cs35l43_ep1_read(u64 epoch, u64 before, u64 total);
void cs35l43_ep1_idle(u64 epoch, u64 before);
bool cs35l43_ep1_ended(u64 epoch);
void cs35l43_ep1_write(u64 epoch, u64 before, u64 total);
void cs35l43_ep1_stopping(u64 epoch);
void cs35l43_ep1_fault(u64 epoch, int err);
#else
static inline int cs35l43_set_tdm_clock(struct snd_soc_component *component, bool running)
{
	return -ENODEV;
}

static inline void cs35l43_ep1_begin(u64 epoch, u64 second) {}
static inline void cs35l43_ep1_read(u64 epoch, u64 before, u64 total) {}
static inline void cs35l43_ep1_idle(u64 epoch, u64 before) {}
static inline bool cs35l43_ep1_ended(u64 epoch) { return false; }
static inline void cs35l43_ep1_write(u64 epoch, u64 before, u64 total) {}
static inline void cs35l43_ep1_stopping(u64 epoch) {}
static inline void cs35l43_ep1_fault(u64 epoch, int err) {}
#endif

#endif
