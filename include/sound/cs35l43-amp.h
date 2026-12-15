/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOUND_CS35L43_AMP_H
#define __SOUND_CS35L43_AMP_H

#include <linux/types.h>

struct snd_soc_component;

/*
 * The single test tone: 48 kHz stereo S16, published in 480-frame periods,
 * 19200 tone frames followed by zeros only. The card reports every EP1
 * read, reservation and commit and every microphone delivery to the
 * codec's watch. A reservation returns 0 for silence, the first tone frame
 * index plus one for tone, or a negative error after which the card stops.
 */
#define CS35L43_TONE_PERIOD	480
#define CS35L43_TONE_FRAMES	19200
#define CS35L43_TONE_TAIL	960

enum cs35l43_tone_event {
	CS35L43_TONE_READ = 1,	/* absolute EP1 frames consumed */
	CS35L43_TONE_RESERVE,	/* one publication is about to be rendered */
	CS35L43_TONE_WRITE,	/* the reserved publication is about to be written; frames = grant */
	CS35L43_TONE_COMMIT,	/* absolute EP1 frames published */
	CS35L43_TONE_PDM,	/* absolute microphone frames delivered */
	CS35L43_TONE_CLOSE,	/* the card stopped a stream */
	CS35L43_TONE_CAPTURE,	/* frames = capture BOOTTIME deadline, 0 when it stopped */
	CS35L43_TONE_BEGIN,	/* a new card run: every stream of the last one is joined */
};

#if IS_REACHABLE(CONFIG_SND_SOC_CS35L43)
int cs35l43_set_tdm_clock(struct snd_soc_component *component, bool running);
int cs35l43_tone_event(enum cs35l43_tone_event event, u64 before, u64 frames);
void cs35l43_ep1_begin(u64 epoch);
void cs35l43_ep1_read(u64 epoch, u64 before, u64 total);
void cs35l43_ep1_write(u64 epoch, u64 before, u64 total);
void cs35l43_ep1_fault(u64 epoch, int err);
#else
static inline int cs35l43_set_tdm_clock(struct snd_soc_component *component, bool running)
{
	return -ENODEV;
}

static inline int cs35l43_tone_event(enum cs35l43_tone_event event, u64 before, u64 frames)
{
	return 0;
}

static inline void cs35l43_ep1_begin(u64 epoch) {}
static inline void cs35l43_ep1_read(u64 epoch, u64 before, u64 total) {}
static inline void cs35l43_ep1_write(u64 epoch, u64 before, u64 total) {}
static inline void cs35l43_ep1_fault(u64 epoch, int err) {}
#endif

#endif
