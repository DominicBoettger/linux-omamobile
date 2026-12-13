/* SPDX-License-Identifier: GPL-2.0 */
/*
 * cs35l43-tone.h -- one-shot watch for the single Rango test tone
 */

#ifndef __CS35L43_TONE_H__
#define __CS35L43_TONE_H__

#include <linux/types.h>

#include <sound/cs35l43-amp.h>

/* Steps of the amplifier sequence reported by the codec. */
enum cs35l43_tone_step {
	CS35L43_TONE_T0,	/* right before the left AMP write */
	CS35L43_TONE_RIGHT,	/* the right AMP write has returned */
	CS35L43_TONE_ANCHOR,	/* both outputs confirmed: slots start */
	CS35L43_TONE_SLOT,	/* one complete pair inside the current slot */
};

void cs35l43_tone_init(void);
void cs35l43_tone_exit(void);
int cs35l43_tone_ready(void);
int cs35l43_tone_start(u64 arm, atomic64_t *generation);
int cs35l43_tone_step(enum cs35l43_tone_step step, u64 begin);
int cs35l43_tone_slot(u64 *start, u64 *end);
int cs35l43_tone_check(void);
int cs35l43_tone_cleared(u64 at);
int cs35l43_tone_close(int ret, u64 *final);

#endif /* __CS35L43_TONE_H__ */
