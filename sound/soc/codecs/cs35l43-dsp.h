/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SND_SOC_CS35L43_DSP_H
#define __SND_SOC_CS35L43_DSP_H

#include <linux/siphash.h>
#include "cs35l43.h"

#define CS35L43_DEVID_VALUE	0x35a43
#define CS35L43_REV_B1		0xb1

#define CAL_ADDR (0xb6a + 0x193)

struct cs35l43_image {
	const char *name;
	const char *sha256;
};

struct cs35l43_profile {
	const char *machine;
	const char *calibration;
	unsigned int gain;
	unsigned int pcm;
	unsigned int boost;
	unsigned int peak_ma;
	struct cs35l43_image program[2];
	struct cs35l43_image model[2];
	struct cs35l43_image media[2];
};

extern const struct cs35l43_profile *cs35l43_profile;
extern const struct cs_dsp_region cs35l43_dsp1_regions[5];
extern atomic64_t cs35l43_generation;
extern siphash_key_t cs35l43_cal_key;

#define CS35L43_BOOST_BITS	(cs35l43_profile->boost << CS35L43_BST_EN_SHIFT)
#define CS35L43_MONITORS	(0x3700 | CS35L43_BOOST_BITS)
#define CS35L43_PCM_VOL_0DB	817

int cs35l43_select_profile(void);
int cs35l43_board_config(struct cs35l43_private *amp);
int cs35l43_deadline_check(u64 end);
int cs35l43_apply_cap(struct cs35l43_private *amp);
int cs35l43_pair_off(struct cs35l43_private *amp, int fault);

/* Pinned CP4A algorithm 0x5f212, using its unpacked XM24 view. */
struct prot_window {
	u64 begin, end;
	u32 clock, state, last;
	int rc;
};

struct cs35l43_play_status {
	struct prot_window pre, mailbox, active;
	u64 begin, play, sent, enable_begin, enable_end;
	u64 pll_begin, pll_end, delta, verified;
	u32 ref, sts, before, after, pll_sts;
	/* @rc: the last single read; @result: the whole PLAY's return value. */
	int rc, result;
};

struct cs35l43_protection {
	unsigned int pcm_target;	/* cs35l43_pair_lock after probe */
	struct cs35l43_play_status status;
	struct cs_dsp dsp;
	struct spi_device *spi;
	u64 epoch;
	bool pup_pending, pause_attempted;
	int off_error;
	u32 play_state;
	u32 status_state;
	u32 active_state[5], active_last;
	unsigned int route_count;
	u32 route_reg, route_mask, route_expected, route_actual;
	int route_rc, active_rc;
	bool status_sampled;
	unsigned int active_count;
	bool play_sampled;
	const struct firmware *delta;
	const struct firmware *loading_model;
	size_t model_pos;
	unsigned int model_writes;
	bool applied;
	int error;
	bool mpu_locked;
	u32 ccm_request[2];
	unsigned int ccm_writes;
	bool ccm_armed;
	bool ccm_read;
	bool pm_match;
	bool ready;
	bool tdm_running;
	bool sleep_prepared;
	u32 sleep_ram_count;
	u64 cal_tag;
	bool initialized;
	bool playing;
	bool play_attempted;
	/*
	 * @rested: this side's DSP has played and paused since its preload,
	 * and the paired stop was verified clean (cs35l43_stream_stop). Cleared
	 * by each PLAY, by system sleep and by hibernate; a side that paused
	 * any other way refuses PLAY until its next preload.
	 * @warm: the current stream started from a rested side (set before
	 * its PLAY); only then may PLAY find RUNNING at once instead of
	 * WAITING. A fault is sticky in @error anyway.
	 */
	bool rested, warm;
	/* The fault path's PAUSE poll, logged after the stop. */
	struct prot_pause_read {
		/* after the sleep, and around the read; no @begin: not read */
		u64 wake, begin, at;
		u32 state;
		int rc;
	} pause_reads[4];
	unsigned int pause_count;
	u64 pause_sent;
};

enum prot_op { PROT_VALIDATE, PROT_WRITE, PROT_VERIFY };
int cs35l43_prot_error(struct cs35l43_protection *a, int ret);
int cs35l43_prot_ccm_pair(struct cs35l43_private *amp, const char *phase,
			  u32 *cached, u32 *live);
int cs35l43_prot_coeff(struct cs_dsp *dsp, const struct firmware *fw,
		       bool delta, enum prot_op op);
int cs35l43_prot_expect(struct regmap *map, u32 reg, u32 mask, u32 expected);
int cs35l43_prot_cold_peak(struct cs35l43_private *amp);
int cs35l43_prot_peak_check(struct cs35l43_private *amp);
int cs35l43_prot_live(struct cs35l43_protection *p);
int cs35l43_prot_live_until(struct cs35l43_protection *p, u64 end);
int cs35l43_prot_set_mask(struct regmap *map, u32 reg, u32 value);
int cs35l43_prot_init(struct cs35l43_private *amp);
void cs35l43_prot_exit(struct cs35l43_private *amp);

#endif
