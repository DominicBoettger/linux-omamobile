// SPDX-License-Identifier: GPL-2.0

/*
 * cs35l43.c -- CS35l43 ALSA SoC audio driver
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

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/irq.h>
#include <linux/slab.h>
#include <linux/regulator/consumer.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/of_device.h>
#include <linux/regmap.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/initval.h>
#include <linux/of_irq.h>
#include <linux/completion.h>
#include <linux/spi/spi.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/kthread.h>
#include <linux/timekeeping.h>
#include <linux/preempt.h>
#include <linux/random.h>
#include <linux/siphash.h>
#include <linux/sched.h>
#include <linux/smp.h>

#include "wm_adsp.h"
#include "cs35l43.h"
#include "cs35l43-cutoff.h"
#include "cs35l43-dsp.h"
#include <dt-bindings/gpio/gpio.h>
#include <sound/cs35l43-amp.h>

#define DRV_NAME "cs35l43"

static const char * const cs35l43_supplies[] = {
	"VA",
	"VP",
};

/* Stream generation, random per boot: a stale guard can never match. */
atomic64_t cs35l43_generation = ATOMIC64_INIT(1);

/* A system sleep began since the last verified speaker stop. Under cs35l43_pair_lock. */
static bool cs35l43_slept;

/* Keep a keyed equality check, not a second copy of either calibration. */
siphash_key_t cs35l43_cal_key;

static void cs35l43_generation_init(void)
{
	get_random_bytes(&cs35l43_cal_key, sizeof(cs35l43_cal_key));
	atomic64_set(&cs35l43_generation, get_random_u64() >> 1);
}

/*
 * The stream speaker stream and its guard; see cs35l43_stream_start().
 *
 * @gate orders every positive step of a start or renewal against a
 * controlled stop: a step runs only under @gate with @halted clear, and
 * cs35l43_stream_halt() sets @halted under @gate. After the halt no AMP,
 * arm, renewal or tick starts any more. @starter runs the starts and the
 * controlled stops, one after the other. @setup orders the level puts
 * against a start: a put reserves itself under @setup and runs without
 * it (the source put takes the DAPM mutex, which nests outside cs35l43_pair_lock),
 * a start refuses while a put is in flight, and once a start set @active
 * no put begins.
 */
static struct {
	struct hrtimer timer;
	struct work_struct work;
	struct kthread_worker *starter;
	struct kthread_work start;
	struct mutex gate;
	struct mutex setup;
	bool halted;		/* gate: a controlled stop of this stream began */
	bool active;		/* setup + cs35l43_pair_lock: stop still required */
	unsigned int puts;	/* setup: level puts in flight */
	bool prearm;		/* cs35l43_pair_lock: the start's first pair, before the arm */
	bool was_warm;		/* cs35l43_pair_lock: common history before this start */
	unsigned int played;	/* cs35l43_pair_lock: completed PLAYs in this start */
	bool cancelled;		/* cs35l43_pair_lock: a halt refused a step or sample */
	bool ended;		/* cs35l43_pair_lock: an EP1 check of this pass refused the end */
	bool starting;		/* cs35l43_pair_lock: a start runs, its guard does not yet */
	atomic_t live;		/* guard ticks allowed */
	atomic_t missed;	/* ticks that found the guard work still pending */
	u64 gen;		/* cs35l43_pair_lock */
	u64 start_gen;		/* cs35l43_pair_lock: the stream @start was queued for */
	u64 ticks;		/* cs35l43_pair_lock */
} cs35l43_pair;

/*
 * EP1 progress as the card reports it: per card stream @epoch, the bytes
 * the AoC consumed and the bytes published since that stream's prepare,
 * each with the BOOTTIME taken before the access that saw it. @bound is
 * the epoch of the guarded stream; its faults trip at once.
 */
static struct {
	raw_spinlock_t lock;
	u64 epoch, bound;
	bool stopping;		/* card STOP requested for this epoch */
	u64 read, read_at, written, written_at;
	unsigned int clocks;	/* sides whose clock edge belongs to @epoch */
	u64 edge;		/* later of the two edges */
	u64 first_at, run_at;	/* first eligible advance, first of current run */
	u64 run_from;		/* @read after the first advance of that run */
	u64 second;		/* the bytes of a second of the stream */
	u64 oldest;		/* the highest age of @read_at that a check passed */
	unsigned int run;	/* advances of @read without a gap */
	bool ended;		/* all data was read; final, even if more is written */
	bool end_sent;		/* the stop for it was handed over */
	int error;
} cs35l43_ep1;

static const struct snd_kcontrol_new amp_enable_ctrl =
	SOC_DAPM_SINGLE("Switch", SND_SOC_NOPM, 0, 1, 0);

static const char * const cs35l43_pcm_sftramp_text[] =  {
	"Off", ".5ms", "1ms", "2ms", "4ms", "8ms", "15ms", "30ms"};

static SOC_ENUM_SINGLE_DECL(pcm_sft_ramp,
			    CS35L43_AMP_CTRL, 0,
			    cs35l43_pcm_sftramp_text);

static const char * const cs35l43_tx_input_texts[] = {
	"Zero", "ASPRX1", "ASPRX2", "ASPRX3", "VMON", "IMON",
	"VMON FS2", "IMON FS2", "VPMON", "VBSTMON", "DSP", "DSP FS2"};

static const unsigned int cs35l43_tx_input_values[] = {0x00,
						CS35L43_INPUT_SRC_ASPRX1,
						CS35L43_INPUT_SRC_ASPRX2,
						CS35L43_INPUT_SRC_ASPRX3,
						CS35L43_INPUT_SRC_VMON,
						CS35L43_INPUT_SRC_IMON,
						CS35L43_INPUT_SRC_VMON_FS2,
						CS35L43_INPUT_SRC_IMON_FS2,
						CS35L43_INPUT_SRC_VPMON,
						CS35L43_INPUT_SRC_VBSTMON,
						CS35L43_INPUT_DSP_TX5,
						CS35L43_INPUT_DSP_TX6};

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_asptx1_enum,
				CS35L43_ASPTX1_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

static const struct snd_kcontrol_new asp_tx1_mux =
	SOC_DAPM_ENUM("ASPTX1 SRC", cs35l43_asptx1_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_asptx2_enum,
				CS35L43_ASPTX2_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

static const struct snd_kcontrol_new asp_tx2_mux =
	SOC_DAPM_ENUM("ASPTX2 SRC", cs35l43_asptx2_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_asptx3_enum,
				CS35L43_ASPTX3_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

static const struct snd_kcontrol_new asp_tx3_mux =
	SOC_DAPM_ENUM("ASPTX3 SRC", cs35l43_asptx3_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_asptx4_enum,
				CS35L43_ASPTX4_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

static const struct snd_kcontrol_new asp_tx4_mux =
	SOC_DAPM_ENUM("ASPTX4 SRC", cs35l43_asptx4_enum);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_dsprx1_enum,
				CS35L43_DSP1RX1_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

static int cs35l43_put_begin(void)
{
	guard(mutex)(&cs35l43_pair.setup);
	if (cs35l43_pair.active)
		return -EBUSY;
	cs35l43_pair.puts++;
	return 0;
}

static int cs35l43_put_end(int ret)
{
	guard(mutex)(&cs35l43_pair.setup);
	cs35l43_pair.puts--;
	return ret;
}

static int cs35l43_feedback_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct soc_enum *e = (struct soc_enum *)kcontrol->private_value;
	unsigned int item = ucontrol->value.enumerated.item[0];
	unsigned int source = e->reg == CS35L43_DSP1RX3_INPUT ?
			      CS35L43_INPUT_SRC_VBSTMON : CS35L43_INPUT_SRC_ASPRX1;

	int ret;

	if (item >= e->items || e->values[item] != source)
		return -EPERM;
	ret = cs35l43_put_begin();
	return ret ?: cs35l43_put_end(snd_soc_dapm_put_enum_double(kcontrol, ucontrol));
}

static const struct snd_kcontrol_new dsp_rx1_mux =
	SOC_DAPM_ENUM_EXT("DSPRX1 SRC", cs35l43_dsprx1_enum,
			  snd_soc_dapm_get_enum_double, cs35l43_feedback_put);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_dsprx2_enum,
				CS35L43_DSP1RX2_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

static const struct snd_kcontrol_new dsp_rx2_mux =
	SOC_DAPM_ENUM_EXT("DSPRX2 SRC", cs35l43_dsprx2_enum,
			  snd_soc_dapm_get_enum_double, cs35l43_feedback_put);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_dsprx3_enum,
				CS35L43_DSP1RX3_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

static const struct snd_kcontrol_new dsp_rx3_mux =
	SOC_DAPM_ENUM_EXT("DSPRX3 SRC", cs35l43_dsprx3_enum,
			  snd_soc_dapm_get_enum_double, cs35l43_feedback_put);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_dacpcm_enum,
				CS35L43_DACPCM1_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

/* The slots the amp plays from: not over a start or a stream. */
static int cs35l43_slot_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	int ret = cs35l43_put_begin();

	return ret ?: cs35l43_put_end(snd_soc_put_volsw(kcontrol, ucontrol));
}

static bool cs35l43_left(struct cs35l43_private *amp)
{
	return spi_get_chipselect(to_spi_device(amp->dev), 0) == 0;
}

static int cs35l43_pcm_source_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct soc_enum *e = (struct soc_enum *)kcontrol->private_value;
	unsigned int item = ucontrol->value.enumerated.item[0];
	int ret;

	if (item >= e->items)
		return -EINVAL;
	if (e->values[item] != CS35L43_INPUT_DSP_TX5)
		return -EINVAL;

	/* No level change over a start or a running speaker stream. */
	ret = cs35l43_put_begin();
	return ret ?: cs35l43_put_end(snd_soc_dapm_put_enum_double(kcontrol, ucontrol));
}

static const struct snd_kcontrol_new dacpcm_mux =
	SOC_DAPM_ENUM_EXT("PCM Source", cs35l43_dacpcm_enum,
			  snd_soc_dapm_get_enum_double, cs35l43_pcm_source_put);

static SOC_VALUE_ENUM_SINGLE_DECL(cs35l43_dacpcm2_enum,
				CS35L43_DACPCM2_INPUT,
				0, CS35L43_INPUT_MASK,
				cs35l43_tx_input_texts,
				cs35l43_tx_input_values);

static const struct snd_kcontrol_new dacpcm2_mux =
	SOC_DAPM_ENUM_EXT("High Rate PCM Source", cs35l43_dacpcm2_enum,
			  snd_soc_dapm_get_enum_double, cs35l43_pcm_source_put);

static const char * const cs35l43_ultrasonic_mode_texts[] = {
	"Disabled", "In Band", "Out of Band"
};
static SOC_ENUM_SINGLE_DECL(cs35l43_ultrasonic_mode_enum, SND_SOC_NOPM, 0,
				cs35l43_ultrasonic_mode_texts);

static int cs35l43_ultrasonic_mode_get(struct snd_kcontrol *kcontrol,
				   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component;
	struct cs35l43_private *cs35l43;

	component = snd_soc_dapm_kcontrol_to_component(kcontrol);
	cs35l43 = snd_soc_component_get_drvdata(component);

	ucontrol->value.integer.value[0] = cs35l43->ultrasonic_mode;

	return 0;
}

static int cs35l43_ultrasonic_mode_put(struct snd_kcontrol *kcontrol,
				       struct snd_ctl_elem_value *ucontrol)
{
	return ucontrol->value.enumerated.item[0] ? -EPERM : 0;
}

static const struct snd_kcontrol_new ultra_mux =
	SOC_DAPM_ENUM_EXT("Ultrasonic Mode", cs35l43_ultrasonic_mode_enum,
			cs35l43_ultrasonic_mode_get, cs35l43_ultrasonic_mode_put);

static int cs35l43_amp_gain_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	int ret;

	if (ucontrol->value.integer.value[0] > cs35l43_profile->gain)
		return -EINVAL;
	ret = cs35l43_put_begin();
	return ret ?: cs35l43_put_end(snd_soc_put_volsw(kcontrol, ucontrol));
}

static int cs35l43_pcm_volume_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol);

static int cs35l43_preload_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	if (ucontrol->value.integer.value[0])
		return -EINVAL;

	return wm_adsp2_preloader_put(kcontrol, ucontrol);
}

static int cs35l43_protection_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol);

static const struct snd_kcontrol_new cs35l43_aud_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker Protection",
		.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_ctl_boolean_mono_info,
		.get = cs35l43_protection_get,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Digital PCM Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_READWRITE,
		.info = snd_soc_info_volsw_sx,
		.get = snd_soc_get_volsw_sx,
		.put = cs35l43_pcm_volume_put,
		.private_value = SOC_SINGLE_VALUE(CS35L43_AMP_CTRL,
						  CS35L43_AMP_VOL_PCM_SHIFT,
						  0x4CF, 0x391, 0, 0),
	},
	SOC_SINGLE_EXT("Amp Gain", CS35L43_AMP_GAIN, CS35L43_AMP_GAIN_PCM_SHIFT,
		       20, 0, snd_soc_get_volsw, cs35l43_amp_gain_put),
	SOC_ENUM("PCM Soft Ramp", pcm_sft_ramp),
	SOC_SINGLE_RANGE("ASPTX1 Slot Position", CS35L43_ASP_FRAME_CONTROL1, 0, 0, 7, 0),
	SOC_SINGLE_RANGE("ASPTX2 Slot Position", CS35L43_ASP_FRAME_CONTROL1, 8, 0, 7, 0),
	SOC_SINGLE_RANGE("ASPTX3 Slot Position", CS35L43_ASP_FRAME_CONTROL1, 16, 0, 7, 0),
	SOC_SINGLE_RANGE("ASPTX4 Slot Position", CS35L43_ASP_FRAME_CONTROL1, 24, 0, 7, 0),
	SOC_SINGLE_EXT("ASPRX1 Slot Position", CS35L43_ASP_FRAME_CONTROL5, 0, 7, 0,
		       snd_soc_get_volsw, cs35l43_slot_put),
	SOC_SINGLE_EXT("ASPRX2 Slot Position", CS35L43_ASP_FRAME_CONTROL5, 8, 7, 0,
		       snd_soc_get_volsw, cs35l43_slot_put),
	SOC_SINGLE_EXT("ASPRX3 Slot Position", CS35L43_ASP_FRAME_CONTROL5, 16, 7, 0,
		       snd_soc_get_volsw, cs35l43_slot_put),
	SOC_SINGLE_EXT("DSP1 Preload Switch", SND_SOC_NOPM, 1, 1, 0,
		       wm_adsp2_preloader_get, cs35l43_preload_put),
};

/*
 * Read the part directly. A failed SPI write can leave the regcache
 * reporting the requested value while the part still holds the old one.
 */
static int cs35l43_read_levels(struct cs35l43_private *cs35l43,
			       unsigned int *gain, int *pcm)
{
	unsigned int v;
	int ret;

	ret = regmap_read_bypassed(cs35l43->regmap, CS35L43_AMP_GAIN, &v);
	if (ret) {
		dev_err(cs35l43->dev, "digital amp gain read failed: %d\n", ret);
		return ret;
	}
	*gain = (v & CS35L43_AMP_GAIN_PCM_MASK) >> CS35L43_AMP_GAIN_PCM_SHIFT;

	ret = regmap_read_bypassed(cs35l43->regmap, CS35L43_AMP_CTRL, &v);
	if (ret) {
		dev_err(cs35l43->dev, "digital PCM volume read failed: %d\n", ret);
		return ret;
	}
	/* 11-bit two's complement, 0 = 0 dB = control 817 */
	*pcm = sign_extend32((v & CS35L43_AMP_VOL_PCM_MASK) >>
			     CS35L43_AMP_VOL_PCM_SHIFT, 10) + CS35L43_PCM_VOL_0DB;

	return 0;
}

/* Lower reset values above the ceiling before anything can power up */
int cs35l43_apply_cap(struct cs35l43_private *cs35l43)
{
	unsigned int gain;
	int pcm, ret;

	ret = cs35l43_read_levels(cs35l43, &gain, &pcm);
	if (ret)
		return ret;

	if (gain > cs35l43_profile->gain) {
		ret = regmap_write_bits(cs35l43->regmap, CS35L43_AMP_GAIN,
					CS35L43_AMP_GAIN_PCM_MASK,
					cs35l43_profile->gain <<
					CS35L43_AMP_GAIN_PCM_SHIFT);
		if (ret)
			return ret;
	}
	if (pcm > (int)cs35l43_profile->pcm) {
		ret = regmap_write_bits(cs35l43->regmap, CS35L43_AMP_CTRL,
					CS35L43_AMP_VOL_PCM_MASK,
					((cs35l43_profile->pcm - CS35L43_PCM_VOL_0DB) <<
					 CS35L43_AMP_VOL_PCM_SHIFT) &
					CS35L43_AMP_VOL_PCM_MASK);
		if (ret)
			return ret;
	}

	dev_dbg(cs35l43->dev, "ceiling: Amp Gain %u (was %u), Digital PCM Volume %u (was %d), DSP only\n",
		 min(gain, cs35l43_profile->gain), gain,
		 min_t(int, pcm, cs35l43_profile->pcm), pcm);

	return 0;
}

/* The amplifier may power up only on DSP TX5 and within the ceiling */
static bool cs35l43_within_cap(struct cs35l43_private *cs35l43, unsigned int index)
{
	unsigned int gain, src;
	int pcm;

	if (cs35l43_read_levels(cs35l43, &gain, &pcm))
		return false;
	if (regmap_read_bypassed(cs35l43->regmap, CS35L43_DACPCM1_INPUT, &src)) {
		dev_err(cs35l43->dev, "digital PCM source read failed\n");
		return false;
	}

	src &= CS35L43_INPUT_MASK;
	if (gain > cs35l43_profile->gain || pcm > (int)cs35l43_profile->pcm ||
	    src != CS35L43_INPUT_DSP_TX5) {
		dev_err(cs35l43->dev,
			"digital route[%u] gain=%u max=%u pcm=%d max=%d source=%#x expected=%#x\n",
			index, gain, cs35l43_profile->gain, pcm, (int)cs35l43_profile->pcm,
			src, CS35L43_INPUT_DSP_TX5);
		return false;
	}

	return true;
}

static int cs35l43_dsp_preload_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event);
static int cs35l43_dsp_audio_ev(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event);
static int cs35l43_main_amp_event(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event);

/*
 * cs35l43_prot_init admits only the stereo pair. Serialize both sides,
 * including DAPM, workers, faults and teardown. Never acquire the PCM
 * stream lock, DAPM locks or synchronously drain work under this mutex.
 */
DEFINE_MUTEX(cs35l43_pair_lock);
/* Order: cs35l43_pair_lock -> IRQ sampling -> codec map. Never nest in reverse.
 * Neither timer nor reset worker takes any of these locks.
 */
static DEFINE_MUTEX(cs35l43_irq_lock);

static atomic_t cs35l43_irq_error = ATOMIC_INIT(0);
static bool cs35l43_watch_unlock;

static void cs35l43_irq_trip(int err)
{
	atomic_cmpxchg(&cs35l43_irq_error, 0, err);
	cs35l43_cutoff_trip("codec fault");
}

static struct cs35l43_private *cs35l43_amps[2];
static int cs35l43_pair_stop(struct cs35l43_private *amp, int fault);

/* The shared ONESHOT line may be masked while a thread runs. */
static int cs35l43_irq_ready(void)
{
	struct irq_data *data;
	int irq;

	lockdep_assert_held(&cs35l43_pair_lock);
	if (!cs35l43_amps[0] || !cs35l43_amps[1])
		return -ENODEV;
	irq = cs35l43_amps[0]->irq;
	if (irq <= 0 || irq != cs35l43_amps[1]->irq)
		return -ENXIO;
	data = irq_get_irq_data(irq);
	if (!data || !irqd_is_started(data) || irqd_irq_disabled(data))
		return -ESHUTDOWN;
	return atomic_read(&cs35l43_irq_error);
}

/* TDM0, BCLK = 48 kHz x 4 slots x 32 bits. */
#define CS35L43_TDM0_REF	0x00000510
#define CS35L43_TDM0_MON	0x00021012

static bool prot_stream_active(void)
{
	return READ_ONCE(cs35l43_pair.active);
}

static int cs35l43_play_permitted(void);
static int cs35l43_reset_ready(void);

static bool prot_sleeping(void)
{
	int i;

	lockdep_assert_held(&cs35l43_pair_lock);
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++)
		if (cs35l43_amps[i] && cs35l43_amps[i]->protection->sleep_prepared)
			return true;
	return false;
}

static int prot_preloaded(struct cs35l43_protection *p)
{
	if (!p->ready || !p->initialized || !p->dsp.booted || !p->dsp.running)
		return -ESHUTDOWN;
	return p->error;
}

/* Trace only the fixed media controls. Never print calibration data. */
static int prot_route_check(struct cs35l43_private *amp, u32 reg, u32 mask, u32 expected)
{
	struct cs35l43_protection *p = amp->protection;
	u32 v;
	int ret;

	ret = regmap_read_bypassed(amp->regmap, reg, &v);
	if (!ret && (v & mask) == expected)
		return 0;
	if (!p->route_reg) {
		p->route_reg = reg;
		p->route_mask = mask;
		p->route_expected = expected;
		p->route_actual = ret ? 0 : v & mask;
		p->route_rc = ret;
	}

	return ret ?: -EIO;
}

/*
 * Keep the original read order. The first active check follows delta
 * verification and cs35l43_prot_live(). Subsequent checks include the pair
 * validation and the stream guard. Do not retry a transient or print before
 * PAUSE.
 */
static int prot_window_read(struct cs35l43_protection *p, struct prot_window *w)
{
	__be32 raw[3];

	/* One uncached transfer, not a firmware latch. No intervening XM. */
	w->begin = ktime_get_boottime_ns();
	w->rc = regmap_raw_read(p->dsp.regmap, 0x02801058, raw, sizeof(raw));
	w->end = ktime_get_boottime_ns();
	if (w->rc)
		return w->rc;

	w->clock = be32_to_cpu(raw[0]);
	w->state = be32_to_cpu(raw[1]);
	w->last = be32_to_cpu(raw[2]);
	if ((w->clock | w->state | w->last) & 0xff000000)
		w->rc = -EIO;
	return w->rc;
}

/*
 * PLAY's first answer: WAITING (1) before GLOBAL; on a warm side RUNNING
 * (2) as well (stock GOS accepts 1/2/6/7 here; RAMPDOWN and AUX are never
 * accepted). Never back from RUNNING to WAITING.
 */
static bool prot_play_state(struct cs35l43_protection *p, u32 state, bool running)
{
	if (state == CS35L43_AUDIO_STATE_RUNNING)
		return p->warm;
	return state == CS35L43_AUDIO_STATE_WAITING && !running;
}

/* The firmware's LAST_CMD: the mailbox command's low byte. */
#define PROT_LAST_PLAY	(CS35L43_MBOX_CMD_AUDIO_PLAY & 0xff)
#define PROT_LAST_PAUSE	(CS35L43_MBOX_CMD_AUDIO_PAUSE & 0xff)

static int prot_before_play(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	struct cs35l43_play_status *t = &p->status;

	t->begin = ktime_get_boottime_ns();
	t->rc = regmap_read_bypassed(amp->regmap, CS35L43_REFCLK_INPUT, &t->ref);
	if (!t->rc && t->ref != CS35L43_TDM0_REF)
		t->rc = -EIO;
	if (t->rc)
		return t->rc;
	t->rc = cs35l43_prot_expect(amp->regmap, CS35L43_FS_MON_0, U32_MAX, CS35L43_TDM0_MON) ?:
		regmap_read_bypassed(amp->regmap, CS35L43_IRQ1_STS_2, &t->sts) ?:
		regmap_read(p->dsp.regmap, 0x02801030, &t->before) ?:
		prot_window_read(p, &t->pre);
	if (t->before & 0xff000000)
		t->rc = t->rc ?: -EIO;
	/*
	 * READY before every PLAY: after the preload no command yet (X2 cold
	 * 0/0), on a rested side the verified PAUSE.
	 */
	p->warm = READ_ONCE(p->rested);
	if (!t->rc && (t->pre.state != CS35L43_AUDIO_STATE_READY ||
		       t->pre.last != (p->warm ? PROT_LAST_PAUSE : 0)))
		t->rc = -EPROTO;
	/* A rested side has played, so its delta is applied: never warm without. */
	if (!t->rc && p->warm && !p->applied)
		t->rc = -EPROTO;
	return t->rc;
}

static int prot_audio_sample(struct cs35l43_protection *p)
{
	u32 state;
	int ret;

	ret = regmap_read_bypassed(p->dsp.regmap, 0x280105c, &state);
	if (ret) {
		p->active_rc = ret;
		return ret;
	}
	if (p->active_count < ARRAY_SIZE(p->active_state))
		p->active_state[p->active_count] = state;
	p->active_count++;
	p->active_last = state;
	return state == 2 ? 0 : -EIO;
}

static int prot_active(struct cs35l43_protection *p)
{
	int ret;

	ret = prot_preloaded(p);
	if (!ret && !p->applied)
		ret = -EIO;
	if (!ret)
		ret = cs35l43_prot_live(p);
	if (!ret)
		ret = prot_audio_sample(p);
	return cs35l43_prot_error(p, ret);
}

static int prot_route(struct cs35l43_private *amp)
{
	static const u32 inputs[] = { 8, 8, 0x29, 0x19, 0x18, 0x28 };
	unsigned int index = amp->protection->route_count++;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(inputs); i++) {
		ret = prot_route_check(amp, CS35L43_DSP1RX1_INPUT + 4 * i,
				       CS35L43_INPUT_MASK, inputs[i]);
		if (ret)
			return ret;
	}
	if (!cs35l43_within_cap(amp, index))
		return -EIO;

	return prot_route_check(amp, CS35L43_DACPCM1_INPUT, CS35L43_INPUT_MASK,
				CS35L43_INPUT_DSP_TX5) ?:
	       prot_route_check(amp, CS35L43_BLOCK_ENABLES, 0x3700, 0x3700) ?:
	       prot_route_check(amp, CS35L43_ASP_ENABLES1, CS35L43_ASP_RX1_EN_MASK,
				CS35L43_ASP_RX1_EN_MASK);
}

/*
 * PAUSE outside the paired stop: after the caller's 2 ms, reads 400-500 us
 * apart while RAMPDOWN, each begun and ended before 5 ms after the sent
 * command (as cs35l43_transition_pause(); at the deadline is late). READY ends
 * the poll. Stock samples once and accepts 0/2/6; here only a READY read
 * in time lets the FE drop BCLK. The reads stay recorded on any failure.
 */
#define PROT_PAUSE_NS	(5 * NSEC_PER_MSEC)

static int prot_pause_poll(struct cs35l43_protection *p, u32 *state)
{
	u64 end = p->pause_sent + PROT_PAUSE_NS;
	struct prot_pause_read *r;
	u64 begin;

	for (p->pause_count = 0; p->pause_count < ARRAY_SIZE(p->pause_reads);) {
		if (p->pause_count)
			usleep_range(400, 500);
		r = &p->pause_reads[p->pause_count++];
		*r = (struct prot_pause_read) { .wake = ktime_get_boottime_ns() };
		begin = ktime_get_boottime_ns();
		if (begin >= end)
			return -ETIMEDOUT;
		r->begin = begin;
		r->rc = regmap_read(p->dsp.regmap, 0x280105c, &r->state);
		r->at = ktime_get_boottime_ns();
		if (r->rc)
			return r->rc;
		if (r->at >= end)
			return -ETIMEDOUT;
		*state = r->state;
		if (r->state != CS35L43_AUDIO_STATE_RAMPDOWN)
			return 0;
	}
	return -ETIMEDOUT;
}

static int prot_play_error(struct cs35l43_private *amp, const char *phase, int ret)
{
	amp->protection->status.result = ret;
	dev_err(amp->dev, "protection PLAY %s failed: %d\n", phase, ret);
	return cs35l43_prot_error(amp->protection, ret);
}

static int prot_prepare_play(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	int ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	memset(&p->status, 0, sizeof(p->status));
	/*
	 * Until this side's final route check, sent distinguishes a skipped
	 * command from an incomplete PLAY. Record actual errors at their source.
	 */
	p->status.result = -ECANCELED;
	ret = prot_preloaded(p) ?: prot_route(amp) ?:
	      cs35l43_prot_expect(p->dsp.regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ?:
	      cs35l43_prot_expect(p->dsp.regmap, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0);
	if (ret)
		return prot_play_error(amp, "precondition", ret);
	ret = prot_before_play(amp);
	return ret ? prot_play_error(amp, "pre-PLAY snapshot", ret) : 0;
}

static int prot_send_play(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	int ret;

	if (atomic64_read(&cs35l43_generation) != p->epoch)
		return -ECANCELED;
	ret = cs35l43_irq_ready();
	if (ret)
		return ret;
	p->status.play = ktime_get_boottime_ns();
	if (atomic64_read(&cs35l43_generation) != p->epoch)
		return -ECANCELED;
	/* Even a failed write may have reached the device. */
	p->play_attempted = true;
	p->pause_attempted = false;
	p->playing = true;
	WRITE_ONCE(p->rested, false);
	ret = regmap_write(p->dsp.regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
			   CS35L43_MBOX_CMD_AUDIO_PLAY);
	p->status.sent = ktime_get_boottime_ns();
	return ret ? prot_play_error(amp, "mailbox", ret) : 0;
}

static int prot_play_reply(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	struct prot_window *m = &p->status.mailbox;
	int ret;

	ret = prot_window_read(p, m);
	if (ret)
		return prot_play_error(amp, "audio state", ret);
	p->play_state = m->state;
	p->play_sampled = true;
	if (m->last != PROT_LAST_PLAY)
		return prot_play_error(amp, "audio state", -EPROTO);
	if (!prot_play_state(p, m->state, false)) {
		dev_err(amp->dev, "protection unexpected audio state %u\n", m->state);
		return prot_play_error(amp, "audio state", -EIO);
	}
	ret = cs35l43_prot_live(p);
	return ret ? prot_play_error(amp, "DSP status", ret) : 0;
}

static int prot_apply_play(struct cs35l43_private *amp)
{
	struct cs35l43_protection *p = amp->protection;
	struct regmap *map = p->dsp.regmap;
	struct cs35l43_play_status *t = &p->status;
	const char *phase;
	int ret;

	/* A single fixed media profile per side, reset on each preload. */
	if (!p->applied) {
		/*
		 * Never span the unrelated words between EN and CLOCK_OK. The
		 * read must succeed and fit 24 bits; its value is not judged.
		 */
		phase = "pre-delta enable";
		t->enable_begin = ktime_get_boottime_ns();
		t->rc = regmap_read(map, 0x02801030, &t->after);
		t->enable_end = ktime_get_boottime_ns();
		if (t->after & 0xff000000)
			t->rc = t->rc ?: -EIO;
		ret = t->rc;
		if (ret)
			goto fail;
		/* One status read before the delta, without polling; only its success counts. */
		phase = "pre-delta STS2";
		t->pll_begin = ktime_get_boottime_ns();
		t->rc = regmap_read_bypassed(amp->regmap, CS35L43_IRQ1_STS_2, &t->pll_sts);
		t->pll_end = ktime_get_boottime_ns();
		ret = t->rc;
		if (ret)
			goto fail;
		if (atomic64_read(&cs35l43_generation) != p->epoch)
			return -ECANCELED;
		phase = "media delta";
		t->delta = ktime_get_boottime_ns();
		ret = cs35l43_prot_coeff(&p->dsp, p->delta, true, PROT_WRITE);
		if (!ret)
			ret = cs35l43_prot_coeff(&p->dsp, p->delta, true, PROT_VERIFY);
		if (ret)
			goto fail;
		t->verified = ktime_get_boottime_ns();
		if (atomic64_read(&cs35l43_generation) != p->epoch)
			return -ECANCELED;
		p->applied = true;
	}
	phase = "post-delta waiting";
	ret = cs35l43_prot_live(p) ?: prot_window_read(p, &t->active);
	if (!ret && (t->active.last != PROT_LAST_PLAY ||
		     !prot_play_state(p, t->active.state,
				      t->mailbox.state == CS35L43_AUDIO_STATE_RUNNING)))
		ret = -EPROTO;
	if (ret)
		goto fail;
	phase = "route";
	ret = prot_route(amp);
	if (ret)
		goto fail;
	return 0;

fail:
	return prot_play_error(amp, phase, ret);
}

static int prot_command_run(struct cs35l43_private *amp, bool play)
{
	struct cs35l43_protection *p = amp->protection;
	const char *phase = "mailbox";
	u32 state;
	int ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	if (play) {
		ret = prot_prepare_play(amp) ?: cs35l43_reset_ready() ?:
		      cs35l43_play_permitted() ?: prot_send_play(amp);
		if (ret)
			return ret;
		usleep_range(2000, 2200);
		return prot_play_reply(amp) ?: prot_apply_play(amp);
	}
	if (!p->playing || !p->initialized)
		return 0;
	p->pause_count = 0;
	ret = regmap_write(p->dsp.regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
			   CS35L43_MBOX_CMD_AUDIO_PAUSE);
	if (ret)
		goto fail;
	p->pause_sent = ktime_get_boottime_ns();
	usleep_range(2000, 2200);
	phase = "audio state";
	ret = prot_pause_poll(p, &state);
	if (ret)
		goto fail;
	if (state != CS35L43_AUDIO_STATE_READY && state != CS35L43_AUDIO_STATE_RAMPDOWN) {
		dev_err(amp->dev, "protection unexpected audio state %u\n", state);
		ret = -EIO;
		goto fail;
	}
	phase = "DSP status";
	ret = cs35l43_prot_live(p);
	if (!ret && state != CS35L43_AUDIO_STATE_READY)
		ret = -EAGAIN;
	if (!ret) {
		p->playing = false;
		return 0;
	}
fail:
	dev_err(amp->dev, "protection PAUSE %s failed: %d\n", phase, ret);
	return cs35l43_prot_error(p, ret);
}

/* Each PLAY records only its own reads and its own result. */
static int prot_command(struct cs35l43_private *amp, bool play)
{
	struct cs35l43_play_status *t = &amp->protection->status;
	int ret;

	ret = prot_command_run(amp, play);
	if (play)
		t->result = ret;
	return ret;
}

/*
 * The three IRQ words are consecutive, big endian and W1C. Reading the
 * middle word does not acknowledge it or replace the separate PLL check.
 * IRQ handling can race this transfer: deadline_check also checks the latch.
 */
static int prot_eint(struct cs35l43_private *amp, u64 end)
{
	__be32 raw[3];
	int ret;

	if (!end || !cs35l43_pair.starting || !cs35l43_pair.was_warm)
		return cs35l43_prot_expect(amp->regmap, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
		       (end ? cs35l43_deadline_check(end) : 0) ?:
		       cs35l43_prot_expect(amp->regmap, CS35L43_IRQ1_EINT_3, 0x400c1, 0);

	ret = regmap_raw_read(amp->protection->dsp.regmap, CS35L43_IRQ1_EINT_1,
			      raw, sizeof(raw));
	if (ret)
		return ret;
	if ((be32_to_cpu(raw[0]) & GENMASK(29, 18)) || (be32_to_cpu(raw[2]) & 0x400c1))
		return -EIO;
	return 0;
}

/* GLOBAL is allowed only inside the paired stream start. */
static int prot_blocks(struct cs35l43_private *amp, bool enabled, u64 end)
{
	return cs35l43_prot_peak_check(amp) ?:
	       (end ? cs35l43_deadline_check(end) : 0) ?:
	       cs35l43_prot_expect(amp->regmap, CS35L43_REFCLK_INPUT, U32_MAX, CS35L43_TDM0_REF) ?:
	       (end ? cs35l43_deadline_check(end) : 0) ?:
	       prot_eint(amp, end) ?:
	       (end ? cs35l43_deadline_check(end) : 0) ?:
	       cs35l43_prot_expect(amp->regmap, CS35L43_GLOBAL_ENABLES,
				    U32_MAX, amp->amp_powered) ?:
	       (end ? cs35l43_deadline_check(end) : 0) ?:
	       cs35l43_prot_expect(amp->regmap, CS35L43_BLOCK_ENABLES,
				    U32_MAX, CS35L43_MONITORS | enabled);
}

static int prot_levels(struct cs35l43_private *amp)
{
	return prot_blocks(amp, false, 0);
}

static int prot_power(struct cs35l43_private *amp)
{
	if (amp->amp_powered)
		return cs35l43_prot_expect(amp->regmap, CS35L43_IRQ1_STS_2, 0x107, 7) ?:
		       prot_levels(amp);
	return prot_levels(amp);
}

static int cs35l43_protection_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs35l43_private *amp = snd_soc_component_get_drvdata(component);
	struct cs35l43_protection *p = amp->protection;

	guard(mutex)(&cs35l43_pair_lock);
	/* The stream guard owns a running stream; never stop it from here. */
	if (prot_sleeping() || prot_stream_active())
		return -EBUSY;
	if (amp != cs35l43_amps[0] && amp != cs35l43_amps[1])
		return -ENODEV;
	if (atomic_read(&cs35l43_irq_error) || cs35l43_cutoff_latched())
		return -EIO;
	if (prot_preloaded(p) || cs35l43_prot_peak_check(amp) || p->playing != amp->amp_powered ||
	    cs35l43_prot_expect(amp->regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, amp->amp_powered) ||
	    cs35l43_prot_expect(amp->regmap, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0) ||
	    (p->playing && (prot_active(p) || prot_power(amp) || prot_route(amp)))) {
		/* Inhibit immediately. Only the fault workers may shut down here. */
		cs35l43_irq_trip(-EIO);
		queue_work(amp->err_wq, &amp->err_work);
		return -EIO;
	}

	ucontrol->value.integer.value[0] = 1;
	return 0;
}

static void cs35l43_inhibit(struct cs35l43_private *amp)
{
	guard(mutex)(&cs35l43_pair_lock);
	cs35l43_pair_stop(amp, -EIO);
}

static void cs35l43_error_work(struct work_struct *wk)
{
	cs35l43_inhibit(container_of(wk, struct cs35l43_private, err_work));
}

/* Probe owns the firmware. The FE clock interlock owns PLAY and PAUSE. */
static int cs35l43_dsp_preload_ev(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	return 0;
}

static int cs35l43_dsp_audio_ev(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	return 0;
}

/*
 * A setup error ends this diagnostic. Only a pristine pair that never
 * attempted PLAY can provide the additional offline recovery evidence.
 * Preserve the first error even if the shutdown verification fails.
 */
static int cs35l43_tdm_stop(struct cs35l43_private *amp, int fault)
{
	struct cs35l43_protection *p;
	struct regmap *map;
	int i, ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	if (amp != cs35l43_amps[0] && amp != cs35l43_amps[1])
		return cs35l43_pair_off(amp, fault);

	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		if (!cs35l43_amps[i])
			return cs35l43_pair_off(amp, fault);
		p = cs35l43_amps[i]->protection;
		if (prot_preloaded(p) || p->play_attempted || p->playing || p->applied)
			return cs35l43_pair_off(amp, fault);
	}

	/* Latch first, then request the actual return code of pair shutdown. */
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++)
		cs35l43_prot_error(cs35l43_amps[i]->protection, fault);
	ret = cs35l43_pair_off(amp, 0);
	if (ret)
		return fault;

	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		map = cs35l43_amps[i]->regmap;
		ret = cs35l43_prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ?:
		      cs35l43_prot_expect(map, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0) ?:
		      cs35l43_prot_expect(map, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
		      cs35l43_prot_expect(map, CS35L43_IRQ1_EINT_3, 0x400c1, 0);
		if (ret) {
			dev_err(cs35l43_amps[i]->dev, "digital setup off check failed: %d\n", ret);
			return fault;
		}
	}
	dev_dbg(amp->dev, "digital setup stopped no_play=1 both_off=1 latches_clear=1\n");
	return fault;
}

static int cs35l43_tdm_fail(struct cs35l43_private *amp, const char *phase, const char *op,
			    u32 reg, u32 mask, u32 expected, int ret)
{
	dev_err(amp->dev,
		"digital setup phase=%s op=%s reg=%08x mask=%08x expected=%08x actual=unknown rc=%d\n",
		phase, op, reg, mask, expected, ret);
	return cs35l43_tdm_stop(amp, ret);
}

static int cs35l43_tdm_expect(struct cs35l43_private *amp, const char *phase,
			      u32 reg, u32 mask, u32 expected)
{
	u32 v;
	int ret = regmap_read_bypassed(amp->regmap, reg, &v);

	if (ret)
		return cs35l43_tdm_fail(amp, phase, "read", reg, mask, expected, ret);
	if ((v & mask) == expected)
		return 0;

	dev_err(amp->dev,
		"digital setup phase=%s op=mismatch reg=%08x mask=%08x expected=%08x actual=%08x rc=%d\n",
		phase, reg, mask, expected, v & mask, -EIO);
	return cs35l43_tdm_stop(amp, -EIO);
}

int cs35l43_tdm_update(struct cs35l43_private *amp, const char *phase,
			      u32 reg, u32 mask, u32 value)
{
	int ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	if (prot_sleeping())
		return -EBUSY;
	ret = prot_preloaded(amp->protection);
	if (ret)
		return ret;
	ret = regmap_update_bits(amp->regmap, reg, mask, value);
	if (ret)
		return cs35l43_tdm_fail(amp, phase, "update", reg, mask, value & mask, ret);
	return 0;
}

/* AoC supplies both clocks. Reject unexpected providers or forced pins. */
static int cs35l43_tdm_clocks(struct cs35l43_private *amp, const char *phase,
			      u32 mask, u32 expected)
{
	mask |= CS35L43_ASP_BCLK_MSTR_MASK | CS35L43_ASP_FSYNC_MSTR_MASK |
		CS35L43_ASP_BCLK_FRC_MASK | CS35L43_ASP_FSYNC_FRC_MASK;

	return cs35l43_tdm_expect(amp, phase, CS35L43_ASP_CONTROL2, mask, expected) ?:
	       cs35l43_tdm_expect(amp, phase, CS35L43_ASP_CONTROL1, CS35L43_ASP_BCLK_FREQ_MASK,
				  0x28);
}

/* Start from the live register. A cached RMW could restore stale FORCE. */
static int cs35l43_ref_step(struct cs35l43_private *amp, u32 *ref, u32 mask, u32 bits)
{
	u32 next = (*ref & ~mask) | (bits & mask);
	int ret;

	if (next == *ref)
		return 0;

	ret = regmap_write(amp->regmap, CS35L43_REFCLK_INPUT, next);
	if (ret)
		return cs35l43_tdm_fail(amp, "sysclk", "write", CS35L43_REFCLK_INPUT,
					U32_MAX, next, ret);
	ret = cs35l43_tdm_expect(amp, "sysclk", CS35L43_REFCLK_INPUT, U32_MAX, next);
	if (!ret)
		*ref = next;
	return ret;
}

static int cs35l43_pll_config(struct cs35l43_private *amp, u32 cfg, u32 monitor)
{
	struct regmap *map = amp->regmap;
	u32 frequency = cfg << CS35L43_PLL_REFCLK_FREQ_SHIFT;
	u32 enable = CS35L43_PLL_REFCLK_EN_MASK;
	u32 loop = CS35L43_PLL_OPEN_LOOP_MASK;
	u32 reserved = ~(CS35L43_PLL_REFCLK_FREQ_MASK | CS35L43_PLL_REFCLK_SEL_MASK | enable);
	u32 ref;
	int ret;

	ret = regmap_read_bypassed(map, CS35L43_REFCLK_INPUT, &ref);
	if (ret)
		return cs35l43_tdm_fail(amp, "sysclk", "read", CS35L43_REFCLK_INPUT,
					 reserved, 0, ret);
	if (ref & reserved) {
		dev_err(amp->dev,
			"digital setup phase=sysclk op=mismatch reg=%08x mask=%08x expected=00000000 actual=%08x rc=%d\n",
			CS35L43_REFCLK_INPUT, reserved, ref & reserved, -EIO);
		return cs35l43_tdm_stop(amp, -EIO);
	}

	/* Repeated hw_params must still verify both live values. */
	if (amp->extclk_cfg != cfg) {
		ret = cs35l43_ref_step(amp, &ref, loop, loop) ?:
		      cs35l43_ref_step(amp, &ref, CS35L43_PLL_REFCLK_FREQ_MASK, frequency) ?:
		      cs35l43_ref_step(amp, &ref, enable, 0) ?:
		      cs35l43_ref_step(amp, &ref, CS35L43_PLL_REFCLK_SEL_MASK, 0) ?:
		      cs35l43_ref_step(amp, &ref, loop, 0) ?:
		      cs35l43_ref_step(amp, &ref, enable, enable);
		if (ret)
			return ret;
		ret = regmap_write(map, CS35L43_FS_MON_0, monitor);
		if (ret)
			return cs35l43_tdm_fail(amp, "sysclk", "write", CS35L43_FS_MON_0,
						U32_MAX, monitor, ret);
	}

	return cs35l43_tdm_expect(amp, "sysclk", CS35L43_REFCLK_INPUT, U32_MAX,
				  frequency | enable) ?:
	       cs35l43_tdm_expect(amp, "sysclk", CS35L43_FS_MON_0, U32_MAX, monitor);
}

static void cs35l43_mbox_work(struct work_struct *wk)
{
	struct cs35l43_private *cs35l43;

	cs35l43 = container_of(wk, struct cs35l43_private, mbox_work);

	cs35l43_inhibit(cs35l43);
}

static const struct reg_sequence cs35l43_pup_patch[] = {
	{0x00000040, 0x00000055},
	{0x00000040, 0x000000AA},
	{0x00002084, 0x000F1AA0},
	{0x00000040, 0x000000CC},
	{0x00000040, 0x00000033},
};

static const struct reg_sequence cs35l43_pdn_patch[] = {
	{0x00000040, 0x00000055},
	{0x00000040, 0x000000AA},
	{0x00002084, 0x000F1AA3},
	{0x00000040, 0x000000CC},
	{0x00000040, 0x00000033},
};

/*
 * Regmap calls writeable_reg from _regmap_write for each element
 * (can_multi_write=false). Check again under the map lock. Only the
 * issuing task can use this guard; never suppress PDN or key relock.
 */
static struct task_struct *cs35l43_writer;
static u64 cs35l43_write_end;

bool cs35l43_writeable_reg(struct device *dev, unsigned int reg)
{
	if (READ_ONCE(cs35l43_writer) != current)
		return true;
	return !cs35l43_deadline_check(cs35l43_write_end);
}

static int cs35l43_patch(struct cs35l43_private *a, bool up, u64 end)
{
	struct regmap *map = a->regmap;
	int ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	if (up) {
		ret = cs35l43_deadline_check(end);
		if (ret)
			return ret;
		cs35l43_write_end = end;
		WRITE_ONCE(cs35l43_writer, current);
	}
	ret = regmap_multi_reg_write_bypassed(map, up ? cs35l43_pup_patch : cs35l43_pdn_patch,
					     up ? ARRAY_SIZE(cs35l43_pup_patch) :
						  ARRAY_SIZE(cs35l43_pdn_patch));
	if (up)
		WRITE_ONCE(cs35l43_writer, NULL);
	if (ret) {
		/* Even a failed key transfer may have reached silicon. */
		regmap_write(map, 0x40, 0xcc);
		regmap_write(map, 0x40, 0x33);
	}
	return ret;
}

static int cs35l43_verify_off(struct regmap *map)
{
	int ret, err;

	ret = cs35l43_prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0);
	err = cs35l43_prot_expect(map, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0);
	return ret ?: err;
}

static int cs35l43_end_watch(void);

int cs35l43_pair_off(struct cs35l43_private *amp, int fault)
{
	struct cs35l43_private *side[2] = { amp };
	struct cs35l43_protection *p;
	bool pdn = false, pdn_side[2] = {};
	unsigned int eint;
	int n, i, ret = 0, err;

	lockdep_assert_held(&cs35l43_pair_lock);
	if (amp == cs35l43_amps[0])
		side[1] = cs35l43_amps[1];
	else if (amp == cs35l43_amps[1])
		side[1] = cs35l43_amps[0];
	n = side[1] ? 2 : 1;
	for (i = 0; i < n; i++) {
		p = side[i]->protection;
		ret = ret ?: p->off_error;
		if (fault)
			cs35l43_prot_error(p, fault);
		err = cs35l43_prot_expect(side[i]->regmap, CS35L43_BLOCK_ENABLES,
					    CS35L43_AMP_EN_MASK, 0);
		if (err) {
			ret = ret ?: err;
			regmap_write_bits(side[i]->regmap, CS35L43_BLOCK_ENABLES,
					  CS35L43_AMP_EN_MASK, 0);
		}
	}
	err = cs35l43_end_watch();
	ret = ret ?: err;
	for (i = 0; i < n; i++) {
		if (!side[i]->protection->pup_pending)
			continue;
		pdn = pdn_side[i] = true;
		err = cs35l43_patch(side[i], false, 0);
		ret = ret ?: err;
		/* Graphene cs35l43.c:1645: clear PDN_DONE, then expect it set. */
		err = regmap_write(side[i]->regmap, CS35L43_IRQ1_EINT_1,
				   CS35L43_MSM_PDN_DONE_EINT1_MASK);
		ret = ret ?: err;
	}
	if (pdn)
		usleep_range(1000, 1100);
	/* A lost clear would let a stale bit pass below; GLOBAL goes off anyway. */
	for (i = 0; i < n; i++) {
		if (!pdn_side[i])
			continue;
		err = regmap_read_bypassed(side[i]->regmap, CS35L43_IRQ1_EINT_1, &eint);
		if (!err && (eint & CS35L43_MSM_PDN_DONE_EINT1_MASK)) {
			dev_err(side[i]->dev, "power-down: PDN_DONE set before GLOBAL clear\n");
			err = -EIO;
		}
		ret = ret ?: err;
	}
	for (i = 0; i < n; i++) {
		if (!pdn_side[i]) {
			err = cs35l43_prot_expect(side[i]->regmap, CS35L43_GLOBAL_ENABLES,
						    U32_MAX, 0);
			if (!err)
				continue;
			ret = ret ?: err;
		}
		err = regmap_write(side[i]->regmap, CS35L43_GLOBAL_ENABLES, 0);
		ret = ret ?: err;
	}
	if (pdn)
		usleep_range(1000, 1100);
	for (i = 0; i < n; i++) {
		err = cs35l43_verify_off(side[i]->regmap);
		ret = ret ?: err;
		if (!pdn_side[i])
			continue;
		/* No AMP_CTRL retry: a missing PDN_DONE is an unverified shutdown. */
		err = regmap_read_bypassed(side[i]->regmap, CS35L43_IRQ1_EINT_1, &eint);
		if (!err && !(eint & CS35L43_MSM_PDN_DONE_EINT1_MASK)) {
			dev_err(side[i]->dev, "power-down incomplete: PDN_DONE clear\n");
			err = -EIO;
		}
		ret = ret ?: err;
	}
	for (i = 0; i < n; i++) {
		p = side[i]->protection;
		if (!p->pause_attempted && p->playing) {
			p->pause_attempted = true;
			err = prot_command(side[i], false);
			ret = ret ?: err;
		}
		if (p->playing)
			ret = ret ?: fault ?: -EIO;
	}
	for (i = 0; i < n; i++) {
		err = cs35l43_verify_off(side[i]->regmap);
		ret = ret ?: err;
	}
	for (i = 0; i < n; i++) {
		p = side[i]->protection;
		/* A stop for a fault never leaves a side rested for a warm PLAY. */
		if (fault || ret)
			WRITE_ONCE(p->rested, false);
		if (ret) {
			p->off_error = ret;
			cs35l43_prot_error(p, ret);
		} else {
			side[i]->amp_powered = false;
			p->pup_pending = false;
		}
	}
	if (ret) {
		dev_err(amp->dev, "stereo shutdown unverified: %d\n", ret);
		cs35l43_cutoff_trip("unverified shutdown");
	}
	return fault ?: ret;
}

static int cs35l43_tdm_check(struct cs35l43_private *amp, unsigned int side)
{
	/* DSP_A, normal polarity, 48 kHz, S32_LE. ASPRX1 feeds both DSP inputs. */
	const char *phase = "pair_preplay";
	u32 format = CS35L43_ASP_RX_WIDTH_MASK | CS35L43_ASP_FMT_MASK |
		     CS35L43_ASP_BCLK_INV_MASK | CS35L43_ASP_FSYNC_INV_MASK;

	return cs35l43_tdm_clocks(amp, phase, format, 32U << CS35L43_ASP_RX_WIDTH_SHIFT) ?:
	       cs35l43_tdm_expect(amp, phase, CS35L43_REFCLK_INPUT, U32_MAX, CS35L43_TDM0_REF) ?:
	       cs35l43_tdm_expect(amp, phase, CS35L43_FS_MON_0, U32_MAX, CS35L43_TDM0_MON) ?:
	       cs35l43_tdm_expect(amp, phase, CS35L43_GLOBAL_SAMPLE_RATE,
				  CS35L43_GLOBAL_FS_MASK, 3) ?:
	       cs35l43_tdm_expect(amp, phase, CS35L43_ASP_DATA_CONTROL5,
				  CS35L43_ASP_RX_WL_MASK, 32) ?:
	       cs35l43_tdm_expect(amp, phase, CS35L43_ASP_FRAME_CONTROL5, GENMASK(5, 0), side);
}

/*
 * The start deadline: from the guard's arm before PUP up to the first
 * renewal after the confirmed amplifier pair. With the first pair before
 * the arm it covers seven pairs, the route reads and the writes. Scheduling
 * under load comes on top: not a hardware latency guarantee.
 */
#define CS35L43_START_NS	(30 * NSEC_PER_MSEC)

static int cs35l43_reset_guard(u64 gen, u64 deadline);

#define CS35L43_OBS_STS	BIT(0)
#define CS35L43_OBS_EN	BIT(1)
#define CS35L43_OBS_WINDOW	BIT(2)

struct cs35l43_observation {
	struct prot_window window;
	const char *phase;
	u32 sts, en;
	/* Taken around the sample; @valid: the reads that succeeded. */
	u64 begin, end;
	int rc;
	u8 valid;
};

/*
 * One read of a PAUSE poll: @wake after the sleep before it, @begin and @end
 * around the transfer. Without @begin it
 * was not read.
 */
struct cs35l43_pause_sample {
	u64 wake, begin, end;
	u32 state;
	int rc;
};

struct cs35l43_transition {
	u64 attempt;
	bool enabled[2];
	bool before_play;	/* Warm: verify the paused pair through GLOBAL. */
	struct cs35l43_pause_sample pause[4][2];
	unsigned int pause_n;
	u64 pause_start, sent[2];
	struct cs35l43_observation samples[10][2];
	bool locked[2], running[2];
	unsigned int count;
	u64 end;
	bool armed;
	/* A stop: the stream is gone, only the cutoff and faults bound PAUSE. */
	bool stop;
};

/* cs35l43_pair_lock; too large for the stack. A failed start or guard runs a stop. */
static struct {
	struct cs35l43_transition start, guard, stop;
} transitions;

/* The caller holds cs35l43_pair_lock until it is done with the transition. */
static struct cs35l43_transition *cs35l43_transition_init(struct cs35l43_transition *t)
{
	lockdep_assert_held(&cs35l43_pair_lock);
	memset(t, 0, sizeof(*t));
	return t;
}

static int cs35l43_stream_valid(u64 end)
{
	u64 epoch = atomic64_read(&cs35l43_generation);
	int i;

	for (i = 0; i < 2; i++) {
		struct cs35l43_private *a = cs35l43_amps[i];

		if (!a->clock_ready || !a->amp_requested ||
		    a->protection->epoch != epoch)
			return -ECANCELED;
	}
	return cs35l43_irq_ready() ?:
	       (ktime_get_boottime_ns() >= end ? -ETIMEDOUT : 0);
}

/*
 * The stream and the cutoff between single transfers. Before the arm only
 * PLAY and the start's first pair (cs35l43_stream_power) run, with GLOBAL
 * and AMP off: the pair needs the cutoff unlatched, all else needs it armed.
 */
int cs35l43_deadline_check(u64 end)
{
	int ret = cs35l43_stream_valid(end);

	if (ret)
		return ret;
	/* A start ends at a halt. A guard's sample runs on: it may find a fault. */
	if (cs35l43_pair.starting && READ_ONCE(cs35l43_pair.halted)) {
		cs35l43_pair.cancelled = true;
		return -ECANCELED;
	}
	if (cs35l43_pair.prearm)
		return cs35l43_cutoff_latched() ? -EIO : 0;
	return cs35l43_cutoff_armed() ? 0 : -ECANCELED;
}

static int cs35l43_pair_observe(struct cs35l43_transition *t, struct cs35l43_observation *s,
				const char *phase)
{
	bool strict = t->attempt || !strcmp(phase, "confirm");
	struct cs35l43_private *a;
	int i, ret;

	/* The stream and the cutoff are checked again between single reads. */
	for (i = 0; i < 2; i++, s++) {
		struct prot_window *w = &s->window;
		bool lock;

		a = cs35l43_amps[i];
		s->phase = phase;
		s->begin = ktime_get_boottime_ns();
		ret = cs35l43_deadline_check(t->end) ?:
		      prot_blocks(a, t->enabled[i], t->end) ?:
		      cs35l43_prot_live_until(a->protection, t->end) ?:
		      cs35l43_deadline_check(t->end);
		if (ret)
			return ret;

		ret = regmap_read_bypassed(a->regmap, CS35L43_IRQ1_STS_2, &s->sts);
		if (ret)
			return ret;
		s->valid |= CS35L43_OBS_STS;
		lock = (s->sts & 0x107) == 7;
		if (a->amp_powered) {
			if (strict && !lock)
				return -EPROTO;
			if (t->locked[i] && !lock)
				return -ENOLINK;
		}
		ret = cs35l43_deadline_check(t->end);
		if (ret)
			return ret;

		ret = regmap_read_bypassed(a->protection->dsp.regmap, 0x02801030, &s->en);
		if (ret)
			return ret;
		s->valid |= CS35L43_OBS_EN;
		if (s->en > 0xffffff || (a->amp_powered && strict && s->en != 1))
			return -EPROTO;
		ret = cs35l43_deadline_check(t->end);
		if (ret)
			return ret;

		ret = prot_window_read(a->protection, w);
		s->end = ktime_get_boottime_ns();
		if (ret)
			return ret;
		s->valid |= CS35L43_OBS_WINDOW;
		if (t->before_play) {
			if (w->last != PROT_LAST_PAUSE || w->state != CS35L43_AUDIO_STATE_READY)
				return -EPROTO;
			if (a->amp_powered)
				t->locked[i] = lock;
			continue;
		}
		if (w->last != PROT_LAST_PLAY)
			return -EPROTO;
		if (!a->amp_powered) {
			/* WAITING, or RUNNING on a warm side; never back to WAITING. */
			if (!prot_play_state(a->protection, w->state, t->running[i]))
				return -EPROTO;
			t->running[i] = w->state == CS35L43_AUDIO_STATE_RUNNING;
			continue;
		}
		if (strict && (w->state != 2 || w->clock != 1))
			return -EPROTO;
		if (w->state != 2 && (w->state != 1 || t->running[i]))
			return -EPROTO;
		t->locked[i] = lock;
		t->running[i] = w->state == 2;
	}
	return cs35l43_deadline_check(t->end);
}

static int cs35l43_pair_sample(struct cs35l43_transition *t, const char *phase)
{
	struct cs35l43_observation *s;
	int last, ret;

	if (t->count >= (t->attempt ? ARRAY_SIZE(t->samples) : 8))
		return -ETIMEDOUT;
	s = t->samples[t->count++];
	s->begin = ktime_get_boottime_ns();
	ret = cs35l43_pair_observe(t, s, phase);
	/* The last side begun is the one that ended the sample. */
	last = s[1].begin ? 1 : 0;
	s[last].rc = ret;
	if (!s[last].end)
		s[last].end = ktime_get_boottime_ns();
	return ret;
}

/* The last live EINT2 sample precedes the intentional PDN edge. */
static int cs35l43_end_watch(void)
{
	int i, ret;

	guard(mutex)(&cs35l43_irq_lock);
	if (!cs35l43_watch_unlock)
		return 0;
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		ret = cs35l43_prot_expect(cs35l43_amps[i]->regmap, CS35L43_IRQ1_EINT_2,
				  CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK, 0);
		if (ret) {
			cs35l43_irq_trip(ret);
			break;
		}
	}
	cs35l43_watch_unlock = false;
	return atomic_read(&cs35l43_irq_error);
}

/*
 * The DSP PRE_PMD event precedes Main POST_PMD on the paired path.
 * Keep the PLL unlock watch through PAUSE, but never enable AMP.
 * The first settle is shared. Only RAMPDOWN permits another observation.
 * Four pairs at 100 us/read + 2.2 ms settle + 3 x 0.5 ms = 4.5 ms.
 * Limit the whole sample loop to 5 ms without extending the cutoff.
 */
static int cs35l43_pause_valid(struct cs35l43_transition *t, u64 end)
{
	if (!t->stop)
		return cs35l43_deadline_check(end);
	return atomic_read(&cs35l43_irq_error) ?:
	       (!cs35l43_cutoff_armed() ? -ECANCELED :
		ktime_get_boottime_ns() >= end ? -ETIMEDOUT : 0);
}

static int cs35l43_transition_pause(struct cs35l43_transition *t)
{
	struct cs35l43_protection *p;
	bool ready[2] = {};
	unsigned int played = cs35l43_pair.played;
	u64 end, wake, begin;
	int i, j, ret;

	if (played != 3 && played != BIT(0) && played)
		return -EPROTO;
	for (i = 0; i < 2; i++) {
		p = cs35l43_amps[i]->protection;
		if (p->pause_attempted || p->error || p->off_error ||
		    p->playing != !!(played & BIT(i)) || p->playing != p->play_attempted)
			return -EIO;
		if (!p->playing && (!cs35l43_pair.was_warm || !p->rested || !p->applied))
			return -EIO;
		ret = cs35l43_pause_valid(t, U64_MAX) ?:
		      cs35l43_prot_expect(cs35l43_amps[i]->regmap, CS35L43_BLOCK_ENABLES,
				  CS35L43_AMP_EN_MASK, 0);
		if (ret)
			return ret;
	}

	for (i = 0; i < 2; i++) {
		p = cs35l43_amps[i]->protection;
		ret = cs35l43_pause_valid(t, U64_MAX);
		if (ret)
			return ret;
		if (!p->playing)
			continue;
		/* Even a failed transfer can have delivered the command. */
		p->pause_attempted = true;
		ret = regmap_write(p->dsp.regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
				   CS35L43_MBOX_CMD_AUDIO_PAUSE);
		if (ret)
			return ret;
		t->sent[i] = ktime_get_boottime_ns();
	}
	t->pause_start = played ? t->sent[played == 3 ? 1 : 0] : ktime_get_boottime_ns();
	end = t->pause_start + 5 * NSEC_PER_MSEC;
	for (j = 0; j < ARRAY_SIZE(t->pause); j++) {
		t->pause_n = j + 1;
		ret = cs35l43_pause_valid(t, end);
		if (ret)
			return ret;
		if (!j && played)
			usleep_range(2000, 2200);
		else if (j)
			usleep_range(400, 500);
		wake = ktime_get_boottime_ns();
		for (i = 0; i < 2; i++)
			t->pause[j][i].wake = wake;
		for (i = 0; i < 2; i++) {
			struct cs35l43_pause_sample *s = &t->pause[j][i];

			p = cs35l43_amps[i]->protection;
			ret = cs35l43_pause_valid(t, end);
			if (ret)
				return ret;
			/* No read begins at the deadline or after it. */
			begin = ktime_get_boottime_ns();
			if (begin >= end)
				return -ETIMEDOUT;
			s->begin = begin;
			s->rc = regmap_read(p->dsp.regmap, 0x0280105c, &s->state);
			s->end = ktime_get_boottime_ns();
			if (s->rc)
				return s->rc;
			ret = cs35l43_pause_valid(t, end);
			if (ret)
				return ret;
			if (!(played & BIT(i)) && s->state != CS35L43_AUDIO_STATE_READY)
				return -EPROTO;
			if (s->state == CS35L43_AUDIO_STATE_READY)
				ready[i] = true;
			else if (ready[i] || s->state != CS35L43_AUDIO_STATE_RAMPDOWN)
				return -EIO;
		}
		if (ready[0] && ready[1])
			break;
	}
	if (!ready[0] || !ready[1])
		return -ETIMEDOUT;

	for (i = 0; i < 2; i++) {
		ret = cs35l43_pause_valid(t, U64_MAX) ?:
		      cs35l43_prot_live(cs35l43_amps[i]->protection);
		if (ret)
			return ret;
	}
	ret = cs35l43_pause_valid(t, U64_MAX);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++)
		cs35l43_amps[i]->protection->playing = false;
	return 0;
}

/*
 * The speaker stream: the speaker pair plays for as long as the stream runs,
 * under the guarded cutoff (cs35l43-cutoff.c).
 *
 * The start follows the stock sequence inside an absolute deadline armed
 * before PUP: PLAY with the WAITING read and the media delta
 * (prot_command), PUP, GLOBAL, both sides RUNNING with PLL lock, DSP EN
 * and CLOCK_OK, then AMP left and right. Only the confirmed pair makes the
 * guard LIVE. A guard work every CS35L43_GUARD_TICK_NS checks EP1
 * progress, a full pair sample, route, levels and the fault latches, and
 * only then renews the cutoff to the sample's begin plus
 * CS35L43_GUARD_SPAN_NS. A late work, a stuck sample or a stuck bus lets
 * the cutoff fire on its own.
 *
 * A controlled stop shortens the deadline at once (cs35l43_stream_halt) and
 * leaves the rest to the start thread (cs35l43_stop_run), which first ends
 * the guard outside cs35l43_pair_lock. It then switches both AMPs off, pauses under
 * GLOBAL, powers down with PDN_DONE and disarms only after the verified off.
 * Any fault trips the cutoff and latches until the next boot; there is no
 * automatic restart.
 *
 * Tick, span and the EP1 limits are model values until the silent
 * measurement, not a hardware latency guarantee.
 */
#define CS35L43_GUARD_TICK_NS	(20 * NSEC_PER_MSEC)
#define CS35L43_GUARD_SPAN_NS	(100 * NSEC_PER_MSEC)
#define CS35L43_STOP_NS		(30 * NSEC_PER_MSEC)
/* The AoC reads a period every 10 ms; clients write in quanta up to ~21 ms. */
#define CS35L43_EP1_READ_NS	(20 * NSEC_PER_MSEC)
#define CS35L43_EP1_WRITE_NS	(100 * NSEC_PER_MSEC)
/* Nothing left to read for so long: the stream has ended, before its stop. */
#define CS35L43_EP1_END_NS	(15 * NSEC_PER_MSEC)
/*
 * A start needs this many advances of the AoC's reading in a row, over real
 * time, and that much of the stream after the first. It shows that the AoC
 * consumes the stream, not that the amplifier has its clock: nothing does
 * before GLOBAL, and the PLL lock and CLOCK_OK after it are that proof.
 */
#define CS35L43_EP1_RUN		3
#define CS35L43_EP1_RUN_NS	(15 * NSEC_PER_MSEC)
/* How often that is looked at from the clock edge on, and for how long. */
#define CS35L43_CLOCK_LOOK_NS	(5 * NSEC_PER_MSEC)
#define CS35L43_CLOCK_LAST_NS	(1000 * NSEC_PER_MSEC)
/* The B bounds from t0: the right write and the confirmed pair. */
#define CS35L43_AMP_RIGHT_NS	4500000ULL
#define CS35L43_AMP_BOTH_NS	8500000ULL

/**
 * cs35l43_ep1_begin() - a new card playback stream on the speaker path
 * @epoch: the card's stream number, nonzero and increasing
 * @second: the bytes of a second of the stream, as its ring holds it
 *
 * Called by the card at prepare, before the stream's first publication.
 * The totals start at zero and count as stale until they advance.
 */
void cs35l43_ep1_begin(u64 epoch, u64 second)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	if (epoch > cs35l43_ep1.epoch) {
		cs35l43_ep1.epoch = epoch;
		cs35l43_ep1.stopping = false;
		cs35l43_ep1.read = 0;
		cs35l43_ep1.written = 0;
		cs35l43_ep1.read_at = 0;
		cs35l43_ep1.written_at = 0;
		cs35l43_ep1.clocks = 0;
		cs35l43_ep1.edge = 0;
		cs35l43_ep1.first_at = 0;
		cs35l43_ep1.run_at = 0;
		cs35l43_ep1.run_from = 0;
		cs35l43_ep1.run = 0;
		cs35l43_ep1.second = second;
		cs35l43_ep1.oldest = 0;
		cs35l43_ep1.ended = false;
		cs35l43_ep1.end_sent = false;
		cs35l43_ep1.error = second ? 0 : -EINVAL;
	} else {
		cs35l43_ep1.error = -EPROTO;
	}
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_begin);

/**
 * cs35l43_ep1_stopping() - announce the PCM stop before the pump stops
 * @epoch: the playback epoch from prepare
 *
 * Only prevents an unarmed start from progressing. Neither a halt nor
 * evidence of a clean stop. Does not disarm or change the live guard.
 */
void cs35l43_ep1_stopping(u64 epoch)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	if (epoch && epoch == cs35l43_ep1.epoch)
		cs35l43_ep1.stopping = true;
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_stopping);

static bool cs35l43_stop_requested(void)
{
	unsigned long flags;
	bool requested;

	lockdep_assert_held(&cs35l43_pair_lock);
	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	requested = cs35l43_ep1.stopping && cs35l43_ep1.epoch == cs35l43_amps[0]->clock_epoch;
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
	return requested;
}

/* Gate held. Check stop intent before a positive step. Never split the cold PLAYs. */
static int cs35l43_stop_before_arm(void)
{
	lockdep_assert_held(&cs35l43_pair.gate);
	if (!cs35l43_stop_requested())
		return 0;
	cs35l43_pair.cancelled = true;
	return -ECANCELED;
}

/* Under cs35l43_ep1.lock; true: a fault of the guarded stream, trip at once. */
static bool cs35l43_ep1_error(int err)
{
	if (!cs35l43_ep1.error)
		cs35l43_ep1.error = err;
	return cs35l43_ep1.bound && cs35l43_ep1.bound == cs35l43_ep1.epoch;
}

/* Under cs35l43_ep1.lock: the AoC has read on; a gap begins a new run. */
static void cs35l43_ep1_run(u64 before, u64 total)
{
	/*
	 * The reader starts before the first publication and dates each
	 * advance to its previous look. That look can precede either edge
	 * even when this report arrives after both. Account the bytes and
	 * their age as usual, but begin the run only on a qualifying look.
	 * Otherwise uninterrupted progress keeps a pre-edge run forever.
	 */
	if (cs35l43_ep1.clocks != (BIT(0) | BIT(1)) || before < cs35l43_ep1.edge)
		return;
	if (!cs35l43_ep1.first_at)
		cs35l43_ep1.first_at = before;
	if (!cs35l43_ep1.run || before - cs35l43_ep1.read_at >= CS35L43_EP1_READ_NS) {
		cs35l43_ep1.run_at = before;
		cs35l43_ep1.run_from = total;
		cs35l43_ep1.run = 0;
	}
	cs35l43_ep1.run++;
}

static void cs35l43_ep1_advance(u64 epoch, u64 before, u64 total, u64 *seen, u64 *at)
{
	unsigned long flags;
	bool trip = false;

	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	/* A report of an earlier stream counts for nothing. */
	if (epoch == cs35l43_ep1.epoch) {
		if (!before || before < *at || total < *seen) {
			trip = cs35l43_ep1_error(-EPROTO);
		} else if (total > *seen) {
			if (seen == &cs35l43_ep1.read)
				cs35l43_ep1_run(before, total);
			*seen = total;
			*at = before;
		}
	}
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
	if (trip)
		cs35l43_cutoff_trip("EP1");
}

/**
 * cs35l43_ep1_read() - the AoC's consumption of a card playback stream
 * @epoch: the stream, as given to cs35l43_ep1_begin()
 * @before: BOOTTIME taken before the ring's read counter was read
 * @total: bytes consumed since prepare
 */
void cs35l43_ep1_read(u64 epoch, u64 before, u64 total)
{
	cs35l43_ep1_advance(epoch, before, total, &cs35l43_ep1.read, &cs35l43_ep1.read_at);
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_read);

static void cs35l43_ep1_end(void);

/*
 * Under cs35l43_ep1.lock: the stream has read all its data and nothing came
 * for longer than a turn of the AoC. Final once found: data written later
 * belongs to a stream whose stop is on its way.
 */
static bool cs35l43_ep1_at_end(u64 now)
{
	if (cs35l43_ep1.read && cs35l43_ep1.read == cs35l43_ep1.written &&
	    (now - cs35l43_ep1.read_at >= CS35L43_EP1_END_NS ||
	     now - cs35l43_ep1.written_at >= CS35L43_EP1_WRITE_NS))
		cs35l43_ep1.ended = true;
	return cs35l43_ep1.ended;
}

/**
 * cs35l43_ep1_ended() - whether a card playback stream is at its end
 * @epoch: the stream, as given to cs35l43_ep1_begin()
 *
 * Asked by the card right before each write, so that no data revives a stream
 * which no check has looked at since it ran empty. If true, the pair's stop
 * is on its way and the card takes no more data for the stream. May sleep.
 */
bool cs35l43_ep1_ended(u64 epoch)
{
	bool end = false;

	scoped_guard(raw_spinlock_irqsave, &cs35l43_ep1.lock) {
		if (epoch != cs35l43_ep1.epoch)
			return false;
		if (epoch != cs35l43_ep1.bound)
			return cs35l43_ep1.ended;
		if (!cs35l43_ep1.error)
			cs35l43_ep1_at_end(ktime_get_boottime_ns());
		end = cs35l43_ep1.ended;
	}
	if (end)
		cs35l43_ep1_end();
	return end;
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_ended);

/**
 * cs35l43_ep1_idle() - the AoC has read nothing since the last look
 * @epoch: the stream, as given to cs35l43_ep1_begin()
 * @before: BOOTTIME taken before the ring's read counter was read
 *
 * With data left this is a fault at the age every check refuses, without
 * waiting for the guard's next tick. With none left the sound is over and
 * its stop has not come yet: the pair is stopped here as a controlled stop
 * does it. That is all an empty ring may ever cause. It proves no reading,
 * so no start and no renewal may rest on it, and the decision stands for the
 * stream even if its client writes on.
 */
void cs35l43_ep1_idle(u64 epoch, u64 before)
{
	bool trip = false, end = false;
	unsigned long flags;

	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	if (epoch && epoch == cs35l43_ep1.epoch && epoch == cs35l43_ep1.bound &&
	    !cs35l43_ep1.error && cs35l43_ep1.read && before > cs35l43_ep1.read_at &&
	    before >= cs35l43_ep1.written_at) {
		end = cs35l43_ep1_at_end(before);
		if (!end && before - cs35l43_ep1.read_at >= CS35L43_EP1_READ_NS)
			trip = cs35l43_ep1_error(-ENODATA);
	}
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
	if (trip)
		cs35l43_cutoff_trip("EP1");
	else if (end)
		cs35l43_ep1_end();
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_idle);

/**
 * cs35l43_ep1_write() - the publication of a card playback stream
 * @epoch: the stream, as given to cs35l43_ep1_begin()
 * @before: BOOTTIME taken before the publication was written
 * @total: bytes published since prepare, this publication included
 */
void cs35l43_ep1_write(u64 epoch, u64 before, u64 total)
{
	cs35l43_ep1_advance(epoch, before, total, &cs35l43_ep1.written, &cs35l43_ep1.written_at);
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_write);

/**
 * cs35l43_ep1_fault() - a card playback stream lost its EP1 transfer
 * @epoch: the stream, as given to cs35l43_ep1_begin()
 * @err: the negative error
 *
 * Called before the card logs or stops the stream, so that its stop is
 * never taken for a controlled one.
 */
void cs35l43_ep1_fault(u64 epoch, int err)
{
	unsigned long flags;
	bool trip = false;

	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	if (epoch == cs35l43_ep1.epoch)
		trip = cs35l43_ep1_error(err ?: -EIO);
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
	if (trip)
		cs35l43_cutoff_trip("EP1");
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_fault);

static u64 cs35l43_ep1_oldest(void)
{
	guard(raw_spinlock_irqsave)(&cs35l43_ep1.lock);
	return cs35l43_ep1.oldest;
}

static void cs35l43_ep1_unbind(void)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	cs35l43_ep1.bound = 0;
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
}

/*
 * The bound stream still advances both ways, without error: no zero
 * totals, consumption never ahead of publication, and both stamps fresh.
 * The time is taken under the lock, so that every stored stamp precedes it.
 * -ESTRPIPE with cs35l43_pair.ended: the stream has read all its data. That
 * is no fault, but nothing goes on from there: the caller stops the pair. The
 * same error from anywhere else does not set the flag.
 */
static int cs35l43_ep1_validate(bool prearm)
{
	unsigned long flags;
	u64 now;
	int ret;

	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	now = ktime_get_boottime_ns();
	if (!cs35l43_ep1.bound || cs35l43_ep1.bound != cs35l43_ep1.epoch)
		ret = -ESTALE;
	else if (cs35l43_ep1.error)
		ret = cs35l43_ep1.error;
	else if (!cs35l43_ep1.read || !cs35l43_ep1.written)
		ret = -ENODATA;
	else if (cs35l43_ep1.read > cs35l43_ep1.written)
		ret = -EPIPE;
	else if (cs35l43_ep1.read_at > now || cs35l43_ep1.written_at > now)
		ret = -EPROTO;
	else if (prearm && cs35l43_ep1.stopping) {
		cs35l43_pair.cancelled = true;
		ret = -ECANCELED;
	} else if (cs35l43_ep1_at_end(now)) {
		cs35l43_pair.ended = true;
		ret = -ESTRPIPE;
	} else if (now - cs35l43_ep1.read_at >= CS35L43_EP1_READ_NS ||
		   now - cs35l43_ep1.written_at >= CS35L43_EP1_WRITE_NS)
		ret = -ENODATA;
	else
		ret = 0;
	if (!ret)
		cs35l43_ep1.oldest = max(cs35l43_ep1.oldest, now - cs35l43_ep1.read_at);
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
	return ret;
}

static int cs35l43_ep1_check(void)
{
	return cs35l43_ep1_validate(false);
}

/*
 * Last decision before a warm PLAY or arming. No SPI between it and
 * the command. A request after this point can stop the next step only.
 */
static int cs35l43_play_permitted(void)
{
	lockdep_assert_held(&cs35l43_pair.gate);
	return cs35l43_stream_valid(U64_MAX) ?: cs35l43_ep1_validate(true);
}

/*
 * The reading of the stream @amp got its clock edge with is steady and fresh,
 * all of it after that edge: 0, -EAGAIN as long as it may still become so,
 * else the error. Before a start no answer trips anything; with @bind the
 * guard is bound to just the stream that was found steady.
 */
static int cs35l43_ep1_ready(const struct cs35l43_private *amp, bool bind, u64 reserve)
{
	unsigned long flags;
	u64 now;
	int ret;

	raw_spin_lock_irqsave(&cs35l43_ep1.lock, flags);
	now = ktime_get_boottime_ns();
	if (!amp->clock_epoch)
		ret = -ENODATA;
	else if (amp->clock_epoch != cs35l43_ep1.epoch)
		ret = -ESTALE;
	else if (cs35l43_ep1.error)
		ret = cs35l43_ep1.error;
	else if (cs35l43_ep1.read > cs35l43_ep1.written)
		ret = -EPIPE;
	else if (cs35l43_ep1.read_at > now || cs35l43_ep1.written_at > now)
		ret = -EPROTO;
	else if (bind && cs35l43_ep1.stopping) {
		cs35l43_pair.cancelled = true;
		ret = -ECANCELED;
	} else if (cs35l43_ep1.run < CS35L43_EP1_RUN || cs35l43_ep1.run_at < amp->clock_edge ||
		 cs35l43_ep1.read_at - cs35l43_ep1.run_at < CS35L43_EP1_RUN_NS ||
		 cs35l43_ep1.read - cs35l43_ep1.run_from <
		 div_u64(cs35l43_ep1.second * CS35L43_EP1_RUN_NS, NSEC_PER_SEC) ||
		 now - cs35l43_ep1.read_at >= CS35L43_EP1_READ_NS - reserve ||
		 now - cs35l43_ep1.written_at >= CS35L43_EP1_WRITE_NS - reserve)
		ret = -EAGAIN;
	else
		ret = 0;
	if (!ret && bind)
		cs35l43_ep1.bound = cs35l43_ep1.epoch;
	raw_spin_unlock_irqrestore(&cs35l43_ep1.lock, flags);
	return ret;
}

static int cs35l43_ep1_steady(const struct cs35l43_private *amp, bool bind)
{
	return cs35l43_ep1_ready(amp, bind, 0);
}

/* Read the live fields together. The HPF must already be enabled. */
static int cs35l43_expect_pcm(struct cs35l43_private *a, unsigned int pcm)
{
	u32 volume;

	if (pcm > cs35l43_profile->pcm)
		return -EINVAL;
	volume = (pcm - CS35L43_PCM_VOL_0DB) << CS35L43_AMP_VOL_PCM_SHIFT;
	return cs35l43_prot_expect(a->regmap, CS35L43_AMP_CTRL,
			   CS35L43_AMP_HPF_PCM_EN_MASK | CS35L43_AMP_VOL_PCM_MASK,
			   CS35L43_AMP_HPF_PCM_EN_MASK | (volume & CS35L43_AMP_VOL_PCM_MASK));
}

static int cs35l43_output_levels(struct cs35l43_private *a)
{
	unsigned int pcm = a->protection->pcm_target;

	if (!cs35l43_amps[0] || !cs35l43_amps[1] ||
	    pcm != cs35l43_amps[0]->protection->pcm_target ||
	    pcm != cs35l43_amps[1]->protection->pcm_target)
		return -EPROTO;

	return cs35l43_prot_expect(a->regmap, CS35L43_AMP_GAIN, CS35L43_AMP_GAIN_PCM_MASK,
			   cs35l43_profile->gain << CS35L43_AMP_GAIN_PCM_SHIFT) ?:
	       cs35l43_expect_pcm(a, pcm);
}

/* The stream levels with the AMP output of each side as expected now. */
static int cs35l43_stream_levels(struct cs35l43_private *a, bool enabled)
{
	return cs35l43_output_levels(a) ?: prot_route(a) ?: prot_blocks(a, enabled, 0);
}

static int cs35l43_guard_route(struct cs35l43_private *a, u32 source);

/*
 * What a pair sample does not read: the levels, the DSP inputs, the PCM
 * source and the ASP input, and the PLL unlock latch. The IRQ clears the
 * latches it handled; it sets cs35l43_irq_error too.
 */
static int cs35l43_guard_inputs(struct cs35l43_private *a)
{
	static const u32 inputs[] = { 8, 8, 0x29, 0x19, 0x18, 0x28 };
	__be32 raw[ARRAY_SIZE(inputs)];
	int i, ret;

	if (cs35l43_pair.starting && cs35l43_pair.was_warm) {
		ret = regmap_raw_read(a->protection->dsp.regmap, CS35L43_DSP1RX1_INPUT,
				      raw, sizeof(raw));
		if (ret)
			return ret;
		for (i = 0; i < ARRAY_SIZE(inputs); i++)
			if ((be32_to_cpu(raw[i]) & CS35L43_INPUT_MASK) != inputs[i])
				return -EIO;
		return 0;
	}
	for (i = 0; i < ARRAY_SIZE(inputs); i++) {
		ret = cs35l43_prot_expect(a->regmap, CS35L43_DSP1RX1_INPUT + 4 * i,
				  CS35L43_INPUT_MASK, inputs[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int cs35l43_guard_route(struct cs35l43_private *a, u32 source)
{
	int ret;

	ret = cs35l43_output_levels(a) ?: cs35l43_guard_inputs(a);
	return ret ?:
	       cs35l43_prot_expect(a->regmap, CS35L43_DACPCM1_INPUT, CS35L43_INPUT_MASK, source) ?:
	       cs35l43_prot_expect(a->regmap, CS35L43_ASP_ENABLES1, CS35L43_ASP_RX1_EN_MASK,
			   CS35L43_ASP_RX1_EN_MASK) ?:
	       cs35l43_prot_expect(a->regmap, CS35L43_IRQ1_EINT_2,
			   CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK, 0);
}

/* One full sample of the live pair; @begin is taken before any read. */
static int cs35l43_guard_check(u64 *begin)
{
	struct cs35l43_transition *t = cs35l43_transition_init(&transitions.guard);
	struct cs35l43_observation *s = t->samples[0];
	int i, ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		t->enabled[i] = true;
		t->locked[i] = true;
		t->running[i] = true;
	}
	*begin = ktime_get_boottime_ns();
	t->attempt = *begin;
	t->end = *begin + CS35L43_GUARD_SPAN_NS;
	if (cs35l43_pair.gen != atomic64_read(&cs35l43_generation))
		return -ESTALE;
	ret = cs35l43_ep1_check() ?: cs35l43_pair_observe(t, s, "guard");
	for (i = 0; !ret && i < ARRAY_SIZE(cs35l43_amps); i++) {
		struct cs35l43_private *a = cs35l43_amps[i];

		/* The pair sample read blocks and latches 1 and 3 already. */
		ret = cs35l43_guard_route(a, CS35L43_INPUT_DSP_TX5) ?:
		      cs35l43_deadline_check(t->end);
	}
	return ret;
}

/* Both sides verified off, paused and free of faults: disarm, else latch. */
static int cs35l43_stream_finish(int ret)
{
	int i;

	guard(mutex)(&cs35l43_irq_lock);
	ret = ret ?: atomic_read(&cs35l43_irq_error);
	scoped_guard(raw_spinlock_irqsave, &cs35l43_ep1.lock) {
		if (cs35l43_ep1.bound && cs35l43_ep1.bound == cs35l43_ep1.epoch)
			ret = ret ?: cs35l43_ep1.error;
		cs35l43_ep1.bound = 0;
	}
	for (i = 0; !ret && i < ARRAY_SIZE(cs35l43_amps); i++) {
		struct cs35l43_private *a = cs35l43_amps[i];

		if (!a || a->amp_powered || a->protection->playing ||
		    a->protection->pup_pending || a->protection->off_error ||
		    a->protection->error) {
			ret = -EIO;
			break;
		}
		ret = cs35l43_prot_expect(a->regmap, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
		      cs35l43_prot_expect(a->regmap, CS35L43_IRQ1_EINT_3, 0x400c1, 0);
	}
	if (!ret)
		ret = cs35l43_cutoff_armed() ? cs35l43_cutoff_disarm(U64_MAX) : -ETIMEDOUT;
	if (ret)
		cs35l43_cutoff_trip("unverified stream stop");
	return ret;
}

/*
 * The paired stop of a speaker stream, under cs35l43_pair_lock: AMP off on both
 * sides before PAUSE under GLOBAL, then PDN with PDN_DONE, GLOBAL off and
 * the verified off (cs35l43_pair_off), then disarm. The off writes are
 * unconditional. A @fault or any failure latches.
 */
static int cs35l43_stream_stop(struct cs35l43_private *amp, int fault)
{
	const struct reg_sequence off = { CS35L43_BLOCK_ENABLES, CS35L43_MONITORS };
	struct cs35l43_transition *t = cs35l43_transition_init(&transitions.stop);
	int i, ret = fault, err;

	lockdep_assert_held(&cs35l43_pair_lock);
	t->stop = true;
	t->end = U64_MAX;
	atomic_set(&cs35l43_pair.live, 0);
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		if (!cs35l43_amps[i]) {
			ret = ret ?: -ENODEV;
			continue;
		}
		err = regmap_multi_reg_write_bypassed(cs35l43_amps[i]->regmap, &off, 1);
		ret = ret ?: err;
	}
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		if (!cs35l43_amps[i])
			continue;
		err = cs35l43_prot_expect(cs35l43_amps[i]->regmap, CS35L43_BLOCK_ENABLES,
				  CS35L43_AMP_EN_MASK, 0);
		ret = ret ?: err;
	}
	/* PAUSE only with both AMPs verified off, and only after a PLAY. */
	if (!ret)
		ret = cs35l43_transition_pause(t);
	ret = cs35l43_pair_off(amp, ret);
	for (i = 0; !ret && cs35l43_pair.was_warm && i < 2; i++) {
		struct prot_window w;

		ret = prot_window_read(cs35l43_amps[i]->protection, &w);
		if (!ret && (w.state != CS35L43_AUDIO_STATE_READY || w.last != PROT_LAST_PAUSE))
			ret = -EPROTO;
	}
	ret = cs35l43_stream_finish(ret);
	/*
	 * Only the verified clean speaker stop rests both DSPs. A warm
	 * start can halt before either PLAY or after L alone. An untouched
	 * side must have stayed READY.
	 */
	if (!ret && t->pause_n) {
		for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++)
			WRITE_ONCE(cs35l43_amps[i]->protection->rested, true);
		cs35l43_slept = false;
	}
	scoped_guard(mutex, &cs35l43_pair.setup)
		cs35l43_pair.active = false;
	dev_dbg(amp->dev, "stream off: %d generation=%llu ticks=%llu missed=%d\n",
		 ret, cs35l43_pair.gen, cs35l43_pair.ticks, atomic_read(&cs35l43_pair.missed));
	dev_dbg(amp->dev, "oldest EP1 reading at a check: %llu us old, limit %llu us\n",
		 div_u64(cs35l43_ep1_oldest(), NSEC_PER_USEC),
		 div_u64(CS35L43_EP1_READ_NS, NSEC_PER_USEC));
	return ret;
}

/* Every stop path of the pair: the speaker stream's own stop when one is on. */
static int cs35l43_pair_stop(struct cs35l43_private *amp, int fault)
{
	lockdep_assert_held(&cs35l43_pair_lock);
	if (cs35l43_pair.active)
		return cs35l43_stream_stop(amp, fault);
	return cs35l43_pair_off(amp, fault);
}

/*
 * A controlled stop on the start thread, for one caller that waits for it. A
 * caller may be any task at any load, and each of its transfers would wait
 * for its CPU again while the deadline runs.
 */
struct cs35l43_stop {
	struct kthread_work work;
	struct cs35l43_private *amp;
	int ret;
};

/*
 * The first step of a controlled stop, in its caller's thread and outside
 * cs35l43_pair_lock: no renewal, no new tick and no new step of a start, the
 * cutoff's deadline shortened for the paired stop. The deadline runs from
 * the first halt, whatever the stop then has to wait for.
 * The cutoff is STOPPING before the gate shows the halt: a start that sees
 * the halt stops the pair, and its disarm must find a controlled stop.
 *
 * The caller does not lose its CPU between the deadline and the hand-over of
 * @stop, if any. The gate is free by then: the thread takes it too, and would
 * wait there for a caller that it has just preempted.
 */
static void cs35l43_stream_halt(struct cs35l43_stop *stop)
{
	mutex_lock(&cs35l43_pair.gate);
	preempt_disable();
	atomic_set(&cs35l43_pair.live, 0);
	cs35l43_cutoff_stopping(CS35L43_STOP_NS);
	WRITE_ONCE(cs35l43_pair.halted, true);
	mutex_unlock(&cs35l43_pair.gate);
	if (stop)
		kthread_queue_work(cs35l43_pair.starter, &stop->work);
	preempt_enable();
}

/* After a halt: wait for a running guard sample, never from the guard work. */
static void cs35l43_stream_drain(void)
{
	hrtimer_cancel(&cs35l43_pair.timer);
	cancel_work_sync(&cs35l43_pair.work);
}

static void cs35l43_stream_fault(int err)
{
	lockdep_assert_held(&cs35l43_pair_lock);
	atomic_set(&cs35l43_pair.live, 0);
	/* Latch first: the stop and the log come after the cutoff. */
	cs35l43_cutoff_trip("stream guard");
	dev_err(cs35l43_amps[0] ? cs35l43_amps[0]->dev : NULL, "stream guard fault: %d\n", err);
	if (cs35l43_amps[0])
		cs35l43_stream_stop(cs35l43_amps[0], err);
}

/*
 * A sample's begin is taken before its reads; the EP1 state is checked
 * again at the renewal itself. Every failed check latches, also one that
 * runs into a controlled stop: a stop changes nothing a check reads before
 * it holds cs35l43_pair_lock. Only the renewal itself is skipped after a halt.
 * A stream that has read all its data is no fault: it is stopped instead of
 * renewed, and the deadline bounds that stop.
 */
static void cs35l43_guard_work(struct work_struct *work)
{
	u64 begin;
	int ret;

	guard(mutex)(&cs35l43_pair_lock);
	if (!atomic_read(&cs35l43_pair.live))
		return;
	cs35l43_pair.ended = false;
	ret = cs35l43_guard_check(&begin);
	if (!ret) {
		scoped_guard(mutex, &cs35l43_pair.gate) {
			if (cs35l43_pair.halted)
				return;
			ret = cs35l43_reset_ready() ?:
			      cs35l43_ep1_check() ?:
			      cs35l43_irq_ready() ?:
			      cs35l43_cutoff_renew(cs35l43_pair.gen, begin, CS35L43_GUARD_SPAN_NS);
		}
	}
	if (!ret) {
		cs35l43_pair.ticks++;
		return;
	}
	if (ret == -ESTRPIPE && cs35l43_pair.ended)
		cs35l43_ep1_end();
	else
		cs35l43_stream_fault(ret);
}

/* Only queues the work; a tick that finds it still pending is counted. */
static enum hrtimer_restart cs35l43_guard_tick(struct hrtimer *timer)
{
	if (!atomic_read(&cs35l43_pair.live))
		return HRTIMER_NORESTART;
	if (!queue_work(system_highpri_wq, &cs35l43_pair.work))
		atomic_inc(&cs35l43_pair.missed);
	hrtimer_forward_now(timer, ns_to_ktime(CS35L43_GUARD_TICK_NS));
	return HRTIMER_RESTART;
}

static void cs35l43_start_work(struct kthread_work *work);
static void cs35l43_end_work(struct kthread_work *work);
static struct cs35l43_stop cs35l43_end;

/*
 * A start reads its way through a 30 ms deadline and sleeps in every
 * transfer, and so does a controlled stop. On a workqueue or in the thread
 * that closes the stream they compete again after each one with any other
 * task there. This thread runs them ahead of those and behind the cutoff's
 * worker, which must always be able to interrupt it.
 */
static int cs35l43_stream_init(void)
{
	struct kthread_worker *worker;

	worker = kthread_run_worker(0, "cs35l43-start");
	if (IS_ERR(worker))
		return PTR_ERR(worker);
	sched_set_fifo_low(worker->task);
	cs35l43_pair.starter = worker;
	kthread_init_work(&cs35l43_pair.start, cs35l43_start_work);
	kthread_init_work(&cs35l43_end.work, cs35l43_end_work);
	raw_spin_lock_init(&cs35l43_ep1.lock);
	mutex_init(&cs35l43_pair.gate);
	mutex_init(&cs35l43_pair.setup);
	INIT_WORK(&cs35l43_pair.work, cs35l43_guard_work);
	hrtimer_setup(&cs35l43_pair.timer, cs35l43_guard_tick, CLOCK_BOOTTIME, HRTIMER_MODE_ABS);
	return 0;
}

static void cs35l43_stream_exit(void)
{
	atomic_set(&cs35l43_pair.live, 0);
	hrtimer_cancel(&cs35l43_pair.timer);
	cancel_work_sync(&cs35l43_pair.work);
	kthread_destroy_worker(cs35l43_pair.starter);
}

/*
 * Every positive step: under the gate, never after a halt. The caller
 * holds cs35l43_pair_lock; the halt takes only the gate.
 */
#define cs35l43_stream_step(expr) ({					\
	int __ret = -ECANCELED;						\
	scoped_guard(mutex, &cs35l43_pair.gate) {			\
		if (cs35l43_pair.halted)					\
			cs35l43_pair.cancelled = true;			\
		else							\
			__ret = (expr);					\
	}								\
	__ret;								\
})

/*
 * Before every armed step, only what costs no transfer: EP1 and the armed
 * deadline. The levels and the route were read before the arm and cannot
 * change while the puts refuse; each pair sample reads the blocks.
 */
static int cs35l43_stream_armed(struct cs35l43_transition *t)
{
	return cs35l43_ep1_check() ?: cs35l43_deadline_check(t->end);
}

static int cs35l43_stream_write(struct cs35l43_private *a, u64 end, unsigned int reg, u32 val)
{
	const struct reg_sequence seq = { reg, val };
	int ret;

	cs35l43_write_end = end;
	WRITE_ONCE(cs35l43_writer, current);
	ret = regmap_multi_reg_write_bypassed(a->regmap, &seq, 1);
	WRITE_ONCE(cs35l43_writer, NULL);
	return ret;
}

/*
 * The arm, under the gate. @t->end is still the first pair's own bound. The
 * new deadline counts from before that bound, EP1, the stream and the IRQ
 * state are checked: a delay anywhere here makes the pair stale or is part
 * of the deadline, never free.
 */
static int cs35l43_stream_arm(struct cs35l43_transition *t, u64 gen, u64 *start)
{
	int ret;

	if (gen != atomic64_read(&cs35l43_generation))
		return -ECANCELED;
	*start = ktime_get_boottime_ns();
	ret = cs35l43_stream_valid(t->end) ?: cs35l43_ep1_validate(true);
	if (ret)
		return ret;
	t->end = *start + CS35L43_START_NS;
	return cs35l43_reset_guard(gen, t->end);
}

static int cs35l43_start_patch(struct cs35l43_private *a, u64 end)
{
	int ret = cs35l43_stop_before_arm() ?: cs35l43_deadline_check(end);

	if (ret)
		return ret;
	a->protection->pup_pending = true;
	return cs35l43_patch(a, true, end);
}

static int cs35l43_start_global(struct cs35l43_private *a, u64 end)
{
	int ret = cs35l43_deadline_check(end) ?: cs35l43_play_permitted();

	if (ret)
		return ret;
	a->amp_powered = true;
	return cs35l43_stream_write(a, end, CS35L43_GLOBAL_ENABLES, 1);
}

/*
 * The warm pair is already tuned. Both full preconditions were read
 * before the arm. The global-both pair (or its next poll) proves READY,
 * LAST_PAUSE, GLOBAL on, AMP off and PLL lock on both. Never initiate a
 * second command after a stop. A single sleep covers both replies.
 */
static int cs35l43_warm_play(struct cs35l43_transition *t)
{
	struct cs35l43_private *a;
	int i, ret;

	for (i = 0; i < 2; i++) {
		a = cs35l43_amps[i];
		ret = cs35l43_reset_ready();
		if (ret)
			return ret;
		ret = cs35l43_stream_step(cs35l43_deadline_check(t->end) ?:
					 cs35l43_play_permitted() ?: prot_send_play(a));
		if (ret)
			return ret;
		cs35l43_pair.played |= BIT(i);
	}
	t->before_play = false;
	usleep_range(2000, 2200);
	for (i = 0; i < 2; i++) {
		a = cs35l43_amps[i];
		ret = cs35l43_stream_armed(t) ?: prot_play_reply(a);
		if (ret)
			return ret;
		t->running[i] = a->protection->status.mailbox.state ==
				CS35L43_AUDIO_STATE_RUNNING;
	}
	return 0;
}

/*
 * PUP to the confirmed AMP pair inside the start deadline, then LIVE.
 *
 * The left side's pre-PUP sample needs no deadline, as GLOBAL and AMP are
 * off: it runs before the arm, under a bound of its own. Nothing lies
 * between the two but the checks of cs35l43_stream_arm().
 *
 * Inside the deadline: the left PUP patch, the right side's pre-PUP sample
 * and patch, post-PUP, GLOBAL with a sample per side, the RUNNING/lock poll
 * and the strict confirm, then the two bounded AMP writes each followed by
 * a sample. The route part of the first full live sample
 * (cs35l43_guard_route, 11 reads per side) lies between confirm and the
 * attempt; the strict amp-both sample is its pair part. Everything else
 * checked inside the deadline costs no transfer.
 */
static int cs35l43_stream_power(struct cs35l43_transition *t, u64 gen)
{
	struct cs35l43_private *a;
	u64 start, begin;
	int i, ret;

	/* Before the deadline starts: EP1, both levels and routes, the stream. */
	ret = cs35l43_ep1_validate(true);
	for (i = 0; !ret && i < ARRAY_SIZE(cs35l43_amps); i++)
		ret = cs35l43_stream_levels(cs35l43_amps[i], false);
	if (ret)
		return ret;
	/* Cold PLAY already answered. Warm PLAY waits for both PLLs. */
	t->before_play = cs35l43_pair.was_warm;
	for (i = 0; !t->before_play && i < ARRAY_SIZE(cs35l43_amps); i++)
		t->running[i] = cs35l43_amps[i]->protection->status.active.state ==
				CS35L43_AUDIO_STATE_RUNNING;
	t->end = ktime_get_boottime_ns() + CS35L43_START_NS;
	cs35l43_pair.prearm = true;
	ret = cs35l43_pair_sample(t, "pre-pup");
	cs35l43_pair.prearm = false;
	ret = ret ?: cs35l43_stream_step(cs35l43_stream_arm(t, gen, &start));
	if (ret)
		return ret;
	t->armed = true;
	scoped_guard(mutex, &cs35l43_irq_lock)
		cs35l43_watch_unlock = true;

	for (i = 0; i < 2; i++) {
		a = cs35l43_amps[i];
		ret = (i ? cs35l43_pair_sample(t, "pre-pup") : 0) ?: cs35l43_stream_armed(t);
		if (ret)
			return ret;
		ret = cs35l43_stream_step(cs35l43_start_patch(a, t->end));
		if (ret)
			return ret;
	}
	ret = cs35l43_pair_sample(t, "post-pup");
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		a = cs35l43_amps[i];
		ret = cs35l43_stream_armed(t);
		if (ret)
			return ret;
		ret = cs35l43_stream_step(cs35l43_start_global(a, t->end)) ?:
		      cs35l43_pair_sample(t, i ? "global-both" : "global-left");
		if (ret)
			return ret;
	}
	while (!t->locked[0] || !t->locked[1] ||
	       (!t->before_play && (!t->running[0] || !t->running[1]))) {
		usleep_range(100, 150);
		ret = cs35l43_stream_step(0) ?: cs35l43_pair_sample(t, "global-check");
		if (ret)
			return ret;
	}
	if (t->before_play) {
		ret = cs35l43_warm_play(t);
		if (ret)
			return ret;
	}
	/* Strict: both RUNNING, PLL lock, DSP EN and CLOCK_OK before any AMP. */
	ret = cs35l43_pair_sample(t, "confirm") ?: cs35l43_stream_armed(t);
	if (ret)
		return ret;

	/*
	 * No warm delta. Confirm includes cs35l43_prot_live and the actual active
	 * window, plus BLOCK_ENABLES. guard_route checks the levels, source,
	 * six DSP inputs, ASP and the IRQ latch before either AMP.
	 */
	if (cs35l43_pair.was_warm)
		for (i = 0; i < 2; i++)
			cs35l43_amps[i]->protection->status.active =
				t->samples[t->count - 1][i].window;

	/* The first full live sample begins with its route part. */
	begin = ktime_get_boottime_ns();
	for (i = 0; i < 2; i++) {
		ret = cs35l43_guard_route(cs35l43_amps[i], CS35L43_INPUT_DSP_TX5) ?:
		      cs35l43_stream_armed(t);
		if (ret)
			return ret;
	}

	if (cs35l43_pair.was_warm)
		for (i = 0; i < 2; i++)
			cs35l43_amps[i]->protection->status.result = 0;
	t->attempt = ktime_get_boottime_ns();
	t->end = min(t->end, t->attempt + CS35L43_AMP_RIGHT_NS);
	for (i = 0; i < 2; i++) {
		ret = cs35l43_stream_armed(t) ?:
		      cs35l43_stream_step(cs35l43_play_permitted() ?:
					 cs35l43_stream_write(cs35l43_amps[i], t->end,
							     CS35L43_BLOCK_ENABLES,
							     CS35L43_MONITORS |
							     CS35L43_AMP_EN_MASK)) ?:
		      cs35l43_deadline_check(t->end);
		if (ret)
			return ret;
		t->enabled[i] = true;
		if (i)
			t->end = min(start + CS35L43_START_NS, t->attempt + CS35L43_AMP_BOTH_NS);
		/* amp-both is strict with both AMPs on: the sample's pair part. */
		ret = cs35l43_pair_sample(t, i ? "amp-both" : "amp-left");
		if (ret)
			return ret;
	}

	/* Under the gate: LIVE from @begin, EP1 again, the first renewal and tick. */
	scoped_guard(mutex, &cs35l43_pair.gate) {
		if (cs35l43_pair.halted) {
			cs35l43_pair.cancelled = true;
			return -ECANCELED;
		}
		ret = cs35l43_stop_before_arm() ?: cs35l43_cutoff_live(gen, begin);
		if (ret)
			return ret;
		ret = cs35l43_reset_ready() ?:
		      cs35l43_ep1_check() ?:
		      cs35l43_irq_ready() ?:
		      cs35l43_cutoff_renew(gen, begin, CS35L43_GUARD_SPAN_NS);
		if (ret)
			return ret;
		cs35l43_pair.starting = false;
		atomic_set(&cs35l43_pair.live, 1);
		hrtimer_start(&cs35l43_pair.timer, ns_to_ktime(begin + CS35L43_GUARD_TICK_NS),
			      HRTIMER_MODE_ABS);
	}
	return 0;
}

/*
 * Only a warm pair can take a controlled stop between the two PLAYs.
 * Read both histories before the first write, including the untouched
 * peer. Keep each side's own pre-PLAY checks immediately before its write.
 */
static int cs35l43_pair_history(void)
{
	bool warm = READ_ONCE(cs35l43_amps[0]->protection->rested);
	int i, ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		struct cs35l43_protection *p = cs35l43_amps[i]->protection;
		struct prot_window w;

		if (READ_ONCE(p->rested) != warm || p->applied != warm ||
		    p->playing || p->play_attempted || p->pause_attempted)
			return -EPROTO;
		ret = prot_preloaded(p) ?: prot_window_read(p, &w);
		if (ret)
			return ret;
		if (w.state != CS35L43_AUDIO_STATE_READY ||
		    w.last != (warm ? PROT_LAST_PAUSE : 0))
			return -EPROTO;
	}
	cs35l43_pair.was_warm = warm;
	return 0;
}

/* pair_off has already checked both outputs and paused every playing side. */
static int cs35l43_abort_side(struct cs35l43_private *a, bool played)
{
	struct cs35l43_protection *p = a->protection;
	bool warm = cs35l43_pair.was_warm;
	struct prot_pause_read *last;
	struct prot_window w;
	int ret;

	if (p->epoch != cs35l43_pair.gen || p->playing || p->pup_pending ||
	    a->amp_powered || p->off_error || !p->applied ||
	    p->play_attempted != played || p->pause_attempted != played ||
	    READ_ONCE(p->rested) != (!played && warm))
		return -EPROTO;
	if (played) {
		if (p->warm != warm || p->status.result || !p->status.sent ||
		    p->pause_sent <= p->status.sent || !p->pause_count ||
		    p->pause_count > ARRAY_SIZE(p->pause_reads))
			return -EPROTO;
		last = &p->pause_reads[p->pause_count - 1];
		if (last->rc || last->state != CS35L43_AUDIO_STATE_READY ||
		    last->begin <= p->pause_sent || last->at < last->begin ||
		    last->at - p->pause_sent >= PROT_PAUSE_NS)
			return -EPROTO;
	}
	ret = prot_preloaded(p) ?: cs35l43_prot_live(p) ?: prot_window_read(p, &w);
	if (ret)
		return ret;
	if (w.state != CS35L43_AUDIO_STATE_READY || w.last != PROT_LAST_PAUSE)
		return -EPROTO;
	return cs35l43_prot_expect(a->regmap, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
	       cs35l43_prot_expect(a->regmap, CS35L43_IRQ1_EINT_3, 0x400c1, 0);
}

/*
 * No command to the DSP here. Keep EP1 bound through the sleeping reads.
 * A new prepare, lost transfer or generation change invalidates the pair.
 * Commit both histories under cs35l43_pair_lock before giving up the binding.
 */
static int cs35l43_abort_finish(void)
{
	unsigned int played = cs35l43_pair.played;
	u64 epoch = cs35l43_amps[0]->clock_epoch;
	int i, ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	guard(mutex)(&cs35l43_irq_lock);
	ret = atomic_read(&cs35l43_irq_error);
	if (prot_sleeping() || !epoch || epoch != cs35l43_amps[1]->clock_epoch ||
	    (played != 3 && !(played == 1 && cs35l43_pair.was_warm)))
		return -EPROTO;

	for (i = 0; !ret && i < ARRAY_SIZE(cs35l43_amps); i++)
		ret = cs35l43_abort_side(cs35l43_amps[i], played & BIT(i));
	if (ret)
		return ret;

	guard(raw_spinlock_irqsave)(&cs35l43_ep1.lock);
	if (cs35l43_ep1.bound != epoch || cs35l43_ep1.epoch != epoch || cs35l43_ep1.error ||
	    cs35l43_pair.gen != atomic64_read(&cs35l43_generation) ||
	    cs35l43_cutoff_armed() || cs35l43_cutoff_latched() ||
	    atomic_read(&cs35l43_irq_error))
		return -ESTALE;
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++)
		WRITE_ONCE(cs35l43_amps[i]->protection->rested, true);
	cs35l43_ep1.bound = 0;
	return 0;
}

/* A start that failed: stop what it armed, else switch the pair off. */
static int cs35l43_start_failed(struct cs35l43_private *amp, struct cs35l43_transition *t, int ret)
{
	bool halted;

	cs35l43_pair.starting = false;
	scoped_guard(mutex, &cs35l43_pair.gate)
		halted = cs35l43_pair.halted;
	/* Only a step refused by a controlled stop is no fault. */
	if (ret == -ECANCELED && cs35l43_pair.cancelled &&
	    (halted || cs35l43_stop_requested())) {
		if (t->armed)
			cs35l43_cutoff_stopping(CS35L43_STOP_NS);
		ret = 0;
	}
	/* An EP1 check found the end of the data: a controlled stop as well. */
	if (ret == -ESTRPIPE && cs35l43_pair.ended) {
		cs35l43_stream_halt(NULL);
		ret = 0;
	}
	if (t->armed)
		return cs35l43_stream_stop(amp, ret);
	ret = cs35l43_pair_off(amp, ret);
	if (!ret && cs35l43_pair.played) {
		/*
		 * A cold L-only stop leaves different histories. Leave them
		 * untouched: pair_history refuses before either next PLAY.
		 */
		if (cs35l43_pair.played == 3 || cs35l43_pair.was_warm)
			ret = cs35l43_abort_finish();
		if (ret) {
			cs35l43_prot_error(cs35l43_amps[0]->protection, ret);
			cs35l43_prot_error(cs35l43_amps[1]->protection, ret);
		}
	}
	cs35l43_ep1_unbind();
	scoped_guard(mutex, &cs35l43_pair.setup)
		cs35l43_pair.active = false;
	return ret;
}

/* Look at the reading again a little later; clock_work does it. */
static void cs35l43_clock_look(struct cs35l43_private *amp, u64 now)
{
	lockdep_assert_held(&cs35l43_pair_lock);
	amp->clock_pending = true;
	hrtimer_start(&amp->clock_timer, ns_to_ktime(now + CS35L43_CLOCK_LOOK_NS),
		      HRTIMER_MODE_ABS);
}

/*
 * Refused for want of a steady reading, before the first command to a DSP and
 * before the arm: nothing has changed at the pair, so no fault and no latch.
 * The left amp, which every start needs, loses its clock point. If the reading
 * may still become steady it can get a new one, until a limit that is set once
 * per stream, as the request may come long after the clock edge. Else this
 * stream stays silent.
 */
static int cs35l43_start_refused(int ret)
{
	struct cs35l43_private *l = cs35l43_amps[0];
	u64 now = ktime_get_boottime_ns();

	lockdep_assert_held(&cs35l43_pair_lock);
	cs35l43_pair.starting = false;
	scoped_guard(mutex, &cs35l43_pair.setup)
		cs35l43_pair.active = false;
	l->clock_ready = false;
	if (ret == -ECANCELED && cs35l43_pair.cancelled && cs35l43_stop_requested())
		return 0;
	if (ret != -EAGAIN)
		return ret;
	dev_dbg(l->dev, "EP1 reading not steady before the start, looking again\n");
	if (!l->clock_again)
		l->clock_last = now + CS35L43_CLOCK_LAST_NS;
	l->clock_again = true;
	cs35l43_clock_look(l, now);
	return 0;
}

/*
 * Finish both prechecks before binding EP1. Reserve half the read age
 * for the writes, but never assume that the first SPI transfer was fast.
 * Halt can win before the pair or after R, not between the two writes.
 */
static int cs35l43_play_cold(bool *refused)
{
	struct cs35l43_private *l = cs35l43_amps[0], *r = cs35l43_amps[1];
	int ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	lockdep_assert_held(&cs35l43_pair.gate);
	ret = cs35l43_stream_valid(U64_MAX);
	if (ret)
		return ret;
	ret = cs35l43_ep1_ready(l, true, CS35L43_EP1_READ_NS / 2);
	if (ret) {
		*refused = true;
		return ret;
	}
	ret = prot_send_play(l);
	if (ret)
		return ret;
	cs35l43_pair.played = BIT(0);
	ret = cs35l43_reset_ready() ?: cs35l43_stream_valid(U64_MAX) ?:
	      cs35l43_ep1_check() ?: prot_send_play(r);
	if (!ret)
		cs35l43_pair.played |= BIT(1);
	return ret;
}

static int cs35l43_cold_pair(bool *refused)
{
	struct cs35l43_private *l = cs35l43_amps[0], *r = cs35l43_amps[1];
	int ret;

	ret = prot_prepare_play(l) ?: prot_prepare_play(r) ?:
	      cs35l43_stream_levels(l, false) ?: cs35l43_stream_levels(r, false);
	if (ret)
		return ret;
	ret = cs35l43_reset_ready();
	if (ret)
		return ret;
	ret = cs35l43_stream_step(cs35l43_stop_before_arm() ?: cs35l43_play_cold(refused));
	if (ret)
		return ret;

	/* Both mailboxes must answer before writing either media delta. */
	usleep_range(2000, 2200);
	ret = prot_play_reply(l) ?: prot_play_reply(r);
	if (ret)
		return ret;
	ret = prot_apply_play(l);
	l->protection->status.result = ret;
	if (ret)
		return ret;
	ret = prot_apply_play(r);
	r->protection->status.result = ret;
	return ret;
}

/*
 * Both sides requested, both clock points reached, nothing playing. Never
 * hold the controls or DAPM locks for a stream of unbounded length: the
 * level puts refuse from here until the verified stop, and the guard
 * checks route and levels on every tick.
 */
static int cs35l43_stream_start(struct cs35l43_private *amp)
{
	struct cs35l43_private *l = cs35l43_amps[0], *r = cs35l43_amps[1];
	struct cs35l43_transition *t = cs35l43_transition_init(&transitions.start);
	u64 gen = atomic64_read(&cs35l43_generation);
	int i, ret = 0;

	lockdep_assert_held(&cs35l43_pair_lock);
	scoped_guard(mutex, &cs35l43_pair.setup) {
		if (cs35l43_pair.active || cs35l43_pair.puts || cs35l43_cutoff_latched())
			return cs35l43_pair_off(amp, -EBUSY);
		cs35l43_pair.active = true;
	}
	cs35l43_pair.gen = gen;
	cs35l43_pair.ticks = 0;
	atomic_set(&cs35l43_pair.missed, 0);
	cs35l43_pair.starting = true;
	cs35l43_pair.played = 0;
	cs35l43_pair.cancelled = false;
	cs35l43_pair.ended = false;
	for (i = 0; !ret && i < ARRAY_SIZE(cs35l43_amps); i++)
		ret = cs35l43_stream_levels(cs35l43_amps[i], false) ?:
		      cs35l43_tdm_check(cs35l43_amps[i], i);
	ret = ret ?: cs35l43_pair_history();
	if (!ret && cs35l43_pair.was_warm) {
		ret = prot_prepare_play(l) ?: prot_prepare_play(r) ?:
		      cs35l43_stream_valid(U64_MAX);
		if (!ret) {
			ret = cs35l43_ep1_steady(l, true);
			if (ret)
				return cs35l43_start_refused(ret);
		}
	} else if (!ret) {
		bool refused = false;

		ret = cs35l43_cold_pair(&refused);
		if (refused)
			return cs35l43_start_refused(ret);
	}
	/* A stop during the replies must win before looking at EP1 again. */
	if (!ret)
		ret = cs35l43_stream_step(cs35l43_stop_before_arm());
	if (!ret)
		ret = cs35l43_stream_power(t, gen);
	if (!ret) {
		dev_dbg(amp->dev, "speaker stream on generation=%llu\n", gen);
		return 0;
	}
	return cs35l43_start_failed(amp, t, ret);
}

/*
 * Once everything a start needs is there, it is left to the start work:
 * the last condition may come from a clock point or from a DAPM event, in
 * any thread. Nobody waits for the work under cs35l43_pair_lock, which it takes.
 *
 * Nothing is queued after a halt, which a new stream alone clears, and a
 * stop runs behind whatever was queued before it: no start is left then.
 * Queued twice the work finds the stream active.
 */
static int cs35l43_start_queue(void)
{
	lockdep_assert_held(&cs35l43_pair_lock);
	guard(mutex)(&cs35l43_pair.gate);
	if (cs35l43_pair.halted)
		return 0;
	cs35l43_pair.start_gen = atomic64_read(&cs35l43_generation);
	kthread_queue_work(cs35l43_pair.starter, &cs35l43_pair.start);
	return 0;
}

/*
 * Every change of a request or a clock point: stop the pair unless this side
 * has both, else have it started once both sides do. Only the start work
 * passes @start.
 */
static int cs35l43_amp_sync(struct cs35l43_private *amp, bool start)
{
	struct cs35l43_private *a;
	int i;

	lockdep_assert_held(&cs35l43_pair_lock);
	if (!amp->amp_requested || !amp->clock_ready)
		return cs35l43_pair_stop(amp, 0);
	/* A speaker stream is checked by its guard alone, without the 5 s bound. */
	if (cs35l43_pair.active)
		return 0;

	/* Both delayed clock workers and both DAPM requests must agree. */
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		a = cs35l43_amps[i];
		if (!a || !a->component || prot_preloaded(a->protection))
			return cs35l43_pair_stop(amp, -ENODEV);
		if (!a->amp_requested || !a->clock_ready)
			return 0;
	}
	if (cs35l43_amps[0]->protection->playing != cs35l43_amps[1]->protection->playing)
		return cs35l43_pair_stop(amp, -EIO);

	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		a = cs35l43_amps[i];
		if (a->amp_powered != a->protection->playing || prot_power(a) || prot_route(a))
			return cs35l43_pair_stop(amp, -EIO);
	}
	if (amp->protection->playing)
		return cs35l43_pair_stop(amp, -EALREADY);
	return start ? cs35l43_stream_start(amp) : cs35l43_start_queue();
}

/*
 * All may have changed since it was queued: another stream, a request or
 * clock point gone, a halt or a removed amp leave nothing to start, and
 * whoever did that stopped the pair. cs35l43_amp_sync() checks the rest
 * again. The system does not sleep over a running TDM clock; a work that is
 * still queued when it does returns here.
 */
static void cs35l43_start_work(struct kthread_work *work)
{
	struct cs35l43_private *amp;
	int ret;

	guard(mutex)(&cs35l43_pair_lock);
	amp = cs35l43_amps[0];
	if (prot_sleeping() || !amp || !amp->amp_requested || !amp->clock_ready ||
	    cs35l43_pair.start_gen != atomic64_read(&cs35l43_generation))
		return;
	scoped_guard(mutex, &cs35l43_pair.gate)
		if (cs35l43_pair.halted)
			return;
	ret = cs35l43_amp_sync(amp, true);
	if (ret)
		dev_err(amp->dev, "delayed digital check failed: %d\n", ret);
}

/*
 * The halt at once and in the caller: it must not wait behind a start that
 * still runs on the thread, and that start ends at it. The caller may hold
 * the PCM and DAPM locks, which the stop never takes, but none of this
 * file's. Never called from the thread itself: a start that fails stops its
 * pair in place, as a fault does wherever it is found.
 */
static int cs35l43_stop_run(struct cs35l43_private *amp, kthread_work_func_t fn)
{
	struct cs35l43_stop stop = { .amp = amp };

	kthread_init_work(&stop.work, fn);
	cs35l43_stream_halt(&stop);
	kthread_flush_work(&stop.work);
	return stop.ret;
}

static struct cs35l43_stop *cs35l43_stop_enter(struct kthread_work *work)
{
	struct cs35l43_stop *stop = container_of(work, struct cs35l43_stop, work);

	cs35l43_stream_drain();
	return stop;
}

/* The stop of a stream that ended before its card stopped it. */
static void cs35l43_end_work(struct kthread_work *work)
{
	struct cs35l43_stop *stop = cs35l43_stop_enter(work);

	guard(mutex)(&cs35l43_pair_lock);
	if (cs35l43_pair.active && cs35l43_amps[0])
		stop->ret = cs35l43_pair_stop(cs35l43_amps[0], 0);
}

/*
 * Once per stream, from the card's reader or the guard work; never waits. The
 * card's own stop waits for both and for whatever is queued on the thread, so
 * a new stream only comes behind this stop.
 */
static void cs35l43_ep1_end(void)
{
	scoped_guard(raw_spinlock_irqsave, &cs35l43_ep1.lock) {
		if (cs35l43_ep1.end_sent)
			return;
		cs35l43_ep1.end_sent = true;
	}
	cs35l43_stream_halt(&cs35l43_end);
}

static int cs35l43_request(struct cs35l43_private *amp, int event)
{
	guard(mutex)(&cs35l43_pair_lock);
	if (prot_sleeping())
		return -EBUSY;
	amp->amp_requested = event == SND_SOC_DAPM_POST_PMU;
	return cs35l43_amp_sync(amp, false);
}

static void cs35l43_request_stop_work(struct kthread_work *work)
{
	struct cs35l43_stop *stop = cs35l43_stop_enter(work);

	stop->ret = cs35l43_request(stop->amp, SND_SOC_DAPM_POST_PMD);
}

static int cs35l43_main_amp_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct cs35l43_private *cs35l43 = snd_soc_component_get_drvdata(component);

	if (event == SND_SOC_DAPM_POST_PMU)
		return cs35l43_request(cs35l43, event);
	return cs35l43_stop_run(cs35l43, cs35l43_request_stop_work);
}

/* This amp still holds its slot of the pair (cs35l43_pair_lock). */
static bool cs35l43_member(struct cs35l43_private *amp)
{
	unsigned int side = spi_get_chipselect(amp->protection->spi, 0);

	lockdep_assert_held(&cs35l43_pair_lock);
	return side < ARRAY_SIZE(cs35l43_amps) && cs35l43_amps[side] == amp;
}

/*
 * The clock point is reached once the AoC reads EP1 steadily. It is looked at
 * from a timer, not waited for in a thread: a stop runs on the start thread
 * and must not queue up behind a wait, and it cancels the timer at once. The
 * timer only queues the work, which takes cs35l43_pair_lock.
 */
static enum hrtimer_restart cs35l43_clock_fire(struct hrtimer *timer)
{
	struct cs35l43_private *cs35l43 = container_of(timer, struct cs35l43_private,
						      clock_timer);

	queue_work(system_highpri_wq, &cs35l43->clock_work);
	return HRTIMER_NORESTART;
}

static void cs35l43_clock_work(struct work_struct *work)
{
	struct cs35l43_private *cs35l43 = container_of(work, struct cs35l43_private,
						      clock_work);
	bool halted;
	u64 now;
	int ret;

	guard(mutex)(&cs35l43_pair_lock);
	if (prot_sleeping())
		return;
	/* A stop, a leave or the protection teardown invalidated this clock point. */
	if (!cs35l43->clock_pending || cs35l43->clock_stopping || !cs35l43_member(cs35l43))
		return;
	/*
	 * The card stops one side after the other, and the first one's stop ends
	 * the generation for both: nothing starts after a halt, and the other
	 * side's clock point is no fault.
	 */
	scoped_guard(mutex, &cs35l43_pair.gate)
		halted = cs35l43_pair.halted;
	if (halted) {
		cs35l43->clock_pending = false;
		return;
	}
	now = ktime_get_boottime_ns();
	if (cs35l43->protection->epoch != atomic64_read(&cs35l43_generation)) {
		cs35l43->clock_pending = false;
		cs35l43->clock_ready = false;
		cs35l43_pair_off(cs35l43, -ECANCELED);
		return;
	}
	ret = cs35l43_ep1_steady(cs35l43, false);
	if (now >= cs35l43->clock_last) {
		ret = ret ?: -ETIMEDOUT;
	} else if (ret == -EAGAIN) {
		cs35l43_clock_look(cs35l43, now);
		return;
	}
	cs35l43->clock_pending = false;
	if (ret) {
		/* Nothing was sent to the pair: this stream stays silent, no more. */
		dev_err(cs35l43->dev, "EP1 reading not steady after the clock edge: %d, not started\n",
			ret);
		return;
	}
	cs35l43->clock_steady = now;
	cs35l43->clock_ready = true;
	ret = cs35l43_amp_sync(cs35l43, false);
	if (ret)
		dev_err(cs35l43->dev, "delayed digital check failed: %d\n", ret);
}

static void cs35l43_clock_stop_work(struct kthread_work *work)
{
	struct cs35l43_stop *stop = cs35l43_stop_enter(work);
	struct cs35l43_private *amp = stop->amp;

	/*
	 * A speaker stream stops below. Without one nothing is armed; firing then
	 * only covers a cutoff armed against that.
	 */
	if (!READ_ONCE(cs35l43_pair.active))
		cs35l43_cutoff_fire("clock stop");
	/*
	 * The generation only now, as a guard sample checks it, and under the
	 * lock: the other side's clock work sees it together with the halt.
	 * Invalidate first: no clock point until both cancels returned.
	 */
	scoped_guard(mutex, &cs35l43_pair_lock) {
		atomic64_inc(&cs35l43_generation);
		amp->clock_stopping = true;
		amp->clock_pending = false;
	}
	/* The timer first: a late expiry cannot queue the work again. */
	hrtimer_cancel(&amp->clock_timer);
	cancel_work_sync(&amp->clock_work);

	guard(mutex)(&cs35l43_pair_lock);
	amp->clock_stopping = false;
	amp->protection->tdm_running = false;
	if (prot_sleeping())
		return;
	amp->clock_ready = false;
	stop->ret = cs35l43_pair_stop(amp, 0);
}

/* The FE serializes clock edges. Never wait for work holding cs35l43_pair_lock. */
int cs35l43_set_tdm_clock(struct snd_soc_component *component, bool running)
{
	struct cs35l43_private *cs35l43 = snd_soc_component_get_drvdata(component);

	if (!running)
		return cs35l43_stop_run(cs35l43, cs35l43_clock_stop_work);

	guard(mutex)(&cs35l43_pair_lock);
	if (prot_sleeping())
		return -EBUSY;
	if (!cs35l43->protection->initialized || cs35l43->protection->error ||
	    !cs35l43->component || cs35l43->amp_powered || cs35l43->clock_ready)
		return cs35l43_pair_off(cs35l43, -EBUSY);
	/* Only a member of a complete pair, with no clock point outstanding. */
	if (!cs35l43_member(cs35l43) || !cs35l43_amps[0] || !cs35l43_amps[1] ||
	    cs35l43->clock_stopping || cs35l43->clock_pending ||
	    hrtimer_active(&cs35l43->clock_timer) || work_pending(&cs35l43->clock_work))
		return cs35l43_pair_off(cs35l43, -EBUSY);

	if (cs35l43->protection->playing || cs35l43_cutoff_latched())
		return cs35l43_pair_off(cs35l43, -EBUSY);
	/* A new stream: the attempts of the previous one do not carry over. */
	cs35l43->protection->play_attempted = false;
	cs35l43->protection->pause_attempted = false;
	/* A new stream: its own stop. */
	if (!cs35l43_amps[0]->clock_pending && !cs35l43_amps[1]->clock_pending &&
	    !cs35l43_pair.active) {
		scoped_guard(mutex, &cs35l43_pair.gate)
			WRITE_ONCE(cs35l43_pair.halted, false);
	}
	cs35l43->protection->epoch = atomic64_read(&cs35l43_generation);
	scoped_guard(raw_spinlock_irqsave, &cs35l43_ep1.lock) {
		cs35l43->clock_epoch = cs35l43_ep1.epoch;
		cs35l43->clock_edge = ktime_get_boottime_ns();
		cs35l43_ep1.edge = cs35l43->clock_edge;
		cs35l43_ep1.clocks |= cs35l43_left(cs35l43) ? BIT(0) : BIT(1);
	}
	cs35l43->clock_last = cs35l43->clock_edge + CS35L43_CLOCK_LAST_NS;
	cs35l43->clock_again = false;
	cs35l43->clock_steady = 0;
	/* Cover the interval before clock_work acquires cs35l43_pair_lock. */
	cs35l43->protection->tdm_running = true;
	/* No PLL lock claim with GLOBAL clear. */
	cs35l43_clock_look(cs35l43, cs35l43->clock_edge);
	return 0;
}
EXPORT_SYMBOL_GPL(cs35l43_set_tdm_clock);

static const struct snd_soc_dapm_widget cs35l43_dapm_widgets[] = {
	SND_SOC_DAPM_OUT_DRV_E("Main AMP", SND_SOC_NOPM, 0, 0, NULL, 0,
			cs35l43_main_amp_event,
			SND_SOC_DAPM_POST_PMD |	SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_OUTPUT("SPK"),

	SND_SOC_DAPM_SPK("DSP1 Preload", NULL),
	SND_SOC_DAPM_SUPPLY_S("DSP1 Preloader", 100,
				SND_SOC_NOPM, 0, 0, cs35l43_dsp_preload_ev,
				SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU |
				SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUT_DRV_E("DSP1", SND_SOC_NOPM, 0, 0, NULL, 0,
				cs35l43_dsp_audio_ev, SND_SOC_DAPM_POST_PMU |
				SND_SOC_DAPM_PRE_PMD),

	SND_SOC_DAPM_AIF_IN("ASPRX1", NULL, 0, CS35L43_ASP_ENABLES1,
					CS35L43_ASP_RX1_EN_SHIFT, 0),
	SND_SOC_DAPM_AIF_IN("ASPRX2", NULL, 0, CS35L43_ASP_ENABLES1,
					CS35L43_ASP_RX2_EN_SHIFT, 0),
	SND_SOC_DAPM_AIF_IN("ASPRX3", NULL, 0, CS35L43_ASP_ENABLES1,
					CS35L43_ASP_RX3_EN_SHIFT, 0),
	SND_SOC_DAPM_AIF_OUT("ASPTX1", NULL, 0, CS35L43_ASP_ENABLES1,
					CS35L43_ASP_TX1_EN_SHIFT, 0),
	SND_SOC_DAPM_AIF_OUT("ASPTX2", NULL, 0, CS35L43_ASP_ENABLES1,
					CS35L43_ASP_TX2_EN_SHIFT, 0),
	SND_SOC_DAPM_AIF_OUT("ASPTX3", NULL, 0, CS35L43_ASP_ENABLES1,
					CS35L43_ASP_TX3_EN_SHIFT, 0),
	SND_SOC_DAPM_AIF_OUT("ASPTX4", NULL, 0, CS35L43_ASP_ENABLES1,
					CS35L43_ASP_TX4_EN_SHIFT, 0),

	SND_SOC_DAPM_MUX("ASP TX1 Source", SND_SOC_NOPM, 0, 0, &asp_tx1_mux),
	SND_SOC_DAPM_MUX("ASP TX2 Source", SND_SOC_NOPM, 0, 0, &asp_tx2_mux),
	SND_SOC_DAPM_MUX("ASP TX3 Source", SND_SOC_NOPM, 0, 0, &asp_tx3_mux),
	SND_SOC_DAPM_MUX("ASP TX4 Source", SND_SOC_NOPM, 0, 0, &asp_tx4_mux),
	SND_SOC_DAPM_MUX("DSP RX1 Source", SND_SOC_NOPM, 0, 0, &dsp_rx1_mux),
	SND_SOC_DAPM_MUX("DSP RX2 Source", SND_SOC_NOPM, 0, 0, &dsp_rx2_mux),
	SND_SOC_DAPM_MUX("DSP RX3 Source", SND_SOC_NOPM, 0, 0, &dsp_rx3_mux),
	SND_SOC_DAPM_MUX("PCM Source", SND_SOC_NOPM, 0, 0, &dacpcm_mux),
	SND_SOC_DAPM_MUX("High Rate PCM Source", SND_SOC_NOPM, 0, 0, &dacpcm2_mux),
	SND_SOC_DAPM_MUX("Ultrasonic Mode", SND_SOC_NOPM, 0, 0, &ultra_mux),

	SND_SOC_DAPM_ADC("VMON ADC", NULL, CS35L43_BLOCK_ENABLES,
					CS35L43_VMON_EN_SHIFT, 0),
	SND_SOC_DAPM_ADC("IMON ADC", NULL, CS35L43_BLOCK_ENABLES,
					CS35L43_IMON_EN_SHIFT, 0),
	SND_SOC_DAPM_ADC("VPMON ADC", NULL, CS35L43_BLOCK_ENABLES,
					CS35L43_VPMON_EN_SHIFT, 0),
	SND_SOC_DAPM_ADC("VBSTMON ADC", NULL, CS35L43_BLOCK_ENABLES,
					CS35L43_VBSTMON_EN_SHIFT, 0),
	SND_SOC_DAPM_ADC("TEMPMON ADC", NULL, CS35L43_BLOCK_ENABLES,
					CS35L43_TEMPMON_EN_SHIFT, 0),
	SND_SOC_DAPM_SWITCH("AMP Enable", SND_SOC_NOPM, 0, 1, &amp_enable_ctrl),
};

static const struct snd_soc_dapm_route cs35l43_audio_map[] = {
	{ "DSP1", NULL, "DSP1 Preloader" },
	{ "DSP1 Preload", NULL, "DSP1 Preloader" },

	{"DSP1", NULL, "DSP RX1 Source"},
	{"DSP1", NULL, "DSP RX2 Source"},
	{"DSP1", NULL, "DSP RX3 Source"},

	{"PCM Source", "ASPRX1", "ASPRX1"},
	{"PCM Source", "ASPRX2", "ASPRX2"},
	{"PCM Source", "ASPRX3", "ASPRX3"},
	{"PCM Source", "DSP", "DSP1"},
	{"PCM Source", "DSP FS2", "DSP1"},
	{"High Rate PCM Source", "ASPRX1", "ASPRX1"},
	{"High Rate PCM Source", "ASPRX2", "ASPRX2"},
	{"High Rate PCM Source", "ASPRX3", "ASPRX3"},
	{"High Rate PCM Source", "DSP", "DSP1"},
	{"High Rate PCM Source", "DSP FS2", "DSP1"},
	{"Ultrasonic Mode", "In Band", "High Rate PCM Source"},
	{"Ultrasonic Mode", "Out of Band", "High Rate PCM Source"},
	{"Main AMP", NULL, "Ultrasonic Mode"},
	{"Main AMP", NULL, "PCM Source"},
	{"SPK", NULL, "Main AMP"},

	{"ASP TX1 Source", "ASPRX1", "ASPRX1"},
	{"ASP TX2 Source", "ASPRX1", "ASPRX1"},
	{"ASP TX3 Source", "ASPRX1", "ASPRX1"},
	{"ASP TX4 Source", "ASPRX1", "ASPRX1"},
	{"DSP RX1 Source", "ASPRX1", "ASPRX1"},
	{"DSP RX2 Source", "ASPRX1", "ASPRX1"},
	{"DSP RX3 Source", "ASPRX1", "ASPRX1"},
	{"ASP TX1 Source", "ASPRX2", "ASPRX2"},
	{"ASP TX2 Source", "ASPRX2", "ASPRX2"},
	{"ASP TX3 Source", "ASPRX2", "ASPRX2"},
	{"ASP TX4 Source", "ASPRX2", "ASPRX2"},
	{"DSP RX1 Source", "ASPRX2", "ASPRX2"},
	{"DSP RX2 Source", "ASPRX2", "ASPRX2"},
	{"DSP RX3 Source", "ASPRX2", "ASPRX2"},
	{"ASP TX1 Source", "ASPRX3", "ASPRX3"},
	{"ASP TX2 Source", "ASPRX3", "ASPRX3"},
	{"ASP TX3 Source", "ASPRX3", "ASPRX3"},
	{"ASP TX4 Source", "ASPRX3", "ASPRX3"},
	{"DSP RX1 Source", "ASPRX3", "ASPRX3"},
	{"DSP RX2 Source", "ASPRX3", "ASPRX3"},
	{"DSP RX3 Source", "ASPRX3", "ASPRX3"},
	{"ASP TX1 Source", "VMON", "VMON ADC"},
	{"ASP TX2 Source", "VMON", "VMON ADC"},
	{"ASP TX3 Source", "VMON", "VMON ADC"},
	{"ASP TX4 Source", "VMON", "VMON ADC"},
	{"DSP RX1 Source", "VMON", "VMON ADC"},
	{"DSP RX2 Source", "VMON", "VMON ADC"},
	{"DSP RX3 Source", "VMON", "VMON ADC"},
	{"ASP TX1 Source", "VMON FS2", "VMON ADC"},
	{"ASP TX2 Source", "VMON FS2", "VMON ADC"},
	{"ASP TX3 Source", "VMON FS2", "VMON ADC"},
	{"ASP TX4 Source", "VMON FS2", "VMON ADC"},
	{"DSP RX1 Source", "VMON FS2", "VMON ADC"},
	{"DSP RX2 Source", "VMON FS2", "VMON ADC"},
	{"DSP RX3 Source", "VMON FS2", "VMON ADC"},
	{"ASP TX1 Source", "IMON", "IMON ADC"},
	{"ASP TX2 Source", "IMON", "IMON ADC"},
	{"ASP TX3 Source", "IMON", "IMON ADC"},
	{"ASP TX4 Source", "IMON", "IMON ADC"},
	{"DSP RX1 Source", "IMON", "IMON ADC"},
	{"DSP RX2 Source", "IMON", "IMON ADC"},
	{"DSP RX3 Source", "IMON", "IMON ADC"},
	{"ASP TX1 Source", "IMON FS2", "IMON ADC"},
	{"ASP TX2 Source", "IMON FS2", "IMON ADC"},
	{"ASP TX3 Source", "IMON FS2", "IMON ADC"},
	{"ASP TX4 Source", "IMON FS2", "IMON ADC"},
	{"DSP RX1 Source", "IMON FS2", "IMON ADC"},
	{"DSP RX2 Source", "IMON FS2", "IMON ADC"},
	{"DSP RX3 Source", "IMON FS2", "IMON ADC"},
	{"ASP TX1 Source", "VPMON", "VPMON ADC"},
	{"ASP TX2 Source", "VPMON", "VPMON ADC"},
	{"ASP TX3 Source", "VPMON", "VPMON ADC"},
	{"ASP TX4 Source", "VPMON", "VPMON ADC"},
	{"DSP RX1 Source", "VPMON", "VPMON ADC"},
	{"DSP RX2 Source", "VPMON", "VPMON ADC"},
	{"DSP RX3 Source", "VPMON", "VPMON ADC"},
	{"ASP TX1 Source", "VBSTMON", "VBSTMON ADC"},
	{"ASP TX2 Source", "VBSTMON", "VBSTMON ADC"},
	{"ASP TX3 Source", "VBSTMON", "VBSTMON ADC"},
	{"ASP TX4 Source", "VBSTMON", "VBSTMON ADC"},
	{"DSP RX1 Source", "VBSTMON", "VBSTMON ADC"},
	{"DSP RX2 Source", "VBSTMON", "VBSTMON ADC"},
	{"DSP RX3 Source", "VBSTMON", "VBSTMON ADC"},
	{"ASP TX1 Source", "DSP", "DSP1"},
	{"ASP TX2 Source", "DSP", "DSP1"},
	{"ASP TX3 Source", "DSP", "DSP1"},
	{"ASP TX4 Source", "DSP", "DSP1"},
	{"ASP TX1 Source", "DSP FS2", "DSP1"},
	{"ASP TX2 Source", "DSP FS2", "DSP1"},
	{"ASP TX3 Source", "DSP FS2", "DSP1"},
	{"ASP TX4 Source", "DSP FS2", "DSP1"},
	{"ASPTX1", NULL, "ASP TX1 Source"},
	{"ASPTX2", NULL, "ASP TX2 Source"},
	{"ASPTX3", NULL, "ASP TX3 Source"},
	{"ASPTX4", NULL, "ASP TX4 Source"},

	{"DSP1", NULL, "IMON ADC"},
	{"DSP1", NULL, "VMON ADC"},
	{"DSP1", NULL, "VBSTMON ADC"},
	{"DSP1", NULL, "VPMON ADC"},
	{"DSP1", NULL, "TEMPMON ADC"},

	{"AMP Enable", "Switch", "AMP Playback"},

	{"ASPRX1", NULL, "AMP Enable"},
	{"ASPRX2", NULL, "AMP Enable"},
	{"ASPRX3", NULL, "AMP Enable"},
	{"VMON ADC", NULL, "AMP Enable"},
	{"IMON ADC", NULL, "AMP Enable"},
	{"VPMON ADC", NULL, "AMP Enable"},
	{"VBSTMON ADC", NULL, "AMP Enable"},
	{"TEMPMON ADC", NULL, "AMP Enable"},
};

/* Called with cs35l43_irq_lock only. Record faults before waiting for
 * cs35l43_pair_lock, before any W1C and before logging or further bus reads.
 */
static int cs35l43_irq_sample(struct cs35l43_private *amp, u32 *status, u32 *masks)
{
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = regmap_read(amp->regmap, CS35L43_IRQ1_EINT_1 + 4 * i, &status[i]);
		if (ret)
			goto fault;
		if ((!i && (status[i] & GENMASK(29, 18))) ||
		    (i == 2 && (status[i] & 0x400c1)))
			cs35l43_irq_trip(-EIO);
		if (i == 1 && cs35l43_watch_unlock &&
		    (status[i] & CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK))
			cs35l43_irq_trip(-ENOLINK);

		ret = regmap_read(amp->regmap, CS35L43_IRQ1_MASK_1 + 4 * i, &masks[i]);
		if (ret)
			goto fault;
		if (!i && (status[i] & ~masks[i] & CS35L43_DSP_VIRTUAL2_MBOX_WR_EINT1_MASK))
			cs35l43_irq_trip(-EIO);
	}
	return 0;
fault:
	cs35l43_irq_trip(ret);
	return ret;
}

/*
 * Each interrupt normally has an empty peer. Require a burst of empty
 * samples from BOTH threads without a single claim, in either order.
 * Stop well before the IRQ core's spurious interrupt threshold.
 */
static bool cs35l43_irq_storm(unsigned int side, bool pending, u64 now)
{
	static struct {
		u64 time[8];
		unsigned int next;
		unsigned int count;
	} empty[2];
	unsigned int i;

	lockdep_assert_held(&cs35l43_irq_lock);
	if (pending) {
		memset(empty, 0, sizeof(empty));
		return false;
	}
	if (side >= ARRAY_SIZE(empty))
		return false;
	empty[side].time[empty[side].next++] = now;
	if (empty[side].next == ARRAY_SIZE(empty[side].time))
		empty[side].next = 0;
	if (empty[side].count < ARRAY_SIZE(empty[side].time))
		empty[side].count++;
	for (i = 0; i < ARRAY_SIZE(empty); i++) {
		if (empty[i].count < ARRAY_SIZE(empty[i].time) ||
		    now - empty[i].time[empty[i].next] >= 100 * NSEC_PER_MSEC)
			return false;
	}
	return true;
}

static irqreturn_t cs35l43_irq(int irq, void *data)
{
	struct cs35l43_private *cs35l43 = data;
	unsigned int status[3], masks[3];
	int ret = IRQ_NONE, err;
	bool inhibit, pending = false;

	/* The other codec can still assert the shared line. */
	if (READ_ONCE(cs35l43->protection->sleep_prepared) || cs35l43_cutoff_latched())
		return IRQ_NONE;

	scoped_guard(mutex, &cs35l43_irq_lock) {
		err = cs35l43_irq_sample(cs35l43, status, masks);
		if (!err) {
			unsigned int side = spi_get_chipselect(cs35l43->protection->spi, 0);

			pending = (status[0] & ~masks[0]) || (status[1] & ~masks[1]) ||
				  (status[2] & ~masks[2]);
			if (cs35l43_irq_storm(side, pending, ktime_get_boottime_ns()) &&
			    !atomic_read(&cs35l43_irq_error)) {
				cs35l43_irq_trip(-ENXIO);
				dev_err(cs35l43->dev, "shared IRQ repeatedly unclaimed\n");
			}
		}
		inhibit = atomic_read(&cs35l43_irq_error);
	}
	if (inhibit)
		cs35l43_inhibit(cs35l43);
	if (err)
		goto done;
	if (status[2] & 0x400c1)
		dev_err_ratelimited(cs35l43->dev, "protection fault EINT3=%#x\n",
				    status[2] & 0x400c1);

	/* Check to see if unmasked bits are active */
	if (!pending) {
		ret = IRQ_NONE;
		goto done;
	}

	/* Keep Safe-Mode latched until the next hardware reset. */
	if (status[0] & GENMASK(29, 18)) {
		dev_err(cs35l43->dev, "amplifier protection fault\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_1,
			     status[0] & GENMASK(29, 18));
	}

	if (status[0] & CS35L43_WKSRC_STATUS_ANY_EINT1_MASK ||
		status[0] & CS35L43_WKSRC_STATUS6_EINT1_MASK) {
		dev_dbg(cs35l43->dev, "Wakeup INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_1,
				CS35L43_WKSRC_STATUS_ANY_EINT1_MASK);
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_1,
				CS35L43_WKSRC_STATUS6_EINT1_MASK);
	}

	if (status[0] & ~masks[0] & CS35L43_DSP_VIRTUAL2_MBOX_WR_EINT1_MASK) {
		dev_dbg(cs35l43->dev, "Received Mailbox INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_1,
				CS35L43_DSP_VIRTUAL2_MBOX_WR_EINT1_MASK);
		queue_work(cs35l43->mbox_wq, &cs35l43->mbox_work);
	}

	if (status[1] & CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK) {
		dev_dbg(cs35l43->dev, "PLL Unlock INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_2,
				CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK);
	}

	if (status[1] & CS35L43_PLL_LOCK_EINT1_MASK) {
		dev_dbg(cs35l43->dev, "PLL Lock INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_2,
				CS35L43_PLL_LOCK_EINT1_MASK);
	}

	if (status[2] & CS35L43_DSP1_NMI_ERR_EINT1_MASK) {
		dev_err(cs35l43->dev, "NMI Error INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_3,
				CS35L43_DSP1_NMI_ERR_EINT1_MASK);
		queue_work(cs35l43->err_wq, &cs35l43->err_work);
	}

	if (status[2] & CS35L43_DSP1_MPU_ERR_EINT1_MASK) {
		dev_err(cs35l43->dev, "MPU Error INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_3,
				CS35L43_DSP1_MPU_ERR_EINT1_MASK);
		queue_work(cs35l43->err_wq, &cs35l43->err_work);
	}

	if (status[2] & CS35L43_DSP1_STRM_ARB_ERR_EINT1_MASK) {
		dev_err(cs35l43->dev, "Stream Arb Error INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_3,
				CS35L43_DSP1_STRM_ARB_ERR_EINT1_MASK);
		queue_work(cs35l43->err_wq, &cs35l43->err_work);
	}

	ret = IRQ_HANDLED;

done:

	return ret;
}

static int cs35l43_get_clk_config(int freq)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cs35l43_pll_sysclk); i++) {
		if (cs35l43_pll_sysclk[i].freq == freq)
			return cs35l43_pll_sysclk[i].clk_cfg;
	}

	return -EINVAL;
}
static int cs35l43_get_fs_mon_config_index(int freq)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(cs35l43_fs_mon); i++) {
		if (cs35l43_fs_mon[i].freq == freq)
			return i;
	}

	return -EINVAL;
}

static int cs35l43_component_set_sysclk(struct snd_soc_component *component,
					int clk_id, int source, unsigned int freq, int dir)
{
	struct cs35l43_private *amp = snd_soc_component_get_drvdata(component);
	struct cs35l43_protection *p = amp->protection;
	unsigned int fs1 = 18, fs2 = 33;
	int cfg, index, ret;

	/* only uses the external BCLK input. */
	if (clk_id || source || dir != SND_SOC_CLOCK_IN || !freq)
		return -EINVAL;
	cfg = cs35l43_get_clk_config(freq);
	if (cfg < 0)
		return cfg;

	if (freq <= 6000000) {
		index = cs35l43_get_fs_mon_config_index(freq);
		if (index < 0)
			return index;
		fs1 = cs35l43_fs_mon[index].fs1;
		fs2 = cs35l43_fs_mon[index].fs2;
	}

	guard(mutex)(&cs35l43_pair_lock);
	if (prot_sleeping())
		return -EBUSY;
	ret = prot_preloaded(p);
	if (ret)
		return ret;
	if (p->playing || amp->clock_ready || amp->amp_powered ||
	    amp->hibernate_state == CS35L43_HIBERNATE_STANDBY)
		return cs35l43_pair_off(amp, -EBUSY);

	/* Setting the BCLK rate does not establish PLL lock. Keep the
	 * conservative SPI limit restored at the end of cold preload.
	 */
	if (p->spi->max_speed_hz != CS35L43_SPI_MAX_FREQ_NO_PLL)
		return cs35l43_pair_off(amp, -ERANGE);

	ret = cs35l43_tdm_expect(amp, "sysclk", CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ?:
	      cs35l43_tdm_expect(amp, "sysclk", CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0) ?:
	      cs35l43_tdm_clocks(amp, "sysclk", 0, 0) ?:
	      cs35l43_pll_config(amp, cfg, fs1 | (fs2 << CS35L43_FS2_START_WINDOW_SHIFT));
	if (ret)
		return ret;

	amp->extclk_cfg = cfg;
	amp->clk_id = clk_id;
	return 0;
}

static int cs35l43_component_write(struct snd_soc_component *component,
				unsigned int reg, unsigned int val)
{
	struct cs35l43_private *cs35l43 =
				snd_soc_component_get_drvdata(component);
	int ret = 0;

	mutex_lock(&cs35l43->hb_lock);
	ret = regmap_write(cs35l43->regmap, reg, val);
	mutex_unlock(&cs35l43->hb_lock);

	return ret;
}

static unsigned int cs35l43_component_read(struct snd_soc_component *component,
				unsigned int reg)
{
	struct cs35l43_private *cs35l43 =
				snd_soc_component_get_drvdata(component);
	unsigned int val;

	regmap_read(cs35l43->regmap, reg, &val);

	return val;
}

static int cs35l43_irq_gpio_config(struct cs35l43_private *amp)
{
	u32 value = CS35L43_GP2_CTRL_OPEN_DRAIN_ACTV_LO << CS35L43_GP2_CTRL_SHIFT;
	int ret;

	ret = regmap_update_bits(amp->regmap, CS35L43_GPIO_PAD_CONTROL,
				 CS35L43_GP2_CTRL_MASK, value);
	if (ret)
		return ret;
	return cs35l43_prot_expect(amp->regmap, CS35L43_GPIO_PAD_CONTROL,
			   CS35L43_GP2_CTRL_MASK, value);
}

static int cs35l43_set_pdata(struct cs35l43_private *amp)
{
	const struct cs35l43_platform_data *pd = &amp->pdata;
	const struct {
		u32 reg;
		u32 mask;
		u32 setting;
	} fields[] = {
		{ CS35L43_VBST_CTL_1, CS35L43_BST_CTL_MASK, pd->bst_vctrl },
		{ CS35L43_VBST_CTL_2, CS35L43_BST_CTL_SEL_MASK,
		  pd->classh_disable ? CS35L43_VALID_PDATA : 0 },
		{ CS35L43_VBST_CTL_2, CS35L43_BST_CTL_LIM_EN_MASK,
		  !pd->classh_disable && pd->bst_vctrl },
		{ CS35L43_MIXER_NGATE_CH1_CFG, CS35L43_AUX_NGATE_CH1_EN_MASK,
		  pd->dsp_ng_enable },
		{ CS35L43_MIXER_NGATE_CH2_CFG, CS35L43_AUX_NGATE_CH2_EN_MASK,
		  pd->dsp_ng_enable },
		{ CS35L43_MIXER_NGATE_CH1_CFG, CS35L43_AUX_NGATE_CH1_THR_MASK,
		  pd->dsp_ng_enable ? pd->dsp_ng_pcm_thld : 0 },
		{ CS35L43_MIXER_NGATE_CH2_CFG, CS35L43_AUX_NGATE_CH2_THR_MASK,
		  pd->dsp_ng_enable ? pd->dsp_ng_pcm_thld : 0 },
		{ CS35L43_MIXER_NGATE_CH1_CFG, CS35L43_AUX_NGATE_CH1_HOLD_MASK,
		  pd->dsp_ng_enable ? pd->dsp_ng_delay : 0 },
		{ CS35L43_MIXER_NGATE_CH2_CFG, CS35L43_AUX_NGATE_CH2_HOLD_MASK,
		  pd->dsp_ng_enable ? pd->dsp_ng_delay : 0 },
		{ CS35L43_ASP_CONTROL3, CS35L41_ASP_DOUT_HIZ_CTRL_MASK, pd->asp_sdout_hiz },
		{ CS35L43_NG_CONFIG, CS35L43_NG_EN_SEL_MASK, pd->hw_ng_sel },
		{ CS35L43_NG_CONFIG, CS35L43_NG_PCM_THLD_MASK, pd->hw_ng_thld },
		{ CS35L43_NG_CONFIG, CS35L43_NG_DELAY_MASK, pd->hw_ng_delay },
		{ CS35L43_VPBR_CONFIG, CS35L43_VPBR_REL_RATE_MASK, pd->vpbr_rel_rate },
		{ CS35L43_VPBR_CONFIG, CS35L43_VPBR_WAIT_MASK, pd->vpbr_wait },
		{ CS35L43_VPBR_CONFIG, CS35L43_VPBR_ATK_RATE_MASK, pd->vpbr_atk_rate },
		{ CS35L43_VPBR_CONFIG, CS35L43_VPBR_ATK_VOL_MASK, pd->vpbr_atk_vol },
		{ CS35L43_VPBR_CONFIG, CS35L43_VPBR_MAX_ATT_MASK, pd->vpbr_max_att },
		{ CS35L43_VPBR_CONFIG, CS35L43_VPBR_THLD1_MASK, pd->vpbr_thld },
		{ CS35L43_BLOCK_ENABLES2, CS35L43_VPBR_EN_MASK, pd->vpbr_enable },
	};
	unsigned int i;
	int ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		u32 mask = fields[i].mask;
		u32 value = fields[i].setting & ~CS35L43_VALID_PDATA;

		if (value > (mask >> __ffs(mask)))
			return -ERANGE;
	}

	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		u32 mask = fields[i].mask;
		u32 value = fields[i].setting & ~CS35L43_VALID_PDATA;

		/* Preserve the distinction between absent and explicitly zero. */
		if (!fields[i].setting)
			continue;
		value <<= __ffs(mask);
		ret = regmap_update_bits(amp->regmap, fields[i].reg, mask, value);
		if (ret)
			return ret;
	}

	/* A cached RMW can succeed without issuing a bus transaction. */
	for (i = 0; i < ARRAY_SIZE(fields); i++) {
		u32 mask = fields[i].mask;
		u32 value = fields[i].setting & ~CS35L43_VALID_PDATA;

		if (!fields[i].setting)
			continue;
		ret = cs35l43_prot_expect(amp->regmap, fields[i].reg, mask, value << __ffs(mask));
		if (ret)
			return ret;
	}

	return 0;
}

/* Component removal alone must not undo a failed limit check. */
static int cs35l43_bind_limits(struct cs35l43_private *amp)
{
	int ret;

	guard(mutex)(&cs35l43_pair_lock);
	if (prot_sleeping())
		return -EBUSY;
	if (!amp->protection->ready)
		return cs35l43_pair_off(amp, 0) ?: -ESHUTDOWN;
	ret = prot_preloaded(amp->protection) ?:
	      cs35l43_set_pdata(amp) ?:
	      cs35l43_prot_peak_check(amp) ?:
	      cs35l43_apply_cap(amp);

	return ret ? cs35l43_pair_off(amp, ret) : 0;
}

static int cs35l43_mode_idle(void)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		struct cs35l43_private *a = cs35l43_amps[i];

		if (!a || !a->component)
			return -ENODEV;
		if (a->amp_requested || a->amp_powered || a->clock_pending ||
		    a->clock_ready || a->clock_stopping || a->protection->tdm_running ||
		    a->protection->playing || a->protection->pup_pending)
			return -EBUSY;
		ret = prot_preloaded(a->protection) ?: cs35l43_verify_off(a->regmap);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * The two controls are set separately with both switches off. Never
 * derive the target from the part. Even a cached no-op needs a live
 * readback. A half-updated pair fails the level check before either PLAY.
 */
static int cs35l43_set_pcm(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs35l43_private *amp = snd_soc_component_get_drvdata(component);
	unsigned int pcm = ucontrol->value.integer.value[0];
	int ret, changed;

	guard(mutex)(&cs35l43_pair_lock);
	if (prot_sleeping() || !cs35l43_member(amp) ||
	    cs35l43_cutoff_armed() || cs35l43_cutoff_latched())
		return -EBUSY;
	ret = cs35l43_mode_idle();
	if (ret)
		return ret;
	changed = snd_soc_put_volsw_sx(kcontrol, ucontrol);
	if (changed < 0)
		return cs35l43_prot_error(amp->protection, changed);
	ret = cs35l43_expect_pcm(amp, pcm);
	if (ret)
		return cs35l43_prot_error(amp->protection, ret);
	amp->protection->pcm_target = pcm;
	return changed;
}

static int cs35l43_pcm_volume_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	long pcm = ucontrol->value.integer.value[0];
	int ret;

	if (pcm < 0 || pcm > cs35l43_profile->pcm)
		return -EINVAL;
	ret = cs35l43_put_begin();
	return ret ?: cs35l43_put_end(cs35l43_set_pcm(kcontrol, ucontrol));
}

static int cs35l43_component_probe(struct snd_soc_component *component)
{
	int ret = 0;
	struct cs35l43_private *cs35l43 =
		snd_soc_component_get_drvdata(component);

	ret = cs35l43_bind_limits(cs35l43);
	if (ret)
		return ret;

	guard(mutex)(&cs35l43->err_lock);
	ret = wm_adsp2_component_probe(&cs35l43->dsp, component);
	if (ret)
		return ret;

	guard(mutex)(&cs35l43_pair_lock);
	cs35l43->component = component;
	return 0;
}

static void cs35l43_component_remove(struct snd_soc_component *component)
{
	struct cs35l43_private *cs35l43 = snd_soc_component_get_drvdata(component);

	/* Fault recovery uses the component to dispatch DAPM events. */
	guard(mutex)(&cs35l43->err_lock);
	scoped_guard(mutex, &cs35l43_pair_lock) {
		cs35l43->component = NULL;
		cs35l43->amp_requested = false;
	}
	cs35l43_set_tdm_clock(component, false);
	wm_adsp2_component_remove(&cs35l43->dsp, component);
}

static int cs35l43_dsp_init(struct cs35l43_private *cs35l43)
{
	struct wm_adsp *dsp;
	u32 cached, live;
	int ret;

	dsp = &cs35l43->dsp;
	dsp->part = cs35l43->pdata.dsp_part_name;
	dsp->cs_dsp.num = 1;
	dsp->cs_dsp.type = WMFW_HALO;
	dsp->cs_dsp.rev = 0;
	dsp->fw = 9; /* 9 is WM_ADSP_FW_SPK_PROT in wm_adsp.c */
	dsp->cs_dsp.dev = cs35l43->dev;
	dsp->cs_dsp.regmap = cs35l43->regmap;
	dsp->cs_dsp.base = CS35L43_DSP1_CLOCK_FREQ;
	dsp->cs_dsp.base_sysinfo = CS35L43_DSP1_SYS_INFO_ID;
	dsp->cs_dsp.mem = cs35l43_dsp1_regions;
	dsp->cs_dsp.num_mems = ARRAY_SIZE(cs35l43_dsp1_regions);
	dsp->cs_dsp.lock_regions = 0xFFFFFFFF;
	dsp->toggle_preload = true;

	ret = wm_halo_init(dsp);
	if (ret != 0) {
		dev_err(cs35l43->dev, "wm_halo_init failed\n");
		goto err;
	}

	ret = regmap_read_bypassed(cs35l43->regmap, CS35L43_DSP1_CCM_CORE_CONTROL, &live);
	if (!ret)
		dev_dbg(cs35l43->dev, "ccm phase=rom live=0x%08x rc=0\n", live);
	cs_dsp_stop(&dsp->cs_dsp);
	if (ret) {
		wm_adsp2_remove(dsp);
		return ret;
	}
	ret = cs35l43_prot_ccm_pair(cs35l43, "stopped", &cached, &live);
	if (ret || (live & BIT(0))) {
		wm_adsp2_remove(dsp);
		return ret ?: -EIO;
	}

	if (regmap_write(cs35l43->regmap, CS35L43_DSP1RX3_INPUT, CS35L43_INPUT_SRC_VBSTMON) ||
	    regmap_write(cs35l43->regmap, CS35L43_DSP1RX4_INPUT, CS35L43_INPUT_SRC_IMON) ||
	    regmap_write(cs35l43->regmap, CS35L43_DSP1RX5_INPUT, CS35L43_INPUT_SRC_VMON) ||
	    regmap_write(cs35l43->regmap, CS35L43_DSP1RX6_INPUT, CS35L43_INPUT_SRC_VPMON)) {
		wm_adsp2_remove(dsp);
		return -EIO;
	}

	return 0;

err:
	return ret;
}

static const struct snd_soc_component_driver soc_component_dev_cs35l43 = {
	.name = DRV_NAME,
	.probe = cs35l43_component_probe,
	.remove = cs35l43_component_remove,

	.dapm_widgets = cs35l43_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(cs35l43_dapm_widgets),
	.dapm_routes = cs35l43_audio_map,
	.num_dapm_routes = ARRAY_SIZE(cs35l43_audio_map),

	.controls = cs35l43_aud_controls,
	.num_controls = ARRAY_SIZE(cs35l43_aud_controls),

	.set_sysclk = cs35l43_component_set_sysclk,

	.write = cs35l43_component_write,
	.read = cs35l43_component_read,

};

static const struct reg_sequence cs35l43_errata_patch[] = {
	{ CS35L43_TST_DAC_MSM_CONFIG,	0x11330000 },
};

static void cs35l43_mask_irqs(struct cs35l43_private *cs35l43)
{
	unsigned int i;

	for (i = 0; i < 3; i++)
		if (regmap_write(cs35l43->regmap, CS35L43_IRQ1_MASK_1 + i * 4, U32_MAX))
			dev_warn(cs35l43->dev, "Failed to mask IRQ bank %u\n", i + 1);
}

static int cs35l43_pair_join(struct cs35l43_private *amp)
{
	struct spi_device *spi = amp->protection->spi;
	unsigned int side = spi_get_chipselect(spi, 0);
	struct cs35l43_private *peer;

	guard(mutex)(&cs35l43_pair_lock);
	if (prot_sleeping())
		return -EBUSY;
	if (side >= ARRAY_SIZE(cs35l43_amps) || cs35l43_amps[side])
		return -EBUSY;
	peer = cs35l43_amps[side ^ 1];
	if (peer && peer->protection->spi->controller != spi->controller)
		return -ENODEV;
	cs35l43_amps[side] = amp;
	return 0;
}

static void cs35l43_pair_leave(struct cs35l43_private *amp)
{
	unsigned int side = spi_get_chipselect(amp->protection->spi, 0);

	/* Never wait for cs35l43_pair_lock with the cutoff armed. */
	if (READ_ONCE(cs35l43_pair.active))
		cs35l43_cutoff_trip("remove");
	else
		cs35l43_cutoff_fire("remove");
	cs35l43_stream_halt(NULL);
	cs35l43_stream_drain();
	atomic64_inc(&cs35l43_generation);
	guard(mutex)(&cs35l43_pair_lock);
	if (cs35l43_amps[side] == amp) {
		amp->clock_pending = false;
		amp->protection->tdm_running = false;
		amp->clock_ready = false;
		cs35l43_pair_stop(amp, 0);
		cs35l43_amps[side] = NULL;
	}
}

static void cs35l43_quiesce(struct cs35l43_private *cs35l43)
{
	cs35l43_pair_leave(cs35l43);
	/* The IRQ is shared. Only detach this device's handler. */
	cs35l43_mask_irqs(cs35l43);
	devm_free_irq(cs35l43->dev, cs35l43->irq, cs35l43);
	disable_work_sync(&cs35l43->mbox_work);
	/* DAPM can also queue recovery while unregistering the component. */
	disable_work_sync(&cs35l43->err_work);
	/* After the leave no start arms the timer again; the timer first. */
	hrtimer_cancel(&cs35l43->clock_timer);
	disable_work_sync(&cs35l43->clock_work);
	/* A pair with a side gone queues no start. */
	kthread_cancel_work_sync(&cs35l43_pair.start);
}

static void cs35l43_release_dsp(struct cs35l43_private *cs35l43)
{
	/* A recovery already running at IRQ teardown can unmask the mailbox. */
	cs35l43_mask_irqs(cs35l43);
	cs35l43_prot_exit(cs35l43);
	cancel_work_sync(&cs35l43->dsp.boot_work);
	wm_adsp2_remove(&cs35l43->dsp);
}

/* Keep all sources masked until preload is verified and the IRQ can be handled. */
static int cs35l43_cold_setup(struct regmap *map)
{
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = cs35l43_prot_set_mask(map, CS35L43_IRQ1_MASK_1 + i * 4, U32_MAX);
		if (ret)
			return ret;
	}

	return regmap_update_bits(map, CS35L43_GPIO_PAD_CONTROL,
				  CS35L43_GP2_CTRL_MASK,
				  CS35L43_GP2_CTRL_OPEN_DRAIN_ACTV_LO << CS35L43_GP2_CTRL_SHIFT) ?:
	       regmap_update_bits(map, CS35L43_ALIVE_DCIN_WD, 1, 1) ?:
	       regmap_update_bits(map, CS35L43_ALIVE_DCIN_WD, 0x7e, 2) ?:
	       cs35l43_prot_expect(map, CS35L43_ALIVE_DCIN_WD, 0x7f, 3) ?:
	       regmap_write(map, CS35L43_IRQ1_EINT_1, BIT(31));
}

static int cs35l43_protect_irqs(struct regmap *map, bool sleep)
{
	const u32 enabled[] = {
		CS35L43_AMP_ERR_EINT1_MASK | CS35L43_BST_SHORT_ERR_EINT1_MASK |
		CS35L43_BST_DCM_UVP_ERR_EINT1_MASK | CS35L43_BST_OVP_ERR_EINT1_MASK |
		CS35L43_DC_WATCHDOG_IRQ_RISE_EINT1_MASK | CS35L43_WKSRC_STATUS6_EINT1_MASK |
		CS35L43_WKSRC_STATUS_ANY_EINT1_MASK,
		CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK | CS35L43_PLL_LOCK_EINT1_MASK,
		CS35L43_DSP1_NMI_ERR_EINT1_MASK | CS35L43_DSP1_MPU_ERR_EINT1_MASK |
		CS35L43_DSP1_STRM_ARB_ERR_EINT1_MASK,
	};
	int i, ret = 0;

	/* Always attempt all banks, including when unwinding a partial mask. */
	for (i = 0; i < ARRAY_SIZE(enabled); i++) {
		u32 reg = CS35L43_IRQ1_MASK_1 + i * 4;
		int err;

		err = cs35l43_prot_set_mask(map, reg, sleep ? U32_MAX : ~enabled[i]);
		ret = ret ?: err;
	}
	return ret;
}

/*
 * Both children share a physical reset. An unrelated GPIO owner
 * must never be treated as the other amplifier. Retain one descriptor
 * until the last participant leaves, regardless of probe/remove order.
 * Only the first participant can pulse the line.
 */
static DEFINE_MUTEX(cs35l43_reset_lock);
static struct {
	struct spi_controller *bus;
	struct gpio_desc *gpio;
	struct of_phandle_args spec;
	unsigned long members;
} cs35l43_reset;

static int cs35l43_reset_sample(struct gpio_desc *gpio, int high)
{
	int ret;

	ret = gpiod_get_direction(gpio);
	if (ret < 0)
		return ret;
	if (ret != GPIO_LINE_DIRECTION_OUT)
		return -EIO;

	ret = gpiod_get_raw_value_cansleep(gpio);
	if (ret < 0)
		return ret;
	return ret == high ? 0 : -EIO;
}

static int cs35l43_reset_pulse(struct gpio_desc *gpio, const struct of_phandle_args *spec)
{
	struct gpio_device *provider = gpiod_to_gpio_device(gpio);
	int ret;

	if (gpiod_is_shared(gpio) || !gpiod_is_active_low(gpio) ||
	    gpiod_hwgpio(gpio) != spec->args[0] ||
	    !device_match_fwnode(gpio_device_to_device(provider), of_fwnode_handle(spec->np)))
		return -EINVAL;
	ret = gpiod_direction_output_raw(gpio, 0);
	if (ret)
		return ret;
	usleep_range(2000, 2100);
	ret = cs35l43_reset_sample(gpio, 0);
	if (ret)
		return ret;
	ret = gpiod_set_raw_value_cansleep(gpio, 1);
	if (ret)
		return ret;
	usleep_range(2000, 2100);

	return cs35l43_reset_sample(gpio, 1);
}

static void cs35l43_reset_put(void *data)
{
	struct spi_device *spi = data;

	guard(mutex)(&cs35l43_reset_lock);
	cs35l43_reset.members &= ~BIT(spi_get_chipselect(spi, 0));
	if (!cs35l43_reset.members) {
		/* An armed or latched cutoff keeps the descriptor until reboot. */
		if (cs35l43_cutoff_set_reset(NULL))
			dev_crit(&spi->dev, "reset line left to the latched cutoff\n");
		else
			gpiod_put(cs35l43_reset.gpio);
		of_node_put(cs35l43_reset.spec.np);
		memset(&cs35l43_reset, 0, sizeof(cs35l43_reset));
	}
}

static int cs35l43_reset_join(struct spi_device *spi, struct of_phandle_args *spec)
{
	unsigned int side = spi_get_chipselect(spi, 0);
	struct gpio_desc *gpio;
	int ret;

	guard(mutex)(&cs35l43_reset_lock);
	/* A latched cutoff holds the line low until the next boot. */
	if (cs35l43_cutoff_latched())
		return -EIO;
	if (cs35l43_reset.members) {
		if (cs35l43_reset.bus != spi->controller ||
		    !of_phandle_args_equal(&cs35l43_reset.spec, spec))
			return -EINVAL;
		if (cs35l43_reset.members & BIT(side))
			return -EBUSY;
		ret = cs35l43_reset_sample(cs35l43_reset.gpio, 1);
		if (ret)
			return ret;
	} else {
		gpio = gpiod_get(&spi->dev, "reset", GPIOD_ASIS);
		if (IS_ERR(gpio))
			return PTR_ERR(gpio);
		ret = cs35l43_reset_pulse(gpio, spec);
		if (ret) {
			gpiod_put(gpio);
			return ret;
		}
		/* From here on a fault outside a window can trip the line. */
		ret = cs35l43_cutoff_set_reset(gpio);
		if (ret) {
			gpiod_put(gpio);
			return ret;
		}
		cs35l43_reset.bus = spi->controller;
		cs35l43_reset.gpio = gpio;
		cs35l43_reset.spec = *spec;
		of_node_get(spec->np);
	}
	cs35l43_reset.members |= BIT(side);

	return 0;
}

/*
 * Shared active-low reset. Check both OE and the sampled pad, never infer
 * the output latch from the input. A failed check must not deassert reset
 * or let a subsequent good sample clear the fault.
 */
static int cs35l43_reset_check_locked(void)
{
	int ret;

	lockdep_assert_held(&cs35l43_reset_lock);
	ret = cs35l43_reset.gpio ? cs35l43_reset_sample(cs35l43_reset.gpio, 1) : -ENODEV;
	if (ret)
		cs35l43_irq_trip(ret);
	return ret;
}

static int cs35l43_reset_ready(void)
{
	lockdep_assert_held(&cs35l43_pair_lock);
	guard(mutex)(&cs35l43_reset_lock);
	return cs35l43_reset_check_locked();
}

static int cs35l43_reset_guard(u64 gen, u64 deadline)
{
	lockdep_assert_held(&cs35l43_pair_lock);
	guard(mutex)(&cs35l43_reset_lock);
	if (cs35l43_reset.members != (BIT(0) | BIT(1)))
		return -ENODEV;
	return cs35l43_reset_check_locked() ?: cs35l43_play_permitted() ?:
	       cs35l43_cutoff_guard(cs35l43_reset.gpio, gen, deadline);
}

static int cs35l43_reset_get(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct of_phandle_args spec;
	int ret;

	if (!dev->of_node || spi_get_chipselect(spi, 0) >= ARRAY_SIZE(cs35l43_amps) ||
	    of_count_phandle_with_args(dev->of_node, "reset-gpios", "#gpio-cells") != 1)
		return -EINVAL;

	ret = of_parse_phandle_with_args_map(dev->of_node, "reset-gpios", "gpio", 0, &spec);
	if (ret)
		return ret;
	/* Reset is active low. The independent cutoff uses raw levels. */
	if (spec.args_count != 2 || spec.args[1] != GPIO_ACTIVE_LOW)
		ret = -EINVAL;
	else
		ret = cs35l43_reset_join(spi, &spec);
	of_node_put(spec.np);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, cs35l43_reset_put, spi);
}

static int cs35l43_probe(struct cs35l43_private *cs35l43)
{
	int ret, i;
	unsigned int regid, revid;
	int irq_pol = IRQF_TRIGGER_LOW;

	for (i = 0; i < ARRAY_SIZE(cs35l43_supplies); i++)
		cs35l43->supplies[i].supply = cs35l43_supplies[i];

	cs35l43->num_supplies = ARRAY_SIZE(cs35l43_supplies);

	ret = devm_regulator_bulk_get(cs35l43->dev, cs35l43->num_supplies,
					cs35l43->supplies);
	if (ret != 0) {
		dev_err(cs35l43->dev,
			"Failed to request core supplies: %d\n",
			ret);
		return ret;
	}

	ret = cs35l43_board_config(cs35l43);
	if (ret)
		return ret;

	ret = regulator_bulk_enable(cs35l43->num_supplies, cs35l43->supplies);
	if (ret != 0) {
		dev_err(cs35l43->dev,
			"Failed to enable core supplies: %d\n", ret);
		return ret;
	}

	ret = cs35l43_reset_get(cs35l43->dev);
	if (ret) {
		dev_err_probe(cs35l43->dev, ret, "Cannot verify shared reset\n");
		goto err;
	}

	ret = regmap_read(cs35l43->regmap, CS35L43_DEVID, &regid);
	if (ret < 0) {
		dev_err(cs35l43->dev, "Get Device ID failed\n");
		goto err;
	}

	ret = regmap_read(cs35l43->regmap, CS35L43_REVID, &revid);
	if (ret < 0) {
		dev_err(cs35l43->dev, "Get Revision ID failed\n");
		goto err;
	}

	ret = regmap_register_patch(cs35l43->regmap,
			cs35l43_errata_patch,
			ARRAY_SIZE(cs35l43_errata_patch));
	if (ret < 0) {
		dev_err(cs35l43->dev, "Failed to apply errata patch %d\n", ret);
		goto err;
	}

	cs35l43->hibernate_state = CS35L43_HIBERNATE_NOT_LOADED;
	INIT_WORK(&cs35l43->clock_work, cs35l43_clock_work);
	hrtimer_setup(&cs35l43->clock_timer, cs35l43_clock_fire, CLOCK_BOOTTIME, HRTIMER_MODE_ABS);
	mutex_init(&cs35l43->hb_lock);
	mutex_init(&cs35l43->err_lock);

	cs35l43->mbox_wq = create_singlethread_workqueue("cs35l43_mbox");
	if (!cs35l43->mbox_wq) {
		ret = -ENOMEM;
		goto err;
	}
	INIT_WORK(&cs35l43->mbox_work, cs35l43_mbox_work);

	cs35l43->err_wq = create_singlethread_workqueue("cs35l43_err");
	if (!cs35l43->err_wq) {
		ret = -ENOMEM;
		goto err_mbox;
	}
	INIT_WORK(&cs35l43->err_work, cs35l43_error_work);

	ret = cs35l43_cold_setup(cs35l43->regmap);
	if (ret)
		goto err_queue;

	ret = cs35l43_dsp_init(cs35l43);
	if (ret)
		goto err_queue;

	/* Apply the component defaults before the first firmware load. */
	ret = cs35l43_prot_cold_peak(cs35l43) ?:
	      regmap_update_bits(cs35l43->regmap, CS35L43_ASP_CONTROL3, 3, 3) ?:
	      regmap_update_bits(cs35l43->regmap, CS35L43_NG_CONFIG, 0x3f00, 0x3f00);
	if (ret)
		goto err_dsp;

	ret = cs35l43_prot_init(cs35l43);
	if (ret) {
		dev_err(cs35l43->dev, "protection init failed: %d\n", ret);
		goto err_dsp;
	}

	ret = cs35l43_irq_gpio_config(cs35l43);
	if (ret)
		goto err_dsp;

	ret = cs35l43_pair_join(cs35l43);
	if (ret)
		goto err_dsp;

	ret = devm_request_threaded_irq(cs35l43->dev, cs35l43->irq, NULL,
					cs35l43_irq, IRQF_ONESHOT | IRQF_SHARED |
					irq_pol, "cs35l43", cs35l43);
	if (ret) {
		cs35l43_pair_leave(cs35l43);
		goto err_dsp;
	}

	/* Keep the shared line masked until our handler can inhibit the amp. */
	ret = cs35l43_protect_irqs(cs35l43->regmap, false);
	if (ret)
		goto err_irq;

	ret = snd_soc_register_component(cs35l43->dev,
					&soc_component_dev_cs35l43,
					&cs35l43_dai, 1);
	if (ret < 0) {
		dev_err(cs35l43->dev, "%s: Register codec failed\n", __func__);
		goto err_irq;
	}

	dev_dbg(cs35l43->dev, "Cirrus Logic cs35l43 (%x), Revision: %02X\n",
			regid, revid);

	return 0;

err_irq:
	cs35l43_quiesce(cs35l43);
err_dsp:
	cs35l43_release_dsp(cs35l43);
err_queue:
	destroy_workqueue(cs35l43->err_wq);
err_mbox:
	destroy_workqueue(cs35l43->mbox_wq);
err:
	regulator_bulk_disable(cs35l43->num_supplies, cs35l43->supplies);
	return ret;
}

static void cs35l43_shutdown(struct cs35l43_private *amp)
{
	cs35l43_quiesce(amp);
	cs35l43_prot_exit(amp);
}

static int cs35l43_remove(struct cs35l43_private *cs35l43)
{
	cs35l43_quiesce(cs35l43);
	snd_soc_unregister_component(cs35l43->dev);
	cs35l43_release_dsp(cs35l43);
	destroy_workqueue(cs35l43->err_wq);
	destroy_workqueue(cs35l43->mbox_wq);
	regulator_bulk_disable(cs35l43->num_supplies, cs35l43->supplies);

	return 0;
}

/*
 * The first error may stop the PM core before the other codec runs.
 * Recheck both outputs even for a partial interrupt mask transaction.
 */
static int cs35l43_sleep_fault(struct cs35l43_private *amp, int fault)
{
	int i;

	lockdep_assert_held(&cs35l43_pair_lock);
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		struct cs35l43_private *a = cs35l43_amps[i];

		if (a && cs35l43_verify_off(a->regmap))
			a->amp_powered = true;
	}

	return cs35l43_pair_off(amp, fault);
}

/*
 * Check retention on the codec map while SPI is available. Avoid idle DSP
 * memory accesses. If output state is uncertain, make the normal power-down
 * path shut it off and verify the result again.
 */
static int cs35l43_sleep_check(struct cs35l43_private *amp)
{
	struct regmap *map = amp->regmap;
	int ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	ret = cs35l43_reset_ready();
	if (ret)
		return ret;

	ret = cs35l43_verify_off(map);
	if (ret) {
		amp->amp_powered = true;
		return ret;
	}

	if (!amp->protection->ready)
		return 0;

	ret = cs35l43_prot_peak_check(amp) ?:
	      cs35l43_prot_expect(map, CS35L43_PWRMGT_CTL, CS35L43_MEM_RDY, CS35L43_MEM_RDY) ?:
	      cs35l43_prot_expect(map, CS35L43_DSP1_CCM_CORE_CONTROL, U32_MAX, 0x81) ?:
	      cs35l43_prot_expect(map, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
	      cs35l43_prot_expect(map, CS35L43_IRQ1_EINT_3, 0x400c1, 0);
	return ret;
}

/* Check standby retention via the private uncached map. Do not wake a sleeping
 * DSP here or replay its cache. The caller has proved power and outputs.
 */
static int cs35l43_sleep_dsp(struct cs35l43_protection *p, bool warm, bool resume)
{
	const u32 count_reg = CS35L43_DSP1_XMEM_UNPACKED24_0 + 4 * 0x48f;
	struct prot_window w;
	u32 count, value = 0;
	int ret;

	ret = prot_preloaded(p) ?: cs35l43_prot_live(p) ?: prot_window_read(p, &w);
	if (ret)
		return ret;
	if (w.state != CS35L43_AUDIO_STATE_READY || w.last != (warm ? PROT_LAST_PAUSE : 0))
		return -EPROTO;

	ret = regmap_read(p->dsp.regmap, count_reg, &count);
	if (ret)
		return ret;
	if (resume && count != p->sleep_ram_count)
		return -ESTALE;
	if (!resume)
		p->sleep_ram_count = count;

	scoped_guard(mutex, &p->dsp.pwr_lock) {
		ret = cs_dsp_read_data_word(&p->dsp, WMFW_ADSP2_XM, CAL_ADDR, &value);
	}
	if (!ret && siphash_1u32(value, &cs35l43_cal_key) != p->cal_tag)
		ret = -EBADMSG;
	memzero_explicit(&value, sizeof(value));
	return ret;
}

/* The first prepare and last complete can belong to either codec, even
 * the same one on partial unwind. Never reconstruct a history from the
 * last command alone. Keep both starts blocked throughout the interval.
 */
static u64 cs35l43_sleep_gen;
static bool cs35l43_sleep_warm;
static bool cs35l43_sleep_saved;

static int cs35l43_sleep_pair(bool resume)
{
	u64 gen = atomic64_read(&cs35l43_generation);
	bool warm;
	int i, ret;

	lockdep_assert_held(&cs35l43_pair_lock);
	if (!cs35l43_amps[0] || !cs35l43_amps[1])
		return -ENODEV;
	if (resume && gen != cs35l43_sleep_gen)
		return -ESTALE;
	warm = resume ? cs35l43_sleep_warm : READ_ONCE(cs35l43_amps[0]->protection->rested);
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		struct cs35l43_private *a = cs35l43_amps[i];
		struct cs35l43_protection *p = a->protection;

		if (a->low_pwr_mode != CS35L43_LOW_PWR_MODE_STANDBY ||
		    a->amp_requested || a->amp_powered || a->clock_ready ||
		    a->clock_pending || a->clock_stopping || p->tdm_running ||
		    p->playing || p->pup_pending || p->off_error ||
		    READ_ONCE(p->rested) != (warm && !resume) || p->applied != warm)
			return -EPROTO;
		ret = cs35l43_sleep_check(a);
		if (ret)
			return ret;
	}
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		ret = cs35l43_output_levels(cs35l43_amps[i]) ?:
		      cs35l43_sleep_dsp(cs35l43_amps[i]->protection, warm, resume);
		if (ret)
			return ret;
	}

	guard(mutex)(&cs35l43_irq_lock);
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		ret = cs35l43_sleep_check(cs35l43_amps[i]);
		if (ret)
			return ret;
	}
	if (gen != atomic64_read(&cs35l43_generation) || atomic_read(&cs35l43_irq_error) ||
	    cs35l43_cutoff_armed() || cs35l43_cutoff_latched())
		return -EIO;
	if (!resume) {
		cs35l43_sleep_gen = gen;
		cs35l43_sleep_warm = warm;
	}
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++)
		WRITE_ONCE(cs35l43_amps[i]->protection->rested, resume && warm);
	return 0;
}

/* System sleep is idle-only until the card can quiesce active streams. */
static int cs35l43_sleep_enter(struct cs35l43_private *amp)
{
	bool pair = true;
	int i, ret;

	guard(mutex)(&cs35l43_pair_lock);
	cs35l43_slept = true;
	if (cs35l43_cutoff_latched() || atomic_read(&cs35l43_irq_error))
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++) {
		struct cs35l43_private *a = cs35l43_amps[i];

		if (!a) {
			pair = false;
			continue;
		}
		if (a->amp_requested || a->amp_powered || a->clock_ready ||
		    a->clock_pending || a->clock_stopping ||
		    a->protection->tdm_running || a->protection->playing ||
		    a->protection->pup_pending || a->protection->off_error)
			return -EBUSY;
		if (!a->protection->ready || a->protection->error ||
		    (a->protection->applied && !READ_ONCE(a->protection->rested)))
			pair = false;
	}

	if (!cs35l43_member(amp) || amp->protection->sleep_prepared)
		return -EBUSY;
	if (prot_sleeping()) {
		ret = cs35l43_sleep_check(amp);
	} else {
		/* No usable pair before sleep: keep output and IRQ checks,
		 * never grant a warm history or touch uninitialized DSP RAM.
		 */
		cs35l43_sleep_saved = pair;
		if (!pair)
			for (i = 0; i < ARRAY_SIZE(cs35l43_amps); i++)
				if (cs35l43_amps[i])
					WRITE_ONCE(cs35l43_amps[i]->protection->rested, false);
		ret = pair ? cs35l43_sleep_pair(false) : cs35l43_sleep_check(amp);
	}
	if (ret)
		return cs35l43_sleep_fault(amp, ret);

	/* Mask only this idle chip. Do not clear any pending fault. */
	ret = cs35l43_protect_irqs(amp->regmap, true);
	if (ret) {
		cs35l43_protect_irqs(amp->regmap, false);
		return cs35l43_sleep_fault(amp, ret);
	}

	WRITE_ONCE(amp->protection->sleep_prepared, true);
	return 0;
}

/* Also called on unwind if a later device rejects suspend. */
static void cs35l43_sleep_complete(struct device *dev)
{
	struct cs35l43_private *amp = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&cs35l43_pair_lock);
	if (!amp->protection->sleep_prepared)
		return;
	/* Inspect the latches before the handler can acknowledge them. */
	ret = cs35l43_sleep_check(amp);
	WRITE_ONCE(amp->protection->sleep_prepared, false);
	ret = cs35l43_protect_irqs(amp->regmap, false) ?: ret;
	if (!ret && !prot_sleeping() && cs35l43_sleep_saved) {
		ret = cs35l43_sleep_pair(true);
		if (!ret)
			dev_dbg(dev, "retention pair verified warm=%d irqs=restored\n",
				 cs35l43_sleep_warm);
	}
	if (ret) {
		dev_err(dev, "speaker retention unverified: %d\n", ret);
		cs35l43_sleep_fault(amp, ret);
	}
}

static int cs35l43_sleep_prepare(struct device *dev)
{
	struct cs35l43_private *amp = dev_get_drvdata(dev);
	int ret;

	ret = cs35l43_sleep_enter(amp);
	if (ret)
		/* dpm_prepare() retries -EAGAIN immediately on the same device. */
		return ret == -EAGAIN ? -EIO : ret;

	/* An in-flight handler may need cs35l43_pair_lock to report a fault. */
	synchronize_irq(amp->irq);
	/* A handler already running before the mask may have tripped. */
	if (cs35l43_cutoff_latched() || atomic_read(&cs35l43_irq_error)) {
		cs35l43_sleep_complete(dev);
		return -EIO;
	}
	return 0;
}

static const struct dev_pm_ops cs35l43_pm_ops = {
	.prepare = pm_sleep_ptr(cs35l43_sleep_prepare),
	.complete = pm_sleep_ptr(cs35l43_sleep_complete),
};

MODULE_DESCRIPTION("ASoC CS35L43 driver");
MODULE_AUTHOR("David Rhodes, Cirrus Logic Inc, <david.rhodes@cirrus.com>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("FW_CS_DSP");

static const struct spi_device_id cs35l43_id_spi[] = {
	{"cs35l43", 0},
	{}
};

MODULE_DEVICE_TABLE(spi, cs35l43_id_spi);

static int cs35l43_spi_probe(struct spi_device *spi)
{
	struct cs35l43_private *amp;
	int ret;

	amp = devm_kzalloc(&spi->dev, sizeof(*amp), GFP_KERNEL);
	if (!amp)
		return -ENOMEM;
	spi_set_drvdata(spi, amp);
	ret = cs35l43_spi_init(spi, amp);
	if (ret)
		return ret;
	return cs35l43_probe(amp);
}

static void cs35l43_spi_remove(struct spi_device *spi)
{
	struct cs35l43_private *cs35l43 = spi_get_drvdata(spi);

	cs35l43_remove(cs35l43);
}

static const struct of_device_id cs35l43_of_match[] = {
	{.compatible = "cirrus,cs35l43"},
	{},
};
MODULE_DEVICE_TABLE(of, cs35l43_of_match);

static void cs35l43_spi_shutdown(struct spi_device *spi)
{
	cs35l43_shutdown(spi_get_drvdata(spi));
}

static struct spi_driver cs35l43_spi_driver = {
	.driver = {
		.name		= "cs35l43",
		.of_match_table = cs35l43_of_match,
		.pm = &cs35l43_pm_ops,
	},
	.id_table	= cs35l43_id_spi,
	.probe		= cs35l43_spi_probe,
	.remove		= cs35l43_spi_remove,
	.shutdown	= cs35l43_spi_shutdown,
};

static int __init cs35l43_init(void)
{
	int ret;

	ret = cs35l43_select_profile();
	if (ret)
		return ret;
	ret = cs35l43_cutoff_init();
	if (ret)
		return ret;
	cs35l43_generation_init();
	ret = cs35l43_stream_init();
	if (ret)
		goto err_cutoff;
	ret = spi_register_driver(&cs35l43_spi_driver);
	if (ret)
		goto err_stream;
	return 0;

err_stream:
	cs35l43_stream_exit();
err_cutoff:
	cs35l43_cutoff_exit();
	return ret;
}
module_init(cs35l43_init);

static void __exit cs35l43_spi_exit(void)
{
	spi_unregister_driver(&cs35l43_spi_driver);
	cs35l43_stream_exit();
	cs35l43_cutoff_exit();
}
module_exit(cs35l43_spi_exit);
