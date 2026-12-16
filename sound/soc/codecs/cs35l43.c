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
#include <linux/moduleparam.h>
#include <linux/version.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/slab.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/of_device.h>
#include <linux/regmap.h>
#include <linux/pm_runtime.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <linux/gpio.h>
#include <sound/initval.h>
#include <sound/tlv.h>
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
#include <sound/cs35l43.h>
#include <sound/cs35l43-amp.h>

#define DRV_NAME "cs35l43"

static const char * const cs35l43_supplies[] = {
	"VA",
	"VP",
};

static int cs35l43_exit_hibernate(struct cs35l43_private *cs35l43);
static void cs35l43_pm_runtime_setup(struct cs35l43_private *cs35l43);
/* Stream generation, random per boot: a stale guard can never match. */
static atomic64_t rango_generation = ATOMIC64_INIT(1);

/* A system sleep began since the last verified speaker stop. Under rango_lock. */
static bool rango_slept;

/* Keep a keyed equality check, not a second copy of either calibration. */
static siphash_key_t rango_cal_key;

void cs35l43_generation_init(void)
{
	get_random_bytes(&rango_cal_key, sizeof(rango_cal_key));
	atomic64_set(&rango_generation, get_random_u64() >> 1);
}

/*
 * A point in time of a start or stop, and who ran there. @delay counts the
 * time this thread was runnable without a CPU since it was created: two
 * marks of one thread (@pid) give what it waited in between. It is the
 * scheduler's clock, not BOOTTIME.
 */
struct cs35l43_mark {
	u64 at, delay;
	char comm[TASK_COMM_LEN];
	pid_t pid;
	int cpu, nice;
	unsigned int policy, rt_priority;
};

/*
 * The daily speaker stream and its guard; see cs35l43_daily_start().
 *
 * @gate orders every positive step of a start or renewal against a
 * controlled stop: a step runs only under @gate with @halted clear, and
 * cs35l43_daily_halt() sets @halted under @gate. After the halt no AMP,
 * arm, renewal or tick starts any more. @starter runs the starts and the
 * controlled stops, one after the other. @setup orders the level puts
 * against a start: a put reserves itself under @setup and runs without
 * it (the source put takes the DAPM mutex, which nests outside rango_lock),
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
	/* gate: the first halt, as it was called and as it moved the deadline */
	struct cs35l43_mark halt_call, halt;
	/* gate: the first stop handed to @starter, and taken by it */
	struct cs35l43_mark halt_queued, halt_entry;
	bool active;		/* setup + rango_lock: a start began; its stop owes the off */
	unsigned int puts;	/* setup: level puts in flight */
	bool receiver;		/* setup + rango_lock: earpiece mode, the left amp alone */
	bool mode_busy;		/* setup: an earpiece mode put in flight */
	bool rx;		/* rango_lock: the active stream is the earpiece's */
	bool r_refused;		/* rango_lock: the right request refusal was logged */
	bool prearm;		/* rango_lock: the start's first pair, before the arm */
	bool was_warm;		/* rango_lock: common history before this start */
	unsigned int played;	/* rango_lock: completed PLAYs in this start */
	bool cancelled;		/* rango_lock: a halt refused a step or sample */
	bool ended;		/* rango_lock: an EP1 check of this pass refused the end */
	bool starting;		/* rango_lock: a start runs, its guard does not yet */
	atomic_t live;		/* guard ticks allowed */
	atomic_t missed;	/* ticks that found the guard work still pending */
	u64 gen;		/* rango_lock */
	u64 start_gen;		/* rango_lock: the stream @start was queued for */
	u64 ticks;		/* rango_lock */
} rango_daily;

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
} rango_ep1;

/* Keep the control zero point independent of the protected ceiling. */
#define CS35L43_CAP_GAIN	1
#define CS35L43_CAP_PCM		657
#define CS35L43_PCM_VOL_0DB	817

static unsigned int max_gain = CS35L43_CAP_GAIN;
module_param(max_gain, uint, 0444);
MODULE_PARM_DESC(max_gain, "Highest Amp Gain (0..1)");

static unsigned int max_pcm = CS35L43_CAP_PCM;
module_param(max_pcm, uint, 0444);
MODULE_PARM_DESC(max_pcm, "Highest Digital PCM Volume (0..657)");

static unsigned int cs35l43_cap_gain(void)
{
	return min(max_gain, CS35L43_CAP_GAIN);
}

static unsigned int cs35l43_cap_pcm(void)
{
	return min(max_pcm, CS35L43_CAP_PCM);
}

static const DECLARE_TLV_DB_RANGE(dig_vol_tlv,
		0, 0, TLV_DB_SCALE_ITEM(TLV_DB_GAIN_MUTE, 0, 1),
		1, 913, TLV_DB_SCALE_ITEM(-10200, 25, 0));
static DECLARE_TLV_DB_SCALE(amp_gain_tlv, 0, 1, 1);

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

/* @receiver: a value only earpiece mode allows. */
static int cs35l43_put_begin(bool receiver)
{
	guard(mutex)(&rango_daily.setup);
	if (rango_daily.active || rango_daily.mode_busy)
		return -EBUSY;
	if (receiver && !rango_daily.receiver)
		return -EINVAL;
	rango_daily.puts++;
	return 0;
}

static int cs35l43_put_end(int ret)
{
	guard(mutex)(&rango_daily.setup);
	rango_daily.puts--;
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
	ret = cs35l43_put_begin(false);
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
	int ret = cs35l43_put_begin(false);

	return ret ?: cs35l43_put_end(snd_soc_put_volsw(kcontrol, ucontrol));
}

static bool cs35l43_left(struct cs35l43_private *amp)
{
	return spi_get_chipselect(to_spi_device(amp->dev), 0) == 0;
}

static int cs35l43_pcm_source_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_dapm_kcontrol_to_component(kcontrol);
	struct cs35l43_private *amp = snd_soc_component_get_drvdata(component);
	struct soc_enum *e = (struct soc_enum *)kcontrol->private_value;
	unsigned int item = ucontrol->value.enumerated.item[0];
	bool receiver;
	int ret;

	if (item >= e->items)
		return -EINVAL;
	/*
	 * The DSP everywhere. ASPRX1 only as the left amp's PCM Source in
	 * earpiece mode: stock drives the receiver from the ASP directly.
	 */
	receiver = e->values[item] == CS35L43_INPUT_SRC_ASPRX1 &&
		   e->reg == CS35L43_DACPCM1_INPUT && cs35l43_left(amp);
	if (e->values[item] != CS35L43_INPUT_DSP_TX5 && !receiver)
		return -EINVAL;

	/* No level change over a start or a running daily stream. */
	ret = cs35l43_put_begin(receiver);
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

	if (ucontrol->value.integer.value[0] > cs35l43_cap_gain())
		return -EINVAL;
	ret = cs35l43_put_begin(false);
	return ret ?: cs35l43_put_end(snd_soc_put_volsw(kcontrol, ucontrol));
}

static int cs35l43_pcm_volume_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	int ret;

	if (ucontrol->value.integer.value[0] > cs35l43_cap_pcm())
		return -EINVAL;
	ret = cs35l43_put_begin(false);
	return ret ?: cs35l43_put_end(snd_soc_put_volsw_sx(kcontrol, ucontrol));
}

static int cs35l43_preload_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	if (ucontrol->value.integer.value[0])
		return -EINVAL;

	return wm_adsp2_preloader_put(kcontrol, ucontrol);
}

static const struct snd_kcontrol_new cs35l43_aud_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Digital PCM Volume",
		.access = SNDRV_CTL_ELEM_ACCESS_TLV_READ |
			  SNDRV_CTL_ELEM_ACCESS_READWRITE,
		.tlv.p = dig_vol_tlv,
		.info = snd_soc_info_volsw_sx,
		.get = snd_soc_get_volsw_sx,
		.put = cs35l43_pcm_volume_put,
		.private_value = SOC_SINGLE_VALUE(CS35L43_AMP_CTRL,
						  CS35L43_AMP_VOL_PCM_SHIFT,
						  0x4CF, 0x391, 0, 0),
	},
	SOC_SINGLE_EXT_TLV("Amp Gain", CS35L43_AMP_GAIN,
			   CS35L43_AMP_GAIN_PCM_SHIFT, 20, 0,
			   snd_soc_get_volsw, cs35l43_amp_gain_put,
			   amp_gain_tlv),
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
static int cs35l43_apply_cap(struct cs35l43_private *cs35l43)
{
	unsigned int gain;
	int pcm, ret;

	ret = cs35l43_read_levels(cs35l43, &gain, &pcm);
	if (ret)
		return ret;

	if (gain > cs35l43_cap_gain()) {
		ret = regmap_write_bits(cs35l43->regmap, CS35L43_AMP_GAIN,
					CS35L43_AMP_GAIN_PCM_MASK,
					cs35l43_cap_gain() <<
					CS35L43_AMP_GAIN_PCM_SHIFT);
		if (ret)
			return ret;
	}
	if (pcm > (int)cs35l43_cap_pcm()) {
		ret = regmap_write_bits(cs35l43->regmap, CS35L43_AMP_CTRL,
					CS35L43_AMP_VOL_PCM_MASK,
					((cs35l43_cap_pcm() - CS35L43_PCM_VOL_0DB) <<
					 CS35L43_AMP_VOL_PCM_SHIFT) &
					CS35L43_AMP_VOL_PCM_MASK);
		if (ret)
			return ret;
	}

	dev_info(cs35l43->dev, "ceiling: Amp Gain %u (was %u), Digital PCM Volume %u (was %d), DSP only\n",
		 min(gain, cs35l43_cap_gain()), gain,
		 min_t(int, pcm, cs35l43_cap_pcm()), pcm);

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
	if (gain > cs35l43_cap_gain() || pcm > (int)cs35l43_cap_pcm() ||
	    src != CS35L43_INPUT_DSP_TX5) {
		dev_err(cs35l43->dev,
			"digital route[%u] gain=%u max=%u pcm=%d max=%d source=%#x expected=%#x\n",
			index, gain, cs35l43_cap_gain(), pcm, (int)cs35l43_cap_pcm(),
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

static int cs35l43_write_seq_elem_update(struct cs35l43_write_seq_elem *write_seq_elem,
						unsigned int addr, unsigned int value)
{
	switch (write_seq_elem->operation) {
	case CS35L43_POWER_SEQ_OP_WRITE_REG_FULL:
		write_seq_elem->words[0] = (addr & 0xFFFF0000) >> 16;
		write_seq_elem->words[1] = ((addr & 0xFFFF) << 8) |
						((value & 0xFF000000) >> 24);
		write_seq_elem->words[2] = (value & 0xFFFFFF);

		break;
	case CS35L43_POWER_SEQ_OP_WRITE_REG_ADDR8:
		write_seq_elem->words[0] = (CS35L43_POWER_SEQ_OP_WRITE_REG_ADDR8 << 16) |
						((addr & 0xFF) << 8) |
						((value & 0xFF000000) >> 24);
		write_seq_elem->words[1] = (value & 0xFFFFFF);
		break;
	case CS35L43_POWER_SEQ_OP_WRITE_REG_L16:
		write_seq_elem->words[0] = (CS35L43_POWER_SEQ_OP_WRITE_REG_L16 << 16) |
						((addr & 0xFFFF00) >> 8);
		write_seq_elem->words[1] = ((addr & 0xFF) << 16) | (value & 0xFFFF);
		break;
	default:
		break;
	}

	return 0;
}

static int cs35l43_write_seq_add(struct cs35l43_private *cs35l43,
				struct cs35l43_write_seq *sequence,
				unsigned int update_reg, unsigned int update_value,
				bool read)
{
	struct device *dev = cs35l43->dev;
	u32 *buf, *op_words, addr = 0, prev_addr = 0, value = 0;
	u8 operation;
	unsigned int i, j, num_words, ret = 0;
	struct cs35l43_write_seq_elem *write_seq_elem;

	buf = kzalloc(sizeof(u32) * sequence->length, GFP_KERNEL);
	if (!buf) {
		dev_err(cs35l43->dev, "%s: failed to alloc write seq\n",
			__func__);
		return -ENOMEM;
	}

	ret = wm_adsp_read_ctl(&cs35l43->dsp, sequence->name,
			WMFW_ADSP2_XM, CS35L43_ALG_ID_PM, (void *)buf,
			sequence->length * sizeof(u32));
	if (ret != 0) {
		dev_err(dev, "%s: Failed to read control\n", __func__);
		goto exit;
	}

	for (i = 0; i < sequence->length; i++) {
		buf[i] = be32_to_cpu(buf[i]);
		dev_dbg(dev, "%s[%d] = 0x%x\n", sequence->name, i, buf[i]);
	}

	list_for_each_entry(write_seq_elem, &sequence->list_head, list) {
		switch (write_seq_elem->operation) {
		case CS35L43_POWER_SEQ_OP_WRITE_REG_FULL:
			addr = ((write_seq_elem->words[0] & 0xFFFF) << 16) |
				((write_seq_elem->words[1] & 0xFFFF00) >> 8);
			value = ((write_seq_elem->words[1] & 0xFF) << 24) |
				(write_seq_elem->words[2] & 0xFFFFFF);
			break;
		case CS35L43_POWER_SEQ_OP_WRITE_REG_ADDR8:
			addr = (prev_addr & 0xFFFFFF00) |
				((write_seq_elem->words[0] & 0xFF00) >> 8);
			value = ((write_seq_elem->words[0] & 0xFF) << 24) |
				(write_seq_elem->words[1] & 0xFFFFFF);
			break;
		case CS35L43_POWER_SEQ_OP_WRITE_REG_L16:
			addr = ((write_seq_elem->words[0] & 0xFFFF) << 8) |
				((write_seq_elem->words[1] & 0xFF0000) >> 16);
			value = (write_seq_elem->words[1] & 0xFFFF);
			break;
		default:
			break;
		}
		dev_dbg(dev, "write seq elem: addr=0x%x, prev_addr=0x%x, val=0x%x\n",
								addr, prev_addr, value);
		prev_addr = addr;

		if (addr == update_reg) {
			if (read)
				regmap_read(cs35l43->regmap, addr, &update_value);

			dev_dbg(dev, "%s: Updating register 0x%x with value 0x%x\n",
					__func__, addr, update_value);
			cs35l43_write_seq_elem_update(write_seq_elem, update_reg, update_value);
			memcpy(buf + write_seq_elem->offset, write_seq_elem->words,
					write_seq_elem->size * sizeof(u32));
			goto write_exit;
		}
	}

	i = 0;
	while (i < sequence->length) {
		operation = (buf[i] & CS35L43_POWER_SEQ_OP_MASK) >>
			CS35L43_POWER_SEQ_OP_SHIFT;

		if (operation == CS35L43_POWER_SEQ_OP_END)
			break;

		/* get num words for given operation */
		for (j = 0; j < CS35L43_POWER_SEQ_NUM_OPS; j++) {
			if (cs35l43_write_seq_op_sizes[j][0] == operation) {
				num_words = cs35l43_write_seq_op_sizes[j][1];
				break;
			}
		}

		i += num_words;
	}

	if (operation != CS35L43_POWER_SEQ_OP_END ||
		i + CS35L43_POWER_SEQ_OP_WRITE_REG_FULL_WORDS +
		CS35L43_POWER_SEQ_OP_END_WORDS > sequence->length) {
		dev_err(dev, "WRITE SEQ END_OF_SCRIPT not found or sequence full\n");
		ret = -E2BIG;
		goto exit;
	}

	write_seq_elem = devm_kzalloc(dev, sizeof(*write_seq_elem), GFP_KERNEL);
	if (!write_seq_elem) {
		ret = -ENOMEM;
		goto exit;
	}

	write_seq_elem->size = CS35L43_POWER_SEQ_OP_WRITE_REG_FULL_WORDS;
	write_seq_elem->offset = i;
	write_seq_elem->operation = CS35L43_POWER_SEQ_OP_WRITE_REG_FULL;

	op_words = kzalloc(write_seq_elem->size * sizeof(u32), GFP_KERNEL);
	if (!op_words) {
		ret =  -ENOMEM;
		goto err_elem;
	}

	write_seq_elem->words = op_words;

	if (read)
		regmap_read(cs35l43->regmap, update_reg, &update_value);

	cs35l43_write_seq_elem_update(write_seq_elem, update_reg, update_value);
	list_add_tail(&write_seq_elem->list, &sequence->list_head);

	sequence->num_ops++;

	memcpy(&buf[i], op_words, write_seq_elem->size * sizeof(u32));

	dev_dbg(dev, "%s: Added register 0x%x with value 0x%x\n",
			__func__, update_reg, update_value);
	for (i = 0; i < write_seq_elem->size; i++)
		dev_dbg(dev, "elem[%d]: 0x%x\n", i, write_seq_elem->words[i]);

	buf[write_seq_elem->offset + write_seq_elem->size] = 0xFFFFFFFF;

write_exit:
	for (i = 0; i < sequence->length; i++) {
		dev_dbg(dev, "%s[%d] = 0x%x\n", sequence->name, i, buf[i]);
		buf[i] = cpu_to_be32(buf[i]);
	}

	ret = wm_adsp_write_ctl(&cs35l43->dsp, sequence->name,
		WMFW_ADSP2_XM, CS35L43_ALG_ID_PM, (void *)buf,
		sequence->length * sizeof(u32));
	goto exit;

err_elem:
	kfree(write_seq_elem);
exit:
	kfree(buf);
	return ret;
}

static int cs35l43_write_seq_update(struct cs35l43_private *cs35l43,
					struct cs35l43_write_seq *sequence)
{
	struct device *dev = cs35l43->dev;
	u32 *buf;
	u32 addr = 0, prev_addr = 0, value = 0, reg_value = 0;
	unsigned int ret = 0, i;
	struct cs35l43_write_seq_elem *write_seq_elem;

	buf = kzalloc(sizeof(u32) * sequence->length, GFP_KERNEL);
	if (!buf) {
		dev_err(cs35l43->dev, "%s: failed to alloc write seq\n",
			__func__);
		return -ENOMEM;
	}

	ret = wm_adsp_read_ctl(&cs35l43->dsp, sequence->name,
			WMFW_ADSP2_XM, CS35L43_ALG_ID_PM, (void *)buf,
			sequence->length * sizeof(u32));
	if (ret != 0) {
		dev_err(dev, "%s: Failed to read control\n", __func__);
		goto err_free;
	}

	for (i = 0; i < sequence->length; i++) {
		buf[i] = be32_to_cpu(buf[i]);
		dev_dbg(dev, "%s[%d] = 0x%x\n", sequence->name, i, buf[i]);
	}

	dev_dbg(dev, "%s num ops: %d\n", sequence->name, sequence->num_ops);
	dev_dbg(dev, "offset\tsize\twords\n");
	list_for_each_entry(write_seq_elem, &sequence->list_head, list) {
		switch (write_seq_elem->operation) {
		case CS35L43_POWER_SEQ_OP_WRITE_REG_FULL:
			addr = ((write_seq_elem->words[0] & 0xFFFF) << 16) |
				((write_seq_elem->words[1] & 0xFFFF00) >> 8);
			value = ((write_seq_elem->words[1] & 0xFF) << 24) |
				(write_seq_elem->words[2] & 0xFFFFFF);
			break;
		case CS35L43_POWER_SEQ_OP_WRITE_REG_ADDR8:
			addr = (prev_addr & 0xFFFFFF00) |
				((write_seq_elem->words[0] & 0xFF00) >> 8);
			value = ((write_seq_elem->words[0] & 0xFF) << 24) |
				(write_seq_elem->words[1] & 0xFFFFFF);
			break;
		case CS35L43_POWER_SEQ_OP_WRITE_REG_L16:
			addr = ((write_seq_elem->words[0] & 0xFFFF) << 8) |
				((write_seq_elem->words[1] & 0xFF0000) >> 16);
			value = (write_seq_elem->words[1] & 0xFFFF);
			break;
		default:
			break;
		}
		dev_dbg(dev, "write seq elem: addr=0x%x, prev_addr=0x%x, val=0x%x\n",
								addr, prev_addr, value);
		prev_addr = addr;

		regmap_read(cs35l43->regmap, addr, &reg_value);

		if (reg_value != value && addr != CS35L43_TEST_KEY_CTRL &&
					cs35l43_readable_reg(dev, addr)) {
			dev_dbg(dev,
				"%s: Updating register 0x%x with value 0x%x\t(prev value: 0x%x)\n",
					__func__, addr, reg_value, value);
			cs35l43_write_seq_elem_update(write_seq_elem, addr, reg_value);
			memcpy(buf + write_seq_elem->offset, write_seq_elem->words,
					write_seq_elem->size * sizeof(u32));
			for (i = 0; i < write_seq_elem->size; i++)
				dev_dbg(dev, "elem[%d]: 0x%x\n", i, write_seq_elem->words[i]);
		}
	}

	for (i = 0; i < sequence->length; i++) {
		dev_dbg(dev, "%s[%d] = 0x%x\n", sequence->name, i, buf[i]);
		buf[i] = cpu_to_be32(buf[i]);
	}

	ret = wm_adsp_write_ctl(&cs35l43->dsp, sequence->name,
			WMFW_ADSP2_XM, CS35L43_ALG_ID_PM, (void *)buf,
			sequence->length * sizeof(u32));

err_free:
	kfree(buf);
	return ret;

}

static int cs35l43_write_seq_init(struct cs35l43_private *cs35l43,
					struct cs35l43_write_seq *sequence)
{
	struct device *dev = cs35l43->dev;
	u32 *buf, *op_words;
	u8 operation;
	unsigned int i, j, num_words, ret = 0;
	struct cs35l43_write_seq_elem *write_seq_elem;

	INIT_LIST_HEAD(&sequence->list_head);
	sequence->num_ops = 0;

	buf = kzalloc(sizeof(u32) * sequence->length, GFP_KERNEL);
	if (!buf) {
		dev_err(cs35l43->dev, "%s: failed to alloc write seq\n",
			__func__);
		return -ENOMEM;
	}

	ret = wm_adsp_read_ctl(&cs35l43->dsp, sequence->name,
			WMFW_ADSP2_XM, CS35L43_ALG_ID_PM, (void *)buf,
			sequence->length * sizeof(u32));
	if (ret != 0) {
		dev_err(dev, "%s: Failed to read control\n", __func__);
		goto err_free;
	}


	for (i = 0; i < sequence->length; i++) {
		buf[i] = be32_to_cpu(buf[i]);
		dev_dbg(dev, "%s[%d] = 0x%x\n", sequence->name, i, buf[i]);
	}

	i = 0;
	while (i < sequence->length) {
		operation = (buf[i] & CS35L43_POWER_SEQ_OP_MASK) >>
			CS35L43_POWER_SEQ_OP_SHIFT;

		if (operation == CS35L43_POWER_SEQ_OP_END)
			break;

		/* get num words for given operation */
		for (j = 0; j < CS35L43_POWER_SEQ_NUM_OPS; j++) {
			if (cs35l43_write_seq_op_sizes[j][0] == operation) {
				num_words = cs35l43_write_seq_op_sizes[j][1];
				break;
			}
		}

		if (j == CS35L43_POWER_SEQ_NUM_OPS) {
			dev_err(dev, "Failed to determine op size\n");
			ret = -EINVAL;
			goto err_free;
		}

		op_words = kzalloc(num_words * sizeof(u32), GFP_KERNEL);
		if (!op_words) {
			ret = -ENOMEM;
			goto err_free;
		}

		memcpy(op_words, &buf[i], num_words * sizeof(u32));

		write_seq_elem = devm_kzalloc(dev, sizeof(*write_seq_elem), GFP_KERNEL);
		if (!write_seq_elem) {
			ret = -ENOMEM;
			goto err_parse;
		}

		write_seq_elem->size = num_words;
		write_seq_elem->offset = i;
		write_seq_elem->operation = operation;
		write_seq_elem->words = op_words;
		list_add_tail(&write_seq_elem->list, &sequence->list_head);

		sequence->num_ops++;
		i += num_words;
	}

	dev_dbg(dev, "%s num ops: %d\n", sequence->name, sequence->num_ops);
	dev_dbg(dev, "offset\tsize\twords\n");
	list_for_each_entry(write_seq_elem, &sequence->list_head, list) {
		dev_dbg(dev, "0x%04X\t%d", write_seq_elem->offset,
							write_seq_elem->size);
		for (j = 0; j < write_seq_elem->size; j++)
			dev_dbg(dev, "0x%08X", *(write_seq_elem->words + j));
	}

	if (operation != CS35L43_POWER_SEQ_OP_END) {
		dev_err(dev, "WRITE SEQ END_OF_SCRIPT not found\n");
		ret = -E2BIG;
	}

	kfree(buf);
	return ret;

err_parse:
	kfree(op_words);
err_free:
	kfree(buf);
	return ret;
}

static const struct cs_dsp_region cs35l43_dsp1_regions[] = {
	{ .type = WMFW_HALO_PM_PACKED,	.base = CS35L43_DSP1_PMEM_0 },
	{ .type = WMFW_HALO_XM_PACKED,	.base = CS35L43_DSP1_XMEM_PACKED_0 },
	{ .type = WMFW_HALO_YM_PACKED,	.base = CS35L43_DSP1_YMEM_PACKED_0 },
	{. type = WMFW_ADSP2_XM,	.base = CS35L43_DSP1_XMEM_UNPACKED24_0},
	{. type = WMFW_ADSP2_YM,	.base = CS35L43_DSP1_YMEM_UNPACKED24_0},
};

/*
 * prot_init admits only the Rango stereo pair. Serialize both sides,
 * including DAPM, workers, faults and teardown. Never acquire the PCM
 * stream lock, DAPM locks or synchronously drain work under this mutex.
 */
static DEFINE_MUTEX(rango_lock);
/* Order: rango_lock -> IRQ sampling -> codec map. Never nest in reverse.
 * Neither timer nor reset worker takes any of these locks.
 */
static DEFINE_MUTEX(rango_irq_lock);

static atomic_t rango_irq_error = ATOMIC_INIT(0);
static bool rango_watch_unlock;

static void cs35l43_irq_trip(int err)
{
	atomic_cmpxchg(&rango_irq_error, 0, err);
	cs35l43_cutoff_trip("codec fault");
}

static struct cs35l43_private *rango_amps[2];
static int cs35l43_pair_off(struct cs35l43_private *amp, int fault);
static int cs35l43_pair_stop(struct cs35l43_private *amp, int fault);

/* Rango TDM0, BCLK = 48 kHz x 4 slots x 32 bits. */
#define CS35L43_TDM0_REF	0x00000510
#define CS35L43_TDM0_MON	0x00021012

static int cs35l43_trial_valid(u64 end);
static bool prot_daily_active(void)
{
	return READ_ONCE(rango_daily.active);
}

static int cs35l43_play_permitted(void);

#include "cs35l43-protect.h"

static void cs35l43_inhibit(struct cs35l43_private *amp)
{
	guard(mutex)(&rango_lock);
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

	lockdep_assert_held(&rango_lock);
	if (amp != rango_amps[0] && amp != rango_amps[1])
		return cs35l43_pair_off(amp, fault);

	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		if (!rango_amps[i])
			return cs35l43_pair_off(amp, fault);
		p = rango_amps[i]->protection;
		if (prot_preloaded(p) || p->play_attempted || p->playing || p->applied)
			return cs35l43_pair_off(amp, fault);
	}

	/* Latch first, then request the actual return code of pair shutdown. */
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++)
		prot_error(rango_amps[i]->protection, fault);
	ret = cs35l43_pair_off(amp, 0);
	if (ret)
		return fault;

	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		map = rango_amps[i]->regmap;
		ret = prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ?:
		      prot_expect(map, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0) ?:
		      prot_expect(map, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
		      prot_expect(map, CS35L43_IRQ1_EINT_3, 0x400c1, 0);
		if (ret) {
			dev_err(rango_amps[i]->dev, "digital setup off check failed: %d\n", ret);
			return fault;
		}
	}
	dev_info(amp->dev, "digital setup stopped no_play=1 both_off=1 latches_clear=1\n");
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

static int cs35l43_tdm_update(struct cs35l43_private *amp, const char *phase,
			      u32 reg, u32 mask, u32 value)
{
	int ret;

	lockdep_assert_held(&rango_lock);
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

static int cs35l43_enter_hibernate(struct cs35l43_private *cs35l43)
{
	if (cs35l43->hibernate_state != CS35L43_HIBERNATE_AWAKE)
		return 0;

	/* No warm PLAY across a hibernate: the DSP state is not ours to assume. */
	if (cs35l43->protection)
		WRITE_ONCE(cs35l43->protection->rested, false);

	dev_info(cs35l43->dev, "%s\n", __func__);


	regmap_write(cs35l43->regmap, CS35L43_IRQ1_MASK_1, 0xFFFFFFFF);
	regmap_write(cs35l43->regmap, CS35L43_IRQ1_MASK_2, 0xFFFFFFFF);
	regmap_write(cs35l43->regmap, CS35L43_IRQ1_MASK_3, 0xFFFFFFFF);

	if (cs35l43->limit_spi_clock)
		regmap_write(cs35l43->regmap, CS35L43_WAKESRC_CTL,
						CS35L43_WKSRC_SPI);
	else
		regmap_write(cs35l43->regmap, CS35L43_WAKESRC_CTL,
						CS35L43_WKSRC_I2C);

	if (cs35l43->write_seq_initialized)
		cs35l43_write_seq_update(cs35l43, &cs35l43->power_on_seq);

	regmap_write(cs35l43->regmap, CS35L43_GLOBAL_ENABLES, 0);

	regmap_write(cs35l43->regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
					CS35L43_MBOX_CMD_ALLOW_HIBERNATE);
	regmap_write(cs35l43->regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
					CS35L43_MBOX_CMD_HIBERNATE);

	cs35l43->hibernate_state = CS35L43_HIBERNATE_STANDBY;
	/* Do changes in cache during hibernation */
	regcache_cache_only(cs35l43->regmap, true);
	regcache_mark_dirty(cs35l43->regmap);

	return 0;
}

static int cs35l43_exit_hibernate(struct cs35l43_private *cs35l43)
{
	int timeout = 10, ret  = 0;
	unsigned int status;

	if (cs35l43->hibernate_state != CS35L43_HIBERNATE_STANDBY &&
		cs35l43->hibernate_state != CS35L43_HIBERNATE_UPDATE)
		return 0;

	dev_info(cs35l43->dev, "%s\n", __func__);

	regcache_cache_only(cs35l43->regmap, false);

	do {
		ret = regmap_write(cs35l43->regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
					CS35L43_MBOX_CMD_WAKEUP);
	} while (ret < 0 && timeout-- > 0);


	if (timeout == 0)
		dev_err(cs35l43->dev, "Timeout at MBOX_CMD_WAKEUP\n");
	else if (ret == 0)
		dev_info(cs35l43->dev, "%s wakeup command success: %d\n",
						__func__, 10 - timeout);

	regmap_write(cs35l43->regmap, CS35L43_DSP_VIRTUAL1_MBOX_1,
					CS35L43_MBOX_CMD_PREVENT_HIBERNATE);

	usleep_range(2000, 2100);

	ret = regmap_read(cs35l43->regmap, CS35L43_PWRMGT_STS, &status);
	if (ret < 0 || !(status & CS35L43_WKSRC_STS_MASK))
		dev_err(cs35l43->dev, "Error during wakeup, PWRMGT_STS = 0x%x\n", status);

	/* PM_CUR_STATE should be non-zero */
	wm_adsp_read_ctl(&cs35l43->dsp, "PM_CUR_STATE",
		WMFW_ADSP2_XM, CS35L43_ALG_ID_PM, &status, sizeof(u32));
	if (!status)
		dev_err(cs35l43->dev, "Error during wakeup, PM_CUR_STATE = 0x%x\n", status);

	/* First MBOX outbound message should be AWAKE = CMD_WAKEUP */
	ret = regmap_read(cs35l43->regmap, CS35L43_DSP_MBOX_2, &status);
	if (ret < 0 || (status != CS35L43_MBOX_CMD_WAKEUP))
		dev_err(cs35l43->dev, "Error during wakeup, MBOX2 = 0x%x\n", status);

	/*
	 * At this point FW applies register values stored in the sequencer
	 * Do sync to apply register values changed in cache during hibernation
	 */
	regcache_sync_region(cs35l43->regmap,  CS35L43_DEVID,
					CS35L43_MIXER_NGATE_CH2_CFG);

	/* Update write seq with values that could have changed in the cache */
	if (cs35l43->write_seq_initialized)
		cs35l43_write_seq_update(cs35l43, &cs35l43->power_on_seq);

	cs35l43->hibernate_state = CS35L43_HIBERNATE_AWAKE;

	regmap_write(cs35l43->regmap, CS35L43_IRQ1_MASK_1, 0xFFFFFFFF);
	regmap_update_bits(cs35l43->regmap, CS35L43_IRQ1_MASK_1,
				CS35L43_AMP_ERR_EINT1_MASK |
				CS35L43_BST_SHORT_ERR_EINT1_MASK |
				CS35L43_BST_DCM_UVP_ERR_EINT1_MASK |
				CS35L43_BST_OVP_ERR_EINT1_MASK |
				CS35L43_DSP_VIRTUAL2_MBOX_WR_EINT1_MASK |
				CS35L43_DC_WATCHDOG_IRQ_RISE_EINT1_MASK |
				CS35L43_WKSRC_STATUS6_EINT1_MASK |
				CS35L43_WKSRC_STATUS_ANY_EINT1_MASK, 0);
	regmap_write(cs35l43->regmap, CS35L43_IRQ1_MASK_2, 0xFFFFFFFF);
	regmap_update_bits(cs35l43->regmap, CS35L43_IRQ1_MASK_2,
				CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK |
				CS35L43_PLL_LOCK_EINT1_MASK, 0);
	regmap_write(cs35l43->regmap, CS35L43_IRQ1_MASK_3, 0xFFFFFFFF);
	regmap_update_bits(cs35l43->regmap, CS35L43_IRQ1_MASK_3,
				CS35L43_DSP1_NMI_ERR_EINT1_MASK |
				CS35L43_DSP1_MPU_ERR_EINT1_MASK |
				CS35L43_DSP1_STRM_ARB_ERR_EINT1_MASK, 0);

	regmap_multi_reg_write_bypassed(cs35l43->regmap,
				cs35l43_pdn_patch,
				ARRAY_SIZE(cs35l43_pdn_patch));

	return 0;
}

int cs35l43_suspend_runtime(struct device *dev)
{
	struct cs35l43_private *cs35l43 = dev_get_drvdata(dev);
	int i, ret = 0;

	mutex_lock(&cs35l43->hb_lock);

	if (!cs35l43->write_seq_initialized && cs35l43->first_event &&
						cs35l43->dsp.cs_dsp.running) {
		cs35l43->power_on_seq.name = "PM_PWR_ON_SEQ";
		cs35l43->power_on_seq.length = CS35L43_POWER_SEQ_MAX_WORDS;
		ret = cs35l43_write_seq_init(cs35l43, &cs35l43->power_on_seq);
		if (ret == -EINVAL) {
			/* Fall back to control used before 7.15.3 */
			cs35l43->power_on_seq.name = "POWER_ON_SEQUENCE";
			ret = cs35l43_write_seq_init(cs35l43,
							&cs35l43->power_on_seq);
		}

		if (ret)
			goto err;

		cs35l43_write_seq_update(cs35l43, &cs35l43->power_on_seq);

		for (i = 0; i < ARRAY_SIZE(cs35l43_hibernate_update_regs); i++) {
			if (cs35l43_hibernate_update_regs[i] == 0)
				break;
			cs35l43_write_seq_add(cs35l43, &cs35l43->power_on_seq,
					cs35l43_hibernate_update_regs[i],
					0, true);
		}
		cs35l43->write_seq_initialized = true;
	}

	if (cs35l43->hibernate_state == CS35L43_HIBERNATE_NOT_LOADED &&
						cs35l43->dsp.cs_dsp.running)
		cs35l43->hibernate_state = CS35L43_HIBERNATE_AWAKE;

	if (cs35l43->dsp.cs_dsp.running)
		ret = cs35l43_enter_hibernate(cs35l43);
err:
	mutex_unlock(&cs35l43->hb_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(cs35l43_suspend_runtime);

int cs35l43_resume_runtime(struct device *dev)
{
	struct cs35l43_private *cs35l43 = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&cs35l43->hb_lock);
	if (cs35l43->dsp.cs_dsp.running)
		ret = cs35l43_exit_hibernate(cs35l43);
	mutex_unlock(&cs35l43->hb_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(cs35l43_resume_runtime);

static int cs35l43_hibernate_dapm(struct snd_soc_dapm_widget *w,
		struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct cs35l43_private *cs35l43 =
		snd_soc_component_get_drvdata(component);
	int ret = 0;

	if (cs35l43->low_pwr_mode == CS35L43_LOW_PWR_MODE_STANDBY)
		return 0;


	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		if (pm_runtime_suspended(cs35l43->dev)) {
			dev_info(cs35l43->dev, "resume from hibernate dapm\n");
			pm_runtime_resume(cs35l43->dev);
		}
		break;

	default:
		dev_err(cs35l43->dev, "Invalid event = 0x%x\n", event);
		ret = -EINVAL;
	}
	return ret;
}

/*
 * K2 regmap calls writeable_reg from _regmap_write for each element
 * (can_multi_write=false). Check again under the map lock. Only the
 * issuing task can use this guard; never suppress PDN or key relock.
 */
static struct task_struct *rango_writer;
static u64 rango_write_end;

bool cs35l43_trial_writeable(struct device *dev, unsigned int reg)
{
	if (READ_ONCE(rango_writer) != current)
		return true;
	return !cs35l43_trial_valid(rango_write_end);
}

static int cs35l43_patch(struct cs35l43_private *a, bool up, u64 end)
{
	struct regmap *map = a->regmap;
	int ret;

	lockdep_assert_held(&rango_lock);
	if (up) {
		ret = cs35l43_trial_valid(end);
		if (ret)
			return ret;
		rango_write_end = end;
		WRITE_ONCE(rango_writer, current);
	}
	ret = regmap_multi_reg_write_bypassed(map, up ? cs35l43_pup_patch : cs35l43_pdn_patch,
					     up ? ARRAY_SIZE(cs35l43_pup_patch) :
						  ARRAY_SIZE(cs35l43_pdn_patch));
	if (up)
		WRITE_ONCE(rango_writer, NULL);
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

	ret = prot_expect(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0);
	err = prot_expect(map, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0);
	return ret ?: err;
}

static int cs35l43_end_watch(void);

static int cs35l43_pair_off(struct cs35l43_private *amp, int fault)
{
	struct cs35l43_private *side[2] = { amp };
	struct cs35l43_protection *p;
	bool pdn = false, pdn_side[2] = {};
	unsigned int eint;
	int n, i, ret = 0, err;

	lockdep_assert_held(&rango_lock);
	if (amp == rango_amps[0])
		side[1] = rango_amps[1];
	else if (amp == rango_amps[1])
		side[1] = rango_amps[0];
	n = side[1] ? 2 : 1;
	for (i = 0; i < n; i++) {
		p = side[i]->protection;
		ret = ret ?: p->off_error;
		if (fault)
			prot_error(p, fault);
		err = prot_expect(side[i]->regmap, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0);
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
			err = prot_expect(side[i]->regmap, CS35L43_GLOBAL_ENABLES, U32_MAX, 0);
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
			prot_error(p, ret);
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
#define CS35L43_TRIAL_NS	(30 * NSEC_PER_MSEC)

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
	/* cs35l43_mark.delay at @begin and @end */
	u64 delay[2];
	int rc;
	u8 valid;
};

/*
 * One read of a PAUSE poll: @wake after the sleep before it, @begin and @end
 * around the transfer, @delay as in cs35l43_mark at @end. Without @begin it
 * was not read.
 */
struct cs35l43_pause_sample {
	u64 wake, begin, end, delay;
	u32 state;
	int rc;
};

/* The points in time of a speaker start and of a stream's stop. */
enum cs35l43_mark_id {
	CS35L43_MARK_START,	/* before the first pair */
	CS35L43_MARK_ARMED,	/* the start deadline counts from here */
	CS35L43_MARK_ATTEMPT,	/* before the first AMP write */
	CS35L43_MARK_LIVE,	/* the confirmed pair went live */
	CS35L43_MARK_RENEWED,	/* the first renewal replaced the deadline */
	CS35L43_MARK_CALLED,	/* the first halt, before it waited for the gate */
	CS35L43_MARK_HALT,	/* the stop deadline counts from here */
	CS35L43_MARK_QUEUED,	/* handed to the start thread */
	CS35L43_MARK_ENTERED,	/* the start thread took the stop */
	CS35L43_MARK_STOP,	/* the guard ended, rango_lock taken */
	CS35L43_MARK_WRITTEN,	/* both AMPs written off */
	CS35L43_MARK_OFF,	/* both AMPs verified off */
	CS35L43_MARK_PAUSED,	/* PAUSE and its poll are over */
	CS35L43_MARK_DISARMED,	/* the verified off ended the deadline */
	CS35L43_MARKS
};

struct cs35l43_trial {
	struct cs35l43_mark marks[CS35L43_MARKS];
	u64 attempt;
	bool enabled[2];
	bool before_play;	/* Warm: verify the paused pair through GLOBAL. */
	struct cs35l43_pause_sample pause[4][2];
	unsigned int pause_n;
	u64 pause_start, sent[2];
	struct cs35l43_observation samples[10][2];
	bool locked[2], running[2];
	/* An earpiece start: CLOCK_OK rose after GLOBAL in this trial. */
	bool clocked;
	unsigned int count;
	u64 end;
	bool armed;
	/* A stop: the stream is gone, only the cutoff and faults bound PAUSE. */
	bool stop;
};

/* rango_lock; too large for the stack. A failed start or guard runs a stop. */
static struct {
	struct cs35l43_trial start, guard, stop;
} rango_trials;

/* The caller holds rango_lock until it is done with the trial. */
static struct cs35l43_trial *cs35l43_trial_init(struct cs35l43_trial *t)
{
	lockdep_assert_held(&rango_lock);
	memset(t, 0, sizeof(*t));
	return t;
}

static u64 cs35l43_run_delay(void)
{
#ifdef CONFIG_SCHED_INFO
	return current->sched_info.run_delay;
#else
	return 0;
#endif
}

/* Costs no transfer and prints nothing; cs35l43_report_flush() logs it. */
static struct cs35l43_mark cs35l43_mark_now(void)
{
	struct cs35l43_mark m;

	/* The time, the CPU and the delay belong together. */
	preempt_disable();
	m = (struct cs35l43_mark) {
		.at = ktime_get_boottime_ns(),
		.delay = cs35l43_run_delay(),
		.pid = task_pid_nr(current),
		.cpu = smp_processor_id(),
		.nice = task_nice(current),
		.policy = current->policy,
		.rt_priority = current->rt_priority,
	};
	preempt_enable();
	get_task_comm(m.comm, current);
	return m;
}

static u64 cs35l43_mark(struct cs35l43_trial *t, enum cs35l43_mark_id id)
{
	t->marks[id] = cs35l43_mark_now();
	return t->marks[id].at;
}

static void cs35l43_note_time(u64 *at, u64 *delay)
{
	preempt_disable();
	*at = ktime_get_boottime_ns();
	*delay = cs35l43_run_delay();
	preempt_enable();
}

static void cs35l43_observe_begin(struct cs35l43_observation *s)
{
	cs35l43_note_time(&s->begin, &s->delay[0]);
}

static void cs35l43_observe_end(struct cs35l43_observation *s)
{
	cs35l43_note_time(&s->end, &s->delay[1]);
}

static int cs35l43_stream_valid(u64 end)
{
	u64 epoch = atomic64_read(&rango_generation);
	int i;

	for (i = 0; i < 2; i++) {
		struct cs35l43_private *a = rango_amps[i];

		/* An earpiece stream: the right side stays unrequested. */
		if (rango_daily.rx && i) {
			if (a->amp_requested)
				return -ECANCELED;
			continue;
		}
		if (!a->clock_ready || !a->amp_requested ||
		    a->protection->epoch != epoch)
			return -ECANCELED;
	}
	return atomic_read(&rango_irq_error) ?:
	       (ktime_get_boottime_ns() >= end ? -ETIMEDOUT : 0);
}

/*
 * The stream and the cutoff between single transfers. Before the arm only
 * PLAY and the start's first pair (cs35l43_daily_power) run, with GLOBAL
 * and AMP off: the pair needs the cutoff unlatched, all else needs it armed.
 */
static int cs35l43_trial_valid(u64 end)
{
	int ret = cs35l43_stream_valid(end);

	if (ret)
		return ret;
	/* A start ends at a halt. A guard's sample runs on: it may find a fault. */
	if (rango_daily.starting && READ_ONCE(rango_daily.halted)) {
		rango_daily.cancelled = true;
		return -ECANCELED;
	}
	if (rango_daily.prearm)
		return cs35l43_cutoff_latched() ? -EIO : 0;
	return cs35l43_cutoff_armed() ? 0 : -ECANCELED;
}

static int cs35l43_pair_observe(struct cs35l43_trial *t, struct cs35l43_observation *s,
				const char *phase)
{
	bool strict = t->attempt || !strcmp(phase, "confirm");
	struct cs35l43_private *a;
	int i, ret;

	/* The stream and the cutoff are checked again between single reads. */
	for (i = 0; i < 2; i++, s++) {
		struct prot_window *w = &s->window;
		bool lock;

		a = rango_amps[i];
		s->phase = phase;
		cs35l43_observe_begin(s);
		ret = cs35l43_trial_valid(t->end) ?:
		      prot_blocks(a, t->enabled[i], t->end) ?:
		      prot_live_until(a->protection, t->end) ?:
		      cs35l43_trial_valid(t->end);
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
		ret = cs35l43_trial_valid(t->end);
		if (ret)
			return ret;

		ret = regmap_read_bypassed(a->protection->dsp.regmap, 0x02801030, &s->en);
		if (ret)
			return ret;
		s->valid |= CS35L43_OBS_EN;
		if (s->en > 0xffffff || (a->amp_powered && strict && s->en != 1))
			return -EPROTO;
		ret = cs35l43_trial_valid(t->end);
		if (ret)
			return ret;

		ret = prot_window_read(a->protection, w);
		cs35l43_observe_end(s);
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
	return cs35l43_trial_valid(t->end);
}

/*
 * The right amp in earpiece mode: never powered by the driver, its
 * GLOBAL and AMP EN clear (prot_blocks() compares GLOBAL with the driver's
 * own power state, so that state is checked first).
 */
static int cs35l43_right_off(struct cs35l43_private *r, u64 end)
{
	return r->amp_powered ? -EIO : prot_blocks(r, false, end);
}

/*
 * An earpiece sample: the right amp off (GLOBAL 0, AMP EN 0), the left as
 * a pair sample without PLAY. Without PLAY nothing is known of the
 * firmware's state and last command (X2 before PLAY: 0 and 0): both are
 * recorded only, as the DSP EN word. CLOCK_OK must read 0 while GLOBAL is
 * clear, so a 1 after GLOBAL is a new edge of this trial; a word that is 1
 * before GLOBAL stops the start. Strict (confirm and from the AMP attempt
 * on): PLL lock and CLOCK_OK. Once seen, lock and CLOCK_OK hold.
 */
static int cs35l43_receiver_observe(struct cs35l43_trial *t, struct cs35l43_observation *s,
				    const char *phase)
{
	struct cs35l43_private *l = rango_amps[0], *r = rango_amps[1];
	bool strict = t->attempt || !strcmp(phase, "confirm");
	struct prot_window *w = &s->window;
	bool lock;
	int ret;

	s[0].phase = phase;
	s[1].phase = phase;
	ret = cs35l43_trial_valid(t->end) ?:
	      cs35l43_right_off(r, t->end) ?:
	      cs35l43_trial_valid(t->end) ?:
	      prot_blocks(l, t->enabled[0], t->end) ?:
	      prot_live_until(l->protection, t->end) ?:
	      cs35l43_trial_valid(t->end);
	if (ret)
		return ret;

	ret = regmap_read_bypassed(l->regmap, CS35L43_IRQ1_STS_2, &s->sts);
	if (ret)
		return ret;
	s->valid |= CS35L43_OBS_STS;
	lock = (s->sts & 0x107) == 7;
	ret = cs35l43_trial_valid(t->end);
	if (ret)
		return ret;

	ret = regmap_read_bypassed(l->protection->dsp.regmap, 0x02801030, &s->en);
	if (ret)
		return ret;
	s->valid |= CS35L43_OBS_EN;
	if (s->en > 0xffffff)
		return -EPROTO;
	ret = cs35l43_trial_valid(t->end) ?: prot_window_read(l->protection, w);
	if (ret)
		return ret;
	s->valid |= CS35L43_OBS_WINDOW;
	if (w->clock > 1)
		return -EPROTO;
	if (!l->amp_powered)
		return w->clock ? -EPROTO : cs35l43_trial_valid(t->end);
	if (strict && (!lock || !w->clock))
		return -EPROTO;
	if ((t->locked[0] && !lock) || (t->clocked && !w->clock))
		return -ENOLINK;
	t->locked[0] = lock;
	t->clocked = w->clock;
	return cs35l43_trial_valid(t->end);
}

static int cs35l43_pair_sample(struct cs35l43_trial *t, const char *phase)
{
	struct cs35l43_observation *s;
	int last, ret;

	if (t->count >= (t->attempt ? ARRAY_SIZE(t->samples) : 8))
		return -ETIMEDOUT;
	s = t->samples[t->count++];
	cs35l43_observe_begin(s);
	ret = rango_daily.rx ? cs35l43_receiver_observe(t, s, phase) :
	      cs35l43_pair_observe(t, s, phase);
	/* The last side begun is the one that ended the sample. */
	last = s[1].begin ? 1 : 0;
	s[last].rc = ret;
	if (!s[last].end)
		cs35l43_observe_end(&s[last]);
	return ret;
}

/* The last live EINT2 sample precedes the intentional PDN edge. */
static int cs35l43_end_watch(void)
{
	int i, ret;

	guard(mutex)(&rango_irq_lock);
	if (!rango_watch_unlock)
		return 0;
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		ret = prot_expect(rango_amps[i]->regmap, CS35L43_IRQ1_EINT_2,
				  CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK, 0);
		if (ret) {
			cs35l43_irq_trip(ret);
			break;
		}
	}
	rango_watch_unlock = false;
	return atomic_read(&rango_irq_error);
}

/*
 * The DSP PRE_PMD event precedes Main POST_PMD on the paired path.
 * Keep the PLL unlock watch through PAUSE, but never enable AMP.
 * The first settle is shared. Only RAMPDOWN permits another observation.
 * Four pairs at 100 us/read + 2.2 ms settle + 3 x 0.5 ms = 4.5 ms.
 * Limit the whole sample loop to 5 ms without extending the cutoff.
 */
static int cs35l43_pause_valid(struct cs35l43_trial *t, u64 end)
{
	if (!t->stop)
		return cs35l43_trial_valid(end);
	return atomic_read(&rango_irq_error) ?:
	       (!cs35l43_cutoff_armed() ? -ECANCELED :
		ktime_get_boottime_ns() >= end ? -ETIMEDOUT : 0);
}

static int cs35l43_trial_pause(struct cs35l43_trial *t)
{
	struct cs35l43_protection *p;
	bool ready[2] = {};
	unsigned int played = rango_daily.played;
	u64 end, wake, begin;
	int i, j, ret;

	if (played != 3 && played != BIT(0) && played)
		return -EPROTO;
	for (i = 0; i < 2; i++) {
		p = rango_amps[i]->protection;
		if (p->pause_attempted || p->error || p->off_error ||
		    p->playing != !!(played & BIT(i)) || p->playing != p->play_attempted)
			return -EIO;
		if (!p->playing && (!rango_daily.was_warm || !p->rested || !p->applied))
			return -EIO;
		ret = cs35l43_pause_valid(t, U64_MAX) ?:
		      prot_expect(rango_amps[i]->regmap, CS35L43_BLOCK_ENABLES,
				  CS35L43_AMP_EN_MASK, 0);
		if (ret)
			return ret;
	}

	for (i = 0; i < 2; i++) {
		p = rango_amps[i]->protection;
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

			p = rango_amps[i]->protection;
			ret = cs35l43_pause_valid(t, end);
			if (ret)
				return ret;
			/* No read begins at the deadline or after it. */
			begin = ktime_get_boottime_ns();
			if (begin >= end)
				return -ETIMEDOUT;
			s->begin = begin;
			s->rc = regmap_read(p->dsp.regmap, 0x0280105c, &s->state);
			cs35l43_note_time(&s->end, &s->delay);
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
		ret = cs35l43_pause_valid(t, U64_MAX) ?: prot_live(rango_amps[i]->protection);
		if (ret)
			return ret;
	}
	ret = cs35l43_pause_valid(t, U64_MAX);
	if (ret)
		return ret;
	for (i = 0; i < 2; i++)
		rango_amps[i]->protection->playing = false;
	return 0;
}


/*
 * The daily stream: the speaker pair plays for as long as the stream runs,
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
 * A controlled stop shortens the deadline at once (cs35l43_daily_halt) and
 * leaves the rest to the start thread (cs35l43_stop_run), which first ends
 * the guard outside rango_lock. It then switches both AMPs off, pauses under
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

	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	if (epoch > rango_ep1.epoch) {
		rango_ep1.epoch = epoch;
		rango_ep1.stopping = false;
		rango_ep1.read = 0;
		rango_ep1.written = 0;
		rango_ep1.read_at = 0;
		rango_ep1.written_at = 0;
		rango_ep1.clocks = 0;
		rango_ep1.edge = 0;
		rango_ep1.first_at = 0;
		rango_ep1.run_at = 0;
		rango_ep1.run_from = 0;
		rango_ep1.run = 0;
		rango_ep1.second = second;
		rango_ep1.oldest = 0;
		rango_ep1.ended = false;
		rango_ep1.end_sent = false;
		rango_ep1.error = second ? 0 : -EINVAL;
	} else {
		rango_ep1.error = -EPROTO;
	}
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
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

	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	if (epoch && epoch == rango_ep1.epoch)
		rango_ep1.stopping = true;
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_stopping);

static bool cs35l43_stop_requested(void)
{
	unsigned long flags;
	bool requested;

	lockdep_assert_held(&rango_lock);
	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	requested = rango_ep1.stopping && rango_ep1.epoch == rango_amps[0]->clock_epoch;
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
	return requested;
}

/* Gate held. Check stop intent before a positive step. Never split the cold PLAYs. */
static int cs35l43_stop_before_arm(void)
{
	lockdep_assert_held(&rango_daily.gate);
	if (!cs35l43_stop_requested())
		return 0;
	rango_daily.cancelled = true;
	return -ECANCELED;
}

/* Under rango_ep1.lock; true: a fault of the guarded stream, trip at once. */
static bool cs35l43_ep1_error(int err)
{
	if (!rango_ep1.error)
		rango_ep1.error = err;
	return rango_ep1.bound && rango_ep1.bound == rango_ep1.epoch;
}

/* Under rango_ep1.lock: the AoC has read on; a gap begins a new run. */
static void cs35l43_ep1_run(u64 before, u64 total)
{
	/*
	 * The reader starts before the first publication and dates each
	 * advance to its previous look. That look can precede either edge
	 * even when this report arrives after both. Account the bytes and
	 * their age as usual, but begin the run only on a qualifying look.
	 * Otherwise uninterrupted progress keeps a pre-edge run forever.
	 */
	if (rango_ep1.clocks != (BIT(0) | BIT(1)) || before < rango_ep1.edge)
		return;
	if (!rango_ep1.first_at)
		rango_ep1.first_at = before;
	if (!rango_ep1.run || before - rango_ep1.read_at >= CS35L43_EP1_READ_NS) {
		rango_ep1.run_at = before;
		rango_ep1.run_from = total;
		rango_ep1.run = 0;
	}
	rango_ep1.run++;
}

static void cs35l43_ep1_advance(u64 epoch, u64 before, u64 total, u64 *seen, u64 *at)
{
	unsigned long flags;
	bool trip = false;

	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	/* A report of an earlier stream counts for nothing. */
	if (epoch == rango_ep1.epoch) {
		if (!before || before < *at || total < *seen) {
			trip = cs35l43_ep1_error(-EPROTO);
		} else if (total > *seen) {
			if (seen == &rango_ep1.read)
				cs35l43_ep1_run(before, total);
			*seen = total;
			*at = before;
		}
	}
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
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
	cs35l43_ep1_advance(epoch, before, total, &rango_ep1.read, &rango_ep1.read_at);
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_read);

static void cs35l43_ep1_end(void);

/*
 * Under rango_ep1.lock: the stream has read all its data and nothing came
 * for longer than a turn of the AoC. Final once found: data written later
 * belongs to a stream whose stop is on its way.
 */
static bool cs35l43_ep1_at_end(u64 now)
{
	if (rango_ep1.read && rango_ep1.read == rango_ep1.written &&
	    (now - rango_ep1.read_at >= CS35L43_EP1_END_NS ||
	     now - rango_ep1.written_at >= CS35L43_EP1_WRITE_NS))
		rango_ep1.ended = true;
	return rango_ep1.ended;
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

	scoped_guard(raw_spinlock_irqsave, &rango_ep1.lock) {
		if (epoch != rango_ep1.epoch)
			return false;
		if (epoch != rango_ep1.bound)
			return rango_ep1.ended;
		if (!rango_ep1.error)
			cs35l43_ep1_at_end(ktime_get_boottime_ns());
		end = rango_ep1.ended;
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

	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	if (epoch && epoch == rango_ep1.epoch && epoch == rango_ep1.bound &&
	    !rango_ep1.error && rango_ep1.read && before > rango_ep1.read_at &&
	    before >= rango_ep1.written_at) {
		end = cs35l43_ep1_at_end(before);
		if (!end && before - rango_ep1.read_at >= CS35L43_EP1_READ_NS)
			trip = cs35l43_ep1_error(-ENODATA);
	}
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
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
	cs35l43_ep1_advance(epoch, before, total, &rango_ep1.written, &rango_ep1.written_at);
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

	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	if (epoch == rango_ep1.epoch)
		trip = cs35l43_ep1_error(err ?: -EIO);
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
	if (trip)
		cs35l43_cutoff_trip("EP1");
}
EXPORT_SYMBOL_GPL(cs35l43_ep1_fault);

static u64 cs35l43_ep1_oldest(void)
{
	guard(raw_spinlock_irqsave)(&rango_ep1.lock);
	return rango_ep1.oldest;
}

static void cs35l43_ep1_unbind(void)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	rango_ep1.bound = 0;
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
}

/*
 * The bound stream still advances both ways, without error: no zero
 * totals, consumption never ahead of publication, and both stamps fresh.
 * The time is taken under the lock, so that every stored stamp precedes it.
 * -ESTRPIPE with rango_daily.ended: the stream has read all its data. That
 * is no fault, but nothing goes on from there: the caller stops the pair. The
 * same error from anywhere else does not set the flag.
 */
static int cs35l43_ep1_validate(bool prearm)
{
	unsigned long flags;
	u64 now;
	int ret;

	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	now = ktime_get_boottime_ns();
	if (!rango_ep1.bound || rango_ep1.bound != rango_ep1.epoch)
		ret = -ESTALE;
	else if (rango_ep1.error)
		ret = rango_ep1.error;
	else if (!rango_ep1.read || !rango_ep1.written)
		ret = -ENODATA;
	else if (rango_ep1.read > rango_ep1.written)
		ret = -EPIPE;
	else if (rango_ep1.read_at > now || rango_ep1.written_at > now)
		ret = -EPROTO;
	else if (prearm && rango_ep1.stopping) {
		rango_daily.cancelled = true;
		ret = -ECANCELED;
	} else if (cs35l43_ep1_at_end(now)) {
		rango_daily.ended = true;
		ret = -ESTRPIPE;
	} else if (now - rango_ep1.read_at >= CS35L43_EP1_READ_NS ||
		   now - rango_ep1.written_at >= CS35L43_EP1_WRITE_NS)
		ret = -ENODATA;
	else
		ret = 0;
	if (!ret)
		rango_ep1.oldest = max(rango_ep1.oldest, now - rango_ep1.read_at);
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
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
	lockdep_assert_held(&rango_daily.gate);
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

	raw_spin_lock_irqsave(&rango_ep1.lock, flags);
	now = ktime_get_boottime_ns();
	if (!amp->clock_epoch)
		ret = -ENODATA;
	else if (amp->clock_epoch != rango_ep1.epoch)
		ret = -ESTALE;
	else if (rango_ep1.error)
		ret = rango_ep1.error;
	else if (rango_ep1.read > rango_ep1.written)
		ret = -EPIPE;
	else if (rango_ep1.read_at > now || rango_ep1.written_at > now)
		ret = -EPROTO;
	else if (bind && rango_ep1.stopping) {
		rango_daily.cancelled = true;
		ret = -ECANCELED;
	} else if (rango_ep1.run < CS35L43_EP1_RUN || rango_ep1.run_at < amp->clock_edge ||
		 rango_ep1.read_at - rango_ep1.run_at < CS35L43_EP1_RUN_NS ||
		 rango_ep1.read - rango_ep1.run_from <
		 div_u64(rango_ep1.second * CS35L43_EP1_RUN_NS, NSEC_PER_SEC) ||
		 now - rango_ep1.read_at >= CS35L43_EP1_READ_NS - reserve ||
		 now - rango_ep1.written_at >= CS35L43_EP1_WRITE_NS - reserve)
		ret = -EAGAIN;
	else
		ret = 0;
	if (!ret && bind)
		rango_ep1.bound = rango_ep1.epoch;
	raw_spin_unlock_irqrestore(&rango_ep1.lock, flags);
	return ret;
}

static int cs35l43_ep1_steady(const struct cs35l43_private *amp, bool bind)
{
	return cs35l43_ep1_ready(amp, bind, 0);
}

/* Read the live fields together. The HPF must already be enabled. */
static int cs35l43_output_levels(struct cs35l43_private *a)
{
	u32 volume = (CS35L43_CAP_PCM - CS35L43_PCM_VOL_0DB) &
		     (CS35L43_AMP_VOL_PCM_MASK >> CS35L43_AMP_VOL_PCM_SHIFT);

	return prot_expect(a->regmap, CS35L43_AMP_GAIN, CS35L43_AMP_GAIN_PCM_MASK,
			   CS35L43_CAP_GAIN << CS35L43_AMP_GAIN_PCM_SHIFT) ?:
	       prot_expect(a->regmap, CS35L43_AMP_CTRL,
			   CS35L43_AMP_HPF_PCM_EN_MASK | CS35L43_AMP_VOL_PCM_MASK,
			   CS35L43_AMP_HPF_PCM_EN_MASK | (volume << CS35L43_AMP_VOL_PCM_SHIFT));
}

/* The daily levels with the AMP output of each side as expected now. */
static int cs35l43_daily_levels(struct cs35l43_private *a, bool enabled)
{
	return cs35l43_output_levels(a) ?: prot_route(a) ?: prot_blocks(a, enabled, 0);
}

static int cs35l43_guard_route(struct cs35l43_private *a, u32 source);

/*
 * The earpiece's levels and route on the left amp: the speaker's fixed
 * levels and DSP inputs, the PCM from ASPRX1, the AMP output as expected.
 */
static int cs35l43_receiver_levels(struct cs35l43_private *l, bool enabled)
{
	return cs35l43_guard_route(l, CS35L43_INPUT_SRC_ASPRX1) ?: prot_blocks(l, enabled, 0);
}

/*
 * What a pair sample does not read: the levels, the DSP inputs, the PCM
 * source and the ASP input, and the PLL unlock latch. The IRQ clears the
 * latches it handled; it sets rango_irq_error too.
 */
static int cs35l43_guard_inputs(struct cs35l43_private *a)
{
	static const u32 inputs[] = { 8, 8, 0x29, 0x19, 0x18, 0x28 };
	__be32 raw[ARRAY_SIZE(inputs)];
	int i, ret;

	if (rango_daily.starting && rango_daily.was_warm && !rango_daily.rx) {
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
		ret = prot_expect(a->regmap, CS35L43_DSP1RX1_INPUT + 4 * i,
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
	       prot_expect(a->regmap, CS35L43_DACPCM1_INPUT, CS35L43_INPUT_MASK, source) ?:
	       prot_expect(a->regmap, CS35L43_ASP_ENABLES1, CS35L43_ASP_RX1_EN_MASK,
			   CS35L43_ASP_RX1_EN_MASK) ?:
	       prot_expect(a->regmap, CS35L43_IRQ1_EINT_2,
			   CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK, 0);
}

/* One full sample of the live pair; @begin is taken before any read. */
static int cs35l43_guard_check(u64 *begin)
{
	struct cs35l43_trial *t = cs35l43_trial_init(&rango_trials.guard);
	struct cs35l43_observation *s = t->samples[0];
	int i, ret;

	lockdep_assert_held(&rango_lock);
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		t->enabled[i] = true;
		t->locked[i] = true;
		t->running[i] = true;
	}
	*begin = ktime_get_boottime_ns();
	t->attempt = *begin;
	t->end = *begin + CS35L43_GUARD_SPAN_NS;
	if (rango_daily.gen != atomic64_read(&rango_generation))
		return -ESTALE;
	if (rango_daily.rx) {
		/* The right side's off is part of every earpiece sample. */
		t->clocked = true;
		return cs35l43_ep1_check() ?: cs35l43_receiver_observe(t, s, "guard") ?:
		       cs35l43_guard_route(rango_amps[0], CS35L43_INPUT_SRC_ASPRX1) ?:
		       cs35l43_trial_valid(t->end);
	}
	ret = cs35l43_ep1_check() ?: cs35l43_pair_observe(t, s, "guard");
	for (i = 0; !ret && i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_private *a = rango_amps[i];

		/* The pair sample read blocks and latches 1 and 3 already. */
		ret = cs35l43_guard_route(a, CS35L43_INPUT_DSP_TX5) ?:
		      cs35l43_trial_valid(t->end);
	}
	return ret;
}

/* Both sides verified off, paused and free of faults: disarm, else latch. */
static int cs35l43_daily_finish(int ret)
{
	int i;

	guard(mutex)(&rango_irq_lock);
	ret = ret ?: atomic_read(&rango_irq_error);
	scoped_guard(raw_spinlock_irqsave, &rango_ep1.lock) {
		if (rango_ep1.bound && rango_ep1.bound == rango_ep1.epoch)
			ret = ret ?: rango_ep1.error;
		rango_ep1.bound = 0;
	}
	for (i = 0; !ret && i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_private *a = rango_amps[i];

		if (!a || a->amp_powered || a->protection->playing ||
		    a->protection->pup_pending || a->protection->off_error ||
		    a->protection->error) {
			ret = -EIO;
			break;
		}
		ret = prot_expect(a->regmap, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
		      prot_expect(a->regmap, CS35L43_IRQ1_EINT_3, 0x400c1, 0);
	}
	if (!ret)
		ret = cs35l43_cutoff_armed() ? cs35l43_cutoff_disarm(U64_MAX) : -ETIMEDOUT;
	if (ret)
		cs35l43_cutoff_trip("unverified daily stop");
	return ret;
}

/*
 * A start's samples and protection commands, logged once its stream is off
 * so that no print runs under a start or guard deadline (rango_lock).
 * Times are BOOTTIME ns; a value whose read did not succeed prints 0 and
 * its valid bit or rc says so.
 */
static struct {
	struct cs35l43_trial t;
	u64 since, gen, first, edge[2], steady[2];
	int rc;
	bool rx, pending;
} rango_report;

static void cs35l43_report_save(struct cs35l43_trial *t, u64 since, int rc)
{
	int i;

	lockdep_assert_held(&rango_lock);
	rango_report.t = *t;
	rango_report.since = since;
	rango_report.gen = rango_daily.gen;
	rango_report.rc = rc;
	rango_report.rx = rango_daily.rx;
	scoped_guard(raw_spinlock_irqsave, &rango_ep1.lock)
		rango_report.first = rango_ep1.first_at;
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		rango_report.edge[i] = rango_amps[i]->clock_edge;
		rango_report.steady[i] = rango_amps[i]->clock_steady;
	}
	rango_report.pending = true;
}

static void cs35l43_report_window(struct device *dev, const char *side, const char *phase,
				  const struct prot_window *w)
{
	if (!w->begin)
		return;
	dev_info(dev,
		 "command read %s side=%s generation=%llu rc=%d at=%llu..%llu state=%u last=%u clock=%u\n",
		 phase, side, rango_report.gen, w->rc, w->begin, w->end,
		 w->rc ? 0 : w->state, w->rc ? 0 : w->last, w->rc ? 0 : w->clock);
}

static void cs35l43_report_marks(struct device *dev, const struct cs35l43_trial *t)
{
	static const char * const name[CS35L43_MARKS] = {
		"start", "armed", "attempt", "live", "renewed",
		"called", "halt", "queued", "entered", "stop", "written", "off", "paused",
		"disarmed",
	};
	const struct cs35l43_mark *m = t->marks;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(name); i++, m++)
		if (m->at)
			dev_info(dev,
				 "mark %s generation=%llu at=%llu cpu=%d nice=%d policy=%u rtprio=%u delay=%llu pid=%d comm=%s\n",
				 name[i], rango_report.gen, m->at, m->cpu, m->nice,
				 m->policy, m->rt_priority, m->delay, m->pid, m->comm);
}

static void cs35l43_report_flush(struct cs35l43_private *amp, const struct cs35l43_trial *stop,
				 bool clean)
{
	const char *mode = rango_report.rx ? "earpiece" : "speaker";
	const struct cs35l43_trial *t = &rango_report.t;
	static const char * const side[] = { "L", "R" };
	unsigned int i, j;

	lockdep_assert_held(&rango_lock);
	if (!rango_report.pending)
		return;
	rango_report.pending = false;
	/* Of both sides: the clock edge and the steady reading after it. */
	dev_info(amp->dev, "clock generation=%llu edge=%llu,%llu first=%llu steady=%llu,%llu\n",
		 rango_report.gen, rango_report.edge[0], rango_report.edge[1], rango_report.first,
		 rango_report.steady[0], rango_report.steady[1]);
	cs35l43_report_marks(amp->dev, t);
	if (stop)
		cs35l43_report_marks(amp->dev, stop);
	for (i = 0; i < t->count && i < ARRAY_SIZE(t->samples); i++) {
		for (j = 0; j < 2; j++) {
			const struct cs35l43_observation *s = &t->samples[i][j];

			if (!s->begin)
				continue;
			dev_info(amp->dev,
				 "sample %u %s side=%s phase=%s rc=%d at=%llu..%llu delay=%llu..%llu valid=%x sts=%x en=%x state=%u last=%u clock=%u\n",
				 i, mode, side[j], s->phase ?: "-", s->rc, s->begin, s->end,
				 s->delay[0], s->delay[1], s->valid,
				 s->valid & CS35L43_OBS_STS ? s->sts : 0,
				 s->valid & CS35L43_OBS_EN ? s->en : 0,
				 s->valid & CS35L43_OBS_WINDOW ? s->window.state : 0,
				 s->valid & CS35L43_OBS_WINDOW ? s->window.last : 0,
				 s->valid & CS35L43_OBS_WINDOW ? s->window.clock : 0);
		}
	}
	for (j = 0; j < ARRAY_SIZE(rango_amps); j++) {
		struct cs35l43_protection *p;
		const struct prot_trace *tr;
		struct prot_window after = {};

		if (!rango_amps[j])
			continue;
		p = rango_amps[j]->protection;
		tr = &p->trace;
		/* PLAY of this start: pre (with EN before it), mailbox, active. */
		if (!rango_report.rx && tr->begin >= rango_report.since) {
			dev_info(amp->dev,
				 "command PLAY side=%s generation=%llu warm=%d rc=%d sent=%llu en=%x\n",
				 side[j], rango_report.gen, p->warm, tr->result, tr->sent,
				 tr->pre.begin ? tr->before : 0);
			cs35l43_report_window(amp->dev, side[j], "pre", &tr->pre);
			cs35l43_report_window(amp->dev, side[j], "mailbox", &tr->mailbox);
			cs35l43_report_window(amp->dev, side[j], "active", &tr->active);
		}
		/* PAUSE: the paired stop's poll, or a single side's. */
		if (stop && stop->pause_n) {
			if (!stop->sent[1])
				dev_info(amp->dev, "command PAUSE side=%s generation=%llu paired=1 sent=%llu poll=%llu reads=%u\n",
					 side[j], rango_report.gen, stop->sent[j],
					 stop->pause_start, stop->pause_n);
			else
				dev_info(amp->dev, "command PAUSE side=%s generation=%llu paired=1 sent=%llu reads=%u\n",
					 side[j], rango_report.gen, stop->pause_start, stop->pause_n);
			for (i = 0; i < stop->pause_n; i++) {
				const struct cs35l43_pause_sample *s = &stop->pause[i][j];

				if (s->wake)
					dev_info(amp->dev, "command read pause side=%s generation=%llu wake=%llu at=%llu..%llu delay=%llu rc=%d state=%u\n",
						 side[j], rango_report.gen, s->wake, s->begin,
						 s->end, s->delay, s->rc, s->rc ? 0 : s->state);
			}
		} else if (p->pause_count && p->pause_sent >= rango_report.since) {
			dev_info(amp->dev, "command PAUSE side=%s generation=%llu paired=0 sent=%llu reads=%u\n",
				 side[j], rango_report.gen, p->pause_sent, p->pause_count);
			for (i = 0; i < p->pause_count; i++)
				dev_info(amp->dev, "command read pause side=%s generation=%llu wake=%llu at=%llu..%llu rc=%d state=%u\n",
					 side[j], rango_report.gen, p->pause_reads[i].wake,
					 p->pause_reads[i].begin, p->pause_reads[i].at,
					 p->pause_reads[i].rc,
					 p->pause_reads[i].rc ? 0 : p->pause_reads[i].state);
		}
		/*
		 * The three words after a clean stop, as the next PLAY will find
		 * them. After any fault or with the cutoff latched: no new read.
		 */
		if (clean && !cs35l43_cutoff_latched() && !atomic_read(&rango_irq_error) &&
		    !p->error && !p->off_error) {
			prot_window_read(p, &after);
			cs35l43_report_window(amp->dev, side[j], "after", &after);
		}
	}
	dev_info(amp->dev, "start %s generation=%llu warm=%d samples=%u rc=%d\n",
		 mode, rango_report.gen, rango_amps[0] ? rango_amps[0]->protection->warm : 0,
		 t->count, rango_report.rc);
}

/* The left amp after an earpiece stop: one sample, recorded only. */
static void cs35l43_receiver_after(struct cs35l43_private *l)
{
	struct cs35l43_observation s = { .phase = "off" };
	int ret;

	s.begin = ktime_get_boottime_ns();
	ret = regmap_read_bypassed(l->regmap, CS35L43_IRQ1_STS_2, &s.sts);
	if (!ret) {
		s.valid |= CS35L43_OBS_STS;
		ret = regmap_read_bypassed(l->protection->dsp.regmap, 0x02801030, &s.en);
	}
	if (!ret) {
		s.valid |= CS35L43_OBS_EN;
		ret = prot_window_read(l->protection, &s.window);
	}
	if (!ret)
		s.valid |= CS35L43_OBS_WINDOW;
	s.end = ktime_get_boottime_ns();
	dev_info(l->dev,
		 "earpiece sample off generation=%llu rc=%d span=%llu valid=%x sts=%x en=%x state=%u last=%u clock=%u\n",
		 rango_daily.gen, ret, s.end - s.begin, s.valid,
		 s.valid & CS35L43_OBS_STS ? s.sts : 0, s.valid & CS35L43_OBS_EN ? s.en : 0,
		 s.valid & CS35L43_OBS_WINDOW ? s.window.state : 0,
		 s.valid & CS35L43_OBS_WINDOW ? s.window.last : 0,
		 s.valid & CS35L43_OBS_WINDOW ? s.window.clock : 0);
}

/*
 * The paired stop of a daily stream, under rango_lock: AMP off on both
 * sides before PAUSE under GLOBAL, then PDN with PDN_DONE, GLOBAL off and
 * the verified off (cs35l43_pair_off), then disarm. The off writes are
 * unconditional. A @fault or any failure latches.
 */
static int cs35l43_daily_stop(struct cs35l43_private *amp, int fault)
{
	const struct reg_sequence off = { CS35L43_BLOCK_ENABLES, 0x3720 };
	struct cs35l43_trial *t = cs35l43_trial_init(&rango_trials.stop);
	const char *name = rango_daily.rx ? "earpiece" : "daily";
	bool rx = rango_daily.rx;
	int i, ret = fault, err;

	lockdep_assert_held(&rango_lock);
	t->stop = true;
	t->end = U64_MAX;
	atomic_set(&rango_daily.live, 0);
	scoped_guard(mutex, &rango_daily.gate) {
		if (rango_daily.halted) {
			t->marks[CS35L43_MARK_CALLED] = rango_daily.halt_call;
			t->marks[CS35L43_MARK_HALT] = rango_daily.halt;
			t->marks[CS35L43_MARK_QUEUED] = rango_daily.halt_queued;
			t->marks[CS35L43_MARK_ENTERED] = rango_daily.halt_entry;
		}
	}
	cs35l43_mark(t, CS35L43_MARK_STOP);
	/*
	 * An earpiece stream never powers the right amp: found on at the stop
	 * (after the last tick) it is a fault, latched before the write below
	 * would hide it.
	 */
	if (rango_daily.rx && rango_amps[1]) {
		err = cs35l43_right_off(rango_amps[1], 0);
		if (err) {
			cs35l43_cutoff_trip("earpiece right");
			dev_err(rango_amps[1]->dev, "earpiece stop: right amplifier not off: %d\n",
				err);
			ret = ret ?: err;
		}
	}
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		if (!rango_amps[i]) {
			ret = ret ?: -ENODEV;
			continue;
		}
		err = regmap_multi_reg_write_bypassed(rango_amps[i]->regmap, &off, 1);
		ret = ret ?: err;
	}
	cs35l43_mark(t, CS35L43_MARK_WRITTEN);
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		if (!rango_amps[i])
			continue;
		err = prot_expect(rango_amps[i]->regmap, CS35L43_BLOCK_ENABLES,
				  CS35L43_AMP_EN_MASK, 0);
		ret = ret ?: err;
	}
	if (!ret)
		cs35l43_mark(t, CS35L43_MARK_OFF);
	/* PAUSE only with both AMPs verified off, and only after a PLAY. */
	if (!ret && !rango_daily.rx) {
		ret = cs35l43_trial_pause(t);
		cs35l43_mark(t, CS35L43_MARK_PAUSED);
	}
	ret = cs35l43_pair_off(amp, ret);
	for (i = 0; !ret && !rx && rango_daily.was_warm && i < 2; i++) {
		struct prot_window w;

		ret = prot_window_read(rango_amps[i]->protection, &w);
		if (!ret && (w.state != CS35L43_AUDIO_STATE_READY || w.last != PROT_LAST_PAUSE))
			ret = -EPROTO;
	}
	ret = cs35l43_daily_finish(ret);
	if (!ret)
		cs35l43_mark(t, CS35L43_MARK_DISARMED);
	/* The left amp's off sample: after the disarm, only after a clean stop. */
	if (rx && !ret && rango_amps[0] && !cs35l43_cutoff_latched() &&
	    !atomic_read(&rango_irq_error))
		cs35l43_receiver_after(rango_amps[0]);
	/*
	 * Only the verified clean speaker stop rests both DSPs. A warm
	 * start can halt before either PLAY or after L alone. An untouched
	 * side must have stayed READY. An earpiece sends no PLAY.
	 */
	if (!ret && !rx && t->pause_n) {
		for (i = 0; i < ARRAY_SIZE(rango_amps); i++)
			WRITE_ONCE(rango_amps[i]->protection->rested, true);
		rango_slept = false;
	}
	scoped_guard(mutex, &rango_daily.setup)
		rango_daily.active = false;
	rango_daily.rx = false;
	dev_info(amp->dev, "%s stream off: %d generation=%llu ticks=%llu missed=%d\n",
		 name, ret, rango_daily.gen, rango_daily.ticks, atomic_read(&rango_daily.missed));
	dev_info(amp->dev, "%s oldest EP1 reading at a check: %llu us old, limit %llu us\n",
		 name, div_u64(cs35l43_ep1_oldest(), NSEC_PER_USEC),
		 div_u64(CS35L43_EP1_READ_NS, NSEC_PER_USEC));
	cs35l43_report_flush(amp, t, !ret);
	return ret;
}

/* Every stop path of the pair: the daily stream's own stop when one is on. */
static int cs35l43_pair_stop(struct cs35l43_private *amp, int fault)
{
	lockdep_assert_held(&rango_lock);
	if (rango_daily.active)
		return cs35l43_daily_stop(amp, fault);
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
	struct cs35l43_mark queued;
	int ret;
};

/*
 * The first step of a controlled stop, in its caller's thread and outside
 * rango_lock: no renewal, no new tick and no new step of a start, the
 * cutoff's deadline shortened for the paired stop. The deadline runs from
 * the first halt, whatever the stop then has to wait for.
 * The cutoff is STOPPING before the gate shows the halt: a start that sees
 * the halt stops the pair, and its disarm must find a controlled stop.
 *
 * The caller does not lose its CPU between the deadline and the hand-over of
 * @stop, if any. The gate is free by then: the thread takes it too, and would
 * wait there for a caller that it has just preempted.
 */
static void cs35l43_daily_halt(struct cs35l43_stop *stop)
{
	struct cs35l43_mark call = cs35l43_mark_now();

	mutex_lock(&rango_daily.gate);
	preempt_disable();
	/* A stop has several callers; only the first moves the deadline. */
	if (!rango_daily.halted) {
		rango_daily.halt_call = call;
		rango_daily.halt = cs35l43_mark_now();
		rango_daily.halt_queued.at = 0;
		rango_daily.halt_entry.at = 0;
	}
	atomic_set(&rango_daily.live, 0);
	cs35l43_cutoff_stopping(CS35L43_STOP_NS);
	WRITE_ONCE(rango_daily.halted, true);
	mutex_unlock(&rango_daily.gate);
	if (stop) {
		stop->queued = cs35l43_mark_now();
		kthread_queue_work(rango_daily.starter, &stop->work);
	}
	preempt_enable();
}

/* After a halt: wait for a running guard sample, never from the guard work. */
static void cs35l43_daily_drain(void)
{
	hrtimer_cancel(&rango_daily.timer);
	cancel_work_sync(&rango_daily.work);
}

static void cs35l43_daily_fault(int err)
{
	lockdep_assert_held(&rango_lock);
	atomic_set(&rango_daily.live, 0);
	/* Latch first: the stop and the log come after the cutoff. */
	cs35l43_cutoff_trip("daily guard");
	dev_err(rango_amps[0] ? rango_amps[0]->dev : NULL, "daily guard fault: %d\n", err);
	if (rango_amps[0])
		cs35l43_daily_stop(rango_amps[0], err);
}

/*
 * A sample's begin is taken before its reads; the EP1 state is checked
 * again at the renewal itself. Every failed check latches, also one that
 * runs into a controlled stop: a stop changes nothing a check reads before
 * it holds rango_lock. Only the renewal itself is skipped after a halt.
 * A stream that has read all its data is no fault: it is stopped instead of
 * renewed, and the deadline bounds that stop.
 */
static void cs35l43_guard_work(struct work_struct *work)
{
	u64 begin;
	int ret;

	guard(mutex)(&rango_lock);
	if (!atomic_read(&rango_daily.live))
		return;
	rango_daily.ended = false;
	ret = cs35l43_guard_check(&begin);
	if (!ret) {
		scoped_guard(mutex, &rango_daily.gate) {
			if (rango_daily.halted)
				return;
			ret = cs35l43_ep1_check() ?:
			      cs35l43_cutoff_renew(rango_daily.gen, begin, CS35L43_GUARD_SPAN_NS);
		}
	}
	if (!ret) {
		rango_daily.ticks++;
		return;
	}
	if (ret == -ESTRPIPE && rango_daily.ended)
		cs35l43_ep1_end();
	else
		cs35l43_daily_fault(ret);
}

/* Only queues the work; a tick that finds it still pending is counted. */
static enum hrtimer_restart cs35l43_guard_tick(struct hrtimer *timer)
{
	if (!atomic_read(&rango_daily.live))
		return HRTIMER_NORESTART;
	if (!queue_work(system_highpri_wq, &rango_daily.work))
		atomic_inc(&rango_daily.missed);
	hrtimer_forward_now(timer, ns_to_ktime(CS35L43_GUARD_TICK_NS));
	return HRTIMER_RESTART;
}

static void cs35l43_start_work(struct kthread_work *work);
static void cs35l43_end_work(struct kthread_work *work);
static struct cs35l43_stop rango_end;

/*
 * A start reads its way through a 30 ms deadline and sleeps in every
 * transfer, and so does a controlled stop. On a workqueue or in the thread
 * that closes the stream they compete again after each one with any other
 * task there. This thread runs them ahead of those and behind the cutoff's
 * worker, which must always be able to interrupt it.
 */
int cs35l43_daily_init(void)
{
	struct kthread_worker *worker;

	worker = kthread_run_worker(0, "cs35l43-start");
	if (IS_ERR(worker))
		return PTR_ERR(worker);
	sched_set_fifo_low(worker->task);
	rango_daily.starter = worker;
	kthread_init_work(&rango_daily.start, cs35l43_start_work);
	kthread_init_work(&rango_end.work, cs35l43_end_work);
	raw_spin_lock_init(&rango_ep1.lock);
	mutex_init(&rango_daily.gate);
	mutex_init(&rango_daily.setup);
	INIT_WORK(&rango_daily.work, cs35l43_guard_work);
	hrtimer_setup(&rango_daily.timer, cs35l43_guard_tick, CLOCK_BOOTTIME, HRTIMER_MODE_ABS);
	return 0;
}

void cs35l43_daily_exit(void)
{
	atomic_set(&rango_daily.live, 0);
	hrtimer_cancel(&rango_daily.timer);
	cancel_work_sync(&rango_daily.work);
	kthread_destroy_worker(rango_daily.starter);
}

/*
 * Every positive step: under the gate, never after a halt. The caller
 * holds rango_lock; the halt takes only the gate.
 */
#define cs35l43_daily_step(expr) ({					\
	int __ret = -ECANCELED;						\
	scoped_guard(mutex, &rango_daily.gate) {			\
		if (rango_daily.halted)					\
			rango_daily.cancelled = true;			\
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
static int cs35l43_daily_armed(struct cs35l43_trial *t)
{
	return cs35l43_ep1_check() ?: cs35l43_trial_valid(t->end);
}

static int cs35l43_daily_write(struct cs35l43_private *a, u64 end, unsigned int reg, u32 val)
{
	const struct reg_sequence seq = { reg, val };
	int ret;

	rango_write_end = end;
	WRITE_ONCE(rango_writer, current);
	ret = regmap_multi_reg_write_bypassed(a->regmap, &seq, 1);
	WRITE_ONCE(rango_writer, NULL);
	return ret;
}

/*
 * The arm, under the gate. @t->end is still the first pair's own bound. The
 * new deadline counts from before that bound, EP1, the stream and the IRQ
 * state are checked: a delay anywhere here makes the pair stale or is part
 * of the deadline, never free.
 */
static int cs35l43_daily_arm(struct cs35l43_trial *t, u64 gen, u64 *start)
{
	int ret;

	if (gen != atomic64_read(&rango_generation))
		return -ECANCELED;
	*start = cs35l43_mark(t, CS35L43_MARK_ARMED);
	ret = cs35l43_stream_valid(t->end) ?: cs35l43_ep1_validate(true);
	if (ret)
		return ret;
	t->end = *start + CS35L43_TRIAL_NS;
	return cs35l43_reset_guard(gen, t->end);
}

static int cs35l43_start_patch(struct cs35l43_private *a, u64 end)
{
	int ret = cs35l43_stop_before_arm() ?: cs35l43_trial_valid(end);

	if (ret)
		return ret;
	a->protection->pup_pending = true;
	return cs35l43_patch(a, true, end);
}

static int cs35l43_start_global(struct cs35l43_private *a, u64 end)
{
	int ret = cs35l43_trial_valid(end) ?: cs35l43_play_permitted();

	if (ret)
		return ret;
	a->amp_powered = true;
	return cs35l43_daily_write(a, end, CS35L43_GLOBAL_ENABLES, 1);
}

/*
 * The warm pair is already tuned. Both full preconditions were read
 * before the arm. The global-both pair (or its next poll) proves READY,
 * LAST_PAUSE, GLOBAL on, AMP off and PLL lock on both. Never initiate a
 * second command after a stop. A single sleep covers both replies.
 */
static int cs35l43_warm_play(struct cs35l43_trial *t)
{
	struct cs35l43_private *a;
	int i, ret;

	for (i = 0; i < 2; i++) {
		a = rango_amps[i];
		ret = cs35l43_daily_step(cs35l43_trial_valid(t->end) ?:
					 cs35l43_play_permitted() ?: prot_send_play(a));
		if (ret)
			return ret;
		rango_daily.played |= BIT(i);
	}
	t->before_play = false;
	usleep_range(2000, 2200);
	for (i = 0; i < 2; i++) {
		a = rango_amps[i];
		ret = cs35l43_daily_armed(t) ?: prot_play_reply(a);
		if (ret)
			return ret;
		t->running[i] = a->protection->trace.mailbox.state ==
				CS35L43_AUDIO_STATE_RUNNING;
	}
	return 0;
}

/*
 * PUP to the confirmed AMP pair inside the start deadline, then LIVE.
 *
 * The left side's pre-PUP sample needs no deadline, as GLOBAL and AMP are
 * off: it runs before the arm, under a bound of its own. Nothing lies
 * between the two but the checks of cs35l43_daily_arm().
 *
 * Inside the deadline: the left PUP patch, the right side's pre-PUP sample
 * and patch, post-PUP, GLOBAL with a sample per side, the RUNNING/lock poll
 * and the strict confirm, then the two bounded AMP writes each followed by
 * a sample. The route part of the first full live sample
 * (cs35l43_guard_route, 11 reads per side) lies between confirm and the
 * attempt; the strict amp-both sample is its pair part. Everything else
 * checked inside the deadline costs no transfer.
 */
static int cs35l43_daily_power(struct cs35l43_trial *t, u64 gen)
{
	struct cs35l43_private *a;
	u64 start, begin;
	int i, ret;

	/* Before the deadline starts: EP1, both levels and routes, the stream. */
	ret = cs35l43_ep1_validate(true);
	for (i = 0; !ret && i < ARRAY_SIZE(rango_amps); i++)
		ret = cs35l43_daily_levels(rango_amps[i], false);
	if (ret)
		return ret;
	/* Cold PLAY already answered. Warm PLAY waits for both PLLs. */
	t->before_play = rango_daily.was_warm;
	for (i = 0; !t->before_play && i < ARRAY_SIZE(rango_amps); i++)
		t->running[i] = rango_amps[i]->protection->trace.active.state ==
				CS35L43_AUDIO_STATE_RUNNING;
	t->end = cs35l43_mark(t, CS35L43_MARK_START) + CS35L43_TRIAL_NS;
	rango_daily.prearm = true;
	ret = cs35l43_pair_sample(t, "pre-pup");
	rango_daily.prearm = false;
	ret = ret ?: cs35l43_daily_step(cs35l43_daily_arm(t, gen, &start));
	if (ret)
		return ret;
	t->armed = true;
	scoped_guard(mutex, &rango_irq_lock)
		rango_watch_unlock = true;

	for (i = 0; i < 2; i++) {
		a = rango_amps[i];
		ret = (i ? cs35l43_pair_sample(t, "pre-pup") : 0) ?: cs35l43_daily_armed(t);
		if (ret)
			return ret;
		ret = cs35l43_daily_step(cs35l43_start_patch(a, t->end));
		if (ret)
			return ret;
	}
	ret = cs35l43_pair_sample(t, "post-pup");
	if (ret)
		return ret;
	for (i = 0; i < 2; i++) {
		a = rango_amps[i];
		ret = cs35l43_daily_armed(t);
		if (ret)
			return ret;
		ret = cs35l43_daily_step(cs35l43_start_global(a, t->end)) ?:
		      cs35l43_pair_sample(t, i ? "global-both" : "global-left");
		if (ret)
			return ret;
	}
	while (!t->locked[0] || !t->locked[1] ||
	       (!t->before_play && (!t->running[0] || !t->running[1]))) {
		usleep_range(100, 150);
		ret = cs35l43_daily_step(0) ?: cs35l43_pair_sample(t, "global-check");
		if (ret)
			return ret;
	}
	if (t->before_play) {
		ret = cs35l43_warm_play(t);
		if (ret)
			return ret;
	}
	/* Strict: both RUNNING, PLL lock, DSP EN and CLOCK_OK before any AMP. */
	ret = cs35l43_pair_sample(t, "confirm") ?: cs35l43_daily_armed(t);
	if (ret)
		return ret;

	/*
	 * No warm delta. Confirm includes prot_live and the actual active
	 * window, plus BLOCK_ENABLES. guard_route checks the levels, source,
	 * six DSP inputs, ASP and the IRQ latch before either AMP.
	 */
	if (rango_daily.was_warm)
		for (i = 0; i < 2; i++)
			rango_amps[i]->protection->trace.active =
				t->samples[t->count - 1][i].window;

	/* The first full live sample begins with its route part. */
	begin = ktime_get_boottime_ns();
	for (i = 0; i < 2; i++) {
		ret = cs35l43_guard_route(rango_amps[i], CS35L43_INPUT_DSP_TX5) ?:
		      cs35l43_daily_armed(t);
		if (ret)
			return ret;
	}

	if (rango_daily.was_warm)
		for (i = 0; i < 2; i++)
			rango_amps[i]->protection->trace.result = 0;
	t->attempt = cs35l43_mark(t, CS35L43_MARK_ATTEMPT);
	t->end = min(t->end, t->attempt + CS35L43_AMP_RIGHT_NS);
	for (i = 0; i < 2; i++) {
		ret = cs35l43_daily_armed(t) ?:
		      cs35l43_daily_step(cs35l43_play_permitted() ?:
					 cs35l43_daily_write(rango_amps[i], t->end,
							     CS35L43_BLOCK_ENABLES, 0x3721)) ?:
		      cs35l43_trial_valid(t->end);
		if (ret)
			return ret;
		t->enabled[i] = true;
		if (i)
			t->end = min(start + CS35L43_TRIAL_NS, t->attempt + CS35L43_AMP_BOTH_NS);
		/* amp-both is strict with both AMPs on: the sample's pair part. */
		ret = cs35l43_pair_sample(t, i ? "amp-both" : "amp-left");
		if (ret)
			return ret;
	}

	/* Under the gate: LIVE from @begin, EP1 again, the first renewal and tick. */
	scoped_guard(mutex, &rango_daily.gate) {
		if (rango_daily.halted) {
			rango_daily.cancelled = true;
			return -ECANCELED;
		}
		ret = cs35l43_stop_before_arm() ?: cs35l43_cutoff_live(gen, begin);
		if (ret)
			return ret;
		cs35l43_mark(t, CS35L43_MARK_LIVE);
		ret = cs35l43_ep1_check() ?:
		      cs35l43_cutoff_renew(gen, begin, CS35L43_GUARD_SPAN_NS);
		if (ret)
			return ret;
		cs35l43_mark(t, CS35L43_MARK_RENEWED);
		rango_daily.starting = false;
		atomic_set(&rango_daily.live, 1);
		hrtimer_start(&rango_daily.timer, ns_to_ktime(begin + CS35L43_GUARD_TICK_NS),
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
	bool warm = READ_ONCE(rango_amps[0]->protection->rested);
	int i, ret;

	lockdep_assert_held(&rango_lock);
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_protection *p = rango_amps[i]->protection;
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
	rango_daily.was_warm = warm;
	return 0;
}

/* pair_off has already checked both outputs and paused every playing side. */
static int cs35l43_abort_side(struct cs35l43_private *a, bool played)
{
	struct cs35l43_protection *p = a->protection;
	bool warm = rango_daily.was_warm;
	struct prot_pause_read *last;
	struct prot_window w;
	int ret;

	if (p->epoch != rango_daily.gen || p->playing || p->pup_pending ||
	    a->amp_powered || p->off_error || !p->applied ||
	    p->play_attempted != played || p->pause_attempted != played ||
	    READ_ONCE(p->rested) != (!played && warm))
		return -EPROTO;
	if (played) {
		if (p->warm != warm || p->trace.result || !p->trace.sent ||
		    p->pause_sent <= p->trace.sent || !p->pause_count ||
		    p->pause_count > ARRAY_SIZE(p->pause_reads))
			return -EPROTO;
		last = &p->pause_reads[p->pause_count - 1];
		if (last->rc || last->state != CS35L43_AUDIO_STATE_READY ||
		    last->begin <= p->pause_sent || last->at < last->begin ||
		    last->at - p->pause_sent >= PROT_PAUSE_NS)
			return -EPROTO;
	}
	ret = prot_preloaded(p) ?: prot_live(p) ?: prot_window_read(p, &w);
	if (ret)
		return ret;
	if (w.state != CS35L43_AUDIO_STATE_READY || w.last != PROT_LAST_PAUSE)
		return -EPROTO;
	return prot_expect(a->regmap, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
	       prot_expect(a->regmap, CS35L43_IRQ1_EINT_3, 0x400c1, 0);
}

/*
 * No command to the DSP here. Keep EP1 bound through the sleeping reads.
 * A new prepare, lost transfer or generation change invalidates the pair.
 * Commit both histories under rango_lock before giving up the binding.
 */
static int cs35l43_abort_finish(void)
{
	unsigned int played = rango_daily.played;
	u64 epoch = rango_amps[0]->clock_epoch;
	int i, ret;

	lockdep_assert_held(&rango_lock);
	guard(mutex)(&rango_irq_lock);
	ret = atomic_read(&rango_irq_error);
	if (prot_sleeping() || !epoch || epoch != rango_amps[1]->clock_epoch ||
	    (played != 3 && !(played == 1 && rango_daily.was_warm)))
		return -EPROTO;

	for (i = 0; !ret && i < ARRAY_SIZE(rango_amps); i++)
		ret = cs35l43_abort_side(rango_amps[i], played & BIT(i));
	if (ret)
		return ret;

	guard(raw_spinlock_irqsave)(&rango_ep1.lock);
	if (rango_ep1.bound != epoch || rango_ep1.epoch != epoch || rango_ep1.error ||
	    rango_daily.gen != atomic64_read(&rango_generation) ||
	    cs35l43_cutoff_armed() || cs35l43_cutoff_latched() ||
	    atomic_read(&rango_irq_error))
		return -ESTALE;
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++)
		WRITE_ONCE(rango_amps[i]->protection->rested, true);
	rango_ep1.bound = 0;
	return 0;
}

/* A start that failed: stop what it armed, else switch the pair off. */
static int cs35l43_start_failed(struct cs35l43_private *amp, struct cs35l43_trial *t, int ret)
{
	bool halted;

	rango_daily.starting = false;
	scoped_guard(mutex, &rango_daily.gate)
		halted = rango_daily.halted;
	/* Only a step refused by a controlled stop is no fault. */
	if (ret == -ECANCELED && rango_daily.cancelled &&
	    (halted || cs35l43_stop_requested())) {
		if (t->armed)
			cs35l43_cutoff_stopping(CS35L43_STOP_NS);
		ret = 0;
	}
	/* An EP1 check found the end of the data: a controlled stop as well. */
	if (ret == -ESTRPIPE && rango_daily.ended) {
		cs35l43_daily_halt(NULL);
		ret = 0;
	}
	if (t->armed)
		return cs35l43_daily_stop(amp, ret);
	ret = cs35l43_pair_off(amp, ret);
	if (!ret && !rango_daily.rx && rango_daily.played) {
		/*
		 * A cold L-only stop leaves different histories. Leave them
		 * untouched: pair_history refuses before either next PLAY.
		 */
		if (rango_daily.played == 3 || rango_daily.was_warm)
			ret = cs35l43_abort_finish();
		if (ret) {
			prot_error(rango_amps[0]->protection, ret);
			prot_error(rango_amps[1]->protection, ret);
		}
	}
	cs35l43_ep1_unbind();
	scoped_guard(mutex, &rango_daily.setup)
		rango_daily.active = false;
	rango_daily.rx = false;
	cs35l43_report_flush(amp, NULL, !ret);
	return ret;
}

/* Look at the reading again a little later; clock_work does it. */
static void cs35l43_clock_look(struct cs35l43_private *amp, u64 now)
{
	lockdep_assert_held(&rango_lock);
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
	struct cs35l43_private *l = rango_amps[0];
	u64 now = ktime_get_boottime_ns();

	lockdep_assert_held(&rango_lock);
	rango_daily.starting = false;
	rango_daily.rx = false;
	scoped_guard(mutex, &rango_daily.setup)
		rango_daily.active = false;
	l->clock_ready = false;
	if (ret == -ECANCELED && rango_daily.cancelled && cs35l43_stop_requested())
		return 0;
	if (ret != -EAGAIN)
		return ret;
	dev_info(l->dev, "EP1 reading not steady before the start, looking again\n");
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
	struct cs35l43_private *l = rango_amps[0], *r = rango_amps[1];
	int ret;

	lockdep_assert_held(&rango_lock);
	lockdep_assert_held(&rango_daily.gate);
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
	rango_daily.played = BIT(0);
	ret = cs35l43_stream_valid(U64_MAX) ?: cs35l43_ep1_check() ?: prot_send_play(r);
	if (!ret)
		rango_daily.played |= BIT(1);
	return ret;
}

static int cs35l43_cold_pair(bool *refused)
{
	struct cs35l43_private *l = rango_amps[0], *r = rango_amps[1];
	int ret;

	ret = prot_prepare_play(l) ?: prot_prepare_play(r) ?:
	      cs35l43_daily_levels(l, false) ?: cs35l43_daily_levels(r, false);
	if (ret)
		return ret;
	ret = cs35l43_daily_step(cs35l43_stop_before_arm() ?: cs35l43_play_cold(refused));
	if (ret)
		return ret;

	/* Both mailboxes must answer before writing either media delta. */
	usleep_range(2000, 2200);
	ret = prot_play_reply(l) ?: prot_play_reply(r);
	if (ret)
		return ret;
	ret = prot_apply_play(l);
	l->protection->trace.result = ret;
	if (ret)
		return ret;
	ret = prot_apply_play(r);
	r->protection->trace.result = ret;
	return ret;
}

/*
 * Both sides requested, both clock points reached, nothing playing. Never
 * hold the controls or DAPM locks for a stream of unbounded length: the
 * level puts refuse from here until the verified stop, and the guard
 * checks route and levels on every tick.
 */
static int cs35l43_daily_start(struct cs35l43_private *amp)
{
	struct cs35l43_private *l = rango_amps[0], *r = rango_amps[1];
	u64 since = ktime_get_boottime_ns();
	struct cs35l43_trial *t = cs35l43_trial_init(&rango_trials.start);
	u64 gen = atomic64_read(&rango_generation);
	int i, ret = 0;

	lockdep_assert_held(&rango_lock);
	scoped_guard(mutex, &rango_daily.setup) {
		if (rango_daily.active || rango_daily.puts || cs35l43_cutoff_latched())
			return cs35l43_pair_off(amp, -EBUSY);
		rango_daily.active = true;
	}
	rango_daily.gen = gen;
	rango_daily.ticks = 0;
	atomic_set(&rango_daily.missed, 0);
	rango_daily.starting = true;
	rango_daily.played = 0;
	rango_daily.cancelled = false;
	rango_daily.ended = false;
	for (i = 0; !ret && i < ARRAY_SIZE(rango_amps); i++)
		ret = cs35l43_daily_levels(rango_amps[i], false) ?:
		      cs35l43_tdm_check(rango_amps[i], i);
	ret = ret ?: cs35l43_pair_history();
	if (!ret && rango_daily.was_warm) {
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
		ret = cs35l43_daily_step(cs35l43_stop_before_arm());
	if (!ret)
		ret = cs35l43_daily_power(t, gen);
	cs35l43_report_save(t, since, ret);
	if (!ret) {
		dev_info(amp->dev, "daily stream on generation=%llu\n", gen);
		return 0;
	}
	return cs35l43_start_failed(amp, t, ret);
}

/*
 * The earpiece start, the speaker's without PLAY and on the left amp only
 * (stock: ASPRX1 bypasses the DSP1 widget, so no PLAY and no delta): the
 * deadline armed before PUP, PUP, GLOBAL, PLL lock and a CLOCK_OK edge,
 * then AMP left alone. The right amp stays off in every sample.
 */
static int cs35l43_receiver_power(struct cs35l43_trial *t, u64 gen)
{
	struct cs35l43_private *l = rango_amps[0], *r = rango_amps[1];
	u64 start, begin;
	int ret;

	ret = cs35l43_ep1_validate(true) ?: cs35l43_receiver_levels(l, false) ?:
	      cs35l43_right_off(r, 0);
	if (ret)
		return ret;
	start = ktime_get_boottime_ns();
	t->end = start + CS35L43_TRIAL_NS;
	ret = cs35l43_stream_valid(t->end) ?:
	      cs35l43_daily_step(gen != atomic64_read(&rango_generation) ? -ECANCELED :
				 cs35l43_play_permitted() ?: cs35l43_reset_guard(gen, t->end));
	if (ret)
		return ret;
	t->armed = true;
	scoped_guard(mutex, &rango_irq_lock)
		rango_watch_unlock = true;

	ret = cs35l43_pair_sample(t, "pre-pup") ?: cs35l43_daily_armed(t);
	if (ret)
		return ret;
	l->protection->pup_pending = true;
	ret = cs35l43_daily_step(cs35l43_patch(l, true, t->end)) ?:
	      cs35l43_pair_sample(t, "post-pup") ?: cs35l43_daily_armed(t);
	if (ret)
		return ret;
	l->amp_powered = true;
	ret = cs35l43_daily_step(cs35l43_daily_write(l, t->end, CS35L43_GLOBAL_ENABLES, 1)) ?:
	      cs35l43_pair_sample(t, "global");
	if (ret)
		return ret;
	while (!t->locked[0] || !t->clocked) {
		usleep_range(100, 150);
		ret = cs35l43_daily_step(0) ?: cs35l43_pair_sample(t, "global-check");
		if (ret)
			return ret;
	}
	ret = cs35l43_pair_sample(t, "confirm") ?: cs35l43_daily_armed(t);
	if (ret)
		return ret;

	/* The first full live sample begins with its route part. */
	begin = ktime_get_boottime_ns();
	ret = cs35l43_guard_route(l, CS35L43_INPUT_SRC_ASPRX1) ?: cs35l43_daily_armed(t);
	if (ret)
		return ret;
	t->attempt = ktime_get_boottime_ns();
	t->end = min(t->end, t->attempt + CS35L43_AMP_RIGHT_NS);
	ret = cs35l43_daily_armed(t) ?:
	      cs35l43_daily_step(cs35l43_daily_write(l, t->end, CS35L43_BLOCK_ENABLES, 0x3721)) ?:
	      cs35l43_trial_valid(t->end);
	if (ret)
		return ret;
	t->enabled[0] = true;
	ret = cs35l43_pair_sample(t, "amp");
	if (ret)
		return ret;

	/* Under the gate: LIVE from @begin, EP1 again, the first renewal and tick. */
	scoped_guard(mutex, &rango_daily.gate) {
		if (rango_daily.halted) {
			rango_daily.cancelled = true;
			return -ECANCELED;
		}
		ret = cs35l43_cutoff_live(gen, begin) ?: cs35l43_ep1_check() ?:
		      cs35l43_cutoff_renew(gen, begin, CS35L43_GUARD_SPAN_NS);
		if (ret)
			return ret;
		rango_daily.starting = false;
		atomic_set(&rango_daily.live, 1);
		hrtimer_start(&rango_daily.timer, ns_to_ktime(begin + CS35L43_GUARD_TICK_NS),
			      HRTIMER_MODE_ABS);
	}
	return 0;
}

/* Every left sample of an earpiece start: lock, DSP EN, state, CLOCK_OK. */
/*
 * One line per sample: its read result, its times from the first sample's
 * begin and only the values whose read succeeded (@valid: STS2 1, DSP EN 2,
 * window 4); a value not read stays out of every edge.
 */
/*
 * The left amp requested in earpiece mode, its clock point reached, the
 * right amp unrequested, nothing playing. As cs35l43_daily_start(): the
 * puts refuse until the verified stop, the guard checks every tick.
 */
static int cs35l43_receiver_start(struct cs35l43_private *amp)
{
	struct cs35l43_private *l = rango_amps[0];
	u64 since = ktime_get_boottime_ns();
	struct cs35l43_trial *t = cs35l43_trial_init(&rango_trials.start);
	u64 gen = atomic64_read(&rango_generation);
	int ret;

	lockdep_assert_held(&rango_lock);
	scoped_guard(mutex, &rango_daily.setup) {
		if (rango_daily.active || rango_daily.puts || cs35l43_cutoff_latched())
			return cs35l43_pair_off(amp, -EBUSY);
		rango_daily.active = true;
	}
	rango_daily.rx = true;
	rango_daily.gen = gen;
	rango_daily.ticks = 0;
	atomic_set(&rango_daily.missed, 0);
	rango_daily.starting = true;
	rango_daily.cancelled = false;
	rango_daily.ended = false;
	ret = cs35l43_receiver_levels(l, false) ?: cs35l43_tdm_check(l, 0) ?:
	      cs35l43_stream_valid(U64_MAX);
	if (!ret) {
		ret = cs35l43_ep1_steady(l, true);
		if (ret)
			return cs35l43_start_refused(ret);
		ret = cs35l43_receiver_power(t, gen);
	}
	cs35l43_report_save(t, since, ret);
	if (!ret) {
		dev_info(amp->dev, "earpiece stream on generation=%llu\n", gen);
		return 0;
	}
	return cs35l43_start_failed(amp, t, ret);
}

/*
 * Once everything a start needs is there, it is left to the start work:
 * the last condition may come from a clock point or from a DAPM event, in
 * any thread. Nobody waits for the work under rango_lock, which it takes.
 *
 * Nothing is queued after a halt, which a new stream alone clears, and a
 * stop runs behind whatever was queued before it: no start is left then.
 * Queued twice the work finds the stream active.
 */
static int cs35l43_start_queue(void)
{
	lockdep_assert_held(&rango_lock);
	guard(mutex)(&rango_daily.gate);
	if (rango_daily.halted)
		return 0;
	rango_daily.start_gen = atomic64_read(&rango_generation);
	kthread_queue_work(rango_daily.starter, &rango_daily.start);
	return 0;
}

/*
 * Earpiece mode, keyed on the left amp: the right amp's own clock point
 * and events never start or stop anything, but a right request stops the
 * left stream and is refused.
 */
static int cs35l43_receiver_sync(struct cs35l43_private *amp, bool start)
{
	struct cs35l43_private *l = rango_amps[0], *r = rango_amps[1];
	int i;

	if (!l || !r)
		return cs35l43_pair_stop(amp, -ENODEV);
	if (r->amp_requested) {
		if (!rango_daily.r_refused)
			dev_err(r->dev, "earpiece mode: right amplifier request refused\n");
		rango_daily.r_refused = true;
		return cs35l43_pair_stop(amp, 0) ?: -EPERM;
	}
	if (!l->amp_requested || !l->clock_ready)
		return cs35l43_pair_stop(amp, 0);
	if (rango_daily.active)
		return 0;
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_private *a = rango_amps[i];

		if (!a->component || prot_preloaded(a->protection))
			return cs35l43_pair_stop(amp, -ENODEV);
		if (a->amp_powered || a->protection->playing || prot_power(a))
			return cs35l43_pair_stop(amp, -EIO);
	}
	return start ? cs35l43_receiver_start(amp) : cs35l43_start_queue();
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

	lockdep_assert_held(&rango_lock);
	if (rango_daily.receiver)
		return cs35l43_receiver_sync(amp, start);
	if (!amp->amp_requested || !amp->clock_ready)
		return cs35l43_pair_stop(amp, 0);
	/* A daily stream is checked by its guard alone, without the 5 s bound. */
	if (rango_daily.active)
		return 0;

	/* Both delayed clock workers and both DAPM requests must agree. */
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		a = rango_amps[i];
		if (!a || !a->component || prot_preloaded(a->protection))
			return cs35l43_pair_stop(amp, -ENODEV);
		if (!a->amp_requested || !a->clock_ready)
			return 0;
	}
	if (rango_amps[0]->protection->playing != rango_amps[1]->protection->playing)
		return cs35l43_pair_stop(amp, -EIO);

	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		a = rango_amps[i];
		if (a->amp_powered != a->protection->playing || prot_power(a) || prot_route(a))
			return cs35l43_pair_stop(amp, -EIO);
	}
	if (amp->protection->playing)
		return cs35l43_pair_stop(amp, -EALREADY);
	return start ? cs35l43_daily_start(amp) : cs35l43_start_queue();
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

	guard(mutex)(&rango_lock);
	amp = rango_amps[0];
	if (prot_sleeping() || !amp || !amp->amp_requested || !amp->clock_ready ||
	    rango_daily.start_gen != atomic64_read(&rango_generation))
		return;
	scoped_guard(mutex, &rango_daily.gate)
		if (rango_daily.halted)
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
	cs35l43_daily_halt(&stop);
	kthread_flush_work(&stop.work);
	return stop.ret;
}

static struct cs35l43_stop *cs35l43_stop_enter(struct kthread_work *work)
{
	struct cs35l43_stop *stop = container_of(work, struct cs35l43_stop, work);
	struct cs35l43_mark entry = cs35l43_mark_now();

	scoped_guard(mutex, &rango_daily.gate) {
		if (!rango_daily.halt_entry.at) {
			rango_daily.halt_queued = stop->queued;
			rango_daily.halt_entry = entry;
		}
	}
	cs35l43_daily_drain();
	return stop;
}

/* The stop of a stream that ended before its card stopped it. */
static void cs35l43_end_work(struct kthread_work *work)
{
	struct cs35l43_stop *stop = cs35l43_stop_enter(work);

	guard(mutex)(&rango_lock);
	if (rango_daily.active && rango_amps[0])
		stop->ret = cs35l43_pair_stop(rango_amps[0], 0);
}

/*
 * Once per stream, from the card's reader or the guard work; never waits. The
 * card's own stop waits for both and for whatever is queued on the thread, so
 * a new stream only comes behind this stop.
 */
static void cs35l43_ep1_end(void)
{
	scoped_guard(raw_spinlock_irqsave, &rango_ep1.lock) {
		if (rango_ep1.end_sent)
			return;
		rango_ep1.end_sent = true;
	}
	cs35l43_daily_halt(&rango_end);
}

static int cs35l43_request(struct cs35l43_private *amp, int event)
{
	guard(mutex)(&rango_lock);
	if (prot_sleeping())
		return -EBUSY;
	amp->amp_requested = event == SND_SOC_DAPM_POST_PMU;
	if (!cs35l43_left(amp) && rango_daily.receiver && rango_daily.active) {
		/* Latch first, as cs35l43_daily_fault() logs after the cutoff. */
		cs35l43_daily_fault(-EPERM);
		dev_err(amp->dev, "earpiece mode: right amplifier event %d over the stream\n",
			event);
		return -EPERM;
	}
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

	/*
	 * In earpiece mode the right amp never halts the left stream: any event
	 * of it over that stream is a fault. The mode cannot change while a
	 * stream is active.
	 */
	if (event == SND_SOC_DAPM_POST_PMU ||
	    (!cs35l43_left(cs35l43) && READ_ONCE(rango_daily.receiver)))
		return cs35l43_request(cs35l43, event);
	return cs35l43_stop_run(cs35l43, cs35l43_request_stop_work);
}

/* This amp still holds its slot of the pair (rango_lock). */
static bool cs35l43_member(struct cs35l43_private *amp)
{
	unsigned int side = spi_get_chipselect(amp->protection->spi, 0);

	lockdep_assert_held(&rango_lock);
	return side < ARRAY_SIZE(rango_amps) && rango_amps[side] == amp;
}

/*
 * The clock point is reached once the AoC reads EP1 steadily. It is looked at
 * from a timer, not waited for in a thread: a stop runs on the start thread
 * and must not queue up behind a wait, and it cancels the timer at once. The
 * timer only queues the work, which takes rango_lock.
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

	guard(mutex)(&rango_lock);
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
	scoped_guard(mutex, &rango_daily.gate)
		halted = rango_daily.halted;
	if (halted) {
		cs35l43->clock_pending = false;
		return;
	}
	now = ktime_get_boottime_ns();
	if (cs35l43->protection->epoch != atomic64_read(&rango_generation)) {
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
	 * A daily stream stops below. Without one nothing is armed; firing then
	 * only covers a cutoff armed against that.
	 */
	if (!READ_ONCE(rango_daily.active))
		cs35l43_cutoff_fire("clock stop");
	/*
	 * The generation only now, as a guard sample checks it, and under the
	 * lock: the other side's clock work sees it together with the halt.
	 * Invalidate first: no clock point until both cancels returned.
	 */
	scoped_guard(mutex, &rango_lock) {
		atomic64_inc(&rango_generation);
		amp->clock_stopping = true;
		amp->clock_pending = false;
	}
	/* The timer first: a late expiry cannot queue the work again. */
	hrtimer_cancel(&amp->clock_timer);
	cancel_work_sync(&amp->clock_work);

	guard(mutex)(&rango_lock);
	amp->clock_stopping = false;
	amp->protection->tdm_running = false;
	if (prot_sleeping())
		return;
	amp->clock_ready = false;
	stop->ret = cs35l43_pair_stop(amp, 0);
}

/* The FE serializes clock edges. Never wait for work holding rango_lock. */
int cs35l43_set_tdm_clock(struct snd_soc_component *component, bool running)
{
	struct cs35l43_private *cs35l43 = snd_soc_component_get_drvdata(component);

	if (!running)
		return cs35l43_stop_run(cs35l43, cs35l43_clock_stop_work);

	guard(mutex)(&rango_lock);
	if (prot_sleeping())
		return -EBUSY;
	if (!cs35l43->protection->initialized || cs35l43->protection->error ||
	    !cs35l43->component || cs35l43->amp_powered || cs35l43->clock_ready)
		return cs35l43_pair_off(cs35l43, -EBUSY);
	/* Only a member of a complete pair, with no clock point outstanding. */
	if (!cs35l43_member(cs35l43) || !rango_amps[0] || !rango_amps[1] ||
	    cs35l43->clock_stopping || cs35l43->clock_pending ||
	    hrtimer_active(&cs35l43->clock_timer) || work_pending(&cs35l43->clock_work))
		return cs35l43_pair_off(cs35l43, -EBUSY);

	if (cs35l43->protection->playing || cs35l43_cutoff_latched())
		return cs35l43_pair_off(cs35l43, -EBUSY);
	/* A new stream: the attempts of the previous one do not carry over. */
	cs35l43->protection->play_attempted = false;
	cs35l43->protection->pause_attempted = false;
	/* A new stream: its own stop. */
	if (!rango_amps[0]->clock_pending && !rango_amps[1]->clock_pending &&
	    !rango_daily.active) {
		scoped_guard(mutex, &rango_daily.gate)
			WRITE_ONCE(rango_daily.halted, false);
	}
	cs35l43->protection->epoch = atomic64_read(&rango_generation);
	scoped_guard(raw_spinlock_irqsave, &rango_ep1.lock) {
		cs35l43->clock_epoch = rango_ep1.epoch;
		cs35l43->clock_edge = ktime_get_boottime_ns();
		rango_ep1.edge = cs35l43->clock_edge;
		rango_ep1.clocks |= cs35l43_left(cs35l43) ? BIT(0) : BIT(1);
	}
	cs35l43->clock_last = cs35l43->clock_edge + CS35L43_CLOCK_LAST_NS;
	cs35l43->clock_again = false;
	cs35l43->clock_steady = 0;
	/* Cover the interval before clock_work acquires rango_lock. */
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
	SND_SOC_DAPM_SUPPLY("Hibernate",  SND_SOC_NOPM, 0, 0,
			    cs35l43_hibernate_dapm, SND_SOC_DAPM_PRE_PMU),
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
	{"SPK", NULL, "Hibernate"},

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
	{"AMP Capture", NULL, "ASPTX1"},
	{"AMP Capture", NULL, "ASPTX2"},
	{"AMP Capture", NULL, "ASPTX3"},
	{"AMP Capture", NULL, "ASPTX4"},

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


/* Called with rango_irq_lock only. Record faults before waiting for
 * rango_lock, before any W1C and before logging or further bus reads.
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
		if (i == 1 && rango_watch_unlock &&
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

static irqreturn_t cs35l43_irq(int irq, void *data)
{
	struct cs35l43_private *cs35l43 = data;
	unsigned int status[3], masks[3];
	int ret = IRQ_NONE, err;
	bool inhibit;

	/* The other codec can still assert the shared line. */
	if (READ_ONCE(cs35l43->protection->sleep_prepared))
		return IRQ_NONE;

	pm_runtime_get_sync(cs35l43->dev);

	scoped_guard(mutex, &rango_irq_lock) {
		err = cs35l43_irq_sample(cs35l43, status, masks);
		inhibit = atomic_read(&rango_irq_error);
	}
	if (inhibit)
		cs35l43_inhibit(cs35l43);
	if (err)
		goto done;
	if (status[2] & 0x400c1)
		dev_err_ratelimited(cs35l43->dev, "protection fault EINT3=%#x\n",
				    status[2] & 0x400c1);

	/* Check to see if unmasked bits are active */
	if (!(status[0] & ~masks[0]) &&
		!(status[1] & ~masks[1]) &&
		!(status[2] & ~masks[2])) {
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
		dev_info(cs35l43->dev, "Wakeup INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_1,
				CS35L43_WKSRC_STATUS_ANY_EINT1_MASK);
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_1,
				CS35L43_WKSRC_STATUS6_EINT1_MASK);
	}


	if (status[0] & ~masks[0] & CS35L43_DSP_VIRTUAL2_MBOX_WR_EINT1_MASK) {
		dev_info(cs35l43->dev, "Received Mailbox INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_1,
				CS35L43_DSP_VIRTUAL2_MBOX_WR_EINT1_MASK);
		queue_work(cs35l43->mbox_wq, &cs35l43->mbox_work);
	}

	if (status[1] & CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK) {
		dev_info(cs35l43->dev, "PLL Unlock INT\n");
		regmap_write(cs35l43->regmap, CS35L43_IRQ1_EINT_2,
				CS35L43_PLL_UNLOCK_FLAG_RISE_EINT1_MASK);
	}

	if (status[1] & CS35L43_PLL_LOCK_EINT1_MASK) {
		dev_info(cs35l43->dev, "PLL Lock INT\n");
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
	pm_runtime_mark_last_busy(cs35l43->dev);
	pm_runtime_put_autosuspend(cs35l43->dev);

	return ret;
}

static int cs35l43_set_dai_fmt(struct snd_soc_dai *codec_dai, unsigned int fmt)
{
	struct cs35l43_private *cs35l43 =
			snd_soc_component_get_drvdata(codec_dai->component);

	guard(mutex)(&rango_lock);
	dev_dbg(cs35l43->dev, "%s\n", __func__);

	switch (fmt & SND_SOC_DAIFMT_MASTER_MASK) {
	case SND_SOC_DAIFMT_CBC_CFC:
		break;
	default:
		dev_warn(cs35l43->dev,
			"%s: Master mode unsupported\n", __func__);
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_DSP_A:
		cs35l43->asp_fmt = 0;
		break;
	case SND_SOC_DAIFMT_I2S:
		cs35l43->asp_fmt = 2;
		break;
	default:
		dev_warn(cs35l43->dev,
			"%s: Invalid or unsupported DAI format\n", __func__);
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_IF:
		cs35l43->lrclk_fmt = 1;
		cs35l43->sclk_fmt = 0;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		cs35l43->lrclk_fmt = 0;
		cs35l43->sclk_fmt = 1;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		cs35l43->lrclk_fmt = 1;
		cs35l43->sclk_fmt = 1;
		break;
	case SND_SOC_DAIFMT_NB_NF:
		cs35l43->lrclk_fmt = 0;
		cs35l43->sclk_fmt = 0;
		break;
	default:
		dev_warn(cs35l43->dev,
			"%s: Invalid DAI clock INV\n", __func__);
		return -EINVAL;
	}

	return cs35l43_tdm_update(cs35l43, "fmt", CS35L43_ASP_CONTROL2,
				  CS35L43_ASP_FMT_MASK | CS35L43_ASP_BCLK_INV_MASK |
				  CS35L43_ASP_FSYNC_INV_MASK,
				  (cs35l43->asp_fmt << CS35L43_ASP_FMT_SHIFT) |
				  (cs35l43->lrclk_fmt << CS35L43_ASP_FSYNC_INV_SHIFT) |
				  (cs35l43->sclk_fmt << CS35L43_ASP_BCLK_INV_SHIFT));
}

struct cs35l43_global_fs_config {
	int rate;
	int fs_cfg;
};

static const struct cs35l43_global_fs_config cs35l43_fs_rates[] = {
	{ 12000,	0x01 },
	{ 24000,	0x02 },
	{ 48000,	0x03 },
	{ 96000,	0x04 },
	{ 192000,	0x05 },
	{ 11025,	0x09 },
	{ 22050,	0x0A },
	{ 44100,	0x0B },
	{ 88200,	0x0C },
	{ 176400,	0x0D },
	{ 8000,		0x11 },
	{ 16000,	0x12 },
	{ 32000,	0x13 },
};

static int cs35l43_pcm_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct cs35l43_private *cs35l43 = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);
	u8 asp_width, asp_wl, fs = 0x03;
	int i, ret;

	/* Ultrasonic modes use a 48 kHz base rate. */
	if (cs35l43->ultrasonic_mode == CS35L43_ULTRASONIC_MODE_DISABLED) {
		for (i = 0; i < ARRAY_SIZE(cs35l43_fs_rates); i++)
			if (rate == cs35l43_fs_rates[i].rate)
				break;
		if (i == ARRAY_SIZE(cs35l43_fs_rates)) {
			dev_err(cs35l43->dev, "%s: Unsupported rate\n", __func__);
			return -EINVAL;
		}
		fs = cs35l43_fs_rates[i].fs_cfg;
	}

	guard(mutex)(&rango_lock);
	ret = cs35l43_tdm_update(cs35l43, "hw_params", CS35L43_GLOBAL_SAMPLE_RATE,
				 CS35L43_GLOBAL_FS_MASK, fs);
	if (ret)
		return ret;

	asp_wl = params_width(params);
	asp_width = cs35l43->slot_width ?
			    cs35l43->slot_width : params_physical_width(params);
	dev_dbg(cs35l43->dev, "%s\n wl=%d, width=%d, rate=%d", __func__,
				asp_wl, asp_width, rate);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = cs35l43_tdm_update(cs35l43, "hw_params", CS35L43_ASP_CONTROL2,
					 CS35L43_ASP_RX_WIDTH_MASK,
					 asp_width << CS35L43_ASP_RX_WIDTH_SHIFT);
		if (ret)
			return ret;

		return cs35l43_tdm_update(cs35l43, "hw_params", CS35L43_ASP_DATA_CONTROL5,
					  CS35L43_ASP_RX_WL_MASK, asp_wl);
	}

	ret = cs35l43_tdm_update(cs35l43, "hw_params", CS35L43_ASP_CONTROL2,
				 CS35L43_ASP_TX_WIDTH_MASK,
				 asp_width << CS35L43_ASP_TX_WIDTH_SHIFT);
	if (ret)
		return ret;

	return cs35l43_tdm_update(cs35l43, "hw_params", CS35L43_ASP_DATA_CONTROL1,
				  CS35L43_ASP_TX_WL_MASK, asp_wl);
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

static const unsigned int cs35l43_src_rates[] = {
	8000, 12000, 11025, 16000, 22050, 24000, 32000,
	44100, 48000, 88200, 96000, 176400, 192000
};

static const struct snd_pcm_hw_constraint_list cs35l43_constraints = {
	.count = ARRAY_SIZE(cs35l43_src_rates),
	.list = cs35l43_src_rates,
};

static int cs35l43_pcm_startup(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct cs35l43_private *cs35l43 =
				snd_soc_component_get_drvdata(dai->component);
	int ret = 0;

	dev_dbg(cs35l43->dev, "%s\n", __func__);

	if (substream->runtime)
		return snd_pcm_hw_constraint_list(substream->runtime, 0,
				SNDRV_PCM_HW_PARAM_RATE, &cs35l43_constraints);
	return ret;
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

	/* Rango only uses the external BCLK input. */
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

	guard(mutex)(&rango_lock);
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

static int cs35l43_dai_set_sysclk(struct snd_soc_dai *dai,
					int clk_id, unsigned int freq, int dir)
{
	struct cs35l43_private *cs35l43 =
				snd_soc_component_get_drvdata(dai->component);

	dev_dbg(cs35l43->dev, "%s\n", __func__);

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

static int cs35l43_irq_gpio_config(struct cs35l43_private *cs35l43)
{
	int irq_pol = IRQF_TRIGGER_NONE;

	if (cs35l43->pdata.gpio1_out_enable)
		regmap_update_bits(cs35l43->regmap,
					CS35L43_GPIO1_CTRL1,
					CS35L43_GP1_DIR_MASK,
					0);
	if (cs35l43->pdata.gpio1_src_sel)
		regmap_update_bits(cs35l43->regmap,
					CS35L43_GPIO_PAD_CONTROL,
					CS35L43_GP1_CTRL_MASK,
					cs35l43->pdata.gpio1_src_sel <<
					CS35L43_GP1_CTRL_SHIFT);

	if (cs35l43->pdata.gpio2_out_enable)
			regmap_update_bits(cs35l43->regmap,
						CS35L43_GPIO2_CTRL1,
						CS35L43_GP2_DIR_MASK,
						0);
	if (cs35l43->pdata.gpio2_src_sel)
		regmap_update_bits(cs35l43->regmap,
					CS35L43_GPIO_PAD_CONTROL,
					CS35L43_GP2_CTRL_MASK,
					cs35l43->pdata.gpio2_src_sel <<
					CS35L43_GP2_CTRL_SHIFT);

	if (cs35l43->pdata.gpio2_src_sel ==
		  (CS35L43_GP2_CTRL_OPEN_DRAIN_ACTV_LO | CS35L43_VALID_PDATA) ||
		  cs35l43->pdata.gpio2_src_sel ==
		  (CS35L43_GP2_CTRL_PUSH_PULL_ACTV_LO | CS35L43_VALID_PDATA))
		irq_pol = IRQF_TRIGGER_LOW;
	else if (cs35l43->pdata.gpio2_src_sel ==
		     (CS35L43_GP2_CTRL_PUSH_PULL_ACTV_HI | CS35L43_VALID_PDATA))
		irq_pol = IRQF_TRIGGER_HIGH;

	return irq_pol;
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

	lockdep_assert_held(&rango_lock);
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
		ret = prot_expect(amp->regmap, fields[i].reg, mask, value << __ffs(mask));
		if (ret)
			return ret;
	}

	return 0;
}

static int cs35l43_handle_of_data(struct device *dev,
				  struct cs35l43_platform_data *pdata,
				  struct cs35l43_private *cs35l43)
{
	struct device_node *np = dev->of_node;
	int ret, val;

	if (!np)
		return 0;

	pdata->dsp_ng_enable = of_property_read_bool(np,
					"cirrus,dsp-noise-gate-enable");
	if (of_property_read_u32(np,
				"cirrus,dsp-noise-gate-threshold", &val) >= 0)
		pdata->dsp_ng_pcm_thld = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,dsp-noise-gate-delay", &val) >= 0)
		pdata->dsp_ng_delay = val | CS35L43_VALID_PDATA;

	if (of_property_read_u32(np, "cirrus,hw-noise-gate-select", &val) >= 0)
		pdata->hw_ng_sel = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np,
				"cirrus,hw-noise-gate-threshold", &val) >= 0)
		pdata->hw_ng_thld = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,hw-noise-gate-delay", &val) >= 0)
		pdata->hw_ng_delay = val | CS35L43_VALID_PDATA;

	if (of_property_read_u32(np, "cirrus,gpio1-src-sel", &val) >= 0)
		pdata->gpio1_src_sel = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,gpio2-src-sel", &val) >= 0)
		pdata->gpio2_src_sel = val | CS35L43_VALID_PDATA;
	pdata->gpio1_out_enable = of_property_read_bool(np,
					"cirrus,gpio1-output-enable");
	pdata->gpio2_out_enable = of_property_read_bool(np,
					"cirrus,gpio2-output-enable");

	pdata->vpbr_enable = of_property_read_bool(np,
					"cirrus,vpbr-enable");
	if (of_property_read_u32(np, "cirrus,vpbr-rel-rate", &val) >= 0)
		pdata->vpbr_rel_rate = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,vpbr-wait", &val) >= 0)
		pdata->vpbr_wait = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,vpbr-atk-rate", &val) >= 0)
		pdata->vpbr_atk_rate = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,vpbr-atk-vol", &val) >= 0)
		pdata->vpbr_atk_vol = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,vpbr-max-att", &val) >= 0)
		pdata->vpbr_max_att = val | CS35L43_VALID_PDATA;
	if (of_property_read_u32(np, "cirrus,vpbr-thld", &val) >= 0)
		pdata->vpbr_thld = val | CS35L43_VALID_PDATA;

	if (of_property_read_u32(np, "cirrus,asp-sdout-hiz", &val) >= 0)
		pdata->asp_sdout_hiz = val | CS35L43_VALID_PDATA;

	if (of_property_read_u32(np, "cirrus,bst-ipk-ma", &val) >= 0) {
		if ((val < 1600) || (val > 4500)) {
			dev_err(dev, "Invalid boost inductor peak current: %d mA\n",
					val);
			return -EINVAL;
		}
		pdata->bst_ipk = ((val - 1600) / 50) + 0x10;
	}

	pdata->classh_disable = of_property_read_bool(np,
						"cirrus,classh-disable");
	ret = of_property_read_u32(np, "cirrus,boost-ctl-millivolt", &val);
	if (ret >= 0) {
		if (val < 2550 || val > 11000) {
			dev_err(dev,
				"Invalid Boost Voltage %u mV\n", val);
			return -EINVAL;
		}
		pdata->bst_vctrl = ((val - 2550) / 100) + 1;
	}

	ret = of_property_read_string(np, "cirrus,dsp-part-name",
						&pdata->dsp_part_name);
	if (ret < 0)
		pdata->dsp_part_name = "cs35l43";

	cs35l43->low_pwr_mode = of_property_read_bool(np, "cirrus,low-pwr-mode-standby");

	return 0;
}


/* Component removal alone must not undo a failed limit check. */
static int cs35l43_bind_limits(struct cs35l43_private *amp)
{
	int ret;

	guard(mutex)(&rango_lock);
	if (prot_sleeping())
		return -EBUSY;
	if (!amp->protection->ready)
		return cs35l43_pair_off(amp, 0) ?: -ESHUTDOWN;
	ret = prot_preloaded(amp->protection) ?:
	      cs35l43_set_pdata(amp) ?:
	      prot_peak_check(amp) ?:
	      cs35l43_apply_cap(amp);

	return ret ? cs35l43_pair_off(amp, ret) : 0;
}

static int cs35l43_earpiece_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	guard(mutex)(&rango_daily.setup);
	ucontrol->value.integer.value[0] = rango_daily.receiver;
	return 0;
}

/*
 * The mode changes only with both sides present, preloaded, unrequested
 * and verified off. Leaving it needs the left amp back on the DSP: the
 * put writes nothing but the mode.
 */
static int cs35l43_mode_idle(bool leave)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_private *a = rango_amps[i];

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
	if (!leave)
		return 0;
	return prot_expect(rango_amps[0]->regmap, CS35L43_DACPCM1_INPUT,
			   CS35L43_INPUT_MASK, CS35L43_INPUT_DSP_TX5) ? -EBUSY : 0;
}

/*
 * Earpiece mode: the left amp alone, PCM from ASPRX1 (cs35l43_receiver_start).
 * Exclusive: no stream, no start and no other put while the mode changes,
 * and no put begins until it has. A cutoff latch stays in either mode.
 */
static int cs35l43_earpiece_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct cs35l43_private *amp = snd_soc_component_get_drvdata(component);
	long on = ucontrol->value.integer.value[0];
	int ret;

	if (on < 0 || on > 1)
		return -EINVAL;
	/*
	 * The earpiece start is not proven on the hardware: its first one
	 * failed the digital check, and that error sticks to both amps until
	 * the next boot. Refuse the mode here, before any state, DSP or amp
	 * access. Without it ASPRX1 stays refused as the source.
	 */
	if (on)
		return -EOPNOTSUPP;
	guard(mutex)(&rango_lock);
	if (prot_sleeping())
		return -EBUSY;
	if (!cs35l43_member(amp) || amp != rango_amps[0])
		return -EINVAL;
	scoped_guard(mutex, &rango_daily.setup) {
		if (rango_daily.active || rango_daily.puts || rango_daily.mode_busy)
			return -EBUSY;
		if (rango_daily.receiver == on)
			return 0;
		rango_daily.mode_busy = true;
	}
	ret = cs35l43_mode_idle(!on);
	scoped_guard(mutex, &rango_daily.setup) {
		if (!ret) {
			rango_daily.receiver = on;
			rango_daily.r_refused = false;
		}
		rango_daily.mode_busy = false;
	}
	return ret ?: 1;
}

/* Only on the left amp's component: the earpiece is that amp. */
static const struct snd_kcontrol_new cs35l43_earpiece_controls[] = {
	SOC_SINGLE_BOOL_EXT("Earpiece Switch", 0, cs35l43_earpiece_get, cs35l43_earpiece_put),
};

static void cs35l43_debugfs_init(struct snd_soc_component *component);

static int cs35l43_component_probe(struct snd_soc_component *component)
{
	int ret = 0;
	struct cs35l43_private *cs35l43 =
		snd_soc_component_get_drvdata(component);

	ret = cs35l43_bind_limits(cs35l43);
	if (ret)
		return ret;

	if (cs35l43_left(cs35l43)) {
		ret = snd_soc_add_component_controls(component, cs35l43_earpiece_controls,
						     ARRAY_SIZE(cs35l43_earpiece_controls));
		if (ret)
			return ret;
	}

	guard(mutex)(&cs35l43->err_lock);
	ret = wm_adsp2_component_probe(&cs35l43->dsp, component);
	if (ret)
		return ret;
	cs35l43_debugfs_init(component);

	guard(mutex)(&rango_lock);
	cs35l43->component = component;
	return 0;
}

static void cs35l43_component_remove(struct snd_soc_component *component)
{
	struct cs35l43_private *cs35l43 = snd_soc_component_get_drvdata(component);

	/* Fault recovery uses the component to dispatch DAPM events. */
	guard(mutex)(&cs35l43->err_lock);
	scoped_guard(mutex, &rango_lock) {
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
		dev_info(cs35l43->dev, "ccm phase=rom live=0x%08x rc=0\n", live);
	cs_dsp_stop(&dsp->cs_dsp);
	if (ret) {
		wm_adsp2_remove(dsp);
		return ret;
	}
	ret = prot_ccm_pair(cs35l43, "stopped", &cached, &live);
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

static int cs35l43_dai_set_tdm_slot(struct snd_soc_dai *dai,
				    unsigned int tx_mask, unsigned int rx_mask,
				    int slots, int slot_width)
{
	struct cs35l43_private *cs35l43 =
			snd_soc_component_get_drvdata(dai->component);

	cs35l43->slot_width = slot_width;

	return 0;
}

static int cs35l43_compr_open(struct snd_soc_component *component,
			       struct snd_compr_stream *stream)
{
	struct snd_soc_pcm_runtime *rtd = stream->private_data;
	struct cs35l43_private *cs35l43 =
			snd_soc_component_get_drvdata(component);
	struct snd_soc_dai *codec_dai = NULL;
	int i;

	for_each_rtd_dais(rtd, i, codec_dai) {
		if (!strcmp(codec_dai->name, "cs35l43-dsp-textlog"))
			return wm_adsp_compr_open(&cs35l43->dsp, stream);
	}

	dev_err(cs35l43->dev, "No DSP log DAI found\n");

	return -EINVAL;
}

static const struct snd_soc_dai_ops cs35l43_ops = {
	.startup = cs35l43_pcm_startup,
	.set_fmt = cs35l43_set_dai_fmt,
	.hw_params = cs35l43_pcm_hw_params,
	.set_sysclk = cs35l43_dai_set_sysclk,
	.set_tdm_slot = cs35l43_dai_set_tdm_slot,
};

static const struct snd_soc_dai_ops cs35l43_compress_ops = {
	.compress_new = &snd_soc_new_compress,
};

static struct snd_soc_dai_driver cs35l43_dai[] = {
	{
		.name = "cs35l43-pcm",
		.id = 0,
		.playback = {
			.stream_name = "AMP Playback",
			.channels_min = 1,
			.channels_max = 2,
			.rates = SNDRV_PCM_RATE_KNOT,
			.formats = CS35L43_RX_FORMATS,
		},
		.capture = {
			.stream_name = "AMP Capture",
			.channels_min = 1,
			.channels_max = 8,
			.rates = SNDRV_PCM_RATE_KNOT,
			.formats = CS35L43_TX_FORMATS,
		},
		.ops = &cs35l43_ops,
		.symmetric_rate = 1,
	},
	{
		.name = "cs35l43-cpu-textlog",
		.capture = {
			.stream_name = "Audio Log CPU",
			.channels_min = 1,
			.channels_max = 1,
			.rates = SNDRV_PCM_RATE_KNOT,
			.formats = CS35L43_RX_FORMATS,
		},
		.ops = &cs35l43_compress_ops,
	},
	{
		.name = "cs35l43-dsp-textlog",
		.capture = {
			.stream_name = "Audio Log DSP",
			.channels_min = 1,
			.channels_max = 1,
			.rates = SNDRV_PCM_RATE_KNOT,
			.formats = CS35L43_RX_FORMATS,
		},
	}
};

static const struct snd_compress_ops cs35l43_compr_ops = {
	.open = &cs35l43_compr_open,
	.free = &wm_adsp_compr_free,
	.set_params = &wm_adsp_compr_set_params,
	.get_caps = &wm_adsp_compr_get_caps,
	.trigger = &wm_adsp_compr_trigger,
	.pointer = &wm_adsp_compr_pointer,
	.copy = &wm_adsp_compr_copy,
};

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

	.compress_ops = &cs35l43_compr_ops,
};

static struct reg_sequence cs35l43_errata_patch[] = {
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

	guard(mutex)(&rango_lock);
	if (prot_sleeping())
		return -EBUSY;
	if (side >= ARRAY_SIZE(rango_amps) || rango_amps[side])
		return -EBUSY;
	peer = rango_amps[side ^ 1];
	if (peer && peer->protection->spi->controller != spi->controller)
		return -ENODEV;
	rango_amps[side] = amp;
	return 0;
}

static void cs35l43_pair_leave(struct cs35l43_private *amp)
{
	unsigned int side = spi_get_chipselect(amp->protection->spi, 0);

	/* Never wait for rango_lock with the cutoff armed. */
	if (READ_ONCE(rango_daily.active))
		cs35l43_cutoff_trip("remove");
	else
		cs35l43_cutoff_fire("remove");
	cs35l43_daily_halt(NULL);
	cs35l43_daily_drain();
	atomic64_inc(&rango_generation);
	guard(mutex)(&rango_lock);
	if (rango_amps[side] == amp) {
		amp->clock_pending = false;
		amp->protection->tdm_running = false;
		amp->clock_ready = false;
		cs35l43_pair_stop(amp, 0);
		rango_amps[side] = NULL;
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
	kthread_cancel_work_sync(&rango_daily.start);
}

static void cs35l43_release_dsp(struct cs35l43_private *cs35l43)
{
	if (cs35l43->low_pwr_mode == CS35L43_LOW_PWR_MODE_HIBERNATE) {
		pm_runtime_disable(cs35l43->dev);
		pm_runtime_put_noidle(cs35l43->dev);
	}

	/* A recovery already running at IRQ teardown can unmask the mailbox. */
	cs35l43_mask_irqs(cs35l43);
	prot_exit(cs35l43);
	cancel_work_sync(&cs35l43->dsp.boot_work);
	wm_adsp2_remove(&cs35l43->dsp);
}

/* Keep all sources masked until preload is verified and the IRQ can be handled. */
static int cs35l43_cold_setup(struct regmap *map)
{
	int i, ret;

	for (i = 0; i < 3; i++) {
		ret = prot_set_mask(map, CS35L43_IRQ1_MASK_1 + i * 4, U32_MAX);
		if (ret)
			return ret;
	}

	return regmap_update_bits(map, CS35L43_GPIO_PAD_CONTROL,
				  CS35L43_GP2_CTRL_MASK,
				  CS35L43_GP2_CTRL_OPEN_DRAIN_ACTV_LO << CS35L43_GP2_CTRL_SHIFT) ?:
	       regmap_update_bits(map, CS35L43_ALIVE_DCIN_WD, 1, 1) ?:
	       regmap_update_bits(map, CS35L43_ALIVE_DCIN_WD, 0x7e, 2) ?:
	       prot_expect(map, CS35L43_ALIVE_DCIN_WD, 0x7f, 3) ?:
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

		err = prot_set_mask(map, reg, sleep ? U32_MAX : ~enabled[i]);
		ret = ret ?: err;
	}
	return ret;
}

/*
 * Both Rango children share a physical reset. An unrelated GPIO owner
 * must never be treated as the other amplifier. Retain one descriptor
 * until the last participant leaves, regardless of probe/remove order.
 * Only the first participant can pulse the line.
 */
static DEFINE_MUTEX(rango_reset_lock);
static struct {
	struct spi_controller *bus;
	struct gpio_desc *gpio;
	struct of_phandle_args spec;
	unsigned long members;
} rango_reset;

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

	if (gpiod_is_shared(gpio) || gpiod_is_active_low(gpio) ||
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

	guard(mutex)(&rango_reset_lock);
	rango_reset.members &= ~BIT(spi_get_chipselect(spi, 0));
	if (!rango_reset.members) {
		/* An armed or latched cutoff keeps the descriptor until reboot. */
		if (cs35l43_cutoff_set_reset(NULL))
			dev_crit(&spi->dev, "reset line left to the latched cutoff\n");
		else
			gpiod_put(rango_reset.gpio);
		of_node_put(rango_reset.spec.np);
		memset(&rango_reset, 0, sizeof(rango_reset));
	}
}

static int cs35l43_reset_join(struct spi_device *spi, struct of_phandle_args *spec)
{
	unsigned int side = spi_get_chipselect(spi, 0);
	struct gpio_desc *gpio;
	int ret;

	guard(mutex)(&rango_reset_lock);
	/* A latched cutoff holds the line low until the next boot. */
	if (cs35l43_cutoff_latched())
		return -EIO;
	if (rango_reset.members) {
		if (rango_reset.bus != spi->controller ||
		    !of_phandle_args_equal(&rango_reset.spec, spec))
			return -EINVAL;
		if (rango_reset.members & BIT(side))
			return -EBUSY;
		ret = cs35l43_reset_sample(rango_reset.gpio, 1);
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
		rango_reset.bus = spi->controller;
		rango_reset.gpio = gpio;
		rango_reset.spec = *spec;
		of_node_get(spec->np);
	}
	rango_reset.members |= BIT(side);

	return 0;
}

static int cs35l43_reset_guard(u64 gen, u64 deadline)
{
	int ret;

	lockdep_assert_held(&rango_lock);
	guard(mutex)(&rango_reset_lock);
	if (rango_reset.members != (BIT(0) | BIT(1)))
		return -ENODEV;
	ret = cs35l43_reset_sample(rango_reset.gpio, 1);
	if (ret)
		return ret;

	return cs35l43_cutoff_guard(rango_reset.gpio, gen, deadline);
}

static int cs35l43_reset_get(struct device *dev)
{
	struct spi_device *spi = to_spi_device(dev);
	struct of_phandle_args spec;
	int ret;

	if (!dev->of_node || spi_get_chipselect(spi, 0) >= ARRAY_SIZE(rango_amps) ||
	    of_count_phandle_with_args(dev->of_node, "reset-gpios", "#gpio-cells") != 1)
		return -EINVAL;

	ret = of_parse_phandle_with_args_map(dev->of_node, "reset-gpios", "gpio", 0, &spec);
	if (ret)
		return ret;
	/* This board describes the pad as a non-inverted push-pull GPIO. */
	if (spec.args_count != 2 || spec.args[1])
		ret = -EINVAL;
	else
		ret = cs35l43_reset_join(spi, &spec);
	of_node_put(spec.np);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, cs35l43_reset_put, spi);
}

int cs35l43_probe(struct cs35l43_private *cs35l43,
				struct cs35l43_platform_data *pdata)
{
	int ret, i;
	unsigned int regid, revid;
	int irq_pol = IRQF_TRIGGER_HIGH;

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

	if (pdata) {
		cs35l43->pdata = *pdata;
	} else if (cs35l43->dev->of_node) {
		ret = cs35l43_handle_of_data(cs35l43->dev, &cs35l43->pdata,
					     cs35l43);
		if (ret != 0)
			return ret;
	} else {
		return -EINVAL;
	}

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

	/* Apply the Rango component defaults before the first firmware load. */
	ret = prot_cold_peak(cs35l43) ?:
	      regmap_update_bits(cs35l43->regmap, CS35L43_ASP_CONTROL3, 3, 3) ?:
	      regmap_update_bits(cs35l43->regmap, CS35L43_NG_CONFIG, 0x3f00, 0x3f00);
	if (ret)
		goto err_dsp;

	ret = prot_init(cs35l43);
	if (ret) {
		dev_err(cs35l43->dev, "protection init failed: %d\n", ret);
		goto err_dsp;
	}

	irq_pol = cs35l43_irq_gpio_config(cs35l43);

	if (cs35l43->low_pwr_mode == CS35L43_LOW_PWR_MODE_HIBERNATE)
		cs35l43_pm_runtime_setup(cs35l43);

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
					cs35l43_dai, ARRAY_SIZE(cs35l43_dai));
	if (ret < 0) {
		dev_err(cs35l43->dev, "%s: Register codec failed\n", __func__);
		goto err_irq;
	}

	if (cs35l43->low_pwr_mode == CS35L43_LOW_PWR_MODE_HIBERNATE)
		pm_runtime_put_autosuspend(cs35l43->dev);

	dev_info(cs35l43->dev, "Cirrus Logic cs35l43 (%x), Revision: %02X\n",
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

void cs35l43_shutdown(struct cs35l43_private *amp)
{
	cs35l43_quiesce(amp);
	prot_exit(amp);
}

int cs35l43_remove(struct cs35l43_private *cs35l43)
{
	if (cs35l43->low_pwr_mode == CS35L43_LOW_PWR_MODE_HIBERNATE)
		pm_runtime_get_sync(cs35l43->dev);

	cs35l43_quiesce(cs35l43);
	snd_soc_unregister_component(cs35l43->dev);
	cs35l43_release_dsp(cs35l43);
	destroy_workqueue(cs35l43->err_wq);
	destroy_workqueue(cs35l43->mbox_wq);
	regulator_bulk_disable(cs35l43->num_supplies, cs35l43->supplies);

	return 0;
}

static void cs35l43_pm_runtime_setup(struct cs35l43_private *cs35l43)
{
	struct device *dev = cs35l43->dev;

	pm_runtime_set_autosuspend_delay(dev, 3000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
}

/*
 * The first error may stop the PM core before the other codec runs.
 * Recheck both outputs even for a partial interrupt mask transaction.
 */
static int cs35l43_sleep_fault(struct cs35l43_private *amp, int fault)
{
	int i;

	lockdep_assert_held(&rango_lock);
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_private *a = rango_amps[i];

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

	lockdep_assert_held(&rango_lock);
	ret = cs35l43_verify_off(map);
	if (ret) {
		amp->amp_powered = true;
		return ret;
	}

	if (!amp->protection->ready)
		return 0;

	ret = prot_peak_check(amp) ?:
	      prot_expect(map, CS35L43_PWRMGT_CTL, CS35L43_MEM_RDY, CS35L43_MEM_RDY) ?:
	      prot_expect(map, CS35L43_DSP1_CCM_CORE_CONTROL, U32_MAX, 0x81) ?:
	      prot_expect(map, CS35L43_IRQ1_EINT_1, GENMASK(29, 18), 0) ?:
	      prot_expect(map, CS35L43_IRQ1_EINT_3, 0x400c1, 0);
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

	ret = prot_preloaded(p) ?: prot_live(p) ?: prot_window_read(p, &w);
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
	if (!ret && siphash_1u32(value, &rango_cal_key) != p->cal_tag)
		ret = -EBADMSG;
	memzero_explicit(&value, sizeof(value));
	return ret;
}

/* The first prepare and last complete can belong to either codec, even
 * the same one on partial unwind. Never reconstruct a history from the
 * last command alone. Keep both starts blocked throughout the interval.
 */
static u64 rango_sleep_gen;
static bool rango_sleep_warm;
static bool rango_sleep_saved;

static int cs35l43_sleep_pair(bool resume)
{
	u64 gen = atomic64_read(&rango_generation);
	bool warm;
	int i, ret;

	lockdep_assert_held(&rango_lock);
	if (!rango_amps[0] || !rango_amps[1])
		return -ENODEV;
	if (resume && gen != rango_sleep_gen)
		return -ESTALE;
	warm = resume ? rango_sleep_warm : READ_ONCE(rango_amps[0]->protection->rested);
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_private *a = rango_amps[i];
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
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		ret = cs35l43_output_levels(rango_amps[i]) ?:
		      cs35l43_sleep_dsp(rango_amps[i]->protection, warm, resume);
		if (ret)
			return ret;
	}

	guard(mutex)(&rango_irq_lock);
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		ret = cs35l43_sleep_check(rango_amps[i]);
		if (ret)
			return ret;
	}
	if (gen != atomic64_read(&rango_generation) || atomic_read(&rango_irq_error) ||
	    cs35l43_cutoff_armed() || cs35l43_cutoff_latched())
		return -EIO;
	if (!resume) {
		rango_sleep_gen = gen;
		rango_sleep_warm = warm;
	}
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++)
		WRITE_ONCE(rango_amps[i]->protection->rested, resume && warm);
	return 0;
}

/* System sleep is idle-only until the card can quiesce active streams. */
static int cs35l43_sleep_enter(struct cs35l43_private *amp)
{
	bool pair = true;
	int i, ret;

	guard(mutex)(&rango_lock);
	rango_slept = true;
	if (cs35l43_cutoff_latched() || atomic_read(&rango_irq_error))
		return -EIO;
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_private *a = rango_amps[i];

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
		rango_sleep_saved = pair;
		if (!pair)
			for (i = 0; i < ARRAY_SIZE(rango_amps); i++)
				if (rango_amps[i])
					WRITE_ONCE(rango_amps[i]->protection->rested, false);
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

	guard(mutex)(&rango_lock);
	if (!amp->protection->sleep_prepared)
		return;
	/* Inspect the latches before the handler can acknowledge them. */
	ret = cs35l43_sleep_check(amp);
	WRITE_ONCE(amp->protection->sleep_prepared, false);
	ret = cs35l43_protect_irqs(amp->regmap, false) ?: ret;
	if (!ret && !prot_sleeping() && rango_sleep_saved) {
		ret = cs35l43_sleep_pair(true);
		if (!ret)
			dev_info(dev, "retention pair verified warm=%d irqs=restored\n",
				 rango_sleep_warm);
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

	/* An in-flight handler may need rango_lock to report a fault. */
	synchronize_irq(amp->irq);
	/* A handler already running before the mask may have tripped. */
	if (cs35l43_cutoff_latched() || atomic_read(&rango_irq_error)) {
		cs35l43_sleep_complete(dev);
		return -EIO;
	}
	return 0;
}

#ifdef CONFIG_DEBUG_FS
static int cs35l43_log_reg(struct regmap *map, u32 reg, u32 mask, u32 want)
{
	unsigned int v;
	int ret = regmap_read_bypassed(map, reg, &v);

	return ret ?: ((v & mask) == want ? 0 : -EBUSY);
}

/*
 * The DSP memory may be read in two states only: after a verified stop of
 * the last stream on both sides, or with no clock edge at all since the
 * preload. A start that did not play ends either one, and so does the
 * beginning of a system sleep, until the next verified stop. Neither an
 * interrupt's fault nor the cutoff waits for
 * rango_lock, so the caller asks for them again after its read.
 */
static bool cs35l43_log_allowed(struct cs35l43_private *amp)
{
	u64 epoch;
	int i;

	lockdep_assert_held(&rango_lock);
	if (!rango_amps[0] || !rango_amps[1] || !cs35l43_member(amp) ||
	    rango_slept || prot_sleeping() || prot_daily_active() ||
	    cs35l43_cutoff_armed() || cs35l43_cutoff_latched() ||
	    atomic_read(&rango_irq_error))
		return false;

	epoch = rango_amps[0]->protection->epoch;
	if (epoch && epoch != rango_daily.gen)
		return false;
	for (i = 0; i < ARRAY_SIZE(rango_amps); i++) {
		struct cs35l43_private *a = rango_amps[i];
		struct cs35l43_protection *p = a->protection;

		if (!a->component || a->low_pwr_mode != CS35L43_LOW_PWR_MODE_STANDBY ||
		    a->amp_requested || a->amp_powered || a->clock_ready ||
		    a->clock_pending || a->clock_stopping || p->tdm_running ||
		    p->playing || p->pup_pending || p->off_error || prot_preloaded(p) ||
		    p->epoch != epoch || READ_ONCE(p->rested) != !!epoch ||
		    p->applied != !!epoch || p->play_attempted != !!epoch ||
		    p->pause_attempted != !!epoch)
			return false;
	}
	return true;
}

/* Both outputs off and both DSPs awake, as the parts say. Never wakes one. */
static int cs35l43_log_idle(void)
{
	int i, ret = 0;

	for (i = 0; !ret && i < ARRAY_SIZE(rango_amps); i++) {
		struct regmap *map = rango_amps[i]->regmap;

		ret = cs35l43_log_reg(map, CS35L43_GLOBAL_ENABLES, U32_MAX, 0) ?:
		      cs35l43_log_reg(map, CS35L43_BLOCK_ENABLES, CS35L43_AMP_EN_MASK, 0) ?:
		      cs35l43_log_reg(map, CS35L43_PWRMGT_CTL, CS35L43_MEM_RDY, CS35L43_MEM_RDY) ?:
		      cs35l43_log_reg(map, CS35L43_DSP1_CCM_CORE_CONTROL, U32_MAX, 0x81);
	}
	return ret;
}

/*
 * The first six words of CP4A's logger 0x5f21f as the DSP left them, raw.
 * Never waits for the pair: a start takes rango_lock before it arms its
 * deadline and holds it until the stream is on, so this can delay a start
 * but no deadline.
 */
static int cs35l43_dsp_log_show(struct seq_file *s, void *unused)
{
	static const char * const names[] = {
		"enable", "max_temp", "max_exc", "over_temp_count",
		"over_exc_count", "abnormal_mute",
	};
	struct cs35l43_private *amp = s->private;
	struct cs35l43_protection *p = amp->protection;
	const struct cs_dsp_alg_region *region;
	__be32 raw[ARRAY_SIZE(names)];
	unsigned int reg;
	int i, ret;

	scoped_cond_guard(mutex_try, return -EBUSY, &rango_lock) {
		if (!cs35l43_log_allowed(amp))
			return -EBUSY;
		scoped_guard(mutex, &p->dsp.pwr_lock) {
			region = cs_dsp_find_alg_region(&p->dsp, WMFW_ADSP2_XM, 0x5f21f);
			if (!region || !prot_region(region, sizeof(raw)))
				return -EINVAL;
			reg = CS35L43_DSP1_XMEM_UNPACKED24_0 + region->base * 4;
		}
		/* Volatile, so from the part. An error on the DSP's own map would stick. */
		ret = cs35l43_log_idle() ?:
		      regmap_raw_read(amp->regmap, reg, raw, sizeof(raw));
		if (ret)
			return ret;
		if (!cs35l43_log_allowed(amp))
			return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(raw); i++)
		if (be32_to_cpu(raw[i]) & 0xff000000)
			return -EIO;
	for (i = 0; i < ARRAY_SIZE(raw); i++)
		seq_printf(s, "%s=%06x\n", names[i], be32_to_cpu(raw[i]));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(cs35l43_dsp_log);

/*
 * The ASoC core removes the file with the component's directory. Without
 * one, as the card has none, there is no file either: it would be left at
 * the top of debugfs.
 */
static void cs35l43_debugfs_init(struct snd_soc_component *component)
{
	if (IS_ERR_OR_NULL(component->debugfs_root))
		return;
	debugfs_create_file("dsp_log", 0400, component->debugfs_root,
			    snd_soc_component_get_drvdata(component),
			    &cs35l43_dsp_log_fops);
}
#else
static void cs35l43_debugfs_init(struct snd_soc_component *component)
{
}
#endif

const struct dev_pm_ops cs35l43_pm_ops = {
	.prepare = pm_sleep_ptr(cs35l43_sleep_prepare),
	.complete = pm_sleep_ptr(cs35l43_sleep_complete),
	SET_RUNTIME_PM_OPS(cs35l43_suspend_runtime, cs35l43_resume_runtime, NULL)
};

MODULE_DESCRIPTION("ASoC CS35L43 driver");
MODULE_AUTHOR("David Rhodes, Cirrus Logic Inc, <david.rhodes@cirrus.com>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("FW_CS_DSP");
