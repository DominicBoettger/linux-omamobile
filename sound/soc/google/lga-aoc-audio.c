// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room ALSA ASoC driver for Google Tensor G5 (Laguna) AoC audio.
 *
 * Bridges standard ALSA PCM playback/capture and mixer kcontrols to the
 * Laguna Always-on Compute (AoC) firmware IPC rings and control queues via
 * the lga-aoc core driver.
 */

#include <linux/atomic.h>
#include <linux/capability.h>
#include <linux/ctype.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/google/lga-aoc.h>
#include <linux/string.h>
#include <linux/uio.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include <sound/control.h>
#include <sound/core.h>
#include <sound/cs35l43-amp.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "lga-aoc-tone.h"

#define LGA_AOC_AUDIO_DRV_NAME		"lga-aoc-audio"
#define LGA_AOC_AUDIO_DAI_NAME		"lga-aoc-pcm-dai"

/*
 * Back-end DAIs. They stand for wires the AoC drives itself: TDM0 to the two
 * CS35L43 amplifiers and the PDM microphones. The AP never moves data on
 * them, so the DAIs have no ops; they exist so that DPCM can configure the
 * codecs on those wires when the front end runs.
 */
#define LGA_AOC_TDM0_RX_DAI_NAME	"lga-aoc-tdm0-rx"
#define LGA_AOC_TDM0_RX_STREAM		"TDM_0_RX Playback"
#define LGA_AOC_PDM_TX_DAI_NAME		"lga-aoc-pdm-tx"
#define LGA_AOC_PDM_TX_STREAM		"PDM Capture"

/* TDM0 as the stock audio HAL configures it: 4 slots x 32 bit, 48 kHz */
#define LGA_AOC_TDM0_RATE		48000
#define LGA_AOC_TDM0_SLOTS		4
#define LGA_AOC_TDM0_SLOT_WIDTH		32
/* Each amplifier takes two of the four slots (ASPRX1/ASPRX2) */
#define LGA_AOC_TDM0_AMP_RX_MASK	0x3

/*
 * PLL_REFCLK_SEL value for BCLK. CS35L43 shares the REFCLK_INPUT layout of
 * CS35L41, where 0 selects SCLK (CS35L41_CLKID_SCLK).
 */
#define LGA_AOC_AMP_CLKID_BCLK		0

#define LGA_AOC_AMP_NUM			2

#define LGA_AOC_AUDIO_OUT_CTRL_SVC	"audio_output_control"
#define LGA_AOC_AUDIO_IN_CTRL_SVC	"audio_input_control"

#define LGA_AOC_AUDIO_CMD_TIMEOUT_MS	1000
#define LGA_AOC_AUDIO_TX_TIMEOUT_MS	500
/* The capture pump polls the up ring; the aim is to stay well below the 10 ms PDM limit. */
#define LGA_AOC_AUDIO_CAP_POLL_MIN_US	500
#define LGA_AOC_AUDIO_CAP_POLL_MAX_US	1000
/* The vendor playback position timer runs every 10 ms (hrtimer fallback) */
#define LGA_AOC_PB_POLL_MS		10
#define LGA_AOC_AUDIO_PUMP_CHUNK_MAX	4096U
#define LGA_AOC_CAPTURE_FLUSH_LIMIT	64
#define LGA_AOC_AUDIO_PCM_BUF_MAX	(128 * 1024)
#define LGA_AOC_AUDIO_RSP_MAX		1024
#define LGA_AOC_AUDIO_DRAIN_LIMIT	16

/* AoC audio IPC container type */
#define LGA_AOC_AUDIO_TYPE_CMD		0

/* AoC audio_output_control command IDs */
#define LGA_AOC_CMD_OUT_SOURCE		201
#define LGA_AOC_CMD_OUT_EP_SETUP	206
#define LGA_AOC_CMD_OUT_SET_PARAM	209
#define LGA_AOC_CMD_OUT_GET_DSP_STATE	233
#define LGA_AOC_CMD_OUT_SINK2		270
#define LGA_AOC_CMD_OUT_BIND2		271
#define LGA_AOC_CMD_OUT_EP_SETUP2	298

/* AoC audio_input_control command IDs */
#define LGA_AOC_CMD_IN_MIC_PWR_ON	203
#define LGA_AOC_CMD_IN_MIC_PWR_OFF	204
#define LGA_AOC_CMD_IN_AP_START		208
#define LGA_AOC_CMD_IN_AP_STOP		209
#define LGA_AOC_CMD_IN_MIC_SET_PARAMS	224
#define LGA_AOC_CMD_IN_MIC_START_DATA	293
#define LGA_AOC_CMD_IN_SET_PARAM	233
#define LGA_AOC_CMD_IN_GET_PARAM	235
#define LGA_AOC_CMD_IN_MIC_SET_PARAMS2	359

/* AoC audio output sink identifiers */
/*
 * Stream volume sent with OUT_SET_PARAM. The vendor AoC driver always
 * sends 1000 for PCM playback (chip->volume, never changed), so 1000 is
 * full scale. The AoC's curve below that is not documented.
 */
#define LGA_AOC_PB_VOL_MAX		1000

/* AoC output sinks (gs201 SINK_ID); sink 1 is unused on Laguna */
#define LGA_AOC_SINK_SPEAKER		0
#define LGA_AOC_SINK_BT			2
#define LGA_AOC_SINK_USB		3
#define LGA_AOC_SINK_MODEM		4
#define LGA_AOC_SINK_NONE		5
#define LGA_AOC_SINK_BLOCK_BASE		16

/* AoC sink processing modes */
#define LGA_AOC_SINK_MODE_IDLE		0
#define LGA_AOC_SINK_MODE_ACTIVE	1

/* AoC entrypoint modes */
#define LGA_AOC_EP_MODE_PLAYBACK	0
#define LGA_AOC_EP_DEFAULT_WATERMARK	48000U

/* AoC audio input processor source indices */
#define LGA_AOC_IN_SRC_MODEM		0
#define LGA_AOC_IN_SRC_MIC		1
#define LGA_AOC_IN_SRC_BT		2
#define LGA_AOC_IN_SRC_USB		3

/* AoC capture PDM metadata constants */
#define LGA_AOC_PDM_MAX_MICS		3
#define LGA_AOC_PDM_SLOTS		4
#define LGA_AOC_PDM_SLOT_UNUSED		0xff
#define LGA_AOC_MIC_PROC_RAW		0

/* Capture parameters, as the vendor driver sends them for audio_capture0 */
#define LGA_AOC_UC_AUDIO_RECORD		8	/* IN_MIC_SET_PARAMS2 channel */
#define LGA_AOC_IN_BLOCK_MIC		139
#define LGA_AOC_IN_KEY_PDM_LIST		0	/* val: the 4 interleaving bytes */
#define LGA_AOC_IN_KEY_MIC_HEALTH	16	/* read at each stop, diagnosis */

/* AoC channel metadata format encodings */
#define LGA_AOC_FMT_FIXED_POINT		1
#define LGA_AOC_BITS_16			1
#define LGA_AOC_BITS_24			2
#define LGA_AOC_BITS_32			3

/* AoC sample-rate encodings */
#define LGA_AOC_SR_8K			0
#define LGA_AOC_SR_16K			1
#define LGA_AOC_SR_24K			2
#define LGA_AOC_SR_32K			3
#define LGA_AOC_SR_44K1			4
#define LGA_AOC_SR_48K			5
#define LGA_AOC_SR_96K			6
#define LGA_AOC_SR_192K			7

/*
 * Media playback goes through audio_playback1, entry point 1, as in the
 * vendor driver: its device tree links audio_playback0 to fe_ep1_rx (the
 * MMAP front end, AOC_MMAP_PLAYBACK_SERVICE) and audio_playback1 to
 * fe_ep2_rx (a normal stream), and its media path is "TDM_0_RX Mixer EP2".
 * The vendor counts its front ends from 1: EP1 is entry point 0, EP2 is
 * entry point 1.
 * The AoC takes entry point 0's samples at the stream's rate but routes
 * nothing from it to TDM0; entry point 1 reaches the speaker amplifier.
 * The parameter stays for diagnosis only.
 */
static char *playback_service = "audio_playback1";
module_param(playback_service, charp, 0444);
MODULE_PARM_DESC(playback_service,
		 "AoC playback IPC ring service name (default audio_playback1, the media entry point; for diagnosis only)");

static char *capture_service = "audio_capture0";
module_param(capture_service, charp, 0444);
MODULE_PARM_DESC(capture_service,
		 "AoC capture IPC ring service name (default audio_capture0)");

static bool ep_setup2 = true;
module_param(ep_setup2, bool, 0444);
MODULE_PARM_DESC(ep_setup2,
		 "Send extended buffer/period setup commands (default true)");

static bool debug_cmd;
module_param(debug_cmd, bool, 0644);
MODULE_PARM_DESC(debug_cmd,
		 "Log AoC audio control command exchanges (default false)");

static bool amp_interlock = IS_REACHABLE(CONFIG_SND_SOC_CS35L43);
module_param(amp_interlock, bool, 0444);
MODULE_PARM_DESC(amp_interlock, "Require clock-gated CS35L43 output for TDM0");

static bool tdm0_amps = true;
module_param(tdm0_amps, bool, 0444);
MODULE_PARM_DESC(tdm0_amps,
		 "Bind the CS35L43 amplifiers as TDM0 back ends when their DT nodes are available (default true)");

static char *amp_l_path = "/soc/spi@db13000/cs35l43@0";
module_param(amp_l_path, charp, 0444);
MODULE_PARM_DESC(amp_l_path, "DT path of the left (earpiece) CS35L43");

static char *amp_r_path = "/soc/spi@db13000/cs35l43@1";
module_param(amp_r_path, charp, 0444);
MODULE_PARM_DESC(amp_r_path, "DT path of the right CS35L43");

/* Packed wire structures for AoC audio control IPC */
struct lga_aoc_audio_hdr {
	u8 type;
	u8 cntr;
	__le16 len;
	__le16 id;
	__le16 reply;
} __packed;

struct lga_aoc_chan_meta {
	u8 chan;
	u8 bits;
	u8 sr;
	u8 format;
	u8 offset;
} __packed;

struct lga_aoc_cmd_out_source {
	struct lga_aoc_audio_hdr hdr;
	u8 source;
	u8 on;
} __packed;

struct lga_aoc_cmd_out_ep_setup {
	struct lga_aoc_audio_hdr hdr;
	__le32 address;
	__le32 watermark;
	__le32 length;
	struct lga_aoc_chan_meta meta;
	u8 channel;
	u8 wraparound;
	u8 mode;
} __packed;

struct lga_aoc_cmd_out_ep_setup2 {
	struct lga_aoc_audio_hdr hdr;
	u8 channel;
	__le32 buffer_size;
	__le32 period_size;
	u8 mode;
} __packed;

struct lga_aoc_cmd_out_sink2 {
	struct lga_aoc_audio_hdr hdr;
	u8 sink;
	u8 mode;
	u8 timestamping;
} __packed;

struct lga_aoc_cmd_out_bind2 {
	struct lga_aoc_audio_hdr hdr;
	u8 src;
	u8 dst;
	u8 bind;
} __packed;

struct lga_aoc_cmd_out_set_param {
	struct lga_aoc_audio_hdr hdr;
	u8 block;
	u8 component;
	__le32 key;
	__le32 val;
} __packed;

struct lga_aoc_cmd_out_dsp_state {
	struct lga_aoc_audio_hdr hdr;
	u8 mode;
} __packed;

struct lga_aoc_cmd_in_mic_pwr {
	struct lga_aoc_audio_hdr hdr;
	u8 mic_index;
} __packed;

struct lga_aoc_cmd_in_ap_start {
	struct lga_aoc_audio_hdr hdr;
	u8 mic_input_source;
} __packed;

struct lga_aoc_cmd_in_mic_params {
	struct lga_aoc_audio_hdr hdr;
	struct lga_aoc_chan_meta meta;
	u8 pdm_mask;
	u8 period_ms;
	u8 num_periods;
	u8 interleaving[LGA_AOC_PDM_SLOTS];
	u8 sample_rate;
	u8 mic_process_index;
} __packed;

struct lga_aoc_cmd_in_mic_params2 {
	struct lga_aoc_audio_hdr hdr;
	u8 channel;
	__le32 buffer_size;
	__le32 period_size;
} __packed;

/* IN_SET_PARAM 233 and IN_GET_PARAM 235: the layout of OUT_SET_PARAM 209 */
struct lga_aoc_cmd_in_param {
	struct lga_aoc_audio_hdr hdr;
	u8 block;
	u8 component;
	__le32 key;
	__le32 val;
} __packed;

struct lga_aoc_cap_cfg {
	unsigned int rate;
	unsigned int channels;
	snd_pcm_format_t format;
	size_t buffer_bytes;
	size_t period_bytes;
	u8 cap_src;
	u8 mic_mask;
};

/*
 * Diagnostic ABI: four LE64 fields, no PCM payload. Kinds: 1 EP1 read
 * (bytes consumed), 2 silence and 4 tone publication (bytes published so
 * far), 3 microphone delivery (bytes so far), 5 open and 6 close of a
 * stream of the run (bytes: 0 playback, 1 capture).
 */
#define DUPLEX_RECORDS 8192
#define DUPLEX_OPEN	5
#define DUPLEX_CLOSE	6
struct duplex_record {
	__le64 kind, before, commit, bytes;
};

/*
 * Microphone check of the single test tone. Only aggregate Hann-weighted
 * Goertzel powers leave the pump; the samples are wiped right after. A 2 s
 * reference on a fixed 100 ms grid ends where four fixed 100 ms blocks
 * start, at the first capture delivery after the EP1 counter reached the
 * tone. Channel 0 decides; channel 1 is recorded as data.
 */
#define LGA_AOC_MIC_REF		20
#define LGA_AOC_MIC_BLOCKS	4

enum lga_aoc_mic_verdict {
	LGA_AOC_MIC_NONE,	/* incomplete */
	LGA_AOC_MIC_PASS,
	LGA_AOC_MIC_STOP,	/* the room was heard, the tone was not */
	LGA_AOC_MIC_OPEN,	/* no usable recording: see the reason */
};

enum lga_aoc_mic_reason {
	LGA_AOC_MIC_OK,
	LGA_AOC_MIC_FORMAT,
	LGA_AOC_MIC_SHORT,
	LGA_AOC_MIC_SILENT,
	LGA_AOC_MIC_CLIPPED,
	LGA_AOC_MIC_DRIFT,
	LGA_AOC_MIC_TIMING,
};

/* Diagnostic ABI: LE64 fields, aggregate powers only, no PCM payload. */
struct tone_record {
	__le64 verdict, reason;
	__le64 start_ns, delivery_ns, start_frame, frames;
	__le64 nonzero, clipped;
	__le64 ref[2][3];		/* mean power, 800/1000/1250 Hz */
	__le64 half[2][2];		/* 1 kHz mean, older and newer reference half */
	__le64 block[2][LGA_AOC_MIC_BLOCKS][3];
};

struct lga_aoc_mic {
	s64 s1[2][3], s2[2][3];
	unsigned int pos;
	u64 ring[LGA_AOC_MIC_REF][2][3];
	u64 power[LGA_AOC_MIC_BLOCKS][2][3];
	u32 ring_nonzero[LGA_AOC_MIC_REF], ring_clipped[LGA_AOC_MIC_REF];
	unsigned int ring_count, ring_head;
	u32 nonzero, clipped;
	unsigned int block;
	bool tone, done;
	u64 frames;
	struct tone_record rec;
};

struct lga_aoc_stream {
	bool overflow_error;
	bool unbind_pending;
	bool idle_pending;
	u8 pending_sink;
	atomic64_t progress;
	atomic_t failed;
	u64 first_deadline;
	int stop_error;
	struct mutex cap_lock;
	struct delayed_work expire;
	struct lga_aoc_audio *audio;
	struct snd_pcm_substream *substream;
	struct lga_aoc_service_info svc;
	struct task_struct *pump_task;
	wait_queue_head_t pump_wq;
	wait_queue_head_t idle_wq;
	atomic_t running;
	atomic_t in_pump;
	atomic_t xfer_pos;
	size_t period_accum;
	/* One interleaved playback transfer, from copy through ack. */
	struct task_struct *writer;
	snd_pcm_uframes_t write_end;
	size_t write_pos;
	size_t write_bytes;
	bool zero_started;
	/* Opened outside a run: no AoC command, no START (see run_join). */
	bool probe;
	u64 zero_deadline;
	size_t zero_bytes;
	bool prefill_sent;
	/* Playback: what the AoC has consumed from the EP ring since prepare */
	u64 consumed;
	u32 rd_last;		/* the ring's DOWN read counter, last seen */
	u64 period_seen;	/* periods reported since prepare */
	u32 mbox_seen;		/* the ring mailbox's signal count, last seen */
	/* Playback: bytes published before the first tone frame, or zero. */
	u64 tone_base;
	/* Playback: one period of the fixed tone, rendered per publication. */
	s16 tone[2 * CS35L43_TONE_PERIOD];
	u8 *scratch;
	bool available;
	bool configured;
	bool active_in_aoc;
	bool cap_builtin_mic;
	struct lga_aoc_cap_cfg cap_cfg;	/* what the AoC capture runs with */
	u8 ep_idx;
	u8 bound_sink;
	u8 powered_mics;
};

/*
 * One run is one playback and one capture stream, opened in any order.
 * A run starts only at the first open after an explicit arm of the next
 * run number; any other open (a PipeWire or WirePlumber probe) is a probe:
 * prepare and close send no AoC command, START is refused, and the last
 * close returns the card to idle without consuming a run.
 * The records of a finished run stay locked until an explicit consume
 * through the run attribute, so a reopen can never overwrite or mix them.
 * A run with any shutdown obligation or error left fails the card until
 * reboot; nothing of it is cleared by a reopen.
 */
enum lga_aoc_run_state {
	LGA_AOC_RUN_IDLE,	/* no run, the last records are consumed */
	LGA_AOC_RUN_PROBE,	/* only probe opens, no run */
	LGA_AOC_RUN_ACTIVE,	/* a stream of the current run is open */
	LGA_AOC_RUN_DONE,	/* finished cleanly, records await consume */
	LGA_AOC_RUN_FAILED,	/* finished with an error: no further run */
};

struct lga_aoc_audio {
	/* run_lock orders open, close, consume and the record readers. */
	struct mutex run_lock;
	enum lga_aoc_run_state run_state;
	u64 run;
	unsigned int run_open;
	bool sleep_prepared;
	/* The next run's number and BOOTTIME limit of its arm; 0: none. */
	u64 armed_run;
	u64 arm_deadline;
	struct duplex_record *events;
	/* BOOTTIME when the EP1 counter reached the tone, set once. */
	atomic64_t tone_start;
	struct lga_aoc_mic mic;
	spinlock_t event_lock;
	unsigned int count;
	bool overflow;
	struct device *dev;
	struct device *aoc_dev;

	struct lga_aoc_service_info out_ctrl;
	struct lga_aoc_service_info in_ctrl;
	bool have_out_ctrl;
	bool have_in_ctrl;

	struct mutex out_cmd_lock;	/* Serializes audio_output_control IPC */
	struct mutex in_cmd_lock;	/* Serializes audio_input_control IPC */
	atomic_t cmd_seq;
	u8 out_rsp_buf[LGA_AOC_AUDIO_RSP_MAX];
	u8 in_rsp_buf[LGA_AOC_AUDIO_RSP_MAX];

	/* Mixer state protected by mixer_lock */
	struct mutex mixer_lock;
	u8 pb_route;
	u8 cap_src;
	bool pb_unmuted;
	u32 pb_volume;
	/* From the setup snapshot until the sink is idle again: no puts. */
	bool pb_frozen;
	/* The snapshot was unmuted at full volume and OUT 209 confirmed it. */
	bool pb_level_ok;
	u8 mic_mask;

	struct lga_aoc_stream pb;
	struct lga_aoc_stream cap;

	struct snd_soc_dai_link_component cpu_dlc;
	struct snd_soc_dai_link_component plat_dlc;

	/* DPCM back ends, used when both amplifiers are available */
	bool use_dpcm;
	struct snd_soc_pcm_runtime *tdm0;
	struct device_node *amp_np[LGA_AOC_AMP_NUM];
	struct snd_soc_dai_link_component tdm0_cpu_dlc;
	struct snd_soc_dai_link_component amp_dlc[LGA_AOC_AMP_NUM];
	struct snd_soc_dai_link_component pdm_cpu_dlc;
	struct snd_soc_codec_conf amp_conf[LGA_AOC_AMP_NUM];
	struct snd_soc_dapm_route routes[2];

	struct snd_soc_dai_link dai_links[3];
	struct snd_soc_card card;
};

/* Called under the playback stream lock, or by the single capture pump. */
static void duplex_log(struct lga_aoc_stream *st, unsigned int kind, u64 before, u64 bytes)
{
	struct lga_aoc_audio *a = st->audio;
	struct duplex_record *r;

	guard(spinlock)(&a->event_lock);
	if (a->count >= DUPLEX_RECORDS) {
		a->overflow = true;
		return;
	}
	r = &a->events[a->count++];
	r->kind = cpu_to_le64(kind);
	r->before = cpu_to_le64(before);
	r->commit = cpu_to_le64(ktime_get_boottime_ns());
	r->bytes = cpu_to_le64(bytes);
}

static ssize_t duplex_read(struct file *file, struct kobject *kobj,
			   const struct bin_attribute *attr, char *buf, loff_t off, size_t n)
{
	struct snd_soc_card *card = dev_get_drvdata(kobj_to_dev(kobj));
	struct lga_aoc_audio *a = snd_soc_card_get_drvdata(card);

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	guard(mutex)(&a->run_lock);
	if (a->run_state != LGA_AOC_RUN_DONE && a->run_state != LGA_AOC_RUN_FAILED)
		return -EBUSY;
	if (a->overflow || atomic_read(&a->cap.failed) || a->pb.overflow_error || a->pb.stop_error || a->cap.stop_error)
		return -EIO;
	return memory_read_from_buffer(buf, n, &off, a->events,
				       a->count * sizeof(*a->events));
}

static ssize_t tone_read(struct file *file, struct kobject *kobj,
			 const struct bin_attribute *attr, char *buf, loff_t off, size_t n)
{
	struct snd_soc_card *card = dev_get_drvdata(kobj_to_dev(kobj));
	struct lga_aoc_audio *a = snd_soc_card_get_drvdata(card);

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	guard(mutex)(&a->run_lock);
	if (a->run_state != LGA_AOC_RUN_DONE && a->run_state != LGA_AOC_RUN_FAILED)
		return -EBUSY;
	return memory_read_from_buffer(buf, n, &off, &a->mic.rec, sizeof(a->mic.rec));
}

static const char * const run_names[] = {
	[LGA_AOC_RUN_IDLE] = "idle",
	[LGA_AOC_RUN_PROBE] = "probe",
	[LGA_AOC_RUN_ACTIVE] = "active",
	[LGA_AOC_RUN_DONE] = "done",
	[LGA_AOC_RUN_FAILED] = "failed",
};

/* No side effect. Read it before and after the records. */
static ssize_t run_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct lga_aoc_audio *a = snd_soc_card_get_drvdata(card);

	guard(mutex)(&a->run_lock);
	return sysfs_emit(buf, "run=%llu state=%s\n", a->run, run_names[a->run_state]);
}

#define LGA_AOC_ARM_NS	(2 * NSEC_PER_SEC)

/*
 * "<n>": consume the finished, clean run n; the card returns to idle.
 * "arm <n>": allow run n = run + 1 to start at the next open within two
 * seconds, only while the card is idle with nothing open and no arm
 * pending. The arm is used up by that open, or lapses unused.
 */
static ssize_t run_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct lga_aoc_audio *a = snd_soc_card_get_drvdata(card);
	bool arm = false;
	char num[24];
	size_t len, i;
	u64 run;
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (count >= 4 && !memcmp(buf, "arm ", 4)) {
		arm = true;
		buf += 4;
		count -= 4;
	}
	/* Exactly the decimal digits, optionally with one newline. */
	len = count && buf[count - 1] == '\n' ? count - 1 : count;
	if (!len || len >= sizeof(num))
		return -EINVAL;
	for (i = 0; i < len; i++)
		if (!isdigit(buf[i]))
			return -EINVAL;
	memcpy(num, buf, len);
	num[len] = '\0';
	ret = kstrtou64(num, 10, &run);
	if (ret)
		return ret;
	if (arm)
		count += 4;

	guard(mutex)(&a->run_lock);
	if (a->sleep_prepared)
		return -EBUSY;
	if (arm) {
		u64 now = ktime_get_boottime_ns();

		if (a->run_state != LGA_AOC_RUN_IDLE || a->run_open)
			return -EBUSY;
		if (run != a->run + 1)
			return -ESTALE;
		if (a->armed_run && now < a->arm_deadline)
			return -EBUSY;
		a->armed_run = run;
		a->arm_deadline = now + LGA_AOC_ARM_NS;
		return count;
	}
	if (run != a->run)
		return -ESTALE;
	if (a->run_state != LGA_AOC_RUN_DONE)
		return -EBUSY;
	a->run_state = LGA_AOC_RUN_IDLE;
	return count;
}
static DEVICE_ATTR_RW(run);

static const struct bin_attribute duplex_attr = __BIN_ATTR(duplex, 0400, duplex_read, NULL,
						DUPLEX_RECORDS * sizeof(struct duplex_record));
static const struct bin_attribute tone_attr = __BIN_ATTR(tone, 0400, tone_read, NULL,
						 sizeof(struct tone_record));
static const struct bin_attribute *const duplex_attrs[] = { &duplex_attr, &tone_attr, NULL };
static struct attribute *run_attrs[] = { &dev_attr_run.attr, NULL };
static const struct attribute_group duplex_group = {
	.attrs = run_attrs,
	.bin_attrs = duplex_attrs,
};

static void duplex_free(void *events)
{
	kvfree(events);
}

/* Global notifier binding state */
static DEFINE_MUTEX(lga_aoc_audio_bind_lock);
static struct platform_device *lga_aoc_audio_pdev;
static struct work_struct lga_aoc_audio_attach_work;
static struct work_struct lga_aoc_audio_detach_work;

/*
 * EP1 playback as the vendor PCM driver advertises it (snd_aoc_playback_hw
 * in aoc_alsa_dev_util.ko): no BATCH and no PAUSE, 16 to 15360 bytes per
 * period, 2 to 6144 periods, 98304 bytes of buffer. Open bounds the buffer
 * further by the EP ring, so that every committed frame fits into it. The
 * card keeps its two playback channels. The vendor driver also offers
 * mmap, through its own mmap op that maps the EP ring; frames reach the
 * ring here only through committed writes, so playback offers no mmap.
 * Frames published to the ring cannot be taken back, so
 * playback refuses rewinds (PipeWire rewinds on a follower resync). It
 * also requires appl_ptr updates through the kernel, so that no mapped
 * control page moves appl_ptr past that check, as q6asm-dai does.
 */
static const struct snd_pcm_hardware lga_aoc_pb_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_NO_REWINDS |
		SNDRV_PCM_INFO_SYNC_APPLPTR,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = 15360,
	.period_bytes_min = 1920,
	.period_bytes_max = 1920,
	.periods_min = 8,
	.periods_max = 8,
};

/* Capture */
static const struct snd_pcm_hardware lga_aoc_pcm_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_PAUSE,
	.formats = SNDRV_PCM_FMTBIT_S16_LE |
		   SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.rates = SNDRV_PCM_RATE_8000 |
		 SNDRV_PCM_RATE_16000 |
		 SNDRV_PCM_RATE_24000 |
		 SNDRV_PCM_RATE_32000 |
		 SNDRV_PCM_RATE_44100 |
		 SNDRV_PCM_RATE_48000 |
		 SNDRV_PCM_RATE_96000 |
		 SNDRV_PCM_RATE_192000,
	.rate_min = 8000,
	.rate_max = 192000,
	.channels_min = 1,
	.channels_max = 4,
	.buffer_bytes_max = LGA_AOC_AUDIO_PCM_BUF_MAX,
	.period_bytes_min = 480,
	.period_bytes_max = 32768,
	.periods_min = 2,
	.periods_max = 16,
};

/*
 * TDM0 carries both amplifiers, so the earpiece is an amplifier setting on
 * the speaker sink, not a sink of its own (stock maps TDM_0_RX to
 * SINK_SPEAKER for its earpiece paths as well).
 */
static const char * const lga_aoc_pb_route_texts[] = {
	"Speaker",
	"BT-SCO",
	"USB",
	"Modem",
	"None",
};

static const u8 lga_aoc_pb_route_sinks[] = {
	LGA_AOC_SINK_SPEAKER,
	LGA_AOC_SINK_BT,
	LGA_AOC_SINK_USB,
	LGA_AOC_SINK_MODEM,
	LGA_AOC_SINK_NONE,
};

static_assert(ARRAY_SIZE(lga_aoc_pb_route_texts) ==
	      ARRAY_SIZE(lga_aoc_pb_route_sinks));

static const char * const lga_aoc_cap_src_texts[] = {
	"Internal Mic",
	"BT-SCO Mic",
	"USB Mic",
	"Modem",
};

static const char * const lga_aoc_dsp_state_texts[] = {
	"Idle",
	"Playback",
	"Voice",
};

static const struct soc_enum lga_aoc_pb_route_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(lga_aoc_pb_route_texts),
			    lga_aoc_pb_route_texts);

static const struct soc_enum lga_aoc_cap_src_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(lga_aoc_cap_src_texts),
			    lga_aoc_cap_src_texts);

static const struct soc_enum lga_aoc_dsp_state_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(lga_aoc_dsp_state_texts),
			    lga_aoc_dsp_state_texts);

static int lga_aoc_encode_rate(unsigned int rate, u8 *out)
{
	switch (rate) {
	case 8000:
		*out = LGA_AOC_SR_8K;
		return 0;
	case 16000:
		*out = LGA_AOC_SR_16K;
		return 0;
	case 24000:
		*out = LGA_AOC_SR_24K;
		return 0;
	case 32000:
		*out = LGA_AOC_SR_32K;
		return 0;
	case 44100:
		*out = LGA_AOC_SR_44K1;
		return 0;
	case 48000:
		*out = LGA_AOC_SR_48K;
		return 0;
	case 96000:
		*out = LGA_AOC_SR_96K;
		return 0;
	case 192000:
		*out = LGA_AOC_SR_192K;
		return 0;
	default:
		return -EINVAL;
	}
}

static int lga_aoc_encode_bits(snd_pcm_format_t format, u8 *out)
{
	switch (format) {
	case SNDRV_PCM_FORMAT_S16_LE:
		*out = LGA_AOC_BITS_16;
		return 0;
	case SNDRV_PCM_FORMAT_S24_LE:
		*out = LGA_AOC_BITS_24;
		return 0;
	case SNDRV_PCM_FORMAT_S32_LE:
		*out = LGA_AOC_BITS_32;
		return 0;
	default:
		return -EINVAL;
	}
}

static u8 lga_aoc_cap_src_to_fw(u8 cap_src)
{
	switch (cap_src) {
	case 0:
		return LGA_AOC_IN_SRC_MIC;
	case 1:
		return LGA_AOC_IN_SRC_BT;
	case 2:
		return LGA_AOC_IN_SRC_USB;
	default:
		return LGA_AOC_IN_SRC_MODEM;
	}
}

/*
 * The entry point is the service name's last digit (audio_playback1 -> 1).
 * A name without one is refused rather than mapped to entry point 0.
 */
static int lga_aoc_parse_ep_index(const char *svc_name)
{
	size_t len;
	char last;

	if (!svc_name)
		return -EINVAL;
	len = strlen(svc_name);
	if (!len)
		return -EINVAL;
	last = svc_name[len - 1];
	if (last >= '0' && last <= '5')
		return last - '0';
	return -EINVAL;
}

/* Floor to whole ticks, including on K2 (HZ=250). */
static unsigned long duplex_start_wait(u64 now, u64 end)
{
	if (now >= end)
		return 0;
	return min_t(unsigned long, msecs_to_jiffies(LGA_AOC_AUDIO_CMD_TIMEOUT_MS),
		     nsecs_to_jiffies64(end - now));
}

static int lga_aoc_audio_cmd(struct lga_aoc_audio *audio, bool is_input,
			     u16 cmd_id, void *cmd_buf, size_t cmd_len,
			     void *rsp_buf, size_t rsp_len)
{
	struct lga_aoc_audio_hdr *hdr = cmd_buf;
	struct lga_aoc_service_info *ctrl;
	struct mutex *lock;	/* Points to out_cmd_lock or in_cmd_lock */
	u8 *rx_buf;
	unsigned long deadline;
	ssize_t ret;
	int i;
	u8 seq = 0;
	u64 begin = 0, rx_start = 0, rx_end = 0;
	ssize_t tx = 0, rx = 0;
	int response_id = -1, response_seq = -1, response_len = -1, status = 0;
	int mic = -1, response_type = -1;
	unsigned long wait;
	bool start = is_input && cmd_id == LGA_AOC_CMD_IN_AP_START;
	bool off = !is_input && cmd_id == LGA_AOC_CMD_OUT_SOURCE &&
		   cmd_len == sizeof(struct lga_aoc_cmd_out_source) &&
		   !((struct lga_aoc_cmd_out_source *)cmd_buf)->on;
	bool clean, exact_tx;
	/* The level is confirmed only by its own complete reply header. */
	bool level = !is_input && cmd_id == LGA_AOC_CMD_OUT_SET_PARAM &&
		     cmd_len == sizeof(struct lga_aoc_cmd_out_set_param);
	bool stopping = is_input && (cmd_id == LGA_AOC_CMD_IN_AP_STOP ||
				     cmd_id == LGA_AOC_CMD_IN_MIC_PWR_OFF);
	bool strict_input = start || stopping ||
			    (is_input && cmd_id == LGA_AOC_CMD_IN_MIC_START_DATA);
	bool strict = strict_input || (!is_input &&
			((cmd_id == LGA_AOC_CMD_OUT_BIND2 &&
			  !((struct lga_aoc_cmd_out_bind2 *)cmd_buf)->bind) ||
			 (cmd_id == LGA_AOC_CMD_OUT_SINK2 &&
			  ((struct lga_aoc_cmd_out_sink2 *)cmd_buf)->mode == LGA_AOC_SINK_MODE_IDLE)));

	if (is_input) {
		begin = ktime_get_boottime_ns();
		if ((cmd_id == LGA_AOC_CMD_IN_MIC_PWR_OFF ||
		     cmd_id == LGA_AOC_CMD_IN_MIC_PWR_ON) &&
		    cmd_len == sizeof(struct lga_aoc_cmd_in_mic_pwr))
			mic = ((struct lga_aoc_cmd_in_mic_pwr *)cmd_buf)->mic_index;
	}

	ret = -ENODEV;
	if (!lga_aoc_is_online(audio->aoc_dev))
		goto report;

	if (is_input) {
		if (!audio->have_in_ctrl)
			goto report;
		ctrl = &audio->in_ctrl;
		lock = &audio->in_cmd_lock;
		rx_buf = audio->in_rsp_buf;
	} else {
		if (!audio->have_out_ctrl)
			goto report;
		ctrl = &audio->out_ctrl;
		lock = &audio->out_cmd_lock;
		rx_buf = audio->out_rsp_buf;
	}

	if (cmd_len < sizeof(*hdr) || cmd_len > ctrl->down_size) {
		ret = -EINVAL;
		goto report;
	}

	mutex_lock(lock);
	if (is_input && cmd_id != LGA_AOC_CMD_IN_AP_STOP &&
	    cmd_id != LGA_AOC_CMD_IN_MIC_PWR_OFF &&
	    ktime_get_boottime_ns() >= audio->cap.zero_deadline) {
		ret = -ETIMEDOUT;
		goto out_unlock;
	}

	/* Drain any stale queued responses before issuing a new command. */
	for (i = 0; i < LGA_AOC_AUDIO_DRAIN_LIMIT; i++) {
		ret = lga_aoc_ipc_read(audio->aoc_dev, ctrl->index,
				       rx_buf, LGA_AOC_AUDIO_RSP_MAX);
		if (ret <= 0)
			break;
		if (debug_cmd && !is_input)
			dev_info(audio->dev,
				 "cmd drain [%s] stale len=%zd: %*ph\n",
				 ctrl->name, ret,
				 (int)min_t(ssize_t, ret, 32), rx_buf);
	}

	clean = !i && ret == -EAGAIN;
	/* A stale or unreadable queue could hand an old 209 reply to the level. */
	if (level && !clean) {
		ret = -EPROTO;
		goto out_unlock;
	}
	if (is_input && !stopping && (!clean || atomic_read(&audio->cap.failed) ||
	    ktime_get_boottime_ns() >= audio->cap.zero_deadline)) {
		ret = -EPROTO;
		goto out_unlock;
	}
	seq = atomic_inc_return(&audio->cmd_seq) & 0xff;
	if (!seq)
		seq = atomic_inc_return(&audio->cmd_seq) & 0xff;

	hdr->type = LGA_AOC_AUDIO_TYPE_CMD;
	hdr->cntr = seq;
	hdr->len = cpu_to_le16(cmd_len);
	hdr->id = cpu_to_le16(cmd_id);
	hdr->reply = 0;

	if (debug_cmd && !is_input)
		dev_info(audio->dev, "cmd tx [%s] id=%u seq=%u len=%zu\n",
			 ctrl->name, cmd_id, seq, cmd_len);

	ret = lga_aoc_ipc_write_timeout(audio->aoc_dev, ctrl->index,
					cmd_buf, cmd_len,
					msecs_to_jiffies(is_input ? 20 : LGA_AOC_AUDIO_TX_TIMEOUT_MS));
	if (is_input)
		rx_start = ktime_get_boottime_ns();
	tx = ret;
	if (ret < 0) {
		dev_warn(audio->dev, "cmd tx [%s] id=%u failed: %zd\n",
			 ctrl->name, cmd_id, ret);
		goto out_unlock;
	}

	exact_tx = ret == cmd_len;
	if ((is_input || strict || level) && !exact_tx) {
		ret = -EPROTO;
		goto out_unlock;
	}
	/* Stock AP input setup can take longer than one shutdown RPC.
	 * Never borrow from the cleanup reserve or extend the capture epoch.
	 */
	wait = msecs_to_jiffies(is_input && !start ? 50 : LGA_AOC_AUDIO_CMD_TIMEOUT_MS);
	if (start) {
		rx_end = min_t(u64, audio->cap.zero_deadline,
			       rx_start + LGA_AOC_AUDIO_CMD_TIMEOUT_MS * NSEC_PER_MSEC);
		wait = duplex_start_wait(ktime_get_boottime_ns(), rx_end);
	}
	deadline = jiffies + wait;
	for (;;) {
		struct lga_aoc_audio_hdr *rhdr;
		long rem = deadline - jiffies;
		u16 rx_id;
		s16 reply;

		if (rem <= 0) {
			dev_warn(audio->dev, "cmd rx [%s] id=%u timed out\n",
				 ctrl->name, cmd_id);
			ret = -ETIMEDOUT;
			goto out_unlock;
		}

		ret = lga_aoc_ipc_read_timeout(audio->aoc_dev, ctrl->index,
					       rx_buf, LGA_AOC_AUDIO_RSP_MAX,
					       rem);
		rx = ret;
		if (ret < 0) {
			if (off || ret != -EINTR)
				dev_warn(audio->dev,
					 "cmd rx [%s] id=%u failed: %zd\n",
					 ctrl->name, cmd_id, ret);
			goto out_unlock;
		}

		if (ret == 4) {
			u32 err_word = get_unaligned_le32(rx_buf);

			dev_warn(audio->dev,
				 "cmd rx [%s] id=%u short err=%#x\n",
				 ctrl->name, cmd_id, err_word);
			ret = -EREMOTEIO;
			goto out_unlock;
		}

		if ((is_input || level) && ret < (ssize_t)sizeof(*rhdr)) {
			ret = -EPROTO;
			goto out_unlock;
		}
		if (ret < (ssize_t)sizeof(*rhdr)) {
			clean = false;
			if (debug_cmd && !is_input)
				dev_info(audio->dev,
					 "cmd rx [%s] req_id=%u short len=%zd: %*ph\n",
					 ctrl->name, cmd_id, ret,
					 (int)ret, rx_buf);
			continue;
		}

		/*
		 * AoC audio control queues are serialized one command at a
		 * time. DSP-forwarded commands (e.g. IN_MIC_SET_PARAMS 0x00e0
		 * -> 0x0067, OUT_EP_SETUP 0x00ce -> 0x0134) return their
		 * completion packet with an internal reply ID rather than
		 * echoing req_id, so accept the serialized reply header
		 * directly and check its signed reply status field.
		 */
		rhdr = (struct lga_aoc_audio_hdr *)rx_buf;
		rx_id = le16_to_cpu(rhdr->id);
		if (is_input) {
			response_type = rhdr->type;
			response_id = rx_id;
			response_seq = rhdr->cntr;
			response_len = le16_to_cpu(rhdr->len);
			status = (s16)le16_to_cpu(rhdr->reply);
		}
		if (strict_input && (response_type != LGA_AOC_AUDIO_TYPE_CMD || status > 0)) {
			ret = -EPROTO;
			goto out_unlock;
		}
		if (strict && (rx_id != cmd_id || rhdr->cntr != seq ||
			       le16_to_cpu(rhdr->len) != ret || ret != cmd_len)) {
			ret = -EPROTO;
			goto out_unlock;
		}
		reply = (s16)le16_to_cpu(rhdr->reply);
		/* OUT_SET_PARAM 209: no sequence equality is assumed (M3 5 -> 13). */
		if (level && (rx_id != cmd_id || rhdr->type != LGA_AOC_AUDIO_TYPE_CMD ||
			      le16_to_cpu(rhdr->len) != ret || ret != cmd_len || reply)) {
			ret = -EPROTO;
			goto out_unlock;
		}
		if (debug_cmd && !is_input) {
			if (rx_id != cmd_id || reply < 0)
				dev_info(audio->dev,
					 "cmd rx [%s] req_id=%u rx_id=%u seq=%u rx_seq=%u reply=%d len=%zd: %*ph\n",
					 ctrl->name, cmd_id, rx_id, seq,
					 rhdr->cntr, reply, ret,
					 (int)min_t(ssize_t, ret, 32), rx_buf);
			else
				dev_info(audio->dev,
					 "cmd rx [%s] id=%u seq=%u reply=%d len=%zd\n",
					 ctrl->name, rx_id, rhdr->cntr,
					 reply, ret);
		}

		/*
		 * Compare the complete EP1 off packet before copying any reply.
		 * An echo cannot establish the physical state of the source.
		 */
		if (off) {
			const struct lga_aoc_cmd_out_source *stop = cmd_buf;
			bool echo = clean && exact_tx && seq && stop->source == 1 &&
				    ret == cmd_len && !memcmp(rx_buf, cmd_buf, cmd_len);

			dev_info(audio->dev,
				 "digital SOURCE off ep=%u clean=%u tx=%u seq=%u rx_id=%u rx_seq=%u reply=%d rx_type=%u rx_len=%zd hdr_len=%u echo_1_0=%u\n",
				 stop->source, clean, exact_tx, seq, rx_id, rhdr->cntr,
				 reply, rhdr->type, ret, le16_to_cpu(rhdr->len), echo);
		}

		if (rsp_buf && rsp_len)
			memcpy(rsp_buf, rx_buf,
			       min_t(size_t, ret, rsp_len));

		ret = reply < 0 ? -EREMOTEIO : 0;
		goto out_unlock;
	}

out_unlock:
	mutex_unlock(lock);
report:
	if (is_input) {
		u64 end = ktime_get_boottime_ns();

		if (start && !ret && end >= rx_end)
			ret = -ETIMEDOUT;
		dev_info(audio->dev,
			 "duplex ipc id=%u mic=%d seq=%u tx=%zd rx=%zd id_rx=%d seq_rx=%d type=%d hdr=%d reply=%d begin=%llu sent=%llu end=%llu rc=%zd\n",
			 cmd_id, mic, seq, tx, rx, response_id, response_seq, response_type,
			 response_len, status, begin, rx_start, end, ret);
	}
	return ret;
}

static int lga_aoc_set_volume_hw(struct lga_aoc_audio *audio, u8 ep_idx,
				 u8 sink, u32 volume)
{
	struct lga_aoc_cmd_out_set_param cmd = { };

	if (sink >= LGA_AOC_SINK_NONE)
		return 0;

	cmd.block = sink + LGA_AOC_SINK_BLOCK_BASE;
	cmd.component = 0;
	cmd.key = cpu_to_le32(ep_idx);
	cmd.val = cpu_to_le32(volume);

	return lga_aoc_audio_cmd(audio, false, LGA_AOC_CMD_OUT_SET_PARAM,
				 &cmd, sizeof(cmd), NULL, 0);
}

static int lga_aoc_set_mic_power(struct lga_aoc_audio *audio, u8 mic_mask,
				 bool on)
{
	u16 cmd_id = on ? LGA_AOC_CMD_IN_MIC_PWR_ON : LGA_AOC_CMD_IN_MIC_PWR_OFF;
	int ret = 0;
	u8 i;

	for (i = 0; i < LGA_AOC_PDM_MAX_MICS; i++) {
		struct lga_aoc_cmd_in_mic_pwr cmd = { };
		int rc;

		if (!(mic_mask & BIT(i)))
			continue;

		cmd.mic_index = i;
		if (on)
			audio->cap.powered_mics |= BIT(i);
		rc = lga_aoc_audio_cmd(audio, true, cmd_id, &cmd, sizeof(cmd),
				       NULL, 0);
		if (rc && on)
			return rc;
		if (!rc && !on)
			audio->cap.powered_mics &= ~BIT(i);
		if (rc < 0 && !ret)
			ret = rc;
	}

	return ret;
}

static int lga_aoc_amp_clock(struct lga_aoc_stream *st, bool running)
{
	struct lga_aoc_audio *audio = st->audio;
	struct snd_soc_dai *dai;
	int i, ret = 0;

	if (!audio->use_dpcm || st->bound_sink != LGA_AOC_SINK_SPEAKER)
		return 0;
	if (!audio->tdm0)
		return -ENODEV;

	/* Always attempt both shutdowns, even if the first one fails. */
	for_each_rtd_codec_dais(audio->tdm0, i, dai) {
		int err = cs35l43_zero_tdm_clock(dai->component, running);

		if (err) {
			dev_err(dai->dev, "TDM0 clock %s failed: %d\n",
				running ? "start" : "stop", err);
			ret = err;
		}
	}
	return ret;
}

static int duplex_error(struct lga_aoc_stream *st, int ret)
{
	if (ret && !st->stop_error)
		st->stop_error = ret;
	return ret;
}

static int lga_aoc_playback_stop(struct lga_aoc_stream *st)
{
	struct lga_aoc_cmd_out_source cmd = { .source = st->ep_idx };
	int ret;

	if (!st->active_in_aoc)
		return 0;
	ret = lga_aoc_amp_clock(st, false);
	if (ret)
		return duplex_error(st, ret);
	ret = lga_aoc_audio_cmd(st->audio, false, LGA_AOC_CMD_OUT_SOURCE,
				&cmd, sizeof(cmd), NULL, 0);
	if (!ret)
		st->active_in_aoc = false;
	return duplex_error(st, ret);
}

static int lga_aoc_playback_teardown(struct lga_aoc_stream *st)
{
	struct lga_aoc_audio *audio = st->audio;
	int unbind = 0, idle = 0;
	u8 sink;

	if (lga_aoc_playback_stop(st))
		return st->stop_error;
	mutex_lock(&audio->mixer_lock);
	st->configured = false;
	st->bound_sink = LGA_AOC_SINK_NONE;
	mutex_unlock(&audio->mixer_lock);

	sink = st->pending_sink;
	if (!st->unbind_pending && !st->idle_pending)
		goto thaw;
	if (st->unbind_pending) {
		struct lga_aoc_cmd_out_bind2 cmd = { .src = st->ep_idx, .dst = sink };

		unbind = lga_aoc_audio_cmd(audio, false, LGA_AOC_CMD_OUT_BIND2,
					   &cmd, sizeof(cmd), NULL, 0);
		st->unbind_pending = !!unbind;
		duplex_error(st, unbind);
	}
	if (st->idle_pending) {
		struct lga_aoc_cmd_out_sink2 cmd = { .sink = sink, .mode = LGA_AOC_SINK_MODE_IDLE };

		idle = lga_aoc_audio_cmd(audio, false, LGA_AOC_CMD_OUT_SINK2,
					 &cmd, sizeof(cmd), NULL, 0);
		st->idle_pending = !!idle;
		duplex_error(st, idle);
	}
	dev_info(audio->dev, "digital teardown ep=%u sink=%u unbind=%d idle=%d\n",
		 st->ep_idx, sink, unbind, idle);
thaw:
	/* Mixer puts resume only once nothing of the sink is left to undo. */
	if (!st->unbind_pending && !st->idle_pending) {
		mutex_lock(&audio->mixer_lock);
		audio->pb_frozen = false;
		audio->pb_level_ok = false;
		mutex_unlock(&audio->mixer_lock);
	}
	return st->stop_error;
}

/* cap_lock serializes setup, START, expiry and close. Keep failed
 * shutdown obligations pending. The diagnostic remains failed on retry.
 */
static int lga_aoc_capture_teardown(struct lga_aoc_stream *st)
{
	struct lga_aoc_audio *audio = st->audio;
	u64 begin = ktime_get_boottime_ns();
	int ret;

	cs35l43_tone_event(CS35L43_TONE_CAPTURE, 0, 0);
	if ((st->active_in_aoc || st->powered_mics) && begin >= st->zero_deadline)
		duplex_error(st, -ETIMEDOUT);
	if (atomic_read(&st->failed))
		duplex_error(st, -EIO);
	if (st->active_in_aoc) {
		struct lga_aoc_audio_hdr stop_cmd = { };

		ret = lga_aoc_audio_cmd(audio, true, LGA_AOC_CMD_IN_AP_STOP,
					&stop_cmd, sizeof(stop_cmd), NULL, 0);
		if (!ret)
			st->active_in_aoc = false;
		else if (!st->stop_error)
			st->stop_error = ret;
	}

	if (st->powered_mics) {
		ret = lga_aoc_set_mic_power(audio, st->powered_mics, false);
		if (!ret)
			st->powered_mics = 0;
		else if (!st->stop_error)
			st->stop_error = ret;
	}
	if (st->configured || st->stop_error) {
		u64 now = ktime_get_boottime_ns();

		if (now >= st->zero_deadline + 500 * NSEC_PER_MSEC)
			duplex_error(st, -ETIMEDOUT);
		dev_info(audio->dev, "duplex stop begin=%llu at=%llu limit=%llu pending=%u mics=%u rc=%d\n",
			 begin, now, st->zero_deadline + 500 * NSEC_PER_MSEC,
			 st->active_in_aoc, st->powered_mics, st->stop_error);
	}
	st->configured = false;
	if (st->stop_error)
		dev_err(audio->dev, "duplex capture failed rc=%d pending=%u mics=%u\n",
			st->stop_error, st->active_in_aoc, st->powered_mics);
	return st->stop_error;
}

static void duplex_expire(struct work_struct *work)
{
	struct lga_aoc_stream *st = container_of(to_delayed_work(work),
						 struct lga_aoc_stream, expire);
	bool xrun;

	scoped_guard(mutex, &st->cap_lock) {
		if (!st->active_in_aoc && !st->powered_mics)
			return;
		atomic_set(&st->failed, 1);
		xrun = atomic_xchg(&st->running, 0);
		duplex_error(st, -ETIMEDOUT);
		lga_aoc_capture_teardown(st);
	}
	/* Trigger takes the stream lock before cap_lock. Never invert it. */
	if (xrun)
		snd_pcm_stop_xrun(st->substream);
	wake_up(&st->pump_wq);
}

static bool duplex_fresh(struct lga_aoc_stream *cap)
{
	u64 last = atomic64_read(&cap->progress);
	u64 now = ktime_get_boottime_ns();

	return !atomic_read(&cap->failed) && atomic_read(&cap->running) && last && now >= last &&
	       now - last < 25 * NSEC_PER_MSEC && now < cap->zero_deadline;
}

static bool duplex_progress(struct lga_aoc_stream *st, u64 now, bool data)
{
	u64 last = atomic64_read(&st->progress);

	if (atomic_read(&st->failed) || now >= st->zero_deadline ||
	    (!last && now >= st->first_deadline) ||
	    (last && (now < last || now - last >= 25 * NSEC_PER_MSEC)))
		return false;
	if (data)
		atomic64_set(&st->progress, now);
	return true;
}

static int lga_aoc_playback_setup(struct lga_aoc_stream *st,
				  struct snd_pcm_runtime *runtime)
{
	struct lga_aoc_audio *audio = st->audio;
	struct lga_aoc_cmd_out_ep_setup ep_cmd = { };
	u8 sr_code, bits_code, sink;
	u32 vol;
	int ret;

	ret = lga_aoc_encode_rate(runtime->rate, &sr_code);
	if (ret)
		return ret;
	ret = lga_aoc_encode_bits(runtime->format, &bits_code);
	if (ret)
		return ret;

	mutex_lock(&audio->mixer_lock);
	sink = audio->pb_route;
	vol = audio->pb_unmuted ? audio->pb_volume : 0;
	audio->pb_frozen = true;
	audio->pb_level_ok = false;
	mutex_unlock(&audio->mixer_lock);

	ep_cmd.address = 0;
	ep_cmd.watermark = cpu_to_le32(LGA_AOC_EP_DEFAULT_WATERMARK);
	ep_cmd.length = 0;
	ep_cmd.meta.chan = runtime->channels;
	ep_cmd.meta.bits = bits_code;
	ep_cmd.meta.sr = sr_code;
	ep_cmd.meta.format = LGA_AOC_FMT_FIXED_POINT;
	ep_cmd.meta.offset = 0;
	ep_cmd.channel = st->ep_idx;
	ep_cmd.wraparound = 1;
	ep_cmd.mode = LGA_AOC_EP_MODE_PLAYBACK;

	ret = lga_aoc_audio_cmd(audio, false, LGA_AOC_CMD_OUT_EP_SETUP,
				&ep_cmd, sizeof(ep_cmd), NULL, 0);
	if (ret < 0)
		return ret;

	if (ep_setup2) {
		struct lga_aoc_cmd_out_ep_setup2 ep2_cmd = {
			.channel = st->ep_idx,
			.buffer_size = cpu_to_le32(snd_pcm_lib_buffer_bytes(st->substream)),
			.period_size = cpu_to_le32(snd_pcm_lib_period_bytes(st->substream)),
			.mode = LGA_AOC_EP_MODE_PLAYBACK,
		};
		int rc2;

		rc2 = lga_aoc_audio_cmd(audio, false, LGA_AOC_CMD_OUT_EP_SETUP2,
					&ep2_cmd, sizeof(ep2_cmd), NULL, 0);
		if (rc2 < 0)
			dev_info(audio->dev,
				 "optional OUT_EP_SETUP2 returned %d; continuing\n",
				 rc2);
	}

	if (sink < LGA_AOC_SINK_NONE) {
		struct lga_aoc_cmd_out_sink2 sink_cmd = {
			.sink = sink,
			.mode = LGA_AOC_SINK_MODE_ACTIVE,
			.timestamping = 0,
		};
		struct lga_aoc_cmd_out_bind2 bind_cmd = {
			.src = st->ep_idx,
			.dst = sink,
			.bind = 1,
		};

		st->pending_sink = sink;
		st->idle_pending = true;
		ret = lga_aoc_audio_cmd(audio, false, LGA_AOC_CMD_OUT_SINK2,
					&sink_cmd, sizeof(sink_cmd), NULL, 0);
		if (!ret) {
			st->unbind_pending = true;
			ret = lga_aoc_audio_cmd(audio, false, LGA_AOC_CMD_OUT_BIND2,
						&bind_cmd, sizeof(bind_cmd), NULL, 0);
		}
		if (ret) {
			duplex_error(st, ret);
			return lga_aoc_playback_teardown(st);
		}

		/* An unconfirmed level fails the stream; nothing is retried. */
		ret = lga_aoc_set_volume_hw(audio, st->ep_idx, sink, vol);
		if (ret) {
			duplex_error(st, ret);
			return lga_aoc_playback_teardown(st);
		}
	}

	mutex_lock(&audio->mixer_lock);
	st->bound_sink = sink;
	st->configured = true;
	audio->pb_level_ok = sink < LGA_AOC_SINK_NONE && vol == LGA_AOC_PB_VOL_MAX;
	mutex_unlock(&audio->mixer_lock);
	return 0;
}

static void lga_aoc_capture_cfg(struct lga_aoc_stream *st,
				struct snd_pcm_runtime *runtime,
				struct lga_aoc_cap_cfg *cfg)
{
	struct lga_aoc_audio *audio = st->audio;

	memset(cfg, 0, sizeof(*cfg));
	cfg->rate = runtime->rate;
	cfg->channels = runtime->channels;
	cfg->format = runtime->format;
	cfg->buffer_bytes = snd_pcm_lib_buffer_bytes(st->substream);
	cfg->period_bytes = snd_pcm_lib_period_bytes(st->substream);
	mutex_lock(&audio->mixer_lock);
	cfg->cap_src = audio->cap_src;
	cfg->mic_mask = audio->mic_mask;
	mutex_unlock(&audio->mixer_lock);
}

/* Drop what the uplink ring holds from before this start. */
static int lga_aoc_capture_flush(struct lga_aoc_stream *st)
{
	struct lga_aoc_audio *audio = st->audio;
	ssize_t nread;
	int i;

	for (i = 0; i < LGA_AOC_CAPTURE_FLUSH_LIMIT; i++) {
		nread = lga_aoc_ipc_read(audio->aoc_dev, st->svc.index,
					 st->scratch,
					 LGA_AOC_AUDIO_PUMP_CHUNK_MAX);
		memzero_explicit(st->scratch, LGA_AOC_AUDIO_PUMP_CHUNK_MAX);
		if (nread == -EAGAIN || !nread)	/* empty */
			break;
		if (nread < 0) {
			dev_warn(audio->dev, "uplink flush failed: %zd\n",
				 nread);
			return nread;
		}
	}
	return i == LGA_AOC_CAPTURE_FLUSH_LIMIT ? -EOVERFLOW : 0;
}

static int lga_aoc_capture_setup(struct lga_aoc_stream *st,
				 struct snd_pcm_runtime *runtime)
{
	struct lga_aoc_audio *audio = st->audio;
	struct lga_aoc_cmd_in_mic_params params_cmd = { };
	struct lga_aoc_cmd_in_ap_start start_cmd = { };
	u8 sr_code, bits_code, cap_src, mic_mask;
	u8 i, slot = 0;
	int ret;

	ret = lga_aoc_encode_rate(runtime->rate, &sr_code);
	if (ret)
		return ret;
	ret = lga_aoc_encode_bits(runtime->format, &bits_code);
	if (ret)
		return ret;

	mutex_lock(&audio->mixer_lock);
	cap_src = audio->cap_src;
	mic_mask = audio->mic_mask;
	mutex_unlock(&audio->mixer_lock);

	if (cap_src || mic_mask != 7 || !ep_setup2)
		return -EINVAL;
	ret = lga_aoc_set_mic_power(audio, mic_mask, true);
	if (ret)
		goto err_mics;

	params_cmd.meta.chan = runtime->channels;
	params_cmd.meta.bits = bits_code;
	params_cmd.meta.sr = sr_code;
	params_cmd.meta.format = LGA_AOC_FMT_FIXED_POINT;
	params_cmd.meta.offset = 0;
	params_cmd.pdm_mask = cap_src == 0 ? mic_mask : 0;
	params_cmd.period_ms = 10;
	params_cmd.num_periods = 4;
	memset(params_cmd.interleaving, LGA_AOC_PDM_SLOT_UNUSED,
	       sizeof(params_cmd.interleaving));
	for (i = 0; i < LGA_AOC_PDM_MAX_MICS && slot < LGA_AOC_PDM_SLOTS; i++) {
		if (params_cmd.pdm_mask & BIT(i))
			params_cmd.interleaving[slot++] = i;
	}
	params_cmd.sample_rate = sr_code;
	params_cmd.mic_process_index = LGA_AOC_MIC_PROC_RAW;

	/*
	 * The vendor driver's prepare: IN_MIC_SET_PARAMS 224, then
	 * IN_MIC_SET_PARAMS2 359 on channel UC_AUDIO_RECORD, then the PDM
	 * list (IN_SET_PARAM 233, the same interleaving bytes as 224), then
	 * IN_AP_START 208, then the uplink ring is flushed. The trigger only
	 * sends IN_MIC_START_DATA 293; IN_AP_STOP 209 follows at close.
	 */
	ret = lga_aoc_audio_cmd(audio, true, LGA_AOC_CMD_IN_MIC_SET_PARAMS,
				&params_cmd, sizeof(params_cmd), NULL, 0);
	if (ret < 0)
		goto err_mics;

	if (ep_setup2) {
		struct lga_aoc_cmd_in_mic_params2 p2_cmd = {
			.channel = LGA_AOC_UC_AUDIO_RECORD,
			.buffer_size = cpu_to_le32(snd_pcm_lib_buffer_bytes(st->substream)),
			.period_size = cpu_to_le32(snd_pcm_lib_period_bytes(st->substream)),
		};

		ret = lga_aoc_audio_cmd(audio, true,
					LGA_AOC_CMD_IN_MIC_SET_PARAMS2,
					&p2_cmd, sizeof(p2_cmd), NULL, 0);
		if (ret < 0)
			goto err_mics;
	}

	if (cap_src == 0) {
		struct lga_aoc_cmd_in_param list_cmd = {
			.block = LGA_AOC_IN_BLOCK_MIC,
			.component = 0,
			.key = cpu_to_le32(LGA_AOC_IN_KEY_PDM_LIST),
		};

		static_assert(sizeof(list_cmd.val) ==
			      sizeof(params_cmd.interleaving));
		memcpy(&list_cmd.val, params_cmd.interleaving,
		       sizeof(list_cmd.val));
		ret = lga_aoc_audio_cmd(audio, true, LGA_AOC_CMD_IN_SET_PARAM,
					&list_cmd, sizeof(list_cmd), NULL, 0);
		if (ret < 0)
			goto err_mics;
	}

	st->active_in_aoc = true; /* TX may take effect even if RX fails. */
	start_cmd.mic_input_source = lga_aoc_cap_src_to_fw(cap_src);
	ret = lga_aoc_audio_cmd(audio, true, LGA_AOC_CMD_IN_AP_START,
				&start_cmd, sizeof(start_cmd), NULL, 0);
	if (ret < 0)
		goto err_mics;
	st->cap_builtin_mic = cap_src == 0;
	lga_aoc_capture_cfg(st, runtime, &st->cap_cfg);
	st->cap_cfg.cap_src = cap_src;
	st->cap_cfg.mic_mask = mic_mask;
	st->configured = true;

	return lga_aoc_capture_flush(st);

err_mics:
	return ret;
}

static u64 lga_aoc_mic_power(s64 s1, s64 s2, int f)
{
	s64 p = s1 * s1 + s2 * s2 - ((lga_aoc_tone_coef[f] * s1) >> 30) * s2;

	return p > 0 ? p : 0;
}

static void lga_aoc_mic_finish(struct lga_aoc_mic *m, enum lga_aoc_mic_verdict v,
			       enum lga_aoc_mic_reason reason)
{
	m->rec.verdict = cpu_to_le64(v);
	m->rec.reason = cpu_to_le64(reason);
	m->rec.frames = cpu_to_le64(m->frames);
	m->done = true;
}

/* a * ka >= b * kb, exact. */
static bool lga_aoc_mic_ge(u64 a, u32 ka, u64 b, u32 kb)
{
	return (u128)a * ka >= (u128)b * kb;
}

/*
 * Channel 0 is the fixed indicator. All four blocks need positive 1 kHz
 * power, 20 dB over the reference and 10 dB over both side bands. A
 * reference without 1 kHz power in either half gives no result.
 */
static void lga_aoc_mic_verdict(struct lga_aoc_mic *m)
{
	u64 ref = le64_to_cpu(m->rec.ref[0][1]);
	u64 old = le64_to_cpu(m->rec.half[0][0]), new = le64_to_cpu(m->rec.half[0][1]);
	int b;

	if (m->clipped)
		return lga_aoc_mic_finish(m, LGA_AOC_MIC_OPEN, LGA_AOC_MIC_CLIPPED);
	if (!ref || !old || !new)
		return lga_aoc_mic_finish(m, LGA_AOC_MIC_OPEN, LGA_AOC_MIC_SILENT);
	/* Drift over 6 dB (10^0.6 = 3.981) between the halves: not quiet. */
	if (!lga_aoc_mic_ge(min(old, new), 3981, max(old, new), 1000))
		return lga_aoc_mic_finish(m, LGA_AOC_MIC_OPEN, LGA_AOC_MIC_DRIFT);
	for (b = 0; b < LGA_AOC_MIC_BLOCKS; b++) {
		const u64 *p = m->power[b][0];

		if (!p[1] || !lga_aoc_mic_ge(p[1], 1, ref, 100) ||
		    !lga_aoc_mic_ge(p[1], 1, max(p[0], p[2]), 10))
			return lga_aoc_mic_finish(m, LGA_AOC_MIC_STOP, LGA_AOC_MIC_OK);
	}
	lga_aoc_mic_finish(m, LGA_AOC_MIC_PASS, LGA_AOC_MIC_OK);
}

/* The tone starts: freeze the reference, begin the four tone blocks. */
static void lga_aoc_mic_start(struct lga_aoc_mic *m, u64 start, u64 delivery)
{
	u64 sum[2][3] = {}, half[2][2] = {};
	u32 nonzero = 0, clipped = 0;
	int i, c, f;

	m->rec.start_ns = cpu_to_le64(start);
	m->rec.delivery_ns = cpu_to_le64(delivery);
	m->rec.start_frame = cpu_to_le64(m->frames);
	if (m->ring_count < LGA_AOC_MIC_REF)
		return lga_aoc_mic_finish(m, LGA_AOC_MIC_OPEN, LGA_AOC_MIC_SHORT);
	/* The ring head is the oldest of the last twenty blocks. */
	for (i = 0; i < LGA_AOC_MIC_REF; i++) {
		unsigned int r = (m->ring_head + i) % LGA_AOC_MIC_REF;

		for (c = 0; c < 2; c++) {
			for (f = 0; f < 3; f++)
				sum[c][f] += m->ring[r][c][f];
			half[c][i >= LGA_AOC_MIC_REF / 2] += m->ring[r][c][1];
		}
		nonzero += m->ring_nonzero[r];
		clipped += m->ring_clipped[r];
	}
	for (c = 0; c < 2; c++) {
		for (f = 0; f < 3; f++)
			m->rec.ref[c][f] = cpu_to_le64(div_u64(sum[c][f], LGA_AOC_MIC_REF));
		for (i = 0; i < 2; i++)
			m->rec.half[c][i] = cpu_to_le64(div_u64(half[c][i], LGA_AOC_MIC_REF / 2));
	}
	m->nonzero = nonzero;
	m->clipped = clipped;
	if (!nonzero)
		return lga_aoc_mic_finish(m, LGA_AOC_MIC_OPEN, LGA_AOC_MIC_SILENT);
	memset(m->s1, 0, sizeof(m->s1));
	memset(m->s2, 0, sizeof(m->s2));
	m->pos = 0;
	m->tone = true;
}

/* Feed interleaved stereo S16 frames. Called only by the capture pump. */
static void lga_aoc_mic_feed(struct lga_aoc_mic *m, const s16 *x, size_t frames)
{
	int c, f;

	for (; frames && !m->done; frames--, x += 2) {
		unsigned int i = m->pos;
		u32 w = lga_aoc_tone_hann[i < LGA_AOC_TONE_WINDOW / 2 ? i :
					  LGA_AOC_TONE_WINDOW - 1 - i];

		for (c = 0; c < 2; c++) {
			s64 v = ((s64)x[c] * w + (1 << 15)) >> 16;

			if (!c && x[c])
				m->nonzero++;
			if (x[c] >= S16_MAX || x[c] <= -S16_MAX)
				m->clipped++;
			for (f = 0; f < 3; f++) {
				s64 s0 = v + ((lga_aoc_tone_coef[f] * m->s1[c][f]) >> 30) -
					 m->s2[c][f];

				m->s2[c][f] = m->s1[c][f];
				m->s1[c][f] = s0;
			}
		}
		m->frames++;
		if (++m->pos < LGA_AOC_TONE_WINDOW)
			continue;

		m->pos = 0;
		if (m->tone) {
			for (c = 0; c < 2; c++)
				for (f = 0; f < 3; f++) {
					m->power[m->block][c][f] = lga_aoc_mic_power(m->s1[c][f],
										    m->s2[c][f], f);
					m->rec.block[c][m->block][f] =
						cpu_to_le64(m->power[m->block][c][f]);
				}
			if (++m->block == LGA_AOC_MIC_BLOCKS) {
				m->rec.nonzero = cpu_to_le64(m->nonzero);
				m->rec.clipped = cpu_to_le64(m->clipped);
				lga_aoc_mic_verdict(m);
			}
		} else {
			unsigned int r = m->ring_head;

			for (c = 0; c < 2; c++)
				for (f = 0; f < 3; f++)
					m->ring[r][c][f] = lga_aoc_mic_power(m->s1[c][f],
									     m->s2[c][f], f);
			m->ring_nonzero[r] = m->nonzero;
			m->ring_clipped[r] = m->clipped;
			m->nonzero = 0;
			m->clipped = 0;
			m->ring_head = (r + 1) % LGA_AOC_MIC_REF;
			if (m->ring_count < LGA_AOC_MIC_REF)
				m->ring_count++;
		}
		memset(m->s1, 0, sizeof(m->s1));
		memset(m->s2, 0, sizeof(m->s2));
	}
}

/*
 * The pointer can represent less than one turn. A full buffer between
 * observations would alias to no progress at all. Do not invent period
 * interrupts to reconstruct the missing positions.
 */
static int lga_aoc_update_playback(struct lga_aoc_stream *st, u32 rd, u64 before)
{
	struct snd_pcm_substream *sub = st->substream;
	struct snd_pcm_runtime *runtime = sub->runtime;
	size_t buffer = snd_pcm_lib_buffer_bytes(sub);
	snd_pcm_uframes_t hw, frame;
	u32 delta = rd - st->rd_last;
	size_t unseen;
	u64 periods;
	u32 pos;

	guard(pcm_stream_lock)(sub);
	if (!atomic_read(&st->running))
		return 0;
	/* The position pump polls even when the writer and mailbox fall silent. */
	if (!duplex_fresh(&st->audio->cap) ||
	    ktime_get_boottime_ns() >= st->zero_deadline)
		return -ETIMEDOUT;

	/*
	 * A previous partial period may still be invisible to ALSA,
	 * or a status query may already have picked it up. Count from
	 * the last position ALSA actually saw, not the last mailbox.
	 */
	hw = runtime->status->hw_ptr % runtime->buffer_size;
	unseen = atomic_read(&st->xfer_pos) + buffer - frames_to_bytes(runtime, hw);
	if (unseen >= buffer)
		unseen -= buffer;
	if (delta >= buffer - unseen)
		return -EPIPE;

	if (delta % 4 || st->consumed + delta > st->zero_bytes)
		return -EIO;
	st->consumed += delta;
	duplex_log(st, 1, before, st->consumed);
	if (cs35l43_tone_event(CS35L43_TONE_READ, before, st->consumed / 4) < 0)
		return -EPIPE;
	if (st->tone_base && st->consumed >= st->tone_base &&
	    !atomic64_read(&st->audio->tone_start))
		atomic64_set_release(&st->audio->tone_start, ktime_get_boottime_ns());
	st->rd_last = rd;
	div_u64_rem(st->consumed, buffer, &pos);
	atomic_set(&st->xfer_pos, pos);
	periods = div_u64(st->consumed, snd_pcm_lib_period_bytes(sub));

	/* The final fragment of a drain may not cross a period boundary. */
	frame = bytes_to_frames(runtime, pos);
	if (periods != st->period_seen ||
	    (runtime->state == SNDRV_PCM_STATE_DRAINING &&
	     runtime->control->appl_ptr % runtime->buffer_size == frame &&
	     hw != frame)) {
		st->period_seen = periods;
		snd_pcm_period_elapsed_under_stream_lock(sub);
	}

	return 0;
}

/*
 * The playback position, as the vendor driver's EP interrupt keeps it: wait
 * for the ring's mailbox (or 10 ms, the vendor timer), read how many bytes
 * the AoC has consumed from the EP ring since prepare, and report each
 * completed period. The position is consumption by the AoC, not the
 * transfer into the ring. Only committed frames reach the ring.
 */
static int lga_aoc_playback_pos(void *data)
{
	struct lga_aoc_stream *st = data;
	struct lga_aoc_audio *audio = st->audio;
	unsigned long poll = msecs_to_jiffies(LGA_AOC_PB_POLL_MS);

	while (!kthread_should_stop()) {
		wait_event_interruptible(st->pump_wq,
					 kthread_should_stop() ||
					 atomic_read(&st->running));

		while (!kthread_should_stop() && atomic_read(&st->running)) {
			struct snd_pcm_substream *sub = st->substream;
			u64 before;
			u32 rd;
			int ret;

			ret = lga_aoc_mbox_wait(audio->aoc_dev,
						st->svc.mbox_index,
						&st->mbox_seen, poll);
			if (ret == -EINVAL) {
				/* No mailbox: the timer alone. */
				schedule_timeout_interruptible(poll);
				ret = 0;
			}

			atomic_set(&st->in_pump, 1);
			/* Pairs with smp_mb() in hw_free/prepare */
			smp_mb();
			if (!atomic_read(&st->running) || !sub || !sub->runtime) {
				atomic_set_release(&st->in_pump, 0);
				wake_up(&st->idle_wq);
				break;
			}

			before = ktime_get_boottime_ns();
			if (ret >= 0)
				ret = lga_aoc_ipc_ring_read_count(audio->aoc_dev,
								  st->svc.index,
								  LGA_AOC_DIR_DOWN,
								  &rd);
			if (!ret)
				ret = lga_aoc_update_playback(st, rd, before);
			if (ret < 0 && atomic_read(&st->running)) {
				dev_err_ratelimited(audio->dev,
						    "lost playback position: %d\n", ret);
				WRITE_ONCE(st->overflow_error, true);
				snd_pcm_stop_xrun(sub);
			}

			atomic_set_release(&st->in_pump, 0);
			wake_up(&st->idle_wq);
		}
	}

	return 0;
}

/*
 * Called only for accepted deliveries. A chunk whose read began before the
 * EP1 counter reached the tone still belongs to the reference. The tone
 * blocks start with the first chunk whose read began at or after it, and
 * only if that read began within 10 ms, the microphone delivery bound.
 */
static void lga_aoc_mic_deliver(struct lga_aoc_audio *audio, struct snd_pcm_runtime *rt,
				const void *data, size_t bytes, u64 before)
{
	struct lga_aoc_mic *m = &audio->mic;
	u64 start;

	if (m->done)
		return;
	if (rt->format != SNDRV_PCM_FORMAT_S16_LE || rt->channels != 2 || rt->rate != 48000)
		return lga_aoc_mic_finish(m, LGA_AOC_MIC_OPEN, LGA_AOC_MIC_FORMAT);
	start = atomic64_read_acquire(&audio->tone_start);
	if (start && !m->tone && before >= start) {
		if (before - start >= 10 * NSEC_PER_MSEC) {
			m->rec.start_ns = cpu_to_le64(start);
			m->rec.delivery_ns = cpu_to_le64(before);
			return lga_aoc_mic_finish(m, LGA_AOC_MIC_OPEN, LGA_AOC_MIC_TIMING);
		}
		lga_aoc_mic_start(m, start, before);
		if (m->done)
			return;
	}
	lga_aoc_mic_feed(m, data, bytes / 4);
}

static int lga_aoc_capture_pump(void *data)
{
	struct lga_aoc_stream *st = data;
	struct lga_aoc_audio *audio = st->audio;
	size_t ring_cap;

	ring_cap = min_t(size_t, LGA_AOC_AUDIO_PUMP_CHUNK_MAX,
			 max_t(size_t, st->svc.up_size / 4, 256));

	while (!kthread_should_stop()) {
		wait_event_interruptible(st->pump_wq,
					 kthread_should_stop() ||
					 atomic_read(&st->running));

		while (!kthread_should_stop() && atomic_read_acquire(&st->running)) {
			struct snd_pcm_substream *sub = st->substream;
			struct snd_pcm_runtime *rt;
			size_t buf_bytes, period_bytes, pos, chunk;
			bool accepted, empty = false;
			u64 before;
			ssize_t nread;

			atomic_set(&st->in_pump, 1);
			/* Pairs with smp_mb() in hw_free/prepare */
			smp_mb();
			if (!atomic_read(&st->running) || !sub || !sub->runtime ||
			    !sub->runtime->dma_area) {
				atomic_set_release(&st->in_pump, 0);
				wake_up(&st->idle_wq);
				break;
			}

			rt = sub->runtime;
			buf_bytes = snd_pcm_lib_buffer_bytes(sub);
			period_bytes = snd_pcm_lib_period_bytes(sub);
			pos = atomic_read(&st->xfer_pos);
			if (!buf_bytes || !period_bytes || pos >= buf_bytes) {
				atomic_set_release(&st->in_pump, 0);
				wake_up(&st->idle_wq);
				break;
			}

			chunk = min_t(size_t, ring_cap, buf_bytes - pos);
			chunk = min_t(size_t, chunk,
				      period_bytes - (st->period_accum % period_bytes));

			/*
			 * Never block on the AoC's shared IPC wait queue: its
			 * wake-ups vary with other services' traffic, and a late
			 * wake delays the PDM progress past the tone watch's
			 * 10 ms. Read without waiting and poll the ring instead;
			 * each attempt is stamped before it reads.
			 */
			before = ktime_get_boottime_ns();
			nread = lga_aoc_ipc_read(audio->aoc_dev, st->svc.index,
						 st->scratch, chunk);
			accepted = nread > 0 && nread <= chunk && !(nread % 4) &&
				   duplex_progress(st, ktime_get_boottime_ns(), true);
			if (accepted)
				lga_aoc_mic_deliver(audio, rt, st->scratch, nread, before);
			memzero_explicit(st->scratch, LGA_AOC_AUDIO_PUMP_CHUNK_MAX);
			if (accepted) {
				memset(rt->dma_area + pos, 0, nread);
				st->zero_bytes += nread;
				duplex_log(st, 3, before, st->zero_bytes);
				if (cs35l43_tone_event(CS35L43_TONE_PDM, before, st->zero_bytes / 4) < 0) {
					atomic_set(&st->failed, 1);
					mod_delayed_work(system_wq, &st->expire, 0);
				}
				pos = (pos + nread) % buf_bytes;
				atomic_set(&st->xfer_pos, pos);
				st->period_accum += nread;
				if (st->period_accum >= period_bytes) {
					st->period_accum -= period_bytes;
					if (atomic_read(&st->running))
						snd_pcm_period_elapsed(sub);
				}
			} else if (nread == -EAGAIN &&
				   duplex_progress(st, ktime_get_boottime_ns(), false)) {
				empty = true;
			} else if (atomic_read(&st->running)) {
				atomic_set(&st->failed, 1);
				mod_delayed_work(system_wq, &st->expire, 0);
			}

			atomic_set_release(&st->in_pump, 0);
			wake_up(&st->idle_wq);
			/*
			 * A failure is sticky for the open stream: park until
			 * pcm_close stops the thread (kthread_stop wakes it), so
			 * the pump neither spins on an empty ring nor restarts.
			 * running stays as it is for the expire work and XRUN.
			 */
			if (atomic_read(&st->failed)) {
				while (!kthread_should_stop())
					wait_event_interruptible(st->pump_wq,
								 kthread_should_stop());
				break;
			}
			/* Sleep outside in_pump: hw_free and prepare do not wait on it. */
			if (empty)
				usleep_range(LGA_AOC_AUDIO_CAP_POLL_MIN_US,
					     LGA_AOC_AUDIO_CAP_POLL_MAX_US);
		}
	}

	return 0;
}

static struct lga_aoc_audio *
lga_aoc_comp_to_audio(struct snd_soc_component *component)
{
	return snd_soc_card_get_drvdata(component->card);
}

static struct lga_aoc_stream *
lga_aoc_substream_to_stream(struct lga_aoc_audio *audio,
			    struct snd_pcm_substream *substream)
{
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		return &audio->pb;
	return &audio->cap;
}

static int lga_aoc_pcm_new(struct snd_soc_component *component,
			   struct snd_soc_pcm_runtime *rtd)
{
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_VMALLOC, NULL,
				       LGA_AOC_AUDIO_PCM_BUF_MAX,
				       LGA_AOC_AUDIO_PCM_BUF_MAX);
	return 0;
}

/* Per-run state only. Errors and shutdown obligations are never reset. */
static void lga_aoc_run_reset_stream(struct lga_aoc_stream *st)
{
	st->overflow_error = false;
	atomic64_set(&st->progress, 0);
	st->first_deadline = 0;
	st->zero_started = false;
	st->zero_deadline = 0;
	st->zero_bytes = 0;
	st->prefill_sent = false;
	st->tone_base = 0;
}

static bool lga_aoc_run_clean(const struct lga_aoc_stream *st)
{
	return !st->stop_error && !atomic_read(&st->failed) && !st->overflow_error &&
	       !st->active_in_aoc && !st->powered_mics && !st->unbind_pending &&
	       !st->idle_pending;
}

static int lga_aoc_run_join(struct lga_aoc_audio *audio, struct lga_aoc_stream *st)
{
	guard(mutex)(&audio->run_lock);
	if (audio->sleep_prepared)
		return -EBUSY;
	switch (audio->run_state) {
	case LGA_AOC_RUN_FAILED:
		return -EIO;
	case LGA_AOC_RUN_DONE:
		return -EBUSY;
	case LGA_AOC_RUN_IDLE:
		if (!lga_aoc_run_clean(&audio->pb) || !lga_aoc_run_clean(&audio->cap)) {
			audio->run_state = LGA_AOC_RUN_FAILED;
			return -EIO;
		}
		if (audio->armed_run != audio->run + 1 ||
		    ktime_get_boottime_ns() >= audio->arm_deadline) {
			audio->armed_run = 0;
			audio->run_state = LGA_AOC_RUN_PROBE;
			st->probe = true;
			break;
		}
		audio->armed_run = 0;
		lga_aoc_run_reset_stream(&audio->pb);
		lga_aoc_run_reset_stream(&audio->cap);
		scoped_guard(spinlock, &audio->event_lock) {
			audio->count = 0;
			audio->overflow = false;
		}
		atomic64_set(&audio->tone_start, 0);
		memset(&audio->mic, 0, sizeof(audio->mic));
		/* Both pumps of the last run were joined at their close. */
		cs35l43_tone_event(CS35L43_TONE_BEGIN, 0, 0);
		audio->run++;
		audio->run_state = LGA_AOC_RUN_ACTIVE;
		break;
	case LGA_AOC_RUN_PROBE:
		st->probe = true;
		break;
	case LGA_AOC_RUN_ACTIVE:
		/* One playback and one capture per run, each opened once. */
		if (st->zero_started || st->substream)
			return -EPERM;
		break;
	}
	audio->run_open++;
	return 0;
}

static void lga_aoc_run_leave(struct lga_aoc_audio *audio, struct lga_aoc_stream *st)
{
	guard(mutex)(&audio->run_lock);
	st->probe = false;
	if (WARN_ON(!audio->run_open) || --audio->run_open)
		return;
	if (audio->run_state == LGA_AOC_RUN_PROBE) {
		/*
		 * A probe never sets up AoC state: anything left is a fault.
		 * zero_started still describes the last, consumed run.
		 */
		if (!lga_aoc_run_clean(&audio->pb) || !lga_aoc_run_clean(&audio->cap))
			audio->run_state = LGA_AOC_RUN_FAILED;
		else
			audio->run_state = LGA_AOC_RUN_IDLE;
		return;
	}
	/* A truncated trace is a lost record: no later run may hide that. */
	if (!lga_aoc_run_clean(&audio->pb) || !lga_aoc_run_clean(&audio->cap) ||
	    READ_ONCE(audio->overflow))
		audio->run_state = LGA_AOC_RUN_FAILED;
	else if (audio->pb.zero_started || audio->cap.zero_started)
		audio->run_state = LGA_AOC_RUN_DONE;
	else
		audio->run_state = LGA_AOC_RUN_IDLE;
}

static int lga_aoc_stream_open(struct lga_aoc_audio *audio, struct lga_aoc_stream *st,
				struct snd_pcm_substream *substream)
{
	struct snd_pcm_hardware hw = lga_aoc_pcm_hw;
	int (*pump_fn)(void *data);
	const char *tname;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		int ret;

		if (!st->svc.down_size)
			return -ENODEV;

		/* Keep the negotiated buffer equal to period size times count. */
		ret = snd_pcm_hw_constraint_integer(substream->runtime,
						    SNDRV_PCM_HW_PARAM_PERIODS);
		if (ret < 0)
			return ret;

		hw = lga_aoc_pb_hw;
		hw.buffer_bytes_max = min_t(size_t, hw.buffer_bytes_max,
					    st->svc.down_size);
		pump_fn = lga_aoc_playback_pos;
		tname = "lga-aoc-pb";
	} else {
		hw = lga_aoc_pb_hw;
		hw.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER;
		pump_fn = lga_aoc_capture_pump;
		tname = "lga-aoc-cap";
	}

	snd_soc_set_runtime_hwparams(substream, &hw);

	atomic_set(&st->running, 0);
	atomic_set(&st->in_pump, 0);
	atomic_set(&st->xfer_pos, 0);
	st->period_accum = 0;
	st->substream = substream;

	st->pump_task = kthread_run(pump_fn, st, "%s", tname);
	if (IS_ERR(st->pump_task)) {
		int err = PTR_ERR(st->pump_task);

		st->pump_task = NULL;
		st->substream = NULL;
		return err;
	}

	return 0;
}

static int lga_aoc_pcm_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct lga_aoc_stream *st = lga_aoc_substream_to_stream(audio, substream);
	int ret;

	if (!audio->use_dpcm || (st == &audio->pb && st->ep_idx != 1))
		return -EPERM;
	if (!st->available || !lga_aoc_is_online(audio->aoc_dev))
		return -ENODEV;

	ret = lga_aoc_run_join(audio, st);
	if (ret)
		return ret;
	ret = lga_aoc_stream_open(audio, st, substream);
	if (ret) {
		lga_aoc_run_leave(audio, st);
		return ret;
	}
	if (!st->probe)
		duplex_log(st, DUPLEX_OPEN, ktime_get_boottime_ns(), st == &audio->cap);
	return 0;
}

static int lga_aoc_pcm_close(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct lga_aoc_stream *st = lga_aoc_substream_to_stream(audio, substream);
	int ret = 0;

	atomic_set(&st->running, 0);
	wake_up(&st->pump_wq);

	if (st->pump_task) {
		kthread_stop(st->pump_task);
		st->pump_task = NULL;
	}

	if (st->probe) {
		st->substream = NULL;
		lga_aoc_run_leave(audio, st);
		return 0;
	}
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = lga_aoc_playback_teardown(st);
		duplex_error(st, ret);
	} else {
		cancel_delayed_work_sync(&st->expire);
		scoped_guard(mutex, &st->cap_lock)
			ret = lga_aoc_capture_teardown(st);
		memzero_explicit(st->scratch, LGA_AOC_AUDIO_PUMP_CHUNK_MAX);
	}
	st->substream = NULL;
	duplex_log(st, DUPLEX_CLOSE, ktime_get_boottime_ns(), st == &audio->cap);
	lga_aoc_run_leave(audio, st);
	return ret;
}

static int lga_aoc_pcm_hw_free(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct lga_aoc_stream *st = lga_aoc_substream_to_stream(audio, substream);

	atomic_set(&st->running, 0);
	/* Pairs with smp_mb() in pump threads */
	smp_mb();
	wake_up(&st->pump_wq);
	wait_event(st->idle_wq, !atomic_read_acquire(&st->in_pump));

	if (st->probe)
		return 0;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		return lga_aoc_playback_teardown(st);

	guard(mutex)(&st->cap_lock);
	return lga_aoc_capture_teardown(st);
}

/*
 * A second prepare of the capture in the same run. alsa-lib prepares in
 * snd_pcm_hw_params() and PipeWire prepares again before its start.
 * Before IN_MIC_START_DATA that changes nothing: no AoC command, no flush,
 * the deadline and the expire work stay as they are, as long as the
 * capture still runs exactly as it was set up and its deadline is open.
 * Any other second prepare (after the start it would restart the capture;
 * before it, ALSA would keep the stream PREPARED for a start that checks
 * less than this) fails the run and tears the capture down, for good.
 */
static int lga_aoc_capture_reprepare(struct lga_aoc_stream *st,
				     struct snd_pcm_substream *substream)
{
	struct lga_aoc_cap_cfg cfg;

	lockdep_assert_held(&st->cap_lock);
	if (!st->prefill_sent && st->substream == substream && st->configured &&
	    st->active_in_aoc && !st->stop_error && !atomic_read(&st->failed) &&
	    !st->overflow_error && st->powered_mics == st->cap_cfg.mic_mask) {
		/* Both sides are cleared in full first, so memcmp sees no padding. */
		lga_aoc_capture_cfg(st, substream->runtime, &cfg);
		if (!memcmp(&cfg, &st->cap_cfg, sizeof(cfg)) &&
		    ktime_get_boottime_ns() < st->zero_deadline)
			return 0;
	}
	atomic_set(&st->failed, 1);
	if (!st->stop_error)
		st->stop_error = -EPERM;
	lga_aoc_capture_teardown(st);
	return -EPERM;
}

static int lga_aoc_pcm_prepare(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct lga_aoc_stream *st = lga_aoc_substream_to_stream(audio, substream);

	atomic_set(&st->running, 0);
	/* Pairs with smp_mb() in pump threads */
	smp_mb();
	wake_up(&st->pump_wq);
	wait_event(st->idle_wq, !atomic_read_acquire(&st->in_pump));

	atomic_set(&st->xfer_pos, 0);
	st->period_accum = 0;

	/* A probe opens and prepares only: no AoC command. */
	if (st->probe)
		return 0;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		int ret;

		if (st->zero_started)
			return -EPERM;
		ret = lga_aoc_playback_teardown(st);

		if (ret)
			return ret;
		/*
		 * As the vendor prepare: move the ring's writer to its start
		 * (the source is off), set the EP up, then take the ring's
		 * read counter as the base of the position. The vendor code
		 * does not check the ring afterwards; require it empty, so
		 * that no frame of an earlier stream is played and every
		 * committed frame fits.
		 */
		ret = lga_aoc_ipc_ring_reset_writer(audio->aoc_dev,
						    st->svc.index);
		if (ret)
			return ret;
		ret = lga_aoc_playback_setup(st, substream->runtime);
		if (ret)
			return ret;
		if (lga_aoc_ipc_tx_pending(audio->aoc_dev, st->svc.index)) {
			dev_err(audio->dev, "EP ring not empty after setup\n");
			return -EIO;
		}
		ret = lga_aoc_ipc_ring_read_count(audio->aoc_dev, st->svc.index,
						  LGA_AOC_DIR_DOWN, &st->rd_last);
		if (ret)
			return ret;

		st->writer = NULL;
		st->prefill_sent = false;
		st->consumed = 0;
		st->period_seen = 0;
		return 0;
	}

	guard(mutex)(&st->cap_lock);
	if (st->zero_started)
		return lga_aoc_capture_reprepare(st, substream);
	st->zero_started = true;
	st->zero_deadline = ktime_get_boottime_ns() + 4500 * NSEC_PER_MSEC;
	cs35l43_tone_event(CS35L43_TONE_CAPTURE, 0, st->zero_deadline);
	schedule_delayed_work(&st->expire, msecs_to_jiffies(4500));
	st->stop_error = lga_aoc_capture_setup(st, substream->runtime);
	if (!st->stop_error && ktime_get_boottime_ns() >= st->zero_deadline)
		st->stop_error = -ETIMEDOUT;
	if (st->stop_error)
		return lga_aoc_capture_teardown(st);
	return 0;
}

/* One period of the fixed tone from frame @first; zeros after its end. */
static void lga_aoc_tone_render(s16 *buf, unsigned int first)
{
	unsigned int i;

	for (i = 0; i < CS35L43_TONE_PERIOD; i++) {
		unsigned int n = first + i;
		s32 v = 0;

		if (n < CS35L43_TONE_FRAMES) {
			v = lga_aoc_tone_sine[n % 48];
			if (n < LGA_AOC_TONE_RAMP)
				v = (v * lga_aoc_tone_ramp[n]) >> 15;
			else if (n >= CS35L43_TONE_FRAMES - LGA_AOC_TONE_RAMP)
				v = (v * lga_aoc_tone_ramp[CS35L43_TONE_FRAMES - 1 - n]) >> 15;
		}
		buf[2 * i] = v;
		buf[2 * i + 1] = v;
	}
}

/*
 * A DOWN ring write publishes the entire span or fails. The content comes
 * only from the kernel: silence, or one period of the fixed tone when the
 * codec's tone watch grants it for exactly this publication.
 */
static int lga_aoc_publish(struct lga_aoc_stream *st, size_t pos, size_t bytes)
{
	struct lga_aoc_audio *audio = st->audio;
	static const u8 silence[15360];
	const void *src = silence;
	u64 before;
	ssize_t written;
	int grant;

	if (!bytes)
		return 0;
	/* One diagnostic window of at most eight seconds, including prefill. */
	if (!st->zero_started || !duplex_fresh(&audio->cap) ||
	    ktime_get_boottime_ns() >= st->zero_deadline ||
	    bytes > 8 * 48000 * 4 - st->zero_bytes)
		return -EPIPE;
	if (pos >= sizeof(silence) || bytes > sizeof(silence) - pos ||
	    st->ep_idx != 1 || st->bound_sink != LGA_AOC_SINK_SPEAKER)
		return -EINVAL;

	/* The reservation counts as attempted even if the write fails. */
	grant = cs35l43_tone_event(CS35L43_TONE_RESERVE, 0, bytes / 4);
	if (grant < 0)
		return -EPIPE;
	if (grant) {
		if (bytes != sizeof(st->tone))
			return -EPIPE;
		if (!st->tone_base)
			st->tone_base = st->zero_bytes;
		lga_aoc_tone_render(st->tone, grant - 1);
		src = st->tone;
	}
	/* Re-check right before the write; a failure has fired the cutoff. */
	if (cs35l43_tone_event(CS35L43_TONE_WRITE, 0, grant) < 0)
		return -EPIPE;

	before = ktime_get_boottime_ns();
	written = lga_aoc_ipc_write(audio->aoc_dev, st->svc.index, src, bytes);
	if (written == bytes) {
		st->zero_bytes += bytes;
		duplex_log(st, grant ? 4 : 2, before, st->zero_bytes);
		if (cs35l43_tone_event(CS35L43_TONE_COMMIT, before, st->zero_bytes / 4) < 0)
			return -EPIPE;
		return 0;
	}

	dev_err_ratelimited(audio->dev, "EP ring write of %zu bytes failed: %zd\n",
			    bytes, written);
	return -EPIPE;
}

static int lga_aoc_pcm_trigger(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream, int cmd)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct lga_aoc_stream *st = lga_aoc_substream_to_stream(audio, substream);
	int ret = 0;

	/* A probe never starts; a stop of a never started stream does nothing. */
	if (st->probe) {
		if (cmd == SNDRV_PCM_TRIGGER_STOP || cmd == SNDRV_PCM_TRIGGER_SUSPEND)
			return 0;
		return -EPERM;
	}
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
			struct snd_pcm_runtime *runtime = substream->runtime;
			struct lga_aoc_cmd_out_source src_cmd = {
				.source = st->ep_idx,
				.on = 1,
			};
			snd_pcm_uframes_t queued = runtime->control->appl_ptr;

			/*
			 * Prepare and RESET start at offset zero. Under the
			 * stream lock appl_ptr includes only completed acks,
			 * even if another writer is between copy and ack.
			 * A linked START may roll back to PREPARED after
			 * publication. Never send that prefix twice.
			 */
			if (st->zero_started || !duplex_fresh(&audio->cap) ||
			    !READ_ONCE(audio->pb_level_ok) ||
			    st->bound_sink != LGA_AOC_SINK_SPEAKER ||
			    !queued || runtime->buffer_size != 3840 ||
			    runtime->period_size != 480)
				return -EPERM;
			st->zero_started = true;
			st->zero_deadline = ktime_get_boottime_ns() + 8ULL * NSEC_PER_SEC;
			if (st->prefill_sent || runtime->status->hw_ptr ||
			    queued > runtime->buffer_size)
				return -EPIPE;

			st->active_in_aoc = true;
			ret = lga_aoc_audio_cmd(audio, false,
						LGA_AOC_CMD_OUT_SOURCE,
						&src_cmd, sizeof(src_cmd),
						NULL, 0);
			if (ret < 0)
				return duplex_error(st, ret);
			/*
			 * Do not assume EP1 preserves data present at
			 * source activation. Publish the prefill only
			 * after the source has acknowledged START.
			 */
			st->prefill_sent = true;
			ret = lga_aoc_publish(st, 0, frames_to_bytes(runtime, queued));
			if (!ret && !duplex_fresh(&audio->cap))
				ret = -EPIPE;
			if (!ret)
				ret = lga_aoc_amp_clock(st, true);
			if (ret) {
				int err;

				duplex_error(st, ret);
				err = lga_aoc_playback_stop(st);

				if (err)
					dev_err_ratelimited(audio->dev, "source stop failed: %d\n",
							    err);
				/* Never replay a possibly published prefix. */
				return -EPIPE;
			}
		} else {
			struct lga_aoc_audio_hdr data_cmd = { };

			guard(mutex)(&st->cap_lock);
			if (cmd != SNDRV_PCM_TRIGGER_START ||
			    !st->active_in_aoc || st->stop_error || st->prefill_sent ||
			    ktime_get_boottime_ns() >= st->zero_deadline)
				return -EPERM;
			st->prefill_sent = true;
			ret = lga_aoc_audio_cmd(audio, true, LGA_AOC_CMD_IN_MIC_START_DATA,
						&data_cmd, sizeof(data_cmd), NULL, 0);
			if (ret || ktime_get_boottime_ns() >= st->zero_deadline) {
				st->stop_error = ret ?: -ETIMEDOUT;
				return lga_aoc_capture_teardown(st);
			}
			st->first_deadline = ktime_get_boottime_ns() + 100 * NSEC_PER_MSEC;
			atomic_set_release(&st->running, 1);
			wake_up(&st->pump_wq);
			return 0;
		}

		atomic_set(&st->running, 1);
		wake_up(&st->pump_wq);
		return 0;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		/*
		 * Never block on pump kthread exit inside trigger(): under
		 * dai_link.nonatomic = true, trigger() holds the PCM stream
		 * mutex which snd_pcm_period_elapsed() also acquires.
		 */
		/* A stop while the tone is pending fires the reset cutoff. */
		cs35l43_tone_event(CS35L43_TONE_CLOSE, 0, 0);
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
			atomic_set(&st->running, 0);
			return lga_aoc_playback_stop(st);
		}

		atomic_set(&st->running, 0);
		scoped_guard(mutex, &st->cap_lock)
			return lga_aoc_capture_teardown(st);
		return -EIO;

	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t lga_aoc_pcm_pointer(struct snd_soc_component *component,
					     struct snd_pcm_substream *substream)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct lga_aoc_stream *st = lga_aoc_substream_to_stream(audio, substream);

	return bytes_to_frames(substream->runtime, atomic_read(&st->xfer_pos));
}

/*
 * PCM drops the stream lock around copy_from_iter(). Reserve the span
 * before touching DMA memory and keep it through ack. A concurrent START
 * can then publish the previously committed prefix without waiting for a
 * user fault or including any of this transfer.
 */
static int lga_aoc_pcm_copy(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream, int channel,
			    unsigned long pos, struct iov_iter *iter,
			    unsigned long bytes)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct lga_aoc_stream *st = &audio->pb;
	void *frames = runtime->dma_area + pos;
	snd_pcm_uframes_t appl;

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return iov_iter_zero(bytes, iter) == bytes ? 0 : -EFAULT;

	scoped_guard(pcm_stream_lock, substream) {
		if (st->writer)
			return -EBUSY;

		appl = runtime->control->appl_ptr;
		if (pos != frames_to_bytes(runtime, appl % runtime->buffer_size) ||
		    bytes > frames_to_bytes(runtime, snd_pcm_playback_avail(runtime)))
			return -EINVAL;

		st->writer = current;
		st->write_pos = pos;
		st->write_bytes = bytes;
		st->write_end = appl + bytes_to_frames(runtime, bytes);
		if (st->write_end >= runtime->boundary)
			st->write_end -= runtime->boundary;
	}

	if (copy_from_iter(frames, bytes, iter) != bytes) {
		guard(pcm_stream_lock)(substream);

		st->writer = NULL;
		return -EFAULT;
	}

	/* Keep muted prefill silent even if unmuted before START. */
	if (!READ_ONCE(audio->pb_unmuted))
		memset(frames, 0, bytes);
	return 0;
}

/* The non-atomic front end serializes ack and trigger with a mutex. */
static int lga_aoc_pcm_ack(struct snd_soc_component *component,
			   struct snd_pcm_substream *substream)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct lga_aoc_stream *st = &audio->pb;

	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return 0;

	/* FORWARD and SYNC_PTR can advance appl_ptr without a copy. */
	if (st->writer != current)
		return -EINVAL;
	st->writer = NULL;
	if (runtime->control->appl_ptr != st->write_end)
		return -EINVAL;

	if (runtime->state == SNDRV_PCM_STATE_PREPARED)
		return st->prefill_sent ? -EPIPE : 0;

	return duplex_error(st, lga_aoc_publish(st, st->write_pos, st->write_bytes));
}

/* Mixer kcontrols */
static int lga_aoc_pb_route_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	unsigned int i;

	mutex_lock(&audio->mixer_lock);
	ucontrol->value.enumerated.item[0] = 0;
	for (i = 0; i < ARRAY_SIZE(lga_aoc_pb_route_sinks); i++)
		if (lga_aoc_pb_route_sinks[i] == audio->pb_route)
			ucontrol->value.enumerated.item[0] = i;
	mutex_unlock(&audio->mixer_lock);
	return 0;
}

static int lga_aoc_pb_route_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	unsigned int val = ucontrol->value.enumerated.item[0];

	u8 sink;

	if (val >= ARRAY_SIZE(lga_aoc_pb_route_sinks))
		return -EINVAL;
	sink = lga_aoc_pb_route_sinks[val];
	if (sink != LGA_AOC_SINK_SPEAKER)
		return -EPERM;

	mutex_lock(&audio->mixer_lock);
	if (audio->pb_route == sink) {
		mutex_unlock(&audio->mixer_lock);
		return 0;
	}
	audio->pb_route = sink;
	mutex_unlock(&audio->mixer_lock);
	return 1;
}

static int lga_aoc_cap_src_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);

	mutex_lock(&audio->mixer_lock);
	ucontrol->value.enumerated.item[0] = audio->cap_src;
	mutex_unlock(&audio->mixer_lock);
	return 0;
}

static int lga_aoc_cap_src_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	unsigned int val = ucontrol->value.enumerated.item[0];

	if (val != 0)
		return -EINVAL;

	mutex_lock(&audio->mixer_lock);
	if (audio->cap_src == val) {
		mutex_unlock(&audio->mixer_lock);
		return 0;
	}
	audio->cap_src = val;
	mutex_unlock(&audio->mixer_lock);
	return 1;
}

static int lga_aoc_pb_switch_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);

	mutex_lock(&audio->mixer_lock);
	ucontrol->value.integer.value[0] = audio->pb_unmuted ? 1 : 0;
	mutex_unlock(&audio->mixer_lock);
	return 0;
}

static int lga_aoc_pb_switch_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	bool unmuted = !!ucontrol->value.integer.value[0];
	u32 vol;
	u8 sink;

	mutex_lock(&audio->mixer_lock);
	if (audio->pb_frozen) {
		mutex_unlock(&audio->mixer_lock);
		return -EBUSY;
	}
	if (audio->pb_unmuted == unmuted) {
		mutex_unlock(&audio->mixer_lock);
		return 0;
	}
	WRITE_ONCE(audio->pb_unmuted, unmuted);
	vol = unmuted ? audio->pb_volume : 0;
	sink = audio->pb.configured ? audio->pb.bound_sink : LGA_AOC_SINK_NONE;
	mutex_unlock(&audio->mixer_lock);

	if (sink < LGA_AOC_SINK_NONE)
		lga_aoc_set_volume_hw(audio, audio->pb.ep_idx, sink, vol);

	return 1;
}

static int lga_aoc_pb_vol_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);

	mutex_lock(&audio->mixer_lock);
	ucontrol->value.integer.value[0] = audio->pb_volume;
	mutex_unlock(&audio->mixer_lock);
	return 0;
}

static int lga_aoc_pb_vol_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	long val = ucontrol->value.integer.value[0];
	bool apply;
	u8 sink;

	if (val < 0 || val > LGA_AOC_PB_VOL_MAX)
		return -EINVAL;

	mutex_lock(&audio->mixer_lock);
	if (audio->pb_frozen) {
		mutex_unlock(&audio->mixer_lock);
		return -EBUSY;
	}
	if (audio->pb_volume == (u32)val) {
		mutex_unlock(&audio->mixer_lock);
		return 0;
	}
	audio->pb_volume = val;
	apply = audio->pb_unmuted && audio->pb.configured;
	sink = audio->pb.bound_sink;
	mutex_unlock(&audio->mixer_lock);

	if (apply && sink < LGA_AOC_SINK_NONE)
		lga_aoc_set_volume_hw(audio, audio->pb.ep_idx, sink, val);

	return 1;
}

static int lga_aoc_mic_mask_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);

	mutex_lock(&audio->mixer_lock);
	ucontrol->value.integer.value[0] = audio->mic_mask;
	mutex_unlock(&audio->mixer_lock);
	return 0;
}

static int lga_aoc_mic_mask_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	long val = ucontrol->value.integer.value[0];

	if (val != 7)
		return -EINVAL;

	mutex_lock(&audio->mixer_lock);
	if (audio->mic_mask == (u8)val) {
		mutex_unlock(&audio->mixer_lock);
		return 0;
	}
	audio->mic_mask = val;
	mutex_unlock(&audio->mixer_lock);
	return 1;
}

static int lga_aoc_dsp_state_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	struct lga_aoc_cmd_out_dsp_state cmd = { };
	int ret;

	ret = lga_aoc_audio_cmd(audio, false, LGA_AOC_CMD_OUT_GET_DSP_STATE,
				&cmd, sizeof(cmd), &cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	if (cmd.mode >= ARRAY_SIZE(lga_aoc_dsp_state_texts))
		ucontrol->value.enumerated.item[0] = 0;
	else
		ucontrol->value.enumerated.item[0] = cmd.mode;

	return 0;
}

static const struct snd_kcontrol_new lga_aoc_controls[] = {
	SOC_ENUM_EXT("Playback Route", lga_aoc_pb_route_enum,
		     lga_aoc_pb_route_get, lga_aoc_pb_route_put),
	SOC_ENUM_EXT("Capture Source", lga_aoc_cap_src_enum,
		     lga_aoc_cap_src_get, lga_aoc_cap_src_put),
	SOC_SINGLE_BOOL_EXT("Playback Switch", 0,
			    lga_aoc_pb_switch_get, lga_aoc_pb_switch_put),
	SOC_SINGLE_EXT("Playback Volume", 0, 0, LGA_AOC_PB_VOL_MAX, 0,
		       lga_aoc_pb_vol_get, lga_aoc_pb_vol_put),
	SOC_SINGLE_EXT("Mic Mask", 0, 0, GENMASK(LGA_AOC_PDM_MAX_MICS - 1, 0),
		       0, lga_aoc_mic_mask_get, lga_aoc_mic_mask_put),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "AoC DSP State",
		.access = SNDRV_CTL_ELEM_ACCESS_READ,
		.info = snd_soc_info_enum_double,
		.get = lga_aoc_dsp_state_get,
		.private_value = (unsigned long)&lga_aoc_dsp_state_enum,
	},
};

static struct snd_soc_dai_driver lga_aoc_dai_drv = {
	.name = LGA_AOC_AUDIO_DAI_NAME,
	.playback = {
		.stream_name = "AoC Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
			 SNDRV_PCM_RATE_24000 | SNDRV_PCM_RATE_32000 |
			 SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
			 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE |
			   SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.capture = {
		.stream_name = "AoC Capture",
		.channels_min = 1,
		.channels_max = 4,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
			 SNDRV_PCM_RATE_24000 | SNDRV_PCM_RATE_32000 |
			 SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
			 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE |
			   SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
};

static const struct snd_soc_component_driver lga_aoc_component_drv = {
	.name = LGA_AOC_AUDIO_DRV_NAME,
	.controls = lga_aoc_controls,
	.num_controls = ARRAY_SIZE(lga_aoc_controls),
	.pcm_new = lga_aoc_pcm_new,
	.open = lga_aoc_pcm_open,
	.close = lga_aoc_pcm_close,
	.hw_free = lga_aoc_pcm_hw_free,
	.prepare = lga_aoc_pcm_prepare,
	.trigger = lga_aoc_pcm_trigger,
	.pointer = lga_aoc_pcm_pointer,
	.copy = lga_aoc_pcm_copy,
	.ack = lga_aoc_pcm_ack,
	.module_get_upon_open = 1,
};

SND_SOC_DAILINK_DEF(lga_aoc_dummy_codec,
		    DAILINK_COMP_ARRAY(COMP_DUMMY()));

static struct snd_soc_dai_driver lga_aoc_be_dai_drv[] = {
	{
		.name = LGA_AOC_TDM0_RX_DAI_NAME,
		.playback = {
			.stream_name = LGA_AOC_TDM0_RX_STREAM,
			.channels_min = LGA_AOC_TDM0_SLOTS,
			.channels_max = LGA_AOC_TDM0_SLOTS,
			.rates = SNDRV_PCM_RATE_48000,
			.formats = SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
	{
		.name = LGA_AOC_PDM_TX_DAI_NAME,
		.capture = {
			.stream_name = LGA_AOC_PDM_TX_STREAM,
			.channels_min = 1,
			.channels_max = 4,
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
				 SNDRV_PCM_RATE_24000 | SNDRV_PCM_RATE_32000 |
				 SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000 |
				 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_192000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE |
				   SNDRV_PCM_FMTBIT_S24_LE |
				   SNDRV_PCM_FMTBIT_S32_LE,
		},
	},
};

/*
 * A separate component for the back-end DAIs: the front-end component's PCM
 * ops run for every runtime that contains it, and the back ends must not
 * reach the AoC IPC path.
 */
static const struct snd_soc_component_driver lga_aoc_be_component_drv = {
	.name = LGA_AOC_AUDIO_DRV_NAME "-be",
	.debugfs_prefix = "be",
	/*
	 * The component lives on this driver's own device: a module reference
	 * taken at card bind would pin the module for as long as the card is
	 * bound, and the card is only unbound by unloading the module.
	 */
	.module_get_upon_open = 1,
};

static int lga_aoc_tdm0_be_fixup(struct snd_soc_pcm_runtime *rtd,
				 struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
						      SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *chan = hw_param_interval(params,
						      SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	rate->min = LGA_AOC_TDM0_RATE;
	rate->max = LGA_AOC_TDM0_RATE;
	chan->min = LGA_AOC_TDM0_SLOTS;
	chan->max = LGA_AOC_TDM0_SLOTS;
	/*
	 * Replace the front end's format, do not add to it: params_format()
	 * takes the lowest bit of the mask, so an S16 front end would win.
	 */
	snd_mask_none(fmt);
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S32_LE);
	return 0;
}

static int lga_aoc_tdm0_init(struct snd_soc_pcm_runtime *rtd)
{
	struct lga_aoc_audio *audio = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *codec_dai;
	int i, ret;

	if (!amp_interlock || !IS_REACHABLE(CONFIG_SND_SOC_CS35L43))
		return dev_err_probe(rtd->dev, -ENODEV, "TDM0 interlock unavailable\n");

	/* Playback mask: each amplifier reads two of the four slots */
	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		ret = snd_soc_dai_set_tdm_slot(codec_dai,
					       LGA_AOC_TDM0_AMP_RX_MASK, 0,
					       LGA_AOC_TDM0_SLOTS,
					       LGA_AOC_TDM0_SLOT_WIDTH);
		if (ret)
			return dev_err_probe(rtd->dev, ret,
					     "TDM0: %s set_tdm_slot\n",
					     codec_dai->name);
	}
	audio->tdm0 = rtd;
	return 0;
}

static void lga_aoc_tdm0_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct lga_aoc_audio *audio = snd_soc_card_get_drvdata(rtd->card);

	lga_aoc_amp_clock(&audio->pb, false);
	audio->tdm0 = NULL;
}

static int lga_aoc_tdm0_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	unsigned int bclk = params_rate(params) * params_channels(params) *
			    params_physical_width(params);
	struct snd_soc_dai *codec_dai;
	int i, ret;

	/* The AoC drives TDM0; the amplifiers' PLL follows its BCLK */
	for_each_rtd_codec_dais(rtd, i, codec_dai) {
		ret = snd_soc_component_set_sysclk(codec_dai->component,
						   LGA_AOC_AMP_CLKID_BCLK, 0,
						   bclk, SND_SOC_CLOCK_IN);
		if (ret)
			return ret;
	}
	dev_info(rtd->dev,
		 "TDM0 BE hw_params: %u Hz x %u ch, format %d (%d/%d bit), BCLK %u\n",
		 params_rate(params), params_channels(params),
		 (__force int)params_format(params), params_width(params),
		 params_physical_width(params), bclk);
	return 0;
}

static int lga_aoc_tdm0_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	dev_info(rtd->dev, "TDM0 BE prepare\n");
	return 0;
}

static int lga_aoc_tdm0_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	dev_info(rtd->dev, "TDM0 BE trigger %d\n", cmd);
	return 0;
}

static const struct snd_soc_ops lga_aoc_tdm0_ops = {
	.hw_params = lga_aoc_tdm0_hw_params,
	.prepare = lga_aoc_tdm0_prepare,
	.trigger = lga_aoc_tdm0_trigger,
};

static void lga_aoc_put_amp_nodes(void *data)
{
	struct lga_aoc_audio *audio = data;
	int i;

	for (i = 0; i < LGA_AOC_AMP_NUM; i++) {
		of_node_put(audio->amp_np[i]);
		audio->amp_np[i] = NULL;
	}
}

/*
 * Returns true when both amplifier nodes exist, are CS35L43 and are enabled
 * (SPI18 is enabled late, after boot). The node references are held until
 * the device goes away. A codec that has not bound yet makes the card
 * registration return -EPROBE_DEFER.
 */
static bool lga_aoc_find_amps(struct lga_aoc_audio *audio)
{
	const char *paths[LGA_AOC_AMP_NUM] = { amp_l_path, amp_r_path };
	int i;

	if (!tdm0_amps)
		return false;

	for (i = 0; i < LGA_AOC_AMP_NUM; i++) {
		struct device_node *np = of_find_node_by_path(paths[i]);
		struct device_node *bus;
		bool ok;

		if (!np)
			goto none;
		bus = of_get_parent(np);
		ok = of_device_is_compatible(np, "cirrus,cs35l43") &&
		     of_device_is_available(np) &&
		     bus && of_device_is_available(bus);
		of_node_put(bus);
		audio->amp_np[i] = np;
		if (!ok)
			goto none;
	}
	return true;

none:
	lga_aoc_put_amp_nodes(audio);
	return false;
}

static void lga_aoc_setup_dpcm(struct lga_aoc_audio *audio)
{
	static const char * const prefix[LGA_AOC_AMP_NUM] = { "L", "R" };
	struct snd_soc_dai_link *fe = &audio->dai_links[0];
	struct snd_soc_dai_link *link = &audio->dai_links[1];
	int i;

	fe->dynamic = 1;

	if (audio->pb.available) {
		audio->tdm0_cpu_dlc.dai_name = LGA_AOC_TDM0_RX_DAI_NAME;
		for (i = 0; i < LGA_AOC_AMP_NUM; i++) {
			audio->amp_dlc[i].of_node = audio->amp_np[i];
			audio->amp_dlc[i].dai_name = "cs35l43-pcm";
			audio->amp_conf[i].dlc.of_node = audio->amp_np[i];
			audio->amp_conf[i].name_prefix = prefix[i];
		}

		link->name = "TDM0";
		link->stream_name = "TDM0";
		link->cpus = &audio->tdm0_cpu_dlc;
		link->num_cpus = 1;
		link->codecs = audio->amp_dlc;
		link->num_codecs = LGA_AOC_AMP_NUM;
		link->no_pcm = 1;
		link->playback_only = 1;
		link->nonatomic = 1;
		link->dai_fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF |
				SND_SOC_DAIFMT_CBC_CFC;
		link->be_hw_params_fixup = lga_aoc_tdm0_be_fixup;
		link->init = lga_aoc_tdm0_init;
		link->exit = lga_aoc_tdm0_exit;
		link->ops = &lga_aoc_tdm0_ops;
		link++;

		audio->card.codec_conf = audio->amp_conf;
		audio->card.num_configs = LGA_AOC_AMP_NUM;
		audio->routes[audio->card.num_dapm_routes++] =
			(struct snd_soc_dapm_route){ LGA_AOC_TDM0_RX_STREAM,
						     NULL, "AoC Playback" };
	}

	if (audio->cap.available) {
		audio->pdm_cpu_dlc.dai_name = LGA_AOC_PDM_TX_DAI_NAME;
		link->name = "PDM";
		link->stream_name = "PDM";
		link->cpus = &audio->pdm_cpu_dlc;
		link->num_cpus = 1;
		link->codecs = lga_aoc_dummy_codec;
		link->num_codecs = ARRAY_SIZE(lga_aoc_dummy_codec);
		link->no_pcm = 1;
		link->capture_only = 1;
		link->nonatomic = 1;
		link++;

		audio->routes[audio->card.num_dapm_routes++] =
			(struct snd_soc_dapm_route){ "AoC Capture", NULL,
						     LGA_AOC_PDM_TX_STREAM };
	}

	audio->card.num_links = link - audio->dai_links;
	audio->card.dapm_routes = audio->routes;
}

static int lga_aoc_audio_probe(struct platform_device *pdev)
{
	struct device *aoc_dev = pdev->dev.parent;
	struct lga_aoc_audio *audio;
	int pb_ep;
	int ret;

	if (!aoc_dev || !lga_aoc_is_online(aoc_dev))
		return -ENODEV;

	if (strcmp(playback_service, "audio_playback1"))
		return -EINVAL;
	pb_ep = lga_aoc_parse_ep_index(playback_service);
	if (pb_ep < 0)
		return dev_err_probe(&pdev->dev, pb_ep,
				     "playback_service \"%s\" does not end in an entry point 0..5\n",
				     playback_service);

	audio = devm_kzalloc(&pdev->dev, sizeof(*audio), GFP_KERNEL);
	if (!audio)
		return -ENOMEM;

	audio->dev = &pdev->dev;
	audio->aoc_dev = aoc_dev;
	mutex_init(&audio->run_lock);
	mutex_init(&audio->out_cmd_lock);
	mutex_init(&audio->in_cmd_lock);
	mutex_init(&audio->mixer_lock);
	atomic_set(&audio->cmd_seq, 0);

	/* Default mixer policy: Speaker route, Internal Mic, unmuted, full scale */
	audio->pb_route = LGA_AOC_SINK_SPEAKER;
	audio->cap_src = 0;
	audio->pb_unmuted = true;
	audio->pb_volume = LGA_AOC_PB_VOL_MAX;
	audio->mic_mask = GENMASK(LGA_AOC_PDM_MAX_MICS - 1, 0);

	audio->pb.audio = audio;
	audio->pb.bound_sink = LGA_AOC_SINK_NONE;
	init_waitqueue_head(&audio->pb.pump_wq);
	init_waitqueue_head(&audio->pb.idle_wq);

	audio->cap.audio = audio;
	audio->cap.bound_sink = LGA_AOC_SINK_NONE;
	init_waitqueue_head(&audio->cap.pump_wq);
	init_waitqueue_head(&audio->cap.idle_wq);
	audio->cap.scratch = devm_kmalloc(&pdev->dev,
					  LGA_AOC_AUDIO_PUMP_CHUNK_MAX,
					  GFP_KERNEL);
	if (!audio->cap.scratch)
		return -ENOMEM;

	if (!lga_aoc_find_service(aoc_dev, LGA_AOC_AUDIO_OUT_CTRL_SVC,
				  &audio->out_ctrl) &&
	    audio->out_ctrl.type == LGA_AOC_SVC_QUEUE)
		audio->have_out_ctrl = true;

	if (!lga_aoc_find_service(aoc_dev, LGA_AOC_AUDIO_IN_CTRL_SVC,
				  &audio->in_ctrl) &&
	    audio->in_ctrl.type == LGA_AOC_SVC_QUEUE)
		audio->have_in_ctrl = true;

	if (audio->have_out_ctrl &&
	    !lga_aoc_find_service(aoc_dev, playback_service, &audio->pb.svc) &&
	    audio->pb.svc.type == LGA_AOC_SVC_RING &&
	    audio->pb.svc.down_size > 0) {
		audio->pb.ep_idx = pb_ep;
		audio->pb.available = true;
	}

	if (!audio->pb.available || !audio->have_in_ctrl ||
	    strcmp(capture_service, "audio_capture0") ||
	    lga_aoc_find_service(aoc_dev, capture_service, &audio->cap.svc) ||
	    audio->cap.svc.type != LGA_AOC_SVC_RING || !audio->cap.svc.up_size)
		return -ENODEV;
	audio->cap.available = true;
	spin_lock_init(&audio->event_lock);
	mutex_init(&audio->cap.cap_lock);
	audio->events = kvcalloc(DUPLEX_RECORDS, sizeof(*audio->events), GFP_KERNEL);
	if (!audio->events)
		return -ENOMEM;
	ret = devm_add_action_or_reset(&pdev->dev, duplex_free, audio->events);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(&pdev->dev, &audio->cap.expire, duplex_expire);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_component(&pdev->dev,
					      &lga_aoc_component_drv,
					      &lga_aoc_dai_drv, 1);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register ASoC component\n");

	audio->use_dpcm = lga_aoc_find_amps(audio);
	if (!audio->use_dpcm)
		return -ENODEV;

	ret = devm_add_action_or_reset(&pdev->dev,
				       lga_aoc_put_amp_nodes, audio);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_component(&pdev->dev,
					      &lga_aoc_be_component_drv,
					      lga_aoc_be_dai_drv,
					      ARRAY_SIZE(lga_aoc_be_dai_drv));
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register back-end DAIs\n");

	audio->cpu_dlc.dai_name = LGA_AOC_AUDIO_DAI_NAME;
	audio->plat_dlc.name = dev_name(&pdev->dev);

	audio->dai_links[0].name = "AoC Primary PCM";
	audio->dai_links[0].stream_name = "AoC Primary PCM";
	audio->dai_links[0].cpus = &audio->cpu_dlc;
	audio->dai_links[0].num_cpus = 1;
	audio->dai_links[0].codecs = lga_aoc_dummy_codec;
	audio->dai_links[0].num_codecs = ARRAY_SIZE(lga_aoc_dummy_codec);
	audio->dai_links[0].platforms = &audio->plat_dlc;
	audio->dai_links[0].num_platforms = 1;
	audio->dai_links[0].nonatomic = true;
	audio->dai_links[0].playback_only = audio->pb.available && !audio->cap.available;
	audio->dai_links[0].capture_only = !audio->pb.available && audio->cap.available;

	audio->card.dev = &pdev->dev;
	audio->card.owner = THIS_MODULE;
	audio->card.name = LGA_AOC_AUDIO_DRV_NAME;
	audio->card.long_name = "Google Laguna AoC Audio";
	audio->card.driver_name = LGA_AOC_AUDIO_DRV_NAME;
	audio->card.dai_link = audio->dai_links;
	audio->card.num_links = 1;
	if (audio->use_dpcm)
		lga_aoc_setup_dpcm(audio);
	snd_soc_card_set_drvdata(&audio->card, audio);

	ret = devm_snd_soc_register_card(&pdev->dev, &audio->card);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register ASoC card\n");

	ret = devm_device_add_group(&pdev->dev, &duplex_group);
	if (ret)
		return ret;
	dev_info(&pdev->dev,
		 "registered AoC ALSA card (%s; playback=%s[%u] ep=%u, capture=%s[%u])\n",
		 audio->use_dpcm ? "DPCM: TDM0 L/R CS35L43, PDM" : "single link",
		 audio->pb.available ? audio->pb.svc.name : "none",
		 audio->pb.available ? audio->pb.svc.down_size : 0,
		 audio->pb.ep_idx,
		 audio->cap.available ? audio->cap.svc.name : "none",
		 audio->cap.available ? audio->cap.svc.up_size : 0);

	return 0;
}

/* Keep idle capture and playback closed until the devices are back. */
static int lga_aoc_sleep_prepare(struct device *dev)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct lga_aoc_audio *a = snd_soc_card_get_drvdata(card);

	guard(mutex)(&a->run_lock);
	if (a->run_open || a->sleep_prepared ||
	    (a->armed_run && ktime_get_boottime_ns() < a->arm_deadline))
		return -EBUSY;
	if ((a->run_state != LGA_AOC_RUN_IDLE && a->run_state != LGA_AOC_RUN_DONE) ||
	    !lga_aoc_run_clean(&a->pb) || !lga_aoc_run_clean(&a->cap))
		return -EIO;
	a->sleep_prepared = true;
	return 0;
}

static void lga_aoc_sleep_complete(struct device *dev)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct lga_aoc_audio *a = snd_soc_card_get_drvdata(card);

	guard(mutex)(&a->run_lock);
	a->sleep_prepared = false;
}

static const struct dev_pm_ops lga_aoc_sleep_ops = {
	.prepare = pm_sleep_ptr(lga_aoc_sleep_prepare),
	.complete = pm_sleep_ptr(lga_aoc_sleep_complete),
};

static struct platform_driver lga_aoc_audio_pdrv = {
	.probe = lga_aoc_audio_probe,
	.driver = {
		.name = LGA_AOC_AUDIO_DRV_NAME,
		.pm = &lga_aoc_sleep_ops,
	},
};

static void lga_aoc_audio_attach_fn(struct work_struct *work)
{
	struct platform_device_info pinfo = { };
	struct platform_device *pdev;
	struct device *aoc_dev = NULL;

	mutex_lock(&lga_aoc_audio_bind_lock);
	if (lga_aoc_audio_pdev)
		goto out_unlock;

	aoc_dev = lga_aoc_get_device();
	if (!aoc_dev || !lga_aoc_is_online(aoc_dev))
		goto out_put;

	pinfo.parent = aoc_dev;
	pinfo.name = LGA_AOC_AUDIO_DRV_NAME;
	pinfo.id = PLATFORM_DEVID_NONE;

	pdev = platform_device_register_full(&pinfo);
	if (IS_ERR(pdev)) {
		dev_err(aoc_dev, "failed to create %s device: %ld\n",
			LGA_AOC_AUDIO_DRV_NAME, PTR_ERR(pdev));
		goto out_put;
	}
	lga_aoc_audio_pdev = pdev;

out_put:
	put_device(aoc_dev);
out_unlock:
	mutex_unlock(&lga_aoc_audio_bind_lock);
}

static void lga_aoc_audio_detach_fn(struct work_struct *work)
{
	struct platform_device *pdev;

	mutex_lock(&lga_aoc_audio_bind_lock);
	pdev = lga_aoc_audio_pdev;
	lga_aoc_audio_pdev = NULL;
	if (pdev)
		platform_device_unregister(pdev);
	mutex_unlock(&lga_aoc_audio_bind_lock);
}

static int lga_aoc_audio_notify(struct notifier_block *nb,
				unsigned long event, void *data)
{
	if (event == LGA_AOC_EVENT_ONLINE)
		schedule_work(&lga_aoc_audio_attach_work);
	else if (event == LGA_AOC_EVENT_OFFLINE)
		schedule_work(&lga_aoc_audio_detach_work);

	return NOTIFY_DONE;
}

static struct notifier_block lga_aoc_audio_nb = {
	.notifier_call = lga_aoc_audio_notify,
};

static int __init lga_aoc_audio_init(void)
{
	struct device *aoc_dev;
	int ret;

	INIT_WORK(&lga_aoc_audio_attach_work, lga_aoc_audio_attach_fn);
	INIT_WORK(&lga_aoc_audio_detach_work, lga_aoc_audio_detach_fn);

	ret = platform_driver_register(&lga_aoc_audio_pdrv);
	if (ret)
		return ret;

	ret = lga_aoc_register_notifier(&lga_aoc_audio_nb);
	if (ret) {
		platform_driver_unregister(&lga_aoc_audio_pdrv);
		return ret;
	}

	aoc_dev = lga_aoc_get_device();
	if (aoc_dev) {
		if (lga_aoc_is_online(aoc_dev))
			schedule_work(&lga_aoc_audio_attach_work);
		put_device(aoc_dev);
	}

	return 0;
}

static void __exit lga_aoc_audio_exit(void)
{
	lga_aoc_unregister_notifier(&lga_aoc_audio_nb);
	cancel_work_sync(&lga_aoc_audio_attach_work);
	cancel_work_sync(&lga_aoc_audio_detach_work);
	lga_aoc_audio_detach_fn(NULL);
	platform_driver_unregister(&lga_aoc_audio_pdrv);
}

module_init(lga_aoc_audio_init);
module_exit(lga_aoc_audio_exit);

MODULE_DESCRIPTION("Google Tensor G5 (Laguna) AoC ALSA ASoC audio driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:" LGA_AOC_AUDIO_DRV_NAME);
