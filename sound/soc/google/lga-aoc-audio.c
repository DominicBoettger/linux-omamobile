// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room ALSA ASoC driver for Google Tensor G5 (Laguna) AoC audio.
 *
 * Bridges standard ALSA PCM playback/capture and mixer kcontrols to the
 * Laguna Always-on Compute (AoC) firmware IPC rings and control queues via
 * the lga-aoc core driver.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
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

#include <soc/google/modem_notifier.h>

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
#define LGA_AOC_AUDIO_PUMP_POLL_MS	20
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
#define LGA_AOC_CMD_OUT_GET_SINK_STATE	234
#define LGA_AOC_CMD_OUT_GET_SINK_BITMAPS	245
#define LGA_AOC_CMD_OUT_MODEM_START	256
#define LGA_AOC_CMD_OUT_MODEM_STOP	257
#define LGA_AOC_CMD_OUT_SINK2		270
#define LGA_AOC_CMD_OUT_BIND2		271
#define LGA_AOC_CMD_OUT_DSP_MODE_SET	277
#define LGA_AOC_CMD_OUT_DSP_MODE_GET	278
#define LGA_AOC_CMD_OUT_EP_SETUP2	298

/* AoC audio_input_control command IDs */
#define LGA_AOC_CMD_IN_MIC_PWR_ON	203
#define LGA_AOC_CMD_IN_MIC_PWR_OFF	204
#define LGA_AOC_CMD_IN_AP_START		208
#define LGA_AOC_CMD_IN_AP_STOP		209
#define LGA_AOC_CMD_IN_MODEM_STOP	211
#define LGA_AOC_CMD_IN_MIC_SET_PARAMS	224
#define LGA_AOC_CMD_IN_MIC_START_DATA	293
#define LGA_AOC_CMD_IN_SET_PARAM	233
#define LGA_AOC_CMD_IN_GET_PARAM	235
#define LGA_AOC_CMD_IN_MODEM_START2	324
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
#define LGA_AOC_IN_KEY_VOICE_PDM_LIST	1	/* the same, for the modem uplink */
#define LGA_AOC_IN_KEY_MIC_HEALTH	16	/* read at each stop, diagnosis */

/*
 * Cellular voice: the modem downlink is bind source 8, the AoC DSP runs in
 * Telephony mode (2) during a call, and MODEM_INPUT_START_2 index 0 is the
 * built-in microphones.
 */
#define LGA_AOC_VOICE_SRC		8
#define LGA_AOC_DSP_MODE_TELEPHONY	2
#define LGA_AOC_MODEM_IN_BUILTIN	0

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
module_param(ep_setup2, bool, 0644);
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

struct lga_aoc_cmd_out_sink_state {
	struct lga_aoc_audio_hdr hdr;
	u8 sink;
	u8 mode;
} __packed;

/* One source bitmap per sink, indexed by sink ID, as in gs201 */
#define LGA_AOC_SINK_BITMAPS		5

struct lga_aoc_cmd_out_sink_bitmaps {
	struct lga_aoc_audio_hdr hdr;
	__le16 bitmap[LGA_AOC_SINK_BITMAPS];
} __packed;

struct lga_aoc_cmd_out_dsp_mode {
	struct lga_aoc_audio_hdr hdr;
	u8 mode;
} __packed;

struct lga_aoc_cmd_in_modem_start2 {
	struct lga_aoc_audio_hdr hdr;
	u8 mic_input_source;
	u8 ref_input_source;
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

struct lga_aoc_stream {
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
	bool prefill_sent;
	/* Playback: what the AoC has consumed from the EP ring since prepare */
	u64 consumed;
	u32 rd_last;		/* the ring's DOWN read counter, last seen */
	u64 period_seen;	/* periods reported since prepare */
	u32 mbox_seen;		/* the ring mailbox's signal count, last seen */
	u8 *scratch;
	bool available;
	bool configured;
	bool active_in_aoc;
	bool cap_builtin_mic;
	struct lga_aoc_cap_cfg cap_cfg;	/* what the AoC capture runs with */
	u8 ep_idx;
	u8 bound_sink;
	u8 powered_mics;
	/*
	 * Playback: a sink whose unbind or idle the AoC has not confirmed.
	 * It keeps its TDM0 claim until a later settle confirms both.
	 */
	u8 pending_sink;
	bool unbind_pending;
	bool idle_pending;
};

/* Who owns TDM0, the speaker sink's wire to the amplifiers */
enum lga_aoc_tdm0_user {
	LGA_AOC_TDM0_FREE,
	LGA_AOC_TDM0_MEDIA,
	LGA_AOC_TDM0_VOICE,
};

/*
 * Cellular call state. A flag is set before its command is sent and
 * cleared only after the command that undoes it succeeded, or when the
 * AoC refused the command itself: a timed-out command may have been
 * applied.
 */
struct lga_aoc_voice {
	struct mutex lock;	/* Serializes call start and stop */
	bool active;
	bool faulted;
	bool mode_saved;
	bool mic_started;
	bool bound;
	bool notified;
	bool modem_started;
	u8 mode_before;
};

struct lga_aoc_audio {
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
	u8 mic_mask;
	enum lga_aoc_tdm0_user tdm0_user;

	struct lga_aoc_voice voice;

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
	.formats = SNDRV_PCM_FMTBIT_S16_LE |
		   SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.rates = SNDRV_PCM_RATE_8000 |
		 SNDRV_PCM_RATE_16000 |
		 SNDRV_PCM_RATE_24000 |
		 SNDRV_PCM_RATE_32000 |
		 SNDRV_PCM_RATE_44100 |
		 SNDRV_PCM_RATE_48000 |
		 SNDRV_PCM_RATE_96000,
	.rate_min = 8000,
	.rate_max = 96000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = 98304,
	.period_bytes_min = 16,
	.period_bytes_max = 15360,
	.periods_min = 2,
	.periods_max = 6144,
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

static const char * const lga_aoc_sink_state_texts[] = {
	"Idle",
	"Active",
	"Bypass",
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

static const struct soc_enum lga_aoc_sink_state_enum =
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(lga_aoc_sink_state_texts),
			    lga_aoc_sink_state_texts);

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

/*
 * A strict exchange takes only the reply to this very command: the same
 * ID, the same counter, and a length field that equals both the received
 * and the sent length (the AoC echoes the command; seen for 201, 270, 271
 * and 298). Anything else is not attributed to it. A late reply to an
 * earlier command is skipped, and without its own reply the command times
 * out. A bare error word names no command, so it is no evidence of a
 * refusal (-EPROTO). Only an attributed reply with a negative status is
 * a refusal (-EREMOTEIO). DSP-forwarded commands (206, 209) reply with
 * another ID or counter and must not use strict exchanges.
 */
static int lga_aoc_audio_xfer(struct lga_aoc_audio *audio, bool is_input,
			      u16 cmd_id, void *cmd_buf, size_t cmd_len,
			      void *rsp_buf, size_t rsp_len, bool strict)
{
	struct lga_aoc_audio_hdr *hdr = cmd_buf;
	struct lga_aoc_service_info *ctrl;
	struct mutex *lock;	/* Points to out_cmd_lock or in_cmd_lock */
	u8 *rx_buf;
	unsigned long deadline;
	ssize_t ret;
	int i;
	u8 seq;

	if (!lga_aoc_is_online(audio->aoc_dev))
		return -ENODEV;

	if (is_input) {
		if (!audio->have_in_ctrl)
			return -ENODEV;
		ctrl = &audio->in_ctrl;
		lock = &audio->in_cmd_lock;
		rx_buf = audio->in_rsp_buf;
	} else {
		if (!audio->have_out_ctrl)
			return -ENODEV;
		ctrl = &audio->out_ctrl;
		lock = &audio->out_cmd_lock;
		rx_buf = audio->out_rsp_buf;
	}

	if (cmd_len < sizeof(*hdr) || cmd_len > ctrl->down_size)
		return -EINVAL;

	mutex_lock(lock);

	/* Drain any stale queued responses before issuing a new command. */
	for (i = 0; i < LGA_AOC_AUDIO_DRAIN_LIMIT; i++) {
		ret = lga_aoc_ipc_read(audio->aoc_dev, ctrl->index,
				       rx_buf, LGA_AOC_AUDIO_RSP_MAX);
		if (ret <= 0)
			break;
		if (debug_cmd)
			dev_info(audio->dev,
				 "cmd drain [%s] stale len=%zd: %*ph\n",
				 ctrl->name, ret,
				 (int)min_t(ssize_t, ret, 32), rx_buf);
	}

	seq = atomic_inc_return(&audio->cmd_seq) & 0xff;
	if (!seq)
		seq = atomic_inc_return(&audio->cmd_seq) & 0xff;

	hdr->type = LGA_AOC_AUDIO_TYPE_CMD;
	hdr->cntr = seq;
	hdr->len = cpu_to_le16(cmd_len);
	hdr->id = cpu_to_le16(cmd_id);
	hdr->reply = 0;

	if (debug_cmd)
		dev_info(audio->dev, "cmd tx [%s] id=%u seq=%u len=%zu\n",
			 ctrl->name, cmd_id, seq, cmd_len);

	ret = lga_aoc_ipc_write_timeout(audio->aoc_dev, ctrl->index,
					cmd_buf, cmd_len,
					msecs_to_jiffies(LGA_AOC_AUDIO_TX_TIMEOUT_MS));
	if (ret < 0) {
		dev_warn(audio->dev, "cmd tx [%s] id=%u failed: %zd\n",
			 ctrl->name, cmd_id, ret);
		goto out_unlock;
	}

	deadline = jiffies + msecs_to_jiffies(LGA_AOC_AUDIO_CMD_TIMEOUT_MS);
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
		if (ret < 0) {
			if (ret != -EINTR)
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
			ret = strict ? -EPROTO : -EREMOTEIO;
			goto out_unlock;
		}

		if (ret < (ssize_t)sizeof(*rhdr)) {
			if (debug_cmd)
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
		reply = (s16)le16_to_cpu(rhdr->reply);
		if (debug_cmd) {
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

		if (strict && (rx_id != cmd_id || rhdr->cntr != seq ||
			       le16_to_cpu(rhdr->len) != ret || ret != cmd_len)) {
			dev_warn_ratelimited(audio->dev,
					     "cmd rx [%s] id=%u seq=%u: skipped reply id=%u seq=%u len=%u/%zd\n",
					     ctrl->name, cmd_id, seq, rx_id,
					     rhdr->cntr, le16_to_cpu(rhdr->len),
					     ret);
			continue;
		}

		if (rsp_buf && rsp_len)
			memcpy(rsp_buf, rx_buf,
			       min_t(size_t, ret, rsp_len));

		ret = reply < 0 ? -EREMOTEIO : 0;
		goto out_unlock;
	}

out_unlock:
	mutex_unlock(lock);
	return ret;
}

static int lga_aoc_audio_cmd(struct lga_aoc_audio *audio, bool is_input,
			     u16 cmd_id, void *cmd_buf, size_t cmd_len,
			     void *rsp_buf, size_t rsp_len)
{
	return lga_aoc_audio_xfer(audio, is_input, cmd_id, cmd_buf, cmd_len,
				  rsp_buf, rsp_len, false);
}

static int lga_aoc_audio_strict(struct lga_aoc_audio *audio, bool is_input,
				u16 cmd_id, void *cmd_buf, size_t cmd_len)
{
	return lga_aoc_audio_xfer(audio, is_input, cmd_id, cmd_buf, cmd_len,
				  NULL, 0, true);
}

/* A strict exchange; the whole reply replaces the command in cmd_buf. */
static int lga_aoc_audio_query(struct lga_aoc_audio *audio, bool is_input,
			       u16 cmd_id, void *cmd_buf, size_t cmd_len)
{
	return lga_aoc_audio_xfer(audio, is_input, cmd_id, cmd_buf, cmd_len,
				  cmd_buf, cmd_len, true);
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
		rc = lga_aoc_audio_cmd(audio, true, cmd_id, &cmd, sizeof(cmd),
				       NULL, 0);
		if (rc < 0 && !ret)
			ret = rc;
	}

	return ret;
}

static const char *const lga_aoc_tdm0_user_names[] = {
	[LGA_AOC_TDM0_FREE] = "free",
	[LGA_AOC_TDM0_MEDIA] = "media",
	[LGA_AOC_TDM0_VOICE] = "voice",
};

/* Owner changes and refusals are logged, so the journal shows who held TDM0. */
static int lga_aoc_tdm0_claim(struct lga_aoc_audio *audio,
			      enum lga_aoc_tdm0_user user)
{
	guard(mutex)(&audio->mixer_lock);
	if (audio->tdm0_user != LGA_AOC_TDM0_FREE && audio->tdm0_user != user) {
		dev_info_ratelimited(audio->dev, "TDM0 busy: %s owns it, %s refused\n",
				     lga_aoc_tdm0_user_names[audio->tdm0_user],
				     lga_aoc_tdm0_user_names[user]);
		return -EBUSY;
	}
	if (audio->tdm0_user != user)
		dev_info(audio->dev, "TDM0 owner: %s\n",
			 lga_aoc_tdm0_user_names[user]);
	audio->tdm0_user = user;
	return 0;
}

static void lga_aoc_tdm0_release(struct lga_aoc_audio *audio,
				 enum lga_aoc_tdm0_user user)
{
	guard(mutex)(&audio->mixer_lock);
	if (audio->tdm0_user == user) {
		audio->tdm0_user = LGA_AOC_TDM0_FREE;
		dev_info(audio->dev, "TDM0 owner: free (was %s)\n",
			 lga_aoc_tdm0_user_names[user]);
	}
}

static int lga_aoc_tdm0_clock(struct lga_aoc_audio *audio, bool running)
{
	struct snd_soc_dai *dai;
	int i, ret = 0;

	if (!audio->tdm0)
		return -ENODEV;

	/* Always attempt both shutdowns, even if the first one fails. */
	for_each_rtd_codec_dais(audio->tdm0, i, dai) {
		int err = cs35l43_set_tdm_clock(dai->component, running);

		if (err) {
			dev_err(dai->dev, "TDM0 clock %s failed: %d\n",
				running ? "start" : "stop", err);
			ret = err;
		}
	}
	return ret;
}

static int lga_aoc_amp_clock(struct lga_aoc_stream *st, bool running)
{
	struct lga_aoc_audio *audio = st->audio;

	if (!audio->use_dpcm || st->bound_sink != LGA_AOC_SINK_SPEAKER)
		return 0;
	return lga_aoc_tdm0_clock(audio, running);
}

static int lga_aoc_playback_stop(struct lga_aoc_stream *st)
{
	struct lga_aoc_cmd_out_source cmd = { .source = st->ep_idx };
	int ret;

	if (!st->active_in_aoc)
		return 0;

	/*
	 * Leave the source and binding intact on a shutdown error. A later
	 * hw_free, close or prepare can then retry with BCLK still present.
	 */
	ret = lga_aoc_amp_clock(st, false);
	if (ret)
		return ret;

	ret = lga_aoc_audio_cmd(st->audio, false, LGA_AOC_CMD_OUT_SOURCE,
				&cmd, sizeof(cmd), NULL, 0);
	if (!ret)
		st->active_in_aoc = false;
	return ret;
}

/*
 * Confirm the unbind and the idle sink left by an earlier teardown or
 * failed setup, in strict exchanges. Only then is the sink free, and
 * with it TDM0 for the speaker sink. A failure keeps both and is returned,
 * so that no new setup starts on top of an unconfirmed binding.
 */
static int lga_aoc_playback_settle(struct lga_aoc_stream *st)
{
	struct lga_aoc_audio *audio = st->audio;
	u8 sink = st->pending_sink;
	int ret;

	if (sink >= LGA_AOC_SINK_NONE)
		return 0;

	if (st->unbind_pending) {
		struct lga_aoc_cmd_out_bind2 bind_cmd = {
			.src = st->ep_idx,
			.dst = sink,
			.bind = 0,
		};

		ret = lga_aoc_audio_strict(audio, false, LGA_AOC_CMD_OUT_BIND2,
					   &bind_cmd, sizeof(bind_cmd));
		if (ret)
			return ret;
		st->unbind_pending = false;
	}

	if (st->idle_pending) {
		struct lga_aoc_cmd_out_sink2 sink_cmd = {
			.sink = sink,
			.mode = LGA_AOC_SINK_MODE_IDLE,
			.timestamping = 0,
		};

		ret = lga_aoc_audio_strict(audio, false, LGA_AOC_CMD_OUT_SINK2,
					   &sink_cmd, sizeof(sink_cmd));
		if (ret)
			return ret;
		st->idle_pending = false;
	}

	st->pending_sink = LGA_AOC_SINK_NONE;
	if (sink == LGA_AOC_SINK_SPEAKER)
		lga_aoc_tdm0_release(audio, LGA_AOC_TDM0_MEDIA);
	return 0;
}

static void lga_aoc_playback_pend(struct lga_aoc_stream *st, u8 sink,
				  bool unbind)
{
	st->pending_sink = sink;
	st->unbind_pending = unbind;
	st->idle_pending = true;
}

static int lga_aoc_playback_teardown(struct lga_aoc_stream *st)
{
	struct lga_aoc_audio *audio = st->audio;
	u8 sink;
	bool was_configured;
	int ret;

	ret = lga_aoc_playback_stop(st);
	if (ret)
		return ret;

	mutex_lock(&audio->mixer_lock);
	was_configured = st->configured;
	sink = st->bound_sink;
	st->bound_sink = LGA_AOC_SINK_NONE;
	st->configured = false;
	mutex_unlock(&audio->mixer_lock);

	if (was_configured && sink < LGA_AOC_SINK_NONE)
		lga_aoc_playback_pend(st, sink, true);
	return lga_aoc_playback_settle(st);
}

static void lga_aoc_capture_health(struct lga_aoc_audio *audio)
{
	struct lga_aoc_cmd_in_param get_cmd = {
		.block = LGA_AOC_IN_BLOCK_MIC,
		.component = 0,
		.key = cpu_to_le32(LGA_AOC_IN_KEY_MIC_HEALTH),
	};
	struct lga_aoc_cmd_in_param rsp = { };
	int ret;

	ret = lga_aoc_audio_cmd(audio, true, LGA_AOC_CMD_IN_GET_PARAM,
				&get_cmd, sizeof(get_cmd), &rsp, sizeof(rsp));
	if (!debug_cmd)
		return;
	if (ret < 0)
		dev_info(audio->dev, "mic health read failed: %d\n", ret);
	else
		dev_info(audio->dev, "mic health %#x\n", le32_to_cpu(rsp.val));
}

static void lga_aoc_capture_teardown(struct lga_aoc_stream *st)
{
	struct lga_aoc_audio *audio = st->audio;

	if (st->active_in_aoc) {
		struct lga_aoc_audio_hdr stop_cmd = { };

		lga_aoc_audio_cmd(audio, true, LGA_AOC_CMD_IN_AP_STOP,
				  &stop_cmd, sizeof(stop_cmd), NULL, 0);
		st->active_in_aoc = false;
	}

	if (!st->configured)
		return;

	if (st->powered_mics) {
		lga_aoc_set_mic_power(audio, st->powered_mics, false);
		st->powered_mics = 0;
	}

	st->configured = false;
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
	mutex_unlock(&audio->mixer_lock);

	/* Nothing new starts on top of an unconfirmed binding. */
	ret = lga_aoc_playback_settle(st);
	if (ret)
		return ret;

	/* A cellular call owns TDM0 until it ends. */
	if (sink == LGA_AOC_SINK_SPEAKER) {
		ret = lga_aoc_tdm0_claim(audio, LGA_AOC_TDM0_MEDIA);
		if (ret)
			return ret;
	}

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
		goto err_release;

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

		/*
		 * Keep the sink pending unless the AoC refused a step in an
		 * attributed reply; settle frees it once confirmed.
		 */
		ret = lga_aoc_audio_strict(audio, false, LGA_AOC_CMD_OUT_SINK2,
					   &sink_cmd, sizeof(sink_cmd));
		if (ret == -EREMOTEIO)
			goto err_release;
		if (ret < 0) {
			lga_aoc_playback_pend(st, sink, false);
			goto err_settle;
		}

		ret = lga_aoc_audio_strict(audio, false, LGA_AOC_CMD_OUT_BIND2,
					   &bind_cmd, sizeof(bind_cmd));
		if (ret < 0) {
			lga_aoc_playback_pend(st, sink, ret != -EREMOTEIO);
			goto err_settle;
		}

		lga_aoc_set_volume_hw(audio, st->ep_idx, sink, vol);
	}

	mutex_lock(&audio->mixer_lock);
	st->bound_sink = sink;
	st->configured = true;
	mutex_unlock(&audio->mixer_lock);
	return 0;

err_settle:
	lga_aoc_playback_settle(st);
	return ret;

err_release:
	/* Nothing reached the sink, and nothing was pending before. */
	if (sink == LGA_AOC_SINK_SPEAKER)
		lga_aoc_tdm0_release(audio, LGA_AOC_TDM0_MEDIA);
	return ret;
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
		if (nread == -EAGAIN || !nread)	/* empty */
			break;
		if (nread < 0) {
			dev_warn(audio->dev, "uplink flush failed: %zd\n",
				 nread);
			return nread;
		}
	}
	return 0;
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

	if (cap_src == 0 && mic_mask) {
		ret = lga_aoc_set_mic_power(audio, mic_mask, true);
		if (ret < 0)
			return ret;
		st->powered_mics = mic_mask;
	}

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

	start_cmd.mic_input_source = lga_aoc_cap_src_to_fw(cap_src);
	ret = lga_aoc_audio_cmd(audio, true, LGA_AOC_CMD_IN_AP_START,
				&start_cmd, sizeof(start_cmd), NULL, 0);
	if (ret < 0)
		goto err_mics;
	st->active_in_aoc = true;
	st->cap_builtin_mic = cap_src == 0;
	lga_aoc_capture_cfg(st, runtime, &st->cap_cfg);
	st->cap_cfg.cap_src = cap_src;
	st->cap_cfg.mic_mask = mic_mask;
	st->configured = true;

	return lga_aoc_capture_flush(st);

err_mics:
	if (st->powered_mics) {
		lga_aoc_set_mic_power(audio, st->powered_mics, false);
		st->powered_mics = 0;
	}
	return ret;
}

/*
 * The pointer can represent less than one turn. A full buffer between
 * observations would alias to no progress at all. Do not invent period
 * interrupts to reconstruct the missing positions.
 */
static int lga_aoc_update_playback(struct lga_aoc_stream *st, u32 rd)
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

	st->consumed += delta;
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

			if (ret >= 0)
				ret = lga_aoc_ipc_ring_read_count(audio->aoc_dev,
								  st->svc.index,
								  LGA_AOC_DIR_DOWN,
								  &rd);
			if (!ret)
				ret = lga_aoc_update_playback(st, rd);
			if (ret < 0 && atomic_read(&st->running)) {
				dev_err_ratelimited(audio->dev,
						    "lost playback position: %d\n", ret);
				snd_pcm_stop_xrun(sub);
			}

			atomic_set_release(&st->in_pump, 0);
			wake_up(&st->idle_wq);
		}
	}

	return 0;
}

static int lga_aoc_capture_pump(void *data)
{
	struct lga_aoc_stream *st = data;
	struct lga_aoc_audio *audio = st->audio;
	unsigned long poll = msecs_to_jiffies(LGA_AOC_AUDIO_PUMP_POLL_MS);
	size_t ring_cap;

	ring_cap = min_t(size_t, LGA_AOC_AUDIO_PUMP_CHUNK_MAX,
			 max_t(size_t, st->svc.up_size / 4, 256));

	while (!kthread_should_stop()) {
		wait_event_interruptible(st->pump_wq,
					 kthread_should_stop() ||
					 atomic_read(&st->running));

		while (!kthread_should_stop() && atomic_read(&st->running)) {
			struct snd_pcm_substream *sub = st->substream;
			struct snd_pcm_runtime *rt;
			size_t buf_bytes, period_bytes, pos, chunk;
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

			nread = lga_aoc_ipc_read_timeout(audio->aoc_dev,
							 st->svc.index,
							 st->scratch, chunk,
							 poll);
			if (nread > 0) {
				memcpy(rt->dma_area + pos, st->scratch, nread);
				pos = (pos + nread) % buf_bytes;
				atomic_set(&st->xfer_pos, pos);
				st->period_accum += nread;
				if (st->period_accum >= period_bytes) {
					st->period_accum -= period_bytes;
					if (atomic_read(&st->running))
						snd_pcm_period_elapsed(sub);
				}
			} else if (nread == -ENODEV) {
				atomic_set(&st->running, 0);
			}

			atomic_set_release(&st->in_pump, 0);
			wake_up(&st->idle_wq);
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

static int lga_aoc_pcm_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(component);
	struct lga_aoc_stream *st = lga_aoc_substream_to_stream(audio, substream);
	struct snd_pcm_hardware hw = lga_aoc_pcm_hw;
	int (*pump_fn)(void *data);
	const char *tname;

	if (!st->available || !lga_aoc_is_online(audio->aoc_dev))
		return -ENODEV;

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
		hw.channels_max = 4;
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

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		ret = lga_aoc_playback_teardown(st);
	else
		lga_aoc_capture_teardown(st);

	st->substream = NULL;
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

	/*
	 * Capture keeps its AoC state until close or the next prepare, as
	 * in the vendor driver (IN_AP_STOP at close).
	 */
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		return lga_aoc_playback_teardown(st);

	return 0;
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

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		int ret = lga_aoc_playback_teardown(st);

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

	/*
	 * A second prepare with the capture already started in the AoC only
	 * flushes the uplink ring, as the vendor driver does. A changed
	 * configuration restarts it (IN_AP_STOP, then the full sequence);
	 * the vendor driver has no such case.
	 */
	if (st->active_in_aoc) {
		struct lga_aoc_cap_cfg cfg;

		lga_aoc_capture_cfg(st, substream->runtime, &cfg);
		if (!memcmp(&cfg, &st->cap_cfg, sizeof(cfg)))
			return lga_aoc_capture_flush(st);
	}

	lga_aoc_capture_teardown(st);
	return lga_aoc_capture_setup(st, substream->runtime);
}

/* A DOWN ring write publishes the entire span or fails. */
static int lga_aoc_publish(struct lga_aoc_stream *st, size_t pos, size_t bytes)
{
	struct lga_aoc_audio *audio = st->audio;
	void *frames = st->substream->runtime->dma_area + pos;
	ssize_t written;

	if (!bytes)
		return 0;

	if (!READ_ONCE(audio->pb_unmuted))
		memset(frames, 0, bytes);

	written = lga_aoc_ipc_write(audio->aoc_dev, st->svc.index, frames, bytes);
	if (written == bytes)
		return 0;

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
			if (st->prefill_sent || runtime->status->hw_ptr ||
			    queued > runtime->buffer_size)
				return -EPIPE;

			ret = lga_aoc_audio_cmd(audio, false,
						LGA_AOC_CMD_OUT_SOURCE,
						&src_cmd, sizeof(src_cmd),
						NULL, 0);
			if (ret < 0)
				return ret;
			st->active_in_aoc = true;
			/*
			 * Do not assume EP1 preserves data present at
			 * source activation. Publish the prefill only
			 * after the source has acknowledged START.
			 */
			st->prefill_sent = true;
			ret = lga_aoc_publish(st, 0, frames_to_bytes(runtime, queued));
			if (!ret)
				ret = lga_aoc_amp_clock(st, true);
			if (ret) {
				int err = lga_aoc_playback_stop(st);

				if (err)
					dev_err_ratelimited(audio->dev, "source stop failed: %d\n",
							    err);
				/* Never replay a possibly published prefix. */
				return -EPIPE;
			}
		} else {
			struct lga_aoc_audio_hdr data_cmd = { };

			/* IN_AP_START was sent by prepare. */
			if (!st->active_in_aoc)
				return -EINVAL;
			/* The AoC kept writing during a pause or suspend. */
			if (cmd != SNDRV_PCM_TRIGGER_START) {
				ret = lga_aoc_capture_flush(st);
				if (ret < 0)
					return ret;
			}
			if (st->cap_builtin_mic) {
				ret = lga_aoc_audio_cmd(audio, true,
							LGA_AOC_CMD_IN_MIC_START_DATA,
							&data_cmd,
							sizeof(data_cmd),
							NULL, 0);
				if (ret < 0)
					return ret;
			}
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
		if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
			atomic_set(&st->running, 0);
			return lga_aoc_playback_stop(st);
		}

		/*
		 * Capture: the vendor driver sends no stop command here (its
		 * IN_AP_STOP comes at close); it reads the microphones'
		 * health parameter after each running built-in mic stream,
		 * for diagnosis only.
		 */
		if (atomic_xchg(&st->running, 0) && st->cap_builtin_mic)
			lga_aoc_capture_health(audio);
		return 0;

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
		return copy_to_iter(frames, bytes, iter) == bytes ? 0 : -EFAULT;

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

	return lga_aoc_publish(st, st->write_pos, st->write_bytes);
}

/*
 * Cellular call audio stays inside the AoC, as on the stock kernel: the
 * modem downlink (source 8) is bound to the speaker sink, which drives
 * TDM0, and the built-in microphones feed the modem uplink. The AP moves no
 * samples. Commands and order follow the stock driver
 * (aoc_telephony_mic_open, aoc_telephony_sink_open, prepare_phonecall):
 * DSP mode Telephony, the voice microphone list, MODEM_INPUT_START_2, bind,
 * the CPIF voice call notification, then MODEM_START. Teardown runs in
 * reverse, and the previous DSP mode is restored.
 *
 * The call owns TDM0. Media on the speaker sink gets -EBUSY meanwhile, and
 * the other way round. Neither the bind nor MODEM_START shows that the AoC
 * clocks TDM0, so the call never starts the amplifiers' TDM clock: both
 * CS35L43 stay powered down, and they are shut down again before the
 * downlink stops.
 */
static int lga_aoc_voice_stop_locked(struct lga_aoc_audio *audio)
{
	struct lga_aoc_voice *voice = &audio->voice;
	int ret;

	lockdep_assert_held(&voice->lock);
	voice->active = false;

	/* No downlink change while an amplifier may still be powered. */
	if (audio->tdm0) {
		ret = lga_aoc_tdm0_clock(audio, false);
		if (ret)
			goto fault;
	}

	if (voice->modem_started) {
		struct lga_aoc_audio_hdr stop = { };

		ret = lga_aoc_audio_strict(audio, false, LGA_AOC_CMD_OUT_MODEM_STOP,
					   &stop, sizeof(stop));
		if (ret < 0)
			goto fault;
		voice->modem_started = false;
	}

	if (voice->notified) {
		modem_voice_call_notify_event(MODEM_VOICE_CALL_OFF, NULL);
		voice->notified = false;
	}

	if (voice->bound) {
		struct lga_aoc_cmd_out_bind2 bind = {
			.src = LGA_AOC_VOICE_SRC,
			.dst = LGA_AOC_SINK_SPEAKER,
			.bind = 0,
		};

		ret = lga_aoc_audio_strict(audio, false, LGA_AOC_CMD_OUT_BIND2,
					   &bind, sizeof(bind));
		if (ret < 0)
			goto fault;
		voice->bound = false;
	}

	if (voice->mic_started) {
		struct lga_aoc_audio_hdr stop = { };

		ret = lga_aoc_audio_strict(audio, true, LGA_AOC_CMD_IN_MODEM_STOP,
					   &stop, sizeof(stop));
		if (ret < 0)
			goto fault;
		voice->mic_started = false;
	}

	if (voice->mode_saved) {
		struct lga_aoc_cmd_out_dsp_mode mode = {
			.mode = voice->mode_before,
		};

		ret = lga_aoc_audio_strict(audio, false,
					   LGA_AOC_CMD_OUT_DSP_MODE_SET,
					   &mode, sizeof(mode));
		if (ret < 0)
			goto fault;
		voice->mode_saved = false;
	}

	voice->faulted = false;
	lga_aoc_tdm0_release(audio, LGA_AOC_TDM0_VOICE);
	return 0;

fault:
	/* Keep TDM0 and every unconfirmed step for a retry. */
	voice->faulted = true;
	dev_err(audio->dev, "voice call teardown failed: %d\n", ret);
	return ret;
}

/* Only an attributed refusal shows a step was not applied. */
static int lga_aoc_voice_step(struct lga_aoc_audio *audio, bool *step,
			      bool is_input, u16 cmd_id, void *cmd, size_t len)
{
	int ret;

	*step = true;
	ret = lga_aoc_audio_strict(audio, is_input, cmd_id, cmd, len);
	if (ret == -EREMOTEIO)
		*step = false;
	return ret;
}

static int lga_aoc_voice_start_locked(struct lga_aoc_audio *audio)
{
	struct lga_aoc_voice *voice = &audio->voice;
	struct lga_aoc_cmd_out_dsp_mode mode = { };
	struct lga_aoc_cmd_in_param list = {
		.block = LGA_AOC_IN_BLOCK_MIC,
		.component = 0,
		.key = cpu_to_le32(LGA_AOC_IN_KEY_VOICE_PDM_LIST),
	};
	struct lga_aoc_cmd_in_modem_start2 mic = {
		/* The handset takes the built-in mics as echo reference too. */
		.mic_input_source = LGA_AOC_MODEM_IN_BUILTIN,
		.ref_input_source = LGA_AOC_MODEM_IN_BUILTIN,
	};
	struct lga_aoc_cmd_out_bind2 bind = {
		.src = LGA_AOC_VOICE_SRC,
		.dst = LGA_AOC_SINK_SPEAKER,
		.bind = 1,
	};
	struct lga_aoc_audio_hdr start = { };
	u8 pdm[LGA_AOC_PDM_SLOTS];
	u8 i, slot = 0, mic_mask;
	int ret, err;

	lockdep_assert_held(&voice->lock);

	mutex_lock(&audio->mixer_lock);
	mic_mask = audio->mic_mask;
	mutex_unlock(&audio->mixer_lock);
	if (!mic_mask)
		return -EINVAL;

	memset(pdm, LGA_AOC_PDM_SLOT_UNUSED, sizeof(pdm));
	for (i = 0; i < LGA_AOC_PDM_MAX_MICS && slot < LGA_AOC_PDM_SLOTS; i++) {
		if (mic_mask & BIT(i))
			pdm[slot++] = i;
	}
	static_assert(sizeof(list.val) == sizeof(pdm));
	memcpy(&list.val, pdm, sizeof(list.val));

	ret = lga_aoc_tdm0_claim(audio, LGA_AOC_TDM0_VOICE);
	if (ret)
		return ret;

	ret = lga_aoc_audio_query(audio, false, LGA_AOC_CMD_OUT_DSP_MODE_GET,
				  &mode, sizeof(mode));
	if (ret < 0)
		goto unwind;
	voice->mode_before = mode.mode;
	mode.mode = LGA_AOC_DSP_MODE_TELEPHONY;
	ret = lga_aoc_voice_step(audio, &voice->mode_saved, false,
				 LGA_AOC_CMD_OUT_DSP_MODE_SET, &mode, sizeof(mode));
	if (ret < 0)
		goto unwind;

	ret = lga_aoc_audio_strict(audio, true, LGA_AOC_CMD_IN_SET_PARAM,
				   &list, sizeof(list));
	if (ret < 0)
		goto unwind;

	/* The AoC DSP needs the uplink running before the downlink is bound. */
	ret = lga_aoc_voice_step(audio, &voice->mic_started, true,
				 LGA_AOC_CMD_IN_MODEM_START2, &mic, sizeof(mic));
	if (ret < 0)
		goto unwind;

	ret = lga_aoc_voice_step(audio, &voice->bound, false,
				 LGA_AOC_CMD_OUT_BIND2, &bind, sizeof(bind));
	if (ret < 0)
		goto unwind;

	/* The modem link stays awake for the call from here. */
	voice->notified = true;
	modem_voice_call_notify_event(MODEM_VOICE_CALL_ON, NULL);

	ret = lga_aoc_voice_step(audio, &voice->modem_started, false,
				 LGA_AOC_CMD_OUT_MODEM_START, &start, sizeof(start));
	if (ret < 0)
		goto unwind;

	voice->active = true;
	return 0;

unwind:
	err = lga_aoc_voice_stop_locked(audio);
	return err ?: ret;
}

static int lga_aoc_voice_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);

	guard(mutex)(&audio->voice.lock);
	ucontrol->value.integer.value[0] = audio->voice.active;
	return 0;
}

/* The AoC DSP mode (278), to check that a call restored it. */
static int lga_aoc_dsp_mode_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	struct lga_aoc_cmd_out_dsp_mode cmd = { };
	int ret;

	ret = lga_aoc_audio_query(audio, false, LGA_AOC_CMD_OUT_DSP_MODE_GET,
				  &cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	ucontrol->value.integer.value[0] = cmd.mode;
	return 0;
}

/* Writing 0 also retries a failed teardown. */
static int lga_aoc_voice_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	struct lga_aoc_voice *voice = &audio->voice;
	bool on = ucontrol->value.integer.value[0];
	int ret;

	guard(mutex)(&voice->lock);
	if (voice->faulted && on)
		return -EIO;
	if (voice->active == on && !voice->faulted)
		return 0;

	ret = on ? lga_aoc_voice_start_locked(audio) :
		   lga_aoc_voice_stop_locked(audio);
	return ret ?: 1;
}

/* Never leave CPIF holding the modem link for a call that is gone. */
static void lga_aoc_voice_shutdown(void *data)
{
	struct lga_aoc_audio *audio = data;
	struct lga_aoc_voice *voice = &audio->voice;

	guard(mutex)(&voice->lock);
	if (lga_aoc_voice_stop_locked(audio) && voice->notified) {
		modem_voice_call_notify_event(MODEM_VOICE_CALL_OFF, NULL);
		voice->notified = false;
	}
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

	if (val >= ARRAY_SIZE(lga_aoc_cap_src_texts))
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

	if (val < 0 || val > GENMASK(LGA_AOC_PDM_MAX_MICS - 1, 0))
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

/*
 * The speaker sink's processing state and the bitmap of sources bound to
 * it, as the AoC reports them (stock "Audio Sink 0 Processing State" and
 * "AoC Speaker Sink Channel Bitmap"). Read-only, for diagnosis.
 */
static int lga_aoc_spk_state_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	struct lga_aoc_cmd_out_sink_state cmd = {
		.sink = LGA_AOC_SINK_SPEAKER,
	};
	int ret;

	ret = lga_aoc_audio_query(audio, false, LGA_AOC_CMD_OUT_GET_SINK_STATE,
				  &cmd, sizeof(cmd));
	if (ret < 0)
		return ret;
	if (cmd.mode >= ARRAY_SIZE(lga_aoc_sink_state_texts))
		return -EPROTO;

	ucontrol->value.enumerated.item[0] = cmd.mode;
	return 0;
}

static int lga_aoc_spk_bitmap_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct lga_aoc_audio *audio = lga_aoc_comp_to_audio(comp);
	struct lga_aoc_cmd_out_sink_bitmaps cmd = { };
	int ret;

	/* The reply carries all five bitmaps; speaker is the first. */
	ret = lga_aoc_audio_query(audio, false, LGA_AOC_CMD_OUT_GET_SINK_BITMAPS,
				  &cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	ucontrol->value.integer.value[0] =
		le16_to_cpu(cmd.bitmap[LGA_AOC_SINK_SPEAKER]);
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
	SOC_SINGLE_BOOL_EXT("Voice Call Active", 0,
			    lga_aoc_voice_get, lga_aoc_voice_put),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "AoC DSP Mode",
		.access = SNDRV_CTL_ELEM_ACCESS_READ |
			  SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_soc_info_volsw,
		.get = lga_aoc_dsp_mode_get,
		.private_value = SOC_SINGLE_VALUE(SND_SOC_NOPM, 0, 0, U8_MAX,
						  0, 0),
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "AoC DSP State",
		.access = SNDRV_CTL_ELEM_ACCESS_READ,
		.info = snd_soc_info_enum_double,
		.get = lga_aoc_dsp_state_get,
		.private_value = (unsigned long)&lga_aoc_dsp_state_enum,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "AoC Speaker Sink State",
		.access = SNDRV_CTL_ELEM_ACCESS_READ |
			  SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_soc_info_enum_double,
		.get = lga_aoc_spk_state_get,
		.private_value = (unsigned long)&lga_aoc_sink_state_enum,
	},
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "AoC Speaker Sink Sources",
		.access = SNDRV_CTL_ELEM_ACCESS_READ |
			  SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_soc_info_volsw,
		.get = lga_aoc_spk_bitmap_get,
		.private_value = SOC_SINGLE_VALUE(SND_SOC_NOPM, 0, 0, U16_MAX,
						  0, 0),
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
	mutex_init(&audio->out_cmd_lock);
	mutex_init(&audio->in_cmd_lock);
	mutex_init(&audio->mixer_lock);
	mutex_init(&audio->voice.lock);
	atomic_set(&audio->cmd_seq, 0);

	/* Default mixer policy: Speaker route, Internal Mic, unmuted, full scale */
	audio->pb_route = LGA_AOC_SINK_SPEAKER;
	audio->cap_src = 0;
	audio->pb_unmuted = true;
	audio->pb_volume = LGA_AOC_PB_VOL_MAX;
	audio->mic_mask = GENMASK(LGA_AOC_PDM_MAX_MICS - 1, 0);

	audio->pb.audio = audio;
	audio->pb.bound_sink = LGA_AOC_SINK_NONE;
	audio->pb.pending_sink = LGA_AOC_SINK_NONE;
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

	if (audio->have_in_ctrl &&
	    !lga_aoc_find_service(aoc_dev, capture_service, &audio->cap.svc) &&
	    audio->cap.svc.type == LGA_AOC_SVC_RING &&
	    audio->cap.svc.up_size > 0)
		audio->cap.available = true;

	if (!audio->pb.available && !audio->cap.available) {
		dev_err(&pdev->dev,
			"no usable AoC audio IPC services found (%s / %s)\n",
			playback_service, capture_service);
		return -ENODEV;
	}

	/* Runs after the card is gone, as devm releases in reverse order. */
	ret = devm_add_action_or_reset(&pdev->dev, lga_aoc_voice_shutdown,
				       audio);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_component(&pdev->dev,
					      &lga_aoc_component_drv,
					      &lga_aoc_dai_drv, 1);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to register ASoC component\n");

	audio->use_dpcm = lga_aoc_find_amps(audio);
	if (audio->use_dpcm) {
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
	}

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

static struct platform_driver lga_aoc_audio_pdrv = {
	.probe = lga_aoc_audio_probe,
	.driver = {
		.name = LGA_AOC_AUDIO_DRV_NAME,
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
