// SPDX-License-Identifier: GPL-2.0-only
/*
 * The audio of the gs101 Always-on Compute (AoC) subsystem.
 *
 * The AoC owns the phone's audio interfaces and mixes what the AP plays.
 * The AP starts, stops and routes its streams with commands on the
 * audio_output_control queue, one at a time, each answered by the command
 * with its reply field set, or by a 4-byte error. Each playback entry point
 * (EP1 to EP7) takes its samples from a ring service, audio_playback0 to 6:
 * the AP appends, and the AoC's read counter tells how far it played. A
 * stream's buffer is ALSA's own: what the application puts in it goes on to
 * the ring as its pointer moves.
 *
 * Entry points are front ends; the AoC's interfaces (TDM_0 to the speaker
 * amplifiers) are back ends, and the TDM_0_RX Mixer binds entry points to
 * them.
 *
 * The built-in microphones record on the audio_input_control queue: the
 * AoC takes them in while the INTERNAL_MIC_TX back end runs, and writes what
 * they hear to the audio_capture0 ring for the record entry point, EP1 TX.
 * It records as the stock audio HAL has it record: the three mics through
 * its spatial module, which makes them a stereo stream, past a DC blocker,
 * raised 22 dB once the stream runs and turned back down to -40 dB after.
 *
 * Calls: the modem sends its downlink to the AoC and takes its uplink from
 * it; the AoC carries both between the modem and the phone's speakers and
 * microphones, with no samples through the AP. "Voice Call Switch" starts
 * that as the stock audio HAL does when its voice entry points start: the
 * microphones into the modem input, with the echo canceller's reference,
 * the modem downlink's rate converter on, the modem source bound to the
 * speaker sink, then the telephony modem started. A playback stream bound
 * to TDM_0 keeps the amplifiers' back end running meanwhile. Turning it
 * on or off waits 300 ms for the switch to stay so, as a sound server
 * probing the card turns devices on and straight off again, and one moving
 * a call to another output turns them off and straight on.
 *
 * On the loudspeaker the echo canceller needs what the amplifiers play, as
 * their voltage and current monitors measure it: they send that back on
 * TDM_0 while the "Speaker Feedback" front end runs, a stream with no data
 * for the AP, as stock's hostless capture. Without it the far side hears
 * itself.
 *
 * Then the call's speech processing (echo canceller, noise suppression,
 * equalisers) takes stock's tuning for the output, from the vendor image's
 * tuning files, and the call's volume is a level of that tuning's volume
 * table, as stock has it. (The per-source volume on the speakers' sink,
 * which stock sets for playback, stops the AoC (watchdog) when set for the
 * modem source.)
 */

#include <dt-bindings/sound/google,gs101-aoc.h>
#include <linux/completion.h>
#include <linux/firmware.h>
#include <linux/hrtimer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/rpmsg.h>
#include <linux/unaligned.h>
#include <linux/uio.h>
#include <linux/rpmsg/gs101_aoc.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define AOC_EPS				7
#define AOC_REPLY_TIMEOUT		msecs_to_jiffies(500)
#define AOC_CMD_MAX			64

/* Commands, and what their fields take */
#define CMD_AUDIO_OUTPUT_SOURCE		201
#define CMD_AUDIO_OUTPUT_SET_PARAMETER	209
#define CMD_AUDIO_OUTPUT_SET_PARAMETER_BULK 210
#define CMD_AUDIO_INPUT_MODEM_INPUT_STOP 211
#define CMD_AUDIO_INPUT_SET_MIC_HIGH_POWER_HW_GAIN 254
#define CMD_AUDIO_OUTPUT_TELEPHONY_MODEM_START 256
#define CMD_AUDIO_OUTPUT_TELEPHONY_MODEM_STOP 257
#define CMD_AUDIO_OUTPUT_DSP_MODE_SET	277
#define CMD_AUDIO_INPUT_MODEM_INPUT_START_2 324
#define CMD_AUDIO_OUTPUT_EP_SETUP	206
#define CMD_AUDIO_OUTPUT_BIND2		271
#define CMD_AUDIO_INPUT_AP_INPUT_START	208
#define CMD_AUDIO_INPUT_AP_INPUT_STOP	209
#define CMD_AUDIO_INPUT_MIC_RECORD_AP_SET_PARAMS 224
#define CMD_AUDIO_INPUT_SPATIAL_START	231
#define CMD_AUDIO_INPUT_SPATIAL_STOP	232
#define CMD_AUDIO_INPUT_SET_PARAMETER	233
#define CMD_AUDIO_INPUT_SET_MIC_DC_BLOCKER 252
#define CMD_AUDIO_INPUT_MIC_RECORD_AP_START_DATA 293
#define CMD_AUDIO_INPUT_SET_AP_MIC_INDEX 319

#define AOC_DATA_TYPE_CMD		0
#define AOC_SR_48KHZ			5
#define AOC_FMT_FIXED_POINT		1
#define AOC_WIDTH_16			1
#define AOC_WIDTH_24			2
#define AOC_WIDTH_32			3
#define AOC_EP_MODE_PLAYBACK		0
#define AOC_SINK_SPEAKER		0
#define AOC_PLAYBACK_WATERMARK		48000
#define AOC_INPUT_MIC			1
#define AOC_MIC_PROCESS_RAW		0
#define AOC_MIC_PROCESS_SPATIAL		1
#define AOC_MICS			4
#define AOC_NO_MIC			0xff
/* The phone's microphones, which the spatial module takes */
#define AOC_BUILTIN_MICS		3
/*
 * The record stream's gain, in dB, a parameter of the AoC's AP record
 * filter: stock's while recording, and while not.
 */
#define AOC_BLOCK_AP_RECORD		136
#define AOC_COMPONENT_AP_RECORD		30
#define AOC_KEY_GAIN_DB			16
#define AOC_RECORD_GAIN_DB		22
#define AOC_RECORD_GAIN_IDLE_DB		-40
/* How the AoC hands the record ring its samples */
#define AOC_RECORD_PERIOD_MS		10
#define AOC_RECORD_PERIODS		4

/* Calls */
#define AOC_SOURCE_MODEM		8
#define AOC_MODEM_INPUT_MIC		0
#define AOC_BLOCK_MODEM_DL		19
#define AOC_COMPONENT_ASRC		15
#define AOC_KEY_ASRC_MODE		1
#define AOC_ASRC_ON			1
/* The microphones' gain in high power mode, as stock sets it */
#define AOC_MIC_GAIN_CALL_CB		130
#define AOC_MIC_GAIN_MUTED_CB		-700
#define AOC_MIC_GAIN_IDLE_CB		0
#define AOC_VOICE_DEBOUNCE		msecs_to_jiffies(300)

/*
 * The call's speech processing (Fortemedia's: echo canceller, noise
 * suppression, equalisers, downlink volume), a component of the modem
 * block, with its processing budget (MCPS) beside it. Its tuning comes in
 * the bulk ring, one buffer at a time.
 */
#define AOC_COMPONENT_FM		3
#define AOC_COMPONENT_VOICE_MCPS	31
#define AOC_MCPS_HIGH			0	/* 450 MCPS */
#define AOC_MCPS_LOW			1	/* 300 MCPS */
#define AOC_FM_KEY_PARAMS		0x10
#define AOC_FM_KEY_VOLUME_TABLE		0x11
#define AOC_FM_KEY_VOLUME_LEVEL		0x12
#define AOC_FM_TYPE_INFO		0
#define AOC_FM_TYPE_TUNING		2
#define AOC_BULK_SIZE			SZ_16K
/* Wideband speech, the tuning stock applies to narrowband calls too */
#define AOC_CALL_BAND			16000

/* The values of CMD_AUDIO_OUTPUT_DSP_MODE_SET */
enum aoc_dsp_mode {
	AOC_DSP_MODE_AMBIENT,
	AOC_DSP_MODE_RECORD,
	AOC_DSP_MODE_TELEPHONY,
};
/*
 * The call's volume: a level of the tuning's downlink volume table, which
 * stock's tuning files give seven of, as stock's call volume does.
 */
#define AOC_FM_LEVELS			7
#define AOC_FM_LEVEL_DEFAULT		4

struct aoc_cmd_hdr {
	u8 type;
	u8 cntr;
	__le16 len;
	__le16 id;
	__le16 reply;
} __packed;

struct aoc_cmd_source {
	struct aoc_cmd_hdr hdr;
	u8 source;
	u8 on;
} __packed;

struct aoc_cmd_bind {
	struct aoc_cmd_hdr hdr;
	u8 src;
	u8 dst;
	u8 bind;
} __packed;

struct aoc_cmd_u8 {
	struct aoc_cmd_hdr hdr;
	u8 val;
} __packed;

struct aoc_cmd_parameter {
	struct aoc_cmd_hdr hdr;
	u8 block;
	u8 component;
	__le32 key;
	__le32 val;
} __packed;

struct aoc_cmd_bulk {
	struct aoc_cmd_hdr hdr;
	u8 block;
	u8 component;
	__le32 tx_offset;
	__le32 tx_address;
	__le32 tx_size;
} __packed;

/* What each buffer of the speech processing's tuning begins with */
struct aoc_fm_hdr {
	__le16 type;
	__le16 size;	/* with this header */
	__le32 key;
	__le32 len;	/* after this header */
} __packed;

/* What the processing runs on; stock leaves the rest all ones */
struct aoc_fm_info {
	struct aoc_fm_hdr hdr;
	u8 unused0[6];
	__le16 band;
	u8 unused1[4];
	__le16 mics;
	u8 unused2[6];
} __packed;

struct aoc_fm_volume_table {
	struct aoc_fm_hdr hdr;
	__le32 levels;
	__le32 level_size;
} __packed;

struct aoc_cmd_s32 {
	struct aoc_cmd_hdr hdr;
	__le32 val;
} __packed;

struct aoc_cmd_modem_input {
	struct aoc_cmd_hdr hdr;
	u8 mic;
	u8 ref;
} __packed;

struct aoc_cmd_record_params {
	struct aoc_cmd_hdr hdr;
	u8 chan;
	u8 bits;
	u8 sr;
	u8 format;
	u8 offset;
	u8 pdm_mask;
	u8 period_ms;
	u8 num_periods;
	u8 interleaving[AOC_MICS];
	u8 sample_rate;
	u8 mic_process;
} __packed;

struct aoc_cmd_ep_setup {
	struct aoc_cmd_hdr hdr;
	__le32 address;
	__le32 watermark;
	__le32 length;
	u8 chan;
	u8 bits;
	u8 sr;
	u8 format;
	u8 offset;
	u8 channel;
	u8 wraparound;
	u8 mode;
} __packed;

struct gs101_aoc_audio;

/**
 * struct aoc_stream - one entry point's stream.
 * @aoc:	the audio.
 * @substream:	the stream, while open.
 * @ring:	the entry point's ring.
 * @ep:		the entry point, from 0.
 * @capture:	it records, from a ring the AoC writes.
 * @base:	the ring's write counter when the stream was prepared.
 * @pushed:	how far into the stream the ring has it, in frames, as
 *		the application's pointer counts them.
 * @pulled:	what a record stream took from the ring, in bytes.
 * @push_lock:	one copy to or from the ring at a time.
 * @period_at:	the AoC's read counter at the last period reported,
 *		or @pulled at it when recording.
 * @timer:	looks at the AoC's progress once a period.
 * @period_work: reports the periods it played.
 * @period:	a period's length.
 */
struct aoc_stream {
	struct gs101_aoc_audio *aoc;
	struct snd_pcm_substream *substream;
	struct gs101_aoc_ring *ring;
	unsigned int ep;
	bool capture;
	u32 base;
	snd_pcm_uframes_t pushed;
	u32 pulled;
	struct mutex push_lock; /* one copy to the ring at a time */
	u32 period_at;
	struct hrtimer timer;
	struct work_struct period_work;
	ktime_t period;
};

/**
 * struct gs101_aoc_audio - the AoC's audio.
 * @dev:	its device, on the audio_output_control queue.
 * @rpdev:	that queue's rpmsg device.
 * @input:	the endpoint on the audio_input_control queue.
 * @cmd_lock:	one command at a time.
 * @reply:	the answer to the command has come.
 * @reply_buf:	the answer.
 * @reply_len:	its length; negative until it comes.
 * @cntr:	the commands' counter.
 * @routes:	the entry points bound to TDM_0, by bit.
 * @mics_on:	the AoC takes the microphones in.
 * @spatial_on:	its spatial module runs.
 * @streams:	the entry points' streams.
 * @record:	the record entry point's stream.
 * @voice_lock:	the call's fields below and its commands.
 * @voice_work:	starts or stops the call path once the switch stays so.
 * @voice_wanted: "Voice Call Switch" is on.
 * @voice_on:	the AoC carries a call.
 * @mic_live:	the other side of a call hears the microphones.
 * @dsp_mode:	the AoC's DSP mode, as last set.
 * @tuning:	the call's speech processing tuning, by output.
 * @level:	the call's volume, a level of the tuning's table.
 * @levels:	the levels of the table sent last; 0 before one is.
 * @bulk:	a buffer for the bulk ring.
 */
struct gs101_aoc_audio {
	struct device *dev;
	struct rpmsg_device *rpdev;
	struct rpmsg_endpoint *input;
	struct mutex cmd_lock; /* one command at a time */
	struct completion reply;
	u8 reply_buf[AOC_CMD_MAX];
	int reply_len;
	u8 cntr;
	unsigned long routes;
	bool mics_on;
	bool spatial_on;
	struct aoc_stream streams[AOC_EPS];
	struct aoc_stream record;
	struct mutex voice_lock; /* the call path and its fields */
	struct delayed_work voice_work;
	bool voice_wanted;
	bool voice_on;
	bool mic_live;
	unsigned int dsp_mode;
	unsigned int tuning;
	unsigned int level;
	unsigned int levels;
	u8 *bulk;
};

static void aoc_reply(struct gs101_aoc_audio *aoc, void *data, int len)
{
	/* An answer that comes after its command timed out is dropped. */
	if (completion_done(&aoc->reply))
		return;

	aoc->reply_len = min_t(int, len, sizeof(aoc->reply_buf));
	memcpy(aoc->reply_buf, data, aoc->reply_len);
	complete(&aoc->reply);
}

static int aoc_rx(struct rpmsg_device *rpdev, void *data, int len, void *priv,
		  u32 addr)
{
	aoc_reply(dev_get_drvdata(&rpdev->dev), data, len);
	return 0;
}

static int aoc_input_rx(struct rpmsg_device *rpdev, void *data, int len,
			void *priv, u32 addr)
{
	aoc_reply(priv, data, len);
	return 0;
}

/* Commands on either queue take turns, so they share one answer. */
static int aoc_cmd_on(struct gs101_aoc_audio *aoc, struct rpmsg_endpoint *ept,
		      u16 id, void *cmd, size_t len, bool quiet)
{
	struct aoc_cmd_hdr *hdr = cmd;
	int ret;

	mutex_lock(&aoc->cmd_lock);

	hdr->type = AOC_DATA_TYPE_CMD;
	hdr->cntr = ++aoc->cntr;
	hdr->len = cpu_to_le16(len);
	hdr->id = cpu_to_le16(id);
	hdr->reply = 0;

	aoc->reply_len = -1;
	reinit_completion(&aoc->reply);
	ret = rpmsg_send(ept, cmd, len);
	if (ret)
		goto out;

	if (!wait_for_completion_timeout(&aoc->reply, AOC_REPLY_TIMEOUT)) {
		/* Drop a late answer. */
		complete(&aoc->reply);
		dev_err(aoc->dev, "no answer to command %u\n", id);
		ret = -ETIMEDOUT;
		goto out;
	}

	/* Woken by remove(), with no answer. */
	if (aoc->reply_len < 0) {
		ret = -ENODEV;
		goto out;
	}

	if (aoc->reply_len == sizeof(u32)) {
		if (!quiet)
			dev_err(aoc->dev, "command %u failed: %#x\n", id,
				get_unaligned_le32(aoc->reply_buf));
		ret = -EIO;
	} else if (aoc->reply_len >= sizeof(*hdr) &&
		   ((struct aoc_cmd_hdr *)aoc->reply_buf)->reply) {
		if (!quiet)
			dev_err(aoc->dev, "command %u failed: %d\n", id,
				(s16)le16_to_cpu(((struct aoc_cmd_hdr *)aoc->reply_buf)->reply));
		ret = -EIO;
	}
out:
	mutex_unlock(&aoc->cmd_lock);
	return ret;
}

static int aoc_cmd(struct gs101_aoc_audio *aoc, u16 id, void *cmd, size_t len)
{
	return aoc_cmd_on(aoc, aoc->rpdev->ept, id, cmd, len, false);
}

static int aoc_input_cmd(struct gs101_aoc_audio *aoc, u16 id, void *cmd,
			 size_t len)
{
	return aoc_cmd_on(aoc, aoc->input, id, cmd, len, false);
}

/* A stream's stop: an AoC that is stopping has nothing left to stop. */
static int aoc_stop_cmd(int ret)
{
	return ret == -ENODEV ? 0 : ret;
}

static int aoc_input_cmd_u8(struct gs101_aoc_audio *aoc, u16 id, u8 val)
{
	struct aoc_cmd_u8 cmd = { .val = val };

	return aoc_input_cmd(aoc, id, &cmd, sizeof(cmd));
}

static int aoc_input_cmd_hdr(struct gs101_aoc_audio *aoc, u16 id)
{
	struct aoc_cmd_hdr cmd;

	return aoc_input_cmd(aoc, id, &cmd, sizeof(cmd));
}

/* The AoC takes it once the stream runs, as stock sets it. */
static int aoc_record_gain(struct gs101_aoc_audio *aoc, int db)
{
	struct aoc_cmd_parameter cmd = {
		.block = AOC_BLOCK_AP_RECORD,
		.component = AOC_COMPONENT_AP_RECORD,
		.key = cpu_to_le32(AOC_KEY_GAIN_DB),
		.val = cpu_to_le32(db),
	};

	return aoc_input_cmd(aoc, CMD_AUDIO_INPUT_SET_PARAMETER, &cmd,
			     sizeof(cmd));
}

static int aoc_source(struct gs101_aoc_audio *aoc, unsigned int ep, bool on)
{
	struct aoc_cmd_source cmd = { .source = ep, .on = on };

	return aoc_cmd(aoc, CMD_AUDIO_OUTPUT_SOURCE, &cmd, sizeof(cmd));
}

static int aoc_bind_quiet(struct gs101_aoc_audio *aoc, unsigned int ep,
			  unsigned int sink, bool on, bool quiet)
{
	struct aoc_cmd_bind cmd = { .src = ep, .dst = sink, .bind = on };

	return aoc_cmd_on(aoc, aoc->rpdev->ept, CMD_AUDIO_OUTPUT_BIND2, &cmd,
			  sizeof(cmd), quiet);
}

static int aoc_bind(struct gs101_aoc_audio *aoc, unsigned int ep,
		    unsigned int sink, bool on)
{
	return aoc_bind_quiet(aoc, ep, sink, on, false);
}

/* ---- Entry points ---- */

/*
 * Periods, in frames at 48 kHz, as the stock audio HAL sets each entry
 * point up: with others the AoC's mixer and the stream drift apart.
 */
static const struct {
	unsigned int period;
	unsigned int periods;
} aoc_ep_geometry[AOC_EPS] = {
	[0] = { 48, 40 },	/* EP1: low latency, mmap */
	[1] = { 480, 4 },	/* EP2: low latency */
	[5] = { 960, 4 },	/* EP6: deep buffer */
};

static const struct snd_pcm_hardware aoc_playback_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		/* Every move of the application's pointer reaches ack. */
		SNDRV_PCM_INFO_SYNC_APPLPTR,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = 96 * 1024,
	.period_bytes_min = 64,
	.period_bytes_max = 16 * 1024,
	.periods_min = 2,
	.periods_max = 64,
};

/* The spatial module makes a stereo stream. */
static const struct snd_pcm_hardware aoc_capture_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = 64 * 1024,
	.period_bytes_min = 64,
	.period_bytes_max = 16 * 1024,
	.periods_min = 2,
	.periods_max = 64,
};

/*
 * The feedback front end moves no data: the AoC keeps the amplifiers'
 * feedback. Its pointer stays put, so nothing waits on it but the holder.
 */
static const struct snd_pcm_hardware aoc_feedback_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S32_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = PAGE_SIZE,
	.period_bytes_min = 64,
	.period_bytes_max = PAGE_SIZE / 2,
	.periods_min = 2,
	.periods_max = 4,
};

/*
 * A back end's substream shares its front end's runtime, and so its private
 * data: only the front end's own operations act on the stream.
 */
static struct aoc_stream *aoc_substream_stream(struct snd_pcm_substream *substream)
{
	if (snd_soc_substream_to_rtd(substream)->dai_link->no_pcm)
		return NULL;

	return substream->runtime->private_data;
}

/* What the AoC played of this stream, in bytes. */
static u32 aoc_played(struct aoc_stream *s)
{
	s32 played = gs101_aoc_ring_taken(s->ring, GS101_AOC_RING_DOWN) - s->base;

	/* What was in the ring before the stream is not the stream's. */
	return played > 0 ? played : 0;
}

/*
 * Copies what the application has written since the last time to the ring.
 * ALSA keeps it within a buffer of what the AoC has played, and the ring is
 * larger than that.
 */
static int aoc_push(struct aoc_stream *s)
{
	struct snd_pcm_runtime *runtime = s->substream->runtime;
	snd_pcm_uframes_t appl = READ_ONCE(runtime->control->appl_ptr);
	snd_pcm_sframes_t n;
	int ret = 0;

	mutex_lock(&s->push_lock);

	n = appl - s->pushed;
	if (n < 0)
		n += runtime->boundary;

	while (n > 0) {
		snd_pcm_uframes_t off = s->pushed % runtime->buffer_size;
		snd_pcm_uframes_t frames = min_t(snd_pcm_uframes_t, n,
						 runtime->buffer_size - off);
		struct kvec kv = {
			.iov_base = runtime->dma_area + frames_to_bytes(runtime, off),
			.iov_len = frames_to_bytes(runtime, frames),
		};
		struct iov_iter from;
		ssize_t written;

		iov_iter_kvec(&from, ITER_SOURCE, &kv, 1, kv.iov_len);
		written = gs101_aoc_ring_write(s->ring, &from, kv.iov_len);
		if (written != kv.iov_len) {
			ret = written < 0 ? written : -EIO;
			break;
		}

		s->pushed += frames;
		if (s->pushed >= runtime->boundary)
			s->pushed -= runtime->boundary;
		n -= frames;
	}

	mutex_unlock(&s->push_lock);
	return ret;
}

/*
 * Copies what the AoC recorded since the last time into the buffer, in
 * whole frames. ALSA tells an application that did not read in time.
 */
static int aoc_pull(struct aoc_stream *s)
{
	struct snd_pcm_runtime *runtime = s->substream->runtime;
	u32 buffer_bytes = frames_to_bytes(runtime, runtime->buffer_size);
	u32 frame_bytes = frames_to_bytes(runtime, 1);
	u32 n;
	int ret = 0;

	mutex_lock(&s->push_lock);

	n = gs101_aoc_ring_written(s->ring, GS101_AOC_RING_UP) -
	    gs101_aoc_ring_taken(s->ring, GS101_AOC_RING_UP);
	n -= n % frame_bytes;

	while (n > 0) {
		u32 off = s->pulled % buffer_bytes;
		struct kvec kv = {
			.iov_base = runtime->dma_area + off,
			.iov_len = min(n, buffer_bytes - off),
		};
		struct iov_iter to;
		ssize_t got;

		iov_iter_kvec(&to, ITER_DEST, &kv, 1, kv.iov_len);
		got = gs101_aoc_ring_read(s->ring, &to, kv.iov_len);
		if (got != kv.iov_len) {
			ret = got < 0 ? got : -EIO;
			break;
		}

		s->pulled += got;
		n -= got;
	}

	mutex_unlock(&s->push_lock);
	return ret;
}

static void aoc_period_work(struct work_struct *work)
{
	struct aoc_stream *s = container_of(work, struct aoc_stream, period_work);
	struct snd_pcm_runtime *runtime = s->substream->runtime;
	u32 period_bytes = frames_to_bytes(runtime, runtime->period_size);
	u32 played;

	if (s->capture) {
		aoc_pull(s);
		played = s->pulled;
	} else {
		aoc_push(s);
		played = aoc_played(s);
	}

	if (played - s->period_at < period_bytes)
		return;

	s->period_at = played - (played - s->period_at) % period_bytes;
	snd_pcm_period_elapsed(s->substream);
}

static enum hrtimer_restart aoc_period_timer(struct hrtimer *timer)
{
	struct aoc_stream *s = container_of(timer, struct aoc_stream, timer);

	queue_work(system_highpri_wq, &s->period_work);
	hrtimer_forward_now(timer, s->period);
	return HRTIMER_RESTART;
}

static int aoc_record_open(struct gs101_aoc_audio *aoc,
			   struct snd_pcm_substream *substream)
{
	struct aoc_stream *s = &aoc->record;

	s->ring = gs101_aoc_ring_get(aoc->rpdev, "audio_capture0");
	if (IS_ERR(s->ring)) {
		dev_err(aoc->dev, "no audio_capture0\n");
		return PTR_ERR(s->ring);
	}
	if (!gs101_aoc_ring_size(s->ring, GS101_AOC_RING_UP))
		return -ENODEV;

	substream->runtime->hw = aoc_capture_hw;
	s->substream = substream;
	substream->runtime->private_data = s;
	return 0;
}

static int aoc_pcm_open(struct snd_soc_component *component,
			struct snd_pcm_substream *substream)
{
	struct gs101_aoc_audio *aoc = snd_soc_component_get_drvdata(component);
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct aoc_stream *s;
	char name[24];
	int ret;

	/* Back ends have no stream of their own. */
	if (rtd->dai_link->no_pcm)
		return 0;

	if (cpu->id == GS101_AOC_EP1_TX &&
	    substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		return aoc_record_open(aoc, substream);

	/* No private data: every other operation leaves it be. */
	if (cpu->id == GS101_AOC_FEEDBACK_TX &&
	    substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		runtime->hw = aoc_feedback_hw;
		return 0;
	}

	if (cpu->id >= AOC_EPS || substream->stream != SNDRV_PCM_STREAM_PLAYBACK)
		return -EINVAL;

	s = &aoc->streams[cpu->id];
	snprintf(name, sizeof(name), "audio_playback%u", cpu->id);
	s->ring = gs101_aoc_ring_get(aoc->rpdev, name);
	if (IS_ERR(s->ring)) {
		dev_err(aoc->dev, "no %s\n", name);
		return PTR_ERR(s->ring);
	}
	if (gs101_aoc_ring_size(s->ring, GS101_AOC_RING_DOWN) <
	    aoc_playback_hw.buffer_bytes_max)
		return -ENODEV;

	runtime->hw = aoc_playback_hw;
	if (aoc_ep_geometry[cpu->id].period) {
		unsigned int period = aoc_ep_geometry[cpu->id].period;
		unsigned int periods = aoc_ep_geometry[cpu->id].periods;

		ret = snd_pcm_hw_constraint_minmax(runtime,
						   SNDRV_PCM_HW_PARAM_PERIOD_SIZE,
						   period, period);
		if (ret < 0)
			return ret;
		ret = snd_pcm_hw_constraint_minmax(runtime,
						   SNDRV_PCM_HW_PARAM_PERIODS,
						   periods, periods);
		if (ret < 0)
			return ret;
	}

	s->substream = substream;
	runtime->private_data = s;
	return 0;
}

static int aoc_pcm_close(struct snd_soc_component *component,
			 struct snd_pcm_substream *substream)
{
	struct aoc_stream *s = aoc_substream_stream(substream);

	if (!s)
		return 0;

	hrtimer_cancel(&s->timer);
	cancel_work_sync(&s->period_work);
	s->substream = NULL;
	return 0;
}

/* The spatial module takes the three mics, past the DC blocker. */
static int aoc_record_hw_params(struct gs101_aoc_audio *aoc,
				struct snd_pcm_hw_params *params)
{
	struct aoc_cmd_record_params cmd = {
		.chan = params_channels(params),
		.sr = AOC_SR_48KHZ,
		.format = AOC_FMT_FIXED_POINT,
		.period_ms = AOC_RECORD_PERIOD_MS,
		.num_periods = AOC_RECORD_PERIODS,
		.sample_rate = AOC_SR_48KHZ,
		.mic_process = AOC_MIC_PROCESS_SPATIAL,
	};
	unsigned int i;
	int ret;

	ret = aoc_input_cmd_u8(aoc, CMD_AUDIO_INPUT_SET_MIC_DC_BLOCKER, 1);
	if (ret)
		return ret;
	if (!aoc->spatial_on) {
		ret = aoc_input_cmd_hdr(aoc, CMD_AUDIO_INPUT_SPATIAL_START);
		if (ret)
			return ret;
		aoc->spatial_on = true;
	}

	switch (params_width(params)) {
	case 16:
		cmd.bits = AOC_WIDTH_16;
		break;
	case 32:
		cmd.bits = AOC_WIDTH_32;
		break;
	default:
		return -EINVAL;
	}

	for (i = 0; i < AOC_MICS; i++) {
		if (i < AOC_BUILTIN_MICS) {
			cmd.interleaving[i] = i;
			cmd.pdm_mask |= BIT(i);
		} else {
			cmd.interleaving[i] = AOC_NO_MIC;
		}
	}

	return aoc_input_cmd(aoc, CMD_AUDIO_INPUT_MIC_RECORD_AP_SET_PARAMS,
			     &cmd, sizeof(cmd));
}

static int aoc_pcm_hw_params(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params)
{
	struct gs101_aoc_audio *aoc = snd_soc_component_get_drvdata(component);
	struct aoc_stream *s = aoc_substream_stream(substream);
	struct aoc_cmd_ep_setup cmd = {
		.watermark = cpu_to_le32(AOC_PLAYBACK_WATERMARK),
		.chan = params_channels(params),
		.sr = AOC_SR_48KHZ,
		.format = AOC_FMT_FIXED_POINT,
		.wraparound = 1,
		.mode = AOC_EP_MODE_PLAYBACK,
	};

	if (!s)
		return 0;
	if (s->capture)
		return aoc_record_hw_params(aoc, params);

	switch (params_width(params)) {
	case 16:
		cmd.bits = AOC_WIDTH_16;
		break;
	case 24:
		cmd.bits = AOC_WIDTH_24;
		break;
	case 32:
		cmd.bits = AOC_WIDTH_32;
		break;
	default:
		return -EINVAL;
	}
	cmd.channel = s->ep;

	return aoc_cmd(aoc, CMD_AUDIO_OUTPUT_EP_SETUP, &cmd, sizeof(cmd));
}

static int aoc_pcm_hw_free(struct snd_soc_component *component,
			   struct snd_pcm_substream *substream)
{
	struct gs101_aoc_audio *aoc = snd_soc_component_get_drvdata(component);
	struct aoc_stream *s = aoc_substream_stream(substream);

	if (!s || !s->capture || !aoc->spatial_on)
		return 0;

	aoc->spatial_on = false;
	return aoc_stop_cmd(aoc_input_cmd_hdr(aoc, CMD_AUDIO_INPUT_SPATIAL_STOP));
}

static int aoc_pcm_prepare(struct snd_soc_component *component,
			   struct snd_pcm_substream *substream)
{
	struct aoc_stream *s = aoc_substream_stream(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;

	if (!s)
		return 0;

	if (s->capture) {
		s->pulled = 0;
		s->period_at = 0;
		s->period = ns_to_ktime(div_u64((u64)runtime->period_size *
						NSEC_PER_SEC, runtime->rate));
		return 0;
	}

	/* The stream starts after what the ring holds already. */
	s->base = gs101_aoc_ring_written(s->ring, GS101_AOC_RING_DOWN);
	s->pushed = runtime->control->appl_ptr;
	s->period_at = 0;
	s->period = ns_to_ktime(div_u64((u64)runtime->period_size *
					NSEC_PER_SEC, runtime->rate));
	return 0;
}

static int aoc_pcm_trigger(struct snd_soc_component *component,
			   struct snd_pcm_substream *substream, int cmd)
{
	struct gs101_aoc_audio *aoc = snd_soc_component_get_drvdata(component);
	struct aoc_stream *s = aoc_substream_stream(substream);
	int ret;

	if (!s)
		return 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (s->capture) {
			/* The recording starts now, not when the mics did. */
			gs101_aoc_ring_discard(s->ring);
			ret = aoc_input_cmd_u8(aoc, CMD_AUDIO_INPUT_SET_AP_MIC_INDEX,
					       AOC_MIC_PROCESS_SPATIAL);
			if (ret)
				return ret;
			ret = aoc_input_cmd_hdr(aoc,
						CMD_AUDIO_INPUT_MIC_RECORD_AP_START_DATA);
			if (ret)
				return ret;
			ret = aoc_record_gain(aoc, AOC_RECORD_GAIN_DB);
			if (ret)
				return ret;
			hrtimer_start(&s->timer, s->period, HRTIMER_MODE_REL);
			return 0;
		}
		ret = aoc_push(s);
		if (ret)
			return ret;
		ret = aoc_source(aoc, s->ep, true);
		if (ret)
			return ret;
		hrtimer_start(&s->timer, s->period, HRTIMER_MODE_REL);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		hrtimer_cancel(&s->timer);
		/* The AoC records until its mics stop, with the back end. */
		if (s->capture)
			return 0;
		return aoc_source(aoc, s->ep, false);
	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t aoc_pcm_pointer(struct snd_soc_component *component,
					 struct snd_pcm_substream *substream)
{
	struct aoc_stream *s = aoc_substream_stream(substream);
	struct snd_pcm_runtime *runtime = substream->runtime;

	if (!s)
		return 0;
	if (s->capture)
		return bytes_to_frames(runtime, s->pulled %
				       snd_pcm_lib_buffer_bytes(substream));

	return bytes_to_frames(runtime, aoc_played(s) %
			       snd_pcm_lib_buffer_bytes(substream));
}

static int aoc_pcm_ack(struct snd_soc_component *component,
		       struct snd_pcm_substream *substream)
{
	struct aoc_stream *s = aoc_substream_stream(substream);

	return s && !s->capture ? aoc_push(s) : 0;
}

static int aoc_pcm_new(struct snd_soc_component *component,
		       struct snd_soc_pcm_runtime *rtd)
{
	if (rtd->dai_link->no_pcm)
		return 0;

	/* Starting and stopping a stream are commands, which wait. */
	rtd->pcm->nonatomic = true;
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_VMALLOC, NULL,
				       0, aoc_playback_hw.buffer_bytes_max);
	return 0;
}

/* ---- Calls ---- */

static struct gs101_aoc_audio *aoc_of(struct snd_kcontrol *kcontrol)
{
	return snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
}

static int aoc_cmd_hdr_only(struct gs101_aoc_audio *aoc, u16 id)
{
	struct aoc_cmd_hdr cmd;

	return aoc_cmd(aoc, id, &cmd, sizeof(cmd));
}

static int aoc_mic_gain(struct gs101_aoc_audio *aoc, int cb)
{
	struct aoc_cmd_s32 cmd = { .val = cpu_to_le32(cb) };

	return aoc_input_cmd(aoc, CMD_AUDIO_INPUT_SET_MIC_HIGH_POWER_HW_GAIN,
			     &cmd, sizeof(cmd));
}

static int aoc_call_mic_gain(struct gs101_aoc_audio *aoc)
{
	return aoc_mic_gain(aoc, aoc->mic_live ? AOC_MIC_GAIN_CALL_CB :
						 AOC_MIC_GAIN_MUTED_CB);
}

/*
 * The stock tuning files, one per output (the vendor image's
 * /vendor/etc/aoc), each a stream of "FV_SAM" tokens: a customer section,
 * in it modes (an output and a condition), in each mode a block of
 * parameters per rate and direction, the downlink's followed by its volume
 * table.
 */
static const struct {
	const char *name;
	const char *file;
	u8 id;		/* the output, in the file */
	u16 mics;	/* the microphones its processing takes */
} aoc_tunings[] = {
	{ "Handset", "google/gs101-aoc/HANDSET.dat", 0x00, 2 },
	{ "Handsfree", "google/gs101-aoc/HANDSFREE.dat", 0x20, 3 },
};

#define FVSAM_VERSION	0xffff
#define FVSAM_CUSTOMER	0xfefe
#define FVSAM_MODE	0xf0f0
#define FVSAM_PARAMS	0xf1f1
#define FVSAM_CONDITION_CALL 0	/* not TTY, hearing aid... */

struct aoc_fvsam {
	const u8 *tx, *rx, *vol;
	u16 tx_len, rx_len;
	u8 levels;
	u16 level_size;
};

static int aoc_fvsam_find(const u8 *b, size_t n, u8 dev, u8 tx_id,
			  struct aoc_fvsam *p)
{
	bool customer = false, mode = false;
	size_t i = 0;

	memset(p, 0, sizeof(*p));
	while (i + 16 <= n) {
		if (memcmp(b + i, "FV_SAM", 6)) {
			i++;
			continue;
		}
		switch (get_unaligned_le16(b + i + 6)) {
		case FVSAM_VERSION:
			i += 12;
			break;
		case FVSAM_CUSTOMER:
			customer = !get_unaligned_le16(b + i + 8);
			i += 14 + (customer ? 0 : get_unaligned_le32(b + i + 10));
			break;
		case FVSAM_MODE:
			mode = customer && b[i + 8] == dev &&
			       b[i + 9] == FVSAM_CONDITION_CALL;
			i += 12 + (customer && !mode ?
				   get_unaligned_le16(b + i + 10) : 0);
			break;
		case FVSAM_PARAMS: {
			u8 id = b[i + 8], levels = b[i + 9];
			u16 level_size = get_unaligned_le16(b + i + 10);
			u16 len = get_unaligned_le16(b + i + 12);
			u16 total = get_unaligned_le16(b + i + 14);
			const u8 *data = b + i + 16;

			if (i + 16 + total > n ||
			    len + (size_t)levels * level_size > total)
				return -EINVAL;
			if (mode && id == tx_id) {
				p->tx = data;
				p->tx_len = len;
			} else if (mode && id == tx_id + 1) {
				p->rx = data;
				p->rx_len = len;
				p->vol = data + len;
				p->levels = levels;
				p->level_size = level_size;
			}
			if (p->tx && p->rx)
				return 0;
			i += 16 + total;
			break;
		}
		default:
			i++;
		}
	}
	return -ENOENT;
}

static int aoc_voice_param(struct gs101_aoc_audio *aoc, u8 component,
			   u32 key, u32 val)
{
	struct aoc_cmd_parameter cmd = {
		.block = AOC_BLOCK_MODEM_DL,
		.component = component,
		.key = cpu_to_le32(key),
		.val = cpu_to_le32(val),
	};

	return aoc_cmd(aoc, CMD_AUDIO_OUTPUT_SET_PARAMETER, &cmd, sizeof(cmd));
}

/* @hdr and @data, back to back in one buffer of the bulk ring */
static int aoc_fm_bulk(struct gs101_aoc_audio *aoc,
		       struct gs101_aoc_ring *ring, const void *hdr,
		       size_t hdr_len, const void *data, size_t len)
{
	struct aoc_cmd_bulk cmd = {
		.block = AOC_BLOCK_MODEM_DL,
		.component = AOC_COMPONENT_FM,
		.tx_size = cpu_to_le32(hdr_len + len),
	};
	ssize_t written;

	if (hdr_len + len > AOC_BULK_SIZE)
		return -E2BIG;

	memset(aoc->bulk, 0, AOC_BULK_SIZE);
	memcpy(aoc->bulk, hdr, hdr_len);
	if (len)
		memcpy(aoc->bulk + hdr_len, data, len);

	/*
	 * As stock, a whole ring's worth each time, over the last: the
	 * buffer starts where the command says, at the ring's start.
	 */
	written = gs101_aoc_ring_put(ring, aoc->bulk, AOC_BULK_SIZE);
	if (written < 0)
		return written;

	return aoc_cmd(aoc, CMD_AUDIO_OUTPUT_SET_PARAMETER_BULK, &cmd,
		       sizeof(cmd));
}

static int aoc_fm_tuning(struct gs101_aoc_audio *aoc,
			 struct gs101_aoc_ring *ring, const u8 *data, u16 len)
{
	struct aoc_fm_hdr hdr = {
		.type = cpu_to_le16(AOC_FM_TYPE_TUNING),
		.size = cpu_to_le16(sizeof(hdr) + len),
		.key = cpu_to_le32(AOC_FM_KEY_PARAMS),
		.len = cpu_to_le32(len),
	};

	return aoc_fm_bulk(aoc, ring, &hdr, sizeof(hdr), data, len);
}

/*
 * voice_lock held. The stock audio HAL's sequence at a call's start and at
 * each change of output: the full budget and the quietest level while the
 * processing is reloaded, what it runs on, the uplink's and downlink's
 * tuning, the volume table and a level of it, then the budget it needs.
 */
static int aoc_voice_tune(struct gs101_aoc_audio *aoc)
{
	unsigned int t = aoc->tuning;
	u16 mics = aoc_tunings[t].mics;
	const struct firmware *fw;
	struct gs101_aoc_ring *ring;
	struct aoc_fm_info info;
	struct aoc_fm_volume_table table;
	struct aoc_fvsam p;
	bool low_mcps;
	u32 vol_len;
	int ret;

	/*
	 * In Ambient mode the firmware bypasses the speech processor, so a
	 * call routed there has no telephony parameters or volume table to
	 * load.
	 */
	if (aoc->dsp_mode == AOC_DSP_MODE_AMBIENT)
		return 0;

	ring = gs101_aoc_ring_get(aoc->rpdev, "audio_bulk_tx");
	if (IS_ERR(ring))
		return PTR_ERR(ring);
	/* Whole buffers come back to its start */
	if (gs101_aoc_ring_size(ring, GS101_AOC_RING_DOWN) != AOC_BULK_SIZE)
		return -ENODEV;

	ret = request_firmware(&fw, aoc_tunings[t].file, aoc->dev);
	if (ret)
		return ret;

	/* 16 kHz: the second rate of the four, 4 ids each */
	ret = aoc_fvsam_find(fw->data, fw->size, aoc_tunings[t].id, 1 * 4, &p);
	if (ret) {
		dev_err(aoc->dev, "%s has no call tuning\n", aoc_tunings[t].file);
		goto out;
	}

	ret = aoc_voice_param(aoc, AOC_COMPONENT_VOICE_MCPS, AOC_MCPS_HIGH, 0);
	if (ret)
		goto out;
	/* Refused before a first volume table, as stock finds too */
	aoc_cmd_on(aoc, aoc->rpdev->ept, CMD_AUDIO_OUTPUT_SET_PARAMETER,
		   &(struct aoc_cmd_parameter){
			.block = AOC_BLOCK_MODEM_DL,
			.component = AOC_COMPONENT_FM,
			.key = cpu_to_le32(AOC_FM_KEY_VOLUME_LEVEL),
		   }, sizeof(struct aoc_cmd_parameter), true);

	memset(&info, 0xff, sizeof(info));
	info.hdr = (struct aoc_fm_hdr){
		.type = cpu_to_le16(AOC_FM_TYPE_INFO),
		.size = cpu_to_le16(sizeof(info)),
		.key = cpu_to_le32(AOC_FM_KEY_PARAMS),
		.len = cpu_to_le32(sizeof(info) - sizeof(info.hdr)),
	};
	info.band = cpu_to_le16(AOC_CALL_BAND);
	info.mics = cpu_to_le16(mics);
	ret = aoc_fm_bulk(aoc, ring, &info, sizeof(info), NULL, 0);
	if (!ret)
		ret = aoc_fm_tuning(aoc, ring, p.tx, p.tx_len);
	if (!ret)
		ret = aoc_fm_tuning(aoc, ring, p.rx, p.rx_len);
	if (ret)
		goto out;

	aoc->levels = 0;
	if (p.levels) {
		vol_len = p.levels * p.level_size;
		table = (struct aoc_fm_volume_table){
			.hdr = {
				.type = cpu_to_le16(AOC_FM_TYPE_INFO),
				.size = cpu_to_le16(sizeof(table) + vol_len),
				.key = cpu_to_le32(AOC_FM_KEY_VOLUME_TABLE),
				.len = cpu_to_le32(vol_len + sizeof(table) -
						   sizeof(table.hdr)),
			},
			.levels = cpu_to_le32(p.levels),
			.level_size = cpu_to_le32(p.level_size),
		};
		ret = aoc_fm_bulk(aoc, ring, &table, sizeof(table), p.vol,
				  vol_len);
		if (!ret)
			ret = aoc_voice_param(aoc, AOC_COMPONENT_FM,
					      AOC_FM_KEY_VOLUME_LEVEL,
					      min_t(unsigned int, aoc->level,
						    p.levels - 1));
		if (ret)
			goto out;
		aoc->levels = p.levels;
	}

	/* Stock: the full budget for three mics or more, at 16 kHz */
	low_mcps = mics < 3;
	ret = aoc_voice_param(aoc, AOC_COMPONENT_VOICE_MCPS,
			      low_mcps ? AOC_MCPS_LOW : AOC_MCPS_HIGH, 0);
	if (!ret)
		dev_dbg(aoc->dev, "call tuning: %s\n", aoc_tunings[t].name);
out:
	release_firmware(fw);
	return ret;
}

/* voice_lock held. Undoes as much of a start as there is. */
static void aoc_voice_stop(struct gs101_aoc_audio *aoc)
{
	aoc_cmd_hdr_only(aoc, CMD_AUDIO_OUTPUT_TELEPHONY_MODEM_STOP);
	aoc_bind_quiet(aoc, AOC_SOURCE_MODEM, AOC_SINK_SPEAKER, false, true);
	aoc_input_cmd_hdr(aoc, CMD_AUDIO_INPUT_MODEM_INPUT_STOP);
	aoc_mic_gain(aoc, AOC_MIC_GAIN_IDLE_CB);
	aoc->voice_on = false;
	aoc->levels = 0;
}

/* voice_lock held */
static int aoc_voice_start(struct gs101_aoc_audio *aoc)
{
	/* The built-in microphones, and the canceller's reference from them */
	struct aoc_cmd_modem_input input = {
		.mic = AOC_MODEM_INPUT_MIC,
		.ref = AOC_MODEM_INPUT_MIC,
	};
	struct aoc_cmd_parameter asrc = {
		.block = AOC_BLOCK_MODEM_DL,
		.component = AOC_COMPONENT_ASRC,
		.key = cpu_to_le32(AOC_KEY_ASRC_MODE),
		.val = cpu_to_le32(AOC_ASRC_ON),
	};
	int ret;

	/* The AoC wants the modem's input running before its sink */
	ret = aoc_input_cmd(aoc, CMD_AUDIO_INPUT_MODEM_INPUT_START_2, &input,
			    sizeof(input));
	if (!ret)
		ret = aoc_cmd(aoc, CMD_AUDIO_OUTPUT_SET_PARAMETER, &asrc,
			      sizeof(asrc));
	if (!ret)
		ret = aoc_bind(aoc, AOC_SOURCE_MODEM, AOC_SINK_SPEAKER, true);
	if (!ret)
		ret = aoc_call_mic_gain(aoc);
	if (!ret)
		ret = aoc_cmd_hdr_only(aoc, CMD_AUDIO_OUTPUT_TELEPHONY_MODEM_START);
	if (ret) {
		dev_err(aoc->dev, "starting the call path: %d\n", ret);
		aoc_voice_stop(aoc);
		return ret;
	}
	aoc->voice_on = true;

	/* Without its tuning the processing runs on defaults: still a call */
	ret = aoc_voice_tune(aoc);
	if (ret)
		dev_warn(aoc->dev, "call tuning: %d\n", ret);
	return 0;
}

static void aoc_voice_work(struct work_struct *work)
{
	struct gs101_aoc_audio *aoc = container_of(to_delayed_work(work),
						   struct gs101_aoc_audio,
						   voice_work);

	guard(mutex)(&aoc->voice_lock);
	if (aoc->voice_wanted && !aoc->voice_on)
		aoc_voice_start(aoc);
	else if (!aoc->voice_wanted && aoc->voice_on)
		aoc_voice_stop(aoc);
}

static int aoc_voice_get(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);

	guard(mutex)(&aoc->voice_lock);
	ucontrol->value.integer.value[0] = aoc->voice_wanted;
	return 0;
}

static int aoc_voice_put(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);
	bool on = ucontrol->value.integer.value[0];

	guard(mutex)(&aoc->voice_lock);
	if (on == aoc->voice_wanted)
		return 0;
	aoc->voice_wanted = on;
	/*
	 * Either way once the switch stays: a sound server turns it off and
	 * straight on again when it moves a call between outputs.
	 */
	mod_delayed_work(system_percpu_wq, &aoc->voice_work, AOC_VOICE_DEBOUNCE);
	return 1;
}

static int aoc_mic_live_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);

	guard(mutex)(&aoc->voice_lock);
	ucontrol->value.integer.value[0] = aoc->mic_live;
	return 0;
}

/* Muting takes the microphones' gain down, as stock does */
static int aoc_mic_live_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);
	bool live = ucontrol->value.integer.value[0];
	int ret;

	guard(mutex)(&aoc->voice_lock);
	if (live == aoc->mic_live)
		return 0;
	aoc->mic_live = live;
	if (!aoc->voice_on)
		return 1;
	ret = aoc_call_mic_gain(aoc);
	if (ret) {
		aoc->mic_live = !live;
		return ret;
	}
	return 1;
}

static int aoc_tuning_info(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_info *uinfo)
{
	static const char * const names[] = { "Handset", "Handsfree" };

	BUILD_BUG_ON(ARRAY_SIZE(names) != ARRAY_SIZE(aoc_tunings));
	return snd_ctl_enum_info(uinfo, 1, ARRAY_SIZE(names), names);
}

static int aoc_tuning_get(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);

	guard(mutex)(&aoc->voice_lock);
	ucontrol->value.enumerated.item[0] = aoc->tuning;
	return 0;
}

/* A call takes the new output's tuning straight away */
static int aoc_tuning_put(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);
	unsigned int t = ucontrol->value.enumerated.item[0];
	int ret;

	if (t >= ARRAY_SIZE(aoc_tunings))
		return -EINVAL;
	guard(mutex)(&aoc->voice_lock);
	if (t == aoc->tuning)
		return 0;
	aoc->tuning = t;
	if (aoc->voice_on) {
		ret = aoc_voice_tune(aoc);
		if (ret)
			dev_warn(aoc->dev, "call tuning: %d\n", ret);
	}
	return 1;
}

static int aoc_level_info(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = AOC_FM_LEVELS - 1;
	return 0;
}

static int aoc_level_get(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);

	guard(mutex)(&aoc->voice_lock);
	ucontrol->value.integer.value[0] = aoc->level;
	return 0;
}

/* Kept for the next call; a call with its table takes it now */
static int aoc_level_put(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);
	long level = ucontrol->value.integer.value[0];
	int ret;

	if (level < 0 || level >= AOC_FM_LEVELS)
		return -EINVAL;
	guard(mutex)(&aoc->voice_lock);
	if (level == aoc->level)
		return 0;
	aoc->level = level;
	if (aoc->voice_on && aoc->levels) {
		ret = aoc_voice_param(aoc, AOC_COMPONENT_FM,
				      AOC_FM_KEY_VOLUME_LEVEL,
				      min_t(unsigned int, level,
					    aoc->levels - 1));
		if (ret)
			return ret;
	}
	return 1;
}

static const char * const aoc_dsp_modes[] = {
	[AOC_DSP_MODE_AMBIENT] = "Ambient",
	[AOC_DSP_MODE_RECORD] = "Record",
	[AOC_DSP_MODE_TELEPHONY] = "Telephony",
};

static int aoc_dsp_mode_info(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_info *uinfo)
{
	return snd_ctl_enum_info(uinfo, 1, ARRAY_SIZE(aoc_dsp_modes),
				 aoc_dsp_modes);
}

static int aoc_dsp_mode_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);

	guard(mutex)(&aoc->voice_lock);
	ucontrol->value.enumerated.item[0] = aoc->dsp_mode;
	return 0;
}

static int aoc_dsp_mode_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct gs101_aoc_audio *aoc = aoc_of(kcontrol);
	unsigned int mode = ucontrol->value.enumerated.item[0];
	struct aoc_cmd_u8 cmd = { .val = mode };
	int ret;

	if (mode >= ARRAY_SIZE(aoc_dsp_modes))
		return -EINVAL;
	guard(mutex)(&aoc->voice_lock);
	if (mode == aoc->dsp_mode)
		return 0;
	ret = aoc_cmd(aoc, CMD_AUDIO_OUTPUT_DSP_MODE_SET, &cmd, sizeof(cmd));
	if (ret)
		return ret;
	aoc->dsp_mode = mode;
	return 1;
}

static const struct snd_kcontrol_new aoc_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call Switch",
		.info = snd_ctl_boolean_mono_info,
		.get = aoc_voice_get,
		.put = aoc_voice_put,
	}, {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call Mic Switch",
		.info = snd_ctl_boolean_mono_info,
		.get = aoc_mic_live_get,
		.put = aoc_mic_live_put,
	}, {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "AoC DSP Mode",
		.info = aoc_dsp_mode_info,
		.get = aoc_dsp_mode_get,
		.put = aoc_dsp_mode_put,
	}, {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call Tuning",
		.info = aoc_tuning_info,
		.get = aoc_tuning_get,
		.put = aoc_tuning_put,
	}, {
		/* Not "Voice Call Volume": a mixer would pair it with the switch */
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Call Downlink Volume",
		.info = aoc_level_info,
		.get = aoc_level_get,
		.put = aoc_level_put,
	},
};

/* ---- Routing ---- */

static int aoc_route_get(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_dapm_kcontrol_to_component(kcontrol);
	struct gs101_aoc_audio *aoc = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	ucontrol->value.integer.value[0] = test_bit(mc->shift, &aoc->routes);
	return 0;
}

static int aoc_route_put(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component =
		snd_soc_dapm_kcontrol_to_component(kcontrol);
	struct gs101_aoc_audio *aoc = snd_soc_component_get_drvdata(component);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	bool on = ucontrol->value.integer.value[0];
	int ret;

	if (on == test_bit(mc->shift, &aoc->routes))
		return 0;

	ret = aoc_bind(aoc, mc->shift, AOC_SINK_SPEAKER, on);
	if (ret)
		return ret;

	assign_bit(mc->shift, &aoc->routes, on);
	snd_soc_dapm_mixer_update_power(snd_soc_dapm_kcontrol_to_dapm(kcontrol),
					kcontrol, on, NULL);
	return 1;
}

#define AOC_ROUTE(ep) \
	SOC_SINGLE_EXT("EP" #ep, SND_SOC_NOPM, (ep) - 1, 1, 0, \
		       aoc_route_get, aoc_route_put)

static const struct snd_kcontrol_new aoc_tdm_0_rx_mixer[] = {
	AOC_ROUTE(1), AOC_ROUTE(2), AOC_ROUTE(3), AOC_ROUTE(4),
	AOC_ROUTE(5), AOC_ROUTE(6), AOC_ROUTE(7),
};

static const struct snd_kcontrol_new aoc_ep1_tx_mixer[] = {
	SOC_DAPM_SINGLE_VIRT("INTERNAL_MIC_TX", 1),
};

static const struct snd_soc_dapm_widget aoc_widgets[] = {
	SND_SOC_DAPM_AIF_IN("EP1", "EP1 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("EP2", "EP2 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("EP3", "EP3 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("EP4", "EP4 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("EP5", "EP5 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("EP6", "EP6 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("EP7", "EP7 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER("TDM_0_RX Mixer", SND_SOC_NOPM, 0, 0,
			   aoc_tdm_0_rx_mixer, ARRAY_SIZE(aoc_tdm_0_rx_mixer)),
	SND_SOC_DAPM_AIF_OUT("TDM_0_RX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("INTERNAL_MIC_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER("EP1 TX Mixer", SND_SOC_NOPM, 0, 0,
			   aoc_ep1_tx_mixer, ARRAY_SIZE(aoc_ep1_tx_mixer)),
	SND_SOC_DAPM_AIF_OUT("EP1 TX", "EP1 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("TDM_0_TX", NULL, 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("Feedback TX", "Feedback Capture", 0,
			     SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route aoc_routes[] = {
	{ "TDM_0_RX Mixer", "EP1", "EP1" },
	{ "TDM_0_RX Mixer", "EP2", "EP2" },
	{ "TDM_0_RX Mixer", "EP3", "EP3" },
	{ "TDM_0_RX Mixer", "EP4", "EP4" },
	{ "TDM_0_RX Mixer", "EP5", "EP5" },
	{ "TDM_0_RX Mixer", "EP6", "EP6" },
	{ "TDM_0_RX Mixer", "EP7", "EP7" },
	{ "TDM_0_RX", NULL, "TDM_0_RX Mixer" },
	/* Into the back end's DAI, which plays out of the AoC */
	{ "TDM_0_RX Playback", NULL, "TDM_0_RX" },
	/* Out of the back end's DAI, which records into the AoC */
	{ "INTERNAL_MIC_TX", NULL, "INTERNAL_MIC_TX Capture" },
	{ "EP1 TX Mixer", "INTERNAL_MIC_TX", "INTERNAL_MIC_TX" },
	{ "EP1 TX", NULL, "EP1 TX Mixer" },
	/* The amplifiers' feedback, into the AoC */
	{ "TDM_0_TX", NULL, "TDM_0_TX Capture" },
	{ "Feedback TX", NULL, "TDM_0_TX" },
};

/* ---- DAIs ---- */

#define AOC_FE_RX(n) {							\
	.name = "EP" #n,						\
	.id = GS101_AOC_EP##n##_RX,					\
	.playback = {							\
		.stream_name = "EP" #n " Playback",			\
		.formats = SNDRV_PCM_FMTBIT_S16_LE |			\
			   SNDRV_PCM_FMTBIT_S24_LE |			\
			   SNDRV_PCM_FMTBIT_S32_LE,			\
		.rates = SNDRV_PCM_RATE_48000,				\
		.channels_min = 1,					\
		.channels_max = 2,					\
	},								\
}

/* The AoC takes the microphones in while their back end runs. */
static int aoc_mic_prepare(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct gs101_aoc_audio *aoc = snd_soc_component_get_drvdata(dai->component);
	int ret;

	if (aoc->mics_on)
		return 0;

	ret = aoc_input_cmd_u8(aoc, CMD_AUDIO_INPUT_AP_INPUT_START,
			       AOC_INPUT_MIC);
	if (ret)
		return ret;

	aoc->mics_on = true;
	return 0;
}

static int aoc_mic_hw_free(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct gs101_aoc_audio *aoc = snd_soc_component_get_drvdata(dai->component);

	if (!aoc->mics_on)
		return 0;

	aoc->mics_on = false;
	aoc_record_gain(aoc, AOC_RECORD_GAIN_IDLE_DB);
	return aoc_stop_cmd(aoc_input_cmd_hdr(aoc, CMD_AUDIO_INPUT_AP_INPUT_STOP));
}

static const struct snd_soc_dai_ops aoc_mic_ops = {
	.prepare = aoc_mic_prepare,
	.hw_free = aoc_mic_hw_free,
};

/* Indexed as in dt-bindings/sound/google,gs101-aoc.h */
static struct snd_soc_dai_driver aoc_dais[] = {
	AOC_FE_RX(1), AOC_FE_RX(2), AOC_FE_RX(3), AOC_FE_RX(4),
	AOC_FE_RX(5), AOC_FE_RX(6), AOC_FE_RX(7),
	{
		.name = "EP1 TX",
		.id = GS101_AOC_EP1_TX,
		.capture = {
			.stream_name = "EP1 Capture",
			.formats = SNDRV_PCM_FMTBIT_S16_LE |
				   SNDRV_PCM_FMTBIT_S32_LE,
			.rates = SNDRV_PCM_RATE_48000,
			.channels_min = 2,
			.channels_max = 2,
		},
	},
	{
		.name = "TDM_0_RX",
		.id = GS101_AOC_TDM_0_RX,
		.playback = {
			.stream_name = "TDM_0_RX Playback",
			.formats = SNDRV_PCM_FMTBIT_S32_LE,
			.rates = SNDRV_PCM_RATE_48000,
			.channels_min = 1,
			.channels_max = 4,
		},
		/* The same interface's other direction: the feedback */
		.capture = {
			.stream_name = "TDM_0_TX Capture",
			.formats = SNDRV_PCM_FMTBIT_S32_LE,
			.rates = SNDRV_PCM_RATE_48000,
			.channels_min = 1,
			.channels_max = 4,
		},
	},
	{
		.name = "INTERNAL_MIC_TX",
		.id = GS101_AOC_INTERNAL_MIC_TX,
		.capture = {
			.stream_name = "INTERNAL_MIC_TX Capture",
			.formats = SNDRV_PCM_FMTBIT_S16_LE |
				   SNDRV_PCM_FMTBIT_S32_LE,
			.rates = SNDRV_PCM_RATE_48000,
			.channels_min = 1,
			.channels_max = 2,
		},
		.ops = &aoc_mic_ops,
	},
	{
		.name = "Feedback TX",
		.id = GS101_AOC_FEEDBACK_TX,
		.capture = {
			.stream_name = "Feedback Capture",
			.formats = SNDRV_PCM_FMTBIT_S32_LE,
			.rates = SNDRV_PCM_RATE_48000,
			.channels_min = 2,
			.channels_max = 2,
		},
	},
};

static int aoc_of_xlate_dai_name(struct snd_soc_component *component,
				 const struct of_phandle_args *args,
				 const char **dai_name)
{
	unsigned int i;

	if (args->args_count != 1)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(aoc_dais); i++) {
		if (aoc_dais[i].id == args->args[0]) {
			*dai_name = aoc_dais[i].name;
			return 0;
		}
	}

	return -EINVAL;
}

static const struct snd_soc_component_driver aoc_component = {
	.name = "gs101-aoc-audio",
	.open = aoc_pcm_open,
	.close = aoc_pcm_close,
	.hw_params = aoc_pcm_hw_params,
	.hw_free = aoc_pcm_hw_free,
	.prepare = aoc_pcm_prepare,
	.trigger = aoc_pcm_trigger,
	.pointer = aoc_pcm_pointer,
	.ack = aoc_pcm_ack,
	.pcm_new = aoc_pcm_new,
	.controls = aoc_controls,
	.num_controls = ARRAY_SIZE(aoc_controls),
	.of_xlate_dai_name = aoc_of_xlate_dai_name,
	.dapm_widgets = aoc_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aoc_widgets),
	.dapm_routes = aoc_routes,
	.num_dapm_routes = ARRAY_SIZE(aoc_routes),
};

/*
 * The AoC keeps its routes when the driver goes, and refuses to bind an
 * entry point twice: start from none, and leave none.
 */
static void aoc_unbind_all(struct gs101_aoc_audio *aoc, bool quiet)
{
	unsigned int ep;

	for (ep = 0; ep < AOC_EPS; ep++) {
		if (quiet || test_bit(ep, &aoc->routes))
			aoc_bind_quiet(aoc, ep, AOC_SINK_SPEAKER, false, quiet);
		clear_bit(ep, &aoc->routes);
	}
}

static int gs101_aoc_audio_probe(struct rpmsg_device *rpdev)
{
	struct device *dev = &rpdev->dev;
	struct gs101_aoc_audio *aoc;
	unsigned int i;
	int ret;

	aoc = devm_kzalloc(dev, sizeof(*aoc), GFP_KERNEL);
	if (!aoc)
		return -ENOMEM;

	aoc->bulk = devm_kmalloc(dev, AOC_BULK_SIZE, GFP_KERNEL);
	if (!aoc->bulk)
		return -ENOMEM;

	aoc->dev = dev;
	aoc->rpdev = rpdev;
	aoc->level = AOC_FM_LEVEL_DEFAULT;
	mutex_init(&aoc->cmd_lock);
	mutex_init(&aoc->voice_lock);
	INIT_DELAYED_WORK(&aoc->voice_work, aoc_voice_work);
	aoc->mic_live = true;
	init_completion(&aoc->reply);
	/* No command waits yet. */
	complete(&aoc->reply);

	for (i = 0; i < AOC_EPS; i++) {
		struct aoc_stream *s = &aoc->streams[i];

		s->aoc = aoc;
		s->ep = i;
		mutex_init(&s->push_lock);
		hrtimer_setup(&s->timer, aoc_period_timer, CLOCK_MONOTONIC,
			      HRTIMER_MODE_REL);
		INIT_WORK(&s->period_work, aoc_period_work);
	}

	aoc->record.aoc = aoc;
	aoc->record.capture = true;
	mutex_init(&aoc->record.push_lock);
	hrtimer_setup(&aoc->record.timer, aoc_period_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_WORK(&aoc->record.period_work, aoc_period_work);

	dev_set_drvdata(dev, aoc);

	aoc->input = gs101_aoc_queue_open(rpdev, "audio_input_control",
					  aoc_input_rx, aoc);
	if (IS_ERR(aoc->input))
		return dev_err_probe(dev, PTR_ERR(aoc->input),
				     "no audio_input_control\n");

	aoc_unbind_all(aoc, true);
	/* Nor a call left from before */
	aoc_bind_quiet(aoc, AOC_SOURCE_MODEM, AOC_SINK_SPEAKER, false, true);

	/*
	 * Not devm: the card's streams stop with commands, which need the
	 * queues, and rpmsg closes this one right after remove().
	 */
	ret = snd_soc_register_component(dev, &aoc_component, aoc_dais,
					 ARRAY_SIZE(aoc_dais));
	if (ret) {
		gs101_aoc_queue_close(aoc->input);
		return ret;
	}

	return 0;
}

static void gs101_aoc_audio_remove(struct rpmsg_device *rpdev)
{
	struct gs101_aoc_audio *aoc = dev_get_drvdata(&rpdev->dev);

	/*
	 * A command still waiting for its answer, from an AoC that crashed
	 * or stopped, would wait out its timeout: wake it before the streams
	 * stop, which only takes the lock it holds.
	 */
	complete(&aoc->reply);

	snd_soc_unregister_component(&rpdev->dev);
	cancel_delayed_work_sync(&aoc->voice_work);
	scoped_guard(mutex, &aoc->voice_lock)
		if (aoc->voice_on)
			aoc_voice_stop(aoc);
	aoc_unbind_all(aoc, false);
	gs101_aoc_queue_close(aoc->input);
}

static const struct of_device_id gs101_aoc_audio_of_match[] = {
	{ .compatible = "google,gs101-aoc-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs101_aoc_audio_of_match);

static struct rpmsg_driver gs101_aoc_audio_driver = {
	.probe = gs101_aoc_audio_probe,
	.remove = gs101_aoc_audio_remove,
	.callback = aoc_rx,
	.drv = {
		.name = "gs101-aoc-audio",
		.of_match_table = gs101_aoc_audio_of_match,
	},
};
module_rpmsg_driver(gs101_aoc_audio_driver);

MODULE_DESCRIPTION("gs101 Always-on Compute (AoC) audio");
MODULE_FIRMWARE("google/gs101-aoc/HANDSET.dat");
MODULE_FIRMWARE("google/gs101-aoc/HANDSFREE.dat");
MODULE_LICENSE("GPL");
