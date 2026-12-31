// SPDX-License-Identifier: GPL-2.0
#include <linux/cleanup.h>
#include <linux/debugfs.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <sound/soc.h>
#include "audioreach.h"
#include "q6apm-hostless.h"
#include "q6apm-voice.h"
#include "q6apm-voice-backend.h"

#define VOICE_GRAPH_MAGIC 0x504f564d /* MVOP */
#define VOICE_MAX_SUBGRAPHS 8
#define VOICE_SESSION_MAX_COMMANDS 32
#define VOICE_CAL_TABLE 0x08001163

enum q6apm_voice_command_type {
	VOICE_OPEN = 1,
	VOICE_SET,
	VOICE_REGISTER,
	VOICE_PREPARE,
	VOICE_START,
};

struct q6apm_voice_command {
	u32 type;
	u32 graph;
	u32 destination;
	u32 sequence;
	const u8 *data;
	size_t size;
};

struct q6apm_voice_control {
	struct q6apm_voice *voice;
	bool ucm;
};

struct q6apm_voice_graph {
	struct audioreach_graph_info info;
	struct audioreach_sub_graph subgraphs[VOICE_MAX_SUBGRAPHS];
	struct q6apm_hostless *session;
	const u8 *payload;
	size_t size;
};

struct q6apm_voice_route {
	const char *name;
	char *profile;
	struct q6apm_voice_board board;
};

struct q6apm_voice {
	struct snd_soc_component *component;
	struct mutex lock; /* Serialize session state and retained resource cleanup. */
	struct mutex operation_lock; /* PCM lifecycle must run outside lock/pcm_mutex. */
	struct mutex ucm_lock; /* Cancel work before taking operation_lock. */
	struct delayed_work ucm_work;
	struct task_struct *backend_task;
	struct snd_pcm_substream *backends[2];
	/* Installed route profiles and the boards their headers gave at probe */
	struct q6apm_voice_route routes[Q6APM_VOICE_MAX_ROUTES];
	u32 num_routes;
	u32 route;
	const struct firmware *firmware;
	struct q6apm_voice_graph graphs[2];
	struct q6apm_voice_command commands[VOICE_SESSION_MAX_COMMANDS];
	struct q6apm_voice_control controls[2];
	u32 num_commands;
	/* Writable copy of the profile's CAL_KEYS command; its volume key follows the control. */
	struct q6apm_voice_command *keys_command;
	u8 *keys;
	size_t volume_offset;
	u32 volume;
	bool pinned;
	bool card_pinned;
	bool call_active;
	bool ucm_requested;
	bool ucm_pinned;
	/* debugfs voice_get: the running graphs' parameters, as the DSP reports them */
	struct dentry *debugfs;
	u8 reply[256];
	size_t reply_size;
	int reply_status;
};

/* Preserve the full firmware payload; only extract ownership for safe CLOSE. */
static int q6apm_voice_subgraphs(struct q6apm_voice_graph *graph,
				 const u8 *data, size_t size)
{
	u32 count, i, j;

	if (size < sizeof(u32))
		return -EINVAL;
	count = get_unaligned_le32(data);
	data += sizeof(u32);
	size -= sizeof(u32);
	if (!count || count > VOICE_MAX_SUBGRAPHS - graph->info.num_sub_graphs)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		struct audioreach_sub_graph *sg;
		u32 id, props, seen = 0;

		if (size < 2 * sizeof(u32))
			return -EINVAL;
		id = get_unaligned_le32(data);
		props = get_unaligned_le32(data + sizeof(u32));
		data += 2 * sizeof(u32);
		size -= 2 * sizeof(u32);
		if (!id || !props)
			return -EINVAL;
		for (j = 0; j < graph->info.num_sub_graphs; j++)
			if (graph->subgraphs[j].sub_graph_id == id)
				return -EINVAL;
		sg = &graph->subgraphs[graph->info.num_sub_graphs];
		sg->sub_graph_id = id;
		for (j = 0; j < props; j++) {
			u32 property, bytes, value, bit = 0;

			if (size < 2 * sizeof(u32))
				return -EINVAL;
			property = get_unaligned_le32(data);
			bytes = get_unaligned_le32(data + sizeof(u32));
			data += 2 * sizeof(u32);
			size -= 2 * sizeof(u32);
			if (bytes > size)
				return -EINVAL;
			switch (property) {
			case APM_SUB_GRAPH_PROP_ID_PERF_MODE:
				bit = BIT(0);
				break;
			case APM_SUB_GRAPH_PROP_ID_DIRECTION:
				bit = BIT(1);
				break;
			case APM_SUB_GRAPH_PROP_ID_SCENARIO_ID:
				bit = BIT(2);
				break;
			case APM_SUB_GRAPH_PROP_ID_VSID:
				bit = BIT(3);
				break;
			}
			if (bit) {
				if (bytes != sizeof(u32) || (seen & bit))
					return -EINVAL;
				value = get_unaligned_le32(data);
				if (bit == BIT(0))
					sg->perf_mode = value;
				else if (bit == BIT(1))
					sg->direction = value;
				else if (bit == BIT(2))
					sg->scenario_id = value;
				else if (value != APM_SUB_GRAPH_VSID_DONT_CARE)
					return -EINVAL;
				seen |= bit;
			}
			data += bytes;
			size -= bytes;
		}
		if ((seen & 7) != 7 ||
		    (sg->scenario_id == APM_SUB_GRAPH_SID_AUDIO_VOICE_CALL && !(seen & BIT(3))))
			return -EINVAL;
		sg->info = &graph->info;
		INIT_LIST_HEAD(&sg->container_list);
		list_add_tail(&sg->node, &graph->info.sg_list);
		graph->info.num_sub_graphs++;
	}
	return size ? -EINVAL : 0;
}

static int q6apm_voice_parse_graph(struct q6apm_voice_graph *graph,
				   const u8 *data, size_t size)
{
	bool voice_config = false;
	u32 i;
	int ret;

	if (!size || size % 8)
		return -EINVAL;
	INIT_LIST_HEAD(&graph->info.sg_list);
	graph->payload = data;
	graph->size = size;
	while (size) {
		const u8 *body;
		u32 module, parameter, bytes;
		size_t block;

		if (size < APM_MODULE_PARAM_DATA_SIZE)
			return -EINVAL;
		body = data + APM_MODULE_PARAM_DATA_SIZE;
		module = get_unaligned_le32(data);
		parameter = get_unaligned_le32(data + 4);
		bytes = get_unaligned_le32(data + 8);
		if (get_unaligned_le32(data + 12) || bytes > size - APM_MODULE_PARAM_DATA_SIZE)
			return -EINVAL;
		block = APM_MODULE_PARAM_DATA_SIZE + ALIGN((size_t)bytes, 8);
		if (block > size)
			return -EINVAL;
		if (module == APM_MODULE_INSTANCE_ID) {
			switch (parameter) {
			case APM_PARAM_ID_SUB_GRAPH_CONFIG:
				ret = q6apm_voice_subgraphs(graph, body, bytes);
				if (ret)
					return ret;
				break;
			case APM_PARAM_ID_CONTAINER_CONFIG:
			case APM_PARAM_ID_MODULE_LIST:
			case APM_PARAM_ID_MODULE_PROP:
			case APM_PARAM_ID_MODULE_CONN:
			case APM_PARAM_ID_MODULE_CTRL_LINK_CFG:
				break;
			default:
				return -EINVAL;
			}
		} else if (module == VCPM_MODULE_INSTANCE_ID &&
			   parameter == VCPM_PARAM_ID_VOICE_CONFIG) {
			voice_config = true;
		} else {
			return -EINVAL;
		}
		data += block;
		size -= block;
	}
	if (!voice_config)
		return -EINVAL;
	for (i = 0; i < graph->info.num_sub_graphs; i++)
		if (graph->subgraphs[i].scenario_id == APM_SUB_GRAPH_SID_AUDIO_VOICE_CALL)
			return 0;
	return -EINVAL;
}

static int q6apm_voice_parse_data(struct q6apm_voice *voice,
				  const u8 *data, size_t size)
{
	u32 rx_size, tx_size, i, j;
	int ret;

	if (size < 16 || size > SZ_64K || get_unaligned_le32(data) != VOICE_GRAPH_MAGIC ||
	    get_unaligned_le32(data + 4) != 1)
		return -EINVAL;
	rx_size = get_unaligned_le32(data + 8);
	tx_size = get_unaligned_le32(data + 12);
	if (rx_size > size - 16 || tx_size != size - 16 - rx_size)
		return -EINVAL;
	ret = q6apm_voice_parse_graph(&voice->graphs[0], data + 16, rx_size);
	if (ret)
		return ret;
	ret = q6apm_voice_parse_graph(&voice->graphs[1], data + 16 + rx_size, tx_size);
	if (ret)
		return ret;
	for (i = 0; i < voice->graphs[0].info.num_sub_graphs; i++)
		for (j = 0; j < voice->graphs[1].info.num_sub_graphs; j++)
			if (voice->graphs[0].subgraphs[i].sub_graph_id ==
			    voice->graphs[1].subgraphs[j].sub_graph_id)
				return -EINVAL;
	return 0;
}

static bool q6apm_voice_has_module(const struct q6apm_voice_graph *graph, u32 id)
{
	const u8 *data = graph->payload;
	size_t size = graph->size;

	while (size >= APM_MODULE_PARAM_DATA_SIZE) {
		u32 bytes = get_unaligned_le32(data + 8);
		size_t block = APM_MODULE_PARAM_DATA_SIZE + ALIGN((size_t)bytes, 8);

		if (block > size)
			return false;
		if (get_unaligned_le32(data + 4) == APM_PARAM_ID_MODULE_LIST) {
			const u8 *body = data + APM_MODULE_PARAM_DATA_SIZE;
			size_t remaining = bytes;
			u32 groups, i, j;

			if (remaining < 4)
				return false;
			groups = get_unaligned_le32(body);
			body += 4;
			remaining -= 4;
			for (i = 0; i < groups; i++) {
				u32 modules;

				if (remaining < 12)
					return false;
				modules = get_unaligned_le32(body + 8);
				body += 12;
				remaining -= 12;
				if (modules > remaining / 8)
					return false;
				for (j = 0; j < modules; j++)
					if (get_unaligned_le32(body + j * 8 + 4) == id)
						return true;
				body += modules * 8;
				remaining -= modules * 8;
			}
		}
		data += block;
		size -= block;
	}
	return false;
}

static int q6apm_voice_validate_set(const struct q6apm_voice_graph *graph,
				    u32 destination, const u8 *data, size_t size)
{
	if (destination != APM_MODULE_INSTANCE_ID && destination != VCPM_MODULE_INSTANCE_ID &&
	    !q6apm_voice_has_module(graph, destination))
		return -EINVAL;
	while (size) {
		u32 module, parameter, bytes;
		size_t block;

		if (size < APM_MODULE_PARAM_DATA_SIZE)
			return -EINVAL;
		module = get_unaligned_le32(data);
		parameter = get_unaligned_le32(data + 4);
		bytes = get_unaligned_le32(data + 8);
		block = APM_MODULE_PARAM_DATA_SIZE + ALIGN((size_t)bytes, 8);
		if (!parameter || !bytes || block > size || get_unaligned_le32(data + 12))
			return -EINVAL;
		if (destination != APM_MODULE_INSTANCE_ID && module != destination)
			return -EINVAL;
		if (module == VCPM_MODULE_INSTANCE_ID) {
			if (parameter != VCPM_PARAM_ID_VSID &&
			    parameter != VCPM_PARAM_ID_CAL_KEYS &&
			    parameter != VCPM_PARAM_ID_TX_DEV_PP_CHANNEL_INFO)
				return -EINVAL;
		} else if (!q6apm_voice_has_module(graph, module)) {
			return -EINVAL;
		}
		data += block;
		size -= block;
	}
	return 0;
}

static int q6apm_voice_validate_cal(const struct q6apm_voice_graph *graph,
				    const u8 *data, size_t size, u32 *seen)
{
	u32 bytes, sgid, table_size, i;

	if (size < APM_MODULE_PARAM_DATA_SIZE + 12 ||
	    get_unaligned_le32(data) != VCPM_MODULE_INSTANCE_ID ||
	    get_unaligned_le32(data + 4) != VOICE_CAL_TABLE || get_unaligned_le32(data + 12))
		return -EINVAL;
	bytes = get_unaligned_le32(data + 8);
	if (bytes < 12 || size != APM_MODULE_PARAM_DATA_SIZE + ALIGN((size_t)bytes, 8))
		return -EINVAL;
	data += APM_MODULE_PARAM_DATA_SIZE;
	if (get_unaligned_le32(data) != 1)
		return -EINVAL;
	sgid = get_unaligned_le32(data + 4);
	table_size = get_unaligned_le32(data + 8);
	if (!table_size || table_size > bytes - 12)
		return -EINVAL;
	for (i = 0; i < graph->info.num_sub_graphs; i++) {
		const struct audioreach_sub_graph *sg = &graph->subgraphs[i];

		if (sg->sub_graph_id != sgid)
			continue;
		/* The graph services may split a subgraph's calibration over tables. */
		if (sg->scenario_id != APM_SUB_GRAPH_SID_AUDIO_VOICE_CALL)
			return -EINVAL;
		*seen |= BIT(i);
		return 0;
	}
	return -EINVAL;
}

static struct q6apm_voice_route *q6apm_voice_active_route(struct q6apm_voice *voice)
{
	return &voice->routes[voice->route];
}

static void q6apm_voice_patch_volume(struct q6apm_voice *voice)
{
	const struct q6apm_voice_board *board = &q6apm_voice_active_route(voice)->board;
	u32 level = min(voice->volume, board->volume_levels - 1);

	if (voice->keys)
		put_unaligned_le32(board->volume_levels - 1 - level,
				   voice->keys + voice->volume_offset);
}

/* Find the CAL_KEYS command's volume key; a profile without one has a fixed volume. */
static int q6apm_voice_volume_keys(struct q6apm_voice *voice)
{
	u32 i, j, bytes, pairs;

	for (i = 0; i < voice->num_commands; i++) {
		struct q6apm_voice_command *command = &voice->commands[i];
		const u8 *data = command->data;

		if (command->type != VOICE_SET ||
		    command->destination != VCPM_MODULE_INSTANCE_ID ||
		    get_unaligned_le32(data + 4) != VCPM_PARAM_ID_CAL_KEYS)
			continue;
		/* One parameter: VSID, pair count, then key and value pairs */
		bytes = get_unaligned_le32(data + 8);
		if (bytes < 8 || command->size != APM_MODULE_PARAM_DATA_SIZE + ALIGN(bytes, 8))
			return -EINVAL;
		pairs = get_unaligned_le32(data + APM_MODULE_PARAM_DATA_SIZE + 4);
		if (pairs > (bytes - 8) / 8)
			return -EINVAL;
		for (j = 0; j < pairs; j++) {
			size_t offset = APM_MODULE_PARAM_DATA_SIZE + 8 + j * 8;

			if (get_unaligned_le32(data + offset) != VCPM_CAL_KEY_ID_VOLUME_LEVEL)
				continue;
			voice->keys = kmemdup(data, command->size, GFP_KERNEL);
			if (!voice->keys)
				return -ENOMEM;
			command->data = voice->keys;
			voice->keys_command = command;
			voice->volume_offset = offset + 4;
			q6apm_voice_patch_volume(voice);
			return 0;
		}
	}
	return 0;
}

static int q6apm_voice_parse_session(struct q6apm_voice *voice)
{
	const u8 *data = voice->firmware->data;
	size_t size = voice->firmware->size;
	u32 open_size, count, opened = 0, prepared = 0, calibrated[2] = { };
	u32 i, j, previous = 0, started = 0;
	struct q6apm_voice_board board;
	int ret;

	/* The voice links were made for the board the profile had at probe. */
	if (size > SZ_256K || q6apm_voice_board_read(voice->firmware, &board) ||
	    memcmp(&board, &q6apm_voice_active_route(voice)->board, sizeof(board)))
		return -EINVAL;
	open_size = get_unaligned_le32(data + 8);
	count = get_unaligned_le32(data + 12);
	if (open_size > size - Q6APM_VOICE_PROFILE_HEADER || !count ||
	    count > VOICE_SESSION_MAX_COMMANDS)
		return -EINVAL;
	ret = q6apm_voice_parse_data(voice, data + Q6APM_VOICE_PROFILE_HEADER, open_size);
	if (ret)
		return ret;
	data += Q6APM_VOICE_PROFILE_HEADER + open_size;
	size -= Q6APM_VOICE_PROFILE_HEADER + open_size;
	for (i = 0; i < count; i++) {
		struct q6apm_voice_command *command = &voice->commands[i];

		if (size < 24 || get_unaligned_le32(data + 20))
			return -EINVAL;
		command->type = get_unaligned_le32(data);
		command->graph = get_unaligned_le32(data + 4);
		command->destination = get_unaligned_le32(data + 8);
		command->size = get_unaligned_le32(data + 12);
		command->sequence = get_unaligned_le32(data + 16);
		data += 24;
		size -= 24;
		command->data = data;
		if (command->graph > 1 || command->size > size || command->size % 8 ||
		    command->sequence <= previous)
			return -EINVAL;
		if ((prepared & BIT(command->graph)) &&
		    !((command->type == VOICE_START && !(started & BIT(command->graph))) ||
		      (command->type == VOICE_SET && started == 3)))
			return -EINVAL;
		previous = command->sequence;
		if (command->type == VOICE_OPEN) {
			if (command->size || command->destination != APM_MODULE_INSTANCE_ID ||
			    (opened & BIT(command->graph)))
				return -EINVAL;
			opened |= BIT(command->graph);
		} else {
			const struct q6apm_voice_graph *graph;

			graph = &voice->graphs[command->graph];

			if (!(opened & BIT(command->graph)))
				return -EINVAL;
			switch (command->type) {
			case VOICE_SET:
				if (!command->size)
					return -EINVAL;
				ret = q6apm_voice_validate_set(graph, command->destination,
							       data, command->size);
				if (ret)
					return ret;
				break;
			case VOICE_REGISTER:
				if (command->destination != APM_MODULE_INSTANCE_ID)
					return -EINVAL;
				ret = q6apm_voice_validate_cal(graph, data, command->size,
							       &calibrated[command->graph]);
				if (ret)
					return ret;
				break;
			case VOICE_PREPARE:
				if (command->size || command->destination != APM_MODULE_INSTANCE_ID)
					return -EINVAL;
				prepared |= BIT(command->graph);
				break;
			case VOICE_START:
				if (command->size ||
				    command->destination != APM_MODULE_INSTANCE_ID ||
				    !(prepared & BIT(command->graph)) ||
				    (started & BIT(command->graph)))
					return -EINVAL;
				started |= BIT(command->graph);
				break;
			default:
				return -EINVAL;
			}
		}
		data += command->size;
		size -= command->size;
	}
	if (size || opened != 3 || prepared != 3 || started != 3)
		return -EINVAL;
	for (i = 0; i < 2; i++)
		for (j = 0; j < voice->graphs[i].info.num_sub_graphs; j++)
			if (voice->graphs[i].subgraphs[j].scenario_id ==
			    APM_SUB_GRAPH_SID_AUDIO_VOICE_CALL && !(calibrated[i] & BIT(j)))
				return -EINVAL;
	voice->num_commands = count;
	return q6apm_voice_volume_keys(voice);
}

bool q6apm_voice_pcm_allowed(struct q6apm_voice *voice)
{
	if (!voice)
		return true;
	guard(mutex)(&voice->lock);
	return !voice->pinned && !READ_ONCE(voice->ucm_requested);
}

bool q6apm_voice_backend_allowed(struct q6apm_voice *voice)
{
	return voice && READ_ONCE(voice->pinned) && READ_ONCE(voice->backend_task) == current;
}

static int q6apm_voice_stop_pair(struct q6apm_voice *voice)
{
	int i, ret;

	/* VCPM commands can affect both graphs; drain either pending request first. */
	for (i = 0; i < 2; i++)
		if (voice->graphs[i].session && !q6apm_hostless_is_idle(voice->graphs[i].session))
			return -EINPROGRESS;
	/* Stop both connected graphs before deregistering either graph's tables. */
	for (i = 1; i >= 0; i--) {
		if (!voice->graphs[i].session)
			continue;
		ret = q6apm_hostless_stop(voice->graphs[i].session);
		if (ret)
			return ret;
	}
	return 0;
}

static int q6apm_voice_cleanup(struct q6apm_voice *voice)
{
	int i, ret;

	ret = q6apm_voice_stop_pair(voice);
	if (ret)
		return ret;
	if (voice->backends[0] || voice->backends[1])
		return -EBUSY;
	for (i = 1; i >= 0; i--) {
		if (!voice->graphs[i].session)
			continue;
		ret = q6apm_hostless_destroy(voice->graphs[i].session);
		if (ret)
			return ret;
		voice->graphs[i].session = NULL;
	}
	kfree(voice->keys);
	voice->keys = NULL;
	voice->keys_command = NULL;
	release_firmware(voice->firmware);
	voice->firmware = NULL;
	memset(voice->graphs, 0, sizeof(voice->graphs));
	memset(voice->commands, 0, sizeof(voice->commands));
	voice->num_commands = 0;
	if (voice->card_pinned) {
		voice->card_pinned = false;
		module_put(voice->component->card->owner);
	}
	if (voice->pinned) {
		q6apm_hostless_release(voice->component->dev, voice);
		voice->pinned = false;
		module_put(THIS_MODULE);
	}
	return 0;
}

static int q6apm_voice_open_graph(struct q6apm_voice *voice, u32 index)
{
	struct q6apm_voice_graph *graph = &voice->graphs[index];
	int ret;

	graph->session = q6apm_hostless_create(voice->component->dev, &graph->info);
	if (IS_ERR(graph->session)) {
		ret = PTR_ERR(graph->session);
		graph->session = NULL;
		return ret;
	}
	return q6apm_hostless_open_payload(graph->session, graph->payload, graph->size);
}

static int q6apm_voice_run_session(struct q6apm_voice *voice)
{
	static const char * const names[] = {
		"", "OPEN", "SET_CFG", "REGISTER_CFG", "PREPARE", "START"
	};
	u32 i;
	int ret;

	for (i = 0; i < voice->num_commands; i++) {
		const struct q6apm_voice_command *command = &voice->commands[i];
		struct q6apm_hostless *session = voice->graphs[command->graph].session;

		switch (command->type) {
		case VOICE_OPEN:
			ret = q6apm_voice_open_graph(voice, command->graph);
			break;
		case VOICE_SET:
			ret = q6apm_hostless_set_payload(session, command->destination,
							 command->data, command->size);
			break;
		case VOICE_REGISTER:
			ret = q6apm_hostless_register_cfg(session, command->data, command->size);
			break;
		case VOICE_PREPARE:
			ret = q6apm_hostless_prepare(session);
			break;
		case VOICE_START:
			ret = q6apm_hostless_start(session);
			break;
		default:
			return -EINVAL;
		}
		if (ret) {
			dev_err(voice->component->dev, "voice command %u %s %s failed: %d\n",
				command->sequence, command->graph ? "TX" : "RX",
				names[command->type], ret);
			return ret;
		}
	}
	return 0;
}

static int q6apm_voice_get(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct q6apm_voice_control *request = (void *)control->private_value;
	struct q6apm_voice *voice = request->voice;

	guard(mutex)(&voice->lock);
	value->value.integer.value[0] = request->ucm ? READ_ONCE(voice->ucm_requested) :
		voice->call_active;
	return 0;
}

static int q6apm_voice_call_cleanup(struct q6apm_voice *voice)
{
	int i, ret;

	if (voice->call_active || voice->pinned)
		dev_dbg(voice->component->dev, "voice CLEANUP route=%s active=%d\n",
			 q6apm_voice_active_route(voice)->name, voice->call_active);
	/* Codecs stop before the graphs stop feeding them. */
	for (i = 0; i < 2; i++)
		q6apm_voice_backend_trigger(voice->backends[i], SNDRV_PCM_TRIGGER_STOP);
	scoped_guard(mutex, &voice->lock) {
		voice->call_active = false;
		ret = q6apm_voice_stop_pair(voice);
	}
	if (ret)
		return ret;
	/* Keep physical clocks/ports alive until both DSP STOP replies are known. */
	for (i = 1; i >= 0; i--)
		q6apm_voice_backend_close(&voice->backends[i]);
	scoped_guard(mutex, &voice->component->card->pcm_mutex) {
		guard(mutex)(&voice->lock);
		return q6apm_voice_cleanup(voice);
	}
	return -EINVAL;
}

static int q6apm_voice_call_put(struct q6apm_voice *voice, bool requested)
{
	struct snd_soc_component *component = voice->component;
	int i, ret, cleanup;

	if (!requested) {
		dev_dbg(component->dev, "voice STOP route=%s\n",
			 q6apm_voice_active_route(voice)->name);
		ret = q6apm_voice_call_cleanup(voice);
		return ret ? ret : 1;
	}
	scoped_guard(mutex, &component->card->pcm_mutex) {
		guard(mutex)(&voice->lock);
		if (voice->call_active)
			return 0;
		if (voice->pinned || snd_soc_component_active(component))
			return -EBUSY;
		ret = request_firmware(&voice->firmware,
				       q6apm_voice_active_route(voice)->profile, component->dev);
		if (ret)
			return ret;
		ret = q6apm_voice_parse_session(voice);
		if (ret)
			goto out;
		ret = q6apm_hostless_claim(component->dev, voice);
		if (ret)
			goto out;
		if (!try_module_get(THIS_MODULE)) {
			q6apm_hostless_release(component->dev, voice);
			ret = -ENODEV;
			goto out;
		}
		if (!try_module_get(component->card->owner)) {
			module_put(THIS_MODULE);
			q6apm_hostless_release(component->dev, voice);
			ret = -ENODEV;
			goto out;
		}
		voice->card_pinned = true;
		WRITE_ONCE(voice->pinned, true);
	}
	/* ASoC takes pcm_mutex itself; no session lock may be held across its calls. */
	WRITE_ONCE(voice->backend_task, current);
	for (i = 0; i < 2; i++) {
		ret = q6apm_voice_backend_open(component, &q6apm_voice_active_route(voice)->board,
					       i, &voice->backends[i]);
		if (ret)
			break;
	}
	WRITE_ONCE(voice->backend_task, NULL);
	if (ret)
		goto out;
	scoped_guard(mutex, &voice->lock) {
		ret = q6apm_voice_run_session(voice);
		if (!ret)
			voice->call_active = true;
	}
	if (!ret) {
		const struct q6apm_voice_route *route = q6apm_voice_active_route(voice);

		for (i = 0; i < 2; i++)
			q6apm_voice_backend_trigger(voice->backends[i], SNDRV_PCM_TRIGGER_START);
		dev_dbg(component->dev, "voice START route=%s rx=%u tx=%u\n",
			 route->name, route->board.rx_port, route->board.tx_port);
		return 1;
	}
out:
	cleanup = q6apm_voice_call_cleanup(voice);
	if (cleanup)
		dev_err(component->dev, "voice call cleanup: %d; retry %s=0\n", cleanup,
			voice->ucm_pinned ? "Voice Call UCM Switch" : "Voice Call Switch");
	return ret ? ret : cleanup;
}

static void q6apm_voice_ucm_work(struct work_struct *work)
{
	struct q6apm_voice *voice = container_of(to_delayed_work(work),
							    struct q6apm_voice, ucm_work);
	int ret;

	guard(mutex)(&voice->operation_lock);
	if (!READ_ONCE(voice->ucm_requested) || voice->call_active)
		return;
	/* A prior failed START may still own DMA, clocks or a pending DSP reply. */
	if (READ_ONCE(voice->pinned)) {
		ret = q6apm_voice_call_cleanup(voice);
		if (ret)
			goto retry;
	}
	ret = q6apm_voice_call_put(voice, true);
	if (ret >= 0)
		return;
	/* Malformed/unsupported configurations require a new off/on request. */
	if (ret != -EBUSY && !READ_ONCE(voice->pinned)) {
		dev_err(voice->component->dev, "voice UCM START failed: %d; disable UCM request\n",
			ret);
		return;
	}
retry:
	if (READ_ONCE(voice->ucm_requested))
		queue_delayed_work(system_long_wq, &voice->ucm_work, msecs_to_jiffies(100));
}

static int q6apm_voice_ucm_put(struct q6apm_voice *voice, bool requested)
{
	bool changed;
	int ret;

	guard(mutex)(&voice->ucm_lock);
	if (requested) {
		guard(mutex)(&voice->operation_lock);
		guard(mutex)(&voice->lock);
		if (voice->ucm_requested)
			return 0;
		if (voice->ucm_pinned || voice->pinned)
			return -EBUSY;
		if (!try_module_get(THIS_MODULE))
			return -ENODEV;
		voice->ucm_pinned = true;
		WRITE_ONCE(voice->ucm_requested, true);
		/* UCM card probing may briefly enable devices. Debounce START. */
		queue_delayed_work(system_long_wq, &voice->ucm_work, msecs_to_jiffies(300));
		return 1;
	}
	/* Never hold operation_lock while joining a worker that takes it. */
	changed = READ_ONCE(voice->ucm_requested) || voice->ucm_pinned;
	WRITE_ONCE(voice->ucm_requested, false);
	cancel_delayed_work_sync(&voice->ucm_work);
	guard(mutex)(&voice->operation_lock);
	ret = q6apm_voice_call_cleanup(voice);
	if (ret)
		return ret;
	if (voice->ucm_pinned) {
		voice->ucm_pinned = false;
		module_put(THIS_MODULE);
	}
	return changed;
}

static int q6apm_voice_put(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct q6apm_voice_control *request = (void *)control->private_value;
	struct q6apm_voice *voice = request->voice;
	long requested = value->value.integer.value[0];

	if (requested != 0 && requested != 1)
		return -EINVAL;
	if (request->ucm)
		return q6apm_voice_ucm_put(voice, requested);
	guard(mutex)(&voice->operation_lock);
	if (READ_ONCE(voice->ucm_requested) || voice->ucm_pinned)
		return -EBUSY;
	return q6apm_voice_call_put(voice, requested);
}

static int q6apm_voice_volume_info(struct snd_kcontrol *control,
				   struct snd_ctl_elem_info *info)
{
	struct q6apm_voice *voice = (void *)control->private_value;

	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 1;
	info->value.integer.min = 0;
	info->value.integer.max = voice->routes[0].board.volume_levels - 1;
	return 0;
}

static int q6apm_voice_volume_get(struct snd_kcontrol *control,
				  struct snd_ctl_elem_value *value)
{
	struct q6apm_voice *voice = (void *)control->private_value;

	guard(mutex)(&voice->lock);
	value->value.integer.value[0] = voice->volume;
	return 0;
}

/* Highest is loudest. A running call takes the new level at once. */
static int q6apm_voice_volume_put(struct snd_kcontrol *control,
				  struct snd_ctl_elem_value *value)
{
	struct q6apm_voice *voice = (void *)control->private_value;
	long level = value->value.integer.value[0];
	const struct q6apm_voice_command *command;
	u32 previous;
	int ret;

	if (level < 0 || level >= voice->routes[0].board.volume_levels)
		return -EINVAL;
	guard(mutex)(&voice->lock);
	if (level == voice->volume)
		return 0;
	previous = voice->volume;
	voice->volume = level;
	q6apm_voice_patch_volume(voice);
	command = voice->keys_command;
	if (!voice->call_active || !command)
		return 1;
	ret = q6apm_hostless_set_payload(voice->graphs[command->graph].session,
					 command->destination, command->data, command->size);
	if (ret) {
		voice->volume = previous;
		q6apm_voice_patch_volume(voice);
		return ret;
	}
	return 1;
}

static int q6apm_voice_route_info(struct snd_kcontrol *control,
				  struct snd_ctl_elem_info *info)
{
	struct q6apm_voice *voice = (void *)control->private_value;
	const char *names[Q6APM_VOICE_MAX_ROUTES];
	u32 i;

	for (i = 0; i < voice->num_routes; i++)
		names[i] = voice->routes[i].name;
	return snd_ctl_enum_info(info, 1, voice->num_routes, names);
}

static int q6apm_voice_route_get(struct snd_kcontrol *control,
				 struct snd_ctl_elem_value *value)
{
	struct q6apm_voice *voice = (void *)control->private_value;

	guard(mutex)(&voice->lock);
	value->value.enumerated.item[0] = voice->route;
	return 0;
}

static int q6apm_voice_route_put(struct snd_kcontrol *control,
				 struct snd_ctl_elem_value *value)
{
	struct q6apm_voice *voice = (void *)control->private_value;
	u32 next = value->value.enumerated.item[0];
	int ret;

	if (next >= voice->num_routes)
		return -EINVAL;
	guard(mutex)(&voice->operation_lock);
	scoped_guard(mutex, &voice->lock) {
		if (next == voice->route)
			return 0;
		dev_dbg(voice->component->dev, "voice ROUTE %s -> %s (active=%d)\n",
			 voice->routes[voice->route].name, voice->routes[next].name,
			 voice->call_active);
		if (!voice->call_active) {
			voice->route = next;
			return 1;
		}
	}
	ret = q6apm_voice_call_cleanup(voice);
	if (ret)
		return ret;
	scoped_guard(mutex, &voice->lock)
		voice->route = next;
	if (READ_ONCE(voice->ucm_requested)) {
		/* Let UCM finish enabling/disabling devices before restarting on the new route. */
		mod_delayed_work(system_long_wq, &voice->ucm_work, msecs_to_jiffies(300));
		return 1;
	}
	ret = q6apm_voice_call_put(voice, true);
	if (ret < 0)
		return ret;
	return 1;
}

/* Write "GRAPH DESTINATION MODULE PARAMETER SIZE" (graph 0 RX, 1 TX); read the reply. */
static ssize_t q6apm_voice_get_write(struct file *file, const char __user *from,
				     size_t count, loff_t *ppos)
{
	struct q6apm_voice *voice = file->private_data;
	u32 graph, destination, module, parameter;
	char text[64];
	size_t size;

	if (count >= sizeof(text))
		return -EINVAL;
	if (copy_from_user(text, from, count))
		return -EFAULT;
	text[count] = 0;
	if (sscanf(text, "%u %i %i %i %zu", &graph, &destination, &module, &parameter,
		   &size) != 5 || graph > 1 || !size || size > sizeof(voice->reply))
		return -EINVAL;
	guard(mutex)(&voice->lock);
	if (!voice->call_active || !voice->graphs[graph].session)
		return -ENODEV;
	voice->reply_status = q6apm_hostless_get_cfg(voice->graphs[graph].session, destination,
						     module, parameter, voice->reply, &size);
	voice->reply_size = size;
	return count;
}

static ssize_t q6apm_voice_get_read(struct file *file, char __user *to,
				    size_t count, loff_t *ppos)
{
	struct q6apm_voice *voice = file->private_data;
	char text[16 + 3 * sizeof(voice->reply)];
	int length;

	scoped_guard(mutex, &voice->lock) {
		length = scnprintf(text, sizeof(text), "%d:", voice->reply_status);
		length += scnprintf(text + length, sizeof(text) - length, " %*ph\n",
				    (int)min_t(size_t, voice->reply_size, 64), voice->reply);
	}
	return simple_read_from_buffer(to, count, ppos, text, length);
}

static const struct file_operations q6apm_voice_get_fops = {
	.open = simple_open,
	.read = q6apm_voice_get_read,
	.write = q6apm_voice_get_write,
	.llseek = default_llseek,
};

struct q6apm_voice *q6apm_voice_create(struct snd_soc_component *component)
{
	struct snd_kcontrol_new controls[4] = { {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call Switch",
		.info = snd_ctl_boolean_mono_info,
		.get = q6apm_voice_get,
		.put = q6apm_voice_put,
	}, {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call UCM Switch",
		.info = snd_ctl_boolean_mono_info,
		.get = q6apm_voice_get,
		.put = q6apm_voice_put,
	}, {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call Volume",
		.info = q6apm_voice_volume_info,
		.get = q6apm_voice_volume_get,
		.put = q6apm_voice_volume_put,
	}, {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Voice Call Route",
		.info = q6apm_voice_route_info,
		.get = q6apm_voice_route_get,
		.put = q6apm_voice_route_put,
	} };
	struct q6apm_voice *voice;
	u32 i, num_controls;
	int ret;

	voice = kzalloc_obj(*voice);
	if (!voice)
		return ERR_PTR(-ENOMEM);
	/* A board without a voice profile has no calls; nor does a broken one. */
	ret = q6apm_voice_board_load(component->card, &voice->routes[0].board);
	if (ret) {
		if (ret != -ENOENT)
			dev_err(component->dev, "voice profile unusable: %d\n", ret);
		kfree(voice);
		return NULL;
	}
	voice->routes[0].name = q6apm_voice_route_specs[0].name;
	voice->routes[0].profile = kasprintf(GFP_KERNEL, Q6APM_VOICE_PROFILE,
					     component->card->driver_name, component->card->name,
					     q6apm_voice_route_specs[0].suffix);
	if (!voice->routes[0].profile) {
		kfree(voice);
		return ERR_PTR(-ENOMEM);
	}
	voice->num_routes = 1;
	for (i = 1; i < Q6APM_VOICE_MAX_ROUTES; i++) {
		struct q6apm_voice_route *route = &voice->routes[voice->num_routes];

		ret = q6apm_voice_board_load_route(component->card,
						   q6apm_voice_route_specs[i].suffix,
						   &route->board);
		if (ret) {
			if (ret != -ENOENT)
				dev_warn(component->dev, "voice route %s unusable: %d\n",
					 q6apm_voice_route_specs[i].name, ret);
			continue;
		}
		route->name = q6apm_voice_route_specs[i].name;
		route->profile = kasprintf(GFP_KERNEL, Q6APM_VOICE_PROFILE,
					   component->card->driver_name, component->card->name,
					   q6apm_voice_route_specs[i].suffix);
		if (!route->profile) {
			while (voice->num_routes)
				kfree(voice->routes[--voice->num_routes].profile);
			kfree(voice);
			return ERR_PTR(-ENOMEM);
		}
		voice->num_routes++;
	}
	voice->component = component;
	mutex_init(&voice->lock);
	mutex_init(&voice->operation_lock);
	mutex_init(&voice->ucm_lock);
	INIT_DELAYED_WORK(&voice->ucm_work, q6apm_voice_ucm_work);
	voice->volume = voice->routes[0].board.volume_levels - 1;
	for (i = 0; i < ARRAY_SIZE(voice->controls); i++) {
		voice->controls[i].voice = voice;
		voice->controls[i].ucm = i == 1;
		controls[i].private_value = (unsigned long)&voice->controls[i];
	}
	controls[2].private_value = (unsigned long)voice;
	controls[3].private_value = (unsigned long)voice;
	num_controls = voice->num_routes > 1 ? 4 : 3;
	ret = snd_soc_add_component_controls(component, controls, num_controls);
	if (ret) {
		while (voice->num_routes)
			kfree(voice->routes[--voice->num_routes].profile);
		kfree(voice);
		return ERR_PTR(ret);
	}
	voice->debugfs = debugfs_create_file("voice_get", 0600, component->debugfs_root, voice,
					     &q6apm_voice_get_fops);
	return voice;
}

void q6apm_voice_free(struct q6apm_voice *voice)
{
	int ret;

	if (IS_ERR_OR_NULL(voice))
		return;
	ret = q6apm_voice_ucm_put(voice, false);
	if (ret < 0) {
		/* Preserve callback data and descriptors for an unresolved DSP request. */
		dev_err(voice->component->dev, "voice removal cleanup failed: %d\n",
			ret);
		return;
	}
	debugfs_remove(voice->debugfs);
	while (voice->num_routes)
		kfree(voice->routes[--voice->num_routes].profile);
	kfree(voice);
}
