/* The radio channels of a network or pager on the control socket (channels_control.h)
 *
 * Every program gives its channels and their subscribers to the status display at each change of a
 * state, in the order of its transceivers. That is what is shown here. What a channel measures is
 * taken from the measurements display.
 */

#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <ctype.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../libcontrol/control.h"
#include "sender.h"
#include "channels_control.h"

#define MEASURED_MAX	16	/* values of a channel */
#define WINDOW_S	1.0

/* a value as a field of the socket */
typedef struct measured {
	const dispmeasparam_t	*param;
	char			name[32], unit[16];
} measured_t;

typedef struct channel {
	control_component_t	c;
	control_component_t	signal;
	control_component_t	squelch;
	char			squelch_path[56];
	char			signal_path[56];
	control_field_t		fields[MEASURED_MAX + 1];
	measured_t		measured[MEASURED_MAX];
	int			measured_n;
	char			path[48];
	sender_t		*sender;
	int			number;
	char			iq_tx[24], iq_rx[24];	/* its components on the SDR */
	control_stream_t	streams[3];
} channel_t;

static channel_t channels[MAX_SENDER];
static int channels_n;
static double window_end;

typedef struct channel_status {
	char	channel[DISPLAY_STATUS_TEXT], type[DISPLAY_STATUS_TEXT], state[DISPLAY_STATUS_TEXT];
	char	subscribers[DISPLAY_STATUS_LIST * (2 * DISPLAY_STATUS_TEXT + 32)];
	int	subscriber_count;
	double	tx_freq, rx_freq;
	const char *iq_tx, *iq_rx;
} channel_status_t;

#define FIELD(member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(channel_status_t, member), .unit = field_unit, .help = field_help }

/* what the channels of the program can show, each word once */
static const char *type_choices[16], *state_choices[32];

static control_field_t channel_fields[] = {
	FIELD(channel, CONTROL_STRING, NULL, "number or name of the channel in the network"),
	FIELD(type, CONTROL_STRING, NULL, "what the network uses it for, empty: the network has only one type"),
	FIELD(state, CONTROL_STRING, NULL, "as the status display shows it, empty: the network tells none"),
	FIELD(subscribers, CONTROL_LIST, NULL, "phones or pagers that are served or wait on it, at most 32: number and state (null: the network tells none)"),
	FIELD(subscriber_count, CONTROL_INT, NULL, "all of them"),
	FIELD(tx_freq, CONTROL_DOUBLE, "Hz", "of the base station"),
	FIELD(rx_freq, CONTROL_DOUBLE, "Hz", "of the base station"),
	FIELD(iq_tx, CONTROL_TEXT, NULL, "the channel of the SDR that it is sent on, a component; unknown: none"),
	FIELD(iq_rx, CONTROL_TEXT, NULL, "the same of the reception"),
	{ .name = NULL }
};

static void channel_get_status(void *obj, void *status)
{
	const channel_t *channel = obj;
	channel_status_t *s = status;
	const display_status_t *shown = display_status_get(channel->number);
	json_out_t item = { 0 };
	int i;

	snprintf(s->channel, sizeof(s->channel), "%s", channel->sender->kanal);
	s->tx_freq = (channel->sender->sendefrequenz > 0.0) ? channel->sender->sendefrequenz : NAN;
	s->rx_freq = (channel->sender->empfangsfrequenz > 0.0) ? channel->sender->empfangsfrequenz : NAN;
	s->iq_tx = control_has(channel->iq_tx) ? channel->iq_tx : NULL;
	s->iq_rx = control_has(channel->iq_rx) ? channel->iq_rx : NULL;
	/* the program has not shown its channels yet */
	if (!shown || strcmp(shown->channel, s->channel))
		return;
	snprintf(s->type, sizeof(s->type), "%s", shown->type);
	snprintf(s->state, sizeof(s->state), "%s", shown->state);
	s->subscriber_count = shown->subscriber_count;
	for (i = 0; i < shown->subscriber_count && i < DISPLAY_STATUS_LIST; i++) {
		json_reset(&item);
		json_open(&item, NULL, '{');
		json_string(&item, "number", shown->subscribers[i].number);
		json_string(&item, "state", shown->subscribers[i].state[0] ? shown->subscribers[i].state : NULL);
		json_close(&item, '}');
		json_list_add(s->subscribers, sizeof(s->subscribers), &item);
	}
	json_free(&item);
}

/* "Frame Level" and "%.1f %% (last)" give "frame_level" and "%" */
static void measured_names(measured_t *m)
{
	const char *from = m->param->name, *end;
	size_t n = 0;

	for (; *from && n < sizeof(m->name) - 1; from++) {
		if (isalnum((unsigned char)*from))
			m->name[n++] = tolower((unsigned char)*from);
		else if (n && m->name[n - 1] != '_')
			m->name[n++] = '_';
	}
	m->name[n] = '\0';
	from = strchr(m->param->format, 'f');
	from = from ? from + 1 : "";
	while (*from == ' ')
		from++;
	end = strstr(from, " (");
	snprintf(m->unit, sizeof(m->unit), "%.*s", end ? (int)(end - from) : (int)strlen(from), from);
	if (!strcmp(m->unit, "%%"))
		strcpy(m->unit, "%");
}

static void signal_get_status(void *obj, void *status)
{
	const channel_t *channel = obj;
	double *values = status;
	int i;

	for (i = 0; i < channel->measured_n; i++)
		values[i] = channel->measured[i].param->window;
}

/* what the channel measures; nothing to offer without a measurement */
static int signal_add(channel_t *channel, const char *program)
{
	const dispmeasparam_t *param;

	channel->measured_n = 0;
	for (param = channel->sender->dispmeas.param; param && channel->measured_n < MEASURED_MAX; param = param->next) {
		measured_t *m = &channel->measured[channel->measured_n];

		if (param->of_sdr)
			continue;
		m->param = param;
		measured_names(m);
		channel->fields[channel->measured_n] = (control_field_t){
			.name = m->name, .type = CONTROL_DOUBLE, .offset = channel->measured_n * sizeof(double), .unit = m->unit[0] ? m->unit : NULL,
			.help = (param->type == DISPLAY_MEAS_LAST) ? "the last one" : (param->type == DISPLAY_MEAS_AVG) ? "average of a second"
			      : (param->type == DISPLAY_MEAS_PEAK) ? "peak of a second" : "peak to peak in a second",
		};
		channel->measured_n++;
	}
	channel->fields[channel->measured_n].name = NULL;
	if (!channel->measured_n)
		return 0;
	snprintf(channel->signal_path, sizeof(channel->signal_path), "%s/ch%d/signal", program, channel->number);
	channel->signal = (control_component_t){
		.path = channel->signal_path, .help = "what the channel measures", .obj = channel,
		.status = channel->fields, .status_size = channel->measured_n * sizeof(double), .get_status = signal_get_status,
	};
	return control_add(&channel->signal);
}

/* The program has shown its channels anew: their subscribers are told now */
static void channels_shown(void)
{
	int i;

	for (i = 0; i < channels_n; i++)
		control_changed(&channels[i].c);
}

void channels_control_poll(double now)
{
	int i;

	if (now < window_end)
		return;
	window_end = now + WINDOW_S;
	for (i = 0; i < channels_n; i++)
		display_measurements_window(&channels[i].sender->dispmeas);
}

/* The channels of the SDR are the senders of its device in the order of their list, the first device
 * is on the socket; a paging channel comes after them */
static void name_iq_channels(channel_t *channel)
{
	const sender_t *sender;
	int k = 0;

	for (sender = sender_head; sender && sender != channel->sender; sender = sender->slave)
		k++;
	channel->iq_tx[0] = channel->iq_rx[0] = '\0';
	if (!sender)
		return;
	snprintf(channel->iq_tx, sizeof(channel->iq_tx), "sdr/tx/ch%d", k);
	snprintf(channel->iq_rx, sizeof(channel->iq_rx), "sdr/rx/ch%d", k);
}

/* What the decoder gets and what is sent, where there is such a direction */
static void add_streams(channel_t *channel, int tx, int rx)
{
	sender_t *sender = channel->sender;
	control_stream_t *stream = channel->streams;

	memset(channel->streams, 0, sizeof(channel->streams));
	sender->wave_stream = sender->sent_stream = NULL;
	if (rx || sender->loopback) {
		*stream = (control_stream_t){ .name = "wave", .channels = 1, .rate = sender->samplerate,
			.help = "what the decoder of the channel gets: demodulated, after gain and de-emphasis, 1 is the deviation of speech level" };
		sender->wave_stream = stream++;
	}
	if (tx) {
		/* a deviation of 1 is that of a line, not of a radio */
		*stream = (control_stream_t){ .name = "sent", .channels = 1, .rate = sender->samplerate,
			.unit = (!sender->am && sender->max_deviation > 1.0) ? "Hz" : NULL,
			.help = "what modulates the transmitter of the channel, also while the carrier is off" };
		sender->sent_stream = stream;
	}
}

/* Add names to choices of so many places; without place for all of them there are no choices */
static void add_choices(const char **choices, int size, const char *const *names)
{
	int i;

	for (; names && *names; names++) {
		for (i = 0; choices[i] && strcmp(choices[i], *names); i++)
			;
		if (i == size - 1) {
			choices[0] = NULL;
			return;
		}
		choices[i] = *names;
	}
}

/* The words that type and state of the channels can be, where the network tells them */
static void set_choices(void)
{
	const sender_t *sender;
	control_field_t *f;

	memset(type_choices, 0, sizeof(type_choices));
	memset(state_choices, 0, sizeof(state_choices));
	for (sender = sender_head; sender; sender = sender->next) {
		add_choices(type_choices, sizeof(type_choices) / sizeof(type_choices[0]), sender->type_names);
		add_choices(state_choices, sizeof(state_choices) / sizeof(state_choices[0]), sender->state_names);
	}
	for (f = channel_fields; f->name; f++) {
		if (!strcmp(f->name, "type"))
			f->choices = type_choices[0] ? type_choices : NULL;
		if (!strcmp(f->name, "state"))
			f->choices = state_choices[0] ? state_choices : NULL;
	}
}

int channels_control_add(const char *program, int tx, int rx)
{
	sender_t *sender;
	channel_t *channel;
	int rc = 0;

	channels_control_remove();
	control_program(program, "network");
	set_choices();
	for (sender = sender_head; sender && channels_n < MAX_SENDER; sender = sender->next) {
		channel = &channels[channels_n];
		snprintf(channel->path, sizeof(channel->path), "%s/ch%d", program, channels_n);
		channel->sender = sender;
		channel->number = channels_n;
		name_iq_channels(channel);
		add_streams(channel, tx, rx);
		channel->c = (control_component_t){
			.path = channel->path, .help = "a radio channel", .kind = "channel", .obj = channel,
			.status = channel_fields, .status_size = sizeof(channel_status_t), .get_status = channel_get_status,
			.streams = channel->streams,
		};
		rc = control_add(&channel->c);
		if (rc < 0) {
			sender->wave_stream = sender->sent_stream = NULL;
			break;
		}
		channels_n++;
		rc = signal_add(channel, program);
		if (rc == 0 && sender->squelch_part) {
			snprintf(channel->squelch_path, sizeof(channel->squelch_path), "%s/ch%d/squelch", program, channel->number);
			channel->squelch = *sender->squelch_part;
			channel->squelch.path = channel->squelch_path;
			channel->squelch.obj = sender->squelch_obj;
			/* the option is for all channels */
			if (sender_head->next)
				channel->squelch.options = NULL;
			rc = control_add(&channel->squelch);
		}
		if (rc < 0)
			break;
	}
	if (rc < 0)
		channels_control_remove();
	else
		display_status_on_update(channels_shown);
	return rc;
}

void channels_control_remove(void)
{
	display_status_on_update(NULL);
	while (channels_n) {
		channels_n--;
		channels[channels_n].sender->wave_stream = NULL;
		channels[channels_n].sender->sent_stream = NULL;
		control_remove(&channels[channels_n].squelch);
		control_remove(&channels[channels_n].signal);
		control_remove(&channels[channels_n].c);
	}
}
