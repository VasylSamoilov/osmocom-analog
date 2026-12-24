/* The radio channels of a network or pager on the control socket (channels_control.h)
 *
 * Every program gives its channels and their subscribers to the status display at each change of a
 * state, in the order of its transceivers. That is what is shown here.
 */

#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../libcontrol/control.h"
#include "sender.h"
#include "channels_control.h"

typedef struct channel {
	control_component_t	c;
	char			path[48];
	const sender_t		*sender;
	int			number;
} channel_t;

static channel_t channels[MAX_SENDER];
static int channels_n;

typedef struct channel_status {
	char	channel[DISPLAY_STATUS_TEXT], type[DISPLAY_STATUS_TEXT], state[DISPLAY_STATUS_TEXT];
	char	subscribers[DISPLAY_STATUS_LIST];
	int	subscriber_count;
	double	tx_freq, rx_freq;
} channel_status_t;

#define FIELD(member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(channel_status_t, member), .unit = field_unit, .help = field_help }

static const control_field_t channel_fields[] = {
	FIELD(channel, CONTROL_STRING, NULL, "number or name of the channel in the network"),
	FIELD(type, CONTROL_STRING, NULL, "what the network uses it for, empty: the network has only one type"),
	FIELD(state, CONTROL_STRING, NULL, NULL),
	FIELD(subscribers, CONTROL_STRING, NULL, "phones or pagers that are served or wait on it, with their state"),
	FIELD(subscriber_count, CONTROL_INT, NULL, NULL),
	FIELD(tx_freq, CONTROL_DOUBLE, "Hz", "of the base station"),
	FIELD(rx_freq, CONTROL_DOUBLE, "Hz", "of the base station"),
	{ .name = NULL }
};

static void channel_get_status(void *obj, void *status)
{
	const channel_t *channel = obj;
	channel_status_t *s = status;
	const display_status_t *shown = display_status_get(channel->number);

	snprintf(s->channel, sizeof(s->channel), "%s", channel->sender->kanal);
	s->tx_freq = (channel->sender->sendefrequenz > 0.0) ? channel->sender->sendefrequenz : NAN;
	s->rx_freq = (channel->sender->empfangsfrequenz > 0.0) ? channel->sender->empfangsfrequenz : NAN;
	/* the program has not shown its channels yet */
	if (!shown || strcmp(shown->channel, s->channel))
		return;
	snprintf(s->type, sizeof(s->type), "%s", shown->type);
	snprintf(s->state, sizeof(s->state), "%s", shown->state);
	snprintf(s->subscribers, sizeof(s->subscribers), "%s", shown->subscribers);
	s->subscriber_count = shown->subscriber_count;
}

int channels_control_add(const char *program)
{
	const sender_t *sender;
	channel_t *channel;
	int rc = 0;

	channels_control_remove();
	for (sender = sender_head; sender && channels_n < MAX_SENDER; sender = sender->next) {
		channel = &channels[channels_n];
		snprintf(channel->path, sizeof(channel->path), "%s/ch%d", program, channels_n);
		channel->sender = sender;
		channel->number = channels_n;
		channel->c = (control_component_t){
			.path = channel->path, .help = "a radio channel", .obj = channel,
			.status = channel_fields, .status_size = sizeof(channel_status_t), .get_status = channel_get_status,
		};
		rc = control_add(&channel->c);
		if (rc < 0)
			break;
		channels_n++;
	}
	if (rc < 0)
		channels_control_remove();
	return rc;
}

void channels_control_remove(void)
{
	while (channels_n)
		control_remove(&channels[--channels_n].c);
}
