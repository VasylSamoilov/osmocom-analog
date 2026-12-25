/* display status functions
 *
 * (C) 2017 by Andreas Eversberg <jolly@eversberg.eu>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libdisplay/display.h"

static int status_on = 0;
static int line_count = 0;
static int lines_total = 0;
static char screen[MAX_HEIGHT_STATUS][MAX_DISPLAY_WIDTH];
static display_status_t channels[MAX_HEIGHT_STATUS];
static int channels_n;
static void (*on_update)(void);

static void print_status(int on)
{
	int i, j;
	int w, h;

	get_win_size(&w, &h);
	if (w > MAX_DISPLAY_WIDTH - 1)
		w = MAX_DISPLAY_WIDTH - 1;

	if (w > MAX_DISPLAY_WIDTH)
		w = MAX_DISPLAY_WIDTH;
	h--;
	if (h > lines_total)
		h = lines_total;

	lock_logging();
	enable_limit_scroll(false);
	printf("\0337\033[H\033[1;37m");
	for (i = 0; i < h; i++) {
		j = 0;
		if (on) {
			for (j = 0; j < w; j++)
				putchar(screen[i][j]);
		} else {
			for (j = 0; j < w; j++)
				putchar(' ');
		}
		putchar('\n');
	}
	printf("\0338"); fflush(stdout);
	enable_limit_scroll(true);
	unlock_logging();
}

void display_status_on(int on)
{
	if (status_on)
		print_status(0);

	if (on < 0)
		status_on = 1 - status_on;
	else
		status_on = on;

	if (status_on)
		print_status(1);

	if (status_on)
		logging_limit_scroll_top(lines_total);
	else
		logging_limit_scroll_top(0);
}

/* start status display */
void display_status_start(void)
{
	memset(screen, ' ', sizeof(screen));
	memset(screen[0], '-', sizeof(screen[0]));
	memcpy(screen[0] + 4, "Channel Status", 14);
	line_count = 1;
	channels_n = 0;
}

void display_status_channel(const char *kanal, const char *type, const char *state)
{
	char line[MAX_DISPLAY_WIDTH];

	if (channels_n < MAX_HEIGHT_STATUS) {
		display_status_t *c = &channels[channels_n++];

		memset(c, 0, sizeof(*c));
		snprintf(c->channel, sizeof(c->channel), "%s", kanal);
		snprintf(c->type, sizeof(c->type), "%s", type ? type : "");
		snprintf(c->state, sizeof(c->state), "%s", state);
	}

	/* add empty line after previous channel+subscriber */
	if (line_count > 1 && line_count < MAX_HEIGHT_STATUS)
		line_count++;

	if (line_count == MAX_HEIGHT_STATUS)
		return;

	if (type)
		snprintf(line, sizeof(line), "Channel: %s Type: %s State: %s", kanal, type, state);
	else
		snprintf(line, sizeof(line), "Channel: %s State: %s", kanal, state);
	line[sizeof(line) - 1] = '\0';
	memcpy(screen[line_count++], line, strlen(line));
}

void display_status_subscriber(const char *number, const char *state)
{
	char line[MAX_DISPLAY_WIDTH];

	if (channels_n) {
		display_status_t *c = &channels[channels_n - 1];

		if (c->subscriber_count < DISPLAY_STATUS_LIST) {
			snprintf(c->subscribers[c->subscriber_count].number, DISPLAY_STATUS_TEXT, "%s", number);
			snprintf(c->subscribers[c->subscriber_count].state, DISPLAY_STATUS_TEXT, "%s", state ? state : "");
		}
		c->subscriber_count++;
	}

	if (line_count == MAX_HEIGHT_STATUS)
		return;

	if (state)
		snprintf(line, sizeof(line), "  Subscriber: %s State: %s", number, state);
	else
		snprintf(line, sizeof(line), "  Subscriber: %s", number);
	line[sizeof(line) - 1] = '\0';
	memcpy(screen[line_count++], line, strlen(line));
}

const display_status_t *display_status_get(int index)
{
	return (index >= 0 && index < channels_n) ? &channels[index] : NULL;
}

int display_status_find(const char *channel)
{
	int i;

	for (i = 0; i < channels_n; i++) {
		if (!strcmp(channels[i].channel, channel))
			return i;
	}
	return -1;
}

void display_status_on_update(void (*updated)(void))
{
	on_update = updated;
}

void display_status_end(void)
{
	if (line_count < MAX_HEIGHT_STATUS) {
		memset(screen[line_count], '-', sizeof(screen[line_count]));
		line_count++;
	}
	/* if last total lines exceed current line count, keep it, so removed lines are overwritten with spaces */
	if (line_count > lines_total)
		lines_total = line_count;
	if (status_on)
		print_status(1);
	/* set new total lines */
	lines_total = line_count;
	if (status_on)
		logging_limit_scroll_top(lines_total);
	if (on_update)
		on_update();
}


