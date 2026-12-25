/* channels: types, creation and state
 *
 * (C) 2021 by Andreas Eversberg <jolly@eversberg.eu>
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

#define CHAN mpt1327->sender.kanal

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include <osmocom/core/timer.h>
#include "mpt1327.h"
#include "dsp.h"
#include "message.h"
#include "base.h"

/* check if number is a valid station ID */
const char *mpt1327_number_valid(const char *number)
{
	int value;
	static char error[256];

	/* assume that the number has valid length(s) and digits */

	value = (number[0] - '0') * 100 + (number[1] - '0') * 10 + (number[2] - '0');
	if (value > 127) {
		sprintf(error, "Prefix '%03d' is not in range 000..127.", value);
		return error;
	}
	value = atoi(number + 3);
	if (value > IDENT_LAST || value < 1) {
		sprintf(error, "Ident '%04d' is not in range 0001..%d.", value, IDENT_LAST);
		return error;
	}

	return NULL;
}

static struct mpt1327_channels {
	enum mpt1327_chan_type chan_type;
	const char *short_name;
	const char *long_name;
} mpt1327_channels[] = {
	{ CHAN_TYPE_CC,		"CC",	"control channel" },
	{ CHAN_TYPE_TC,		"TC",	"traffic channel" },
	{ CHAN_TYPE_CC_TC,	"CC/TC","combined control & traffic channel" },
	/* the last one is not chosen as a type, but by the role of the program */
	{ CHAN_TYPE_MONITOR,	"monitor","received only" },
	{ 0, NULL, NULL }
};

void mpt1327_channel_list(void)
{
	int i;

	printf("Type\t\tDescription\n");
	printf("------------------------------------------------------------------------\n");
	for (i = 0; mpt1327_channels[i].chan_type != CHAN_TYPE_MONITOR; i++)
		printf("%s%s\t%s\n", mpt1327_channels[i].short_name, (strlen(mpt1327_channels[i].short_name) >= 8) ? "" : "\t", mpt1327_channels[i].long_name);
}

int mpt1327_channel_by_short_name(const char *short_name)
{
	int i;

	for (i = 0; mpt1327_channels[i].chan_type != CHAN_TYPE_MONITOR; i++) {
		if (!strcasecmp(mpt1327_channels[i].short_name, short_name)) {
			LOGP(DMPT1327, LOGL_INFO, "Selecting channel '%s' = %s\n", mpt1327_channels[i].short_name, mpt1327_channels[i].long_name);
			return mpt1327_channels[i].chan_type;
		}
	}

	return -1;
}

const char *chan_type_short_name(enum mpt1327_chan_type chan_type)
{
	int i;

	for (i = 0; mpt1327_channels[i].short_name; i++) {
		if (mpt1327_channels[i].chan_type == chan_type)
			return mpt1327_channels[i].short_name;
	}

	return "invalid";
}

const char *chan_type_long_name(enum mpt1327_chan_type chan_type)
{
	int i;

	for (i = 0; mpt1327_channels[i].long_name; i++) {
		if (mpt1327_channels[i].chan_type == chan_type)
			return mpt1327_channels[i].long_name;
	}

	return "invalid";
}

/* A traffic channel that is not used; a combined channel only if there is no other */
mpt1327_t *search_free_tc(void)
{
	sender_t *sender;
	mpt1327_t *tc, *cc_tc = NULL;

	for (sender = sender_head; sender; sender = sender->next) {
		tc = (mpt1327_t *) sender;
		if (tc->state != STATE_IDLE)
			continue;
		if (tc->chan_type == CHAN_TYPE_CC_TC)
			cc_tc = tc;
		if (tc->chan_type == CHAN_TYPE_TC)
			return tc;
	}

	return cc_tc;
}

mpt1327_t *search_cc(void)
{
	sender_t *sender;
	mpt1327_t *cc;

	for (sender = sender_head; sender; sender = sender->next) {
		cc = (mpt1327_t *) sender;
		if (cc->chan_type == CHAN_TYPE_CC_TC || cc->chan_type == CHAN_TYPE_CC)
			return cc;
	}

	return NULL;
}

static const char *mpt1327_state_name(enum mpt1327_state state)
{
	static char invalid[16];

	switch (state) {
	case STATE_NULL:
		return "(NULL)";
	case STATE_IDLE:
		return "IDLE";
	case STATE_BUSY:
		return "BUSY";
	}

	sprintf(invalid, "invalid(%d)", state);
	return invalid;
}

static void mpt1327_display_status(void)
{
	sender_t *sender;
	mpt1327_t *mpt1327;
	char unit_id[32];

	display_status_start();
	for (sender = sender_head; sender; sender = sender->next) {
		mpt1327 = (mpt1327_t *) sender;
		display_status_channel(mpt1327->sender.kanal, chan_type_short_name(mpt1327->chan_type), mpt1327_state_name(mpt1327->state));
		if (mpt1327->call && !mpt1327->call->from_network) {
			sprintf(unit_id, "%d/%d", mpt1327->call->prefix, mpt1327->call->ident);
			display_status_subscriber(unit_id, NULL);
		}
		if (mpt1327->call && mpt1327->call->called_ident) {
			sprintf(unit_id, "%d/%d", mpt1327->call->called_prefix, mpt1327->call->called_ident);
			display_status_subscriber(unit_id, NULL);
		}
	}
	display_status_end();
}

void mpt1327_new_state(mpt1327_t *mpt1327, enum mpt1327_state new_state, mpt1327_call_t *call)
{
	if (mpt1327->state == new_state)
		return;
	LOGP_CHAN(DMPT1327, LOGL_DEBUG, "State change: %s -> %s\n", mpt1327_state_name(mpt1327->state), mpt1327_state_name(new_state));

	mpt1327->call = call;
	mpt1327->state = new_state;
	mpt1327_display_status();
}

/* Create transceiver instance and link to a list. */
int mpt1327_create(enum mpt1327_band band, const char *kanal, enum mpt1327_chan_type chan_type, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback, double squelch_db)
{
	mpt1327_t *mpt1327;
	int rc;

	/* check channel matching and set deviation factor */
	if (mpt1327_channel2freq(band, atoi(kanal), 0) == 0.0)
		return -EINVAL;

	if ((chan_type == CHAN_TYPE_CC || chan_type == CHAN_TYPE_CC_TC) && search_cc()) {
		LOGP(DMPT1327, LOGL_NOTICE, "More than one control channel is not supported, please define other channels as traffic channels!\n");
		return -EINVAL;
	}
	mpt1327 = calloc(1, sizeof(mpt1327_t));
	if (!mpt1327) {
		LOGP(DMPT1327, LOGL_ERROR, "No memory!\n");
		return -EIO;
	}

	LOGP(DMPT1327, LOGL_DEBUG, "Creating 'MPT1327' instance for Channel %s on Band %s (sample rate %d).\n", kanal, mpt1327_band_name(band), samplerate);

	/* init general part of transceiver */
	rc = sender_create(&mpt1327->sender, kanal, mpt1327_channel2freq(band, atoi(kanal), 0), mpt1327_channel2freq(band, atoi(kanal), 1), device, use_sdr, samplerate, rx_gain, tx_gain, 0, 0, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, PAGING_SIGNAL_NONE);
	if (rc < 0) {
		LOGP(DMPT1327, LOGL_ERROR, "Failed to init 'Sender' processing!\n");
		goto error;
	}

	/* init audio processing */
	mpt1327->band = band;
	rc = dsp_init_sender(mpt1327, squelch_db);
	if (rc < 0) {
		LOGP(DMPT1327, LOGL_ERROR, "Failed to init signal processing!\n");
		goto error;
	}

	/* the RX channel filter (SDR, libsdr "The FM channels' filter"): a control channel's FFSK
	 * (1200 Bd, 1200/1800 Hz, 1.5 kHz deviation) as wide as its data and the offset a radio
	 * unit may have (+-1.5 kHz) + our own frequency's uncertainty. Traffic and combined
	 * channels keep the IIR: the linear filter at Carson decoded fewer codewords there
	 * (6 dB: 581 vs 659 of 1405; docs/RX-FILTER-FINDINGS.md). */
	if (chan_type == CHAN_TYPE_CC)
		sender_set_rx_shape(&mpt1327->sender, SENDER_RX_SHAPE_DATA, MPT1327_RX_DATA_HZ(mpt1327_max_deviation(band)), 0.0, MPT1327_RX_TOL_HZ);
	/* every channel centred on the received carriers' offset (the codewords' self-calibration) */
	mpt1327->sender.rx_offset_follow = 1;

	mpt1327->chan_type = chan_type;

	/* go into idle state */
	mpt1327_go_idle(mpt1327);

	LOGP(DMPT1327, LOGL_NOTICE, "Created channel #%s of type '%s' = %s\n", kanal, chan_type_short_name(chan_type), chan_type_long_name(chan_type));

	return 0;

error:
	mpt1327_destroy(&mpt1327->sender);

	return rc;
}

void mpt1327_check_channels(void)
{
	sender_t *sender;
	mpt1327_t *mpt1327;
	int cc = 0, tc = 0;
	int note = 0;

	for (sender = sender_head; sender; sender = sender->next) {
		mpt1327 = (mpt1327_t *) sender;
		if (mpt1327->chan_type == CHAN_TYPE_CC)
			cc = 1;
		if (mpt1327->chan_type == CHAN_TYPE_TC)
			tc = 1;
		if (mpt1327->chan_type == CHAN_TYPE_CC_TC) {
			cc = 1;
			tc = 1;
		}
	}
	if (cc && !tc) {
		LOGP(DMPT1327, LOGL_NOTICE, "\n");
		LOGP(DMPT1327, LOGL_NOTICE, "*** Selected channel(s) can be used for control only.\n");
		LOGP(DMPT1327, LOGL_NOTICE, "*** No call is possible.\n");
		LOGP(DMPT1327, LOGL_NOTICE, "*** Use at least one 'TC'!\n");
		note = 1;
	}
	if (tc && !cc) {
		LOGP(DMPT1327, LOGL_NOTICE, "\n");
		LOGP(DMPT1327, LOGL_NOTICE, "*** Selected channel(s) can be used for traffic only.\n");
		LOGP(DMPT1327, LOGL_NOTICE, "*** No call to the mobile phone is possible.\n");
		LOGP(DMPT1327, LOGL_NOTICE, "*** Use one 'CC'!\n");
		note = 1;
	}
	if (note)
		LOGP(DMPT1327, LOGL_NOTICE, "\n");
}

/* What all monitor channels receive: MPT_DOWN: the base station, MPT_UP: the radio units; before the SDR is opened */
void mpt1327_monitor(int dir)
{
	sender_t *sender;
	mpt1327_t *mpt1327;

	for (sender = sender_head; sender; sender = sender->next) {
		mpt1327 = (mpt1327_t *) sender;
		if (mpt1327->chan_type != CHAN_TYPE_MONITOR)
			continue;
		mpt1327->monitor_dir = dir;
		sender->empfangsfrequenz = mpt1327_channel2freq(mpt1327->band, atoi(sender->kanal), dir == MPT_UP);
	}
}

/* Destroy transceiver instance and unlink from list. */
void mpt1327_destroy(sender_t *sender)
{
	mpt1327_t *mpt1327 = (mpt1327_t *) sender;

	LOGP(DMPT1327, LOGL_DEBUG, "Destroying 'MPT1327' instance for channel = %s.\n", sender->kanal);

	mpt1327_flush_queue(mpt1327);
	dsp_cleanup_sender(mpt1327);
	sender_destroy(&mpt1327->sender);
	free(sender);
}

/* A traffic channel is switched off, a control channel starts over. */
void mpt1327_go_idle(mpt1327_t *mpt1327)
{
	mpt1327->pressel_on = 0;

	LOGP(DMPT1327, LOGL_INFO, "Entering IDLE state on channel %s.\n", mpt1327->sender.kanal);
	mpt1327_new_state(mpt1327, STATE_IDLE, NULL);
	/* a call that has not used a combined channel yet leaves the control channel running */
	if (mpt1327->chan_type == CHAN_TYPE_CC_TC && mpt1327->dsp_mode == DSP_MODE_CONTROL)
		return;
	memset(&mpt1327->tx_sched, 0, sizeof(mpt1327->tx_sched));
	switch (mpt1327->chan_type) {
	case CHAN_TYPE_CC:
	case CHAN_TYPE_CC_TC:
		mpt1327->tx_sched.state = SCHED_STATE_CC_IDLE;
		mpt1327_set_dsp_mode(mpt1327, DSP_MODE_CONTROL, 0);
		break;
	case CHAN_TYPE_TC:
		mpt1327->tx_sched.state = SCHED_STATE_TC_IDLE;
		mpt1327_set_dsp_mode(mpt1327, DSP_MODE_OFF, 0);
		break;
	case CHAN_TYPE_MONITOR:
		mpt1327_set_dsp_mode(mpt1327, DSP_MODE_MONITOR, 0);
		break;
	}
}
