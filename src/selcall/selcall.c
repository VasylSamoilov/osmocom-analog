/* selcall call processing (today German BOS 5-Ton-Folge)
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

#define CHAN selcall->sender.kanal

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include <osmocom/cc/message.h>
#include "../liboptions/options.h"
#include "selcall.h"
#include "dsp.h"

void bos_list_channels(void)
{
	printf("Channels\tBand\n");
	printf("------------------------\n");
	printf("101 - 125\t2 Meter\n");
	printf("  1 -  92\t2 Meter\n");
	printf("347 - 509\t4 Meter\n");
        printf("-> Give channel number or any frequency in MHz (using a dot, e.g. '169.810').\n");
        printf("\n");
}

/* Convert channel to frequency */
double bos_kanal2freq(const char *kanal)
{
        int k;

	if (strchr(kanal, '.'))
		return atof(kanal) * 1e6;

	k = atoi(kanal);

	if (k >= 101 && k <= 125)
		return 169.810e6 + 20e3 * (k - 101);

	if (k >= 1 && k <= 92)
		return 172.160e6 + 20e3 * (k - 1);

	if (k >= 347 && k <= 509)
		return 84.015e6 + 20e3 * (k - 347);

	return 0.0;
}

/* Convert frequency to channel, if possible */
const char *bos_freq2kanal(const char *freq)
{
	double f;
	char kanal[8];

	if (!strchr(freq, '.'))
		return options_strdup(freq);

	f = atof(freq) * 1e6;

	if (f >= 169.810e6 && f <= 170.290e6 && fmod(f - 169.810e6, 20e3) == 0.0) {
		sprintf(kanal, "%.0f", (f - 169.810e6) / 20e3 + 101);
		return options_strdup(kanal);
	}

	if (f >= 172.160e6 && f <= 173.980e6 && fmod(f - 172.160e6, 20e3) == 0.0) {
		sprintf(kanal, "%.0f", (f - 172.160e6) / 20e3 + 1);
		return options_strdup(kanal);
	}

	if (f >= 84.015e6 && f <= 87.255e6 && fmod(f - 84.015e6, 20e3) == 0.0) {
		sprintf(kanal, "%.0f", (f - 84.015e6) / 20e3 + 347);
		return options_strdup(kanal);
	}

	return options_strdup(freq);
}

static const char *const selcall_state_name[] = {
	"IDLE",
	"RUF",
	"DURCHSAGE",
	NULL
};

/* check if number is a valid pager ID */
const char *bos_number_valid(const char *number)
{
	/* assume that the number has valid length(s) and digits */

	if (number[5] && (number[5] < '0' || number[5] > '5'))
		return "Illegal digit #6 (0 = Ruf, 1..5 = siren tone, see -F list)";
	return NULL;
}

int selcall_init(void)
{
	return 0;
}

void selcall_exit(void)
{
}

static void selcall_display_status(void)
{
	sender_t *sender;
	selcall_t *selcall;

	display_status_start();
	for (sender = sender_head; sender; sender = sender->next) {
		selcall = (selcall_t *) sender;
		display_status_channel(selcall->sender.kanal, NULL, selcall_state_name[selcall->state]);
	}
	display_status_end();
}

static void selcall_new_state(selcall_t *selcall, enum selcall_state new_state)
{
	if (selcall->state == new_state)
		return;
	LOGP_CHAN(DSELCALL, LOGL_DEBUG, "State change: %s -> %s\n", selcall_state_name[selcall->state], selcall_state_name[new_state]);
	selcall->state = new_state;
	selcall_display_status();
}

static int selcall_scan_or_loopback(selcall_t *selcall)
{
	char rufzeichen[TONE_MAX_DIGITS + 1];

	if (selcall->scan_from < selcall->scan_to) {
		if (selcall->dtmf) {
			sprintf(rufzeichen, "%u", selcall->scan_from++);
			LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Transmitting DTMF '%s'.\n", rufzeichen);
			dsp_setup_dtmf(selcall, rufzeichen);
			return 1;
		}
		if (selcall->tt_fmt) {
			/* the plan's calls (calls not in the plan skipped) */
			while (selcall->scan_from < selcall->scan_to) {
				sprintf(rufzeichen, "%0*u", selcall->tt_fmt->pairs ? 4 : 3, selcall->scan_from++);
				if (dsp_setup_twotone(selcall, rufzeichen) >= 0) {
					LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Transmitting '%s' (%s, %s).\n", rufzeichen, selcall->tt_fmt->name, selcall->tt_plan);
					return 1;
				}
			}
			return 0;
		}
		if (selcall->tx_sys) {
			/* maritime: the ship's code is 5 figures (the set reads from 4,
			 * the additional information) */
			sprintf(rufzeichen, "%0*u", selcall->m257 ? 5 : selcall->tx_sys->digits, selcall->scan_from++);
			LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Transmitting '%s' (%s).\n", rufzeichen, selcall->tx_sys->name);
			dsp_setup_tones(selcall, rufzeichen);
			return 1;
		}
		sprintf(rufzeichen, "%05d", selcall->scan_from++);
		LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Transmitting ID '%s'.\n", rufzeichen);
		dsp_setup(selcall, rufzeichen, selcall->scan_single ? SELCALL_FUNKTION_NONE : selcall->default_funktion, selcall->default_f1, selcall->default_f2);
		return 1;
	}

	if (selcall->sender.loopback) {
		if (selcall->dtmf) {
			LOGP(DSELCALL, LOGL_INFO, "Sending DTMF '1234567890ABCD*#' for loopback test.\n");
			return dsp_setup_dtmf(selcall, "1234567890ABCD*#") >= 0;
		}
		if (selcall->tt_fmt) {
			/* Z15P's example call 542 (Quick Call I: 1234) */
			strcpy(rufzeichen, selcall->tt_fmt->pairs ? "1234" : "542");
			LOGP(DSELCALL, LOGL_INFO, "Sending '%s' (%s, %s) for loopback test.\n", rufzeichen, selcall->tt_fmt->name, selcall->tt_plan);
			return dsp_setup_twotone(selcall, rufzeichen) >= 0;
		}
		if (selcall->m257) {
			/* M.257-3 1.1.1's example 12 133, reply on VHF channel 16 */
			LOGP(DSELCALL, LOGL_INFO, "Sending '121330016' (m257) for loopback test.\n");
			return dsp_setup_tones(selcall, "121330016") >= 0;
		}
		if (selcall->paging) {
			/* R2001D Fig. 1-2's number 2-19756, second address */
			strcpy(rufzeichen, selcall->paging_preamble ? "2197562" : "197562");
			LOGP(DSELCALL, LOGL_INFO, "Sending '%s' (%s) for loopback test.\n", rufzeichen, selcall->paging->name);
			return dsp_setup_tones(selcall, rufzeichen) >= 0;
		}
		if (selcall->tx_sys) {
			/* each digit once, a repeat */
			snprintf(rufzeichen, sizeof(rufzeichen), "%.*s", selcall->tx_sys->digits, "1033456789012345");
			LOGP(DSELCALL, LOGL_INFO, "Sending '%s' (%s) for loopback test.\n", rufzeichen, selcall->tx_sys->name);
			dsp_setup_tones(selcall, rufzeichen);
			return 1;
		}
		/* TR BOS C 4: the test call 10357; with Feueralarm */
		LOGP(DSELCALL, LOGL_INFO, "Sending 5-Ton-Ruf for loopback test.\n");
		dsp_setup(selcall, "10357", SELCALL_FUNKTION_SIRENE, 675.0, 1240.0);
		return 1;
	}

	return 0;
}

/* Create transceiver instance and link to a list. */
/* the squelch of the called radio opens: a call toward the listener */
static void squelch_open(selcall_t *selcall, const char *code)
{
	selcall->rx_open_left = (long)(selcall->squelch.open_time * TONE_RATE);
	if (selcall->rx_callref) {
		LOGP_CHAN(DSELCALL, LOGL_INFO, "Call '%s' again: open for %.0f s more.\n", code, selcall->squelch.open_time);
		return;
	}
	strncpy(selcall->rx_open_code, code, sizeof(selcall->rx_open_code) - 1);
	selcall->rx_open_code[sizeof(selcall->rx_open_code) - 1] = '\0';
	selcall->rx_audio_pos = 0;
	/* the audio from now on (what is held back came before the call) */
	memset(selcall->rx_hold, 0, sizeof(selcall->rx_hold));
	memset(selcall->rx_hold_car, 0, sizeof(selcall->rx_hold_car));
	selcall->rx_hold_pos = 0;
	/* the call came on a carrier */
	selcall->rx_carrier = 1;
	selcall->rx_callref = call_up_setup(NULL, code, OSMO_CC_NETWORK_UNDEFINED, "");
	LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Squelch open: call to '%s' (closes after %.0f s, on a close call, or when the listener hangs up).\n", code, selcall->squelch.open_time);
}

static void squelch_close(selcall_t *selcall, const char *why)
{
	if (!selcall->rx_callref)
		return;
	LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Squelch closed (call to '%s'): %s.\n", selcall->rx_open_code, why);
	call_up_release(selcall->rx_callref, CAUSE_NORMAL);
	selcall->rx_callref = 0;
}

/* a reading is the code (the first len symbols of it): '*' in the code is
 * any symbol there (wildcard: Vertex VX-4500 '*', Tait '*', Orca 'V',
 * Swissphone 'K') */
static int code_is(const char *code, const char *want, size_t len)
{
	size_t i;

	if (strlen(code) != len)
		return 0;
	for (i = 0; i < len; i++) {
		if (want[i] != '*' && toupper((unsigned char)code[i]) != toupper((unsigned char)want[i]))
			return 0;
	}
	return 1;
}

static int code_in(const char *code, const char * const *list, int n)
{
	int i;

	for (i = 0; i < n; i++) {
		if (code_is(code, list[i], strlen(list[i])))
			return 1;
	}
	return 0;
}

/* a reading is one of the codes; 5/6-tone paging: the codes are capcodes as
 * dialed, [p]xxxxx[e], the reading has no e for the first address (no X
 * tone sent): a capcode ending in 1 matches it without that 1 */
static int paging_code_in(selcall_t *selcall, const char *code, const char * const *list, int n)
{
	int i;

	if (!selcall->paging)
		return code_in(code, list, n);
	for (i = 0; i < n; i++) {
		size_t len = strlen(list[i]);

		if (code_is(code, list[i], len))
			return 1;
		if (len == (size_t)(6 + selcall->paging_preamble) && list[i][len - 1] == '1'
		 && code_is(code, list[i], len - 1))
			return 1;
	}
	return 0;
}

/* the carrier while the squelch is open (the noise squelch): while it is
 * there, the timer waits; it runs from the carrier's end (TR BOS C 5.4.1:
 * the speaker off 30 s + 5 s after the carrier ends) */
void selcall_rx_carrier(selcall_t *selcall, int carrier, double sinad_db)
{
	/* the input tells the carrier (an SDR): the audio is held back */
	selcall->rx_carrier_known = 1;
	if (!selcall->rx_callref) {
		selcall->rx_carrier = carrier;
		return;
	}
	if (carrier) {
		selcall->rx_open_left = (long)(selcall->squelch.open_time * TONE_RATE);
		if (!selcall->rx_carrier)
			LOGP_CHAN(DSELCALL, LOGL_INFO, "Carrier back (SINAD %.0f dB): open.\n", sinad_db);
	} else if (selcall->rx_carrier)
		LOGP_CHAN(DSELCALL, LOGL_INFO, "Carrier ended: the squelch closes in %.0f s.\n", selcall->squelch.open_time);
	selcall->rx_carrier = carrier;
}

/* received audio (8 kHz): toward the listener while open */
void selcall_rx_audio(selcall_t *selcall, const sample_t *samples, int count)
{
	int i;

	if (!selcall->rx_callref)
		return;
	for (i = 0; i < count; i++) {
		sample_t s = samples[i];

		/* no carrier (the noise squelch): silence, not the FM noise (it
		 * came 10..15 times the speech's power); the timer runs on. The
		 * squelch tells the carrier's end about 80 ms late: the audio is
		 * held back as long, and what was held when the end was found
		 * is silence too (it was the noise). Audio input tells no
		 * carrier: nothing held back. */
		if (selcall->rx_sql_init && selcall->rx_carrier_known) {
			int p = selcall->rx_hold_pos;
			sample_t out = selcall->rx_hold[p];
			int car = selcall->rx_hold_car[p];

			selcall->rx_hold[p] = s;
			selcall->rx_hold_car[p] = selcall->rx_carrier;
			selcall->rx_hold_pos = (p + 1) % SELCALL_RX_HOLDBACK;
			s = (car && selcall->rx_carrier) ? out : 0.0;
		}
		selcall->rx_audio[selcall->rx_audio_pos++] = s;
		if (selcall->rx_audio_pos == 160) {
			call_up_audio(selcall->rx_callref, selcall->rx_audio, 160);
			selcall->rx_audio_pos = 0;
		}
	}
	selcall->rx_open_left -= count;
	if (selcall->rx_open_left <= 0)
		squelch_close(selcall, "auto reset timer");
}

int selcall_create(const char *kanal, double frequency, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, int tx, int rx, double max_deviation, double signal_deviation, enum bos_plan plan, enum selcall_funktion funktion, double f1, double f2, uint32_t scan_from, uint32_t scan_to, int scan_single, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback, const struct tone_system *tx_sys, const struct tone_system *rx_sys, const struct tone_paging *paging, int paging_preamble, int paging_dual, const struct twotone_format *tt_fmt, const char *tt_plan, int tt_diagonal, int dtmf, int m257, const struct selcall_squelch *squelch, const char *ani)
{
	selcall_t *selcall;
	int rc;

	selcall = calloc(1, sizeof(*selcall));
	if (!selcall) {
		LOGP(DSELCALL, LOGL_ERROR, "No memory!\n");
		return -ENOMEM;
	}

	LOGP(DSELCALL, LOGL_DEBUG, "Creating '5-Ton-Folge' instance for 'Kanal' = %s (sample rate %d).\n", kanal, samplerate);

	/* init general part of transceiver */
	rc = sender_create(&selcall->sender, kanal, frequency, frequency, device, use_sdr, samplerate, rx_gain, tx_gain, 0, 0, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, PAGING_SIGNAL_NONE);
	if (rc < 0) {
		LOGP(DSELCALL, LOGL_ERROR, "Failed to init transceiver process!\n");
		goto error;
	}
	selcall->sender.state_names = selcall_state_name;

	selcall->tx = tx;
	selcall->rx = rx;
	selcall->tx_sys = tx_sys;
	selcall->rx_sys = rx_sys;
	selcall->paging = paging;
	selcall->paging_preamble = paging_preamble;
	selcall->paging_dual = paging_dual;
	selcall->tt_fmt = tt_fmt;
	selcall->tt_plan = tt_plan;
	selcall->tt_diagonal = tt_diagonal;
	selcall->dtmf = dtmf;
	selcall->ani = ani;
	selcall->m257 = m257;
	if (m257) {
		/* CCIR's tones (Table 1 is CCIR's 0-9 and repeat), read from 4
		 * figures on: the additional information */
		selcall->m257_sys = *tone_system_find("ccir1");
		selcall->m257_sys.name = "m257";
		selcall->m257_sys.digits = 4;
		selcall->tx_sys = selcall->rx_sys = &selcall->m257_sys;
	}
	if (squelch)
		selcall->squelch = *squelch;

	/* init audio processing */
	rc = dsp_init_sender(selcall, samplerate, max_deviation, signal_deviation);
	if (rc < 0) {
		LOGP(DSELCALL, LOGL_ERROR, "Failed to init audio processing!\n");
		goto error;
	}

	selcall->plan = plan;
	selcall->default_funktion = funktion;
	selcall->default_f1 = f1;
	selcall->default_f2 = f2;
	selcall->scan_from = scan_from;
	selcall->scan_to = scan_to;
	selcall->scan_single = scan_single;

	selcall_display_status();

	LOGP(DSELCALL, LOGL_NOTICE, "Created 'Kanal' %s\n", kanal);

	/* start scanning, if enabled, otherwise send loopback sequence, if enabled */
	selcall_scan_or_loopback(selcall);

	return 0;

error:
	selcall_destroy(&selcall->sender);

	return rc;
}

/* Destroy transceiver instance and unlink from list. */
void selcall_destroy(sender_t *sender)
{
	selcall_t *selcall = (selcall_t *) sender;

	LOGP(DSELCALL, LOGL_DEBUG, "Destroying '5-Ton-Folge' instance for 'Kanal' = %s.\n", sender->kanal);

	/* calls still held */
	selcall_rx_flush(selcall, 1);
	selcall_rx_dtmf_flush(selcall, 1);
	/* the call control is gone already (call_exit() deleted the endpoint
	 * with its calls): the open call is only forgotten, not released */
	if (selcall->rx_callref) {
		LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Squelch closed (call to '%s'): program ends.\n", selcall->rx_open_code);
		selcall->rx_callref = 0;
	}
	dsp_cleanup_sender(selcall);
	sender_destroy(&selcall->sender);
	free(selcall);
}

/* call sign was transmitted */
void selcall_tx_done(selcall_t *selcall)
{
	LOGP_CHAN(DSELCALL, LOGL_INFO, "Done sending 5-Ton-Ruf.\n");

	/* start scanning, if enabled, otherwise send loopback sequence, if enabled */
	if (selcall_scan_or_loopback(selcall)) {
		return;
	}

	/* go talker state */
	if (selcall->callref && selcall->tx_funktion == SELCALL_FUNKTION_RUF) {
		LOGP_CHAN(DSELCALL, LOGL_INFO, "Caller may talk now.\n");
		selcall_new_state(selcall, SELCALL_STATE_DURCHSAGE);
		return;
	}

	/* go idle */
	selcall_new_state(selcall, SELCALL_STATE_IDLE);
	if (selcall->callref) {
		LOGP_CHAN(DSELCALL, LOGL_INFO, "Releasing call toward network.\n");
		call_up_release(selcall->callref, CAUSE_NORMAL);
	}
}

/* a call read by one tone set; held, so the readings of the other sets of
 * the same call join it */
/* a maritime reading (M.257-3): the ship's code (5 figures), its
 * repetition (900 ms after it), additional information (4 figures, 350 ms
 * after the code: the coast station, or 00 and the VHF channel for the
 * reply) */
static void m257_reading(selcall_t *selcall, const char *code, double freq_err)
{
	/* the code twice: from the end of one reading to the end of the next
	 * 900 +-100 ms and 5 x (100 +-10) ms, up to 1.55 s; the information
	 * 350 +-30 ms after the code (and the code's repetition 350 ms after
	 * it). 2 s: the same ship is called again only after 5 s (1.1.11). */
	int after_code = selcall->m257_code[0] && selcall->rx_time - selcall->m257_code_time < (long)(2.0 * TONE_RATE);

	if (strlen(code) == 5) {
		if (after_code && !strcmp(code, selcall->m257_code))
			LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Maritime call '%s': repetition.\n", code);
		else {
			LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Maritime call '%s' (frequency error %.1f %%).\n", code, freq_err * 100.0);
			if (selcall->squelch.num_address) {
				if (code_in(code, selcall->squelch.close, selcall->squelch.num_close))
					squelch_close(selcall, "close call");
				else if (code_in(code, selcall->squelch.address, selcall->squelch.num_address))
					squelch_open(selcall, code);
			}
		}
		strcpy(selcall->m257_code, code);
		selcall->m257_code_time = selcall->rx_time;
		return;
	}
	if (strlen(code) == 4 && after_code) {
		if (code[0] == '0' && code[1] == '0')
			LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Maritime call '%s': reply on VHF channel %s.\n", selcall->m257_code, code + 2);
		else
			LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Maritime call '%s': coast station '%s'.\n", selcall->m257_code, code);
		selcall->m257_code_time = selcall->rx_time;
		return;
	}
	LOGP_CHAN(DSELCALL, LOGL_INFO, "Maritime: '%s' is no code (5 figures) nor additional information after one.\n", code);
}

/* the all ships call (M.257-3 sec. 3) */
void selcall_rx_all_ships(void *priv, double seconds, int end)
{
	selcall_t *selcall = priv;

	if (end)
		LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Maritime all ships call: ended after %.1f s.\n", seconds);
	else
		LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Maritime all ships call.\n");
}

void selcall_rx_reading(void *priv, const struct tone_system *sys, const char *code, double freq_err)
{
	selcall_t *selcall = priv;
	struct selcall_rx_reading *r;

	if (selcall->m257) {
		m257_reading(selcall, code, freq_err);
		return;
	}

	/* without -Y (every set at once): an alert warble of two tones, one
	 * of them a set's repeat tone, reads as one symbol again and again
	 * (US fire tapes: 'FFFFFFFFF', '2222222', 'DDDDD'): no reading of no
	 * digit at all, nor of one symbol over more than the set's call */
	if (!selcall->rx_sys) {
		size_t len = strlen(code);

		if (strspn(code, "ABCDEF") == len)
			return;
		if ((int)len > sys->digits && strspn(code, (char []){ code[0], '\0' }) == len)
			return;
	}
	/* dual addressing: an even address and the X tone is the odd number */
	if (selcall->paging_dual && sys == selcall->rx_sys && strlen(code) < TONE_MAX_DIGITS) {
		static char number[TONE_MAX_DIGITS + 1];

		tone_paging_dual_decode(code, selcall->paging_preamble, number);
		code = number;
	}
	if (selcall->rx_num_reading == SELCALL_RX_MAX)
		selcall_rx_flush(selcall, 1);
	r = &selcall->rx_reading[selcall->rx_num_reading++];
	r->sys = sys;
	snprintf(r->code, sizeof(r->code), "%s", code);
	r->freq_err = freq_err;
	r->time = selcall->rx_time;

	/* a ZVEI-1 call of 5 digits may be a BOS call: listen for its siren
	 * tone or channel-busy tone */
	if (!strcmp(sys->name, "zvei1") && strlen(code) == 5 && strspn(code, "0123456789") == 5)
		bos_rx_call(&selcall->rx_bos, code);

	/* the called radio: only the reading of its own set (-Y), or of ZVEI-1
	 * (BOS) without one: in another set the same tones are another code */
	if (selcall->squelch.num_address && sys == (selcall->rx_sys ? selcall->rx_sys : tone_system_find("zvei1"))) {
		if (paging_code_in(selcall, code, selcall->squelch.close, selcall->squelch.num_close))
			squelch_close(selcall, "close call");
		else if (paging_code_in(selcall, code, selcall->squelch.address, selcall->squelch.num_address))
			squelch_open(selcall, code);
	}
}

/* a page's tones are a code's of the format and plan (Quick Call I: each
 * pair's two tones in any order); a group call (one long tone or pair)
 * only in the format's group call length: other pagers' tone B (pair) is
 * the group's tone too (TLE-79 p.9), 3 s of it alone (its A cut off) is
 * no group call */
static int twotone_is(selcall_t *selcall, const char *code, int pairs, const double *tone, int num, const double *len)
{
	double t[4];
	int n = twotone_tones(selcall->tt_fmt, selcall->tt_plan, code, selcall->tt_diagonal, t), i;

	if (n != num || (pairs != selcall->tt_fmt->pairs && num > 1))
		return 0;
	if ((n == 1 || (pairs && n == 2)) && !twotone_group_fits(selcall->tt_fmt, len[0]))
		return 0;
	if (pairs) {
		for (i = 0; i < n; i += 2) {
			if (!(twotone_match(tone[i], t[i]) && twotone_match(tone[i + 1], t[i + 1]))
			 && !(twotone_match(tone[i], t[i + 1]) && twotone_match(tone[i + 1], t[i])))
				return 0;
		}
		return 1;
	}
	for (i = 0; i < n; i++) {
		if (!twotone_match(tone[i], t[i]))
			return 0;
	}
	return 1;
}

/* a two-tone page (or long tone, tone burst) was received */
void selcall_rx_twotone(void *priv, const char *text, int pairs, const double *tone, int num, const double *len)
{
	selcall_t *selcall = priv;
	int i;

	selcall_rx_flush(selcall, 1);
	LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Received %s.\n", text);

	/* the called radio (pager): its own number in the plan of -Y's format */
	if (!selcall->squelch.num_address || !selcall->tt_fmt)
		return;
	for (i = 0; i < selcall->squelch.num_close; i++) {
		if (twotone_is(selcall, selcall->squelch.close[i], pairs, tone, num, len)) {
			squelch_close(selcall, "close call");
			return;
		}
	}
	for (i = 0; i < selcall->squelch.num_address; i++) {
		if (twotone_is(selcall, selcall->squelch.address[i], pairs, tone, num, len)) {
			squelch_open(selcall, selcall->squelch.address[i]);
			return;
		}
	}
}

/* a DTMF digit received: digits make one call until 2.5 s pass without one
 * (Motorola MaxTrac decoder "Reset Duration", default 2.5 s) */
#define SELCALL_DTMF_RESET	2.5
/* beside the other sets (no -Y): speech makes single digits (talk-off),
 * seconds apart, in real recordings; an ID sent at key-up (PTT-ID) is a
 * burst, a digit every ~125 ms. There a call is 3 or more digits each
 * within 0.5 s of the one before (program's choice from those
 * recordings). */
#define SELCALL_DTMF_GAP_ANY	0.5
#define SELCALL_DTMF_MIN_ANY	3

double selcall_dtmf_min_ms = 0.0;

static double dtmf_reset(selcall_t *selcall)
{
	return selcall->dtmf ? SELCALL_DTMF_RESET : SELCALL_DTMF_GAP_ANY;
}

void selcall_rx_dtmf(void *priv, char digit)
{
	selcall_t *selcall = priv;

	if (selcall->rx_dtmf_num && selcall->rx_time - selcall->rx_dtmf_last >= (long)(dtmf_reset(selcall) * TONE_RATE))
		selcall_rx_dtmf_flush(selcall, 1);
	if (selcall->rx_dtmf_num == SELCALL_DTMF_RX_MAX)
		selcall_rx_dtmf_flush(selcall, 1);
	selcall->rx_dtmf_digits[selcall->rx_dtmf_num++] = digit;
	selcall->rx_dtmf_digits[selcall->rx_dtmf_num] = '\0';
	selcall->rx_dtmf_last = selcall->rx_time;

	/* the called radio: its ID (or a close code) complete, and no longer
	 * one begins with it: act now, not after the reset time (the speech
	 * follows) */
	if (selcall->dtmf && selcall->squelch.num_address) {
		const char *d = selcall->rx_dtmf_digits;
		int i, hit = 0, longer = 0;

		for (i = 0; i < selcall->squelch.num_address + selcall->squelch.num_close; i++) {
			const char *c = (i < selcall->squelch.num_address) ? selcall->squelch.address[i] : selcall->squelch.close[i - selcall->squelch.num_address];

			if (!strcasecmp(c, d))
				hit = 1;
			else if (strlen(c) > strlen(d) && !strncasecmp(c, d, strlen(d)))
				longer = 1;
		}
		if (hit && !longer)
			selcall_rx_dtmf_flush(selcall, 1);
	}
}

void selcall_rx_dtmf_flush(selcall_t *selcall, int all)
{
	int i;

	if (!selcall->rx_dtmf_num)
		return;
	if (!all && selcall->rx_time - selcall->rx_dtmf_last < (long)(dtmf_reset(selcall) * TONE_RATE))
		return;
	/* beside the other sets also: no digit held (a held key: real tape,
	 * keys of 0.4..1.8 s with dropouts read as '555') */
	if (selcall->dtmf || (selcall->rx_dtmf_num >= SELCALL_DTMF_MIN_ANY && !selcall->rx_dtmf_long)) {
		LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Received DTMF '%s'.\n", selcall->rx_dtmf_digits);
		/* the called radio: its own ID */
		if (selcall->dtmf && selcall->squelch.num_address) {
			for (i = 0; i < selcall->squelch.num_close; i++) {
				if (!strcasecmp(selcall->rx_dtmf_digits, selcall->squelch.close[i]))
					squelch_close(selcall, "close call");
			}
			for (i = 0; i < selcall->squelch.num_address; i++) {
				if (!strcasecmp(selcall->rx_dtmf_digits, selcall->squelch.address[i])) {
					squelch_open(selcall, selcall->squelch.address[i]);
					break;
				}
			}
		}
	}
	selcall->rx_dtmf_num = 0;
	selcall->rx_dtmf_long = 0;
}

/* what followed a BOS call */
void selcall_rx_bos(void *priv, const char *call, const char *what, double f1, double f2)
{
	selcall_t *selcall = priv;

	selcall_rx_flush(selcall, 1);
	if (f2 > 0.0)
		LOGP_CHAN(DSELCALL, LOGL_NOTICE, "BOS call '%s': siren tone %.0f+%.0f Hz, %s.\n", call, f1, f2, what);
	else
		LOGP_CHAN(DSELCALL, LOGL_NOTICE, "BOS call '%s': %s.\n", call, what);
}

/* the special tones (not digits) in a reading */
static int specials(const char *code)
{
	int n = 0;

	for (; *code; code++)
		n += (*code < '0' || *code > '9');
	return n;
}

/* report the held readings (all, or those whose call is over): one line per
 * call; readings with fewer special tones first (a call is mostly digits),
 * then by the order of the sets (the more common first); the same code read
 * by several sets is one reading with each set named */
void selcall_rx_flush(selcall_t *selcall, int all)
{
	struct selcall_rx_reading *r = selcall->rx_reading;
	int n = selcall->rx_num_reading, used[SELCALL_RX_MAX] = { 0 };
	char line[1024];
	int i, j, len, first;

	if (!n)
		return;
	/* the call is over when its first reading is held long enough */
	if (!all && selcall->rx_time - r[0].time < (long)(SELCALL_RX_HOLD * TONE_RATE))
		return;

	len = 0;
	first = 1;
	while (1) {
		int best = -1;

		for (i = 0; i < n; i++) {
			if (used[i])
				continue;
			if (best < 0 || specials(r[i].code) < specials(r[best].code)
			 || (specials(r[i].code) == specials(r[best].code) && r[i].sys < r[best].sys))
				best = i;
		}
		if (best < 0)
			break;
		len += snprintf(line + len, sizeof(line) - len, "%s'%s' (%s", first ? "" : "; or ", r[best].code, r[best].sys->name);
		used[best] = 1;
		for (j = 0; j < n; j++) {
			if (!used[j] && !strcmp(r[j].code, r[best].code)) {
				len += snprintf(line + len, sizeof(line) - len, ", %s", r[j].sys->name);
				used[j] = 1;
			}
		}
		len += snprintf(line + len, sizeof(line) - len, ", frequency error %.1f %%)", r[best].freq_err * 100.0);
		if (len >= (int)sizeof(line) - 1)
			break;
		first = 0;
	}
	LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Received call %s.\n", line);
	selcall->rx_num_reading = 0;
}

/* Call control starts call towards transmitter. */
int call_down_setup(int callref, const char __attribute__((unused)) *caller_id, enum number_type __attribute__((unused)) caller_type, const char *dialing)
{
	char channel = '\0';
	sender_t *sender;
	selcall_t *selcall;
	char rufzeichen[6];
	enum selcall_funktion funktion;
	double f1, f2;

	/* find transmitter */
	for (sender = sender_head; sender; sender = sender->next) {
		/* skip channels that are different than requested */
		if (channel && sender->kanal[0] != channel)
			continue;
		selcall = (selcall_t *) sender;
		if (selcall->state != SELCALL_STATE_IDLE)
			continue;
		/* check if base station cannot transmit */
		if (!selcall->tx)
			continue;
		break;
	}
	if (!sender) {
		if (channel)
			LOGP(DSELCALL, LOGL_NOTICE, "Cannot page, because given station not available, rejecting!\n");
		else
			LOGP(DSELCALL, LOGL_NOTICE, "Cannot page, no trasmitting station idle, rejecting!\n");
		return -CAUSE_NOCHANNEL;
	}

	/* DTMF: the dialed digits */
	if (selcall->dtmf) {
		LOGP_CHAN(DSELCALL, LOGL_INFO, "Sending DTMF '%s'.\n", dialing);
		if (dsp_setup_dtmf(selcall, dialing) < 0)
			return -CAUSE_INVALNUMBER;
		selcall_new_state(selcall, SELCALL_STATE_RUF);
		selcall->callref = callref;
		call_up_answer(selcall->callref, "");
		return 0;
	}

	/* two-tone paging: the pager's number in the code plan */
	if (selcall->tt_fmt) {
		LOGP_CHAN(DSELCALL, LOGL_INFO, "Sending page '%s' (%s, %s).\n", dialing, selcall->tt_fmt->name, selcall->tt_plan);
		if (dsp_setup_twotone(selcall, dialing) < 0)
			return -CAUSE_INVALNUMBER;
		selcall_new_state(selcall, SELCALL_STATE_RUF);
		selcall->callref = callref;
		call_up_answer(selcall->callref, "");
		return 0;
	}

	/* a tone set: the dialed code is sent as it is */
	if (selcall->tx_sys) {
		char page[TONE_MAX_DIGITS + 2];

		LOGP_CHAN(DSELCALL, LOGL_INFO, "Sending call '%s' (%s).\n", dialing, selcall->tx_sys->name);
		/* dual addressing: an odd number is the even address and X */
		if (selcall->paging_dual) {
			if (tone_paging_dual_encode(dialing, selcall->paging_preamble, page) < 0)
				return -CAUSE_INVALNUMBER;
			LOGP_CHAN(DSELCALL, LOGL_INFO, "Dual addressing: '%s' is %s.\n", dialing, strlen(page) > strlen(dialing) ? "the even address below and the X tone" : "sent as it is");
			dialing = page;
		}
		if (dsp_setup_tones(selcall, dialing) < 0)
			return -CAUSE_INVALNUMBER;
		selcall_new_state(selcall, SELCALL_STATE_RUF);
		selcall->callref = callref;
		/* must answer to hear paging tones. */
		call_up_answer(selcall->callref, "");
		return 0;
	}

	strncpy(rufzeichen, dialing, 5);
	rufzeichen[5] = '\0';
	f1 = selcall->default_f1;
	f2 = selcall->default_f2;
	switch (dialing[5]) {
	case '0':
		funktion = SELCALL_FUNKTION_RUF;
		break;
	case '\0':
		funktion = selcall->default_funktion;
		break;
	default:
		/* a siren tone of the plan */
		funktion = SELCALL_FUNKTION_SIRENE;
		if (bos_pair_digit(selcall->plan, dialing[5] - '0', &f1, &f2) < 0) {
			LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Digit #6 '%c' is no siren tone of the %s plan.\n", dialing[5], (selcall->plan == BOS_PLAN_AT) ? "Austrian" : "German");
			return -CAUSE_INVALNUMBER;
		}
	}

	if (funktion == SELCALL_FUNKTION_SIRENE)
		LOGP_CHAN(DSELCALL, LOGL_INFO, "Sending 5-Ton-Ruf with call sign '%s' and siren tone %.0f+%.0f Hz (%s).\n", rufzeichen, f1, f2, bos_pair_name(f1, f2));
	else
		LOGP_CHAN(DSELCALL, LOGL_INFO, "Sending 5-Ton-Ruf with call sign '%s' (Ruf, speech follows).\n", rufzeichen);

	dsp_setup(selcall, rufzeichen, funktion, f1, f2);

	selcall_new_state(selcall, SELCALL_STATE_RUF);
	selcall->callref = callref;
	/* must answer to hear paging tones. */
	call_up_answer(selcall->callref, "");

	return 0;
}

void call_down_answer(int __attribute__((unused)) callref, struct timeval __attribute__((unused)) *tv_meter)
{
}

void call_down_proceeding(int __attribute__((unused)) callref)
{
}


static void _release(int __attribute__((unused)) callref, int __attribute__((unused)) cause)
{
	sender_t *sender;
	selcall_t *selcall;

	LOGP(DSELCALL, LOGL_INFO, "Call has been disconnected by network.\n");

	/* the listener of an open squelch hung up */
	for (sender = sender_head; sender; sender = sender->next) {
		selcall = (selcall_t *) sender;
		if (selcall->rx_callref && selcall->rx_callref == callref) {
			LOGP_CHAN(DSELCALL, LOGL_NOTICE, "Squelch closed (call to '%s'): the listener hung up.\n", selcall->rx_open_code);
			selcall->rx_callref = 0;
			return;
		}
	}

	for (sender = sender_head; sender; sender = sender->next) {
		selcall = (selcall_t *) sender;
		if (selcall->callref == callref)
			break;
	}
	if (!sender) {
		LOGP(DBNETZ, LOGL_NOTICE, "Outgoing release, but no callref!\n");
		/* don't send release, because caller already released */
		return;
        }

	/* remove call. go idle, if talking: after the trailing ANI, if set */
        selcall->callref = 0;
	if (selcall->state == SELCALL_STATE_DURCHSAGE) {
		if (selcall->ani && dsp_setup_ani(selcall) >= 0) {
			LOGP_CHAN(DSELCALL, LOGL_INFO, "Sending the ANI '%s' at the end of the transmission.\n", selcall->ani);
			selcall_new_state(selcall, SELCALL_STATE_RUF);
		} else
			selcall_new_state(selcall, SELCALL_STATE_IDLE);
	}
}

void call_down_disconnect(int callref, int cause)
{
	_release(callref, cause);

	call_up_release(callref, cause);
}

/* Call control releases call toward mobile station. */
void call_down_release(int callref, int cause)
{
	_release(callref, cause);
}

void dump_info(void) {}

void dump_scheduler_hotkey(void) {}
