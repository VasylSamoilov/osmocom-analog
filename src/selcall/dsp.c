/* selective call signal processing
 *
 * (C) 2019 by Andreas Eversberg <jolly@eversberg.eu>
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com> (tone sets, BOS per TR BOS, receiver)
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
#include "selcall.h"
#include "dsp.h"

#define MAX_DISPLAY		1.4	/* something above speech level, no emphasis */
#define MAX_MODULATION		3000.0	/* maximum bandwidth of audio signal */

/* TX level of a tone: digits, the channel-busy tone and each tone of a
 * siren tone the same (TR BOS A 6.1: levels within 2 dB) */
#define TONE_LEVEL		0.5

/* TX timing of a BOS call, TR BOS 03/2000 A 4, A 7, A 8, Anlage 1 */
#define TX_LEN_PREAMBLE		0.600	/* after keying (A 4.3: 600 +-60 ms) */
#define TX_LEN_PAUSE		0.600	/* between the call and its repetition, and after it (A 4.4, A 8) */
#define TX_LEN_POSTAMBLE	0.070	/* after the siren tone or the channel-busy tone (A 4.4) */
#define TX_LEN_DIGIT		0.070	/* A 4.1: 70 +-2 ms */
#define TX_NUM_KANAL		5	/* channel-busy tone: 5 s +-250 ms intermittent, "z. B. 0,8 s Ton */
#define TX_LEN_KANAL		0.800	/* und 0,3 s Pause" (A 8): 5 x 0.8 s with 4 pauses, 5.2 s */
#define TX_LEN_KANAL_PAUSE	0.300
#define TX_LEN_SIGNAL		5.0	/* siren tone (A 7: 5 s +-250 ms) */
#define FW_FREQ			2600.0	/* repeat tone fw, also the channel-busy tone */

static void rx_dtmfrx_digit(void *priv, char digit)
{
	selcall_rx_dtmf(priv, digit, NULL);
}

/* Init transceiver instance. */
int dsp_init_sender(selcall_t *selcall, int samplerate, double max_deviation, double signal_deviation)
{
	int i;
	int rc = 0;

	LOGP_CHAN(DDSP, LOGL_DEBUG, "Init DSP for transceiver.\n");

	/* set modulation parameters */
	sender_set_fm(&selcall->sender, max_deviation, MAX_MODULATION, signal_deviation, MAX_DISPLAY);

	selcall->sample_duration = 1.0 / (double)samplerate;
	/* a sample of 1.0 is the signal deviation (a tone at TONE_LEVEL 0.5
	 * measured 1200 Hz in the IQ at 2400 Hz) */
	selcall->tx_sub_amp = TWOTONE_SUB_DEVIATION / signal_deviation;

	/* the tone sets' detectors: the one set given, else every set */
	/* DTMF: without -Y with the tone sets, with -Y dtmf alone; the level
	 * window and frequency margin as jolly's (-30..+6 dB, 3 %: inside
	 * ITU-T Q.24's operate 1.5..1.8 % and non-operate 3..3.5 %) */
	if (selcall->rx && selcall->dtmf && selcall_dtmf_min_ms > 0.0) {
		/* --dtmf-min (with -Y dtmf): fast encoders' 20..30 ms digits, the
		 * short digits' detector (dtmfrx.c); the same level window,
		 * margin and twist */
		selcall->rx_dtmfrx = calloc(1, sizeof(*selcall->rx_dtmfrx));
		if (!selcall->rx_dtmfrx) {
			LOGP(DDSP, LOGL_ERROR, "No memory!\n");
			rc = ENOMEM;
			goto error;
		}
		dtmfrx_init(selcall->rx_dtmfrx, selcall_dtmf_min_ms, 10.0, -30.0, 6.0, DTMF_FREQ_MARGIN_PERCENT_DEFAULT, rx_dtmfrx_digit, selcall);
	} else
	if (selcall->rx && (selcall->dtmf || (!selcall->rx_sys && !selcall->tt_fmt))) {
		if (dtmf_decode_init(&selcall->rx_dtmf, selcall, selcall_rx_dtmf, TONE_RATE, pow(10.0, 6.0 / 20.0), pow(10.0, -30.0 / 20.0), DTMF_FREQ_MARGIN_PERCENT_DEFAULT) < 0) {
			LOGP(DDSP, LOGL_ERROR, "No memory!\n");
			rc = ENOMEM;
			goto error;
		}
		selcall->rx_dtmf_init = 1;
		/* twist up to 10 dB either way (ITU-T Q.24 Annex A Table A-1: the
		 * widest administration's figure, Australian 10 dB; libdtmf's 8):
		 * radio paths tilt the tones (real encoder clips: the high tone
		 * 7.7..9.2 dB under the low one) */
		selcall->rx_dtmf.forward_twist = pow(10.0, 10.0 / 20.0);
		selcall->rx_dtmf.reverse_twist = pow(10.0, 10.0 / 20.0);
	}
	/* two-tone paging: without -Y with the tone sets, with a two-tone
	 * format alone */
	if (selcall->rx && (selcall->tt_fmt || (!selcall->rx_sys && !selcall->dtmf))) {
		selcall->tt_rx = calloc(1, sizeof(*selcall->tt_rx));
		if (!selcall->tt_rx) {
			LOGP(DDSP, LOGL_ERROR, "No memory!\n");
			rc = ENOMEM;
			goto error;
		}
		twotone_rx_init(selcall->tt_rx, !selcall->tt_fmt, selcall_rx_twotone, selcall);
		/* subaudible: its band only (with -Y only: beside the other sets
		 * every CTCSS tone would be a long tone) */
		if (selcall->tt_fmt && twotone_format_subaudible(selcall->tt_fmt))
			twotone_rx_set_subaudible(selcall->tt_rx);
	}
	if (selcall->rx && !selcall->tt_fmt && !selcall->dtmf) {
		int n = selcall->rx_sys ? 1 : tone_num_systems;

		selcall->rx_det = calloc(n, sizeof(*selcall->rx_det));
		if (!selcall->rx_det) {
			LOGP(DDSP, LOGL_ERROR, "No memory!\n");
			rc = ENOMEM;
			goto error;
		}
		for (i = 0; i < n; i++) {
			const struct tone_system *sys = selcall->rx_sys ? selcall->rx_sys : &tone_systems[i];

			/* beside the other sets no set of tones under 30 ms (CCIR at
			 * 20 ms): flutter and warbles on real recordings read as
			 * calls of 20 ms digits; with -Y only */
			if (!selcall->rx_sys && sys->tone_ms < 30.0)
				continue;

			if (tone_system_check(sys)) {
				LOGP(DDSP, LOGL_ERROR, "Tone set '%s': two tones fall into the same RX window, please fix!\n", sys->name);
				rc = EINVAL;
				goto error;
			}
			if (tone_detector_init(&selcall->rx_det[selcall->rx_num_det], sys, selcall_rx_reading, selcall)) {
				LOGP(DDSP, LOGL_ERROR, "No memory!\n");
				rc = ENOMEM;
				goto error;
			}
			selcall->rx_num_det++;
			if (selcall->paging && tone_detector_set_paging(&selcall->rx_det[selcall->rx_num_det - 1], selcall->paging) < 0) {
				LOGP(DDSP, LOGL_ERROR, "Paging '%s': its X tone is no tone of set '%s', please fix!\n", selcall->paging->name, sys->name);
				rc = EINVAL;
				goto error;
			}
		}
		/* what follows a ZVEI-1 call (BOS) */
		bos_rx_init(&selcall->rx_bos, selcall_rx_bos, selcall);
		/* maritime: the all ships call */
		if (selcall->m257)
			m257_all_ships_init(&selcall->rx_as, selcall_rx_all_ships, selcall);
	}

	/* the called radio: while the carrier is there its squelch stays
	 * open, the timer runs from the carrier's end (TR BOS C 5.4.1); the
	 * noise squelch (TIA-603-E) between the audio edge and the flat part
	 * of the channel filter (Carson) */
	if (selcall->rx && selcall->squelch.num_address) {
		fmsql_cfg_t c;

		if (fmsql_init(&selcall->rx_sql, samplerate, MAX_MODULATION, 0.9 * (max_deviation + MAX_MODULATION), 0.0) == 0) {
			fmsql_cfg_defaults(&c);
			c.mode = FMSQL_NOISE;
			fmsql_apply(&selcall->rx_sql, &c);
			selcall->rx_sql_init = 1;
		} else
			LOGP_CHAN(DDSP, LOGL_NOTICE, "No noise squelch at this sample rate: the squelch closes by the timer only.\n");
	}

	return 0;

error:
	dsp_cleanup_sender(selcall);

	return -rc;
}

/* Cleanup transceiver instance. */
void dsp_cleanup_sender(selcall_t *selcall)
{
	LOGP_CHAN(DDSP, LOGL_DEBUG, "Cleanup DSP for transceiver.\n");

	if (selcall->rx_sql_init) {
		fmsql_exit(&selcall->rx_sql);
		selcall->rx_sql_init = 0;
	}
	if (selcall->rx_det) {
		int i;

		for (i = 0; i < selcall->rx_num_det; i++)
			tone_detector_exit(&selcall->rx_det[i]);
		free(selcall->rx_det);
		selcall->rx_det = NULL;
	}
	free(selcall->tt_rx);
	selcall->tt_rx = NULL;
	if (selcall->rx_dtmf_init) {
		dtmf_decode_exit(&selcall->rx_dtmf);
		selcall->rx_dtmf_init = 0;
	}
	free(selcall->rx_dtmfrx);
	selcall->rx_dtmfrx = NULL;
}

/* Process received audio stream from radio unit. */
void sender_receive(sender_t *sender, sample_t *samples, int length, double rf_level_db)
{
	selcall_t *selcall = (selcall_t *) sender;

	if (selcall->rx) {
		sample_t down[length];
		int count, i;

		/* the called radio: is the carrier there? Only with a signal
		 * level (the SDR; no input at all is -inf: no carrier); audio input
		 * has none (NAN). It runs whenever addresses are given, so it is
		 * settled when a call comes. */
		if (selcall->rx_sql_init && !isnan(rf_level_db)) {
			float iq[2 * length];
			float a = (isfinite(rf_level_db) && rf_level_db > -200.0) ? pow(10.0, rf_level_db / 20.0) : 0.0;
			fmsql_status_t st;

			for (i = 0; i < length; i++) {
				iq[2 * i] = a;
				iq[2 * i + 1] = 0.0;
			}
			fmsql_process(&selcall->rx_sql, samples, iq, length);
			fmsql_get_status(&selcall->rx_sql, &st);
			selcall_rx_carrier(selcall, st.open, st.sinad_db);
		}

		/* downsample */
		memcpy(down, samples, sizeof(down)); // copy, so audio will not be corrupted at loopback
		count = samplerate_downsample(&selcall->sender.srstate, down, length);

		if (selcall->rx_dtmf_init) {
			sample_t d[count];

			memcpy(d, down, sizeof(d));
			dtmf_decode(&selcall->rx_dtmf, d, count);
			if (!selcall->rx_num_det && !selcall->tt_rx)
				selcall->rx_time += count;
			/* a digit still held 0.25 s after it was read (a held key,
			 * not an ID: those are 40..150 ms) */
			if (selcall->rx_dtmf.detected && selcall->rx_dtmf_num && selcall->rx_time - selcall->rx_dtmf_last > (long)(0.25 * TONE_RATE))
				selcall->rx_dtmf_long = 1;
			selcall_rx_dtmf_flush(selcall, 0);
		}
		if (selcall->rx_dtmfrx) {
			float d[count];

			for (i = 0; i < count; i++)
				d[i] = down[i];
			dtmfrx_process(selcall->rx_dtmfrx, d, count);
			if (!selcall->rx_num_det && !selcall->tt_rx)
				selcall->rx_time += count;
			selcall_rx_dtmf_flush(selcall, 0);
		}
		if (selcall->rx_num_det || selcall->tt_rx) {
			float spl[count];

			for (i = 0; i < count; i++)
				spl[i] = down[i];
			for (i = 0; i < selcall->rx_num_det; i++)
				tone_detector_process(&selcall->rx_det[i], spl, count);
			if (selcall->rx_num_det)
				bos_rx_process(&selcall->rx_bos, spl, count);
			if (selcall->m257)
				m257_all_ships_process(&selcall->rx_as, spl, count);
			if (selcall->tt_rx)
				twotone_rx_process(selcall->tt_rx, spl, count);
			selcall->rx_time += count;
			selcall_rx_flush(selcall, 0);
		}
		/* the called radio's open squelch: the audio to the listener */
		selcall_rx_audio(selcall, down, count);
	}
}

static void add_tone(tone_seq_t *seq, int *index, selcall_t *selcall, double f1, double f2, double duration)
{
	seq[*index].phasestep1 = 2.0 * M_PI * f1 * selcall->sample_duration;
	seq[*index].phasestep2 = 2.0 * M_PI * f2 * selcall->sample_duration;
	seq[*index].duration = duration;
	seq[*index].amp = TONE_LEVEL;
	seq[*index].ramp = 0.0;
	(*index)++;
}

/* a pulse of a tone that rises and decays (a raised cosine of ramp
 * seconds at each end): length between its half amplitude points, which
 * are ramp / 2 inside the segment */
static void add_pulse(tone_seq_t *seq, int *index, selcall_t *selcall, double f, double length, double ramp)
{
	add_tone(seq, index, selcall, f, 0.0, length + ramp);
	seq[*index - 1].ramp = ramp;
}

/* set sequence to send: a BOS call (TR BOS 03/2000): 600 ms after keying,
 * the 5 digits, 600 ms, the 5 digits again, 600 ms, then the channel-busy
 * tone (speech follows) or the siren tone, and 70 ms; or, as a scan's test
 * tool, 600 ms and the 5 digits once (no standard) */
int dsp_setup(selcall_t *selcall, const char *rufzeichen, enum selcall_funktion funktion, double f1, double f2)
{
	const struct tone_system *zvei1 = tone_system_find("zvei1");
	tone_seq_t *seq = selcall->tx_seq;
	int symbols[5];
	int index = 0, i, n, r;

	selcall->tx_seq_length = 0;

	if (strlen(rufzeichen) != 5) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "Given call sign has invalid length.\n");
		return -EINVAL;
	}
	n = tone_encode(zvei1, rufzeichen, symbols, 5);
	if (n != 5) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "Given call sign has an invalid digit.\n");
		return -EINVAL;
	}

	LOGP_CHAN(DDSP, LOGL_DEBUG, "Generating sequence for call sign '%s' and function code '%d'.\n", rufzeichen, funktion);

	add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_PREAMBLE);
	for (r = 0; r < ((funktion == SELCALL_FUNKTION_NONE) ? 1 : 2); r++) {
		if (r)
			add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_PAUSE);
		for (i = 0; i < 5; i++) {
			LOGP_CHAN(DDSP, LOGL_DEBUG, " -> Adding digit '%c' as tone with %.0f Hz.\n", rufzeichen[i], zvei1->freq[symbols[i]]);
			add_tone(seq, &index, selcall, zvei1->freq[symbols[i]], 0.0, TX_LEN_DIGIT);
		}
	}

	if (funktion == SELCALL_FUNKTION_RUF) {
		add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_PAUSE);
		LOGP_CHAN(DDSP, LOGL_DEBUG, " -> Adding channel-busy tone of %.0f Hz.\n", FW_FREQ);
		for (i = 0; i < TX_NUM_KANAL; i++) {
			if (i)
				add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_KANAL_PAUSE);
			add_tone(seq, &index, selcall, FW_FREQ, 0.0, TX_LEN_KANAL);
		}
		add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);
	} else if (funktion == SELCALL_FUNKTION_SIRENE) {
		add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_PAUSE);
		LOGP_CHAN(DDSP, LOGL_DEBUG, " -> Adding siren tone of %.0f Hz and %.0f Hz.\n", f1, f2);
		add_tone(seq, &index, selcall, f1, f2, TX_LEN_SIGNAL);
		add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);
	}

	/* check array overflow, if it did not already crashed before */
	if (index > (int)(sizeof(selcall->tx_seq) / sizeof(selcall->tx_seq[0]))) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "Array size of tx_seq too small, please fix!\n");
		abort();
	}

	selcall->tx_funktion = funktion;
	selcall->tx_seq_length = index;
	selcall->tx_seq_index = 0;
	selcall->tx_count = 0.0;

	return index;
}

/* the sequence of a tone set's call: lead-in (carrier only), the tones,
 * postamble */
#define TX_LEN_LEAD_IN		0.300	/* program's choice (receivers' squelch): no source gives one for all sets */

int dsp_setup_tones(selcall_t *selcall, const char *code)
{
	const struct tone_system *sys = selcall->tx_sys;
	tone_seq_t *seq = selcall->tx_seq;
	int symbols[TONE_MAX_DIGITS];
	int n, i, index = 0;

	selcall->tx_seq_length = 0;

	/* maritime (M.257-3): '*' the all ships call; 5 figures the ship's
	 * code, twice, 900 ms apart (1.1.10, Fig. 1); 9 figures the code and 4
	 * figures of additional information: code, 350 ms, information,
	 * 350 ms, code, 350 ms, information (2.4, Fig. 2) */
	if (selcall->m257) {
		int len = strlen(code), sym2[4], m, r;

		selcall->tx_funktion = SELCALL_FUNKTION_RUF;
		add_tone(seq, &index, selcall, 0.0, 0.0, M257_LEAD);
		if (!strcmp(code, "*")) {
			/* sec. 3: the eleven tones in turn, 17 ms, at least 5 s */
			for (i = 0; i * M257_ALL_SHIPS_PULSE < M257_ALL_SHIPS_TIME + 0.2; i++) {
				if (index >= (int)(sizeof(selcall->tx_seq) / sizeof(selcall->tx_seq[0])) - 1)
					abort();
				add_tone(seq, &index, selcall, m257_freq[i % 11], 0.0, M257_ALL_SHIPS_PULSE);
			}
			add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);
			selcall->tx_seq_length = index;
			selcall->tx_seq_index = 0;
			selcall->tx_count = 0.0;
			return index;
		}
		if ((len != 5 && len != 9) || strspn(code, "0123456789") != (size_t)len) {
			LOGP_CHAN(DDSP, LOGL_ERROR, "Maritime call '%s': 5 figures (the ship's code), 9 (code and 4 of additional information) or '*' (all ships).\n", code);
			return -EINVAL;
		}
		{
			char c[6];

			memcpy(c, code, 5);
			c[5] = '\0';
			n = tone_encode(sys, c, symbols, 5);
		}
		m = 0;
		if (len == 9)
			m = tone_encode(sys, code + 5, sym2, 4);
		/* each pulse 100 ms, 3 ms apart (between the half amplitude
		 * points: 1.1.6, 1.1.7), its rise and decay 1.5 ms (10..90 %:
		 * 1.1.8): a code is 5 x 100 + 4 x 3 = 512 ms (Fig. 1 shows 500);
		 * the intervals from half amplitude to half amplitude */
		for (r = 0; r < 2; r++) {
			if (r)
				add_tone(seq, &index, selcall, 0.0, 0.0, ((len == 9) ? M257_INFO_INTERVAL : M257_CALL_INTERVAL) - M257_RAMP);
			for (i = 0; i < n; i++) {
				if (i)
					add_tone(seq, &index, selcall, 0.0, 0.0, M257_PULSE_GAP - M257_RAMP);
				add_pulse(seq, &index, selcall, sys->freq[symbols[i]], M257_PULSE, M257_RAMP);
			}
			if (len == 9) {
				add_tone(seq, &index, selcall, 0.0, 0.0, M257_INFO_INTERVAL - M257_RAMP);
				for (i = 0; i < m; i++) {
					if (i)
						add_tone(seq, &index, selcall, 0.0, 0.0, M257_PULSE_GAP - M257_RAMP);
					add_pulse(seq, &index, selcall, sys->freq[sym2[i]], M257_PULSE, M257_RAMP);
				}
			}
		}
		add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);
		selcall->tx_seq_length = index;
		selcall->tx_seq_index = 0;
		selcall->tx_count = 0.0;
		return index;
	}

	/* 5/6-tone paging: [p]xxxxx[e] (Zetron 15P p. 7-5) */
	if (selcall->paging) {
		const struct tone_paging *pg = selcall->paging;
		int pre = selcall->paging_preamble, len = strlen(code);
		char addr[6];

		if (len != 5 + pre && len != 6 + pre) {
			LOGP_CHAN(DDSP, LOGL_ERROR, "Page '%s': %s5 address digits%s.\n", code, pre ? "the preamble digit, " : "", ", then 1 or 2 (first or second address) if wanted");
			return -EINVAL;
		}
		memcpy(addr, code + pre, 5);
		addr[5] = '\0';
		n = tone_encode(sys, addr, symbols, TONE_MAX_DIGITS);
		if (n != 5 || strspn(code, "0123456789") != (size_t)len || (len == 6 + pre && code[len - 1] != '1' && code[len - 1] != '2')) {
			LOGP_CHAN(DDSP, LOGL_ERROR, "Page '%s': digits 0-9 only, the last 1 or 2.\n", code);
			return -EINVAL;
		}
		add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_LEAD_IN);
		if (pre) {
			add_tone(seq, &index, selcall, sys->freq[code[0] - '0'], 0.0, pg->preamble_ms / 1000.0);
			add_tone(seq, &index, selcall, 0.0, 0.0, pg->gap_ms / 1000.0);
		}
		for (i = 0; i < 5; i++)
			add_tone(seq, &index, selcall, sys->freq[symbols[i]], 0.0, sys->tone_ms / 1000.0);
		if (len == 6 + pre && code[len - 1] == '2')
			add_tone(seq, &index, selcall, pg->x_freq, 0.0, pg->x_ms / 1000.0);
		add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);
		selcall->tx_funktion = SELCALL_FUNKTION_RUF;
		selcall->tx_seq_length = index;
		selcall->tx_seq_index = 0;
		selcall->tx_count = 0.0;
		return index;
	}

	n = tone_encode(sys, code, symbols, TONE_MAX_DIGITS);
	if (n < 1) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "Call '%s' cannot be sent with tone set '%s' (digits 0-9 and the set's A-D, F, at most %d).\n", code, sys->name, TONE_MAX_DIGITS);
		return -EINVAL;
	}

	add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_LEAD_IN);
	for (i = 0; i < n; i++) {
		LOGP_CHAN(DDSP, LOGL_DEBUG, " -> Adding tone %.1f Hz.\n", sys->freq[symbols[i]]);
		add_tone(seq, &index, selcall, sys->freq[symbols[i]], 0.0, ((i == 0 && sys->first_ms > 0.0) ? sys->first_ms : sys->tone_ms) / 1000.0);
	}
	add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);

	/* a call opens the channel: the caller (call control) talks after it,
	 * as after a BOS 'Ruf' (selcall_tx_done()) */
	selcall->tx_funktion = SELCALL_FUNKTION_RUF;
	selcall->tx_seq_length = index;
	selcall->tx_seq_index = 0;
	selcall->tx_count = 0.0;

	return index;
}

/* a two-tone page: lead-in, tone A, the gap, tone B (Quick Call I: two
 * pairs of tones); a group call: one long tone (pair) */
int dsp_setup_twotone(selcall_t *selcall, const char *code)
{
	const struct twotone_format *fmt = selcall->tt_fmt;
	tone_seq_t *seq = selcall->tx_seq;
	double tone[4];
	int n, index = 0;

	selcall->tx_seq_length = 0;

	n = twotone_tones(fmt, selcall->tt_plan, code, selcall->tt_diagonal, tone);
	if (n < 0) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "Page '%s' is no call of %s %s.\n", code, fmt->pairs ? "series" : "code plan", selcall->tt_plan);
		return -EINVAL;
	}
	add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_LEAD_IN);
	if (fmt->pairs && n == 4) {
		add_tone(seq, &index, selcall, tone[0], tone[1], fmt->first);
		if (fmt->gap > 0.0)
			add_tone(seq, &index, selcall, 0.0, 0.0, fmt->gap);
		add_tone(seq, &index, selcall, tone[2], tone[3], fmt->second);
	} else if (fmt->pairs) {
		add_tone(seq, &index, selcall, tone[0], tone[1], fmt->group);
	} else if (n == 2) {
		add_tone(seq, &index, selcall, tone[0], 0.0, fmt->first);
		if (fmt->gap > 0.0)
			add_tone(seq, &index, selcall, 0.0, 0.0, fmt->gap);
		add_tone(seq, &index, selcall, tone[1], 0.0, fmt->second);
	} else {
		if (fmt->group <= 0.0) {
			LOGP_CHAN(DDSP, LOGL_ERROR, "Format %s has no group call.\n", fmt->name);
			return -EINVAL;
		}
		add_tone(seq, &index, selcall, tone[0], 0.0, fmt->group);
	}
	/* subaudible: the tones at +-1 kHz deviation (TLE-79 Fig. 2) */
	if (twotone_format_subaudible(fmt)) {
		int i;

		for (i = 0; i < index; i++)
			seq[i].amp = selcall->tx_sub_amp;
	}
	LOGP_CHAN(DDSP, LOGL_DEBUG, " -> Page '%s': %.1f, %.1f%s Hz.\n", code, tone[0], (n > 1) ? tone[1] : 0.0, (n == 4) ? " ..." : "");
	add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);

	/* the caller talks after the page (tone and voice) */
	selcall->tx_funktion = SELCALL_FUNKTION_RUF;
	selcall->tx_seq_length = index;
	selcall->tx_seq_index = 0;
	selcall->tx_count = 0.0;

	return index;
}

/* DTMF (ITU-T Q.23 grid); timing: Motorola MaxTrac (PTT-ID pretime
 * 0.5 s, "TX Tone Duration" 101.4 ms, "TX Tone Interval" 50.7 ms, their
 * defaults) */
#define DTMF_PRETIME		0.5
#define DTMF_TONE		0.1014
#define DTMF_INTERVAL		0.0507

/* DTMF digits (with the interval between them) */
static int add_dtmf(selcall_t *selcall, tone_seq_t *seq, int *index, const char *code)
{
	static const char keys[] = "123A456B789C*0#D";
	static const double low[4] = { 697.0, 770.0, 852.0, 941.0 };
	static const double high[4] = { 1209.0, 1336.0, 1477.0, 1633.0 };
	int i;

	for (i = 0; code[i]; i++) {
		const char *k = strchr(keys, toupper((unsigned char)code[i]));

		if (!k) {
			LOGP_CHAN(DDSP, LOGL_ERROR, "'%c' is no DTMF digit.\n", code[i]);
			return -EINVAL;
		}
		if (i)
			add_tone(seq, index, selcall, 0.0, 0.0, DTMF_INTERVAL);
		add_tone(seq, index, selcall, low[(k - keys) / 4], high[(k - keys) % 4], DTMF_TONE);
	}
	return 0;
}

int dsp_setup_dtmf(selcall_t *selcall, const char *code)
{
	tone_seq_t *seq = selcall->tx_seq;
	int index = 0, n = strlen(code);

	selcall->tx_seq_length = 0;
	if (n < 1 || n > TONE_MAX_DIGITS) {
		LOGP_CHAN(DDSP, LOGL_ERROR, "DTMF call of 1..%d digits.\n", TONE_MAX_DIGITS);
		return -EINVAL;
	}
	add_tone(seq, &index, selcall, 0.0, 0.0, DTMF_PRETIME);
	if (add_dtmf(selcall, seq, &index, code) < 0)
		return -EINVAL;
	add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);

	selcall->tx_funktion = SELCALL_FUNKTION_RUF;
	selcall->tx_seq_length = index;
	selcall->tx_seq_index = 0;
	selcall->tx_count = 0.0;

	return index;
}

/* PTT-ID (ANI): the caller's own ID, in the tones of the set (Tait T2000
 * "ANI Sequence", as long as the call) or as DTMF (Motorola MaxTrac
 * "PTT-ID") */
static int add_ani(selcall_t *selcall, tone_seq_t *seq, int *index)
{
	const struct tone_system *sys = selcall->tx_sys;
	int symbols[TONE_MAX_DIGITS];
	int n, i;

	if (selcall->dtmf)
		return add_dtmf(selcall, seq, index, selcall->ani);
	n = tone_encode(sys, selcall->ani, symbols, TONE_MAX_DIGITS);
	if (n < 1)
		return -EINVAL;
	for (i = 0; i < n; i++)
		add_tone(seq, index, selcall, sys->freq[symbols[i]], 0.0, ((i == 0 && sys->first_ms > 0.0) ? sys->first_ms : sys->tone_ms) / 1000.0);
	return 0;
}

/* the leading ANI: when the caller's transmission (the speech after the
 * call) begins, after the delay of a key-up (MaxTrac "Pretime" 0.5 s;
 * Tait "Leading ANI ... after the specified Lead In Delay"; for the tone
 * sets this program's lead-in) */
int dsp_append_ani(selcall_t *selcall)
{
	tone_seq_t *seq = selcall->tx_seq;
	int index = selcall->tx_seq_length;

	if (!index)
		return -EINVAL;
	/* in place of the call's postamble */
	if (seq[index - 1].phasestep1 == 0.0 && seq[index - 1].phasestep2 == 0.0)
		index--;
	add_tone(seq, &index, selcall, 0.0, 0.0, selcall->dtmf ? DTMF_PRETIME : TX_LEN_LEAD_IN);
	if (add_ani(selcall, seq, &index) < 0)
		return -EINVAL;
	add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);
	selcall->tx_seq_length = index;
	return index;
}

/* the trailing ANI: when the caller hangs up, before the transmitter goes
 * off, without a delay (Tait: "sent after release of the PTT ... There is
 * no Lead In Delay for trailing ANI transmissions"; MaxTrac: "at the end
 * of a transmission") */
int dsp_setup_ani(selcall_t *selcall)
{
	tone_seq_t *seq = selcall->tx_seq;
	int index = 0;

	selcall->tx_seq_length = 0;
	if (add_ani(selcall, seq, &index) < 0)
		return -EINVAL;
	add_tone(seq, &index, selcall, 0.0, 0.0, TX_LEN_POSTAMBLE);
	selcall->tx_funktion = SELCALL_FUNKTION_NONE;
	selcall->tx_seq_length = index;
	selcall->tx_seq_index = 0;
	selcall->tx_count = 0.0;
	return index;
}

/* transmit call tone or pause, return 0, if no sequence */
static int encode(selcall_t *selcall, sample_t *samples, int length)
{
	tone_seq_t *seq;
	int count = 0;
	double value;

	/* no sequence */
	if (!selcall->tx_seq_length)
		return 0;

	seq = &selcall->tx_seq[selcall->tx_seq_index];

	/* generate wave */
	while (count < length && selcall->tx_count < seq->duration) {
		double env = 1.0;

		/* a pulse's rise and decay (M.257) */
		if (seq->ramp > 0.0) {
			double rest = seq->duration - selcall->tx_count;

			if (selcall->tx_count < seq->ramp)
				env = 0.5 - 0.5 * cos(M_PI * selcall->tx_count / seq->ramp);
			else if (rest < seq->ramp)
				env = 0.5 - 0.5 * cos(M_PI * rest / seq->ramp);
		}
		value = 0;
		/* reset phase when not sending sine wave */
		if (seq->phasestep1) {
			value += sin(selcall->tx_phase1);
			selcall->tx_phase1 += seq->phasestep1;
		} else
			selcall->tx_phase1 = 0.0;
		if (seq->phasestep2) {
			value += sin(selcall->tx_phase2);
			selcall->tx_phase2 += seq->phasestep2;
		} else
			selcall->tx_phase2 = 0.0;
		selcall->tx_count += selcall->sample_duration;
		*samples++ = value * seq->amp * env;
		count++;
	}

	/* transition to next segment */
	if (selcall->tx_count >= seq->duration) {
		selcall->tx_count -= seq->duration;
		if (++selcall->tx_seq_index == selcall->tx_seq_length) {
			selcall->tx_seq_length = 0;
			selcall_tx_done(selcall);
		}

	}

	return count;
}

/* Provide stream of audio toward radio unit */
void sender_send(sender_t *sender, sample_t *samples, uint8_t *power, int length)
{
	selcall_t *selcall = (selcall_t *) sender;
	sample_t *orig_samples = samples;
	int orig_length = length;
	int count, input_num;
	sample_t *spl;
	int pos;
	int i;

	/* speak through */
	if (selcall->state == SELCALL_STATE_DURCHSAGE && selcall->callref) {
		memset(power, 1, length);
		input_num = samplerate_upsample_input_num(&sender->srstate, length);
		{
			int16_t spl[input_num];
			jitter_load_samples(&sender->dejitter, (uint8_t *)spl, input_num, sizeof(*spl), jitter_conceal_s16, NULL);
			int16_to_samples_speech(samples, spl, input_num);
		}
		samplerate_upsample(&sender->srstate, samples, input_num, samples, length);
	} else {
		/* send if something has to be sent. else turn transmitter off */
		while ((count = encode(selcall, samples, length))) {
			memset(power, 1, count);
			samples += count;
			power += count;
			length -= count;
		}
		if (length) {
			memset(samples, 0, sizeof(samples) * length);
			memset(power, 0, length);
		}
	}

	/* Also forward audio to network (call process). */
	if (selcall->callref) {
		sample_t copy_samples[orig_length];
// should we always echo back what we talk through???
#if 0
		if (selcall->state == SELCALL_STATE_DURCHSAGE)
			memset(copy_samples, 0, sizeof(copy_samples));
		else
#endif
			memcpy(copy_samples, orig_samples, sizeof(copy_samples));
		count = samplerate_downsample(&selcall->sender.srstate, copy_samples, orig_length);
		spl = selcall->sender.rxbuf;
		pos = selcall->sender.rxbuf_pos;
		for (i = 0; i < count; i++) {
			spl[pos++] = copy_samples[i];
			if (pos == 160) {
				call_up_audio(selcall->callref, spl, 160);
				pos = 0;
			}
		}
		selcall->sender.rxbuf_pos = pos;
	} else
		selcall->sender.rxbuf_pos = 0;

}

/* Receive audio from call instance. */
void call_down_audio(void *decoder, void *decoder_priv, int callref, uint16_t sequence, uint8_t marker, uint32_t timestamp, uint32_t ssrc, uint8_t *payload, int payload_len)
{
	sender_t *sender;
	selcall_t *selcall;

	for (sender = sender_head; sender; sender = sender->next) {
		selcall = (selcall_t *) sender;
		if (selcall->callref == callref)
			break;
	}
	if (!sender)
		return;

	if (selcall->state == SELCALL_STATE_DURCHSAGE) {
		jitter_frame_t *jf;
		jf = jitter_frame_alloc(decoder, decoder_priv, payload, payload_len, marker, sequence, timestamp, ssrc);
		if (jf)
			jitter_save(&selcall->sender.dejitter, jf);
	}
}

void call_down_clock(void) {}
