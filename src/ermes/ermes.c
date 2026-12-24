/* ERMES (European Radio Message System) transmitter
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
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
 *
 * Each channel (-k) sends continuously: every batch of every subsequence, idle ones with only
 * system information, APTs and message delimiters, so that a pager finds the channel, locks to
 * it and keeps its batch timing. One channel is a single channel network (FSI 30); several form
 * one network, each carrying its frequency subset (--fsi, §9.2).
 *
 * It behaves as an I1 version 01.00 network (ETS 300 133-4 ed.2 §4.6, Table 2 p.14): no IVR1
 * (SSIT 0010) and only the SSI types of edition 1, 0000 (zone/hour/date) and 0001
 * (day/month/year), so that early pagers see nothing they do not know. With --network-version
 * (02.01 or later) it is an edition 2 network: the version in SSIT 0010, the 13 SSI types in
 * turn (§5.3.2.1 p.16), and the edition 2 payloads (alpha2, numeric2) allowed.
 *
 * The parts: the sources here (FIFO and --page lines, call control) put pages in the queue
 * (queue.c, numbered by numbers.c); the scheduler (scheduler.c) builds batch after batch from it
 * with the system information of ssi.c and the batch builder of frame.c; the modulator here turns
 * the batches into samples.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <sys/time.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/call.h"
#include "../libmobile/cause.h"
#include "../libmobile/main_mobile.h"
#include "ermes.h"
#include "book.h"

#define MAX_DISPLAY	1.4	/* something above speech level, no emphasis */

/* Dibit to frequency deviation, as a fraction of the outer deviation: 00 -4687.5, 01 -1562.5,
 * 11 +1562.5, 10 +4687.5 Hz (Table 17 p.26) */
static const double dibit_deviation[4] = { -1.0, -1.0 / 3.0, 1.0, 1.0 / 3.0 };

/* Premodulation pulse shaping (§8.3.3 Fig.16): the symbols as rectangular levels through the
 * 10th order Bessel lowpass with 3 dB at 3.9 kHz that the standard gives as the reference shape.
 * The filter runs at PREMOD_OVERSAMPLE times the sample rate, where the bilinear transform keeps
 * the analog shape inside the masks up to 19 kHz (test_ermes_code checks every mask corner); every
 * PREMOD_OVERSAMPLE-th sample is taken (nothing is left above half the sample rate to fold). */
#define PREMOD_OVERSAMPLE	4
#define PREMOD_ORDER		10
#define PREMOD_CUTOFF_HZ	3900.0

/* the delay of the filter (its group delay at low frequency, nearly constant in the passband), so
 * the batches still leave the antenna on the UTC grid */
static double premod_group_delay(const iir_filter_t *f, int rate)
{
	const double hz = 10.0, w = 2.0 * M_PI * hz / rate;
	double ph = 0.0;
	int k;

	for (k = 0; k < PREMOD_ORDER / 2; k++) {
		ph += atan2(-f[k].a1 * sin(w) - f[k].a2 * sin(2 * w), f[k].a0 + f[k].a1 * cos(w) + f[k].a2 * cos(2 * w))
		    - atan2(-f[k].b1 * sin(w) - f[k].b2 * sin(2 * w), 1.0 + f[k].b1 * cos(w) + f[k].b2 * cos(2 * w));
	}
	return -ph / (2.0 * M_PI * hz);
}

/* The symbols of a batch into samples, from bit 'from' on: returns the number of samples */
static int modulate(ermes_t *ermes, int from, int nbits)
{
	sample_t *sub = ermes->premod_buffer;
	int i, n, nsub = 0, count = 0;

	for (i = from; i < nbits; i += 2) {
		sample_t level = dibit_deviation[(ermes->batch_bits[i] << 1) | ermes->batch_bits[i + 1]] * ermes->polarity;

		/* sub-samples of this symbol: its length at the oversampled rate, the fraction carried on */
		ermes->premod_phase += ermes->premod_symbol_samples;
		n = (int)ermes->premod_phase;
		ermes->premod_phase -= n;
		while (n--)
			sub[nsub++] = level;
	}
	iir_butterworth_process(ermes->premod, PREMOD_ORDER, sub, nsub);
	for (i = 0; i < nsub; i++) {
		if (ermes->premod_decimate++ % PREMOD_OVERSAMPLE == 0)
			ermes->tx_buffer[count++] = sub[i];
	}
	return count;
}

/* Provide stream of audio toward radio unit */
void sender_send(sender_t *sender, sample_t *samples, uint8_t *power, int length)
{
	ermes_t *ermes = (ermes_t *) sender;
	int nbits, count;

	/* receiver only: the carrier off, no batches */
	if (!ermes->tx_on) {
		memset(samples, 0, length * sizeof(*samples));
		memset(power, 0, length);
		return;
	}
	while (length) {
		if (ermes->tx_buffer_pos == ermes->tx_buffer_length) {
			nbits = ermes_scheduler_next_batch(ermes);
			/* the UTC re-lock: the batch's first symbol shorter (earlier) or longer, at
			 * the oversampled rate (a quarter sample; the fraction carried on) */
			ermes->premod_phase -= ermes->relock_s * ermes->premod_symbol_samples * ERMES_SYMBOL_RATE;
			/* the first batch starts where UTC is in it (the scheduler's UTC lock) */
			ermes->tx_buffer_length = modulate(ermes, ermes->skip_bits, nbits);
			ermes->skip_bits = 0;
			ermes->tx_buffer_pos = 0;
		}
		count = ermes->tx_buffer_length - ermes->tx_buffer_pos;
		if (count > length)
			count = length;
		memcpy(samples, ermes->tx_buffer + ermes->tx_buffer_pos, count * sizeof(*samples));
		memset(power, 1, count);
		ermes->tx_buffer_pos += count;
		samples += count;
		power += count;
		length -= count;
	}
}

/* Receive: FM demodulated samples of the channel (1.0 = the outer deviation) */
void sender_receive(sender_t *sender, sample_t *samples, int length, double __attribute__((unused)) rf_level_db)
{
	ermes_t *ermes = (ermes_t *)sender;

	if (!ermes->rx_on)
		return;
	ermes_dsp_rx_samples(&ermes->rx_dsp, samples, length);
}

#define CHAN ermes->sender.kanal
#define LOG_PART	3500	/* bytes of a received message per log line (the log cuts at ~4 KiB) */

static void rx_batch(void *priv, const ermes_rx_batch_t *b)
{
	ermes_t *ermes = priv;
	char partial[64] = "", levels[48] = "";
	double offset;

	if (b->received < b->length)
		snprintf(partial, sizeof(partial), ", partial: %d of %d codewords received", b->received, b->length);
	/* over the batch's symbols, when it was found by its sync (one taken on timing may be noise) */
	if (!b->flywheel) {
		ermes_dsp_rx_offset(&ermes->rx_dsp, b->received * ERMES_CW_BITS / 2, &offset);
		snprintf(levels, sizeof(levels), ", carrier %+.0f Hz", offset);
	}
	LOGP_CHAN(DERMES, LOGL_INFO, "Received batch %c minute %d subsequence %d: %d-%d PA %d FSI %d ETI %d BAI %d SSIT %d, %d initial address(es), %d codeblocks%s%s%s%s%s%s [%d bits corrected, %d codewords in error, %d runs without a header, %d messages without an initial address in 12 s (not shown), sync %d bits off]\n",
		  'A' + b->batch, b->cycle, b->ssn, b->country, b->operator, b->pa, b->fsi, b->eti, b->bai, b->ssit, b->ia_count, b->codeblocks,
		  b->si_ok ? "" : ", system information in error",
		  b->flywheel ? ", no sync (taken on timing)" : "",
		  b->apt != b->apt_expected ? ", APT count not as the formula" : "",
		  b->not_ascending ? ", messages not in ascending order" : "",
		  partial, levels,
		  b->corrected, b->bad, b->unreadable, b->no_ia, b->sync_errors);
	/* SSIT 0010: the network's I1 version, MVR1 7 + SVR1 7 bits (ed.2 §5.3.2.4 Fig.9 p.17): an
	 * edition 2 network of that version (§4.6.1 p.14); logged once, and when it changes */
	if (b->ssi_ok && b->ssit == ERMES_SSIT_IVR1 && (int)b->ssif != ermes->rx_version) {
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Network %d-%d announces I1 version %02d.%02d (SSIT 0010, ETS 300 133-4 ed.2 §4.6): an edition 2 network\n",
			  b->country, b->operator, (b->ssif >> 7) & 127, b->ssif & 127);
		ermes->rx_version = b->ssif;
	}
#ifdef TEST_TRIM_EVERY_S
	/* test hook: the received carrier offset (the levels' DC, 1.0 = the outer deviation) */
	LOGP_CHAN(DERMES, LOGL_NOTICE, "Test trim: DC %+.1f Hz\n", ermes->rx_dsp.dc * 4687.5);
#endif
#ifdef TEST_RELOCK_SKEW_PPM
	/* test hook: when the batch came back (the PC's UTC now) against the end of its place in the
	 * UTC grid; the receive path's delay is in it, its drift is the cycles' */
	{
		struct timeval tv;
		double now, end;
		int slot;

		gettimeofday(&tv, NULL);
		now = tv.tv_sec + tv.tv_usec / 1e6;
		for (slot = 0; slot < ERMES_BATCHES; slot++) {
			if (ermes_channel_batch(ermes->channel, slot) == b->batch)
				break;
		}
		/* the minute of the batch: the one nearest to now with the batch's minute */
		end = floor(now / 60.0) * 60.0 + b->ssn * ERMES_SUBSEQUENCE_S
		    + (double)(ermes_batch_offset(slot) + ermes_batch_length(slot)) * ERMES_CW_BITS / ERMES_BIT_RATE;
		if (end - now > 30.0)
			end -= 60.0;
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Test relock: batch %c back %.3f ms after its end in the grid\n", 'A' + b->batch, (now - end) * 1e3);
	}
#endif
}

/* the messages with a text or a tone for a pager; the log has the others too */
static void give_message(ermes_t *ermes, const ermes_rx_batch_t *b, const ermes_rx_msg_t *m)
{
	static const char *const types[] = { "tone", "numeric", "alpha", "transparent" };
	char address[24], details[512];
	int i, len;

	if (m->kind != ERMES_RX_MESSAGE && m->kind != ERMES_RX_GROUP && m->kind != ERMES_RX_SUBMESSAGE && m->kind != ERMES_RX_LONG)
		return;
	if (m->kind == ERMES_RX_GROUP)
		snprintf(address, sizeof(address), "CTAP %d", m->local_address & 15);
	else
		snprintf(address, sizeof(address), "0x%06X", m->local_address);
	snprintf(details, sizeof(details), "batch %c, number %d, %s, alert %d%s%s", 'A' + b->batch, m->number,
		 m->urgent ? "urgent" : "not urgent", m->alert, m->external ? ", visitor of " : "",
		 m->external ? ((m->opid >= 0) ? ermes_opid_str(m->opid) : "?") : "");
	/* the pagers of a group call, each with its message number */
	for (i = 0; m->kind == ERMES_RX_GROUP && i < m->members; i++) {
		len = strlen(details);
		snprintf(details + len, sizeof(details) - len, "%s0x%06X/%d", i ? " " : ", group of ", m->member[i], m->member_number[i]);
	}
	pages_received(&(page_received_t){ .channel = CHAN, .address = address, .type = types[m->category & 3], .text = m->text,
		.whole = (m->kind != ERMES_RX_SUBMESSAGE && !m->long_why && !m->missing_part && !m->no_eom),
		.corrected = -1, .lost = m->bad, .details = details });
}

static void rx_message(void *priv, const ermes_rx_batch_t *b, const ermes_rx_msg_t *m)
{
	ermes_t *ermes = priv;
	const char *s = ermes_rx_msg_str(m);
	int len = strlen(s), parts, part, n;

	give_message(ermes, b, m);

	if (len <= LOG_PART) {
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Received in batch %c: %s\n", 'A' + b->batch, s);
		return;
	}
	/* the log cuts a line at about 4 KiB (and loses its end): a long message (up to 9000 characters,
	 * ETS 300 133-2 §4.2) in parts, each cut at a character's start (UTF-8) */
	parts = (len + LOG_PART - 1) / LOG_PART;
	for (part = 1; *s; part++) {
		n = strlen(s);
		if (n > LOG_PART) {
			n = LOG_PART;
			while (n > 0 && ((unsigned char)s[n] & 0xC0) == 0x80)
				n--;
		}
		LOGP_CHAN(DERMES, LOGL_NOTICE, "Received in batch %c (part %d of about %d): %.*s\n", 'A' + b->batch, part, parts, n, s);
		s += n;
	}
}

int ermes_create(const char *kanal, int channel, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, int tx, int rx, double polarity, const ermes_network_t *net, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback)
{
	ermes_t *ermes;
	double frequency = ermes_channel_frequency(channel);
	int rc;

	ermes = calloc(1, sizeof(*ermes));
	if (!ermes) {
		LOGP(DERMES, LOGL_ERROR, "No memory!\n");
		return -ENOMEM;
	}

	rc = sender_create(&ermes->sender, kanal, frequency, frequency, device, use_sdr, samplerate, rx_gain, tx_gain, 0, 0, write_rx_wave, write_tx_wave, read_rx_wave, read_tx_wave, loopback, PAGING_SIGNAL_NONE);
	if (rc < 0) {
		LOGP(DERMES, LOGL_ERROR, "Failed to init transceiver process!\n");
		free(ermes);
		return rc;
	}
	ermes->channel = channel;
	ermes->net = *net;
	ermes->tx_on = tx;
	ermes->rx_on = rx;

	/* a sample value of 1.0 is the outer deviation */
	sender_set_fm(&ermes->sender, ERMES_DEVIATION_HZ, ERMES_SYMBOL_RATE, ERMES_DEVIATION_HZ, MAX_DISPLAY);
	ermes->polarity = polarity;
	ermes_rx_init(&ermes->rx, channel, ermes_charset, ermes, rx_batch, rx_message);
	ermes->rx_version = -1;
	ermes_dsp_rx_init(&ermes->rx_dsp, &ermes->rx, samplerate, polarity);
	iir_bessel_lowpass_init(ermes->premod, PREMOD_CUTOFF_HZ, samplerate * PREMOD_OVERSAMPLE, PREMOD_ORDER);
	ermes->premod_symbol_samples = (double)samplerate * PREMOD_OVERSAMPLE / ERMES_SYMBOL_RATE;
	ermes->premod_delay = premod_group_delay(ermes->premod, samplerate * PREMOD_OVERSAMPLE);
	/* a batch at most, and one sample more per symbol for the fractions */
	ermes->tx_buffer_size = (int)((double)samplerate / ERMES_SYMBOL_RATE * ERMES_BATCH_CW_LAST * ERMES_CW_BITS / 2) + ERMES_BATCH_CW_LAST * ERMES_CW_BITS / 2;
	ermes->tx_buffer = calloc(ermes->tx_buffer_size, sizeof(sample_t));
	ermes->premod_buffer = calloc(ermes->tx_buffer_size * PREMOD_OVERSAMPLE, sizeof(sample_t));
	if (!ermes->tx_buffer || !ermes->premod_buffer) {
		LOGP(DERMES, LOGL_ERROR, "No memory!\n");
		ermes_destroy(&ermes->sender);
		return -ENOMEM;
	}

	LOGP(DERMES, LOGL_NOTICE, "Channel %d (%.4f MHz): %s; alphanumeric codepage %s-%s-%s\n",
	     channel, frequency / 1e6, ermes_network_str(net),
	     ermes_charset->vendor, ermes_charset->model, ermes_charset->charset);
	return 0;
}

void ermes_destroy(sender_t *sender)
{
	ermes_t *ermes = (ermes_t *) sender;

	/* a batch under way when the program ends: decoded as far as it came */
	ermes_rx_end(&ermes->rx);
	/* the queue is the network's: emptied when the last channel goes */
	if (!sender_head->next)
		ermes_queue_flush(&ermes_queue);
	free(ermes->tx_buffer);
	free(ermes->premod_buffer);
	sender_destroy(&ermes->sender);
	free(ermes);
}

int ermes_idle(void)
{
	sender_t *s;

	if (ermes_queue.head)
		return 0;
	/* the rest of a long message still to send */
	for (s = sender_head; s; s = s->next) {
		if (((ermes_t *)s)->carry.count)
			return 0;
	}
	return 1;
}

/*
 * Sources
 */

/* (a FIFO or --page line: ermes_msg_send, queue.c) */

const char *ermes_number_valid(const char *number)
{
	static char error[64];
	uint32_t la;

	if (ermes_parse_address(number, &la) < 0) {
		snprintf(error, sizeof(error), "The local address has %d bits (at most %u)", ERMES_LA_BITS, (1u << ERMES_LA_BITS) - 1);
		return error;
	}
	return NULL;
}

/* Call control (built-in console): page the dialled 7 digit local address */
int call_down_setup(int __attribute__((unused)) callref, const char *caller_id, enum number_type __attribute__((unused)) caller_type, const char *dialing)
{
	const char *text = (caller_id && caller_id[0]) ? caller_id : ermes_default_text;
	uint32_t la;

	if (!sender_head)
		return -CAUSE_NOCHANNEL;
	if (ermes_parse_address(dialing, &la) < 0)
		return -CAUSE_INVALNUMBER;
	/* as the FIFO: a page no channel may carry would wait for ever */
	if (!ermes_scheduler_reachable(la, -1)) {
		LOGP(DERMES, LOGL_ERROR, "No channel carries %s: its FSN (book) is not in any channel's FSI.\n", ermes_print_address(la));
		return -CAUSE_OUTOFORDER;
	}
	if (ermes_queue_page(&ermes_queue, la, &ermes_default_opts, text) < 0)
		return -CAUSE_INVALNUMBER;
	return -CAUSE_NORMAL;
}

void call_down_clock(void) {}
void call_down_answer(int __attribute__((unused)) callref, struct timeval __attribute__((unused)) *tv_meter) {}
void call_down_proceeding(int __attribute__((unused)) callref) {}
void call_down_disconnect(int __attribute__((unused)) callref, int __attribute__((unused)) cause) {}
void call_down_release(int __attribute__((unused)) callref, int __attribute__((unused)) cause) {}
void call_down_audio(void __attribute__((unused)) *decoder, void __attribute__((unused)) *decoder_priv, int __attribute__((unused)) callref, uint16_t __attribute__((unused)) sequence, uint8_t __attribute__((unused)) marker, uint32_t __attribute__((unused)) timestamp, uint32_t __attribute__((unused)) ssrc, uint8_t __attribute__((unused)) *payload, int __attribute__((unused)) payload_len) {}
void dump_info(void) {}
void dump_scheduler_hotkey(void) {}
