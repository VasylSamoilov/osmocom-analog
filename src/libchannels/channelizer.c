/* Channelizer (RX) and synthesizer (TX) of one channel
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "channelizer.h"

static char error_text[256];

const char *channelizer_error(void)
{
	return error_text;
}

static int init_common(channelizer_t *ch, int sdr_rate, int dsp_rate, double offset, double bandwidth, int max_block, int tx,
		       double pass, double stop, double atten)
{
	int k = 0, s, rc = -ENOMEM, work;

	memset(ch, 0, sizeof(*ch));
	error_text[0] = '\0';
	if (pass || stop) {
		if (pass <= 0.0 || stop <= pass || stop > dsp_rate / 2.0) {
			snprintf(error_text, sizeof(error_text), "the channel filter %.0f / %.0f Hz needs 0 < pass < stop <= %.0f Hz (half the DSP rate)", pass, stop, dsp_rate / 2.0);
			return -EINVAL;
		}
		ch->filt_pass = pass;
		ch->filt_stop = stop;
		ch->filt_atten = (atten > 0.0) ? atten : RESAMP_ATTEN_DB;
	}
	if (sdr_rate <= 0 || dsp_rate <= 0 || sdr_rate < dsp_rate) {
		snprintf(error_text, sizeof(error_text), "the SDR rate %d must be at least the DSP rate %d", sdr_rate, dsp_rate);
		return -EINVAL;
	}
	if (bandwidth / 2.0 > CHANNELIZER_PASS * dsp_rate) {
		snprintf(error_text, sizeof(error_text), "the channel bandwidth %.0f Hz needs a DSP rate of at least %.0f Hz (half of it within %.0f%% of the DSP rate)",
			 bandwidth, ceil(bandwidth / 2.0 / CHANNELIZER_PASS), CHANNELIZER_PASS * 100.0);
		return -EINVAL;
	}
	if (fabs(offset) + bandwidth / 2.0 > sdr_rate / 2.0) {
		snprintf(error_text, sizeof(error_text), "the channel at %+.0f Hz (bandwidth %.0f Hz) is outside the SDR band of +-%.0f Hz", offset, bandwidth, sdr_rate / 2.0);
		return -EINVAL;
	}
	if (max_block < 1) {
		snprintf(error_text, sizeof(error_text), "no block size");
		return -EINVAL;
	}

	ch->sdr_rate = sdr_rate;
	ch->dsp_rate = dsp_rate;
	ch->offset = offset;
	ch->tx = tx;
	ch->max_block = max_block;

	/* As many halfbands as keep an integer rate of at least 1.25 times the
	 * DSP rate (or reach it exactly): the last one folds onto 0.4 .. 0.5 of
	 * its output rate, above 0.5 of the DSP rate, where the resampler
	 * stops. */
	while (k < CHANNELIZER_MAX_HB && !(sdr_rate % (2 << k))
	    && (sdr_rate / (2 << k) == dsp_rate || sdr_rate / (2 << k) * 4 >= dsp_rate * 5))
		k++;
	ch->mid_rate = sdr_rate >> k;
	ch->use_resamp = (ch->mid_rate != dsp_rate);
	/* the resampler has a phase for each output sample of the rates' ratio
	 * reduced: rates with no small ratio (1083333 and 270833: 1083333
	 * phases) need millions of taps, a design of minutes. Refused, with a
	 * rate that does */
	if (ch->use_resamp) {
		int a = ch->mid_rate, b = dsp_rate, phases;

		while (b) {
			int t = a % b;

			a = b;
			b = t;
		}
		phases = ((ch->mid_rate > dsp_rate) ? ch->mid_rate : dsp_rate) / a;
		if (phases > CHANNELIZER_MAX_PHASES) {
			int m = (int)((double)sdr_rate / dsp_rate + 0.5);

			snprintf(error_text, sizeof(error_text), "the SDR rate %d and the DSP rate %d have no small ratio (the resampler would need %d phases, at most %d): an SDR rate of a whole multiple of the DSP rate (%d) does",
				 sdr_rate, dsp_rate, phases, CHANNELIZER_MAX_PHASES, (m < 1 ? 1 : m) * dsp_rate);
			return -EINVAL;
		}
	}

	/* Each halfband for its stage (channel at 0 Hz). Stage s (RX: from the
	 * SDR side) has the higher rate sdr_rate / 2^s; it must keep 0 .. W
	 * flat and not fold anything onto it, W = where the stages after it
	 * stop (reach the full attenuation):
	 * - with the resampler: 0.5 of the DSP rate (RESAMP_STOP)
	 * - else the last halfband delivers the DSP rate: it passes 0.4 of it
	 *   (its own W) and stops from 0.6 of it, so W = 0.6 before it.
	 * TX: the same stages in reverse, the images fall where the aliases
	 * would. */
	for (s = 0; s < k; s++) {
		double rate = (double)(sdr_rate >> s), pass;
		int hs = tx ? k - 1 - s : s;	/* index in hb[]: TX hb[k-1] at the SDR rate */

		if (ch->use_resamp)
			pass = RESAMP_STOP * dsp_rate / rate;
		else if (s == k - 1)
			pass = CHANNELIZER_PASS * dsp_rate / rate;
		else
			pass = (1.0 - CHANNELIZER_PASS) * dsp_rate / rate;
		rc = halfband_design(&ch->hb[hs], pass, CHANNELIZER_ATTEN_DB);
		if (rc < 0) {
			snprintf(error_text, sizeof(error_text), "no halfband for stage %d (passband %.4f)", s, pass);
			goto fail_text;
		}
		ch->hb_stages++;
	}
	if (ch->use_resamp) {
		/* with a channel filter: its band edges (the stage is the filter) */
		if (ch->filt_stop)
			rc = tx ? resamp_init_band(&ch->resamp, dsp_rate, ch->mid_rate, ch->filt_pass, ch->filt_stop, ch->filt_atten)
				: resamp_init_band(&ch->resamp, ch->mid_rate, dsp_rate, ch->filt_pass, ch->filt_stop, ch->filt_atten);
		else
			rc = tx ? resamp_init(&ch->resamp, dsp_rate, ch->mid_rate) : resamp_init(&ch->resamp, ch->mid_rate, dsp_rate);
		if (rc < 0)
			goto fail;
	} else if (ch->filt_stop) {
		/* no resampler: an own stage at the DSP rate */
		rc = resamp_init_filter(&ch->filt, dsp_rate, ch->filt_pass, ch->filt_stop, ch->filt_atten);
		if (rc < 0)
			goto fail;
		ch->use_filt = 1;
	}

	/* block buffers: the largest number of samples at any stage */
	if (tx)
		work = channelizer_tx_max(ch, max_block);
	else
		work = max_block;
	ch->work_i = calloc(work, sizeof(*ch->work_i));
	ch->work_q = calloc(work, sizeof(*ch->work_q));
	ch->work2_i = calloc(work, sizeof(*ch->work2_i));
	ch->work2_q = calloc(work, sizeof(*ch->work2_q));
	if (!tx) {
		ch->fifo_size = (int)((double)max_block * dsp_rate / sdr_rate) + 64;
		ch->fifo_i = calloc(ch->fifo_size, sizeof(*ch->fifo_i));
		ch->fifo_q = calloc(ch->fifo_size, sizeof(*ch->fifo_q));
	}
	if (!ch->work_i || !ch->work_q || !ch->work2_i || !ch->work2_q || (!tx && (!ch->fifo_i || !ch->fifo_q))) {
		rc = -ENOMEM;
		goto fail;
	}

	/* RX shifts the channel down to 0 Hz, TX up from 0 Hz */
	ch->nco_i = 1.0;
	ch->nco_q = 0.0;
	ch->rot_i = cos(2.0 * M_PI * offset / sdr_rate);
	ch->rot_q = (tx ? 1.0 : -1.0) * sin(2.0 * M_PI * offset / sdr_rate);
	return 0;

fail:
	snprintf(error_text, sizeof(error_text), "no memory");
fail_text:
	channelizer_exit(ch);
	return rc;
}

int channelizer_rx_init(channelizer_t *ch, int sdr_rate, int dsp_rate, double offset, double bandwidth, int max_block)
{
	return init_common(ch, sdr_rate, dsp_rate, offset, bandwidth, max_block, 0, 0.0, 0.0, 0.0);
}

int channelizer_tx_init(channelizer_t *ch, int sdr_rate, int dsp_rate, double offset, double bandwidth, int max_block)
{
	return init_common(ch, sdr_rate, dsp_rate, offset, bandwidth, max_block, 1, 0.0, 0.0, 0.0);
}

int channelizer_rx_init_filter(channelizer_t *ch, int sdr_rate, int dsp_rate, double offset, double bandwidth, int max_block, double pass_hz, double stop_hz, double atten_db)
{
	if (pass_hz <= 0.0 && stop_hz <= 0.0)
		stop_hz = -1.0;	/* refused: a filter is asked for */
	return init_common(ch, sdr_rate, dsp_rate, offset, bandwidth, max_block, 0, pass_hz, stop_hz, atten_db);
}

int channelizer_tx_init_filter(channelizer_t *ch, int sdr_rate, int dsp_rate, double offset, double bandwidth, int max_block, double pass_hz, double stop_hz, double atten_db)
{
	if (pass_hz <= 0.0 && stop_hz <= 0.0)
		stop_hz = -1.0;
	return init_common(ch, sdr_rate, dsp_rate, offset, bandwidth, max_block, 1, pass_hz, stop_hz, atten_db);
}

void channelizer_exit(channelizer_t *ch)
{
	int s;

	for (s = 0; s < CHANNELIZER_MAX_HB; s++)
		if (ch->hb[s].order)
			halfband_exit(&ch->hb[s]);
	if (ch->use_resamp)
		resamp_exit(&ch->resamp);
	if (ch->use_filt)
		resamp_exit(&ch->filt);
	free(ch->work_i);
	free(ch->work_q);
	free(ch->work2_i);
	free(ch->work2_q);
	free(ch->fifo_i);
	free(ch->fifo_q);
	memset(ch, 0, sizeof(*ch));
}

/* mix a block with the NCO (in place), renormalising the phasor at the end */
static void nco_block(channelizer_t *ch, sample_t *i, sample_t *q, int n)
{
	double pi = ch->nco_i, pq = ch->nco_q, ri = ch->rot_i, rq = ch->rot_q, mag;
	int s;

	for (s = 0; s < n; s++) {
		double xi = i[s], xq = q[s], t;

		i[s] = xi * pi - xq * pq;
		q[s] = xi * pq + xq * pi;
		t = pi * ri - pq * rq;
		pq = pi * rq + pq * ri;
		pi = t;
	}
	mag = sqrt(pi * pi + pq * pq);
	ch->nco_i = pi / mag;
	ch->nco_q = pq / mag;
}

/* the same from interleaved float IQ (RX): the conversion in the same pass
 * (the phasor's chain of products sets the pace, the rest comes free);
 * the same operations as nco_block() on the converted samples */
static void nco_block_iq(channelizer_t *ch, const float *iq, sample_t *i, sample_t *q, int n)
{
	double pi = ch->nco_i, pq = ch->nco_q, ri = ch->rot_i, rq = ch->rot_q, mag;
	int s;

	for (s = 0; s < n; s++) {
		double xi = iq[2 * s], xq = iq[2 * s + 1], t;

		i[s] = xi * pi - xq * pq;
		q[s] = xi * pq + xq * pi;
		t = pi * ri - pq * rq;
		pq = pi * rq + pq * ri;
		pi = t;
	}
	mag = sqrt(pi * pi + pq * pq);
	ch->nco_i = pi / mag;
	ch->nco_q = pq / mag;
}

int channelizer_rx_need(const channelizer_t *ch, int want)
{
	int m = want - ch->fifo_len + ch->skip, s, n;

	if (m <= 0)
		return 0;
	/* resampler: output k (from 0) comes at phase + k q (in 1/p input
	 * samples), with input floor((phase + k q) / p) + 1 */
	if (ch->use_resamp) {
		long long phase = ch->resamp.phase, p = ch->resamp.p, q = ch->resamp.q;

		n = (int)((phase + (long long)(m - 1) * q) / p) + 1;
		m = n;
	}
	/* halfbands from the DSP side: m outputs need 2m inputs, one less if
	 * one is stored already */
	for (s = ch->hb_stages - 1; s >= 0; s--)
		m = 2 * m - ch->hb[s].phase;
	return m;
}

int channelizer_rx_process(channelizer_t *ch, const float *iq, int n, int want, sample_t *out_i, sample_t *out_q)
{
	sample_t *wi = ch->work_i, *wq = ch->work_q;
	int s, st, count, give = 0;

	/* output kept from the last call first */
	if (ch->fifo_len) {
		give = (ch->fifo_len < want) ? ch->fifo_len : want;
		memcpy(out_i, ch->fifo_i, give * sizeof(*out_i));
		memcpy(out_q, ch->fifo_q, give * sizeof(*out_q));
		ch->fifo_len -= give;
		memmove(ch->fifo_i, ch->fifo_i + give, ch->fifo_len * sizeof(*ch->fifo_i));
		memmove(ch->fifo_q, ch->fifo_q + give, ch->fifo_len * sizeof(*ch->fifo_q));
	}
	if (n > ch->max_block)
		n = ch->max_block;
	if (n <= 0)
		return give;

	/* nothing to do (SDR rate = DSP rate, centred): the input, deinterleaved
	 * straight to the caller, the rest kept */
	if (ch->offset == 0.0 && ch->hb_stages == 0 && !ch->use_resamp && !ch->use_filt) {
		for (s = 0; s < n; s++) {
			if (ch->skip) {
				ch->skip--;
				continue;
			}
			if (give < want) {
				out_i[give] = iq[2 * s];
				out_q[give] = iq[2 * s + 1];
				give++;
			} else if (ch->fifo_len < ch->fifo_size) {
				ch->fifo_i[ch->fifo_len] = iq[2 * s];
				ch->fifo_q[ch->fifo_len] = iq[2 * s + 1];
				ch->fifo_len++;
			}
		}
		return give;
	}
	/* centred: the NCO stays at 1 + 0j, its product is the input */
	if (ch->offset != 0.0)
		nco_block_iq(ch, iq, wi, wq, n);
	else
		for (s = 0; s < n; s++) {
			wi[s] = iq[2 * s];
			wq[s] = iq[2 * s + 1];
		}
	count = n;
	for (st = 0; st < ch->hb_stages; st++)
		count = halfband_decimate_block(&ch->hb[st], wi, wq, count);
	if (ch->use_resamp) {
		int r = 0;

		for (s = 0; s < count; s++) {
			sample_t ri, rq;

			/* decimating: 0 or 1 output per input */
			if (resamp_process(&ch->resamp, wi[s], wq[s], &ri, &rq)) {
				ch->work2_i[r] = ri;
				ch->work2_q[r] = rq;
				r++;
			}
		}
		wi = ch->work2_i;
		wq = ch->work2_q;
		count = r;
	}
	/* the channel filter at the DSP rate: one output per input, in place */
	if (ch->use_filt) {
		for (s = 0; s < count; s++)
			resamp_process(&ch->filt, wi[s], wq[s], wi + s, wq + s);
	}
	/* to the caller up to want, the rest kept (aligned: the first dropped) */
	for (s = 0; s < count; s++) {
		if (ch->skip) {
			ch->skip--;
			continue;
		}
		if (give < want) {
			out_i[give] = wi[s];
			out_q[give] = wq[s];
			give++;
		} else if (ch->fifo_len < ch->fifo_size) {
			ch->fifo_i[ch->fifo_len] = wi[s];
			ch->fifo_q[ch->fifo_len] = wq[s];
			ch->fifo_len++;
		}
	}
	return give;
}

int channelizer_tx_max(const channelizer_t *ch, int n)
{
	int rs = ch->use_resamp ? (n * resamp_max_out(&ch->resamp)) : n;

	return rs << ch->hb_stages;
}

int channelizer_tx_process(channelizer_t *ch, const sample_t *in_i, const sample_t *in_q, int n, float *iq)
{
	sample_t *ai = ch->work_i, *aq = ch->work_q, *bi = ch->work2_i, *bq = ch->work2_q, *t;
	int s, st, count;

	if (n > ch->max_block)
		n = ch->max_block;
	if (ch->use_resamp) {
		count = 0;
		for (s = 0; s < n; s++)
			count += resamp_process(&ch->resamp, in_i[s], in_q[s], ai + count, aq + count);
	} else {
		memcpy(ai, in_i, n * sizeof(*ai));
		memcpy(aq, in_q, n * sizeof(*aq));
		count = n;
		/* the channel filter at the DSP rate: one output per input, in place */
		if (ch->use_filt)
			for (s = 0; s < n; s++)
				resamp_process(&ch->filt, ai[s], aq[s], ai + s, aq + s);
	}
	/* halfbands from the DSP side: hb[0] next to the resampler */
	for (st = 0; st < ch->hb_stages; st++) {
		halfband_interpolate_block(&ch->hb[st], ai, aq, count, bi, bq);
		count *= 2;
		t = ai; ai = bi; bi = t;
		t = aq; aq = bq; bq = t;
	}
	nco_block(ch, ai, aq, count);
	/* aligned: the first dropped */
	if (ch->skip) {
		st = (ch->skip < count) ? ch->skip : count;
		ch->skip -= st;
		ai += st;
		aq += st;
		count -= st;
	}
	for (s = 0; s < count; s++) {
		iq[2 * s] += ai[s];
		iq[2 * s + 1] += aq[s];
	}
	return count;
}

/*
 * delay and alignment
 */

#define DELAY_OUT	4096	/* samples at the lower rate looked at: far more than any stage's delay */
#define DELAY_BLOCK	4096

/* the centroid (in output samples) of the response to an impulse at input
 * sample 0, through a channelizer of the same rates, the resampler's phase
 * moved by shift (an impulse response of linear phase stages: its centroid
 * is its delay) */
static double measure(const channelizer_t *ref, int shift)
{
	channelizer_t ch;
	sample_t *oi = NULL, *oq = NULL, *ii = NULL, *iq0 = NULL;
	float *buf = NULL;
	double s = 0.0, sk = 0.0;
	long long got = 0, limit, fed = 0;
	int want, n, i;

	if (init_common(&ch, ref->sdr_rate, ref->dsp_rate, 0.0, 0.0, DELAY_BLOCK, ref->tx, ref->filt_pass, ref->filt_stop, ref->filt_atten) < 0)
		return NAN;
	if (ch.use_resamp)
		resamp_shift(&ch.resamp, shift);
	want = ref->tx ? channelizer_tx_max(&ch, DELAY_BLOCK) : DELAY_BLOCK;
	oi = calloc(want, sizeof(*oi));
	oq = calloc(want, sizeof(*oq));
	ii = calloc(DELAY_BLOCK, sizeof(*ii));
	iq0 = calloc(DELAY_BLOCK, sizeof(*iq0));
	buf = calloc(2 * (size_t)want, sizeof(*buf));
	if (!oi || !oq || !ii || !iq0 || !buf) {
		s = 0.0;
		goto out;
	}
	limit = ref->tx ? (long long)DELAY_OUT * ref->sdr_rate / ref->dsp_rate : DELAY_OUT;
	while (got < limit) {
		if (ref->tx) {
			ii[0] = (fed == 0) ? 1.0 : 0.0;
			memset(buf, 0, 2 * (size_t)want * sizeof(*buf));
			n = channelizer_tx_process(&ch, ii, iq0, DELAY_BLOCK, buf);
			for (i = 0; i < n; i++) {
				s += buf[2 * i];
				sk += (double)(got + i) * buf[2 * i];
			}
		} else {
			memset(buf, 0, 2 * (size_t)DELAY_BLOCK * sizeof(*buf));
			if (fed == 0)
				buf[0] = 1.0;
			n = channelizer_rx_process(&ch, buf, DELAY_BLOCK, want, oi, oq);
			for (i = 0; i < n; i++) {
				s += oi[i];
				sk += (double)(got + i) * oi[i];
			}
		}
		fed += DELAY_BLOCK;
		got += n;
	}
out:
	free(oi);
	free(oq);
	free(ii);
	free(iq0);
	free(buf);
	channelizer_exit(&ch);
	return (s != 0.0) ? sk / s : NAN;
}

double channelizer_delay(const channelizer_t *ch)
{
	double d = measure(ch, ch->align_shift);

	/* RX: the zeros put in first are a delay of whole SDR samples */
	if (!ch->tx)
		d += (double)ch->align_prefix * ch->dsp_rate / ch->sdr_rate;
	return d - ch->align_skip;
}

double channelizer_align(channelizer_t *ch)
{
	double d, frac, step;
	int shift = 0, z = 0, skip;

	d = measure(ch, 0);
	if (!isfinite(d))
		return NAN;
	/* the resampler's phase: shift / p of its input later, its outputs are
	 * shift / q of its output samples earlier in the signal; RX its outputs
	 * are the channel's, TX 2^k SDR samples each */
	if (ch->use_resamp) {
		step = ch->tx ? (double)(1 << ch->hb_stages) / ch->resamp.q : 1.0 / ch->resamp.q;
		frac = d - floor(d);
		shift = (int)lround(frac / step);
		/* RX: a whole output sample (q) is the drop's */
		if (shift > 0 && (ch->tx || shift < ch->resamp.q)) {
			resamp_shift(&ch->resamp, shift);
			ch->align_shift = shift;
			d = measure(ch, shift);
			if (!isfinite(d))
				return NAN;
		}
	}
	/* RX: zeros first, a whole SDR sample is dsp / sdr of an output; up to
	 * the next whole output sample */
	if (!ch->tx) {
		frac = d - floor(d);
		z = (int)lround((1.0 - frac) * ch->sdr_rate / ch->dsp_rate);
		if (z >= (int)lround((double)ch->sdr_rate / ch->dsp_rate))
			z = 0;
		d += (double)z * ch->dsp_rate / ch->sdr_rate;
	}
	skip = (int)lround(d);
	if (skip < 0)
		skip = 0;
	ch->skip = ch->align_skip = skip;
	if (z) {
		float *zero = calloc(2 * (size_t)ch->max_block, sizeof(*zero));
		int n;

		if (!zero)
			return NAN;
		ch->align_prefix = z;
		/* the outputs they give are the first, dropped */
		while (z > 0) {
			n = (z > ch->max_block) ? ch->max_block : z;
			channelizer_rx_process(ch, zero, n, 0, NULL, NULL);
			z -= n;
		}
		free(zero);
		/* the NCO's phase 0 at the first input sample (zeros do not care) */
		ch->nco_i = 1.0;
		ch->nco_q = 0.0;
	}
	/* TX: the NCO shifts after the stages, its phase 0 at the first output
	 * given (its sample 'skip') */
	if (ch->tx && skip) {
		double phi = -2.0 * M_PI * ch->offset / ch->sdr_rate * skip;

		ch->nco_i = cos(phi);
		ch->nco_q = sin(phi);
	}
	return d - skip;
}
