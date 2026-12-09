/* Selective calling: a DTMF detector for short digits (fast encoders)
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
 */

/* Fast encoders send 20..50 ms digits with 5..20 ms between them, the high
 * tone up to 9 dB under the low one (real clips: Genave "superfast",
 * Whelen 40/20). Every 1 ms the last 13.75 ms are correlated with the eight
 * tones of ITU-T Q.23 (a rectangular window: its bins are 72.7 Hz, the
 * closest tones 73 Hz apart fall on each other's zero). A step holds a key
 * when the best tone of each group stands above the other tones of its
 * group and the two hold a good part of the window's energy, within the
 * level window. A digit is a run of one key as long as --dtmf-min at half
 * its amplitude (the steps whose window holds at least half of it: the
 * tone's length between its half amplitude points), its two tones within
 * the frequency margin (their phase advance over the run) and the twist
 * (the run's mean). It ends when another key, none, or less than half its
 * amplitude lasts a quarter of --dtmf-min (the gap of 5 ms in the fastest
 * clip). */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "dtmfrx.h"

static const double dtmf_freq[8] = { 697.0, 770.0, 852.0, 941.0, 1209.0, 1336.0, 1477.0, 1633.0 };
static const char dtmf_keys[] = "123A456B789C*0#D";

/* the two tones' part of the window's energy (1.0 = all): a step of a
 * digit at least DTMFRX_PART (a window that holds part of the tone spreads
 * it: on a 20 ms digit 0.4 at its half amplitude points), its best step at
 * least DTMFRX_DOMINANCE (the clips: about 0.8) */
#define DTMFRX_PART		0.4
#define DTMFRX_DOMINANCE	0.7
/* each tone's energy against the next of its group */
#define DTMFRX_SEPARATION	4.0

void dtmfrx_init(dtmfrx_t *d, double min_ms, double twist_db, double min_db, double max_db, double margin_percent, void (*digit)(void *priv, char digit), void *priv)
{
	int k, i;

	memset(d, 0, sizeof(*d));
	d->digit = digit;
	d->priv = priv;
	d->min_steps = min_ms * DTMFRX_RATE / 1000.0 / DTMFRX_HOP;
	d->pause_steps = (int)(0.25 * d->min_steps + 0.5);
	if (d->pause_steps < 2)
		d->pause_steps = 2;
	d->twist = pow(10.0, twist_db / 20.0);
	d->min_amp = pow(10.0, min_db / 20.0);
	d->max_amp = pow(10.0, max_db / 20.0);
	d->freq_margin = margin_percent / 100.0;
	for (k = 0; k < 8; k++) {
		for (i = 0; i < DTMFRX_WINDOW; i++) {
			d->cosw[k][i] = cos(2.0 * M_PI * dtmf_freq[k] * i / DTMFRX_RATE);
			d->sinw[k][i] = sin(2.0 * M_PI * dtmf_freq[k] * i / DTMFRX_RATE);
		}
	}
}

static double wrap(double d)
{
	return d - 2.0 * M_PI * floor((d + M_PI) / (2.0 * M_PI));
}

static void step(dtmfrx_t *d)
{
	double re[8], im[8], p[8], energy = 0.0;
	int k, i, a = 0, a2 = -1, b = 4, b2 = -1, n = DTMFRX_WINDOW;
	char key = 0;
	double amp = 0.0, dom = 0.0, ph[2] = { 0.0, 0.0 }, dph[2] = { 0.0, 0.0 }, lvl[2] = { 0.0, 0.0 };

	for (i = 0; i < n; i++) {
		double v = d->buf[(d->pos + i) % n];

		energy += v * v;
	}
	for (k = 0; k < 8; k++) {
		re[k] = im[k] = 0.0;
		for (i = 0; i < n; i++) {
			double v = d->buf[(d->pos + i) % n];

			re[k] += v * d->cosw[k][i];
			im[k] -= v * d->sinw[k][i];
		}
		/* a pure tone of all the window's energy: 1 */
		p[k] = (energy > 0.0) ? 2.0 * (re[k] * re[k] + im[k] * im[k]) / (n * energy) : 0.0;
	}
	for (k = 1; k < 4; k++) {
		if (p[k] > p[a])
			a = k;
	}
	for (k = 5; k < 8; k++) {
		if (p[k] > p[b])
			b = k;
	}
	for (k = 0; k < 4; k++) {
		if (k != a && (a2 < 0 || p[k] > p[a2]))
			a2 = k;
	}
	for (k = 4; k < 8; k++) {
		if (k != b && (b2 < 0 || p[k] > p[b2]))
			b2 = k;
	}
	if (energy > 0.0 && p[a] + p[b] >= DTMFRX_PART && p[a] >= DTMFRX_SEPARATION * p[a2] && p[b] >= DTMFRX_SEPARATION * p[b2]) {
		char cand = dtmf_keys[a * 4 + b - 4];
		/* a tone's amplitude: 2 |X| / n */
		double amp_g[2] = { 2.0 * sqrt(re[a] * re[a] + im[a] * im[a]) / n, 2.0 * sqrt(re[b] * re[b] + im[b] * im[b]) / n };
		int g;

		ph[0] = atan2(im[a], re[a]);
		ph[1] = atan2(im[b], re[b]);
		for (g = 0; g < 2; g++) {
			/* against the reference that restarts at each window a tone
			 * at the key's frequency advances by 2 pi f hop / rate */
			dph[g] = wrap(ph[g] - d->run_ph[g] - 2.0 * M_PI * dtmf_freq[g ? b : a] * DTMFRX_HOP / DTMFRX_RATE);
			/* a tone off its bin by x bins is read sinc(x) low (up to
			 * 1.2 dB at the 3 % margin): corrected by the run's mean
			 * offset, so the twist is the tones' */
			if (cand == d->run_key) {
				double x = (d->run_dph[g] + dph[g]) / (2.0 * M_PI * DTMFRX_HOP * d->run_steps) * n;

				if (fabs(x) > 0.01 && fabs(x) < 0.5)
					amp_g[g] /= sin(M_PI * x) / (M_PI * x);
			}
		}
		/* the twist of one step: the other group's tone leaks into the
		 * window's bins and beats (+-1.5 dB at 9 dB twist); twice the
		 * limit here, the limit on the run's mean */
		if (amp_g[1] <= 2.0 * d->twist * amp_g[0] && amp_g[0] <= 2.0 * d->twist * amp_g[1]
		 && amp_g[0] >= d->min_amp && amp_g[1] >= d->min_amp && amp_g[0] <= d->max_amp && amp_g[1] <= d->max_amp) {
			key = cand;
			amp = amp_g[0] + amp_g[1];
			lvl[0] = amp_g[0];
			lvl[1] = amp_g[1];
			dom = p[a] + p[b];
		}
	}

	/* the run of one key */
	if (key && key == d->run_key) {
		int g;

		for (g = 0; g < 2; g++) {
			d->run_dph[g] += dph[g];
			d->run_ph[g] = ph[g];
		}
		d->run_steps++;
	} else {
		d->run_key = key;
		d->run_steps = key ? 1 : 0;
		d->run_peak = 0.0;
		d->run_dom = 0.0;
		d->run_lvl[0] = d->run_lvl[1] = 0.0;
		d->run_dph[0] = d->run_dph[1] = 0.0;
		d->run_ph[0] = ph[0];
		d->run_ph[1] = ph[1];
	}
	if (key) {
		if (d->run_steps <= DTMFRX_HIST)
			d->run_amp[d->run_steps - 1] = amp;
		if (amp > d->run_peak)
			d->run_peak = amp;
		if (dom > d->run_dom)
			d->run_dom = dom;
		d->run_lvl[0] += lvl[0];
		d->run_lvl[1] += lvl[1];
	}

	/* the digit read ends */
	if (d->detected) {
		if (key == d->detected && amp >= 0.5 * d->det_peak)
			d->miss = 0;
		else if (++d->miss >= d->pause_steps) {
			d->detected = 0;
			/* what follows is a new run */
			d->run_key = 0;
			d->run_steps = 0;
		}
	}

	/* a digit: the run as long as the shortest digit at half its peak,
	 * its tones within the margin */
	if (!d->detected && d->run_key) {
		int m = (d->run_steps < DTMFRX_HIST) ? d->run_steps : DTMFRX_HIST, count = 0;

		for (i = 0; i < m; i++)
			count += (d->run_amp[i] >= 0.5 * d->run_peak);
		if (count >= d->min_steps && d->run_steps >= 2 && d->run_dom >= DTMFRX_DOMINANCE) {
			int la = strchr(dtmf_keys, d->run_key) - dtmf_keys;
			double f_lo = dtmf_freq[la / 4], f_hi = dtmf_freq[4 + la % 4];
			double df_lo = d->run_dph[0] * DTMFRX_RATE / (2.0 * M_PI * DTMFRX_HOP * (d->run_steps - 1));
			double df_hi = d->run_dph[1] * DTMFRX_RATE / (2.0 * M_PI * DTMFRX_HOP * (d->run_steps - 1));

			if (fabs(df_lo) <= d->freq_margin * f_lo && fabs(df_hi) <= d->freq_margin * f_hi
			 && d->run_lvl[1] <= d->twist * d->run_lvl[0] && d->run_lvl[0] <= d->twist * d->run_lvl[1]) {
				d->detected = d->run_key;
				d->det_peak = d->run_peak;
				d->miss = 0;
				d->digit(d->priv, d->detected);
			}
		}
	}
}

void dtmfrx_process(dtmfrx_t *d, const float *samples, int length)
{
	int i;

	for (i = 0; i < length; i++) {
		d->buf[d->pos] = samples[i];
		d->pos = (d->pos + 1) % DTMFRX_WINDOW;
		if (d->fill < DTMFRX_WINDOW)
			d->fill++;
		if (++d->hop_count == DTMFRX_HOP) {
			d->hop_count = 0;
			if (d->fill == DTMFRX_WINDOW)
				step(d);
		}
	}
}
