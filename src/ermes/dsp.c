/* ERMES receiver: signal part (symbol clock, levels)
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

#include <string.h>
#include <math.h>
#include "dsp.h"

#define TIMING_GAIN	0.02	/* Gardner loop: phase correction per symbol (of the error) */
#define TIMING_LIMIT	0.05	/* at most this part of a symbol per symbol */
#define DC_GAIN		0.01	/* decision-directed offset, per symbol */
#define LEVEL_GAIN	0.005	/* outer level from the mean |y - dc|, per symbol */

/* levels lowest to highest, as fractions of the outer deviation, and their dibits (§8.3, the
 * modulator's table) */
static const double level_value[4] = { -1.0, -1.0 / 3.0, 1.0 / 3.0, 1.0 };
static const int level_dibit[4] = { 0, 1, 3, 2 };

void ermes_dsp_rx_init(ermes_dsp_rx_t *dsp, ermes_rx_t *rx, int samplerate, double polarity)
{
	memset(dsp, 0, sizeof(*dsp));
	dsp->rx = rx;
	dsp->step = (double)ERMES_SYMBOL_RATE / samplerate;
	dsp->gain = 1.0;
	dsp->polarity = (polarity < 0) ? -1.0 : 1.0;
}

/* the level nearest to v (DC removed, gain applied) */
static int slice(double v)
{
	if (v < -2.0 / 3.0)
		return 0;
	if (v < 0.0)
		return 1;
	if (v < 2.0 / 3.0)
		return 2;
	return 3;
}

static void symbol(ermes_dsp_rx_t *dsp, double y)
{
	double v = (y - dsp->dc) / dsp->gain, e, err;
	int l = slice(v);

	/* Gardner: the value between two symbols points to which side the clock is off */
	if (dsp->have_mid) {
		e = (dsp->mid - dsp->dc) * ((dsp->prev - dsp->dc) - (y - dsp->dc)) / (dsp->gain * dsp->gain);
		e *= TIMING_GAIN;
		if (e > TIMING_LIMIT)
			e = TIMING_LIMIT;
		if (e < -TIMING_LIMIT)
			e = -TIMING_LIMIT;
		dsp->phase -= e;
	}
	dsp->prev = y;
	dsp->have_mid = 0;

	/* levels: the offset follows the decisions; the outer level follows the mean of |y - dc|,
	 * which is 2/3 of it for the four levels alike (±1/3, ±1), whatever the decisions. (Gain from
	 * the outer decisions alone locked up: noise before a signal raised it until the signal's
	 * outer levels sliced as inner ones, and then no outer decision came to bring it back.) */
	err = v - level_value[l];
	dsp->dc += DC_GAIN * err * dsp->gain;
	dsp->gain += LEVEL_GAIN * (1.5 * fabs(y - dsp->dc) - dsp->gain);
	if (dsp->gain < 0.2)
		dsp->gain = 0.2;
	if (dsp->gain > 5.0)
		dsp->gain = 5.0;

	dsp->hist_dc[dsp->symbols % ERMES_DSP_HIST] = dsp->dc;
	dsp->symbols++;
	ermes_rx_dibit(dsp->rx, level_dibit[l]);
}

void ermes_dsp_rx_offset(const ermes_dsp_rx_t *dsp, int symbols, double *offset_hz)
{
	double dc = 0.0;
	int i;

	if (symbols > ERMES_DSP_HIST)
		symbols = ERMES_DSP_HIST;
	if ((uint64_t)symbols > dsp->symbols)
		symbols = dsp->symbols;
	for (i = 1; i <= symbols; i++)
		dc += dsp->hist_dc[(dsp->symbols - i) % ERMES_DSP_HIST];
	*offset_hz = symbols ? dc / symbols * dsp->polarity * ERMES_DEVIATION_HZ : 0.0;
}

void ermes_dsp_rx_samples(ermes_dsp_rx_t *dsp, const double *samples, int length)
{
	double s, frac, y;
	int i;

	for (i = 0; i < length; i++) {
		s = samples[i] * dsp->polarity;
		dsp->phase += dsp->step;
		/* half way: the value between the symbols */
		if (!dsp->have_mid && dsp->phase >= 0.5 && dsp->phase - dsp->step < 0.5) {
			frac = (dsp->phase - 0.5) / dsp->step;	/* how far back from this sample */
			dsp->mid = s - frac * (s - dsp->last);
			dsp->have_mid = 1;
		}
		/* the centre of a symbol */
		if (dsp->phase >= 1.0) {
			dsp->phase -= 1.0;
			frac = dsp->phase / dsp->step;
			y = s - frac * (s - dsp->last);
			symbol(dsp, y);
		}
		dsp->last = s;
	}
}
