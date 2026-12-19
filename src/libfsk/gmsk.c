/* GMSK: Gaussian filtered NRZ bits for the FM deviation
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
#include "gmsk.h"

/* A bit ends when the phase reaches 1. The tolerance is far below a sample, so that bits of a
 * whole number of samples are exact although the step is rounded. */
#define GMSK_PHASE_END	(1.0 - 1e-9)

/* The frequency pulse of one bit, by the time x since the start of the bit (in bits, 0..span):
 * a rectangle of one bit centred in the span, convolved with a Gaussian whose standard deviation
 * is sqrt(ln 2) / (2 pi BT) bits. Each of the GMSK_TABLE_STEPS columns (the same position within
 * a bit, one entry per bit of the span) is normalised to the sum 1. */
static void gmsk_mod_pulse(gmsk_mod_t *mod, double bt)
{
	double sigma = sqrt(log(2.0)) / (2.0 * M_PI * bt);
	double scale = 1.0 / (sigma * sqrt(2.0));
	double centre = (double)GMSK_SPAN_SYMBOLS / 2.0;
	double x, sum;
	int i, j, r;

	for (i = 0; i <= GMSK_SPAN_SYMBOLS * GMSK_TABLE_STEPS; i++) {
		x = (double)i / (double)GMSK_TABLE_STEPS - centre;
		mod->pulse[i] = 0.5 * (erf((x + 0.5) * scale) - erf((x - 0.5) * scale));
	}
	for (r = 0; r < GMSK_TABLE_STEPS; r++) {
		sum = 0.0;
		for (j = 0; j < GMSK_SPAN_SYMBOLS; j++)
			sum += mod->pulse[j * GMSK_TABLE_STEPS + r];
		for (j = 0; j < GMSK_SPAN_SYMBOLS; j++)
			mod->pulse[j * GMSK_TABLE_STEPS + r] /= sum;
	}
	/* the pulse is symmetric: the last entry equals the first, so the column at the end of a
	 * bit also sums to 1 */
	mod->pulse[GMSK_SPAN_SYMBOLS * GMSK_TABLE_STEPS] = mod->pulse[0];
}

void gmsk_mod_init(gmsk_mod_t *mod, int samplerate, double symbol_rate, double bt, double deviation, double polarity)
{
	memset(mod, 0, sizeof(*mod));
	mod->deviation = deviation * polarity;
	mod->symbol_samples = (double)samplerate / symbol_rate;
	mod->step = 1.0 / mod->symbol_samples;
	mod->phase = GMSK_PHASE_END;
	gmsk_mod_pulse(mod, bt);
}

/* The next bit (+1, -1, or 0 for carrier) into the delay line */
static void gmsk_mod_push(gmsk_mod_t *mod, double level)
{
	int j;

	if (mod->history[GMSK_SPAN_SYMBOLS - 1] != 0.0)
		mod->active--;
	for (j = GMSK_SPAN_SYMBOLS - 1; j > 0; j--)
		mod->history[j] = mod->history[j - 1];
	mod->history[0] = level;
	if (level != 0.0)
		mod->active++;
	mod->phase -= 1.0;
	if (mod->phase < 0.0)
		mod->phase = 0.0;
}

/* The sample at the phase: the sum of the pulses of the bits in the delay line, the pulse table
 * interpolated linearly between its entries */
static sample_t gmsk_mod_sample(const gmsk_mod_t *mod)
{
	double pos = mod->phase * (double)GMSK_TABLE_STEPS;
	int i = (int)pos;
	double frac = pos - (double)i;
	const double *p = mod->pulse + i;
	double s0 = 0.0, s1 = 0.0;
	int j;

	if (!mod->active)
		return 0.0;
	for (j = 0; j < GMSK_SPAN_SYMBOLS; j++) {
		s0 += mod->history[j] * p[j * GMSK_TABLE_STEPS];
		s1 += mod->history[j] * p[j * GMSK_TABLE_STEPS + 1];
	}
	return (s0 + (s1 - s0) * frac) * mod->deviation;
}

/* One bit (a 1 is the upper frequency) into spl; returns the number of samples */
int gmsk_mod_bit(gmsk_mod_t *mod, int bit, sample_t *spl)
{
	int count = 0;

	/* a bit that follows carrier ends the carrier bit at once */
	if (mod->phase < GMSK_PHASE_END)
		mod->phase = 1.0;
	gmsk_mod_push(mod, bit ? 1.0 : -1.0);
	do {
		spl[count++] = gmsk_mod_sample(mod);
		mod->phase += mod->step;
	} while (mod->phase < GMSK_PHASE_END);

	return count;
}

/* count samples of carrier into spl: the delay line runs on with the level 0 */
void gmsk_mod_carrier(gmsk_mod_t *mod, sample_t *spl, int count)
{
	int n;

	for (n = 0; n < count; n++) {
		if (mod->phase >= GMSK_PHASE_END)
			gmsk_mod_push(mod, 0.0);
		spl[n] = gmsk_mod_sample(mod);
		mod->phase += mod->step;
	}
}
