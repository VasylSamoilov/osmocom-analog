/* Selective calling: maritime selective calling (ITU-R M.257-3)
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

/* The ship's code is read by the CCIR detector (tone.c); this file has the
 * all ships call: the eleven tones of Table 1 sent in turn, 17 ms each,
 * for at least 5 s (Annex 1 sec. 3, Fig. 3). Too short for the digit
 * detector, it is found by its energy: over a 200 ms window (one turn,
 * Fig. 3) the eleven tones hold nearly all the energy and each about an
 * eleventh of it. A ship tells it from a normal call by "the multiple
 * actuation of the ship's decoder" (sec. 8): here 2 s of it is reported
 * (program's choice: well inside the 5 s), and its length at its end. */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "m257.h"

const double m257_freq[11] = { 1981.0, 1124.0, 1197.0, 1275.0, 1358.0, 1446.0, 1540.0, 1640.0, 1747.0, 1860.0, 2110.0 };

#define AS_TOTAL	0.6	/* the eleven tones' part of the window's energy (a clean turn ~1) */
#define AS_EACH		0.1	/* each tone at least this part of an eleventh (a tone in the
				 * window twice can cancel itself in part: 0.13 seen) */
#define AS_MISS		2	/* steps that do not look like it, in a row, before it ends */
#define AS_REPORT	2.0	/* seconds of it before it is reported */

void m257_all_ships_init(m257_all_ships_t *as, void (*report)(void *priv, double seconds, int end), void *priv)
{
	int k;

	memset(as, 0, sizeof(*as));
	as->report = report;
	as->priv = priv;
	for (k = 0; k < 11; k++) {
		as->cosw[k] = cos(2.0 * M_PI * m257_freq[k] / TONE_RATE);
		as->sinw[k] = sin(2.0 * M_PI * m257_freq[k] / TONE_RATE);
	}
}

static void step(m257_all_ships_t *as)
{
	double e[11], energy = 0.0, sum = 0.0, min = 1e30;
	int k, i, n = M257_AS_WINDOW, ok;

	for (i = 0; i < n; i++) {
		double v = as->buf[(as->pos + i) % n];

		energy += v * v;
	}
	for (k = 0; k < 11; k++) {
		double c = 1.0, s = 0.0, t, re = 0.0, im = 0.0;

		for (i = 0; i < n; i++) {
			double v = as->buf[(as->pos + i) % n];

			re += v * c;
			im -= v * s;
			t = c * as->cosw[k] - s * as->sinw[k];
			s = s * as->cosw[k] + c * as->sinw[k];
			c = t;
		}
		/* the tone's part of the window's energy, for a pulse of an
		 * eleventh of the window (amplitude a, m = n/11 samples:
		 * |X|^2 = a^2 m^2 / 4, its energy a^2 m / 2 = 2 |X|^2 / m) */
		e[k] = (energy > 0.0) ? 22.0 * (re * re + im * im) / (n * energy) : 0.0;
		sum += e[k];
		if (e[k] < min)
			min = e[k];
	}
	ok = (sum >= AS_TOTAL && min >= AS_EACH * sum / 11.0);
	if (!ok && as->steps && ++as->miss <= AS_MISS) {
		as->steps++;
		return;
	}
	if (ok) {
		as->miss = 0;
		as->steps++;
		if (!as->reported && as->steps * (double)M257_AS_HOP / TONE_RATE >= AS_REPORT) {
			as->reported = 1;
			as->report(as->priv, as->steps * (double)M257_AS_HOP / TONE_RATE, 0);
		}
		return;
	}
	if (as->reported)
		as->report(as->priv, (as->steps - AS_MISS) * (double)M257_AS_HOP / TONE_RATE + (double)M257_AS_WINDOW / TONE_RATE, 1);
	as->steps = 0;
	as->miss = 0;
	as->reported = 0;
}

void m257_all_ships_process(m257_all_ships_t *as, const float *samples, int length)
{
	int i;

	for (i = 0; i < length; i++) {
		as->buf[as->pos] = samples[i];
		as->pos = (as->pos + 1) % M257_AS_WINDOW;
		if (as->fill < M257_AS_WINDOW)
			as->fill++;
		if (++as->hop_count == M257_AS_HOP) {
			as->hop_count = 0;
			if (as->fill == M257_AS_WINDOW)
				step(as);
		}
	}
}
