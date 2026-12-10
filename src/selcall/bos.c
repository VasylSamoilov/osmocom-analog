/* German BOS 5-Ton-Folge: siren tones (Doppelton) and the channel-busy tone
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

/* TR BOS "Geraete fuer die Funkalarmierung" (03/2000) defines two siren
 * tones (A 7, C 2.1.1): Feueralarm 675+1240 Hz and Warnung der Bevoelkerung
 * 675+825 Hz, sent 5 s +-250 ms after the call; a receiver takes one after
 * both tones were there together for 2 s +-0.5 s, within 6 s + 2 s after
 * the call (C 4.6), at 675 +-6, 825 +-6, 1240 +-10 Hz. Other pairs are named
 * only where a document gives them: Probealarm 675+1860 Hz (Swissphone
 * MelderTester manual 2007 p.3, PSE FSE160 data sheet 4/2019; no German
 * standard), Entwarnung 675+1010 Hz (PSE FSE160 data sheets 2021, 2024, a
 * German BOS receiver) and the Austrian plan of utility model AT 8097 U2 (Stranner,
 * 2005) p.2. Pairs used by some receivers without a document behind them
 * (ABC-Alarm, Entwarnung 825+1860, Katastrophenalarm 825+1240: one
 * receiver tested by a hobbyist in 2005, then de.wikipedia) are not named:
 * they are sent and received by their frequencies. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include "tone.h"
#include "bos.h"

const struct bos_pair bos_pairs[] = {
	{ 675.0, 1240.0, "Feueralarm", "Feuer", "TR BOS 03/2000 A 7, C 2.1.1; AT 8097 U2 p.2" },
	{ 675.0, 825.0, "Warnung der Bevoelkerung", "Alarm", "TR BOS 03/2000 A 7, C 2.1.1; AT 8097 U2 p.2" },
	{ 675.0, 1860.0, "Probealarm", "Probe", "Swissphone MelderTester manual (2007) p.3, PSE FSE160 data sheet (4/2019); AT 8097 U2 p.2" },
	{ 675.0, 2280.0, NULL, "Warnung", "AT 8097 U2 p.2" },
	{ 675.0, 1010.0, "Entwarnung", "Entwarnung", "AT 8097 U2 p.2; PSE FSE160 data sheets (2021, 2024): 'Entwarnung: 675 / 1010 Hz'" },
};
const int bos_num_pairs = sizeof(bos_pairs) / sizeof(bos_pairs[0]);

/* the tones RX listens to after a call, and their windows: TR BOS C 4.6
 * for 675, 825, 1240 Hz; the others have none in their sources, TR BOS's
 * wider one is used. 1520 Hz: PSE's 4/2019 data sheet (675+1520). The last
 * one is the channel-busy tone, fw 2600 Hz (ZVEI-1's tolerance, +-2 %). */
static const double rx_tone[BOS_NUM_TONES + 1] = { 675.0, 825.0, 1010.0, 1240.0, 1520.0, 1860.0, 2280.0, 2600.0 };
static const double rx_tol[BOS_NUM_TONES + 1] = { 6.0, 6.0, 10.0, 10.0, 10.0, 10.0, 10.0, 52.0 };
#define BUSY	BOS_NUM_TONES

/* RX timing, TR BOS C 4.6 */
#define RX_ARMED_S		8.0	/* 6 s + 2 s after the call */
#define RX_PAIR_S		2.0	/* both tones together (2 s +-0.5 s) */
#define RX_BUSY_S		1.0	/* channel-busy tone (intermittent): this much of it */

/* names in the order of the 6th dialed digit */
static const struct {
	const char	*name;
	int		pair;	/* index into bos_pairs, per plan: -1 none */
	int		pair_at;
} functions[] = {
	{ "feuer", 0, 0 },		/* 1 */
	{ "probe", 2, 2 },		/* 2 */
	{ "warnung", 1, 3 },		/* 3 */
	{ "entwarnung", 4, 4 },		/* 4 */
	{ "alarm", -1, 1 },		/* 5 */
};
#define NUM_FUNCTIONS	(int)(sizeof(functions) / sizeof(functions[0]))

int bos_pair_digit(enum bos_plan plan, int digit, double *f1, double *f2)
{
	int p;

	if (digit < 1 || digit > NUM_FUNCTIONS)
		return -1;
	p = (plan == BOS_PLAN_AT) ? functions[digit - 1].pair_at : functions[digit - 1].pair;
	if (p < 0)
		return -1;
	*f1 = bos_pairs[p].f1;
	*f2 = bos_pairs[p].f2;
	return 0;
}

int bos_pair_parse(enum bos_plan plan, const char *name, double *f1, double *f2)
{
	const char *plus = strchr(name, '+');
	int i;

	if (plus) {
		*f1 = atof(name);
		*f2 = atof(plus + 1);
		if (*f1 < 100.0 || *f2 < 100.0 || *f1 > 3000.0 || *f2 > 3000.0 || *f1 == *f2)
			return -1;
		return 0;
	}
	for (i = 0; i < NUM_FUNCTIONS; i++) {
		if (!strcasecmp(name, functions[i].name))
			return bos_pair_digit(plan, i + 1, f1, f2);
	}
	return -1;
}

const char *bos_pair_name(double f1, double f2)
{
	static char text[128];
	int i;

	for (i = 0; i < bos_num_pairs; i++) {
		const struct bos_pair *p = &bos_pairs[i];

		if ((fabs(p->f1 - f1) < 1.0 && fabs(p->f2 - f2) < 1.0) || (fabs(p->f1 - f2) < 1.0 && fabs(p->f2 - f1) < 1.0)) {
			if (p->de && p->at)
				snprintf(text, sizeof(text), "%s (DE), %s (AT)", p->de, p->at);
			else
				snprintf(text, sizeof(text), "%s (%s)", p->de ? p->de : p->at, p->de ? "DE" : "AT");
			return text;
		}
	}
	return "no named function";
}

void bos_pair_list(void)
{
	int i;

	printf("Siren tones (-F <name> or -F <f1>+<f2>; 6th dialed digit 1..5):\n");
	for (i = 0; i < NUM_FUNCTIONS; i++) {
		double f1, f2;
		int de = bos_pair_digit(BOS_PLAN_DE, i + 1, &f1, &f2);
		char tde[32] = "-", tat[32] = "-";

		if (!de)
			snprintf(tde, sizeof(tde), "%.0f+%.0f Hz", f1, f2);
		if (!bos_pair_digit(BOS_PLAN_AT, i + 1, &f1, &f2))
			snprintf(tat, sizeof(tat), "%.0f+%.0f Hz", f1, f2);
		printf("  %d %-11s DE: %-16s AT: %s\n", i + 1, functions[i].name, tde, tat);
	}
	printf("Sources:\n");
	for (i = 0; i < bos_num_pairs; i++)
		printf("  %.0f+%.0f Hz: %s\n", bos_pairs[i].f1, bos_pairs[i].f2, bos_pairs[i].source);
}

void bos_rx_init(bos_rx_t *rx, void (*report)(void *priv, const char *call, const char *what, double f1, double f2), void *priv)
{
	int i;

	memset(rx, 0, sizeof(*rx));
	rx->report = report;
	rx->priv = priv;
	for (i = 0; i < BOS_RX_WINDOW; i++)
		rx->win[i] = 0.5 - 0.5 * cos(2.0 * M_PI * (i + 0.5) / BOS_RX_WINDOW);
	for (i = 0; i <= BUSY; i++) {
		rx->cosw[i] = cos(2.0 * M_PI * rx_tone[i] / TONE_RATE);
		rx->sinw[i] = sin(2.0 * M_PI * rx_tone[i] / TONE_RATE);
	}
	rx->pair_a = rx->pair_b = -1;
}

void bos_rx_call(bos_rx_t *rx, const char *call)
{
	/* the repetition of the same call: only longer */
	if (rx->call[0] && !strcmp(rx->call, call)) {
		rx->armed_left = (long)(RX_ARMED_S * TONE_RATE);
		return;
	}
	strncpy(rx->call, call, sizeof(rx->call) - 1);
	rx->call[sizeof(rx->call) - 1] = '\0';
	rx->armed_left = (long)(RX_ARMED_S * TONE_RATE);
	rx->pair_a = rx->pair_b = -1;
	rx->pair_samples = 0;
	rx->busy_samples = 0;
	rx->reported = 0;
}

static void step(bos_rx_t *rx)
{
	double re[BOS_NUM_TONES + 1], im[BOS_NUM_TONES + 1], part[BOS_NUM_TONES + 1], energy = 0.0;
	int ok[BOS_NUM_TONES + 1];
	int k, i, a = -1, b = -1;

	for (i = 0; i < BOS_RX_WINDOW; i++) {
		double v = rx->buf[(rx->pos + i) % BOS_RX_WINDOW] * rx->win[i];

		energy += v * v;
	}
	for (k = 0; k <= BUSY; k++) {
		double c = 1.0, s = 0.0, t;

		re[k] = im[k] = 0.0;
		for (i = 0; i < BOS_RX_WINDOW; i++) {
			double v = rx->buf[(rx->pos + i) % BOS_RX_WINDOW] * rx->win[i];

			re[k] += v * c;
			im[k] -= v * s;
			t = c * rx->cosw[k] - s * rx->sinw[k];
			s = s * rx->cosw[k] + c * rx->sinw[k];
			c = t;
		}
		/* part of the window's energy (1.0: a pure tone) */
		part[k] = (energy > 0.0) ? (re[k] * re[k] + im[k] * im[k]) / (energy * BOS_RX_WINDOW / 3.0) : 0.0;
		/* the frequency from the phase advance over one step */
		ok[k] = 0;
		if (part[k] > 0.2) {
			double ph = atan2(im[k], re[k]);

			if (rx->last_valid[k]) {
				double d = ph - rx->last_phase[k] - 2.0 * M_PI * rx_tone[k] * BOS_RX_HOP / TONE_RATE;

				d = d - 2.0 * M_PI * floor((d + M_PI) / (2.0 * M_PI));
				ok[k] = fabs(d * TONE_RATE / (2.0 * M_PI * BOS_RX_HOP)) <= rx_tol[k];
			}
			rx->last_phase[k] = ph;
			rx->last_valid[k] = 1;
		} else
			rx->last_valid[k] = 0;
	}

	/* the channel-busy tone (pager call: speech follows) */
	if (part[BUSY] > 0.5 && ok[BUSY])
		rx->busy_samples += BOS_RX_HOP;

	/* two tones at once, each holding about half the energy */
	for (k = 0; k < BUSY; k++) {
		if (!ok[k] || part[k] < 0.25)
			continue;
		if (a < 0 || part[k] > part[a]) {
			b = a;
			a = k;
		} else if (b < 0 || part[k] > part[b])
			b = k;
	}
	if (a >= 0 && b >= 0 && part[a] + part[b] > 0.7) {
		int lo = (a < b) ? a : b, hi = (a < b) ? b : a;

		if (lo == rx->pair_a && hi == rx->pair_b)
			rx->pair_samples += BOS_RX_HOP;
		else {
			rx->pair_a = lo;
			rx->pair_b = hi;
			rx->pair_samples = BOS_RX_HOP;
		}
	} else {
		rx->pair_a = rx->pair_b = -1;
		rx->pair_samples = 0;
	}

	if (rx->reported)
		return;
	if (rx->pair_samples >= (long)(RX_PAIR_S * TONE_RATE)) {
		rx->reported = 1;
		rx->report(rx->priv, rx->call, bos_pair_name(rx_tone[rx->pair_a], rx_tone[rx->pair_b]), rx_tone[rx->pair_a], rx_tone[rx->pair_b]);
		rx->call[0] = '\0';
		rx->armed_left = 0;
	} else if (rx->busy_samples >= (long)(RX_BUSY_S * TONE_RATE)) {
		rx->reported = 1;
		rx->report(rx->priv, rx->call, "Ruf (channel-busy tone, speech follows)", 2600.0, 0.0);
		rx->call[0] = '\0';
		rx->armed_left = 0;
	}
}

void bos_rx_process(bos_rx_t *rx, const float *samples, int length)
{
	int i;

	for (i = 0; i < length; i++) {
		rx->buf[rx->pos] = samples[i];
		rx->pos = (rx->pos + 1) % BOS_RX_WINDOW;
		if (rx->fill < BOS_RX_WINDOW)
			rx->fill++;
		if (++rx->hop_count < BOS_RX_HOP)
			continue;
		rx->hop_count = 0;
		/* only after a call */
		if (rx->armed_left <= 0) {
			rx->call[0] = '\0';
			continue;
		}
		rx->armed_left -= BOS_RX_HOP;
		if (rx->fill == BOS_RX_WINDOW)
			step(rx);
	}
}
