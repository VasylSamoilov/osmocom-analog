/* libmobile/rx_offset.c's estimate of the received carriers' offset: the
 * scatter of one burst's offset as measured (lib1 burst_offset.py: NMT 138 ms
 * frames at 4 dB CNR 46 Hz, 2 dB 81 Hz; AMPS RECC at 5 dB 59 Hz), phones at
 * the standard's tolerance, a wild burst. */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../libmobile/rx_offset.h"

static int failures = 0;

static void check(int ok, const char *what, double value, const char *unit)
{
	printf("  %-62s %9.3f %-4s %s\n", what, value, unit, ok ? "ok" : "FAIL");
	if (!ok)
		failures++;
}

static double gauss(void)
{
	double u = (rand() + 1.0) / (RAND_MAX + 2.0), v = (rand() + 1.0) / (RAND_MAX + 2.0);

	return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}

/* bursts of phones (offsets phone[] ppm, chosen in turn) on an SDR off by
 * own_ppm, measured with sd_hz scatter at f_mhz: the bursts until the
 * estimate is within within_ppm of own + the phones' median, and its error
 * after n bursts */
static int run(rx_offset_est_t *e, double f_mhz, double own_ppm, const double *phone, int phones, double sd_hz,
	       double tol_ppm, int n, double within_ppm, double *err)
{
	double floor_ppm = 50.0 / f_mhz, gate = tol_ppm + 5.0 + 1.0, target, v[16];
	int i, first = 0;

	for (i = 0; i < phones; i++)
		v[i] = phone[i];
	/* the phones' median */
	for (i = 0; i < phones; i++) {
		int j;
		for (j = i + 1; j < phones; j++)
			if (v[j] < v[i]) {
				double t = v[i]; v[i] = v[j]; v[j] = t;
			}
	}
	target = own_ppm + ((phones & 1) ? v[phones / 2] : 0.5 * (v[phones / 2 - 1] + v[phones / 2]));
	rx_offset_est_init(e);
	for (i = 1; i <= n; i++) {
		rx_offset_est_add(e, own_ppm + phone[i % phones] + sd_hz * gauss() / f_mhz, gate, floor_ppm);
		if (!first && e->valid && fabs(e->est_ppm - target) < within_ppm)
			first = i;
	}
	*err = e->est_ppm - target;
	return first;
}

int main(void)
{
	rx_offset_est_t e;
	double err, one = 0.0, spread[7], f;
	int i, b;

	srand(1);
	printf("=== the received carriers' offset (rx_offset.c) ===\n\n");

	printf("NMT-450 (460 MHz, phone +-2.5 kHz = 5.4 ppm), SDR 4.8 kHz (10.4 ppm) off, one phone:\n");
	f = 460.0;
	b = run(&e, f, 10.43, &one, 1, 46.0, 5.43, 30, 0.2, &err);
	check(b == 5, "bursts to within 0.2 ppm (4 dB: 46 Hz scatter)", b, "");
	check(fabs(err) < 0.1, "error after 30 bursts", err, "ppm");
	check(fabs(e.unc_ppm - 50.0 / f) < 1e-9, "uncertainty: the floor (50 Hz)", e.unc_ppm, "ppm");
	b = run(&e, f, 10.43, &one, 1, 81.0, 5.43, 30, 0.2, &err);
	check(b > 0 && b <= 6, "2 dB (81 Hz scatter): bursts to within 0.2 ppm", b, "");

	printf("A wild burst (another transmitter, 30 ppm off) among them:\n");
	run(&e, f, 10.43, &one, 1, 46.0, 5.43, 10, 0.2, &err);
	i = rx_offset_est_add(&e, 30.0, 5.43 + 6.0, 50.0 / f);
	check(i < 0 && e.gated == 1, "refused (1 = yes)", i < 0, "");
	check(fabs(e.est_ppm - 10.43) < 0.1, "the estimate kept", e.est_ppm, "ppm");
	printf("A phone at its tolerance's edge (+5.4 ppm) in one burst of five:\n");
	rx_offset_est_init(&e);
	for (i = 0; i < 25; i++)
		rx_offset_est_add(&e, 10.43 + ((i % 5 == 2) ? 5.43 : 0.0) + 46.0 * gauss() / f, 11.43, 50.0 / f);
	check(fabs(e.est_ppm - 10.43) < 0.15, "the median stays on the others", e.est_ppm, "ppm");

	printf("Seven phones spread over the whole tolerance (the worst case):\n");
	for (i = 0; i < 7; i++)
		spread[i] = -5.43 + i * 5.43 / 3.0;
	b = run(&e, f, 10.43, spread, 7, 46.0, 5.43, 100, 0.2 * 5.43, &err);
	check(b > 0 && b <= 15, "bursts to within 0.2 of the tolerance", b, "");
	check(e.unc_ppm > 0.5, "the uncertainty shows the spread", e.unc_ppm, "ppm");

	printf("AMPS (835 MHz, 2.5 ppm), SDR 6.3 kHz (-7.5 ppm) off, RECC at 5 dB (59 Hz):\n");
	f = 835.0;
	b = run(&e, f, -7.54, &one, 1, 59.0, 2.5, 30, 0.2, &err);
	check(b == 5, "bursts to within 0.2 ppm", b, "");
	check(fabs(err) < 0.1, "error after 30 bursts", err, "ppm");

	printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}
