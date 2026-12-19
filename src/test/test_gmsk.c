/* GMSK modulator: deviation of a long run, phase per bit, samples per bit, carrier after bits */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../libfsk/gmsk.h"

#define BITS		4000
#define CARRIER_BITS	10
#define BT		0.3

static gmsk_mod_t mod;
static sample_t spl[(BITS + CARRIER_BITS) * 8 + 100];
static int bits[BITS];

static int fail(const char *what, double got, double want)
{
	printf("FAIL %s: %.12f, expected %.12f\n", what, got, want);
	return 1;
}

/* bits through the modulator at the rate, then carrier; checks the samples per bit and that the
 * samples sum to the bits' sum times the samples per bit (each bit turns the phase by the same) */
static int run(int samplerate, int print)
{
	double sps = (double)samplerate / 8000.0;
	double sum = 0.0, want = 0.0;
	int i, n = 0, count, carrier, errors = 0;

	gmsk_mod_init(&mod, samplerate, 8000.0, BT, 1.0, 1.0);
	for (i = 0; i < BITS; i++) {
		count = gmsk_mod_bit(&mod, bits[i], spl + n);
		if (count < (int)floor(sps) || count > (int)ceil(sps))
			errors += fail("samples in a bit", count, sps);
		n += count;
		want += bits[i] ? sps : -sps;
	}
	if (fabs((double)n - sps * BITS) > 1.0)
		errors += fail("samples in all bits", n, sps * BITS);
	carrier = (int)(sps * CARRIER_BITS);
	gmsk_mod_carrier(&mod, spl + n, carrier);
	for (i = 0; i < n + carrier; i++)
		sum += spl[i];
	/* exact when the bit is a whole number of samples, else within the cut of the pulse */
	if (fabs(sum - want) > ((sps == floor(sps)) ? 1e-9 : 1e-7) * sps * BITS)
		errors += fail("phase of all bits", sum, want);
	for (i = n + carrier - (int)sps; i < n + carrier; i++) {
		if (spl[i] != 0.0)
			errors += fail("carrier after the tail", spl[i], 0.0);
	}
	if (print)
		printf("%d S/s: %d samples, phase error after %d bits %.6f degrees\n", samplerate, n, BITS,
		       (sum - want) / sps * 90.0);
	return errors;
}

int main(void)
{
	int i, errors = 0;
	double v;

	srandom(1);
	for (i = 0; i < BITS; i++)
		bits[i] = (i < 100) ? 1 : (i < 200) ? (i & 1) : (int)(random() & 1);

	errors += run(48000, 1);

	/* a long run of 1s: exactly the deviation, at every position in the bit */
	for (i = 60; i < 95 * 6; i++) {
		if (fabs(spl[i] - 1.0) > 1e-12) {
			errors += fail("long run", spl[i], 1.0);
			break;
		}
	}
	/* alternating bits: the level at the bit centres, a Gaussian BT 0.3 frequency pulse
	 * gives p(0) - 2 p(1) + 2 p(2) - ... = 0.486 */
	v = 0.0;
	for (i = 150; i < 190; i++)
		v = fmax(v, fabs(spl[i * 6 + 15]));
	printf("alternating bits: %.4f of the deviation\n", v);
	if (fabs(v - 0.486) > 0.005)
		errors += fail("alternating bits", v, 0.486);

	/* rates that are not a whole multiple of the bit rate */
	errors += run(44100, 1);
	errors += run(50000, 1);

	printf("%s\n", errors ? "FAILED" : "PASS");
	return errors ? 1 : 0;
}
