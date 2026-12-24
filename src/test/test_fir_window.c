/* The FIR low-pass and high-pass filters: gain in the pass band and far in the stop band */

#include <stdio.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "../libsample/sample.h"
#include "../libfilter/fir_filter.h"

#define RATE	48000.0

static int fails;

/* Gain of the filter at a frequency (dB), measured with a sine */
static double gain(fir_filter_t *fir, double freq)
{
	sample_t samples[4800];
	double phase = 0.0, sum = 0.0;
	int i, n;

	for (n = 0; n < 2; n++) {
		for (i = 0; i < 4800; i++, phase += 2.0 * M_PI * freq / RATE)
			samples[i] = sin(phase);
		fir_process(fir, samples, 4800);
	}
	for (i = 0; i < 4800; i++)
		sum += samples[i] * samples[i];
	return 10.0 * log10(sum / 4800.0 * 2.0 + 1e-20);
}

static void check(const char *name, fir_filter_t *fir, double freq, double min, double max)
{
	double db = gain(fir, freq);
	int ok = db >= min && db <= max;

	if (!ok)
		fails++;
	printf("%s  %s at %.0f Hz: %.1f dB\n", ok ? "ok  " : "FAIL", name, freq, db);
}

int main(void)
{
	/* as the modem of libv27 uses it */
	fir_filter_t *low = fir_lowpass_init(RATE, 1700.0, 200.0);
	fir_filter_t *high = fir_highpass_init(RATE, 1700.0, 200.0);
	double freq;

	check("low-pass", low, 100.0, -0.1, 0.1);
	check("low-pass", low, 1000.0, -0.1, 0.1);
	/* a Blackman window keeps the stop band below -70 dB */
	for (freq = 2510.0; freq < 24000.0; freq += 3070.0)
		check("low-pass", low, freq, -400.0, -70.0);
	check("high-pass", high, 100.0, -400.0, -70.0);
	check("high-pass", high, 700.0, -400.0, -70.0);
	check("high-pass", high, 3000.0, -0.1, 0.1);
	check("high-pass", high, 20000.0, -0.1, 0.1);
	fir_exit(low);
	fir_exit(high);

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
