/* libfm's demodulator with the caller's channel filter (fm_demod_set_filter()):
 * a linear-phase FIR (libchannels) instead of the IIR. An FM tone at full
 * deviation (NMT: 4.7 kHz deviation, 2 * (4.7 + 4.1) kHz Carson, 48 kHz):
 * the IIR's phase distorts it, the linear phase does not. */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../libfm/fm.h"
#include "../libchannels/resamp.h"

static int failures = 0;

static void check(int ok, const char *what, double value, const char *unit)
{
	printf("  %-62s %9.2f %-3s %s\n", what, value, unit, ok ? "ok" : "FAIL");
	if (!ok)
		failures++;
}

static void fir(void *priv, sample_t *I, sample_t *Q, int length)
{
	resamp_t *r = priv;
	int s;

	for (s = 0; s < length; s++)
		resamp_process(r, I[s], Q[s], I + s, Q + s);
}

/* harmonics 2..5 against the fundamental (dB) of the demodulated tone f */
static double thd(const sample_t *x, int n, double f, int rate)
{
	double p[6] = { 0 };
	int h, s;

	for (h = 1; h <= 5; h++) {
		double re = 0, im = 0;

		for (s = 0; s < n; s++) {
			double w = 0.5 - 0.5 * cos(2 * M_PI * s / n);

			re += w * x[s] * cos(2 * M_PI * h * f * s / rate);
			im += w * x[s] * sin(2 * M_PI * h * f * s / rate);
		}
		p[h] = re * re + im * im;
	}
	return 10 * log10((p[2] + p[3] + p[4] + p[5]) / p[1]);
}

/* demodulate the tone (dev Hz, f Hz) with the IIR (fir = NULL) or the FIR */
static double run(resamp_t *r, double dev, double f, double bw, int rate)
{
	fm_demod_t d;
	int n = rate, skip = rate / 4, s;
	float *bb = malloc(2 * n * sizeof(*bb));
	sample_t *out = malloc(n * sizeof(*out)), *I = malloc(n * sizeof(*I)), *Q = malloc(n * sizeof(*Q));
	double ph = 0, t;

	for (s = 0; s < n; s++) {
		ph += 2 * M_PI * dev * sin(2 * M_PI * f * s / rate) / rate;
		bb[2 * s] = cos(ph);
		bb[2 * s + 1] = sin(ph);
	}
	fm_demod_init(&d, rate, 0.0, (r) ? 0.0 : bw);
	if (r)
		fm_demod_set_filter(&d, fir, r);
	fm_demodulate_complex(&d, out, n, bb, I, Q);
	t = thd(out + skip, n - skip, f, rate);
	fm_demod_exit(&d);
	free(bb); free(out); free(I); free(Q);
	return t;
}

int main(void)
{
	int rate = 48000;
	double bw = 2.0 * (4700.0 + 4100.0), iir1, fir1, iir3, fir3;
	resamp_t r;

	fm_init(0);
	printf("=== libfm: the caller's channel filter ===\n\n");
	resamp_init_filter_taps(&r, rate, bw / 2.0, bw / 2.0 * 1.3, 100.0, 0);
	printf("FM tone at 4.7 kHz deviation, Carson %.1f kHz, %d S/s:\n", bw / 1e3, rate);
	iir1 = run(NULL, 4700.0, 1000.0, bw, rate);
	fir1 = run(&r, 4700.0, 1000.0, bw, rate);
	resamp_exit(&r);
	resamp_init_filter_taps(&r, rate, bw / 2.0, bw / 2.0 * 1.3, 100.0, 0);
	iir3 = run(NULL, 4700.0, 3000.0, bw, rate);
	fir3 = run(&r, 4700.0, 3000.0, bw, rate);
	resamp_exit(&r);
	printf("  1 kHz: THD IIR %.1f dB, linear %.1f dB; 3 kHz: IIR %.1f dB, linear %.1f dB\n", iir1, fir1, iir3, fir3);
	check(fir1 < -55.0, "1 kHz tone, linear filter: THD", fir1, "dB");
	check(fir1 < iir1 - 20.0, "1 kHz: linear better than the IIR by", iir1 - fir1, "dB");
	/* at 3 kHz the band cuts sidebands (Carson of 4.7 + 3 kHz is near the
	 * filter's edge): both distort, the linear phase less */
	check(fir3 < iir3 - 5.0, "3 kHz: linear better than the IIR by", iir3 - fir3, "dB");
	printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
	fm_exit();
	return failures ? 1 : 0;
}
