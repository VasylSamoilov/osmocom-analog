/* test of the transmitter test signal (libcalibrate/testsig.c): the PN sequence, the frame
 * format, the frames decoded back from the rendered audio, the parts' levels and timing */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "../libcalibrate/testsig.h"

static int failures;

static void check(int ok, const char *what)
{
	printf("  %-90s %s\n", what, ok ? "ok" : "FAILED");
	if (!ok)
		failures++;
}

int main(void)
{
	const double rate = 48000.0;
	int n = (int)(TESTSIG_CYCLE_S * rate) + 1000, i, k;
	float *a = calloc(n, sizeof(*a));
	testsig_t t;
	char what[160];

	printf("PN sequence:\n");
	{
		int sum = 0, run_ok = 1;

		for (i = 0; i < TESTSIG_PN_LEN; i++)
			sum += testsig_pn_chip(i);
		/* an m-sequence of 127: 64 ones, 63 zeros; its periodic autocorrelation -1 off peak */
		for (k = 1; k < TESTSIG_PN_LEN && run_ok; k++) {
			int c = 0;

			for (i = 0; i < TESTSIG_PN_LEN; i++)
				c += testsig_pn_chip(i) * testsig_pn_chip(i + k);
			if (c != -1)
				run_ok = 0;
		}
		check(sum == 1, "64 ones and 63 zeros");
		check(run_ok, "periodic autocorrelation -1 at every shift (maximal length)");
	}

	printf("Frame format:\n");
	{
		testsig_frame_t f = { TESTSIG_VERSION, 3, 0xdeadbeef, 1796112000123456789LL, -771883, 0x2001, 12345 }, g;
		uint8_t bits[TESTSIG_PAYLOAD_BITS];

		testsig_frame_bits(&f, bits);
		check(testsig_frame_parse(bits, &g) == 0 && g.number == 3 && g.cycle == 0xdeadbeef && g.realtime_ns == f.realtime_ns
		      && g.ntp_freq == -771883 && g.ntp_status == 0x2001 && g.ntp_esterror_us == 12345, "a frame parses back the same");
		bits[100] ^= 1;
		check(testsig_frame_parse(bits, &g) < 0, "one bit wrong: the CRC refuses it");
	}

	printf("The rendered cycle (%.0f Hz):\n", rate);
	testsig_init(&t, rate);
	{
		struct timespec ts;
		int64_t before, after;

		clock_gettime(CLOCK_REALTIME, &ts);
		before = (int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
		/* in odd pieces, as a program asks for them */
		for (i = 0; i < n; ) {
			int m = 777;

			if (m > n - i)
				m = n - i;
			testsig_render(&t, a + i, m);
			i += m;
		}
		clock_gettime(CLOCK_REALTIME, &ts);
		after = (int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;

		double sil = 0.0, peak1k = 0.0;
		for (i = (int)(0.5 * rate); i < (int)(4.5 * rate); i++)
			sil = fmax(sil, fabs(a[i]));
		for (i = (int)(6 * rate); i < (int)(9 * rate); i++)
			peak1k = fmax(peak1k, fabs(a[i]));
		check(sil == 0.0, "silence 0 - 5 s");
		snprintf(what, sizeof(what), "1 kHz peak %.4f (%.1f)", peak1k, TESTSIG_LEVEL);
		check(fabs(peak1k - TESTSIG_LEVEL) < 1e-3, what);

		/* the PN period: one period correlates with the next exactly 1 s later */
		{
			int p0 = (int)((TESTSIG_PN_S + 1.0) * rate), L = (int)rate;
			double c = 0.0, e0 = 0.0, e1 = 0.0;

			for (i = 0; i < L; i++) {
				c += a[p0 + i] * a[p0 + L + i];
				e0 += a[p0 + i] * a[p0 + i];
				e1 += a[p0 + L + i] * a[p0 + L + i];
			}
			snprintf(what, sizeof(what), "PN: periodic with exactly 1 s (correlation %.6f)", c / sqrt(e0 * e1));
			check(c / sqrt(e0 * e1) > 0.99999, what);
		}

		/* the frames: sync searched in bit-centre samples, the payload parsed */
		int frames = 0, cycle_ok = 1, time_ok = 1;

		for (k = 0; k < TESTSIG_FRAMES; k++) {
			double t0 = TESTSIG_DATA_S + k * TESTSIG_DATA_STEP_S;
			uint8_t bits[TESTSIG_FRAME_BITS];
			testsig_frame_t f;

			for (i = 0; i < TESTSIG_FRAME_BITS; i++) {
				int s = (int)((t0 + (i + 0.6) / TESTSIG_BIT_RATE) * rate);

				bits[i] = a[s] > 0.0;
			}
			uint32_t sync = 0;
			for (i = 0; i < 32; i++)
				sync = (sync << 1) | bits[TESTSIG_PREAMBLE_BITS + i];
			if (sync != TESTSIG_SYNC)
				continue;
			if (testsig_frame_parse(bits + TESTSIG_PREAMBLE_BITS + 32, &f) == 0 && f.number == k) {
				frames++;
				if (f.cycle != 0)
					cycle_ok = 0;
				if (f.realtime_ns < before || f.realtime_ns > after)
					time_ok = 0;
			}
		}
		snprintf(what, sizeof(what), "%d of %d frames: sync word, CRC, number", frames, TESTSIG_FRAMES);
		check(frames == TESTSIG_FRAMES, what);
		check(cycle_ok, "... cycle 0");
		check(time_ok, "... their time is of the rendering");
		check(t.cycle == 1, "the next cycle started after 32 s");
	}
	free(a);
	printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}
