/* One sound on its way to an output: level, rate, drift between the clocks, mixing, gaps */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../osmosound/voice.h"

static int fails;

static void check(int ok, const char *what, double value)
{
	if (!ok)
		fails++;
	printf("%s  %s (%g)\n", ok ? "ok  " : "FAIL", what, value);
}

/* Amplitude of a tone of this frequency, and what is left without it in dB below it */
static double tone_at(const sample_t *x, int n, double freq, double rate, double *rest)
{
	double a = 0.0, b = 0.0, e = 0.0, v, p;
	int i;

	for (i = 0; i < n; i++) {
		a += x[i] * cos(2.0 * M_PI * freq * i / rate) * 2.0 / n;
		b += x[i] * sin(2.0 * M_PI * freq * i / rate) * 2.0 / n;
	}
	for (i = 0; i < n; i++) {
		p = 2.0 * M_PI * freq * i / rate;
		v = x[i] - a * cos(p) - b * sin(p);
		e += v * v / n;
	}
	*rest = 10.0 * log10(e / ((a * a + b * b) / 2.0) + 1e-20);
	return sqrt(a * a + b * b);
}

/* The same at the frequency near 1 kHz that fits best, which is written to found */
static double tone_of(const sample_t *x, int n, double rate, double *rest, double *found)
{
	double step, f, best = 1e9, at = 1000.0, from;

	for (step = 0.25; step > 1e-5; step /= 4.0) {
		from = at;
		for (f = from - 6.0 * step; f <= from + 6.0 * step; f += step) {
			tone_at(x, n, f, rate, rest);
			if (*rest < best) {
				best = *rest;
				at = f;
			}
		}
	}
	*found = at;
	return tone_at(x, n, at, rate, rest);
}

#define STEP	240		/* samples that the output takes at once, 5 ms */

/* During this time of run() the output takes nothing, or the source gives nothing and then all at once (s) */
typedef struct rest {
	double	from, to;
} rest_t;

static rest_t output_rests, source_rests;

static int rests(const rest_t *rest, double now)
{
	return now >= rest->from && now < rest->to;
}

/* Play tones of 1 kHz for so many seconds; the source runs off by ppm. Returns the last second in out (48000 samples each). */
static void run(voice_t *voice, int voices, int rate, int channels, double ppm, double seconds, double gain, sample_t *left, sample_t *right)
{
	static float in[4000 * 2];
	static double time_given[4], phase[4];
	sample_t *out[2], block[2][STEP];
	const int parts = (int)(seconds * 200.0);
	int i, k, v, n = rate / 50;

	/* between two steps, so that rounding does not move a part to another step */
	for (v = 0; v < 4; v++)
		time_given[v] = 0.0025;
	memset(phase, 0, sizeof(phase));
	for (k = 0; k < parts; k++) {
		for (v = 0; v < voices && !rests(&source_rests, k * 0.005); v++) {
			/* parts of 20 ms of the source's clock */
			while (time_given[v] <= k * 0.005) {
				for (i = 0; i < n; i++) {
					in[i * channels] = 0.25 * sin(phase[v]);
					if (channels > 1)
						in[i * channels + 1] = 0.0;
					/* the tone is 1 kHz by the clock of the output */
					phase[v] += 2.0 * M_PI * 1000.0 / (rate * (1.0 + ppm / 1e6));
				}
				voice_give(&voice[v], in, n);
				time_given[v] += 0.02 / (1.0 + ppm / 1e6);
			}
		}
		memset(block, 0, sizeof(block));
		out[0] = block[0];
		out[1] = block[1];
		for (v = 0; v < voices && !rests(&output_rests, k * 0.005); v++)
			voice_mix(&voice[v], out, STEP, gain, k * 0.005);
		if (k >= parts - 200) {
			memcpy(left + (k - parts + 200) * STEP, block[0], sizeof(block[0]));
			memcpy(right + (k - parts + 200) * STEP, block[1], sizeof(block[1]));
		}
	}
}

/* 3 s after such a rest the pitch is right and the buffer has its length again */
static void check_rest(const char *what, rest_t *rest, double from, double length)
{
	static sample_t left[48000], right[48000];
	double level, freq;
	char text[100];
	voice_t voice;

	rest->from = from;
	rest->to = from + length;
	voice_open(&voice, 8000, 1, 48000, 0.060);
	run(&voice, 1, 8000, 1, 0.0, from + length + 3.0, 1.0, left, right);
	tone_of(left + 24000, 24000, 48000.0, &level, &freq);
	snprintf(text, sizeof(text), "%s for %g ms at %g s: frequency (Hz)", what, length * 1000.0, from);
	check(fabs(freq - 1000.0) < 0.1 && level < -60.0, text, freq);
	check(abs(voice.fill - voice.target) < 1440, "  length of the buffer (samples)", voice.fill);
	voice_close(&voice);
	memset(rest, 0, sizeof(*rest));
}

int main(void)
{
	static const double lengths[] = { 0.1, 0.2, 0.25, 0.5 };
	static const int rates[] = { 8000, 32000, 44100, 48000 };
	static const double drifts[] = { -300.0, 300.0 };
	static sample_t left[48000], right[48000];
	voice_t voice[2];
	char what[100];
	double amp, rest, freq;
	unsigned i;
	float zero[960] = { 0 };

	for (i = 0; i < 4; i++) {
		voice_open(&voice[0], rates[i], 1, 48000, 0.060);
		run(voice, 1, rates[i], 1, 0.0, 5.0, 1.0, left, right);
		amp = tone_of(left + 24000, 24000, 48000.0, &rest, &freq);
		snprintf(what, sizeof(what), "%d to 48000: amplitude", rates[i]);
		check(fabs(amp - 0.25) < 0.001, what, amp);
		check(rest < -60.0, "  distortion and noise (dB)", rest);
		check(fabs(freq - 1000.0) < 0.2, "  frequency (Hz)", freq);
		check(!memcmp(left, right, sizeof(left)) && !voice[0].gaps && !voice[0].cut, "  on both sides, no gap", voice[0].gaps);
		voice_close(&voice[0]);
	}
	for (i = 0; i < 2; i++) {
		voice_open(&voice[0], 8000, 1, 48000, 0.060);
		run(voice, 1, 8000, 1, drifts[i], 120.0, 1.0, left, right);
		amp = tone_of(left + 24000, 24000, 48000.0, &rest, &freq);
		snprintf(what, sizeof(what), "clock off by %g ppm for 120 s: no gap, nothing cut", drifts[i]);
		check(!voice[0].gaps && !voice[0].cut && fabs(amp - 0.25) < 0.002, what, amp);
		check(fabs(fabs(voice_ppm(&voice[0])) - 300.0) < 50.0, "  the drift is measured (ppm)", voice_ppm(&voice[0]));
		check(abs(voice[0].fill - voice[0].target) < 1440, "  the buffer stays near 60 ms (samples)", voice[0].fill);
		voice_close(&voice[0]);
	}
	voice_open(&voice[0], 8000, 1, 48000, 0.060);
	run(voice, 1, 8000, 1, 0.0, 60.0, 1.0, left, right);
	tone_of(left + 24000, 24000, 48000.0, &rest, &freq);
	check(fabs(freq - 1000.0) < 0.1, "the pitch is right a minute after the start (Hz)", freq);
	voice_close(&voice[0]);
	for (i = 0; i < 4; i++) {
		check_rest("the output rests", &output_rests, 0.5, lengths[i]);
		check_rest("the output rests", &output_rests, 20.0, lengths[i]);
		check_rest("the source is late", &source_rests, 0.5, lengths[i]);
		check_rest("the source is late", &source_rests, 20.0, lengths[i]);
	}
	voice_open(&voice[0], 8000, 1, 48000, 0.060);
	voice_open(&voice[1], 8000, 1, 48000, 0.060);
	run(voice, 2, 8000, 1, 0.0, 5.0, 0.5, left, right);
	amp = tone_of(left + 24000, 24000, 48000.0, &rest, &freq);
	check(fabs(amp - 0.25) < 0.001 && rest < -60.0, "two sounds at -6 dB are added", amp);
	voice_close(&voice[1]);
	/* nothing comes any more */
	run(voice, 0, 8000, 1, 0.0, 0.0, 0.0, left, right);
	{
		sample_t *out[2] = { left, right };

		memset(left, 0, sizeof(left));
		voice_mix(&voice[0], out, 9600, 1.0, 10.0);
		check(voice[0].gaps == 1 && left[9599] == 0.0, "an empty buffer is silence", voice[0].gaps);
		voice_give(&voice[0], zero, 160);
		voice_mix(&voice[0], out, 480, 1.0, 10.1);
		check(voice[0].gaps == 1 && voice[0].fill > 0, "it waits until there is enough again", voice[0].fill);
		for (i = 0; i < 100; i++)
			voice_give(&voice[0], zero, 160);
		check(voice[0].cut > 0 && voice[0].fill <= voice[0].max, "what comes too fast is cut off", voice[0].fill);
	}
	voice_close(&voice[0]);
	voice_open(&voice[0], 48000, 2, 48000, 0.060);
	run(voice, 1, 48000, 2, 0.0, 5.0, 1.0, left, right);
	amp = tone_of(left + 24000, 24000, 48000.0, &rest, &freq);
	for (i = 0, rest = 0.0; i < 48000; i++)
		rest += fabs(right[i]);
	check(fabs(amp - 0.25) < 0.001 && rest == 0.0, "two channels stay apart", rest);
	voice_close(&voice[0]);
	check(voice_open(&voice[0], 8000, 0, 48000, 0.060) < 0 && voice_open(&voice[0], 1, 1, 48000, 0.060) < 0, "wrong formats are refused", 0.0);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
