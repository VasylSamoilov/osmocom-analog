/* test of libsubaudible against ANSI/TIA-603-E (the DCS words of Table 4, the tones of Table 2,
 * frequency, distortion, level, bit rate, the tails) and of the control API pattern (the
 * settings table and its range policies, check / apply / get_cfg / get_status / reset /
 * reset_counters, changes while running without a step) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libsubaudible/subaudible.h"

static int failures;

static void check(int ok, const char *what)
{
	printf("  %-92s %s\n", what, ok ? "ok" : "FAILED");
	if (!ok)
		failures++;
}

/* TIA-603-E Table 4, MSB .. LSB as printed (the LSB is sent first) */
static const struct { int code; const char *bits; } table4[SUBAUD_DCS_NUM] = {
	{ 0023, "11101100011100000010011" }, { 0025, "11010110111100000010101" },
	{ 0026, "11001011101100000010110" }, { 0031, "10100011111100000011001" },
	{ 0032, "10111110101100000011010" }, { 0043, "10110110110100000100011" },
	{ 0047, "00011111101100000100111" }, { 0051, "11111001010100000101001" },
	{ 0054, "11011110100100000101100" }, { 0065, "10111010001100000110101" },
	{ 0071, "11001111001100000111001" }, { 0072, "11010010011100000111010" },
	{ 0073, "01011100110100000111011" }, { 0074, "11101000111100000111100" },
	{ 0114, "01101011110100001001100" }, { 0115, "11100101011100001001101" },
	{ 0116, "11111000001100001001110" }, { 0125, "00001111011100001010101" },
	{ 0131, "01111010011100001011001" }, { 0132, "01100111001100001011010" },
	{ 0134, "01011101101100001011100" }, { 0143, "01101111010100001100011" },
	{ 0152, "00111101100100001101010" }, { 0155, "10001001101100001101101" },
	{ 0156, "10010100111100001101110" }, { 0162, "11010111100100001110010" },
	{ 0165, "01100011101100001110101" }, { 0172, "00001011111100001111010" },
	{ 0174, "00110001011100001111100" }, { 0205, "11011101001100010000101" },
	{ 0223, "11010001110100010010011" }, { 0226, "11110110000100010010110" },
	{ 0243, "10001011011100010100011" }, { 0244, "00111111010100010100100" },
	{ 0245, "10110001111100010100101" }, { 0251, "11000100111100010101001" },
	{ 0261, "00101110111100010110001" }, { 0263, "10111101000100010110011" },
	{ 0265, "10000111100100010110101" }, { 0271, "11110010100100010111001" },
	{ 0306, "00011001111100011000110" }, { 0311, "01110001101100011001001" },
	{ 0315, "11011000110100011001101" }, { 0331, "01000111110100011011001" },
	{ 0343, "01010010111100011100011" }, { 0346, "01110101001100011100110" },
	{ 0351, "00011101011100011101001" }, { 0364, "11010000101100011110100" },
	{ 0365, "01011110000100011110101" }, { 0371, "00101011000100011111001" },
	{ 0411, "11101110110100100001001" }, { 0412, "11110011100100100001010" },
	{ 0413, "01111101001100100001011" }, { 0423, "10010111001100100010011" },
	{ 0431, "11011000101100100011001" }, { 0432, "11000101111100100011010" },
	{ 0445, "11110111000100100100101" }, { 0464, "01001111110100100110100" },
	{ 0465, "11000001011100100110101" }, { 0466, "11011100001100100110110" },
	{ 0503, "01111000110100101000011" }, { 0506, "01011111000100101000110" },
	{ 0516, "10000011011100101001110" }, { 0532, "00011100011100101011010" },
	{ 0546, "00110011110100101100110" }, { 0565, "00011000111100101110101" },
	{ 0606, "10111011001100110000110" }, { 0612, "11001110001100110001010" },
	{ 0624, "00011110101100110010100" }, { 0627, "00000011111100110010111" },
	{ 0631, "11100101000100110011001" }, { 0632, "11111000010100110011010" },
	{ 0654, "10011000011100110101100" }, { 0662, "01001000111100110110010" },
	{ 0664, "01110010011100110110100" }, { 0703, "01000101011100111000011" },
	{ 0712, "00010111101100111001010" }, { 0723, "01110011000100111010011" },
	{ 0731, "00111100100100111011001" }, { 0732, "00100001110100111011010" },
	{ 0734, "00011011010100111011100" }, { 0743, "00101001101100111100011" },
	{ 0754, "01000001111100111101100" },
};

#define RATE	8000.0

/* frequency of a tone by its phase slope (Hz), its amplitude, its THD (the rest over it) */
static void tone_measure(const double *x, int n, double f0, double *f, double *amp, double *thd)
{
	double tot = 0.0, blk = 400;	/* 50 ms blocks */
	int nb = (int)(n / blk), b, i;
	double ph[1024], re = 0.0, im = 0.0;

	for (b = 0; b < nb && b < 1024; b++) {
		double br = 0.0, bi = 0.0;

		for (i = 0; i < blk; i++) {
			int k = b * blk + i;

			br += x[k] * cos(2.0 * M_PI * f0 * k / RATE);
			bi -= x[k] * sin(2.0 * M_PI * f0 * k / RATE);
		}
		ph[b] = atan2(bi, br);
		re += br;
		im += bi;
	}
	/* the slope of the unwrapped phase */
	double sx = 0, sy = 0, sxx = 0, sxy = 0;
	for (b = 0; b < nb; b++) {
		double y = ph[b];
		while (b && y - ph[b - 1] > M_PI) y -= 2 * M_PI;
		while (b && y - ph[b - 1] < -M_PI) y += 2 * M_PI;
		ph[b] = y;
		sx += b; sy += y; sxx += (double)b * b; sxy += b * y;
	}
	double slope = (nb * sxy - sx * sy) / (nb * sxx - sx * sx);
	*f = f0 + slope / (2.0 * M_PI) * RATE / blk;
	*amp = 2.0 * sqrt(re * re + im * im) / (nb * blk);
	for (i = 0; i < nb * blk; i++)
		tot += x[i] * x[i];
	tot /= nb * blk;
	*thd = sqrt(fmax(tot - *amp * *amp / 2.0, 0.0)) / (*amp / sqrt(2.0));
}

/* an encoder at RATE whose samples are in Hz (rated 1 Hz: amplitude = level_hz) */
static void enc_start(subaud_enc_t *e, int mode, double hz, int burst, int code, int sense, double level)
{
	subaud_enc_cfg_t c;

	subaud_enc_init(e, RATE, 1.0);
	subaud_enc_cfg_defaults(&c, 2500.0);
	c.mode = mode;
	c.ctcss_hz = hz;
	c.burst = burst;
	c.dcs_code = code;
	c.dcs_sense = sense;
	c.level_hz = level;
	subaud_enc_apply(e, &c);
}

static int bit_at(const double *x, int k)
{
	return x[(int)((k + 0.75) / SUBAUD_DCS_RATE * RATE)] > 0.0;
}

static int silent(const double *x, int n)
{
	for (int i = 0; i < n; i++)
		if (x[i] != 0.0)
			return 0;
	return 1;
}

int main(void)
{
	char what[200], note[200], txt[32];
	int i, k, n = (int)(4.0 * RATE);
	double *x = calloc(n, sizeof(*x));
	subaud_enc_t e;
	subaud_enc_cfg_t c;
	subaud_enc_status_t s;

	printf("DCS code words (Table 4):\n");
	{
		int ok = 1;

		for (i = 0; i < SUBAUD_DCS_NUM; i++) {
			uint32_t w = subaud_dcs_word(table4[i].code);

			for (k = 0; k < 23; k++)
				if (((w >> (22 - k)) & 1) != (uint32_t)(table4[i].bits[k] - '0'))
					ok = 0;
			if (subaud_dcs[i] != table4[i].code)
				ok = 0;
		}
		check(ok, "all 83 words as the standard prints them, the code list the same");
	}

	printf("CTCSS tones (Table 2), levels (Tables 3, 5, 75):\n");
	check(SUBAUD_CTCSS_NUM == 39 && subaud_ctcss[0] == 67.0 && subaud_ctcss[38] == 250.3, "39 tones, 67.0 .. 250.3 Hz");
	check(subaud_ctcss_index(100.0) == 12 && subaud_ctcss_index(159.8) < 0, "100.0 is one, 159.8 (not in Table 2) is not");
	{
		double lo, hi;

		check(subaud_std_level(2500, &lo, &hi) == 350 && lo == 350 && hi == 600, "2.5 kHz: 350 Hz (350 - 600)");
		check(subaud_std_level(5000, &lo, &hi) == 500 && lo == 500 && hi == 1000, "5 kHz: 500 Hz (500 - 1000)");
	}

	printf("The settings table and its range policies:\n");
	{
		const setting_t *st;
		int rc;

		subaud_enc_cfg_defaults(&c, 2500.0);
		check(c.mode == SUBAUD_OFF && c.ctcss_hz == 67.0 && c.burst == SUBAUD_BURST_180 && c.dcs_code == 0023 && c.level_hz == 350.0,
		      "defaults: off, 67.0 Hz, burst 180, DCS 023, the level of 2.5 kHz (350 Hz)");
		st = setting_find(subaud_enc_settings, "ctcss");
		rc = setting_parse(st, &c, "88.5", note, sizeof(note));
		check(rc == 0 && c.ctcss_hz == 88.5 && !note[0], "ctcss 88.5: taken, no notice");
		rc = setting_parse(st, &c, "159.8", note, sizeof(note));
		snprintf(what, sizeof(what), "ctcss 159.8 (not in Table 2): warn policy, taken (\"%.60s\")", note);
		check(rc == 0 && c.ctcss_hz == 159.8 && note[0], what);
		rc = setting_parse(st, &c, "40", note, sizeof(note));
		check(rc == 0 && note[0], "ctcss 40 (below 60): warned, taken; check() refuses it");
		check(subaud_enc_cfg_check(&c, NULL) < 0, "... cfg_check: refused (out of the encoder's 60 .. 260 Hz)");
		c.ctcss_hz = 88.5;
		rc = setting_parse(setting_find(subaud_enc_settings, "level"), &c, "3000", note, sizeof(note));
		check(rc == -ERANGE && c.level_hz == 350.0, "level 3000: refuse policy, -ERANGE, the field unchanged");
		rc = setting_parse(setting_find(subaud_enc_settings, "dcs"), &c, "754", note, sizeof(note));
		setting_format(setting_find(subaud_enc_settings, "dcs"), &c, txt, sizeof(txt));
		check(rc == 0 && c.dcs_code == 0754 && !strcmp(txt, "754"), "dcs 754: octal in, octal out");
		rc = setting_parse(setting_find(subaud_enc_settings, "dcs"), &c, "089", note, sizeof(note));
		check(rc == -EINVAL, "dcs 089: not octal, -EINVAL");
		rc = setting_parse(setting_find(subaud_enc_settings, "mode"), &c, "DCS", note, sizeof(note));
		check(rc == 0 && c.mode == SUBAUD_DCS, "mode DCS (any case): the enum");
		rc = setting_parse(setting_find(subaud_enc_settings, "mode"), &c, "tone", note, sizeof(note));
		check(rc == -EINVAL, "mode tone: not a choice, -EINVAL");
	}

	printf("CTCSS encoder (3.4.12: +-0.3 %%, 3.4.13: < 5 %%):\n");
	{
		int ok_f = 1, ok_d = 1;
		double worst_f = 0.0, worst_d = 0.0;

		for (i = 0; i < SUBAUD_CTCSS_NUM; i++) {
			double f, a, thd;

			enc_start(&e, SUBAUD_CTCSS, subaud_ctcss[i], SUBAUD_BURST_180, 0023, 0, 0.14);
			memset(x, 0, n * sizeof(*x));
			subaud_enc_add(&e, x, n);
			tone_measure(x, n, subaud_ctcss[i], &f, &a, &thd);
			if (fabs(f / subaud_ctcss[i] - 1.0) > 0.003 || fabs(a - 0.14) > 0.002)
				ok_f = 0;
			if (thd > 0.05)
				ok_d = 0;
			worst_f = fmax(worst_f, fabs(f / subaud_ctcss[i] - 1.0));
			worst_d = fmax(worst_d, thd);
		}
		snprintf(what, sizeof(what), "all 39 tones: frequency within %.5f %%, level right", worst_f * 100.0);
		check(ok_f, what);
		snprintf(what, sizeof(what), "distortion at most %.3f %%", worst_d * 100.0);
		check(ok_d, what);
	}

	printf("CTCSS: a new tone while running (apply), the reverse burst (action):\n");
	{
		double maxstep = 0.0, len;
		int last = 0;

		enc_start(&e, SUBAUD_CTCSS, 100.0, SUBAUD_BURST_180, 0023, 0, 1.0);
		memset(x, 0, n * sizeof(*x));
		subaud_enc_add(&e, x, 1234);
		subaud_enc_get_cfg(&e, &c);
		c.ctcss_hz = 250.3;
		subaud_enc_apply(&e, &c);
		subaud_enc_add(&e, x + 1234, 2000);
		for (i = 1; i < 3234; i++)
			maxstep = fmax(maxstep, fabs(x[i] - x[i - 1]));
		snprintf(what, sizeof(what), "100 -> 250.3 Hz mid-way: no step (largest change %.4f, a 250 Hz tone's %.4f)", maxstep,
			 2.0 * M_PI * 250.3 / RATE);
		check(maxstep <= 2.0 * M_PI * 250.3 / RATE * 1.001, what);
		len = subaud_enc_tail(&e);
		memset(x, 0, n * sizeof(*x));
		subaud_enc_add(&e, x, n);
		for (i = 0; i < n; i++)
			if (x[i] != 0.0)
				last = i;
		snprintf(what, sizeof(what), "the burst: %.0f ms, then silence after %.1f ms", len * 1000.0, last / RATE * 1000.0);
		check(fabs(len - 0.150) < 1e-9 && fabs(last / RATE - 0.150) < 0.001, what);
	}

	printf("DCS encoder (1.3.5.5: 134.4 +- 0.4 bit/s, 3.4.15: droop < 30 %%, 1.3.5.6):\n");
	{
		uint32_t w = subaud_dcs_word(0023), w2 = subaud_dcs_word(0754);
		int ok = 1, inv_ok = 1;
		double minrun = 1.0;

		enc_start(&e, SUBAUD_DCS, 67.0, 0, 0023, SUBAUD_SENSE_A, 1.0);
		memset(x, 0, n * sizeof(*x));
		subaud_enc_add(&e, x, n);
		for (k = 0; k < 4 * 23; k++) {
			if (bit_at(x, k) != (int)((w >> (k % 23)) & 1))
				ok = 0;
			minrun = fmin(minrun, fabs(x[(int)((k + 0.75) / SUBAUD_DCS_RATE * RATE)]));
		}
		check(ok, "023: four words sampled at 134.4 bit/s, LSB first: the bits exact");
		snprintf(what, sizeof(what), "level at every bit's end at least %.3f of full (droop %.1f %%)", minrun, (1.0 - minrun) * 100.0);
		check(minrun > 0.7, what);

		enc_start(&e, SUBAUD_DCS, 67.0, 0, 0023, SUBAUD_SENSE_B, 1.0);
		memset(x, 0, n * sizeof(*x));
		subaud_enc_add(&e, x, n);
		for (k = 0; k < 23; k++)
			if (bit_at(x, k) == (int)((w >> k) & 1))
				inv_ok = 0;
		check(inv_ok, "023 sense b (inverted): every bit the other way");

		/* a new code by apply waits for the word's end; get_cfg has it, get_status shows pending */
		enc_start(&e, SUBAUD_DCS, 67.0, 0, 0023, SUBAUD_SENSE_A, 1.0);
		memset(x, 0, n * sizeof(*x));
		subaud_enc_add(&e, x, 500);
		subaud_enc_get_cfg(&e, &c);
		c.dcs_code = 0754;
		subaud_enc_apply(&e, &c);
		subaud_enc_get_cfg(&e, &c);
		subaud_enc_get_status(&e, &s);
		check(c.dcs_code == 0754 && s.dcs_code == 0023 && s.pending, "754 applied mid-word: get_cfg 754 (asked), get_status 023 sending, pending");
		subaud_enc_add(&e, x + 500, n - 500);
		ok = 1;
		for (k = 0; k < 2 * 23; k++)
			if (bit_at(x, k) != (int)((((k < 23) ? w : w2) >> (k % 23)) & 1))
				ok = 0;
		subaud_enc_get_status(&e, &s);
		check(ok && s.dcs_code == 0754 && !s.pending, "023's word ends, 754 starts on the boundary; status follows");

		double len = subaud_enc_tail(&e), f, a, thd;
		int last = 0;

		memset(x, 0, n * sizeof(*x));
		subaud_enc_add(&e, x, n);
		tone_measure(x, (int)(0.15 * RATE), SUBAUD_TURNOFF_HZ, &f, &a, &thd);
		for (i = 0; i < n; i++)
			if (x[i] != 0.0)
				last = i;
		snprintf(what, sizeof(what), "turn-off code: %.2f Hz for %.0f ms (134.4 +- 0.5 Hz, 150 - 200 ms)", f, last / RATE * 1000.0);
		check(fabs(f - 134.4) < 0.5 && len >= 0.150 && len <= 0.200 && fabs(last / RATE - len) < 0.001, what);
	}

	printf("check / apply / status / reset / reset_counters / off:\n");
	{
		const char *bad = NULL;
		unsigned long seq;

		enc_start(&e, SUBAUD_CTCSS, 88.5, SUBAUD_BURST_120, 0023, 0, 0.14);
		subaud_enc_get_cfg(&e, &c);
		c.burst = 7;
		check(subaud_enc_cfg_check(&c, &bad) < 0 && bad && !strcmp(bad, "burst"), "a wrong burst: check names the field");
		check(subaud_enc_apply(&e, &c) < 0, "... apply refuses it");
		subaud_enc_get_cfg(&e, &c);
		check(c.burst == SUBAUD_BURST_120 && c.ctcss_hz == 88.5, "... nothing changed");

		subaud_enc_tail(&e);
		subaud_enc_get_status(&e, &s);
		seq = s.seq;
		check(s.tail == 1 && s.tails == 1, "the tail action: running, counted");
		subaud_enc_reset(&e);
		subaud_enc_get_status(&e, &s);
		subaud_enc_get_cfg(&e, &c);
		memset(x, 0, n * sizeof(*x));
		subaud_enc_add(&e, x, 1000);
		check(s.tail == 0 && s.mode == SUBAUD_CTCSS && c.ctcss_hz == 88.5 && c.burst == SUBAUD_BURST_120 && !silent(x, 1000) && s.tails == 1
		      && s.seq > seq, "reset: the tail gone, the settings kept, sending again; the counter kept; seq moved");
		subaud_enc_reset_counters(&e);
		subaud_enc_get_status(&e, &s);
		subaud_enc_get_cfg(&e, &c);
		check(s.tails == 0 && c.ctcss_hz == 88.5 && s.mode == SUBAUD_CTCSS, "reset_counters: the counter 0, nothing else");

		c.mode = SUBAUD_OFF;
		subaud_enc_apply(&e, &c);
		memset(x, 0, n * sizeof(*x));
		subaud_enc_add(&e, x, 1000);
		subaud_enc_get_cfg(&e, &c);
		check(silent(x, 1000) && c.ctcss_hz == 88.5, "mode off (a value): silent, the tone still in the settings");

		c.mode = SUBAUD_CTCSS;
		c.level_hz = 0.14;
		subaud_enc_apply(&e, &c);
		subaud_enc_get_status(&e, &s);
		check(!s.level_standard, "a level outside the standard's range: status says so");
		subaud_enc_init(&e, RATE, 2500.0);
		subaud_enc_cfg_defaults(&c, 2500.0);
		subaud_enc_apply(&e, &c);
		subaud_enc_get_status(&e, &s);
		check(s.level_standard, "the default level at 2.5 kHz: within the standard");
	}

	free(x);
	printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}
