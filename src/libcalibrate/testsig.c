/* A transmitter test signal: the generator and the frame format (testsig.h) */

#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/timex.h>
#include "testsig.h"

const double testsig_tones[TESTSIG_NUM_TONES] = { 100.0, 300.0, 1000.0, 3000.0, 6000.0, 10000.0, 15000.0 };

/* x^7 + x^6 + 1, the register all ones at the start: the chips once */
int testsig_pn_chip(int i)
{
	static int8_t chip[TESTSIG_PN_LEN];
	static int made;

	if (!made) {
		int reg = 0x7f, k;

		for (k = 0; k < TESTSIG_PN_LEN; k++) {
			int out = reg & 1, fb = ((reg >> 0) ^ (reg >> 1)) & 1;

			chip[k] = out ? 1 : -1;
			reg = (reg >> 1) | (fb << 6);
		}
		made = 1;
	}
	i %= TESTSIG_PN_LEN;
	if (i < 0)
		i += TESTSIG_PN_LEN;
	return chip[i];
}

uint16_t testsig_crc16(const uint8_t *bits, int n)
{
	uint16_t crc = 0xffff;
	int i;

	for (i = 0; i < n; i++) {
		int top = ((crc >> 15) & 1) ^ (bits[i] & 1);

		crc <<= 1;
		if (top)
			crc ^= 0x1021;
	}
	return crc;
}

static void put(uint8_t *bits, int *k, uint64_t v, int n)
{
	int i;

	for (i = n - 1; i >= 0; i--)
		bits[(*k)++] = (v >> i) & 1;
}

static uint64_t get(const uint8_t *bits, int *k, int n)
{
	uint64_t v = 0;
	int i;

	for (i = 0; i < n; i++)
		v = (v << 1) | (bits[(*k)++] & 1);
	return v;
}

void testsig_frame_bits(const testsig_frame_t *f, uint8_t *bits)
{
	int k = 0;

	put(bits, &k, (uint64_t)f->version, 8);
	put(bits, &k, (uint64_t)f->number, 8);
	put(bits, &k, f->cycle, 32);
	put(bits, &k, (uint64_t)f->realtime_ns, 64);
	put(bits, &k, (uint32_t)f->ntp_freq, 32);
	put(bits, &k, (uint64_t)(f->ntp_status & 0xffff), 16);
	put(bits, &k, (uint32_t)f->ntp_esterror_us, 32);
	put(bits, &k, testsig_crc16(bits, k), 16);
}

int testsig_frame_parse(const uint8_t *bits, testsig_frame_t *f)
{
	int k = 0;

	if (testsig_crc16(bits, TESTSIG_PAYLOAD_BITS - 16) != (uint16_t)get(bits, &(int){ TESTSIG_PAYLOAD_BITS - 16 }, 16))
		return -1;
	f->version = (int)get(bits, &k, 8);
	f->number = (int)get(bits, &k, 8);
	f->cycle = (uint32_t)get(bits, &k, 32);
	f->realtime_ns = (int64_t)get(bits, &k, 64);
	f->ntp_freq = (int32_t)(uint32_t)get(bits, &k, 32);
	f->ntp_status = (int)get(bits, &k, 16);
	f->ntp_esterror_us = (int32_t)(uint32_t)get(bits, &k, 32);
	return (f->version == TESTSIG_VERSION) ? 0 : -1;
}

void testsig_init(testsig_t *t, double rate)
{
	memset(t, 0, sizeof(*t));
	t->rate = rate;
	t->frame = -1;
}

/* 0 .. 1 over the first and the last TESTSIG_RAMP_S of a part len long */
static double ramp(double x, double len)
{
	double r = 1.0;

	if (x < TESTSIG_RAMP_S)
		r = 0.5 - 0.5 * cos(M_PI * x / TESTSIG_RAMP_S);
	else if (len - x < TESTSIG_RAMP_S)
		r = 0.5 - 0.5 * cos(M_PI * (len - x) / TESTSIG_RAMP_S);
	return (r < 0.0) ? 0.0 : r;
}

/* from the level before to this one over the first TESTSIG_EDGE of a chip or bit */
static double blend(double before, double now, double frac)
{
	if (frac >= TESTSIG_EDGE)
		return now;
	return before + (now - before) * (0.5 - 0.5 * cos(M_PI * frac / TESTSIG_EDGE));
}

/* the frame's bits, its clocks read now (its first sample is being made) */
static void make_frame(testsig_t *t, int number)
{
	testsig_frame_t f;
	struct timespec ts;
	struct timex tx;
	int i, k = 0;

	memset(&f, 0, sizeof(f));
	f.version = TESTSIG_VERSION;
	f.number = number;
	f.cycle = t->cycle;
	clock_gettime(CLOCK_REALTIME, &ts);
	f.realtime_ns = (int64_t)ts.tv_sec * 1000000000 + ts.tv_nsec;
	memset(&tx, 0, sizeof(tx));
	if (ntp_adjtime(&tx) >= 0) {
		f.ntp_freq = (int32_t)tx.freq;
		f.ntp_status = tx.status;
		f.ntp_esterror_us = (int32_t)tx.esterror;
	} else
		f.ntp_status = 0x40;	/* STA_UNSYNC: not known */
	for (i = 0; i < TESTSIG_PREAMBLE_BITS; i++)
		t->bits[k++] = !(i & 1);
	for (i = 31; i >= 0; i--)
		t->bits[k++] = (TESTSIG_SYNC >> i) & 1;
	testsig_frame_bits(&f, t->bits + k);
	t->frame = number;
}

static double sample(testsig_t *t, double tc)
{
	if (tc < TESTSIG_1K_S)
		return 0.0;
	if (tc < TESTSIG_SWEEP_S) {
		double x = tc - TESTSIG_1K_S;

		return TESTSIG_LEVEL * sin(2.0 * M_PI * 1000.0 * x) * ramp(x, TESTSIG_SWEEP_S - TESTSIG_1K_S);
	}
	if (tc < TESTSIG_PN_S) {
		double x = tc - TESTSIG_SWEEP_S;
		int k = (int)(x / TESTSIG_SWEEP_STEP_S);

		if (k >= TESTSIG_NUM_TONES)
			return 0.0;
		x -= k * TESTSIG_SWEEP_STEP_S;
		return TESTSIG_LEVEL * sin(2.0 * M_PI * testsig_tones[k] * x) * ramp(x, TESTSIG_SWEEP_STEP_S);
	}
	if (tc < TESTSIG_PN_END_S) {
		double x = (tc - TESTSIG_PN_S) * TESTSIG_PN_RATE;
		int k = (int)x;
		double before = k ? testsig_pn_chip(k - 1) : 0.0;

		return TESTSIG_PN_LEVEL * blend(before, testsig_pn_chip(k), x - k) * ramp(tc - TESTSIG_PN_S, TESTSIG_PN_END_S - TESTSIG_PN_S);
	}
	if (tc >= TESTSIG_DATA_S) {
		int j = (int)((tc - TESTSIG_DATA_S) / TESTSIG_DATA_STEP_S);
		double x = (tc - TESTSIG_DATA_S - j * TESTSIG_DATA_STEP_S) * TESTSIG_BIT_RATE;
		int k = (int)x;
		double before, now;

		if (j >= TESTSIG_FRAMES || k > TESTSIG_FRAME_BITS)
			return 0.0;
		if (t->frame != j)
			make_frame(t, j);
		before = k ? (t->bits[k - 1] ? 1.0 : -1.0) : 0.0;
		now = (k < TESTSIG_FRAME_BITS) ? (t->bits[k] ? 1.0 : -1.0) : 0.0;
		return TESTSIG_DATA_LEVEL * blend(before, now, x - k);
	}
	return 0.0;
}

void testsig_render(testsig_t *t, float *out, int num)
{
	int i;

	for (i = 0; i < num; i++) {
		double tt = (double)t->n / t->rate;
		uint32_t cycle = (uint32_t)(tt / TESTSIG_CYCLE_S);
		double tc = tt - cycle * TESTSIG_CYCLE_S;

		if (cycle != t->cycle) {
			t->cycle = cycle;
			t->frame = -1;
		}
		out[i] = (float)sample(t, tc);
		t->n++;
	}
}
