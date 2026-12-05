/* gsm_c0_gen - generate a GSM C0 (BCCH carrier) downlink test signal and
 * prove it decodes, for the rpitx TX feasibility bench.
 *
 * Produces a constant-envelope GMSK signal carrying, on timeslot 0 of the
 * 51-frame BCCH multiframe:
 *   - FCCH bursts (all-zero bits -> pure tone at +67708 Hz) on frames 0,10,20,30,40
 *   - SCH bursts (BSIC + frame number, GSM coded) on frames 1,11,21,31,41
 *   - dummy bursts elsewhere, and on timeslots 1..7, so C0 transmits without a gap
 * then feeds the generated IQ back through osmocom-analog's own FCCH detector
 * (libcalibrate/fcch_detect.c) and SCH decoder (libcalibrate/gsm_sch.c) and
 * prints what they recover. If the self-test confirms the cell, the same file
 * is a valid cell for a phone / kalibrate / grgsm / recalibrate off the air.
 *
 * This is a bench signal, not a full BTS: frames are exactly 1250 symbols,
 * bursts are placed at the nominal 156.25-symbol slot offsets, there is no
 * uplink and no real BCCH content (System Information is not filled, so run the
 * self-test and recalibrate with BCCH decoding off; the cell still confirms on
 * FCCH + consistent SCH, which is what step 1 measures).
 *
 * The SCH channel coding here mirrors libcalibrate/gsm_sch.c bit for bit (the
 * rate-1/2 K=5 code G0=1+D^3+D^4, G1=1+D+D^3+D^4; CRC-10 poly 0x175, inverted;
 * the 64-bit extended training sequence; burst layout 3/39/64/39/3).
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "../../src/libcalibrate/fcch_detect.h"
#include "../../src/libcalibrate/gsm_sch.h"

/* liblogging calls this to set the call control library's log category;
 * recalibrate stubs it the same way. Weak: linking libosmocc overrides it */
__attribute__((weak)) void osmo_cc_set_log_cat(int __attribute__((unused)) cc_log_cat) {}

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define GSM_SYM_RATE	(1625000.0 / 6.0)	/* 270833.333 symbols/s */
#define FRAME_SYMS	1250			/* 8 x 156.25 */
#define BURST_BITS	148
#define MF_FRAMES	51

/* ---- osmocore logging stubs: let us link gsm_sch.o / fcch_detect.o without
 * libosmocore. LOGPSRCC calls log_check_level() first; we return 0 (never
 * log), so logp2()/logp_stub() are never actually entered. ---- */
__thread const char *logging_prefix = "";
void *osmo_log_info = NULL;
int log_check_level(int subsys, unsigned int level) { (void)subsys; (void)level; return 0; }
void logp2(int subsys, unsigned int level, const char *file, int line, int cont, const char *fmt, ...)
{ (void)subsys; (void)level; (void)file; (void)line; (void)cont; (void)fmt; }
void logp_stub(const char *file, int line, int cont, const char *fmt, ...)
{ (void)file; (void)line; (void)cont; (void)fmt; }

/* SCH extended training sequence (TS 45.002 5.2.5), same 64 bits as the decoder */
static const uint8_t sch_train[64] = {
	1,0,1,1,1,0,0,1, 0,1,1,0,0,0,1,0, 0,0,0,0,0,1,0,0, 0,0,0,0,1,1,1,1,
	0,0,1,0,1,1,0,1, 0,1,0,0,0,1,0,1, 0,1,1,1,0,1,1,0, 0,0,0,1,1,0,1,1,
};
/* normal burst training sequence 0 (for the dummy bursts) */
static const uint8_t nb_tsc0[26] = {0,0,1,0,0,1,0,1,1,1,0,0,0,0,1,0,0,0,1,0,0,1,0,1,1,1};

/* ---- SCH channel coding, mirror of gsm_sch.c ---- */

/* CRC-10, poly 0x175, remainder inverted (as the decoder's crc_ok with the
 * matching parity). Returns the 10 parity bits in parity[0..9] (MSB first). */
static void crc10(const uint8_t *bits, int n, uint8_t *parity)
{
	uint32_t crc = 0;
	for (int i = 0; i < n; i++) {
		crc ^= (uint32_t)(bits[i] & 1) << 9;
		if (crc & 0x200)
			crc = (crc << 1) ^ 0x175;
		else
			crc <<= 1;
		crc &= 0x3ff;
	}
	crc ^= 0x3ff;
	for (int i = 0; i < 10; i++)
		parity[i] = (crc >> (9 - i)) & 1;
}

/* rate-1/2 K=5 convolutional encode, terminated (4 tail zeros already in in[]).
 * c0 = u ^ s3 ^ s4 ; c1 = u ^ s1 ^ s3 ^ s4 (s = shift register, s1 newest). */
static void conv_encode(const uint8_t *in, int n, uint8_t *out)
{
	int s1 = 0, s2 = 0, s3 = 0, s4 = 0;
	for (int k = 0; k < n; k++) {
		int u = in[k] & 1;
		out[2 * k]     = u ^ s3 ^ s4;
		out[2 * k + 1] = u ^ s1 ^ s3 ^ s4;
		s4 = s3; s3 = s2; s2 = s1; s1 = u;
	}
}

/* Build the 25-bit SCH information word (same bit layout the decoder unpacks)
 * from BSIC and the GSM frame number, pack into u[0..24] (LSB first = u[i]). */
static void sch_info_bits(int bsic, uint32_t fn, uint8_t *u25)
{
	int t1 = fn / 1326;		/* FN div (26*51) */
	int t2 = fn % 26;
	int t3 = fn % 51;
	int t3p = (t3 - 1) / 10;	/* frames 1,11,21,31,41 -> 0..4 */

	uint32_t sb = 0;
	sb |= (uint32_t)(bsic & 0x3f) << 2;		/* bsic at bits 2..7 */
	sb |= (uint32_t)(t2 & 0x1f) << 18;		/* t2 at bits 18..22 */
	sb |= (uint32_t)(t3p & 0x01) << 24;		/* t3p bit0 -> bit24 */
	sb |= (uint32_t)(t3p & 0x06) << 15;		/* t3p bits1,2 -> bits16,17 */
	sb |= (uint32_t)(t1 & 0x01) << 23;		/* t1 bit0 -> bit23 */
	sb |= (uint32_t)((t1 >> 1) & 0xff) << 8;	/* t1 bits1..8 -> bits8..15 */
	sb |= (uint32_t)((t1 >> 9) & 0x03) << 0;	/* t1 bits9,10 -> bits0,1 */

	for (int i = 0; i < 25; i++)
		u25[i] = (sb >> i) & 1;
}

/* ---- burst bit builders (148 channel bits each) ---- */

static void burst_fcch(uint8_t *b)
{
	memset(b, 0, BURST_BITS);		/* all zero -> +67708 Hz tone */
}

static void burst_sch(uint8_t *b, int bsic, uint32_t fn)
{
	uint8_t u[39], parity[10], coded[78];
	sch_info_bits(bsic, fn, u);		/* 25 info bits */
	crc10(u, 25, parity);
	for (int i = 0; i < 10; i++) u[25 + i] = parity[i];
	u[35] = u[36] = u[37] = u[38] = 0;	/* 4 tail bits */
	conv_encode(u, 39, coded);		/* -> 78 coded bits */

	memset(b, 0, BURST_BITS);
	/* 3 tail (0) | 39 coded | 64 training | 39 coded | 3 tail (0) */
	for (int i = 0; i < 39; i++) b[3 + i]   = coded[i];
	for (int i = 0; i < 64; i++) b[42 + i]  = sch_train[i];
	for (int i = 0; i < 39; i++) b[106 + i] = coded[39 + i];
}

static void burst_dummy(uint8_t *b, uint32_t seed)
{
	/* 3 tail | 58 data | 26 TSC0 | 58 data | 3 tail; data = a cheap PRBS so
	 * the envelope stays busy (content is not decoded in step 1). */
	memset(b, 0, BURST_BITS);
	for (int i = 0; i < 58; i++) { seed = seed * 1103515245u + 12345u; b[3 + i]  = (seed >> 16) & 1; }
	for (int i = 0; i < 26; i++) b[61 + i] = nb_tsc0[i];
	for (int i = 0; i < 58; i++) { seed = seed * 1103515245u + 12345u; b[87 + i] = (seed >> 16) & 1; }
}

/* ---- GMSK modulator: Gaussian frequency pulse (BT=0.3), h=0.5 ---- */

static double qfunc(double x) { return 0.5 * erfc(x / sqrt(2.0)); }

int main(int argc, char **argv)
{
	int bsic = 0x3f;			/* NCC 7, BCC 7 */
	double rate = 1083333.0;		/* default 4 samples/symbol, clean reference */
	int mframes = 8;			/* 51-frame multiframes (8 -> ~1.9 s, 40 SCH) */
	const char *out = "gsm_c0";
	double gain = 0.95;
	int invert = 0;				/* flip modulation sense if the self-test needs it */
	int verify = 1;
	int decode_os = 1;			/* self-test oversample (ZOH on frequency, as rpitx emits) */
	double bt = 0.3;

	for (int i = 1; i < argc; i++) {
		if (!strcmp(argv[i], "--bsic") && i + 1 < argc) bsic = (int)strtol(argv[++i], NULL, 0) & 0x3f;
		else if (!strcmp(argv[i], "--rate") && i + 1 < argc) rate = atof(argv[++i]);
		else if (!strcmp(argv[i], "--mframes") && i + 1 < argc) mframes = atoi(argv[++i]);
		else if (!strcmp(argv[i], "--out") && i + 1 < argc) out = argv[++i];
		else if (!strcmp(argv[i], "--gain") && i + 1 < argc) gain = atof(argv[++i]);
		else if (!strcmp(argv[i], "--invert")) invert = 1;
		else if (!strcmp(argv[i], "--decode-os") && i + 1 < argc) decode_os = atoi(argv[++i]);
		else if (!strcmp(argv[i], "--no-verify")) verify = 0;
		else {
			fprintf(stderr,
			    "usage: %s [--bsic N] [--rate Hz] [--mframes N] [--out base] [--gain g] [--invert] [--no-verify]\n"
			    "  default: rate %.0f (%.2f sps), bsic 0x%02x, %d multiframes\n"
			    "  writes <base>.cf32 (GNU Radio fc32) and <base>.cu8 (RTL u8), then self-tests.\n",
			    argv[0], rate, rate / GSM_SYM_RATE, bsic, mframes);
			return 1;
		}
	}

	double sps = rate / GSM_SYM_RATE;
	int total_syms = mframes * MF_FRAMES * FRAME_SYMS;
	long nsamp = (long)llround((double)total_syms * sps);

	fprintf(stderr, "GSM C0: rate %.3f Hz, %.4f sps, BSIC 0x%02x (NCC %d BCC %d), %d multiframes, %ld samples (%.3f s)\n",
	    rate, sps, bsic, (bsic >> 3) & 7, bsic & 7, mframes, nsamp, nsamp / rate);

	/* 1) build the whole symbol stream (one bit per symbol, +1/-1 later) */
	uint8_t *sym = calloc(total_syms, 1);
	uint8_t burst[BURST_BITS];
	if (!sym) { fprintf(stderr, "oom\n"); return 1; }

	for (int f = 0; f < mframes * MF_FRAMES; f++) {
		int fn51 = f % MF_FRAMES;
		int frame0 = f * FRAME_SYMS;
		for (int ts = 0; ts < 8; ts++) {
			int off = frame0 + (int)lround(ts * 156.25);
			if (ts == 0 && (fn51 % 10) == 0 && fn51 <= 40)
				burst_fcch(burst);
			else if (ts == 0 && (fn51 % 10) == 1 && fn51 <= 41)
				burst_sch(burst, bsic, (uint32_t)f);
			else
				burst_dummy(burst, (uint32_t)(f * 8 + ts) + 1u);
			for (int i = 0; i < BURST_BITS; i++)
				if (off + i < total_syms)
					sym[off + i] = burst[i];
		}
	}

	/* 2) Gaussian frequency pulse, +-3 symbols, normalised so each symbol
	 * contributes 0.5 cycle of 2*pi*h = pi/2 phase (h = 0.5). */
	int span = 3;
	int W = 2 * span * (int)lround(sps) + 1;
	int Wc = W / 2;
	double *gp = malloc(sizeof(double) * W);
	double gsum = 0.0;
	for (int k = 0; k < W; k++) {
		double t = (double)(k - Wc) / sps;	/* in symbol periods */
		gp[k] = qfunc(2.0 * M_PI * bt * (t - 0.5) / sqrt(log(2.0)))
		      - qfunc(2.0 * M_PI * bt * (t + 0.5) / sqrt(log(2.0)));
		gsum += gp[k];
	}
	for (int k = 0; k < W; k++) gp[k] *= 0.5 / gsum;	/* sum = 0.5 */

	/* 3) instantaneous phase increment, then IQ */
	double *dphi = calloc(nsamp, sizeof(double));
	if (!dphi) { fprintf(stderr, "oom\n"); return 1; }
	/* GSM differential precoding: the linear (Laurent) GMSK symbol the
	 * decoder recovers is the running product of the modulating symbols,
	 * so transmit a_i = s_i * s_(i-1) to make it recover the burst bit s_i
	 * (s = bit 0 -> +1). All-zero (FCCH) still gives a_i = +1 -> +67.7 kHz. */
	double s_prev = 1.0;
	for (int i = 0; i < total_syms; i++) {
		double s_cur = sym[i] ? -1.0 : 1.0;
		double a = s_cur * s_prev;		/* differential modulating symbol */
		s_prev = s_cur;
		if (invert) a = -a;
		long c = llround((double)i * sps);	/* pulse centre sample */
		for (int k = 0; k < W; k++) {
			long n = c + (k - Wc);
			if (n >= 0 && n < nsamp)
				dphi[n] += M_PI * a * gp[k];	/* 2*pi*h = pi */
		}
	}

	float *iq = malloc(sizeof(float) * 2 * nsamp);
	if (!iq) { fprintf(stderr, "oom\n"); return 1; }
	double phi = 0.0;
	for (long n = 0; n < nsamp; n++) {
		phi += dphi[n];
		iq[2 * n]     = (float)(gain * cos(phi));
		iq[2 * n + 1] = (float)(gain * sin(phi));
	}

	/* 4) write cf32 and cu8 */
	char path[512];
	snprintf(path, sizeof(path), "%s.cf32", out);
	FILE *fp = fopen(path, "wb");
	if (!fp) { perror(path); return 1; }
	fwrite(iq, sizeof(float), 2 * nsamp, fp);
	fclose(fp);

	snprintf(path, sizeof(path), "%s.cu8", out);
	fp = fopen(path, "wb");
	if (!fp) { perror(path); return 1; }
	uint8_t *u8 = malloc(2 * nsamp);
	for (long n = 0; n < 2 * nsamp; n++) {
		double v = iq[n] * 127.0 + 127.5;
		if (v < 0)
			v = 0;
		if (v > 255)
			v = 255;
		u8[n] = (uint8_t)v;
	}
	fwrite(u8, 1, 2 * nsamp, fp);
	fclose(fp);
	free(u8);
	fprintf(stderr, "wrote %s.cf32 and %s.cu8 (raw sample rate %.3f Hz)\n", out, out, rate);

	/* 5) self-test: FCCH detect + SCH decode through the real decoders.
	 * With --decode-os M > 1, build the buffer rpitx would actually put on
	 * air: one frequency held per TX sample (zero-order hold), oversampled
	 * M times, decoded at rate*M. This predicts on-air decode when the TX
	 * rate is at or below the GSM symbol rate (rpitx cannot go faster). */
	if (verify) {
		fcch_detect_t det;
		gsm_sch_t sch;
		double offset = 0.0, snr = 0.0;
		int fcch_hits = 0;
		float *diq = iq;
		long dn_s = nsamp;
		double drate = rate;

		if (decode_os > 1) {
			drate = rate * decode_os;
			dn_s = nsamp * decode_os;
			diq = malloc(sizeof(float) * 2 * dn_s);
			double p = 0.0;
			for (long n = 0; n < nsamp; n++) {
				double step = dphi[n] / decode_os;	/* same freq, finer grid */
				for (int m = 0; m < decode_os; m++) {
					p += step;
					long o = (n * decode_os + m);
					diq[2 * o]     = (float)(gain * cos(p));
					diq[2 * o + 1] = (float)(gain * sin(p));
				}
			}
			fprintf(stderr, "(self-test on the on-air staircase: TX rate %.0f, decode %.0f, %.3f TX sps)\n",
			    rate, drate, rate / GSM_SYM_RATE);
		}

		fcch_detect_init(&det, drate);
		int chunk = 32768;
		for (long n = 0; n < dn_s; n += chunk) {
			int num = (n + chunk <= dn_s) ? chunk : (int)(dn_s - n);
			double o, s;
			if (fcch_detect_process(&det, diq + 2 * n, num, &o, &s)) {
				if (!fcch_hits) { offset = o; snr = s; }
				fcch_hits++;
			}
		}
		fprintf(stderr, "\n--- self-test ---\n");
		fprintf(stderr, "FCCH: %d detection(s), first offset %+.1f Hz, SNR %.1f dB\n",
		    fcch_hits, offset, snr);

		gsm_sch_init(&sch, drate, 0);		/* BCCH decode off (no SI filled) */
		int good = 0;
		for (long n = 0; n < dn_s; n += chunk) {
			int num = (n + chunk <= dn_s) ? chunk : (int)(dn_s - n);
			good += gsm_sch_process(&sch, diq + 2 * n, num, offset);
		}
		gsm_cell_ident_t *id = &sch.ident;
		fprintf(stderr, "SCH:  %d good, %d consistent, %d bad; BSIC %d (NCC %d BCC %d), last FN %u\n",
		    id->sch_good, id->sch_consistent, id->sch_bad,
		    id->bsic, (id->bsic >> 3) & 7, id->bsic & 7, id->fn);
		if (id->timing_points)
			fprintf(stderr, "      frame-timing clock %+.2f +/- %.2f ppm (%d points)\n",
			    id->timing_ppm, id->timing_std_ppm, id->timing_points);
		int confirmed = gsm_sch_confirmed(&sch);
		fprintf(stderr, "CELL CONFIRMED: %s%s\n", confirmed ? "YES" : "NO",
		    (confirmed && id->bsic == bsic) ? " (BSIC matches)" :
		    (confirmed ? " (BSIC MISMATCH!)" : (fcch_hits && !good ? " - FCCH ok, SCH not decoding: try --invert" : "")));
		gsm_sch_exit(&sch);
		fcch_detect_exit(&det);

		if (diq != iq) free(diq);
		free(iq); free(dphi); free(gp); free(sym);
		return confirmed ? 0 : 2;
	}

	free(iq); free(dphi); free(gp); free(sym);
	return 0;
}
