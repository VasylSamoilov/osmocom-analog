/* gsm_dl_verify - decode a recorded GSM C0 downlink (cf32 or cs16 IQ at a
 * given rate) with osmocom-analog's own FCCH detector and SCH/BCCH decoder,
 * and report, per interval and in total, how many SCH and BCCH blocks were
 * good or bad: a block error rate of the downlink as a third receiver chain
 * sees it (the one that confirms cells in recalibrate).
 *
 *   gsm_dl_verify <file> <rate> [cf32|cs16] [interval s]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include "../../src/libcalibrate/fcch_detect.h"
#include "../../src/libcalibrate/gsm_sch.h"

#define OFFSET_NEAR_HZ	200.0	/* FCCH readings this close to the locked offset move it */
#define OFFSET_FOLLOW	0.1	/* by this share of their difference */
#define OFFSET_FREE_S	2.0	/* s without a good SCH: the lock is given up */

/* liblogging calls this to set the call control library's log category;
 * recalibrate stubs it the same way. Weak: linking libosmocc overrides it */
__attribute__((weak)) void osmo_cc_set_log_cat(int __attribute__((unused)) cc_log_cat) {}
#include "../../src/liblogging/logging.h"


int main(int argc, char **argv)
{
	if (argc < 3) {
		fprintf(stderr, "usage: gsm_dl_verify <file> <rate> [cf32|cs16] [interval s]\n");
		return 1;
	}
	const char *path = argv[1];
	double rate = atof(argv[2]);
	int cs16 = argc > 3 && !strcmp(argv[3], "cs16");
	double interval = argc > 4 ? atof(argv[4]) : 10.0;
	logging_init();
	FILE *f = fopen(path, "rb");
	if (!f) { perror(path); return 1; }
	int chunk = 32768;
	float *iq = malloc(sizeof(float) * 2 * chunk);
	int16_t *s16 = malloc(sizeof(int16_t) * 2 * chunk);
	fcch_detect_t det;
	gsm_sch_t sch;
	/* the frequency offset given to the SCH decoder. It finds the FCCH
	 * tone over a 140-symbol window and needs the offset within ~200 Hz;
	 * the detector's single readings scatter by hundreds of Hz on a weak
	 * or wide (1.92 MS/s RTL-SDR) recording, and a running mean of them
	 * walked 400 Hz off a real cell in 3 s: no SCH attempts any more. So:
	 * the offset locks on the first SCH decoded with it and moves slowly
	 * with the readings near it only; without an SCH for a while it is
	 * free again and takes the latest reading */
	double offset = 0.0, snr = 0.0;
	int fcch_hits = 0, have_offset = 0, locked = 0;
	double o_min = 0.0, o_max = 0.0, last_good_t = 0.0;
	long long pos = 0;
	gsm_cell_ident_t prev;
	double next_report = interval;
	/* the SCH decoder's training residual SNR: the modulation's accuracy as
	 * the receiver sees it (phase noise, distortion, noise together) */
	double snr_sum = 0.0, snr_all = 0.0;
	int snr_n = 0, snr_all_n = 0, good_before = 0;

	memset(&prev, 0, sizeof(prev));
	fcch_detect_init(&det, rate);
	gsm_sch_init(&sch, rate, 1);
	printf("%6s %5s %7s %7s %7s %7s %7s %8s  %s\n", "t(s)", "FCCH", "SCHgood", "SCHbad", "BCCHok", "BCCHbad", "FCCHsnr", "SCHresid", "offset Hz");
	for (;;) {
		int num;
		if (cs16) {
			num = (int)fread(s16, sizeof(int16_t) * 2, chunk, f);
			for (int i = 0; i < 2 * num; i++)
				iq[i] = s16[i] / 32768.0f;
		} else
			num = (int)fread(iq, sizeof(float) * 2, chunk, f);
		if (num <= 0)
			break;
		double o, s;
		if (fcch_detect_process(&det, iq, num, &o, &s)) {
			if (!fcch_hits || o < o_min)
				o_min = o;
			if (!fcch_hits || o > o_max)
				o_max = o;
			fcch_hits++;
			snr = s;
			if (locked && pos / rate - last_good_t > OFFSET_FREE_S)
				locked = 0;	/* lost: search anew */
			if (!locked)
				offset = o;
			else if (fabs(o - offset) < OFFSET_NEAR_HZ)
				offset += OFFSET_FOLLOW * (o - offset);
			have_offset = 1;
		}
		if (have_offset) {
			gsm_sch_process(&sch, iq, num, offset);
			if (sch.ident.sch_good > good_before) {
				locked = 1;
				last_good_t = pos / rate;
				snr_sum += sch.ident.snr_db;
				snr_n++;
				snr_all += sch.ident.snr_db;
				snr_all_n++;
				good_before = sch.ident.sch_good;
			}
		}
		pos += num;
		if (pos / rate >= next_report) {
			gsm_cell_ident_t *id = &sch.ident;
			printf("%6.1f %5d %7d %7d %7d %7d %7.1f %8.1f  %+.0f\n", pos / rate, fcch_hits,
			       id->sch_good - prev.sch_good, id->sch_bad - prev.sch_bad,
			       id->bcch_good - prev.bcch_good, id->bcch_bad - prev.bcch_bad, snr,
			       snr_n ? snr_sum / snr_n : 0.0, offset);
			prev = *id;
			snr_sum = 0.0; snr_n = 0;
			next_report += interval;
		}
	}
	gsm_cell_ident_t *id = &sch.ident;
	printf("total %.1f s: FCCH %d; SCH %d good (%d consistent), %d bad: %.1f %% bad; BCCH %d good, %d bad: %.1f %% bad; BSIC %d; SI1 %d SI2 %d SI3 %d SI4 %d other %d\n",
	       pos / rate, fcch_hits, id->sch_good, id->sch_consistent, id->sch_bad,
	       100.0 * id->sch_bad / (id->sch_good + id->sch_bad + 1e-9),
	       id->bcch_good, id->bcch_bad, 100.0 * id->bcch_bad / (id->bcch_good + id->bcch_bad + 1e-9),
	       id->bsic, id->si_count[0], id->si_count[1], id->si_count[2], id->si_count[3], id->si_count[4]);
	if (fcch_hits)
		printf("FCCH frequency readings %+.0f .. %+.0f Hz, the SCH decoder followed %+.0f Hz\n", o_min, o_max, offset);
	if (snr_all_n)
		printf("SCH training residual SNR, mean over %d good SCH: %.1f dB\n", snr_all_n, snr_all / snr_all_n);
	if (id->timing_points)
		printf("frame timing (the file's clock against the cell): %+.3f +/- %.3f ppm (%d points)\n",
		       id->timing_ppm, id->timing_std_ppm, id->timing_points);
	gsm_sch_exit(&sch);
	fcch_detect_exit(&det);
	fclose(f);
	return 0;
}
