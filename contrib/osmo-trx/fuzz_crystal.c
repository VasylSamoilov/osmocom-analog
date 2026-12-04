/* Fuzz libsdr's rpitx crystal follow in simulation: the real rpitx.c,
 * sdr_crystal.c and sdr_follow.c; the DMA, the kernel's NTP state, the clocks
 * and root faked.
 *
 * The world: the Pi's crystal (its true error e, kernel convention: + = slow)
 * drifts (a warm-up, temperature ramps); CLOCK_MONOTONIC_RAW runs on it, NTP
 * keeps CLOCK_REALTIME on UTC within its time error (ms, wandering; now and
 * then a step, lost synchronization). The kernel's frequency is NTP's control
 * loop: like systemd-timesyncd (restarts throw it ppm away, it creeps back)
 * or like chrony (close to the truth, an error estimate; at a long poll its
 * estimate is 8 ms and now and then it slews a bad sample in).
 * Checked, at every write:
 *  - the carrier moves at most at the slew (GSM phones hold their lock)
 *  - the RX turn (SdrDevice's, the same follower) moves at most at the slew
 *  - nothing not finite, the range kept
 * and reported: how far the carrier is from the truth after 4 h (asserted:
 * never worse than holding the PLL's start; close for the worlds that are
 * certain early), when the measurement gets certain, how far the RX turn is
 * from the uplink's true move, what the bursts of a call show
 * at our RX (an AFC model), against following the kernel's frequency.
 * Plus the follower and the crystal measurement alone, with hostile inputs.
 *
 * Replay real points through the measurement (a logger's file, see replay()):
 *   ./fuzz_crystal replay <file> [print every n points]
 *
 * Build (rpitx_sim.c: rpitx.c with its logging include replaced by logstub.h):
 *   sed 's|#include "../liblogging/logging.h"|#include "logstub.h"|' <src>/libsdr/rpitx.c > rpitx_sim.c
 *   gcc -O2 -DHAVE_RPITX -I. -I<src>/libsdr -o fuzz_crystal fuzz_crystal.c rpitx_sim.c \
 *       <src>/libsdr/sdr_follow.c <src>/libsdr/sdr_crystal.c -lm \
 *       -Wl,--wrap=ntp_adjtime,--wrap=geteuid,--wrap=clock_gettime */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/timex.h>
#include <unistd.h>
#include "rpitx.h"
#include "logstub.h"
#include "sdr_follow.h"
#include "sdr_crystal.h"

int log_verbose;
static int sim_certain;		/* rpitx says the measurement is certain */
static unsigned long certain_changes;
void log_line(int level, const char *text)
{
	if (strstr(text, ": certain, the carrier follows")) { sim_certain = 1; certain_changes++; }
	if (strstr(text, "not certain any more")) { sim_certain = 0; certain_changes++; }
	if (log_verbose && level >= LOGL_NOTICE) fprintf(stderr, "  [log] %s", text);
}

static double sim_raw;		/* CLOCK_MONOTONIC(_RAW), s: the crystal's time */
static double sim_utc;		/* true UTC, s */
static double ntp_off;		/* CLOCK_REALTIME - UTC, s */
static double kfreq;		/* the kernel's frequency, ppm */
static int ksync;
static long kest_us;
static double kfreq_slew;	/* chrony slewing an offset in: on top of its frequency */		/* esterror (chrony), 0 (timesyncd) */
static double last_carrier_hz;

int __wrap_ntp_adjtime(struct timex *t) { memset(t, 0, sizeof(*t)); t->freq = (long)llround((kfreq + kfreq_slew) * 65536.0); t->status = ksync ? 0 : STA_UNSYNC; t->esterror = kest_us; return ksync ? TIME_OK : TIME_ERROR; }
uid_t __wrap_geteuid(void) { return 0; }
int __wrap_clock_gettime(clockid_t c, struct timespec *ts)
{
	double v = (c == CLOCK_REALTIME) ? sim_utc + ntp_off : sim_raw;
	ts->tv_sec = (time_t)floor(v);
	ts->tv_nsec = (long)((v - floor(v)) * 1e9);
	return 0;
}
static double dma_ppm;
int rpitx_dma_open(double f, int r, int fifo, int pad) { (void)f; (void)r; (void)fifo; (void)pad; dma_ppm = (ksync && fabs(kfreq) < 200) ? kfreq : 0.0; return 0; }
int rpitx_dma_crosses_boundary(double f, double s, double *b) { (void)f; (void)s; (void)b; return 0; }
double rpitx_dma_ppm(void) { return dma_ppm; }
void rpitx_dma_write(const float *freq, const float *level, int num) { (void)level; last_carrier_hz = freq[num - 1]; }
int rpitx_dma_free(void) { return 20000; }
long rpitx_dma_ran_dry(void) { return 0; }
int rpitx_dma_fifo_size(void) { return 21666; }
int rpitx_dma_started(void) { return 1; }
void rpitx_dma_stop(void) {}
void rpitx_dma_close(void) {}

static double urand(void) { return rand() / (RAND_MAX + 1.0); }
static double nrand(void) { double u = urand() + 1e-12, v = urand(); return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }

#define F_DL	937e6
#define F_UL	892e6
#define SLEW	0.002

static int fails;
#define CHECK(c, ...) do { if (!(c)) { if (fails++ < 20) { printf("FAIL t=%.1f: ", sim_raw); printf(__VA_ARGS__); printf("\n"); } } } while (0)

enum { W_TIMESYNCD, W_CHRONY, W_CHRONY_POLL, W_SAWTOOTH, W_HOSTILE, W_NUM };
static const char *wname[] = { "timesyncd-like (time error ~1 ms, frequency thrown off by restarts)",
			       "chrony-like (time error ~0.1 ms, frequency close, esterror given)",
			       "chrony at poll 1024 (esterror 8 ms, time error ~0.3 ms, now and then a bad sample slewed in: ~1.7 ms in 6 min, back in an hour)",
			       "sawtooth (the kernel's frequency thrown 3-8 ppm off, creeping back 5 % a poll; the time runs at it between polls of 1024 s and is slewed back at each)",
			       "hostile (time steps, lost sync, 5 ms time error, wild frequency, crystal ramps)" };

typedef struct { double max_rate, max_turn, max_err_cert, max_err_kernel, max_burst, max_burst_kernel, t_certain, max_turn_err, certain_time, late_time, max_err_hold, max_worse; unsigned long flaps; int never_certain; } stats_t;

static void scenario(int seed, int world, double hours, stats_t *st)
{
	float iq[128];
	double e, start, t_end, next_poll, drift, prev_hz, prev_t, c0_hz, d0;
	int i;

	srand(seed * 7919 + world);
	sim_raw = 1000.0 + urand() * 1e5;
	sim_utc = 1.8e9 + urand() * 1e6;
	e = (urand() * 2 - 1) * 25.0;
	ntp_off = 0.0;
	ksync = (seed % 5 != 0);
	kfreq = ksync ? ((world == W_CHRONY || world == W_CHRONY_POLL) ? e + 0.02 * nrand() : e + (urand() * 2 - 1) * 8.0) : 0.0;	/* timesyncd: maybe just restarted */
	if (world == W_SAWTOOTH && ksync)
		kfreq = e + (urand() < 0.5 ? 1 : -1) * (3.0 + 5.0 * urand());
	/* some start right, the crystal steady: holding is right, following must not spoil it */
	int steady = (seed % 3 == 0);
	if (steady && ksync)
		kfreq = e;
	double saw_rate = 0.0;
	kest_us = (world == W_CHRONY) ? 300 : (world == W_CHRONY_POLL) ? 8165 : 0;
	sim_certain = 0;
	certain_changes = 0;
	kfreq_slew = 0.0;
	double ev_off = 0.0, ev_amp = 0.0, ev_start = 0.0, next_ev = sim_raw + 3600 + urand() * 7200;
	if (rpitx_open(F_DL, 270833, 0.0, 7) || rpitx_start()) { printf("open failed\n"); exit(1); }
	for (i = 0; i < 64; i++) { iq[2 * i] = 0.5f; iq[2 * i + 1] = 0.0f; }
	start = dma_ppm;
	rpitx_send(iq, 64);
	prev_hz = c0_hz = last_carrier_hz;
	prev_t = sim_raw;
	d0 = start - e;
	t_end = sim_raw + hours * 3600;
	double t0 = sim_raw;
	next_poll = sim_raw + 30;
	drift = 0.0;
	/* SdrDevice's turn, an AFC; the same with the kernel's frequency followed instead (the old way) */
	sdr_follow_t turn, kfollow;
	sdr_follow_init(&turn, 0.0, SLEW, 100.0);
	sdr_follow_init(&kfollow, start, SLEW, 100.0);
	int ref_pending = 1, traffic = 0;
	double d_ref = 0, ref = 0, turn_hz = 0, prev_turn_hz = 0, afc = 0, afc_k = 0, next_afc = 0, traffic_until = 0, next_traffic = sim_raw + urand() * 900;
	double kd0 = d0;

	while (sim_raw < t_end) {
		double dt = (urand() < 0.0005) ? urand() * 3.0 : 0.001 + urand() * 0.03;
		/* the crystal: a warm-up (some), slow temperature, ramps (hostile) */
		double age = sim_raw - t0;
		drift = steady ? 0.0 : (seed % 2 ? 1 : -1) * 0.0015 * exp(-age / 600.0);
		if (world == W_HOSTILE && urand() < 2e-5)
			drift += nrand() * 0.001;
		e += drift * dt + (steady ? 0.0 : 2e-6 * nrand() * sqrt(dt));
		sim_raw += dt;
		sim_utc += dt * (1.0 + e * 1e-6);	/* + = the crystal slow: more UTC passes per raw second */
		/* NTP's time error wanders */
		double sig = (world == W_CHRONY || world == W_SAWTOOTH) ? 0.0001 : (world == W_CHRONY_POLL) ? 0.0003 : (world == W_TIMESYNCD) ? 0.001 : 0.005;
		/* the sawtooth: the time runs at the kernel's frequency, slewed back after each poll */
		if (world == W_SAWTOOTH && ksync) {
			ntp_off += (kfreq - e) * 1e-6 * dt;
			if (saw_rate != 0.0) {
				double step = saw_rate * 1e-6 * dt;
				/* towards 0 only: done once there (or past it) */
				if (ntp_off * saw_rate <= 0.0 || fabs(step) >= fabs(ntp_off)) { ntp_off = (ntp_off * saw_rate <= 0.0) ? ntp_off : 0.0; saw_rate = 0.0; }
				else ntp_off -= step;
			}
		}
		double tau = (world == W_CHRONY_POLL) ? 1000.0 : 300.0;
		ntp_off += (-(ntp_off - ev_off) * dt / tau) + sig * sqrt(2 * dt / tau) * nrand();
		/* chrony at a long poll: a bad sample, slewed in fast (10, 3, 1 ppm, 2 min each), back slowly */
		if (world == W_CHRONY_POLL) {
			double prev_ev = ev_off;
			if (sim_raw >= next_ev) { ev_start = sim_raw; ev_amp = (urand() < 0.5 ? 1 : -1) * (0.8 + 0.6 * urand()); next_ev = sim_raw + 7200 + urand() * 10800; }
			double a = sim_raw - ev_start;
			double rate = (a < 120) ? 10.0 : (a < 240) ? 3.0 : (a < 360) ? 1.0 : 0.0;
			ev_off += ev_amp * rate * 1e-6 * dt;
			if (a >= 360) ev_off -= ev_off * dt / 3600.0;
			ntp_off += ev_off - prev_ev;
			kfreq_slew = (ev_off - prev_ev) / dt * 1e6;
		}
		if (sim_raw >= next_poll) {
			double r = urand();
			next_poll = sim_raw + ((world == W_SAWTOOTH) ? 1024.0 : 32 + urand() * 600);
			if (world == W_SAWTOOTH) {
				/* slew the offset out at 20 ppm; the frequency creeps back */
				saw_rate = (ntp_off > 0 ? 1 : -1) * 20.0;
				kfreq += 0.05 * (e - kfreq);
			}
			if (!ksync && urand() < 0.5)
				ksync = 1;
			if (world == W_SAWTOOTH)
				;
			else if (steady && world != W_HOSTILE)
				kfreq = e + 0.03 * nrand();
			else if (world == W_CHRONY || world == W_CHRONY_POLL)
				kfreq = e + 0.03 * nrand();
			else {
				/* timesyncd: creeps towards the truth; restarts throw it off */
				kfreq += 0.3 * (e - kfreq) + 0.1 * nrand();
				if (r < 0.04)
					kfreq = e + (urand() * 2 - 1) * 8.0;
			}
			if (world == W_HOSTILE) {
				if (r > 0.97) ntp_off += (urand() * 2 - 1) * 0.5;	/* a step */
				else if (r > 0.94) ksync = 0;			/* lost */
				else if (r > 0.92) kfreq = (urand() * 2 - 1) * 400;	/* garbage */
			}
		}
		rpitx_send(iq, 64);
		double hz = last_carrier_hz;
		CHECK(isfinite(hz), "carrier not finite");
		double rate = fabs(hz - prev_hz) / (sim_raw - prev_t);
		CHECK(fabs(hz - prev_hz) <= SLEW * F_DL * 1e-6 * (sim_raw - prev_t) * (1 + 1e-6) + 0.02, "carrier moved %.3f Hz in %.4f s", hz - prev_hz, sim_raw - prev_t);
		if (sim_raw - prev_t > 0.1 && rate > st->max_rate) st->max_rate = rate;
		CHECK(fabs(hz / F_DL * 1e6) <= 30.0 + 1e-6, "carrier %.1f Hz beyond the range", hz);
		double corr = start + hz / F_DL * 1e6;		/* the correction on the air */
		double d = corr - e;				/* the carrier's true error, ppm */
		/* the old way: the kernel's frequency followed */
		if (ksync) sdr_follow_estimate(&kfollow, kfreq, fabs(kfreq) <= 100 && fabs(kfreq - start) <= 30);
		sdr_follow_step(&kfollow, sim_raw);
		double kd = kfollow.now - e;
		/* certain: the error to the truth */
		double est_err;
		int have = (rpitx_tx_freq_error(&est_err) == 0);
		if (sim_raw - t0 > 14400) {
			/* the carrier's error, and what holding the PLL's start would have */
			if (fabs(d) > st->max_err_cert) st->max_err_cert = fabs(d);
			if (fabs(start - e) > st->max_err_hold) st->max_err_hold = fabs(start - e);
			if (fabs(d) - fabs(start - e) > st->max_worse) st->max_worse = fabs(d) - fabs(start - e);
			if (kfollow.have_target && fabs(kd) > st->max_err_kernel) st->max_err_kernel = fabs(kd);
		}
		if (sim_certain && st->t_certain == 0.0) st->t_certain = sim_raw - t0;
		if (sim_raw - t0 > 6 * 3600) {
			st->late_time += sim_raw - prev_t;
			if (sim_certain) st->certain_time += sim_raw - prev_t;
		}
		/* SdrDevice: the RX turn by the changes of our TX's error */
		if (have) {
			if (ref_pending) { ref_pending = 0; ref = est_err; d_ref = d; sdr_follow_init(&turn, 0.0, SLEW, 100.0); }
			sdr_follow_estimate(&turn, est_err - ref, 1);
			turn_hz = sdr_follow_step(&turn, sim_raw) * 1e-6 * F_UL;
		}
		CHECK(fabs(turn_hz - prev_turn_hz) <= SLEW * 1e-6 * F_UL * (sim_raw - prev_t) * (1 + 1e-6) + 0.01, "RX turn moved %.3f Hz in %.4f s", turn_hz - prev_turn_hz, sim_raw - prev_t);
		if (sim_raw - prev_t > 0.1 && fabs(turn_hz - prev_turn_hz) / (sim_raw - prev_t) > st->max_turn) st->max_turn = fabs(turn_hz - prev_turn_hz) / (sim_raw - prev_t);
		prev_turn_hz = turn_hz;
		/* the turn against how far the phones' uplink truly moved since the reference */
		if (!ref_pending && sim_raw - t0 > 4 * 3600 && fabs(turn_hz - (d - d_ref) * 1e-6 * F_UL) > st->max_turn_err)
			st->max_turn_err = fabs(turn_hz - (d - d_ref) * 1e-6 * F_UL);
		/* calls: the bursts at our RX; the AFC */
		double ul = (d - d0) * 1e-6 * F_UL, ul_k = (kd - kd0) * 1e-6 * F_UL;
		if (!traffic && sim_raw >= next_traffic) { traffic = 1; traffic_until = sim_raw + 20 + urand() * 300; next_afc = sim_raw; }
		if (traffic && sim_raw >= traffic_until) { traffic = 0; next_traffic = sim_raw + urand() * 3600; }
		if (traffic && sim_raw >= next_afc) {
			double rb = ul - turn_hz - afc, rk = ul_k - afc_k;
			if (fabs(rb) > st->max_burst) st->max_burst = fabs(rb);
			if (fabs(rk) > st->max_burst_kernel) st->max_burst_kernel = fabs(rk);
			afc += 0.5 * rb; afc_k += 0.5 * rk;
			next_afc = sim_raw + 0.5;
		}
		prev_hz = hz;
		prev_t = sim_raw;
		(void)c0_hz;
	}
	st->flaps = certain_changes;
	rpitx_close();
}

/* the follower alone, hostile inputs */
static void follower_fuzz(int seed)
{
	sdr_follow_t f;
	double t = urand() * 1e6, prev, tprev, lo, hi;

	srand(seed);
	sdr_follow_init(&f, (urand() * 2 - 1) * 50, SLEW, 100.0);
	lo = hi = f.now;
	sdr_follow_step(&f, t);
	prev = f.now; tprev = t;
	for (int i = 0; i < 200000; i++) {
		double r = urand();
		if (r < 0.01) sdr_follow_estimate(&f, NAN, 1);
		else if (r < 0.02) sdr_follow_estimate(&f, INFINITY, 1);
		else if (r < 0.04) sdr_follow_estimate(&f, (urand() * 2 - 1) * 1e6, 1);
		else if (r < 0.06) sdr_follow_estimate(&f, (urand() * 2 - 1) * 1e6, 0);
		else if (r < 0.10) { double e = (urand() * 2 - 1) * 100; sdr_follow_estimate(&f, e, 1); }
		if (f.target < lo) lo = f.target;
		if (f.target > hi) hi = f.target;
		CHECK(isfinite(f.target) && fabs(f.target) <= 100.0 + 50.0, "target %g", f.target);
		double s = urand();
		if (s < 0.01) t -= urand() * 100;		/* backwards */
		else if (s < 0.02) { sdr_follow_step(&f, NAN); continue; }
		else if (s < 0.03) t += urand() * 1e5;	/* a long gap */
		else t += urand() * 0.1;
		sdr_follow_step(&f, t);
		CHECK(isfinite(f.now), "now not finite");
		CHECK(f.now >= lo - 1e-9 && f.now <= hi + 1e-9, "now %g outside %g..%g", f.now, lo, hi);
		/* never faster than the slew since the last forward step */
		if (t > tprev) {
			CHECK(fabs(f.now - prev) <= SLEW * (t - tprev) + 1e-9, "step %g in %g s", f.now - prev, t - tprev);
			prev = f.now; tprev = t;
		} else
			CHECK(f.now == prev, "moved with time backwards");
	}
}

static void crystal_fuzz(int seed)
{
	sdr_crystal_t *c = malloc(sizeof(*c));
	sdr_crystal_fit_t f;
	double raw = urand() * 1e6, rt = 1.7e9;

	srand(seed);
	sdr_crystal_init(c);
	for (int i = 0; i < 5000; i++) {
		double r = urand();
		raw += (r < 0.01) ? -urand() * 100 : (r < 0.02) ? urand() * 1e5 : 10.0 + nrand();
		rt += 10.0 + nrand() * 1e-3 + ((urand() < 0.01) ? (urand() * 2 - 1) * 10 : 0);
		sdr_crystal_add(c, (urand() < 0.005) ? NAN : raw, (urand() < 0.005) ? INFINITY : rt, urand() > 0.02, (urand() < 0.1) ? -1 : urand() * 0.01);
		if (sdr_crystal_get(c, &f) == 0)
			CHECK(isfinite(f.ppm) && isfinite(f.bound) && f.bound >= 0 && f.span > 0 && f.n >= 6, "fit %g +- %g over %g s, %d points", f.ppm, f.bound, f.span, f.n);
	}
	free(c);
}

/* the measurement over real points: a file of lines
 *   raw realtime kernel-freq-ppm esterror-us maxerror-us status state
 * (one every SDR_CRYSTAL_INTERVAL, from a logger on the host) */
static int replay(const char *name, int every)
{
	FILE *fp = fopen(name, "r");
	sdr_crystal_t *c = malloc(sizeof(*c));
	sdr_crystal_fit_t f;
	double raw, rt, freq, t0 = 0.0;
	long est, maxe;
	int status, state, i = 0;
	unsigned long slews = 0, restarts = 0;

	if (!fp) { perror(name); return 1; }
	sdr_crystal_init(c);
	while (fscanf(fp, "%lf %lf %lf %ld %ld %d %d", &raw, &rt, &freq, &est, &maxe, &status, &state) == 7) {
		int synced = (state >= 0 && state != TIME_ERROR && !(status & STA_UNSYNC));

		if (t0 == 0.0) t0 = raw;
		sdr_crystal_add(c, raw, rt, synced, (est > 0 && est < 100000) ? est * 1e-6 : 0.0);
		if (c->slews != slews) { printf("%7.0f s: slewing (kernel %+.3f)\n", raw - t0, freq); slews = c->slews; }
		if (c->restarts != restarts) { printf("%7.0f s: started again\n", raw - t0); restarts = c->restarts; }
		if (++i % every == 0 && sdr_crystal_get(c, &f) == 0)
			printf("%7.0f s: %+.3f +- %.3f ppm (noise %.3f) over %.0f s, %d points, %d segment(s), %d left out; kernel %+.3f, esterror %ld us\n",
			       raw - t0, f.ppm, f.bound, f.noise, f.span, f.n, f.segments, f.left_out, freq, est);
	}
	fclose(fp);
	free(c);
	return 0;
}

int main(int argc, char **argv)
{
	if (argc >= 4 && !strcmp(argv[1], "one")) {
		/* one run, logged: world seed [hours] */
		stats_t st = { 0 };
		log_verbose = 1;
		scenario(atoi(argv[3]), atoi(argv[2]), argc >= 5 ? atof(argv[4]) : 10.0, &st);
		printf("after 4 h the carrier off the truth at most %.3f ppm, holding %.3f; certain after %.2f h; %d failures\n",
		       st.max_err_cert, st.max_err_hold, st.t_certain / 3600, fails);
		return 0;
	}
	if (argc >= 3 && !strcmp(argv[1], "replay"))
		return replay(argv[2], argc >= 4 ? atoi(argv[3]) : 60);
	for (int s = 1; s <= 300; s++)
		follower_fuzz(s);
	printf("follower alone: 300 seeds x 200000 hostile steps, %d failures\n", fails);
	for (int s = 1; s <= 300; s++)
		crystal_fuzz(s);
	printf("crystal measurement alone: 300 seeds x 5000 hostile points, %d failures\n", fails);
	for (int w = 0; w < W_NUM; w++) {
		stats_t all = { 0 };
		int f0 = fails;
		for (int s = 1; s <= 20; s++) {
			stats_t st = { 0 };
			scenario(s, w, 10.0, &st);
			if (st.max_rate > all.max_rate) all.max_rate = st.max_rate;
			if (st.max_turn > all.max_turn) all.max_turn = st.max_turn;
			if (st.max_err_cert > all.max_err_cert) all.max_err_cert = st.max_err_cert;
			if (st.max_err_kernel > all.max_err_kernel) all.max_err_kernel = st.max_err_kernel;
			if (st.max_burst > all.max_burst) all.max_burst = st.max_burst;
			if (st.max_burst_kernel > all.max_burst_kernel) all.max_burst_kernel = st.max_burst_kernel;
			if (st.max_turn_err > all.max_turn_err) all.max_turn_err = st.max_turn_err;
			if (st.t_certain > all.t_certain) all.t_certain = st.t_certain;
			if (st.flaps > all.flaps) all.flaps = st.flaps;
			all.certain_time += st.certain_time;
			all.late_time += st.late_time;
			if (st.max_err_hold > all.max_err_hold) all.max_err_hold = st.max_err_hold;
			if (st.max_worse > all.max_worse) all.max_worse = st.max_worse;
			if (st.t_certain == 0.0) all.never_certain++;
			/* following never makes the carrier worse than holding the PLL's start */
			if (w != W_HOSTILE)
				CHECK(st.max_worse < 0.2, "world %d seed %d: the carrier %.3f ppm further from the truth than holding would be", w, s, st.max_worse);
			if (w == W_SAWTOOTH && s % 5 != 0)
				CHECK(st.max_err_cert < 1.0, "sawtooth seed %d: the carrier %.3f ppm from the truth after 4 h (the kernel's frequency followed?)", s, st.max_err_cert);
			if (s % 3 == 0 && s % 5 != 0 && w != W_HOSTILE)
				CHECK(st.max_err_cert < 0.2, "world %d seed %d (steady, started right): the carrier %.3f ppm from the truth after 4 h", w, s, st.max_err_cert);
			if (w == W_CHRONY || (w == W_TIMESYNCD && s % 5 != 0))
				CHECK(st.max_err_cert < 0.4, "world %d seed %d: the carrier %.3f ppm from the truth after 4 h", w, s, st.max_err_cert);
		}
		printf("%s, 20 x 10 h:\n  carrier rate max %.2f Hz/s, RX turn max %.2f Hz/s; after 4 h the carrier off the truth at most %.3f ppm (%.0f Hz) [holding the start: %.3f ppm; worse than holding by %.3f at most] [following the kernel's frequency: %.3f ppm, %.0f Hz]; bursts of calls at our RX off at most %.0f Hz [%.0f Hz]; the RX turn off the uplink's true move at most %.0f Hz; certain after %.1f h at most (never: %d runs), %.1f %% of the time after 6 h, certainty changed up to %lu times; %d failures\n",
		       wname[w], all.max_rate, all.max_turn, all.max_err_cert, all.max_err_cert * F_DL * 1e-6, all.max_err_hold, all.max_worse, all.max_err_kernel, all.max_err_kernel * F_DL * 1e-6, all.max_burst, all.max_burst_kernel, all.max_turn_err, all.t_certain / 3600, all.never_certain, all.late_time > 0 ? 100 * all.certain_time / all.late_time : 0.0, all.flaps, fails - f0);
	}
	return fails != 0;
}
