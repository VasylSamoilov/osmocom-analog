/* The clock monitor's drift fits and carrier trim decision, offline: synthetic series and
 * recorded ones (the NTP yardstick of a PC, the monitor's --sdr-clock-log).
 *
 * test_clock_drift                       synthetic cases (exit 1 on a failed check)
 * test_clock_drift --ntp <file>          the same with a recorded NTP series as UTC's error
 *                                        (columns: raw, realtime - raw, ...; ntp_rec.py)
 * test_clock_drift --replay <file> [static_ppm]   a --sdr-clock-log through the decision
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "../libmobile/clock_drift.h"

static int failed;

static void check(int ok, const char *what)
{
	printf("  %s: %s\n", ok ? "ok  " : "FAIL", what);
	if (!ok)
		failed++;
}

/* deterministic noise */
static unsigned long long rng = 88172645463325252ULL;

static double uniform(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 7;
	rng ^= rng << 17;
	return (rng >> 11) * (1.0 / 9007199254740992.0);
}

static double gauss(void)
{
	double u = uniform(), v = uniform();

	if (u < 1e-300)
		u = 1e-300;
	return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}

/* a recorded NTP error: realtime - raw with its line taken out (what is left is NTP's wander and
 * the PC crystal's: more than NTP's alone, so a harder test) */
static int ntp_n;
static double *ntp_t, *ntp_e;

static int load_ntp(const char *path)
{
	FILE *f = fopen(path, "r");
	char line[512];
	double t, d, mx = 0, my = 0, sxx = 0, sxy = 0, a;
	int i, cap = 0, synced;

	if (!f)
		return -1;
	while (fgets(line, sizeof(line), f)) {
		int st, status, est;
		double freq, unc;

		if (sscanf(line, "%lf %lf %d %d %d %lf %d %lf", &t, &d, &st, &status, &est, &freq, &synced, &unc) < 7 || !synced)
			continue;
		if (ntp_n == cap) {
			cap = cap ? cap * 2 : 1024;
			ntp_t = realloc(ntp_t, cap * sizeof(double));
			ntp_e = realloc(ntp_e, cap * sizeof(double));
		}
		ntp_t[ntp_n] = t;
		ntp_e[ntp_n++] = d;
	}
	fclose(f);
	if (ntp_n < 10)
		return -1;
	for (i = 0; i < ntp_n; i++) {
		mx += ntp_t[i] - ntp_t[0];
		my += ntp_e[i] - ntp_e[0];
	}
	mx /= ntp_n;
	my /= ntp_n;
	for (i = 0; i < ntp_n; i++) {
		sxx += (ntp_t[i] - ntp_t[0] - mx) * (ntp_t[i] - ntp_t[0] - mx);
		sxy += (ntp_t[i] - ntp_t[0] - mx) * (ntp_e[i] - ntp_e[0] - my);
	}
	a = sxy / sxx;
	d = ntp_e[0];
	for (i = 0; i < ntp_n; i++)
		ntp_e[i] = (ntp_e[i] - d - my) - a * (ntp_t[i] - ntp_t[0] - mx);
	printf("NTP series: %d points over %.1f h, line %+.3f ppm (the PC crystal against NTP), wander after it: ", ntp_n, (ntp_t[ntp_n - 1] - ntp_t[0]) / 3600.0, a * 1e6);
	for (i = 0, mx = 0, my = 0; i < ntp_n; i++) {
		mx += ntp_e[i] * ntp_e[i];
		if (fabs(ntp_e[i]) > my)
			my = fabs(ntp_e[i]);
	}
	printf("rms %.3f ms, peak %.3f ms\n", sqrt(mx / ntp_n) * 1e3, my * 1e3);
	return 0;
}

/* the recorded error at t (s from the start), the series repeated (each lap shifted to join) */
static double ntp_recorded(double t)
{
	double span = ntp_t[ntp_n - 1] - ntp_t[0], x;
	int lap, i;

	lap = (int)floor(t / span);
	x = t - lap * span + ntp_t[0];
	for (i = 1; i < ntp_n - 1 && ntp_t[i] < x; i++);
	return ntp_e[i] - ((lap & 1) ? ntp_e[ntp_n - 1] - ntp_e[0] : 0.0);
}

typedef struct sim {
	const char	*name;
	double		hours;
	double		rate_ppm;	/* the device clock against true time (-4.4: 4.4 ppm slow) */
	double		rate_change_ppm;/* plus this, linear over the run (temperature) */
	double		kink_h;		/* from then on rate_kink_ppm instead (0: none) */
	double		rate_kink_ppm;
	double		static_ppm;	/* --sdr-ppm */
	double		ntp_amp_ms;	/* synthetic NTP wander: a 34 min swing of this size ... */
	double		ntp_white_ms;	/* ... and white noise */
	double		ntp_ramp_ms;	/* NTP's error from -this to +this over the run (the worst
					 * for the bound: a false rate of 2 eps / span) */
	int		recorded_ntp;	/* the recorded series instead */
	double		unsync_from_h, unsync_to_h;	/* NTP lost in between */
	double		step_at_h;	/* NTP steps the clock by 100 ms */
	double		jump_at_h;	/* the device time jumps by 1 s */
	double		eps;		/* NTP's error as the monitor assumes it, s */
	/* results */
	int		steps, reversals;
	double		first_step_h, applied, worst_overshoot, final_error;
	double		max_step;
	unsigned long	utc_restarts, device_restarts;
	/* the grid re-lock (ERMES): how late the grid is against true time, ms (+: late) */
	double		grid_max_ms, grid_max_after_ms, grid_end_ms, grid_past0_ms, grid_within_h;
} sim_t;

static clock_drift_t cd;

static void run(sim_t *s)
{
	clock_trim_t tr;
	clock_grid_t g;
	clock_fit_t utc;
	double t, dev = 0.0, samples = 0.0, last = 0.0, rate = s->rate_ppm, err, step, truth, late;
	int ntp, have_fit;

	clock_drift_init(&cd);
	clock_trim_init(&tr);
	clock_grid_init(&g, -s->static_ppm * 1e-6);
	s->steps = s->reversals = 0;
	s->first_step_h = -1.0;
	s->worst_overshoot = 0.0;
	s->max_step = 0.0;
	s->grid_max_ms = s->grid_max_after_ms = s->grid_past0_ms = 0.0;
	s->grid_within_h = -1.0;
	for (t = 0.0; t <= s->hours * 3600.0; t += 10.0) {
		rate = s->rate_ppm + s->rate_change_ppm * t / (s->hours * 3600.0);
		if (s->kink_h > 0.0 && t >= s->kink_h * 3600.0)
			rate = s->rate_kink_ppm;
		dev += (t - last) * (1.0 + rate * 1e-6);
		samples += (t - last) * (1.0 + rate * 1e-6);	/* the sample clock: no jump */
		last = t;
		if (s->jump_at_h > 0.0 && fabs(t - s->jump_at_h * 3600.0) < 5.0)
			dev += 1.0;
		/* the raw clock: the PC crystal 45 ppm fast; UTC: true time plus NTP's error */
		if (s->recorded_ntp)
			err = ntp_recorded(t);
		else
			err = s->ntp_amp_ms * 1e-3 * sin(2.0 * M_PI * t / 2048.0) + s->ntp_white_ms * 1e-3 * gauss();
		err += s->ntp_ramp_ms * 1e-3 * (2.0 * t / (s->hours * 3600.0) - 1.0);
		if (s->step_at_h > 0.0 && t >= s->step_at_h * 3600.0)
			err += 0.1;
		ntp = !(t >= s->unsync_from_h * 3600.0 && t < s->unsync_to_h * 3600.0);
		clock_drift_add(&cd, 1000.0 + t * (1.0 + 45e-6), 5000.0 + dev + 17e-6 * gauss(), 1.8e9 + t + err, ntp, s->eps);
		have_fit = (clock_drift_fit_utc(&cd, &utc) == 0);
		/* the grid: set at t = 0, counted in samples (late when the clock is slow), moved by
		 * the re-lock; one decision per point, 10 s of batches */
		clock_grid_decide(&g, have_fit ? &utc : NULL, -s->static_ppm * 1e-6, t, 10.0);
		late = ((t - samples) - g.applied) * 1e3;
		if (fabs(late) > s->grid_max_ms)
			s->grid_max_ms = fabs(late);
		if (t >= 3600.0 && fabs(late) > s->grid_max_after_ms)
			s->grid_max_after_ms = fabs(late);
		if (t > 0.0 && (late > 0.0) != (rate < 0.0) && fabs(late) > s->grid_past0_ms)
			s->grid_past0_ms = fabs(late);	/* past UTC, against the clock's side */
		if (fabs(late) <= 2.0) {
			if (s->grid_within_h < 0.0)
				s->grid_within_h = t / 3600.0;
		} else
			s->grid_within_h = -1.0;
		s->grid_end_ms = late;
		if (!have_fit)
			continue;
		step = clock_trim_decide(&tr, &utc, s->static_ppm, t);
		if (step == 0.0)
			continue;
		if (s->first_step_h < 0.0)
			s->first_step_h = t / 3600.0;
		if (fabs(step) > s->max_step)
			s->max_step = fabs(step);
		/* the carrier's true error after the step, and how far past 0 it went */
		truth = rate + s->static_ppm + tr.applied;
		if ((step > 0.0 && truth > s->worst_overshoot) || (step < 0.0 && -truth > s->worst_overshoot))
			s->worst_overshoot = fabs(truth);
	}
	s->steps = tr.steps;
	s->reversals = tr.reversals;
	s->applied = tr.applied;
	s->final_error = rate + s->static_ppm + tr.applied;
	s->utc_restarts = cd.utc_restarts;
	s->device_restarts = cd.device_restarts;
	printf("%s: %.1f h, device %+.2f ppm, --sdr-ppm %+.2f: %d steps (%+.3f ppm, the largest %.3f), first after %.2f h, %d reversals, carrier error at the end %+.3f ppm, the worst past 0 %.3f; UTC restarts %lu, device %lu\n",
	       s->name, s->hours, s->rate_ppm, s->static_ppm, s->steps, s->applied, s->max_step, s->first_step_h,
	       s->reversals, s->final_error, s->worst_overshoot, s->utc_restarts, s->device_restarts);
	printf("    grid re-lock: the worst %.2f ms, after 1 h %.2f ms, at the end %+.2f ms, past UTC at most %.2f ms, within ±2 ms from %.2f h on (rate used %+.3f ppm)\n",
	       s->grid_max_ms, s->grid_max_after_ms, s->grid_end_ms, s->grid_past0_ms, s->grid_within_h, g.rate * 1e6);
}

static void synthetic(int recorded)
{
	const char *tag = recorded ? " (recorded NTP)" : "";
	char name[128];
	sim_t s;

#define BASE(n) do { memset(&s, 0, sizeof(s)); snprintf(name, sizeof(name), "%s%s", n, tag); s.name = name; \
	s.hours = 5.5; s.eps = 5e-3; s.ntp_amp_ms = 2.0; s.ntp_white_ms = 0.5; s.recorded_ntp = recorded; } while (0)

	/* the B210 internal reference, not calibrated: 4.4 ppm slow */
	BASE("uncalibrated");
	s.rate_ppm = -4.4;
	run(&s);
	check(s.steps > 0, "an uncalibrated 4.4 ppm gets trimmed");
	check(s.first_step_h >= 0.5, "not before 30 min");
	check(s.max_step <= 0.1 + 1e-12, "steps of at most 0.1 ppm");
	check(s.reversals == 0, "no reversal");
	check(s.worst_overshoot < 0.05, "never past 0");
	check(s.applied > 0.0, "toward the right side (the clock is slow: +ppm)");
	/* the grid without --sdr-ppm: only NTP's certain part, so never past UTC, and what is left
	 * is NTP's error at both ends (2 eps = 10 ms), against 87 ms uncorrected in 5.5 h */
	check(s.grid_past0_ms < 0.5, "grid re-lock: never moved past UTC");
	check(fabs(s.grid_end_ms) < 2.0 * s.eps * 1e3 + 1.0, "grid re-lock: within NTP's error (2 eps) at the end");

	/* calibrated (osmocalibrate): 4.4 ppm slow, --sdr-ppm 4.4 */
	BASE("calibrated");
	s.rate_ppm = -4.4;
	s.static_ppm = 4.4;
	run(&s);
	check(s.steps == 0, "calibrated: no trim");
	check(s.grid_max_ms <= 2.0, "grid re-lock, calibrated: within ±2 ms all the time");

	/* timesyncd's bound as measured on this PC (13.9 / 12.0 ms at two polls: the largest, as the
	 * monitor keeps it over a UTC run), not calibrated: slower, still never past UTC or 0 */
	if (!recorded) {
		BASE("uncalibrated, timesyncd 13.9 ms");
		s.rate_ppm = -4.4;
		s.eps = 13.9e-3;
		run(&s);
		check(s.steps > 0 && s.first_step_h >= 0.5 && s.reversals == 0 && s.worst_overshoot < 0.05,
		      "timesyncd 13.9 ms: trimmed later, no reversal, never past 0");
		check(s.grid_past0_ms < 0.5, "grid re-lock: never moved past UTC");
		check(fabs(s.grid_end_ms) < 2.0 * s.eps * 1e3 + 1.0, "grid re-lock: within NTP's error (2 eps) at the end");
	}

	/* a good NTP (chrony against a near server: 0.5 ms), not calibrated: NTP alone holds it */
	if (!recorded) {
		BASE("uncalibrated, chrony 0.5 ms");
		s.rate_ppm = -4.4;
		s.eps = 0.5e-3;
		s.ntp_amp_ms = 0.2;
		s.ntp_white_ms = 0.1;
		run(&s);
		check(s.grid_past0_ms < 0.5, "grid re-lock: never moved past UTC");
		check(s.grid_within_h >= 0.0 && s.grid_within_h < 1.0, "grid re-lock with a 0.5 ms NTP: within ±2 ms within the first hour, and stays");
	}

	/* a small residual: NTP can't confirm it */
	BASE("residual 0.3 ppm");
	s.rate_ppm = -4.4;
	s.static_ppm = 4.1;
	run(&s);
	check(s.steps == 0, "0.3 ppm off: no trim (within NTP's bound)");

	/* NTP lost for an hour: the UTC run starts again */
	BASE("NTP lost 1-2 h");
	s.rate_ppm = -4.4;
	s.unsync_from_h = 1.0;
	s.unsync_to_h = 2.0;
	run(&s);
	check(s.utc_restarts >= 1, "the UTC run restarted");
	check(s.first_step_h < 0.0 || s.first_step_h < 1.0 || s.first_step_h >= 2.5, "no step within 30 min after NTP came back");
	check(s.reversals == 0, "no reversal");

	/* NTP steps the PC clock by 100 ms */
	BASE("NTP step");
	s.rate_ppm = -4.4;
	s.static_ppm = 4.4;
	s.step_at_h = 2.0;
	run(&s);
	check(s.utc_restarts == 1, "the step seen once");
	check(s.steps == 0, "a step of the PC clock makes no trim");

	/* the device time jumps */
	BASE("device jump");
	s.rate_ppm = -4.4;
	s.static_ppm = 4.4;
	s.jump_at_h = 1.0;
	run(&s);
	check(s.device_restarts == 1, "the jump seen once");
	check(s.steps == 0, "no trim");

	/* warming up: the rate moves by 1 ppm over the run */
	BASE("ramp");
	s.rate_ppm = -4.4;
	s.rate_change_ppm = 1.0;
	run(&s);
	check(s.reversals == 0, "a ramp: no reversal");
	check(s.worst_overshoot < 0.05, "never past 0");

	/* a kink: once trimmed toward 4.4, the clock jumps to 2.0 ppm slow */
	BASE("kink");
	s.hours = 5.5;
	s.rate_ppm = -4.4;
	s.static_ppm = 4.0;
	s.kink_h = 2.0;
	s.rate_kink_ppm = -1.0;
	run(&s);
	check(s.reversals <= 1, "a kink: at most one reversal");

	/* the B210 on its bad external reference (14.8 ppm slow) */
	BASE("external 14.8");
	s.rate_ppm = -14.8;
	run(&s);
	check(s.steps > 0 && s.reversals == 0 && s.max_step <= 0.1 + 1e-12, "14.8 ppm: slow steps, no reversal");

	/* a fast clock: steps the other way */
	/* NTP's error as a ramp over the run, the whole eps at each end, nothing off: the worst
	 * case of the bound */
	BASE("NTP ramp");
	s.rate_ppm = -4.4;
	s.static_ppm = 4.4;
	s.ntp_ramp_ms = 5.0;
	run(&s);
	check(s.steps == 0, "NTP's error as a ramp of ±eps: no trim");

	/* 8 h: the ring (5.7 h) wraps */
	BASE("8 h");
	s.hours = 8.0;
	s.rate_ppm = -4.4;
	run(&s);
	check(s.steps > 0 && s.reversals == 0 && s.worst_overshoot < 0.05 && s.max_step <= 0.1 + 1e-12, "8 h, the history wraps: steps, no reversal, never past 0");
	BASE("8 h calibrated");
	s.hours = 8.0;
	s.rate_ppm = -4.4;
	s.static_ppm = 4.4;
	run(&s);
	check(s.steps == 0, "8 h calibrated: no trim");

	BASE("fast 3 ppm");
	s.rate_ppm = 3.0;
	run(&s);
	check(s.steps > 0 && s.applied < 0.0 && s.reversals == 0, "a fast clock: -ppm steps, no reversal");
}

/* a --sdr-clock-log through the fits and the decision */
static int replay(const char *path, double static_ppm)
{
	FILE *f = fopen(path, "r");
	char line[512];
	clock_trim_t tr;
	clock_fit_t raw, utc, praw;
	clock_drift_t *pc = calloc(1, sizeof(*pc));
	double t, dr, du, pr, pu, unc, temp, step, praw_t;
	int ntp, src, ref, n = 0;

	if (!f || !pc)
		return -1;
	clock_drift_init(&cd);
	clock_drift_init(pc);
	clock_trim_init(&tr);
	while (fgets(line, sizeof(line), f)) {
		if (line[0] == '#' || sscanf(line, "%lf %lf %lf %d %d %lf %lf %lf %lf %d", &t, &dr, &du, &ntp, &src, &pr, &pu, &unc, &temp, &ref) < 10)
			continue;
		n++;
		clock_drift_add(&cd, t, t + dr, t + dr - du, ntp, 5e-3);
		/* the device time reads beside the RX time stamps, at their own raw time (older logs
		 * have none: skipped) */
		if (pr != 0.0 && sscanf(line, "%*f %*f %*f %*d %*d %*f %*f %*f %*f %*d %lf", &praw_t) == 1)
			clock_drift_add(pc, praw_t, praw_t + pr, praw_t + pr - pu, ntp, 5e-3);
		if (clock_drift_fit_utc(&cd, &utc) < 0)
			continue;
		step = clock_trim_decide(&tr, &utc, static_ppm, t);
		if (step != 0.0)
			printf("  %.0f s: would trim by %+.3f ppm (residual %+.3f ± %.3f)\n", t - cd.t[0], step, tr.residual, tr.bound);
	}
	fclose(f);
	if (clock_drift_fit_raw(&cd, &raw) < 0 || clock_drift_fit_utc(&cd, &utc) < 0) {
		printf("%s: too few points (%d)\n", path, n);
		return 0;
	}
	printf("%s: %d points over %.0f s; against raw %+.3f ppm ± %.3f (scatter %.4f ms), against UTC %+.3f ppm ± %.3f (scatter %.4f ms, NTP bound ± %.3f); %d steps\n",
	       path, raw.n, raw.span, raw.slope * 1e6, 3 * raw.se * 1e6, raw.scatter * 1e3, utc.slope * 1e6, 3 * utc.se * 1e6,
	       utc.scatter * 1e3, clock_fit_utc_bound(&utc), tr.steps);
	if (clock_drift_fit_raw(pc, &praw) == 0)
		printf("  the device time reads beside them: against raw %+.3f ppm ± %.3f (scatter %.4f ms)\n",
		       praw.slope * 1e6, 3 * praw.se * 1e6, praw.scatter * 1e3);
	free(pc);
	return 0;
}

/* NTP's error bound over the sliding period (clock_eps_*): both sources go this way */
static void eps_window(void)
{
	clock_eps_t w;
	clock_fit_t utc;
	double t;
	int i;

	printf("NTP's error bound, the largest in force within %.0f min, at least the last two values:\n", CLOCK_EPS_WINDOW_S / 60.0);
	/* a read every 10 min (the helper): 10 ms at first, then 1 ms */
	clock_eps_init(&w);
	check(clock_eps_bound(&w, 0.0) == 0.0, "none: 0");
	clock_eps_add(&w, 0.0, 10e-3, 1);
	for (i = 1; i <= 12; i++)
		clock_eps_add(&w, i * 600.0, 1e-3, 1 + i);
	check(clock_eps_bound(&w, 1200.0) == 10e-3, "a smaller newest value does not hide a larger one of the hour");
	check(clock_eps_bound(&w, 4199.0) == 10e-3, "the large one in force until 600 s still counts 59:59 min later");
	check(clock_eps_bound(&w, 4200.0) == 1e-3, "it drops out an hour after its time in force ended");
	/* the same exchange read again: one value, the larger eps */
	clock_eps_init(&w);
	clock_eps_add(&w, 0.0, 3e-3, 7);
	clock_eps_add(&w, 600.0, 4e-3, 7);
	clock_eps_add(&w, 1200.0, 2e-3, 7);
	check(w.n == 1 && clock_eps_bound(&w, 1200.0) == 4e-3, "the same exchange again: one value, its larger eps");
	/* polls longer than the period: the last two values kept */
	clock_eps_init(&w);
	clock_eps_add(&w, 0.0, 20e-3, 1);
	clock_eps_add(&w, 7200.0, 2e-3, 2);
	check(clock_eps_bound(&w, 9000.0) == 20e-3, "polls 2 h apart: the one before the newest still counts");
	clock_eps_add(&w, 14400.0, 3e-3, 3);
	check(clock_eps_bound(&w, 15000.0) == 3e-3, "... and drops out with a third value");
	/* a span's ends keep the bound in force at their time */
	clock_eps_init(&w);
	clock_drift_init(&cd);
	for (t = 0.0; t <= 3.0 * 3600.0; t += 10.0) {
		if (fmod(t, 600.0) == 0.0)
			clock_eps_add(&w, t, (t == 0.0) ? 10e-3 : 1e-3, (long long)t);
		clock_drift_add(&cd, t, t * (1.0 + 2e-6), t, 1, clock_eps_bound(&w, t));
	}
	check(clock_drift_fit_utc(&cd, &utc) == 0 && utc.eps_first == 10e-3 && utc.eps_last == 1e-3,
	      "the span's start keeps its recorded 10 ms, its end the 1 ms of now");
	check(fabs(clock_fit_utc_bound(&utc) - (3.0 * utc.se + 11e-3 / utc.span) * 1e6) < 1e-9,
	      "the bound: 3 se + (eps at the start + eps at the end) / span");
}

int main(int argc, char *argv[])
{
	eps_window();
	if (argc >= 3 && !strcmp(argv[1], "--replay"))
		return replay(argv[2], argc >= 4 ? atof(argv[3]) : 0.0) < 0;
	printf("Synthetic NTP (a 2 ms swing of 34 min, 0.5 ms white), eps 5 ms (the former timesyncd assumption) unless named:\n");
	synthetic(0);
	if (argc >= 3 && !strcmp(argv[1], "--ntp")) {
		if (load_ntp(argv[2]) < 0) {
			fprintf(stderr, "%s: no NTP series\n", argv[2]);
			return 1;
		}
		synthetic(1);
	}
	printf("%s\n", failed ? "FAILED" : "all ok");
	return failed ? 1 : 0;
}
