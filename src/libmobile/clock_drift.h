#ifndef CLOCK_DRIFT_H
#define CLOCK_DRIFT_H

/* The device clock's drift against the PC's clocks: a history of points and least-squares fits,
 * and the decision of a carrier trim. No I/O (the clock monitor feeds it; a test can too). */

#define CLOCK_DRIFT_POINTS	2048	/* at 10 s: 5.7 h */

typedef struct clock_drift {
	int		n, head;		/* points in the ring, the next slot */
	double		t[CLOCK_DRIFT_POINTS];	/* CLOCK_MONOTONIC_RAW, s */
	double		d_raw[CLOCK_DRIFT_POINTS];	/* device - raw */
	double		d_utc[CLOCK_DRIFT_POINTS];	/* device - CLOCK_REALTIME (NTP's UTC) */
	double		eps[CLOCK_DRIFT_POINTS];	/* NTP's error bound in force at the point, s
							 * (clock_eps_bound() then) */
	int		utc_n;			/* the newest utc_n points: NTP synchronised, no step */
	unsigned long	utc_restarts;		/* sync lost or a step of the PC's clock */
	unsigned long	device_restarts;	/* the device time jumped: all points dropped */
} clock_drift_t;

typedef struct clock_fit {
	int		n;
	double		span;		/* s, the first to the last point */
	double		slope;		/* the device's rate against the yardstick: 1e-6 = +1 ppm fast */
	double		se;		/* the slope's standard error (white residuals) */
	double		scatter;	/* the points around the line, s (rms) */
	double		eps_first, eps_last;	/* UTC fit: NTP's error bound in force at its first
						 * and its last point, s (0 for the raw fit) */
} clock_fit_t;

/* NTP's error bound over a sliding period: the largest value in force within the last
 * CLOCK_EPS_WINDOW_S, and always at least the last two values. One value = one NTP exchange
 * (timesyncd: its destination time; the kernel, chrony/ntpd: each new read of the helper). Why a
 * period and not the newest value: NTP's error is known only per exchange and its jitter (29 ms
 * for timesyncd here) says a small one can follow a large one, so one good poll must not hide a
 * bad one of shortly before; why not the whole run: a large error of hours ago says nothing about
 * the clock now and would inflate the bound for good. Why at least the last two: timesyncd's own
 * poll interval grows to 34 min (PollIntervalMaxSec, 2048 s by default; more if configured), so
 * the hour can hold a single exchange - the one before it still counts until a newer one comes. A
 * value is in force from when it came until the next one. */
#define CLOCK_EPS_WINDOW_S	3600.0
#define CLOCK_EPS_VALUES	64	/* kept; the helper reads every 10 min: ~10 h */

typedef struct clock_eps {
	int		n, head;	/* values in the ring, the next slot */
	double		t[CLOCK_EPS_VALUES];	/* when it came (raw s) */
	double		eps[CLOCK_EPS_VALUES];	/* s */
	long long	id[CLOCK_EPS_VALUES];	/* its exchange */
} clock_eps_t;

void clock_eps_init(clock_eps_t *w);
/* a value at time t (raw s); id: its exchange - the same id again is the same value (the larger
 * eps kept), not a new one */
void clock_eps_add(clock_eps_t *w, double t, double eps, long long id);
/* the bound in force at t (s): the largest value in force within (t - CLOCK_EPS_WINDOW_S, t],
 * at least the last two values; 0 with none */
double clock_eps_bound(const clock_eps_t *w, double t);

void clock_drift_init(clock_drift_t *cd);
/* a point: the device time and the two system clocks at the same moment; ntp: CLOCK_REALTIME is
 * synchronised now; eps: NTP's error bound in force now (s, clock_eps_bound()), kept with the
 * point for the bound of a span that starts or ends there. Returns 1 when the UTC run restarted
 * (sync lost, a step), 2 when the device time jumped (history dropped), else 0. */
int clock_drift_add(clock_drift_t *cd, double raw, double device, double utc, int ntp, double eps);
/* least squares over all points (raw) / the UTC run; -1: fewer than 3 points */
int clock_drift_fit_raw(const clock_drift_t *cd, clock_fit_t *f);
int clock_drift_fit_utc(const clock_drift_t *cd, clock_fit_t *f);
/* the UTC run's change of device - UTC since its first point (s): how far a grid set from UTC at
 * that moment and counted in device samples is off UTC now */
double clock_drift_utc_walk(const clock_drift_t *cd);

/* The uncertainty of a UTC fit as a bound, ppm: 3 standard errors plus what NTP's own error can
 * do to the slope - at each end of the span the bound in force at that end's time (eps_first,
 * eps_last), not today's */
double clock_fit_utc_bound(const clock_fit_t *f);

/* The carrier trim: open loop - a trim changes the carrier, not the device clock that is measured,
 * so the residual is the measured offset plus all the corrections. Very slow: steps of at most
 * max_step, at least min_interval apart, only after min_span of NTP synchronised points, only
 * when the residual is certain beyond the step (no step can make it worse), and against the last
 * step's direction only with twice the margin (no oscillation). */
typedef struct clock_trim {
	double		min_span;	/* s (1800) */
	double		max_step;	/* ppm (0.1) */
	double		min_interval;	/* s (600) */
	double		applied;	/* ppm, the steps so far (on top of --sdr-ppm) */
	double		last_t;		/* when the last step was, raw s */
	int		last_sign;	/* its direction, 0: none yet */
	int		steps, reversals;
	double		residual, bound;	/* of the last decision, ppm */
} clock_trim_t;

void clock_trim_init(clock_trim_t *tr);
/* the step to take now (ppm, 0: none). utc: the fit against UTC (its bound with NTP's error at
 * its ends); static_ppm: --sdr-ppm; now: raw s. The carrier's error is device rate + static +
 * applied (the frequency asked for is f * (1 + ppm), the device makes it (1 + rate) of that). */
double clock_trim_decide(clock_trim_t *tr, const clock_fit_t *utc, double static_ppm, double now);

/* A frame grid set from UTC once and then counted in device samples (ERMES's cycles, ETS 300
 * 133-4 §12.4): it walks off UTC at the device's rate. The re-lock moves it back in small steps,
 * one before each frame (never inside one). Open loop, as the trim: the steps don't change the
 * device clock that is measured. The rate used is --sdr-ppm's (the device rate = -ppm, a
 * calibration against towers) plus only the part of NTP's evidence against it that is certain
 * (beyond the fit's bound), so a step never moves the grid past where UTC is; it is replaced only
 * by an estimate with a smaller bound (a restarted UTC run doesn't undo the steps). The target is
 * the rate times the time since the grid was set (a constant rate assumed). */
typedef struct clock_grid {
	double		min_span;	/* s of NTP synchronised points before NTP is used (600) */
	double		max_slew;	/* s per s at most (40e-6: 30 µs a 0.75 s batch) */
	double		min_step;	/* s, smaller differences wait (0.5e-6) */
	double		rate;		/* the device rate used (1e-6 = +1 ppm fast) */
	double		rate_bound;	/* its NTP bound (ppm), INFINITY: --sdr-ppm only */
	double		target;		/* s, where the grid should be moved by now (+: earlier) */
	double		applied;	/* s, the steps so far */
	int		steps;
} clock_grid_t;

void clock_grid_init(clock_grid_t *g, double prior_rate);
/* the step before the next frame (s, +: the grid earlier, i.e. samples left out). utc: the fit
 * against UTC (NULL: none; its bound with NTP's error at its ends); prior_rate: from --sdr-ppm;
 * elapsed: s since the grid was set; interval: the frame's length (s), which bounds the step by
 * max_slew */
double clock_grid_decide(clock_grid_t *g, const clock_fit_t *utc, double prior_rate, double elapsed, double interval);

#endif
