/* The SDR device's clock against the PC's clocks: status, protocol needs, a slow carrier trim
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * A lab tool, best effort: libsdr's control thread reads the device time every 10 s (and the RX
 * stream's time stamps give it for free); here a point every 10 s goes into a history, and least
 * squares give the device clock's rate against CLOCK_MONOTONIC_RAW (the PC's crystal, steady but
 * some 45 ppm off) and against CLOCK_REALTIME while NTP keeps it synchronised (UTC, the truth in
 * the long run, but only as good as NTP: its error at both ends of the span bounds the slope).
 * NTP's state and error come from the NTP helper thread (clock_ntp.c) as a copy; nothing here
 * calls into the kernel or runs a program. No usable error: not synchronised, no UTC fit.
 *
 * Each protocol declares what it needs (the table). A warning only when a need is certainly not
 * met - the error minus its whole uncertainty beyond the need - with what to do. Everything else
 * on demand (SIGUSR1) and one line at the end; at most one line of its own per 10 minutes.
 *
 * The carrier trim (--sdr-clock-trim, off by default): see clock_drift.h. dry logs what it would
 * do; on moves the TX carrier through the NCO (as --sdr-ppm, the symbol rate stays).
 */

#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <stdint.h>
#include <stddef.h>
#include <errno.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "clock_monitor.h"
#include "clock_drift.h"
#include "clock_ntp.h"
#ifdef HAVE_SDR
#include "../libcontrol/control.h"
#include "../libsdr/sdr.h"
#include "../libsdr/sdr_config.h"
#endif

#ifdef HAVE_SDR

/* What a protocol needs of the clock. From min_freq on (0: any carrier). */
static const struct clock_need {
	const char	*protocol;
	const char	*title;
	double		min_freq;
	double		utc_ms;		/* its frames within ±ms of UTC (0: none) */
	const char	*utc_ref;
	double		carrier_hz;	/* the carrier within ±Hz (0: none) */
	double		carrier_ppm;	/* or ±ppm (0: none) */
	double		rate_ppm;	/* its symbol clock (the sample clock) within ±ppm (0: none) */
	const char	*rate_option;	/* the program's option that corrects it */
} needs[] = {
	{ "ermes", "ERMES", 0.0, 2.0, "ETS 300 133-4 §12.4", 200.0, 0.0, 0.0, NULL },
	{ "nmt", "NMT-900", 800e6, 0.0, NULL, 0.0, 0.26, 0.0, NULL },
	/* the phones expect the 2.4 s cycle of the base stations' slots within ±1 ppm */
	{ "cnetz", "C-Netz", 0.0, 0.0, NULL, 0.0, 0.0, 1.0, "-C" },
	{ NULL, NULL, 0.0, 0.0, NULL, 0.0, 0.0, 0.0, NULL }
};

/* NTP's error at least (s); timesyncd's is measured (clock_ntp.c), none is assumed */
#define NTP_EPS_MIN		0.5e-3
/* the start line waits so long for the NTP helper's first result (s) */
#define NTP_FIRST_WAIT_S	10.0
#define NTP_LINE_EVERY_S	600.0
#define POINT_EVERY_S		10.0
#define OWN_LINE_EVERY_S	600.0

static struct {
	int		on;
	const struct clock_need *need;
	double		carrier, need_ppm;
	double		static_ppm;
	int		trim_mode;	/* 0 off, 1 dry, 2 on */
	FILE		*log;
	int		started, src;
	unsigned long	last_seq;
	double		last_point, last_check, last_own;
	int		warned_carrier, warned_utc, warned_rate, trim_failed;
	int		ntp;		/* NTP synchronised with an error bound */
	double		eps;		/* the bound in force now (s): the largest of the period */
	double		eps_now;	/* the newest value */
	clock_eps_t	ew;		/* NTP's values over the period (clock_drift.h) */
	clock_ntp_t	ntps;		/* the NTP helper's copy */
	int		ntp_shown_state, ntp_shown_source;
	double		first_check, last_ntp_line;
	sdr_clock_status_t st;
	clock_drift_t	cd;
	clock_trim_t	tr;
} cm;

static double mono_now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

static double raw_now(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC_RAW, &ts);
	return ts.tv_sec + ts.tv_nsec / 1e9;
}

/* The bound uses NTP's error at both ends of the span, each as it was in force then (kept with
 * the point). Both sources, the kernel's estimate (chrony, ntpd) and timesyncd's error of its
 * last exchange, go the same way: the largest value in force within the last hour, at least the
 * last two (clock_eps_bound(), CLOCK_EPS_WINDOW_S: why). That also covers the drift between
 * timesyncd's polls: each exchange's offset is what the clock ran off since the last one; no
 * frequency × time term is added (timesyncd reports no error of its frequency). */
static void eps_update(void)
{
	cm.eps = cm.ntp ? clock_eps_bound(&cm.ew, raw_now()) : 0.0;
	if (cm.eps < cm.eps_now)
		cm.eps = cm.eps_now;
}

/* the NTP helper's copy (never waits; a busy lock: the copy kept) */
static int ntp_now(void)
{
	int rc = clock_ntp_get(&cm.ntps);

	cm.ntp = (cm.ntps.state == CLOCK_NTP_SYNC && cm.ntps.eps >= 0.0);
	cm.eps_now = !cm.ntp ? 0.0 : (cm.ntps.eps < NTP_EPS_MIN) ? NTP_EPS_MIN : cm.ntps.eps;
	/* a value: one exchange - timesyncd's by its time, the kernel's each new read */
	if (cm.ntp && rc == 1)
		clock_eps_add(&cm.ew, raw_now(), cm.eps_now,
			      (cm.ntps.source == CLOCK_NTP_SRC_TIMESYNCD && cm.ntps.have_ts) ? cm.ntps.ts.dest_utc : -(long long)cm.ntps.seq);
	eps_update();
	return rc;
}

/*
 * sdr/clock/drift on the control socket
 */

typedef struct drift_cfg {
	int	trim;
} drift_cfg_t;

typedef struct drift_status {
	int	points, need_met, trim_steps, ntp;
	double	span, pc_ppm, pc_bound, utc_ppm, utc_bound, carrier_ppm, need_ppm, trim_ppm, ntp_error;
} drift_status_t;

static const char *const trim_modes[] = { "off", "dry", "on", NULL };
static const char *const ntp_states[] = { "not_synchronised", "synchronised", NULL };
static const char *const need_states[] = { "no", "yes", "not_known_yet", NULL };

static const setting_t drift_settings[] = {
	{ .name = "trim", .type = SETTING_ENUM, .offset = offsetof(drift_cfg_t, trim), .choices = trim_modes, .apply = SETTING_LIVE,
	  .help = "steer the TX carrier by the drift against UTC, slowly; dry: only log it; off: back to the correction set" },
	{ .name = NULL }
};

#define FIELD(field_name, field_type, field_unit, field_help) \
	{ .name = #field_name, .type = field_type, .offset = offsetof(drift_status_t, field_name), .unit = field_unit, .help = field_help }
static const control_field_t drift_fields[] = {
	FIELD(points, CONTROL_INT, NULL, "measured, one each 10 s"),
	FIELD(pc_ppm, CONTROL_DOUBLE, "ppm", "the device's clock against the PC's crystal"),
	FIELD(pc_bound, CONTROL_DOUBLE, "ppm", "uncertainty of it"),
	{ .name = "ntp", .type = CONTROL_ENUM, .offset = offsetof(drift_status_t, ntp), .choices = ntp_states, .help = "the PC's clock" },
	FIELD(ntp_error, CONTROL_DOUBLE, "ms", "error bound of the PC's clock"),
	{ .name = "span", .type = CONTROL_DOUBLE, .offset = offsetof(drift_status_t, span), .unit = "s", .ticks = 1, .help = "time measured against UTC" },
	FIELD(utc_ppm, CONTROL_DOUBLE, "ppm", "the device's clock against UTC"),
	FIELD(utc_bound, CONTROL_DOUBLE, "ppm", "uncertainty of it"),
	FIELD(carrier_ppm, CONTROL_DOUBLE, "ppm", "error of the TX carrier, with the correction and the trim"),
	FIELD(need_ppm, CONTROL_DOUBLE, "ppm", "what the network needs of the carrier"),
	{ .name = "need_met", .type = CONTROL_ENUM, .offset = offsetof(drift_status_t, need_met), .choices = need_states, .help = "the carrier is as good as that" },
	FIELD(trim_ppm, CONTROL_DOUBLE, "ppm", "the trim so far; with dry only calculated"),
	FIELD(trim_steps, CONTROL_INT, NULL, "steps of the trim"),
	{ .name = NULL }
};

static void drift_get_cfg(void __attribute__((unused)) *obj, void *cfg)
{
	((drift_cfg_t *)cfg)->trim = cm.trim_mode;
}

static int drift_apply(void __attribute__((unused)) *obj, const void *cfg, char *why, size_t len)
{
	int mode = ((const drift_cfg_t *)cfg)->trim, rc = 0;

	if (mode == cm.trim_mode)
		return 0;
	/* the carrier back to the static correction; this tells also if the device can trim */
	if (mode == 2 || cm.trim_mode == 2)
		rc = sdr_set_tx_trim(0.0);
	if (rc < 0 && mode == 2) {
		snprintf(why, len, "trim: this device has no carrier that can be trimmed");
		return rc;
	}
	clock_trim_init(&cm.tr);
	cm.trim_failed = 0;
	cm.trim_mode = sdr_config->clock_trim = mode;
	LOGP(DSDR, LOGL_NOTICE, "Clock: the carrier trim is now %s.\n", trim_modes[mode]);
	return 0;
}

static void drift_get_status(void __attribute__((unused)) *obj, void *status)
{
	drift_status_t *s = status;
	clock_fit_t fit;

	s->points = cm.cd.n;
	s->span = 0.0;
	s->pc_ppm = s->pc_bound = s->utc_ppm = s->utc_bound = s->carrier_ppm = NAN;
	s->need_ppm = (cm.need_ppm > 0.0) ? cm.need_ppm : NAN;
	s->need_met = (cm.need_ppm > 0.0) ? 2 : -1;
	s->trim_ppm = cm.tr.applied;
	s->trim_steps = cm.tr.steps;
	s->ntp = (cm.ntps.state == CLOCK_NTP_UNKNOWN) ? -1 : cm.ntp;
	s->ntp_error = cm.ntp ? cm.eps * 1e3 : NAN;
	if (clock_drift_fit_raw(&cm.cd, &fit) == 0) {
		s->pc_ppm = fit.slope * 1e6;
		s->pc_bound = 3.0 * fit.se * 1e6;
	}
	if (clock_drift_fit_utc(&cm.cd, &fit) < 0)
		return;
	s->span = fit.span;
	s->utc_ppm = fit.slope * 1e6;
	s->utc_bound = clock_fit_utc_bound(&fit);
	if (cm.carrier <= 0.0)
		return;
	s->carrier_ppm = s->utc_ppm + cm.static_ppm + ((cm.trim_mode == 2) ? cm.tr.applied : 0.0);
	if (cm.need_ppm > 0.0)
		s->need_met = (fabs(s->carrier_ppm) - s->utc_bound > cm.need_ppm) ? 0 : (fabs(s->carrier_ppm) + s->utc_bound <= cm.need_ppm) ? 1 : 2;
}

static int drift_report(void __attribute__((unused)) *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *result, char *why, size_t len)
{
	if (!cm.started) {
		snprintf(why, len, "nothing is measured yet");
		return -EAGAIN;
	}
	clock_monitor_report();
	return 0;
}

static const control_action_t drift_actions[] = {
	{ .name = "report", .help = "write the status of the clock to the log", .run = drift_report },
	{ .name = NULL }
};

static const control_option_t drift_options[] = {
	{ "trim", "sdr-clock-trim", NULL, NULL, NULL },
	{ NULL, NULL, NULL, NULL, NULL }
};

static const control_component_t drift_component = {
	.path = "sdr/clock/drift", .help = "the device's clock against the PC's and UTC",
	.settings = drift_settings, .cfg_size = sizeof(drift_cfg_t), .get_cfg = drift_get_cfg, .apply = drift_apply, .options = drift_options,
	.status = drift_fields, .status_size = sizeof(drift_status_t), .get_status = drift_get_status, .actions = drift_actions,
};

void clock_monitor_start(const char *protocol, double carrier)
{
	int i;

	memset(&cm, 0, sizeof(cm));
	cm.on = 1;
	cm.src = -1;
	cm.carrier = carrier;
	cm.static_ppm = sdr_config ? sdr_config->tx_ppm : 0.0;
	cm.trim_mode = sdr_config ? sdr_config->clock_trim : 0;
	cm.ntps.state = CLOCK_NTP_UNKNOWN;
	cm.ntp_shown_state = CLOCK_NTP_UNKNOWN;
	/* the NTP state from its own thread (stopped by main_mobile_loop) */
	clock_ntp_start();
	clock_drift_init(&cm.cd);
	clock_trim_init(&cm.tr);
	for (i = 0; protocol && needs[i].protocol; i++) {
		if (strcasecmp(needs[i].protocol, protocol) || carrier < needs[i].min_freq)
			continue;
		cm.need = &needs[i];
		if (needs[i].carrier_hz > 0.0 && carrier > 0.0)
			cm.need_ppm = needs[i].carrier_hz / carrier * 1e6;
		else
			cm.need_ppm = needs[i].carrier_ppm;
		break;
	}
	if (sdr_config && sdr_config->clock_log) {
		cm.log = fopen(sdr_config->clock_log, "a");
		if (!cm.log)
			LOGP(DSDR, LOGL_NOTICE, "Clock log '%s' can't be opened.\n", sdr_config->clock_log);
		else
			fprintf(cm.log, "# raw_s device-raw_s device-utc_s ntp src(1 rx 0 poll) poll:device-raw_s poll:device-utc_s poll:uncertainty_s temp_C ref_locked poll:raw_s\n");
	}
	/* a program on a backend has no clock of a device */
	if (sdr_config && !sdr_config->backend)
		control_add(&drift_component);
}

static const char *lock_text(int locked, const char *yes, const char *no)
{
	return (locked < 0) ? "" : locked ? yes : no;
}

static void start_line(void)
{
	char needs_text[256] = "", hint[256] = "", temp[32] = "", ntp_text[320];
	const struct clock_need *n = cm.need;

	clock_ntp_describe(&cm.ntps, ntp_text, sizeof(ntp_text));
	cm.ntp_shown_state = cm.ntps.state;
	cm.ntp_shown_source = cm.ntps.source;

	if (!isnan(cm.st.temperature))
		snprintf(temp, sizeof(temp), ", %.1f °C", cm.st.temperature);
	if (n) {
		int len = snprintf(needs_text, sizeof(needs_text), "; %s needs", n->title);

		if (cm.need_ppm > 0.0 && cm.carrier > 0.0) {
			if (n->carrier_hz > 0.0)
				len += snprintf(needs_text + len, sizeof(needs_text) - len, " the carrier within ±%.0f Hz (±%.2f ppm at %.3f MHz)",
						n->carrier_hz, cm.need_ppm, cm.carrier / 1e6);
			else
				len += snprintf(needs_text + len, sizeof(needs_text) - len, " the carrier within ±%.2f ppm", cm.need_ppm);
		}
		if (n->utc_ms > 0.0)
			snprintf(needs_text + len, sizeof(needs_text) - len, "%s its cycles within ±%.0f ms of UTC (%s)",
				 (cm.need_ppm > 0.0) ? " and" : "", n->utc_ms, n->utc_ref);
		/* what NTP can never confirm (in the history's 5.7 h): say what can */
		if (cm.ntp && cm.need_ppm > 0.0 && 2.0 * cm.eps / (CLOCK_DRIFT_POINTS * POINT_EVERY_S) * 1e6 > cm.need_ppm)
			snprintf(hint, sizeof(hint), " NTP (±%.0f ms) can't confirm ±%.2f ppm: calibrate against towers (recalibrate gives the --sdr-ppm).",
				 cm.eps * 1e3, cm.need_ppm);
		else if (cm.need_ppm > 0.0 && cm.static_ppm == 0.0 && strcasecmp(cm.st.clock_source, "gpsdo"))
			snprintf(hint, sizeof(hint), " No --sdr-ppm: a free-running reference can be ppm off; recalibrate gives the correction.");
	}
	LOGP(DSDR, LOGL_INFO, "Clock: reference %s%s, time source %s%s%s; the PC's clock: NTP %s%s%s; --sdr-ppm %+.3f, trim %s.%s The drift is measured from now (the status: kill -USR1 %d).\n",
	     cm.st.clock_source, lock_text(cm.st.ref_locked, " locked", " NOT LOCKED"),
	     cm.st.time_source, lock_text(cm.st.gps_locked, ", GPS locked", ", GPS NOT locked"), temp,
	     ntp_text, cm.ntp ? "" : ": the drift against UTC can't be measured, no trim, no re-lock",
	     needs_text, cm.static_ppm, cm.trim_mode == 2 ? "on" : cm.trim_mode == 1 ? "dry run" : "off", hint, (int)getpid());
}

/* the status as one line */
static void status_line(int level, const char *why)
{
	clock_fit_t raw, utc;
	char temp[32] = "", utc_text[160] = "", carrier[160] = "", grid[128] = "", ntp_text[320], run_eps[64] = "";
	double bound = INFINITY, r = 0.0;
	int have_utc;

	clock_ntp_describe(&cm.ntps, ntp_text, sizeof(ntp_text));
	if (cm.ntp && cm.eps > cm.eps_now)
		snprintf(run_eps, sizeof(run_eps), "; the bound uses the largest of the last hour, %.1f ms", cm.eps * 1e3);
	if (!isnan(cm.st.temperature))
		snprintf(temp, sizeof(temp), ", %.1f °C", cm.st.temperature);
	if (clock_drift_fit_raw(&cm.cd, &raw) < 0) {
		LOGP(DSDR, level, "Clock%s: reference %s%s%s (lock changes %lu); too few points yet; NTP: %s.\n", why,
		     cm.st.clock_source, lock_text(cm.st.ref_locked, " locked", " NOT LOCKED"), temp, cm.st.ref_changes, ntp_text);
		return;
	}
	have_utc = (clock_drift_fit_utc(&cm.cd, &utc) == 0);
	if (have_utc) {
		bound = clock_fit_utc_bound(&utc);
		r = utc.slope * 1e6 + cm.static_ppm + cm.tr.applied;
		snprintf(utc_text, sizeof(utc_text), ", against NTP's UTC %+.3f ppm ± %.3f over %.0f s",
			 utc.slope * 1e6, bound, utc.span);
		if (cm.carrier > 0.0)
			snprintf(carrier, sizeof(carrier), "; the carrier %+.0f Hz ± %.0f (%+.3f ppm with --sdr-ppm %+.3f%s)%s",
				 r * cm.carrier / 1e6, bound * cm.carrier / 1e6, r, cm.static_ppm,
				 cm.trim_mode ? (cm.trim_mode == 2 ? ", trimmed" : ", dry trim") : "",
				 (!cm.need || cm.need_ppm <= 0.0) ? ""
				 : (fabs(r) - bound > cm.need_ppm) ? ": NOT within the need"
				 : (fabs(r) + bound <= cm.need_ppm) ? ": within the need" : ": not known yet");
		if (cm.need && cm.need->utc_ms > 0.0)
			snprintf(grid, sizeof(grid), "; the cycles %+.2f ms from UTC since %.0f s (need ±%.0f, NTP's own ±%.0f)",
				 clock_drift_utc_walk(&cm.cd) * 1e3, utc.span, cm.need->utc_ms, cm.eps * 1e3);
	} else
		snprintf(utc_text, sizeof(utc_text), ", against UTC not measured (NTP %s)", cm.ntp ? "just synchronised" : "not synchronised or not known");
	if (cm.tr.steps)
		snprintf(carrier + strlen(carrier), sizeof(carrier) - strlen(carrier), "; %d trim steps (%+.3f ppm)", cm.tr.steps, cm.tr.applied);
	LOGP(DSDR, level, "Clock%s: reference %s%s%s (lock changes %lu); the device against the PC's raw clock %+.3f ppm ± %.3f (scatter %.3f ms)%s, %d points (%s)%s%s; control calls at most %.1f ms; NTP: %s%s.\n",
	     why, cm.st.clock_source, lock_text(cm.st.ref_locked, " locked", " NOT LOCKED"), temp, cm.st.ref_changes,
	     raw.slope * 1e6, 3.0 * raw.se * 1e6, raw.scatter * 1e3, utc_text, raw.n,
	     cm.src == 1 ? "RX time stamps" : "device time reads", carrier, grid, cm.st.ctl_ms_max, ntp_text, run_eps);
}

static int own_line_allowed(double now)
{
	if (cm.last_own && now - cm.last_own < OWN_LINE_EVERY_S)
		return 0;
	cm.last_own = now;
	return 1;
}

static void evaluate(double now)
{
	clock_fit_t utc;
	double bound, r, lower, step, minutes;

	if (clock_drift_fit_utc(&cm.cd, &utc) < 0)
		return;
	bound = clock_fit_utc_bound(&utc);
	r = utc.slope * 1e6 + cm.static_ppm + cm.tr.applied;
	if (cm.need && cm.need_ppm > 0.0 && cm.carrier > 0.0 && !cm.warned_carrier && fabs(r) - bound > cm.need_ppm) {
		if (!own_line_allowed(now))
			return;
		cm.warned_carrier = 1;
		LOGP(DSDR, LOGL_NOTICE, "Clock: the %s carrier is %+.0f Hz off (%+.2f ppm ± %.2f against NTP's UTC over %.0f min), beyond the ±%.0f Hz it needs. Calibrate (recalibrate gives the --sdr-ppm) or use a disciplined reference (GPSDO, a good 10 MHz)%s.\n",
		     cm.need->title, r * cm.carrier / 1e6, r, bound, utc.span / 60.0, cm.need_ppm * cm.carrier / 1e6,
		     cm.trim_mode ? "; the trim steers it slowly" : "");
		return;
	}
	lower = fabs(utc.slope) * 1e6 - bound;
	/* the device's sample clock is the protocol's symbol clock: the program corrects it with its
	 * own option (a value it has already is not known here); said, not applied */
	if (cm.need && cm.need->rate_ppm > 0.0 && !cm.warned_rate && lower > cm.need->rate_ppm) {
		if (!own_line_allowed(now))
			return;
		cm.warned_rate = 1;
		LOGP(DSDR, LOGL_NOTICE, "Clock: the device runs %+.2f ppm ± %.2f against NTP's UTC (over %.0f min), %s needs its clock within ±%.1f ppm: %s %+.2f,%+.2f corrects it (unless it is given already).\n",
		     utc.slope * 1e6, bound, utc.span / 60.0, cm.need->title, cm.need->rate_ppm, cm.need->rate_option, utc.slope * 1e6, utc.slope * 1e6);
		return;
	}
	if (cm.need && cm.need->utc_ms > 0.0 && !cm.warned_utc && lower > 0.0) {
		if (!own_line_allowed(now))
			return;
		cm.warned_utc = 1;
		minutes = cm.need->utc_ms * 1e-3 / (lower * 1e-6) / 60.0;
		LOGP(DSDR, LOGL_NOTICE, "Clock: the device runs %+.2f ppm ± %.2f against NTP's UTC: %s's cycles, set from UTC once at the start, pass ±%.0f ms of UTC (%s) after %.0f min at most. --sdr-ppm corrects the carrier only; a reference disciplined to GPS (10 MHz and PPS) keeps the cycles on UTC.\n",
		     utc.slope * 1e6, bound, cm.need->title, cm.need->utc_ms, cm.need->utc_ref, minutes);
		return;
	}
	if (!cm.trim_mode || cm.trim_failed || (cm.last_own && now - cm.last_own < OWN_LINE_EVERY_S))
		return;
	step = clock_trim_decide(&cm.tr, &utc, cm.static_ppm, cm.cd.t[(cm.cd.head + CLOCK_DRIFT_POINTS - 1) % CLOCK_DRIFT_POINTS]);
	if (step == 0.0)
		return;
	cm.last_own = now;
	if (cm.trim_mode == 1) {
		LOGP(DSDR, LOGL_INFO, "Clock: would trim the carrier by %+.3f ppm (%+.0f Hz) to %+.3f ppm: it is %+.3f ppm ± %.3f off against NTP's UTC over %.0f min (dry run, %d steps).\n",
		     step, step * cm.carrier / 1e6, cm.static_ppm + cm.tr.applied, cm.tr.residual, cm.tr.bound, utc.span / 60.0, cm.tr.steps);
		return;
	}
	if (sdr_set_tx_trim(cm.tr.applied) < 0) {
		cm.trim_failed = 1;
		cm.tr.applied -= step;
		LOGP(DSDR, LOGL_NOTICE, "Clock: the carrier can't be trimmed on this device; the trim is off.\n");
		return;
	}
	LOGP(DSDR, LOGL_INFO, "Clock: carrier trimmed by %+.3f ppm (%+.0f Hz) to %+.3f ppm: it was %+.3f ppm ± %.3f off against NTP's UTC over %.0f min (%d steps).\n",
	     step, step * cm.carrier / 1e6, cm.static_ppm + cm.tr.applied, cm.tr.residual, cm.tr.bound, utc.span / 60.0, cm.tr.steps);
}

void clock_monitor_poll(void)
{
	const sdr_clock_pair_t *p;
	struct timespec raw_now;
	double now = mono_now();
	int src, rc;

	if (!cm.on || now - cm.last_check < 1.0)
		return;
	cm.last_check = now;
	/* another correction was set (sdr_set_ppm()): the trim starts anew from it */
	if (sdr_config && sdr_config->tx_ppm != cm.static_ppm) {
		cm.static_ppm = sdr_config->tx_ppm;
		clock_trim_init(&cm.tr);
		cm.warned_carrier = 0;
	}
#ifdef TEST_TRIM_EVERY_S
	/* test hook (a build of its own): a trim step every TEST_TRIM_EVERY_S s from 60 s on, 0.1 ppm
	 * each, a triangle between -0.5 and +0.5 ppm around --sdr-ppm, each call timed */
	{
		static double first, last;
		static int k;
		struct timespec a, b;
		double ppm;
		int phase;

		if (!first)
			first = now;
		if (now - first >= 60.0 && now - last >= TEST_TRIM_EVERY_S) {
			last = now;
			phase = ++k % 20;
			ppm = 0.1 * ((phase <= 5) ? phase : (phase <= 15) ? 10 - phase : phase - 20);
			clock_gettime(CLOCK_MONOTONIC, &a);
			sdr_set_tx_trim(ppm);
			clock_gettime(CLOCK_MONOTONIC, &b);
			LOGP(DSDR, LOGL_NOTICE, "Test trim %d: %+.1f ppm, the call took %.2f ms\n", k, ppm,
			     (b.tv_sec - a.tv_sec) * 1e3 + (b.tv_nsec - a.tv_nsec) / 1e6);
		}
	}
#endif
	if (sdr_clock_status(&cm.st) < 0)
		return;
	/* the NTP helper's copy each second (no call into the kernel or a child here) */
	rc = ntp_now();
	if (!cm.started) {
		/* the start line once the first NTP result is in (or it is late) */
		if (!cm.first_check)
			cm.first_check = now;
		if (rc == 0 && !cm.ntps.seq && now - cm.first_check < NTP_FIRST_WAIT_S)
			return;
		cm.started = 1;
		start_line();
	} else if (cm.ntps.state != cm.ntp_shown_state || cm.ntps.source != cm.ntp_shown_source) {
		/* NTP's state changed: one line, at most one per 10 min (the status line has it) */
		if (!cm.last_ntp_line || now - cm.last_ntp_line >= NTP_LINE_EVERY_S) {
			char ntp_text[320];

			cm.last_ntp_line = now;
			cm.ntp_shown_state = cm.ntps.state;
			cm.ntp_shown_source = cm.ntps.source;
			clock_ntp_describe(&cm.ntps, ntp_text, sizeof(ntp_text));
			LOGP(DSDR, LOGL_NOTICE, "Clock: the PC's clock now: NTP %s%s.\n", ntp_text,
			     cm.ntp ? "" : "; the drift against UTC is not measured, no trim, no re-lock");
		}
	}
	/* the RX time stamps while they come (an RX stream stopped: the reads) */
	clock_gettime(CLOCK_MONOTONIC_RAW, &raw_now);
	if (cm.st.rx_time.seq && raw_now.tv_sec + raw_now.tv_nsec / 1e9 - cm.st.rx_time.raw < 5.0) {
		p = &cm.st.rx_time;
		src = 1;
	} else if (cm.st.poll_time.seq) {
		p = &cm.st.poll_time;
		src = 0;
	} else
		return;
	if (src != cm.src) {
		/* one yardstick for the whole history */
		clock_drift_init(&cm.cd);
		cm.src = src;
		cm.last_seq = 0;
	}
	if (p->seq == cm.last_seq || (cm.cd.n && p->raw - cm.last_point < POINT_EVERY_S - 0.5))
		return;
	cm.last_seq = p->seq;
	cm.last_point = p->raw;
	/* the point keeps the bound in force now: the span's ends each use their own. The period
	 * is time only: a restarted UTC run (a step, sync lost) does not clear it, so a good value
	 * after the restart does not hide a bad one of the last hour */
	eps_update();
	rc = clock_drift_add(&cm.cd, p->raw, p->device, p->system, cm.ntp, cm.eps);
	if (rc == 2)
		LOGP(DSDR, LOGL_NOTICE, "Clock: the device time jumped; its drift is measured again from now.\n");
	else if (rc == 1)
		LOGP(DSDR, LOGL_DEBUG, "Clock: NTP %s; the drift against UTC is measured again.\n", cm.ntp ? "stepped the PC's clock" : "lost its synchronisation");
	if (cm.log) {
		fprintf(cm.log, "%.6f %.9f %.9f %d %d %.9f %.9f %.6f %.1f %d %.6f\n", p->raw, p->device - p->raw, p->device - p->system,
			cm.ntp, src, cm.st.poll_time.seq ? cm.st.poll_time.device - cm.st.poll_time.raw : 0.0,
			cm.st.poll_time.seq ? cm.st.poll_time.device - cm.st.poll_time.system : 0.0,
			cm.st.poll_time.uncertainty, cm.st.temperature, cm.st.ref_locked, cm.st.poll_time.raw);
		fflush(cm.log);
	}
	evaluate(now);
}

void clock_monitor_report(void)
{
	if (!cm.on || !cm.started)
		return;
	status_line(LOGL_NOTICE, "");
}

void clock_monitor_stop(void)
{
	if (!cm.on)
		return;
	if (cm.started)
		status_line(LOGL_INFO, " at the end");
	control_remove(&drift_component);
	if (cm.log)
		fclose(cm.log);
	cm.on = 0;
}

int clock_monitor_utc(clock_fit_t *utc, double *prior_rate)
{
	if (!cm.on)
		return -1;
	*prior_rate = -cm.static_ppm * 1e-6;
	if (!cm.started || clock_drift_fit_utc(&cm.cd, utc) < 0)
		utc->n = 0;
	return 0;
}

#endif
