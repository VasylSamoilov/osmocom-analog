/* The run on the control socket: the component "calibration" (progress.h) */

#include <stdio.h>
#include <stddef.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <time.h>
#include "../libcontrol/control.h"
#include "progress.h"

static const calibrate_config_t *config;
static const calibrate_result_t *result;
static const char *(*band_label)(int system, int id);
static double applied_ppm, started_at;
static int band_now = -1, told, stop_asked;

typedef struct run_status {
	const char	*band;
	int		band_number, bands, carriers, towers, agree;
	double		ppm, started_at;
} run_status_t;

#define FIELD(struct_name, member, field_type, field_unit, field_help) \
	{ .name = #member, .type = field_type, .offset = offsetof(struct_name, member), .unit = field_unit, .help = field_help }

static const control_field_t run_fields[] = {
	FIELD(run_status_t, band, CONTROL_TEXT, NULL, "that is searched and measured now"),
	FIELD(run_status_t, band_number, CONTROL_INT, NULL, "of this band in the run, from 1"),
	FIELD(run_status_t, bands, CONTROL_INT, NULL, "of the run; it ends earlier when enough towers agree"),
	FIELD(run_status_t, carriers, CONTROL_INT, NULL, "measured so far"),
	FIELD(run_status_t, towers, CONTROL_INT, NULL, "of them those that count: proven base stations"),
	FIELD(run_status_t, agree, CONTROL_INT, NULL, "of these towers"),
	FIELD(run_status_t, ppm, CONTROL_DOUBLE, "ppm", "error of the device's clock as the towers that agree tell it so far, unknown: none yet"),
	FIELD(run_status_t, started_at, CONTROL_TIME, NULL, NULL),
	{ .name = NULL }
};

static void get_status(void __attribute__((unused)) *obj, void *status)
{
	run_status_t *s = status;
	int i;

	for (i = 0; i < config->num_bands; i++) {
		if (!config->bands[i].scan)
			continue;
		s->bands++;
		if (i <= band_now)
			s->band_number++;
	}
	if (band_now >= 0)
		s->band = band_label(config->bands[band_now].system, config->bands[band_now].id);
	s->started_at = started_at;
	s->ppm = NAN;
	if (!result)
		return;
	s->carriers = result->num_cells;
	s->towers = result->num_towers;
	s->agree = result->num_agree;
	if (result->num_agree)
		s->ppm = result->ppm_offset + applied_ppm;
}

static int run_stop(void __attribute__((unused)) *obj, const void __attribute__((unused)) *args, json_out_t __attribute__((unused)) *out, char __attribute__((unused)) *why, size_t __attribute__((unused)) len)
{
	stop_asked = 1;
	return 0;
}

static const control_action_t actions[] = {
	{ .name = "stop", .help = "end the run with what is measured; it is stored only if as many towers agree as were asked for", .run = run_stop },
	{ .name = NULL }
};

typedef struct carrier {
	const char	*system, *band;
	int		channel, confirmed;
	double		freq, level, ppm;
} carrier_t;

static const control_field_t carrier_fields[] = {
	FIELD(carrier_t, system, CONTROL_TEXT, NULL, "GSM or LTE"),
	FIELD(carrier_t, band, CONTROL_TEXT, NULL, NULL),
	FIELD(carrier_t, channel, CONTROL_INT, NULL, "ARFCN or EARFCN"),
	FIELD(carrier_t, freq, CONTROL_DOUBLE, "Hz", NULL),
	FIELD(carrier_t, level, CONTROL_DOUBLE, "dBFS", "LTE: of the reference signals"),
	FIELD(carrier_t, ppm, CONTROL_DOUBLE, "ppm", "the clock's error by this carrier alone, unknown: it could not be measured"),
	FIELD(carrier_t, confirmed, CONTROL_BOOL, NULL, "its identity is decoded: a base station"),
	{ .name = NULL }
};

typedef struct ended {
	int		success;
	double		ppm;
	const char	*error, *stored, *not_stored;
} ended_t;

static const control_field_t ended_fields[] = {
	FIELD(ended_t, success, CONTROL_BOOL, NULL, NULL),
	FIELD(ended_t, ppm, CONTROL_DOUBLE, "ppm", "error of the device's clock, unknown: without success"),
	FIELD(ended_t, error, CONTROL_TEXT, NULL, "why there is no result"),
	FIELD(ended_t, stored, CONTROL_TEXT, NULL, "the file of the device's calibrations, unknown: the result is not stored"),
	FIELD(ended_t, not_stored, CONTROL_TEXT, NULL, "why a valid result is not stored, unknown: it is stored, or there is no result"),
	{ .name = NULL }
};

static const control_event_t events[] = {
	{ .name = "carrier", .help = "a carrier is measured", .fields = carrier_fields },
	{ .name = "ended", .help = "the run is over", .fields = ended_fields },
	{ .name = NULL }
};

static const control_component_t component = {
	.path = "calibration", .help = "the clock of the device against base stations",
	.status = run_fields, .status_size = sizeof(run_status_t), .get_status = get_status, .actions = actions, .events = events,
};

void progress_start(const char *where, const calibrate_config_t *run_config, double ppm, const char *(*label)(int system, int id))
{
	struct timespec t;

	config = run_config;
	applied_ppm = ppm;
	band_label = label;
	clock_gettime(CLOCK_REALTIME, &t);
	started_at = t.tv_sec + t.tv_nsec / 1e9;
	control_program("calibration", NULL);
	control_add(&component);
	control_start("recalibrate", PACKAGE_VERSION, where);
}

static void tell_carriers(void)
{
	for (; told < result->num_cells; told++) {
		const calibrate_cell_t *cell = &result->cells[told];
		int lte = (cell->system == CALIB_LTE);
		carrier_t c = {
			.system = lte ? "LTE" : "GSM", .band = band_label(cell->system, cell->gsm_band), .channel = cell->arfcn, .confirmed = cell->confirmed,
			.freq = cell->freq_hz, .level = lte ? cell->lte.rsrp_dbfs : cell->level_dbfs,
			.ppm = (lte || cell->num_measurements >= 3) ? cell->ppm_offset + applied_ppm : NAN,
		};

		control_event(&component, "carrier", &c);
	}
}

int progress_poll(const calibrate_result_t *so_far, int band)
{
	result = so_far;
	band_now = band;
	tell_carriers();
	control_poll(control_time());
	return stop_asked;
}

int progress_quote(char *buf, size_t size, const char *text)
{
	json_out_t out = { 0 };
	int rc = -ENOSPC;

	json_string(&out, NULL, text);
	if (!out.nomem && out.len < size) {
		memcpy(buf, out.text, out.len + 1);
		rc = 0;
	}
	json_free(&out);
	return rc;
}

void progress_end(const calibrate_result_t *last, const char *error, const char *stored, const char *not_stored)
{
	ended_t e = { .success = !error, .error = error, .stored = stored[0] ? stored : NULL, .ppm = error ? NAN : last->ppm_offset + applied_ppm,
		.not_stored = (!error && !stored[0] && not_stored && not_stored[0]) ? not_stored : NULL };

	result = last;
	tell_carriers();
	control_event(&component, "ended", &e);
	control_exit_code(error ? 1 : 0);
	control_stop();
	control_remove(&component);
}
