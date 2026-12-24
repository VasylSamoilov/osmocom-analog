/* The RF squelch of a channel on the control socket */

#include <stdio.h>
#include <stddef.h>
#include <errno.h>
#include <math.h>
#include "../libcontrol/control.h"
#include "squelch.h"

typedef struct squelch_cfg {
	int	automatic;
	double	threshold;
} squelch_cfg_t;

static const setting_t settings[] = {
	{ .name = "auto", .type = SETTING_BOOL, .offset = offsetof(squelch_cfg_t, automatic), .range = SETTING_REFUSE, .apply = SETTING_LIVE,
	  .help = "threshold 10 dB above the noise, measured for half a second when it is switched on: nobody may transmit then; later it only goes down. Switched off, the threshold stays as it is" },
	{ .name = "threshold", .type = SETTING_DOUBLE, .offset = offsetof(squelch_cfg_t, threshold), .min = -200.0, .max = 50.0,
	  .range = SETTING_REFUSE, .apply = SETTING_LIVE, .unit = " dB", .help = "a fixed threshold; setting it ends auto" },
	{ .name = NULL }
};

/* --squelch <dB> | auto */
static const char *choose_option(const void *cfg, char *value, size_t len)
{
	const squelch_cfg_t *c = cfg;

	if (c->automatic)
		snprintf(value, len, "auto");
	else
		/* 0 means auto there */
		snprintf(value, len, "%.15g", (c->threshold == 0.0) ? -0.01 : c->threshold);
	return "squelch";
}

static const control_option_t options[] = {
	{ .setting = "auto", .choose = choose_option },
	{ .setting = "threshold", .choose = choose_option },
	{ .setting = NULL }
};

typedef struct squelch_status {
	double	level, threshold_now;
	int	open, lost;
} squelch_status_t;

static const control_field_t fields[] = {
	{ .name = "level", .type = CONTROL_DOUBLE, .offset = offsetof(squelch_status_t, level), .unit = "dB", .help = "the last RF level" },
	{ .name = "threshold_now", .type = CONTROL_DOUBLE, .offset = offsetof(squelch_status_t, threshold_now), .unit = "dB", .help = "the one in use, with auto the one found" },
	{ .name = "open", .type = CONTROL_BOOL, .offset = offsetof(squelch_status_t, open), .help = "the signal is heard" },
	{ .name = "lost", .type = CONTROL_BOOL, .offset = offsetof(squelch_status_t, lost), .help = "too weak for so long that a call ends" },
	{ .name = NULL }
};

static void get_cfg(void *obj, void *cfg)
{
	const squelch_t *squelch = obj;
	squelch_cfg_t *c = cfg;

	c->automatic = squelch->auto_state;
	c->threshold = squelch->preset_db;
}

static int apply(void *obj, const void *cfg, char *why, size_t len)
{
	squelch_t *squelch = obj;
	const squelch_cfg_t *c = cfg;

	if (c->automatic && !squelch->auto_state) {
		squelch_set_auto(squelch);
	} else if (!c->automatic && squelch->auto_state && c->threshold == squelch->preset_db) {
		/* the threshold found so far stays; 0 is none yet */
		if (squelch->threshold_db == 0.0) {
			snprintf(why, len, "the noise is not measured yet, give a threshold");
			return -EAGAIN;
		}
		squelch_set_threshold(squelch, squelch->threshold_db);
	}
	else if (!c->automatic || c->threshold != squelch->preset_db)
		squelch_set_threshold(squelch, c->threshold);
	return 0;
}

static void get_status(void *obj, void *status)
{
	const squelch_t *squelch = obj;
	squelch_status_t *s = status;

	s->level = squelch->level_db;
	s->threshold_now = squelch->threshold_db;
	s->open = !squelch->mute_state;
	s->lost = squelch->loss_state;
}

const control_component_t squelch_component = {
	.help = "squelch by the RF level", .settings = settings, .cfg_size = sizeof(squelch_cfg_t), .get_cfg = get_cfg, .apply = apply, .options = options,
	.status = fields, .status_size = sizeof(squelch_status_t), .get_status = get_status,
};
