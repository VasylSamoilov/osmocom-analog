/* The RF squelch: opening, muting, loss, and its threshold changed while it runs */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libsquelch/squelch.h"

#define BLOCK	0.01
#define MUTE	0.1
#define LOSS	1.0

void osmo_cc_set_log_cat(int cat);
void osmo_cc_set_log_cat(int cat) { (void)cat; }

static int fails;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* the last result; lost: blocks that told the loss */
static enum squelch_result run(squelch_t *s, double level, double seconds, int *lost)
{
	enum squelch_result result = SQUELCH_OPEN;
	int i;

	for (i = 0; i < lrint(seconds / BLOCK); i++) {
		result = squelch(s, level, BLOCK);
		if (result == SQUELCH_LOSS && lost)
			(*lost)++;
	}
	return result;
}

int main(void)
{
	struct { int automatic; double threshold; } cfg;
	const control_component_t *c = &squelch_component;
	int lost = 0;
	char why[100];
	squelch_t s;

	logging_init();
	squelch_init(&s, "1", 0.0, MUTE, LOSS);
	check(run(&s, -90.0, 1.0, NULL) == SQUELCH_MUTE && fabs(s.threshold_db + 80.0) < 0.01, "automatic: 10 dB above the noise");
	check(run(&s, -70.0, 0.5, NULL) == SQUELCH_OPEN, "a signal opens it");
	check(run(&s, -90.0, 0.5, &lost) == SQUELCH_MUTE && !lost && run(&s, -90.0, 2.0, &lost) == SQUELCH_MUTE && lost == 1, "muted, then lost once");

	run(&s, -75.0, 2.0, NULL);
	check(run(&s, -75.0, 0.5, NULL) == SQUELCH_OPEN && fabs(s.threshold_db + 80.0) < 0.01, "more noise opens it, the threshold does not rise");
	squelch_set_auto(&s);
	check(run(&s, -75.0, 1.0, NULL) == SQUELCH_MUTE && fabs(s.threshold_db + 65.0) < 0.01, "switched on again it is found anew");

	c->get_cfg(&s, &cfg);
	cfg.threshold = -100.0;
	check(cfg.automatic && c->apply(&s, &cfg, why, sizeof(why)) == 0 && run(&s, -75.0, 1.0, NULL) == SQUELCH_OPEN && s.threshold_db == -100.0, "a fixed threshold ends auto");
	c->get_cfg(&s, &cfg);
	check(!cfg.automatic && cfg.threshold == -100.0, "both settings show it");
	cfg.automatic = 1;
	check(c->apply(&s, &cfg, why, sizeof(why)) == 0 && run(&s, -75.0, 1.0, NULL) == SQUELCH_MUTE && fabs(s.threshold_db + 65.0) < 0.01, "auto by its setting");
	c->get_cfg(&s, &cfg);
	cfg.automatic = 0;
	check(c->apply(&s, &cfg, why, sizeof(why)) == 0 && !s.auto_state && fabs(s.threshold_db + 65.0) < 0.01 && s.preset_db == s.threshold_db, "auto off alone: the threshold stays");
	squelch_init(&s, "1", 0.0, MUTE, LOSS);
	c->get_cfg(&s, &cfg);
	cfg.automatic = 0;
	check(c->apply(&s, &cfg, why, sizeof(why)) == -EAGAIN && s.auto_state, "refused while there is none yet");
	cfg.threshold = -90.0;
	check(c->apply(&s, &cfg, why, sizeof(why)) == 0 && s.threshold_db == -90.0, "taken with a threshold");
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
