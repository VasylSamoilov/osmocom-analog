/* The calls of a mobile station in a call (legs): AMPS, NMT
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

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stddef.h>
#include <stdbool.h>
#include <errno.h>
#include <sys/time.h>
#include "../libsample/sample.h"
#include "../libjitter/jitter.h"
#include "../libtones/tones.h"
#include "legs.h"
#include "call.h"

const char *leg_state_name(enum leg_state state)
{
	switch (state) {
	case LEG_NONE: return "none";
	case LEG_SETUP: return "setup";
	case LEG_ALERTING: return "waiting";
	case LEG_ACTIVE: return "active";
	case LEG_HELD: return "held";
	case LEG_CONF: return "conference";
	}
	return "invalid";
}

int legs_callref(const struct mobile_leg *leg, int callref0, int i)
{
	return (i == 0) ? callref0 : leg[i].callref;
}

int legs_heard(const struct mobile_leg *leg, int callref0, int i)
{
	if (!legs_callref(leg, callref0, i))
		return 0;
	if (i == 0)
		return leg[0].state != LEG_HELD && leg[0].state != LEG_ALERTING;
	return leg[1].state == LEG_SETUP || leg[1].state == LEG_ACTIVE || leg[1].state == LEG_CONF;
}

int legs_open(struct mobile_leg *leg, int callref, enum leg_origin origin, const char *number, const char *name)
{
	struct mobile_leg *second = &leg[1];
	int rc;

	if (second->callref)
		return -EBUSY;
	memset(second, 0, sizeof(*second));
	rc = jitter_create(&second->dejitter, name, 8000, JITTER_AUDIO);
	if (rc < 0)
		return rc;
	second->jitter_init = 1;
	second->callref = callref;
	second->origin = origin;
	snprintf(second->number, sizeof(second->number), "%s", number ? number : "");
	second->state = LEG_NONE;
	return 0;
}

void legs_close(struct mobile_leg *leg, int cause)
{
	struct mobile_leg *second = &leg[1];

	if (second->callref && cause > 0)
		call_up_release(second->callref, cause);
	if (second->jitter_init)
		jitter_destroy(&second->dejitter);
	memset(second, 0, sizeof(*second));
}

/* audio of a leg towards the mobile into its ring (for the other leg in the conference) */
static void leg_ring_put(struct mobile_leg *leg, const sample_t *spl, int n)
{
	int i;

	for (i = 0; i < n; i++) {
		leg->ring[leg->ring_in] = spl[i];
		leg->ring_in = (leg->ring_in + 1) % LEG_SPL_RING;
		if (leg->ring_in == leg->ring_out)
			leg->ring_out = (leg->ring_out + 1) % LEG_SPL_RING;
	}
}

static void leg_ring_get(struct mobile_leg *leg, sample_t *spl, int n)
{
	int i;

	for (i = 0; i < n; i++) {
		if (leg->ring_out == leg->ring_in) {
			spl[i] = 0;
			continue;
		}
		spl[i] = leg->ring[leg->ring_out];
		leg->ring_out = (leg->ring_out + 1) % LEG_SPL_RING;
	}
}

void legs_mix_down(struct mobile_leg *leg, int callref0, const sample_t *a, const sample_t *b, sample_t *out, int n)
{
	int i, h0 = legs_heard(leg, callref0, 0), h1 = legs_heard(leg, callref0, 1);

	for (i = 0; i < n; i++)
		out[i] = (h0 ? a[i] : 0.0) + ((h1 && b) ? b[i] : 0.0);
	if (leg[0].state == LEG_CONF && leg[1].state == LEG_CONF) {
		leg_ring_put(&leg[0], a, n);
		leg_ring_put(&leg[1], b, n);
	}
}

void legs_up_audio(struct mobile_leg *leg, int callref0, sample_t *spl)
{
	sample_t other[160], mix[160];
	int i, j;

	if (!leg[1].callref) {
		if (leg[0].state != LEG_HELD)
			call_up_audio(callref0, spl, 160);
		return;
	}
	if (leg[0].state == LEG_CONF && leg[1].state == LEG_CONF) {
		for (i = 0; i < 2; i++) {
			leg_ring_get(&leg[1 - i], other, 160);
			for (j = 0; j < 160; j++)
				mix[j] = spl[j] + other[j];
			call_up_audio(legs_callref(leg, callref0, i), mix, 160);
		}
		return;
	}
	for (i = 0; i < 2; i++) {
		if (legs_heard(leg, callref0, i))
			call_up_audio(legs_callref(leg, callref0, i), spl, 160);
	}
}

/* the call waiting tones of the tonesets used (one per program in practice) */
#define CW_TONESETS	4
static struct {
	char		name[32];
	tones_data_t	data;
} cw_tonesets[CW_TONESETS];
static int cw_tonesets_num;

int legs_cw_tone_start(tones_t *cw_tone, const char *toneset)
{
	int i;

	for (i = 0; i < cw_tonesets_num; i++)
		if (!strcmp(cw_tonesets[i].name, toneset))
			break;
	if (i == cw_tonesets_num) {
		if (cw_tonesets_num == CW_TONESETS)
			return -1;
		if (tones_init(&cw_tonesets[i].data, toneset, TONES_TDATA_SLIN16HOST) < 0)
			return -1;
		snprintf(cw_tonesets[i].name, sizeof(cw_tonesets[i].name), "%s", toneset);
		cw_tonesets_num++;
	}
	tones_set_tone(&cw_tonesets[i].data, cw_tone, TONES_TONE_CW);
	return (cw_tone->data) ? 0 : -1;
}

void legs_cw_tone(const struct mobile_leg *leg, tones_t *cw_tone, sample_t *samples, int n)
{
	int16_t spl[n];
	sample_t tone[n];
	int i;

	if (!leg[1].callref || leg[1].state != LEG_ALERTING || !cw_tone->data)
		return;
	memset(spl, 0, sizeof(spl));
	tones_read_tone(cw_tone, spl, n);
	int16_to_samples_speech(tone, spl, n);
	for (i = 0; i < n; i++)
		samples[i] += tone[i];
}
