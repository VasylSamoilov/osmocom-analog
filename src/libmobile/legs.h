#pragma once

/*
 * The calls of the network a mobile station in a call has (AMPS, NMT): the first one is the call
 * of its transaction (leg 0, its callref kept by the radio system), a second one (leg 1) is made
 * by the mobile or comes in while it is in a call (waiting). At most these two. Which of them the
 * mobile hears and talks to: leg 0 unless held or waiting; leg 1 while it is made (its ringback),
 * active or in the conference. In the conference both are heard and each gets the mobile and the
 * other one.
 */

/* to be included after libsample/sample.h, libjitter/jitter.h and libtones/tones.h (they have no
 * include guards) */

enum leg_origin {
	LEG_FIRST,		/* the call the mobile has been assigned for */
	LEG_DIALED,		/* made by the mobile */
	LEG_WAITING,		/* came in while the mobile was in a call */
};

enum leg_state {
	LEG_NONE,		/* no call */
	LEG_SETUP,		/* made, not answered yet (its ringback and tones are heard) */
	LEG_ALERTING,		/* a waiting call, the mobile is told (call waiting tone) */
	LEG_ACTIVE,		/* the mobile talks with it */
	LEG_HELD,		/* on hold (the network is notified) */
	LEG_CONF,		/* in the conference of both */
};

#define LEG_SPL_RING	1600	/* 200 ms of the downlink of a leg at 8 kHz, for the conference */

struct mobile_leg {
	int			callref;		/* 0: none (leg 0: the transaction's callref) */
	enum leg_origin		origin;
	enum leg_state		state;
	char			number[33];		/* the other party: dialled, or calling */
	int			jitter_init;		/* dejitter created (leg 1; leg 0 uses the sender's) */
	jitter_t		dejitter;		/* its audio from the network */
	sample_t		ring[LEG_SPL_RING];	/* its audio towards the mobile, for the other leg in a conference */
	int			ring_in, ring_out;
};

const char *leg_state_name(enum leg_state state);
/* the callref of leg i (leg 0: callref0, the transaction's) */
int legs_callref(const struct mobile_leg *leg, int callref0, int i);
/* the leg is heard by the mobile (its audio goes to the mobile) */
int legs_heard(const struct mobile_leg *leg, int callref0, int i);
/* the second call (leg[1]) is set up with its dejitter (named after the channel); -EBUSY: there is one */
int legs_open(struct mobile_leg *leg, int callref, enum leg_origin origin, const char *number, const char *name);
/* the second call ends; a cause > 0 releases it towards the network */
void legs_close(struct mobile_leg *leg, int cause);
/* towards the mobile: the audio of the legs it hears (a: leg 0, b: leg 1, 8 kHz), summed into out */
void legs_mix_down(struct mobile_leg *leg, int callref0, const sample_t *a, const sample_t *b, sample_t *out, int n);
/* from the mobile (160 samples at 8 kHz): to the legs it talks to */
void legs_up_audio(struct mobile_leg *leg, int callref0, sample_t *spl);
/* the call waiting tone of the toneset (libtones TONES_TONE_CW) into cw_tone; -1: the toneset has none */
int legs_cw_tone_start(tones_t *cw_tone, const char *toneset);
/* the call waiting tone added to the audio towards the mobile, while leg 1 waits */
void legs_cw_tone(const struct mobile_leg *leg, tones_t *cw_tone, sample_t *samples, int n);
