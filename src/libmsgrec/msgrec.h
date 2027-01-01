/* Received messages: one per transmission, its audio (WAV, 16 bit PCM) and its data (JSON) side
 * by side, the newest kept (the control API pattern, docs/TODO.md LIB-19).
 *
 * The caller says when a transmission starts (msgrec_open: its time), gives the audio
 * (msgrec_write) and ends it (msgrec_close, with its own fields for the JSON: frequency, the
 * tone or code heard, levels ...). A message longer than max is closed and goes on in the next
 * (part 2, 3 ...). One shorter than min is deleted. The files are written hidden (".name.wav")
 * and renamed when complete, the JSON last: a reader sees whole messages only. After each
 * message the oldest beyond keep are deleted (both files).
 *
 *   <dir>/<time>-<seq>.wav   e.g. 1796139012.345-000001.wav
 *   <dir>/<time>-<seq>.json
 *
 * The time in the name, and start and end in the JSON, are seconds since 1970 (UTC), to the ms.
 *
 * Single thread: the caller's DSP thread (the audio goes through stdio's buffer).
 */

#ifndef _MSGREC_H
#define _MSGREC_H

#include <stdio.h>
#include <stdint.h>
#include "../libsettings/settings.h"

#define MSGREC_DIR_MAX		256
#define MSGREC_BASE_MAX		48	/* a message's name: <time>-<number> */
#define MSGREC_NAME_MAX		(MSGREC_DIR_MAX + MSGREC_BASE_MAX + 16)
#define MSGREC_FIELDS_MAX	2048

typedef struct msgrec_cfg {
	int		on;
	char		dir[MSGREC_DIR_MAX];	/* "": $XDG_DATA_HOME/osmocom/messages (~/.local/share/...) */
	int		keep;		/* the newest kept (0: all) */
	double		min_s;		/* shorter ones deleted */
	double		max_s;		/* longer ones go on in a new part */
} msgrec_cfg_t;

extern const setting_t msgrec_settings[];

typedef struct msgrec_status {
	unsigned long	seq;		/* change counter */
	int		recording;	/* a message is open */
	char		name[MSGREC_BASE_MAX]; /* its base name (no extension), or the last one's */
	double		length_s;	/* the open one's so far */
	char		dir[MSGREC_DIR_MAX]; /* the directory in use */
	unsigned long	messages;	/* written */
	unsigned long	short_dropped;	/* shorter than min */
	unsigned long	deleted;	/* beyond keep */
	unsigned long	errors;		/* could not write */
} msgrec_status_t;

typedef struct msgrec {
	double		rate;
	int		channels;
	const char	*program;	/* "osmoradio" in the JSON */
	msgrec_cfg_t	cfg;
	msgrec_status_t	st;
	FILE		*fp;
	char		tmp_wav[MSGREC_NAME_MAX];
	uint64_t	frames;
	double		start_unix;	/* the open message's start */
	double		part_start;	/* its part's start */
	int		part;
	unsigned long	number;		/* messages opened (the <seq> in the name) */
	char		*fields;	/* the last open's fields (for a part's split) */
} msgrec_t;

void msgrec_cfg_defaults(msgrec_cfg_t *c);
int msgrec_cfg_check(const msgrec_cfg_t *c, const char **bad);
void msgrec_init(msgrec_t *m, double rate, int channels, const char *program);
void msgrec_exit(msgrec_t *m);
/* on -> off closes a message open; another dir: from the next message */
int msgrec_apply(msgrec_t *m, const msgrec_cfg_t *c);
void msgrec_get_cfg(const msgrec_t *m, msgrec_cfg_t *c);
void msgrec_get_status(const msgrec_t *m, msgrec_status_t *s);
/* a message open is closed (kept if long enough); the settings kept */
void msgrec_reset(msgrec_t *m);
void msgrec_reset_counters(msgrec_t *m);

/* a transmission starts at start_unix (seconds since 1970, UTC); nothing if off; 0 or -errno */
int msgrec_open(msgrec_t *m, double start_unix);
/* audio, -1 .. 1 (clipped), channels as given at init; split at max (fields: the open's, as
 * given to msgrec_set_fields) */
void msgrec_write(msgrec_t *m, double *const *samples, int n);
/* 1: kept, 0: shorter than min or none was open, -errno: it could not be written.
 * fields: JSON members ("\"a\": 1, \"b\": \"x\"", no braces) of the caller, or NULL */
int msgrec_close(msgrec_t *m, const char *fields);
/* the fields a split part gets (the open message's so far) */
void msgrec_set_fields(msgrec_t *m, const char *fields);

#endif
