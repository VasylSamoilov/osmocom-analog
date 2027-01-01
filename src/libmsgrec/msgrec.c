/* Received messages: WAV + JSON per transmission, the newest kept (msgrec.h) */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <stddef.h>
#include <dirent.h>
#include <unistd.h>
#include <sys/stat.h>
#include "../liblogging/logging.h"
#include "msgrec.h"

const setting_t msgrec_settings[] = {
	{ "on", SETTING_BOOL, offsetof(msgrec_cfg_t, on), 0, 0, 0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "record each received transmission (audio + data)", NULL, NULL },
	{ "dir", SETTING_STRING, offsetof(msgrec_cfg_t, dir), 0, 0, MSGREC_DIR_MAX, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "the directory (made if missing); from the next message", "~/.local/share/osmocom/messages", NULL },
	{ "keep", SETTING_INT, offsetof(msgrec_cfg_t, keep), 100, 0, 1000000, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, NULL, "the newest kept, older ones deleted (0: all kept)", NULL, NULL },
	{ "min", SETTING_DOUBLE, offsetof(msgrec_cfg_t, min_s), 0.0, 0.0, 60.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " s", "a shorter message is deleted", NULL, NULL },
	{ "max", SETTING_DOUBLE, offsetof(msgrec_cfg_t, max_s), 600.0, 1.0, 86400.0, NULL, NULL,
	  SETTING_REFUSE, SETTING_LIVE, " s", "a longer one goes on in a new part", NULL, NULL },
	{ NULL },
};

void msgrec_cfg_defaults(msgrec_cfg_t *c)
{
	memset(c, 0, sizeof(*c));
	settings_defaults(msgrec_settings, c);
}

int msgrec_cfg_check(const msgrec_cfg_t *c, const char **bad)
{
	const char *b = NULL;

	if (c->keep < 0)
		b = "keep";
	else if (!(c->min_s >= 0.0 && c->min_s <= 60.0))
		b = "min";
	else if (!(c->max_s >= 1.0 && c->max_s <= 86400.0) || c->max_s <= c->min_s)
		b = "max";
	if (bad)
		*bad = b;
	return b ? -EINVAL : 0;
}

static void bump(msgrec_t *m)
{
	m->st.seq++;
}

/* "~/..." and "" (the default) to a path */
static void resolve_dir(const char *dir, char *out, size_t len)
{
	const char *home = getenv("HOME"), *xdg = getenv("XDG_DATA_HOME");

	if (!dir[0] || !strcmp(dir, msgrec_settings[1].def_text)) {
		if (xdg && xdg[0])
			snprintf(out, len, "%s/osmocom/messages", xdg);
		else
			snprintf(out, len, "%s/.local/share/osmocom/messages", home ? home : ".");
	} else if (dir[0] == '~' && (dir[1] == '/' || !dir[1]))
		snprintf(out, len, "%s%s", home ? home : "", dir + 1);
	else
		snprintf(out, len, "%s", dir);
}

/* mkdir -p */
static int make_dir(const char *path)
{
	char p[MSGREC_DIR_MAX];
	char *s;

	snprintf(p, sizeof(p), "%s", path);
	for (s = p + 1; *s; s++)
		if (*s == '/') {
			*s = '\0';
			if (mkdir(p, 0755) < 0 && errno != EEXIST)
				return -errno;
			*s = '/';
		}
	if (mkdir(p, 0755) < 0 && errno != EEXIST)
		return -errno;
	return 0;
}

void msgrec_init(msgrec_t *m, double rate, int channels, const char *program)
{
	memset(m, 0, sizeof(*m));
	m->rate = rate;
	m->channels = channels;
	m->program = program;
	msgrec_cfg_defaults(&m->cfg);
	resolve_dir(m->cfg.dir, m->st.dir, sizeof(m->st.dir));
}

static void put16(FILE *fp, unsigned v)
{
	fputc(v & 0xff, fp);
	fputc((v >> 8) & 0xff, fp);
}

static void put32(FILE *fp, uint32_t v)
{
	put16(fp, v & 0xffff);
	put16(fp, v >> 16);
}

static void wav_header(FILE *fp, int rate, int channels, uint64_t frames)
{
	uint64_t bytes = frames * channels * 2;
	uint32_t data = (bytes > 0xffffffd0ULL) ? 0xffffffd0U : (uint32_t)bytes;

	fwrite("RIFF", 1, 4, fp);
	put32(fp, 36 + data);
	fwrite("WAVEfmt ", 1, 8, fp);
	put32(fp, 16);
	put16(fp, 1);
	put16(fp, channels);
	put32(fp, rate);
	put32(fp, rate * channels * 2);
	put16(fp, channels * 2);
	put16(fp, 16);
	fwrite("data", 1, 4, fp);
	put32(fp, data);
}

/* <part's start, seconds since 1970 to the ms>-<message number>; a part of the same message keeps the number */
/* a time to whole ms (all of a message's times: the name, start and end agree) */
static long long to_ms(double t)
{
	return (long long)llround(t * 1000.0);
}

static void base_name(const msgrec_t *m, char *out, size_t len)
{
	long long ms = to_ms(m->part_start);

	snprintf(out, len, "%lld.%03d-%06lu", ms / 1000, (int)(ms % 1000), m->number);
}

/* 1 if the text before len is a message's name: <digits>.<3 digits>-<6 digits> */
static int is_base_name(const char *name, size_t len)
{
	size_t digits = strspn(name, "0123456789");

	return digits > 0 && digits + 11 <= len && name[digits] == '.' && strspn(name + digits + 1, "0123456789") == 3
		&& name[digits + 4] == '-' && strspn(name + digits + 5, "0123456789") == len - digits - 5;
}

/* A file could not be made or written: counted and logged. Returns rc */
static int failed(msgrec_t *m, const char *path, int rc)
{
	m->st.errors++;
	bump(m);
	LOGP(DWAVE, LOGL_ERROR, "Received message: '%s' cannot be written (%s).\n", path, strerror(-rc));
	return rc;
}

static int open_part(msgrec_t *m)
{
	char base[MSGREC_BASE_MAX];
	int rc;

	m->st.recording = 0;
	resolve_dir(m->cfg.dir, m->st.dir, sizeof(m->st.dir));
	rc = make_dir(m->st.dir);
	if (rc < 0)
		return failed(m, m->st.dir, rc);
	m->part_start = m->start_unix + (m->part - 1) * m->cfg.max_s;
	base_name(m, base, sizeof(base));
	snprintf(m->st.name, sizeof(m->st.name), "%s", base);
	snprintf(m->tmp_wav, sizeof(m->tmp_wav), "%s/.%s.wav", m->st.dir, base);
	m->fp = fopen(m->tmp_wav, "wb");
	if (!m->fp)
		return failed(m, m->tmp_wav, -errno);
	setvbuf(m->fp, NULL, _IOFBF, 1 << 16);
	wav_header(m->fp, (int)m->rate, m->channels, 0);
	m->frames = 0;
	m->st.recording = 1;
	m->st.length_s = 0.0;
	bump(m);
	return 0;
}

int msgrec_open(msgrec_t *m, double start_unix)
{
	if (!m->cfg.on)
		return 0;
	if (m->fp)
		msgrec_close(m, m->fields);
	m->start_unix = floor(start_unix * 1000.0) / 1000.0;	/* to the ms (to_ms() rounds it back exactly) */
	m->part = 1;
	m->number++;
	free(m->fields);
	m->fields = NULL;
	return open_part(m);
}

void msgrec_set_fields(msgrec_t *m, const char *fields)
{
	free(m->fields);
	m->fields = fields ? strdup(fields) : NULL;
}

/* by the time in the name: the one with fewer digits of seconds is the older */
static int cmp_names(const void *a, const void *b)
{
	const char *x = *(char *const *)a, *y = *(char *const *)b;
	size_t dx = strspn(x, "0123456789"), dy = strspn(y, "0123456789");

	if (dx != dy)
		return dx < dy ? -1 : 1;
	return strcmp(x, y);
}

/* the oldest beyond keep: our names only (<time>-<seq>.json), both files */
static void trim(msgrec_t *m)
{
	DIR *d;
	struct dirent *e;
	char **names = NULL, path[MSGREC_DIR_MAX + 256 + 8];
	int n = 0, cap = 0, i, nomem = 0;

	if (m->cfg.keep <= 0)
		return;
	d = opendir(m->st.dir);
	if (!d)
		return;
	while ((e = readdir(d))) {
		size_t l = strlen(e->d_name);

		if (l < 6 || strcmp(e->d_name + l - 5, ".json") || !is_base_name(e->d_name, l - 5))
			continue;
		if (n == cap) {
			char **p = realloc(names, (cap ? cap * 2 : 128) * sizeof(*names));

			if (!p) {
				nomem = 1;
				break;
			}
			names = p;
			cap = cap ? cap * 2 : 128;
		}
		names[n] = strndup(e->d_name, l - 5);
		if (!names[n]) {
			nomem = 1;
			break;
		}
		n++;
	}
	closedir(d);
	/* the oldest are known only from the whole list */
	if (!nomem && n > m->cfg.keep) {
		qsort(names, n, sizeof(*names), cmp_names);
		for (i = 0; i < n - m->cfg.keep; i++) {
			snprintf(path, sizeof(path), "%s/%s.json", m->st.dir, names[i]);
			unlink(path);
			snprintf(path, sizeof(path), "%s/%s.wav", m->st.dir, names[i]);
			unlink(path);
			m->st.deleted++;
		}
	}
	for (i = 0; i < n; i++)
		free(names[i]);
	free(names);
}

/* the open part ends: kept (renamed, its JSON), 1, or deleted (too short), 0. -errno: not written */
static int close_part(msgrec_t *m, const char *fields, int more)
{
	char wav[MSGREC_NAME_MAX + 16], json[MSGREC_NAME_MAX + 16], tmp_json[MSGREC_NAME_MAX + 16];
	double len = m->frames / m->rate, start = m->part_start;
	FILE *fp;
	int rc = 0;

	if (!m->fp)
		return 0;
	/* an error of any write since the start stays set in the stream */
	errno = 0;
	if (fflush(m->fp) != 0 || ferror(m->fp) || fseek(m->fp, 0, SEEK_SET) != 0)
		rc = errno ? -errno : -EIO;
	wav_header(m->fp, (int)m->rate, m->channels, m->frames);
	errno = 0;
	if (fclose(m->fp) != 0 && rc == 0)
		rc = errno ? -errno : -EIO;
	m->fp = NULL;
	m->st.recording = more;
	bump(m);
	if (rc == 0 && m->part == 1 && !more && len < m->cfg.min_s) {
		unlink(m->tmp_wav);
		m->st.short_dropped++;
		return 0;
	}
	snprintf(wav, sizeof(wav), "%s/%s.wav", m->st.dir, m->st.name);
	snprintf(json, sizeof(json), "%s/%s.json", m->st.dir, m->st.name);
	snprintf(tmp_json, sizeof(tmp_json), "%s/.%s.json", m->st.dir, m->st.name);
	if (rc == 0 && rename(m->tmp_wav, wav) < 0)
		rc = -errno;
	if (rc < 0)
		unlink(m->tmp_wav);
	fp = (rc == 0) ? fopen(tmp_json, "w") : NULL;
	if (fp) {
		fprintf(fp, "{\n  \"program\": \"%s\",\n  \"message\": %lu,\n  \"part\": %d,\n  \"more\": %s,\n", m->program ? m->program : "",
			m->number, m->part, more ? "true" : "false");
		fprintf(fp, "  \"start\": %lld.%03lld,\n  \"end\": %lld.%03lld,\n  \"duration_s\": %.3f,\n", to_ms(start) / 1000,
			to_ms(start) % 1000, to_ms(start + len) / 1000, to_ms(start + len) % 1000, len);
		fprintf(fp, "  \"audio\": \"%s.wav\",\n  \"sample_rate\": %d,\n  \"channels\": %d", m->st.name, (int)m->rate, m->channels);
		if (fields && fields[0])
			fprintf(fp, ",\n  %s", fields);
		fprintf(fp, "\n}\n");
		if (ferror(fp))
			rc = -EIO;
		if (fclose(fp) != 0 || (rc == 0 && rename(tmp_json, json) < 0))
			rc = -EIO;
		if (rc < 0)
			unlink(tmp_json);
	} else if (rc == 0)
		rc = -errno;
	if (rc < 0)
		return failed(m, wav, rc);
	m->st.messages++;
	bump(m);
	trim(m);
	return 1;
}

void msgrec_write(msgrec_t *m, double *const *samples, int n)
{
	int i, c;
	uint64_t max_frames;

	if (!m->fp)
		return;
	max_frames = (uint64_t)llround(m->cfg.max_s * m->rate);
	for (i = 0; i < n; i++) {
		if (m->frames >= max_frames) {
			/* a new part goes on */
			close_part(m, m->fields, 1);
			m->part++;
			if (open_part(m) < 0)
				return;
		}
		for (c = 0; c < m->channels; c++) {
			double v = samples[c][i] * 32767.0;
			int s = (v > 32767.0) ? 32767 : (v < -32768.0) ? -32768 : (int)lrint(v);

			put16(m->fp, (unsigned)(s & 0xffff));
		}
		m->frames++;
	}
	m->st.length_s = m->frames / m->rate;
}

int msgrec_close(msgrec_t *m, const char *fields)
{
	return close_part(m, fields, 0);
}

int msgrec_apply(msgrec_t *m, const msgrec_cfg_t *c)
{
	int rc = msgrec_cfg_check(c, NULL);

	if (rc < 0)
		return rc;
	if (!c->on && m->fp)
		msgrec_close(m, m->fields);
	m->cfg = *c;
	if (!m->fp)
		resolve_dir(m->cfg.dir, m->st.dir, sizeof(m->st.dir));
	bump(m);
	return 0;
}

void msgrec_get_cfg(const msgrec_t *m, msgrec_cfg_t *c)
{
	*c = m->cfg;
}

void msgrec_get_status(const msgrec_t *m, msgrec_status_t *s)
{
	*s = m->st;
}

void msgrec_reset(msgrec_t *m)
{
	if (m->fp)
		msgrec_close(m, m->fields);
	bump(m);
}

void msgrec_reset_counters(msgrec_t *m)
{
	m->st.messages = m->st.short_dropped = m->st.deleted = m->st.errors = 0;
	bump(m);
}

void msgrec_exit(msgrec_t *m)
{
	msgrec_reset(m);
	free(m->fields);
	m->fields = NULL;
}
