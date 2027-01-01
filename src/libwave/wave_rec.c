/* wave recording: WAV (RF64 past 4 GB, auxi), raw, SDRangel .sdriq, SigMF; seamless file rotation
 *
 * (C) 2016 by Andreas Eversberg <jolly@eversberg.eu>
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * The caller's thread puts encoded samples in a ring (wave_write()), the file thread writes them. Rotation:
 * the file thread opens the next file in advance (header written) and switches at an exact byte position of
 * the sample stream (a frame boundary), then finishes the old file (sizes, RF64, auxi stop time). The
 * caller's thread never waits for it; no sample is lost or doubled.
 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <math.h>
#include <unistd.h>
#include <signal.h>
#include <pthread.h>
#include <time.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/radio_priority.h"
#include "wave.h"
#include "wave_int.h"
#ifdef HAVE_FLAC
#include "wave_flac.h"
#endif

#define WAVE_WRITE_CHUNK	(1 << 20)	/* written in pieces, so room comes back while the disk is slow */
#ifndef WAVE_RIFF_LIMIT
#define WAVE_RIFF_LIMIT		0xffffffffULL	/* RIFF size past this: RF64 (a test build sets it lower) */
#endif
#ifndef WAVE_DISK_MARGIN
#define WAVE_DISK_MARGIN	(64ULL << 20)	/* free space below this: the recording stops (a test build sets it) */
#endif
#ifndef WAVE_DISK_CHECK
#define WAVE_DISK_CHECK		(16ULL << 20)	/* checked after so many bytes */
#endif
#define WAVE_TRAILER		24	/* empty 'cue ' and 'LIST' chunk */
#define WAVE_AUXI		164	/* SDR#, HDSDR, SDRangel: start and stop time, centre frequency, ... */
#define SPLIT_NONE		UINT64_MAX
#define NAME_MAX_LEN		1024

/* finish values */
#define FINISH_STOP		1	/* destroy: write the rest, then end */
#define FINISH_FAILED		2	/* write error: the thread has ended */
#define FINISH_DISK		3	/* disk full: the file is finished, the thread has ended */

struct wave_rec_priv {
	enum wave_container_type container;
	sample_raw_t	raw;		/* how the samples encode (libsample) */
	double		centre_freq;	/* of the file being written, WAV: 'auxi' chunk if not 0 */
	double		centre_next;	/* of the files after it (wave_rec_set_centre()), under the lock */
	double		centre_opened;	/* of the file opened in advance */
	int		may_fail;	/* a failure ends only this recording */
	double		start_time;	/* of the recording's first sample */
	int		legacy;
	int		iq;		/* SigMF: complex */
	/* the file being written */
	char		name[NAME_MAX_LEN];
	int		index;		/* 1 = the first file */
	uint64_t	file_pos;	/* stream position (bytes) of its first sample */
	double		file_start;	/* time of its first sample */
	/* rotation */
	char		*pattern;	/* names of the next files: strftime, %n */
	double		split_seconds;
	uint64_t	split_bytes;
	int		split_align;	/* files start at multiples of split_seconds of the wall clock */
	uint64_t	pos;		/* bytes taken from the ring, all files */
	uint64_t	split_pos;	/* the next switch, SPLIT_NONE */
	char		*split_name;	/* a name given for it (wave_rec_next()) */
	FILE		*next_fp;	/* opened in advance */
	char		next_name[NAME_MAX_LEN];
	pthread_mutex_t	lock;		/* wave_rec_next() requests */
	int		req;
	uint64_t	req_pos;
	char		*req_name;
	unsigned	rotate_seen;
	int		settings_changed;	/* wave_rec_split() */
	uint64_t	settings_pos;	/* the stream position (bytes) it was called at */
	uint64_t	due_pos;	/* an automatic split already due is not before this */
	int		split_auto;	/* split_pos from the settings (not a request) */
	uint64_t	split_base;	/* after a failed split: the next automatic one counts from here */
	int		split_failures;
	int		in_overflow;	/* wave_write(): dropping samples now */
	/* free space */
	int		space_on;	/* registered: the estimate and its warnings */
	dev_t		space_dev;
	char		space_mount[256];
	int		space_warned;	/* 1: under 1 h, 2: under 10 min, 3: under 1 min */
	double		space_info_at;	/* recording time of the next estimate at INFO */
	uint64_t	replaced;	/* bytes of the file --overwrite replaced (the test hook's free space) */
	int		map_n;		/* a channel map: the file's channels, each from map[] (a program channel or
					 * WAVE_MAP_MIX), of prog_channels written; 0: none */
	int		map[WAVE_MAX_CHANNELS];
	int		prog_channels;
	uint64_t	frames;		/* the length if known (wave_rec_opts.frames; FLAC's estimate), 0: not */
	uint64_t	disk_next;	/* pos of the next free space check */
	int		stream_warned;
};

/* defaults for recordings created later (options), and SIGHUP */
static double split_seconds_default;
static uint64_t split_bytes_default;
static int split_align_default;
static int overwrite_ok;	/* --overwrite: an output that exists is replaced (else refused) */
static char *write_channels_default;	/* --write-channels: the map of every audio recording */
static unsigned rotate_count;	/* atomic (lock free: async signal safe) */

static double now_time(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_REALTIME, &ts);
	return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static int ends_with(const char *s, const char *end)
{
	size_t ls = strlen(s), le = strlen(end);

	return ls >= le && !strcasecmp(s + ls - le, end);
}

enum wave_encoding wave_parse_encoding(const char *name)
{
	static const struct { const char *name; enum wave_encoding e; } names[] = {
		{ "u8", WAVE_ENC_PCM_U8 }, { "s8", WAVE_ENC_PCM_S8 }, { "s16", WAVE_ENC_PCM_16 }, { "s24", WAVE_ENC_PCM_24 },
		{ "s24in32", WAVE_ENC_PCM_24IN32 }, { "s32", WAVE_ENC_PCM_32 }, { "f32", WAVE_ENC_FLOAT_32 }, { "f64", WAVE_ENC_FLOAT_64 },
		{ "alaw", WAVE_ENC_ALAW }, { "ulaw", WAVE_ENC_ULAW },
	};
	unsigned i;

	for (i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
		if (!strcmp(name, names[i].name))
			return names[i].e;
	}
	return WAVE_ENC_NONE;
}

enum wave_container_type wave_container_of_name(const char *filename)
{
	if (ends_with(filename, ".sdriq"))
		return WAVE_CONT_SDRIQ;
	if (sigmf_name(filename))
		return WAVE_CONT_SIGMF;
	if (ends_with(filename, ".flac"))
		return WAVE_CONT_FLAC;
	return WAVE_CONT_WAV;
}

/*
 * sizes and durations
 */

int wave_parse_size(const char *text, uint64_t *bytes)
{
	char *end;
	double v, mul = 1.0;

	v = strtod(text, &end);
	if (end == text || v < 0)
		return -EINVAL;
	if (*end) {
		switch (*end) {
		case 'k': case 'K': mul = 1e3; break;
		case 'M': mul = 1e6; break;
		case 'G': mul = 1e9; break;
		case 'T': mul = 1e12; break;
		default: return -EINVAL;
		}
		end++;
		/* Ki, Mi, Gi, Ti: 1024 based (GNU coreutils) */
		if (*end == 'i') {
			mul = (mul == 1e3) ? 1024.0 : (mul == 1e6) ? 1048576.0 : (mul == 1e9) ? 1073741824.0 : 1099511627776.0;
			end++;
		}
		if (*end == 'B')
			end++;
		if (*end)
			return -EINVAL;
	}
	*bytes = v * mul;
	return 0;
}

int wave_parse_duration(const char *text, double *seconds)
{
	char *end;
	double v;

	v = strtod(text, &end);
	if (end == text || v < 0)
		return -EINVAL;
	if (!*end || !strcmp(end, "s"))
		*seconds = v;
	else if (!strcmp(end, "m"))
		*seconds = v * 60.0;
	else if (!strcmp(end, "h"))
		*seconds = v * 3600.0;
	else
		return -EINVAL;
	return 0;
}

void wave_rec_set_split_defaults(double seconds, uint64_t bytes, int align)
{
	split_seconds_default = seconds;
	split_bytes_default = bytes;
	split_align_default = align;
}

int wave_rec_option(int which, const char *arg)
{
	double s;
	uint64_t b;

	switch (which) {
	case WAVE_REC_OPT_SPLIT_TIME:
		if (wave_parse_duration(arg, &s) < 0 || s <= 0) {
			fprintf(stderr, "Invalid time '%s' (seconds, or with s, m, h: 300, 5m, 1h)\n", arg);
			return -EINVAL;
		}
		split_seconds_default = s;
		return 0;
	case WAVE_REC_OPT_SPLIT_SIZE:
		if (wave_parse_size(arg, &b) < 0 || b < 65536) {
			fprintf(stderr, "Invalid size '%s' (bytes, or with k, M, G (1000) or Ki, Mi, Gi (1024): 4G, 3.5Gi; at least 64k)\n", arg);
			return -EINVAL;
		}
		split_bytes_default = b;
		return 0;
	case WAVE_REC_OPT_SPLIT_ALIGN:
		split_align_default = 1;
		return 0;
	case WAVE_REC_OPT_NO_SPACE_CHECK:
		wave_space_check_set(0);
		return 0;
	case WAVE_REC_OPT_READ_SKIP_BAD:
		wave_skip_bad_default = 1;
		return 0;
	case WAVE_REC_OPT_OVERWRITE:
		overwrite_ok = 1;
		return 0;
	case WAVE_REC_OPT_READ_CHANNELS: {
		int map[WAVE_MAX_CHANNELS], n = wave_parse_write_map(arg, WAVE_MAX_CHANNELS, map), i;

		/* "mix", one channel to all, or one per channel (the count is checked at the open) */
		for (i = 0; n > 1 && i < n; i++)
			if (map[i] == WAVE_MAP_MIX)
				n = -1;
		if (n < 0) {
			fprintf(stderr, "--read-channels: mix, <n> or <n>,<m>,... (file channels, 1 based), not '%s'\n", arg);
			return -EINVAL;
		}
		wave_read_channels_default = strdup(arg);
		return 0;
	}
	case WAVE_REC_OPT_WRITE_CHANNELS: {
		int map[WAVE_MAX_CHANNELS];

		if (wave_parse_write_map(arg, WAVE_MAX_CHANNELS, map) < 0) {
			fprintf(stderr, "--write-channels: a list of mix or <n> (program channels, 1 based), one per file channel, not '%s'\n", arg);
			return -EINVAL;
		}
		write_channels_default = strdup(arg);
		return 0;
	}
	}
	return -EINVAL;
}

int wave_parse_write_map(const char *text, int channels, int *map)
{
	const char *p = text;
	int n = 0;

	while (*p) {
		if (n == WAVE_MAX_CHANNELS)
			return -EINVAL;
		if (!strncmp(p, "mix", 3)) {
			map[n++] = WAVE_MAP_MIX;
			p += 3;
		} else {
			char *end;
			long v = strtol(p, &end, 10);

			if (end == p || v < 1 || v > channels)
				return -EINVAL;
			map[n++] = (int)v - 1;
			p = end;
		}
		if (*p == ',') {
			p++;
			if (!*p)
				return -EINVAL;
		} else if (*p)
			return -EINVAL;
	}
	return (n) ? n : -EINVAL;
}

static int exists_file(const char *name)
{
	struct stat st;

	return stat(name, &st) == 0 && S_ISREG(st.st_mode);
}

int wave_overwrite_is_on(void)
{
	return overwrite_ok;
}

int wave_output_check(const char *filename, enum wave_container_type container)
{
	char meta[NAME_MAX_LEN], data[NAME_MAX_LEN];
	const char *name = filename;

	/* stdout, a pipe, a FIFO, a device (/dev/null): no file to lose */
	if (overwrite_ok || !strcmp(filename, "-"))
		return 0;
	if (container == WAVE_CONT_SIGMF) {
		if (sigmf_names(filename, meta, data, sizeof(meta)) < 0)
			return 0;	/* the open says why */
		name = exists_file(meta) ? meta : exists_file(data) ? data : NULL;
	} else if (!exists_file(filename))
		name = NULL;
	if (!name)
		return 0;
	LOGP(DWAVE, LOGL_ERROR, "'%s' exists: give --overwrite to replace it.\n", name);
	return -EEXIST;
}

void wave_rec_print_help(void)
{
#ifdef HAVE_FLAC
	printf("    (Audio files to write: a name ending in .flac is FLAC, 16 or 24 bit, up\n");
	printf("    to 8 channels; libFLAC is loaded when used. FLAC audio is read as any\n");
	printf("    other file. FLAC is for audio only: IQ files and recordings are WAV/RF64,\n");
	printf("    .sdriq, SigMF or raw.)\n");
#endif
	printf("    --rec-split-time <time>\n");
	printf("        Every recording (audio, IQ, MPX) goes on in a new file after this time:\n");
	printf("        seconds, or with s, m, h (300, 5m, 1h). With splitting, the file name given\n");
	printf("        is a template for all files, the first one too: %%n is the file counter\n");
	printf("        from 0, with a width as printf (%%03n: 000, 001 ...; past the width it goes\n");
	printf("        on: 1000 ..., so give long runs more width), and strftime codes of the\n");
	printf("        file's first sample (rec-%%05n-%%Y%%m%%d-%%H%%M%%S.wav). Without %%, -%%03n goes\n");
	printf("        before the extension (rec.wav: rec-000.wav, rec-001.wav ...). These files\n");
	printf("        never overwrite one (-1, -2 ... added on a clash). Without splitting the\n");
	printf("        name is the file's name, as given (an existing one: see --overwrite).\n");
	printf("        SIGHUP: a new file now; for a recording without splitting the first file\n");
	printf("        keeps its name, the next ones come from the template (rec-001.wav ...).\n");
	printf("        A recording into a pipe or to stdout (-) is never split: a pipe carries\n");
	printf("        exactly one stream.\n");
	printf("        A full disk or a write error ends the program (exit status 1); the file\n");
	printf("        is finished as far as it was written.\n");
	printf("    --rec-split-size <size>\n");
	printf("        ... or when a file reaches this size: k, M, G = 1000, Ki, Mi, Gi = 1024\n");
	printf("        (4G, 3.5Gi). FLAC: the size of the samples (as WAV), the files are\n");
	printf("        smaller.\n");
	printf("    --rec-split-align\n");
	printf("        The files start at multiples of --rec-split-time of the clock (300 s:\n");
	printf("        :00, :05, :10 ...).\n");
	printf("    --read-skip-bad\n");
	printf("        A file name to read may be a list: a glob pattern in quotes ('rec-*.wav',\n");
	printf("        sorted), a .m3u/.m3u8 file, @<file> or @- (the names from stdin), one name\n");
	printf("        per line, # lines left out, relative to the list's folder. The files are\n");
	printf("        one stream without gaps (same rate and channels). A file that cannot be\n");
	printf("        read or does not fit ends the stream there; with this option it is left\n");
	printf("        out (logged, with the gap it leaves) and the next one follows.\n");
	printf("    --read-channels mix | <n> | <n>,<m>,...\n");
	printf("        Every audio file read: the program's channels from the file's (1 based):\n");
	printf("        mix = all of them mixed, <n> = file channel n to every channel, <n>,<m>\n");
	printf("        = one file channel per program channel (2,1 swaps). (default: the same\n");
	printf("        channels, a mono file to all) Not for I/Q files.\n");
	printf("    --write-channels <map>\n");
	printf("        Every audio file written: one entry per file channel, mix (all of the\n");
	printf("        program's channels mixed) or <n> (program channel n): mix = mono of a\n");
	printf("        stereo signal, 2 = its right channel, 2,1 swapped, 1,1 mono to both.\n");
	printf("        (default: the program's channels) Not for I/Q files.\n");
	printf("    --overwrite\n");
	printf("        A file to write that exists is refused (an error before anything is\n");
	printf("        written); this replaces it. Pipes, FIFOs, devices and stdout are written\n");
	printf("        to anyway; the files of splitting never overwrite one.\n");
	printf("    --no-space-check\n");
	printf("        Each recording logs how long the free space lasts at the rate of all\n");
	printf("        recordings on that filesystem, warns at 1 h, 10 min and 1 min left, and\n");
	printf("        stops (the program ends) when less than 64 MiB are free. This turns it\n");
	printf("        off (compressing or network filesystems); a write that fails still ends\n");
	printf("        the program.\n");
}

void wave_rec_set_centre(wave_rec_t *rec, double centre_freq)
{
	struct wave_rec_priv *priv = rec->priv;

	if (!priv)
		return;
	pthread_mutex_lock(&priv->lock);
	priv->centre_next = centre_freq;
	pthread_mutex_unlock(&priv->lock);
}

void wave_rec_rotate_all(void)
{
	__atomic_fetch_add(&rotate_count, 1, __ATOMIC_RELAXED);
}

/*
 * file names
 */

/* strftime of the time t (local); %n, %<width>n, %0<width>n: the counter (file index - 1, from 0, printf style,
 * past the width it goes on); an existing file gets -1, -2 ... before its extension */
static int expand_name(char *out, size_t size, const char *pattern, double t, int index, enum wave_container_type container)
{
	char tmp[NAME_MAX_LEN], num[16], base[NAME_MAX_LEN], meta[NAME_MAX_LEN], data[NAME_MAX_LEN];
	const char *p, *q, *ext;
	size_t n = 0;
	struct tm tm;
	time_t s = t;
	int i, l, zero, width;

	for (p = pattern; *p && n + 32 < sizeof(tmp); p++) {
		if (p[0] == '%') {
			/* %[0][width]n */
			q = p + 1;
			zero = (*q == '0');
			if (zero)
				q++;
			for (width = 0; *q >= '0' && *q <= '9' && width < 100; q++)
				width = width * 10 + (*q - '0');
			if (*q == 'n') {
				n += snprintf(tmp + n, sizeof(tmp) - n, (zero) ? "%0*d" : "%*d", (width > 20) ? 20 : width, index - 1);
				p = q;
				continue;
			}
		}
		if (p[0] == '%' && p[1] == '%') {
			tmp[n++] = *p++;
			tmp[n++] = *p;
			continue;
		}
		tmp[n++] = *p;
	}
	tmp[n] = '\0';
	localtime_r(&s, &tm);
	if (!strftime(base, sizeof(base), tmp, &tm) || !base[0])
		return -EINVAL;
	/* never overwrite */
	for (i = 0; ; i++) {
		if (i == 0)
			snprintf(out, size, "%s", base);
		else {
			ext = (container == WAVE_CONT_SIGMF && (ends_with(base, ".sigmf-meta") || ends_with(base, ".sigmf-data")))
				? base + strlen(base) - 11 : strrchr(base, '.');
			if (!ext || strchr(ext, '/'))
				ext = base + strlen(base);
			l = ext - base;
			snprintf(num, sizeof(num), "-%d", i);
			snprintf(out, size, "%.*s%s%s", l, base, num, ext);
		}
		if (container == WAVE_CONT_SIGMF) {
			if (sigmf_names(out, meta, data, sizeof(meta)) < 0)
				return -EINVAL;
			if (access(meta, F_OK) && access(data, F_OK))
				return 0;
		} else if (access(out, F_OK))
			return 0;
		if (i > 999)
			return -EEXIST;
	}
}

/* the pattern of the files: the name as given if it has % codes, else <name>-%03n<ext> (as ffmpeg's segments) */
static char *derive_pattern(const char *filename, enum wave_container_type container)
{
	const char *ext;
	char *pat;
	size_t l;

	if (strchr(filename, '%'))
		return strdup(filename);
	if (container == WAVE_CONT_SIGMF && (ends_with(filename, ".sigmf-meta") || ends_with(filename, ".sigmf-data")))
		ext = filename + strlen(filename) - 11;
	else {
		ext = strrchr(filename, '.');
		if (!ext || strchr(ext, '/'))
			ext = filename + strlen(filename);
	}
	l = ext - filename;
	pat = malloc(strlen(filename) + 8);
	if (pat)
		sprintf(pat, "%.*s-%%03n%s", (int)l, filename, ext);
	return pat;
}

/*
 * headers
 */

/* Windows SYSTEMTIME, local time (as SDR#, HDSDR and SDRangel write it) */
static void put_systemtime(uint8_t *p, double t)
{
	time_t s = t;
	struct tm tm;

	localtime_r(&s, &tm);
	put16(p, tm.tm_year + 1900, 0);
	put16(p + 2, tm.tm_mon + 1, 0);
	put16(p + 4, tm.tm_wday, 0);
	put16(p + 6, tm.tm_mday, 0);
	put16(p + 8, tm.tm_hour, 0);
	put16(p + 10, tm.tm_min, 0);
	put16(p + 12, tm.tm_sec, 0);
	put16(p + 14, (int)((t - s) * 1000.0), 0);
}

/* RIFF/RF64, JUNK/ds64, fmt, [auxi], [fact], data: 80 bytes for PCM, 94 with fact, 172 more with auxi */
static int make_header(wave_rec_t *rec, uint8_t *h, uint64_t data_bytes, int sizes_known, double start, double centre)
{
	int frame = rec->bytes * rec->channels, tag, fmt_size, len, pad;
	uint64_t riff, frames = data_bytes / frame;
	int rf64, auxi;

	switch (rec->encoding) {
	case WAVE_ENC_FLOAT_32:
	case WAVE_ENC_FLOAT_64:
		tag = 3;
		break;
	case WAVE_ENC_ALAW:
		tag = 6;
		break;
	case WAVE_ENC_ULAW:
		tag = 7;
		break;
	default:
		tag = 1;
	}
	fmt_size = (tag == 1) ? 16 : 18;
	auxi = (centre != 0.0);
	len = 12 + 36 + 8 + fmt_size + ((auxi) ? 8 + WAVE_AUXI : 0) + ((rec->fact) ? 12 : 0) + 8;
	pad = data_bytes & 1;
	riff = len - 8 + data_bytes + pad + ((rec->trailer) ? WAVE_TRAILER : 0);
	rf64 = (sizes_known && riff > WAVE_RIFF_LIMIT);

	memcpy(h, (rf64) ? "RF64" : "RIFF", 4);
	put32(h + 4, (!sizes_known || rf64) ? 0xffffffff : riff, 0);
	memcpy(h + 8, "WAVE", 4);
	/* JUNK reserved for ds64 (EBU Tech 3306) */
	memset(h + 12, 0, 36);
	memcpy(h + 12, (rf64) ? "ds64" : "JUNK", 4);
	put32(h + 16, 28, 0);
	if (rf64) {
		put64(h + 20, riff, 0);
		put64(h + 28, data_bytes, 0);
		put64(h + 36, frames, 0);
	}
	memcpy(h + 48, "fmt ", 4);
	put32(h + 52, fmt_size, 0);
	put16(h + 56, tag, 0);
	put16(h + 58, rec->channels, 0);
	put32(h + 60, rec->samplerate, 0);
	put32(h + 64, rec->samplerate * frame, 0);
	put16(h + 68, frame, 0);
	put16(h + 70, rec->bytes * 8, 0);
	if (fmt_size == 18)
		put16(h + 72, 0, 0);
	len = 56 + fmt_size;
	if (auxi) {
		memcpy(h + len, "auxi", 4);
		put32(h + len + 4, WAVE_AUXI, 0);
		memset(h + len + 8, 0, WAVE_AUXI);
		put_systemtime(h + len + 8, start);
		if (sizes_known)
			put_systemtime(h + len + 24, start + (double)frames / rec->samplerate);
		put32(h + len + 40, (centre > 0xffffffff) ? 0 : (uint32_t)(centre + 0.5), 0);
		put32(h + len + 44, rec->samplerate, 0);
		len += 8 + WAVE_AUXI;
	}
	if (rec->fact) {
		memcpy(h + len, "fact", 4);
		put32(h + len + 4, 4, 0);
		put32(h + len + 8, (!sizes_known || frames > 0xffffffff) ? 0xffffffff : frames, 0);
		len += 12;
	}
	memcpy(h + len, "data", 4);
	put32(h + len + 4, (!sizes_known || rf64) ? 0xffffffff : data_bytes, 0);
	return len + 8;
}

/* open a file and write its header (sizes not known yet: a file left by a killed process still reads);
 * quiet: no log of a failure (a split failing again) */
static FILE *open_output(wave_rec_t *rec, const char *filename, double start, double centre, int *stream_p, int quiet)
{
	struct wave_rec_priv *priv = rec->priv;
	char meta[NAME_MAX_LEN], data[NAME_MAX_LEN];
	uint8_t header[512];
	struct stat st;
	FILE *fp;
	int len = 0;

	if (priv->container == WAVE_CONT_SIGMF) {
		/* the metadata first, then the samples into <name>.sigmf-data */
		if (sigmf_names(filename, meta, data, sizeof(meta)) < 0
		 || sigmf_write_meta(meta, rec->encoding, priv->raw.big, priv->iq, rec->channels, rec->samplerate, centre, start) < 0) {
			if (!quiet)
				LOGP(DWAVE, LOGL_ERROR, "Failed to write SigMF metadata for '%s'! (errno %d)\n", filename, errno);
			return NULL;
		}
		fp = fopen(data, "w");
	} else if (!priv->legacy && !strcmp(filename, "-"))
		fp = stdout;
	else
		fp = fopen(filename, "w");
	if (!fp) {
		if (!quiet)
			LOGP(DWAVE, LOGL_ERROR, "Failed to open recording file '%s'! (errno %d)\n", filename, errno);
		return NULL;
	}
	/* a pipe (or other file that cannot seek): the header is written now, the sizes not known */
	*stream_p = (fstat(fileno(fp), &st) < 0 || !S_ISREG(st.st_mode));
	if (priv->container == WAVE_CONT_FLAC) {
#ifdef HAVE_FLAC
		/* FLAC: the PCM written into libFLAC's encoder (its header at the close, if the file can seek) */
		FILE *enc = wave_flac_open_write(fp, rec->channels, rec->bytes * 8, rec->samplerate, priv->frames);

		if (!enc) {
			if (fp != stdout)
				fclose(fp);
			return NULL;
		}
		return enc;
#else
		LOGP(DWAVE, LOGL_ERROR, "'%s': built without FLAC support (--with-flac, libFLAC).\n", filename);
		if (fp != stdout)
			fclose(fp);
		return NULL;
#endif
	}
	if (priv->container == WAVE_CONT_WAV)
		len = make_header(rec, header, 0, 0, start, centre);
	if (priv->container == WAVE_CONT_SDRIQ) {
		sdriq_header(header, rec->samplerate, centre, start, (rec->encoding == WAVE_ENC_PCM_16) ? 16 : 24);
		len = SDRIQ_HEADER;
	}
	if (len && fwrite(header, 1, len, fp) != (size_t)len) {
		if (!quiet)
			LOGP(DWAVE, LOGL_ERROR, "Failed to write to recording WAVE file '%s'! (errno %d)\n", filename, errno);
		if (fp != stdout)
			fclose(fp);
		return NULL;
	}
	return fp;
}

/* WAV: pad byte, empty chunks, the header with the sizes (RF64 past 4 GB); then closed */
static void finish_output(wave_rec_t *rec, FILE *fp, uint64_t data_bytes, double start, int stream)
{
	static const uint8_t trailer[WAVE_TRAILER] = { 'c', 'u', 'e', ' ', 4, 0, 0, 0, 0, 0, 0, 0, 'L', 'I', 'S', 'T', 4, 0, 0, 0, 'a', 'd', 't', 'l' };
	uint8_t header[512];
	int len;

	if (!stream && rec->priv->container == WAVE_CONT_WAV) {
		if (data_bytes & 1)
			fputc(0, fp);
		if (rec->trailer)
			fwrite(trailer, 1, sizeof(trailer), fp);
		len = make_header(rec, header, data_bytes, 1, start, rec->priv->centre_freq);
		if (fseeko(fp, 0, SEEK_SET) < 0 || fwrite(header, 1, len, fp) != (size_t)len)
			LOGP(DWAVE, LOGL_ERROR, "Failed to write the WAVE header! (errno %d)\n", errno);
		else if (!memcmp(header, "RF64", 4))
			LOGP(DWAVE, LOGL_NOTICE, "WAVE file is past 4 GB: written as RF64.\n");
	}
	if (fp == stdout)
		fflush(fp);
	else if (fclose(fp))
		LOGP(DWAVE, LOGL_ERROR, "Failed to close the recording file! (errno %d)\n", errno);
}

/*
 * file thread
 */

static int frame_bytes(wave_rec_t *rec)
{
	return rec->bytes * rec->channels;
}

/* the automatic split of the file being written, SPLIT_NONE if none */
static uint64_t auto_split(wave_rec_t *rec)
{
	struct wave_rec_priv *priv = rec->priv;
	/* from the file's start, or from a split that failed (then the next one after it) */
	uint64_t fb = frame_bytes(rec), file_frame = ((priv->split_base > priv->file_pos) ? priv->split_base : priv->file_pos) / fb;
	uint64_t frame = SPLIT_NONE, f, lim;
	double t, next;

	if (priv->split_seconds > 0) {
		if (priv->split_align) {
			/* the next multiple of the time on the clock */
			t = priv->start_time + (double)file_frame / rec->samplerate;
			next = (floor(t / priv->split_seconds + 1e-9) + 1.0) * priv->split_seconds;
			f = ceil((next - priv->start_time) * rec->samplerate - 1e-6);
		} else
			f = file_frame + (uint64_t)(priv->split_seconds * rec->samplerate + 0.5);
		if (f <= file_frame)
			f = file_frame + 1;
		frame = f;
	}
	if (priv->split_bytes) {
		f = file_frame + ((priv->split_bytes / fb) ? priv->split_bytes / fb : 1);
		if (f < frame)
			frame = f;
	}
	if (frame == SPLIT_NONE)
		return SPLIT_NONE;
	/* settings given late: a split already due is at the sample they were given at (or now) */
	lim = (priv->due_pos > priv->pos) ? priv->due_pos : priv->pos;
	return (frame * fb < lim) ? lim : frame * fb;
}

/* a split that cannot be done: going on in the file, the next try at the next split; logged once */
static void split_failed(wave_rec_t *rec, const char *why)
{
	struct wave_rec_priv *priv = rec->priv;

	if (!priv->split_failures++)
		LOGP(DWAVE, LOGL_ERROR, "%s: going on in '%s' (further failed splits are counted, not logged).\n", why, priv->name);
	priv->split_base = (priv->split_pos > priv->pos) ? priv->split_pos : priv->pos + 1;
	free(priv->split_name);
	priv->split_name = NULL;
	priv->split_pos = SPLIT_NONE;
	priv->split_auto = 0;
}

/* the next file, opened in advance */
static void open_next(wave_rec_t *rec)
{
	struct wave_rec_priv *priv = rec->priv;
	double start = priv->start_time + (double)(priv->split_pos / frame_bytes(rec)) / rec->samplerate;
	int stream, rc = 0;

	if (priv->split_name)
		snprintf(priv->next_name, sizeof(priv->next_name), "%s", priv->split_name);
	else {
		/* the pattern may be replaced by wave_rec_split() */
		pthread_mutex_lock(&priv->lock);
		rc = (!priv->pattern) ? -EINVAL : expand_name(priv->next_name, sizeof(priv->next_name), priv->pattern, start, priv->index + 1, priv->container);
		pthread_mutex_unlock(&priv->lock);
	}
	if (rc < 0) {
		split_failed(rec, "No name for the next recording file");
		return;
	}
	pthread_mutex_lock(&priv->lock);
	priv->centre_opened = priv->centre_next;
	pthread_mutex_unlock(&priv->lock);
	priv->next_fp = open_output(rec, priv->next_name, start, priv->centre_opened, &stream, priv->split_failures > 0);
	if (!priv->next_fp)
		split_failed(rec, "The next recording file cannot be opened");
}

/* the file opened in advance, not needed: closed and removed (SigMF: both files) */
static void drop_next(wave_rec_t *rec)
{
	struct wave_rec_priv *priv = rec->priv;
	char meta[NAME_MAX_LEN], data[NAME_MAX_LEN];

	if (priv->next_fp != stdout)
		fclose(priv->next_fp);
	priv->next_fp = NULL;
	if (priv->container == WAVE_CONT_SIGMF && sigmf_names(priv->next_name, meta, data, sizeof(meta)) == 0) {
		unlink(meta);
		unlink(data);
	} else
		unlink(priv->next_name);
}

/* at split_pos: the old file finished, the new one goes on */
static void switch_file(wave_rec_t *rec)
{
	struct wave_rec_priv *priv = rec->priv;
	FILE *old = rec->fp;

	finish_output(rec, old, rec->data_bytes, priv->file_start, 0);
	LOGP(DWAVE, LOGL_NOTICE, "*** WAVE file %s written (%.3f s), going on in %s.\n", priv->name,
		(double)(rec->data_bytes / frame_bytes(rec)) / rec->samplerate, priv->next_name);
	__atomic_store_n(&rec->fp, priv->next_fp, __ATOMIC_RELEASE);
	priv->next_fp = NULL;
	snprintf(priv->name, sizeof(priv->name), "%s", priv->next_name);
	priv->centre_freq = priv->centre_opened;
	priv->index++;
	priv->file_pos = priv->pos;
	priv->file_start = priv->start_time + (double)(priv->pos / frame_bytes(rec)) / rec->samplerate;
	rec->data_bytes = 0;
	free(priv->split_name);
	priv->split_name = NULL;
	priv->split_pos = SPLIT_NONE;
	priv->split_auto = 0;
	if (priv->split_failures) {
		LOGP(DWAVE, LOGL_NOTICE, "WAVE file: split again after %d failed split(s).\n", priv->split_failures);
		priv->split_failures = 0;
	}
}

/* requests (wave_rec_next(), SIGHUP) and automatic splits; ring_pos: the stream position of writep */
static void check_split(wave_rec_t *rec, uint64_t ring_pos)
{
	struct wave_rec_priv *priv = rec->priv;
	unsigned rc = __atomic_load_n(&rotate_count, __ATOMIC_RELAXED);
	uint64_t at = SPLIT_NONE;
	char *name = NULL;
	int changed = 0;

	pthread_mutex_lock(&priv->lock);
	if (priv->req) {
		priv->req = 0;
		at = priv->req_pos;
		name = priv->req_name;
		priv->req_name = NULL;
	}
	/* wave_rec_split(): the new settings at once, instead of an automatic split waiting */
	if (priv->settings_changed) {
		priv->settings_changed = 0;
		priv->due_pos = priv->settings_pos;
		changed = 1;
	}
	pthread_mutex_unlock(&priv->lock);
	if (changed && priv->split_auto) {
		if (priv->next_fp)
			drop_next(rec);
		priv->split_pos = SPLIT_NONE;
		priv->split_auto = 0;
		priv->split_base = 0;
	}
	/* SIGHUP: at the end of the last block written */
	if (rc != priv->rotate_seen) {
		priv->rotate_seen = rc;
		if (ring_pos < at)
			at = ring_pos;
	}
	if (at != SPLIT_NONE || name) {
		if (rec->stream) {
			if (!priv->stream_warned)
				LOGP(DWAVE, LOGL_NOTICE, "A recording into a pipe is not split.\n");
			priv->stream_warned = 1;
			free(name);
			return;
		}
		if (at < priv->pos)
			at = priv->pos;
		/* an earlier split than the one prepared: the prepared file is given up */
		if (at < priv->split_pos || name) {
			if (priv->next_fp)
				drop_next(rec);
			free(priv->split_name);
			priv->split_name = name;
			priv->split_pos = at;
			priv->split_auto = 0;
			name = NULL;
		}
		free(name);
	}
	if (priv->split_pos == SPLIT_NONE && !rec->stream && (priv->split_seconds > 0 || priv->split_bytes)) {
		priv->split_pos = auto_split(rec);
		priv->split_auto = 1;
	}
	/* opened about 1 s before it is needed */
	if (priv->split_pos != SPLIT_NONE && !priv->next_fp && priv->split_pos - priv->pos <= (uint64_t)rec->samplerate * frame_bytes(rec))
		open_next(rec);
}

/*
 * a failed recording ends the program: the handler (the app's main loop flag) is called once, the exit
 * status is made non-zero at exit
 */

static void (*fatal_handler)(int error);
static int fatal_error;		/* atomic: the first failure */
static int atexit_done;

static void wave_atexit(void)
{
	int err = __atomic_load_n(&fatal_error, __ATOMIC_ACQUIRE);

	if (!err)
		return;
	/* everything has been shut down normally (main returned or exit()): the status says it failed */
	fflush(NULL);
	_exit(1);
}

void wave_set_fatal_handler(void (*fn)(int error))
{
	fatal_handler = fn;
	if (!atexit_done) {
		atexit_done = 1;
		atexit(wave_atexit);
	}
	/* failed before: now */
	if (fn && __atomic_load_n(&fatal_error, __ATOMIC_ACQUIRE))
		fn(__atomic_load_n(&fatal_error, __ATOMIC_ACQUIRE));
}

int wave_fatal_error(void)
{
	return __atomic_load_n(&fatal_error, __ATOMIC_ACQUIRE);
}

static void fatal(wave_rec_t *rec, int error)
{
	int expected = 0;

	LOGP(DWAVE, LOGL_ERROR, "Recording to '%s' failed (%s)%s\n", rec->priv->name,
		(error == -ENOSPC) ? "disk full" : "write error", (fatal_handler && !rec->priv->may_fail) ? ": the program ends." : ".");
	if (rec->priv->may_fail)
		return;
	if (__atomic_compare_exchange_n(&fatal_error, &expected, error, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE) && fatal_handler)
		fatal_handler(error);
}

/* free space on the file's disk; below the margin the recording ends with its file finished */
/* the free space checked each WAVE_DISK_CHECK bytes, at least every 10 s of samples */
static uint64_t disk_step(wave_rec_t *rec)
{
	uint64_t ten_s = (uint64_t)rec->samplerate * frame_bytes(rec) * 10;

	return (ten_s < WAVE_DISK_CHECK) ? ten_s : WAVE_DISK_CHECK;
}

static int disk_full(wave_rec_t *rec)
{
	struct wave_rec_priv *priv = rec->priv;
	struct statvfs sv;
	uint64_t free_bytes, test;
	double rate, left, t;
	char a[32];
	int fd = fileno(rec->fp);

#ifdef HAVE_FLAC
	/* FLAC: its file (the PCM rate an upper bound of what it writes) */
	if (fd < 0)
		fd = wave_flac_fileno(rec->fp);
#endif
	/* --no-space-check: only an actual write error ends it */
	if (rec->stream || !wave_space_check_is_on() || fd < 0 || fstatvfs(fd, &sv) < 0)
		return 0;
	free_bytes = (uint64_t)sv.f_bavail * sv.f_frsize;
	/* test hook: the free space given, and what an overwritten file freed, less what was written since */
	if (getenv("WAVE_TEST_FREE") && wave_parse_size(getenv("WAVE_TEST_FREE"), &test) == 0) {
		test += priv->replaced;
		free_bytes = (test > priv->pos) ? test - priv->pos : 0;
	}
	if (free_bytes < WAVE_DISK_MARGIN)
		return 1;
	/* how long it lasts at the rates of all recordings on this filesystem */
	if (priv->space_on) {
		rate = wave_space_rate(priv->space_dev);
		if (rate > 0) {
			left = (free_bytes - WAVE_DISK_MARGIN) / rate;
			t = (double)(priv->pos / frame_bytes(rec)) / rec->samplerate;
			if ((left < 60.0 && priv->space_warned < 3) || (left < 600.0 && priv->space_warned < 2) || (left < 3600.0 && priv->space_warned < 1)) {
				priv->space_warned = (left < 60.0) ? 3 : (left < 600.0) ? 2 : 1;
				LOGP(DWAVE, LOGL_NOTICE, "WAVE file: free space lasts less than %s: %s free on %s.\n",
					(left < 60.0) ? "1 min" : (left < 600.0) ? "10 min" : "1 h", wave_space_text(a, sizeof(a), free_bytes), priv->space_mount);
			}
			/* every 10 min of recording */
			if (t >= priv->space_info_at) {
				wave_space_estimate_log(LOGL_INFO, priv->space_mount, free_bytes, rate);
				priv->space_info_at = t + 600.0;
			}
		}
	}
	return 0;
}

static void *record_child(void *arg)
{
	wave_rec_t *rec = (wave_rec_t *)arg;
	struct wave_rec_priv *priv = rec->priv;
	int to_write, to_end, len, readp, writep, avail, stop;
	struct timespec t0, t1;
	double t, longest = 0.0;

	/* auxiliary (a file, not the radio): not the radio path's priority it inherited */
	radio_priority_normal();
	priv->rotate_seen = __atomic_load_n(&rotate_count, __ATOMIC_RELAXED);
	priv->disk_next = disk_step(rec);
	while (1) {
		/* the stop before the write pointer: wave_destroy_record() sets it after the last
		 * wave_write(), so this write pointer has that write's samples. (Loaded after it, a
		 * stale write pointer and a stop of later dropped the last block: LIB-13.) */
		stop = __atomic_load_n(&rec->finish, __ATOMIC_ACQUIRE);
		readp = rec->buffer_readp;
		writep = __atomic_load_n(&rec->buffer_writep, __ATOMIC_ACQUIRE);
		/* how much data is in buffer */
		avail = (rec->buffer_size + writep - readp) % rec->buffer_size;
		check_split(rec, priv->pos + avail);
		to_write = avail;
		if (priv->split_pos != SPLIT_NONE) {
			/* switched when the new file gets samples (none at the very end: no empty file) */
			if (priv->pos == priv->split_pos && priv->next_fp && avail > 0) {
				switch_file(rec);
				continue;
			}
			if ((uint64_t)to_write > priv->split_pos - priv->pos)
				to_write = priv->split_pos - priv->pos;
		}
		if (to_write == 0) {
			if (stop && avail == 0)
				break;
			usleep((wave_blocking) ? WAVE_POLL_US_BLOCKING : WAVE_POLL_US);
			continue;
		}
		/* only write up to the end of buffer, in pieces */
		to_end = rec->buffer_size - readp;
		if (to_end < to_write)
			to_write = to_end;
		if (to_write > WAVE_WRITE_CHUNK)
			to_write = WAVE_WRITE_CHUNK;
		/* write */
		errno = 0;
		clock_gettime(CLOCK_MONOTONIC, &t0);
		len = fwrite(rec->buffer + readp, 1, to_write, rec->fp);
		clock_gettime(CLOCK_MONOTONIC, &t1);
		t = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) * 1e-9;
		if (t > longest)
			longest = t;
		rec->data_bytes += len;
		priv->pos += len;
		/* increment read pointer */
		readp += len;
		if (readp == rec->buffer_size)
			readp = 0;
		__atomic_store_n(&rec->buffer_readp, readp, __ATOMIC_RELEASE);
		/* quit on error: the program ends (critical) */
		if (len != to_write) {
			int err = errno;
			LOGP(DWAVE, LOGL_ERROR, "Failed to write to recording WAVE file '%s'! (errno %d: %s)\n", priv->name, err, strerror(err));
			rec->error = (err == ENOSPC) ? -ENOSPC : -EIO;
			__atomic_store_n(&rec->finish, FINISH_FAILED, __ATOMIC_RELEASE);
			fatal(rec, rec->error);
			return NULL;
		}
		/* low disk: stop cleanly */
		if (priv->pos >= priv->disk_next) {
			priv->disk_next = priv->pos + disk_step(rec);
			if (disk_full(rec)) {
				LOGP(DWAVE, LOGL_ERROR, "Less than %llu MB free on the disk: recording to '%s' stopped (%.3f s in it).\n",
					WAVE_DISK_MARGIN >> 20, priv->name, (double)(rec->data_bytes / frame_bytes(rec)) / rec->samplerate);
				finish_output(rec, rec->fp, rec->data_bytes, priv->file_start, rec->stream);
				__atomic_store_n(&rec->fp, NULL, __ATOMIC_RELEASE);
				__atomic_store_n(&rec->finish, FINISH_DISK, __ATOMIC_RELEASE);
				fatal(rec, -ENOSPC);
				return NULL;
			}
		}
	}
	LOGP(DWAVE, LOGL_DEBUG, "WAVE file: longest write %.1f ms (buffer %.3f s)\n", longest * 1e3,
		(double)rec->buffer_size / frame_bytes(rec) / rec->samplerate);

	return NULL;
}

/*
 * API
 */

static int record_open(wave_rec_t *rec, const char *filename, int samplerate, int channels, double max_deviation, const wave_rec_opts_t *opts, int legacy);

int wave_create_record(wave_rec_t *rec, const char *filename, int samplerate, int channels, double max_deviation)
{
	return record_open(rec, filename, samplerate, channels, max_deviation, NULL, 1);
}

int wave_create_record_opts(wave_rec_t *rec, const char *filename, int samplerate, int channels, double max_deviation, const wave_rec_opts_t *opts)
{
	return record_open(rec, filename, samplerate, channels, max_deviation, opts, 0);
}

static void record_free(wave_rec_t *rec)
{
	struct wave_rec_priv *priv = rec->priv;

	free(rec->buffer);
	rec->buffer = NULL;
	if (priv) {
		if (priv->space_on)
			wave_space_unregister(rec);
		free(priv->pattern);
		free(priv->split_name);
		free(priv->req_name);
		pthread_mutex_destroy(&priv->lock);
		free(priv);
		rec->priv = NULL;
	}
	if (rec->fp) {
		if (rec->fp != stdout)
			fclose(rec->fp);
		rec->fp = NULL;
	}
}

/* legacy: as wave_create_record() did (empty chunks after the data, "-" is a file) */
static int record_open(wave_rec_t *rec, const char *filename, int samplerate, int channels, double max_deviation, const wave_rec_opts_t *opts, int legacy)
{
	static const wave_rec_opts_t zero_opts;	/* NULL: all zero */
	enum wave_encoding encoding;
	struct wave_rec_priv *priv;
	int rc, sigmf_ok, stream;
	struct stat st;

	int map[WAVE_MAX_CHANNELS], map_n = 0, c;

	if (!opts)
		opts = &zero_opts;
	encoding = (opts->encoding) ? opts->encoding : WAVE_ENC_PCM_16;
	memset(rec, 0, sizeof(*rec));
	rec->samplerate = samplerate;
	rec->channels = channels;
	rec->max_deviation = max_deviation;
	if (channels < 1 || channels > WAVE_MAX_CHANNELS || samplerate <= 0) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: Cannot write %d channel(s) at %d Hz!\n", channels, samplerate);
		return -EINVAL;
	}
	/* the file's channels: the caller's map, else --write-channels (audio, not I/Q), else the program's */
	if (opts->map_n) {
		map_n = opts->map_n;
		memcpy(map, opts->map, sizeof(map));
	} else if (write_channels_default && !opts->iq) {
		map_n = wave_parse_write_map(write_channels_default, channels, map);
		if (map_n < 0) {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: --write-channels '%s' does not fit the %d channel(s) written to '%s'.\n",
				write_channels_default, channels, filename);
			return -EINVAL;
		}
	}
	if (map_n) {
		if (map_n > WAVE_MAX_CHANNELS)
			return -EINVAL;
		for (c = 0; c < map_n; c++) {
			if (map[c] != WAVE_MAP_MIX && (map[c] < 0 || map[c] >= channels)) {
				LOGP(DWAVE, LOGL_ERROR, "WAVE error: Channel map wants channel %d, but %d channel(s) are written to '%s'.\n",
					map[c] + 1, channels, filename);
				return -EINVAL;
			}
		}
		rec->channels = map_n;
	}
	priv = rec->priv = calloc(1, sizeof(*priv));
	if (!priv)
		return -ENOMEM;
	if (map_n) {
		priv->map_n = map_n;
		memcpy(priv->map, map, sizeof(map));
		priv->prog_channels = channels;
	}
	priv->frames = (opts) ? opts->frames : 0;
	pthread_mutex_init(&priv->lock, NULL);
	priv->legacy = legacy;
	priv->container = (opts) ? opts->container : WAVE_CONT_WAV;
	/* a name *.flac is FLAC (the programs' recordings ask for WAV, the default) */
	if (priv->container == WAVE_CONT_WAV && ends_with(filename, ".flac"))
		priv->container = WAVE_CONT_FLAC;
	priv->centre_freq = priv->centre_next = (opts) ? opts->centre_freq : 0.0;
	priv->may_fail = (opts) ? opts->may_fail : 0;
	priv->start_time = (opts && opts->start_time) ? opts->start_time : now_time();
	priv->split_pos = SPLIT_NONE;
	priv->split_seconds = split_seconds_default;
	priv->split_bytes = split_bytes_default;
	priv->split_align = split_align_default;
	priv->iq = (priv->container == WAVE_CONT_SIGMF && opts->iq);

	/* the samples */
	if (priv->container == WAVE_CONT_RAW && opts->raw) {
		priv->raw = *opts->raw;
		encoding = wave_encoding_of(priv->raw.type);
	} else {
		if (priv->container == WAVE_CONT_SDRIQ && encoding == WAVE_ENC_PCM_24)
			encoding = WAVE_ENC_PCM_24IN32; /* SDRangel's 24 bit */
		wave_raw_of(&priv->raw, encoding, (opts && (priv->container == WAVE_CONT_RAW || priv->container == WAVE_CONT_SIGMF)) ? opts->big : 0);
	}
	rec->encoding = encoding;
	rec->bytes = wave_encoding_bytes(encoding);
	/* what each container can hold */
	sigmf_ok = (encoding == WAVE_ENC_PCM_U8 || encoding == WAVE_ENC_PCM_S8 || encoding == WAVE_ENC_PCM_16 || encoding == WAVE_ENC_PCM_32
		|| encoding == WAVE_ENC_FLOAT_32 || encoding == WAVE_ENC_FLOAT_64);
	if (!rec->bytes
	 || (priv->container == WAVE_CONT_WAV && (encoding == WAVE_ENC_PCM_S8 || encoding == WAVE_ENC_PCM_24IN32))
	 || (priv->container == WAVE_CONT_SDRIQ && (channels != 2 || (encoding != WAVE_ENC_PCM_16 && encoding != WAVE_ENC_PCM_24IN32)))
	 || (priv->container == WAVE_CONT_SIGMF && (!sigmf_ok || (opts->iq && (channels & 1))))
	 || (priv->container == WAVE_CONT_FLAC && ((encoding != WAVE_ENC_PCM_16 && encoding != WAVE_ENC_PCM_24) || rec->channels > 8))) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: Cannot write %s with %d channel(s) in this container!\n", wave_encoding_name(encoding), channels);
		record_free(rec);
		return -EINVAL;
	}
	/* FLAC: libFLAC there and the rate one it holds, before the file is created (or an old one replaced) */
	if (priv->container == WAVE_CONT_FLAC) {
		if (opts && opts->iq) {
			LOGP(DWAVE, LOGL_ERROR, "'%s': " WAVE_FLAC_AUDIO_ONLY "\n", filename);
			record_free(rec);
			return -EINVAL;
		}
#ifdef HAVE_FLAC
		if (wave_flac_check_write(rec->channels, rec->bytes * 8, samplerate) < 0) {
#else
		{
			LOGP(DWAVE, LOGL_ERROR, "'%s': built without FLAC support (--with-flac, libFLAC).\n", filename);
#endif
			record_free(rec);
			return -EINVAL;
		}
	}
	rec->fact = (priv->container == WAVE_CONT_WAV && encoding != WAVE_ENC_PCM_U8 && encoding != WAVE_ENC_PCM_16
		&& encoding != WAVE_ENC_PCM_24 && encoding != WAVE_ENC_PCM_32);
	/* the empty chunks after the data, as wave_create_record() wrote them */
	rec->trailer = legacy;

	/* splitting on: the name is a template, the first file too (never overwrites); else the name as given
	 * (overwritten, as always), the next files of a later split or SIGHUP from the template */
	priv->index = 1;
	priv->file_start = priv->start_time;
	priv->pattern = derive_pattern(filename, priv->container);
	/* a pipe (stdout, a FIFO) carries exactly one stream: its name as given, never split */
	if ((priv->split_seconds > 0 || priv->split_bytes) && strcmp(filename, "-") && !(stat(filename, &st) == 0 && !S_ISREG(st.st_mode))) {
		if (!priv->pattern || expand_name(priv->name, sizeof(priv->name), priv->pattern, priv->start_time, 1, priv->container) < 0) {
			LOGP(DWAVE, LOGL_ERROR, "Cannot make a file name of '%s'!\n", filename);
			record_free(rec);
			return -EINVAL;
		}
	} else {
		snprintf(priv->name, sizeof(priv->name), "%s", filename);
		/* the name as given: one that exists is not replaced unless --overwrite */
		if (wave_output_check(priv->name, priv->container) < 0) {
			record_free(rec);
			return -EEXIST;
		}
		if (stat(priv->name, &st) == 0 && S_ISREG(st.st_mode))
			priv->replaced = (uint64_t)st.st_size;
	}

	rec->fp = open_output(rec, priv->name, priv->start_time, priv->centre_freq, &stream, 0);
	if (!rec->fp) {
		record_free(rec);
		return -EIO;
	}
	rec->stream = stream;
	if (stream)
		rec->trailer = 0;

	/* how long the free space lasts (the rates of all recordings on this filesystem) */
	if (!stream && wave_space_check_is_on()) {
		uint64_t free_bytes;
		if (wave_space_free(priv->name, &free_bytes, &priv->space_dev, priv->space_mount, sizeof(priv->space_mount)) == 0) {
			double rate, left;
			wave_space_register(rec, priv->space_dev, (double)samplerate * rec->bytes * channels);
			priv->space_on = 1;
			priv->space_info_at = 600.0;
			rate = wave_space_rate(priv->space_dev);
			if (opts && opts->frames) {
				/* a length known (a whole file converted): the caller checked its space before;
				 * no streaming estimate, no warnings (the full disk still ends it) */
				priv->space_info_at = 1e300;
				priv->space_warned = 3;
			} else {
				wave_space_estimate_log(LOGL_NOTICE, priv->space_mount, free_bytes, rate);
				/* the warnings when it crosses 1 h, 10 min, 1 min: the ones already under at the start are not */
				left = (free_bytes > WAVE_DISK_MARGIN) ? (free_bytes - WAVE_DISK_MARGIN) / rate : 0.0;
				priv->space_warned = (left < 60.0) ? 3 : (left < 600.0) ? 2 : (left < 3600.0) ? 1 : 0;
			}
		}
	}

	rec->buffer_size = wave_ring_size(samplerate, rec->bytes * channels);
	rec->buffer = calloc(rec->buffer_size, 1);
	if (!rec->buffer) {
		LOGP(DWAVE, LOGL_NOTICE, "No mem!\n");
		rc = -ENOMEM;
		goto error;
	}

	rc = pthread_create(&rec->tid, NULL, record_child, rec);
	if (rc) {
		LOGP(DWAVE, LOGL_ERROR, "Failed to create thread to record WAVE file! (errno %d)\n", rc);
		rc = -rc;
		goto error;
	}

	LOGP(DWAVE, LOGL_NOTICE, "*** Writing WAVE file to %s.\n", priv->name);
	LOGP(DWAVE, LOGL_DEBUG, "WAVE file: %s, %s, %d Hz, %d channel(s)%s, buffer %d bytes (%.3f s)\n",
		wave_container_name[(priv->container == WAVE_CONT_RAW) ? WAVE_C_RAW : (priv->container == WAVE_CONT_SDRIQ) ? WAVE_C_SDRIQ
			: (priv->container == WAVE_CONT_SIGMF) ? WAVE_C_SIGMF : (priv->container == WAVE_CONT_FLAC) ? WAVE_C_FLAC : WAVE_C_RIFF],
		wave_encoding_name(encoding), samplerate, channels,
		(rec->stream && priv->container == WAVE_CONT_WAV) ? ", streamed (sizes 0xFFFFFFFF)" : "", rec->buffer_size,
		(double)rec->buffer_size / (rec->bytes * channels) / samplerate);
	if (priv->split_seconds > 0 || priv->split_bytes)
		LOGP(DWAVE, LOGL_NOTICE, "WAVE file: a new file each %.3f s%s, %llu bytes of samples (0: no limit), named as '%s'.\n",
			priv->split_seconds, (priv->split_align) ? " on the clock" : "", (unsigned long long)priv->split_bytes, priv->pattern);

	return 0;

error:
	record_free(rec);
	return rc;
}

int wave_rec_next(wave_rec_t *rec, const char *filename, uint64_t at_frame)
{
	struct wave_rec_priv *priv = rec->priv;

	if (!rec->fp || !priv)
		return -EINVAL;
	pthread_mutex_lock(&priv->lock);
	free(priv->req_name);
	priv->req_name = (filename) ? strdup(filename) : NULL;
	priv->req_pos = ((at_frame) ? at_frame : rec->written) * (uint64_t)frame_bytes(rec);
	priv->req = 1;
	pthread_mutex_unlock(&priv->lock);
	return 0;
}

int wave_rec_split(wave_rec_t *rec, const char *pattern, double seconds, uint64_t bytes, int align)
{
	struct wave_rec_priv *priv = rec->priv;
	char *p = NULL;

	if (!rec->fp || !priv)
		return -EINVAL;
	if (pattern) {
		p = strdup(pattern);
		if (!p)
			return -ENOMEM;
	}
	/* the thread takes them at its next round: an automatic split prepared before is replaced, one due is now */
	pthread_mutex_lock(&priv->lock);
	if (p) {
		free(priv->pattern);
		priv->pattern = p;
	}
	priv->split_seconds = seconds;
	priv->split_bytes = bytes;
	priv->split_align = !!align;
	priv->settings_changed = 1;
	priv->settings_pos = rec->written * (uint64_t)frame_bytes(rec);
	pthread_mutex_unlock(&priv->lock);
	return 0;
}

int wave_rec_status(const wave_rec_t *rec, uint64_t *dropped)
{
	int state = __atomic_load_n(&rec->finish, __ATOMIC_ACQUIRE);

	if (dropped)
		*dropped = rec->overflows;
	if (state == FINISH_FAILED)
		return rec->error;
	if (state == FINISH_DISK)
		return -ENOSPC;
	return 0;
}

int wave_write(wave_rec_t *rec, sample_t **samples, int length)
{
	double max_deviation = rec->max_deviation;
	int i, c;
	int to_write;
	int frame, size, wp, b;
	uint8_t *buffer, tmp[8];
	const sample_raw_t *raw;

	/* on error, don't write more */
	if (!rec->priv || __atomic_load_n(&rec->finish, __ATOMIC_ACQUIRE))
		return 0;
	raw = &rec->priv->raw;
	frame = frame_bytes(rec);
	size = rec->buffer_size;
	wp = rec->buffer_writep;
	buffer = rec->buffer;

	/* how much space is in buffer */
	to_write = (size + __atomic_load_n(&rec->buffer_readp, __ATOMIC_ACQUIRE) - wp - 1) % size;
	to_write /= frame;
	/* batch: wait for the file thread to make room, drop nothing */
	while (wave_blocking && to_write < length && !__atomic_load_n(&rec->finish, __ATOMIC_ACQUIRE)) {
		usleep(WAVE_POLL_US_BLOCKING);
		to_write = (size + __atomic_load_n(&rec->buffer_readp, __ATOMIC_ACQUIRE) - wp - 1) % size;
		to_write /= frame;
	}
	if (to_write < length) {
		/* once per overflow, not each block (the total is logged at the end) */
		if (!rec->priv->in_overflow)
			LOGP(DWAVE, LOGL_NOTICE, "Record WAVE buffer overflow.\n");
		rec->priv->in_overflow = 1;
		rec->overflows += length - to_write;
	} else {
		to_write = length;
		rec->priv->in_overflow = 0;
	}
	if (to_write == 0)
		return 0;

	for (i = 0; i < to_write; i++) {
		for (c = 0; c < rec->channels; c++) {
			sample_t v;

			/* a channel map: the file's channel from a program channel, or the mean of them all */
			if (rec->priv->map_n) {
				int m = rec->priv->map[c], k;

				if (m == WAVE_MAP_MIX) {
					v = 0.0;
					for (k = 0; k < rec->priv->prog_channels; k++)
						v += samples[k][i];
					v /= rec->priv->prog_channels;
				} else
					v = samples[m][i];
			} else
				v = samples[c][i];
			/* samples / max_deviation, the nearest code (16 bit: * 32768) */
			sample_raw_encode_value(raw, tmp, v / max_deviation);
			for (b = 0; b < rec->bytes; b++) {
				buffer[wp] = tmp[b];
				wp = (wp + 1) % size;
			}
		}
	}
	__atomic_store_n(&rec->buffer_writep, wp, __ATOMIC_RELEASE);
	rec->written += to_write;

	return to_write;
}

void wave_destroy_record(wave_rec_t *rec)
{
	struct wave_rec_priv *priv = rec->priv;
	int state;

	if (!priv)
		return;

	/* finish thread (after an error or a full disk it has ended already: not overwritten) */
	state = 0;
	__atomic_compare_exchange_n(&rec->finish, &state, FINISH_STOP, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
	pthread_join(rec->tid, NULL);
	state = __atomic_load_n(&rec->finish, __ATOMIC_ACQUIRE);
	if (state == FINISH_FAILED)
		LOGP(DWAVE, LOGL_ERROR, "WAVE file is incomplete: %llu of %llu bytes written.\n",
			(unsigned long long)priv->pos, (unsigned long long)rec->written * frame_bytes(rec));
	if (rec->overflows)
		LOGP(DWAVE, LOGL_NOTICE, "Record WAVE: %llu samples dropped (buffer full).\n", (unsigned long long)rec->overflows);
	if (priv->split_failures)
		LOGP(DWAVE, LOGL_NOTICE, "Record WAVE: %d split(s) failed, the samples are in '%s'.\n", priv->split_failures, priv->name);
	/* a file opened in advance has no samples */
	if (priv->next_fp)
		drop_next(rec);
	if (rec->fp) {
		finish_output(rec, rec->fp, rec->data_bytes, priv->file_start, rec->stream);
		rec->fp = NULL;
	}
	record_free(rec);

	if (state != FINISH_DISK && state != FINISH_FAILED)
		LOGP(DWAVE, LOGL_NOTICE, "*** WAVE file written.\n");
}
