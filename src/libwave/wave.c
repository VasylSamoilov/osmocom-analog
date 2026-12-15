/* wave recording and playback functions
 *
 * (C) 2016 by Andreas Eversberg <jolly@eversberg.eu>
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

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <limits.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <time.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/radio_priority.h"
#include "wave.h"
#include "wave_int.h"
#include "wave_list.h"
#ifdef HAVE_FLAC
#include "wave_flac.h"
#endif

/* NOTE: No locking required for writing and reading buffer pointers, since 'int' is atomic on >=32 bit machines.
 * Playback: the pointers and the segment state are stored with release and loaded with acquire, so a
 * segment's end is seen before the bytes of the next file. */

/* Batch runs: wait instead of dropping samples or returning silence, and let
 * the file threads poll often, so the CPU is the only limit. */
volatile int wave_blocking = 0;
#define BLOCKING(priv) (wave_blocking || (priv)->block)

#define WAVE_LEFT_UNKNOWN	((uint64_t)INT64_MAX) /* 'left' while the length is not known */

void wave_set_blocking(int on)
{
	wave_blocking = on;
}

/* --read-skip-bad */
int wave_skip_bad_default;
char *wave_read_channels_default;

const char *wave_name_option(const char *names, char **argv, int argi, char ***source)
{
	/* a new source (or none yet): replaces; the same: adds */
	if (*source != argv || !names) {
		/* ours from the other source (not inherited): drop */
		if (*source)
			free((char *)names);
		*source = argv;
		return wave_name_append(NULL, argv[argi]);
	}
	/* the same source: names are the ones this call made for this variable, grown in place */
	return wave_name_append((char *)names, argv[argi]);
}

char *wave_name_append(char *names, const char *name)
{
	size_t l = (names) ? strlen(names) : 0;
	char *n = realloc(names, l + strlen(name) + 2);

	if (!n)
		return names;
	if (l)
		n[l++] = '\n';
	strcpy(n + l, name);
	return n;
}

/* bytes for 2 s, bounded */
int wave_ring_size(int samplerate, int frame)
{
	int64_t ring = (int64_t)samplerate * frame * WAVE_RING_SECONDS;

	if (ring > WAVE_RING_MAX)
		ring = WAVE_RING_MAX;
	if (ring < WAVE_RING_MIN)
		ring = WAVE_RING_MIN;
	return ring;
}

/*
 * playback: file formats
 */

const char *wave_container_name[] = { "RIFF WAVE", "RIFX WAVE (big endian)", "RF64 WAVE", "BW64 WAVE", "AIFF", "AIFC",
	"raw", "SDRangel .sdriq", "SigMF", "FLAC" };
#define container_name wave_container_name

/* a file, opened and parsed in advance, its data being read into the ring */
struct wave_seg {
	FILE		*fp;
	char		*name;
	unsigned	num;		/* segment number */
	int		list_number;	/* its number in a list, 0 if none */
	struct wave_format fmt;
	uint64_t	final;		/* frames put in the ring, valid when done */
	int		done;		/* the thread has put all of the file in the ring */
};

struct wave_play_priv {
	pthread_mutex_t	lock;		/* posting segments */
	struct wave_seg	seg[WAVE_SEGMENTS];
	unsigned	post;		/* segments posted */
	unsigned	rseg;		/* wave_read(): segment being decoded */
	uint64_t	consumed;	/* wave_read(): frames of it decoded */
	uint64_t	left;		/* wave_read(): frames of it left, play->left is this up to UINT32_MAX */
	int		finished_logged;
	int		loop;
	FILE		*first_fp;	/* play->fp, closed when destroyed */
	struct wave_raw_in raw_in;	/* headerless files: next ones the same */
	int		has_raw;
	/* a list of files (wave_list.h), read as the stream goes on */
	struct wave_list *list;
	int		list_done;
	char		*list_name;	/* as given: a loop opens it again */
	int		list_loop;	/* read the list again from the top when it ends */
	int		list_good;	/* a file of this round was read (else no new round: nothing to loop) */
	int		list_round;
	int		end_error;	/* the stream ended on an error (-errno): a bad entry, a read error */
	int		skip_bad;	/* a bad entry is left out (else the stream stops there) */
	int		block;		/* this reader waits for the data (as wave_set_blocking(), for it alone) */
	uint64_t	list_frames;	/* frames of the files posted so far (for the gap a skipped one leaves) */
	int		samplerate;	/* of the first file, all must match */
	int		file_channels;
	int		iq;		/* I/Q: no FLAC (audio only), also a next file of a list */
	int		map[WAVE_MAX_CHANNELS];
	int		identity;	/* map is caller channel c <- file channel c */
	int		has_mix;
	/* file thread */
	unsigned	tseg;		/* segment being read from file */
	int		tstarted;
	uint64_t	tremain;	/* bytes of the data left */
	uint64_t	tframes;	/* frames put in the ring */
	int		pend;		/* bytes after writep, not a whole frame yet */
	int		tstream;	/* the file being read is a pipe (FIFO, socket, terminal): read what it has */
};

static void sync_left(wave_play_t *play);
static int more_coming(struct wave_play_priv *priv);

const char *wave_encoding_name(enum wave_encoding e)
{
	switch (e) {
	case WAVE_ENC_PCM_U8: return "PCM unsigned 8 bit";
	case WAVE_ENC_PCM_S8: return "PCM signed 8 bit";
	case WAVE_ENC_PCM_16: return "PCM signed 16 bit";
	case WAVE_ENC_PCM_24: return "PCM signed 24 bit";
	case WAVE_ENC_PCM_24IN32: return "PCM signed 24 bit in 32";
	case WAVE_ENC_PCM_32: return "PCM signed 32 bit";
	case WAVE_ENC_FLOAT_32: return "IEEE float 32 bit";
	case WAVE_ENC_FLOAT_64: return "IEEE float 64 bit";
	case WAVE_ENC_ALAW: return "G.711 A-law";
	case WAVE_ENC_ULAW: return "G.711 mu-law";
	default: return "none";
	}
}

/* encodings and libsample's raw types */
static const struct {
	enum wave_encoding	e;
	enum sample_raw_type	t;
} raw_map[] = {
	{ WAVE_ENC_PCM_U8, SAMPLE_RAW_U8 }, { WAVE_ENC_PCM_S8, SAMPLE_RAW_S8 }, { WAVE_ENC_PCM_16, SAMPLE_RAW_S16 },
	{ WAVE_ENC_PCM_24, SAMPLE_RAW_S24 }, { WAVE_ENC_PCM_24IN32, SAMPLE_RAW_S24IN32 }, { WAVE_ENC_PCM_32, SAMPLE_RAW_S32 },
	{ WAVE_ENC_FLOAT_32, SAMPLE_RAW_F32 }, { WAVE_ENC_FLOAT_64, SAMPLE_RAW_F64 }, { WAVE_ENC_ALAW, SAMPLE_RAW_ALAW },
	{ WAVE_ENC_ULAW, SAMPLE_RAW_ULAW },
};
#define RAW_MAP ((int)(sizeof(raw_map) / sizeof(raw_map[0])))

/* the samples of a file in this encoding: full scale 2^(n-1), nearest (sample_raw's defaults);
 * 8 bit unsigned as WAV and sox: (u - 128) / 128 */
void wave_raw_of(sample_raw_t *raw, enum wave_encoding e, int big)
{
	int i;

	sample_raw_init(raw, SAMPLE_RAW_S16);
	for (i = 0; i < RAW_MAP; i++) {
		if (raw_map[i].e == e)
			sample_raw_init(raw, raw_map[i].t);
	}
	raw->big = big;
	if (raw->type == SAMPLE_RAW_U8) {
		raw->offset = SAMPLE_RAW_U8_WAV_OFFSET;
		raw->scale = SAMPLE_RAW_U8_WAV_SCALE;
	}
}

enum wave_encoding wave_encoding_of(enum sample_raw_type t)
{
	int i;

	for (i = 0; i < RAW_MAP; i++) {
		if (raw_map[i].t == t)
			return raw_map[i].e;
	}
	return WAVE_ENC_NONE;
}

int wave_encoding_bytes(enum wave_encoding e)
{
	int i;

	for (i = 0; i < RAW_MAP; i++) {
		if (raw_map[i].e == e)
			return sample_raw_bytes(raw_map[i].t);
	}
	return 0;
}

uint64_t wave_file_rest(FILE *fp)
{
	struct stat st;
	off_t off = ftello(fp);

	if (off < 0 || fstat(fileno(fp), &st) < 0 || !S_ISREG(st.st_mode))
		return WAVE_FRAMES_UNKNOWN;
	return ((uint64_t)st.st_size > (uint64_t)off) ? (uint64_t)st.st_size - off : 0;
}

/* file reading that also works on a pipe */
static int read_n(FILE *fp, void *buf, size_t n)
{
	return (fread(buf, 1, n, fp) == n) ? 0 : -1;
}

static int skip_n(FILE *fp, uint64_t n)
{
	uint8_t buf[4096];
	size_t l;

	if (n > 4096 && fseeko(fp, (off_t)n, SEEK_CUR) == 0)
		return 0;
	while (n) {
		l = (n > sizeof(buf)) ? sizeof(buf) : n;
		if (fread(buf, 1, l, fp) != l)
			return -1;
		n -= l;
	}
	return 0;
}

/* RIFF pad byte after an odd sized chunk; tolerant to writers that leave it out (chunk IDs never start with 0) */
static void skip_pad(FILE *fp, uint64_t size)
{
	int c;

	if (!(size & 1))
		return;
	c = fgetc(fp);
	if (c != 0 && c != EOF)
		ungetc(c, fp);
}

/* derive the encoding from the bits per sample and the container size */
static int pcm_encoding(struct wave_format *f, int bits, int unsigned8)
{
	if (f->bytes == 0)
		f->bytes = (bits + 7) / 8;
	switch (f->bytes) {
	case 1: f->encoding = (unsigned8) ? WAVE_ENC_PCM_U8 : WAVE_ENC_PCM_S8; break;
	case 2: f->encoding = WAVE_ENC_PCM_16; break;
	case 3: f->encoding = WAVE_ENC_PCM_24; break;
	case 4: f->encoding = WAVE_ENC_PCM_32; break;
	default:
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: PCM with %d bytes per sample is not supported!\n", f->bytes);
		return -EINVAL;
	}
	return 0;
}

/* The data size against the file. A plain RIFF file past 4 GB has its 32 bit sizes wrapped (old writers):
 * if the wrap gives a size in the file, that is taken, else the file is read to the end. */
static void check_size(FILE *fp, uint64_t *data_size, int rf64, int riff_known, uint32_t riff_size)
{
	struct stat st;
	off_t off = ftello(fp);
	uint64_t avail, k, wrapped;

	if (off < 0 || fstat(fileno(fp), &st) < 0 || !S_ISREG(st.st_mode))
		return;
	avail = ((uint64_t)st.st_size > (uint64_t)off) ? (uint64_t)st.st_size - off : 0;
	if (*data_size == WAVE_FRAMES_UNKNOWN)
		return;
	if (!rf64 && avail > 0xffffffffULL && avail - *data_size >= 0xffffffffULL - (1 << 20)) {
		k = (avail - *data_size + (1 << 20)) >> 32;
		wrapped = *data_size + (k << 32);
		if (wrapped <= avail) {
			LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: The file has %llu bytes of data, more than 32 bit sizes hold: data size %llu taken as %llu (wrapped at 4 GB, RF64 is the format for this)\n",
				(unsigned long long)avail, (unsigned long long)*data_size, (unsigned long long)wrapped);
			*data_size = wrapped;
		} else {
			LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: The file has %llu bytes of data, more than 32 bit sizes hold, data size %llu does not fit: reading to the end\n",
				(unsigned long long)avail, (unsigned long long)*data_size);
			*data_size = WAVE_FRAMES_UNKNOWN;
		}
		return;
	}
	if (*data_size > avail)
		LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: The data size is %llu bytes, but the file has %llu after the header: reading to the end\n",
			(unsigned long long)*data_size, (unsigned long long)avail);
	else if (riff_known && (uint64_t)riff_size + 8 != (uint64_t)st.st_size)
		LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: The RIFF size is %u bytes, but the file has %llu\n", riff_size, (unsigned long long)st.st_size - 8);
}

/* Windows SYSTEMTIME, local time, to seconds since 1970; 0 if not set */
static double systemtime(const uint8_t *p)
{
	struct tm tm;
	time_t t;

	memset(&tm, 0, sizeof(tm));
	tm.tm_year = get16(p, 0) - 1900;
	tm.tm_mon = get16(p + 2, 0) - 1;
	tm.tm_mday = get16(p + 6, 0);
	tm.tm_hour = get16(p + 8, 0);
	tm.tm_min = get16(p + 10, 0);
	tm.tm_sec = get16(p + 12, 0);
	tm.tm_isdst = -1;
	if (tm.tm_year < 0 || tm.tm_mday == 0)
		return 0.0;
	t = mktime(&tm);
	if (t == (time_t)-1)
		return 0.0;
	return t + get16(p + 14, 0) / 1000.0;
}

static const uint8_t ksdata_guid[12] = { 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xaa, 0x00, 0x38, 0x9b, 0x71 };

static int parse_wav(FILE *fp, const uint8_t *hdr, struct wave_format *f)
{
	uint8_t buf[64], ch[8];
	uint32_t riff_size, size, data_rate = 0;
	uint64_t data_size = 0, ds64_data = WAVE_FRAMES_UNKNOWN, pos = 12;
	int big = 0, rf64 = 0, gotfmt = 0, tag = 0, bits = 0, block_align = 0, l, riff_known, overflow_logged = 0;

	if (!memcmp(hdr, "RIFX", 4)) {
		f->container = WAVE_C_RIFX;
		big = 1;
	} else if (!memcmp(hdr, "RF64", 4)) {
		f->container = WAVE_C_RF64;
		rf64 = 1;
	} else if (!memcmp(hdr, "BW64", 4)) {
		f->container = WAVE_C_BW64;
		rf64 = 1;
	} else
		f->container = WAVE_C_RIFF;
	riff_size = get32(hdr + 4, big);
	/* sizes in the header can be checked against the RIFF size */
	riff_known = (!rf64 && riff_size != 0 && riff_size != 0xffffffff);

	while (1) {
		if (read_n(fp, ch, 8)) {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: Missing 'data' or 'fmt' chunk!\n");
			return -EINVAL;
		}
		size = get32(ch + 4, big);
		if (riff_known && !overflow_logged && pos + 8 + (uint64_t)size > (uint64_t)riff_size + 8) {
			LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: Chunk '%c%c%c%c' (%u bytes) goes past the RIFF size (%u bytes)\n",
				ch[0], ch[1], ch[2], ch[3], size, riff_size);
			overflow_logged = 1;
		}
		pos += 8 + (uint64_t)size + (size & 1);
		if (!memcmp(ch, "ds64", 4) && rf64) {
			l = (size < sizeof(buf)) ? size : sizeof(buf);
			if (l < 24 || read_n(fp, buf, l) || skip_n(fp, size - l)) {
				LOGP(DWAVE, LOGL_ERROR, "WAVE error: Short or corrupt 'ds64' chunk!\n");
				return -EINVAL;
			}
			ds64_data = get64(buf + 8, 0);
			skip_pad(fp, size);
			continue;
		}
		if (!memcmp(ch, "auxi", 4) && size >= 36) {
			/* SDR#, HDSDR, SDRangel: start time (local), centre frequency */
			l = (size < sizeof(buf)) ? size : sizeof(buf);
			if (read_n(fp, buf, l) || skip_n(fp, size - l)) {
				LOGP(DWAVE, LOGL_ERROR, "WAVE error: Short 'auxi' chunk!\n");
				return -EINVAL;
			}
			skip_pad(fp, size);
			f->start_time = systemtime(buf);
			f->centre_freq = get32(buf + 32, big);
			continue;
		}
		if (!memcmp(ch, "fmt ", 4)) {
			l = (size < sizeof(buf)) ? size : sizeof(buf);
			if (l < 16 || read_n(fp, buf, l) || skip_n(fp, size - l)) {
				LOGP(DWAVE, LOGL_ERROR, "WAVE error: Short or corrupt 'fmt' chunk!\n");
				return -EINVAL;
			}
			skip_pad(fp, size);
			tag = get16(buf, big);
			f->channels = get16(buf + 2, big);
			f->samplerate = get32(buf + 4, big);
			data_rate = get32(buf + 8, big);
			block_align = get16(buf + 12, big);
			bits = get16(buf + 14, big);
			if (tag == 0xfffe) {
				if (l < 40 || get16(buf + 16, big) < 22 || buf[26] || buf[27] || memcmp(buf + 28, ksdata_guid, 12)) {
					LOGP(DWAVE, LOGL_ERROR, "WAVE error: WAVE_FORMAT_EXTENSIBLE with unknown SubFormat!\n");
					return -EINVAL;
				}
				f->extensible = 1;
				tag = get16(buf + 24, big); /* RIFX (sox): the tag big endian, the rest as is */
			}
			gotfmt = 1;
			continue;
		}
		if (!memcmp(ch, "data", 4)) {
			if (!gotfmt) {
				LOGP(DWAVE, LOGL_ERROR, "WAVE error: 'data' without 'fmt' chunk!\n");
				return -EINVAL;
			}
			if (rf64 && size == 0xffffffff)
				data_size = ds64_data;
			else if (size == 0xffffffff || (size == 0 && (riff_size == 0 || riff_size == 0xffffffff)))
				data_size = WAVE_FRAMES_UNKNOWN; /* streamed */
			else
				data_size = size;
			break;
		}
		/* any other chunk */
		if (skip_n(fp, size)) {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: Missing 'data' or 'fmt' chunk!\n");
			return -EINVAL;
		}
		skip_pad(fp, size);
	}

	if (f->channels == 0) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: The file has no channels!\n");
		return -EINVAL;
	}
	if (block_align && block_align % f->channels == 0)
		f->bytes = block_align / f->channels;
	f->big = big;
	switch (tag) {
	case 1:
		if (pcm_encoding(f, bits, 1) < 0)
			return -EINVAL;
		break;
	case 3:
		if (!f->bytes)
			f->bytes = bits / 8;
		if (f->bytes == 4)
			f->encoding = WAVE_ENC_FLOAT_32;
		else if (f->bytes == 8)
			f->encoding = WAVE_ENC_FLOAT_64;
		else {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: IEEE float with %d bytes per sample is not supported!\n", f->bytes);
			return -EINVAL;
		}
		break;
	case 6:
	case 7:
		f->bytes = 1;
		f->encoding = (tag == 6) ? WAVE_ENC_ALAW : WAVE_ENC_ULAW;
		break;
	default:
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: Format 0x%04x is not supported! (PCM, IEEE float, A-law and mu-law are)\n", tag);
		return -EINVAL;
	}
	f->frame = f->bytes * f->channels;

	/* sloppy headers: accepted, what is wrong is logged */
	if (block_align != f->frame)
		LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: Block align is %d, but %d channel(s) of %d byte(s) are %d\n", block_align, f->channels, f->bytes, f->frame);
	if (data_rate != (uint32_t)f->samplerate * f->frame)
		LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: Data rate is %u bytes/s, but %d Hz of %d byte frames are %u\n", data_rate, f->samplerate, f->frame, (uint32_t)f->samplerate * f->frame);
	if (f->encoding != WAVE_ENC_ALAW && f->encoding != WAVE_ENC_ULAW && (bits == 0 || bits > f->bytes * 8 || (tag == 3 && bits != f->bytes * 8)))
		LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: %d bits per sample in %d byte(s)\n", bits, f->bytes);
	if (f->encoding == WAVE_ENC_ALAW || f->encoding == WAVE_ENC_ULAW) {
		if (bits != 8)
			LOGP(DWAVE, LOGL_NOTICE, "WAVE warning: G.711 with %d bits per sample (8 expected)\n", bits);
	}
	check_size(fp, &data_size, rf64, riff_known, riff_size);

	f->frames = (data_size == WAVE_FRAMES_UNKNOWN) ? WAVE_FRAMES_UNKNOWN : data_size / f->frame;
	return 0;
}

/* 80 bit IEEE extended */
static int aiff_rate(const uint8_t *p)
{
	int exp = ((p[0] & 0x7f) << 8) | p[1];
	uint64_t mant = get64(p + 2, 1);
	double rate = (double)mant;

	exp -= 16383 + 63;
	/* hostile input: no rate past 2^31 (and no long loop) */
	if (exp > 0)
		return 0;
	if (exp < -128)
		return 0;
	while (exp > 0) {
		rate *= 2.0;
		exp--;
	}
	while (exp < 0) {
		rate *= 0.5;
		exp++;
	}
	if (!(rate >= 0.5 && rate < 2e9))
		return 0;
	return (int)(rate + 0.5);
}

static int parse_aiff(FILE *fp, const uint8_t *hdr, struct wave_format *f)
{
	uint8_t buf[64], ch[8];
	uint32_t size, offset;
	uint64_t ssnd_size = 0, comm_frames = 0;
	off_t ssnd_pos = -1;
	int aifc, gotcomm = 0, gotssnd = 0, bits = 0, l;

	aifc = !memcmp(hdr + 8, "AIFC", 4);
	f->container = (aifc) ? WAVE_C_AIFC : WAVE_C_AIFF;
	f->big = 1;
	memcpy(f->compression, "NONE", 5);

	while (!gotcomm || !gotssnd) {
		if (read_n(fp, ch, 8)) {
			LOGP(DWAVE, LOGL_ERROR, "AIFF error: Missing 'COMM' or 'SSND' chunk!\n");
			return -EINVAL;
		}
		size = get32(ch + 4, 1);
		if (!memcmp(ch, "COMM", 4)) {
			l = (size < sizeof(buf)) ? size : sizeof(buf);
			if (l < 18 || (aifc && l < 22) || read_n(fp, buf, l) || skip_n(fp, size - l)) {
				LOGP(DWAVE, LOGL_ERROR, "AIFF error: Short or corrupt 'COMM' chunk!\n");
				return -EINVAL;
			}
			skip_pad(fp, size);
			f->channels = get16(buf, 1);
			comm_frames = get32(buf + 2, 1);
			bits = get16(buf + 6, 1);
			f->samplerate = aiff_rate(buf + 8);
			if (aifc) {
				memcpy(f->compression, buf + 18, 4);
				f->compression[4] = '\0';
			}
			gotcomm = 1;
			continue;
		}
		if (!memcmp(ch, "SSND", 4)) {
			if (size < 8 || read_n(fp, buf, 8)) {
				LOGP(DWAVE, LOGL_ERROR, "AIFF error: Short 'SSND' chunk!\n");
				return -EINVAL;
			}
			offset = get32(buf, 1);
			if (skip_n(fp, offset)) {
				LOGP(DWAVE, LOGL_ERROR, "AIFF error: Short 'SSND' chunk!\n");
				return -EINVAL;
			}
			/* 64 bit: 8 + a hostile offset must not wrap */
			ssnd_size = ((uint64_t)size >= 8 + (uint64_t)offset) ? (uint64_t)size - 8 - offset : 0;
			gotssnd = 1;
			if (gotcomm)
				break;
			/* COMM after the sound data: come back to it */
			ssnd_pos = ftello(fp);
			if (ssnd_pos < 0 || skip_n(fp, ssnd_size)) {
				LOGP(DWAVE, LOGL_ERROR, "AIFF error: 'SSND' before 'COMM' in a file that cannot seek!\n");
				return -EINVAL;
			}
			skip_pad(fp, size);
			continue;
		}
		if (skip_n(fp, size)) {
			LOGP(DWAVE, LOGL_ERROR, "AIFF error: Missing 'COMM' or 'SSND' chunk!\n");
			return -EINVAL;
		}
		skip_pad(fp, size);
	}
	if (ssnd_pos >= 0 && fseeko(fp, ssnd_pos, SEEK_SET) < 0) {
		LOGP(DWAVE, LOGL_ERROR, "AIFF error: Cannot seek back to 'SSND'!\n");
		return -EINVAL;
	}

	if (f->channels == 0) {
		LOGP(DWAVE, LOGL_ERROR, "AIFF error: The file has no channels!\n");
		return -EINVAL;
	}
	if (!strcmp(f->compression, "NONE") || !strcmp(f->compression, "twos")) {
		if (pcm_encoding(f, bits, 0) < 0)
			return -EINVAL;
	} else if (!strcmp(f->compression, "sowt")) {
		f->big = 0;
		if (pcm_encoding(f, bits, 0) < 0)
			return -EINVAL;
	} else if (!strcmp(f->compression, "raw ")) {
		f->bytes = 1;
		f->encoding = WAVE_ENC_PCM_U8;
	} else if (!strcmp(f->compression, "in24")) {
		f->bytes = 3;
		f->encoding = WAVE_ENC_PCM_24;
	} else if (!strcmp(f->compression, "in32")) {
		f->bytes = 4;
		f->encoding = WAVE_ENC_PCM_32;
	} else if (!strcmp(f->compression, "fl32") || !strcmp(f->compression, "FL32")) {
		f->bytes = 4;
		f->encoding = WAVE_ENC_FLOAT_32;
	} else if (!strcmp(f->compression, "fl64") || !strcmp(f->compression, "FL64")) {
		f->bytes = 8;
		f->encoding = WAVE_ENC_FLOAT_64;
	} else if (!strcmp(f->compression, "alaw") || !strcmp(f->compression, "ALAW")) {
		f->bytes = 1;
		f->encoding = WAVE_ENC_ALAW;
	} else if (!strcmp(f->compression, "ulaw") || !strcmp(f->compression, "ULAW")) {
		f->bytes = 1;
		f->encoding = WAVE_ENC_ULAW;
	} else {
		LOGP(DWAVE, LOGL_ERROR, "AIFF error: Compression '%s' is not supported!\n", f->compression);
		return -EINVAL;
	}
	f->frame = f->bytes * f->channels;
	f->frames = ssnd_size / f->frame;
	if (comm_frames < f->frames)
		f->frames = comm_frames;
	return 0;
}

/* read the header, leave the file at the first sample */
static int parse_file(FILE *fp, struct wave_format *f)
{
	uint8_t hdr[SDRIQ_HEADER];

	memset(f, 0, sizeof(*f));
	if (read_n(fp, hdr, 12)) {
		LOGP(DWAVE, LOGL_ERROR, "Failed to read RIFF header!\n");
		return -EIO;
	}
	if (!memcmp(hdr, "FORM", 4) && (!memcmp(hdr + 8, "AIFF", 4) || !memcmp(hdr + 8, "AIFC", 4)))
		return parse_aiff(fp, hdr, f);
	/* FLAC: decoded by libFLAC (wave_flac.c), its first bytes given back to it */
	if (!memcmp(hdr, "fLaC", 4)) {
		memcpy(f->head, hdr, 12);
		return 1;
	}
	if (memcmp(hdr, "RIFF", 4) && memcmp(hdr, "RIFX", 4) && memcmp(hdr, "RF64", 4) && memcmp(hdr, "BW64", 4)) {
		/* SDRangel .sdriq: no magic, its header CRC */
		if (!read_n(fp, hdr + 12, SDRIQ_HEADER - 12) && sdriq_check(hdr))
			return sdriq_parse(fp, hdr, f);
		LOGP(DWAVE, LOGL_ERROR, "Missing RIFF header, seems that this is no WAVE file!\n");
		return -EINVAL;
	}
	if (memcmp(hdr + 8, "WAVE", 4)) {
		LOGP(DWAVE, LOGL_ERROR, "Missing WAVE header, seems that this is no WAVE file!\n");
		return -EINVAL;
	}
	return parse_wav(fp, hdr, f);
}

static void container_text(char *cont, size_t size, const struct wave_format *f)
{
	if (f->container == WAVE_C_AIFC)
		snprintf(cont, size, "AIFC '%s'", f->compression);
	else
		snprintf(cont, size, "%s%s%s", container_name[f->container], (f->extensible) ? " (extensible)" : "",
			(f->big && (f->container == WAVE_C_RAW || f->container == WAVE_C_SIGMF)) ? " (big endian)" : "");
}

static void log_format(int level, const struct wave_format *f)
{
	char cont[64], tbuf[64];
	struct tm tm;
	time_t t;

	container_text(cont, sizeof(cont), f);
	if (f->frames == WAVE_FRAMES_UNKNOWN)
		LOGP(DWAVE, level, "WAVE file: %s, %s, %d Hz, %d channel(s), length unknown (streamed, read to the end)\n",
			cont, wave_encoding_name(f->encoding), f->samplerate, f->channels);
	else
		LOGP(DWAVE, level, "WAVE file: %s, %s, %d Hz, %d channel(s), %llu samples (%.3f s)\n",
			cont, wave_encoding_name(f->encoding), f->samplerate, f->channels,
			(unsigned long long)f->frames, (double)f->frames / f->samplerate);
	if (f->centre_freq || f->start_time) {
		tbuf[0] = '\0';
		if (f->start_time) {
			t = f->start_time;
			gmtime_r(&t, &tm);
			strftime(tbuf, sizeof(tbuf), "%Y-%m-%d %H:%M:%S UTC", &tm);
		}
		LOGP(DWAVE, level, "WAVE file: centre frequency %s%.0f Hz, start %s\n", (f->centre_freq) ? "" : "(not known) ", f->centre_freq,
			(f->start_time) ? tbuf : "not known");
	}
}

/* a loop opens the file again: not of a pipe or stdin (one stream), it would only post empty files */
static int loop_possible(wave_play_t *play)
{
	struct stat st;
	int regular;

#ifdef HAVE_FLAC
	/* a FLAC stream: its file */
	if (wave_flac_stream(play->fp, &regular)) {
		if (regular)
			return 1;
		LOGP(DWAVE, LOGL_NOTICE, "WAVE file: a pipe is one stream, it cannot loop: no loop.\n");
		return 0;
	}
#endif
	(void)regular;
	if (play->fp == stdin || fstat(fileno(play->fp), &st) < 0 || !S_ISREG(st.st_mode)) {
		LOGP(DWAVE, LOGL_NOTICE, "WAVE file: a pipe is one stream, it cannot loop: no loop.\n");
		return 0;
	}
	return 1;
}

static void close_fp(FILE *fp)
{
	if (fp && fp != stdin)
		fclose(fp);
}

/* open and parse; checked against the first file if priv is given */
static FILE *open_file(const char *filename, struct wave_format *f, struct wave_play_priv *priv, const struct wave_raw_in *raw_in, int *rc_p)
{
	FILE *fp;
	uint64_t rest;
	int rc = 0;

	/* a pipe is one stream: stdin cannot be a next file (or a loop) */
	if (priv && !strcmp(filename, "-")) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: stdin ('-') cannot be read again as a next file: refused\n");
		*rc_p = -EINVAL;
		return NULL;
	}
	if (!raw_in && strcmp(filename, "-") && sigmf_name(filename)) {
		/* SigMF: the metadata parsed, the data file open */
		fp = sigmf_open(filename, f, rc_p);
		if (!fp)
			return NULL;
		goto check;
	}
	fp = (!strcmp(filename, "-")) ? stdin : fopen(filename, "r");
	if (!fp) {
		rc = -errno;
		LOGP(DWAVE, LOGL_ERROR, "Failed to open playback file '%s'! (errno %d)\n", filename, errno);
		*rc_p = rc;
		return NULL;
	}
	if (raw_in) {
		/* headerless: as given */
		memset(f, 0, sizeof(*f));
		f->container = WAVE_C_RAW;
		f->raw = raw_in->raw;
		f->encoding = wave_encoding_of(f->raw.type);
		f->big = f->raw.big;
		f->bytes = sample_raw_bytes(f->raw.type);
		f->channels = raw_in->channels;
		f->samplerate = raw_in->samplerate;
		f->frame = f->bytes * f->channels;
		rest = wave_file_rest(fp);
		f->frames = (rest == WAVE_FRAMES_UNKNOWN || !f->frame) ? WAVE_FRAMES_UNKNOWN : rest / f->frame;
		if (f->channels < 1) {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: A raw file needs its number of channels!\n");
			rc = -EINVAL;
		}
	} else
		rc = parse_file(fp, f);
	if (rc == 1) {
#ifdef HAVE_FLAC
		/* FLAC: the stream read is its decoded PCM (16, 24 or 32 bit little endian) */
		struct wave_flac_info fi;
		FILE *pcm = wave_flac_open_read(fp, f->head, 12, &fi);

		if (!pcm) {
			rc = -EINVAL;
		} else {
			fp = pcm;
			f->container = WAVE_C_FLAC;
			f->bits = fi.bits;
			f->encoding = (fi.bytes == 2) ? WAVE_ENC_PCM_16 : (fi.bytes == 3) ? WAVE_ENC_PCM_24 : WAVE_ENC_PCM_32;
			f->bytes = fi.bytes;
			f->channels = fi.channels;
			f->samplerate = fi.samplerate;
			f->frame = f->bytes * f->channels;
			f->frames = (fi.frames) ? fi.frames : WAVE_FRAMES_UNKNOWN;			rc = 0;
		}
#else
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: '%s' is FLAC, built without FLAC support (--with-flac, libFLAC).\n", filename);
		rc = -EINVAL;
#endif
	}
check:
	if (rc == 0 && !raw_in)
		wave_raw_of(&f->raw, f->encoding, f->big);
	if (rc == 0 && f->samplerate <= 0) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: The file has no sample rate!\n");
		rc = -EINVAL;
	}
	if (rc == 0 && f->channels > WAVE_MAX_CHANNELS) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: The file has %d channels, we support up to %d!\n", f->channels, WAVE_MAX_CHANNELS);
		rc = -EINVAL;
	}
	if (rc == 0 && priv) {
		if (f->samplerate != priv->samplerate || f->channels != priv->file_channels) {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: Next file '%s' has %d Hz and %d channel(s), but the first has %d Hz and %d channel(s): refused\n",
				filename, f->samplerate, f->channels, priv->samplerate, priv->file_channels);
			rc = -EINVAL;
		} else if (f->frames == 0) {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: Next file '%s' has no samples: refused\n", filename);
			rc = -EINVAL;
		} else if (priv->iq && f->container == WAVE_C_FLAC) {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: '%s': " WAVE_FLAC_AUDIO_ONLY "\n", filename);
			rc = -EINVAL;
		}
	}
	if (rc < 0) {
		close_fp(fp);
		*rc_p = rc;
		return NULL;
	}
	*rc_p = 0;
	return fp;
}

/* queue an opened file behind the ones being played */
static int post_segment(struct wave_play_priv *priv, FILE *fp, const char *filename, const struct wave_format *f, int list_number)
{
	struct wave_seg *seg;
	unsigned post;

	pthread_mutex_lock(&priv->lock);
	post = priv->post;
	if (post - __atomic_load_n(&priv->rseg, __ATOMIC_ACQUIRE) >= WAVE_SEGMENTS) {
		pthread_mutex_unlock(&priv->lock);
		return -EBUSY;
	}
	seg = &priv->seg[post % WAVE_SEGMENTS];
	/* a file played before, not closed by the thread yet (the first stays open: play->fp) */
	if (seg->fp && seg->fp != priv->first_fp)
		close_fp(seg->fp);
	free(seg->name);
	seg->name = strdup(filename);
	seg->num = post;
	seg->list_number = list_number;
	seg->fp = fp;
	seg->fmt = *f;
	seg->final = 0;
	seg->done = 0;
	__atomic_store_n(&priv->post, post + 1, __ATOMIC_RELEASE);
	pthread_mutex_unlock(&priv->lock);
	return 0;
}

static void set_end_error(struct wave_play_priv *priv, int rc);

/* thread: the file being read again, opened in advance */
static void loop_rearm(struct wave_play_priv *priv)
{
	struct wave_format f;
	char *name;
	FILE *fp;
	int rc;

	pthread_mutex_lock(&priv->lock);
	name = strdup(priv->seg[(priv->post - 1) % WAVE_SEGMENTS].name);
	pthread_mutex_unlock(&priv->lock);
	fp = open_file(name, &f, priv, (priv->has_raw) ? &priv->raw_in : NULL, &rc);
	if (!fp) {
		LOGP(DWAVE, LOGL_ERROR, "Failed to open WAVE file '%s' again, no more loops.\n", name);
		set_end_error(priv, rc);
		__atomic_store_n(&priv->loop, 0, __ATOMIC_RELAXED);
	} else if (post_segment(priv, fp, name, &f, 0) < 0)
		close_fp(fp); /* queue full (short files): later */
	free(name);
}

/* the stream ends on an error (wave_play_status()): the first one counts */
static void set_end_error(struct wave_play_priv *priv, int rc)
{
	int none = 0;

	__atomic_compare_exchange_n(&priv->end_error, &none, (rc < 0) ? rc : -EIO, 0, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
}

/* a bad list entry: skipped (logged with the gap it leaves) or the stream stops there; 0: skipped */
static int list_bad(struct wave_play_priv *priv, const char *name, int number, int rc)
{
	if (priv->skip_bad) {
		LOGP(DWAVE, LOGL_NOTICE, "List entry %d '%s' skipped: a gap, its samples are missing after sample %llu of the stream.\n",
			number, name, (unsigned long long)priv->list_frames);
		return 0;
	}
	LOGP(DWAVE, LOGL_ERROR, "The list stops at entry %d '%s' (see above; --read-skip-bad goes on with the next).\n", number, name);
	set_end_error(priv, rc);
	__atomic_store_n(&priv->list_done, 1, __ATOMIC_RELEASE);
	return -1;
}

/* a list read again: not one from stdin (read once) */
static int list_loop_possible(struct wave_play_priv *priv)
{
	const char *n = priv->list_name;

	if (n && (!strcmp(n, "@-") || !strncmp(n, "@-\n", 3) || strstr(n, "\n@-"))) {
		LOGP(DWAVE, LOGL_NOTICE, "WAVE list: the names from stdin (@-) are read once, it cannot loop: no loop.\n");
		return 0;
	}
	return n != NULL;
}

/* thread: the next file of the list, opened in advance; at its end the list again (a loop) */
static void list_feed(struct wave_play_priv *priv)
{
	struct wave_format f;
	const char *name;
	FILE *fp;
	int number, rc;

	name = wave_list_next(priv->list, &number);
	if (!name && __atomic_load_n(&priv->list_loop, __ATOMIC_RELAXED) && priv->list_good) {
		/* the next round, gapless: the list (glob, .m3u ...) from the top, as it is now */
		wave_list_close(priv->list);
		priv->list = wave_list_open(priv->list_name, &rc);
		priv->list_good = 0;
		priv->list_round++;
		if (priv->list) {
			LOGP(DWAVE, LOGL_NOTICE, "WAVE list '%s' again (round %d).\n", priv->list_name, priv->list_round + 1);
			name = wave_list_next(priv->list, &number);
		} else {
			LOGP(DWAVE, LOGL_ERROR, "WAVE list '%s' cannot be read again, no more loops.\n", priv->list_name);
			set_end_error(priv, rc);
		}
	}
	if (!name) {
		__atomic_store_n(&priv->list_done, 1, __ATOMIC_RELEASE);
		return;
	}
	fp = open_file(name, &f, priv, (priv->has_raw) ? &priv->raw_in : NULL, &rc);
	if (!fp) {
		list_bad(priv, name, number, rc);
		return;
	}
	if (post_segment(priv, fp, name, &f, number) < 0) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: Too many files queued, '%s' refused\n", name);
		close_fp(fp);
		set_end_error(priv, -ENOBUFS);
		__atomic_store_n(&priv->list_done, 1, __ATOMIC_RELEASE);
		return;
	}
	priv->list_good = 1;
	if (f.frames != WAVE_FRAMES_UNKNOWN)
		priv->list_frames += f.frames;
}

static void *playback_child(void *arg)
{
	wave_play_t *play = (wave_play_t *)arg;
	struct wave_play_priv *priv = play->priv;
	struct wave_seg *seg, *prev;
	int size = play->buffer_size, readp, writep, space, pos, to_read, whole, ended;
	unsigned post;
	size_t len;

	/* auxiliary (a file, not the radio): not the radio path's priority it inherited */
	radio_priority_normal();
	while (!__atomic_load_n(&play->finish, __ATOMIC_ACQUIRE)) {
		post = __atomic_load_n(&priv->post, __ATOMIC_ACQUIRE);
		/* a list: two files opened ahead of the one being read (memory bounded for any list) */
		if (priv->list && !priv->list_done && post - priv->tseg <= 2 && post - __atomic_load_n(&priv->rseg, __ATOMIC_ACQUIRE) < WAVE_SEGMENTS) {
			list_feed(priv);
			continue;
		}
		if (__atomic_load_n(&priv->loop, __ATOMIC_RELAXED) && post - priv->tseg <= 1 && post - __atomic_load_n(&priv->rseg, __ATOMIC_ACQUIRE) < WAVE_SEGMENTS) {
			loop_rearm(priv);
			continue;
		}
		if (priv->tseg == post) {
			/* all read, wait for a next file */
			usleep(BLOCKING(priv) ? WAVE_POLL_US_BLOCKING : WAVE_POLL_US);
			continue;
		}
		seg = &priv->seg[priv->tseg % WAVE_SEGMENTS];
		if (!priv->tstarted) {
			struct stat st;

			priv->tstarted = 1;
			priv->tstream = (fstat(fileno(seg->fp), &st) == 0 && (S_ISFIFO(st.st_mode) || S_ISSOCK(st.st_mode) || S_ISCHR(st.st_mode)));
			priv->tremain = (seg->fmt.frames == WAVE_FRAMES_UNKNOWN) ? WAVE_FRAMES_UNKNOWN : seg->fmt.frames * seg->fmt.frame;
			priv->tframes = 0;
			priv->pend = 0;
			/* the previous file is closed when the next one is read */
			pthread_mutex_lock(&priv->lock);
			prev = &priv->seg[(priv->tseg + WAVE_SEGMENTS - 1) % WAVE_SEGMENTS];
			if (priv->tseg && prev->num == priv->tseg - 1 && prev->fp) {
				if (prev->fp != priv->first_fp)
					close_fp(prev->fp);
				prev->fp = NULL;
			}
			pthread_mutex_unlock(&priv->lock);
		}
		/* how much space is in buffer */
		readp = __atomic_load_n(&play->buffer_readp, __ATOMIC_ACQUIRE);
		writep = play->buffer_writep;
		space = (size + readp - writep - 1) % size - priv->pend;
		if (space <= 0) {
			usleep(BLOCKING(priv) ? WAVE_POLL_US_BLOCKING : WAVE_POLL_US);
			continue;
		}
		/* only read up to the end of buffer and of the data */
		pos = (writep + priv->pend) % size;
		to_read = size - pos;
		if (to_read > space)
			to_read = space;
		if (priv->tremain != WAVE_FRAMES_UNKNOWN && (uint64_t)to_read > priv->tremain)
			to_read = priv->tremain;
		/* a pipe: what it holds now, at least 1 ms of frames (a wait for those only). fread()
		 * returns only when it has all it was asked for: asked for the whole free ring, it held
		 * the stream back until that much (up to the ring's seconds) had come through the pipe. */
		if (priv->tstream) {
			int avail = 0, least = seg->fmt.frame * (seg->fmt.samplerate / 1000 > 0 ? seg->fmt.samplerate / 1000 : 1);

			if (ioctl(fileno(seg->fp), FIONREAD, &avail) < 0 || avail < least)
				avail = least;
			if (to_read > avail)
				to_read = avail;
		}
		errno = 0;
		len = (to_read) ? fread(play->buffer + pos, 1, to_read, seg->fp) : 0;
		/* a pipe interrupted by a signal: not its end */
		if (len < (size_t)to_read && ferror(seg->fp) && errno == EINTR) {
			clearerr(seg->fp);
			to_read = len;
		} else if (len < (size_t)to_read && ferror(seg->fp)) {
			int e = errno;

			LOGP(DWAVE, LOGL_ERROR, "Failed to read from playback WAVE file! (errno %d)\n", e);
			/* the stream ends here, on an error: no loop, no further files */
			set_end_error(priv, -(e ? e : EIO));
			__atomic_store_n(&priv->loop, 0, __ATOMIC_RELAXED);
			__atomic_store_n(&priv->list_done, 1, __ATOMIC_RELEASE);
		}
		priv->pend += len;
		if (priv->tremain != WAVE_FRAMES_UNKNOWN)
			priv->tremain -= len;
		whole = priv->pend - priv->pend % seg->fmt.frame;
		ended = (len < (size_t)to_read || priv->tremain == 0);
		/* the end of the file is published before its last frames and before the bytes of the next file */
		if (ended) {
			seg->final = priv->tframes + whole / seg->fmt.frame;
			__atomic_store_n(&seg->done, 1, __ATOMIC_RELEASE);
		}
		if (whole) {
			priv->tframes += whole / seg->fmt.frame;
			priv->pend -= whole;
			__atomic_store_n(&play->buffer_writep, (writep + whole) % size, __ATOMIC_RELEASE);
		}
		if (ended) {
			priv->pend = 0; /* a partial frame at the end is dropped */
			priv->tseg++;
			priv->tstarted = 0;
		}
	}

	return NULL;
}

int wave_parse_channel_map(wave_play_opts_t *opts, const char *text, int channels)
{
	const char *p = text;
	char *end;
	long n;
	int c;

	if (channels < 1 || channels > WAVE_MAX_CHANNELS)
		return -EINVAL;
	if (!strcmp(text, "mix")) {
		for (c = 0; c < channels; c++)
			opts->map[c] = WAVE_MAP_MIX;
		opts->map_set = 1;
		return 0;
	}
	for (c = 0; c < channels; c++) {
		n = strtol(p, &end, 10);
		if (end == p || n < 1 || n > WAVE_MAX_CHANNELS)
			return -EINVAL;
		opts->map[c] = n - 1;
		p = end;
		if (*p == ',')
			p++;
		else if (*p == '\0') {
			/* one number: that channel to all */
			if (c == 0) {
				while (++c < channels)
					opts->map[c] = n - 1;
				break;
			}
			if (c != channels - 1)
				return -EINVAL;
		} else
			return -EINVAL;
	}
	if (*p)
		return -EINVAL;
	opts->map_set = 1;
	return 0;
}

int wave_create_playback(wave_play_t *play, const char *filename, int *samplerate_p, int *channels_p, double max_deviation)
{
	return wave_create_playback_opts(play, filename, samplerate_p, channels_p, max_deviation, NULL);
}

int wave_create_playback_opts(wave_play_t *play, const char *filename, int *samplerate_p, int *channels_p, double max_deviation, const wave_play_opts_t *opts)
{
	struct wave_play_priv *priv = NULL;
	struct wave_format fmt;
	char text[WAVE_MAX_CHANNELS * 4 + 8];
	int rc = -EINVAL, c;
	struct wave_raw_in rin;
	struct wave_list *list = NULL;
	char first[PATH_MAX];
	const char *list_name = filename;
	int skip_bad = wave_skip_bad_default || (opts && opts->skip_bad), number = 0;
	wave_play_opts_t with_map;

	memset(play, 0, sizeof(*play));
	play->max_deviation = max_deviation;
	/* --read-channels: for an audio file of a caller without a map of its own; a caller that takes the
	 * file's channels (0) gets the map's: one per entry, mix or <n> one */
	if (wave_read_channels_default && (!opts || (!opts->map_set && !opts->iq)) && *channels_p == 0) {
		int m[WAVE_MAX_CHANNELS];

		*channels_p = wave_parse_write_map(wave_read_channels_default, WAVE_MAX_CHANNELS, m);
		if (*channels_p < 1)
			*channels_p = 0;
	}
	if (wave_read_channels_default && (!opts || (!opts->map_set && !opts->iq)) && *channels_p > 0) {
		if (opts)
			with_map = *opts;
		else
			memset(&with_map, 0, sizeof(with_map));
		if (wave_parse_channel_map(&with_map, wave_read_channels_default, *channels_p) < 0) {
			LOGP(DWAVE, LOGL_ERROR, "WAVE error: --read-channels '%s' does not fit the %d channel(s) read from '%s'.\n",
				wave_read_channels_default, *channels_p, filename);
			return -EINVAL;
		}
		opts = &with_map;
	}

	if (opts && opts->raw) {
		rin.raw = *opts->raw;
		rin.samplerate = (opts->raw_samplerate) ? opts->raw_samplerate : *samplerate_p;
		rin.channels = (opts->raw_channels) ? opts->raw_channels : *channels_p;
	}
	/* a list: its first file that can be read (or the first, if bad entries stop it) */
	if (wave_name_is_list(filename)) {
		const char *name;
		list = wave_list_open(filename, &rc);
		if (!list)
			return rc;
		while (1) {
			name = wave_list_next(list, &number);
			if (!name) {
				LOGP(DWAVE, LOGL_ERROR, "WAVE error: No file to read in '%s'!\n", filename);
				wave_list_close(list);
				return -ENOENT;
			}
			snprintf(first, sizeof(first), "%s", name);
			/* stdin is the list: no sample input */
			play->fp = (!strcmp(name, "-")) ? NULL : open_file(name, &fmt, NULL, (opts && opts->raw) ? &rin : NULL, &rc);
			if (play->fp)
				break;
			if (!skip_bad) {
				LOGP(DWAVE, LOGL_ERROR, "The list stops at entry %d '%s' (see above; --read-skip-bad goes on with the next).\n", number, name);
				wave_list_close(list);
				return (rc < 0) ? rc : -EINVAL;
			}
			LOGP(DWAVE, LOGL_NOTICE, "List entry %d '%s' skipped.\n", number, name);
		}
		filename = first;
	} else {
		play->fp = open_file(filename, &fmt, NULL, (opts && opts->raw) ? &rin : NULL, &rc);
		if (!play->fp)
			return rc;
	}
	rc = -EINVAL;

	if (*channels_p == 0)
		*channels_p = fmt.channels;
	if (*channels_p < 1 || *channels_p > WAVE_MAX_CHANNELS) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: %d channels asked for, we support up to %d!\n", *channels_p, WAVE_MAX_CHANNELS);
		goto error;
	}
	priv = calloc(1, sizeof(*priv));
	if (!priv) {
		LOGP(DWAVE, LOGL_ERROR, "No mem!\n");
		rc = -ENOMEM;
		goto error;
	}
	if (opts && opts->iq && fmt.container == WAVE_C_FLAC) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: '%s': " WAVE_FLAC_AUDIO_ONLY "\n", filename);
		goto error;
	}
	if (opts && opts->iq && fmt.channels != 2) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: An I/Q file needs 2 channels (I and Q), this one has %d!\n", fmt.channels);
		goto error;
	}
	/* channel map */
	if (opts && opts->map_set) {
		for (c = 0; c < *channels_p; c++) {
			if (opts->map[c] != WAVE_MAP_MIX && (opts->map[c] < 0 || opts->map[c] >= fmt.channels)) {
				LOGP(DWAVE, LOGL_ERROR, "WAVE error: Channel map wants file channel %d, but the file has %d channel(s)\n", opts->map[c] + 1, fmt.channels);
				goto error;
			}
			priv->map[c] = opts->map[c];
		}
	} else if (fmt.channels == *channels_p) {
		for (c = 0; c < *channels_p; c++)
			priv->map[c] = c;
	} else if (fmt.channels == 1) {
		/* a mono file to all channels */
		for (c = 0; c < *channels_p; c++)
			priv->map[c] = 0;
	} else {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: We expect %d cannel(s), but wave file only has %d channel(s)\n", *channels_p, fmt.channels);
		goto error;
	}
	priv->identity = (fmt.channels == *channels_p);
	for (c = 0; c < *channels_p; c++) {
		if (priv->map[c] != c)
			priv->identity = 0;
		if (priv->map[c] == WAVE_MAP_MIX)
			priv->has_mix = 1;
	}
	if (*samplerate_p == 0)
		*samplerate_p = fmt.samplerate;
	if (fmt.samplerate != *samplerate_p) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: The WAVE file's sample rate (%d) does not match our sample rate (%d)!\n", fmt.samplerate, *samplerate_p);
		goto error;
	}

	pthread_mutex_init(&priv->lock, NULL);
	priv->samplerate = fmt.samplerate;
	priv->file_channels = fmt.channels;
	priv->iq = (opts && opts->iq);
	if (opts && opts->raw) {
		priv->raw_in = rin;
		priv->has_raw = 1;
	}
	priv->seg[0].fp = play->fp;
	priv->first_fp = play->fp;
	priv->seg[0].name = strdup(filename);
	priv->seg[0].fmt = fmt;
	priv->post = 1;
	priv->loop = (opts) ? opts->loop : 0;
	priv->block = (opts) ? opts->block : 0;
	play->priv = priv;
	if (priv->loop && !loop_possible(play))
		priv->loop = 0;
	/* a list: the thread opens its next files as the stream goes on; a loop reads the list again
	 * from the top when it ends (not one from stdin) */
	if (list) {
		priv->list = list;
		priv->list_name = strdup(list_name);
		priv->skip_bad = skip_bad;
		priv->seg[0].list_number = number;
		priv->list_frames = (fmt.frames == WAVE_FRAMES_UNKNOWN) ? 0 : fmt.frames;
		priv->list_good = 1;
		priv->loop = 0;
		if (opts && opts->loop && list_loop_possible(priv))
			priv->list_loop = 1;
	}

	play->channels = *channels_p;
	priv->left = (fmt.frames == WAVE_FRAMES_UNKNOWN) ? WAVE_LEFT_UNKNOWN : fmt.frames;
	sync_left(play);

	play->buffer_size = wave_ring_size(fmt.samplerate, fmt.frame);
	play->buffer = calloc(play->buffer_size, 1);
	if (!play->buffer) {
		LOGP(DWAVE, LOGL_ERROR, "No mem!\n");
		rc = -ENOMEM;
		goto error;
	}

	rc = pthread_create(&play->tid, NULL, playback_child, play);
	if (rc) {
		LOGP(DWAVE, LOGL_ERROR, "Failed to create thread to playback WAVE file! (errno %d)\n", rc);
		rc = -rc;
		goto error;
	}

	LOGP(DWAVE, LOGL_NOTICE, "*** Reading WAVE file from %s.\n", filename);
	log_format(LOGL_NOTICE, &fmt);
	LOGP(DWAVE, LOGL_INFO, "WAVE file: buffer %d bytes (%.3f s)\n", play->buffer_size, (double)play->buffer_size / fmt.frame / fmt.samplerate);
	if (!priv->identity) {
		text[0] = '\0';
		for (c = 0; c < *channels_p; c++) {
			if (priv->map[c] == WAVE_MAP_MIX)
				snprintf(text + strlen(text), sizeof(text) - strlen(text), "%smix", (c) ? "," : "");
			else
				snprintf(text + strlen(text), sizeof(text) - strlen(text), "%s%d", (c) ? "," : "", priv->map[c] + 1);
		}
		LOGP(DWAVE, LOGL_NOTICE, "WAVE file: %d channel(s) to %d, file channel per channel: %s\n", fmt.channels, *channels_p, text);
	}

	return 0;

error:
	if (play->priv) {
		pthread_mutex_destroy(&priv->lock);
		play->priv = NULL;
	}
	if (priv) {
		free(priv->seg[0].name);
		free(priv);
	}
	if (play->buffer) {
		free(play->buffer);
		play->buffer = NULL;
	}
	if (play->fp) {
		close_fp(play->fp);
		play->fp = NULL;
	}
	wave_list_close(list);
	return rc;
}

int wave_set_next(wave_play_t *play, const char *filename)
{
	struct wave_play_priv *priv = play->priv;
	struct wave_format fmt;
	FILE *fp;
	int rc;

	if (!play->fp || !priv)
		return -EINVAL;
	fp = open_file(filename, &fmt, priv, (priv->has_raw) ? &priv->raw_in : NULL, &rc);
	if (!fp)
		return rc;
	rc = post_segment(priv, fp, filename, &fmt, 0);
	if (rc < 0) {
		LOGP(DWAVE, LOGL_ERROR, "WAVE error: Too many files queued, '%s' refused\n", filename);
		close_fp(fp);
		return rc;
	}
	LOGP(DWAVE, LOGL_NOTICE, "*** Next WAVE file %s.\n", filename);
	log_format(LOGL_NOTICE, &fmt);
	return 0;
}

static int more_coming(struct wave_play_priv *priv);

void wave_set_loop(wave_play_t *play, int on)
{
	struct wave_play_priv *priv = play->priv;

	if (!priv)
		return;
	/* a list: the whole list again at its end (gapless); one that ended normally starts its next
	 * round now, one that stopped on an error does not */
	if (priv->list_name) {
		if (on && !list_loop_possible(priv))
			return;
		__atomic_store_n(&priv->list_loop, on, __ATOMIC_RELAXED);
		if (on && __atomic_load_n(&priv->list_done, __ATOMIC_ACQUIRE) && !__atomic_load_n(&priv->end_error, __ATOMIC_ACQUIRE)
		 && !priv->finished_logged)
			__atomic_store_n(&priv->list_done, 0, __ATOMIC_RELEASE);
		return;
	}
	if (!on || loop_possible(play))
		__atomic_store_n(&priv->loop, on, __ATOMIC_RELAXED);
}

int wave_play_status(wave_play_t *play)
{
	struct wave_play_priv *priv = play->priv;
	int e;

	if (!priv)
		return -EINVAL;
	/* not at the end yet (more to read, a loop, a list going on) */
	if (!priv->finished_logged || more_coming(priv))
		return 0;
	e = __atomic_load_n(&priv->end_error, __ATOMIC_ACQUIRE);
	return (e < 0) ? e : 1;
}

int wave_next_pending(wave_play_t *play)
{
	struct wave_play_priv *priv = play->priv;

	if (!priv)
		return 0;
	return __atomic_load_n(&priv->post, __ATOMIC_ACQUIRE) - priv->rseg - 1;
}

int wave_get_info(wave_play_t *play, wave_info_t *info)
{
	struct wave_play_priv *priv = play->priv;
	const struct wave_format *f;

	memset(info, 0, sizeof(*info));
	if (!priv)
		return -EINVAL;
	f = &priv->seg[priv->rseg % WAVE_SEGMENTS].fmt;
	container_text(info->container, sizeof(info->container), f);
	info->encoding = f->encoding;
	info->encoding_name = wave_encoding_name(f->encoding);
	info->big = f->big;
	info->centre_freq = f->centre_freq;
	info->start_time = f->start_time;
	info->samplerate = f->samplerate;
	info->channels = f->channels;
	info->frames = (f->frames == WAVE_FRAMES_UNKNOWN) ? -1 : (int64_t)f->frames;
	info->left = (f->frames == WAVE_FRAMES_UNKNOWN && !__atomic_load_n(&priv->seg[priv->rseg % WAVE_SEGMENTS].done, __ATOMIC_ACQUIRE)) ? -1 : (int64_t)priv->left;
	return 0;
}


/* a loop, or a list with files still to come: the stream has not ended */
static int more_coming(struct wave_play_priv *priv)
{
	return __atomic_load_n(&priv->loop, __ATOMIC_RELAXED) || (priv->list && !__atomic_load_n(&priv->list_done, __ATOMIC_ACQUIRE));
}

static void sync_left(wave_play_t *play)
{
	play->left = (play->priv->left > UINT32_MAX) ? UINT32_MAX : play->priv->left;
	/* looping or a list does not end: the next file not read yet is an underrun */
	if (!play->left && more_coming(play->priv))
		play->left = UINT32_MAX;
}

/* frames of the current file in the ring; 'left' exact once the thread has read all of it */
static int frames_available(wave_play_t *play)
{
	struct wave_play_priv *priv = play->priv;
	struct wave_seg *seg = &priv->seg[priv->rseg % WAVE_SEGMENTS];
	int writep, bytes;
	uint64_t frames;

	/* writep first, then done: if not done, all bytes up to writep are this file's */
	writep = __atomic_load_n(&play->buffer_writep, __ATOMIC_ACQUIRE);
	if (__atomic_load_n(&seg->done, __ATOMIC_ACQUIRE))
		priv->left = seg->final - priv->consumed;
	bytes = (play->buffer_size + writep - play->buffer_readp) % play->buffer_size;
	frames = bytes / seg->fmt.frame;
	if (frames > priv->left)
		frames = priv->left;
	return frames;
}

/* the current file is played: go on with the next one, if any */
static int next_segment(wave_play_t *play)
{
	struct wave_play_priv *priv = play->priv;
	struct wave_seg *seg;

	if (!priv)
		return 0;
	seg = &priv->seg[priv->rseg % WAVE_SEGMENTS];
	if (!__atomic_load_n(&seg->done, __ATOMIC_ACQUIRE) || priv->consumed < seg->final)
		return 0;
	if (__atomic_load_n(&priv->post, __ATOMIC_ACQUIRE) - priv->rseg <= 1) {
		if (!priv->finished_logged && !more_coming(priv)) {
			priv->finished_logged = 1;
			if (seg->fmt.frames != WAVE_FRAMES_UNKNOWN && seg->final < seg->fmt.frames)
				LOGP(DWAVE, LOGL_NOTICE, "*** Finished reading WAVE file. (short read)\n");
			else
				LOGP(DWAVE, LOGL_NOTICE, "*** Finished reading WAVE file.\n");
		}
		return 0;
	}
	__atomic_store_n(&priv->rseg, priv->rseg + 1, __ATOMIC_RELEASE);
	priv->consumed = 0;
	priv->finished_logged = 0;
	seg = &priv->seg[priv->rseg % WAVE_SEGMENTS];
	priv->left = (seg->fmt.frames == WAVE_FRAMES_UNKNOWN) ? WAVE_LEFT_UNKNOWN : seg->fmt.frames;
	sync_left(play);
	if (seg->list_number)
		LOGP(DWAVE, LOGL_NOTICE, "*** Reading WAVE file from %s (%d of the list).\n", seg->name, seg->list_number);
	else
		LOGP(DWAVE, LOGL_DEBUG, "*** Continue with WAVE file %s.\n", seg->name);
	return 1;
}

/* decode frames from the ring to the caller's channels */
static void decode_frames(wave_play_t *play, const struct wave_format *f, sample_t **samples, int offset, int num)
{
	struct wave_play_priv *priv = play->priv;
	double max_deviation = play->max_deviation;
	int size = play->buffer_size, readp = play->buffer_readp;
	int frame = f->frame, bytes = f->bytes, fch = f->channels, channels = play->channels;
	uint8_t tmp[WAVE_MAX_CHANNELS * 8];
	const uint8_t *p;
	double mix = 0.0;
	int i, c, b, m;

	for (i = 0; i < num; i++) {
		p = play->buffer + readp;
		if (readp + frame > size) {
			/* frame wraps at the end of the ring */
			for (b = 0; b < frame; b++)
				tmp[b] = play->buffer[(readp + b) % size];
			p = tmp;
		}
		if (priv->identity) {
			for (c = 0; c < channels; c++)
				samples[c][offset + i] = sample_raw_decode_value(&f->raw, p + c * bytes) * max_deviation;
		} else {
			if (priv->has_mix) {
				mix = 0.0;
				for (m = 0; m < fch; m++)
					mix += sample_raw_decode_value(&f->raw, p + m * bytes) * max_deviation;
				mix /= fch;
			}
			for (c = 0; c < channels; c++) {
				m = priv->map[c];
				samples[c][offset + i] = (m == WAVE_MAP_MIX) ? mix : sample_raw_decode_value(&f->raw, p + m * bytes) * max_deviation;
			}
		}
		readp += frame;
		if (readp >= size)
			readp -= size;
	}
	__atomic_store_n(&play->buffer_readp, readp, __ATOMIC_RELEASE);
}

int wave_read(wave_play_t *play, sample_t **samples, int length)
{
	struct wave_play_priv *priv = play->priv;
	int i, c;
	int to_read, want, cap;
	int got = 0;

	while (priv && got < length) {
		/* the current file has finished */
		if (priv->left == 0 && !next_segment(play)) {
			/* batch: a loop's next copy is being opened */
			if (BLOCKING(priv) && more_coming(priv)) {
				usleep(WAVE_POLL_US_BLOCKING);
				continue;
			}
			break;
		}

		/* how much do we read from buffer */
		want = length - got;
		to_read = frames_available(play);
		/* the most the ring holds of this file */
		cap = (play->buffer_size - 1) / priv->seg[priv->rseg % WAVE_SEGMENTS].fmt.frame - 1;
		/* batch: wait for the file thread to read the samples asked for, so
		 * no silence is put in that is not in the file */
		while (BLOCKING(priv) && to_read < want && (uint64_t)to_read < priv->left && to_read < cap) {
			usleep(WAVE_POLL_US_BLOCKING);
			to_read = frames_available(play);
		}
		if (to_read > want)
			to_read = want;
		if (to_read == 0) {
			if (priv->left == 0)
				continue; /* end of the file found now */
			break; /* underrun */
		}

		/* read from buffer */
		decode_frames(play, &priv->seg[priv->rseg % WAVE_SEGMENTS].fmt, samples, got, to_read);
		got += to_read;
		priv->consumed += to_read;
		priv->left -= to_read;

		/* underrun: the rest is silence, as before (batch: more than the ring holds, go on) */
		if (to_read < want && priv->left && !BLOCKING(priv))
			break;
	}
	if (priv) {
		/* 'left' is not 0 at the switch to a next file */
		if (priv->left == 0)
			next_segment(play);
		sync_left(play);
	}

	for (i = got; i < length; i++) {
		for (c = 0; c < play->channels; c++)
			samples[c][i] = 0;
	}
	return got;
}


void wave_destroy_playback(wave_play_t *play)
{
	struct wave_play_priv *priv = play->priv;
	int i;

	if (!play->fp)
		return;

	/* finish thread if not already */
	__atomic_store_n(&play->finish, 1, __ATOMIC_RELEASE);
	pthread_join(play->tid, NULL);

	if (priv) {
		for (i = 0; i < WAVE_SEGMENTS; i++) {
			if (priv->seg[i].fp && priv->seg[i].fp != priv->first_fp)
				close_fp(priv->seg[i].fp);
			free(priv->seg[i].name);
		}
		pthread_mutex_destroy(&priv->lock);
		wave_list_close(priv->list);
		free(priv->list_name);
		free(priv);
		play->priv = NULL;
	}
	close_fp(play->fp);
	free(play->buffer);
	play->buffer = NULL;
	play->fp = NULL;
}

