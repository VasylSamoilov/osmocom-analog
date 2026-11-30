/* FLAC (libFLAC, loaded at run time) as a stream of PCM bytes
 *
 * libwave reads and writes FILE streams of interleaved PCM: a FLAC file is wrapped in a custom stream
 * (fopencookie): reading decodes its frames to little endian PCM (16, 24 or 32 bit, by the file's bits per
 * sample), writing encodes the PCM given (16 or 24 bit). So the reader and the recorder (ring, thread,
 * rotation, lists, loops) stay as they are.
 *
 * libFLAC is not needed to build: its few functions are taken with dlopen() (as libsdr does librtlsdr), its
 * structures declared here as far as used (the layout of FLAC 1.x, checked against its headers by a test).
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <dlfcn.h>
#include <pthread.h>
#include <sys/types.h>
#include <sys/stat.h>
#include "../liblogging/logging.h"
#include "wave_flac.h"

/* --- libFLAC, as far as used (FLAC/format.h, stream_decoder.h, stream_encoder.h) --- */
typedef int flac_bool;
typedef struct {
	uint32_t	blocksize;
	uint32_t	sample_rate;
	uint32_t	channels;
	int		channel_assignment;
	uint32_t	bits_per_sample;
	/* (more, not used) */
} flac_frame_header;
typedef struct {
	flac_frame_header header;
	/* (more, not used) */
} flac_frame;
typedef struct {
	uint32_t	min_blocksize, max_blocksize;
	uint32_t	min_framesize, max_framesize;
	uint32_t	sample_rate;
	uint32_t	channels;
	uint32_t	bits_per_sample;
	uint64_t	total_samples;
	uint8_t		md5sum[16];
} flac_stream_info;
typedef struct {
	int		type;		/* 0: STREAMINFO */
	flac_bool	is_last;
	uint32_t	length;
	union {
		flac_stream_info stream_info;
		uint8_t	other[128];
	} data;
} flac_metadata;
typedef void flac_decoder;
typedef void flac_encoder;
typedef int (*flac_read_cb)(const flac_decoder *, uint8_t *, size_t *, void *);
typedef int (*flac_write_cb)(const flac_decoder *, const flac_frame *, const int32_t *const *, void *);
typedef void (*flac_meta_cb)(const flac_decoder *, const flac_metadata *, void *);
typedef void (*flac_error_cb)(const flac_decoder *, int, void *);
typedef int (*flac_enc_write_cb)(const flac_encoder *, const uint8_t *, size_t, uint32_t, uint32_t, void *);
typedef int (*flac_enc_seek_cb)(const flac_encoder *, uint64_t, void *);
typedef int (*flac_enc_tell_cb)(const flac_encoder *, uint64_t *, void *);
enum { FLAC_READ_CONTINUE = 0, FLAC_READ_END = 1, FLAC_READ_ABORT = 2 };
enum { FLAC_ENC_OK = 0, FLAC_ENC_ERROR = 1, FLAC_ENC_UNSUPPORTED = 2 };	/* write: OK, FATAL; seek/tell: OK, ERROR, UNSUPPORTED */
enum { FLAC_WRITE_CONTINUE = 0, FLAC_WRITE_ABORT = 1 };
enum { FLAC_STATE_END_OF_STREAM = 4 };	/* FLAC__STREAM_DECODER_END_OF_STREAM */

static struct {
	int		tried, ok;
	flac_decoder	*(*dec_new)(void);
	void		(*dec_delete)(flac_decoder *);
	int		(*dec_init_stream)(flac_decoder *, flac_read_cb, void *, void *, void *, void *, flac_write_cb, flac_meta_cb, flac_error_cb, void *);
	flac_bool	(*dec_metadata)(flac_decoder *);
	flac_bool	(*dec_single)(flac_decoder *);
	int		(*dec_state)(const flac_decoder *);
	flac_bool	(*dec_finish)(flac_decoder *);	flac_encoder	*(*enc_new)(void);
	void		(*enc_delete)(flac_encoder *);
	flac_bool	(*enc_channels)(flac_encoder *, uint32_t);
	flac_bool	(*enc_bits)(flac_encoder *, uint32_t);
	flac_bool	(*enc_rate)(flac_encoder *, uint32_t);
	flac_bool	(*enc_level)(flac_encoder *, uint32_t);
	flac_bool	(*enc_total)(flac_encoder *, uint64_t);
	flac_bool	(*enc_subset)(flac_encoder *, flac_bool);
	int		(*enc_init_stream)(flac_encoder *, flac_enc_write_cb, flac_enc_seek_cb, flac_enc_tell_cb, void *, void *);
	flac_bool	(*enc_process)(flac_encoder *, const int32_t *, uint32_t);
	flac_bool	(*enc_finish)(flac_encoder *);
} flac;

static pthread_mutex_t load_lock = PTHREAD_MUTEX_INITIALIZER;

static int flac_load(void)
{
	static const char *const names[] = { "libFLAC.so.14", "libFLAC.so.12", "libFLAC.so.8", "libFLAC.so", NULL };
	void *h = NULL;
	int i;

	pthread_mutex_lock(&load_lock);
	if (flac.tried) {
		pthread_mutex_unlock(&load_lock);
		if (!flac.ok)
			LOGP(DWAVE, LOGL_ERROR, "FLAC: libFLAC is not loaded (see above).\n");
		return flac.ok ? 0 : -ENOSYS;
	}
	flac.tried = 1;
	for (i = 0; names[i] && !h; i++)
		h = dlopen(names[i], RTLD_NOW | RTLD_LOCAL);
	if (!h) {
		LOGP(DWAVE, LOGL_ERROR, "FLAC: libFLAC cannot be loaded (install libflac14 or libFLAC): %s\n", dlerror());
		pthread_mutex_unlock(&load_lock);
		return -ENOSYS;
	}
#define SYM(field, name) \
	if (!(*(void **)&flac.field = dlsym(h, name))) { \
		LOGP(DWAVE, LOGL_ERROR, "FLAC: libFLAC has no %s\n", name); \
		pthread_mutex_unlock(&load_lock); \
		return -ENOSYS; \
	}
	SYM(dec_new, "FLAC__stream_decoder_new")
	SYM(dec_delete, "FLAC__stream_decoder_delete")
	SYM(dec_init_stream, "FLAC__stream_decoder_init_stream")
	SYM(dec_metadata, "FLAC__stream_decoder_process_until_end_of_metadata")
	SYM(dec_single, "FLAC__stream_decoder_process_single")
	SYM(dec_state, "FLAC__stream_decoder_get_state")
	SYM(dec_finish, "FLAC__stream_decoder_finish")	SYM(enc_new, "FLAC__stream_encoder_new")
	SYM(enc_delete, "FLAC__stream_encoder_delete")
	SYM(enc_channels, "FLAC__stream_encoder_set_channels")
	SYM(enc_bits, "FLAC__stream_encoder_set_bits_per_sample")
	SYM(enc_rate, "FLAC__stream_encoder_set_sample_rate")
	SYM(enc_level, "FLAC__stream_encoder_set_compression_level")
	SYM(enc_total, "FLAC__stream_encoder_set_total_samples_estimate")
	SYM(enc_subset, "FLAC__stream_encoder_set_streamable_subset")
	SYM(enc_init_stream, "FLAC__stream_encoder_init_stream")
	SYM(enc_process, "FLAC__stream_encoder_process_interleaved")
	SYM(enc_finish, "FLAC__stream_encoder_finish")
#undef SYM
	flac.ok = 1;
	pthread_mutex_unlock(&load_lock);
	return 0;
}

/* --- the files behind the streams (a loop opens it again: not of a pipe; the disk space check: its fd) --- */
struct flac_stream {
	struct flac_stream *next;
	FILE		*cookie;	/* the stream libwave has */
	int		fd;		/* its file's, -1: stdin, stdout */
	int		regular;	/* a regular file (not a pipe) */
};
static struct flac_stream *streams;	/* every open one (in its flac_in or flac_out) */
static pthread_mutex_t streams_lock = PTHREAD_MUTEX_INITIALIZER;

static void stream_note(struct flac_stream *s, FILE *cookie, FILE *file)
{
	struct stat st;

	s->cookie = cookie;
	s->fd = (file == stdin || file == stdout) ? -1 : fileno(file);
	s->regular = (s->fd >= 0 && fstat(s->fd, &st) == 0 && S_ISREG(st.st_mode));
	pthread_mutex_lock(&streams_lock);
	s->next = streams;
	streams = s;
	pthread_mutex_unlock(&streams_lock);
}

static void stream_forget(const struct flac_stream *s)
{
	struct flac_stream **p;

	pthread_mutex_lock(&streams_lock);
	for (p = &streams; *p; p = &(*p)->next) {
		if (*p == s) {
			*p = s->next;
			break;
		}
	}
	pthread_mutex_unlock(&streams_lock);
}

int wave_flac_stream(const FILE *fp, int *regular)
{
	const struct flac_stream *s;
	int found = 0;

	pthread_mutex_lock(&streams_lock);
	for (s = streams; s; s = s->next) {
		if (s->cookie == fp) {
			if (regular)
				*regular = s->regular;
			found = 1;
			break;
		}
	}
	pthread_mutex_unlock(&streams_lock);
	return found;
}

int wave_flac_fileno(const FILE *fp)
{
	const struct flac_stream *s;
	int fd = -1;

	pthread_mutex_lock(&streams_lock);
	for (s = streams; s; s = s->next) {
		if (s->cookie == fp) {
			fd = s->fd;
			break;
		}
	}
	pthread_mutex_unlock(&streams_lock);
	return fd;
}

/* --- reading --- */
struct flac_in {
	struct flac_stream s;
	FILE		*fp;		/* the FLAC file */
	flac_decoder	*dec;
	uint64_t	decoded;	/* frames */	int		failed;		/* ended on an error: reads give EIO */
	uint8_t		prefix[16];	/* what libwave read to find the magic, given back first */
	int		prefix_len, prefix_pos;
	flac_stream_info info;
	int		have_info;
	int		bytes;		/* PCM bytes per sample: 2, 3 or 4 */
	int		shift;		/* to fill them (12 bit: << 4) */
	uint8_t		*pcm;		/* decoded, not taken yet */
	size_t		pcm_len, pcm_pos, pcm_size;
	int		error;
};

static int in_read_cb(const flac_decoder *d, uint8_t *buf, size_t *bytes, void *client)
{
	struct flac_in *in = client;
	size_t n = 0, want = *bytes;

	(void)d;
	while (in->prefix_pos < in->prefix_len && n < want)
		buf[n++] = in->prefix[in->prefix_pos++];
	if (n < want)
		n += fread(buf + n, 1, want - n, in->fp);
	*bytes = n;
	if (n)
		return FLAC_READ_CONTINUE;
	return ferror(in->fp) ? FLAC_READ_ABORT : FLAC_READ_END;
}

static int in_write_cb(const flac_decoder *d, const flac_frame *frame, const int32_t *const *buffer, void *client)
{
	struct flac_in *in = client;
	uint32_t n = frame->header.blocksize, ch = frame->header.channels, i, c;
	size_t need = (size_t)n * ch * in->bytes;
	uint8_t *p;

	(void)d;
	/* after a damaged frame nothing more (the stream ends there) */
	if (in->error)
		return FLAC_WRITE_ABORT;
	if (ch != in->info.channels) {
		LOGP(DWAVE, LOGL_ERROR, "FLAC: a frame has %u channel(s), the stream %u.\n", ch, in->info.channels);
		in->error = 1;
		return FLAC_WRITE_ABORT;
	}
	/* the part taken out of the buffer: moved to its start */
	if (in->pcm_pos) {
		memmove(in->pcm, in->pcm + in->pcm_pos, in->pcm_len - in->pcm_pos);
		in->pcm_len -= in->pcm_pos;
		in->pcm_pos = 0;
	}
	if (in->pcm_len + need > in->pcm_size) {
		uint8_t *q = realloc(in->pcm, in->pcm_len + need);

		if (!q)
			return FLAC_WRITE_ABORT;
		in->pcm = q;
		in->pcm_size = in->pcm_len + need;
	}
	p = in->pcm + in->pcm_len;
	for (i = 0; i < n; i++) {
		for (c = 0; c < ch; c++) {
			uint32_t v = (uint32_t)buffer[c][i] << in->shift;

			*p++ = v;
			*p++ = v >> 8;
			if (in->bytes > 2)
				*p++ = v >> 16;
			if (in->bytes > 3)
				*p++ = v >> 24;
		}
	}
	in->pcm_len += need;
	in->decoded += n;
	return FLAC_WRITE_CONTINUE;
}

static void in_meta_cb(const flac_decoder *d, const flac_metadata *m, void *client)
{
	(void)d;
	if (m->type == 0) {
		struct flac_in *in = client;

		in->info = m->data.stream_info;
		in->have_info = 1;
	}
}

static void in_error_cb(const flac_decoder *d, int status, void *client)
{
	static const char *const text[] = { "lost sync (damaged or cut off)", "bad frame header", "frame CRC wrong", "unparseable stream",
		"bad metadata" };
	struct flac_in *in = client;

	(void)d;
	LOGP(DWAVE, LOGL_ERROR, "FLAC: decoding error after %llu samples: %s.\n", (unsigned long long)in->decoded,
		(status >= 0 && status < 5) ? text[status] : "unknown");
	in->error = 1;
}

static ssize_t in_cookie_read(void *cookie, char *buf, size_t size)
{
	struct flac_in *in = cookie;
	size_t n = 0, k;

	while (n < size) {
		if (in->pcm_pos < in->pcm_len) {
			k = in->pcm_len - in->pcm_pos;
			if (k > size - n)
				k = size - n;
			memcpy(buf + n, in->pcm + in->pcm_pos, k);
			in->pcm_pos += k;
			n += k;
			continue;
		}
		in->pcm_len = in->pcm_pos = 0;
		if (in->failed)
			break;
		/* a damaged frame: the stream ends with an error after what came before it (no gap in the samples) */
		if (in->error) {
			in->failed = 1;
			break;
		}
		if (flac.dec_state(in->dec) == FLAC_STATE_END_OF_STREAM) {
			/* short of the length its header gives: an error too (truncated) */
			if (in->info.total_samples && in->decoded < in->info.total_samples) {
				LOGP(DWAVE, LOGL_ERROR, "FLAC: the file ends after %llu of the %llu samples its header gives.\n",
					(unsigned long long)in->decoded, (unsigned long long)in->info.total_samples);
				in->failed = 1;
			}
			break;
		}
		if (!flac.dec_single(in->dec) && !in->error) {
			LOGP(DWAVE, LOGL_ERROR, "FLAC: decoding failed (state %d).\n", flac.dec_state(in->dec));
			in->failed = 1;
		}
	}
	if (n == 0 && in->failed) {
		errno = EIO;
		return -1;
	}
	return (ssize_t)n;
}

static int in_cookie_close(void *cookie)
{
	struct flac_in *in = cookie;

	stream_forget(&in->s);
	flac.dec_finish(in->dec);
	flac.dec_delete(in->dec);
	if (in->fp != stdin)
		fclose(in->fp);
	free(in->pcm);
	free(in);
	return 0;
}

int wave_flac_magic(const uint8_t *hdr)
{
	return !memcmp(hdr, "fLaC", 4);
}

FILE *wave_flac_open_read(FILE *fp, const uint8_t *prefix, int prefix_len, struct wave_flac_info *info)
{
	static const cookie_io_functions_t io = { .read = in_cookie_read, .close = in_cookie_close };
	struct flac_in *in;
	FILE *cookie;

	if (flac_load() < 0)
		return NULL;
	in = calloc(1, sizeof(*in));
	if (!in || prefix_len > (int)sizeof(in->prefix)) {
		free(in);
		return NULL;
	}
	in->fp = fp;
	memcpy(in->prefix, prefix, prefix_len);
	in->prefix_len = prefix_len;
	in->dec = flac.dec_new();
	if (!in->dec || flac.dec_init_stream(in->dec, in_read_cb, NULL, NULL, NULL, NULL, in_write_cb, in_meta_cb, in_error_cb, in) != 0
	 || !flac.dec_metadata(in->dec) || !in->have_info) {
		LOGP(DWAVE, LOGL_ERROR, "FLAC: no stream info (not a FLAC file, or a damaged one)\n");
		if (in->dec)
			flac.dec_delete(in->dec);
		free(in);
		return NULL;
	}
	if (in->info.bits_per_sample < 4 || in->info.bits_per_sample > 32 || !in->info.channels || !in->info.sample_rate) {
		LOGP(DWAVE, LOGL_ERROR, "FLAC: %u bits, %u channel(s), %u Hz: not supported\n", in->info.bits_per_sample, in->info.channels, in->info.sample_rate);
		flac.dec_finish(in->dec);
		flac.dec_delete(in->dec);
		free(in);
		return NULL;
	}
	/* the PCM given: the smallest of 16, 24, 32 bit that holds it, the value left justified */
	in->bytes = (in->info.bits_per_sample <= 16) ? 2 : (in->info.bits_per_sample <= 24) ? 3 : 4;
	in->shift = in->bytes * 8 - in->info.bits_per_sample;
	cookie = fopencookie(in, "r", io);
	if (!cookie) {
		flac.dec_finish(in->dec);
		flac.dec_delete(in->dec);
		free(in);
		return NULL;
	}
	stream_note(&in->s, cookie, fp);
	info->samplerate = in->info.sample_rate;
	info->channels = in->info.channels;
	info->bits = in->info.bits_per_sample;
	info->bytes = in->bytes;
	info->frames = in->info.total_samples;	/* 0: not known */	return cookie;
}

/* --- writing --- */
struct flac_out {
	FILE		*fp;		/* the FLAC file (closed with the stream) */
	struct flac_stream s;
	int		seekable;	/* the header's length and MD5 written at the close */
	flac_encoder	*enc;	int		channels, bytes;
	uint8_t		part[4 * 64];	/* the bytes of an incomplete frame */
	int		part_len;
	int32_t		*buf;
	size_t		buf_frames;
	int		error;
};

static int out_put(struct flac_out *out, const uint8_t *p, size_t frames)
{
	size_t i, n = frames * out->channels;
	int k = 32 - out->bytes * 8;	/* to sign extend */

	if (frames > out->buf_frames) {
		int32_t *b = realloc(out->buf, n * sizeof(*b));

		if (!b)
			return -1;
		out->buf = b;
		out->buf_frames = frames;
	}
	for (i = 0; i < n; i++, p += out->bytes) {
		uint32_t v = p[0] | (p[1] << 8);

		if (out->bytes == 3)
			v |= (uint32_t)p[2] << 16;
		out->buf[i] = (int32_t)(v << k) >> k;
	}
	return flac.enc_process(out->enc, out->buf, (uint32_t)frames) ? 0 : -1;
}

static ssize_t out_cookie_write(void *cookie, const char *data, size_t size)
{
	struct flac_out *out = cookie;
	const uint8_t *p = (const uint8_t *)data;
	size_t left = size, frame = (size_t)out->bytes * out->channels, k;

	if (out->error) {
		errno = EIO;
		return -1;
	}
	/* an incomplete frame of the last write first */
	if (out->part_len) {
		k = frame - out->part_len;
		if (k > left)
			k = left;
		memcpy(out->part + out->part_len, p, k);
		out->part_len += k;
		p += k;
		left -= k;
		if ((size_t)out->part_len == frame) {
			out->part_len = 0;
			if (out_put(out, out->part, 1) < 0)
				goto fail;
		}
	}
	if (left >= frame) {
		k = left / frame;
		if (out_put(out, p, k) < 0)
			goto fail;
		p += k * frame;
		left -= k * frame;
	}
	memcpy(out->part + out->part_len, p, left);
	out->part_len += left;
	return (ssize_t)size;
fail:
	LOGP(DWAVE, LOGL_ERROR, "FLAC: encoding failed (write error?)\n");
	out->error = 1;
	errno = EIO;
	return -1;
}

static int out_cookie_close(void *cookie)
{
	struct flac_out *out = cookie;
	int ok = 1;

	/* the stream info (samples, MD5) written into the header (if the file can seek), the file closed */
	stream_forget(&out->s);
	if (!flac.enc_finish(out->enc))
		ok = 0;
	flac.enc_delete(out->enc);
	if (out->fp == stdout) {
		if (fflush(out->fp))
			ok = 0;
	} else if (fclose(out->fp))
		ok = 0;
	free(out->buf);
	free(out);
	if (!ok) {
		errno = EIO;
		return -1;
	}
	return 0;
}

/* the encoder's output: into the file (libFLAC never owns it) */
static int enc_write_cb(const flac_encoder *e, const uint8_t *buf, size_t bytes, uint32_t samples, uint32_t frame, void *client)
{
	struct flac_out *out = client;

	(void)e; (void)samples; (void)frame;
	return (fwrite(buf, 1, bytes, out->fp) == bytes) ? FLAC_ENC_OK : FLAC_ENC_ERROR;
}

static int enc_seek_cb(const flac_encoder *e, uint64_t offset, void *client)
{
	struct flac_out *out = client;

	(void)e;
	if (!out->seekable)
		return FLAC_ENC_UNSUPPORTED;
	return (fseeko(out->fp, (off_t)offset, SEEK_SET) < 0) ? FLAC_ENC_ERROR : FLAC_ENC_OK;
}

static int enc_tell_cb(const flac_encoder *e, uint64_t *offset, void *client)
{
	struct flac_out *out = client;
	off_t pos;

	(void)e;
	if (!out->seekable)
		return FLAC_ENC_UNSUPPORTED;
	pos = ftello(out->fp);
	if (pos < 0)
		return FLAC_ENC_ERROR;
	*offset = (uint64_t)pos;
	return FLAC_ENC_OK;
}

int wave_flac_check_write(int channels, int bits, int samplerate)
{
	if (flac_load() < 0)
		return -ENOSYS;
	if ((bits != 16 && bits != 24) || channels < 1 || channels > 8 || samplerate < 1 || samplerate > WAVE_FLAC_MAX_RATE) {
		LOGP(DWAVE, LOGL_ERROR, "FLAC: %d bit, %d channel(s), %d Hz: FLAC is written with 16 or 24 bit, 1 to 8 channels, up to %d Hz\n",
			bits, channels, samplerate, WAVE_FLAC_MAX_RATE);
		return -EINVAL;
	}
	return 0;
}

static void out_free(struct flac_out *out)
{
	if (out->enc)
		flac.enc_delete(out->enc);
	free(out->buf);
	free(out);
}

FILE *wave_flac_open_write(FILE *fp, int channels, int bits, int samplerate, uint64_t frames)
{
	static const cookie_io_functions_t io = { .write = out_cookie_write, .close = out_cookie_close };
	struct flac_out *out;
	struct stat st;
	FILE *cookie;

	if (wave_flac_check_write(channels, bits, samplerate) < 0)
		return NULL;
	out = calloc(1, sizeof(*out));
	if (!out)
		return NULL;
	out->fp = fp;
	out->seekable = (fstat(fileno(fp), &st) == 0 && S_ISREG(st.st_mode));
	out->channels = channels;
	out->bytes = bits / 8;
	out->enc = flac.enc_new();
	/* past 655350 Hz: not the streamable subset (its header codes the rate only in STREAMINFO) */
	if (!out->enc || !flac.enc_channels(out->enc, channels) || !flac.enc_bits(out->enc, bits) || !flac.enc_rate(out->enc, samplerate)
	 || !flac.enc_level(out->enc, 5) || (frames && out->seekable && !flac.enc_total(out->enc, frames))
	 || (samplerate > 655350 && !flac.enc_subset(out->enc, 0))	 || flac.enc_init_stream(out->enc, enc_write_cb, enc_seek_cb, enc_tell_cb, NULL, out) != 0)
		goto refused;
	cookie = fopencookie(out, "w", io);
	if (!cookie) {
		out_free(out);
		return NULL;
	}
	stream_note(&out->s, cookie, fp);
	return cookie;

refused:
	LOGP(DWAVE, LOGL_ERROR, "FLAC: the encoder refused %d channel(s), %d bit, %d Hz (libFLAC older than 1.4: up to 655350 Hz)\n",
		channels, bits, samplerate);
	out_free(out);
	return NULL;
}
