/* IQ file as the RX device
 *
 * The file (or list, read gapless) is the device: one centre frequency (from the file's metadata, its
 * name, or --sdr-file-centre; never a guess) and the file's rate. The channels are offsets from that
 * centre, anywhere in the band, through libsdr's chains and filter bank as with a live device. No LO
 * offset plan, no DC correction (the file has none to plan).
 *
 * Pacing: real time (as a device) or fast (as fast as the channels take it, the samples drive the
 * program's clock). At the end: zeros for the filters' delay (the end decoded), then the program
 * stops (exit 0), or the file plays again (--sdr-file-loop).
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include "../libsample/sample.h"
#include "../libsample/sample_raw.h"
#include "../liblogging/logging.h"
#include "../libwave/wave.h"
#include "sdr_config.h"
#include "sdr_file.h"

#define DRAIN_SECONDS	0.5	/* zeros after the end: the filters' and decoders' delay (and the rings) */
#define DRAIN_READS	8L	/* and this many reads' worth more */
#define INFO_SECONDS	0.5	/* a list's entries checked this often (centre) */
#define HZ_PER_MHZ	1e6
#define PER_MILLION	1e6
#define NS_PER_S	1000000000L
#define SAME_CENTRE_HZ	0.5	/* centres closer than this are the same */
#define NAME_MAX_LEN	4096	/* a file name of a list */
#define SHOWN_NAME_LEN	255	/* the first name of a list as logged */
#define TYPE_NAME_LEN	16	/* a raw sample type's name (cs16 ...) */
#define IQ_CHANNELS	2
#define REAL_CHANNELS	1
#define ROUND_HALF	0.5	/* added before truncating: to the nearest sample */
#define BAND_SIDES	2.0	/* the band reaches rate / 2 on each side of the centre */

/* the receiving side: the file or list being read */
static struct {
	int		open;
	wave_play_t	play;
	sample_raw_t	raw;
	int		has_raw;
	int		rate;
	double		centre;
	double		nominal;	/* the centre before --sdr-ppm, as the entries say it */
	double		start_time;
	uint64_t	limit;		/* --sdr-file-seconds in samples, 0: none */
	_Atomic uint64_t delivered;	/* of the file (not the drain); atomic: read by any thread */
	uint64_t	info_at;	/* next list check */
	_Atomic long	drain_left;	/* -1: not draining */
	_Atomic int	ended, failed;
	int		started;
	struct timespec	t0;
	uint64_t	paced;		/* real time: samples given (file and drain) */
	sample_t	*i, *q;
	int		max;
	void		(*clock)(int samples, int samplerate);
} rx = { .drain_left = -1 };

static uint64_t samples_of(double seconds, int rate)
{
	return (uint64_t)(seconds * rate + ROUND_HALF);
}

static int is_list(const char *name)
{
	return strchr(name, '\n') || wave_name_is_list(name);
}

static int file_channels(void)
{
	return sdr_config->rx_file_real ? REAL_CHANNELS : IQ_CHANNELS;
}

static int play_open(int *rate_p)
{
	wave_play_opts_t opts;
	int ch = IQ_CHANNELS, rc;

	memset(&opts, 0, sizeof(opts));
	opts.iq = !sdr_config->rx_file_real;
	opts.block = 1;		/* never a silence that is not in the file */
	opts.loop = sdr_config->file_loop && !is_list(sdr_config->rx_file);
	if (sdr_config->rx_file_real) {
		/* a real signal: one channel of the file, as I */
		ch = REAL_CHANNELS;
		opts.map_set = 1;
		opts.map[0] = sdr_config->rx_file_real - 1;
	}
	if (rx.has_raw) {
		opts.raw = &rx.raw;
		opts.raw_samplerate = *rate_p;
		opts.raw_channels = file_channels();
	}
	rc = wave_create_playback_opts(&rx.play, sdr_config->rx_file, rate_p, &ch, 1.0, &opts);
	if (rc < 0)
		return rc;
	if (ch != file_channels()) {
		wave_destroy_playback(&rx.play);
		return -EINVAL;
	}
	return 0;
}

/* the file's name for the log: the first of a list followed by " ..." */
static const char *one_name(void)
{
	static char name[SHOWN_NAME_LEN + 1];
	const char *end = strchr(sdr_config->rx_file, '\n');

	snprintf(name, sizeof(name), "%.*s%s", end ? (int)(end - sdr_config->rx_file) : SHOWN_NAME_LEN,
		 sdr_config->rx_file, end ? " ..." : "");
	return name;
}

/* the centre, rate and raw type a recorder's naming gives (SDR#, HDSDR, SDR++, GQRX), of the first file
 * of a list (of a glob, a .m3u ...) */
static void name_hints(double *centre, int *rate, char *type, size_t type_size)
{
	char first[NAME_MAX_LEN], file[NAME_MAX_LEN];
	const char *end = strchr(sdr_config->rx_file, '\n');

	snprintf(first, sizeof(first), "%.*s", end ? (int)(end - sdr_config->rx_file) : (int)sizeof(first) - 1,
		 sdr_config->rx_file);
	if (wave_name_is_list(first) && wave_list_first(first, file, sizeof(file)) == 0)
		snprintf(first, sizeof(first), "%s", file);
	wave_iq_name_info(first, centre, rate, type, type_size);
}

/* raw samples: the type given, else the name's (GQRX); their rate given, else the name's */
static int raw_type(const char *name_type, int name_rate, int *rate)
{
	const char *type = sdr_config->file_format ? sdr_config->file_format : name_type;
	int iq = 1;

	if (sample_raw_parse_name(type, &rx.raw, &iq) < 0 || iq != !sdr_config->rx_file_real) {
		if (sdr_config->rx_file_real)
			LOGP(DSDR, LOGL_ERROR, "File: '%s' is not a real sample type (u8, s8, s16, s16be, s24, s32, f32, f64 ...).\n", type);
		else
			LOGP(DSDR, LOGL_ERROR, "IQ file: '%s' is not an IQ sample type (cu8, cs8, cs16, cs16be, cs24, cs32, cf32, cf64 ...).\n", type);
		return -EINVAL;
	}
	rx.has_raw = 1;
	*rate = sdr_config->sdr_samplerate_given ? sdr_config->samplerate : name_rate;
	if (!*rate) {
		LOGP(DSDR, LOGL_ERROR, "IQ file: raw samples (%s) need their rate: --sdr-samplerate.\n", type);
		return -EINVAL;
	}
	return 0;
}

static const char *container_name(const wave_info_t *info)
{
	if (info->container[0])
		return info->container;
	return rx.has_raw ? "raw" : "?";
}

/* the centre: --sdr-file-centre, else the metadata, else the name; never a guess */
static int choose_centre(const wave_info_t *info, double name_centre)
{
	if (sdr_config->file_centre_given) {
		rx.centre = sdr_config->file_centre;
		if (info->centre_freq != 0.0 && fabs(info->centre_freq - rx.centre) >= SAME_CENTRE_HZ)
			LOGP(DSDR, LOGL_NOTICE, "IQ file: centre %.6f MHz as given (--sdr-file-centre); the file says %.6f MHz.\n", rx.centre / HZ_PER_MHZ, info->centre_freq / HZ_PER_MHZ);
		else if (info->centre_freq == 0.0 && name_centre != 0.0 && fabs(name_centre - rx.centre) >= SAME_CENTRE_HZ)
			LOGP(DSDR, LOGL_NOTICE, "IQ file: centre %.6f MHz as given (--sdr-file-centre); its name says %.6f MHz.\n", rx.centre / HZ_PER_MHZ, name_centre / HZ_PER_MHZ);
	} else if (info->centre_freq != 0.0)
		rx.centre = info->centre_freq;
	else if (name_centre != 0.0)
		rx.centre = name_centre;
	else {
		LOGP(DSDR, LOGL_ERROR, "IQ file '%s': no centre frequency (no auxi, .sdriq or SigMF metadata, the name not one of SDR#, HDSDR, SDR++, GQRX): give --sdr-file-centre <Hz>.\n", one_name());
		return -EINVAL;
	}
	rx.nominal = rx.centre;
	return 0;
}

/* --sdr-ppm (--sdr-rx-ppm): the recorder's crystal error, as a live device takes it: a live
 * device is asked for N * (1 + ppm) to receive N (uhd.c, soapy.c, rtl.c), so it receives its
 * request / (1 + ppm); a recorder asked for the nominal centre without the correction received
 * nominal / (1 + ppm) (its rate the same, a few Hz per MHz of offset). With the value
 * recalibrate gives for the recorder the file's carriers come out where they are (a GSM
 * capture 4.389 ppm off: --sdr-ppm 4.4 left -0.01 ppm; multiplied it left +8.79, twice) */
static void recorder_error(void)
{
	double ppm = (sdr_config->rx_ppm != 0.0) ? sdr_config->rx_ppm : sdr_config->ppm;
	double centre;

	if (ppm == 0.0)
		return;
	centre = rx.centre / (1.0 + ppm / PER_MILLION);
	LOGP(DSDR, LOGL_NOTICE, "IQ file: the recorder's error %+.3f ppm: centre %.6f MHz -> %.6f MHz (%+.1f Hz).\n",
	     ppm, rx.centre / HZ_PER_MHZ, centre / HZ_PER_MHZ, centre - rx.centre);
	rx.centre = centre;
}

int sdr_file_rx_open(void)
{
	wave_info_t info;
	double name_centre = 0.0;
	int name_rate = 0, rate = 0, rc;
	char name_type[TYPE_NAME_LEN] = "";

	if (rx.open)
		return 0;
	name_hints(&name_centre, &name_rate, name_type, sizeof(name_type));
	if ((sdr_config->file_format || name_type[0]) && raw_type(name_type, name_rate, &rate) < 0)
		return -EINVAL;
	rc = play_open(&rate);
	if (rc < 0) {
		if (sdr_config->rx_file_real)
			LOGP(DSDR, LOGL_ERROR, "File '%s': its channel %d cannot be read (see above).\n", one_name(), sdr_config->rx_file_real);
		else
			LOGP(DSDR, LOGL_ERROR, "IQ file '%s': cannot be read as IQ (see above; IQ: 2 channels).\n", one_name());
		return rc;
	}
	rx.open = 1;
	rx.rate = rate;
	memset(&info, 0, sizeof(info));
	wave_get_info(&rx.play, &info);
	rx.start_time = info.start_time;
	/* a real signal: no centre, no recorder's error */
	if (sdr_config->rx_file_real) {
		if (sdr_config->file_seconds > 0.0)
			rx.limit = samples_of(sdr_config->file_seconds, rx.rate);
		rx.info_at = UINT64_MAX;
		LOGP(DSDR, LOGL_NOTICE, "File as the input: '%s', %s, %d S/s, channel %d of it, %s%s%s.\n", one_name(),
		     container_name(&info), rx.rate, sdr_config->rx_file_real,
		     sdr_config->file_fast ? "as fast as it is taken" : "in real time",
		     sdr_config->file_loop ? ", looped" : "", rx.limit ? ", limited" : "");
		return 0;
	}
	if (choose_centre(&info, name_centre) < 0) {
		sdr_file_rx_close();
		return -EINVAL;
	}
	recorder_error();
	if (sdr_config->file_seconds > 0.0)
		rx.limit = samples_of(sdr_config->file_seconds, rx.rate);
	rx.info_at = (uint64_t)(INFO_SECONDS * rx.rate);
	LOGP(DSDR, LOGL_NOTICE, "IQ file as the device: '%s', %s, %d S/s, centre %.6f MHz (%s), band %.6f .. %.6f MHz, %s%s%s.\n",
	     one_name(), container_name(&info), rx.rate, rx.centre / HZ_PER_MHZ,
	     sdr_config->file_centre_given ? "given" : (info.centre_freq != 0.0) ? "from the file" : "from its name",
	     (rx.centre - rx.rate / BAND_SIDES) / HZ_PER_MHZ, (rx.centre + rx.rate / BAND_SIDES) / HZ_PER_MHZ,
	     sdr_config->file_fast ? "as fast as the channels take it" : "in real time",
	     sdr_config->file_loop ? ", looped" : "", rx.limit ? ", limited" : "");
	return 0;
}

int sdr_file_rx_active(void)
{
	return rx.open;
}

double sdr_file_rx_centre(void)
{
	return rx.centre;
}

int sdr_file_rx_rate(void)
{
	return rx.rate;
}

double sdr_file_rx_start_time(void)
{
	return rx.start_time;
}

int sdr_file_fast(void)
{
	return sdr_config && (sdr_config->rx_file || sdr_config->tx_file) && sdr_config->file_fast;
}

/*
 * TX: the summed band (every channel shifted to its offset, scaled so the sum does not clip) into a
 * file with its centre and start time, as a device would send it.
 */
static struct {
	int		open;
	wave_rec_t	rec;
	sample_raw_t	raw;
	int		rate;
	_Atomic uint64_t written;
	uint64_t	limit;
	struct timespec	t0;
	int		started;
	sample_t	*i, *q;
	int		max;
} tx;

/* raw samples by the extension (.cs16, .cf32, .cu8 ...: sample_raw's names) */
static int raw_of_name(const char *name, sample_raw_t *raw)
{
	const char *ext = strrchr(name, '.');
	int iq = 1;

	if (!ext || strchr(ext, '/'))
		return -1;
	if (sample_raw_parse_name(ext + 1, raw, &iq) < 0 || !iq)
		return -1;
	return 0;
}

/* the recording's format: raw by the file's extension (--sdr-file-format: another type), else the
 * container of its name (--sdr-file-format: the encoding, cf32: float 32 ...; 'c' for IQ) */
static int tx_format(const char *name, wave_rec_opts_t *opts)
{
	const char *format = sdr_config->file_format;
	int iq = 1;

	if (raw_of_name(name, &tx.raw) == 0) {
		if (format && (sample_raw_parse_name(format, &tx.raw, &iq) < 0 || !iq)) {
			LOGP(DSDR, LOGL_ERROR, "TX IQ file: '%s' is not an IQ sample type (cs16, cf32 ...).\n", format);
			return -EINVAL;
		}
		opts->container = WAVE_CONT_RAW;
		opts->raw = &tx.raw;
		return 0;
	}
	opts->container = wave_container_of_name(name);
	if (format) {
		opts->encoding = wave_parse_encoding((format[0] == 'c') ? format + 1 : format);
		if (opts->encoding == WAVE_ENC_NONE) {
			LOGP(DSDR, LOGL_ERROR, "TX IQ file: '%s' is no encoding of the container (cs16, cs24, cs32, cf32, cf64, cu8 ...).\n", format);
			return -EINVAL;
		}
	}
	return 0;
}

int sdr_file_tx_open(int rate, double centre)
{
	const char *name = sdr_config->tx_file;
	wave_rec_opts_t opts;
	int rc;

	if (tx.open)
		return 0;
	memset(&opts, 0, sizeof(opts));
	opts.iq = 1;
	opts.centre_freq = centre;
	if (tx_format(name, &opts) < 0)
		return -EINVAL;
	rc = wave_create_record_opts(&tx.rec, name, rate, IQ_CHANNELS, 1.0, &opts);
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "TX IQ file '%s' cannot be written (see above).\n", name);
		return rc;
	}
	tx.open = 1;
	tx.rate = rate;
	if (sdr_config->file_seconds > 0.0 && !sdr_config->rx_file)
		tx.limit = samples_of(sdr_config->file_seconds, rate);
	LOGP(DSDR, LOGL_NOTICE, "IQ file as the TX device: '%s', %d S/s, centre %.6f MHz, %s%s.\n", name, rate, centre / HZ_PER_MHZ,
	     sdr_config->file_fast ? "as fast as the program makes it" : "in real time", tx.limit ? ", limited" : "");
	return 0;
}

void sdr_file_tx_start(void)
{
	clock_gettime(CLOCK_MONOTONIC, &tx.t0);
	tx.started = 1;
}

/* the I and Q buffers of a side made at least num long; 0 when they cannot be */
static int buffers(sample_t **in_phase, sample_t **quadrature, int *max, int num)
{
	if (num <= *max)
		return 1;
	free(*in_phase);
	free(*quadrature);
	*in_phase = calloc(num, sizeof(**in_phase));
	*quadrature = calloc(num, sizeof(**quadrature));
	if (!*in_phase || !*quadrature) {
		*max = 0;
		return 0;
	}
	*max = num;
	return 1;
}

/* real time: waits until the samples written so far are due */
static void tx_pace(void)
{
	struct timespec due;
	double at;

	if (!tx.started)
		sdr_file_tx_start();
	at = (double)tx.written / tx.rate;
	due.tv_sec = tx.t0.tv_sec + (time_t)at;
	due.tv_nsec = tx.t0.tv_nsec + (long)((at - (double)(time_t)at) * NS_PER_S);
	if (due.tv_nsec >= NS_PER_S) {
		due.tv_sec++;
		due.tv_nsec -= NS_PER_S;
	}
	clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &due, NULL);
}

void sdr_file_tx_send(const float *buff, int num)
{
	sample_t *spl[IQ_CHANNELS];
	int at;

	if (!tx.open || num <= 0)
		return;
	if (tx.limit && tx.written >= tx.limit)
		return;
	if (!buffers(&tx.i, &tx.q, &tx.max, num))
		return;
	if (!sdr_config->file_fast)
		tx_pace();
	if (tx.limit && tx.written + num > tx.limit)
		num = (int)(tx.limit - tx.written);
	for (at = 0; at < num; at++) {
		tx.i[at] = buff[(ptrdiff_t)2 * at];
		tx.q[at] = buff[(ptrdiff_t)2 * at + 1];
	}
	spl[0] = tx.i;
	spl[1] = tx.q;
	wave_write(&tx.rec, spl, num);
	tx.written += num;
	if (tx.limit && tx.written >= tx.limit)
		LOGP(DSDR, LOGL_NOTICE, "TX IQ file: %.3f s written, the time given.\n", (double)tx.written / tx.rate);
}

int sdr_file_tx_ended(void)
{
	return tx.open && tx.limit && tx.written >= tx.limit;
}

void sdr_file_tx_close(void)
{
	if (tx.open) {
		wave_destroy_record(&tx.rec);
		LOGP(DSDR, LOGL_NOTICE, "TX IQ file: %.3f s (%llu samples) written.\n", (double)tx.written / tx.rate, (unsigned long long)tx.written);
	}
	tx.open = 0;
	free(tx.i);
	free(tx.q);
	tx.i = tx.q = NULL;
	tx.max = 0;
}

int sdr_file_get_status(int is_tx, sdr_file_status_t *s)
{
	memset(s, 0, sizeof(*s));
	if (!(is_tx ? tx.open : rx.open))
		return -ENODEV;
	if (is_tx) {
		s->name = sdr_config->tx_file;
		s->state = sdr_file_tx_ended() ? SDR_FILE_ENDED : SDR_FILE_RUNNING;
		s->position = (double)tx.written / tx.rate;
		return 0;
	}
	s->name = one_name();
	s->state = rx.ended ? (rx.failed ? SDR_FILE_FAILED : SDR_FILE_ENDED) : (rx.drain_left >= 0) ? SDR_FILE_DRAIN : SDR_FILE_RUNNING;
	s->position = (double)rx.delivered / rx.rate;
	/* the entries of a list have their own times */
	if (rx.start_time != 0.0 && !sdr_config->file_loop && !is_list(sdr_config->rx_file))
		s->time = rx.start_time + s->position;
	return 0;
}

void sdr_file_set_clock(void (*advance)(int samples, int samplerate))
{
	rx.clock = advance;
}

void sdr_file_clock_advance(int samples, int samplerate)
{
	if (rx.clock && sdr_config->file_fast)
		rx.clock(samples, samplerate);
}

void sdr_file_rx_start(void)
{
	clock_gettime(CLOCK_MONOTONIC, &rx.t0);
	rx.started = 1;
}

/* the end of the file: again (loop of a list), or the drain; a failed stream is not looped */
static void at_end(void)
{
	if (sdr_config->file_loop && is_list(sdr_config->rx_file) && !rx.limit && !rx.failed) {
		int rate = rx.rate;

		wave_destroy_playback(&rx.play);
		if (play_open(&rate) == 0 && rate == rx.rate) {
			LOGP(DSDR, LOGL_NOTICE, "IQ file: the list again.\n");
			return;
		}
		LOGP(DSDR, LOGL_ERROR, "IQ file: the list cannot be read again.\n");
		rx.failed = 1;
	}
	rx.drain_left = (long)(DRAIN_SECONDS * rx.rate) + DRAIN_READS * rx.max;
	LOGP(DSDR, LOGL_NOTICE, "IQ file: the end after %.3f s (%llu samples)%s.\n", (double)rx.delivered / rx.rate,
	     (unsigned long long)rx.delivered, rx.limit && rx.delivered >= rx.limit ? ", the time given" : "");
}

/* a list: every entry with the stream's centre */
static void check_entry(void)
{
	wave_info_t info;

	rx.info_at = rx.delivered + (uint64_t)(INFO_SECONDS * rx.rate);
	if (sdr_config->file_centre_given || wave_get_info(&rx.play, &info) < 0 || info.centre_freq == 0.0)
		return;
	/* nominal with nominal: --sdr-ppm scales the stream's centre, not what the entries say */
	if (fabs(info.centre_freq - rx.nominal) >= SAME_CENTRE_HZ) {
		LOGP(DSDR, LOGL_ERROR, "IQ file: an entry of the list has the centre %.6f MHz, the stream's is %.6f MHz: the stream ends here.\n",
		     info.centre_freq / HZ_PER_MHZ, rx.nominal / HZ_PER_MHZ);
		rx.failed = 1;
	}
}

/* real time: how many of n samples are due now (0: none yet) */
static int rx_due(int n)
{
	struct timespec now;
	double elapsed;
	int64_t due;

	if (!rx.started)
		sdr_file_rx_start();
	clock_gettime(CLOCK_MONOTONIC, &now);
	elapsed = (double)(now.tv_sec - rx.t0.tv_sec) + (double)(now.tv_nsec - rx.t0.tv_nsec) / NS_PER_S;
	due = (int64_t)(elapsed * rx.rate) - (int64_t)rx.paced;
	if (due <= 0)
		return 0;
	return (due < n) ? (int)due : n;
}

/* up to n samples of the file into buff; the end noticed */
static int rx_read(float *buff, int n)
{
	sample_t *spl[IQ_CHANNELS] = { rx.i, rx.q };
	int got = 0, at;

	if (rx.failed)
		n = 0;
	else {
		if (rx.limit && rx.delivered + n > rx.limit)
			n = (int)(rx.limit - rx.delivered);
		got = (n > 0) ? wave_read(&rx.play, spl, n) : 0;
	}
	for (at = 0; at < got; at++) {
		buff[(ptrdiff_t)2 * at] = (float)rx.i[at];
		buff[(ptrdiff_t)2 * at + 1] = sdr_config->rx_file_real ? 0.0f : (float)rx.q[at];
	}
	rx.delivered += got;
	if (got && rx.delivered >= rx.info_at)
		check_entry();
	if (got < n || rx.failed || (rx.limit && rx.delivered >= rx.limit))
		at_end();
	return got;
}

int sdr_file_rx_receive(float *buff, int max)
{
	int n = max, budget, got = 0;

	if (!rx.open || rx.ended || max <= 0)
		return 0;
	if (!buffers(&rx.i, &rx.q, &rx.max, max)) {
		rx.failed = rx.ended = 1;
		return 0;
	}
	if (!sdr_config->file_fast) {
		n = rx_due(n);
		if (n == 0)
			return 0;
	}
	budget = n;
	if (rx.drain_left < 0) {
		got = rx_read(buff, n);
		if (rx.drain_left < 0) {
			/* looped again: the rest next time */
			rx.paced += got;
			return got;
		}
		n = budget - got;	/* the drain from here */
	}
	/* the drain: zeros */
	if (n > rx.drain_left)
		n = (int)rx.drain_left;
	memset(buff + (ptrdiff_t)2 * got, 0, sizeof(float) * 2 * n);
	rx.drain_left -= n;
	if (rx.drain_left == 0) {
		rx.ended = 1;
		LOGP(DSDR, LOGL_NOTICE, "IQ file: done%s.\n", rx.failed ? " (failed)" : "");
	}
	rx.paced += got + n;
	return got + n;
}

int sdr_file_rx_ended(void)
{
	return rx.ended;
}

/* set by the read thread before the first zero of the drain goes into the ring */
int64_t sdr_file_rx_length(void)
{
	if (!rx.open || (rx.drain_left < 0 && !rx.ended))
		return -1;
	return (int64_t)rx.delivered;
}

int sdr_file_rx_failed(void)
{
	return rx.ended && rx.failed;
}

void sdr_file_rx_close(void)
{
	if (rx.open)
		wave_destroy_playback(&rx.play);
	rx.open = 0;
	free(rx.i);
	free(rx.q);
	rx.i = rx.q = NULL;
	rx.max = 0;
}
