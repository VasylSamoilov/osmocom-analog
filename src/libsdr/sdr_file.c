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
#define INFO_SECONDS	0.5	/* a list's entries checked this often (centre) */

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
	uint64_t	delivered;	/* of the file (not the drain) */
	uint64_t	info_at;	/* next list check */
	long		drain_left;	/* -1: not draining */
	int		ended, failed;
	int		started;
	struct timespec	t0;
	uint64_t	paced;		/* real time: samples given (file and drain) */
	sample_t	*i, *q;
	int		max;
	void		(*clock)(int samples, int samplerate);
} f = { .drain_left = -1 };

static int is_list(const char *name)
{
	return strchr(name, '\n') || wave_name_is_list(name);
}

static int play_open(int *rate_p)
{
	wave_play_opts_t opts;
	int ch = 2, rc;

	memset(&opts, 0, sizeof(opts));
	opts.iq = !sdr_config->rx_file_real;
	opts.block = 1;		/* never a silence that is not in the file */
	opts.loop = sdr_config->file_loop && !is_list(sdr_config->rx_file);
	if (sdr_config->rx_file_real) {
		/* a real signal: one channel of the file, as I */
		ch = 1;
		opts.map_set = 1;
		opts.map[0] = sdr_config->rx_file_real - 1;
	}
	if (f.has_raw) {
		opts.raw = &f.raw;
		opts.raw_samplerate = *rate_p;
		opts.raw_channels = sdr_config->rx_file_real ? 1 : 2;
	}
	rc = wave_create_playback_opts(&f.play, sdr_config->rx_file, rate_p, &ch, 1.0, &opts);
	if (rc < 0)
		return rc;
	if (ch != (sdr_config->rx_file_real ? 1 : 2)) {
		wave_destroy_playback(&f.play);
		return -EINVAL;
	}
	return 0;
}

static const char *one_name(void)
{
	static char n[256];
	const char *e = strchr(sdr_config->rx_file, '\n');

	snprintf(n, sizeof(n), "%.*s%s", e ? (int)(e - sdr_config->rx_file) : 255, sdr_config->rx_file, e ? " ..." : "");
	return n;
}

int sdr_file_rx_open(void)
{
	wave_info_t info;
	double name_centre = 0.0;
	int name_rate = 0, rate = 0, rc;
	char name_type[16] = "";

	if (f.open)
		return 0;
	/* the name: SDR#, HDSDR, SDR++, GQRX recordings (the first file of a list: of a glob, a .m3u ...) */
	{
		char first[4096], file[4096];
		const char *e = strchr(sdr_config->rx_file, '\n');

		snprintf(first, sizeof(first), "%.*s", e ? (int)(e - sdr_config->rx_file) : (int)sizeof(first) - 1, sdr_config->rx_file);
		if (wave_name_is_list(first) && wave_list_first(first, file, sizeof(file)) == 0)
			snprintf(first, sizeof(first), "%s", file);
		wave_iq_name_info(first, &name_centre, &name_rate, name_type, sizeof(name_type));
	}
	/* raw: the type given, else the name's (GQRX) */
	if (sdr_config->file_format || name_type[0]) {
		const char *t = sdr_config->file_format ? sdr_config->file_format : name_type;
		int iq = 1;

		if (sample_raw_parse_name(t, &f.raw, &iq) < 0 || iq != !sdr_config->rx_file_real) {
			if (sdr_config->rx_file_real)
				LOGP(DSDR, LOGL_ERROR, "File: '%s' is not a real sample type (u8, s8, s16, s16be, s24, s32, f32, f64 ...).\n", t);
			else
				LOGP(DSDR, LOGL_ERROR, "IQ file: '%s' is not an IQ sample type (cu8, cs8, cs16, cs16be, cs24, cs32, cf32, cf64 ...).\n", t);
			return -EINVAL;
		}
		f.has_raw = 1;
		rate = sdr_config->sdr_samplerate_given ? sdr_config->samplerate : name_rate;
		if (!rate) {
			LOGP(DSDR, LOGL_ERROR, "IQ file: raw samples (%s) need their rate: --sdr-samplerate.\n", t);
			return -EINVAL;
		}
	}
	rc = play_open(&rate);
	if (rc < 0) {
		if (sdr_config->rx_file_real)
			LOGP(DSDR, LOGL_ERROR, "File '%s': its channel %d cannot be read (see above).\n", one_name(), sdr_config->rx_file_real);
		else
			LOGP(DSDR, LOGL_ERROR, "IQ file '%s': cannot be read as IQ (see above; IQ: 2 channels).\n", one_name());
		return rc;
	}
	f.open = 1;
	f.rate = rate;
	memset(&info, 0, sizeof(info));
	wave_get_info(&f.play, &info);
	f.start_time = info.start_time;
	/* a real signal: no centre, no recorder's error */
	if (sdr_config->rx_file_real) {
		if (sdr_config->file_seconds > 0.0)
			f.limit = (uint64_t)(sdr_config->file_seconds * f.rate + 0.5);
		f.info_at = UINT64_MAX;
		LOGP(DSDR, LOGL_NOTICE, "File as the input: '%s', %s, %d S/s, channel %d of it, %s%s%s.\n", one_name(),
		     info.container[0] ? info.container : (f.has_raw ? "raw" : "?"), f.rate, sdr_config->rx_file_real,
		     sdr_config->file_fast ? "as fast as it is taken" : "in real time",
		     sdr_config->file_loop ? ", looped" : "", f.limit ? ", limited" : "");
		return 0;
	}
	/* the centre: --sdr-file-centre, else the metadata, else the name; never a guess */
	if (sdr_config->file_centre_given) {
		f.centre = sdr_config->file_centre;
		if (info.centre_freq != 0.0 && fabs(info.centre_freq - f.centre) >= 0.5)
			LOGP(DSDR, LOGL_NOTICE, "IQ file: centre %.6f MHz as given (--sdr-file-centre); the file says %.6f MHz.\n", f.centre / 1e6, info.centre_freq / 1e6);
		else if (info.centre_freq == 0.0 && name_centre != 0.0 && fabs(name_centre - f.centre) >= 0.5)
			LOGP(DSDR, LOGL_NOTICE, "IQ file: centre %.6f MHz as given (--sdr-file-centre); its name says %.6f MHz.\n", f.centre / 1e6, name_centre / 1e6);
	} else if (info.centre_freq != 0.0)
		f.centre = info.centre_freq;
	else if (name_centre != 0.0)
		f.centre = name_centre;
	else {
		LOGP(DSDR, LOGL_ERROR, "IQ file '%s': no centre frequency (no auxi, .sdriq or SigMF metadata, the name not one of SDR#, HDSDR, SDR++, GQRX): give --sdr-file-centre <Hz>.\n", one_name());
		sdr_file_rx_close();
		return -EINVAL;
	}
	f.nominal = f.centre;
	/* --sdr-ppm (--sdr-rx-ppm): the recorder's crystal error, as a live device takes it: a live
	 * device is asked for N * (1 + ppm) to receive N (uhd.c, soapy.c, rtl.c), so it receives its
	 * request / (1 + ppm); a recorder asked for the nominal centre without the correction received
	 * nominal / (1 + ppm) (its rate the same, a few Hz per MHz of offset). With the value
	 * recalibrate gives for the recorder the file's carriers come out where they are (a GSM
	 * capture 4.389 ppm off: --sdr-ppm 4.4 left -0.01 ppm; multiplied it left +8.79, twice) */
	{
		double ppm = (sdr_config->rx_ppm != 0.0) ? sdr_config->rx_ppm : sdr_config->ppm;

		if (ppm != 0.0) {
			double c = f.centre / (1.0 + ppm / 1e6);

			LOGP(DSDR, LOGL_NOTICE, "IQ file: the recorder's error %+.3f ppm: centre %.6f MHz -> %.6f MHz (%+.1f Hz).\n",
			     ppm, f.centre / 1e6, c / 1e6, c - f.centre);
			f.centre = c;
		}
	}
	if (sdr_config->file_seconds > 0.0)
		f.limit = (uint64_t)(sdr_config->file_seconds * f.rate + 0.5);
	f.info_at = (uint64_t)(INFO_SECONDS * f.rate);
	LOGP(DSDR, LOGL_NOTICE, "IQ file as the device: '%s', %s, %d S/s, centre %.6f MHz (%s), band %.6f .. %.6f MHz, %s%s%s.\n",
	     one_name(), info.container[0] ? info.container : (f.has_raw ? "raw" : "?"), f.rate, f.centre / 1e6,
	     sdr_config->file_centre_given ? "given" : (info.centre_freq != 0.0) ? "from the file" : "from its name",
	     (f.centre - f.rate / 2.0) / 1e6, (f.centre + f.rate / 2.0) / 1e6,
	     sdr_config->file_fast ? "as fast as the channels take it" : "in real time",
	     sdr_config->file_loop ? ", looped" : "", f.limit ? ", limited" : "");
	return 0;
}

int sdr_file_rx_active(void)
{
	return f.open;
}

double sdr_file_rx_centre(void)
{
	return f.centre;
}

int sdr_file_rx_rate(void)
{
	return f.rate;
}

double sdr_file_rx_start_time(void)
{
	return f.start_time;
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
	uint64_t	written, limit;
	struct timespec	t0;
	int		started;
	sample_t	*i, *q;
	int		max;
} t;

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

int sdr_file_tx_open(int rate, double centre)
{
	const char *name = sdr_config->tx_file;
	wave_rec_opts_t o;
	int rc;

	if (t.open)
		return 0;
	memset(&o, 0, sizeof(o));
	o.iq = 1;
	o.centre_freq = centre;
	if (raw_of_name(name, &t.raw) == 0) {
		/* raw: the type of its extension (--sdr-file-format: another one) */
		if (sdr_config->file_format) {
			int iq = 1;

			if (sample_raw_parse_name(sdr_config->file_format, &t.raw, &iq) < 0 || !iq) {
				LOGP(DSDR, LOGL_ERROR, "TX IQ file: '%s' is not an IQ sample type (cs16, cf32 ...).\n", sdr_config->file_format);
				return -EINVAL;
			}
		}
		o.container = WAVE_CONT_RAW;
		o.raw = &t.raw;
	} else {
		o.container = wave_container_of_name(name);
		/* --sdr-file-format: the encoding (cf32: float 32 ...; 'c' for IQ) */
		if (sdr_config->file_format) {
			const char *f = sdr_config->file_format;

			o.encoding = wave_parse_encoding((f[0] == 'c') ? f + 1 : f);
			if (o.encoding == WAVE_ENC_NONE) {
				LOGP(DSDR, LOGL_ERROR, "TX IQ file: '%s' is no encoding of the container (cs16, cs24, cs32, cf32, cf64, cu8 ...).\n", f);
				return -EINVAL;
			}
		}
	}
	rc = wave_create_record_opts(&t.rec, name, rate, 2, 1.0, &o);
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "TX IQ file '%s' cannot be written (see above).\n", name);
		return rc;
	}
	t.open = 1;
	t.rate = rate;
	if (sdr_config->file_seconds > 0.0 && !sdr_config->rx_file)
		t.limit = (uint64_t)(sdr_config->file_seconds * rate + 0.5);
	LOGP(DSDR, LOGL_NOTICE, "IQ file as the TX device: '%s', %d S/s, centre %.6f MHz, %s%s.\n", name, rate, centre / 1e6,
	     sdr_config->file_fast ? "as fast as the program makes it" : "in real time", t.limit ? ", limited" : "");
	return 0;
}

void sdr_file_tx_start(void)
{
	clock_gettime(CLOCK_MONOTONIC, &t.t0);
	t.started = 1;
}

void sdr_file_tx_send(const float *buff, int num)
{
	int s;

	if (!t.open || num <= 0)
		return;
	if (t.limit && t.written >= t.limit)
		return;
	if (num > t.max) {
		free(t.i);
		free(t.q);
		t.i = calloc(num, sizeof(*t.i));
		t.q = calloc(num, sizeof(*t.q));
		if (!t.i || !t.q) {
			t.max = 0;
			return;
		}
		t.max = num;
	}
	/* real time: these samples' time first (the device's pace) */
	if (!sdr_config->file_fast) {
		struct timespec ts;
		double at;

		if (!t.started)
			sdr_file_tx_start();
		at = (double)t.written / t.rate;
		ts.tv_sec = t.t0.tv_sec + (time_t)at;
		ts.tv_nsec = t.t0.tv_nsec + (long)((at - (double)(time_t)at) * 1e9);
		if (ts.tv_nsec >= 1000000000L) {
			ts.tv_sec++;
			ts.tv_nsec -= 1000000000L;
		}
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL);
	}
	if (t.limit && t.written + num > t.limit)
		num = (int)(t.limit - t.written);
	for (s = 0; s < num; s++) {
		t.i[s] = buff[2 * s];
		t.q[s] = buff[2 * s + 1];
	}
	{
		sample_t *spl[2] = { t.i, t.q };

		wave_write(&t.rec, spl, num);
	}
	t.written += num;
	if (t.limit && t.written >= t.limit)
		LOGP(DSDR, LOGL_NOTICE, "TX IQ file: %.3f s written, the time given.\n", (double)t.written / t.rate);
}

int sdr_file_tx_ended(void)
{
	return t.open && t.limit && t.written >= t.limit;
}

void sdr_file_tx_close(void)
{
	if (t.open) {
		wave_destroy_record(&t.rec);
		LOGP(DSDR, LOGL_NOTICE, "TX IQ file: %.3f s (%llu samples) written.\n", (double)t.written / t.rate, (unsigned long long)t.written);
	}
	t.open = 0;
	free(t.i);
	free(t.q);
	t.i = t.q = NULL;
	t.max = 0;
}

void sdr_file_set_clock(void (*advance)(int samples, int samplerate))
{
	f.clock = advance;
}

void sdr_file_clock_advance(int samples, int samplerate)
{
	if (f.clock && sdr_config->file_fast)
		f.clock(samples, samplerate);
}

void sdr_file_rx_start(void)
{
	clock_gettime(CLOCK_MONOTONIC, &f.t0);
	f.started = 1;
}

/* the end of the file: again (loop of a list), or the drain */
static void at_end(void)
{
	if (sdr_config->file_loop && is_list(sdr_config->rx_file) && !f.limit) {
		int rate = f.rate;

		wave_destroy_playback(&f.play);
		if (play_open(&rate) == 0 && rate == f.rate) {
			LOGP(DSDR, LOGL_NOTICE, "IQ file: the list again.\n");
			return;
		}
		LOGP(DSDR, LOGL_ERROR, "IQ file: the list cannot be read again.\n");
		f.failed = 1;
	}
	f.drain_left = (long)(DRAIN_SECONDS * f.rate) + 8L * f.max;
	LOGP(DSDR, LOGL_NOTICE, "IQ file: the end after %.3f s (%llu samples)%s.\n", (double)f.delivered / f.rate,
	     (unsigned long long)f.delivered, f.limit && f.delivered >= f.limit ? ", the time given" : "");
}

/* a list: every entry with the stream's centre */
static void check_entry(void)
{
	wave_info_t info;

	f.info_at = f.delivered + (uint64_t)(INFO_SECONDS * f.rate);
	if (sdr_config->file_centre_given || wave_get_info(&f.play, &info) < 0 || info.centre_freq == 0.0)
		return;
	/* nominal with nominal: --sdr-ppm scales the stream's centre, not what the entries say */
	if (fabs(info.centre_freq - f.nominal) >= 0.5) {
		LOGP(DSDR, LOGL_ERROR, "IQ file: an entry of the list has the centre %.6f MHz, the stream's is %.6f MHz: the stream ends here.\n",
		     info.centre_freq / 1e6, f.nominal / 1e6);
		f.failed = 1;
	}
}

int sdr_file_rx_receive(float *buff, int max)
{
	int n = max, budget, got = 0, s;

	if (!f.open || f.ended || max <= 0)
		return 0;
	if (max > f.max) {
		free(f.i);
		free(f.q);
		f.i = calloc(max, sizeof(*f.i));
		f.q = calloc(max, sizeof(*f.q));
		if (!f.i || !f.q) {
			f.failed = f.ended = 1;
			return 0;
		}
		f.max = max;
	}
	if (!sdr_config->file_fast) {
		struct timespec now;
		double t;
		int64_t due;

		if (!f.started)
			sdr_file_rx_start();
		clock_gettime(CLOCK_MONOTONIC, &now);
		t = (double)(now.tv_sec - f.t0.tv_sec) + (now.tv_nsec - f.t0.tv_nsec) / 1e9;
		due = (int64_t)(t * f.rate) - (int64_t)f.paced;
		if (due <= 0)
			return 0;
		if (due < n)
			n = (int)due;
	}
	budget = n;
	if (f.drain_left < 0) {
		sample_t *spl[2] = { f.i, f.q };

		if (f.failed)
			n = 0;
		else {
			if (f.limit && f.delivered + n > f.limit)
				n = (int)(f.limit - f.delivered);
			got = (n > 0) ? wave_read(&f.play, spl, n) : 0;
		}
		for (s = 0; s < got; s++) {
			buff[2 * s] = f.i[s];
			buff[2 * s + 1] = sdr_config->rx_file_real ? 0.0f : f.q[s];
		}
		f.delivered += got;
		if (got && f.delivered >= f.info_at)
			check_entry();
		if (got < n || f.failed || (f.limit && f.delivered >= f.limit))
			at_end();
		if (f.drain_left < 0) {
			/* looped again: the rest next time */
			f.paced += got;
			return got;
		}
		n = budget - got;	/* the drain from here */
	} else
		got = 0;
	/* the drain: zeros */
	if (n > f.drain_left)
		n = (int)f.drain_left;
	memset(buff + 2 * got, 0, sizeof(float) * 2 * n);
	f.drain_left -= n;
	if (f.drain_left == 0) {
		f.ended = 1;
		LOGP(DSDR, LOGL_NOTICE, "IQ file: done%s.\n", f.failed ? " (failed)" : "");
	}
	f.paced += got + n;
	return got + n;
}

int sdr_file_rx_ended(void)
{
	return f.ended;
}

/* set by the read thread before the first zero of the drain goes into the ring */
int64_t sdr_file_rx_length(void)
{
	if (!f.open || (f.drain_left < 0 && !f.ended))
		return -1;
	return (int64_t)f.delivered;
}

int sdr_file_rx_failed(void)
{
	return f.ended && f.failed;
}

void sdr_file_rx_close(void)
{
	if (f.open)
		wave_destroy_playback(&f.play);
	f.open = 0;
	free(f.i);
	free(f.q);
	f.i = f.q = NULL;
	f.max = 0;
}
