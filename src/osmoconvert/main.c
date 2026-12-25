/* osmoconvert - sample converter
 *
 * Converts samples between raw files, pipes, WAV files and the SDR: the
 * sample format, the sample rate, the channels and the gain, and cuts
 * frequency ranges out of a wide IQ band (to files of their own, or folded
 * into one band). No modulation, demodulation, decoding or filters of its
 * own: glue over the libraries, libsample (raw formats), libwave,
 * libchannels (resampler, channelizer) and libsdr. Raw samples have no
 * header, their type and rate are given on both sides of a pipe (as
 * rtl_sdr, csdr, sox -t raw).
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

enum paging_signal;
typedef struct sender sender_t;

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <unistd.h>
#include <signal.h>
#include <math.h>
#include <pthread.h>
#include <sys/stat.h>

#include "../libsample/sample.h"
#include "../libsample/sample_raw.h"
#include "../libwave/wave.h"
#include "../libchannels/resamp.h"
#include "../libchannels/channelizer.h"
#include "../liblogging/logging.h"
#include "../liboptions/options.h"
#ifdef HAVE_SDR
#include "../libsdr/sdr_config.h"
#include "../libsdr/sdr.h"
#include "../libsdr/sdr_control.h"
#include "../libcontrol/control.h"
#include "../libsdr/sdr_file.h"
#endif

/* Globals required by linked libraries */
sender_t *sender_head = NULL;
int use_sdr = 0;

#ifdef HAVE_SDR
/* set by libsdr's drivers on an RX overflow, cleared (and logged) by sdr_read() */
extern int sdr_rx_overflow;
static const char *control_where_asked;	/* --control, NULL: the default */
#endif

#define BLOCK		4096	/* most input samples per turn (files, pipes) */
#define MAX_OUT		16	/* outputs (ranges) */
#define RANGE_STOP	1.25	/* a range's channel filter: stopped from 1.25 x its pass edge */
#define RANGE_MIN_TRANS	0.05	/* ... and its transition at least this of the rate, else none */
#define DELAY_OUT	4096	/* output samples: far more than any filter's delay */

#define EXIT_ERROR	1
#define EXIT_LOST	2	/* samples lost */

enum ep_kind {
	EP_NONE = 0,
	EP_RAW,
	EP_WAV,
	EP_SDR,
};

enum map {
	MAP_AUTO = 0,
	MAP_KEEP,
	MAP_MIX,
	MAP_LEFT,
	MAP_RIGHT,
	MAP_BOTH,
};

typedef struct endpoint {
	const char		*path;		/* file, "-" or "sdr" */
	enum ep_kind		kind;
	const char		*type_name;	/* -t / -T as given */
	const char		*raw_name;	/* the raw type's name (given or the extension) */
	sample_raw_t		fmt;		/* raw type, offset, scale */
	int			iq;		/* raw IQ type: two values per sample */
	int			channels;	/* 1 or 2; 0: not given */
	int			rate;		/* 0: not given */
	FILE			*fp;
	uint8_t			*raw_buf;
	int			raw_fill;	/* input: bytes kept of a partial sample */
	wave_play_t		play;
	wave_rec_t		rec;
	int			wave_open;
	int			flac;		/* output: FLAC (type flac, .flac) */
	long long		wave_frames;	/* input: the samples the file has, -1 not known */
	int			eof;
	long long		made;		/* output: samples written */
	long long		limit;		/* output: most samples in all (the flushed end), -1 none */
} endpoint_t;

/* a frequency range of the input (-x): its own output, or folded into one */
typedef struct range {
	double		offset;		/* centre from the input's centre, Hz */
	int		rate;		/* its sample rate */
	double		bandwidth;	/* passed, Hz */
	int		filtered;	/* narrower than the stages: the channel filter */
	int		unfiltered_notice; /* narrower, but too close to the stages' band for one */
	int		placed;		/* folded: at 'place' in the output band */
	double		place;
	channelizer_t	rx, tx;
	int		rx_on, tx_on;
	double		delay;		/* left after the alignment, in its output's samples */
	sample_t	*ri, *rq;	/* range rate samples of one call */
	int		rmax;
	float		*txiq;		/* folded: output rate samples of one call */
	int		txmax;
	sample_t	*fi, *fq;	/* folded: output rate samples waiting for the sum */
	int		flen, fsize;
} range_t;

static endpoint_t in, out[MAX_OUT];
static int num_out;
static range_t range[MAX_OUT];
static int num_range, folded;
static const char *out_type_name;
static int out_rate, out_channels;
static enum map map = MAP_AUTO;
static const char *map_text;	/* -m as a numeric map (mix, <n>, <n>,<m>), resolved with the input */
static int both_src;		/* MAP_BOTH: the input channel to both outputs */
static int swap = 0;
static double gain_db = 0.0;
static long long max_samples = -1;
static double frequency = 0.0;
static double in_centre = 0.0;	/* the input's centre frequency (an SDR's, a file's metadata), 0: not known */
static double in_start = 0.0;	/* its first sample's time (s since 1970), 0: now */
static int probe = 0;
static enum wave_encoding wav_encoding = WAVE_ENC_PCM_16;
static char wav_stdout[32];	/* a WAV to stdout: the kept descriptor by name */
static double cu8_centre = SAMPLE_RAW_U8_OFFSET, cu8_scale = SAMPLE_RAW_U8_SCALE, cs8_scale = SAMPLE_RAW_S8_SCALE;
static volatile sig_atomic_t quit = 0;

/* counters for the report at the end */
static long long count_in, count_clipped;
#ifdef HAVE_SDR
static long rx_overflows;
#endif

#ifdef HAVE_SDR
static void *sdr;
static int sdr_buffer_size;
static double sdr_interval;	/* ms */
static float *sdr_iq;		/* interleaved IQ for sdr_read() / sdr_write() */
static sample_t *txq[2];	/* TX: converted samples waiting for the device */
static int txq_fill, txq_size;
#endif

static void print_help(const char *arg0)
{
	printf("Usage: %s [options] -i <input> -o <output>\n", arg0);
	printf("       %s [options] -i <input> -x <range> -o <output> [-x <range> -o <output> ...]\n", arg0);
	printf("       %s [options] -i <input> -x <range>@<place> [-x <range>@<place> ...] -o <output>\n", arg0);
	printf("       %s [options] --probe -i <input>\n", arg0);
	printf("\nConverts samples: format, sample rate, channels, gain; cuts frequency ranges\n");
	printf("out of an IQ band. It does not modulate, demodulate or decode. Raw samples have\n");
	printf("no header: give their type and rate on both sides of a pipe (as rtl_sdr, csdr,\n");
	printf("sox -t raw).\n");
	printf("\nInput and output:\n");
	printf(" -i --input <file> | - | sdr\n");
	printf(" -o --output <file> | - | sdr\n");
	printf("        A file (its type from -t / -T, else from its extension: .wav, .flac or\n");
	printf("        a raw type's name, .cu8, .cs16be ...), - for stdin / stdout (raw types;\n");
	printf("        WAV and FLAC to stdout too, streamed),\n");
	printf("        or sdr: the SDR (receive as input, transmit as output, IQ), the device\n");
	printf("        from the SDR options below. -o once per range (-x) cut to its own\n");
	printf("        output; several outputs are files.\n");
	printf(" -t --in-type <type>\n");
	printf(" -T --out-type <type>\n");
	printf("        cu8   IQ, unsigned 8 bit (RTL-SDR)\n");
	printf("        cs8   IQ, signed 8 bit (HackRF)\n");
	printf("        cs16  IQ, signed 16 bit (UHD sc16)\n");
	printf("        cs24, cs32, cf64  IQ, signed 24 / 32 bit, 64 bit float\n");
	printf("        cf32  IQ, 32 bit float (GNU Radio fc32)\n");
	printf("        s16, s24, s32, f32, f64, alaw, ulaw  audio, 1 or 2 channels\n");
	printf("        Little endian; \"be\" after the name for big endian (cs16be, s24be).\n");
	printf("        (libsample's names: also cs24in32, u8 / s8 audio, \"le\".)\n");
	printf("        wav   WAV file: in, every container and encoding libwave reads (IQ: 2\n");
	printf("              channels, I first); out, in --wav-encoding\n");
	printf("        flac  FLAC file, audio only, not IQ (libFLAC, loaded when used): in,\n");
	printf("              as wav; out, s16 or s24 (--wav-encoding), up to 8 channels\n");
	printf("        -T is the type of every output.\n");
	printf(" -r --in-rate <Hz>\n");
	printf("        Sample rate of a raw input (needed). WAV: the file's (if given, it\n");
	printf("        must be the same). SDR: --sdr-samplerate.\n");
	printf(" -R --out-rate <Hz>\n");
	printf("        Sample rate of the output (default: the input's). SDR: --sdr-samplerate\n");
	printf("        (default: the input's). A range cut to its own output has its rate.\n");
	printf(" -c --in-channels 1 | 2\n");
	printf("        Channels of a raw s16 / f32 input (default 1). IQ has 2.\n");
	printf(" -C --out-channels 1 | 2\n");
	printf("        Channels of an s16 / f32 / wav output (default: from --map, else the\n");
	printf("        input's). IQ and the SDR have 2.\n");
	printf(" -f --frequency <Hz>\n");
	printf("        SDR centre frequency (RX for an SDR input, TX for an SDR output).\n");
	printf(" -n --samples <n>\n");
	printf("        Stop after n input samples (default: at the end of the input, or\n");
	printf("        Ctrl-C).\n");
	printf("    --overwrite\n");
	printf("        An output file that exists is refused (exit 1, nothing written); this\n");
	printf("        replaces it. stdout, pipes, FIFOs and devices are written to anyway.\n");
	printf("    --no-space-check\n");
	printf("        No free space check (libwave): by default a conversion of known length\n");
	printf("        that would not fit (per filesystem, with a margin) is refused before\n");
	printf("        writing; streaming logs how long the space lasts. A full disk while\n");
	printf("        running always ends with exit 1.\n");
#ifdef HAVE_SDR
	control_print_help();
#endif
	printf("    --cu8-centre <code>, --cu8-scale <codes>, --cs8-scale <codes>\n");
	printf("        The 8 bit codes: value = (code - centre) / scale. Defaults: cu8 centre\n");
	printf("        %.1f, scale %.0f (as libsdr's RTL driver), cs8 scale %.0f; the drivers'\n", SAMPLE_RAW_U8_OFFSET, SAMPLE_RAW_U8_SCALE, SAMPLE_RAW_S8_SCALE);
	printf("        conventions, to be measured on the devices later.\n");
	printf("    --wav-encoding s16 | s24 | s32 | u8 | f32 | f64 | alaw | ulaw\n");
	printf("        Encoding of a WAV output (libwave; default s16).\n");
	printf("\nConversion:\n");
	printf(" -m --map keep | mix | left | right | both\n");
	printf("        Channels: keep (as many out as in), mix (two to one, (L + R) / 2),\n");
	printf("        left / right (two to one: L or I / R or Q), both (one audio channel to\n");
	printf("        two, the same on both). Default: keep; one to two audio channels: both;\n");
	printf("        two to one must be given. One channel to IQ is refused. Also as the\n");
	printf("        programs' --read-channels / --write-channels: one entry per output\n");
	printf("        channel, mix or an input channel (1 based): 1 = left, 2 = right,\n");
	printf("        2,1 = swapped, 1,1 = left to both, mix.\n");
	printf(" -s --swap\n");
	printf("        Swap the two channels (I and Q, or left and right).\n");
	printf(" -g --gain <dB>\n");
	printf("        Gain (default 0). Integer types clip at their codes (counted).\n");
	printf(" -x --range <offset>,<rate>[,<bandwidth>][@<place>]\n");
	printf("        Cut the range at <offset> Hz from the input's centre out of an IQ input\n");
	printf("        (libchannels' channelizer: shifted to 0 Hz, at <rate> samples per second,\n");
	printf("        <bandwidth> passed, default and at most 0.8 of <rate>). Narrower than that:\n");
	printf("        its linear phase channel filter, flat to <bandwidth> / 2, stopped (100 dB)\n");
	printf("        from 1.25 x that, at most from 0.4 of <rate> (where the stages before it\n");
	printf("        are alias free). Its transition is at least 0.05 of <rate>: above 0.7\n");
	printf("        of <rate> no channel filter, the stages' own band (flat to 0.4 of\n");
	printf("        <rate>, wider than asked; a notice says so).\n");
	printf("        Without @: to its own output (the next -o, in order), at <rate>. With\n");
	printf("        @<place>: all ranges folded into the one output, each at <place> Hz from\n");
	printf("        its centre, at -R.\n");
	printf(" -p --probe\n");
	printf("        Print what the libraries report about the input, then exit.\n");
	printf("\nThe rate conversion is libchannels' polyphase resampler: flat to 0.4, stopped\n");
	printf("from 0.5 of the lower rate (100 dB); two channels (IQ, stereo) as one complex\n");
	printf("stream. Its delay is taken out and the end flushed: output sample k is at\n");
	printf("input time k * in rate / out rate, the output has input samples * out rate / in\n");
	printf("rate samples (rounded). A range's delay is taken out the same way (libchannels'\n");
	printf("channelizer alignment: within half a sample of the input), its end flushed.\n");
	printf("\nFull scale is 1.0 (libsample): cu8 (u - 127.4) / 128, n bit integers v / 2^(n-1)\n");
	printf("(cs8 by --cs8-scale), G.711 its 16 bit value / 2^15, floats as is. To integers:\n");
	printf("to the nearest code, clipped. A WAV has the codes of the raw type (libwave, the\n");
	printf("same rules). The SDR sends at 0.95 of full scale (libsdr).\n");
	printf("\nExit status: 0 done, 1 error (also a WAV shorter than its header), 2 samples\n");
	printf("lost (SDR RX overflow; SDR TX underruns are only logged by libsdr), 3 SDR TX\n");
	printf("transport broken. As output, stdout carries the samples only; the log goes to\n");
	printf("stderr.\n");
	printf("\nExamples:\n");
	printf("  %s -i rec.wav -o rec.cf32\n", arg0);
	printf("  rtl_sdr -s 2400000 - | %s -t cu8 -r 2400000 -i - -o capture.cs16\n", arg0);
	printf("  %s -i band.cs16 -r 1920000 -R 480000 -T cf32 -o - | <demodulator>\n", arg0);
	printf("  %s -i speech.wav -m mix -R 8000 -o speech.s16\n", arg0);
	printf("  %s -i band.cf32 -r 1920000 -x -250000,48000 -o a.cf32 -x 300000,24000 -o b.cs16\n", arg0);
	printf("  %s -i band.cf32 -r 1920000 -x -250000,48000@-50000 -x 300000,48000@50000 \\\n", arg0);
	printf("     -R 240000 -o folded.cf32\n");
	printf("  %s -i sdr -f 433920000 --sdr-rx-rtl --sdr-samplerate 2400000 \\\n", arg0);
	printf("     -n 24000000 -o capture.cu8\n");
	printf("  %s -i burst.cf32 -r 1000000 -o sdr -f 433920000 --sdr-uhd\n", arg0);
	printf("\n");
	logging_print_help();
#ifdef HAVE_SDR
	sdr_config_print_help();
#else
	printf("\nBuilt without an SDR driver: files and pipes only.\n");
#endif
}

#define OPT_CU8_CENTRE	600
#define OPT_CU8_SCALE	601
#define OPT_CS8_SCALE	602
#define OPT_WAV_ENC	603
#define OPT_NO_SPACE	604
#define OPT_OVERWRITE	605
#define OPT_CONTROL	606

static void add_options(void)
{
	option_add('h', "help", 0);
	option_add('v', "verbose", 1);
	option_add('i', "input", 1);
	option_add('o', "output", 1);
	option_add('t', "in-type", 1);
	option_add('T', "out-type", 1);
	option_add('r', "in-rate", 1);
	option_add('R', "out-rate", 1);
	option_add('c', "in-channels", 1);
	option_add('C', "out-channels", 1);
	option_add('f', "frequency", 1);
	option_add('n', "samples", 1);
	option_add('m', "map", 1);
	option_add('s', "swap", 0);
	option_add('g', "gain", 1);
	option_add('x', "range", 1);
	option_add('p', "probe", 0);
	option_add(OPT_CU8_CENTRE, "cu8-centre", 1);
	option_add(OPT_CU8_SCALE, "cu8-scale", 1);
	option_add(OPT_CS8_SCALE, "cs8-scale", 1);
	option_add(OPT_WAV_ENC, "wav-encoding", 1);
	option_add(OPT_NO_SPACE, "no-space-check", 0);
	option_add(OPT_OVERWRITE, "overwrite", 0);
#ifdef HAVE_SDR
	option_add(OPT_CONTROL, "control", 1);
#endif
#ifdef HAVE_SDR
	sdr_config_add_options();
#endif
}

static int parse_int(const char *opt, const char *arg, int min, int max, int *value)
{
	char *end;
	double v = strtod(arg, &end);

	if (end == arg || *end || v != floor(v) || v < min || v > max) {
		fprintf(stderr, "%s: a whole number from %d to %d, not '%s'\n", opt, min, max, arg);
		return -EINVAL;
	}
	*value = (int)v;
	return 0;
}

static int parse_double(const char *opt, const char *arg, double *value)
{
	char *end;

	*value = strtod(arg, &end);
	if (end == arg || *end || !isfinite(*value)) {
		fprintf(stderr, "%s: a number, not '%s'\n", opt, arg);
		return -EINVAL;
	}
	return 0;
}

/* <offset>,<rate>[,<bandwidth>][@<place>] */
static int parse_range(const char *arg)
{
	range_t *r = &range[num_range];
	const char *p = arg;
	char *end;
	double rate;

	if (num_range == MAX_OUT) {
		fprintf(stderr, "--range: at most %d ranges\n", MAX_OUT);
		return -EINVAL;
	}
	memset(r, 0, sizeof(*r));
	r->offset = strtod(p, &end);
	if (end == p || *end != ',')
		goto error;
	p = end + 1;
	rate = strtod(p, &end);
	if (end == p || rate < 1.0 || rate > 1e9 || rate != floor(rate))
		goto error;
	r->rate = (int)rate;
	r->bandwidth = 2.0 * CHANNELIZER_PASS * r->rate;
	p = end;
	if (*p == ',') {
		r->bandwidth = strtod(p + 1, &end);
		if (end == p + 1 || r->bandwidth <= 0.0)
			goto error;
		p = end;
	}
	if (*p == '@') {
		r->place = strtod(p + 1, &end);
		if (end == p + 1)
			goto error;
		r->placed = 1;
		p = end;
	}
	if (*p || !isfinite(r->offset) || !isfinite(r->bandwidth) || !isfinite(r->place))
		goto error;
	num_range++;
	return 0;

error:
	fprintf(stderr, "--range: <offset>,<rate>[,<bandwidth>][@<place>] (Hz), not '%s'\n", arg);
	return -EINVAL;
}

static int handle_options(int short_option, int argi, char **argv)
{
	char *end;
	int rc;

	switch (short_option) {
	case 'h':
		print_help(argv[0]);
		return 0;
	case 'v':
		rc = parse_logging_opt(argv[argi]);
		if (rc > 0)
			return 0;
		if (rc < 0)
			return rc;
		break;
	case 'i':
		in.path = options_strdup(argv[argi]);
		break;
	case 'o':
		if (num_out == MAX_OUT) {
			fprintf(stderr, "--output: at most %d outputs\n", MAX_OUT);
			return -EINVAL;
		}
		out[num_out++].path = options_strdup(argv[argi]);
		break;
	case 't':
		in.type_name = options_strdup(argv[argi]);
		break;
	case 'T':
		out_type_name = options_strdup(argv[argi]);
		break;
	case 'r':
		if (parse_int("--in-rate", argv[argi], 1, 1000000000, &in.rate) < 0)
			return -EINVAL;
		break;
	case 'R':
		if (parse_int("--out-rate", argv[argi], 1, 1000000000, &out_rate) < 0)
			return -EINVAL;
		break;
	case 'c':
		if (parse_int("--in-channels", argv[argi], 1, 2, &in.channels) < 0)
			return -EINVAL;
		break;
	case 'C':
		if (parse_int("--out-channels", argv[argi], 1, 2, &out_channels) < 0)
			return -EINVAL;
		break;
	case 'f':
		frequency = strtod(argv[argi], &end);
		if (end == argv[argi] || *end || frequency <= 0.0) {
			fprintf(stderr, "--frequency: a frequency in Hz above 0, not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 'n':
		max_samples = strtoll(argv[argi], &end, 10);
		if (end == argv[argi] || *end || max_samples < 0) {
			fprintf(stderr, "--samples: a number of samples from 0, not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case 'm':
		if (!strcasecmp(argv[argi], "keep"))
			map = MAP_KEEP;
		else if (!strcasecmp(argv[argi], "mix"))
			map = MAP_MIX;
		else if (!strcasecmp(argv[argi], "left"))
			map = MAP_LEFT;
		else if (!strcasecmp(argv[argi], "right"))
			map = MAP_RIGHT;
		else if (!strcasecmp(argv[argi], "both"))
			map = MAP_BOTH;
		else {
			/* the numeric map of the programs' --read-channels / --write-channels: one entry per
			 * output channel, mix or an input channel (1 based); resolved with the input */
			int m[WAVE_MAX_CHANNELS];

			if (wave_parse_write_map(argv[argi], 2, m) < 0) {
				fprintf(stderr, "--map: keep, mix, left, right, both, or <n>[,<m>] (input channels, 1 based), not '%s'\n", argv[argi]);
				return -EINVAL;
			}
			map_text = options_strdup(argv[argi]);
			map = MAP_AUTO;
		}
		break;
	case 's':
		swap = 1;
		break;
	case 'g':
		if (parse_double("--gain", argv[argi], &gain_db) < 0)
			return -EINVAL;
		break;
	case 'x':
		if (parse_range(argv[argi]) < 0)
			return -EINVAL;
		break;
	case 'p':
		probe = 1;
		break;
	case OPT_CU8_CENTRE:
		if (parse_double("--cu8-centre", argv[argi], &cu8_centre) < 0)
			return -EINVAL;
		break;
	case OPT_CU8_SCALE:
		if (parse_double("--cu8-scale", argv[argi], &cu8_scale) < 0 || cu8_scale == 0.0)
			return -EINVAL;
		break;
	case OPT_CS8_SCALE:
		if (parse_double("--cs8-scale", argv[argi], &cs8_scale) < 0 || cs8_scale == 0.0)
			return -EINVAL;
		break;
	case OPT_WAV_ENC:
		wav_encoding = wave_parse_encoding(argv[argi]);
		if (wav_encoding == WAVE_ENC_NONE) {
			fprintf(stderr, "--wav-encoding: s16, s24, s32, u8, f32, f64, alaw or ulaw (libwave), not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_NO_SPACE:
		wave_rec_option(WAVE_REC_OPT_NO_SPACE_CHECK, NULL);
		break;
	case OPT_OVERWRITE:
		wave_rec_option(WAVE_REC_OPT_OVERWRITE, NULL);
		break;
#ifdef HAVE_SDR
	case OPT_CONTROL:
		control_where_asked = options_strdup(argv[argi]);
		break;
#endif
	default:
#ifdef HAVE_SDR
		return sdr_config_handle_options(short_option, argi, argv);
#else
		return -EINVAL;
#endif
	}

	return 1;
}

#ifdef HAVE_SDR
/* one direction at a time: an SDR input receives only, an SDR output only sends */
int sdr_check_separate_device_support(int __attribute__((unused)) tx_only, int __attribute__((unused)) rx_only, int __attribute__((unused)) split_mode)
{
	return 0;
}

sender_t *get_sender_by_empfangsfrequenz(double freq);
sender_t *get_sender_by_empfangsfrequenz(double __attribute__((unused)) freq) { return NULL; }
#endif
void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int __attribute__((unused)) cc_log_cat) {}

static void sighandler(int __attribute__((unused)) sig)
{
	quit = 1;
}

/* sdr_configure() ends the program on a wrong setting: the status is EXIT_ERROR then */
static volatile int in_configure;

static void configure_exit(void)
{
	if (in_configure)
		_exit(EXIT_ERROR);
}

/* the kind and type of an endpoint from its type name, else from its path */
static int resolve_kind(endpoint_t *ep, const char *name, int input)
{
	const char *side = input ? "input" : "output", *dot;

	if (!ep->path) {
		fprintf(stderr, "No %s given (%s).\n", side, input ? "-i" : "-o");
		return -EINVAL;
	}
	if (!strcmp(ep->path, "sdr")) {
		if (name) {
			fprintf(stderr, "The SDR %s is IQ, no type to give (%s).\n", side, input ? "-t" : "-T");
			return -EINVAL;
		}
#ifdef HAVE_SDR
		ep->kind = EP_SDR;
		ep->channels = 2;
		return 0;
#else
		fprintf(stderr, "Built without an SDR driver: no SDR %s.\n", side);
		return -EINVAL;
#endif
	}
	if (!name) {
		dot = strrchr(ep->path, '.');
		if (!dot || strchr(dot, '/')) {
			fprintf(stderr, "The type of the %s '%s' is not known: give it (%s).\n", side, ep->path, input ? "-t" : "-T");
			return -EINVAL;
		}
		name = dot + 1;
	}
	if (!strcasecmp(name, "wav") || !strcasecmp(name, "flac")) {
		/* libwave writes a WAV to a pipe (streamed), reads one from files; FLAC the same way (libwave
		 * finds it by its magic when reading) */
		ep->flac = !strcasecmp(name, "flac");
		if (input && !strcmp(ep->path, "-")) {
			fprintf(stderr, "A WAV input only from a file (as libwave reads now), not stdin.\n");
			return -EINVAL;
		}
		ep->kind = EP_WAV;
		/* s16 as libwave writes it (wave_create_record_opts(): 2^15,
		 * nearest; the raw s16 output's codes) */
		sample_raw_init(&ep->fmt, SAMPLE_RAW_S16);
		return 0;
	}
	/* libsample's names, with the byte order ("cs16be") */
	if (sample_raw_parse_name(name, &ep->fmt, &ep->iq) < 0) {
		fprintf(stderr, "The %s type '%s' is not known (see -t in --help).\n", side, name);
		return -EINVAL;
	}
	ep->raw_name = name;
	if (ep->fmt.type == SAMPLE_RAW_U8) {
		ep->fmt.offset = cu8_centre;
		ep->fmt.scale = cu8_scale;
	}
	if (ep->fmt.type == SAMPLE_RAW_S8)
		ep->fmt.scale = cs8_scale;
	ep->kind = EP_RAW;
	if (ep->iq) {
		if (ep->channels && ep->channels != 2) {
			fprintf(stderr, "%s is IQ: two values per sample, not %d channel.\n", name, ep->channels);
			return -EINVAL;
		}
		ep->channels = 2;
	}
	return 0;
}

static const char *ep_type(const endpoint_t *ep)
{
	switch (ep->kind) {
	case EP_RAW:
		return ep->raw_name;
	case EP_WAV:
		return "wav";
	case EP_SDR:
		return "sdr";
	default:
		return "?";
	}
}

/* IQ only: two channels, no mono to both */
static int ep_is_iq(const endpoint_t *ep)
{
	return ep->kind == EP_SDR || (ep->kind == EP_RAW && ep->iq);
}

static int open_raw(endpoint_t *ep, int input)
{
	if (!strcmp(ep->path, "-"))
		ep->fp = input ? stdin : NULL;	/* output: the descriptor kept in main() */
	else {
		ep->fp = fopen(ep->path, input ? "rb" : "wb");
		if (!ep->fp) {
			fprintf(stderr, "Cannot open '%s': %s\n", ep->path, strerror(errno));
			return -errno;
		}
	}
	return 0;
}

static int open_wave_input(int iq)
{
	wave_play_opts_t opts;
	wave_info_t info;
	int rc;

	memset(&opts, 0, sizeof(opts));
	opts.iq = iq;
	rc = wave_create_playback_opts(&in.play, in.path, &in.rate, &in.channels, 1.0, &opts);
	if (rc < 0)
		return rc;
	in.wave_open = 1;
	in.wave_frames = -1;
	if (wave_get_info(&in.play, &info) == 0) {
		in.wave_frames = info.frames;
		in_centre = info.centre_freq;
		in_start = info.start_time;
		LOGP(DWAVE, LOGL_INFO, "%s: %s, %s, %d Hz, %d channel(s), %lld samples\n", in.path, info.container,
		     info.encoding_name ? info.encoding_name : "?", info.samplerate, info.channels, (long long)info.frames);
		if (iq && info.channels != 2) {
			fprintf(stderr, "'%s' has %d channel(s): IQ needs 2 (I and Q).\n", in.path, info.channels);
			return -EINVAL;
		}
	}
	if (in.channels > 2) {
		fprintf(stderr, "The WAV has %d channels, 1 or 2 are supported.\n", in.channels);
		return -EINVAL;
	}
	return 0;
}

#ifdef HAVE_SDR
static int configure_sdr(int rate, int tx)
{
	int rc;

	in_configure = 1;
	rc = sdr_configure(rate);
	in_configure = 0;
	if (rc < 0)
		return rc;
	if (rc == 0) {
		fprintf(stderr, "No SDR selected: give the SDR driver (--sdr-uhd, --sdr-soapy, --sdr-rx-rtl ...).\n");
		return -EINVAL;
	}
	/* rpitx is not linear IQ: it sends the phase as the carrier's frequency, on / off
	 * keyed (libsdr/rpitx.c). That is exact for a constant-envelope input (FM, GMSK and
	 * the like) and only the phase of anything else. Allowed, with a notice. */
	if (sdr_config->rpitx || sdr_config->tx_rpitx) {
		fprintf(stderr, "rpitx: only the phase of the IQ is sent (the carrier's frequency, on / off keyed). Exact for a constant-envelope signal (FM, GMSK), lossy for amplitude.\n");
	}
	if (sdr_config->backend) {
		fprintf(stderr, "--sdr-backend carries channels, not the band: not supported here.\n");
		return -EINVAL;
	}
	/* one direction: libsdr's split mode opens both devices */
	if (sdr_config->split_mode) {
		fprintf(stderr, "One SDR direction at a time: no split mode (--sdr-tx-... / --sdr-rx-... devices).\n");
		return -EINVAL;
	}
	if (tx && sdr_config->rx_only) {
		fprintf(stderr, "The SDR output transmits: not with --sdr-rx-only.\n");
		return -EINVAL;
	}
	if (!tx && sdr_config->tx_only) {
		fprintf(stderr, "The SDR input receives: not with --sdr-tx-only.\n");
		return -EINVAL;
	}
	if (sdr_config->samplerate <= 0) {
		fprintf(stderr, "No SDR sample rate: give --sdr-samplerate.\n");
		return -EINVAL;
	}
	return 0;
}

/* the whole band at the SDR rate (channels = 0, DSP rate = SDR rate: the
 * band stays at the centre, sdr_lo_plan() has no room to move it), one
 * direction */
static int open_sdr(int tx)
{
	int rate = sdr_config->samplerate;
	double f = frequency;
	int rc;

	/* an IQ file device as the input: its centre (-f: a band at that offset in it) */
	if (!tx && f <= 0.0)
		sdr_device_centre(0, &f);
	if (f <= 0.0) {
		fprintf(stderr, "The SDR needs its centre frequency (-f).\n");
		return -EINVAL;
	}
	/* 100 ms per read / write, the read thread's sleep as recalibrate */
	sdr_buffer_size = rate / 10;
	if (sdr_buffer_size < 1)
		sdr_buffer_size = 1;
	sdr_interval = 1000.0 * 1000.0 / rate;
	if (sdr_interval > 1.0)
		sdr_interval = 1.0;
	if (sdr_interval < 0.02)
		sdr_interval = 0.02;
	sdr_iq = calloc(2 * sdr_buffer_size, sizeof(*sdr_iq));
	if (!sdr_iq)
		return -ENOMEM;
	sdr = sdr_open(0, NULL, tx ? &f : NULL, tx ? NULL : &f, NULL, 0, 0.0, rate, sdr_buffer_size, sdr_interval, 0.0, 0.0, 0.0);
	if (!sdr) {
		fprintf(stderr, "Failed to open the SDR.\n");
		return -EIO;
	}
	/* the input's centre and start for the outputs' metadata (an IQ file device: its start time,
	 * else now) */
	if (!tx) {
		in_centre = f;
		in_start = sdr_file_rx_start_time();
	}
	rc = sdr_start(sdr);
	if (rc < 0) {
		fprintf(stderr, "Failed to start the SDR: %s\n", strerror(-rc));
		sdr_close(sdr);
		sdr = NULL;
		return rc;
	}
	return 0;
}
#endif

/* input: up to max samples into s[0], s[1]; the number, 0 nothing yet
 * (SDR), -1 the end, < -1 an error */
static int read_input(sample_t **s, int max)
{
	int got, bytes, frame, n;

	if (in.eof || quit)
		return -1;
	if (max_samples >= 0 && count_in + max > max_samples)
		max = (int)(max_samples - count_in);
	if (max <= 0)
		return -1;

	switch (in.kind) {
	case EP_RAW:
		frame = sample_raw_bytes(in.fmt.type) * in.channels;
		bytes = fread(in.raw_buf + in.raw_fill, 1, (size_t)max * frame - in.raw_fill, in.fp);
		if (bytes <= 0) {
			if (ferror(in.fp)) {
				fprintf(stderr, "Read error on '%s': %s\n", in.path, strerror(errno));
				return -EIO;
			}
			if (in.raw_fill)
				LOGP(DDSP, LOGL_NOTICE, "%d byte(s) at the end are not a whole sample: left out.\n", in.raw_fill);
			in.eof = 1;
			return -1;
		}
		bytes += in.raw_fill;
		n = bytes / frame;
		sample_raw_decode(&in.fmt, in.raw_buf, s, in.channels, n);
		in.raw_fill = bytes - n * frame;
		memmove(in.raw_buf, in.raw_buf + n * frame, in.raw_fill);
		return n;
	case EP_WAV:
		got = wave_read(&in.play, s, max);
		if (got <= 0 && !in.play.left) {
			in.eof = 1;
			return -1;
		}
		return got;
#ifdef HAVE_SDR
	case EP_SDR: {
		int i;

		control_poll(control_time());
		if (max > sdr_buffer_size)
			max = sdr_buffer_size;
		/* best effort: the flag is cleared inside sdr_read() */
		if (sdr_rx_overflow)
			rx_overflows++;
		got = sdr_read(sdr, (sample_t **)(void *)sdr_iq, max, 0, NULL);
		if (got < 0) {
			fprintf(stderr, "SDR read failed: %s\n", strerror(-got));
			return -EIO;
		}
		/* an IQ file device (--sdr-rx-file): its samples, not the zeros
		 * it drains with after the end (for decoders); its length is
		 * known before the first of them is read (at the DSP rate here:
		 * the SDR rate unless given otherwise) */
		if (got > 0 && sdr_file_rx_active()) {
			int64_t len = sdr_file_rx_length();

			if (len >= 0) {
				if (in.rate != sdr_file_rx_rate())
					len = llround((double)len * in.rate / sdr_file_rx_rate());
				if (count_in + got > len)
					got = (len > count_in) ? (int)(len - count_in) : 0;
				if (got == 0) {
					in.eof = 1;
					return -1;
				}
			}
		}
		if (got == 0) {
			/* an IQ file device (--sdr-rx-file) played out: the end of the input */
			if (sdr_finished())
				return -1;
			if (!sdr_file_fast())
				usleep(sdr_interval * 1000.0);
			return 0;
		}
		for (i = 0; i < got; i++) {
			s[0][i] = sdr_iq[2 * i];
			s[1][i] = sdr_iq[2 * i + 1];
		}
		return got;
	}
#endif
	default:
		return -EINVAL;
	}
}

#ifdef HAVE_SDR
/* TX: as much as the device takes now, at most what is queued */
static int sdr_send_queued(void)
{
	int tosend, i;

	control_poll(control_time());
	tosend = sdr_get_tosend(sdr, sdr_buffer_size);
	if (tosend < 0) {
		fprintf(stderr, "SDR TX failed: %s\n", strerror(-tosend));
		return tosend;
	}
	if (tosend > txq_fill)
		tosend = txq_fill;
	if (tosend > sdr_buffer_size)
		tosend = sdr_buffer_size;
	if (tosend == 0) {
		usleep(sdr_interval * 1000.0);
		return 0;
	}
	for (i = 0; i < tosend; i++) {
		if (fabs(txq[0][i]) > 1.0 || fabs(txq[1][i]) > 1.0)
			count_clipped += (fabs(txq[0][i]) > 1.0) + (fabs(txq[1][i]) > 1.0);
		sdr_iq[2 * i] = txq[0][i];
		sdr_iq[2 * i + 1] = txq[1][i];
	}
	sdr_write(sdr, (sample_t **)(void *)sdr_iq, NULL, tosend, NULL, NULL, 0);
	txq_fill -= tosend;
	memmove(txq[0], txq[0] + tosend, txq_fill * sizeof(*txq[0]));
	memmove(txq[1], txq[1] + tosend, txq_fill * sizeof(*txq[1]));
	return tosend;
}
#endif

/* output: n samples of s[0] (, s[1]); 0 or an error. No more than its
 * limit in all (the flushed end). */
static int write_output(endpoint_t *ep, sample_t **s, int n)
{
	sample_t *sv[2] = { s[0], s[1] };
	int c, wrote;
	size_t bytes;

	if (ep->limit >= 0 && ep->made + n > ep->limit)
		n = (ep->made < ep->limit) ? (int)(ep->limit - ep->made) : 0;
	if (n <= 0)
		return 0;
	switch (ep->kind) {
	case EP_RAW:
		count_clipped += sample_raw_encode(&ep->fmt, ep->raw_buf, sv, ep->channels, n);
		bytes = (size_t)n * ep->channels * sample_raw_bytes(ep->fmt.type);
		if (fwrite(ep->raw_buf, 1, bytes, ep->fp) != bytes) {
			if (errno == EPIPE) {
				LOGP(DDSP, LOGL_NOTICE, "The output pipe was closed: stopping.\n");
				quit = 1;
				return 0;
			}
			fprintf(stderr, "Write error on '%s': %s\n", ep->path, strerror(errno));
			return -EIO;
		}
		break;
	case EP_WAV:
		/* s16: rounded to the codes libwave writes anyway (the same rule,
		 * the same codes), only to count the values clipped */
		if (wav_encoding == WAVE_ENC_PCM_16)
			for (c = 0; c < ep->channels; c++)
				count_clipped += sample_raw_quantize(&ep->fmt, sv[c], n);
		wrote = wave_write(&ep->rec, sv, n);
		if (wrote != n) {
			fprintf(stderr, "WAV write to '%s' failed (%d of %d samples).\n", ep->path, wrote, n);
			return -EIO;
		}
		break;
#ifdef HAVE_SDR
	case EP_SDR:
		if (txq_fill + n > txq_size) {
			fprintf(stderr, "TX queue overflow, please fix!\n");
			return -EINVAL;
		}
		memcpy(txq[0] + txq_fill, s[0], n * sizeof(*s[0]));
		memcpy(txq[1] + txq_fill, s[1], n * sizeof(*s[1]));
		txq_fill += n;
		/* paced by the device: keep less than one buffer queued */
		while (txq_fill >= sdr_buffer_size && !quit) {
			int rc = sdr_send_queued();

			if (rc < 0)
				return rc;
		}
		break;
#endif
	default:
		return -EINVAL;
	}
	ep->made += n;
	return 0;
}

#ifdef HAVE_SDR
/* TX at the end: the rest queued, then wait until the ring is sent */
static void sdr_drain(void)
{
	double waited = 0.0, limit = 2.0 * sdr_buffer_size / sdr_config->samplerate + 1.0;

	while (txq_fill > 0 && !quit) {
		if (sdr_send_queued() < 0)
			return;
	}
	while (!quit && waited < limit && sdr_get_tosend(sdr, sdr_buffer_size) < sdr_buffer_size) {
		usleep(10000);
		waited += 0.01;
	}
	/* the last buffer leaves the device */
	if (!quit)
		usleep(1e6 * sdr_buffer_size / sdr_config->samplerate);
}
#endif

/* output samples that n input samples give at the end (rounded) */
static long long out_length(long long n, int from, int to)
{
	return llroundl((long double)n * to / from);
}

static int range_init(range_t *r, int idx, int block)
{
	double pass = r->bandwidth / 2.0, stop = CHANNELIZER_PASS * r->rate;
	int rc;

	/* a narrower band than the stages pass (0.4 of the rate): the
	 * channelizer's channel filter, flat to half the bandwidth, stopped
	 * from a quarter more (as 0.4 / 0.5 of the resampler), at most from
	 * 0.4 of the rate (where the stages before it are alias free, on
	 * halfbands only too) */
	r->filtered = (pass < stop - 0.5);
	if (r->filtered && RANGE_STOP * pass < stop)
		stop = RANGE_STOP * pass;
	/* a transition under RANGE_MIN_TRANS of the rate makes the filter
	 * thousands of taps long (bandwidth above 0.7 of the rate): none, the
	 * stages' own band (flat to 0.4 of the rate, wider than asked) */
	if (r->filtered && stop - pass < RANGE_MIN_TRANS * r->rate) {
		r->filtered = 0;
		r->unfiltered_notice = 1;
	}
	if (r->filtered)
		rc = channelizer_rx_init_filter(&r->rx, in.rate, r->rate, r->offset, r->bandwidth, block, pass, stop, 0.0);
	else
		rc = channelizer_rx_init(&r->rx, in.rate, r->rate, r->offset, r->bandwidth, block);
	if (rc < 0) {
		fprintf(stderr, "Range %d: %s\n", idx + 1, channelizer_error());
		return rc;
	}
	if (r->unfiltered_notice)
		LOGP(DDSP, LOGL_NOTICE, "Range %d: bandwidth %.0f Hz is within the stages' own band (flat to %.0f Hz, stopped from %.0f Hz): no channel filter (it would need a transition under %.2f of the rate).\n",
		     idx + 1, r->bandwidth, CHANNELIZER_PASS * r->rate, (r->rx.use_resamp ? RESAMP_STOP : 1.0 - CHANNELIZER_PASS) * r->rate, RANGE_MIN_TRANS);
	r->rx_on = 1;
	r->rmax = (int)((long long)block * r->rate / in.rate) + 64;
	r->ri = calloc(r->rmax, sizeof(*r->ri));
	r->rq = calloc(r->rmax, sizeof(*r->rq));
	if (!r->ri || !r->rq)
		return -ENOMEM;
	/* aligned (libchannels): output k is the input at time k; what is left
	 * is a fraction of a sample */
	r->delay = channelizer_align(&r->rx);
	if (r->placed) {
		rc = channelizer_tx_init(&r->tx, out_rate, r->rate, r->place, r->bandwidth, r->rmax);
		if (rc < 0) {
			fprintf(stderr, "Range %d in the output: %s\n", idx + 1, channelizer_error());
			return rc;
		}
		r->tx_on = 1;
		r->txmax = channelizer_tx_max(&r->tx, r->rmax);
		r->txiq = calloc(2 * (size_t)r->txmax, sizeof(*r->txiq));
		/* the RX fraction left at the output rate, and the TX one (its
		 * carrier at phase 0 at output time 0) */
		r->delay = r->delay * out_rate / r->rate + channelizer_align(&r->tx);
		/* waiting for the slowest range; grows if needed */
		r->fsize = 2 * r->txmax + 4096;
		r->fi = calloc(r->fsize, sizeof(*r->fi));
		r->fq = calloc(r->fsize, sizeof(*r->fq));
		if (!r->txiq || !r->fi || !r->fq)
			return -ENOMEM;
	}
	if (!isfinite(r->delay)) {
		fprintf(stderr, "Range %d: its delay could not be measured.\n", idx + 1);
		return -EINVAL;
	}
	if (r->filtered)
		LOGP(DDSP, LOGL_INFO, "Range %d: channel filter flat to +-%.0f Hz, stopped from +-%.0f Hz.\n", idx + 1, pass, stop);
	LOGP(DDSP, LOGL_INFO, "Range %d: %+.0f Hz, %.0f Hz wide, %d Hz%s: delay taken out, %+.4f samples left.\n",
	     idx + 1, r->offset, r->bandwidth, r->rate, r->placed ? " (folded)" : "", r->delay);
	return 0;
}

static void range_exit(range_t *r)
{
	if (r->rx_on)
		channelizer_exit(&r->rx);
	if (r->tx_on)
		channelizer_exit(&r->tx);
	free(r->ri);
	free(r->rq);
	free(r->txiq);
	free(r->fi);
	free(r->fq);
}

/* a block of input IQ (interleaved float) through a range: to its output,
 * or (folded) into its waiting samples */
static int range_process(range_t *r, endpoint_t *ep, const float *iq, int n)
{
	sample_t *sv[2];
	int got, c, k;

	got = channelizer_rx_process(&r->rx, iq, n, r->rmax, r->ri, r->rq);
	if (!r->placed) {
		sv[0] = r->ri;
		sv[1] = r->rq;
		return write_output(ep, sv, got);
	}
	if (!got)
		return 0;
	memset(r->txiq, 0, 2 * (size_t)channelizer_tx_max(&r->tx, got) * sizeof(*r->txiq));
	c = channelizer_tx_process(&r->tx, r->ri, r->rq, got, r->txiq);
	if (r->flen + c > r->fsize) {
		int size = 2 * (r->flen + c);
		sample_t *fi = realloc(r->fi, size * sizeof(*fi)), *fq;

		if (!fi)
			return -ENOMEM;
		r->fi = fi;
		fq = realloc(r->fq, size * sizeof(*fq));
		if (!fq)
			return -ENOMEM;
		r->fq = fq;
		r->fsize = size;
	}
	for (k = 0; k < c; k++) {
		r->fi[r->flen] = r->txiq[2 * k];
		r->fq[r->flen] = r->txiq[2 * k + 1];
		r->flen++;
	}
	return 0;
}

/* folded: the sum of what every range has */
static int fold_emit(endpoint_t *ep, sample_t **obuf, int max_out)
{
	int m, i, k, rc;

	while (1) {
		m = max_out;
		for (i = 0; i < num_range; i++)
			if (range[i].flen < m)
				m = range[i].flen;
		if (m <= 0)
			return 0;
		for (k = 0; k < m; k++)
			obuf[0][k] = obuf[1][k] = 0.0;
		for (i = 0; i < num_range; i++) {
			range_t *r = &range[i];

			for (k = 0; k < m; k++) {
				obuf[0][k] += r->fi[k];
				obuf[1][k] += r->fq[k];
			}
			r->flen -= m;
			memmove(r->fi, r->fi + m, r->flen * sizeof(*r->fi));
			memmove(r->fq, r->fq + m, r->flen * sizeof(*r->fq));
		}
		rc = write_output(ep, obuf, m);
		if (rc < 0)
			return rc;
	}
}

static int do_probe(void)
{
	struct stat st;
	int rate = in.rate, channels = 0, rc;

	printf("input: %s\n", in.path);
	printf("type: %s\n", ep_type(&in));
	switch (in.kind) {
	case EP_WAV: {
		wave_info_t info;

		rc = wave_create_playback(&in.play, in.path, &rate, &channels, 1.0);
		if (rc < 0)
			return rc;
		if (wave_get_info(&in.play, &info) == 0) {
			printf("container: %s\n", info.container);
			printf("encoding: %s\n", info.encoding_name ? info.encoding_name : "not known");
			printf("rate: %d\n", info.samplerate);
			printf("channels: %d\n", info.channels);
			if (info.frames >= 0) {
				printf("samples: %lld\n", (long long)info.frames);
				printf("seconds: %.6f\n", (double)info.frames / info.samplerate);
			} else
				printf("samples: not known (streamed)\n");
			if (info.centre_freq != 0.0)
				printf("centre: %.0f Hz\n", info.centre_freq);
			else
				printf("centre: not known\n");
			if (info.start_time != 0.0)
				printf("start: %.3f (s since 1970, UTC)\n", info.start_time);
			else
				printf("start: not known\n");
		} else
			printf("info: not known (wave_get_info failed)\n");
		wave_destroy_playback(&in.play);
		break;
	}
	case EP_RAW:
		printf("channels: %d (%s)\n", in.channels ? in.channels : 1, in.iq ? "IQ" : "audio");
		if (in.fmt.type == SAMPLE_RAW_U8 || in.fmt.type == SAMPLE_RAW_S8)
			printf("codes: value = (code - %g) / %g\n", in.fmt.offset, in.fmt.scale);
		if (in.rate)
			printf("rate: %d (as given, a raw file has none)\n", in.rate);
		else
			printf("rate: not known (a raw file has none: -r)\n");
		if (strcmp(in.path, "-") && !stat(in.path, &st) && S_ISREG(st.st_mode)) {
			long long frame = (long long)sample_raw_bytes(in.fmt.type) * (in.channels ? in.channels : 1);

			printf("bytes: %lld\n", (long long)st.st_size);
			printf("samples: %lld\n", (long long)st.st_size / frame);
			if (st.st_size % frame)
				printf("trailing bytes: %lld (not a whole sample)\n", (long long)st.st_size % frame);
			if (in.rate)
				printf("seconds: %.6f\n", (double)(st.st_size / frame) / in.rate);
			else
				printf("seconds: not known (no rate)\n");
		} else
			printf("samples: not known (not a regular file)\n");
		break;
#ifdef HAVE_SDR
	case EP_SDR: {
		sdr_caps_t caps;

		rc = configure_sdr(0, 0);
		if (rc < 0)
			return rc;
		printf("rate: %d (SDR rate, --sdr-samplerate)\n", sdr_config->samplerate);
		printf("bandwidth: %.0f\n", sdr_config->bandwidth);
		printf("rx gain: %.1f\n", sdr_config->rx_gain);
		printf("ppm: %.3f\n", sdr_config->ppm);
		printf("device args: %s\n", sdr_config->device_args ? sdr_config->device_args : "");
		if (sdr_query_caps(&caps) == 0) {
			if (caps.rx_freq_max > 0.0)
				printf("rx frequency: %.0f .. %.0f\n", caps.rx_freq_min, caps.rx_freq_max);
			else
				printf("rx frequency: not known\n");
			if (caps.rx_gain_max > caps.rx_gain_min)
				printf("rx gain range: %.1f .. %.1f (%s)\n", caps.rx_gain_min, caps.rx_gain_max, caps.rx_gain_names);
			else
				printf("rx gain range: not known\n");
			if (caps.sample_rate_max > 0.0)
				printf("sample rates: %.0f .. %.0f\n", caps.sample_rate_min, caps.sample_rate_max);
			else
				printf("sample rates: not known\n");
		} else
			printf("capabilities: not known (sdr_query_caps failed)\n");
		if (frequency > 0.0) {
			rc = open_sdr(0);
			if (rc < 0)
				return rc;
			printf("opened at %.0f Hz, rate %d\n", frequency, sdr_get_samplerate(sdr));
			sdr_close(sdr);
			sdr = NULL;
		} else
			printf("not opened (give -f to open it)\n");
		break;
	}
#endif
	default:
		return -EINVAL;
	}
	return 0;
}

/* the input samples to come: the file's, at most -n; -1 not known */
static long long input_length(void)
{
	struct stat st;
	long long n = -1;

	switch (in.kind) {
	case EP_RAW:
		if (!fstat(fileno(in.fp), &st) && S_ISREG(st.st_mode))
			n = (long long)st.st_size / (sample_raw_bytes(in.fmt.type) * in.channels);
		break;
	case EP_WAV:
		n = in.wave_frames;
		break;
	default:
		break;
	}
	if (max_samples >= 0 && (n < 0 || max_samples < n))
		n = max_samples;
	return n;
}

/* every output's size (known length) or rate (streaming), checked per
 * filesystem by libwave: refused if it will not fit */
static int space_check(void)
{
	wave_space_req_t req[MAX_OUT];
	long long n = input_length(), len;
	int o, k = 0, frame;
	uint64_t data;

	for (o = 0; o < num_out; o++) {
		endpoint_t *ep = &out[o];

		if (ep->kind == EP_SDR)
			continue;
		frame = ep->channels * ((ep->kind == EP_WAV) ? wave_encoding_bytes(wav_encoding) : sample_raw_bytes(ep->fmt.type));
		req[k].path = ep->path;
		req[k].bytes_per_s = (double)ep->rate * frame;
		req[k].bytes = 0;
		if (n >= 0) {
			len = out_length(n, in.rate, ep->rate);
			data = (uint64_t)len * frame;
			req[k].bytes = data;
			if (ep->kind == EP_WAV)
				req[k].bytes += wave_container_overhead(WAVE_CONT_WAV, wav_encoding, ep->channels,
					(in_centre > 0.0 && ep->channels == 2 && !folded) ? in_centre : 0.0, data, 0);
			/* a size of 0: as streaming for libwave, nothing to check */
		}
		k++;
	}
	if (wave_space_check(req, k) == -ENOSPC) {
		fprintf(stderr, "Not enough free space for the output%s (see above; --no-space-check to write anyway).\n", (k > 1) ? "s" : "");
		return -ENOSPC;
	}
	return 0;
}

/* one block of input samples (after the channels and the gain) through
 * every route */
static resamp_t rs;
static int use_resamp;
static float *fiq;
static sample_t *obuf[2];
static int max_out, mid_channels;

static int process_block(sample_t **mbuf, int n)
{
	int i, k, rc;

	if (!num_range) {
		if (!use_resamp)
			return write_output(&out[0], mbuf, n);
		for (i = 0, k = 0; i < n; i++)
			k += resamp_process(&rs, mbuf[0][i], (mid_channels == 2) ? mbuf[1][i] : 0.0, obuf[0] + k, obuf[1] + k);
		return write_output(&out[0], obuf, k);
	}
	for (i = 0; i < n; i++) {
		fiq[2 * i] = mbuf[0][i];
		fiq[2 * i + 1] = mbuf[1][i];
	}
	for (i = 0; i < num_range; i++) {
		rc = range_process(&range[i], folded ? &out[0] : &out[i], fiq, n);
		if (rc < 0)
			return rc;
	}
	if (folded)
		return fold_emit(&out[0], obuf, max_out);
	return 0;
}

int main(int argc, char *argv[])
{
	sample_t *ibuf[2] = { NULL, NULL }, *mbuf[2] = { NULL, NULL }, *zbuf[2] = { NULL, NULL };
	int block, i, n, o, rc, ret = EXIT_ERROR, need_iq;
	int out_fd = -1;
	double gain;
	sample_t *src0, *src1;

	/* quiet as a filter: notices and errors (-v 6 more) */
	loglevel = LOGL_NOTICE;
	logging_init();
#ifdef HAVE_SDR
	sdr_config_init();
	/* no IQ level counters (nobody shows them, a pass over every sample);
	 * --sdr-iq-status on to have them */
	sdr_config->iq_status = 0;
#endif
	atexit(configure_exit);

	add_options();
	rc = options_command_line(argc, argv, handle_options);
	if (rc <= 0)
		return (rc < 0) ? EXIT_ERROR : 0;
	if (rc < argc) {
		fprintf(stderr, "No arguments behind the options ('%s'): the input and outputs are -i and -o.\n", argv[rc]);
		return EXIT_ERROR;
	}

	if (resolve_kind(&in, in.type_name, 1) < 0)
		return EXIT_ERROR;
	if (probe) {
		if (num_out) {
			fprintf(stderr, "--probe has no output.\n");
			return EXIT_ERROR;
		}
		return (do_probe() < 0) ? EXIT_ERROR : 0;
	}
	if (!num_out) {
		fprintf(stderr, "No output given (-o).\n");
		return EXIT_ERROR;
	}
	for (o = 0; o < num_out; o++) {
		out[o].limit = -1;
		if (num_out > 1 && (!strcmp(out[o].path, "-") || !strcmp(out[o].path, "sdr"))) {
			fprintf(stderr, "Several outputs are files only (not %s).\n", out[o].path);
			return EXIT_ERROR;
		}
		if (resolve_kind(&out[o], out_type_name, 0) < 0)
			return EXIT_ERROR;
		if (num_out > 1 && out[o].kind == EP_SDR) {
			fprintf(stderr, "Several outputs are files only (not %s).\n", out[o].path);
			return EXIT_ERROR;
		}
	}

	/* ranges: cut to their own outputs, or all folded into one */
	for (i = 0; i < num_range; i++) {
		if (range[i].placed != range[0].placed) {
			fprintf(stderr, "Either every range has its @place (folded into one output) or none (each to its own output).\n");
			return EXIT_ERROR;
		}
	}
	folded = num_range && range[0].placed;
	if (num_range && !folded) {
		if (num_out != num_range) {
			fprintf(stderr, "%d range(s), %d output(s): one -o per range (in the same order).\n", num_range, num_out);
			return EXIT_ERROR;
		}
		if (out_rate) {
			fprintf(stderr, "A range cut to its own output has its own rate: no -R.\n");
			return EXIT_ERROR;
		}
		if (out[0].kind == EP_SDR) {
			fprintf(stderr, "To the SDR the ranges are folded (<range>@<place>).\n");
			return EXIT_ERROR;
		}
	}
	if ((!num_range || folded) && num_out != 1) {
		fprintf(stderr, "%d outputs: several outputs need a range each (-x).\n", num_out);
		return EXIT_ERROR;
	}
	if (num_range) {
		if (map != MAP_AUTO && map != MAP_KEEP) {
			fprintf(stderr, "Ranges are cut from IQ: no --map.\n");
			return EXIT_ERROR;
		}
		for (o = 0; o < num_out; o++) {
			if (out[o].kind == EP_RAW && !out[o].iq) {
				fprintf(stderr, "A range is IQ: the output '%s' must be an IQ type, WAV or the SDR.\n", out[o].path);
				return EXIT_ERROR;
			}
			out[o].channels = 2;
		}
	}
	if (in.kind == EP_SDR && out[0].kind == EP_SDR) {
		fprintf(stderr, "The SDR as input and output at once is not supported.\n");
		return EXIT_ERROR;
	}
	if (in.kind == EP_SDR && in.rate) {
		fprintf(stderr, "The rate of the SDR is --sdr-samplerate, not -r.\n");
		return EXIT_ERROR;
	}
	if (out[0].kind == EP_SDR && out_rate) {
		fprintf(stderr, "The rate of the SDR is --sdr-samplerate, not -R.\n");
		return EXIT_ERROR;
	}
	if (in.kind != EP_SDR && out[0].kind != EP_SDR && frequency > 0.0) {
		fprintf(stderr, "-f is the SDR's frequency, there is no SDR.\n");
		return EXIT_ERROR;
	}
	need_iq = num_range || ep_is_iq(&out[0]);

	/* stdout as the output: the samples on a descriptor of their own, and
	 * whatever a library prints to stdout goes to stderr */
	if ((out[0].kind == EP_RAW || out[0].kind == EP_WAV) && !strcmp(out[0].path, "-")) {
		out_fd = dup(1);
		if (out_fd < 0 || dup2(2, 1) < 0) {
			fprintf(stderr, "Cannot set up stdout: %s\n", strerror(errno));
			return EXIT_ERROR;
		}
		if (out[0].kind == EP_WAV) {
			/* libwave opens it by name (a pipe: streamed), not as "-"
			 * (that is fd 1, the log now) */
			snprintf(wav_stdout, sizeof(wav_stdout), "/dev/fd/%d", out_fd);
		} else {
			out[0].fp = fdopen(out_fd, "wb");
			if (!out[0].fp) {
				fprintf(stderr, "Cannot set up stdout: %s\n", strerror(errno));
				return EXIT_ERROR;
			}
		}
	}

	signal(SIGINT, sighandler);
	signal(SIGTERM, sighandler);
	signal(SIGHUP, sighandler);
	signal(SIGPIPE, SIG_IGN);

	/* batch: the file threads wait instead of dropping or inserting samples */
	wave_set_blocking(1);

	/* input */
	switch (in.kind) {
	case EP_RAW:
		if (!in.rate) {
			fprintf(stderr, "A raw input has no rate: give it (-r).\n");
			goto exit;
		}
		if (!in.channels)
			in.channels = 1;
		if (open_raw(&in, 1) < 0)
			goto exit;
		break;
	case EP_WAV:
		if (open_wave_input(need_iq) < 0)
			goto exit;
		break;
#ifdef HAVE_SDR
	case EP_SDR:
		if (configure_sdr(0, 0) < 0)
			goto exit;
		in.rate = sdr_config->samplerate;
		break;
#endif
	default:
		goto exit;
	}
	if (need_iq && in.channels != 2) {
		fprintf(stderr, "One channel to IQ is not supported: IQ has two (I and Q).\n");
		goto exit;
	}
	/* FLAC is for audio: no IQ into it (an IQ input: its type, an SDR, or a file with a centre frequency) */
	for (o = 0; o < num_out; o++) {
		if (out[o].flac && (need_iq || ep_is_iq(&in) || in_centre > 0.0)) {
			fprintf(stderr, "'%s': FLAC is for audio; IQ: WAV/RF64, .sdriq, SigMF or raw.\n", out[o].path);
			goto exit;
		}
	}

	/* output rates and channels */
	if (out[0].kind == EP_SDR) {
#ifdef HAVE_SDR
		/* the SDR at the input's rate, unless --sdr-samplerate */
		if (configure_sdr(in.rate, 1) < 0)
			goto exit;
		out_rate = sdr_config->samplerate;
#endif
	} else if (!out_rate)
		out_rate = in.rate;
	if (num_range && !folded) {
		for (o = 0; o < num_out; o++)
			out[o].rate = range[o].rate;
	} else {
		out[0].rate = out_rate;
		/* -m <n>[,<m>]: one entry per output channel (the same as the programs' --write-channels) */
		if (map_text) {
			int m[WAVE_MAX_CHANNELS], k = wave_parse_write_map(map_text, in.channels, m);

			if (k == 1 && m[0] == WAVE_MAP_MIX && in.channels == 2)
				map = MAP_MIX;
			else if (k == 1 && m[0] != WAVE_MAP_MIX)
				map = (in.channels == 1) ? MAP_KEEP : (m[0] == 0) ? MAP_LEFT : MAP_RIGHT;
			else if (k == 2 && m[0] >= 0 && m[1] >= 0 && m[0] == m[1]) {
				map = MAP_BOTH;
				both_src = m[0];
			} else if (k == 2 && in.channels == 2 && m[0] >= 0 && m[1] >= 0) {
				map = MAP_KEEP;
				if (m[0] == 1)
					swap = !swap;
			} else {
				fprintf(stderr, "--map %s does not fit %d input channel(s) (1 or 2 out: mix, <n>, <n>,<m>).\n", map_text, in.channels);
				goto exit;
			}
			if (!out_channels && !out[0].channels)
				out_channels = k;
		}
		if (!out[0].channels) {
			if (out_channels)
				out[0].channels = out_channels;
			else if (map == MAP_MIX || map == MAP_LEFT || map == MAP_RIGHT)
				out[0].channels = 1;
			else if (map == MAP_BOTH)
				out[0].channels = 2;
			else
				out[0].channels = in.channels;
		} else if (out_channels && out_channels != out[0].channels) {
			fprintf(stderr, "%s has %d channels, not %d (-C).\n", ep_type(&out[0]), out[0].channels, out_channels);
			goto exit;
		}
	}
	mid_channels = out[0].channels;
	if (map == MAP_AUTO) {
		if (in.channels == mid_channels)
			map = MAP_KEEP;
		else if (in.channels == 2) {
			fprintf(stderr, "Two channels to one: give --map mix, left or right.\n");
			goto exit;
		} else
			map = MAP_BOTH;
	}
	if ((map == MAP_KEEP && in.channels != mid_channels)
	 || ((map == MAP_MIX || map == MAP_LEFT || map == MAP_RIGHT) && (in.channels != 2 || mid_channels != 1))
	 || (map == MAP_BOTH && ((in.channels != 1 && !map_text) || mid_channels != 2))) {
		fprintf(stderr, "--map does not fit %d channel(s) in, %d out (keep: as many; mix, left, right: 2 to 1; both: 1 to 2).\n", in.channels, mid_channels);
		goto exit;
	}
	if (swap && mid_channels != 2) {
		fprintf(stderr, "--swap needs two channels.\n");
		goto exit;
	}

	/* most input per turn: a WAV's ring holds 2 s, a blocking read or
	 * write of more than it would not return; far less */
	block = BLOCK;
	/* a quarter second in (and so out) at most */
	if (block > in.rate / 4)
		block = in.rate / 4;
#ifdef HAVE_SDR
	if (in.kind == EP_SDR) {
		if (open_sdr(0) < 0)
			goto exit;
		block = sdr_buffer_size;
	}
#endif
	if (block < 1)
		block = 1;

	/* rate conversion, its delay taken out: the first output at the
	 * filter's centre (resamp.h: output at phase + k q) */
	if (!num_range && in.rate != out_rate) {
		rc = resamp_init(&rs, in.rate, out_rate);
		if (rc < 0) {
			fprintf(stderr, "No resampler for %d -> %d Hz.\n", in.rate, out_rate);
			goto exit;
		}
		use_resamp = 1;
		resamp_align(&rs);
		LOGP(DDSP, LOGL_INFO, "Resampling %d -> %d Hz (%d / %d), %d taps per phase: delay %.3f ms taken out.\n",
		     in.rate, out_rate, rs.p, rs.q, rs.len, 1000.0 * resamp_delay(&rs) / in.rate);
	}
	max_out = (int)((long long)block * out_rate / in.rate) + 2 + (use_resamp ? resamp_max_out(&rs) : 0);
	if (max_out < block)
		max_out = block;
	for (i = 0; i < num_range; i++) {
		rc = range_init(&range[i], i, block);
		if (rc < 0)
			goto exit;
	}

	for (i = 0; i < 2; i++) {
		ibuf[i] = calloc(block, sizeof(sample_t));
		mbuf[i] = calloc(block, sizeof(sample_t));
		zbuf[i] = calloc(block, sizeof(sample_t));
		obuf[i] = calloc(max_out, sizeof(sample_t));
		if (!ibuf[i] || !mbuf[i] || !zbuf[i] || !obuf[i]) {
			fprintf(stderr, "No memory!\n");
			goto exit;
		}
	}
	if (num_range) {
		fiq = calloc(2 * (size_t)block, sizeof(*fiq));
		if (!fiq) {
			fprintf(stderr, "No memory!\n");
			goto exit;
		}
	}
	if (in.kind == EP_RAW) {
		in.raw_buf = malloc((size_t)block * in.channels * sample_raw_bytes(in.fmt.type));
		if (!in.raw_buf) {
			fprintf(stderr, "No memory!\n");
			goto exit;
		}
	}

	/* an output file that exists: refused unless --overwrite (libwave), before anything is written */
	for (o = 0; o < num_out; o++) {
		endpoint_t *ep = &out[o];

		if (ep->kind == EP_SDR || !strcmp(ep->path, "-"))
			continue;
		if (wave_output_check(ep->path, (ep->kind == EP_WAV) ? WAVE_CONT_WAV : WAVE_CONT_RAW) < 0)
			goto exit;
	}
	/* free space (libwave), before anything is written */
	if (space_check() < 0)
		goto exit;

	/* outputs */
	for (o = 0; o < num_out; o++) {
		endpoint_t *ep = &out[o];
		int most = max_out;

		if (num_range && !folded)
			most = range[o].rmax;
		switch (ep->kind) {
		case EP_RAW:
			ep->raw_buf = malloc((size_t)most * ep->channels * sample_raw_bytes(ep->fmt.type));
			if (!ep->raw_buf) {
				fprintf(stderr, "No memory!\n");
				goto exit;
			}
			if (!ep->fp && open_raw(ep, 0) < 0)
				goto exit;
			break;
		case EP_WAV: {
			wave_rec_opts_t ropts;

			memset(&ropts, 0, sizeof(ropts));
			ropts.encoding = wav_encoding;
			if (ep->flac)
				ropts.container = WAVE_CONT_FLAC;
			/* IQ: the centre (the input's, a range's its own; folded ones: none) and the start time
			 * (WAV auxi) */
			if (in_centre > 0.0 && ep->channels == 2 && !folded) {
				ropts.centre_freq = in_centre + ((num_range) ? range[o].offset : 0.0);
				ropts.start_time = in_start;
			}
			/* a whole file converted: its length known (its space checked above), no streaming estimate */
			if (input_length() > 0)
				ropts.frames = (uint64_t)out_length(input_length(), in.rate, ep->rate);
			rc = wave_create_record_opts(&ep->rec, wav_stdout[0] ? wav_stdout : ep->path, ep->rate, ep->channels, 1.0, &ropts);
			if (rc < 0) {
				fprintf(stderr, "Cannot write the WAV '%s'.\n", ep->path);
				goto exit;
			}
			ep->wave_open = 1;
			break;
		}
#ifdef HAVE_SDR
		case EP_SDR:
			if (open_sdr(1) < 0)
				goto exit;
			txq_size = sdr_buffer_size + most;
			txq[0] = calloc(txq_size, sizeof(sample_t));
			txq[1] = calloc(txq_size, sizeof(sample_t));
			if (!txq[0] || !txq[1]) {
				fprintf(stderr, "No memory!\n");
				goto exit;
			}
			break;
#endif
		default:
			goto exit;
		}
		LOGP(DDSP, LOGL_INFO, "%s (%s, %d Hz, %d channel(s)) -> %s (%s, %d Hz, %d channel(s)), gain %.1f dB\n",
		     in.path, ep_type(&in), in.rate, in.channels, ep->path, ep_type(ep), ep->rate, ep->channels, gain_db);
	}

#ifdef HAVE_SDR
	if (sdr) {
		if (sdr_control_add(sdr) < 0)
			fprintf(stderr, "The SDR is not on the control socket.\n");
		control_start("osmoconvert", PACKAGE_VERSION, control_where_asked);
	}
#endif
	gain = pow(10.0, gain_db / 20.0);
	while (!quit) {
		n = read_input(ibuf, block);
		if (n == -1)
			break;
		if (n < -1)
			goto exit;
		if (n == 0)
			continue;
		count_in += n;
		/* channels, swap and gain */
		src0 = swap ? ibuf[1] : ibuf[0];
		src1 = swap ? ibuf[0] : ibuf[1];
		for (i = 0; i < n; i++) {
			switch (map) {
			case MAP_MIX:
				mbuf[0][i] = (ibuf[0][i] + ibuf[1][i]) * 0.5 * gain;
				break;
			case MAP_LEFT:
				mbuf[0][i] = ibuf[0][i] * gain;
				break;
			case MAP_RIGHT:
				mbuf[0][i] = ibuf[1][i] * gain;
				break;
			case MAP_BOTH:
				mbuf[0][i] = mbuf[1][i] = ibuf[both_src][i] * gain;
				break;
			default:
				mbuf[0][i] = src0[i] * gain;
				if (in.channels == 2)
					mbuf[1][i] = src1[i] * gain;
			}
		}
		if (process_block(mbuf, n) < 0)
			goto exit;
	}

	/* the end: zeros through the filters until every output has its
	 * length (input samples * its rate / the input's), no more */
	if (!quit) {
		long long blocks = 0, most_blocks;
		int lowest = in.rate, short_out;

		for (o = 0; o < num_out; o++) {
			out[o].limit = out_length(count_in, in.rate, out[o].rate);
			if (out[o].rate < lowest)
				lowest = out[o].rate;
			if (out[o].made > out[o].limit)
				LOGP(DDSP, LOGL_ERROR, "%s: %lld samples made before the end, more than its length %lld, please fix!\n", out[o].path, out[o].made, out[o].limit);
		}
		/* a filter's delay is far below DELAY_OUT samples of its output */
		most_blocks = 4 + (long long)DELAY_OUT * 2 * in.rate / lowest / block;
		do {
			short_out = 0;
			for (o = 0; o < num_out; o++)
				if (out[o].made < out[o].limit)
					short_out = 1;
			if (!short_out || quit)
				break;
			if (++blocks > most_blocks) {
				fprintf(stderr, "The end does not flush, please fix!\n");
				goto exit;
			}
			if (process_block(zbuf, block) < 0)
				goto exit;
		} while (1);
	}
#ifdef HAVE_SDR
	if (out[0].kind == EP_SDR)
		sdr_drain();
#endif
	ret = 0;
	/* a file cut short: libwave gives what is there */
	if (in.kind == EP_WAV && in.eof && in.wave_frames >= 0 && count_in < in.wave_frames) {
		LOGP(DWAVE, LOGL_ERROR, "The WAV '%s' ends after %lld of the %lld samples its header gives.\n", in.path, count_in, in.wave_frames);
		ret = EXIT_ERROR;
	}

exit:
#ifdef HAVE_SDR
	if (sdr) {
		if (sdr_rx_overflow)
			rx_overflows++;
		control_exit_code(ret);
		control_stop();
		sdr_control_remove();
		sdr_close(sdr);
		sdr = NULL;
	}
#endif
	if (in.wave_open)
		wave_destroy_playback(&in.play);
	if (in.fp && in.fp != stdin)
		fclose(in.fp);
	for (o = 0; o < num_out; o++) {
		if (out[o].wave_open) {
			uint64_t dropped = 0;
			int status;

			wave_destroy_record(&out[o].rec);
			/* libwave's state of the recording (also after destroy) */
			status = wave_rec_status(&out[o].rec, &dropped);
			if (status == -EIO) {
				fprintf(stderr, "The WAV '%s' is incomplete (a write failed).\n", out[o].path);
				ret = EXIT_ERROR;
			} else if (status == -ENOSPC) {
				fprintf(stderr, "The WAV '%s' stopped on a full disk.\n", out[o].path);
				ret = EXIT_ERROR;
			} else if (status < 0) {
				fprintf(stderr, "The WAV '%s' failed (%s).\n", out[o].path, strerror(-status));
				ret = EXIT_ERROR;
			} else if (dropped && !ret) {
				fprintf(stderr, "The WAV '%s' lost %llu samples.\n", out[o].path, (unsigned long long)dropped);
				ret = EXIT_LOST;
			}
		}
		if (out[o].fp && fclose(out[o].fp) && errno != EPIPE && !ret) {
			fprintf(stderr, "Write error on '%s': %s\n", out[o].path, strerror(errno));
			ret = EXIT_ERROR;
		}
		LOGP(DDSP, LOGL_INFO, "%s: %lld samples in, %lld out.\n", out[o].path, count_in, out[o].made);
	}
	if (use_resamp)
		resamp_exit(&rs);
	for (i = 0; i < num_range; i++)
		range_exit(&range[i]);

	if (count_clipped)
		LOGP(DDSP, LOGL_NOTICE, "%lld value(s) clipped at full scale.\n", count_clipped);
#ifdef HAVE_SDR
	if (in.kind == EP_SDR || out[0].kind == EP_SDR) {
		int fatal = sdr_fatal();

		if (in.kind == EP_SDR)
			LOGP(DSDR, rx_overflows ? LOGL_ERROR : LOGL_INFO, "SDR RX overflows seen: %ld (best effort: libsdr has no counter).\n", rx_overflows);
		else
			LOGP(DSDR, LOGL_INFO, "SDR TX underruns: not known (libsdr only logs them).\n");
		if (fatal) {
			LOGP(DSDR, LOGL_ERROR, "SDR TX transport broken.\n");
			if (ret != EXIT_ERROR)
				ret = fatal;
		} else if (rx_overflows && !ret)
			ret = EXIT_LOST;
	}
#endif

	for (i = 0; i < 2; i++) {
		free(ibuf[i]);
		free(mbuf[i]);
		free(zbuf[i]);
		free(obuf[i]);
#ifdef HAVE_SDR
		free(txq[i]);
#endif
	}
	free(fiq);
	free(in.raw_buf);
	for (o = 0; o < num_out; o++)
		free(out[o].raw_buf);
#ifdef HAVE_SDR
	free(sdr_iq);
#endif
	options_free();

	return ret;
}
