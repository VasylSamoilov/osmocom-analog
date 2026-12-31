
#include <sys/types.h>	/* dev_t */

/* sample encodings of a file (the bytes decode and encode with libsample's sample_raw) */
enum wave_encoding {
	WAVE_ENC_NONE = 0,
	WAVE_ENC_PCM_U8,	/* unsigned 8 bit */
	WAVE_ENC_PCM_S8,	/* signed 8 bit (AIFF) */
	WAVE_ENC_PCM_16,	/* signed 16 bit */
	WAVE_ENC_PCM_24,	/* signed 24 bit */
	WAVE_ENC_PCM_32,	/* signed 32 bit */
	WAVE_ENC_FLOAT_32,	/* IEEE float */
	WAVE_ENC_FLOAT_64,	/* IEEE double */
	WAVE_ENC_ALAW,		/* G.711 A-law */
	WAVE_ENC_ULAW,		/* G.711 mu-law */
	WAVE_ENC_PCM_24IN32,	/* signed 24 bit in 32 (SDRangel .sdriq) */
};

/* containers to write */
enum wave_container_type {
	WAVE_CONT_WAV = 0,	/* WAV, RF64 past 4 GB */
	WAVE_CONT_RAW,		/* no header: the samples as raw (sample_raw_t) gives */
	WAVE_CONT_SDRIQ,	/* SDRangel .sdriq: 2 channels, 16 bit or 24 bit (in 32) */
	WAVE_CONT_SIGMF,	/* SigMF: <name>.sigmf-meta and <name>.sigmf-data */
	WAVE_CONT_FLAC,		/* FLAC (libFLAC loaded at run time): 16 or 24 bit, 1..8 channels */
};

#define WAVE_MAX_CHANNELS	64
#define WAVE_MAP_MIX		-1	/* map entry: average of all file channels */
#define WAVE_SEGMENTS		64	/* files queued (being played, read, opened in advance) */

struct sample_raw;		/* libsample/sample_raw.h */
struct wave_rec_priv;

typedef struct wave_rec {
	FILE		*fp;
	int		channels;
	double		max_deviation;
	int		samplerate;
	uint64_t	written;	/* how much samples written */
	/* thread stuff */
	pthread_t	tid;		/* file io thread id */
	int		finish;		/* indicates end of thread */
	uint8_t		*buffer;	/* buffer to store sample data */
	int		buffer_size;	/* size of buffer in bytes */
	int		buffer_readp;	/* read pointer to next byte in buffer */
	int		buffer_writep;	/* write pointer to next byte in buffer */
	/* format */
	enum wave_encoding encoding;
	int		bytes;		/* bytes per sample of one channel */
	int		stream;		/* pipe or other non-seekable file: sizes 0xFFFFFFFF, no seek back */
	int		trailer;	/* empty 'cue ' and 'LIST' after the data (as wave_create_record always wrote) */
	int		fact;		/* 'fact' chunk (not PCM) */
	uint64_t	overflows;	/* samples dropped (buffer full), logged when written */
	uint64_t	data_bytes;	/* bytes the thread has written to the file */
	int		error;		/* -ENOSPC or -EIO of a failed write, valid when the thread has ended with one */
	struct wave_rec_priv *priv;	/* container, sample coding, metadata */
} wave_rec_t;

/* record options (all zero = as wave_create_record(): WAV, PCM 16 bit) */
typedef struct wave_rec_opts {
	enum wave_container_type container;
	enum wave_encoding encoding;	/* WAVE_ENC_PCM_16 (default), _PCM_U8, _PCM_S8 (not WAV), _PCM_24, _PCM_24IN32 (.sdriq),
					 * _PCM_32, _FLOAT_32, _FLOAT_64, _ALAW, _ULAW */
	int		big;		/* raw, SigMF: big endian samples */
	const struct sample_raw *raw;	/* raw: the samples (type, offset, scale, byte order); replaces encoding/big */
	int		iq;		/* SigMF: complex (the channels I/Q pairs) */
	double		centre_freq;	/* Hz, 0 = not known (WAV: then no 'auxi' chunk) */
	double		start_time;	/* seconds since 1970 (UTC), 0 = now */
	uint64_t	frames;		/* the recording's length if known (a whole file converted; its space checked
					 * before: no streaming estimate), 0 = not known */
	int		may_fail;	/* a full disk or a write error ends this recording, not the program */
	int		map_n;		/* a channel map: the file's channels (0: none; --write-channels then, not
					 * for iq), each from map[]: a caller channel (0..) or WAVE_MAP_MIX */
	int		map[WAVE_MAX_CHANNELS];
} wave_rec_opts_t;

/* playback options (all zero = as wave_create_playback()) */
typedef struct wave_play_opts {
	int		map_set;	/* use map[] */
	int		map[WAVE_MAX_CHANNELS]; /* caller channel c <- file channel map[c] (0..) or WAVE_MAP_MIX */
	int		loop;		/* play the file again and again without a gap */
	int		iq;		/* I/Q: a file must have 2 channels (no mono to both) */
	int		skip_bad;	/* a list: a bad entry is left out (logged with its gap) instead of ending the stream */
	int		block;		/* wave_read() waits for the data, as wave_set_blocking() does, for this reader only */
	/* a headerless file (or "-" = stdin) of raw samples, if raw is set */
	const struct sample_raw *raw;
	int		raw_samplerate;	/* 0: *samplerate_p */
	int		raw_channels;	/* 0: *channels_p */
} wave_play_opts_t;

struct wave_play_priv;

typedef struct wave_play {
	FILE		*fp;		/* not NULL while open (the first file, open until destroyed) */
	int		channels;
	double		max_deviation;
	uint32_t	left;		/* how much samples left (current file; at most UINT32_MAX, also while not known) */
	/* thread stuff */
	pthread_t	tid;		/* file io thread id */
	int		finish;		/* indicates end of thread */
	uint8_t		*buffer;	/* buffer to store the file's bytes */
	int		buffer_size;	/* size of buffer in bytes */
	int		buffer_readp;	/* read pointer to next byte in buffer */
	int		buffer_writep;	/* write pointer to next byte in buffer */
	struct wave_play_priv *priv;	/* format, files read in advance */
} wave_play_t;

/* Blocking: a write waits for room and a read waits for the data instead of
 * dropping samples or returning silence (batch runs, paced by the CPU). */
void wave_set_blocking(int on);
/* WAV, PCM 16 bit. Every WAV written has a JUNK chunk reserved: past 4 GB it becomes 'ds64' of an
 * RF64 file (EBU Tech 3306). A pipe or other non-seekable file gets sizes 0xFFFFFFFF (streamed). */
int wave_create_record(wave_rec_t *rec, const char *filename, int samplerate, int channels, double max_deviation);
/* the same in other containers and encodings; filename "-" is stdout (not SigMF) */
int wave_create_record_opts(wave_rec_t *rec, const char *filename, int samplerate, int channels, double max_deviation, const wave_rec_opts_t *opts);
/* encoding by name: "u8", "s8", "s16", "s24", "s24in32", "s32", "f32", "f64", "alaw", "ulaw"; WAVE_ENC_NONE if unknown */
enum wave_encoding wave_parse_encoding(const char *name);
const char *wave_encoding_name(enum wave_encoding e);
int wave_encoding_bytes(enum wave_encoding e);
/* container by the file name: .sdriq, .sigmf-meta/.sigmf-data/.sigmf, else WAV */
enum wave_container_type wave_container_of_name(const char *filename);
/* Rotation: the recording goes on in a new file, switched by the file thread at an exact sample (nothing lost
 * or doubled, the caller never waits); the old file is finished (sizes, RF64, auxi stop time).
 * File names: with splitting on at the start (wave_rec_set_split_defaults()), the name is a template for
 * every file, the first one too: strftime codes (time of the file's first sample, local) and %n (its number,
 * 1 = the first); without % "-%n" goes before the extension. Such files never overwrite one (-1, -2 ...
 * added). Without splitting the name is the file's (overwritten as always); a later split, wave_rec_next()
 * or SIGHUP takes the next names from the template (rec-2.wav ...). A pipe/stdout recording is never split.
 * next: the next file now (at the end of the samples written so far) or at the recording's frame at_frame;
 * filename NULL: by the pattern. */
int wave_rec_next(wave_rec_t *rec, const char *filename, uint64_t at_frame);
/* split by time (seconds, 0 = not) and/or size (bytes of samples, 0 = not); align: files start at multiples of
 * seconds on the clock; pattern NULL: as derived from the name */
int wave_rec_split(wave_rec_t *rec, const char *pattern, double seconds, uint64_t bytes, int align);
/* the same for every recording created after it (the --rec-split-* options) */
void wave_rec_set_split_defaults(double seconds, uint64_t bytes, int align);
/* the centre frequency (Hz) of the files that start from now on; the one being written keeps its own */
void wave_rec_set_centre(wave_rec_t *rec, double centre_freq);
/* every recording: a new file at its next block (SIGHUP; async signal safe) */
void wave_rec_rotate_all(void);
/* sizes: k, M, G, T = 1000 based, Ki, Mi, Gi, Ti = 1024 based (as GNU coreutils), decimals allowed (3.5Gi);
 * durations: seconds, or with s, m, h (5m) */
int wave_parse_size(const char *text, uint64_t *bytes);
int wave_parse_duration(const char *text, double *seconds);
/* the shared options of the apps: --rec-split-time <time>, --rec-split-size <size>, --rec-split-align */
enum { WAVE_REC_OPT_SPLIT_TIME, WAVE_REC_OPT_SPLIT_SIZE, WAVE_REC_OPT_SPLIT_ALIGN, WAVE_REC_OPT_NO_SPACE_CHECK, WAVE_REC_OPT_READ_SKIP_BAD,
	WAVE_REC_OPT_OVERWRITE, WAVE_REC_OPT_READ_CHANNELS, WAVE_REC_OPT_WRITE_CHANNELS };
/* a record channel map: each file channel from "mix" (all channels mixed) or "<n>" (channel n, 1 based, of
 * channels), comma separated; into map[] (WAVE_MAP_MIX or 0 based); the number of file channels or -EINVAL */
int wave_parse_write_map(const char *text, int channels, int *map);
/* an output file (SigMF: its -meta and -data) that exists: -EEXIST, logged ("give --overwrite"), unless
 * --overwrite; stdout ("-"), pipes, FIFOs and devices are no files to lose: 0 */
int wave_output_check(const char *filename, enum wave_container_type container);
int wave_rec_option(int which, const char *arg);
void wave_rec_print_help(void);
/* Reading: a file name may be a list of files, read as one stream without gaps (the next ones opened in advance,
 * as the stream goes on: memory bounded for any list; each logged as it starts): several names one per line
 * (an option given more than once: wave_name_append()), a glob pattern (* ? [, quoted for the shell) that is no
 * existing file (the matches, sorted), a .m3u or .m3u8 file, "@<file>" or "@-" (the names from stdin) - one
 * name per line, '#' lines and empty lines left out, relative names relative to the list's folder. A file with
 * another rate or number of channels, or that cannot be read, ends the stream there (logged); with skip_bad
 * (--read-skip-bad) it is left out, logged with the gap it leaves. */
int wave_create_playback(wave_play_t *play, const char *filename, int *samplerate_p, int *channels_p, double max_deviation);
/* names: the names so far (NULL: none, malloc'ed) and one more, one per line; the result replaces names */
char *wave_name_append(char *names, const char *name);
/* A reading option (argv[argi]) given more than once: within one source (the same argv: the config file or
 * the command line) the names add up to a list, a new source replaces them (the command line the config
 * file's). *source: where the names are from (NULL: not set yet, or inherited: replaced); a copy of the
 * variable (radio's station from the defaults) sets its *source to NULL, so it never grows a shared string */
const char *wave_name_option(const char *names, char **argv, int argi, char ***source);
/* 1 if the name is a list (see above) */
int wave_name_is_list(const char *name);
/* the name of a list's first file (not of "@-": stdin is read once); 0 or -errno */
int wave_list_first(const char *name, char *first, size_t size);
/* What an SDR program's IQ recording name tells (SDR#, HDSDR, SDR++, GQRX, exact patterns only): the centre
 * frequency (Hz), the rate (S/s, GQRX) and the raw sample type ("cf32", GQRX); 0 / "" for what it does not
 * tell. 1 if the name is one of them, else 0. */
int wave_iq_name_info(const char *name, double *centre, int *rate, char *type, size_t type_size);
/* WAV (RIFF, RIFX, RF64, BW64, 'auxi' centre frequency), AIFF/AIFC, SDRangel .sdriq, SigMF (the -meta, the -data
 * or the base name), or headerless (opts->raw); channels mapped by opts (NULL = default: same number of channels,
 * or a mono file to all of the caller's channels) */
int wave_create_playback_opts(wave_play_t *play, const char *filename, int *samplerate_p, int *channels_p, double max_deviation, const wave_play_opts_t *opts);
/* parse a channel map: "mix", "<n>" (file channel n to all) or "<n>,<m>,..." (one per caller channel), 1 based */
int wave_parse_channel_map(wave_play_opts_t *opts, const char *text, int channels);
/* Open and check the file played after the current one(s) ends, without a gap. Same rate and channels
 * needed (else refused). The file's samples follow in 'left' when the current one ends. */
int wave_set_next(wave_play_t *play, const char *filename);
/* loop: the last file again and again, each copy opened in advance (off: a copy already opened still plays);
 * a list: the whole list again from the top at its end, gapless (a glob or .m3u read again as it is then;
 * a list from stdin, @-, is read once: refused with a notice); a list that stopped on an error does not loop */
void wave_set_loop(wave_play_t *play, int on);
/* why the playback is where it is: 0 playing (more to read, a loop, a list going on), 1 ended normally (the
 * last file read; skipped bad entries of --read-skip-bad count as normal), -errno ended on an error (a bad
 * list entry without --read-skip-bad, a read error, a loop's file that cannot be opened again) */
int wave_play_status(wave_play_t *play);
/* number of files opened in advance that are not being played yet */
int wave_next_pending(wave_play_t *play);
/* the file being played */
typedef struct wave_info {
	char		container[32];	/* "RIFF WAVE", "RF64 WAVE", "AIFC 'sowt'", "SigMF", "raw" ... */
	enum wave_encoding encoding;
	const char	*encoding_name;
	int		big;		/* samples big endian */
	int		samplerate;
	int		channels;	/* of the file */
	int64_t		frames;		/* samples per channel, -1 if not known (streamed) */
	int64_t		left;		/* samples left, -1 if not known */
	double		centre_freq;	/* Hz, 0 if not known */
	double		start_time;	/* seconds since 1970 (UTC), 0 if not known */
} wave_info_t;
int wave_get_info(wave_play_t *play, wave_info_t *info);
/*
 * Free space. A check before writing, grouped per filesystem, and an estimate of how long it lasts while
 * recording (the rates of all recordings on one filesystem summed). --no-space-check turns both off (a
 * compressing or network filesystem); an actual full disk or write error still ends the program.
 */
#define WAVE_SPACE_MARGIN	(64ULL << 20)	/* kept free: refused below it, a recording stops below it */
typedef struct wave_space_req {
	const char	*path;		/* file to write; a new file: its folder is checked; "-" or a pipe: not known */
	uint64_t	bytes;		/* total size with the container overhead, 0 = not known (streaming) */
	double		bytes_per_s;	/* for the estimate of how long it lasts */
} wave_space_req_t;
/* logs "<needed> needed, <free> free on <mount>" (known sizes) or "<free> free on <mount>, lasts ~h:mm at
 * <rate> MB/s" (streaming) per filesystem; -ENOSPC if one has less than needed + WAVE_SPACE_MARGIN; 0 if off */
int wave_space_check(const wave_space_req_t *req, int n);
/* bytes besides the samples: WAV (RIFF, JUNK/ds64, fmt, fact, auxi if centre_freq, pad, legacy: the empty
 * chunks after the data), .sdriq 32, SigMF its .sigmf-meta (at most 1024), raw 0 */
uint64_t wave_container_overhead(enum wave_container_type container, enum wave_encoding encoding, int channels, double centre_freq, uint64_t data_bytes, int legacy);
/* free bytes, filesystem and mount point of where path is (or will be); -ENOTSUP: stdout or a pipe.
 * Test hook: the environment variable WAVE_TEST_FREE=<size> gives the free space. */
int wave_space_free(const char *path, uint64_t *free_bytes, dev_t *dev, char *mount, size_t mount_size);
void wave_space_estimate_log(int level, const char *mount, uint64_t free_bytes, double bytes_per_s);
/* "12.3 GB": 1000 based, as wave_parse_size() */
const char *wave_space_text(char *buf, size_t size, uint64_t bytes);
/* on (default) / off (--no-space-check) */
void wave_space_check_set(int on);
int wave_space_check_is_on(void);

/* A failed recording (full disk, write error) is critical: fn is called once from the file thread (as a
 * signal handler: only set the main loop's quit flag); the program shuts down normally and its exit status
 * is made 1 at exit (atexit). The file is finished as far as it was written. */
void wave_set_fatal_handler(void (*fn)(int error));
/* 0, or the first failure: -ENOSPC (disk full), -EIO (write error) */
int wave_fatal_error(void);
/* a recording's state, while it runs or after wave_destroy_record(): 0 ok, -EIO a write failed (the file
 * is incomplete), -ENOSPC stopped on a full disk (the file is finished); dropped: samples lost (buffer full) */
int wave_rec_status(const wave_rec_t *rec, uint64_t *dropped);
int wave_read(wave_play_t *play, sample_t **samples, int length);
int wave_write(wave_rec_t *rec, sample_t **samples, int length);
void wave_destroy_record(wave_rec_t *rec);
void wave_destroy_playback(wave_play_t *play);

