/* libwave internals, shared by wave.c, wave_sdriq.c and wave_sigmf.c */

#include "../libsample/sample_raw.h"

#define WAVE_FRAMES_UNKNOWN	UINT64_MAX	/* streamed file: read to EOF */

#define WAVE_POLL_US		10000	/* thread poll in real time */
#define WAVE_POLL_US_BLOCKING	200	/* thread poll and wait in batch */

/* rings: 2 s of the file's bytes (audio and IQ at MS/s alike), at most this */
#define WAVE_RING_SECONDS	2
#define WAVE_RING_MAX		(512 << 20)
#define WAVE_RING_MIN		4096

extern volatile int wave_blocking;
extern int wave_skip_bad_default;	/* --read-skip-bad */
extern char *wave_read_channels_default;	/* --read-channels: the map of every audio file read */
extern const char *wave_container_name[];
int wave_ring_size(int samplerate, int frame);

enum wave_container {
	WAVE_C_RIFF,
	WAVE_C_RIFX,
	WAVE_C_RF64,
	WAVE_C_BW64,
	WAVE_C_AIFF,
	WAVE_C_AIFC,
	WAVE_C_RAW,
	WAVE_C_SDRIQ,
	WAVE_C_SIGMF,
	WAVE_C_FLAC,
};

/* FLAC holds audio only: I/Q (the IQ file device, IQ recordings) refused */
#define WAVE_FLAC_AUDIO_ONLY	"FLAC is for audio; IQ: WAV/RF64, .sdriq, SigMF or raw."

/* how the bytes of a file are decoded */
struct wave_format {
	enum wave_container container;
	char		compression[5];	/* AIFC */
	int		extensible;	/* WAVE_FORMAT_EXTENSIBLE */
	enum wave_encoding encoding;
	int		big;		/* samples big endian */
	int		bytes;		/* bytes of one sample of one channel */
	int		channels;
	int		frame;		/* bytes of all channels */
	int		samplerate;
	uint64_t	frames;		/* or WAVE_FRAMES_UNKNOWN */
	double		centre_freq;	/* Hz, 0 if not known (auxi, .sdriq, SigMF) */
	double		start_time;	/* seconds since 1970 (UTC), 0 if not known */
	sample_raw_t	raw;		/* how the samples decode (libsample) */
	uint8_t		head[12];	/* parse_file(): the first bytes (a FLAC file: 1 is returned) */
	int		bits;		/* FLAC: the file's bits per sample */
};

/* a headerless file: what its samples are */
struct wave_raw_in {
	sample_raw_t	raw;
	int		samplerate;
	int		channels;
};

void wave_raw_of(sample_raw_t *raw, enum wave_encoding e, int big);
enum wave_encoding wave_encoding_of(enum sample_raw_type t);

static inline uint16_t get16(const uint8_t *p, int big)
{
	return (big) ? ((p[0] << 8) | p[1]) : (p[0] | (p[1] << 8));
}

static inline uint32_t get32(const uint8_t *p, int big)
{
	if (big)
		return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
	return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t get64(const uint8_t *p, int big)
{
	if (big)
		return ((uint64_t)get32(p, 1) << 32) | get32(p + 4, 1);
	return get32(p, 0) | ((uint64_t)get32(p + 4, 0) << 32);
}

static inline void put16(uint8_t *p, uint16_t v, int big)
{
	if (big) {
		p[0] = v >> 8;
		p[1] = v;
	} else {
		p[0] = v;
		p[1] = v >> 8;
	}
}

static inline void put32(uint8_t *p, uint32_t v, int big)
{
	if (big) {
		put16(p, v >> 16, 1);
		put16(p + 2, v, 1);
	} else {
		put16(p, v, 0);
		put16(p + 2, v >> 16, 0);
	}
}

static inline void put64(uint8_t *p, uint64_t v, int big)
{
	if (big) {
		put32(p, v >> 32, 1);
		put32(p + 4, v, 1);
	} else {
		put32(p, v, 0);
		put32(p + 4, v >> 32, 0);
	}
}

/* wave_space.c: the recordings running per filesystem, their rates summed for the estimate */
void wave_space_register(const void *rec, dev_t dev, double bytes_per_s);
/* --overwrite given (wave_rec.c) */
int wave_overwrite_is_on(void);
void wave_space_unregister(const void *rec);
double wave_space_rate(dev_t dev);

/* bytes from the file position to the end, WAVE_FRAMES_UNKNOWN if not a regular file */
uint64_t wave_file_rest(FILE *fp);

/* wave_sdriq.c: SDRangel .sdriq, 32 byte header (rate, centre frequency, start ms, sample size, CRC-32) */
#define SDRIQ_HEADER	32
int sdriq_check(const uint8_t *h);
int sdriq_parse(FILE *fp, const uint8_t *h, struct wave_format *f);
void sdriq_header(uint8_t *h, int samplerate, double centre_freq, double start_time, int bits);

/* wave_sigmf.c: SigMF, .sigmf-meta (JSON) + .sigmf-data */
int sigmf_name(const char *filename);
int sigmf_names(const char *filename, char *meta, char *data, size_t size);
FILE *sigmf_open(const char *filename, struct wave_format *f, int *rc_p);
int sigmf_write_meta(const char *meta, enum wave_encoding encoding, int big, int complex, int channels, int samplerate, double centre_freq, double start_time);