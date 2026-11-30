/* FLAC (libFLAC, loaded at run time) as a stream of PCM bytes (libwave internal) */

struct wave_flac_info {
	int		samplerate, channels;
	int		bits;		/* of the file */
	int		bytes;		/* of the PCM given: 2, 3 or 4 (left justified) */
	uint64_t	frames;		/* 0: not known */};

/* the highest sample rate FLAC holds (STREAMINFO: 20 bit; libFLAC 1.4) */
#define WAVE_FLAC_MAX_RATE	1048575

/* the file starts with "fLaC" */
int wave_flac_magic(const uint8_t *hdr);
/* a stream of little endian PCM of the FLAC file fp (its first prefix_len bytes already read: prefix); owns
 * fp (closed with it); NULL: not FLAC, damaged, or no libFLAC (logged) */
FILE *wave_flac_open_read(FILE *fp, const uint8_t *prefix, int prefix_len, struct wave_flac_info *info);
/* libFLAC loaded and the format one FLAC holds (logged if not): 0, else -errno */
int wave_flac_check_write(int channels, int bits, int samplerate);
/* a stream taking little endian PCM (16 or 24 bit, interleaved) written as FLAC into fp (owned once this
 * returns a stream: closed with it, else the caller's; the header's sample count and MD5 when it closes, if fp
 * can seek); frames: the length if known, else 0 */
FILE *wave_flac_open_write(FILE *fp, int channels, int bits, int samplerate, uint64_t frames);
/* fp is a FLAC stream (and its file a regular one: *regular) */
int wave_flac_stream(const FILE *fp, int *regular);
/* the fd of the file behind a FLAC stream, -1 if none (stdin, stdout) or not a FLAC stream */
int wave_flac_fileno(const FILE *fp);
