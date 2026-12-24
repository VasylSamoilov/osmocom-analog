/* A stream of samples in shared memory: one writer, any number of readers
 *
 * The memory is a header page and a ring of frames; a frame is one float per channel, interleaved.
 * Frames are counted from 0 at the start of the stream, frame n is at place n modulo the size. The
 * writer never waits and never reads the memory. A reader that is too slow loses the oldest frames
 * and knows how many. The time of a frame is its number divided by the rate.
 */

#ifndef STREAM_H
#define STREAM_H

#include <stdint.h>
#include <stddef.h>

#define STREAM_MAGIC		0x4d525453	/* "STRM" */
#define STREAM_VERSION		1
#define STREAM_HEADER_BYTES	4096		/* the frames start here */

typedef struct stream_header {
	uint32_t		magic, version;
	uint32_t		channels;	/* floats of a frame */
	uint32_t		rate;		/* frames per second */
	uint64_t		size;		/* frames of the ring */
	_Atomic uint64_t	begun;		/* frames written, with those being written now */
	_Atomic uint64_t	written;	/* frames that are complete */
} stream_header_t;

typedef struct stream_writer {
	stream_header_t	*header;
	float		*frames;
	size_t		bytes;
	uint64_t	size, count;
	int		channels;
	int		fd;		/* for the readers, read only; closed by stream_writer_close() */
} stream_writer_t;

/* A ring for so many seconds, at least 1024 frames and at most 16 MiB. 0 or -errno */
int stream_writer_open(stream_writer_t *w, int channels, int rate, double seconds);
void stream_writer_close(stream_writer_t *w);
void stream_write(stream_writer_t *w, const float *frames, size_t n);

typedef struct stream_reader {
	const stream_header_t	*header;
	const float		*frames;
	size_t			bytes;
	uint64_t		size, count;	/* count: the next frame to read */
	uint64_t		lost;		/* frames */
	int			channels, rate;
} stream_reader_t;

/* The descriptor may be closed afterwards. Reading starts at the newest frame. 0, or -EPROTO: no
 * stream of this version, or -errno */
int stream_reader_open(stream_reader_t *r, int fd);
void stream_reader_close(stream_reader_t *r);
/* Up to max frames that are there, 0: none now; lost counts those that were overwritten before */
size_t stream_read(stream_reader_t *r, float *frames, size_t max);

/* Before each part of a stream over TCP, all in the byte order of the program's computer; the frames follow, with one float per channel */
typedef struct stream_chunk {
	uint64_t	number;		/* of its first frame; more than expected: frames are lost */
	uint32_t	frames;
	uint32_t	bytes;		/* that follow */
} stream_chunk_t;

#endif /* STREAM_H */
