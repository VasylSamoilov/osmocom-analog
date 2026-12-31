/* A stream of samples in shared memory (stream.h) */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stdatomic.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include "stream.h"

#define MIN_FRAMES	1024
#define MAX_BYTES	(16 << 20)

#ifndef F_SEAL_FUTURE_WRITE
#define F_SEAL_FUTURE_WRITE	0x0010
#endif

/* The frames of a ring for so many seconds */
static uint64_t ring_size(int channels, int rate, double seconds)
{
	const uint64_t most = MAX_BYTES / (channels * sizeof(float));
	const uint64_t size = (seconds * rate > MIN_FRAMES) ? (uint64_t)(seconds * rate) : MIN_FRAMES;

	return (size < most) ? size : most;
}

/* A descriptor of new memory or -errno */
static int make_memory(size_t bytes)
{
	int fd = memfd_create("stream", MFD_CLOEXEC | MFD_ALLOW_SEALING), rc;

	if (fd < 0)
		return -errno;
	if (ftruncate(fd, bytes) < 0) {
		rc = -errno;
		close(fd);
		return rc;
	}
	return fd;
}

int stream_writer_open(stream_writer_t *w, int channels, int rate, double seconds)
{
	char path[40];
	void *memory;
	int fd, rc;

	memset(w, 0, sizeof(*w));
	w->fd = -1;
	if (channels < 1 || rate < 1)
		return -EINVAL;
	w->size = ring_size(channels, rate, seconds);
	w->channels = channels;
	w->bytes = STREAM_HEADER_BYTES + w->size * channels * sizeof(float);
	fd = make_memory(w->bytes);
	if (fd < 0)
		return fd;
	memory = mmap(NULL, w->bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
	if (memory == MAP_FAILED) {
		rc = -errno;
		close(fd);
		return rc;
	}
	/* a reader can neither change the size nor write; the last seal is of Linux 5.1 */
	fcntl(fd, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW);
	fcntl(fd, F_ADD_SEALS, F_SEAL_FUTURE_WRITE);
	snprintf(path, sizeof(path), "/proc/self/fd/%d", fd);
	w->fd = open(path, O_RDONLY | O_CLOEXEC);
	rc = (w->fd < 0) ? -errno : 0;
	close(fd);
	if (rc < 0) {
		munmap(memory, w->bytes);
		return rc;
	}
	w->header = memory;
	w->frames = (float *)((char *)memory + STREAM_HEADER_BYTES);
	w->header->version = STREAM_VERSION;
	w->header->channels = channels;
	w->header->rate = rate;
	w->header->size = w->size;
	w->header->magic = STREAM_MAGIC;
	return 0;
}

void stream_writer_close(stream_writer_t *w)
{
	if (!w->header)
		return;
	munmap(w->header, w->bytes);
	if (w->fd >= 0)
		close(w->fd);
	memset(w, 0, sizeof(*w));
	w->fd = -1;
}

void stream_write(stream_writer_t *w, const float *frames, size_t n)
{
	size_t at, part;

	if (!w->header || !n)
		return;
	atomic_store_explicit(&w->header->begun, w->count + n, memory_order_relaxed);
	atomic_thread_fence(memory_order_release);
	if (n > w->size) {
		frames += (n - w->size) * w->channels;
		w->count += n - w->size;
		n = w->size;
	}
	at = w->count % w->size;
	part = (n < w->size - at) ? n : w->size - at;
	memcpy(w->frames + at * w->channels, frames, part * w->channels * sizeof(float));
	memcpy(w->frames, frames + part * w->channels, (n - part) * w->channels * sizeof(float));
	w->count += n;
	atomic_store_explicit(&w->header->written, w->count, memory_order_release);
}

/* The memory of a stream that the program has made; mapped is left as it is when it fails. 0, -EPROTO or -errno */
static int map_stream(int fd, int prot, void **mapped, size_t *bytes)
{
	const stream_header_t *h;
	struct stat st;
	void *memory;

	if (fstat(fd, &st) < 0)
		return -errno;
	if (st.st_size <= STREAM_HEADER_BYTES)
		return -EPROTO;
	memory = mmap(NULL, st.st_size, prot, MAP_SHARED, fd, 0);
	if (memory == MAP_FAILED)
		return -errno;
	h = memory;
	if (h->magic != STREAM_MAGIC || h->version != STREAM_VERSION || !h->channels || !h->size
	 || h->size > (st.st_size - STREAM_HEADER_BYTES) / sizeof(float) / h->channels) {
		munmap(memory, st.st_size);
		return -EPROTO;
	}
	*mapped = memory;
	*bytes = st.st_size;
	return 0;
}

int stream_writer_attach(stream_writer_t *w, int fd, int *rate)
{
	void *memory = NULL;
	int rc;

	memset(w, 0, sizeof(*w));
	w->fd = -1;
	rc = map_stream(fd, PROT_READ | PROT_WRITE, &memory, &w->bytes);
	if (!memory)
		return rc;
	w->header = memory;
	w->frames = (float *)((char *)memory + STREAM_HEADER_BYTES);
	w->size = w->header->size;
	w->channels = (int)w->header->channels;
	w->count = atomic_load_explicit(&w->header->written, memory_order_relaxed);
	*rate = (int)w->header->rate;
	return 0;
}

int stream_input_open(stream_input_t *in, int channels, int rate, double seconds)
{
	stream_header_t header = { .magic = STREAM_MAGIC, .version = STREAM_VERSION, .channels = channels, .rate = rate };
	void *memory;
	int fd, rc = 0;

	memset(in, 0, sizeof(*in));
	in->fd = -1;
	if (channels < 1 || rate < 1)
		return -EINVAL;
	in->size = header.size = ring_size(channels, rate, seconds);
	in->channels = channels;
	in->bytes = STREAM_HEADER_BYTES + in->size * channels * sizeof(float);
	fd = make_memory(in->bytes);
	if (fd < 0)
		return fd;
	/* without the seals the client could cut the memory short under the program */
	if (pwrite(fd, &header, sizeof(header), 0) != sizeof(header) || fcntl(fd, F_ADD_SEALS, F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL) < 0)
		rc = errno ? -errno : -EIO;
	memory = (rc < 0) ? MAP_FAILED : mmap(NULL, in->bytes, PROT_READ, MAP_SHARED, fd, 0);
	if (memory == MAP_FAILED) {
		rc = (rc < 0) ? rc : -errno;
		close(fd);
		return rc;
	}
	in->fd = fd;
	in->header = memory;
	in->frames = (const float *)((const char *)memory + STREAM_HEADER_BYTES);
	return 0;
}

void stream_input_close(stream_input_t *in)
{
	if (!in->header)
		return;
	munmap((void *)in->header, in->bytes);
	close(in->fd);
	memset(in, 0, sizeof(*in));
	in->fd = -1;
}

static float limited(float value)
{
	if (!isfinite(value))
		return 0.0F;
	return (value > 1.0F) ? 1.0F : (value < -1.0F) ? -1.0F : value;
}

size_t stream_input_read(stream_input_t *in, float *frames, size_t max, uint64_t *lost)
{
	const uint64_t written = atomic_load_explicit(&in->header->written, memory_order_acquire);
	const uint64_t there = written - in->count;
	size_t n = (there < in->size) ? there : in->size, at, part, gone, i;
	uint64_t over;

	/* no writer that is only late gets this far ahead; it is also what a count that goes back looks like */
	if (there > INT32_MAX) {
		in->count = written;
		return 0;
	}
	if (n > max)
		n = max;
	*lost += there - n;
	in->count = written - n;
	at = in->count % in->size;
	part = (n < in->size - at) ? n : in->size - at;
	memcpy(frames, in->frames + at * in->channels, part * in->channels * sizeof(float));
	memcpy(frames + part * in->channels, in->frames, (n - part) * in->channels * sizeof(float));
	/* what the writer has reached meanwhile may be mixed */
	atomic_thread_fence(memory_order_acquire);
	over = atomic_load_explicit(&in->header->begun, memory_order_relaxed) - in->count;
	gone = (over > in->size && over <= INT32_MAX) ? over - in->size : 0;
	if (gone > n)
		gone = n;
	*lost += gone;
	in->count = written;
	n -= gone;
	/* in the copy, that the client cannot change any more */
	for (i = 0; i < n * in->channels; i++)
		frames[i] = limited(frames[gone * in->channels + i]);
	return n;
}

size_t stream_chunk_make(void *chunk, uint64_t number, const float *frames, size_t n, int channels)
{
	const stream_chunk_t head = { .number = number, .frames = n, .bytes = n * channels * sizeof(float) };

	memcpy(chunk, &head, sizeof(head));
	memcpy((char *)chunk + sizeof(head), frames, head.bytes);
	return sizeof(head) + head.bytes;
}

int stream_reader_open(stream_reader_t *r, int fd)
{
	const stream_header_t *h;
	void *memory = NULL;
	size_t bytes = 0;
	int rc;

	memset(r, 0, sizeof(*r));
	rc = map_stream(fd, PROT_READ, &memory, &bytes);
	if (!memory)
		return rc;
	h = memory;
	r->header = h;
	r->frames = (const float *)((const char *)memory + STREAM_HEADER_BYTES);
	r->bytes = bytes;
	r->size = h->size;
	r->channels = h->channels;
	r->rate = h->rate;
	r->count = atomic_load_explicit(&h->written, memory_order_acquire);
	return 0;
}

void stream_reader_close(stream_reader_t *r)
{
	if (r->header)
		munmap((void *)r->header, r->bytes);
	memset(r, 0, sizeof(*r));
}

size_t stream_read(stream_reader_t *r, float *frames, size_t max)
{
	uint64_t written = atomic_load_explicit(&r->header->written, memory_order_acquire), begun, gone;
	size_t n, at, part;

	if (written - r->count > r->size) {
		r->lost += written - r->size - r->count;
		r->count = written - r->size;
	}
	n = (written - r->count < max) ? written - r->count : max;
	if (!n)
		return 0;
	at = r->count % r->size;
	part = (n < r->size - at) ? n : r->size - at;
	memcpy(frames, r->frames + at * r->channels, part * r->channels * sizeof(float));
	memcpy(frames + part * r->channels, r->frames, (n - part) * r->channels * sizeof(float));
	/* what the writer has reached meanwhile may be mixed */
	atomic_thread_fence(memory_order_acquire);
	begun = atomic_load_explicit(&r->header->begun, memory_order_relaxed);
	gone = (begun > r->size + r->count) ? begun - r->size - r->count : 0;
	if (gone > n)
		gone = n;
	r->lost += gone;
	r->count += n;
	memmove(frames, frames + gone * r->channels, (n - gone) * r->channels * sizeof(float));
	return n - gone;
}
