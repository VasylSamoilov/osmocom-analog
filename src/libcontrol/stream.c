/* A stream of samples in shared memory (stream.h) */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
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

int stream_writer_open(stream_writer_t *w, int channels, int rate, double seconds)
{
	size_t frame = channels * sizeof(float);
	char path[40];
	void *memory;
	int fd, rc;

	memset(w, 0, sizeof(*w));
	w->fd = -1;
	if (channels < 1 || rate < 1)
		return -EINVAL;
	w->size = (seconds * rate > MIN_FRAMES) ? (uint64_t)(seconds * rate) : MIN_FRAMES;
	if (w->size > MAX_BYTES / frame)
		w->size = MAX_BYTES / frame;
	w->channels = channels;
	w->bytes = STREAM_HEADER_BYTES + w->size * frame;
	fd = memfd_create("stream", MFD_CLOEXEC | MFD_ALLOW_SEALING);
	if (fd < 0)
		return -errno;
	if (ftruncate(fd, w->bytes) < 0) {
		rc = -errno;
		close(fd);
		return rc;
	}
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
	/* no page fault while the stream runs */
	memset(memory, 0, w->bytes);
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

int stream_reader_open(stream_reader_t *r, int fd)
{
	const stream_header_t *h;
	struct stat st;
	void *memory;

	memset(r, 0, sizeof(*r));
	if (fstat(fd, &st) < 0)
		return -errno;
	if (st.st_size <= STREAM_HEADER_BYTES)
		return -EPROTO;
	memory = mmap(NULL, st.st_size, PROT_READ, MAP_SHARED, fd, 0);
	if (memory == MAP_FAILED)
		return -errno;
	h = memory;
	if (h->magic != STREAM_MAGIC || h->version != STREAM_VERSION || !h->channels || !h->size
	 || h->size > (st.st_size - STREAM_HEADER_BYTES) / sizeof(float) / h->channels) {
		munmap(memory, st.st_size);
		return -EPROTO;
	}
	r->header = h;
	r->frames = (const float *)((const char *)memory + STREAM_HEADER_BYTES);
	r->bytes = st.st_size;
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
