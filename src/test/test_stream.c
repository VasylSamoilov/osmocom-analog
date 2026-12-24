/* The ring of samples in shared memory: order, loss, a reader in another process that is overtaken */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <time.h>
#include <signal.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include "../libcontrol/stream.h"

#define RATE	48000
#define BLOCK	960

static int fails;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* channel 0 counts the frames modulo 2^20 (exact as a float), channel 1 is the same negative */
static void write_frames(stream_writer_t *w, size_t n)
{
	static float buff[2 * 8 * BLOCK];
	size_t i;

	for (i = 0; i < n; i++) {
		buff[2 * i] = (w->count + i) & 0xfffff;
		buff[2 * i + 1] = -buff[2 * i];
	}
	stream_write(w, buff, n);
}

/* number of frames that are not the ones that end at the reader's count */
static size_t wrong(const stream_reader_t *r, const float *got, size_t n)
{
	size_t i, bad = 0;

	for (i = 0; i < n; i++) {
		if (got[2 * i] != ((r->count - n + i) & 0xfffff) || got[2 * i + 1] != -got[2 * i])
			bad++;
	}
	return bad;
}

static void test_order(void)
{
	static float got[2 * 8 * BLOCK];
	stream_writer_t w;
	stream_reader_t r, late;
	size_t n, all = 0, bad = 0;
	int i, rw;
	char path[40];

	check(stream_writer_open(&w, 2, RATE, 0.1) == 0 && w.size == 4800, "a ring of 0.1 s");
	check(stream_reader_open(&r, w.fd) == 0 && r.channels == 2 && r.rate == RATE && !stream_read(&r, got, BLOCK), "a reader, nothing there yet");
	for (i = 0; i < 100; i++) {
		write_frames(&w, 700 + i);
		n = stream_read(&r, got, 8 * BLOCK);
		bad += wrong(&r, got, n);
		all += n;
	}
	check(all == w.count && !bad && !r.lost, "all frames in order over the end of the ring");
	check(stream_reader_open(&late, w.fd) == 0 && late.count == w.count, "a later reader starts at the newest");
	for (i = 0; i < 10; i++)
		write_frames(&w, 1000);
	n = stream_read(&r, got, 8 * BLOCK);
	check(n == 4800 && r.lost == 5200 && !wrong(&r, got, n), "a slow reader gets the newest and the number lost");
	write_frames(&w, 7000);
	n = stream_read(&r, got, 8 * BLOCK);
	check(n == 4800 && r.lost == 7400 && !wrong(&r, got, n), "a block longer than the ring");
	/* a block that is being written: its places are no longer valid */
	write_frames(&w, 4800);
	w.header->begun += 100;
	n = stream_read(&r, got, 8 * BLOCK);
	check(n == 4700 && r.lost == 7500 && !wrong(&r, got, n), "frames that are being overwritten are not given");

	snprintf(path, sizeof(path), "/proc/self/fd/%d", w.fd);
	rw = open(path, O_RDWR);
	check(mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, w.fd, 0) == MAP_FAILED
	   && (rw < 0 || mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, rw, 0) == MAP_FAILED), "a reader cannot write");
	if (rw >= 0)
		close(rw);
	stream_reader_close(&r);
	stream_reader_close(&late);
	stream_writer_close(&w);
	stream_writer_close(&w);
	check(stream_writer_open(&w, 2, 60000000, 10.0) == 0 && w.bytes <= (16 << 20) + STREAM_HEADER_BYTES, "not more than 16 MiB");
	stream_writer_close(&w);
	rw = open("/dev/null", O_RDONLY);
	check(stream_reader_open(&r, rw) == -EPROTO, "no stream");
	close(rw);
}

/* as fast as both can: the reader is overtaken all the time and must never give a wrong frame */
static void test_overtaken(void)
{
	static float got[2 * 8 * BLOCK];
	struct timespec pause = { 0, 20000 };
	stream_writer_t w;
	stream_reader_t r;
	unsigned long long all = 0, bad = 0, first;
	int status;
	size_t n;
	pid_t pid;
	time_t end;

	if (stream_writer_open(&w, 2, RATE, 0.05) < 0)
		return check(0, "start");
	pid = fork();
	if (!pid) {
		if (stream_reader_open(&r, w.fd) < 0)
			_exit(2);
		first = r.count;
		for (;;) {
			n = stream_read(&r, got, 8 * BLOCK);
			bad += wrong(&r, got, n);
			all += n;
			if (n && got[2 * n - 2] == 0xfffff && r.count > 200000000ULL)
				break;
			if (getppid() == 1)
				_exit(3);
			if ((all & 0xf) == 0)
				nanosleep(&pause, NULL);
		}
		printf("      %llu frames read, %llu lost, %llu wrong\n", all, (unsigned long long)r.lost, bad);
		fflush(stdout);
		_exit(bad || !r.lost || first + all + r.lost != r.count);
	}
	end = time(NULL) + 60;
	/* whole rounds of the count, then a pause: the reader sees the last frame of a round */
	while (waitpid(pid, &status, WNOHANG) == 0 && time(NULL) < end) {
		n = 0x100000 - (w.count & 0xfffff);
		write_frames(&w, (n > 480) ? 480 : n);
		if (n <= 480 && w.count > 200000000ULL)
			usleep(20000);
	}
	if (time(NULL) >= end) {
		kill(pid, SIGKILL);
		waitpid(pid, &status, 0);
	}
	check(WIFEXITED(status) && !WEXITSTATUS(status), "a reader in another process that is overtaken: no wrong frame, every one lost is counted");
	stream_writer_close(&w);
}

int main(void)
{
	fflush(stdout);
	setvbuf(stdout, NULL, _IOLBF, 0);
	test_order();
	test_overtaken();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
