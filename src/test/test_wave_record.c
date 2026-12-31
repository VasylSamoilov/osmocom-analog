/* libwave's recorder: every sample written before wave_destroy_record() is in the file.
 *
 * LIB-13: the recorder's thread read the write pointer, then later the stop flag; a wave_write() and
 * the stop between those two loads left the last block in the ring, the file came out short (a valid
 * header, the tail missing). A recording written in one block (a short file, a converter's last
 * block) lost all of it: 0.15-3.5 % of runs on a PC with two or more CPUs. Here: many short
 * recordings of one block each, every file of the same size and the samples read back. */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <sys/stat.h>
#include "../libsample/sample.h"
#include "../libwave/wave.h"
#include "../liblogging/logging.h"

#define RUNS	3000
#define FRAMES	256
#define RATE	8000

static int failed;

#define CHECK(cond, what) do { \
	if (cond) \
		printf("  OK   %s\n", what); \
	else { \
		printf("  FAIL %s\n", what); \
		failed++; \
	} \
} while (0)

static long record_one(const char *name, sample_t *spl)
{
	wave_rec_t rec;
	sample_t *chans[1] = { spl };
	struct stat st;

	memset(&rec, 0, sizeof(rec));
	remove(name);	/* libwave replaces a file only with --overwrite */
	if (wave_create_record(&rec, name, RATE, 1, 1.0) < 0)
		return -1;
	if (wave_write(&rec, chans, FRAMES) != FRAMES) {
		wave_destroy_record(&rec);
		return -1;
	}
	wave_destroy_record(&rec);
	if (stat(name, &st) < 0)
		return -1;
	return (long)st.st_size;
}

/* the file's samples as written (16 bit: within one step) */
static int read_back(const char *name, const sample_t *spl)
{
	wave_play_t play;
	sample_t buf[FRAMES], *chans[1] = { buf };
	int rate = RATE, channels = 1, got = 0, n, i;

	memset(&play, 0, sizeof(play));
	if (wave_create_playback(&play, name, &rate, &channels, 1.0) < 0)
		return -1;
	while (got < FRAMES) {
		chans[0] = buf + got;
		n = wave_read(&play, chans, FRAMES - got);
		if (n <= 0)
			break;
		got += n;
	}
	wave_destroy_playback(&play);
	if (got != FRAMES)
		return -1;
	for (i = 0; i < FRAMES; i++)
		if (fabs(buf[i] - spl[i]) > 2.0 / 32768.0)
			return -1;
	return 0;
}

/* the centre frequency a file tells, -1 if it cannot be read */
static double centre_of(const char *name)
{
	int rate = 0, channels = 2;
	wave_play_t play;
	wave_info_t info;
	double centre;

	memset(&play, 0, sizeof(play));
	if (wave_create_playback(&play, name, &rate, &channels, 1.0) < 0)
		return -1.0;
	centre = (wave_get_info(&play, &info) < 0) ? -1.0 : info.centre_freq;
	wave_destroy_playback(&play);
	return centre;
}

/* an I/Q recording that is retuned: the first file keeps its centre, the next one has the new one */
static void test_centre(sample_t *spl)
{
	const char *first = "test_wave_centre.wav", *second = "test_wave_centre2.wav";
	sample_t *chans[2] = { spl, spl };
	wave_rec_opts_t opts;
	wave_rec_t rec;

	remove(first);
	remove(second);
	memset(&rec, 0, sizeof(rec));
	memset(&opts, 0, sizeof(opts));
	opts.iq = 1;
	opts.centre_freq = 100e6;
	CHECK(wave_create_record_opts(&rec, first, RATE, 2, 1.0, &opts) == 0, "an I/Q recording starts");
	wave_write(&rec, chans, FRAMES);
	wave_rec_set_centre(&rec, 433e6);
	wave_rec_next(&rec, second, 0);
	wave_write(&rec, chans, FRAMES);
	wave_destroy_record(&rec);
	CHECK(centre_of(first) == 100e6, "the first file keeps its centre frequency");
	CHECK(centre_of(second) == 433e6, "the file after a retune has the new one");
	remove(first);
	remove(second);
}

/* no space left: the recording says so, the program goes on */
static void test_may_fail(sample_t *spl)
{
	const char *name = "test_wave_full.wav";
	sample_t *chans[1] = { spl };
	wave_rec_opts_t opts;
	wave_rec_t rec;
	int i, rc = 0;

	remove(name);
	memset(&rec, 0, sizeof(rec));
	memset(&opts, 0, sizeof(opts));
	opts.may_fail = 1;
	setenv("WAVE_TEST_FREE", "67300000", 1);
	CHECK(wave_create_record_opts(&rec, name, RATE, 1, 1.0, &opts) == 0, "a recording on a nearly full disk starts");
	for (i = 0; i < 2000 && rc == 0; i++) {
		wave_write(&rec, chans, FRAMES);
		usleep(500);
		rc = wave_rec_status(&rec, NULL);
	}
	unsetenv("WAVE_TEST_FREE");
	CHECK(rc == -ENOSPC, "it ends when the disk is full");
	CHECK(wave_fatal_error() == 0, "that is no failure of the program");
	wave_destroy_record(&rec);
	remove(name);
}

/* a write that fails because the disk is full, before the check of the free space has seen it */
static void test_write_full(sample_t *spl)
{
	sample_t *chans[1] = { spl };
	wave_rec_opts_t opts;
	wave_rec_t rec;
	int i, rc = 0;

	memset(&rec, 0, sizeof(rec));
	memset(&opts, 0, sizeof(opts));
	opts.may_fail = 1;
	CHECK(wave_create_record_opts(&rec, "/dev/full", RATE, 1, 1.0, &opts) == 0, "a recording to a full device starts");
	for (i = 0; i < 2000 && rc == 0; i++) {
		wave_write(&rec, chans, FRAMES);
		usleep(500);
		rc = wave_rec_status(&rec, NULL);
	}
	CHECK(rc == -ENOSPC, "a write that finds the disk full is told as a full disk");
	wave_destroy_record(&rec);
}

int main(void)
{
	const char *name = "test_wave_record.tmp.wav";
	sample_t spl[FRAMES];
	long size, first = -1;
	int i, run, short_runs = 0, errors = 0;
	char text[128];

	loglevel = LOGL_ERROR;
	wave_set_blocking(1);	/* a read waits for the file's samples (as a batch run) */
	for (i = 0; i < FRAMES; i++)
		spl[i] = 0.5 * sin(2.0 * M_PI * 1000.0 * i / RATE);

	printf("libwave: the last block before wave_destroy_record() is in the file\n");
	for (run = 0; run < RUNS; run++) {
		size = record_one(name, spl);
		if (size < 0) {
			errors++;
			continue;
		}
		if (first < 0) {
			first = size;
			CHECK(read_back(name, spl) == 0, "the first recording reads back as written");
		} else if (size != first)
			short_runs++;
	}
	remove(name);
	snprintf(text, sizeof(text), "%d recordings of one %d-frame block: %d short, %d errors", RUNS, FRAMES, short_runs, errors);
	CHECK(short_runs == 0 && errors == 0, text);

	test_centre(spl);
	test_may_fail(spl);
	test_write_full(spl);

	if (failed) {
		printf("%d check(s) failed\n", failed);
		return 1;
	}
	printf("all checks passed\n");
	return 0;
}
