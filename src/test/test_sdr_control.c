/* The SDR on the control socket: an IQ file as the device, two channels, read while it runs */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sys/socket.h>
#include <signal.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/un.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../liboptions/options.h"
#include "../libmobile/sender.h"
#include "../libfm/fm.h"
#include "../libcontrol/control.h"
#include "../libsdr/sdr.h"
#include "../libsdr/sdr_config.h"
#include "../libsdr/sdr_control.h"
#include "../libsdr/sdr_spectrum.h"
#include "../libsdr/sdr_cal.h"

#define RATE	240000
#define CENTRE	150000000.0
#define BUFFER	960
#define TX_PEAK	-6.47	// dBFS, 0.5 x the 0.95 of full scale that the SDR is driven with

/* the main program's part */
int use_sdr = 1;
/* the levels of a channel are measured for a transceiver; none while the SDR opens: no displays */
static int is_open;
sender_t *get_sender_by_empfangsfrequenz(double freq)
{
	static sender_t senders[2];

	return is_open ? &senders[freq > CENTRE] : NULL;
}

static int fails, fd;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static const char *ask(const char *request)
{
	static char text[65536];
	ssize_t n;
	int i;

	if (send(fd, request, strlen(request), 0) < 0 || send(fd, "\n", 1, 0) < 0)
		return "";
	for (i = 0; i < 4; i++) {
		usleep(6000);
		control_poll(control_time());
	}
	n = recv(fd, text, sizeof(text) - 1, MSG_DONTWAIT);
	text[(n > 0) ? n : 0] = '\0';
	return text;
}

/* Hold a stream and map it, 0: done */
static int open_stream(const char *addr, stream_reader_t *r)
{
	char request[100], text[1000], control[CMSG_SPACE(sizeof(int))];
	struct iovec part = { text, sizeof(text) };
	struct msghdr m = { .msg_iov = &part, .msg_iovlen = 1, .msg_control = control, .msg_controllen = sizeof(control) };
	struct cmsghdr *c;
	int i, memory, rc;

	snprintf(request, sizeof(request), "{\"op\":\"stream\",\"addr\":\"%s\"}\n", addr);
	if (send(fd, request, strlen(request), 0) < 0)
		return -1;
	for (i = 0; i < 4; i++) {
		usleep(6000);
		control_poll(control_time());
	}
	if (recvmsg(fd, &m, MSG_DONTWAIT) <= 0 || !(c = CMSG_FIRSTHDR(&m)))
		return -1;
	memcpy(&memory, CMSG_DATA(c), sizeof(int));
	rc = stream_reader_open(r, memory);
	close(memory);
	return rc;
}

/* the value of an address as a number, NAN if there is none */
static double get(const char *addr)
{
	char request[100];
	const char *value;

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"%s\"}", addr);
	value = strstr(ask(request), "\"value\":");
	if (!value || !strncmp(value + 8, "null", 4))
		return NAN;
	return atof(value + 8);
}

/* 6 s: a carrier 2 kHz above the second channel, 20 dB below full scale; from 2 s on with DC */
static void write_file(const char *name)
{
	FILE *fp = fopen(name, "wb");
	int16_t iq[2];
	int i;

	if (!fp)
		exit(1);
	for (i = 0; i < 6 * RATE; i++) {
		double phase = 2.0 * M_PI * 27000.0 * i / RATE;

		iq[0] = lrint(3276.7 * cos(phase) + ((i >= 2 * RATE) ? 0.05 * 32768.0 : 0.0));
		iq[1] = lrint(3276.7 * sin(phase));
		fwrite(iq, sizeof(iq), 1, fp);
	}
	fclose(fp);
}

static int handle_options(int short_option, int argi, char **argv)
{
	return sdr_config_handle_options(short_option, argi, argv);
}

static void receive(void *sdr, sample_t **samples, int blocks)
{
	double level[2];
	int i;

	for (i = 0; i < blocks; i++) {
		usleep(10000);
		sdr_read(sdr, samples, BUFFER, 2, level);
		control_poll(control_time());
	}
}

/* samples in a WAV file of two 16 bit channels, -1: none */
static long recorded(const char *name)
{
	struct stat st;

	return (stat(name, &st) < 0) ? -1 : (long)st.st_size / 4;
}

/* the received samples into a file and into the next one, while the reception goes on */
static void recording(void *sdr, sample_t **samples)
{
	const char *first = "test_sdr_control_rec.wav", *next = "test_sdr_control_rec-001.wav";
	double seconds;

	unlink(first);
	unlink(next);
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"sdr/rx/record.next_file\"}"), "\"error\":\"ENOENT\"") != NULL, "no next file without a recording");
	check(strstr(ask("{\"op\":\"set\",\"addr\":\"sdr/rx/record.file\",\"value\":\"./test_sdr_control_rec.wav\"}"), "\"ok\":true") != NULL, "a recording starts");
	receive(sdr, samples, 50);
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"sdr/rx/record.next_file\"}"), "\"ok\":true") != NULL, "it goes on in the next file");
	receive(sdr, samples, 50);
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/record.state\"}"), "\"value\":\"recording\"") != NULL, "it runs");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"sdr/rx/record\"}"), "\"choices\":[\"off\",\"recording\",\"disk_full\",\"failed\"]") != NULL, "the states are single words");
	check(strstr(ask("{\"op\":\"set\",\"addr\":\"sdr/rx/record.file\",\"value\":\"./test_sdr_control_rec-001.wav\"}"), "\"error\":\"EEXIST\"") != NULL, "a file that exists is refused");
	seconds = get("sdr/rx/record.seconds");
	check(strstr(ask("{\"op\":\"set\",\"addr\":\"sdr/rx/record.file\",\"value\":\"\"}"), "\"ok\":true") != NULL
	      && strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/record.state\"}"), "\"value\":\"off\"") != NULL, "it stops");
	usleep(300000);
	printf("      %.2f s recorded, files of %ld and %ld samples\n", seconds, recorded(first), recorded(next));
	check(seconds > 0.9 && recorded(first) > 0.4 * RATE && recorded(next) > 0.4 * RATE
	      && fabs((recorded(first) + recorded(next)) / (double)RATE - seconds) < 0.1, "both files have their part");
	unlink(first);
	unlink(next);
}

/* a recording that has ended because its file cannot be written: what the requests answer */
static void recording_failed(void *sdr, sample_t **samples)
{
	const char *name = "test_sdr_control_full.wav", *other = "test_sdr_control_other.wav";
	struct rlimit old, small;
	int i;

	unlink(name);
	unlink(other);
	signal(SIGXFSZ, SIG_IGN);
	getrlimit(RLIMIT_FSIZE, &old);
	small = old;
	small.rlim_cur = 100000;
	setrlimit(RLIMIT_FSIZE, &small);
	check(strstr(ask("{\"op\":\"set\",\"addr\":\"sdr/rx/record.file\",\"value\":\"./test_sdr_control_full.wav\"}"), "\"ok\":true") != NULL, "a recording starts that can write 100000 bytes");
	for (i = 0; i < 300 && !strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/record.state\"}"), "\"failed\""); i++)
		receive(sdr, samples, 1);
	setrlimit(RLIMIT_FSIZE, &old);
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/record.state\"}"), "\"failed\"") != NULL, "it ends with the state failed");
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"sdr/rx/record.next_file\"}"), "has ended by an error") != NULL, "a next file is refused with that reason");
	ask("{\"op\":\"set\",\"addr\":\"sdr/rx/record.file\",\"value\":\"\"}");
	check(strstr(ask("{\"op\":\"set\",\"addr\":\"sdr/rx/record.file\",\"value\":\"./test_sdr_control_full.wav\"}"), "exists, give another name") != NULL, "its name is refused, the file is there");
	check(strstr(ask("{\"op\":\"set\",\"addr\":\"sdr/rx/record.file\",\"value\":\"./test_sdr_control_other.wav\"}"), "\"ok\":true") != NULL
	      && strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/record.state\"}"), "\"recording\"") != NULL, "another name records again");
	ask("{\"op\":\"set\",\"addr\":\"sdr/rx/record.file\",\"value\":\"\"}");
	usleep(300000);
	unlink(name);
	unlink(other);
}

/* a transmitter that gives the whole band, to a file; nothing is received */
static void transmitter(void)
{
	char file[] = "test_sdr_control_tx.cs16";
	char *argv[] = { "test", "--sdr-tx-file", file, "--sdr-samplerate", "240000", "--sdr-file-format", "cs16" };
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_sdr_control.sock" };
	double tx = CENTRE, peak, rms, position;
	float iq[2 * BUFFER];
	void *sdr;
	int i, num;

	is_open = 0;
	unlink(file);
	sdr_config_init();
	check(options_command_line(7, argv, handle_options) > 0 && sdr_configure(RATE) > 0, "a transmitter's options");
	sdr = sdr_open(0, NULL, &tx, NULL, NULL, 0, 0.0, RATE, BUFFER, 1.0, 0.0, 0.0, 0.0);
	check(sdr && sdr_control_add(sdr) == 0 && control_start("test", "1", "./test_sdr_control.sock") == 0, "a transmitter offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (!sdr || connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		exit(1);
	/* a constant value: peak and rms of the samples differ by 3 dB, as rms counts I and Q together */
	for (i = 0; i < 2 * BUFFER; i++)
		iq[i] = 0.5;
	ask("{\"op\":\"subscribe\",\"addr\":\"sdr/tx/file\",\"every\":0.05}");
	sdr_start(sdr);
	for (i = 0; i < 150; i++) {
		usleep(10000);
		num = sdr_get_tosend(sdr, BUFFER);
		if (num > BUFFER)
			num = BUFFER;
		if (num > 0)
			sdr_write(sdr, (sample_t **)(void *)iq, NULL, num, NULL, NULL, 0);
		control_poll(control_time());
	}
	{
		char told[20000];
		ssize_t n = recv(fd, told, sizeof(told) - 1, MSG_DONTWAIT);

		told[(n > 0) ? n : 0] = '\0';
		check(!strstr(told, "sdr/tx/file.position") && !strstr(told, "sdr/tx/file.time"), "a subscriber of the file is told nothing while it is written");
		ask("{\"op\":\"unsubscribe\",\"addr\":\"sdr/tx/file\"}");
		check(strstr(ask("{\"op\":\"list\",\"addr\":\"sdr/tx/file\"}"), "{\"name\":\"position\",\"type\":\"double\",\"unit\":\"s\",\"ticks\":true") != NULL, "the position is marked");
		check(strstr(ask("{\"op\":\"list\",\"addr\":\"sdr/tx/file\"}"), "{\"name\":\"time\",\"type\":\"time\",\"ticks\":true") != NULL, "the time of the file is a moment");
		check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/tx/file.time\"}"), "\"value\":\"") == NULL, "and no text");
	}
	peak = get("sdr/tx/level.peak");
	rms = get("sdr/tx/level.rms");
	printf("      peak %.2f dBFS, rms %.2f dBFS\n", peak, rms);
	check(fabs(peak - TX_PEAK) < 0.1 && fabs(rms - peak - 3.01) < 0.05, "the level of the whole band sent");
	position = get("sdr/tx/file.position");
	printf("      %.3f s written\n", position);
	check(fabs(position - 150.0 * BUFFER / RATE) < 0.02 && strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/tx/file.name\"}"), file) != NULL, "the file that is written and its length");
	check(!strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/file.name\"}"), "\"ok\":true"), "no file is received");
	sdr_control_remove();
	sdr_close(sdr);
	control_stop();
	close(fd);
	unlink(file);
}

/* a device with a correction in the store; the file that is the device here has none to change */
static void calibration(void *sdr)
{
	const char *dir = "test_sdr_control.cal", *file = "test_sdr_control.cal/uhd-TESTDEVICE";
	sdr_cal_entry_t entry;

	setenv("OSMOCOM_CALIBRATION_DIR", dir, 1);
	sdr_cal_entry_init(&entry);
	entry.ppm = 1.25;
	sdr_cal_append("uhd", "TESTDEVICE", &entry);
	sdr_cal_device("uhd", "TESTDEVICE", NULL, "internal", 0, 1);
	check(sdr_control_add(sdr) == 0 && get("sdr/rx/calibration.ppm") == 1.25 && fabs(get("sdr/rx/calibration.measured_at") - (double)time(NULL)) < 60.0, "the correction stored for a device");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/calibration.clock_source\"}"), "\"value\":\"internal\"") != NULL, "and the clock source it is for");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/calibration.used\"}"), "\"value\":false") != NULL, "is not in use");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx/calibration.time\"}"), "\"error\":\"ENOENT\"") != NULL, "the time of the measurement is the moment alone");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/tx/calibration\"}"), "\"error\":\"ENOENT\"") != NULL, "none for a direction without a device");
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"sdr/rx/calibration.use\"}"), "\"error\":\"ENOTSUP\"") != NULL, "a file cannot take it");
	unlink(file);
	rmdir(dir);
}

/* 27 kHz are 115.2 of the 1024 parts of the band; the DC is in the middle */
static void spectrum_stream(void *sdr, sample_t **samples)
{
	static float level[SDR_SPECTRUM_BINS];
	double others = -200.0;
	int i, loudest = 0;
	stream_reader_t r;
	size_t n;

	if (open_stream("sdr/rx.spectrum", &r) < 0) {
		check(0, "the spectrum as a stream");
		return;
	}
	receive(sdr, samples, 20);
	n = stream_read(&r, level, 1);
	check(r.rate == 10 && r.channels == SDR_SPECTRUM_BINS && n == 1, "the spectrum as a stream");
	for (i = 0; i < SDR_SPECTRUM_BINS; i++) {
		if (level[i] > level[loudest])
			loudest = i;
		if (abs(i - 627) > 10 && abs(i - 512) > 10 && level[i] > others)
			others = level[i];
	}
	printf("      carrier %.2f dBFS in %d, DC %.2f dBFS, others below %.1f dBFS\n", level[loudest], loudest, level[512], others);
	check(loudest == 627 && fabs(level[627] + 20.2) < 0.2 && fabs(level[512] - 20.0 * log10(0.05)) < 0.1 && others < -80.0, "carrier and DC, at their levels");
	stream_reader_close(&r);
	ask("{\"op\":\"unstream\",\"addr\":\"sdr/rx.spectrum\"}");
}

/* the carrier is 2 kHz above the middle of the channel */
static void channel_stream(void *sdr, sample_t **samples)
{
	static float iq[2 * 4800];
	stream_reader_t r;
	double re = 0.0, im = 0.0;
	size_t n, i;

	if (open_stream("sdr/rx/ch1.iq", &r) < 0) {
		check(0, "the samples of a channel as a stream");
		return;
	}
	receive(sdr, samples, 20);
	n = stream_read(&r, iq, 4800);
	check(r.rate == 48000 && r.channels == 2 && n == 4800 && !r.lost, "the samples of a channel as a stream");
	for (i = 0; i < n; i++) {
		double phase = -2.0 * M_PI * 2000.0 * i / 48000.0;

		re += iq[2 * i] * cos(phase) - iq[2 * i + 1] * sin(phase);
		im += iq[2 * i] * sin(phase) + iq[2 * i + 1] * cos(phase);
	}
	printf("      %.4f\n", sqrt(re * re + im * im) / n);
	check(fabs(sqrt(re * re + im * im) / n - 0.1) < 0.002, "I and Q of the carrier in it");
	stream_reader_close(&r);
	ask("{\"op\":\"unstream\",\"addr\":\"sdr/rx/ch1.iq\"}");
}

/* the carrier is 27 kHz above the centre, -20 dBFS, with DC */
static void iq_stream(void *sdr, sample_t **samples)
{
	static float iq[2 * 24000];
	stream_reader_t r;
	double re = 0.0, im = 0.0;
	size_t n, i;

	if (open_stream("sdr/rx.iq", &r) < 0) {
		check(0, "the samples of the device as a stream");
		return;
	}
	receive(sdr, samples, 20);
	n = stream_read(&r, iq, 24000);
	check(r.rate == RATE && r.channels == 2 && n == 24000 && !r.lost, "the samples of the device as a stream");
	for (i = 0; i < n; i++) {
		double phase = -2.0 * M_PI * 27000.0 * i / RATE;

		re += iq[2 * i] * cos(phase) - iq[2 * i + 1] * sin(phase);
		im += iq[2 * i] * sin(phase) + iq[2 * i + 1] * cos(phase);
	}
	check(fabs(sqrt(re * re + im * im) / n - 0.1) < 0.001, "I and Q of the carrier");
	stream_reader_close(&r);
	ask("{\"op\":\"unstream\",\"addr\":\"sdr/rx.iq\"}");
}

int main(void)
{
	char file[] = "test_sdr_control.cs16", path[] = "test_sdr_control.sock";
	char *argv[] = { "test", "--sdr-rx-file", file, "--sdr-samplerate", "240000", "--sdr-file-centre", "150000000", "--sdr-file-format", "cs16", "--sdr-file-loop" };
	double rx[2] = { CENTRE - 25000.0, CENTRE + 25000.0 };
	struct sockaddr_un a = { .sun_family = AF_UNIX };
	sample_t *samples[2];
	int am[2] = { 0, 0 }, i;
	const char *got;
	void *sdr;

	logging_init();
	fm_init(0);
	write_file(file);
	sdr_config_init();
	sdr_config_add_options();
	if (options_command_line(10, argv, handle_options) <= 0 || sdr_configure(48000) <= 0)
		return 1;
	sdr = sdr_open(0, NULL, NULL, rx, am, 2, 0.0, 48000, BUFFER, 1.0, 5000.0, 3000.0, 0.0);
	if (!sdr)
		return 1;
	is_open = 1;
	check(sdr_control_add(sdr) == 0 && control_start("test", "1", "./test_sdr_control.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	strcpy(a.sun_path, path);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	got = ask("{\"op\":\"hello\"}");
	check(strstr(got, "\"sdr\",\"sdr/rx\",\"sdr/rx/level\",\"sdr/rx/record\",\"sdr/bias\",\"sdr/rx/file\",\"sdr/clock\",\"sdr/rx/ch0\",\"sdr/rx/ch1\",\"program\"]") != NULL, "the components of a receiver");
	check(isnan(get("sdr/rx/level.peak")), "no level before the start");
	sdr_start(sdr);
	for (i = 0; i < 2; i++)
		samples[i] = calloc(BUFFER, sizeof(sample_t));
	receive(sdr, samples, 150);
	check(get("sdr/rx.centre") == CENTRE && get("sdr/rx.stream_rate") == RATE && get("sdr.channels") == 2 && get("sdr.dsp_rate") == 48000, "the device");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx.driver\"}"), "\"value\":\"file\"") != NULL, "is a file");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx.file\"}"), "\"value\":\"test_sdr_control.cs16\"") != NULL, "with its name");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"sdr/rx/ch0\"}"), "\"kind\":\"iq_channel\"") != NULL, "the kind of the row");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/rx.antennas\"}"), "\"value\":[]}") && strstr(ask("{\"op\":\"list\",\"addr\":\"sdr/rx\"}"), "{\"name\":\"antennas\",\"type\":\"list\""),
	      "a file has no antennas: a list without items");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"sdr/rx\"}"), "{\"name\":\"gain\",\"type\":\"double\",\"unit\":\"dB\",\"default\":0,\"apply\":\"restart\"") != NULL, "and no range of the gain");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"sdr/rx/level\"}"), "{\"name\":\"quality\",\"type\":\"enum\",\"choices\":[\"none\",\"weak\",") != NULL, "the quality of the level has its choices");
	check(get("sdr/rx/ch0.freq") == rx[0] && get("sdr/rx/ch1.freq") == rx[1], "the frequencies of the channels");
	check(fabs(get("sdr/rx/level.peak") + 20.0) < 0.1 && fabs(get("sdr/rx/level.rms") + 20.0) < 0.1, "the level of the carrier, -20 dBFS");
	check(fabs(get("sdr/rx/ch1.offset") - 2000.0) < 50.0, "its offset in the channel, 2 kHz");
	check(get("sdr/rx/ch1.level") > get("sdr/rx/ch0.level") + 30.0, "the other channel is quiet");
	check(strstr(ask("{\"op\":\"set\",\"addr\":\"sdr/rx.gain\",\"value\":10}"), "\"error\":\"ENOTSUP\"") != NULL, "a setting for the start only is refused");
	receive(sdr, samples, 70);
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"sdr/bias.calibrate\"}"), "\"ok\":true")
	      && strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/bias.running\"}"), "\"value\":true"), "the DC measurement starts");
	receive(sdr, samples, 130);
	check(fabs(get("sdr/bias.i") - 0.05) < 0.002 && fabs(get("sdr/bias.q")) < 0.002, "the DC is measured");
	check(strstr(ask("{\"op\":\"do\",\"addr\":\"sdr/bias.clear\"}"), "\"ok\":true") && get("sdr/bias.i") == 0.0
	      && strstr(ask("{\"op\":\"get\",\"addr\":\"sdr/bias.running\"}"), "\"value\":false"), "and no longer taken off after clear");
	iq_stream(sdr, samples);
	spectrum_stream(sdr, samples);
	channel_stream(sdr, samples);
	recording(sdr, samples);
	recording_failed(sdr, samples);
	calibration(sdr);

	/* the device cannot go on */
	ask("{\"op\":\"subscribe\",\"addr\":\"sdr\",\"every\":1000}");
	ask("{\"op\":\"subscribe\",\"addr\":\"program\",\"every\":1000}");
	sdr_control_fatal(1);
	check(!strstr(ask("{\"op\":\"hello\"}"), "tx_broken"), "an IQ file that has failed is no broken transmitter");
	sdr_control_fatal(3);
	got = ask("{\"op\":\"hello\"}");
	check(strstr(got, "{\"event\":\"happened\",\"addr\":\"sdr.tx_broken\",") == got && strstr(got, "\"values\":{\"code\":3}}\n"), "a broken transmitter is told with the exit code");
	ask("{\"op\":\"unsubscribe\",\"addr\":\"sdr\"}");

	sdr_control_remove();
	check(strstr(ask("{\"op\":\"hello\"}"), "\"components\":[\"program\"]") != NULL, "nothing is offered after the end");
	sdr_close(sdr);
	control_stop();
	{
		char last[400];
		ssize_t n = recv(fd, last, sizeof(last) - 1, MSG_DONTWAIT);

		last[(n > 0) ? n : 0] = '\0';
		check(strstr(last, "{\"event\":\"happened\",\"addr\":\"program.exit\",") == last
		   && strstr(last, "\"values\":{\"code\":3}}\n{\"event\":\"closing\",\"reason\":\"program ends\"}\n"), "the end of the program: the exit code, then closing");
	}
	close(fd);
	unlink(file);
	transmitter();
	fm_exit();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
