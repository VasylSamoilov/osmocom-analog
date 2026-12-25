/* RTL-SDR (RTL2832U) RX backend straight on librtlsdr: --sdr-rx-rtl
 *
 * The library is loaded at run time (librtlsdr.so.0; no -dev package needed at build time,
 * configure's --with-rtlsdr only needs dlopen()). The calls are the ones SoapyRTLSDR 0.3.3
 * makes, without its own ring and conversion thread: rtlsdr_set_sample_rate() (the rate read
 * back must be the one asked for), rtlsdr_set_center_freq() (an integer), then
 * rtlsdr_set_tuner_bandwidth(); the gain manual or the tuner's automatic; the RTL2832's
 * digital AGC off; no offset tuning, no rtlsdr_set_freq_correction() (--sdr-ppm scales the
 * frequency, as for SoapySDR). The bias tee (5 V on the antenna port) is switched to what
 * --sdr-rtl-bias-tee says at every open: off unless asked for.
 * The async reader fills a ring of 8 bit IQ; samples lost when it is full are handed to
 * sdr.c as a gap (zero-filled there), so the sample time line stays.
 * The stream's centre is corrected as via SoapySDR (rtl_centre.c). */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <dlfcn.h>
#include <pthread.h>
#include <unistd.h>
#include "../liblogging/logging.h"
#include "sdr_config.h"
#include "sdr_cal.h"
#include "rtl_centre.h"
#include "sdr_priority.h"
#include "../libsample/sample.h"
#include "sdr.h"
#include "rtl.h"

extern int sdr_rx_overflow;

typedef struct rtlsdr_dev rtlsdr_dev_t;
typedef void (*rtlsdr_read_async_cb_t)(unsigned char *buf, uint32_t len, void *ctx);

static struct {
	void *lib;
	uint32_t (*get_device_count)(void);
	int (*get_index_by_serial)(const char *serial);
	int (*open)(rtlsdr_dev_t **dev, uint32_t index);
	int (*close)(rtlsdr_dev_t *dev);
	int (*set_sample_rate)(rtlsdr_dev_t *dev, uint32_t rate);
	uint32_t (*get_sample_rate)(rtlsdr_dev_t *dev);
	int (*set_center_freq)(rtlsdr_dev_t *dev, uint32_t freq);
	uint32_t (*get_center_freq)(rtlsdr_dev_t *dev);
	int (*set_tuner_bandwidth)(rtlsdr_dev_t *dev, uint32_t bw);
	int (*set_tuner_gain_mode)(rtlsdr_dev_t *dev, int manual);
	int (*set_tuner_gain)(rtlsdr_dev_t *dev, int gain);
	int (*get_tuner_gain)(rtlsdr_dev_t *dev);
	int (*get_tuner_gains)(rtlsdr_dev_t *dev, int *gains);
	int (*set_agc_mode)(rtlsdr_dev_t *dev, int on);
	int (*set_direct_sampling)(rtlsdr_dev_t *dev, int on);
	int (*set_bias_tee)(rtlsdr_dev_t *dev, int on);
	int (*reset_buffer)(rtlsdr_dev_t *dev);
	int (*read_async)(rtlsdr_dev_t *dev, rtlsdr_read_async_cb_t cb, void *ctx, uint32_t buf_num, uint32_t buf_len);
	int (*cancel_async)(rtlsdr_dev_t *dev);
	int (*get_tuner_type)(rtlsdr_dev_t *dev);
	int (*get_usb_strings)(rtlsdr_dev_t *dev, char *manufact, char *product, char *serial);
} L;

#define RING_BYTES	(1 << 24)	/* 8 M samples: 8 s at 1 MS/s */
#define ASYNC_BUFS	15
#define ASYNC_LEN	(16 * 16384)	/* as SoapyRTLSDR */

static rtlsdr_dev_t *dev;
static pthread_t thread;
static int running;
static uint8_t *ring;
static size_t r_head, r_tail;	/* bytes written / read */
static long long lost_samples;
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static float lut[256];
static double rx_ppm;
static int manual_gain;
static rtl_centre_t centre;

/* the RTL2832U resampler is exact where 28.8 MHz x 2^22 / rate is a multiple of 4: these */
static const double exact_rates[] = {
	960000, 1024000, 1152000, 1200000, 1440000, 1536000, 1600000, 1800000, 1920000,
	2048000, 2304000, 2400000, 2560000, 2880000, 3200000,
};

static const char *tuner_name(int type)
{
	static const char *const names[] = { "UNKNOWN", "E4000", "FC0012", "FC0013", "FC2580", "R820T", "R828D" };

	return (type >= 0 && type < (int)(sizeof(names) / sizeof(names[0]))) ? names[type] : "OTHER";
}

static int load(void)
{
	if (L.lib)
		return 0;
	L.lib = dlopen("librtlsdr.so.0", RTLD_NOW);
	if (!L.lib) {
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: cannot load librtlsdr.so.0: %s\n", dlerror());
		return -EIO;
	}
#define SYM(x) do { *(void **)&L.x = dlsym(L.lib, "rtlsdr_" #x); if (!L.x) { LOGP(DSDR, LOGL_ERROR, "RTL-SDR: rtlsdr_" #x " missing in librtlsdr.so.0\n"); dlclose(L.lib); L.lib = NULL; return -EIO; } } while (0)
	SYM(get_device_count); SYM(get_index_by_serial); SYM(open); SYM(close); SYM(set_sample_rate);
	SYM(get_sample_rate); SYM(set_center_freq); SYM(get_center_freq); SYM(set_tuner_bandwidth);
	SYM(set_tuner_gain_mode); SYM(set_tuner_gain); SYM(get_tuner_gain); SYM(get_tuner_gains);
	SYM(set_agc_mode); SYM(set_direct_sampling); SYM(reset_buffer); SYM(read_async);
	SYM(cancel_async); SYM(get_tuner_type); SYM(get_usb_strings);
#undef SYM
	/* not in every version (0.5 and older): then the port is left as it is */
	*(void **)&L.set_bias_tee = dlsym(L.lib, "rtlsdr_set_bias_tee");
	return 0;
}

/* the stick from the device args: index=<n> or serial=<serial>, else the first */
static int find_index(const char *args)
{
	const char *p;

	if (!args)
		args = "";
	if ((p = strstr(args, "serial="))) {
		char serial[256];
		size_t n = strcspn(p + 7, ",");
		int i;

		if (n >= sizeof(serial))
			n = sizeof(serial) - 1;
		memcpy(serial, p + 7, n);
		serial[n] = '\0';
		i = L.get_index_by_serial(serial);
		if (i < 0)
			LOGP(DSDR, LOGL_ERROR, "RTL-SDR: no stick with serial '%s'\n", serial);
		return i;
	}
	if ((p = strstr(args, "index=")))
		return atoi(p + 6);
	return 0;
}

int rtl_query_rates(sdr_rate_info_t *rates)
{
	int n = sizeof(exact_rates) / sizeof(exact_rates[0]);

	memset(rates, 0, sizeof(*rates));
	rates->rates = malloc(n * sizeof(double));
	if (!rates->rates)
		return -ENOMEM;
	memcpy(rates->rates, exact_rates, n * sizeof(double));
	rates->num_rates = n;
	rates->min_rate = exact_rates[0];
	rates->max_rate = exact_rates[n - 1];
	return 0;
}

int rtl_query_info(const char *device_args, double *freq_min, double *freq_max, double *gain_min, double *gain_max)
{
	rtlsdr_dev_t *d;
	int index, type, n, gains[64];
	char m[256], p[256], s[256];

	if (load())
		return -EIO;
	index = find_index(device_args);
	if (index < 0 || L.open(&d, (uint32_t)index))
		return -ENODEV;
	type = L.get_tuner_type(d);
	L.get_usb_strings(d, m, p, s);
	/* librtlsdr's own limits; the Blog V4 upconverts HF itself */
	*freq_min = (!strcmp(m, "RTLSDRBlog") && !strcmp(p, "Blog V4")) ? 500e3 : 24e6;
	*freq_max = (type == 5 || type == 6) ? 1766e6 : 1700e6;
	if (sdr_config && sdr_config->rtl_direct_sampling) {
		*freq_min = 0.0;
		*freq_max = 28.8e6;
	}
	*gain_min = *gain_max = 0.0;
	n = L.get_tuner_gains(d, NULL);
	if (n > 0 && n <= 64 && L.get_tuner_gains(d, gains) == n) {
		*gain_min = gains[0] / 10.0;
		*gain_max = gains[n - 1] / 10.0;
	}
	L.close(d);
	return 0;
}

static void cb(unsigned char *buf, uint32_t len, void *ctx)
{
	size_t room, n = len & ~1u;

	(void)ctx;
	pthread_mutex_lock(&mutex);
	room = RING_BYTES - (r_head - r_tail);
	if (n > room) {
		lost_samples += (long long)(n - room) / 2;
		n = room;
	}
	pthread_mutex_unlock(&mutex);
	for (size_t i = 0; i < n; ) {
		size_t at = (r_head + i) % RING_BYTES, k = RING_BYTES - at;

		if (k > n - i)
			k = n - i;
		memcpy(ring + at, buf + i, k);
		i += k;
	}
	pthread_mutex_lock(&mutex);
	r_head += n;
	pthread_mutex_unlock(&mutex);
}

static volatile int reader_done;

/* the USB transfer length (bytes, 2 a sample) and the transfers in flight */
static uint32_t transfer_len(uint32_t *bufs_out)
{
	uint32_t len = ASYNC_LEN, bufs = ASYNC_BUFS;

	/* --sdr-rtl-buffer: shorter transfers (less latency), in whole 512 byte
	 * USB packets; more of them in flight, so the stream has the same room */
	if (sdr_config->rtl_buffer_ms > 0.0 && centre.rate > 0.0) {
		len = (uint32_t)(centre.rate * 2.0 * sdr_config->rtl_buffer_ms / 1000.0 + 511.0) / 512 * 512;
		if (len < 512)
			len = 512;
		if (len > ASYNC_LEN)
			len = ASYNC_LEN;
		bufs = (uint32_t)((double)ASYNC_BUFS * ASYNC_LEN / len / 4.0);
		if (bufs < ASYNC_BUFS)
			bufs = ASYNC_BUFS;
		if (bufs > 128)
			bufs = 128;
	}
	if (bufs_out)
		*bufs_out = bufs;
	return len;
}

/* one USB transfer's time (s): the samples arrive a transfer at a time; 0 when not open */
double rtl_transfer_seconds(void)
{
	if (!dev || centre.rate <= 0.0)
		return 0.0;
	return transfer_len(NULL) / 2.0 / centre.rate;
}

static void *reader(void *arg)
{
	(void)arg;
	sdr_priority_streaming();
	uint32_t bufs, len = transfer_len(&bufs);

	if (sdr_config->rtl_buffer_ms > 0.0 && centre.rate > 0.0)
		LOGP(DSDR, LOGL_INFO, "RTL-SDR: USB transfers of %u samples (%.1f ms), %u in flight\n",
		     len / 2, 1000.0 * len / 2.0 / centre.rate, bufs);
	L.read_async(dev, cb, NULL, bufs, len);
	reader_done = 1;
	return NULL;
}

static int set_frequency(double frequency)
{
	double f = frequency * (1.0 + rx_ppm / 1e6);

	if (L.set_center_freq(dev, (uint32_t)f)) {
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: frequency %.0f Hz refused\n", f);
		return -EINVAL;
	}
	centre.freq = f;
	rtl_centre_update(&centre);
	return 0;
}

int rtl_open(const char *device_args, double frequency, double rate, double gain, double bandwidth, double lo_offset)
{
	char m[256] = "", p[256] = "", s[256] = "";
	const char *why;
	uint32_t got;
	int i, index;

	if (load())
		return -EIO;
	if (L.get_device_count() < 1) {
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: no stick found\n");
		return -ENODEV;
	}
	index = find_index(device_args);
	if (index < 0 || L.open(&dev, (uint32_t)index)) {
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: cannot open stick %d\n", index);
		dev = NULL;
		return -EIO;
	}
	/* the antenna port's DC first: what is asked for, off by default */
	if (L.set_bias_tee) {
		L.set_bias_tee(dev, sdr_config->rtl_bias_tee);
		if (sdr_config->rtl_bias_tee)
			LOGP(DSDR, LOGL_NOTICE, "RTL-SDR: bias tee ON: 5 V DC on the antenna port (--sdr-rtl-bias-tee 1)\n");
	} else if (sdr_config->rtl_bias_tee)
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: this librtlsdr has no bias tee control, --sdr-rtl-bias-tee not applied\n");
	for (i = 0; i < 256; i++)
		lut[i] = (i - 127.4f) * (1.0f / 128.0f);	/* as SoapyRTLSDR */
	ring = malloc(RING_BYTES);
	if (!ring)
		return -ENOMEM;
	r_head = r_tail = 0;
	lost_samples = 0;
	/* the calibration store: the stick's serial, else its USB port, before
	 * it is tuned (sdr_cal.h) */
	{
		char serial[256] = "", port[64] = "";

		if (L.get_usb_strings(dev, m, p, serial))
			serial[0] = '\0';
		if (sdr_cal_serial_generic(serial) && sdr_cal_rtl_port(serial, port, sizeof(port)) < 0)
			port[0] = '\0';
		sdr_cal_device("rtl", serial, port, NULL, 0, 1);
	}
	rx_ppm = sdr_config->rx_ppm;
	if (L.set_sample_rate(dev, (uint32_t)rate)) {
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: rate %.0f S/s refused (225001..300000 or 900001..3200000)\n", rate);
		return -EINVAL;
	}
	got = L.get_sample_rate(dev);
	if (got != (uint32_t)rate) {
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: rate %.0f S/s asked for, the stick runs %u\n", rate, got);
		return -EINVAL;
	}
	L.set_agc_mode(dev, 0);
	manual_gain = (gain > 0.0);
	if (gain > 0.0) {
		L.set_tuner_gain_mode(dev, 1);
		L.set_tuner_gain(dev, (int)(gain * 10.0 + 0.5));
	} else
		L.set_tuner_gain_mode(dev, 0);
	if (sdr_config->rtl_direct_sampling)
		L.set_direct_sampling(dev, sdr_config->rtl_direct_sampling);
	if (lo_offset != 0.0)
		LOGP(DSDR, LOGL_NOTICE, "RTL-SDR: no tuning stage after the LO, LO offset %.0f Hz not used: the DC stays at the centre, our channel placement keeps it off the channels\n", lo_offset);
	L.get_usb_strings(dev, m, p, s);
	/* the centre correction: not with direct sampling (the tuner is off) */
	memset(&centre, 0, sizeof(centre));
	why = sdr_config->rtl_direct_sampling ? "direct sampling" : rtl_centre_refused(L.lib, tuner_name(L.get_tuner_type(dev)), m, p, &centre.v4);
	centre.allowed = !why;
	if (!why)
		rtl_centre_version(&centre, L.lib);
	centre.rate = got;
	centre.bw = bandwidth;
	if (why)
		LOGP(DSDR, LOGL_NOTICE, "RTL-SDR: %s, the stream's centre is not corrected\n", why);
	if (bandwidth > 0.0)
		L.set_tuner_bandwidth(dev, (uint32_t)bandwidth);
	if (set_frequency(frequency))
		return -EINVAL;
	LOGP(DSDR, LOGL_NOTICE, "RTL-SDR on librtlsdr: %s %s, tuner %s, rate %u S/s, centre %u Hz, tuner bandwidth %.0f Hz, gain %s, bias tee %s%s\n",
	     m, p, tuner_name(L.get_tuner_type(dev)), got, L.get_center_freq(dev), bandwidth,
	     (gain > 0.0) ? "manual" : "automatic", sdr_config->rtl_bias_tee ? "ON" : "off",
	     sdr_config->rtl_direct_sampling ? ", direct sampling" : "");
	if (gain > 0.0)
		LOGP(DSDR, LOGL_INFO, "RTL-SDR: tuner gain %.1f dB\n", L.get_tuner_gain(dev) / 10.0);
	return 0;
}

int rtl_start(void)
{
	if (!dev)
		return -ENODEV;
	if (running)
		return 0;
	L.reset_buffer(dev);
	pthread_mutex_lock(&mutex);
	r_head = r_tail = 0;
	pthread_mutex_unlock(&mutex);
	running = 1;
	reader_done = 0;
	if (pthread_create(&thread, NULL, reader, NULL)) {
		running = 0;
		return -EIO;
	}
	return 0;
}

static void stop(void)
{
	int i;

	if (!running)
		return;
	/* rtlsdr_cancel_async() is lost when rtlsdr_read_async() has not started its loop yet
	 * (a stop right after the start, e.g. a rate change): ask until the reader ends */
	for (i = 0; !reader_done && i < 500; i++) {
		L.cancel_async(dev);
		usleep(10000);
	}
	if (!reader_done)
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: the async reader does not end, waiting for it\n");
	pthread_join(thread, NULL);
	running = 0;
}

void rtl_close(void)
{
	if (!dev)
		return;
	stop();
	L.close(dev);
	dev = NULL;
	free(ring);
	ring = NULL;
}

int rtl_receive(float *buff, int max)
{
	size_t avail, n, i;

	if (!dev || max <= 0)
		return 0;
	pthread_mutex_lock(&mutex);
	avail = (r_head - r_tail) / 2;
	pthread_mutex_unlock(&mutex);
	n = (avail < (size_t)max) ? avail : (size_t)max;
	for (i = 0; i < 2 * n; i++)
		buff[i] = lut[ring[(r_tail + i) % RING_BYTES]];
	pthread_mutex_lock(&mutex);
	r_tail += 2 * n;
	pthread_mutex_unlock(&mutex);
	rtl_centre_apply(&centre, buff, (int)n);
	return (int)n;
}

long rtl_rx_take_gap(void)
{
	long long g;

	pthread_mutex_lock(&mutex);
	g = lost_samples;
	lost_samples = 0;
	pthread_mutex_unlock(&mutex);
	if (g)
		sdr_rx_overflow = 1;
	return (long)g;
}

/* Another ppm correction, from the next tune on */
void rtl_set_ppm(double ppm)
{
	rx_ppm = ppm;
}

int rtl_set_rx_frequency(double frequency)
{
	if (!dev)
		return -ENODEV;
	if (set_frequency(frequency))
		return -EINVAL;
	LOGP(DSDR, LOGL_INFO, "RX frequency set to %.0f Hz\n", centre.freq);
	return 0;
}

/* The tuner's gain steps (0.1 dB, rising) in gains[64]; how many */
static int gain_steps(int *gains)
{
	int n = L.get_tuner_gains(dev, NULL);

	return (n > 0 && n <= 64) ? L.get_tuner_gains(dev, gains) : 0;
}

/* What the tuner has set; 0 or -errno */
int rtl_get_front_end(struct sdr_front_end *f)
{
	int gains[64], n;

	if (!dev)
		return -ENODEV;
	n = gain_steps(gains);
	if (manual_gain)
		f->gain = L.get_tuner_gain(dev) / 10.0;
	if (n > 0) {
		f->gain_min = gains[0] / 10.0;
		f->gain_max = gains[n - 1] / 10.0;
	}
	if (centre.bw > 0.0)
		f->bandwidth = centre.bw;
	return 0;
}

/* Another gain (dB) while the stream runs, the tuner's nearest step; 0: automatic. 0 or -errno */
int rtl_set_gain(double gain)
{
	int gains[64], n, i, want, best;

	if (!dev)
		return -ENODEV;
	if (gain == 0.0) {
		if (L.set_tuner_gain_mode(dev, 0))
			return -EIO;
		manual_gain = 0;
		return 0;
	}
	want = best = lrint(gain * 10.0);
	n = gain_steps(gains);
	for (i = 0; i < n; i++) {
		if (i == 0 || abs(gains[i] - want) < abs(best - want))
			best = gains[i];
	}
	if (L.set_tuner_gain_mode(dev, 1) || L.set_tuner_gain(dev, best))
		return -EIO;
	manual_gain = 1;
	return 0;
}

/* Another bandwidth of the tuner's filter (Hz) while the stream runs; 0 or -errno */
int rtl_set_bandwidth(double bandwidth)
{
	if (!dev)
		return -ENODEV;
	if (L.set_tuner_bandwidth(dev, (uint32_t)bandwidth))
		return -EIO;
	centre.bw = bandwidth;
	rtl_centre_update(&centre);
	return 0;
}

int rtl_set_rx_rate(double rate, double bandwidth)
{
	int was = running, rc = 0;

	if (!dev)
		return -ENODEV;
	stop();
	if (L.set_sample_rate(dev, (uint32_t)rate) || L.get_sample_rate(dev) != (uint32_t)rate) {
		LOGP(DSDR, LOGL_ERROR, "RTL-SDR: rate %.0f S/s not set\n", rate);
		rc = -EINVAL;
	}
	if (!rc && bandwidth > 0.0) {
		centre.bw = bandwidth;
		L.set_tuner_bandwidth(dev, (uint32_t)bandwidth);
	}
	if (!rc) {
		centre.rate = rate;
		rtl_centre_update(&centre);
		LOGP(DSDR, LOGL_INFO, "RX rate set to %.0f Hz\n", rate);
	}
	if (was)
		rtl_start();
	return rc;
}
