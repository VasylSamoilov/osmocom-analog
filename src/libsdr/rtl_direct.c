/* RTL-SDR straight on librtlsdr (PROTOTYPE for the comparison in
 * docs/SDR-CLOCK-CALIBRATION.md section E, selected with OSMO_RTL=direct):
 * soapy.c hands an RTL2832 device over to this file instead of streaming
 * through SoapyRTLSDR. The library is loaded at run time (librtlsdr.so.0,
 * no -dev package needed); the calls are the ones SoapyRTLSDR 0.3.3 makes:
 * rtlsdr_set_sample_rate(), rtlsdr_set_center_freq() (uint32), then
 * rtlsdr_set_tuner_bandwidth(); manual gain; no offset tuning, no direct
 * sampling, no rtlsdr_set_freq_correction(). The async reader fills a ring
 * of 8 bit IQ; samples lost when it is full are counted and handed to
 * sdr.c as a gap (zero-filled there), so the sample time line stays. */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <dlfcn.h>
#include <pthread.h>
#include "../liblogging/logging.h"
#include "rtl_direct.h"

typedef struct rtlsdr_dev rtlsdr_dev_t;
typedef void (*rtlsdr_read_async_cb_t)(unsigned char *buf, uint32_t len, void *ctx);

static struct {
	void *lib;
	uint32_t (*get_device_count)(void);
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
	int (*set_agc_mode)(rtlsdr_dev_t *dev, int on);
	int (*reset_buffer)(rtlsdr_dev_t *dev);
	int (*read_async)(rtlsdr_dev_t *dev, rtlsdr_read_async_cb_t cb, void *ctx, uint32_t buf_num, uint32_t buf_len);
	int (*cancel_async)(rtlsdr_dev_t *dev);
	int (*get_tuner_type)(rtlsdr_dev_t *dev);
} L;

#define RING_BYTES	(1 << 24)	/* 8 M samples: 8 s at 1 MS/s */
#define ASYNC_BUFS	15
#define ASYNC_LEN	(16 * 16384)	/* as SoapyRTLSDR */

static rtlsdr_dev_t *dev;
static pthread_t thread;
static int running;
static uint8_t *ring;
static size_t r_head, r_tail;	/* bytes written / read, mod 2^64 */
static long long lost_samples;
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static float lut[256];
static double bw_set;

static int load(void)
{
	if (L.lib)
		return 0;
	L.lib = dlopen("librtlsdr.so.0", RTLD_NOW);
	if (!L.lib) {
		LOGP(DSOAPY, LOGL_ERROR, "RTL-SDR direct: cannot load librtlsdr.so.0: %s\n", dlerror());
		return -EIO;
	}
#define SYM(x) do { *(void **)&L.x = dlsym(L.lib, "rtlsdr_" #x); if (!L.x) { LOGP(DSOAPY, LOGL_ERROR, "RTL-SDR direct: rtlsdr_" #x " missing\n"); return -EIO; } } while (0)
	SYM(get_device_count); SYM(open); SYM(close); SYM(set_sample_rate); SYM(get_sample_rate);
	SYM(set_center_freq); SYM(get_center_freq); SYM(set_tuner_bandwidth); SYM(set_tuner_gain_mode);
	SYM(set_tuner_gain); SYM(get_tuner_gain); SYM(set_agc_mode); SYM(reset_buffer); SYM(read_async);
	SYM(cancel_async); SYM(get_tuner_type);
#undef SYM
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

static void *reader(void *arg)
{
	(void)arg;
	L.read_async(dev, cb, NULL, ASYNC_BUFS, ASYNC_LEN);
	return NULL;
}

int rtl_direct_open(double frequency, double rate, double gain, double bandwidth)
{
	uint32_t got;
	int i;

	if (load())
		return -EIO;
	if (L.get_device_count() < 1) {
		LOGP(DSOAPY, LOGL_ERROR, "RTL-SDR direct: no device\n");
		return -ENODEV;
	}
	if (L.open(&dev, 0)) {
		LOGP(DSOAPY, LOGL_ERROR, "RTL-SDR direct: cannot open device 0\n");
		dev = NULL;
		return -EIO;
	}
	for (i = 0; i < 256; i++)
		lut[i] = (i - 127.4f) * (1.0f / 128.0f);
	ring = malloc(RING_BYTES);
	if (!ring)
		return -ENOMEM;
	r_head = r_tail = 0;
	lost_samples = 0;
	if (L.set_sample_rate(dev, (uint32_t)rate)) {
		LOGP(DSOAPY, LOGL_ERROR, "RTL-SDR direct: rate %.0f refused\n", rate);
		return -EINVAL;
	}
	got = L.get_sample_rate(dev);
	if (got != (uint32_t)rate) {
		LOGP(DSOAPY, LOGL_ERROR, "RTL-SDR direct: rate %.0f, the device runs %u\n", rate, got);
		return -EINVAL;
	}
	L.set_agc_mode(dev, 0);
	L.set_tuner_gain_mode(dev, 1);
	L.set_tuner_gain(dev, (int)(gain * 10.0));
	if (L.set_center_freq(dev, (uint32_t)frequency)) {
		LOGP(DSOAPY, LOGL_ERROR, "RTL-SDR direct: frequency %.0f refused\n", frequency);
		return -EINVAL;
	}
	bw_set = bandwidth;
	if (bandwidth > 0.0)
		L.set_tuner_bandwidth(dev, (uint32_t)bandwidth);
	LOGP(DSOAPY, LOGL_NOTICE, "RTL-SDR direct (librtlsdr, no SoapyRTLSDR): tuner type %d, rate %u, centre %u Hz, tuner bandwidth %.0f, gain %.1f dB\n",
	     L.get_tuner_type(dev), got, L.get_center_freq(dev), bandwidth, L.get_tuner_gain(dev) / 10.0);
	return 0;
}

int rtl_direct_start(void)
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
	if (pthread_create(&thread, NULL, reader, NULL)) {
		running = 0;
		return -EIO;
	}
	return 0;
}

static void stop(void)
{
	if (!running)
		return;
	L.cancel_async(dev);
	pthread_join(thread, NULL);
	running = 0;
}

void rtl_direct_close(void)
{
	if (!dev)
		return;
	stop();
	L.close(dev);
	dev = NULL;
	free(ring);
	ring = NULL;
}

int rtl_direct_receive(float *buff, int max)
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
	return (int)n;
}

long rtl_direct_take_gap(void)
{
	long long g;

	pthread_mutex_lock(&mutex);
	g = lost_samples;
	lost_samples = 0;
	pthread_mutex_unlock(&mutex);
	return (long)g;
}

int rtl_direct_set_frequency(double frequency)
{
	if (!dev)
		return -ENODEV;
	return L.set_center_freq(dev, (uint32_t)frequency) ? -EINVAL : 0;
}

int rtl_direct_set_rate(double rate, double bandwidth)
{
	int was = running, rc = 0;

	if (!dev)
		return -ENODEV;
	stop();
	if (L.set_sample_rate(dev, (uint32_t)rate) || L.get_sample_rate(dev) != (uint32_t)rate)
		rc = -EINVAL;
	if (!rc && bandwidth > 0.0) {
		bw_set = bandwidth;
		L.set_tuner_bandwidth(dev, (uint32_t)bandwidth);
	}
	if (was)
		rtl_direct_start();
	return rc;
}
