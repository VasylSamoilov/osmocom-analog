/* The RX rate changed on an open device: set, and refused by the device (the reception goes on) */

#define rtl_set_rx_rate device_set_rate
#define rtl_receive device_receive
#include "../libsdr/sdr.c"
#undef rtl_set_rx_rate
#undef rtl_receive

/* the main program's part */
int use_sdr = 1;
sender_t *get_sender_by_empfangsfrequenz(double __attribute__((unused)) freq) { return NULL; }

static int fails;

/* A device that takes the rates 1 and 2 MS/s; a refused rate stops its stream until a rate is set */
static volatile int device_rate, device_streams;

int device_set_rate(double rate, double __attribute__((unused)) bandwidth)
{
	device_streams = (rate == 1000000.0 || rate == 2000000.0);
	if (!device_streams)
		return -EIO;
	device_rate = rate;
	return 0;
}

int device_receive(float *buff, int max)
{
	int num = (max < 1000) ? max : 1000;

	usleep(1000);
	if (!device_streams)
		return 0;
	memset(buff, 0, sizeof(*buff) * 2 * num);
	return num;
}

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* samples arrive in the ring within a second */
static int receives(sdr_t *sdr)
{
	int in = sdr->thread_read.in, i;

	for (i = 0; i < 1000; i++) {
		sdr->thread_read.out = sdr->thread_read.in;
		if (sdr->thread_read.in != in)
			return 1;
		usleep(1000);
	}
	return 0;
}

/* The SDR's rate for a signal that needs 360 kHz with its filter (FM with RDS), in steps of 240 kHz x 2^k */
static void test_selection(void)
{
	static double rtl_rates[] = { 960000, 1024000, 1152000, 2400000 };
	sdr_rate_info_t range = { .min_rate = 62500, .max_rate = 61440000, .is_continuous = 1 };
	sdr_rate_info_t list = { .rates = rtl_rates, .num_rates = 4, .min_rate = 960000, .max_rate = 2400000 };
	int rate = 0;

	check(sdr_select_optimal_rate(360000, 0, 240000, &range, sdr_device_rule(SDR_API_UHD, NULL), &rate) == 0 && rate == 480000, "480 kS/s of a device with any rate");
	check(sdr_select_optimal_rate(360000, 0, 240000, &list, sdr_device_rule(SDR_API_RTL, NULL), &rate) == 0 && rate == 960000, "960 kS/s of a device with a list of rates");
}

int main(void)
{
	static sdr_t sdr;
	static sdr_config_t config;
	pthread_t tid;

	test_selection();
	sdr_config = &config;
	rx_driver = 4;
	device_rate = config.samplerate = sdr.samplerate = sdr.rx_rate = sdr.rx_rate_open = 2000000;
	device_streams = 1;
	sdr.threads = 1;
	sdr.band_rx_init = sdr.band_rx_pass = 1;
	sdr.rx_max_in = 4000;
	sdr.thread_read.buffer_size = 2 * 65536;
	sdr.thread_read.buffer = calloc(sdr.thread_read.buffer_size, sizeof(*sdr.thread_read.buffer));
	sdr.thread_read.buffer2 = calloc(2 * sdr.rx_max_in, sizeof(*sdr.thread_read.buffer2));
	sdr.thread_read.running = 1;
	pthread_create(&tid, NULL, sdr_read_child, &sdr);
	check(receives(&sdr), "receives at 2 MS/s");

	check(sdr_set_rx_rate(&sdr, 1000000) == 0 && sdr.rx_rate == 1000000 && device_rate == 1000000, "1 MS/s is set");
	check(receives(&sdr), "receives at 1 MS/s");
	check(sdr_set_rx_rate(&sdr, 1500000) < 0, "1.5 MS/s is refused");
	check(sdr.rx_rate == 1000000 && sdr.samplerate == 1000000 && config.samplerate == 1000000 && device_rate == 1000000, "the rate is still 1 MS/s");
	check(receives(&sdr), "receives after the refusal");
	check(sdr_set_rx_rate(&sdr, 2000000) == 0 && receives(&sdr), "2 MS/s is set and received");

	if (sdr.thread_read.running) {
		sdr.thread_read.running = 0;
		while (!sdr.thread_read.exit)
			usleep(1000);
	}
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
