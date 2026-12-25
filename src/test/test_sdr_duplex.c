/* What libsdr does with a radio that has one direction, one at a time, or no time stamps; the radio is the
 * SoapySDR driver in soapy/duplextest.cpp, no other driver is loaded. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <SoapySDR/Device.h>
#include "../libsample/sample.h"
#include "../libfm/fm.h"
#include "../libmobile/sender.h"
#include "../liblogging/logging.h"
#include "../libsdr/sdr.h"
#include "../libsdr/sdr_config.h"

#define DSP_RATE	48000
#define BUFFER		(DSP_RATE / 20)

/* the main program's part */
int use_sdr = 1;
sender_t *get_sender_by_empfangsfrequenz(double __attribute__((unused)) freq) { return NULL; }

static int fails = 0;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* A counter of the test driver */
static int counter(SoapySDRDevice *device, const char *name)
{
	char *text = SoapySDRDevice_readSetting(device, name);
	int value = atoi(text);

	free(text);
	return value;
}

typedef struct result {
	int		opened, started;
	sdr_state_t	state;
	int		rx_samples, tx_samples, timed, refused;
} result_t;

/* A program with one channel runs for half a second; dir_tx and dir_rx are its directions */
static result_t run(const char *args, int dir_tx, int dir_rx, int split)
{
	double tx[1] = { 450e6 }, rx[1] = { 440e6 };
	static sample_t down[BUFFER], up[BUFFER];
	static uint8_t power[BUFFER];
	sample_t *down_p[1] = { down }, *up_p[1] = { up };
	uint8_t *power_p[1] = { power };
	int am[1] = { 0 }, on[1] = { 1 }, i, num;
	double level[1];
	result_t r = { 0 };
	SoapySDRDevice *device;
	SoapySDRKwargs kwargs;
	void *sdr;

	memset(power, 1, sizeof(power));
	sdr_config_init();
	sdr_config->samplerate = sdr_config->tx_samplerate = sdr_config->rx_samplerate = 10 * DSP_RATE;
	if (split) {
		sdr_config->split_mode = 1;
		sdr_config->tx_soapy = sdr_config->rx_soapy = 1;
		sdr_config->tx_device_args = sdr_config->rx_device_args = args;
		sdr_config->tx_stream_args = sdr_config->rx_stream_args = "";
		sdr_config->tx_tune_args = sdr_config->rx_tune_args = "";
	} else {
		sdr_config->soapy = 1;
		sdr_config->device_args = args;
	}
	sdr_config_directions(dir_tx, dir_rx);
	/* the same arguments give the same device, so its counters can be read */
	kwargs = SoapySDRKwargs_fromString(args);
	device = SoapySDRDevice_make(&kwargs);
	SoapySDRKwargs_clear(&kwargs);
	if (!device) {
		printf("The test driver is not found.\n");
		exit(1);
	}
	sdr = sdr_open(0, NULL, tx, rx, am, 1, 0.0, DSP_RATE, BUFFER, 1.0, 5000.0, 3000.0, 0.0);
	r.opened = (sdr != NULL);
	if (sdr) {
		r.started = (sdr_start(sdr) == 0);
		for (i = 0; r.started && i < 250; i++) {
			sdr_read(sdr, up_p, BUFFER, 1, level);
			num = sdr_get_tosend(sdr, BUFFER);
			if (num > 0)
				sdr_write(sdr, down_p, power_p, num, NULL, on, 1);
			usleep(2000);
		}
		sdr_get_state(sdr, &r.state);
		sdr_close(sdr);
	}
	r.rx_samples = counter(device, "rx_samples");
	r.tx_samples = counter(device, "tx_samples");
	r.timed = counter(device, "tx_timed");
	r.refused = counter(device, "refused");
	SoapySDRDevice_unmake(device);
	free(sdr_config);
	printf("%s, %s%s%s: rx %d samples, tx %d samples, %d writes timed\n", args, dir_tx ? "TX" : "", dir_rx ? "RX" : "", split ? ", two devices" : "",
		r.rx_samples, r.tx_samples, r.timed);
	return r;
}

static int duplex_is(const sdr_direction_state_t *s, const char *duplex)
{
	return s->used && s->duplex && !strcmp(s->duplex, duplex);
}

/* Enough samples for the half second, at 480 kS/s */
#define MANY	100000

int main(void)
{
	result_t r;

	setenv("SOAPY_SDR_ROOT", "/nonexistent", 1);
	setenv("SOAPY_SDR_PLUGIN_PATH", "./soapy", 1);
	setenv("OSMOCOM_CALIBRATION_DIR", "/nonexistent", 1);
	logging_init();
	fm_init(0);

	r = run("driver=duplextest,duplex=full,time=1", 1, 1, 0);
	check(r.started && r.rx_samples > MANY && r.tx_samples > MANY && r.timed > 0, "full duplex with time stamps: both directions, the TX is timed");
	check(duplex_is(&r.state.rx, "full") && duplex_is(&r.state.tx, "full") && r.state.time_stamps, "told in the state");
	r = run("driver=duplextest,duplex=full,time=0", 1, 1, 0);
	check(r.started && r.rx_samples > MANY && r.tx_samples > MANY && !r.timed && !r.state.time_stamps, "without time stamps: both directions, not timed");
	r = run("driver=duplextest,duplex=full,time=1", 1, 0, 0);
	check(r.started && r.rx_samples > MANY && r.tx_samples > MANY && r.timed > 0, "TX only: the RX stream is the clock");
	r = run("driver=duplextest,duplex=full,time=0", 1, 0, 0);
	check(r.started && !r.rx_samples && r.tx_samples > MANY && !r.state.rx.used, "TX only without time stamps: no RX stream");
	r = run("driver=duplextest,duplex=full,time=0,says=1", 1, 0, 0);
	check(r.started && r.tx_samples > MANY && !r.timed && !r.state.time_stamps, "TX only, the driver promises time stamps and gives none: it sends");
	r = run("driver=duplextest,duplex=full,time=1,says=0", 1, 0, 0);
	check(r.started && r.tx_samples > MANY && !r.timed, "TX only, the driver denies its time stamps: it sends");

	r = run("driver=duplextest,duplex=half,time=0", 1, 1, 0);
	check(!r.opened && !r.refused, "half duplex: both directions are refused at the open");
	r = run("driver=duplextest,duplex=half,time=0", 1, 1, 1);
	check(!r.opened && !r.refused, "also when the same radio is given for each");
	r = run("driver=duplextest,duplex=half,time=1", 1, 0, 0);
	check(r.started && !r.rx_samples && r.tx_samples > MANY && !r.refused && duplex_is(&r.state.tx, "half"), "half duplex, TX only: no RX stream, also with time stamps");
	r = run("driver=duplextest,duplex=half,time=0", 0, 1, 0);
	check(r.started && r.rx_samples > MANY && !r.tx_samples && duplex_is(&r.state.rx, "half"), "half duplex, RX only");

	r = run("driver=duplextest,duplex=rx,time=1", 0, 1, 0);
	check(r.started && r.rx_samples > MANY && duplex_is(&r.state.rx, "rx"), "a receiver receives");
	r = run("driver=duplextest,duplex=rx,time=1", 1, 0, 0);
	check(!r.opened, "a receiver cannot send");
	r = run("driver=duplextest,duplex=rx,time=1", 1, 1, 0);
	check(!r.opened, "nor do both");
	r = run("driver=duplextest,duplex=tx,time=0", 1, 0, 0);
	check(r.started && r.tx_samples > MANY && duplex_is(&r.state.tx, "tx"), "a transmitter sends");
	r = run("driver=duplextest,duplex=tx,time=0", 0, 1, 0);
	check(!r.opened, "a transmitter cannot receive");

	fm_exit();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
