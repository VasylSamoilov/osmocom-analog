/* The channels of a network on the control socket, as the program gives them to the status display */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libcontrol/control.h"
#include "../libmobile/sender.h"
#include "../libmobile/channels_control.h"

/* no call control here */
void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int cc_log_cat) { (void)cc_log_cat; }

static sender_t senders[2];
sender_t *sender_head = senders;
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
	static double now;
	ssize_t n;
	int i;

	if (send(fd, request, strlen(request), 0) < 0 || send(fd, "\n", 1, 0) < 0)
		return "";
	for (i = 0; i < 3; i++)
		control_poll(now += 1.0);
	n = recv(fd, text, sizeof(text) - 1, MSG_DONTWAIT);
	text[(n > 0) ? n : 0] = '\0';
	return text;
}

static int is(const char *addr, const char *value)
{
	char request[100], expected[700];

	snprintf(request, sizeof(request), "{\"op\":\"get\",\"addr\":\"net/%s\"}", addr);
	snprintf(expected, sizeof(expected), "\"value\":%s}", value);
	return strstr(ask(request), expected) != NULL;
}

static const char *const states[] = { "IDLE", "BUSY", "ALERT", "BUSY", NULL };
static const char *const types_of_cc[] = { "CC", NULL };
static const char *const types_of_tc[] = { "TC", "CC", NULL };

/* channels of an SDR */
static const control_component_t sdr_channels[] = { { .path = "sdr/tx/ch0" }, { .path = "sdr/rx/ch0" }, { .path = "sdr/tx/ch1" }, { .path = "sdr/tx/ch2" } };

static void test_iq_channels(void)
{
	int i;

	check(is("ch0.iq_tx", "null") && is("ch0.iq_rx", "null"), "no channel of an SDR with a sound card");
	for (i = 0; i < 4; i++)
		control_add(&sdr_channels[i]);
	check(is("ch0.iq_tx", "\"sdr/tx/ch0\"") && is("ch0.iq_rx", "\"sdr/rx/ch0\"") && is("ch1.iq_tx", "\"sdr/tx/ch1\"") && is("ch1.iq_rx", "null"),
	      "the channels of the SDR, none for a direction that is not used");
	for (i = 0; i < 4; i++)
		control_remove(&sdr_channels[i]);
}

static void show(const char *state, int phones)
{
	char number[16];
	int i;

	display_status_start();
	display_status_channel("1", "CC", "IDLE");
	display_status_channel("23", "TC", state);
	for (i = 0; i < phones; i++) {
		snprintf(number, sizeof(number), "%07d", 5550000 + i);
		display_status_subscriber(number, i ? "waits" : NULL);
	}
	display_status_end();
}

static dispmeasparam_t *last, *average, *peak, *range;

static void measure(void)
{
	static const double values[] = { 1.0, 4.0, 2.5, -INFINITY, -NAN };
	int i;

	for (i = 0; i < 5; i++) {
		display_measurements_update(last, values[4 - i], 0.0);
		display_measurements_update(average, values[i], 0.0);
		display_measurements_update(peak, values[i], 0.0);
		display_measurements_update(range, -values[i], values[i]);
	}
}

/* What the display takes and shows is not touched */
static void test_measurements(void)
{
	const char *got;

	check(is("ch0/signal.frame_level", "null") && is("ch0/signal.rf_level", "null"), "nothing measured yet");
	measure();
	channels_control_poll(10.0);
	check(is("ch0/signal.frame_level", "1") && is("ch0/signal.rf_level", "2.5") && is("ch0/signal.rx_level", "4"), "last, average and peak");
	check(is("ch0/signal.swing", "8"), "peak to peak");
	check(average->value_count == 5 && peak->value == 4.0, "the display's own values stay");
	channels_control_poll(10.5);
	check(is("ch0/signal.rf_level", "2.5"), "for a second");
	channels_control_poll(11.0);
	check(is("ch0/signal.frame_level", "1") && is("ch0/signal.rf_level", "null") && is("ch0/signal.rx_level", "null"), "a second without: only the last one stays");
	got = ask("{\"op\":\"list\",\"addr\":\"net/ch0/signal\"}");
	check(!strstr(got, "deviation"), "not what the SDR offers itself");
	check(strstr(got, "\"unit\":\"%\"") && strstr(got, "\"unit\":\"dB\"") && strstr(got, "\"unit\":\"V\""), "units");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"net/ch0\"}"), "{\"path\":\"net/ch0\",\"kind\":\"channel\",") && strstr(ask("{\"op\":\"hello\"}"), "\"root\":\"net\",\"kind\":\"network\",\"has\":[\"channels\"],"),
	      "a row of the kind channel, and hello says that there are channels");
	check(strstr(ask("{\"op\":\"list\",\"addr\":\"net/ch0\"}"), "\"streams\":[{\"name\":\"wave\"") && strstr(ask("{\"op\":\"list\",\"addr\":\"net/ch0\"}"), "{\"name\":\"sent\"") && senders[0].sent_stream && senders[0].wave_stream && senders[1].wave_stream != senders[0].wave_stream, "the signal of the decoder and the one sent as streams");
	check(strstr(ask("{\"op\":\"get\",\"addr\":\"net/ch1/signal\"}"), "\"ok\":false") != NULL, "none for a channel that measures nothing");
}

int main(void)
{
	struct sockaddr_un a = { .sun_family = AF_UNIX, .sun_path = "test_channels_control.sock" };
	const char *got;

	logging_init();
	senders[0] = (sender_t){ .next = &senders[1], .slave = &senders[1], .kanal = "1", .sendefrequenz = 463e6, .empfangsfrequenz = 453e6 };
	senders[1] = (sender_t){ .master = &senders[0], .kanal = "23", .sendefrequenz = 463.55e6 };
	senders[0].state_names = states;
	senders[0].type_names = types_of_cc;
	senders[1].type_names = types_of_tc;
	display_measurements_init(&senders[0].dispmeas, 48000, "1");
	last = display_measurements_add(&senders[0].dispmeas, "Frame Level", "%.1f %% (last)", DISPLAY_MEAS_LAST, DISPLAY_MEAS_LEFT, 0.0, 150.0, 100.0);
	average = display_measurements_add(&senders[0].dispmeas, "RF Level", "%.1f dB", DISPLAY_MEAS_AVG, DISPLAY_MEAS_LEFT, -96.0, 0.0, -INFINITY);
	peak = display_measurements_add(&senders[0].dispmeas, "RX Level", "%.1f dB", DISPLAY_MEAS_PEAK, DISPLAY_MEAS_LEFT, -96.0, 0.0, -INFINITY);
	range = display_measurements_add(&senders[0].dispmeas, "Swing", "%+.2f V", DISPLAY_MEAS_PEAK2PEAK, DISPLAY_MEAS_CENTER, -1.0, 1.0, 0.0);
	display_measurements_add(&senders[0].dispmeas, "Deviation", "%.2f KHz", DISPLAY_MEAS_PEAK2PEAK, DISPLAY_MEAS_LEFT, 0.0, 5.0, 2.5)->of_sdr = 1;
	check(channels_control_add("net", 1, 1) == 0 && control_start("test", "1", "./test_channels_control.sock") == 0, "offered");
	fd = socket(AF_UNIX, SOCK_STREAM, 0);
	if (connect(fd, (struct sockaddr *)&a, sizeof(a)) < 0)
		return 1;

	check(is("ch0.channel", "\"1\"") && is("ch0.tx_freq", "463000000") && is("ch0.rx_freq", "453000000"), "a channel and its frequencies");
	check(is("ch1.rx_freq", "null"), "one that only sends");
	check(is("ch1.state", "\"\"") && is("ch1.subscriber_count", "0"), "no state before the program has one");
	show("BUSY", 2);
	got = ask("{\"op\":\"list\",\"addr\":\"net/ch1\"}");
	check(strstr(got, "{\"name\":\"type\",\"type\":\"string\",\"choices\":[\"CC\",\"TC\"]") && strstr(got, "{\"name\":\"state\",\"type\":\"string\",\"choices\":[\"IDLE\",\"BUSY\",\"ALERT\"]"),
	      "all types and states of the network's channels, each once");
	check(is("ch0.type", "\"CC\"") && is("ch0.state", "\"IDLE\"") && is("ch0.subscribers", "[]"), "type and state");
	check(is("ch1.state", "\"BUSY\"") && is("ch1.subscribers", "[{\"number\":\"5550000\",\"state\":null},{\"number\":\"5550001\",\"state\":\"waits\"}]") && is("ch1.subscriber_count", "2"), "the phones on a channel");
	got = ask("{\"op\":\"subscribe\",\"addr\":\"net/ch1\",\"every\":0.1}");
	check(strstr(got, "\"BUSY\"") != NULL, "subscribed");
	show("IDLE", 0);
	got = ask("{\"op\":\"get\",\"addr\":\"net/ch0.state\"}");
	check(strstr(got, "changed") && strstr(got, "\"IDLE\""), "a change comes as an event");
	show("BUSY", 500);
	check(is("ch1.subscriber_count", "500"), "more phones than are listed are counted");
	got = ask("{\"op\":\"get\",\"addr\":\"net/ch1.subscribers\"}");
	check(strstr(got, "\"number\":\"5550031\",\"state\":\"waits\"}]}\n") != NULL, "32 are listed");
	ask("{\"op\":\"subscribe\",\"addr\":\"net/ch1\",\"every\":1000}");
	show("ALERT", 1);
	got = ask("{\"op\":\"hello\"}");
	check(strstr(got, "{\"event\":\"changed\",\"addr\":\"net/ch1.state\",") == got && strstr(got, "\"value\":\"ALERT\"}")
	   && strstr(got, "\"addr\":\"net/ch1.subscriber_count\",") && !strstr(got, "\"addr\":\"net/ch0"), "a new state is told at once, not at the interval");
	show("ALERT", 1);
	check(!strstr(ask("{\"op\":\"hello\"}"), "\"event\""), "shown again without a change: nothing");
	ask("{\"op\":\"unsubscribe\",\"addr\":\"net/ch1\"}");

	test_iq_channels();
	test_measurements();
	channels_control_remove();
	check(!senders[0].wave_stream && !senders[0].sent_stream, "no stream afterwards");
	senders[1].loopback = 1;
	channels_control_add("net", 1, 0);
	check(!senders[0].wave_stream && senders[0].sent_stream && senders[1].wave_stream, "a transmitter receives only its own loopback");
	channels_control_add("net", 0, 1);
	got = ask("{\"op\":\"list\",\"addr\":\"net/ch0\"}");
	check(strstr(got, "\"wave\"") && !strstr(got, "\"sent\"") && !senders[0].sent_stream, "a receiver sends nothing");
	channels_control_remove();
	check(strstr(ask("{\"op\":\"hello\"}"), "\"components\":[\"program\"]") != NULL, "nothing is left at the end");
	control_stop();
	close(fd);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
