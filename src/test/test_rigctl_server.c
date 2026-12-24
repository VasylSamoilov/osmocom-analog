/* The rigctl server: serial endpoint, answers to a slow client, numbers that are none */

#define _GNU_SOURCE
#include "../radio/rigctl_server.c"

/* The parts of the radio the server calls, none of them used here */
int radio_tx_key(radio_t *radio, int on, char *err, size_t len) { (void)radio; (void)on; (void)err; (void)len; return 0; }
int radio_tx_play(radio_t *radio, const char *file, char *err, size_t len) { (void)radio; (void)file; (void)err; (void)len; return 0; }
int radio_tx_schedule(radio_t *radio, const char *when, double seconds, const char *file, char *err, size_t len) { (void)radio; (void)when; (void)seconds; (void)file; (void)err; (void)len; return 0; }
int radio_tx_apply(radio_t *radio, const txctl_cfg_t *c, char *err, size_t len) { (void)radio; (void)c; (void)err; (void)len; return 0; }
int radio_rx_record_apply(radio_t *radio, const msgrec_cfg_t *c, char *err, size_t len) { (void)radio; (void)c; (void)err; (void)len; return 0; }
int radio_rx_squelch_apply(radio_t *radio, const fmsql_cfg_t *c, char *err, size_t len) { (void)radio; (void)c; (void)err; (void)len; return 0; }
int radio_sca_apply(radio_t *radio, int idx, const sca_cfg_t *c, char *err, size_t len) { (void)radio; (void)idx; (void)c; (void)err; (void)len; return 0; }
void radio_tx_status_line(radio_t *radio, char *buf, size_t len) { (void)radio; (void)buf; (void)len; }
void radio_rx_record_status_line(radio_t *radio, char *buf, size_t len) { (void)radio; (void)buf; (void)len; }
void radio_sca_status_line(radio_t *radio, int idx, char *buf, size_t len) { (void)radio; (void)idx; (void)buf; (void)len; }
void radio_sca_reset_counters(radio_t *radio, int idx) { (void)radio; (void)idx; }

static int fails;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static double tuned;

static int tune(double freq, void *arg)
{
	(void)arg;
	tuned = freq;
	return 0;
}

/* Send a command line through a serial device and return the answer */
static const char *ask(rigctl_server_t *srv, int terminal, const char *command)
{
	static char answer[256];
	int len = 0, i;

	if (write(terminal, command, strlen(command)) < 0)
		return "";
	/* the terminal passes data on with a delay */
	for (i = 0; i < 100 && len <= 0; i++) {
		rigctl_server_poll(srv);
		usleep(10000);
		len = read(terminal, answer, sizeof(answer) - 1);
	}
	answer[len > 0 ? len : 0] = '\0';
	return answer;
}

static void test_serial(void)
{
	static rigctl_server_t srv;
	rigctl_callbacks_t cb = { .set_rx_freq = tune };
	char endpoint[128];
	int terminal = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK), other[4], i, lost = 0;

	if (terminal < 0 || grantpt(terminal) || unlockpt(terminal)) {
		check(0, "pseudo terminal");
		return;
	}
	snprintf(endpoint, sizeof(endpoint), "%s,9600,8N1", ptsname(terminal));
	check(rigctl_server_init(&srv, endpoint, NULL) == 0, "serial endpoint opened");
	rigctl_server_set_mode_flags(&srv, 0, 1);
	rigctl_server_set_callbacks(&srv, &cb);
	rigctl_server_poll(&srv);
	rigctl_server_poll(&srv);
	check(srv.clients[0].fd != RIGCTL_FD_NONE, "serial endpoint open while no data arrives");
	check(!strcmp(ask(&srv, terminal, "F 98000000\n"), "RPRT 0\n") && tuned == 98e6, "frequency set");
	check(!strcmp(ask(&srv, terminal, "F nan\n"), "RPRT 1\n") && tuned == 98e6, "nan refused as a frequency");
	check(!strcmp(ask(&srv, terminal, "F inf\n"), "RPRT 1\n") && tuned == 98e6, "inf refused as a frequency");
	check(!strcmp(ask(&srv, terminal, "L SQL nan\n"), "RPRT 1\n"), "nan refused as a level");
	check(!strcmp(ask(&srv, terminal, "F 99000000.000000\n"), "RPRT 0\n") && tuned == 99e6, "frequency with decimals set");
	check(!strcmp(ask(&srv, terminal, "F 98MHz\n"), "RPRT 1\n") && tuned == 99e6, "text after a frequency refused");
	check(!strcmp(ask(&srv, terminal, "L SQL -50dB\n"), "RPRT 1\n") && srv.squelch_level == -150.0, "text after a level refused");
	close(terminal);
	rigctl_server_poll(&srv);
	check(srv.clients[0].fd == RIGCTL_FD_NONE, "serial endpoint closed when the device is gone");
	/* the next descriptors opened get the numbers of the closed ones */
	for (i = 0; i < 4; i++)
		other[i] = open("/dev/null", O_RDONLY);
	rigctl_server_cleanup(&srv);
	for (i = 0; i < 4; i++) {
		if (fcntl(other[i], F_GETFD) < 0)
			lost++;
		close(other[i]);
	}
	check(!lost, "other files stay open at the end");
}

static double tuned_tx;

static int tune_tx(double freq, void *arg)
{
	(void)arg;
	tuned_tx = freq;
	return 0;
}

/* The user's frequency is the one on the air, the callbacks get the device's */
static void test_upconverter(void)
{
	static rigctl_server_t srv;
	rigctl_callbacks_t cb = { .set_rx_freq = tune, .set_tx_freq = tune_tx };
	rigctl_sdr_caps_t caps = { .rx_upconverter = 125e6, .tx_upconverter = 100e6 };
	char endpoint[128];
	int terminal = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);

	if (terminal < 0 || grantpt(terminal) || unlockpt(terminal)) {
		check(0, "pseudo terminal");
		return;
	}
	snprintf(endpoint, sizeof(endpoint), "%s,9600,8N1", ptsname(terminal));
	check(rigctl_server_init(&srv, endpoint, NULL) == 0, "with upconverters of 125 (RX) and 100 MHz (TX)");
	rigctl_server_set_mode_flags(&srv, 1, 1);
	rigctl_server_set_callbacks(&srv, &cb);
	rigctl_server_set_sdr_caps(&srv, &caps);
	rigctl_server_set_frequency(&srv, 132e6, 0.0);
	check(!strcmp(ask(&srv, terminal, "f\n"), "7000000\n") && !strcmp(ask(&srv, terminal, "i\n"), "7000000\n"), "both on the frequency of the start");
	check(!strcmp(ask(&srv, terminal, "F 7100000\n"), "RPRT 0\n") && tuned == 132.1e6 && tuned_tx == 107.1e6, "each direction with its own offset");
	check(!strcmp(ask(&srv, terminal, "I 7200000\n"), "RPRT 0\n") && tuned == 132.1e6 && tuned_tx == 107.2e6, "split: the transmitter alone");
	check(!strcmp(ask(&srv, terminal, "S 0 VFOA\n"), "RPRT 0\n") && tuned_tx == 107.1e6, "split off: back to the receiver's frequency");
	close(terminal);
	rigctl_server_cleanup(&srv);
}

/* A client that reads late gets every byte of the answers, in order */
static void test_slow_client(void)
{
	static rigctl_server_t srv;
	rigctl_client_t *c = &srv.clients[0];
	char text[64], buf[4096];
	int pair[2], size = 1, i, k, len, n = 0, bad = 0, received = 0, polls = 0;

	if (rigctl_server_init(&srv, "127.0.0.1:0", NULL) < 0
	 || socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, pair) < 0) {
		check(0, "server and socket pair");
		return;
	}
	setsockopt(pair[0], SOL_SOCKET, SO_SNDBUF, &size, sizeof(size));
	c->fd = pair[0];
	srv.num_clients = 1;
	for (i = 0; i < 2000; i++) {
		while (rigctl_ring_free(&c->tx_ring) < 8) {
			rigctl_server_poll(&srv);
			/* the client reads once in 20 polls */
			if (++polls % 20)
				continue;
			len = read(pair[1], buf, sizeof(buf));
			for (k = 0; k < len; k++, received++)
				bad += buf[k] != "0123456\n"[received % 8];
		}
		n += snprintf(text, sizeof(text), "0123456\n");
		tx_write_str(c, text);
	}
	for (i = 0; i < 1000; i++) {
		rigctl_server_poll(&srv);
		len = read(pair[1], buf, sizeof(buf));
		for (k = 0; k < len; k++, received++)
			bad += buf[k] != "0123456\n"[received % 8];
	}
	printf("      %d bytes sent, %d received, %d wrong\n", n, received, bad);
	check(n == received && !bad, "slow client gets all answers");
	close(pair[1]);
	rigctl_server_cleanup(&srv);
}

int main(void)
{
	test_serial();
	test_upconverter();
	test_slow_client();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
