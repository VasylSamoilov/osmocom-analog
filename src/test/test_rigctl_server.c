/* The rigctl server: serial endpoint */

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
	int len;

	if (write(terminal, command, strlen(command)) < 0)
		return "";
	rigctl_server_poll(srv);
	len = read(terminal, answer, sizeof(answer) - 1);
	answer[len > 0 ? len : 0] = '\0';
	return answer;
}

static void test_serial(void)
{
	static rigctl_server_t srv;
	rigctl_callbacks_t cb = { .set_rx_freq = tune };
	char endpoint[128];
	int terminal = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);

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
	close(terminal);
	rigctl_server_poll(&srv);
	check(srv.clients[0].fd == RIGCTL_FD_NONE, "serial endpoint closed when the device is gone");
}

int main(void)
{
	test_serial();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
