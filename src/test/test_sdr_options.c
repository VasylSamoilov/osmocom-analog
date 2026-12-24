/* SDR options that contradict each other end the program with a failure status */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/wait.h>
#include "../libsample/sample.h"
#include "../libmobile/sender.h"
#include "../libsdr/sdr_config.h"

/* the main program's part */
int use_sdr = 0;
sender_t *get_sender_by_empfangsfrequenz(double __attribute__((unused)) freq) { return NULL; }

static int fails;

static void two_drivers(void)	{ sdr_config->uhd = sdr_config->soapy = 1; }
static void tx_and_rx_only(void) { sdr_config->uhd = sdr_config->tx_only = sdr_config->rx_only = 1; }
static void backend_driver(void) { sdr_config->backend = "x"; sdr_config->uhd = 1; }
static void split_channel(void)	{ sdr_config->uhd = sdr_config->tx_channel_given = 1; }
static void split_stream(void)	{ sdr_config->uhd = 1; sdr_config->rx_stream_args = "x"; }
static void split_tune(void)	{ sdr_config->uhd = 1; sdr_config->tx_tune_args = "x"; }
static void split_clock(void)	{ sdr_config->uhd = 1; sdr_config->tx_clock_source = "x"; }
static void two_tx(void)	{ sdr_config->split_mode = sdr_config->tx_uhd = sdr_config->tx_soapy = 1; }
static void two_rx(void)	{ sdr_config->split_mode = sdr_config->rx_uhd = sdr_config->rx_soapy = 1; }
static void both_args(void)	{ sdr_config->split_mode = sdr_config->tx_uhd = sdr_config->rx_uhd = 1; sdr_config->device_args = "x"; }

/* The status of a program that configures the SDR with these settings */
static void check(const char *what, void (*set)(void))
{
	int status = 0, ok;
	pid_t pid;

	fflush(stdout);
	pid = fork();
	if (pid == 0) {
		set();
		sdr_configure(48000);
		_exit(100);
	}
	waitpid(pid, &status, 0);
	ok = WIFEXITED(status) && WEXITSTATUS(status) == EXIT_FAILURE;
	if (!ok)
		fails++;
	printf("%s  %s: status %d\n", ok ? "ok  " : "FAIL", what, WIFEXITED(status) ? WEXITSTATUS(status) : -1);
}

int main(void)
{
	sdr_config_init();
	check("two drivers", two_drivers);
	check("TX only and RX only", tx_and_rx_only);
	check("a backend and a driver", backend_driver);
	check("a TX channel without split devices", split_channel);
	check("RX stream arguments without split devices", split_stream);
	check("TX tune arguments without split devices", split_tune);
	check("a TX clock source without split devices", split_clock);
	check("two TX drivers", two_tx);
	check("two RX drivers", two_rx);
	check("device arguments for one and for split devices", both_args);
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
