/* SDR options that contradict each other end the program with a failure status */

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <errno.h>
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

/* A ppm option takes a finite number from -1000 to 1000 */
static void check_ppm(void)
{
	static const int ids[] = { 1547, 1548, 1549 };	/* OPT_SDR_PPM, OPT_SDR_TX_PPM, OPT_SDR_RX_PPM of sdr_config.c */
	static const char *const names[] = { "--sdr-ppm", "--sdr-tx-ppm", "--sdr-rx-ppm" };
	static const char *const bad[] = { "", "abc", "1.5x", "1 ", "nan", "inf", "-inf", "1e999", "1000.5", "-1000.5", "1e4" };
	static const struct { const char *arg; double v; } good[] = {
		{ "0", 0.0 }, { "-0", 0.0 }, { "-2.5", -2.5 }, { "3.25", 3.25 }, { "1000", 1000.0 }, { "-1000", -1000.0 },
	};
	unsigned int i, j, k;

	for (i = 0; i < 3; i++) {
		for (j = 0; j < sizeof(bad) / sizeof(bad[0]); j++) {
			char *argv[] = { (char *)bad[j] };
			int ok;

			sdr_config_init();
			ok = sdr_config_handle_options(ids[i], 0, argv) == -EINVAL && !sdr_config->ppm_given
			  && !sdr_config->tx_ppm_given && !sdr_config->rx_ppm_given
			  && sdr_config->ppm == 0.0 && sdr_config->tx_ppm == 0.0 && sdr_config->rx_ppm == 0.0;
			if (!ok)
				fails++;
			printf("%s  %s '%s' refused\n", ok ? "ok  " : "FAIL", names[i], bad[j]);
		}
		for (k = 0; k < sizeof(good) / sizeof(good[0]); k++) {
			char *argv[] = { (char *)good[k].arg };
			double got;
			int ok;

			sdr_config_init();
			ok = sdr_config_handle_options(ids[i], 0, argv) == 1;
			got = (i == 1) ? sdr_config->tx_ppm : (i == 2) ? sdr_config->rx_ppm : sdr_config->ppm;
			ok = ok && got == good[k].v && ((i == 1) ? sdr_config->tx_ppm_given : sdr_config->rx_ppm_given);
			if (!ok)
				fails++;
			printf("%s  %s '%s' taken\n", ok ? "ok  " : "FAIL", names[i], good[k].arg);
		}
	}
}

int main(void)
{
	sdr_config_init();
	check_ppm();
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
