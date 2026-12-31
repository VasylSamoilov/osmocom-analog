/* osmo-phone: the operator's telephone on Osmo-CC, used over the control socket
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <stdint.h>
#include <errno.h>
#include <signal.h>
#include <unistd.h>
#include <osmocom/core/logging.h>
#include <osmocom/core/select.h>
#include <osmocom/core/timer.h>
#include <osmocom/cc/endpoint.h>
#include <osmocom/cc/message.h>
#include "../liblogging/logging.h"
#include "../liboptions/options.h"
#include "../libcontrol/control.h"
#include "phone.h"

#define CC_ARGS_MAX	64
#define CALL_USEC	5000	/* a packet of sound is sent every 20 ms */
#define IDLE_USEC	20000	/* no call: only messages can come */

static const char *control_where_asked;	/* --control, NULL: the default */
static const char *cc_argv[CC_ARGS_MAX];
static int cc_argc;
static volatile sig_atomic_t quit;

static void print_help(const char *arg0)
{
	printf("Usage: %s [options]\n", arg0);
	printf("\nThe operator's telephone for the networks of this package: it dials phones, and\n");
	printf("calls of phones ring here. It has no keyboard and no sound card, it is used over\n");
	printf("the control socket (osmo-ctl, docs/CONTROL.md):\n\n");
	printf("  osmo-ctl osmo-phone do phone.call to=5550101 from=100\n");
	printf("  osmo-ctl osmo-phone do phone/calls/1.answer\n");
	printf("  osmo-ctl osmo-phone do phone/calls/1.release cause=17\n");
	printf("  osmo-ctl osmo-phone stream phone/calls/1.received 10 >sound.f32\n");
	printf("  osmo-ctl osmo-phone send phone/calls/1.microphone sound.f32\n\n");
	printf("The network runs with --headless (or -o). When it and osmo-phone are the only\n");
	printf("Osmo-CC programs of the computer, they find each other without options, in any\n");
	printf("order: the first takes port 4200, the second 4201. With more programs both get\n");
	printf("their ports, each names the other one's:\n\n");
	printf("  nmt ... --headless -t 0 --cc \"local 127.0.0.1:4210\" --cc \"remote 127.0.0.1:4211\"\n");
	printf("  osmo-phone --cc \"local 127.0.0.1:4211\" --cc \"remote 127.0.0.1:4210\"\n\n");
	printf("With -t 0 the network tells when the phone rings and when it answers. Without it\n");
	printf("(-t 1) the network answers every call at once and plays the tones.\n\n");
	printf(" -h --help\n");
	printf("        This help\n");
	printf("    --config [~/]<path to config file>\n");
	printf("        Give a config file to use. If it starts with '~/', path is at home dir.\n");
	printf("        Each line in config file is one option, '-' or '--' must not be given!\n");
	printf("        (default = ~/.osmocom/analog/osmo-phone.conf) --no-config: none is read.\n");
	logging_print_help();
	printf("    --cc \"<osmo-cc arg>\" [--cc ...]\n");
	printf("        Pass arguments to Osmo-CC endpoint. Use '--cc help' for description.\n");
	control_print_help();
}

#define OPT_CC		256
#define OPT_CONTROL	257

static void add_options(void)
{
	option_add('h', "help", 0);
	option_add('v', "verbose", 1);
	option_add(OPT_CC, "cc", 1);
	option_add(OPT_CONTROL, "control", 1);
}

static int handle_options(int short_option, int argi, char **argv)
{
	int rc;

	switch (short_option) {
	case 'h':
		print_help(argv[0]);
		return 0;
	case 'v':
		rc = parse_logging_opt(argv[argi]);
		if (rc > 0)
			return 0;
		if (rc < 0) {
			fprintf(stderr, "Failed to parse logging option, please use -h for help.\n");
			return rc;
		}
		break;
	case OPT_CC:
		if (!strcasecmp(argv[argi], "help")) {
			osmo_cc_help();
			return 0;
		}
		if (cc_argc == CC_ARGS_MAX) {
			fprintf(stderr, "Too many osmo-cc args!\n");
			return -EINVAL;
		}
		cc_argv[cc_argc++] = options_strdup(argv[argi]);
		break;
	case OPT_CONTROL:
		control_where_asked = options_strdup(argv[argi]);
		break;
	default:
		return -EINVAL;
	}
	return 1;
}

static void sighandler(int __attribute__((unused)) sigset)
{
	quit = 1;
}

/* All that has come and all that is to be sent, on the sockets of Osmo-CC and of the sound */
static void cc_poll(void)
{
	int work;

	do {
		work = osmo_cc_handle();
		work |= osmo_select_main(1);
	} while (work);
}

int main(int argc, char *argv[])
{
	static osmo_cc_endpoint_t ep;
	int rc, argi, calls;

	logging_init();
	cc_argv[cc_argc++] = options_strdup("remote auto");
	add_options();
	rc = options_config_file(argc, argv, "~/.osmocom/analog/osmo-phone.conf", handle_options);
	if (rc < 0)
		return 1;
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? 1 : 0;

	rc = osmo_cc_new(&ep, OSMO_CC_VERSION, "phone", OSMO_CC_LOCATION_USER, phone_cc_msg, NULL, NULL, cc_argc, cc_argv);
	if (rc) {
		fprintf(stderr, "Failed to open the Osmo-CC socket. Quitting!\n");
		osmo_cc_delete(&ep);
		options_free();
		return 1;
	}
	LOGP(DCALL, LOGL_NOTICE, "Osmo-CC socket %s, the other side is %s.\n", ep.local_address, ep.remote_address ? ep.remote_address : "who attaches here");

	signal(SIGINT, sighandler);
	signal(SIGTERM, sighandler);
	signal(SIGHUP, SIG_IGN);
	signal(SIGPIPE, SIG_IGN);

	control_program("phone", NULL);
	phone_start(&ep);
	control_start("osmo-phone", PACKAGE_VERSION, control_where_asked);

	while (!quit) {
		cc_poll();
		calls = phone_poll(control_time());
		control_poll(control_time());
		usleep(calls ? CALL_USEC : IDLE_USEC);
	}

	phone_release_all();
	cc_poll();
	control_stop();
	phone_stop();
	osmo_cc_delete(&ep);
	options_free();
	return 0;
}
