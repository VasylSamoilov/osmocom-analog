/* osmo-sound: the sound devices of the computer for the programs of this package
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 */

#include <signal.h>
#include <stdio.h>
#include <unistd.h>
#include "../libcontrol/control.h"
#include "../liblogging/logging.h"
#include "../liboptions/options.h"
#include "card.h"
#include "sound.h"

#define PLAY_USEC	5000
#define IDLE_USEC	20000

#define OPT_CONTROL	256
#define OPT_DEVICE	257
#define OPT_OUTPUT	258
#define OPT_OUT_LEVEL	259
#define OPT_OUT_MUTE	260
#define OPT_OUT_RATE	261
#define OPT_INPUT	262
#define OPT_IN_LEVEL	263
#define OPT_IN_MUTE	264
#define OPT_IN_RATE	265

static const char *control_where_asked;	/* --control, NULL: the default */
static volatile sig_atomic_t quit;

static void print_help(const char *arg0)
{
	printf("Usage: %s [options]\n", arg0);
	printf("\nPlays the sound of the other programs of this package: the calls of osmo-phone and\n");
	printf("of a network, the receivers of osmoradio, and sends the sound of a microphone to them.\n");
	printf("Several sounds are mixed on an output, each has its level, the sample rates are\n");
	printf("converted and the clocks are evened out. A device is open only while something uses\n");
	printf("it. All this is done over the control socket (osmo-ctl,\n");
	printf("docs/CONTROL.md):\n\n");
	printf("  osmo-ctl osmo-sound get sound/out\n");
	printf("  osmo-ctl osmo-sound do sound.play program=osmo-phone stream=phone/calls/1.received\n");
	printf("  osmo-ctl osmo-sound do sound.send program=osmo-phone stream=phone/calls/1.microphone\n");
	printf("  osmo-ctl osmo-sound set sound/plays/1.level -6\n");
	printf("  osmo-ctl osmo-sound do sound/plays/1.stop\n\n");
	printf(" -h --help\n");
	printf("        This help\n");
	printf("    --config [~/]<path to config file>\n");
	printf("        Give a config file to use. If it starts with '~/', path is at home dir.\n");
	printf("        Each line in config file is one option, '-' or '--' must not be given!\n");
	printf("        (default = ~/.osmocom/analog/osmo-sound.conf) --no-config: none is read.\n");
	logging_print_help();
	printf("    --output <output>\n");
	printf("        Where a sound is played that names no output (default = 'default', the sound\n");
	printf("        of this computer). 'osmo-ctl osmo-sound get sound/out' lists them.\n");
	printf("    --device <ALSA device> [--device ...]\n");
	printf("        Offer this device too, one that is not found by itself. Its name here\n");
	printf("        has '_' for all but letters, digits and '-'.\n");
	printf("    --input <input>\n");
	printf("        The same for a sound that is taken from a device and sent to a program\n");
	printf("    --output-level <output>=<dB>  --input-level <input>=<dB>\n");
	printf("    --output-mute <output>=0 | 1  --input-mute <input>=0 | 1\n");
	printf("    --output-rate <output>=<rate>  --input-rate <input>=<rate>\n");
	printf("        Level of a device, silence, and the sample rate (samples per second)\n");
	printf("        (default = 0 dB, 0, 48000)\n");
	control_print_help();
}

static void add_options(void)
{
	option_add('h', "help", 0);
	option_add('v', "verbose", 1);
	option_add(OPT_CONTROL, "control", 1);
	option_add(OPT_DEVICE, "device", 1);
	option_add(OPT_OUTPUT, "output", 1);
	option_add(OPT_OUT_LEVEL, "output-level", 1);
	option_add(OPT_OUT_MUTE, "output-mute", 1);
	option_add(OPT_OUT_RATE, "output-rate", 1);
	option_add(OPT_INPUT, "input", 1);
	option_add(OPT_IN_LEVEL, "input-level", 1);
	option_add(OPT_IN_MUTE, "input-mute", 1);
	option_add(OPT_IN_RATE, "input-rate", 1);
}

static int handle_options(int short_option, int argi, char **argv)
{
	int rc = 0;

	switch (short_option) {
	case 'h':
		print_help(argv[0]);
		return 0;
	case 'v':
		rc = parse_logging_opt(argv[argi]);
		if (rc > 0)
			return 0;
		if (rc < 0)
			fprintf(stderr, "Failed to parse logging option, please use -h for help.\n");
		break;
	case OPT_CONTROL: control_where_asked = options_strdup(argv[argi]); break;
	case OPT_DEVICE: rc = sound_add_device(argv[argi]); break;
	case OPT_OUTPUT: rc = sound_set_standard(0, argv[argi]); break;
	case OPT_OUT_LEVEL: rc = sound_set_device(0, "level", argv[argi]); break;
	case OPT_OUT_MUTE: rc = sound_set_device(0, "mute", argv[argi]); break;
	case OPT_OUT_RATE: rc = sound_set_device(0, "rate", argv[argi]); break;
	case OPT_INPUT: rc = sound_set_standard(1, argv[argi]); break;
	case OPT_IN_LEVEL: rc = sound_set_device(1, "level", argv[argi]); break;
	case OPT_IN_MUTE: rc = sound_set_device(1, "mute", argv[argi]); break;
	case OPT_IN_RATE: rc = sound_set_device(1, "rate", argv[argi]); break;
	default: return -1;
	}
	return (rc < 0) ? rc : 1;
}

static void sighandler(int __attribute__((unused)) sigset)
{
	quit = 1;
}

int main(int argc, char *argv[])
{
	int argi, active;

	logging_init();
	add_options();
	if (options_config_file(argc, argv, "~/.osmocom/analog/osmo-sound.conf", handle_options) < 0)
		return 1;
	argi = options_command_line(argc, argv, handle_options);
	if (argi <= 0)
		return (argi < 0) ? 1 : 0;

	signal(SIGINT, sighandler);
	signal(SIGTERM, sighandler);
	signal(SIGHUP, SIG_IGN);
	signal(SIGPIPE, SIG_IGN);

	card_lock();
	control_program("sound", NULL);
	sound_start();
	config_control_add();
	control_start("osmo-sound", PACKAGE_VERSION, control_where_asked);

	while (!quit) {
		active = sound_poll(control_time());
		control_poll(control_time());
		card_unlock();
		usleep(active ? PLAY_USEC : IDLE_USEC);
		card_lock();
	}

	sound_stop();
	card_unlock();
	control_stop();
	options_free();
	return 0;
}
