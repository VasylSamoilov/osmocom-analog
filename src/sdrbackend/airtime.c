/* osmo-sdr-airtime: air time on an SDR backend from the command line
 * (status, a claim held, force release); docs/SDR-BACKEND.md, "Air time"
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
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include "../libsdr/sdr_backend.h"

static volatile int quit;

static void sighandler(int __attribute__((unused)) sig)
{
	quit = 1;
}

static void usage(const char *app)
{
	printf("Usage: %s [--socket <name>] [--name <name>] status\n", app);
	printf("       %s [--socket <name>] [--name <name>] claim <MHz> [<ms>]\n", app);
	printf("       %s [--socket <name>] [--name <name>] force-release <MHz>\n", app);
	printf("\nAir time on an SDR backend (docs/SDR-BACKEND.md, \"Air time\"): who may send on a\n");
	printf("TX frequency. Cooperative: the backend sends everything as before, it only logs\n");
	printf("and counts sending without the grant and sending at the same time.\n\n");
	printf("    status\n");
	printf("        Every frequency the backend knows: holder, queue, who sends, counters.\n");
	printf("    claim <MHz> [<ms>]\n");
	printf("        Wait for the grant and hold it for <ms> (0 or none: until CTRL+c),\n");
	printf("        then release it. A claim lasts as long as this program runs.\n");
	printf("    force-release <MHz>\n");
	printf("        Take the grant away from its holder; the next one queued gets it.\n");
	printf("    --socket <name>\n");
	printf("        The backend's socket (default = @osmocom-sdr-backend)\n");
	printf("    --name <name>\n");
	printf("        Our name in the backend's log and status (default = airtime)\n");
	printf("\nExit code: 0 done, 1 bad arguments, 2 no backend or refused, 3 revoked.\n");
}

static void show(const sdr_air_msg_t *m)
{
	switch (m->type) {
	case SDR_AIR_QUEUED:
		printf("%.4f MHz: queued, position %d, holder '%s'\n", m->freq / 1e6, m->position, m->holder);
		break;
	case SDR_AIR_GRANTED:
		if (m->ms)
			printf("%.4f MHz: granted for %d ms\n", m->freq / 1e6, m->ms);
		else
			printf("%.4f MHz: granted until released\n", m->freq / 1e6);
		break;
	case SDR_AIR_REVOKED:
		printf("%.4f MHz: force released by '%s'\n", m->freq / 1e6, m->name);
		break;
	case SDR_AIR_REFUSED:
		printf("refused: %s\n", m->text);
		break;
	case SDR_AIR_ENTRY:
		printf("%.4f MHz: ", m->freq / 1e6);
		if (m->holder[0]) {
			if (m->ms)
				printf("held by '%s' for %.3f s of %.3f s", m->holder, m->held_s, m->ms / 1000.0);
			else
				printf("held by '%s' for %.3f s", m->holder, m->held_s);
		} else
			printf("free");
		printf(", %d waiting, %d program(s) with TX on it, %d sending\n", m->waiting, m->tx_programs, m->sending);
		printf("    grants %lld, ran out %lld, force released %lld; without the grant %.3f s, at once %.3f s\n",
		       (long long)m->grants, (long long)m->ended, (long long)m->forced, m->unclaimed_s, m->overlap_s);
		if (m->text[0])
			printf("    %s\n", m->text);
		break;
	default:
		printf("%.4f MHz: %s\n", m->freq / 1e6, sdr_air_type_name(m->type));
	}
	fflush(stdout);
}

int main(int argc, char *argv[])
{
	const char *socket_name = "@osmocom-sdr-backend", *name = "airtime", *cmd;
	char err[256];
	sdr_air_msg_t m;
	double freq = 0.0;
	int i = 1, s, ms = 0, rc;

	while (i < argc && !strncmp(argv[i], "--", 2)) {
		if (!strcmp(argv[i], "--socket") && i + 1 < argc)
			socket_name = argv[i + 1];
		else if (!strcmp(argv[i], "--name") && i + 1 < argc)
			name = argv[i + 1];
		else {
			usage(argv[0]);
			return strcmp(argv[i], "--help") ? 1 : 0;
		}
		i += 2;
	}
	if (i >= argc) {
		usage(argv[0]);
		return 1;
	}
	cmd = argv[i++];
	if (strcmp(cmd, "status")) {
		char *end;

		if (i >= argc || (freq = strtod(argv[i], &end) * 1e6) <= 0.0 || *end) {
			fprintf(stderr, "%s: give the frequency in MHz.\n", cmd);
			return 1;
		}
		i++;
		if (!strcmp(cmd, "claim") && i < argc) {
			ms = (int)strtol(argv[i], &end, 10);
			if (ms < 0 || *end) {
				fprintf(stderr, "claim: the length in ms (0: until CTRL+c).\n");
				return 1;
			}
			i++;
		}
		if (i < argc || (strcmp(cmd, "claim") && strcmp(cmd, "force-release"))) {
			usage(argv[0]);
			return 1;
		}
	}

	s = sdr_air_connect(socket_name, err, sizeof(err));
	if (s < 0) {
		fprintf(stderr, "%s\n", err);
		return 2;
	}
	signal(SIGINT, sighandler);
	signal(SIGTERM, sighandler);

	if (!strcmp(cmd, "status")) {
		int n = 0;

		sdr_air_send(s, SDR_AIR_STATUS, 0.0, 0, name);
		while ((rc = sdr_air_recv(s, &m, 2000)) > 0 && m.type == SDR_AIR_ENTRY) {
			show(&m);
			n++;
		}
		if (rc <= 0) {
			fprintf(stderr, "no answer from the backend\n");
			return 2;
		}
		if (!n)
			printf("no frequency with air time (no claims, no frequency shared by two programs)\n");
		return 0;
	}
	if (!strcmp(cmd, "force-release")) {
		sdr_air_send(s, SDR_AIR_FORCE, freq, 0, name);
		rc = sdr_air_recv(s, &m, 2000);
		if (rc <= 0) {
			fprintf(stderr, "no answer from the backend\n");
			return 2;
		}
		show(&m);
		return (m.type == SDR_AIR_DONE) ? 0 : 2;
	}

	/* claim: wait, hold, release */
	sdr_air_send(s, SDR_AIR_CLAIM, freq, ms, name);
	while (!quit) {
		rc = sdr_air_recv(s, &m, 200);
		if (rc < 0) {
			fprintf(stderr, "the backend is gone\n");
			return 2;
		}
		if (rc == 0)
			continue;
		show(&m);
		switch (m.type) {
		case SDR_AIR_REFUSED:
			return 2;
		case SDR_AIR_ENDED:
			return 0;
		case SDR_AIR_REVOKED:
			return 3;
		}
	}
	/* CTRL+c: the grant or the place in the queue given back */
	sdr_air_send(s, SDR_AIR_RELEASE, freq, 0, name);
	if (sdr_air_recv(s, &m, 2000) > 0)
		show(&m);
	close(s);
	return 0;
}
