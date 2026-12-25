/* POCSAG: what follows a transmission (silence, a carrier without modulation, noise) does not become messages */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/main_mobile.h"
#include "../pocsag/pocsag.h"
#include "../pocsag/dsp.h"

#define RATE	48000
#define BLOCK	960

/* the parts of the program that are not used */
void print_help(const char __attribute__((unused)) *arg0) {}

static pocsag_t tx, rx;
static int received, fails;

static char first_line[256];

int msg_receive(const char *text)
{
	if (!received++)
		snprintf(first_line, sizeof(first_line), "%s", text);
	return 0;
}

static void setup(pocsag_t *pocsag, double polarity)
{
	pocsag->sender.kanal = "1";
	pocsag->sender.samplerate = RATE;
	pocsag->charset = pager_charset_lookup("pocsag", "generic-generic-ascii");
	pocsag->default_speed = pocsag->tx_speed = 1200;
	pocsag->default_polarity = pocsag->tx_polarity = polarity;
	dsp_init_sender(pocsag, RATE, 1200, 4500.0, polarity, 1, 1);
}

/* two messages, then 2 s of a level with noise (1.0 = the deviation) */
static void run(const char *what, double polarity, double level, double noise)
{
	pocsag_page_t page = { .to = "1234567A", .type = POCSAG_MSG_TYPE_ALPHA };
	sample_t samples[BLOCK];
	uint8_t power[BLOCK];
	char why[100];
	int i, n;

	memset(&tx, 0, sizeof(tx));
	memset(&rx, 0, sizeof(rx));
	setup(&tx, polarity);
	setup(&rx, polarity);
	tx.tx = 1;
	rx.rx = 1;
	received = 0;

	sender_head = &tx.sender;
	page.charset = tx.charset;
	pocsag_page(&page, "HELLO", 5, why, sizeof(why));
	strcpy(page.to, "1000B");
	pocsag_page(&page, "SECOND", 6, why, sizeof(why));
	for (n = 0; n < 1000 && (n == 0 || tx.state != POCSAG_IDLE); n++) {
		sender_send(&tx.sender, samples, power, BLOCK);
		for (i = 0; i < BLOCK; i++) {
			if (!power[i])
				samples[i] = level;
		}
		sender_receive(&rx.sender, samples, BLOCK, 0.0);
	}
	for (n = 0; n < 2 * RATE / BLOCK; n++) {
		for (i = 0; i < BLOCK; i++)
			samples[i] = level + noise * (2.0 * random() / RAND_MAX - 1.0);
		sender_receive(&rx.sender, samples, BLOCK, 0.0);
	}

	if (received != 2)
		fails++;
	printf("%s  %s polarity, then %s: %d messages\n", (received == 2) ? "ok  " : "FAIL", (polarity < 0) ? "normal" : "inverted", what, received);
	dsp_cleanup_sender(&tx);
	dsp_cleanup_sender(&rx);
}

int main(void)
{
	double polarity;

	logging_init();
	for (polarity = -1.0; polarity <= 1.0; polarity += 2.0) {
		run("silence", polarity, 0.0, 0.0);
		run("a carrier above", polarity, 1.0, 0.0);
		run("a carrier below", polarity, -1.0, 0.0);
		run("a carrier with noise", polarity, -1.0, 0.1);
		run("noise", polarity, 0.0, 2.0);
	}
	{
		char *end;
		double at = strtod(first_line, &end);
		int ok = at > 1.0e9 && end > first_line && !strncmp(end, " @1 ", 4) && strchr(first_line, '.') && end - strchr(first_line, '.') == 4;

		if (!ok)
			fails++;
		printf("%s  a received message's line starts with seconds since 1970, to the ms: %s\n", ok ? "ok  " : "FAIL", first_line);
	}
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
