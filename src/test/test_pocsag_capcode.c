/* POCSAG messages from the FIFO: the capcodes that are taken and those that are refused */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <osmocom/core/timer.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libmobile/main_mobile.h"
#include "../pocsag/pocsag.h"

/* the parts of the program that are not used */
void print_help(const char __attribute__((unused)) *arg0) {}
int msg_receive(const char __attribute__((unused)) *text) { return 0; }

static int fails;
static pocsag_t pocsag;

/* The message queued for this capcode, removed from the queue */
static int queued(const char *capcode, uint32_t *ric, int *function)
{
	char text[256];
	int pol, spd, frame, n = 0;

	snprintf(text, sizeof(text), "%s,alpha,,Hello", capcode);
	pocsag_msg_send(pocsag.charset, text, strlen(text));
	for (pol = 0; pol < POCSAG_NUM_POL; pol++)
		for (spd = 0; spd < POCSAG_NUM_SPD; spd++)
			for (frame = 0; frame < 8; frame++)
				while (pocsag.msg_list[pol][spd][frame]) {
					pocsag_msg_t *msg = pocsag.msg_list[pol][spd][frame];

					*ric = msg->ric;
					*function = msg->function;
					pocsag.msg_list[pol][spd][frame] = msg->next;
					free(msg);
					n++;
				}
	return n;
}

static void check(const char *capcode, int expected, uint32_t expected_ric, int expected_function)
{
	uint32_t ric = 0;
	int function = 0;
	int n = queued(capcode, &ric, &function);
	int ok = n == expected && (!n || (ric == expected_ric && function == expected_function));

	if (!ok)
		fails++;
	printf("%s  '%s': ", ok ? "ok  " : "FAIL", capcode);
	if (n)
		printf("RIC %u, function %c\n", ric, 'A' + function);
	else
		printf("refused\n");
}

/* A text as it is queued, or refused (NULL) */
static void check_text(const char *text, const char *expected, int length)
{
	char line[256];
	pocsag_msg_t *msg;
	int ok;

	snprintf(line, sizeof(line), "8,alpha,,%s", text);
	pocsag_msg_send(pocsag.charset, line, strlen(line));
	msg = pocsag.msg_list[pocsag_pol_index(-1.0)][pocsag_speed_index(1200)][0];
	ok = expected ? (msg && msg->data_length == length && !memcmp(msg->data, expected, length)) : !msg;
	if (!ok)
		fails++;
	printf("%s  text '%s'\n", ok ? "ok  " : "FAIL", text);
	if (msg)
		pocsag_msg_destroy(msg);
}

int main(void)
{
	pocsag.charset = pager_charset_lookup("pocsag", "generic-generic-ascii");
	pocsag.sender.kanal = "1";
	pocsag.default_speed = 1200;
	pocsag.default_polarity = -1.0;
	pocsag.tx = 1;
	pocsag.max_batches = 1;
	sender_head = &pocsag.sender;

	check("1234567", 1, 1234567, 0);
	check("1234567A", 1, 1234567, 0);
	check("1234567d", 1, 1234567, 3);
	check("12345672", 1, 1234567, 2);
	check("8", 1, 8, 0);
	check("0000008C", 1, 8, 2);
	check("abc", 0, 0, 0);
	check("", 0, 0, 0);
	check("A", 0, 0, 0);
	check("12x4567", 0, 0, 0);
	check("-5", 0, 0, 0);
	check(" 1234567", 0, 0, 0);
	check("2097152", 0, 0, 0);
	check("4294967304", 0, 0, 0);
	check("99999999999999999999999", 0, 0, 0);

	check_text("a<LF>b", "a\nb", 3);
	/* the codepage has no DEL: only as a code */
	check_text("b<DEL>", NULL, 0);
	check_text("b<0x7F>", "b\177", 2);
	check_text("<DEL", "<DEL", 4);

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
