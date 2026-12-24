/* A POCSAG message sent again: a repeat without anything new is dropped, one that completes a damaged copy is given out */

#define pocsag_msg_receive keep_message
#include "../pocsag/frame.c"
#undef pocsag_msg_receive
#include "../libmobile/main_mobile.h"

/* the parts of the program that are not used */
void print_help(const char __attribute__((unused)) *arg0) {}
int msg_receive(const char __attribute__((unused)) *text) { return 0; }

static int fails, received;
static char last[1024];

void keep_message(const char __attribute__((unused)) *channel, uint32_t __attribute__((unused)) ric, enum pocsag_function __attribute__((unused)) function, enum pocsag_msg_type __attribute__((unused)) msg_type, int __attribute__((unused)) baudrate, double __attribute__((unused)) polarity, const char *message)
{
	received++;
	snprintf(last, sizeof(last), "%s", message ? message : "");
}

static void check(const char *what, int messages, const char *text)
{
	/* fill characters may follow the text */
	int ok = received == messages && (!text || !strncmp(last, text, strlen(text)));

	if (!ok)
		fails++;
	printf("%s  %s: %d given out\n", ok ? "ok  " : "FAIL", what, received);
	received = 0;
}

/* Receive a message; bit n of lost = its data codeword n cannot be corrected */
static void receive(pocsag_t *pocsag, uint32_t ric, const char *text, uint32_t lost)
{
	pocsag_msg_t *msg = calloc(1, sizeof(*msg));
	int i;

	msg->ric = ric;
	msg->msg_type = POCSAG_MSG_TYPE_ALPHA;
	msg->data_length = strlen(text);
	memcpy(msg->data, text, msg->data_length);
	put_codeword(pocsag, encode_address(msg), ric & 7, 0);
	for (i = 0; msg->data_index < msg->data_length; i++) {
		uint32_t word = encode_alpha(msg);

		if ((lost >> i) & 1)
			put_codeword_lost(pocsag, word, 0, 0);
		else
			put_codeword(pocsag, word, 0, 0);
	}
	put_codeword(pocsag, CODEWORD_IDLE, 0, 0);
	free(msg);
}

int main(void)
{
	const char *text = "The meeting is moved to room twelve", *other = "The meeting is moved to room eleven";
	static pocsag_t *pocsag;

	pocsag = calloc(1, sizeof(*pocsag));
	pocsag->charset = pager_charset_lookup("pocsag", "generic-generic-ascii");
	pocsag->sender.kanal = "1";
	pocsag->rx_baud_locked = 1200;
	pocsag->rx_polarity_locked = -1;
	pocsag->rx_dedup_window = 60.0;

	receive(pocsag, 1000, text, 0);
	check("whole", 1, text);
	receive(pocsag, 1000, text, 0);
	check("again", 0, NULL);
	receive(pocsag, 1000, text, 1 << 3);
	check("again, damaged", 0, NULL);
	receive(pocsag, 1000, other, 0);
	check("another text", 1, other);

	receive(pocsag, 2000, text, 1 << 3);
	check("damaged", 1, NULL);
	receive(pocsag, 2000, text, 0);
	check("the repeat is whole", 1, text);
	receive(pocsag, 2000, text, 0);
	check("again", 0, NULL);

	receive(pocsag, 3000, text, (1 << 3) | (1 << 7));
	check("two codewords lost", 1, NULL);
	receive(pocsag, 3000, text, (1 << 3) | (1 << 7));
	check("the same two lost", 0, NULL);
	receive(pocsag, 3000, text, (1 << 1) | (1 << 9));
	check("two others lost", 1, text);
	receive(pocsag, 3000, text, 1 << 5);
	check("again, damaged", 0, NULL);

	pocsag->rx_dedup_window = 0.0;
	receive(pocsag, 4000, text, 0);
	receive(pocsag, 4000, text, 0);
	check("no comparison: both", 2, text);

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
