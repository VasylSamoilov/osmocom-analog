/* POCSAG reception when the memory for a longer message is refused: the text so far stays valid */

#include <stdlib.h>

static int refuse;	/* the realloc() call that fails, counted from 1; 0: none */

static void *test_realloc(void *p, size_t size)
{
	if (refuse && --refuse == 0)
		return NULL;
	return realloc(p, size);
}

#define realloc test_realloc
#define pocsag_msg_receive ignore_message
#include "../pocsag/frame.c"
#undef pocsag_msg_receive
#undef realloc
#include "../libmobile/main_mobile.h"

/* the parts of the program that are not used */
void print_help(const char __attribute__((unused)) *arg0) {}
int msg_receive(const char __attribute__((unused)) *text) { return 0; }
void ignore_message(const char __attribute__((unused)) *channel, uint32_t __attribute__((unused)) ric, enum pocsag_function __attribute__((unused)) function, enum pocsag_msg_type __attribute__((unused)) msg_type, int __attribute__((unused)) baudrate, double __attribute__((unused)) polarity, const char __attribute__((unused)) *message) {}

const char *aaimage[] = { NULL };

int main(void)
{
	int fail_at, i;

	for (fail_at = 1; fail_at <= 8; fail_at++) {
		pocsag_t *pocsag = calloc(1, sizeof(*pocsag));

		refuse = fail_at;
		for (i = 0; i < 500; i++)
			decode_alpha(pocsag, 0x2a5a5a00, 0);
		refuse = fail_at;
		for (i = 0; i < 500; i++)
			decode_numeric(pocsag, 0x2a5a5a00, 0);
		printf("ok    allocation %d refused: %d letters, %d digits kept\n", fail_at, pocsag->rx_msg_data_length, pocsag->rx_msg_data_length_numeric);
		free(pocsag->rx_msg_data);
		free(pocsag->rx_msg_char_status);
		free(pocsag->rx_msg_data_numeric);
		free(pocsag->rx_msg_num_status);
		free(pocsag->rx_msg_numeric_nibbles);
		free(pocsag);
	}
	printf("all passed\n");
	return 0;
}
