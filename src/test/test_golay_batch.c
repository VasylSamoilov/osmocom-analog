/* A GSC batch of three messages: read back whole, and with codewords that cannot be corrected */

#include "../golay/golay.c"

#define FIRST_BIT	(28 + 18 * 46)			/* the start code, after the preamble */
#define DATA_BIT(slot)	(28 + 46 + 1 + 46 + (slot) * 121)	/* a slot of the batch, after the start code */

/* the help text of the program */
void print_help(const char __attribute__((unused)) *arg0) {}

static int fails;
static gsc_t gsc;

static void check_text(const char *what, const gsc_rx_msg_t *msg, const char *expected, int uncorrectable)
{
	int ok = !strcmp(msg->data, expected) && msg->uncorrectable_count == uncorrectable;

	if (!ok)
		fails++;
	printf("%s  %s: \"%s\", %d uncorrectable\n", ok ? "ok  " : "FAIL", what, msg->data, msg->uncorrectable_count);
}

/* Break one of the 8 interleaved codewords of a data block */
static void break_codeword(int slot, int codeword)
{
	static const int errors[] = { 0, 1, 2, 3, 5, 7, 9, 11, 13 };
	uint8_t *bits = gsc.rx_bit + DATA_BIT(slot) + 1 + codeword;
	uint8_t data;
	int i, j, word;

	for (i = 0; i < 9; i++) {
		bits[errors[i] * 8] ^= 1;
		for (j = 0, word = 0; j < 15; j++)
			word |= bits[j * 8] << j;
		if (decode_bch(word, &data) < 0)
			return;
	}
	printf("FAIL  codeword not broken\n");
	fails++;
}

/* The batch as received: each message has an address slot and its data slots */
static void receive(gsc_msg_t *msgs, int count)
{
	gsc_msg_t *rest;

	queue_batch_group(&gsc, msgs, count, &rest);
	gsc.rx_bit_num = gsc.bit_num - FIRST_BIT;
	memcpy(gsc.rx_bit, gsc.bit + FIRST_BIT, gsc.rx_bit_num);
}

int main(void)
{
	gsc_msg_t msgs[3];
	gsc_rx_msg_t msg;
	int i;

	init_golay();
	init_bch();
	memset(msgs, 0, sizeof(msgs));
	for (i = 0; i < 3; i++) {
		msgs[i].next = (i < 2) ? &msgs[i + 1] : NULL;
		strcpy(msgs[i].address, "123456/1");
		msgs[i].address[7] = '1' + i;
	}
	msgs[0].type = msgs[1].type = TYPE_ALPHA;
	msgs[2].type = TYPE_NUMERIC;
	strcpy(msgs[0].data, "MEETING AT TEN");
	strcpy(msgs[1].data, "CALL THE OFFICE");
	strcpy(msgs[2].data, "5551234567890123");

	/* slots: address, 2 of data; address, 2 of data; address, 2 of data.
	 * The first block tells the type of the message, the second one is broken. */
	receive(msgs, 3);
	if (decode_batch(&gsc, &msg, 1) < 0 || gsc.rx_batch_out_count != 2) {
		printf("FAIL  %d further messages\n", gsc.rx_batch_out_count);
		return 1;
	}
	check_text("first", &msg, "MEETING AT TEN", 0);
	check_text("second", &gsc.rx_batch_out[0], "CALL THE OFFICE", 0);
	check_text("third", &gsc.rx_batch_out[1], "5551234567890123", 0);

	receive(msgs, 3);
	break_codeword(2, 1);
	break_codeword(5, 1);
	break_codeword(8, 0);
	if (decode_batch(&gsc, &msg, 1) < 0 || gsc.rx_batch_out_count != 2) {
		printf("FAIL  %d further messages\n", gsc.rx_batch_out_count);
		return 1;
	}
	check_text("first damaged", &msg, "MEETING A??TEN", 1);
	check_text("second damaged", &gsc.rx_batch_out[0], "CALL THE ??FICE", 1);
	check_text("third damaged", &gsc.rx_batch_out[1], "555123456789??23", 1);

	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
