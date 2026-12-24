#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include <unistd.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../nmt/nmt.h"

extern int dms_allow_loopback;

static void assert(int condition, char *why)
{
	printf("%s = %s\n", why, (condition) ? "TRUE" : "FALSE");

	if (!condition) {
		printf("\n******************** FAILED ********************\n\n");
		exit(-1);
	}
}

static void ok(void)
{
	printf("\n OK ;->\n\n");
	sleep(1);
}

static const char testsequence[] = "This is a test for DMS protocol layer. It will test the handing of transfer window. Also it will test what happens, if frames get dropped.";
static const char *check_sequence;
int check_length;

static const uint8_t test_null[][8] = {
	{ 0x01, 0x02, 0x02, 0x04, 0x05, 0x06, 0x07, 7 },
	{ 0x01, 0x02, 0x02, 0x04, 0x05, 0x06, 0x00, 6 },
	{ 0x00, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 5 },
	{ 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 1 },
};

static char ack_bits[77];

/* The bits of an RR(n) frame: the captured RR with its number changed (the
 * label twice, its parity twice, and the second half a copy of the first) */
static void rr_bits(char *frame, uint8_t n)
{
	uint8_t data = 0;
	int i, parity = 0;

	memcpy(frame, ack_bits, 77);
	for (i = 0; i < 7; i++)
		data = (data << 1) | (frame[26 + i] & 1);
	data = (data & 0x78) | (n & 7);
	for (i = 0; i < 7; i++) {
		frame[26 + i] = frame[35 + i] = '0' | ((data >> (6 - i)) & 1);
		parity ^= (data >> (6 - i)) & 1;
	}
	frame[44] = frame[45] = '0' | parity;
	memcpy(frame + 46, frame + 15, 31);
}

static void receive_frame(nmt_t *nmt, const char *frame, int length)
{
	int i;

	for (i = 0; i < length; i++)
		fsk_receive_bit_dms(nmt, frame[i] & 1, 1.0, 1.0);
}

void dms_receive(nmt_t __attribute__((unused)) *nmt, const uint8_t *data, int length, int __attribute__((unused)) eight_bits)
{
	printf("(getting %d digits from DMS layer)\n", length);

	assert(!memcmp((const char *)data, check_sequence, length), "Expecting received data to match");

	check_sequence += length;
	check_length = length;
}

void dms_all_sent(nmt_t __attribute__((unused)) *nmt)
{
}

static nmt_t *alloc_nmt(void)
{
	nmt_t *nmt;

	nmt = calloc(1, sizeof(*nmt));
	nmt->sender.samplerate = 40 * 1200;
	dms_init_sender(nmt);
	dms_reset(nmt);

	return nmt;
}

static void free_nmt(nmt_t *nmt)
{
	dms_cleanup_sender(nmt);
	free(nmt);
}

extern void main_mobile_loop();

int main(void)
{
	nmt_t *nmt;
	dms_t *dms;
	int i, j;

	/* this is never called, it forces the linker to add mobile functions */
	if (loglevel == -1000) main_mobile_loop();

	loglevel = LOGL_DEBUG;
	logging_init();
	dms_allow_loopback = 1;

	nmt = alloc_nmt();
	dms = &nmt->dms;

	/* test if frame cycles until we send RAND */

	check_sequence = testsequence;
	dms_send(nmt, (uint8_t *)testsequence, strlen(testsequence) + 1, 1);
	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 1, "Expecting next frame to have sequence number 1");

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 0, "Expecting next frame to have sequence number 0 (cycles due to unacked RAND)");

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 1, "Expecting next frame to have sequence number 1");

	/* send back ID */

	printf("Sending back ID\n");
	for (i = 0; i < dms->tx_frame_length; i++)
		fsk_receive_bit_dms(nmt, dms->tx_frame[i] & 1, 1.0, 1.0);

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 77, "Expecting frame in queue with 77 bits");

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 0, "Expecting next frame to have sequence number 0");

	/* send back RAND */
	printf("Sending back RAND\n");
	for (i = 0; i < dms->tx_frame_length; i++)
		fsk_receive_bit_dms(nmt, dms->tx_frame[i] & 1, 1.0, 1.0);

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 77, "Expecting frame in queue with 77 bits");
	memcpy(ack_bits, dms->tx_frame, 77);

	/* check if DT frame will be sent now */

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 1, "Expecting next frame to have sequence number 1");

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 2, "Expecting next frame to have sequence number 2");

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 3, "Expecting next frame to have sequence number 3");

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 0, "Expecting next frame to have sequence number 0");

	/* send back ack bitss */
	printf("Sending back RR(2)\n");
	memcpy(dms->tx_frame, ack_bits, 77);
	dms->tx_frame_length = 77;
	for (i = 0; i < dms->tx_frame_length; i++)
		fsk_receive_bit_dms(nmt, dms->tx_frame[i] & 1, 1.0, 1.0);

	printf("Pretend that frame has been sent\n");
	dms->tx_frame_valid = 0;
	trigger_frame_transmission(nmt);

	assert(dms->tx_frame_valid && dms->tx_frame_length == 127, "Expecting frame in queue with 127 bits");
	assert(dms->state.n_s == 3, "Expecting next frame to have sequence number 0");

	ok();

	/* loopback frames */
	printf("pipe through all data\n");
	while (check_sequence[0])  {
		printf("Sending back last received frame\n");
		for (i = 0; i < dms->tx_frame_length; i++)
			fsk_receive_bit_dms(nmt, dms->tx_frame[i] & 1, 1.0, 1.0);
		printf("Pretend that frame has been sent\n");
		dms->tx_frame_valid = 0;
		trigger_frame_transmission(nmt);
	}

	ok();

	loglevel = LOGL_INFO;

	/* test again with pseudo random packet dropps */
	srandom(0);
	free_nmt(nmt);
	nmt = alloc_nmt();
	dms = &nmt->dms;

	check_sequence = testsequence;
	dms_send(nmt, (uint8_t *)testsequence, strlen(testsequence) + 1, 1);

	/* loopback frames */
	printf("pipe through all data\n");
	while (check_sequence[0])  {
		if ((random() & 1)) {
			printf("Sending back last received frame\n");
			for (i = 0; i < dms->tx_frame_length; i++)
				fsk_receive_bit_dms(nmt, dms->tx_frame[i] & 1, 1.0, 1.0);
		}
		printf("Pretend that frame has been sent\n");
		dms->tx_frame_valid = 0;
		trigger_frame_transmission(nmt);
	}

	ok();

	free_nmt(nmt);
	nmt = alloc_nmt();
	dms = &nmt->dms;

	/* test zero termination */
	for (j = 0; j < 4; j++) {
		dms->tx_frame_length = 0;
		printf("zero-termination test: %d bytes in frame\n", test_null[j][7]);
		dms_send(nmt, test_null[j], test_null[j][7], 1);
		check_sequence = (char *)test_null[j];

		while (dms->tx_frame_length) {
			printf("Sending back last received frame\n");
			for (i = 0; i < dms->tx_frame_length; i++)
				fsk_receive_bit_dms(nmt, dms->tx_frame[i] & 1, 1.0, 1.0);
			dms->tx_frame_length = 0;
			printf("Pretend that frame has been sent\n");
			dms->tx_frame_valid = 0;
			trigger_frame_transmission(nmt);
		}
		assert(check_length == test_null[j][7], "Expecting received length to match transmitted length");
	}

	ok();

	/* A late RR for acknowledged frames (Annex 21 Figure 1 note 2, a slow radio
	 * path): the peer acknowledged DT up to N and then answers a repeated frame
	 * with an older RR. The frames it refers to exist: they go again as they
	 * were, nothing is numbered again (the peer keeps the data it has under
	 * those numbers). */
	{
		char rr[77];
		uint8_t first_data[8];
		uint8_t first_n;
		struct dms_frame *f;

		free_nmt(nmt);
		nmt = alloc_nmt();
		dms = &nmt->dms;
		check_sequence = testsequence;
		dms_send(nmt, (uint8_t *)testsequence, strlen(testsequence) + 1, 1);
		/* the opening as above: ID and RAND each way, then data frames */
		for (j = 0; j < 2; j++) {
			dms->tx_frame_valid = 0;
			trigger_frame_transmission(nmt);
		}
		receive_frame(nmt, dms->tx_frame, dms->tx_frame_length);       /* the ID back */
		for (j = 0; j < 2; j++) {
			dms->tx_frame_valid = 0;
			trigger_frame_transmission(nmt);
		}
		receive_frame(nmt, dms->tx_frame, dms->tx_frame_length);       /* the RAND back */
		dms->tx_frame_valid = 0;
		trigger_frame_transmission(nmt);
		/* the ID (0) and the RAND (1) acknowledged: the link is up, data frames
		 * from 2 are in the list; keep a copy of the second data frame (it is
		 * acknowledged next, then asked for again) */
		rr_bits(rr, 2);
		receive_frame(nmt, rr, 77);
		f = dms->state.frame_list;
		assert(f && f->s == 1 && f->n == 2 && f->next && f->next->s == 1, "Expecting data frames DT(2), DT(3) in the list");
		first_n = f->next->n;
		memcpy(first_data, f->next->data, 8);
		rr_bits(rr, (first_n + 1) & 7);         /* acknowledges up to the second frame */
		receive_frame(nmt, rr, 77);
		assert(dms->state.frame_list->n == ((first_n + 1) & 7), "Expecting the frames up to the second acknowledged");
		printf("Late RR(%d) after RR(%d)\n", first_n, (first_n + 1) & 7);
		rr_bits(rr, first_n);                   /* the late answer to a repeated frame */
		receive_frame(nmt, rr, 77);
		f = dms->state.frame_list;
		assert(f && f->n == first_n && !memcmp(f->data, first_data, 8),
			"Expecting the acknowledged frame again with its number and its data");
		assert(f->next && f->next->n == ((first_n + 1) & 7), "Expecting the frames after it not numbered again");
		assert(dms->state.n_s == first_n, "Expecting the frame to go next");
		ok();
	}

	/* the answer to a RAND asks for the same character length, 7 or 8 bits */
	for (j = 7; j <= 8; j++) {
		nmt_t *peer = alloc_nmt();
		struct dms_frame *f;

		free_nmt(nmt);
		nmt = alloc_nmt();
		dms_send(peer, (uint8_t *)testsequence, 8, j == 8);
		receive_frame(nmt, peer->dms.tx_frame, peer->dms.tx_frame_length);	/* ID */
		peer->dms.tx_frame_valid = 0;
		trigger_frame_transmission(peer);
		receive_frame(nmt, peer->dms.tx_frame, peer->dms.tx_frame_length);	/* RAND */
		for (f = nmt->dms.state.frame_list; f && f->data[0] != 82; f = f->next)
			;
		printf("RAND with %d bits answered with '%c'\n", j, f ? f->data[7] : ' ');
		assert(f && f->data[7] == '0' + j, "Expecting the RAND with the same character length");
		assert(nmt->dms.state.eight_bits == (j == 8), "Expecting this length to be used");
		free_nmt(peer);
	}

	ok();

	free_nmt(nmt);
	return 0;
}

void call_down_clock(void) {}

const char *aaimage[] = { NULL };

