/* Traffic messages of RDS (RDS-TMC, ALERT-C): groups 3A and 8A into the decoder, against ISO 14819-1 and -6. All codes are made up. */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "../libsample/sample.h"
#include "../radio/rds.c"

#define PI	0x1234
#define PLAIN	(5 << 6)	/* system information, variant 0: location table 5 */

static int fails;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

static rds_decoder_t dec;
static rds_tmc_msg_t last;	/* received */
static int received;

static void message_received(void __attribute__((unused)) *arg, const rds_tmc_msg_t *msg)
{
	last = *msg;
	received++;
}

static void group(uint16_t pi, uint16_t b, uint16_t c, uint16_t d)
{
	uint16_t blocks[4] = { pi, b, c, d };
	uint8_t status[4] = { RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID };

	rds_decoder_feed_group(&dec, blocks, status);
}

/* so many groups of which nothing arrives */
static void lost_groups(int n)
{
	uint16_t blocks[4] = { 0 };
	uint8_t status[4] = { RDS_STATUS_NONE, RDS_STATUS_NONE, RDS_STATUS_NONE, RDS_STATUS_NONE };

	while (n--)
		rds_decoder_feed_group(&dec, blocks, status);
}

/* group 8A with X4-X0 */
static void tmc(int x, uint16_t c, uint16_t d)
{
	group(PI, 0x8000 | x, c, d);
}

/* group 3A: ALERT-C in the groups 8A */
static void system_info(uint16_t y)
{
	group(PI, 0x3010, y, 0xCD46);
}

static void decoder_start(uint16_t y)
{
	rds_decoder_sink_t sink = { .tmc = message_received };

	memset(&dec, 0, sizeof(dec));
	rds_decoder_init_groups(&dec, 0, 0, 0);
	rds_decoder_set_sink(&dec, &sink);
	system_info(y);
	memset(&last, 0, sizeof(last));
	received = 0;
}

/* The optional content of a message, written bit by bit */
static struct {
	uint32_t group[4];
	int bits;
} contents;

static void put(uint32_t value, int bits)
{
	while (bits--) {
		if ((value >> bits) & 1)
			contents.group[contents.bits / 28] |= 1u << (27 - contents.bits % 28);
		contents.bits++;
	}
}

static void put_label(int label, int value)
{
	static const uint8_t width[16] = { 3, 3, 5, 5, 5, 8, 8, 8, 8, 11, 16, 16, 16, 16, 0, 6 };

	put(label, 4);
	put(value, width[label]);
}

static void contents_start(void)
{
	memset(&contents, 0, sizeof(contents));
}

/* A message of several groups, each sent so many times; missing: bit i for group i that does not arrive */
static void send(int ci, uint16_t c, uint16_t d, int copies, int missing)
{
	int n = (contents.bits + 27) / 28, i, k;

	for (i = 0; i <= n; i++) {
		for (k = 0; k < copies && !(missing & (1 << i)); k++) {
			if (i == 0)
				tmc(ci, 0x8000 | c, d);
			else
				tmc(ci, ((i == 1) << 14) | ((n - i) << 12) | (contents.group[i - 1] >> 16), contents.group[i - 1] & 0xFFFF);
		}
	}
}

/* 17 seconds and then a group of no message: an open message is over */
static void open_message_ends(void)
{
	lost_groups(200);
	tmc(1, 0x2000, 0);
}

static int has_items(const char *expected)
{
	char is[600] = "";
	int i;

	for (i = 0; i < last.item_count; i++)
		snprintf(is + strlen(is), sizeof(is) - strlen(is), "%s%d:%d", i ? " " : "", last.items[i].label, last.items[i].value);
	if (!strcmp(is, expected))
		return 1;
	printf("      is        %s\n      should be %s\n", is, expected);
	return 0;
}

static void test_single(void)
{
	printf("Messages of one group:\n");
	decoder_start(PLAIN);
	tmc(8 | 3, 0x8000 | 0x4000 | (5 << 11) | 1234, 4321);
	check(received == 1 && last.f && last.dp == 3 && last.diversion && last.direction == 1 && last.extent == 5 && last.event == 1234 && last.location == 4321,
	      "all fields of a message");
	check(last.complete && !last.encrypted && !last.foreign && last.table == 5 && !last.item_count, "complete, of location table 5");
	tmc(8 | 3, 0x8000 | 0x4000 | (5 << 11) | 1234, 4321);
	tmc(8 | 3, 0x8000 | 0x4000 | (5 << 11) | 1234, 4321);
	check(received == 1, "its immediate repetitions are the same message");
	tmc(8 | 4, 0x8000 | 0x4000 | (5 << 11) | 1234, 4321);
	check(received == 2 && last.dp == 4, "another duration: a new message");
	tmc(8 | 3, 0x8000 | 0x4000 | (5 << 11) | 1234, 4321);
	check(received == 3 && last.dp == 3, "back to the first one: it took the place of the other");
	lost_groups(9000);
	tmc(8 | 3, 0x8000 | 0x4000 | (5 << 11) | 1234, 4321);
	lost_groups(9000);
	tmc(8 | 3, 0x8000 | 0x4000 | (5 << 11) | 1234, 4321);
	check(received == 3, "a repetition every 13 minutes");
	lost_groups(10300);
	tmc(8 | 3, 0x8000 | 0x4000 | (5 << 11) | 1234, 4321);
	check(received == 4, "after more than 15 minutes it is new");
}

static void test_many(void)
{
	int i;

	decoder_start(PLAIN);
	for (i = 0; i < 300; i++)
		tmc(8, 100, 1000 + i);
	for (i = 0; i < 300; i++)
		tmc(8, 100, 1000 + i);
	check(received == 300, "300 messages in turn");
	tmc(8, 100, 2000);
	tmc(8, 100, 1299);
	tmc(8, 100, 1000);
	check(received == 302 && last.location == 1000, "one more takes the place of the one heard least lately");
}

static void test_several_groups(void)
{
	printf("Messages of several groups:\n");
	decoder_start(PLAIN);
	contents_start();
	put_label(RDS_TMC_DURATION, 6);
	put_label(RDS_TMC_STOP_TIME, 153);
	put_label(RDS_TMC_EVENT, 1541);		/* over the end of the second group */
	put_label(RDS_TMC_SEPARATOR, 0);
	put_label(RDS_TMC_SPEED_LIMIT, 16);
	put_label(RDS_TMC_DIVERSION, 0xA5C3);	/* over the end of the third */
	put_label(RDS_TMC_DIVERSION, 777);
	send(3, 0x4000 | (2 << 11) | 701, 5555, 2, 0);
	check(received == 1, "one message, although each group comes twice");
	check(!last.f && last.complete && last.event == 701 && last.location == 5555 && last.direction == 1 && last.extent == 2 && last.dp == 6, "its fields");
	check(!last.diversion, "the mark of the first group is no diversion");
	check(has_items("0:6 8:153 9:1541 14:0 3:16 10:42435 10:777"), "one stream of bits over all groups, with a separator");
	send(4, 0x4000 | (2 << 11) | 701, 5555, 3, 0);
	check(received == 1, "the repetition has another continuity index");

	contents_start();
	put_label(RDS_TMC_CONTROL, 5);
	put_label(RDS_TMC_CONTROL, 6);
	put_label(RDS_TMC_CONTROL, 7);
	put_label(RDS_TMC_LENGTH, 0);
	put_label(RDS_TMC_QUANTIFIER_5, 31);
	put_label(RDS_TMC_QUANTIFIER_8, 200);
	put_label(RDS_TMC_SUPPLEMENTARY, 255);
	put_label(RDS_TMC_START_TIME, 95);
	put_label(RDS_TMC_OTHER, 40);
	send(5, (7 << 11) | 702, 5556, 2, 0);
	check(received == 2 && last.diversion && last.extent == 31, "control codes for a diversion and 24 more steps");
	check(has_items("1:5 1:6 1:7 2:0 4:31 5:200 6:255 7:95 15:40"), "labels 1 to 7, and 15 with a reserved sub-label");

	contents_start();
	put_label(RDS_TMC_DESTINATION, 1);
	put_label(RDS_TMC_PRECISE_LOCATION, 0x680A);
	put_label(RDS_TMC_CROSS_LINKAGE, 65535);
	send(6, 703, 5557, 2, 0);
	check(received == 3 && has_items("11:1 12:26634 13:65535"), "labels 11 to 13");
	contents_start();
	put_label(RDS_TMC_SUPPLEMENTARY, 0);
	put(0, 16);
	send(1, 704, 5558, 2, 0);
	check(received == 4 && last.dp == 0 && has_items("6:0"), "zeros at the end are no label");
	check(dec.sink.tmc == message_received, "the sink is still there");
}

static void test_meanings(void)
{
	static const struct { rds_tmc_item_t item; const char *name, *text; } cases[] = {
		{ { RDS_TMC_CONTROL, 5 }, "control", "diversion" },
		{ { RDS_TMC_LENGTH, 0 }, "length", "over 100 km" },
		{ { RDS_TMC_LENGTH, 10 }, "length", "10 km" },
		{ { RDS_TMC_LENGTH, 15 }, "length", "20 km" },
		{ { RDS_TMC_LENGTH, 31 }, "length", "100 km" },
		{ { RDS_TMC_SPEED_LIMIT, 26 }, "speed_limit", "130 km/h" },
		{ { RDS_TMC_SPEED_LIMIT, 27 }, "speed_limit", "" },
		{ { RDS_TMC_STOP_TIME, 153 }, "stop_time", "" },
		{ { RDS_TMC_PRECISE_LOCATION, 0x680A }, "precise_location", "1000 m, accuracy 500 m, approximate, approaching" },
		{ { RDS_TMC_OTHER, 40 }, "other", "" },
	};
	rds_tmc_msg_t msg = { 0 };
	unsigned int i, wrong = 0;
	char text[100];

	for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		int len = rds_tmc_item_text(&msg, &cases[i].item, text, sizeof(text));

		if (strcmp(rds_tmc_item_name(&cases[i].item), cases[i].name) || strcmp(text, cases[i].text) || len != (int)strlen(text)) {
			printf("      %s: %s\n", cases[i].name, text);
			wrong++;
		}
	}
	check(!wrong, "names and meanings of the labels");
}

static void test_telephone(void)
{
	decoder_start(PLAIN);
	contents_start();
	put_label(RDS_TMC_OTHER, 1);
	put(0x555D, 16);			/* three digits, then characters: -INFO */
	put(28, 5); put(9, 5); put(14, 5); put(6, 5); put(15, 5);
	put(31, 5);
	put(0, 3);
	send(1, 705, 1, 2, 0);
	check(received == 1 && !strcmp(last.telephone, "555-INFO, free") && has_items("15:1"), "a telephone number with letters, free");
	contents_start();
	put_label(RDS_TMC_OTHER, 2);
	put(0xA12E3F, 24);			/* +12, option 3, end */
	put(2, 3); put(2, 2); put(120, 14); put(1, 1); put(49, 8);
	send(2, 705, 2, 2, 0);
	check(received == 2 && !strcmp(last.telephone, "+12 option 3, 1.20 per minute, currency 049"), "a number with an option and what a call costs");
	contents_start();
	put_label(RDS_TMC_OTHER, 2);
	put(0x1D, 8);				/* 1, then the option letter B, after it the option number 4 */
	put(29, 5); put(2, 5); put(30, 5);
	put(0x4F, 8);
	put(6, 3);
	send(3, 705, 3, 2, 0);
	check(received == 3 && !strcmp(last.telephone, "1 option B option 4, variable cost"), "options as letters and as digits");
	contents_start();
	put_label(RDS_TMC_OTHER, 1);
	put(0x123456F, 28);
	put(2, 3); put(2, 2); put(120, 14); put(1, 1); put(49, 8);
	send(4, 705, 4, 2, 1 << 3);
	open_message_ends();
	check(received == 4 && !last.complete && !strcmp(last.telephone, "123456"), "a price that is cut short is left out");
}

static void test_missing_groups(void)
{
	int i;

	printf("Missing groups:\n");
	decoder_start(PLAIN);
	contents_start();
	for (i = 0; i < 10; i++)
		put_label(RDS_TMC_QUANTIFIER_5, 10 + i);
	send(1, 801, 7000, 2, 0);
	check(received == 1, "a message with five groups");

	contents_start();
	for (i = 0; i < 9; i++)
		put_label(RDS_TMC_SUPPLEMENTARY, 100 + i);
	send(2, 802, 7001, 2, 1 << 3);
	check(received == 2 && !last.complete && has_items("6:100 6:101 6:102 6:103"), "the fourth group is missing: only what came whole before it, nothing of the message before");
	send(3, 802, 7001, 2, 1 << 2);
	open_message_ends();
	check(received == 2, "the next repetition lacks another group: nothing new");
	send(4, 802, 7001, 2, 0);
	check(received == 3 && last.complete && last.item_count == 9, "then all of it");
	send(5, 802, 7001, 2, 1 << 4);
	open_message_ends();
	check(received == 3, "a repetition that lacks its end is not told again");

	send(6, 803, 7002, 2, 0x1E);
	check(received == 3, "a message of which only the first group has come so far");
	send(1, 804, 7003, 2, 1 << 1);
	check(received == 5 && last.event == 804 && !last.complete && !last.item_count, "it ends with the next first group, the next one with its third group");
	send(1, 804, 7004, 2, 1 << 0);
	check(received == 5, "a message without its first group is none");

	contents_start();
	put_label(RDS_TMC_DESTINATION, 11);
	put_label(RDS_TMC_DIVERSION, 12);
	put_label(RDS_TMC_DIVERSION, 13);
	put_label(RDS_TMC_DIVERSION, 14);
	send(2, 805, 7005, 2, 1 << 3);
	open_message_ends();
	check(received == 6 && !last.complete && has_items("11:11"), "a diversion that may be cut short is left out");
}

static void test_more_of_a_message(void)
{
	int i;

	decoder_start(PLAIN);
	contents_start();
	for (i = 0; i < 6; i++)
		put_label(RDS_TMC_SUPPLEMENTARY, 100 + i);
	send(1, 806, 7006, 2, 1 << 1);
	send(2, 806, 7006, 2, 1 << 2);
	check(received == 2 && last.item_count == 2 && !last.complete, "more of a message than before is new");
	send(3, 806, 7006, 2, 1 << 1);
	open_message_ends();
	check(received == 2, "less of it is not");
}

static void test_linking(void)
{
	int i;

	printf("Linking:\n");
	decoder_start(PLAIN);
	contents_start();
	put_label(RDS_TMC_SUPPLEMENTARY, 1);
	put_label(RDS_TMC_SUPPLEMENTARY, 2);
	put_label(RDS_TMC_SUPPLEMENTARY, 3);
	send(1, 811, 7100, 2, 0x04);
	send(2, 811, 7100, 2, 0x03);
	open_message_ends();
	check(received == 1 && !last.complete, "another continuity index");
	decoder_start(PLAIN);
	send(1, 811, 7100, 1, 0x04);
	lost_groups(200);
	send(1, 811, 7100, 1, 0x03);
	check(received == 1 && !last.complete, "after more than 15 seconds the third group is not of this message");
	decoder_start(PLAIN);
	send(1, 811, 7100, 1, 0x04);
	for (i = 0; i < 20 * 1188; i++)
		rds_decoder_feed_bit(&dec, 0);
	send(1, 811, 7100, 1, 0x03);
	check(received == 1 && !last.complete, "neither after 20 seconds without sync");
	decoder_start(PLAIN);
	send(1, 811, 7100, 1, 0);
	send(1, 811, 7100, 1, 0);
	check(received == 1, "a repetition with the same continuity index");
	decoder_start(PLAIN);
	send(1, 811, 7100, 1, 0x04);
	send(1, 811, 7100, 1, 0);
	check(received == 1 && last.complete, "a group that was lost comes with it");
	decoder_start(PLAIN);
	send(7, 811, 7100, 2, 0);
	check(received == 1 && last.complete, "continuity index 7 is in use although it is reserved");
}

static void test_cancel(void)
{
	printf("Null messages:\n");
	decoder_start(PLAIN);
	tmc(8, 821, 7200);
	tmc(8, 821, 7201);
	tmc(8, RDS_TMC_EVENT_NULL, 7200);
	tmc(8, RDS_TMC_EVENT_NULL, 7200);
	check(received == 3 && last.event == RDS_TMC_EVENT_NULL && last.location == 7200, "a cancellation is told once");
	tmc(8, 821, 7200);
	tmc(8, 821, 7201);
	check(received == 4 && last.location == 7200, "the message it has cancelled is new when it comes again, another one is not");
	tmc(8, RDS_TMC_EVENT_NULL, 65535);
	tmc(8, 821, 7200);
	tmc(8, 821, 7201);
	check(received == 7, "one for all locations");
}

static void test_foreign_table(void)
{
	printf("Other location tables:\n");
	decoder_start(PLAIN);
	contents_start();
	put(4242, 16);
	put_label(RDS_TMC_SUPPLEMENTARY, 9);
	send(1, 831, 0xFC00 | (0xB << 6) | 17, 2, 0);
	check(received == 1 && last.foreign && last.table == 17 && last.country == 0xB && last.location == 4242 && has_items("6:9"), "a location of table 17 of country B");
	send(2, 832, 0xFC00 | (0xB << 6) | 17, 2, 1 << 1);
	open_message_ends();
	check(received == 1, "without its second group the location is not known");
	put_label(RDS_TMC_QUANTIFIER_5, 1);
	put_label(RDS_TMC_QUANTIFIER_5, 1);
	send(3, 833, 65534, 2, 0);
	check(received == 2 && !last.foreign && last.location == 65534 && last.table == 5, "the location codes from 65533 have another meaning");
}

static void test_service(void)
{
	rds_tmc_service_t s;

	printf("The service:\n");
	memset(&dec, 0, sizeof(dec));
	rds_decoder_init_groups(&dec, 0, 0, 0);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.table == -1 && s.country == -1 && s.extended_country == -1 && s.service == -1 && s.scope == -1 && s.all_frequencies == -1
	   && s.gap == -1 && s.encrypted == -1 && s.encryption_id == -1 && !s.provider[0], "nothing is known without it");
	decoder_start(0x4000 | (2 << 12) | (9 << 6) | 0xD);
	tmc(8, 841, 7300);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.service == 9 && s.gap == 8 && s.country == 0xD && s.table == -1 && s.encrypted == -1, "variant 1: service, gap and country");
	check(received == 0, "no messages before the location table is known");
	system_info((21 << 6) | 0x20 | 0x05);
	system_info(0x8000 | 0xE2);
	tmc(8, 841, 7300);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.table == 21 && s.all_frequencies == 1 && s.scope == 5 && s.encrypted == 0 && s.extended_country == 0xE2, "variants 0 and 2: table, scope and extended country");
	check(received == 1 && last.table == 21 && last.country == 0xD, "the message has table and country");
	system_info((22 << 6) | 0x20 | 0x05);
	system_info((21 << 6) | 0x20 | 0x05);
	system_info((22 << 6) | 0x20 | 0x05);
	tmc(8, 841, 7300);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.table == 21 && received == 1, "a table that comes once in between is an error");
	system_info((22 << 6) | 0x20 | 0x05);
	tmc(8, 841, 7300);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.table == 22 && received == 2 && last.table == 22, "twice in succession: the messages are of another table");
	system_info((22 << 6) | 0x10);
	system_info((22 << 6) | 0x10);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.country == -1, "in the enhanced mode there is no country code");
	tmc(16 | 4, 0x5472, 0x6166);
	rds_dec_get_tmc_service(&dec, &s);
	check(!s.provider[0], "half of the provider's name");
	tmc(16 | 5, 0x6669, 0x6320);
	rds_dec_get_tmc_service(&dec, &s);
	check(!strcmp(s.provider, "Traffic"), "all of it");
	group(PI + 1, 0x0000, 0, 0);
	group(PI + 1, 0x0000, 0, 0);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.table == -1 && s.service == -1 && s.encrypted == -1 && !s.provider[0], "another station: nothing is known");
}

static void test_encryption(void)
{
	rds_tmc_service_t s;

	printf("Encryption:\n");
	decoder_start(0);
	tmc(8, 851, 7400);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.encrypted == 1 && s.table == -1 && received == 1 && last.encrypted && last.table == 0, "location table 0");
	tmc(0, (3 << 11) | (12 << 5) | 19, 33 << 10);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.table == -1, "one administration group may be an error");
	tmc(0, (3 << 11) | (12 << 5) | 19, 33 << 10);
	tmc(8, 851, 7400);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.encrypted == 1 && s.table == 33 && s.service == 12 && s.encryption_id == 19 && last.table == 33 && last.encrypted, "two tell the table before encryption, service and parameters");
	contents_start();
	put_label(RDS_TMC_CONTROL, 5);
	put_label(RDS_TMC_DIVERSION, 1);
	send(1, 852, 0xFC00 | (0xB << 6) | 17, 2, 0);
	check(last.event == 852 && last.encrypted && !last.foreign && last.location == (0xFC00 | (0xB << 6) | 17) && has_items("1:5 10:1"), "an encrypted code is not taken for another table");
	tmc(0, (12 << 5) | 19, 33 << 10);
	tmc(0, (12 << 5) | 19, 33 << 10);
	tmc(8, 853, 7401);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.encrypted == 0 && s.table == 33 && s.encryption_id == -1 && !last.encrypted && last.table == 33, "test bits 0: the codes are in clear");
	decoder_start(PLAIN);
	tmc(0, (3 << 11) | (12 << 5) | 19, 33 << 10);
	tmc(0, (3 << 11) | (12 << 5) | 19, 33 << 10);
	tmc(0, 7 << 13, 0);
	tmc(8, 854, 7402);
	rds_dec_get_tmc_service(&dec, &s);
	check(s.encrypted == 0 && s.table == 5 && received == 1 && !last.encrypted, "a service with a location table is not encrypted");
	group(PI, 0x3010, 0, 0x0000);
	tmc(8, 855, 7403);
	check(received == 2, "group 3A tells application 0000, the normal feature of group 8A");
}

static void sent_group(void __attribute__((unused)) *arg, const uint16_t blocks[4])
{
	group(blocks[0], blocks[1], blocks[2], blocks[3]);
}

static rds_encoder_t enc;

/* Send for so many groups to the decoder; the message received has the fields of the one sent */
static int comes_back(const rds_tmc_msg_t *msg, int groups)
{
	received = 0;
	rds_enc_scheduler_update(&enc);
	while (groups--) {
		rds_generate_group(&enc);
		rds_group_sent(&enc);
	}
	return received == 1 && last.f && last.complete && last.dp == msg->dp && last.diversion == msg->diversion && last.direction == msg->direction
	    && last.extent == msg->extent && last.event == msg->event && last.location == msg->location;
}

static void test_sender(void)
{
	rds_encoder_sink_t sink = { .group = sent_group };
	rds_tmc_msg_t msg = { .dp = 5, .diversion = 1, .direction = 1, .extent = 7, .event = 2047, .location = 65535 }, is;

	printf("Sent and received:\n");
	decoder_start(PLAIN);
	rds_encoder_init(&enc, 192000, PI, "RADIO 1", "", 0, NULL);
	rds_encoder_set_sink(&enc, &sink);
	rds_enc_oda_add(&enc, RDS_GROUP_8A, RDS_ODA_AID_TMC_ALERT, PLAIN);
	check(rds_enc_tmc_set_msg(&enc, &msg) == 0 && comes_back(&msg, 1000), "all bits set");
	msg = (rds_tmc_msg_t){ .extent = 1, .event = 1, .location = 1 };
	check(rds_enc_tmc_set_msg(&enc, &msg) == 0 && comes_back(&msg, 1000), "hardly any");
	is = msg;
	is.extent = 8;
	check(rds_enc_tmc_set_msg(&enc, &is) < 0, "more than 7 steps do not fit into one group");
	is = msg;
	is.item_count = 1;
	check(rds_enc_tmc_set_msg(&enc, &is) < 0, "neither does optional content");
	rds_enc_tmc_get_msg(&enc, &is);
	check(is.extent == 1 && !is.item_count && rds_enc_tmc_get_active(&enc), "the message before is still sent");
}

int main(void)
{
	test_single();
	test_many();
	test_several_groups();
	test_meanings();
	test_telephone();
	test_missing_groups();
	test_more_of_a_message();
	test_linking();
	test_cancel();
	test_foreign_table();
	test_service();
	test_encryption();
	test_sender();
	printf("%s\n", fails ? "FAILED" : "all ok");
	return fails != 0;
}
