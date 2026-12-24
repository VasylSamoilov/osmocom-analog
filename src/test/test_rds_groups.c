/* The groups the RDS encoder sends, bit by bit against IEC 62106-2: frequency codes, other networks (EON) */

#define _GNU_SOURCE
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "../libsample/sample.h"
#include "../radio/rds.c"

static int fails;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* the code of a single LF or MF frequency (after the count and code 250) */
static int lf_mf_code(const char *frequency)
{
	rds_af_method_a_t af;
	uint8_t codes[8];

	if (rds_af_method_a_parse(frequency, &af) < 0 || rds_af_method_a_build_codes(&af, codes, sizeof(codes)) != 4
	 || codes[0] != 225 || codes[1] != 250)
		return -1;
	return codes[2];
}

/* tables 12 and 13 */
static void test_lf_mf(void)
{
	check(lf_mf_code("LF153") == 1 && lf_mf_code("LF279") == 15 && lf_mf_code("MF531") == 16 && lf_mf_code("MF1602") == 135, "LF and MF, regions 1 and 3");
	check(lf_mf_code("MF540") == 17 && lf_mf_code("MF1700") == 133, "MF, region 2");
	check(rds_lf_mf_code_to_freq(17, 1) == 540 && rds_lf_mf_code_to_freq(133, 1) == 1700 && rds_mf_freq_to_code(1700, 1) == 133
	   && rds_lf_mf_code_to_freq(16, 0) == 531 && rds_mf_freq_to_code(1602, 0) == 135, "and back");
}

static rds_encoder_t enc;
static uint16_t sent[4];

static void group_sent(void __attribute__((unused)) *arg, const uint16_t blocks[4])
{
	memcpy(sent, blocks, sizeof(sent));
}

static void encoder_start(void)
{
	rds_encoder_sink_t sink = { .group = group_sent };

	memset(&enc, 0, sizeof(enc));
	rds_encoder_init(&enc, 192000, 0x1234, "RADIO 1", "", 0, NULL);
	rds_encoder_set_sink(&enc, &sink);
	enc.warmup_countdown = 0;
	enc.ct_enabled = 0;
}

/* 685 groups are a minute; the clock of the encoder goes on with them */
static void next_group(void)
{
	static int count;

	if (++count % 685 == 0)
		enc.ct_correction += 60;
	rds_generate_group(&enc);
	rds_group_sent(&enc);
}

/* the next n groups 14A: variant, block C, PI of the other network */
static const char *eon_groups(int n)
{
	static char text[1000];
	int i;

	text[0] = '\0';
	for (i = 0; i < 2000 && n; i++) {
		next_group();
		if (sent[1] >> 11 != 0x1C)
			continue;
		n--;
		snprintf(text + strlen(text), sizeof(text) - strlen(text), "%s%d:%04X:%04X", text[0] ? " " : "", sent[1] & 15, sent[2], sent[3]);
	}
	return text;
}

static int eon_is(int n, const char *expected)
{
	const char *is = eon_groups(n);

	if (!strcmp(is, expected))
		return 1;
	printf("      is        %s\n      should be %s\n", is, expected);
	return 0;
}

static void test_eon(void)
{
	rds_eon_entry_t *eon;

	/* method A (7.5.2.2): count and first frequency, then pairs, filler 205 */
	encoder_start();
	rds_enc_eon_add(&enc, 0x5678, "NEWS", 3, 1);
	check(eon_is(5, "0:4E45:5678 1:5753:5678 2:2020:5678 3:2020:5678 13:1800:5678"), "name and programme type, nothing that is not known");
	rds_enc_eon_af_add(&enc, 0x5678, 876);
	rds_enc_eon_restart(&enc);
	check(eon_is(6, "0:4E45:5678 1:5753:5678 2:2020:5678 3:2020:5678 4:E101:5678 13:1800:5678"), "one frequency");
	rds_enc_eon_af_add(&enc, 0x5678, 985);
	rds_enc_eon_af_add(&enc, 0x5678, 1079);
	rds_enc_eon_af_add(&enc, 0x5678, 1000);
	eon = rds_enc_eon_ensure(&enc, 0x5678);
	eon->af[4] = 225;
	eon->af_type[4] = RDS_AF_FREQ_LF;
	eon->af_count = 5;
	rds_enc_eon_restart(&enc);
	eon_groups(4);
	check(eon_is(5, "4:E501:5678 4:6ECC:5678 4:7DFA:5678 4:09CD:5678 13:1800:5678"), "a longer list with a long wave frequency");

	/* mapped (7.5.3): 5 to 8 for the same tuned frequency, 9 LF and MF, 10 the other FM band */
	eon->mapped_af[0] = (rds_mapped_af_t){ .tuned_af = 120, .on_af = 125 };
	eon->mapped_af[1] = (rds_mapped_af_t){ .tuned_af = 120, .on_af = 126 };
	eon->mapped_af[2] = (rds_mapped_af_t){ .tuned_af = 110, .on_af = 127 };
	eon->mapped_af[3] = (rds_mapped_af_t){ .tuned_af = 120, .on_af = 9, .kind = RDS_MAPPED_LF_MF };
	eon->mapped_af[4] = (rds_mapped_af_t){ .tuned_af = 121, .on_af = 124, .kind = RDS_MAPPED_OTHER_FM };
	eon->mapped_af_count = 5;
	rds_enc_eon_restart(&enc);
	eon_groups(4);
	check(eon_is(5, "4:E501:5678 4:6ECC:5678 4:7DFA:5678 4:09CD:5678 13:1800:5678"), "a list and mapped pairs are not mixed");
	rds_enc_eon_af_clear(&enc, 0x5678);
	rds_enc_eon_restart(&enc);
	eon_groups(4);
	check(eon_is(6, "5:787D:5678 6:787E:5678 5:6E7F:5678 9:7809:5678 10:797C:5678 13:1800:5678"), "mapped pairs");

	/* linkage, programme item, broadcaster's data; another network after it; switched off by MEC 3F */
	eon->linkage_la = 1;
	eon->linkage_lsn = 0x123;
	eon->pin_day = 15;
	eon->pin_hour = 19;
	eon->broadcaster_data = 0xABCD;
	eon->mapped_af_count = 0;
	rds_enc_eon_add(&enc, 0x5679, "", 0, 0);
	rds_enc_eon_set_ps(&enc, 0x5678, "R\303\204DIO");
	check(!memcmp(eon->ps, "R\xD1" "DIO   ", 8), "a name in the character set of RDS");
	rds_enc_eon_restart(&enc);
	eon_groups(4);
	check(eon_is(5, "12:8123:5678 13:1800:5678 14:7CC0:5678 15:ABCD:5678 13:0000:5679"), "the other elements, then the next network");
	rds_enc_eon_set_enable_flags(&enc, 0x5678, RDS_EON_FLAG_PIN);
	rds_enc_eon_restart(&enc);
	check(eon_is(3, "14:7CC0:5678 13:0000:5679 14:7CC0:5678"), "only the elements that are switched on");
	rds_enc_eon_set_enable_flags(&enc, 0x5678, 0);
	rds_enc_eon_set_enable_flags(&enc, 0x5679, 0);
	check(eon_is(1, "") && sent[0] == 0x1234, "all switched off: other groups instead");
}

/* where groups of this type and block B bits come within the next n groups */
static int places(int n, uint16_t mask, uint16_t value, uint16_t pi, int *place)
{
	int i, count = 0;

	for (i = 0; i < n; i++) {
		next_group();
		if ((sent[1] & mask) == value && sent[3] == pi)
			place[count++] = i;
	}
	return count;
}

#define TYPE_AND_LOW	0xF81F		/* group type and the five lowest bits of block B */

/* what the encoder sends of another network is what the decoder knows of it */
static void test_eon_decoder(void)
{
	static rds_decoder_t dec;
	uint8_t status[4] = { RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID };
	static const uint8_t list[] = { 4, 228, 1, 4, 110, 204, 4, 250, 9, 4, 250, 16 };
	static const uint8_t pairs[] = { 5, 120, 125, 6, 120, 126, 5, 110, 127, 9, 120, 9, 10, 121, 124 };
	const rds_eon_entry_t *eon;
	int i;

	encoder_start();
	rds_enc_eon_add(&enc, 0x5678, "NEWS", 3, 1);
	rds_enc_eon_add(&enc, 0x5679, "TRAFFIC", 3, 1);
	rds_enc_eon_set_af_data(&enc, 0x5678, list, sizeof(list));
	rds_enc_eon_set_af_data(&enc, 0x5679, pairs, sizeof(pairs));
	rds_decoder_init_groups(&dec, 0, 0, 0);
	for (i = 0; i < 2000; i++) {
		next_group();
		rds_decoder_feed_group(&dec, sent, status);
	}
	eon = rds_dec_get_eon_by_pi(&dec, 0x5678);
	check(eon && eon->af_count == 5 && eon->af[0] == 876 && eon->af[1] == 985 && eon->af[2] == 1079 && eon->af[3] == 225 && eon->af[4] == 531
	   && eon->af_type[2] == RDS_AF_FREQ_VHF && eon->af_type[3] == RDS_AF_FREQ_LF && eon->af_type[4] == RDS_AF_FREQ_MF && !eon->mapped_af_count, "the decoder knows the list");
	eon = rds_dec_get_eon_by_pi(&dec, 0x5679);
	check(eon && eon->mapped_af_count == 5 && !eon->af_count && !memcmp(eon->mapped_af, enc.eon_tx[1].mapped_af, 5 * sizeof(rds_mapped_af_t)), "and the mapped pairs");

	/* with two FM frequencies the code after 250 is in the next group */
	rds_enc_eon_af_clear(&enc, 0x5678);
	rds_enc_eon_set_af_data(&enc, 0x5678, (const uint8_t []){ 4, 227, 1, 4, 110, 250, 4, 9, 205 }, 9);
	rds_enc_eon_restart(&enc);
	eon_groups(4);
	check(eon_is(2, "4:E301:5678 4:6EFA:5678"), "a long wave frequency in two groups");
	rds_decoder_exit(&dec);
	rds_decoder_init_groups(&dec, 0, 0, 0);
	for (i = 0; i < 2000; i++) {
		next_group();
		rds_decoder_feed_group(&dec, sent, status);
	}
	eon = rds_dec_get_eon_by_pi(&dec, 0x5678);
	check(eon && eon->af_count == 3 && eon->af[0] == 876 && eon->af[1] == 985 && eon->af[2] == 225 && eon->af_type[2] == RDS_AF_FREQ_LF, "arrives as well");
	rds_decoder_exit(&dec);
}

/* 7.6.1: all data of all networks within two minutes (1370 groups) */
static void test_eon_cycle(void)
{
	static int at[3000];
	char name[9];
	int networks, i, n, slowest = 0, last;
	uint16_t mhz;

	for (networks = 1; networks <= 17; networks += 4) {
		encoder_start();
		rds_enc_set_rt(&enc, "A radio text");
		for (i = 0; i < networks; i++) {
			snprintf(name, sizeof(name), "NET %d", i);
			rds_enc_eon_add(&enc, 0x5000 + i, name, 3, 1);
			for (mhz = 880; mhz < 880 + 60; mhz += 6)
				rds_enc_eon_af_add(&enc, 0x5000 + i, mhz + i);
		}
		n = places(3000, TYPE_AND_LOW, 0xE010, 0x5000 + networks - 1, at);
		last = -1;
		slowest = 0;
		for (i = 0; i < n; i++) {
			if (last >= 0 && at[i] - last > slowest)
				slowest = at[i] - last;
			last = at[i];
		}
		printf("      %d networks: every %d groups, %.0f s; %d of %d groups in the sequence\n", networks, slowest, slowest / 11.418, rds_eon_slots(&enc), enc.group_sched_len);
		check(n > 1 && slowest <= 1370 && fabs(slowest / 11.418 - rds_enc_eon_cycle(&enc)) < 2.0, "within two minutes");
	}
	check(rds_eon_slots(&enc) * 3 <= enc.group_sched_len, "at most a third of all groups");
}

/* A source that repeats what it has set does not start the sequence anew */
static void test_sequence_goes_on(void)
{
	static int at[600];
	int i, n = 0;

	encoder_start();
	rds_enc_eon_add(&enc, 0x5001, "ONE", 3, 1);
	for (i = 0; i < 60; i++) {
		rds_enc_eon_add(&enc, 0x5001, "ONE", 3, 1);
		n += places(5, 0xF800, 0xE000, 0x5001, at);
	}
	check(n >= 15, "14A is sent while the network is given again every 5 groups");
}

static void test_eon_bursts(void)
{
	int a[2000], b[2000], n, i, min = 9999, max = 0;

	/* 7.6.3: 14B with TP(ON) = 1, TA(ON) = 1; four to eight, at least four a second (11.4 groups) */
	encoder_start();
	rds_enc_eon_add(&enc, 0x5678, "NEWS", 3, 1);
	rds_enc_eon_add(&enc, 0x5679, "TRAFFIC", 3, 1);
	check(places(500, 0xF800, 0xE800, 0x5678, a) == 0, "no 14B while nothing changes");
	rds_enc_eon_set_ta(&enc, 0x5678, 1);
	n = places(500, TYPE_AND_LOW, 0xE818, 0x5678, a);
	check(n == 8 && a[0] == 0 && a[7] == 14 && sent[0] == 0x1234, "eight 14B when an announcement starts, every other group");
	rds_enc_eon_set_ta(&enc, 0x5678, 1);
	check(places(500, 0xF800, 0xE800, 0x5678, a) == 0, "none when it is told again");
	rds_enc_eon_set_ta(&enc, 0x5678, 0);
	n = places(500, TYPE_AND_LOW, 0xE810, 0x5678, a);
	check(n == 8 && a[0] == 0, "eight when it ends");

	/* two networks at once: the bursts start 2 s (22.8 groups) apart */
	rds_enc_eon_set_ta(&enc, 0x5678, 1);
	rds_enc_eon_set_ta(&enc, 0x5679, 1);
	for (i = n = 0; i < 500; i++) {
		next_group();
		if ((sent[1] & TYPE_AND_LOW) == 0xE818)
			(sent[3] == 0x5678 ? a : b)[n++] = i;
	}
	check(n == 16 && a[0] == 0 && b[8] >= 23 && b[8] <= 25, "two networks: 2 s between the starts");

	/* the burst control of IEC 62106-10 A.6.8 */
	rds_enc_eon_set_ta_burst(&enc, 0, 5, 3);
	rds_enc_eon_set_ta(&enc, 0x5678, 0);
	n = places(500, TYPE_AND_LOW, 0xE810, 0x5678, a);
	check(n == 5 && a[1] - a[0] == 4, "five at the end, three other groups between them");
	rds_enc_eon_set_ta_burst(&enc, RDS_EON_TA_UNTIL, 0, 8);
	rds_enc_eon_set_ta(&enc, 0x5678, 1);
	n = places(900, TYPE_AND_LOW, 0xE818, 0x5678, a);
	check(n == 100, "as long as it lasts");
	rds_enc_eon_set_ta(&enc, 0x5678, 0);
	check(places(500, 0xF800, 0xE800, 0x5678, a) == 0, "and no longer");

	/* a network without traffic programme */
	rds_enc_eon_set_ta_burst(&enc, 8, 0, 1);
	rds_enc_eon_set_tp(&enc, 0x5678, 0);
	rds_enc_eon_set_ta(&enc, 0x5678, 1);
	check(places(500, 0xF800, 0xE800, 0x5678, a) == 0, "none for a network without traffic programme");

	/* 7.6.4: variant 13 four to eight times within 4 s (45.6 groups) */
	encoder_start();
	rds_enc_eon_add(&enc, 0x5678, "NEWS", 3, 1);
	rds_enc_eon_set_pty(&enc, 0x5678, 3);
	next_group();
	check((sent[1] >> 11) != 0x1C, "a programme type that stays: nothing");
	rds_enc_eon_set_pty(&enc, 0x5678, 4);
	n = places(46, TYPE_AND_LOW, 0xE01D, 0x5678, a);
	for (i = 1; i < n; i++) {
		if (a[i] - a[i - 1] < min)
			min = a[i] - a[i - 1];
		if (a[i] - a[i - 1] > max)
			max = a[i] - a[i - 1];
	}
	check(n >= 6 && n <= 8 && a[0] == 0 && min > 1, "a new one: at least six within 4 s, not one after the other");
}

/* groups of this type (and version) among the next n; how many of them announce the application, any if 0 */
static int groups_sent(int n, enum rds_group_type type, uint16_t aid)
{
	int i, count = 0;

	for (i = 0; i < n; i++) {
		next_group();
		count += (sent[1] >> 11) == type && (!aid || sent[3] == aid);
	}
	return count;
}

/* RT or eRT, never both (IEC 62106-6 C.3) */
static void test_rt_or_ert(void)
{
	encoder_start();
	rds_enc_set_rt(&enc, "A radio text");
	rds_enc_oda_add(&enc, RDS_GROUP_11A, RDS_ODA_AID_RT_PLUS, 0);
	rds_enc_oda_add(&enc, RDS_GROUP_12A, RDS_ODA_AID_ERT, RDS_ERT_3A_MSG_UTF8_LTR_E3);
	rds_enc_scheduler_update(&enc);
	check(groups_sent(200, RDS_GROUP_2A, 0) > 20 && groups_sent(200, RDS_GROUP_11A, 0) > 5 && !groups_sent(200, RDS_GROUP_12A, 0), "radio text and its marks while there is no enhanced text");
	rds_enc_set_ert(&enc, (const uint8_t *)"Enhanced", 8);
	rds_enc_scheduler_update(&enc);
	next_group();
	check(!groups_sent(200, RDS_GROUP_2A, 0) && !groups_sent(200, RDS_GROUP_11A, 0) && !groups_sent(200, RDS_GROUP_3A, RDS_ODA_AID_RT_PLUS)
	   && groups_sent(200, RDS_GROUP_12A, 0) && groups_sent(200, RDS_GROUP_3A, RDS_ODA_AID_ERT), "the enhanced text takes their place");
	rds_enc_set_rt(&enc, "Another");
	next_group();
	check(!groups_sent(200, RDS_GROUP_2A, 0), "a radio text set now waits");
	rds_enc_set_ert(&enc, (const uint8_t *)"", 0);
	rds_enc_scheduler_update(&enc);
	next_group();
	check(groups_sent(200, RDS_GROUP_2A, 0) > 20 && groups_sent(200, RDS_GROUP_3A, RDS_ODA_AID_RT_PLUS), "and is sent once the enhanced text is empty");
}

/* Four groups per second for the enhanced text, whatever else is sent, counted over two minutes */
static void test_ert_rate(void)
{
	static const char *const names[] = { "nothing else", "marks, country, PTYN", "and 9 other networks", "and paging", "17 networks, enhanced paging, warnings, in-house, long PS" };
	int step, i, n = 2 * 60 * RDS_GROUPS_PER_SECOND, ert, ps, before, gap, last, last_3a, gap_3a, paging;
	char name[9];
	uint16_t mhz;

	for (step = 0; step < 5; step++) {
		encoder_start();
		rds_enc_set_rt(&enc, "A radio text");
		if (step >= 1) {
			rds_enc_set_ecc(&enc, 0xE0);
			rds_enc_set_ptyn(&enc, "Football");
			rds_enc_oda_add(&enc, RDS_GROUP_11A, RDS_ODA_AID_ERT_PLUS, 0);
		}
		for (i = 0; i < (step == 4 ? 17 : 9) && step >= 2; i++) {
			snprintf(name, sizeof(name), "NET %d", i);
			rds_enc_eon_add(&enc, 0x5000 + i, name, 3, 1);
			for (mhz = 880; mhz < 880 + 60; mhz += 6)
				rds_enc_eon_af_add(&enc, 0x5000 + i, mhz + i);
		}
		if (step >= 3)
			rds_enc_paging_set_enabled(&enc, 1);
		if (step >= 4) {
			rds_enc_paging_set_13a_notify(&enc, 1);
			enc.paging.notify_50bit = 1;
			enc.ews_9a_active = enc.ih.active = enc.long_ps_active = 1;
		}
		rds_enc_scheduler_update(&enc);
		before = groups_sent(n, RDS_GROUP_0A, 0);
		rds_enc_oda_add(&enc, RDS_GROUP_12A, RDS_ODA_AID_ERT, RDS_ERT_3A_MSG_UTF8_LTR_E3);
		rds_enc_set_ert(&enc, (const uint8_t *)"An enhanced text", 16);
		rds_enc_scheduler_update(&enc);
		ert = ps = gap = gap_3a = paging = 0;
		last = last_3a = -1;
		for (i = 0; i < n; i++) {
			next_group();
			ps += (sent[1] >> 11) == RDS_GROUP_0A;
			paging += (sent[1] >> 11) == RDS_GROUP_1A || (sent[1] >> 11) == RDS_GROUP_13A;
			if ((sent[1] >> 11) == RDS_GROUP_12A) {
				ert++;
				gap = (i - last > gap) ? i - last : gap;
				last = i;
			}
			if ((sent[1] >> 11) == RDS_GROUP_3A && sent[3] == RDS_ODA_AID_ERT) {
				gap_3a = (i - last_3a > gap_3a) ? i - last_3a : gap_3a;
				last_3a = i;
			}
		}
		printf("      %s: %.2f per second, at most %d groups apart; 3A every %.1f s; 0A %.2f per second, %.2f with RT; 1A and 13A %.2f per second; EON round %.0f s; %d groups in the sequence\n", names[step],
		       ert / 120.0, gap, gap_3a / RDS_GROUPS_PER_SECOND, ps / 120.0, before / 120.0, paging / 120.0, rds_enc_eon_cycle(&enc), enc.group_sched_len);
		check(ert >= 480 && ert < 600, "four groups of enhanced text per second");
		check(step < 3 || paging > 200, "with the groups of paging, that are sent out of turn");
		check(gap_3a <= 10.0 * RDS_GROUPS_PER_SECOND, "announced every 10 s");
	}
}

/* The same bytes are another text when the announcement (3A) gives another encoding */
static void test_ert_encoding(void)
{
	static rds_decoder_t dec;
	const uint8_t status[4] = { RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID, RDS_STATUS_VALID };
	const uint16_t groups[2][4] = { { 0x1234, 0xC000, 0x4142, 0x4344 }, { 0x1234, 0xC001, 0x0D0D, 0x0D0D } };
	rds_oda_app_t oda = { .aid = RDS_ODA_AID_ERT, .carrier_group = RDS_GROUP_12A };
	static const uint16_t messages[3] = { RDS_ERT_3A_MSG_UTF8_LTR_E3, 0, RDS_ERT_3A_MSG_UTF8_LTR_E3 };
	int step, i, good = 0;

	for (step = 0; step < 3; step++) {
		oda.message = messages[step];
		for (i = 0; i < 2; i++)
			rds_decode_ert(&dec, groups[i], status, &oda);
		good += dec.ert_has_complete && !memcmp(dec.ert_dec_complete.ert, "ABCD\r", 5)
		     && dec.ert_dec_complete.encoding == ((step == 1) ? RDS_ERT_ENCODING_UCS2 : RDS_ERT_ENCODING_UTF8);
	}
	check(good == 3, "the encoding of a complete text follows the announcement");
}

int main(void)
{
	loglevel = LOGL_ERROR;
	test_lf_mf();
	test_eon();
	test_eon_decoder();
	test_eon_bursts();
	test_eon_cycle();
	test_sequence_goes_on();
	test_rt_or_ert();
	test_ert_rate();
	test_ert_encoding();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
