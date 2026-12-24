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

static void next_group(void)
{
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

int main(void)
{
	loglevel = LOGL_ERROR;
	test_lf_mf();
	test_eon();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
