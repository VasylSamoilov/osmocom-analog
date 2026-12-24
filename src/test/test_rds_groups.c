/* The groups the RDS encoder sends, bit by bit against IEC 62106-2: frequency codes */

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "../libsample/sample.h"
#include "../radio/rds.h"
#include "../radio/rds_tables.h"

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

int main(void)
{
	test_lf_mf();
	printf("%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
