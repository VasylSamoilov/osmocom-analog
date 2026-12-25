/* The RDS character set (table E.1 of EN 50067): each character is sent with the code it is shown for */

#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "../radio/rds_tables.h"

static int fails;

static void check(int ok, const char *what)
{
	if (!ok)
		fails++;
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
}

/* The text as a receiver shows it */
static const char *shown(const char *text, int *bad)
{
	static char out[300];
	uint8_t code[64];
	int len = rds_encode_text(text, code, sizeof(code), bad);

	rds_text_to_display(code, len, out, sizeof(out));
	return out;
}

int main(void)
{
	const char *texts[] = { "\304\214esk\303\275 rozhlas \305\231\305\241\305\276", "Wiadomo\305\233ci \304\207\305\204\305\272", "T\303\274rk\303\247e \304\260\304\261\305\237\304\237", "Price $5 \302\2443 \342\202\2542" };
	unsigned int i;
	int code, bad, wrong = 0;
	uint8_t back[4];

	/* 0x7F has no character, 0xFF is a second space */
	for (code = 0x20; code < 0xff; code++) {
		if (code == 0x7f)
			continue;
		bad = 0;
		if (rds_encode_text(rds_get_char(code), back, sizeof(back), &bad) != 1 || bad || back[0] != code) {
			printf("      code %02X '%s'\n", code, rds_get_char(code));
			wrong++;
		}
	}
	check(!wrong, "each character has its code");
	for (i = 0; i < sizeof(texts) / sizeof(texts[0]); i++) {
		bad = 0;
		check(!strcmp(shown(texts[i], &bad), texts[i]) && !bad, texts[i]);
	}
	bad = 0;
	check(!strcmp(shown("\304\232\305\207", &bad), "\304\233\305\210") && !bad, "capitals that the set does not have as small letters");
	bad = 0;
	check(!strcmp(shown("a~b", &bad), "a?b") && bad, "a character that the set does not have");
	bad = 0;
	check(rds_encode_text("ab\303\0cd", back, sizeof(back), &bad) == 3 && back[2] == '?' && bad, "a text that ends inside a character ends there, the cut character is reported");
	printf("\n%s\n", fails ? "FAILED" : "all passed");
	return fails ? 1 : 0;
}
