/* recalibrate's measuring window rate (libcalibrate calibrate_window_rate()): the narrowest
 * max_rate / 2^k that holds the window's carriers; for more carriers than the per-channel chain
 * takes (SDR_ENGINE_MAX_CHAIN, 4) only a rate with a filter bank for them, else the window's group
 * is refused (the >4-carrier fix in 4d855aa was not tested). No SDR. */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <math.h>
#include "../libsample/sample.h"
#include "../libcalibrate/calibrate.h"
#include "../libsdr/sdr_engine.h"

/* libsdr's hooks into a program (as recalibrate has them) */
typedef struct sender sender_t;
int use_sdr = 0;
sender_t *get_sender_by_empfangsfrequenz(double freq);
sender_t *get_sender_by_empfangsfrequenz(double __attribute__((unused)) freq) { return NULL; }

static int failed;

#define CHECK(cond, what) do { \
	if (cond) \
		printf("  OK   %s\n", what); \
	else { \
		printf("  FAIL %s\n", what); \
		failed++; \
	} \
} while (0)

int main(void)
{
	static const int max_rates[] = { 8000000, 7680000 };
	char text[200];
	int m, n;

	printf("The window's rate for 1-8 GSM carriers 200 kHz apart\n");
	for (m = 0; m < 2; m++) {
		for (n = 1; n <= 8; n++) {
			/* n carriers side by side, centred: the outermost (n-1)/2 spacings out, + half a channel */
			double need = (n - 1) / 2.0 * 200e3 + 100e3;
			int r = calibrate_window_rate(max_rates[m], need, n, 0);
			int fits = calibrate_window_fits(r, need, n, 0);
			int narrower = !(r % 2) && calibrate_window_fits(r / 2, need, n, 0);

			snprintf(text, sizeof(text), "max %d S/s, %d carrier(s) (+-%.0f kHz): %d S/s, fits%s, not narrower",
				 max_rates[m], n, need / 1e3, r, (n > SDR_ENGINE_MAX_CHAIN) ? " with a filter bank" : "");
			CHECK(fits && !narrower, text);
		}
	}
	/* few carriers close together narrow down; many keep a rate with a bank */
	CHECK(calibrate_window_rate(8000000, 300e3, 3, 0) < 8000000, "3 carriers at 8 MS/s: a narrower rate");
	CHECK(calibrate_window_fits(calibrate_window_rate(8000000, 500e3, 5, 0), 500e3, 5, 0)
	   && calibrate_window_fits(calibrate_window_rate(8000000, 800e3, 8, 0), 800e3, 8, 0),
		"5 and 8 carriers at 8 MS/s: a rate whose filter bank takes them");

	if (failed) {
		printf("%d check(s) failed\n", failed);
		return 1;
	}
	printf("all checks passed\n");
	return 0;
}
