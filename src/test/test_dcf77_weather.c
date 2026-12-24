/* DCF77 weather: the temperatures sent for every dataset, and the names shown for regions 60 to 89 */

#include <stdint.h>

static uint32_t sent;

/* Takes the data before the encryption */
#include "../dcf77/weather_crypt.h"
#define weather_encode keep_weather
static uint64_t keep_weather(uint32_t weather, uint64_t key)
{
	sent = weather;
	return key;
}
#include "../dcf77/weather.c"

static int fails;

/* Send every dataset of a day; day data are in the even ones and in the last one, for regions 60 to 89 */
static void check(int day, int night, int day_expected, int night_expected)
{
	int dataset, bad = 0;

	for (dataset = 0; dataset < 480; dataset++) {
		int part = dataset / 60;
		int expected = (part % 2 == 0 || part == 7) ? day_expected : night_expected;
		int celsius;

		generate_weather(1700000000, 0, 0, (dataset % 20) * 3, (dataset / 20 + 22) % 24, 1, 1, 0, 0, 0, 0, day, night);
		celsius = (int)((sent >> 16) & 0x3f) - 22;
		if (celsius != expected) {
			if (!bad++)
				fprintf(stderr, "dataset %d: %d instead of %d degrees\n", dataset, celsius, expected);
		}
	}
	if (bad)
		fails++;
	fprintf(stderr, "%s  day %d, night %d: %d wrong\n", bad ? "FAIL" : "ok  ", day, night, bad);
}

int main(void)
{
	check(20, 10, 20, 10);
	check(35, 20, 35, 20);
	check(-5, -12, -5, -12);
	/* the range of the field is -22 to 41 degrees */
	check(45, 41, 41, 41);
	check(-30, -40, -22, -22);

	fprintf(stderr, "%s\n", fails ? "FAILED" : "all passed");
	return fails != 0;
}
