/* Tests the date arithmetic on the PC, against the C library's calendar */
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include "clockdate.h"

#define EPOCH_1985	473385600	/* 1985-01-01 00:00 UTC in Unix time (s) */
#define LAST_SENT_YEAR	2015		/* latest year the base sends with --retro-time 1 */

static int failures;

#define CHECK(ok, ...) do { \
	if (!(ok)) { \
		failures++; \
		printf("FAIL line %d: ", __LINE__); \
		printf(__VA_ARGS__); \
		printf("\n"); \
	} \
} while (0)

static struct tm tm_of(int year, int month, int day, int hour, int minute)
{
	struct tm tm = { .tm_year = year - 1900, .tm_mon = month - 1, .tm_mday = day, .tm_hour = hour,
			 .tm_min = minute };

	timegm(&tm);
	return tm;
}

static long minutes_of(int year, int month, int day, int hour, int minute)
{
	struct tm tm = tm_of(year, month, day, hour, minute);

	return (long)((timegm(&tm) - EPOCH_1985) / 60);
}

static void check_date(int year, int month, int day, int hour, int minute)
{
	long minutes = minutes_of(year, month, day, hour, minute);
	int weekday = tm_of(year, month, day, hour, minute).tm_wday;
	clockdate_t d;

	clockdate_from_minutes(minutes, &d);
	CHECK(d.year == year && d.month == month && d.day == day && d.hour == hour && d.minute == minute
	      && d.weekday == weekday, "%d-%02d-%02d %02d:%02d gave %d-%02d-%02d %02d:%02d weekday %d",
	      year, month, day, hour, minute, d.year, d.month, d.day, d.hour, d.minute, d.weekday);
	CHECK(clockdate_to_minutes(&d) == minutes, "%d-%02d-%02d: %ld minutes, not %ld", year, month, day,
	      clockdate_to_minutes(&d), minutes);
}

static int same_calendar(int a, int b)
{
	struct tm first_a = tm_of(a, 1, 1, 0, 0), first_b = tm_of(b, 1, 1, 0, 0);
	struct tm last_a = tm_of(a, 12, 31, 0, 0), last_b = tm_of(b, 12, 31, 0, 0);

	return first_a.tm_wday == first_b.tm_wday && last_a.tm_yday == last_b.tm_yday;
}

/* The latest year up to 2015 with the calendar of the given year, as the base chooses it */
static int sent_year(int year)
{
	int past;

	if (year <= LAST_SENT_YEAR)
		return year;
	for (past = LAST_SENT_YEAR; !same_calendar(past, year); past--)
		;
	return past;
}

static void test_dates(void)
{
	long minutes;
	struct tm tm;

	check_date(1985, 1, 1, 0, 0);
	check_date(1985, 12, 31, 23, 59);
	check_date(1999, 12, 31, 23, 59);
	check_date(2000, 1, 1, 0, 0);
	check_date(2000, 2, 29, 12, 0);
	check_date(2000, 12, 31, 23, 59);
	check_date(2010, 2, 28, 23, 59);
	check_date(2010, 3, 1, 0, 0);
	check_date(2012, 2, 29, 23, 59);
	check_date(2012, 12, 31, 23, 59);
	check_date(2099, 12, 31, 23, 59);
	/* every day from 1985 to 2099, at a different minute each day */
	for (minutes = 0; minutes <= minutes_of(2099, 12, 31, 23, 59); minutes += 24 * 60 + 7) {
		time_t t = (time_t)minutes * 60 + EPOCH_1985;

		gmtime_r(&t, &tm);
		check_date(tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min);
	}
}

static void test_restore(void)
{
	int min_year, year, got;

	CHECK(clockdate_restore_year(2010, 2027) == 2027, "2010 from 2027");
	CHECK(clockdate_restore_year(2000, 2027) == 2028, "2000 from 2027");
	CHECK(clockdate_restore_year(2027, 2027) == 2027, "2027 from 2027");
	CHECK(clockdate_restore_year(2030, 2027) == 2030, "2030 from 2027");
	CHECK(clockdate_restore_year(2015, 2016) == 2026, "2015 from 2016");

	for (min_year = 2016; min_year <= 2063; min_year++) {
		/* no two years less than 6 apart have the same calendar */
		for (year = min_year; year < min_year + 6; year++) {
			got = clockdate_restore_year(sent_year(year), min_year);
			CHECK(got == year, "minimum %d: %d sent as %d restored as %d", min_year, year,
			      sent_year(year), got);
		}
		for (year = 1985; year <= LAST_SENT_YEAR; year++) {
			got = clockdate_restore_year(year, min_year);
			CHECK(got >= min_year && got <= min_year + 27 && same_calendar(got, year),
			      "minimum %d: %d restored as %d", min_year, year, got);
		}
	}
}

/* A whole year as the base sends it, 29 February and 31 December included */
static void test_received_year(int year, int min_year)
{
	clockdate_t d;
	struct tm want;
	int yday, days = tm_of(year, 12, 31, 0, 0).tm_yday + 1;

	for (yday = 0; yday < days; yday++) {
		clockdate_from_minutes(minutes_of(sent_year(year), 1, 1, 23, 59) + yday * 24L * 60, &d);
		d.year = clockdate_restore_year(d.year, min_year);
		want = tm_of(year, 1, 1 + yday, 23, 59);
		CHECK(d.year == year && d.month == want.tm_mon + 1 && d.day == want.tm_mday && d.hour == 23
		      && d.minute == 59 && d.weekday == want.tm_wday, "%d day %d gave %d-%02d-%02d weekday %d",
		      year, yday + 1, d.year, d.month, d.day, d.weekday);
	}
}

static void test_differs(void)
{
	CHECK(!clockdate_differs(1000, 1000, 2), "equal");
	CHECK(!clockdate_differs(1002, 1000, 2) && !clockdate_differs(1000, 1002, 2), "2 minutes");
	CHECK(clockdate_differs(1003, 1000, 2) && clockdate_differs(1000, 1003, 2), "3 minutes");
}

int main(void)
{
	int year;

	test_dates();
	test_restore();
	for (year = 2027; year < 2033; year++)
		test_received_year(year, 2027);
	test_differs();

	for (year = MIN_YEAR; clockdate_restore_year(sent_year(year), MIN_YEAR) == year; year++)
		;
	printf("minimum year %d: right up to and including %d (%d would be taken for %d)\n", MIN_YEAR, year - 1,
	       year, clockdate_restore_year(sent_year(year), MIN_YEAR));
	printf(failures ? "%d checks failed\n" : "all checks passed\n", failures);
	return failures != 0;
}
