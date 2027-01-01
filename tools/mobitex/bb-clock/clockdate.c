/* Date arithmetic for the network time: minutes of local time since 1985-01-01 00:00 */
#include "clockdate.h"

#define EPOCH_YEAR	1985
#define EPOCH_WEEKDAY	2	/* 1985-01-01 was a Tuesday, 0 = Sunday */
#define DAYS_PER_WEEK	7
#define MINUTES_PER_HOUR 60
#define MINUTES_PER_DAY	(24 * MINUTES_PER_HOUR)

static int is_leap(int year)
{
	return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
}

static int year_days(int year)
{
	return 365 + is_leap(year);
}

static int month_days(int year, int month)
{
	static const unsigned char days[12] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };

	return days[month - 1] + (month == 2 && is_leap(year));
}

/* Days from 1985-01-01 to 1 January of the year, which must not be before 1985 */
static long days_before_year(int year)
{
	long days = 0;
	int y;

	for (y = EPOCH_YEAR; y < year; y++)
		days += year_days(y);
	return days;
}

static int weekday_of(long days)
{
	return (int)((days + EPOCH_WEEKDAY) % DAYS_PER_WEEK);
}

void clockdate_from_minutes(long minutes, clockdate_t *date)
{
	long days = minutes / MINUTES_PER_DAY;
	int rest = (int)(minutes % MINUTES_PER_DAY);

	date->hour = rest / MINUTES_PER_HOUR;
	date->minute = rest % MINUTES_PER_HOUR;
	date->weekday = weekday_of(days);
	for (date->year = EPOCH_YEAR; days >= year_days(date->year); date->year++)
		days -= year_days(date->year);
	for (date->month = 1; days >= month_days(date->year, date->month); date->month++)
		days -= month_days(date->year, date->month);
	date->day = (int)days + 1;
}

long clockdate_to_minutes(const clockdate_t *date)
{
	long days = days_before_year(date->year);
	int month;

	for (month = 1; month < date->month; month++)
		days += month_days(date->year, month);
	days += date->day - 1;
	return days * MINUTES_PER_DAY + date->hour * MINUTES_PER_HOUR + date->minute;
}

int clockdate_restore_year(int year, int min_year)
{
	int weekday = weekday_of(days_before_year(year));
	int match = min_year;

	if (year >= min_year)
		return year;
	while (is_leap(match) != is_leap(year) || weekday_of(days_before_year(match)) != weekday)
		match++;
	return match;
}

int clockdate_differs(long a, long b, long limit)
{
	return a - b > limit || b - a > limit;
}
