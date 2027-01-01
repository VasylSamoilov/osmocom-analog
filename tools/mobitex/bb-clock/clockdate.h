/* Date arithmetic for the network time: minutes of local time since 1985-01-01 00:00 */
#ifndef CLOCKDATE_H
#define CLOCKDATE_H

typedef struct clockdate {
	int year;
	int month;	//!< 1..12
	int day;	//!< 1..31
	int weekday;	//!< 0..6, 0 = Sunday
	int hour;
	int minute;
} clockdate_t;

/* Convert minutes since 1985-01-01 00:00 to a date */
void clockdate_from_minutes(long minutes, clockdate_t *date);

/* Convert a date to minutes since 1985-01-01 00:00; the weekday is not used */
long clockdate_to_minutes(const clockdate_t *date);

/* A year before min_year stands for a later one with the same calendar: return the first year from
 * min_year on that has the same length and starts on the same weekday. Other years are returned as is. */
int clockdate_restore_year(int year, int min_year);

/* Nonzero when the two minute counts are more than limit minutes apart */
int clockdate_differs(long a, long b, long limit);

#endif /* CLOCKDATE_H */
