/* Sets the clock of a BlackBerry 957 from the time the Mobitex network sends */
#include "Pager.h"
#include "mobitex.h"
#include "clockdate.h"

#if MIN_YEAR < 1998 || MIN_YEAR > 2063
#error "MIN_YEAR must be 1998..2063: a restored year is up to 27 years later and the clock holds 1998..2090"
#endif

#define MAX_ERROR_MINUTES	2
#define CLASS_TYPE_TIME		((PCLASS_DTESERV << PACKET_CLASS_SHIFT) | MPAK_TIME)
#define TIME_MPAK_LENGTH	(INDEPENDENT_HEADER_SIZE + TIMESTAMP_LENGTH)
#define MID_MINUTE_SECOND	30	/* the network time has no seconds: at most 30 s off */

/* Name and stack size in bytes, read by the system when it starts the program */
char VersionPtr[] = "Network Clock";
int AppStackSize = 3000;

static void set_clock(const BYTE *stamp)
{
	TIME now;
	clockdate_t network, clock;
	long network_minutes;

	clockdate_from_minutes(((long)stamp[0] << 16) | (stamp[1] << 8) | stamp[2], &network);
	network.year = clockdate_restore_year(network.year, MIN_YEAR);
	network_minutes = clockdate_to_minutes(&network);

	RimGetDateTime(&now);
	clock.year = now.year;
	clock.month = now.month;
	clock.day = now.date;
	clock.hour = now.hour;
	clock.minute = now.minute;
	if (!clockdate_differs(network_minutes, clockdate_to_minutes(&clock), MAX_ERROR_MINUTES))
		return;

	/* now.TimeZone keeps the value of the handheld */
	now.year = (WORD)network.year;
	now.month = (BYTE)network.month;
	now.date = (BYTE)network.day;
	now.day = (BYTE)network.weekday;
	now.hour = (BYTE)network.hour;
	now.minute = (BYTE)network.minute;
	now.second = MID_MINUTE_SECOND;
	/* The time goes first: after it, midnight is at least 30 s away and cannot move the date */
	if (RimSetTime(&now))
		RimSetDate(&now);
}

static void receive_mpak(int tag)
{
	BYTE mpak[MAX_MPAK_SIZE];

	/* Without a header pointer the whole MPAK is copied, with its 8 octet header */
	if (RadioGetMpak(tag, NULL, mpak) != TIME_MPAK_LENGTH)
		return;
	if (mpak[PACKET_TYPE_OFFSET] != CLASS_TYPE_TIME || (mpak[TRAFFIC_STATE_OFFSET] & TRAFFIC_STATE_MASK))
		return;
	set_clock(mpak + TIMESTAMP_OFFSET);
}

void PagerMain(void)
{
	static const PID pid = { VersionPtr, FALSE, NULL };
	MESSAGE msg;

	RimSetPID(&pid);
	RadioRegister();
	for (;;) {
		RimGetMessage(&msg);
		/* Data[0] is the type of a user message (text, data, status, HPDATA), 0 for all other MPAKs */
		if (msg.Device == DEVICE_RADIO && msg.Event == MESSAGE_RECEIVED && msg.Data[0] == 0)
			receive_mpak((int)msg.SubMsg);
	}
}
