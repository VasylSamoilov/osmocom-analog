/* Clears the mark "erased after too many wrong passwords" of a BlackBerry 957 with software 2.1.
 *
 * While the mark is set, the home screen has no Radio icon and the radio goes off at each start of the
 * software. The mark is one byte in the only record of the database "Password".
 */
#include "Pager.h"
#include "FileSys.h"

#define RECORD_SIZE		45	/* one leading zero byte and the settings (44 bytes) */
#define OFFSET_PASSWORD_SET	0x15
#define OFFSET_WRONG_COUNT	0x16
#define OFFSET_LIMITS		0x23	/* password length and similar limits, in front of the mark */
#define OFFSET_MARK		0x2B
#define MARK_BIT		0x01

/* Positions of the text lines on the screen, in pixels from the top */
#define LINE_TITLE		0
#define LINE_STATE		14
#define LINE_RECORD		28
#define LINE_HELP		46

/* Until the user presses a key in it, the program comes to the front at this interval. Units of 10 ms. */
#define SHOW_TIMER		1
#define SHOW_TICKS		800

/* Name and stack size in bytes, read by the system when it starts the program */
char VersionPtr[] = "Radio Fix";
int AppStackSize = 3000;

/* The handheld has memory for the .data section only, so every variable needs an initial value */
static BOOL key_pressed = FALSE;
static const char *problem = NULL;	/* why the mark cannot be cleared */

/* Returns the record when it is exactly as expected, otherwise NULL with the reason in problem */
static const volatile BYTE *find_record(HandleType *handle)
{
	static const BYTE limits[OFFSET_MARK - OFFSET_LIMITS] = { 1, 4, 1, 60, 1, 0, 0, 0 };
	HandleType db, rec;
	const volatile BYTE *data;
	int i;

	db = DbGetHandle("Password");
	if (db < 0) {
		problem = "No password settings";
		return NULL;
	}
	rec = DbFirstRec(db);
	if (rec < 0 || DbNextRec(rec) >= 0) {
		problem = "Not exactly one record";
		return NULL;
	}
	if (DbRecSize(rec, TRUE) != RECORD_SIZE) {
		problem = "Unknown record size";
		return NULL;
	}
	data = (const volatile BYTE *)HandleToPoint(rec, DbPointTable());
	/* The hash of the password comes first and is zero without a password */
	for (i = 0; i <= OFFSET_PASSWORD_SET; i++) {
		if (data[i]) {
			problem = "A password is set";
			return NULL;
		}
	}
	if (data[OFFSET_WRONG_COUNT]) {
		problem = "Wrong passwords counted";
		return NULL;
	}
	/* The limits still have their default values, which shows that the offsets are right */
	for (i = 0; i < (int)sizeof(limits); i++) {
		if (data[OFFSET_LIMITS + i] != limits[i]) {
			problem = "Unknown settings";
			return NULL;
		}
	}
	if (data[OFFSET_MARK] & ~MARK_BIT) {
		problem = "Unknown value of the mark";
		return NULL;
	}
	problem = NULL;
	*handle = rec;
	return data;
}

static void put_line(int y, const char *text)
{
	LcdPutStringXY(0, y, text, -1, TEXT_NORMAL);
	LcdClearToEndOfLine();
}

static void show(void)
{
	HandleType rec, db;
	const volatile BYTE *data = find_record(&rec);
	char text[40];

	LcdClearDisplay();
	put_line(LINE_TITLE, "Radio Fix");
	if (!data) {
		put_line(LINE_STATE, problem);
		db = DbGetHandle("Password");
		rec = db < 0 ? db : DbFirstRec(db);
		RimSprintf(text, sizeof(text), "db %d rec %d size %d", db, rec, rec < 0 ? 0 : DbRecSize(rec, TRUE));
		put_line(LINE_RECORD, text);
		put_line(LINE_HELP, "Nothing is changed. Esc: leave");
	} else if (data[OFFSET_MARK]) {
		put_line(LINE_STATE, "Mark is SET: radio blocked");
		put_line(LINE_HELP, "C: clear and restart  Esc: leave");
	} else {
		put_line(LINE_STATE, "Mark is clear: all good");
		put_line(LINE_HELP, "Esc: leave");
	}
}

static void clear_mark(void)
{
	static const BYTE mask = (BYTE)~MARK_BIT;
	HandleType rec;
	const volatile BYTE *data = find_record(&rec);
	STATUS status;

	if (!data || !data[OFFSET_MARK])
		return;
	/* Only turns the bit from 1 to 0, which the flash can do without erasing */
	status = DbAndRec(rec, &mask, sizeof(mask), OFFSET_MARK);
	data = find_record(&rec);
	if (status != DB_OK || !data || data[OFFSET_MARK]) {
		show();
		put_line(LINE_RECORD, "FAILED, not restarted");
		return;
	}
	/* The home screen still holds the old value and would save it with its next change */
	RimInitiateReset();
}

static void key(char ch)
{
	key_pressed = TRUE;
	if (ch == 'c' || ch == 'C')
		clear_mark();
	else if (ch == KEY_ESCAPE)
		RimInvokeTaskSwitcher();
}

static void show_program(void)
{
	if (key_pressed)
		RimKillTimer(SHOW_TIMER);
	else if (RimGetForegroundApp() != RimGetCurrentTaskID())
		RimRequestForeground(RimGetCurrentTaskID());
}

void PagerMain(void)
{
	static const PID pid = { VersionPtr, TRUE, NULL };
	MESSAGE msg;

	RimSetPID(&pid);
	RimSetTimer(SHOW_TIMER, SHOW_TICKS, TIMER_PERIODIC);
	show();
	for (;;) {
		RimGetMessage(&msg);
		if (msg.Device == DEVICE_KEYPAD && msg.Event == KEY_DOWN)
			key((char)msg.SubMsg);
		else if (msg.Device == DEVICE_TIMER && msg.Event == SHOW_TIMER)
			show_program();
		else if (msg.Device == DEVICE_SYSTEM && msg.Event == SWITCH_FOREGROUND)
			show();
	}
}
