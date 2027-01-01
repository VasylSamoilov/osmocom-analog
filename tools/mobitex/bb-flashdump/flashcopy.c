/* Sends the flash of a BlackBerry 957 (Mobitex) over the serial port. It only reads. */
#include "Pager.h"

#define FLASH_START		0x3B10000ul	/* 79 sectors of 64 KiB up to FLASH_END */
#define FLASH_END		0x4000000ul
#define PROTOCOL_VERSION	1

#define SERIAL_SPEED		115200
#define SERIAL_BUFFER		2048
#define MAX_BLOCK		1024
#define CHECKSUM_SLICE		4096		/* bytes summed between two pauses */
#define PAUSE_TICKS		1		/* 10 ms: lets the system run its idle task */

#define HEADER_SIZE		13		/* "FD", type, sequence (2), address (4), length (4) */
#define CRC_SIZE		4
#define REQUEST_SIZE		(HEADER_SIZE + CRC_SIZE)
#define SEND_TRIES		500		/* pauses of 10 ms before an answer is given up */

/* Until the user presses a key in it, the program comes to the front at this interval. Units of 10 ms. */
#define SHOW_TIMER		1
#define SHOW_TICKS		800

#define LINE_TITLE		0
#define LINE_STATE		12
#define LINE_ADDRESS		24
#define LINE_HELP		42

/* Name and stack size in bytes, read by the system when it starts the program */
char VersionPtr[] = "Flash Copy";
int AppStackSize = 4000;

/* The handheld has memory for the .data section only, so every variable needs an initial value */
static DWORD crc_table[256] = { 0 };
static BYTE request[REQUEST_SIZE] = { 0 };
static int request_length = 0;
static BYTE answer[HEADER_SIZE + MAX_BLOCK + CRC_SIZE] = { 0 };
static BOOL active = FALSE;
static BOOL key_pressed = FALSE;
static DWORD shown = 0;

static void make_crc_table(void)
{
	DWORD value;
	int i, bit;

	for (i = 0; i < 256; i++) {
		value = (DWORD)i;
		for (bit = 0; bit < 8; bit++)
			value = (value >> 1) ^ ((value & 1) ? 0xEDB88320ul : 0);
		crc_table[i] = value;
	}
}

static DWORD crc32(DWORD crc, const BYTE *data, DWORD length)
{
	while (length--)
		crc = (crc >> 8) ^ crc_table[(BYTE)crc ^ *data++];
	return crc;
}

static DWORD get32(const BYTE *p)
{
	return p[0] | ((DWORD)p[1] << 8) | ((DWORD)p[2] << 16) | ((DWORD)p[3] << 24);
}

static void put32(BYTE *p, DWORD value)
{
	p[0] = (BYTE)value;
	p[1] = (BYTE)(value >> 8);
	p[2] = (BYTE)(value >> 16);
	p[3] = (BYTE)(value >> 24);
}

static BOOL in_flash(DWORD address, DWORD length)
{
	return address >= FLASH_START && address < FLASH_END && length && length <= FLASH_END - address;
}

static void put_line(int y, const char *text)
{
	LcdPutStringXY(0, y, text, -1, TEXT_NORMAL);
	LcdClearToEndOfLine();
}

static void show_state(const char *state)
{
	LcdClearDisplay();
	put_line(LINE_TITLE, "Flash Copy (reads only)");
	put_line(LINE_STATE, state);
	put_line(LINE_HELP, active ? "Q: stop" : "S: start   Esc: leave");
}

static void show_address(DWORD address)
{
	static char text[40] = { 0 };

	/* One update for each 8 KiB keeps the display from slowing the copy */
	if (address >> 13 == shown)
		return;
	shown = address >> 13;
	RimSprintf(text, sizeof(text), "%lx of %lx, %lu %%", address, FLASH_END,
		   (address - FLASH_START) / ((FLASH_END - FLASH_START) / 100));
	put_line(LINE_ADDRESS, text);
}

/* Sends the first length bytes of answer[] */
static void send_bytes(int length)
{
	int sent, done = 0, tries = 0;

	while (done < length && tries++ < SEND_TRIES) {
		sent = CommSendBuffer(answer + done, length - done);
		if (sent > 0)
			done += sent;
		if (done < length)
			RimSleep(PAUSE_TICKS);
	}
}

/* Sends an answer to the request in request[]; its payload is already in answer[] */
static void send_answer(BYTE type, DWORD length)
{
	int i;

	for (i = 0; i < HEADER_SIZE; i++)
		answer[i] = request[i];
	answer[2] = type;
	put32(answer + 9, length);
	length += HEADER_SIZE;
	put32(answer + length, ~crc32(0xFFFFFFFFul, answer, length));
	send_bytes((int)length + CRC_SIZE);
}

static void send_info(void)
{
	BYTE *p = answer + HEADER_SIZE;

	put32(p, PROTOCOL_VERSION | ((DWORD)MAX_BLOCK << 16));
	put32(p + 4, FLASH_START);
	put32(p + 8, FLASH_END);
	send_answer('i', 12);
}

static void send_block(DWORD address, DWORD length)
{
	const volatile BYTE *flash = (const volatile BYTE *)address;
	DWORD i;

	/* The CRC covers this copy, so a change of the flash in between cannot look like a line error */
	for (i = 0; i < length; i++)
		answer[HEADER_SIZE + i] = flash[i];
	send_answer('r', length);
	show_address(address);
}

/* CRC-32 with start value 0 and no inversion, like the one of the loader in the boot code */
static void send_checksum(DWORD address, DWORD length)
{
	DWORD crc = 0, part, position = address, left = length;

	while (left) {
		part = left < CHECKSUM_SLICE ? left : CHECKSUM_SLICE;
		crc = crc32(crc, (const BYTE *)position, part);
		position += part;
		left -= part;
		RimSleep(PAUSE_TICKS);
	}
	put32(answer + HEADER_SIZE, crc);
	send_answer('k', CRC_SIZE);
	show_address(address);
}

static void stop(const char *state)
{
	if (active)
		CommClosePort();
	active = FALSE;
	show_state(state);
}

static void start(void)
{
	DEVICE_INFO info;

	RimGetDeviceInfo(&info);
	if (info.deviceType != DEV_HANDHELD || info.networkType != NET_MOBITEX) {
		show_state("Only for a 957 for Mobitex");
		return;
	}
	if (!CommOpenPort(SERIAL_SPEED, 8, COMM_NO_PARITY, 1, SERIAL_BUFFER, SERIAL_BUFFER)) {
		show_state("The serial port is in use");
		return;
	}
	active = TRUE;
	request_length = 0;
	shown = 0;
	show_state("Waiting for the computer");
}

static void answer_request(void)
{
	DWORD address = get32(request + 5), length = get32(request + 9);

	switch (request[2]) {
	case 'I':
		send_info();
		show_state("Connected");
		break;
	case 'R':
		if (length <= MAX_BLOCK && in_flash(address, length))
			send_block(address, length);
		else
			send_answer('x', 0);
		break;
	case 'K':
		if (in_flash(address, length))
			send_checksum(address, length);
		else
			send_answer('x', 0);
		break;
	case 'E':
		send_answer('e', 0);
		/* The last answer must leave the buffer before the port closes */
		while (CommTxCount() > 0)
			RimSleep(PAUSE_TICKS);
		RimSleep(PAUSE_TICKS);
		stop("The computer is done");
		break;
	}
}

static void drop_first_byte(void)
{
	int i;

	request_length--;
	for (i = 0; i < request_length; i++)
		request[i] = request[i + 1];
}

static void receive(void)
{
	int ch;

	while (active && (ch = CommReadChar()) != -1) {
		request[request_length++] = (BYTE)ch;
		while (request_length && (request[0] != 'F' || (request_length > 1 && request[1] != 'D')))
			drop_first_byte();
		if (request_length < REQUEST_SIZE)
			continue;
		if (get32(request + HEADER_SIZE) == ~crc32(0xFFFFFFFFul, request, HEADER_SIZE)) {
			answer_request();
			request_length = 0;
		} else {
			drop_first_byte();
		}
	}
}

static void show_program(void)
{
	if (key_pressed)
		RimKillTimer(SHOW_TIMER);
	else if (RimGetForegroundApp() != RimGetCurrentTaskID())
		RimRequestForeground(RimGetCurrentTaskID());
}

static void key(char ch)
{
	key_pressed = TRUE;
	if (!active && (ch == 's' || ch == 'S')) {
		start();
	} else if (active && (ch == 'q' || ch == 'Q')) {
		send_answer('q', 0);
		while (CommTxCount() > 0)
			RimSleep(PAUSE_TICKS);
		RimSleep(PAUSE_TICKS);
		stop("Stopped");
	} else if (!active && ch == KEY_ESCAPE) {
		RimInvokeTaskSwitcher();
	}
}

void PagerMain(void)
{
	static const PID pid = { VersionPtr, TRUE, NULL };
	MESSAGE msg;

	make_crc_table();
	RimSetPID(&pid);
	RimSetTimer(SHOW_TIMER, SHOW_TICKS, TIMER_PERIODIC);
	show_state("Ready");
	for (;;) {
		RimGetMessage(&msg);
		if (msg.Device == DEVICE_KEYPAD && msg.Event == KEY_DOWN)
			key((char)msg.SubMsg);
		else if (msg.Device == DEVICE_COM1 && msg.Event == COMM_RX_AVAILABLE)
			receive();
		else if (msg.Device == DEVICE_TIMER && msg.Event == SHOW_TIMER)
			show_program();
		else if (msg.Device == DEVICE_SYSTEM && msg.Event == SWITCH_FOREGROUND)
			show_state(active ? "Copying" : "Ready");
	}
}
