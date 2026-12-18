/* Personal subscriptions (MIS 8:31-8:41, MASC Guide 7.1.2): a subscription linked to a person, which logs in with
 * its password at any terminal and is logged in at one terminal at a time. The network delivers an MPAK to it at
 * that terminal. */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include "psub.h"

#define PSUB_HEX_BASE		16
#define PSUB_MAN_MAX		0xFFFFFF	/* 24-bit MAN */
/* The printable characters of the MOBITEX text code a password may hold */
#define PSUB_CHAR_FIRST		0x20
#define PSUB_CHAR_LAST		0x7E

struct psub {
	uint32_t man;
	uint8_t password[PSUB_PASSWORD_BYTES];		/* as LOGINREQ carries it, leading spaces first */
	uint32_t terminal;				/* the terminal MAN it is logged in at, 0: none */
};

static struct psub psub_table[PSUB_MAX];
static int psub_n;

static struct psub *psub_find(uint32_t man)
{
	int i;

	for (i = 0; i < psub_n; i++) {
		if (psub_table[i].man == man)
			return &psub_table[i];
	}
	return NULL;
}

/* The parameter of --subscription, "<MAN in hex>:<password>": 1 when the subscription is added, -EINVAL for a bad
 * parameter. The password, 1 to 8 printable characters, is kept filled with leading spaces to 8 (MIS 8:32). */
int psub_option(const char *text)
{
	const char *colon = strchr(text, ':'), *password;
	unsigned long man;
	size_t len, i;
	char *end;

	if (psub_n >= PSUB_MAX) {
		fprintf(stderr, "At most %d --subscription.\n", PSUB_MAX);
		return -EINVAL;
	}
	man = strtoul(text, &end, PSUB_HEX_BASE);
	if (!colon || end != colon || !man || man > PSUB_MAN_MAX) {
		fprintf(stderr, "--subscription %s: give <MAN in hex>:<password>, the MAN 1 to %06X.\n", text,
			PSUB_MAN_MAX);
		return -EINVAL;
	}
	password = colon + 1;
	len = strlen(password);
	if (len < 1 || len > PSUB_PASSWORD_BYTES) {
		fprintf(stderr, "--subscription %s: the password has 1 to %d characters.\n", text, PSUB_PASSWORD_BYTES);
		return -EINVAL;
	}
	for (i = 0; i < len; i++) {
		if ((unsigned char)password[i] < PSUB_CHAR_FIRST || (unsigned char)password[i] > PSUB_CHAR_LAST) {
			fprintf(stderr, "--subscription %s: the password has printable characters only.\n", text);
			return -EINVAL;
		}
	}
	if (psub_find((uint32_t)man)) {
		fprintf(stderr, "--subscription %s: MAN %06lX is given twice.\n", text, man);
		return -EINVAL;
	}
	psub_table[psub_n].man = (uint32_t)man;
	memset(psub_table[psub_n].password, ' ', PSUB_PASSWORD_BYTES);
	memcpy(psub_table[psub_n].password + PSUB_PASSWORD_BYTES - len, password, len);
	psub_table[psub_n].terminal = 0;
	psub_n++;
	return 1;
}

/* The number of subscriptions defined; 0: none, every login is granted */
int psub_count(void)
{
	return psub_n;
}

/* The MAN of the subscription with this index, 0 to psub_count() - 1 */
uint32_t psub_man(int index)
{
	return psub_table[index].man;
}

static int psub_at_terminal(uint32_t terminal)
{
	int i, count = 0;

	for (i = 0; i < psub_n; i++) {
		if (psub_table[i].terminal == terminal)
			count++;
	}
	return count;
}

/* A login request from a terminal for subscription man with its 8 password bytes. When it is granted, the
 * subscription is logged in at the terminal and old_terminal is the terminal it was logged in at before, which
 * the network orders to log it out (MIS 8:40); 0 when there is none or it is the same terminal. A terminal holds at
 * most as many subscriptions as a FLEXLIST lists (MIS 8:61). */
enum psub_login_result psub_login(uint32_t terminal, uint32_t man, const uint8_t *password, uint32_t *old_terminal)
{
	struct psub *sub = psub_find(man);

	*old_terminal = 0;
	if (!sub)
		return PSUB_LOGIN_UNKNOWN;
	if (memcmp(sub->password, password, PSUB_PASSWORD_BYTES) != 0)
		return PSUB_LOGIN_PASSWORD;
	if (!terminal)
		return PSUB_LOGIN_NO_TERMINAL;
	if (sub->terminal == terminal)
		return PSUB_LOGIN_GRANTED;
	if (psub_at_terminal(terminal) >= PSUB_PER_TERMINAL)
		return PSUB_LOGIN_FULL;
	*old_terminal = sub->terminal;
	sub->terminal = terminal;
	return PSUB_LOGIN_GRANTED;
}

/* Subscription man logs out from the terminal: 1 when it was logged in there, otherwise 0 and nothing changes */
int psub_logout(uint32_t terminal, uint32_t man)
{
	struct psub *sub = psub_find(man);

	if (!sub || !terminal || sub->terminal != terminal)
		return 0;
	sub->terminal = 0;
	return 1;
}

/* Every subscription logged in at the terminal is logged out; returns how many were */
int psub_logout_terminal(uint32_t terminal)
{
	int i, count = 0;

	for (i = 0; terminal && i < psub_n; i++) {
		if (psub_table[i].terminal == terminal) {
			psub_table[i].terminal = 0;
			count++;
		}
	}
	return count;
}

/* The MANs of the subscriptions logged in at the terminal into mans, at most max; returns how many */
int psub_list(uint32_t terminal, uint32_t *mans, int max)
{
	int i, count = 0;

	for (i = 0; terminal && i < psub_n && count < max; i++) {
		if (psub_table[i].terminal == terminal)
			mans[count++] = psub_table[i].man;
	}
	return count;
}

/* Where an MPAK addressed to man goes; with PSUB_ROUTE_TERMINAL the terminal's MAN is in terminal */
enum psub_route psub_route(uint32_t man, uint32_t *terminal)
{
	const struct psub *sub = psub_find(man);

	if (!sub)
		return PSUB_ROUTE_OTHER;
	if (!sub->terminal)
		return PSUB_ROUTE_AT_REST;
	*terminal = sub->terminal;
	return PSUB_ROUTE_TERMINAL;
}
