/* Personal subscriptions (MIS 8:31-8:41): the subscriptions --subscription defines, and the terminal each one is
 * logged in at. */

#ifndef MOBITEX_PSUB_H
#define MOBITEX_PSUB_H

#include <stdint.h>

/* Subscriptions --subscription can define */
#define PSUB_MAX		64
/* Subscriptions logged in at one terminal at most (MIS 8:61, MASC Guide 7.1.2) */
#define PSUB_PER_TERMINAL	7
/* A password as LOGINREQ carries it; a shorter one is filled with leading spaces (MIS 8:32) */
#define PSUB_PASSWORD_BYTES	8

/* The answer to a login request */
enum psub_login_result {
	PSUB_LOGIN_GRANTED,
	PSUB_LOGIN_UNKNOWN,	/* no subscription has this MAN */
	PSUB_LOGIN_PASSWORD,	/* the password is wrong */
	PSUB_LOGIN_FULL,	/* the terminal has as many subscriptions logged in as a FLEXLIST holds */
	PSUB_LOGIN_NO_TERMINAL,	/* the terminal MAN is 0 */
};

/* Where an MPAK to a MAN goes */
enum psub_route {
	PSUB_ROUTE_OTHER,	/* the MAN is no personal subscription */
	PSUB_ROUTE_TERMINAL,	/* to the terminal the subscription is logged in at */
	PSUB_ROUTE_AT_REST,	/* the subscription is logged in nowhere */
};

int psub_option(const char *text);
int psub_count(void);
uint32_t psub_man(int index);
enum psub_login_result psub_login(uint32_t terminal, uint32_t man, const uint8_t *password,
				  uint32_t *old_terminal);
int psub_logout(uint32_t terminal, uint32_t man);
int psub_logout_terminal(uint32_t terminal);
int psub_list(uint32_t terminal, uint32_t *mans, int max);
enum psub_route psub_route(uint32_t man, uint32_t *terminal);

#endif
