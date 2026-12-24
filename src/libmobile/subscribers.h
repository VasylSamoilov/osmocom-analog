/* The phones a network has heard: who registered, who only called, when and where. Status only, a call to
 * a phone does not depend on it. On the control socket: <network>/subscribers and
 * <network>/subscribers/<number>. */

#ifndef _LIBMOBILE_SUBSCRIBERS_H
#define _LIBMOBILE_SUBSCRIBERS_H

enum subscriber_state {
	SUBSCRIBER_REGISTERED,
	SUBSCRIBER_DEREGISTERED,	/* it said that it is switched off, or left */
	SUBSCRIBER_SEEN,		/* it called or answered, but did not register */
	SUBSCRIBER_GONE,		/* it registered, and no longer answers when it is checked, or the base station has lost it */
};

/* network: main_mobile_loop()'s name.
 * file: kept there over a restart; NULL: ~/.osmocom/analog/<network>.subscribers, "none": not kept.
 * If the file is in use or cannot be read, the reason is logged and it is left as it is.
 * 0 or -errno */
int subscribers_open(const char *network, const char *file);
/* A phone was heard; nothing happens before subscribers_open().
 * how: what the phone sent, a word or two; ids: identities other than the number, channel: each NULL if not
 * known, then the last one is kept. SUBSCRIBER_SEEN does not change the state of a registered phone. */
void subscriber_heard(const char *number, enum subscriber_state state, const char *how, const char *ids, const char *channel);
/* A phone that does not answer: only a known one changes */
void subscriber_gone(const char *number);
/* All that are registered: before a full list of them is taken over from a base station */
void subscribers_all_gone(void);
/* The registered ones to the log; how many they are */
int subscribers_print(void);
/* Write changes to the file; from the main loop */
void subscribers_poll(void);
/* Write and forget everything in memory */
void subscribers_close(void);
/* Command line help of --subscribers */
void subscribers_print_help(void);

#endif /* _LIBMOBILE_SUBSCRIBERS_H */
