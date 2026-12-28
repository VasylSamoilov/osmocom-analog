/* The last events of the program, for clients that come later (control.c) */

#ifndef _CONTROL_HISTORY_H
#define _CONTROL_HISTORY_H

#include "json.h"

/* Keep an event: its address, its time (seconds since 1970) and its values as a JSON object.
 * The number of the event, which counts up from 1 for the program */
unsigned long history_add(const char *addr, double t, const char *values);
/* Write a list "events" of the events kept, the oldest first, with numbers above after. covered() tells
 * which addresses are wanted by addr */
void history_write(json_out_t *out, const char *addr, unsigned long after, int (*covered)(const char *event, const char *addr));
void history_clear(void);

#endif /* _CONTROL_HISTORY_H */
