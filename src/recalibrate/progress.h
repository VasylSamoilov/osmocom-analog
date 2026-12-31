/* The run on the control socket: the component "calibration" (progress.c) */

#ifndef _RECALIBRATE_PROGRESS_H
#define _RECALIBRATE_PROGRESS_H

#include <stddef.h>
#include "../libcalibrate/calibrate.h"

/* Open the socket (control_start()); label gives the name of a band of the run */
void progress_start(const char *where, const calibrate_config_t *config, double applied_ppm, const char *(*label)(int system, int id));
/* calibrate_config_t.poll: serve the socket and tell new carriers; 1 when a client has asked to stop */
int progress_poll(const calibrate_result_t *result, int band);
/* Write the text to buf as a JSON string with its quotes; bytes that are not UTF-8 become U+FFFD. 0, or -ENOSPC when it does not fit */
int progress_quote(char *buf, size_t size, const char *text);
/* Tell the result and close the socket. error: why there is none, NULL: there is one; stored: the file it is
 * stored in, empty: it is not; not_stored: why a valid result is not stored, NULL or empty: not told */
void progress_end(const calibrate_result_t *result, const char *error, const char *stored, const char *not_stored);

#endif /* _RECALIBRATE_PROGRESS_H */
