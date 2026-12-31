/* The run on the control socket: the component "calibration" (progress.c) */

#ifndef _RECALIBRATE_PROGRESS_H
#define _RECALIBRATE_PROGRESS_H

#include "../libcalibrate/calibrate.h"

/* Open the socket (control_start()); label gives the name of a band of the run */
void progress_start(const char *where, const calibrate_config_t *config, double applied_ppm, const char *(*label)(int system, int id));
/* calibrate_config_t.poll: serve the socket and tell new carriers; 1 when a client has asked to stop */
int progress_poll(const calibrate_result_t *result, int band);
/* Tell the result and close the socket. error: why there is none, NULL: there is one; stored: the file it is
 * stored in, empty: it is not */
void progress_end(const calibrate_result_t *result, const char *error, const char *stored);

#endif /* _RECALIBRATE_PROGRESS_H */
