/* The SDR on the program's control socket (libcontrol): the components below "sdr" */

#ifndef SDR_CONTROL_H
#define SDR_CONTROL_H

#include <stddef.h>

/* Offer the instance from sdr_open(), or take it back before sdr_close(). Main thread.
 * 0, or -ENODEV, -ENOMEM */
int sdr_control_add(void *inst);
void sdr_control_remove(void);
/* The SDR cannot go on (sdr_fatal()) and the program ends with this exit code: the clients of the socket are told */
void sdr_control_fatal(int code);

/* For the SDR backend, main thread: the front end of a direction (tx) as a message for its
 * programs, and a change that one asks for. 0 or -errno, the reason in why */
struct sdr_front_msg;
int sdr_control_get_front(int tx, struct sdr_front_msg *state);
int sdr_control_set_front(const struct sdr_front_msg *request, char *why, size_t len);

#endif /* SDR_CONTROL_H */
