/* The SDR on the program's control socket (libcontrol): the components below "sdr" */

#ifndef SDR_CONTROL_H
#define SDR_CONTROL_H

/* Offer the instance from sdr_open(), or take it back before sdr_close(). Main thread.
 * 0, or -ENODEV, -ENOMEM */
int sdr_control_add(void *inst);
void sdr_control_remove(void);

#endif /* SDR_CONTROL_H */
