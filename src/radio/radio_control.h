/* A station on the program's control socket (libcontrol): the components of its reception below
 * "sdr/rx/ch<n>", those of its transmission below "sdr/tx/ch<n>" */

#ifndef RADIO_CONTROL_H
#define RADIO_CONTROL_H

struct radio;
struct signal_meter;

#define RADIO_CONTROL_STATIONS	8

/* Offer station n (0 ..), after radio_init(); meter: of its reception, or NULL.
 * 0, or -EINVAL, -EEXIST, -ENOMEM */
int radio_control_add(int n, struct radio *radio, const struct signal_meter *meter, int rx, int tx);
/* Take all stations back, before radio_exit() */
void radio_control_remove(void);

#endif /* RADIO_CONTROL_H */
