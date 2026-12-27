/* A station on the program's control socket (libcontrol): the components of its reception below
 * "sdr/rx/ch<n>", those of its transmission below "sdr/tx/ch<n>" */

#ifndef RADIO_CONTROL_H
#define RADIO_CONTROL_H

#include <stddef.h>

struct radio;
struct signal_meter;

#define RADIO_CONTROL_STATIONS	8

/* Offer station n (0 ..), after radio_init(); meter: of its reception, or NULL.
 * 0, or -EINVAL, -EEXIST, -ENOMEM */
int radio_control_add(int n, struct radio *radio, const struct signal_meter *meter, int rx, int tx);
/* What tunes the station of a radio to a frequency on the air, before the stations are offered; without
 * it the frequency can only be given at the start. 0 or -errno, the reason in why */
void radio_control_set_tune(int (*tune)(struct radio *radio, double freq, char *why, size_t len));
/* What searches the next station (radio may be tuned to other ones until radio_control_search_done()) and what ends a
 * search, before the stations are offered; without them there is no search. 0 or -errno, the reason in why */
struct station_search;
void radio_control_set_search(int (*start)(struct radio *radio, const struct station_search *search, char *why, size_t len), int (*stop)(struct radio *radio));
/* The search of the radio has ended: with a station at freq (Hz) that has this carrier to noise (dB), or without one */
void radio_control_search_done(const struct radio *radio, int found, double freq, double cnr);
/* Settings of the component rds of a transmitting station, each as <name>=<value>, all at once or none.
 * 0 or -EINVAL, the reason in why */
int radio_control_set_rds(struct radio *radio, char *const *settings, int count, char *why, size_t len);
/* Print a line of help for each of them */
void radio_control_help_rds(void);
/* Take all stations back, before radio_exit() */
void radio_control_remove(void);

#endif /* RADIO_CONTROL_H */
