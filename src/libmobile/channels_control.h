/* The radio channels of a network or pager on the control socket: <program>/ch<n> */

/* One component for each transceiver; program: main_mobile_loop()'s name; tx, rx: the directions it
 * is used for. 0 or -errno */
int channels_control_add(const char *program, int tx, int rx);
void channels_control_remove(void);
/* From the main loop, now: control_time() */
void channels_control_poll(double now);
