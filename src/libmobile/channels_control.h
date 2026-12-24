/* The radio channels of a network or pager on the control socket: <program>/ch<n> */

/* One component for each transceiver; program: main_mobile_loop()'s name. 0 or -errno */
int channels_control_add(const char *program);
void channels_control_remove(void);
