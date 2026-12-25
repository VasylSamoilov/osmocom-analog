/* The calls of a network on the control socket: <network>/calls and <network>/calls/<callref> */

/* network: main_mobile_loop()'s name; 0 or -errno */
int calls_control_add(const char *network);
/* A call is set up; it is told when its state is set first, or a moment later */
void calls_control_new(int callref);
/* The state of the call has changed: it is told now */
void calls_control_changed(int callref);
/* Show the calls that had no place when they were set up; from the main loop */
void calls_control_poll(void);
void calls_control_remove(void);
/* The call ends now; it is still known. Its end is told, then it is no longer shown. */
void calls_control_ended(int callref, int cause);
/* The phone has sent a DTMF digit in the call */
void calls_control_digit(int callref, char digit);
