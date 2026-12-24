/* The calls of a network on the control socket: <network>/calls and <network>/calls/<callref> */

/* network: main_mobile_loop()'s name; 0 or -errno */
int calls_control_add(const char *network);
/* Follow the calls that come and go; from the main loop */
void calls_control_poll(void);
void calls_control_remove(void);
/* The call ends now; it is still known */
void calls_control_ended(int callref, int cause);
/* The phone has sent a DTMF digit in the call */
void calls_control_digit(int callref, char digit);
