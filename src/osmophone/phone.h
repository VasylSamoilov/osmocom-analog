/* The operator's telephone: its calls on Osmo-CC and on the control socket
 *
 * The components "phone" (dial), "phone/calls" (all calls) and "phone/calls/<n>" (a call). All
 * functions run in the main loop.
 */

#ifndef _PHONE_H
#define _PHONE_H

#include <osmocom/cc/endpoint.h>

/* Calls at the same time: a client of the control socket can hold as many streams, the received sound of each */
#define PHONE_CALLS_MAX	8

/* Offer the components, the calls are made on this endpoint */
void phone_start(osmo_cc_endpoint_t *ep);
/* The messages from the other side, for osmo_cc_new() */
void phone_cc_msg(osmo_cc_endpoint_t *ep, uint32_t callref, osmo_cc_msg_t *msg);
/* Send the sound that is due, end the calls whose tone is over; now in seconds, a clock that only runs forward.
 * Returns the number of calls */
int phone_poll(double now);
/* End all calls, the other side is told */
void phone_release_all(void);
/* Withdraw the components */
void phone_stop(void);

#endif /* _PHONE_H */
