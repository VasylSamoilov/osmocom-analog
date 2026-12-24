/* NMT on the control socket (libcontrol): "nmt" with the orders to a phone in a call, "nmt/mwi" the
 * message waiting indicators */

#ifndef NMT_CONTROL_H
#define NMT_CONTROL_H

int nmt_control_add(void);
void nmt_control_remove(void);

#endif /* NMT_CONTROL_H */
