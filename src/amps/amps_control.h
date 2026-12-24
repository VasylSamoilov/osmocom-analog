/* AMPS, TACS and JTACS on the control socket (libcontrol): "<network>" with the orders to a phone,
 * "<network>/mwi" message waiting, "<network>/overhead" the parameters every phone hears on the control
 * channels, "<network>/test" what is no part of TIA/EIA-553-A */

#ifndef AMPS_CONTROL_H
#define AMPS_CONTROL_H

/* A change of the overhead parameters: a field below 0 stays as it is */
struct overhead_override {
	int olc16;	/* 16-bit overload-class mask */
	int maxbusy;	/* access-attempt max busy */
	int maxsztr;	/* access-attempt max seize-tries */
	int newacc;	/* new access channel set */
	int sdcc1;	/* supplementary digital color code 1 (0-3) */
	int sdcc2;	/* supplementary digital color code 2 (0-3) */
	int bscap;	/* base station core analog protocol version (0-7) */
	int bspc;	/* base station advanced protocol capability version (0-15) */
};
#define OVERHEAD_OVERRIDE_NONE { -1, -1, -1, -1, -1, -1, -1, -1 }

/* For all control channels, from the next overhead train on. The number of channels. */
int apply_overhead_runtime(const char *which, const struct overhead_override *ov);

/* network: "amps", "tacs" or "jtacs" */
int amps_control_add(const char *network);
void amps_control_remove(void);

/* Events: a phone has confirmed an order, or has not in time. order: the name of the action;
 * value: what came with the answer, or why it failed */
void amps_control_confirmed(uint32_t min1, uint16_t min2, const char *order, const char *format, ...) __attribute__((format(printf, 4, 5)));
void amps_control_failed(uint32_t min1, uint16_t min2, const char *order, const char *why);

#endif /* AMPS_CONTROL_H */
