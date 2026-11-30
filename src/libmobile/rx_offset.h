#ifndef RX_OFFSET_H
#define RX_OFFSET_H

/* The received carriers' offset, from the data bursts the decoders receive
 * (an NMT frame, an AMPS RECC message): adapt the RX side, report, advise.
 * See rx_offset.c. */

#define RX_OFFSET_WINDOW	25	/* the bursts the median is of */
#define RX_OFFSET_MIN		5	/* bursts before an estimate */

/* the estimate (pure: test_rx_offset) */
typedef struct rx_offset_est {
	double		ppm[RX_OFFSET_WINDOW];	/* the last bursts' offsets */
	int		n, pos;
	int		valid;		/* an estimate (n >= RX_OFFSET_MIN) */
	double		est_ppm;	/* the median */
	double		unc_ppm;	/* its uncertainty: 1.86 MAD / sqrt(n), floored */
	int		gated;		/* bursts refused (too far off) */
} rx_offset_est_t;

void rx_offset_est_init(rx_offset_est_t *e);
/* a burst's offset (ppm): refused (-1) if further than gate_ppm from the
 * estimate (from 0 before there is one), else 0; the estimate is updated,
 * its uncertainty at least floor_ppm */
int rx_offset_est_add(rx_offset_est_t *e, double ppm, double gate_ppm, double floor_ppm);

struct sender;
/* a decoder received a data burst on this sender's channel that ended now,
 * duration_s long: its carrier offset joins the estimate of the sender's SDR;
 * the RX channels that follow it (rx_offset_follow) are centred on it and
 * the data filters narrowed. tol_ppm: the phone's tolerance (the gate). */
void rx_offset_burst(struct sender *sender, double duration_s, double tol_ppm);
/* the same for a modulation whose mean frequency over the burst is not 0 (NRZ FSK: C-Netz):
 * mod_mean_hz, the decoded symbols' mean times their deviation over the window's middle 80 %
 * (sdr_rx_burst_offset()), is taken off the reading; lag_s: the burst ended that long before the
 * newest sample the SDR gave (the decoder found its end inside the block), so the window sits on it */
void rx_offset_burst_mod(struct sender *sender, double duration_s, double tol_ppm, double mod_mean_hz, double lag_s);

#endif
