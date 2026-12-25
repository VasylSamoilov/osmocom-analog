/* The directions of a radio, and whether it has both at the same time */

#ifndef SDR_DUPLEX_H
#define SDR_DUPLEX_H

enum sdr_duplex {
	SDR_DUPLEX_NONE,
	SDR_DUPLEX_RX,		/* it only receives */
	SDR_DUPLEX_TX,		/* it only sends */
	SDR_DUPLEX_HALF,	/* one direction at a time */
	SDR_DUPLEX_FULL,
};

/* From the number of channels in each direction; full: it does both at the same time */
static inline enum sdr_duplex sdr_duplex(int rx_channels, int tx_channels, int full)
{
	if (rx_channels > 0 && tx_channels > 0)
		return full ? SDR_DUPLEX_FULL : SDR_DUPLEX_HALF;
	if (rx_channels > 0)
		return SDR_DUPLEX_RX;
	return (tx_channels > 0) ? SDR_DUPLEX_TX : SDR_DUPLEX_NONE;
}

static inline const char *sdr_duplex_name(enum sdr_duplex duplex)
{
	static const char *const names[] = { "none", "rx", "tx", "half", "full" };

	return names[duplex];
}

#endif /* SDR_DUPLEX_H */
