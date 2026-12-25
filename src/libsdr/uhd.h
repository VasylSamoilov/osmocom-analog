#ifndef UHD_H
#define UHD_H

#include "sdr_config.h"
#include "sdr_duplex.h"

int uhd_open(size_t channel, const char *_device_args, const char *_stream_args, const char *_tune_args, const char *tx_antenna, const char *rx_antenna, const char *clock_source, double tx_frequency, double rx_frequency, double lo_offset, double rate, double tx_gain, double rx_gain, double tx_bandwidth, double rx_bandwidth, int timestamps);
int uhd_start(void);
void uhd_close(void);
int uhd_send(float *buff, int num);
int uhd_receive(float *buff, int max);
int uhd_get_tosend(int buffer_size);
int uhd_get_tx_mtu(void);
int uhd_get_rx_mtu(void);
int uhd_tx_device_paced(void);
enum sdr_duplex uhd_duplex(int tx);
int uhd_time_stamps_used(void);
/* exit code of a program whose TX writes failed too long (the transport
 * is broken; a new start checks the device and resets it) */
#define UHD_EXIT_TX_DEAD	3
int uhd_tx_dead(void);
/* a copy of the device's clock status from the control thread (never blocks on the device): 0,
 * -1 none yet */
struct sdr_clock_status;
int uhd_clock_status(struct sdr_clock_status *st);
int uhd_set_ppm(int tx, double ppm);
long uhd_rx_take_gap(void);
int uhd_tx_dev_next(double *t);
int uhd_rx_dev_next(double *t);
void uhd_tx_poll_events(unsigned long *underflow, unsigned long *seq_error, unsigned long *time_error);

int uhd_set_rx_frequency(double frequency);
int uhd_set_rx_rate(double rate, double bandwidth);
int uhd_set_tx_frequency(double frequency);
struct sdr_front_end;
int uhd_get_front_end(int tx, struct sdr_front_end *f);
int uhd_set_gain(int tx, double gain);
int uhd_set_bandwidth(int tx, double bandwidth);
int uhd_set_antenna(int tx, const char *antenna);

/* Query supported sample rates from device */
int uhd_query_sample_rates(const char *device_args, int direction, size_t channel, sdr_rate_info_t *info);

/* Query frequency range from device */
int uhd_query_freq_range(const char *device_args, int direction, size_t channel,
			 double *min_freq, double *max_freq);

/* Query gain range from device */
int uhd_query_gain_info(const char *device_args, int direction, size_t channel,
			double *min_gain, double *max_gain,
			char *gain_names, int gain_names_len);

#endif /* UHD_H */
