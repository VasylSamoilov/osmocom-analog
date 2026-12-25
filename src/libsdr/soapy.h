#ifndef SOAPY_H
#define SOAPY_H

#include "sdr_config.h"
#include "sdr_duplex.h"

int soapy_open(size_t channel, const char *_device_args, const char *_stream_args, const char *_tune_args, const char *tx_antenna, const char *rx_antenna, const char *clock_source, double tx_frequency, double rx_frequency, double lo_offset, double rate, double tx_gain, double rx_gain, double tx_bandwidth, double rx_bandwidth, int timestamps);
int soapy_start(void);
void soapy_close(void);
int soapy_send(float *buff, int num);
int soapy_get_tx_mtu(void);
int soapy_get_rx_mtu(void);
int soapy_networked(int tx);
enum sdr_duplex soapy_duplex(int tx);
int soapy_time_stamps_used(void);
int soapy_receive(float *buff, int max);
int soapy_get_tosend(int buffer_size);
int soapy_tx_device_paced(void);
long soapy_rx_take_gap(void);
int soapy_tx_dev_next(double *t);
int soapy_lo_dropped(void);
void soapy_lo_dropped_clear(void);
int soapy_rx_dev_next(double *t);
void soapy_tx_poll_events(unsigned long *underflow, unsigned long *seq_error, unsigned long *time_error);

int soapy_set_rx_frequency(double frequency);
int soapy_set_rx_rate(double rate, double bandwidth);
int soapy_set_tx_frequency(double frequency);
struct sdr_front_end;
int soapy_get_front_end(int tx, struct sdr_front_end *f);
int soapy_set_gain(int tx, double gain);
int soapy_set_bandwidth(int tx, double bandwidth);
int soapy_set_antenna(int tx, const char *antenna);
int soapy_set_ppm(int tx, double ppm);

/* Query supported sample rates and IF bandwidths from device (single open) */
int soapy_query_device_info(const char *device_args, int direction, size_t channel, sdr_rate_info_t *rates, sdr_rate_info_t *bandwidths);

/* Select optimal IF bandwidth from supported values */
int soapy_select_bandwidth(double min_required, const sdr_rate_info_t *info, double *out_bw);

/* Query frequency range from device */
int soapy_query_freq_range(const char *device_args, int direction, size_t channel,
			   double *min_freq, double *max_freq);

/* Query gain range and available gain elements from device */
int soapy_query_gain_info(const char *device_args, int direction, size_t channel,
			  double *min_gain, double *max_gain,
			  char *gain_names, int gain_names_len);

#endif /* SOAPY_H */
