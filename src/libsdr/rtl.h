#ifndef RTL_H
#define RTL_H

#include "sdr_config.h"

/* RTL-SDR RX straight on librtlsdr (--sdr-rx-rtl), see rtl.c */
int rtl_query_rates(sdr_rate_info_t *rates);
int rtl_query_info(const char *device_args, double *freq_min, double *freq_max, double *gain_min, double *gain_max);
int rtl_open(const char *device_args, double frequency, double rate, double gain, double bandwidth, double lo_offset);
int rtl_start(void);
void rtl_close(void);
int rtl_receive(float *buff, int max);
long rtl_rx_take_gap(void);
double rtl_transfer_seconds(void);
int rtl_set_rx_frequency(double frequency);
int rtl_set_rx_rate(double rate, double bandwidth);
int rtl_get_gain(double *gain, double *min, double *max);
int rtl_set_gain(double gain);

#endif
