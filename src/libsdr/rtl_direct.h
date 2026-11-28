#ifndef RTL_DIRECT_H
#define RTL_DIRECT_H

/* PROTOTYPE (OSMO_RTL=direct): an RTL2832 RX straight on librtlsdr, see rtl_direct.c */
int rtl_direct_open(double frequency, double rate, double gain, double bandwidth);
int rtl_direct_start(void);
void rtl_direct_close(void);
int rtl_direct_receive(float *buff, int max);
long rtl_direct_take_gap(void);
int rtl_direct_set_frequency(double frequency);
int rtl_direct_set_rate(double rate, double bandwidth);

#endif
