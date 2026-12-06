
int dsp_init_sender(pocsag_t *pocsag, int samplerate, int baudrate, double deviation, double polarity, int auto_baud, int auto_polarity);
void dsp_cleanup_sender(pocsag_t *pocsag);
void dsp_rx_end(pocsag_t *pocsag);
void dsp_set_tx_group(pocsag_t *pocsag, int speed, double polarity);

