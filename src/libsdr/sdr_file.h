#ifndef SDR_FILE_H
#define SDR_FILE_H

#include <stdint.h>

/* An IQ file (or list) as the RX device: its centre frequency and rate are the device's,
 * the channels are offsets from that centre (docs/SDR-BACKEND.md, IQ file device). */

/* open it (sdr_configure(): the rate is needed before the channels are made); 0 or -errno, logged */
int sdr_file_rx_open(void);
/* opened */
int sdr_file_rx_active(void);
/* the file's centre frequency (Hz) and rate (S/s) */
double sdr_file_rx_centre(void);
int sdr_file_rx_rate(void);
/* the time of its first sample (s since 1970 UTC), 0 if not known */
double sdr_file_rx_start_time(void);
/* --sdr-file-pace fast */
int sdr_file_fast(void);
/* the first sample now (real time pacing starts here) */
void sdr_file_rx_start(void);
/* up to max samples (interleaved float): what is due (real time) or max (fast);
 * 0: none now (or the end has passed) */
int sdr_file_rx_receive(float *buff, int max);
/* the stream and its drain are out (exit 0); a failure (exit 1) */
int sdr_file_rx_ended(void);
int sdr_file_rx_failed(void);
/* the samples of the file (or list) without the drain: known once its end is
 * reached (before the drain's first zero is given), -1 until then (or no
 * file device). A converter cuts its input there (the drain is for decoders). */
int64_t sdr_file_rx_length(void);
void sdr_file_rx_close(void);
/* TX: the summed band into a file (--sdr-tx-file) with its centre; 0 or -errno */
int sdr_file_tx_open(int rate, double centre);
void sdr_file_tx_start(void);
/* num SDR rate samples (interleaved float): at their time (real time) or at once (fast) */
void sdr_file_tx_send(const float *buff, int num);
/* --sdr-file-seconds written (a TX file without an RX file) */
int sdr_file_tx_ended(void);
void sdr_file_tx_close(void);
enum sdr_file_state { SDR_FILE_RUNNING, SDR_FILE_DRAIN, SDR_FILE_ENDED, SDR_FILE_FAILED };

typedef struct sdr_file_status {
	const char	*name;
	int		state;		/* enum sdr_file_state */
	double		position;	/* s read or written; a file that plays again counts on */
	double		time;		/* of this position, s since 1970 UTC; 0: not known */
} sdr_file_status_t;

/* main thread; 0, or -ENODEV: no file in this direction */
int sdr_file_get_status(int is_tx, sdr_file_status_t *s);

/* fast: the samples read advance the program's clock (libmobile's sample clock, ...) */
void sdr_file_set_clock(void (*advance)(int samples, int samplerate));
/* fast: the program took samples at its DSP rate (its thread): the clock advanced by them */
void sdr_file_clock_advance(int samples, int samplerate);

#endif
