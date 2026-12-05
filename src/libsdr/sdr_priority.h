#ifndef SDR_PRIORITY_H
#define SDR_PRIORITY_H

/* the radio path's priority for libsdr: ../libmobile/radio_priority.h does the work */
#include "../libmobile/radio_priority.h"

/* --sdr-realtime: what the threads on the live radio path ask for (best effort, never fatal) */
enum sdr_priority_mode {
	SDR_PRIORITY_RT = RADIO_PRIORITY_RT,	/* SCHED_FIFO, else nice, else normal (the default) */
	SDR_PRIORITY_NICE = RADIO_PRIORITY_NICE,	/* nice only */
	SDR_PRIORITY_OFF = RADIO_PRIORITY_OFF,	/* normal priority */
};

/* the start's check, in the main thread before the device is opened (sdr_open()): a run that
 * transmits is raised as --sdr-realtime asks and the process may; the threads created
 * afterwards (the device driver's, libsdr's TX and RX) inherit it. One log line; once more if a
 * TX open follows RX-only ones (raised then, for the threads created after it). */
void sdr_priority_radio(int tx);

/* the calling thread is auxiliary (control, clock, saving files): back to normal priority */
#define sdr_priority_normal()	radio_priority_normal()
#define sdr_priority_streaming()	radio_priority_streaming()

#endif
