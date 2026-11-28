#ifndef SDR_PRIORITY_H
#define SDR_PRIORITY_H

#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#include <sys/resource.h>
#include <sys/syscall.h>

/* --sdr-realtime: what the threads on the live radio path ask for (best effort, never fatal) */
enum sdr_priority_mode {
	SDR_PRIORITY_RT = 0,	/* SCHED_FIFO, else nice, else normal (the default) */
	SDR_PRIORITY_NICE,	/* nice only */
	SDR_PRIORITY_OFF,	/* normal priority */
};

/* the calling thread on the radio path: as high as the mode and the process's rights allow.
 * Threads it creates afterwards (the device driver's, libsdr's TX and RX) inherit it. The first
 * call logs once what was got and how to grant more. */
void sdr_priority_radio(void);

/* the calling thread is auxiliary (control, clock, saving files): back to normal priority
 * (inline: no logging or config needed where it is used) */
static inline void sdr_priority_normal(void)
{
	struct sched_param sp = { .sched_priority = 0 };
	pid_t tid = (pid_t)syscall(SYS_gettid);
	int policy;

	if (!pthread_getschedparam(pthread_self(), &policy, &sp) && (policy == SCHED_FIFO || policy == SCHED_RR)) {
		sp.sched_priority = 0;
		pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
	}
	if (getpriority(PRIO_PROCESS, (id_t)tid) < 0)
		setpriority(PRIO_PROCESS, (id_t)tid, 0);
}

#endif
