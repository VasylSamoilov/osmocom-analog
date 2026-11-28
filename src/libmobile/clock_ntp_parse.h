#ifndef CLOCK_NTP_PARSE_H
#define CLOCK_NTP_PARSE_H

/* What systemd-timesyncd tells of its last NTP exchange, parsed from timedatectl's output (run
 * with LC_ALL=C TZ=UTC). No I/O (the NTP helper feeds it; a test can too).
 *
 * `timedatectl show-timesync` gives the properties: ServerName, ServerAddress, PollIntervalUSec
 * and NTPMessage={ Leap, Stratum, Precision, RootDelay, RootDispersion, the four timestamps,
 * Ignored, PacketCount, Jitter }, Frequency (the kernel's, 2^-16 ppm). The timestamps print as
 * dates to the second only, so the offset and the delay ((T2-T1)+(T3-T4))/2 and
 * (T4-T1)-(T3-T2) can't come from them: `timedatectl timesync-status` prints both, computed
 * from the same timestamps in µs, as "Offset: +3.196ms" and "Delay: 19.322ms" (to the µs). The
 * destination timestamp (to the second) says when the exchange was. */

#define NTP_HAVE_LEAP		(1u << 0)
#define NTP_HAVE_STRATUM	(1u << 1)
#define NTP_HAVE_PRECISION	(1u << 2)
#define NTP_HAVE_ROOT_DELAY	(1u << 3)
#define NTP_HAVE_ROOT_DISP	(1u << 4)
#define NTP_HAVE_ROOT_DIST	(1u << 5)	/* timesync-status' "Root distance" */
#define NTP_HAVE_OFFSET		(1u << 6)
#define NTP_HAVE_DELAY		(1u << 7)
#define NTP_HAVE_JITTER		(1u << 8)
#define NTP_HAVE_POLL		(1u << 9)
#define NTP_HAVE_PACKETS	(1u << 10)	/* show-timesync's PacketCount */
#define NTP_HAVE_PACKETS_ST	(1u << 11)	/* timesync-status' "Packet count" */
#define NTP_HAVE_FREQ		(1u << 12)
#define NTP_HAVE_DEST		(1u << 13)
#define NTP_HAVE_IGNORED	(1u << 14)
#define NTP_HAVE_SERVER_NAME	(1u << 15)
#define NTP_HAVE_SERVER_ADDR	(1u << 16)

typedef struct ntp_timesync {
	unsigned	have;			/* NTP_HAVE_* */
	int		leap, stratum, precision, ignored;
	double		root_delay, root_dispersion, root_distance;	/* s */
	double		offset, delay, jitter;	/* s */
	double		poll_interval;		/* s */
	long		packets, packets_status;
	double		frequency_ppm;
	long long	dest_utc;		/* the destination timestamp, UTC s (to the second) */
	char		server_name[64], server_address[64];
} ntp_timesync_t;

/* a systemd time span ("34min 8s", "1.037ms", "+3.196ms", "-250us", "0"); *end after it.
 * 0, or -1 (no number, an unknown unit, "n/a") */
int ntp_parse_timespan(const char *s, const char **end, double *out);

/* the outputs of `timedatectl show-timesync` and `timedatectl timesync-status` into *t (fields
 * found are added to t->have; anything else, garbage included, is skipped). The number of
 * fields taken. */
int ntp_parse_show(const char *text, ntp_timesync_t *t);
int ntp_parse_status(const char *text, ntp_timesync_t *t);

/* timesyncd's error bound now (s): |offset| + delay/2 + the root distance (root delay/2 + root
 * dispersion), the error of the clock at the last exchange as NTP defines it. now_utc: the
 * system clock (s), for the exchange's age. 0, or -1 with *why (a field missing, the two outputs
 * of different exchanges, the server unsynchronised, the exchange too old). */
int ntp_timesync_eps(const ntp_timesync_t *t, double now_utc, double *eps, const char **why);

#endif
