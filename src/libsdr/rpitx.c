/* rpitx backend - Raspberry Pi GPIO RF transmitter via librpitx
 *
 * (C) 2026 by Vasyl Samoilov <vasyl.samoilov@gmail.com>
 * All Rights Reserved
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * rpitx is not an SDR. It moves the frequency of one square wave clock on
 * GPIO4 once per sample, and it can switch the pin off or set one of 8 drive
 * levels. It cannot make a linear IQ signal.
 *
 * So we take the phase of the IQ signal from sdr.c and send its frequency:
 *
 *     f[n] = arg(s[n] * conj(s[n-1])) * samplerate / 2pi
 *
 * The carrier is on at the maximum drive level (fixed, 16 mA) while
 * |s| is above a threshold, and off (pin switched to input) below it.
 *
 * One FM channel: the phase is the channel's phase, the conversion is exact.
 *
 * Two FM channels: s = e^(j th1) + r * e^(j (dw t + th2)), with r < 1. Its
 * phase is th1 + arg(1 + r e^(j psi)), psi = dw t + th2 - th1. Expanding
 * e^(j arg(1 + r e^(j psi))) into its Fourier series in psi gives
 *     c0 e^(j th1) + c1 e^(j (dw t + th2)) + c-1 e^(j (2 th1 - th2 - dw t)) + ...
 * the two channels are exact copies, the other terms land at -dw, +2dw, ...
 * For r = 0.6: channel 1 at -0.9 dB, channel 2 at -10 dB, the strongest
 * other term at -12 dB one spacing below channel 1. r must stay below 1,
 * at r = 1 the sum passes through zero and the phase jumps. sdr.c sets the
 * levels, see RPITX_DEFAULT_RATIO and --sdr-rpitx-ratio.
 *
 * AM channels only get the carrier keyed on and off.
 *
 * Pacing: rpitx_dma_write() blocks until the DMA ring has room, so it is the
 * sample clock (the backend is "device paced", see sdr_get_tosend()). The ring
 * is circular: if we are late, the DMA sends old samples again, without any
 * error. So we check the time between writes against the fill level we left
 * and report it.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <sys/timex.h>
#include <signal.h>
#include <unistd.h>
#include "rpitx.h"
#include "rpitx_dma.h"
#include "sdr_follow.h"
#include "sdr_crystal.h"
#include "../liblogging/logging.h"

#define RPITX_MIN_RATE		10000
#define RPITX_MAX_RATE		300000	/* 2 control blocks per sample as ngfmdmasync, pifmrds runs 228000; 270833 for GSM C0 (1 sps, always-on carrier, no keying) */
#define RPITX_MIN_FREQUENCY	5e3
#define RPITX_MAX_FREQUENCY	1500e6
#define RPITX_FIFO_TIME		0.08	/* sendiq: 16000 samples at 200 kS/s */
#define RPITX_MIN_FIFO		4000
#define RPITX_LEVEL_ON		0.10	/* |IQ| that keys the carrier on */
#define RPITX_LEVEL_OFF		0.05	/* |IQ| that keys it off (hysteresis) */
#define RPITX_REPORT_INTERVAL	10.0	/* seconds */
/*
 * The carrier comes from the Pi's crystal through the PLL. librpitx sets the
 * PLL once, at open, corrected by the kernel's NTP frequency of that moment.
 * That frequency is NTP's control loop, not a measurement: systemd-timesyncd
 * started again moved it from -10.4 to -3.8 ppm (the crystal had not moved),
 * and it takes hours to come back. So we measure the crystal ourselves:
 * CLOCK_MONOTONIC_RAW against NTP's time (sdr_crystal.c), and once that is
 * certain (RPITX_CRYSTAL_BOUND) the carrier follows it, by an offset on our
 * frequency samples, slowly (RPITX_NTP_SLEW): never a jump, phones and our RX
 * stay locked. Before that (or when it is less certain again, past
 * RPITX_CRYSTAL_RELEASE: NTP's error estimate grows with its poll), a carrier
 * outside the measurement's bound moves to the bound's edge: towards the
 * truth, and not past it as far as the bound holds (it rests on NTP's own
 * error estimate; NTP not synchronized at the start: the PLL is not
 * corrected at all; a crystal warming up). A change of more than RPITX_JUMP
 * is held until it stays for RPITX_JUMP_CONFIRM.
 */
#define RPITX_NTP_INTERVAL	10.0	/* s between looks at the measurement */
#define RPITX_NTP_SLEW		0.002	/* ppm/s the carrier follows it (~2 Hz/s at 1 GHz) */
#define RPITX_NTP_MAX		100.0	/* ppm: more is not a crystal's error, not followed */
#define RPITX_NTP_LOG		0.05	/* ppm: a change of the target that is logged */
#define RPITX_NTP_RANGE		30.0	/* ppm the carrier may follow away from the PLL's setting */
#define RPITX_CRYSTAL_BOUND	1.0	/* ppm: the measurement is followed when this certain (a worst
					 * case: NTP's time error against us at the ends; timesyncd's
					 * 1 ms: 35 min, chrony's 0.3 ms: 10 min, chrony's 8 ms (its
					 * sources disagree): 4.5 h; it narrows on over hours) */
#define RPITX_CRYSTAL_RELEASE	1.5	/* ppm: once followed, held only when less certain than this */
#define RPITX_CRYSTAL_SPAN	600.0	/* s: and over at least this long */
#define RPITX_NTP_ERROR_ADVICE	0.002	/* s: NTP's estimated error beyond which better NTP is recommended (~1.1 h) */
#define RPITX_JUMP		1.0	/* ppm: a change this large is held ... */
#define RPITX_JUMP_CONFIRM	600.0	/* s: ... until it stays this long */

static struct rpitx {
	int		open;
	int		running;
	int		samplerate;
	int		fifo;
	int		pad;

	/* conversion */
	int		carrier_on;
	int		no_keying;
	int		prev_valid;
	float		prev_i, prev_q;
	float		last_freq;
	float		*freq;
	float		*level;
	int		buffer_size;

	/* pacing */
	int		have_last;
	double		t_last_return;
	int		fill_last_return;
	double		t_report;
	long long	samples_report;
	int		min_fill;
	double		max_block;
	long		underruns;
	double		underrun_time;
	long		underruns_total;
	long		dry_reported;
	long		dry_seen;

	/* the crystal correction from NTP */
	double		tx_frequency;
	sdr_follow_t	follow;		/* start: librpitx's (in the PLL), target: NTP's estimate */
	int		ntp_synced;
	int		ntp_range_logged;
	sdr_crystal_t	crystal;	/* the Pi's crystal against NTP's time */
	sdr_crystal_fit_t cfit;		/* its last fit (cfit_ok) */
	int		cfit_ok, certain;
	unsigned long	slews_logged, restarts_logged;
	/* the crystal as far as it is known to have moved: the PLL's start
	 * correction, plus the measurement's changes between certain fits */
	double		crystal_track, cert_last;
	int		cert_have;
	double		eps_logged;	/* NTP's error last told (s) */
	int		eps_given;
	double		jump_cand, jump_since;	/* a large change held (jump_since 0: none) */
	double		logged_target;
	double		ntp_range;	/* ppm from follow.start, the PLL boundary kept clear */
	double		t_ntp;
	float		ntp_hz;		/* (follow.now - follow.start) as Hz on the carrier */
} rt;

/* the kernel's NTP frequency (the crystal's error, ppm) and whether NTP is
 * synchronized; -1 if it cannot be read */
static int ntp_read(double *ppm, int *synced)
{
	struct timex tx;
	int state;

	memset(&tx, 0, sizeof(tx));
	state = ntp_adjtime(&tx);
	if (state < 0)
		return -1;
	*ppm = (double)tx.freq / 65536.0;
	*synced = (state != TIME_ERROR) && !(tx.status & STA_UNSYNC);
	return 0;
}

/* NTP's own error estimate decides how long the crystal takes to be known
 * (the bound: its error at both ends over the span). It is the user's NTP,
 * whatever servers it has: told, with what it costs, when it changes much */
static void ntp_error_log(void)
{
	double eps = rt.crystal.eps_now, e = (eps > 0.0) ? eps : SDR_CRYSTAL_EPS_SNTP;
	double hours = 2.0 * e / (RPITX_CRYSTAL_BOUND * 1e-6) / 3600.0;

	if (!rt.crystal.synced)
		return;
	if (rt.eps_logged != 0.0 && e < 2.0 * rt.eps_logged && e > 0.5 * rt.eps_logged && (eps > 0.0) == rt.eps_given)
		return;
	rt.eps_logged = e;
	rt.eps_given = (eps > 0.0);
	if (eps <= 0.0)
		LOGP(DSDR, LOGL_NOTICE, "rpitx: NTP does not say its time error (systemd-timesyncd does not): %.1f ms assumed, the crystal is known to +-%.1f ppm after %.1f h of measurement at the least. chrony or ntpd say it\n",
		     e * 1e3, RPITX_CRYSTAL_BOUND, hours);
	else if (e > RPITX_NTP_ERROR_ADVICE)
		LOGP(DSDR, LOGL_NOTICE, "rpitx: NTP estimates its time error %.1f ms: the crystal is known to +-%.1f ppm only after %.1f h of measurement at the least; until then the carrier keeps its correction, moved only to the measurement's bound. NTP servers that agree with each other and are near (one on the LAN, a GPS reference; 'chronyc sourcestats' shows how they disagree) make that shorter\n",
		     e * 1e3, RPITX_CRYSTAL_BOUND, hours);
	else
		LOGP(DSDR, LOGL_NOTICE, "rpitx: NTP estimates its time error %.2f ms: the crystal is known to +-%.1f ppm after %.1f h of measurement at the least\n",
		     e * 1e3, RPITX_CRYSTAL_BOUND, hours);
}

/* measure the crystal now and then, move the carrier's correction towards it */
static void ntp_follow(double now)
{
	sdr_crystal_fit_t f;
	double e;
	int certain;

	sdr_crystal_poll(&rt.crystal);
	if (rt.t_ntp != 0.0 && now - rt.t_ntp < RPITX_NTP_INTERVAL)
		goto step;
	rt.t_ntp = now;
	if (rt.crystal.synced != rt.ntp_synced)
		LOGP(DSDR, rt.crystal.synced ? LOGL_NOTICE : LOGL_ERROR, "rpitx: NTP %s\n",
		     rt.crystal.synced ? "is synchronized: the Pi's crystal is measured against its time"
				       : "is not synchronized: the measurement of the crystal starts again when it is, the carrier keeps its correction");
	rt.ntp_synced = rt.crystal.synced;
	ntp_error_log();
	rt.cfit_ok = (sdr_crystal_get(&rt.crystal, &f) == 0);
	if (!rt.cfit_ok) {
		rt.cert_have = 0;
		goto step;
	}
	rt.cfit = f;
	/* certain at RPITX_CRYSTAL_BOUND; once certain, not any more beyond
	 * RPITX_CRYSTAL_RELEASE (NTP's error estimate moves with its poll) */
	certain = (f.span >= RPITX_CRYSTAL_SPAN && f.bound <= (rt.certain ? RPITX_CRYSTAL_RELEASE : RPITX_CRYSTAL_BOUND));
	if (rt.crystal.slews != rt.slews_logged) {
		LOGP(DSDR, LOGL_NOTICE, "rpitx: NTP slews the time more than %.1f ppm off the measured crystal (the kernel's frequency %+.3f ppm): left out of the measurement while it does\n",
		     SDR_CRYSTAL_SLEWING, rt.crystal.kernel_ppm);
		rt.slews_logged = rt.crystal.slews;
	}
	if (rt.crystal.restarts != rt.restarts_logged) {
		LOGP(DSDR, LOGL_NOTICE, "rpitx: the measurement of the crystal started again (NTP lost or stepped the time, or slewed for longer than %.0f s)\n",
		     SDR_CRYSTAL_SLEWING_MAX);
		rt.restarts_logged = rt.crystal.restarts;
	}
	if (certain != rt.certain)
		LOGP(DSDR, LOGL_NOTICE, "rpitx: the Pi's crystal against NTP's time: %+.3f +- %.3f ppm over %.0f s, %d segment(s) (the kernel's frequency %+.3f ppm): %s\n",
		     f.ppm, f.bound, f.span, f.segments, rt.crystal.kernel_ppm,
		     certain ? "certain, the carrier follows it" : "not certain any more, the carrier holds");
	rt.certain = certain;
	/* the crystal's moves, as told by certain fits one after the other
	 * (not across a time not certain: the measurement's own changes there
	 * are not the crystal's) */
	if (certain && rt.cert_have)
		rt.crystal_track += f.ppm - rt.cert_last;
	rt.cert_have = certain;
	rt.cert_last = f.ppm;
	e = f.ppm;
	if (!certain) {
		/* not certain: still the crystal is within the bound (as far as
		 * NTP's error estimate holds); a carrier outside it (NTP was not
		 * synchronized at the start, the crystal warmed up) moves to its
		 * edge, not past what is measured */
		double cur = rt.follow.have_target ? rt.follow.target : rt.follow.now;

		if (f.span < RPITX_CRYSTAL_SPAN || fabs(cur - e) <= f.bound)
			goto step;
		e = (cur < e) ? e - f.bound : e + f.bound;
		if (fabs(e - cur) < RPITX_NTP_LOG)
			goto step;
	}
	if (fabs(e) > rt.follow.max || fabs(e - rt.follow.start) > rt.ntp_range) {
		if (!rt.ntp_range_logged)
			LOGP(DSDR, LOGL_ERROR, "rpitx: the Pi's crystal measured %+.3f ppm, %.1f ppm from the PLL's setting, more than the carrier may follow (%.1f ppm): not followed; start again\n",
			     e, e - rt.follow.start, rt.ntp_range);
		rt.ntp_range_logged = 1;
		goto step;
	}
	/* a large change: only when it stays */
	if (rt.follow.have_target && fabs(e - rt.follow.target) > RPITX_JUMP) {
		if (rt.jump_since == 0.0 || fabs(e - rt.jump_cand) > f.bound + RPITX_CRYSTAL_BOUND) {
			LOGP(DSDR, LOGL_NOTICE, "rpitx: the Pi's crystal measured %+.3f ppm, %+.3f from the carrier's target: held until it stays %.0f s\n",
			     e, e - rt.follow.target, RPITX_JUMP_CONFIRM);
			rt.jump_cand = e;
			rt.jump_since = now;
			goto step;
		}
		if (now - rt.jump_since < RPITX_JUMP_CONFIRM)
			goto step;
		LOGP(DSDR, LOGL_NOTICE, "rpitx: the Pi's crystal stayed at %+.3f ppm for %.0f s: the carrier follows\n", e, now - rt.jump_since);
	}
	rt.jump_since = 0.0;
	sdr_follow_estimate(&rt.follow, e, 1);
	if (fabs(e - rt.logged_target) >= RPITX_NTP_LOG) {
		LOGP(DSDR, LOGL_NOTICE, "rpitx: the Pi's crystal %+.3f +- %.3f ppm (%d points over %.0f s, %d segment(s); the kernel's frequency %+.3f): the carrier follows %s%+.3f ppm at %.3f ppm/s, %+.0f Hz over %.0f s\n",
		     f.ppm, f.bound, f.n, f.span, f.segments, rt.crystal.kernel_ppm, certain ? "it, " : "to the bound's edge, ", e,
		     RPITX_NTP_SLEW, rt.tx_frequency * (e - rt.follow.now) * 1e-6, fabs(e - rt.follow.now) / RPITX_NTP_SLEW);
		rt.logged_target = e;
	}
step:
	sdr_follow_step(&rt.follow, now);
	/* the PLL has the start's correction in it: the rest, as an offset
	 * (Hz). librpitx divides by (1 - ppm): F (1 - p0) / (1 - p) ~ F (1 + p - p0) */
	rt.ntp_hz = (float)(rt.tx_frequency * (rt.follow.now - rt.follow.start) * 1e-6);
}

static double get_time(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (double)ts.tv_sec + (double)ts.tv_nsec / 1e9;
}

/*
 * The DMA does not stop with the process: it would go on reading control
 * blocks from memory we no longer own, with the carrier on. So we stop it
 * on exit() and on every signal that ends the process without the
 * application's own clean up. The applications trap SIGINT, SIGHUP, SIGTERM
 * and SIGPIPE and close the SDR. Only SIGKILL cannot be caught.
 */
static const struct {
	int	sig;
	int	always;	/* 1: crash, chain to any old handler; 0: only if untrapped */
} stop_signals[] = {
	{ SIGSEGV, 1 }, { SIGBUS, 1 }, { SIGFPE, 1 }, { SIGILL, 1 }, { SIGABRT, 1 },
	{ SIGQUIT, 0 }, { SIGUSR1, 0 }, { SIGUSR2, 0 }, { SIGALRM, 0 },
	{ SIGXCPU, 0 }, { SIGXFSZ, 0 }, { SIGVTALRM, 0 }, { SIGPROF, 0 },
};
#define NUM_STOP (int)(sizeof(stop_signals) / sizeof(stop_signals[0]))
static struct sigaction old_action[NUM_STOP];
static int installed[NUM_STOP];

static void stop_handler(int sig)
{
	int i;

	rpitx_dma_stop();
	for (i = 0; i < NUM_STOP; i++) {
		if (stop_signals[i].sig == sig)
			sigaction(sig, &old_action[i], NULL);
	}
	raise(sig);
}

static void stop_at_exit(void)
{
	rpitx_dma_stop();
}

static void install_stop_handlers(void)
{
	static int atexit_done = 0;
	struct sigaction sa, old;
	int i;

	if (!atexit_done) {
		atexit(stop_at_exit);
		atexit_done = 1;
	}
	memset(&sa, 0, sizeof(sa));
	sa.sa_handler = stop_handler;
	sigemptyset(&sa.sa_mask);
	for (i = 0; i < NUM_STOP; i++) {
		installed[i] = 0;
		sigaction(stop_signals[i].sig, NULL, &old);
		if (!stop_signals[i].always && old.sa_handler != SIG_DFL)
			continue;
		sigaction(stop_signals[i].sig, &sa, &old_action[i]);
		installed[i] = 1;
	}
}

static void remove_stop_handlers(void)
{
	int i;

	for (i = 0; i < NUM_STOP; i++) {
		if (installed[i])
			sigaction(stop_signals[i].sig, &old_action[i], NULL);
		installed[i] = 0;
	}
}

/* BCM2711 (Pi 4) or an earlier SoC? */
static int is_bcm2711(void)
{
	char buf[256];
	size_t n;
	FILE *fp;

	fp = fopen("/proc/device-tree/compatible", "r");
	if (!fp)
		return 0;
	n = fread(buf, 1, sizeof(buf) - 1, fp);
	fclose(fp);
	/* NUL separated strings */
	for (size_t i = 0; i < n; i++) {
		if (buf[i] == '\0')
			buf[i] = ' ';
	}
	buf[n] = '\0';
	return strstr(buf, "bcm2711") != NULL;
}

/*
 * The PLL setting librpitx will choose, before it programs it: the same
 * search as clkgpio::ComputeBestLO(), called by SetCenterFrequency() with
 * the carrier (twice the carrier on BCM2711) and the sample rate as band.
 * librpitx accepts PLL rates down to 200 MHz, but below 600 MHz the board
 * freezes (found by rpitx-ui). Returns the PLL rate, 0 if there is none.
 */
static double pll_rate(double carrier, int samplerate, int bcm2711)
{
	double xosc = bcm2711 ? 54e6 : 19.2e6;
	double f = carrier * (bcm2711 ? 2.0 : 1.0);
	int divider, best = 0;

	if (f * 2.0 > 4e9 || f < 200e6 / 4095.0)
		return 0.0;
	if (f * 2.0 > 1500e6)
		return f * 2.0;	/* PLL pre-divider */
	for (divider = 4095; divider > 1; divider--) {
		if (f * divider < 200e6 || f * divider > 1500e6)
			continue;
		best = divider;
		if ((long)((f + samplerate) * divider / xosc) == (long)((f - samplerate) * divider / xosc))
			break;
	}
	return f * best;
}

int rpitx_open(double tx_frequency, double rate, double tx_gain, int drive)
{
	int samplerate = (int)rate;
	double boundary;
	long pad;

	if (rt.open) {
		LOGP(DSDR, LOGL_ERROR, "rpitx is already open\n");
		return -1;
	}

	if (geteuid() != 0) {
		LOGP(DSDR, LOGL_ERROR, "rpitx needs root: it programs the DMA, the PLL and the GPIO through /dev/mem and the VideoCore mailbox.\n");
		return -1;
	}

	if (tx_frequency < RPITX_MIN_FREQUENCY || tx_frequency > RPITX_MAX_FREQUENCY) {
		LOGP(DSDR, LOGL_ERROR, "rpitx can transmit from %.0f kHz to %.0f MHz, not at %.6f MHz\n",
		     RPITX_MIN_FREQUENCY / 1e3, RPITX_MAX_FREQUENCY / 1e6, tx_frequency / 1e6);
		return -1;
	}

	if (pll_rate(tx_frequency, samplerate, is_bcm2711()) < 600e6) {
		LOGP(DSDR, LOGL_ERROR, "rpitx has no PLL setting for %.6f MHz on this board (the PLL would run below 600 MHz, which freezes the board, or above its limit; on the Pi 4 the limit is 1 GHz)\n",
		     tx_frequency / 1e6);
		return -1;
	}

	if (samplerate < RPITX_MIN_RATE || samplerate > RPITX_MAX_RATE) {
		LOGP(DSDR, LOGL_ERROR, "rpitx sample rate %d is out of range: %d .. %d S/s\n",
		     samplerate, RPITX_MIN_RATE, RPITX_MAX_RATE);
		return -1;
	}

	/* The GPIO drive level: the highest (7 = 16 mA) unless --sdr-rpitx-drive asks for less (a strong
	 * signal next to the receivers). Not --sdr-tx-gain: its default 0 would be the weakest level (two
	 * channels at level 0: 22 / 15 dB SINAD at a B210, at level 7: 24 / 21 dB). */
	if (drive < 0 || drive > 7) {
		LOGP(DSDR, LOGL_ERROR, "rpitx drive level %d is out of range: 0 .. 7\n", drive);
		return -1;
	}
	pad = drive;
	if (tx_gain != 0.0)
		LOGP(DSDR, LOGL_NOTICE, "rpitx: --sdr-tx-gain %.1f is not used, the drive level is --sdr-rpitx-drive (%ld)\n", tx_gain, pad);

	rt.samplerate = samplerate;
	rt.pad = (int)pad;
	rt.fifo = (int)(samplerate * RPITX_FIFO_TIME);
	if (rt.fifo < RPITX_MIN_FIFO)
		rt.fifo = RPITX_MIN_FIFO;

	LOGP(DSDR, LOGL_NOTICE, "rpitx: %.6f MHz on GPIO4, %d S/s, drive level %d, FIFO %d samples (%.0f ms)\n",
	     tx_frequency / 1e6, samplerate, rt.pad, rt.fifo, 1000.0 * rt.fifo / samplerate);

	install_stop_handlers();
	if (rpitx_dma_open(tx_frequency, samplerate, rt.fifo, rt.pad)) {
		remove_stop_handlers();
		LOGP(DSDR, LOGL_ERROR, "rpitx: failed to open the transmitter\n");
		return -1;
	}
	/* librpitx may round the FIFO size */
	rt.fifo = rpitx_dma_fifo_size();
	LOGP(DSDR, LOGL_NOTICE, "rpitx: the samples are paced %+.3f ppm off %d S/s (the PCM clock divider's 12 bit fraction)\n",
	     rpitx_dma_pace_error(), samplerate);

	/* the crystal correction: librpitx's from NTP, at open */
	{
		double ppm = 0.0;
		int synced = 0, rc = ntp_read(&ppm, &synced);

		rt.tx_frequency = tx_frequency;
		sdr_follow_init(&rt.follow, rpitx_dma_ppm(), RPITX_NTP_SLEW, RPITX_NTP_MAX);
		rt.ntp_synced = synced;
		rt.ntp_range_logged = 0;
		rt.t_ntp = 0.0;
		rt.ntp_hz = 0.0f;
		sdr_crystal_init(&rt.crystal);
		rt.cfit_ok = rt.certain = 0;
		rt.slews_logged = rt.restarts_logged = 0;
		rt.crystal_track = rt.follow.start;
		rt.cert_have = 0;
		rt.eps_logged = 0.0;
		rt.jump_since = 0.0;
		rt.logged_target = rt.follow.start;
		if (rc < 0)
			LOGP(DSDR, LOGL_ERROR, "rpitx: cannot read the NTP state; the carrier is corrected by %+.3f ppm\n", rt.follow.start);
		else if (!synced)
			LOGP(DSDR, LOGL_ERROR, "rpitx: NTP is NOT synchronized: the carrier is corrected by %+.3f ppm only (NTP's estimate now %+.3f ppm). The Pi's crystal is often 10-30 ppm off (%.0f-%.0f kHz here), too far for phones; wait for NTP (timedatectl) or give --sdr-tx-ppm. Once NTP synchronizes, the carrier follows it slowly.\n",
			     rt.follow.start, ppm, tx_frequency * 10e-9, tx_frequency * 30e-9);
		else
			LOGP(DSDR, LOGL_NOTICE, "rpitx: NTP synchronized, the kernel's frequency %+.3f ppm: the PLL corrected by %+.3f ppm (%+.0f Hz). The crystal is measured against NTP's time; once certain (+-%.1f ppm, %.0f s at least) the carrier follows it at %.3f ppm/s\n",
			     ppm, rt.follow.start, tx_frequency * rt.follow.start * 1e-6, RPITX_CRYSTAL_BOUND, RPITX_CRYSTAL_SPAN, RPITX_NTP_SLEW);
	}

	/* our frequency samples reach up to +-samplerate/2 */
	if (rpitx_dma_crosses_boundary(tx_frequency, samplerate / 2.0, &boundary)) {
		LOGP(DSDR, LOGL_ERROR, "rpitx cannot transmit around %.6f MHz: the PLL multiplier steps at %.6f MHz, within +-%.0f kHz of the carrier, where the carrier would jump. Use other channels or a lower sample rate.\n",
		     tx_frequency / 1e6, boundary / 1e6, samplerate / 2e3);
		rpitx_dma_close();
		remove_stop_handlers();
		return -1;
	}
	/* how far the carrier may follow NTP, the boundary kept clear */
	rt.ntp_range = RPITX_NTP_RANGE;
	if (rpitx_dma_crosses_boundary(tx_frequency, samplerate / 2.0 + tx_frequency * RPITX_NTP_RANGE * 1e-6, &boundary)) {
		rt.ntp_range = (fabs(boundary - tx_frequency) - samplerate / 2.0) / tx_frequency * 1e6 - 1.0;
		if (rt.ntp_range < 0.0)
			rt.ntp_range = 0.0;
		LOGP(DSDR, LOGL_NOTICE, "rpitx: the PLL multiplier steps at %.6f MHz: the carrier follows NTP by at most %.1f ppm\n",
		     boundary / 1e6, rt.ntp_range);
	}

	rt.open = 1;
	return 0;
}

int rpitx_start(void)
{
	if (!rt.open) {
		LOGP(DSDR, LOGL_ERROR, "rpitx is not open\n");
		return -1;
	}

	rt.carrier_on = 0;
	rt.prev_valid = 0;
	rt.last_freq = 0.0;
	rt.have_last = 0;
	rt.t_report = 0.0;
	rt.samples_report = 0;
	rt.min_fill = rt.fifo;
	rt.max_block = 0.0;
	rt.underruns = 0;
	rt.underrun_time = 0.0;
	rt.underruns_total = 0;
	rt.dry_reported = rpitx_dma_ran_dry();
	rt.dry_seen = rt.dry_reported;
	rt.running = 1;

	/* the DMA itself starts when the FIFO is filled by a quarter */
	return 0;
}

/* turn IQ into frequency and drive level */
static void convert(const float *buff, int num)
{
	const float scale = (float)rt.samplerate / (2.0f * (float)M_PI);
	const float on2 = RPITX_LEVEL_ON * RPITX_LEVEL_ON;
	const float off2 = RPITX_LEVEL_OFF * RPITX_LEVEL_OFF;
	const float on_level = 1.0f;
	float i, q, m2, re, im;
	int s;

	for (s = 0; s < num; s++) {
		i = buff[s * 2];
		q = buff[s * 2 + 1];
		m2 = i * i + q * q;
		if (rt.carrier_on && rt.no_keying) {
			/* stays on: a low level holds the frequency, the phase
			 * goes on from the last sample that had one */
			if (m2 < off2) {
				rt.level[s] = on_level;
				rt.freq[s] = rt.last_freq;
				continue;
			}
		} else if (rt.carrier_on) {
			if (m2 < off2)
				rt.carrier_on = 0;
		} else {
			if (m2 > on2) {
				rt.carrier_on = 1;
				rt.prev_valid = 0;
			}
		}
		if (rt.carrier_on) {
			if (rt.prev_valid) {
				/* s[n] * conj(s[n-1]) */
				re = i * rt.prev_i + q * rt.prev_q;
				im = q * rt.prev_i - i * rt.prev_q;
				rt.last_freq = atan2f(im, re) * scale;
			}
			rt.prev_i = i;
			rt.prev_q = q;
			rt.prev_valid = 1;
			rt.level[s] = on_level;
		} else {
			rt.prev_valid = 0;
			rt.level[s] = 0.0f;
		}
		/* while off, hold the frequency, so the next key up does not jump */
		rt.freq[s] = rt.last_freq;
	}
}

static void report(double now)
{
	double elapsed = now - rt.t_report;
	int loglevel_ = (rt.underruns) ? LOGL_NOTICE : LOGL_INFO;

	long dry = rpitx_dma_ran_dry();

	if (dry != rt.dry_reported)
		loglevel_ = LOGL_NOTICE;
	/* when we are late, the DMA stops at the end of what we wrote and
	 * switches the carrier off, it never plays old signal; then the
	 * transmission starts again */
	LOGP(DSDR, loglevel_, "rpitx: %.0f S/s (nominal %d), lowest FIFO fill %.1f ms, longest write %.1f ms, late %ld times (%.1f ms), total %ld, DMA ran dry %ld times (carrier off, started again)\n",
	     (double)rt.samples_report / elapsed, rt.samplerate,
	     1000.0 * rt.min_fill / rt.samplerate, 1000.0 * rt.max_block,
	     rt.underruns, 1000.0 * rt.underrun_time, rt.underruns_total,
	     dry - rt.dry_reported);
	if (rt.cfit_ok)
		LOGP(DSDR, LOGL_INFO, "rpitx: crystal correction %+.3f ppm (PLL %+.3f, followed since %+.3f = %+.1f Hz); the crystal against NTP's time %+.3f +- %.3f ppm over %.0f s, %d segment(s)%s, %d points left out (%s), the kernel's frequency %+.3f, NTP %s\n",
		     rt.follow.now, rt.follow.start, rt.follow.now - rt.follow.start, rt.ntp_hz,
		     rt.cfit.ppm, rt.cfit.bound, rt.cfit.span, rt.cfit.segments, rt.cfit.one_level ? " at one level (NTP slews back and forth)" : "", rt.cfit.left_out, rt.certain ? "followed" : "not certain",
		     rt.crystal.kernel_ppm, rt.ntp_synced ? "synchronized" : "NOT synchronized");
	else
		LOGP(DSDR, LOGL_INFO, "rpitx: crystal correction %+.3f ppm (PLL %+.3f, followed since %+.3f = %+.1f Hz); the crystal not measured yet, NTP %s\n",
		     rt.follow.now, rt.follow.start, rt.follow.now - rt.follow.start, rt.ntp_hz,
		     rt.ntp_synced ? "synchronized" : "NOT synchronized");
	rt.dry_reported = dry;
	rt.t_report = now;
	rt.samples_report = 0;
	rt.min_fill = rt.fifo;
	rt.max_block = 0.0;
	rt.underruns = 0;
	rt.underrun_time = 0.0;
}

static void count_underrun(double missing)
{
	rt.underruns++;
	rt.underruns_total++;
	rt.underrun_time += missing / rt.samplerate;
}

int rpitx_send(float *buff, int num)
{
	double t0, t1, drained, expected;
	int fill = -1;

	if (!rt.open || !rt.running)
		return -1;
	if (num <= 0)
		return 0;

	if (num > rt.buffer_size) {
		free(rt.freq);
		free(rt.level);
		rt.freq = malloc(num * sizeof(*rt.freq));
		rt.level = malloc(num * sizeof(*rt.level));
		if (!rt.freq || !rt.level) {
			LOGP(DSDR, LOGL_ERROR, "rpitx: no memory\n");
			rt.buffer_size = 0;
			return -1;
		}
		rt.buffer_size = num;
	}

	convert(buff, num);

	t0 = get_time();
	ntp_follow(t0);
	if (rt.ntp_hz != 0.0f) {
		for (int s = 0; s < num; s++)
			rt.freq[s] += rt.ntp_hz;
	}
	if (rpitx_dma_started()) {
		/* fill level now, the lowest point between our writes */
		fill = rt.fifo - rpitx_dma_free();
		if (fill < rt.min_fill)
			rt.min_fill = fill;
		/* if more time passed than the samples we left in the FIFO
		 * last time last, the DMA has run over and sent old samples
		 * again */
		if (rt.have_last) {
			drained = (t0 - rt.t_last_return) * rt.samplerate;
			if (drained > rt.fill_last_return)
				count_underrun(drained - rt.fill_last_return);
		}
	}

	rpitx_dma_write(rt.freq, rt.level, num);

	t1 = get_time();
	if (t1 - t0 > rt.max_block)
		rt.max_block = t1 - t0;
	/* the DMA ran dry and started again: the fill before is void */
	if (rpitx_dma_ran_dry() != rt.dry_seen) {
		rt.dry_seen = rpitx_dma_ran_dry();
		fill = -1;
		rt.have_last = 0;
	}
	/* the same inside the write: what was in the FIFO plus what we wrote
	 * must cover the time the write took (we may be stopped in between) */
	if (fill >= 0) {
		expected = fill + num - (t1 - t0) * rt.samplerate;
		if (expected < 0)
			count_underrun(-expected);
	}
	if (rpitx_dma_started()) {
		rt.fill_last_return = rt.fifo - rpitx_dma_free();
		rt.t_last_return = t1;
		rt.have_last = 1;
		if (rt.t_report == 0.0) {
			/* start counting when the DMA runs */
			rt.t_report = t1;
			rt.samples_report = 0;
		} else
			rt.samples_report += num;
	}
	if (rt.t_report != 0.0 && t1 - rt.t_report >= RPITX_REPORT_INTERVAL)
		report(t1);

	return num;
}

void rpitx_close(void)
{
	if (!rt.open)
		return;
	LOGP(DSDR, LOGL_INFO, "rpitx: stopping, %ld underruns\n", rt.underruns_total);
	rpitx_dma_close();
	remove_stop_handlers();
	free(rt.freq);
	free(rt.level);
	memset(&rt, 0, sizeof(rt));
}

/* not used: the backend is device paced, see rpitx_tx_device_paced() */
int rpitx_get_tosend(int buffer_size)
{
	return buffer_size;
}

int rpitx_tx_device_paced(void)
{
	return rt.open;
}

void rpitx_set_keying(int keying)
{
	rt.no_keying = !keying;
}

int rpitx_set_drive(int drive)
{
	if (drive < 0 || drive > 7)
		return -EINVAL;
	if (!rt.open)
		return -ENODEV;
	rpitx_dma_set_drive(drive);
	rt.pad = drive;
	return 0;
}

/* PCM_FIFO_DEPTH in rpitx_dma.cpp: the samples between the DMA and the pin */
#define RPITX_PCM_FIFO	64

/* the carrier's error as NTP estimates the crystal (ppm, + = high): the
 * correction now minus NTP's newest estimate; -1 if not open, -2 before NTP
 * gave one */
int rpitx_tx_freq_error(double *ppm)
{
	if (!rt.open)
		return -1;
	*ppm = rt.follow.now - rt.crystal_track;
	return 0;
}

int rpitx_tx_rate_error(double *ppm)
{
	if (!rt.open)
		return -1;
	*ppm = rpitx_dma_pace_error() - (rt.follow.now - rt.follow.start);
	return 0;
}

int rpitx_tx_queued(void)
{
	if (!rt.open || !rt.running || !rpitx_dma_started())
		return -1;
	return rt.fifo - 1 - rpitx_dma_free() + RPITX_PCM_FIFO;
}

double rpitx_fifo_seconds(void)
{
	if (!rt.open || rt.samplerate <= 0)
		return 0.0;
	return (double)(rt.fifo + RPITX_PCM_FIFO) / rt.samplerate;
}
