/* A transmitter test signal (audio for an FM or AM transmitter): one definition for the
 * generator (osmoradio --tx-test-signal) and the analyser (recalibrate, a TX measure mode).
 *
 * A cycle of TESTSIG_CYCLE_S seconds, by time (any audio rate), amplitude 1.0 = full deviation:
 *
 *   0.0 - 5.0    silence: the carrier alone (its frequency, its stability, its FM noise)
 *   5.0 - 10.0   1 kHz at TESTSIG_LEVEL: the deviation, the audio clock (coarse)
 *   10.0 - 18.4  tones TESTSIG_TONES at TESTSIG_LEVEL, 1.2 s each: the modulation response
 *   18.4 - 29.4  a 127-chip m-sequence (x^7 + x^6 + 1), 127 chips/s (a period of exactly 1 s),
 *                +-TESTSIG_PN_LEVEL: the audio clock (precise), gaps (underruns)
 *   29.4 - 32.0  data frames at 29.5, 30.0 .. 31.5 s (TESTSIG_FRAMES), 1200 bit/s, +-
 *                TESTSIG_DATA_LEVEL: the sender's clocks when the frame's first sample was made
 *
 * Tones and frames start and end with 10 ms raised-cosine ramps; chips and bits change with a
 * raised-cosine transition over TESTSIG_EDGE of their length (the spectrum stays narrow).
 *
 * A frame: TESTSIG_PREAMBLE_BITS alternating (1010...), the sync word TESTSIG_SYNC (32 bits),
 * then the payload, MSB first:
 *   8  version (TESTSIG_VERSION)
 *   8  frame number in the cycle (0 .. TESTSIG_FRAMES - 1)
 *   32 cycle counter (from 0 at the generator's start)
 *   64 CLOCK_REALTIME (ns) when the frame's first sample was made
 *   32 NTP's frequency correction (struct timex freq: ppm x 2^16, + = the clock runs faster)
 *   16 NTP status (struct timex status; bit 6 STA_UNSYNC)
 *   32 NTP's estimated error (us; struct timex esterror)
 *   16 CRC-16-CCITT (0x1021, init 0xFFFF) over the payload before it
 */

#ifndef _TESTSIG_H
#define _TESTSIG_H

#include <stdint.h>

#define TESTSIG_CYCLE_S		32.0
#define TESTSIG_LEVEL		0.5
#define TESTSIG_PN_LEVEL	0.3
#define TESTSIG_DATA_LEVEL	0.4
#define TESTSIG_RAMP_S		0.010
#define TESTSIG_EDGE		0.2

#define TESTSIG_SILENCE_S	0.0
#define TESTSIG_1K_S		5.0
#define TESTSIG_SWEEP_S		10.0
#define TESTSIG_SWEEP_STEP_S	1.2
#define TESTSIG_PN_S		18.4
#define TESTSIG_PN_END_S	29.4
#define TESTSIG_DATA_S		29.5
#define TESTSIG_DATA_STEP_S	0.5
#define TESTSIG_FRAMES		5

#define TESTSIG_NUM_TONES	7
extern const double testsig_tones[TESTSIG_NUM_TONES];	/* 100 .. 15000 Hz */

#define TESTSIG_PN_LEN		127
#define TESTSIG_PN_RATE		127.0	/* chips/s */
int testsig_pn_chip(int i);			/* +1 / -1, i in 0 .. 126 */

#define TESTSIG_BIT_RATE	1200.0
#define TESTSIG_PREAMBLE_BITS	24
#define TESTSIG_SYNC		0x1ACFFC1Du
#define TESTSIG_VERSION		1
#define TESTSIG_PAYLOAD_BITS	208	/* with the CRC */
#define TESTSIG_FRAME_BITS	(TESTSIG_PREAMBLE_BITS + 32 + TESTSIG_PAYLOAD_BITS)

typedef struct testsig_frame {
	int		version, number;
	uint32_t	cycle;
	int64_t		realtime_ns;
	int32_t		ntp_freq;	/* ppm x 2^16 */
	int		ntp_status;
	int32_t		ntp_esterror_us;
} testsig_frame_t;

/* payload bits (TESTSIG_PAYLOAD_BITS, 0/1) of a frame, the CRC added */
void testsig_frame_bits(const testsig_frame_t *f, uint8_t *bits);
/* a frame from its payload bits: 0, or -1 (the CRC or the version wrong) */
int testsig_frame_parse(const uint8_t *bits, testsig_frame_t *f);
uint16_t testsig_crc16(const uint8_t *bits, int n);

typedef struct testsig {
	double		rate;		/* audio samples/s */
	uint64_t	n;		/* the next sample from the start */
	uint32_t	cycle;
	int		frame;		/* the frame being sent, -1 none */
	uint8_t		bits[TESTSIG_FRAME_BITS];
} testsig_t;

void testsig_init(testsig_t *t, double rate);
/* the next num samples (1.0 = full deviation) */
void testsig_render(testsig_t *t, float *out, int num);

#endif
