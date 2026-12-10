#include <stdint.h>
#include "../libmobile/sender.h"
#include "../libfmsql/fmsql.h"
#include "tone.h"
#include "twotone.h"
#include "m257.h"
#include "bos.h"
#include "dtmfrx.h"

/* calls decoded by the tone sets, held until all sets have spoken (a call
 * read by several sets is reported once, with each reading) */
#define SELCALL_RX_HOLD		0.25	/* seconds */
#define SELCALL_RX_MAX		32
/* the called radio: the audio toward the listener is held back this long
 * (8 kHz samples, 80 ms): the noise squelch closes about 80 ms after the
 * carrier ends (libfmsql: 60 ms under its close SINAD over a 20 ms window),
 * the noise of that time is dropped with it (measured: 100 ms cut 20..30 ms
 * of the carrier's last audio, 80 ms under 10 ms) */
#define SELCALL_RX_HOLDBACK	640
struct selcall_rx_reading {
	const struct tone_system *sys;
	char		code[TONE_MAX_DIGITS + 1];
	double		freq_err;
	long		time;		/* RX samples (8 kHz) when it was read */
};

enum selcall_state {
	SELCALL_STATE_IDLE = 0,
	SELCALL_STATE_RUF,
	SELCALL_STATE_DURCHSAGE,
};

/* what follows a BOS call */
enum selcall_funktion {
	SELCALL_FUNKTION_RUF = 0,	/* channel-busy tone, then speech */
	SELCALL_FUNKTION_SIRENE,	/* a siren tone (two tones at once) */
	SELCALL_FUNKTION_NONE,		/* the call once, nothing after it (a scan's test tool) */
};

/* the receiver as a called radio: its squelch opens on its own call
 * (Motorola GM300 Selling Guide sec. 13.1 'Start Auto-Reset': the decode of
 * a 5-tone sequence starts the auto reset timer and opens the squelch) and
 * closes on a close sequence ('Stop Auto-Reset', 'Cleardown'; Tait T2000
 * 'Radio Monitor Reset sequence'), when the timer runs out, or when the
 * listener hangs up. Listen only. */
#define SELCALL_MAX_ADDRESS	16
struct selcall_squelch {
	int		num_address;
	const char	*address[SELCALL_MAX_ADDRESS];	/* calls that open */
	int		num_close;
	const char	*close[SELCALL_MAX_ADDRESS];	/* calls that close */
	double		open_time;			/* the auto reset timer (s) */
};

/* DTMF RX: a call and the caller's trailing ID read as one (within the
 * 2.5 s reset): 16 digits each */
#define SELCALL_DTMF_RX_MAX	(2 * TONE_MAX_DIGITS)

/* definition for tone sequence */
typedef struct tone_seq {
	double	phasestep1, phasestep2;
	double	duration;
	double	amp;		/* level of each tone (1.0 = the signal deviation) */
	double	ramp;		/* rise and decay (raised cosine, seconds; 0 = none) */
} tone_seq_t;

/* instance of selcall transmitter/receiver */
typedef struct selcall {
	sender_t		sender;

	/* system info */
	int			tx; 			/* can transmit */
	int			rx;			/* can receive */
	enum bos_plan		plan;			/* BOS siren tones: German or Austrian plan */
	enum selcall_funktion	default_funktion;	/* default function, if not given by caller */
	double			default_f1, default_f2;	/* its siren tone */
	int			scan_single;		/* scan: each call once, nothing after it */

	/* tx states */
	enum selcall_state	state;			/* state (idle, preamble, message) */
	uint32_t		scan_from, scan_to;	/* if not equal: scnning mode */

	/* calls */
	int			callref;

	/* TX dsp states */
	double			sample_duration;	/* length between samples in seconds */
	double			tx_sub_amp;		/* level of a subaudible tone (its deviation) */
	enum selcall_funktion	tx_funktion;
	tone_seq_t		tx_seq[400];		/* transmit tone sequence (the all ships call: ~310 pulses) */
	int			tx_seq_length;		/* size of current tone sequence */
	int			tx_seq_index;		/* current tone that is played */
	double			tx_count;		/* counts duration of current tone */
	double			tx_phase1, tx_phase2;	/* current phase of tone */

	/* the sequential tone sets (tone.c) */
	const struct tone_system *tx_sys;		/* TX: this set; NULL = BOS (5-Ton-Folge with its functions) */
	const struct tone_system *rx_sys;		/* RX: this set only; NULL = every set */
	const struct tone_paging *paging;		/* 5/6-tone paging framing of tx_sys (NULL = none) */
	int			paging_preamble;	/* a call begins with the preamble digit */
	int			paging_dual;		/* Zetron's dual addressing: odd numbers = even + X */
	tone_detector_t		*rx_det;		/* RX: the sets' detectors */
	int			rx_num_det;
	long			rx_time;		/* RX samples (8 kHz) */
	struct selcall_rx_reading rx_reading[SELCALL_RX_MAX];
	int			rx_num_reading;
	bos_rx_t		rx_bos;			/* RX: what follows a ZVEI-1 call (BOS) */

	/* two-tone paging (twotone.c): a format and its code plan (or Quick
	 * Call I series) instead of a tone set; RX also without -Y */
	const struct twotone_format *tt_fmt;
	const char		*tt_plan;
	int			tt_diagonal;		/* the same tone twice: TWOTONE_DIAGONAL_* */
	twotone_rx_t		*tt_rx;

	/* maritime selective calling (-Y m257, ITU-R M.257-3) */
	int			m257;
	struct tone_system	m257_sys;		/* CCIR's tones, 4-figure readings too (additional information) */
	m257_all_ships_t	rx_as;
	char			m257_code[6];		/* the last ship's code read */
	long			m257_code_time;		/* RX time of its end */

	/* DTMF selcall and ANI (-Y dtmf); RX also without -Y */
	int			dtmf;
	dtmfrx_t		*rx_dtmfrx;		/* the DTMF detector (dtmfrx.c) */
	char			rx_dtmf_digits[SELCALL_DTMF_RX_MAX + 1];
	int			rx_dtmf_num;
	long			rx_dtmf_last;		/* RX time of the last digit */
	int			rx_dtmf_long;		/* a digit of the call held over 0.25 s */

	/* PTT-ID (ANI): the caller's ID, in the set's tones or DTMF, when the
	 * caller's transmission begins (after the call) and/or ends (hang-up) */
	const char		*ani;			/* trailing PTT-ID, NULL = none */

	/* RX as a called radio */
	struct selcall_squelch	squelch;
	int			rx_callref;		/* open: the call toward the listener */
	char			rx_open_code[TONE_MAX_DIGITS + 1];
	long			rx_open_left;		/* auto reset timer (8 kHz samples) */
	sample_t		rx_audio[160];		/* received audio toward the listener */
	int			rx_audio_pos;
	fmsql_t			rx_sql;			/* carrier: the FM noise squelch (SDR input only) */
	int			rx_sql_init;
	int			rx_carrier;		/* the carrier is there (the timer waits) */
	int			rx_carrier_known;	/* the input tells the carrier (an SDR, not audio) */
	sample_t		rx_hold[SELCALL_RX_HOLDBACK];	/* the audio held back (the noise squelch's closing time) */
	uint8_t			rx_hold_car[SELCALL_RX_HOLDBACK];	/* the carrier when it came */
	int			rx_hold_pos;
} selcall_t;

void bos_list_channels(void);
double bos_kanal2freq(const char *kanal);
const char *bos_freq2kanal(const char *freq);
const char *bos_number_valid(const char *number);
int selcall_init(void);
void selcall_exit(void);
int selcall_create(const char *kanal, double frequency, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, int tx, int rx, double max_deviation, double signal_deviation, enum bos_plan plan, enum selcall_funktion funktion, double f1, double f2, uint32_t scan_from, uint32_t scan_to, int scan_single, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback, const struct tone_system *tx_sys, const struct tone_system *rx_sys, const struct tone_paging *paging, int paging_preamble, int paging_dual, const struct twotone_format *tt_fmt, const char *tt_plan, int tt_diagonal, int dtmf, int m257, const struct selcall_squelch *squelch, const char *ani);
void selcall_rx_all_ships(void *priv, double seconds, int end);
extern double selcall_dtmf_min_ms;	/* --dtmf-min (0 = SELCALL_DTMF_MIN_MS) */
/* DTMF RX: the shortest digit (30 ms: less talk-off than 25 ms on the real
 * recordings, every real ID and code still read), the
 * frequency margin (libdtmf's and jolly's 3 %: inside ITU-T Q.24's operate
 * 1.5..1.8 % and non-operate 3..3.5 %) */
#define SELCALL_DTMF_MIN_MS	30.0
#define SELCALL_DTMF_MARGIN	3.0
void selcall_rx_dtmf(void *priv, char digit);
void selcall_rx_dtmf_flush(selcall_t *selcall, int all);
void selcall_rx_twotone(void *priv, const char *text, int pairs, const double *tone, int num, const double *len);
void selcall_rx_audio(selcall_t *selcall, const sample_t *samples, int count);
void selcall_rx_carrier(selcall_t *selcall, int carrier, double sinad_db);
void selcall_rx_reading(void *priv, const struct tone_system *sys, const char *code, double freq_err);
void selcall_rx_bos(void *priv, const char *call, const char *what, double f1, double f2);
void selcall_rx_flush(selcall_t *selcall, int all);
void selcall_destroy(sender_t *sender);
void selcall_tx_done(selcall_t *selcall);
