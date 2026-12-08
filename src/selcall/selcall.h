#include "../libmobile/sender.h"
#include "../libgoertzel/goertzel.h"
#include "../libfm/fm.h"
#include "tone.h"

/* calls decoded by the tone sets, held until all sets have spoken (a call
 * read by several sets is reported once, with each reading) */
#define SELCALL_RX_HOLD		0.25	/* seconds */
#define SELCALL_RX_MAX		32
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

extern const char *selcall_funktion_name[8];

enum selcall_funktion {
	SELCALL_FUNKTION_RUF = 0,
	SELCALL_FUNKTION_FEUER,
	SELCALL_FUNKTION_PROBE,
	SELCALL_FUNKTION_WARNUNG,
	SELCALL_FUNKTION_ABC,
	SELCALL_FUNKTION_ENTWARNUNG,
	SELCALL_FUNKTION_KATASTROPHE,
	SELCALL_FUNKTION_TURBO, /* used for turbo scanning, where only pause and 5 tones are sent */
};

enum rx_state {
	RX_STATE_RESET = 0,	/* wait for silence (after init, double tone or error) */
	RX_STATE_IDLE,		/* receive silence, wait for digit */
	RX_STATE_DIGIT,		/* wait for end of digit (next digit or silence) */
	RX_STATE_WAIT_SIGNAL,	/* wait for double tone (up to 6 sec) */
	RX_STATE_SIGNAL,	/* receive double tone and wait for minimum length (2 sec) */
};

/* definition for tone sequence */
typedef struct tone_seq {
	double	phasestep1, phasestep2;
	double	duration;
} tone_seq_t;

#define DSP_NUM_DIGITS 11
#define DSP_NUM_TONES 4

/* instance of selcall transmitter/receiver */
typedef struct selcall {
	sender_t		sender;

	/* system info */
	int			tx; 			/* can transmit */
	int			rx;			/* can receive */
	enum selcall_funktion	default_funktion;	/* default function, if not given by caller */

	/* tx states */
	enum selcall_state	state;			/* state (idle, preamble, message) */
	uint32_t		scan_from, scan_to;	/* if not equal: scnning mode */

	/* rx states */

	/* calls */
	int			callref;

	/* TX dsp states */
	double			sample_duration;	/* length between samples in seconds */
	enum selcall_funktion	tx_funktion;
	tone_seq_t		tx_seq[64];		/* transmit tone sequence */
	int			tx_seq_length;		/* size of current tone sequence */
	int			tx_seq_index;		/* current tone that is played */
	double			tx_count;		/* counts duration of current tone */
	double			tx_phase1, tx_phase2;	/* current phase of tone */

	/* display measurements */
	dispmeasparam_t		*dmp_digit_level;
	dispmeasparam_t		*dmp_tone_levels[DSP_NUM_TONES];

	/* RX dsp states */
	enum rx_state		rx_state;		/* current state of decoder */
	fm_demod_t		rx_digit_demod;		/* demodulator for frequency */
	iir_filter_t		rx_digit_lp;		/* low pass to filter the frequency result */
	int			rx_digit_last;		/* track if digit changes */
	int			rx_digit_count;		/* count samples after digit changes */
	goertzel_t		rx_tone_goertzel[DSP_NUM_TONES]; /* rx filter */
	sample_t		*rx_tone_filter_spl;	/* buffer for rx filter */
	int			rx_tone_filter_size;	/* length of buffer, will affect bandwidth of filter */
	int			rx_tone_filter_pos;	/* samples in buffer */
	double			rx_tone_levels[DSP_NUM_TONES]; /* last detected levels */
	char			rx_callsign[6];		/* 5 digits + '\0' */
	int			rx_callsign_count;	/* number of (complete) digits received */
	enum selcall_funktion	rx_function;		/* received signal */
	int			rx_function_count;	/* counts duration in samples */

	/* the sequential tone sets (tone.c) */
	const struct tone_system *tx_sys;		/* TX: this set; NULL = BOS (5-Ton-Folge with its functions) */
	const struct tone_system *rx_sys;		/* RX: this set only; NULL = every set and BOS */
	tone_detector_t		*rx_det;		/* RX: the sets' detectors */
	int			rx_num_det;
	long			rx_time;		/* RX samples (8 kHz) */
	struct selcall_rx_reading rx_reading[SELCALL_RX_MAX];
	int			rx_num_reading;
} selcall_t;

void bos_list_channels(void);
double bos_kanal2freq(const char *kanal);
const char *bos_freq2kanal(const char *freq);
const char *bos_number_valid(const char *number);
int selcall_init(void);
void selcall_exit(void);
int selcall_create(const char *kanal, double frequency, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, int tx, int rx, double max_deviation, double signal_deviation, enum selcall_funktion funktion, uint32_t scan_from, uint32_t scan_to, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback, const struct tone_system *tx_sys, const struct tone_system *rx_sys);
void selcall_rx_reading(void *priv, const struct tone_system *sys, const char *code, double freq_err);
void selcall_rx_flush(selcall_t *selcall, int all);
void selcall_destroy(sender_t *sender);
void selcall_tx_done(selcall_t *selcall);
void selcall_rx_callsign(selcall_t *selcall, const char *callsign);
void selcall_rx_function(selcall_t *selcall, enum selcall_funktion funktion);

