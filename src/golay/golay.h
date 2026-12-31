#include <time.h>
#include "../libmobile/sender.h"
#include "../libmobile/afc.h"
#include "../libfsk/fsk_nrz.h"
#include "../libfilter/iir_filter.h"
#include "../libcompandor/compandor.h"
#include "../libpagercharset/pager_charset.h"
#include "../libcontrol/pages.h"

/* Codepage of the alphanumeric messages (--charset) */
extern const struct pager_charset *golay_charset;

enum gsc_msg_type {
	TYPE_AUTO = 0,	/* Not given: tone only without a message, alphanumeric with one */
	TYPE_TONE,	/* TONE only */
	TYPE_VOICE,	/* TONE + VOICE */
	TYPE_ALPHA,	/* TONE + DATA */
	TYPE_NUMERIC,	/* TONE + DATA */
};

/* RX decoder state machine */
enum rx_state {
	RX_IDLE,		/* waiting for preamble */
	RX_PREAMBLE,		/* receiving preamble codewords */
	RX_START_CODE,		/* expecting start code pair */
	RX_ADDRESS,		/* expecting address word pair */
	RX_DATA,		/* receiving data blocks */
	RX_VOICE,		/* voice message follows */
	RX_TONE,		/* tone-only message detected */
	RX_DONE			/* message decode complete */
};

/* Uncertainty threshold for dual-decode guess mode: when the absolute
 * difference between alpha and numeric content scores is below this
 * value, the result is flagged as uncertain. */
#define GSC_GUESS_UNCERTAIN_THRESHOLD 10

#define MAX_ADB		32	/* 256 characters (protocol uses continuation bit, no fixed limit) */
#define MAX_NDB		21	/* 252 digits (Rep. 900-2 suggests 24, the continue bit has no limit; data[] holds 256) */
#define GSC_RX_HISTORY_MAX	1024	/* RX messages remembered for duplicates */
#define GSC_RX_HISTORY_BACKLOG	16	/* of one address and polarity */

/* Non-battery-saver 1,1,0,0 pattern at 300 bit/s (S2.5, 75 Hz), received as
 * 1,1,1,1,0,0,0,0 at 600 baud. A bit fits the pattern when it differs from
 * the bit 4 before and the last 5 bits change once; a bit error is off the
 * pattern for at most 5 bits, the comma after it at every bit, and random
 * bits fit it with probability 1/4. */
/* Voice recording: its rate and the samples held back before the file, so
 * the turn-off word or a new preamble that ends the voice is not recorded
 * (detected about 0.25 s after it began) */
#define GSC_VOICE_REC_RATE	16000	/* about: the DSP rate divided by an integer */
#define GSC_VOICE_HOLD		(32000 * 3 / 10)	/* 0.3 s at up to 32 kHz */
#define GSC_LIMIT_MAX		512			/* voice TX limiter look-ahead, samples */

#define GSC_NBS_LOCK_BITS	80	/* bits the pattern locks on */
#define GSC_NBS_FIT_SYMBOLS	240	/* AFC fit on the pattern's last symbols (of AFC_HIST) */
/* bits off the pattern allowed in them. Measured 2026-12-08, the fewest in
 * any 0.5 s: noise (360 s) 36, coded GSC traffic 49; NBS 4.6 kHz off (the
 * hunting filter cuts it until the AFC follows) 18..22 at 7 dB, on
 * frequency 10 at once (was 10: 2 bit errors) */
#define GSC_NBS_LOCK_MISSES	24
#define GSC_NBS_END_BITS	10	/* consecutive bits off the pattern that end it */
#define GSC_NBS_HANDOVER	(GSC_NBS_END_BITS + 7) /* last bits passed to the address search */
#define GSC_START_CODE_SCAN	800	/* bit offsets searched for the start code */
#define GSC_NBS_ADDRESS_SCAN	48	/* bit offsets searched for the first address */

/* instance of decoded (received) message */
typedef struct gsc_rx_msg {
	/* --- existing fields (unchanged) --- */
	char			address[9];		/* 6 digits, / and the address number 1-4 (123456/1) + NUL */
	int			address_number;		/* 1-4 */
	enum gsc_msg_type	type;			/* winner type: TYPE_ALPHA or TYPE_NUMERIC */
	char			data[MAX_ADB * 8 + 1];		/* winner's decoded message (for backward compat) */
	int			preamble_index;		/* 0-9 */
	int			error_count;		/* corrected errors (Golay/BCH succeeded with corrections) */
	int			uncorrectable_count;	/* uncorrectable errors (BCH decode failed entirely) */
	int			decode_ok;		/* 1 = success, 0 = failure */
	int			polarity_inverted;	/* 1 = received with inverted polarity */

	/* --- new fields for dual-decode guess mode --- */
	char			alpha_data[MAX_ADB * 8 + 1];	/* alpha interpretation string */
	char			numeric_data[MAX_NDB * 12 + 1];	/* numeric interpretation string */
	int			alpha_score;		/* content score for alpha interpretation */
	int			numeric_score;		/* content score for numeric interpretation */
	int			data_blocks;		/* data blocks the alpha pass read (the message length) */
	int			voice_ac_end;		/* voice: bit after the activation code in the RX bit buffer (0 = unknown) */
	int			data_lost;		/* tone: the signal went on after the address without a word (gsc_tone_data_lost()) */
	int			alpha_fill;		/* trailing fill count in alpha decode */
	int			numeric_fill;		/* trailing fill count in numeric decode */
	enum gsc_msg_type	guess_winner;		/* TYPE_ALPHA or TYPE_NUMERIC */
	int			guess_uncertain;	/* 1 = scores too close to be confident */
	int			guess_method;		/* 0 = fill-count, 1 = content-score */

	/* raw nibble array for numeric scoring (before character mapping) */
	uint8_t			numeric_nibbles[MAX_NDB * 12 + 1];	/* raw 4-bit nibbles */
	int			numeric_nibble_count;	/* number of nibbles decoded */

	/* raw 6-bit code array for alpha scoring (before character mapping,
	 * so the <0xNN> rendering of the output string never affects scoring) */
	uint8_t			alpha_codes[MAX_ADB * 8 + 1];	/* raw 6-bit alpha codes */
	int			alpha_code_count;	/* number of alpha codes decoded */
} gsc_rx_msg_t;


/* instance of outgoing message */
typedef struct gsc_msg {
	struct gsc_msg		*next;
	char			address[9];		/* 6 digits, / and the address number 1-4 (123456/1) + NUL */
	enum gsc_msg_type	type;			/* type of message */
	char			data[256];		/* message to be transmitted */
	/* --- New fields --- */
	int			priority;		/* 0 = normal, 1 = priority */
	double			polarity;		/* per-message FSK polarity: 1.0 = normal, -1.0 = inverted, 0.0 = use instance default */
	struct timespec		enqueue_time;		/* CLOCK_MONOTONIC timestamp at enqueue */
	int			preamble_index;		/* cached (address[0]-'0' + address[2]-'0') % 10 */
	page_t			page;			/* on the control socket */
} gsc_msg_t;

/* Known GSC Pager Models and Capabilities (Appendix III)
 *
 * DIMENSION 1000:
 *   2 codes, addresses 1-2 per code, Tone & Voice / Tone Only
 *   Individual call + third individual/group call on 2nd code
 *
 * BPR 2000 Display:
 *   1 code, addresses 1-4, Tone Only / Data
 *   Individual call only
 *
 * OPTRX Display:
 *   2 codes, addresses 1-4 per code, Tone Only / Tone & Voice / Data
 *   Individual call on 1st code, individual + group call on 2nd code
 *
 * Notes:
 *   - Only one pager function per address
 *   - 2nd code Word 2 must differ from 1st code Word 2
 *   - Address number (1-4) is determined by the function variable:
 *     function = (W1_inverted << 1) | W2_inverted
 */

enum gsc_batching_mode {
	BATCHING_OFF = 0,	/* individual mode (current behavior, default) */
	BATCHING_NORMAL = 1,	/* batch mode: up to 16 addresses per preamble */
	BATCHING_EXTENDED = 2,	/* extended batch: up to 32 addresses per preamble */
};

typedef struct gsc {
	sender_t		sender;
	int			tx;

	gsc_msg_t		*msg_list;		/* queue of messages */
	const char		*default_message;
	enum gsc_msg_type	default_msg_type;	/* CLI -y type (TYPE_AUTO: tone only without a message, alphanumeric with one) */

	/* current trasmitting message */
	uint8_t			bit[16384];
	int			bit_num;
	int			bit_ac;			/* where activation code starts (voice only). */
	int			voice_alert_bits;	/* bits sent in the 2 s alert time (interleaved tone-only addresses) */
	int			bit_index;		/* when playing out */
	int			bit_overflow;

	/* dsp states */
	double			fsk_deviation;		/* deviation of FSK signal on sound card */
	double			fsk_polarity;		/* FSK polarity: 1.0 = normal (per GSC standard), -1.0 = inverted */
	double			fsk_bitduration;	/* duration of a bit in samples */
	double			fsk_bitstep;		/* fraction of a bit each sample */
	fsk_nrz_mod_t		fsk_mod;		/* TX symbols, in the polarity of the message sent */
	sample_t		*fsk_tx_buffer;		/* tx buffer for one data block */
	int			fsk_tx_buffer_size;	/* size of tx buffer (in samples) */
	int			fsk_tx_buffer_length;	/* usage of buffer (in samples) */
	int			fsk_tx_buffer_pos;	/* current position sending buffer */
	int			tx_guard_left;		/* samples of the guard still to send */
	sample_t		tx_guard_level;		/* level of the guard */

	/* voice message */
	int			wait_2_sec;		/* counter to wait 2 seconds before playback */
	char			wave_tx_filename[256];
	int			wave_tx_samplerate;
	int			wave_tx_channels;
	wave_play_t		wave_tx_play;		/* wave playback */
	samplerate_t		wave_tx_upsample;	/* wave upsampler */
	iir_filter_t		voice_tx_lp[4];		/* voice TX: low-pass before the limiter, Butterworth order 8 */
	iir_filter_t		voice_tx_lp2[4];	/* voice TX: the same again (steeper edge) */
	/* voice TX look-ahead limiter: the audio delayed by lim_len samples;
	 * its gain the mean over lim_len of the minimum over lim_len + 1 of
	 * the needed gain (with release), so a peak is at most the limit */
	sample_t		lim_delay[GSC_LIMIT_MAX];
	double			lim_env[GSC_LIMIT_MAX + 1];
	double			lim_min[GSC_LIMIT_MAX];
	double			lim_sum, lim_gain_env, lim_release, lim_limit;
	int			lim_len, lim_pos, lim_epos;
	int			lim_hits;		/* samples the limiter reduced (logged at the end) */
	int			lim_samples;		/* samples through the limiter */
	int			voice_compress;		/* voice TX: 2:1 syllabic compressor before the limiter */
	compandor_t		voice_comp;

	/* receive mode */
	int			rx;			/* receive mode enabled */
	int			rx_auto_polarity;	/* 1 = auto-detect polarity from preamble */
	int			rx_polarity_inverted;	/* 1 = current batch uses inverted polarity */

	/* RX bit buffer (mirrors TX bit buffer) */
	uint8_t			rx_bit[16384];		/* received bit buffer */
	float			rx_bit_mag[16384];	/* each bit's reliability (|mean| over the bit) */
	float			rx_cur_mag;		/* the reliability of the bit being received */
	int			rx_bit_num;		/* number of bits received */
	int			rx_bit_index;		/* current decode position */

	/* RX DSP state */
	double			fsk_rx_phase;		/* bit clock phase for recovery */
	sample_t		fsk_rx_last_sample;	/* previous sample for zero-crossing */
	int			fsk_rx_last_bit;	/* last demodulated bit */
	uint32_t		fsk_rx_dcd_shreg;	/* shift register for transition detection */
	double			rx_sym_sum;		/* the whole bit (transition to transition), summed */
	int			rx_sym_n;
	int			rx_sym_pending;		/* the wrap passed: decide at phase 0.5 */
	/* AFC (libmobile/afc.c, as SDRangel; only with --afc-range > 0): the
	 * slicer level is the mean of the last 64 bits while hunting, the
	 * level fitted to a preamble codeword once one is matched (held until
	 * idle); the offset moves the channel's demodulator */
	afc_t			afc;
	double			rx_dc;			/* slicer level (sample units) */
	int			rx_dc_held;		/* fitted, held */
	double			rx_bit_sum;		/* the bit's middle, summed */
	int			rx_bit_n;
	int			afc_decoded;		/* a message in this reception */

	/* RX decoder state machine */
	enum rx_state		rx_state;		/* current decoder state */
	int			rx_preamble_index;	/* detected preamble index (0-9) */
	int			rx_preamble_count;	/* preamble codewords seen so far */

	/* RX preamble shift register (46 bits for one dup Golay codeword) */
	uint8_t			rx_shift[46];		/* circular buffer of last 46 bits */
	int			rx_shift_count;		/* total bits shifted in (saturates at 46) */
	int			rx_no_transition;	/* consecutive same-value bits (end-of-TX detect) */

	int8_t			rx_data_hits[93];	/* preamble word that ended at each of the last 93 bits while data is expected (index * 2 + inverted, -1 = none), a ring */
	int			rx_data_hit_pos;	/* newest entry of rx_data_hits */

	/* RX preamble confirmation phase:
	 * After the first preamble hit in RX_IDLE, we enter RX_PREAMBLE
	 * and collect additional 46-bit codewords. We require
	 * PREAMBLE_LOCK_THRESHOLD consecutive codewords matching the same
	 * preamble index before committing to a lock. Raw bits from each
	 * confirmed codeword are saved so we can reconstruct the rx_bit[]
	 * buffer without needing access to calc_golay(). */
	int			rx_confirm_index;	/* preamble index being confirmed (-1 = none) */
	uint8_t			rx_confirm_bits[46 * 18]; /* raw bits from confirmed preamble codewords */
	int			rx_confirm_count;	/* confirmed codewords so far (including initial) */
	int			rx_confirm_bit_count;	/* bits accumulated in 46-bit sub-register */

	/* RX voice recording */
	const char		*voice_dir;		/* output folder for voice recordings (NULL = disabled) */
	int			voice_monitor;		/* 1 = also play voice to audio output */
	wave_rec_t		voice_rec;		/* wave file writer for voice recording */
	int			voice_recording;	/* 1 = wave file is open and recording */
	sample_t		voice_rec_hold[GSC_VOICE_HOLD];	/* last recorded samples, not yet in the file */
	int			voice_rec_hold_len;	/* samples in voice_rec_hold */
	int			rx_block_left;		/* RX block samples after the bit being decided */
	int			voice_alert_wait;	/* samples remaining in 2-sec alert pause */
	int			voice_timeout;		/* samples remaining before the voice timeout */
	uint8_t			voice_window[121];	/* last 121 bits in the voice state (oldest first) */
	int			voice_window_count;	/* bits in voice_window */
	int8_t			voice_hits[93];		/* preamble hit history (index * 2 + inverted, -1 = none), ring */
	int			voice_hit_pos;		/* position of the newest hit in voice_hits */
	int			voice_bits;		/* bits received since the voice page */
	int			voice_hold;		/* bits before the next word may be taken */
	int			voice_preamble_index;	/* preamble of the voice page (for interleaved addresses) */
	char			voice_address[9];	/* address of current voice message */
	char			voice_filename[512];	/* path of current voice WAV file */
	iir_filter_t		voice_rx_hp[1];		/* voice RX: high-pass (and DC block), Butterworth order 2 */
	iir_filter_t		voice_rx_lp[4];		/* voice RX: low-pass, Butterworth order 8 */
	int			voice_rec_rate;		/* recording rate: DSP rate / voice_dec */
	int			voice_dec;		/* decimation factor */
	int			voice_dec_phase;	/* samples until the next one kept */

	/* --- Scheduler --- */
	gsc_msg_t		*priority_list;		/* priority queue head (FIFO order) */
	int			priority_count;		/* priority queue depth */
	int			normal_count;		/* normal queue depth (msg_list) */

	/* --- Battery saver round-robin --- */
	int			sched_current_group;	/* next preamble group to transmit (0-9) */

	/* --- TX batch tracking (for completion logging) --- */
	int			tx_msg_count;		/* messages in current TX batch */
	int			tx_preamble_index;	/* preamble index of current TX batch */

	/* --- Batch mode --- */
	int			batching_mode;		/* 0=off, 1=normal, 2=extended */

	/* --- Hold-off timer --- */
	int			holdoff_ms;		/* configurable hold-off period (default 100) */
	struct timespec		holdoff_start;		/* when hold-off started */
	int			holdoff_active;		/* 1 = timer running */

	/* --- Message expiry --- */
	int			expiry_seconds;		/* configurable expiry timeout (default 300) */
	double			interleave_after;	/* queue wait (s) before a tone-only page goes in a voice alert */

	/* --- RX batch mode disambiguation --- */
	int			rx_batch_candidate;	/* 1 = inverted preamble seen, awaiting start code check */
	int			rx_batch_mode;		/* 1 = confirmed batch mode for current reception */

	/* --- Protocol dump --- */
	int			protocol_dump;		/* 1 = dump TX bitstream to log */

	/* --- Non-battery-saver mode (§2.5) --- */
	int			nbs;			/* 1 = use 75 Hz preamble, no start code */
	int			tx_keyed;		/* the transmitter is on (a message follows the last one) */

	/* --- NBS RX state --- */
	uint32_t		rx_nbs_reg;		/* last bits, newest in bit 0, for the 1,1,0,0 pattern */
	int			rx_nbs_bits;		/* bits in rx_nbs_reg, up to 32 */
	uint8_t			rx_nbs_miss[GSC_NBS_LOCK_BITS]; /* 1 = bit off the pattern, ring before the lock */
	int			rx_nbs_miss_pos;	/* next entry of rx_nbs_miss */
	int			rx_nbs_miss_fill;	/* entries of rx_nbs_miss in use */
	int			rx_nbs_miss_count;	/* entries of rx_nbs_miss that are 1 */
	int			rx_nbs_pattern;		/* 1 = locked on the 1,1,0,0 pattern */
	int			rx_nbs_run;		/* bits of the pattern since the lock */
	int			rx_nbs_off;		/* consecutive bits off the pattern since the lock */
	int			rx_nbs_locked;		/* 1 = NBS preamble detected, buffering data */
	int			rx_nbs_polarity_pending; /* 1 = NBS polarity not decided yet (auto-polarity) */

	/* --- Further messages of the batch decode_batch() returned the first of --- */
	gsc_rx_msg_t		rx_batch_out[31];
	int			rx_batch_out_count;

	/* --- RX duplicates: as a pager, the last GSC_RX_HISTORY_BACKLOG messages
	 * of each address (with its address number) and polarity, within
	 * rx_dedup_window seconds (0 = off).  Pages without data (tone only,
	 * voice) are not remembered --- */
	double			rx_dedup_window;
	struct gsc_rx_history_entry {
		char		address[9];
		int		polarity_inverted;
		enum gsc_msg_type type;
		uint8_t		codes[MAX_ADB * 8 + 1];	/* raw 6-bit codes of the data blocks */
		int		code_count;
		double		timestamp;
		int		active;
	} rx_history[GSC_RX_HISTORY_MAX];

	/* --- Scan mode --- */
	uint32_t		scan_from;		/* current scan position (6-digit base) */
	uint32_t		scan_to;		/* scan end (exclusive) */
	enum gsc_msg_type	scan_type;		/* message type for scan */
} gsc_t;

int golay_create(const char *kanal, double frequency, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, double deviation, double polarity, int tx, int rx, int auto_polarity, const char *message, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback, const char *voice_dir, int voice_monitor);
void golay_destroy(sender_t *sender);

void init_golay(void);
uint32_t golay_encode(uint16_t data);
extern double golay_afc_range;	/* --afc-range (Hz), 0 = off */
void init_bch(void);

int8_t get_bit(gsc_t *gsc);
void golay_msg_send(const char *buffer);
/* What the checks of golay_page found out about a message */
typedef struct golay_page_prepared {
	enum gsc_msg_type	type;		/* after auto */
	char			data[256];	/* the text as sent (escapes converted); for voice the path of the audio file */
	uint8_t			codes[256];	/* alpha: the codes of the codepage */
	int			code_count;
} golay_page_prepared_t;

/* The checks of golay_page; it queues nothing. 0, or -EINVAL with the reason in why. For voice it only tests that the
 * file can be read: whether it is a wave file that can be played shows when it is sent. */
int golay_page_prepare(const char *address, enum gsc_msg_type type, const char *text, golay_page_prepared_t *p, char *why, size_t len);
/* Put a message into the queue; polarity 0.0: that of the channel. Its number, or -errno with the reason in why */
int golay_page(const char *address, enum gsc_msg_type type, const char *text, int priority, double polarity, char *why, size_t len);
extern const pages_ops_t golay_pages;
int golay_parse_address(const char *in, char *out);
void golay_msg_receive(gsc_t *gsc, const gsc_rx_msg_t *msg);
void golay_scan_enqueue(gsc_t *gsc, uint32_t *scan_from, uint32_t scan_to, enum gsc_msg_type type, int batch_size);

/* validator API */
int golay_validate_msg(const char *address, enum gsc_msg_type type,
                       const char *data, char *why, size_t len);

/* scheduler API */
void scheduler_enqueue(gsc_t *gsc, gsc_msg_t *msg);
void scheduler_expire(gsc_t *gsc);
gsc_msg_t *scheduler_next_batch(gsc_t *gsc);
void scheduler_dump(gsc_t *gsc);

/* decoder API */
int decode_golay(uint32_t codeword, uint16_t *data);
int decode_bch(uint16_t codeword, uint8_t *data);
int decode_batch(gsc_t *gsc, gsc_rx_msg_t *msg, int force);
int gsc_decode_tone_address(const uint8_t *bits, int preamble_idx, gsc_rx_msg_t *msg);
int gsc_is_message_block(const uint8_t *bits);
/* the reliabilities of a bit buffer (parallel, same index): BCH blocks read
 * from inside it are soft decoded (Chase); NULL = none */
void gsc_soft_bits(const uint8_t *base, const float *mag, int len);
/* Split bit pairs of a word (46 bits) above which the bits are taken for no word */
#define GSC_MAX_SPLIT_PAIRS	4
/* A tone-only page is reported with "data lost?" when the bits after its
 * address still have at least this part of the address's level (the signal
 * went on) and the word after the 28 bit comma has more split bit pairs than
 * GSC_LOST_SPLIT_PAIRS (no next address, start code or preamble): a data
 * block that did not decode. Measured 2026-12-08 at -3/-2/0 dB: the level
 * 0.29..0.63 after the end of a transmission, 0.76..1.14 with a signal; the
 * word 0..7 split pairs (one 11) after a tone page, 7..15 a data block. */
#define GSC_LOST_LEVEL		0.70
#define GSC_LOST_SPLIT_PAIRS	6
int gsc_split_pairs(const uint8_t *bits);
int reverse_word1(uint16_t w1, int *g1, int *g0);
int reverse_word2(uint16_t w2, int g1g0, int *a2, int *a1, int *a0);
char decode_alpha(uint8_t code);
char decode_numeric(uint8_t code, int *shifted);
int gsc_score_alpha(const uint8_t *codes, int count, int fill);
int gsc_score_numeric(const uint8_t *nibbles, int count, int fill);
void gsc_discriminate(gsc_rx_msg_t *msg);

extern const uint32_t start_code;
extern const uint32_t activation_code;

