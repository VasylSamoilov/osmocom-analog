#include "../libmobile/sender.h"
#include <osmocom/core/timer.h>
#include "../libcompandor/compandor.h"
#include "../libdtmf/dtmf_encode.h"
#include "../libmobile/call.h"
#include "../libfsk/fsk.h"
#include "../libgoertzel/goertzel.h"
#include "../libfilter/iir_filter.h"
#include "tx_limiter.h"

typedef struct nmt nmt_t;

/* orders of the receive audio filters (flat Butterworth cascades) */
#define RX_HP_ORDER	4	/* 300 Hz high pass */
#define RX_LP_ORDER	8	/* 3400 Hz low pass */

#include "dms.h"
#include "sms.h"

enum dsp_mode {
	DSP_MODE_SILENCE,	/* stream nothing */
	DSP_MODE_DIALTONE,	/* stream dial tone to mobile phone */
	DSP_MODE_AUDIO,		/* stream audio */
	DSP_MODE_FRAME,		/* send frames */
	DSP_MODE_DTMF,		/* send DTMF tones */
};

enum nmt_chan_type {
	CHAN_TYPE_CC,		/* calling channel */
	CHAN_TYPE_CCA,		/* calling channel type A mobiles */
	CHAN_TYPE_CCB,		/* calling channel type B mobiles */
	CHAN_TYPE_TC,		/* traffic channel */
	CHAN_TYPE_AC_TC,	/* combined AC + TC */
	CHAN_TYPE_CC_TC,	/* combined CC + TC */
	CHAN_TYPE_TEST,		/* test channel */
};

enum nmt_state {
	STATE_NULL = 0,		/* power off state */
	STATE_IDLE,		/* channel is not in use */
	STATE_ROAMING_IDENT,	/* seizure received, waiting for identity */
	STATE_ROAMING_CONFIRM,	/* identity received, sending confirm */
	STATE_MO_IDENT,		/* seizure of mobile originated call, waiting for identity */
	STATE_MO_CONFIRM,	/* identity received, sending confirm */
	STATE_MO_DIALING,	/* receiving digits from phone */
	STATE_MO_COMPLETE,	/* all digits received, completing call */
	STATE_MT_IDENT,		/* waiting for identity */
	STATE_MT_AUTOANSWER,	/* sending autoanswer, waiting for reply */
	STATE_MT_RINGING,	/* mobile phone is ringing, waiting for answer */
	STATE_MT_COMPLETE,	/* mobile phone has answered, completing call */
	STATE_ACTIVE,		/* during active call */
	STATE_SCIP_ORDER,	/* SCIP: sending channel change order (frame 3c, short procedure) on current TC */
	STATE_SCIP_IDENT,	/* SCIP: on new TC, waiting for identity (frame 10b) */
	STATE_SCIP_IDENT_REQ,	/* SCIP: on new TC, re-requesting identity (frame 3b) after T' (Scheme C2' step 9) */
	STATE_SCIP_RELEASE,	/* SCIP: the MS did not come to the new TC: forced release L(15) x4 there */
	STATE_MO_RELEASE,	/* acknowlegde release from mobile phone */
	STATE_MT_RELEASE,	/* sending release toward mobile phone */
};

enum nmt_active_state {
	ACTIVE_STATE_VOICE,	/* normal conversation */
	ACTIVE_STATE_MFT_IN,	/* ack MFT converter in */
	ACTIVE_STATE_MFT,	/* receive digits in MFT mode */
	ACTIVE_STATE_MFT_OUT,	/* ack MFT converter out */
	ACTIVE_STATE_MWI,	/* sending MWI (message waiting indicator) */
	ACTIVE_STATE_MWI_CLEAR,	/* sending clearing signal after MWI */
	ACTIVE_STATE_REGISTER_RECALL,	/* MS requested register recall (L(5), NMT Doc 450-1 4.7.2.11): a register
					 * in the MTX would be connected to the line for code/digit sending.
					 * Scaffold only -- there is no MTX register/digit-collection back-end. */
	ACTIVE_STATE_COINBOX_ANSWER,	/* coin-box answer sequence: sending frame 5b (tariff class) after answer
					 * (NMT Doc 450-1 4.7.2); returns to voice once sent. */
	ACTIVE_STATE_POWER_CHANGE,	/* MS output power change (NMT Doc 450-1 4.4.1.8): sending 3a with
					 * the new power level in Na (max T); waits for 10b ack then updates
					 * nmt->sysinfo.ms_power and resumes voice. */
	ACTIVE_STATE_RECALL_PROCEED,	/* register recall (NMT Doc 450-1 4.4.1.10): sending L(3) proceed-
					 * to-send after the MS's L(5) register-recall request. */
	ACTIVE_STATE_RECALL_DIGITS,	/* register recall: collecting 14a/14b digit pairs from the MS
					 * into trans->recall_code until the recall times out. */
	ACTIVE_STATE_RECALL_END,	/* register recall over: L(6) x4, 4 idle frames, back to voice
					 * (NMT Doc 450-1 4.4.1.10 states 9-10). */
};

enum nmt_direction {
	MTX_TO_MS,
	MTX_TO_BS,
	MTX_TO_XX,
	BS_TO_MTX,
	MS_TO_MTX,
	XX_TO_MTX,
};

typedef struct nmt_sysinfo {
	int			system;			/* 450 or 900 */
	enum nmt_chan_type	chan_type;		/* channel type */
	int			ms_power;		/* ms power level 3 = full; changed for a call by a power order */
	int			ms_power_default;	/* ms power level of the channel, restored when it goes idle */
	uint8_t			traffic_area;		/* two digits traffic area, encoded as YY */
	uint8_t			area_no;		/* Area no. 1..4, 0 = no Area no. */
	/* NMT 900 §4.3.3.13 channel band advertisement (ignored for NMT 450).
	 * Ordinary (non-interleaved) channel numbers only; 0 = not configured,
	 * MS falls back to its preprogrammed basic band.
	 * cc_band_start/end: range broadcast in H3H4/H5H6 of frames 1a/1b.
	 * tc_band_start/end: range broadcast in H7H8/H9H10 of frames 1a;
	 *   on combined CC+TC (1b) H7 is set to J (spare) per §4.3.3.13.1. */
	int			cc_band_start;		/* CC band start channel (1..999, 0 = unset) */
	int			cc_band_end;		/* CC band end channel   (1..999, 0 = unset) */
	int			tc_band_start;		/* TC/AC band start channel (1..999, 0 = unset) */
	int			tc_band_end;		/* TC/AC band end channel   (1..999, 0 = unset) */
} nmt_sysinfo_t;

const char *nmt_dir_name(enum nmt_direction dir);
const char *nmt_linesignal_name(uint8_t signal, int to_ms);

/* a calling channel's FFSK, its half width for the RX channel filter: 3.5 kHz
 * deviation + 1 kHz (lib1: the best width without offset, 0.5 of Carson / 2) */
#define NMT_RX_DATA_HZ	4500.0

struct nmt {
	sender_t		sender;
	double			rx_tol_hz;	/* a phone's frequency tolerance (450/900, the RX filter) */
	nmt_sysinfo_t		sysinfo;
	compandor_t		cstate;
	dtmf_enc_t		dtmf;
	struct transaction	*trans;			/* pointer to transaction, if bound to channel */

	/* filters */
	iir_filter_t		rx_notch_filter;	/* filter to remove supervisory signal from audio */
	iir_filter_t		rx_lp_filter[RX_LP_ORDER / 2];	/* Butterworth: limit bandwidth to 3400 Hz */
	iir_filter_t		rx_hp_filter[RX_HP_ORDER / 2];	/* Butterworth: remove DC / < 300 Hz */
	double			rx_gain_cal;		/* gain to make the receive chain neutral at 1 kHz */
	double			network_rx_gain;	/* gain of the speech toward the network, after the expander */
	double			super_tx_scale;		/* scale of the supervisory tone, so it gives 0,3 kHz deviation */
	tx_limiter_t		tx_limiter;		/* speech limiter of the transmitter */
	int			tx_limiter_active;	/* the limiter is running on speech (reset when speech starts) */

	/* sender's states */
	enum nmt_state		state;
	int			wait_autoanswer;	/* idle frames after the identity are still going out (scheme B2) */
	int			autoanswer_acked;	/* the MS acknowledged the autoanswer order */
	struct nmt		*scip_target;		/* SCIP: destination channel we are moving the call to */
	struct nmt		*scip_source;		/* SCIP: origin channel, kept armed so a failed move can revert */
	char			scip_country;		/* SCIP: subscriber country digit expected on the target TC */
	char			scip_number[7];		/* SCIP: subscriber number expected on the target TC */
	char			scip_password[4];	/* SCIP: subscriber password echoed on re-identification */
	enum nmt_active_state	active_state;
	struct osmo_timer_list		timer;
	int			rx_frame_count;		/* receive frame counter */
	int			tx_frame_count;		/* transmit frame counter */
	int			release_guard;		/* clearing: the release guard of the MS is in */
	int			release_idle;		/* clearing: idle frames sent after the clearing signal */
	unsigned int		cc_slot;		/* idle calling channel: slots sent (even: idle frame, odd: carousel) */
	unsigned int		idle_frames;		/* idle frames sent: band advertisement and battery saving take turns */
	int			tx_callerid_count;	/* counter for caller ID repetition */
	char			dialing[33];		/* dialed digits */
	int			mft_num;		/* counter for digit for MFT */

	/* display measurements */
	dispmeasparam_t		*dmp_frame_level;
	dispmeasparam_t		*dmp_frame_quality;
	dispmeasparam_t		*dmp_super_level;
	dispmeasparam_t		*dmp_super_quality;

	/* features */
	int			compandor;		/* if compandor shall be used */
	int			supervisory;		/* if set, use supervisory signal 1..4 */
	int			send_callerid;		/* if set, send caller ID while ringing the phone */
	int			send_clock;		/* if set, send clock with CC */
	/* Battery saving (NMT Doc 450-1 para 4.3.3.12), optional, OFF by default:
	 * bs_period is the H3 code 0..9 (0 = disabled, phones never sleep);
	 * bs_group is the H7 group code 0..8 the CC broadcast addresses. */
	int			bs_period;		/* H3 battery-saving period code (0 = disabled) */
	int			bs_group;		/* H7 group code (default 8 = all phones) */
	/* SIS authentication DEMONSTRATOR (NMT Doc 450-1 frame 7/16), optional,
	 * OFF by default. When set, the MTX exchanges the authentication frames,
	 * but there is NO real SIS algorithm behind it (the SAK is a secret
	 * operator key, not public) -- it cannot actually authenticate. */
	int			sis_demo;		/* if set, originate frame 7 (RAND) as a labeled demo */
	/* Coin-box tariff class (NMT Doc 450-1 4.2.1/4.7.2 frame 5b), optional.
	 * A real MTX sources this from the charging/PSTN side at answer; this
	 * emulator has no such source, so it is operator-supplied for the
	 * answer-sequence scaffold. -1 = none configured (default): the coin-box
	 * answer sequence logs that the standard point was reached with no tariff
	 * source rather than sending an invented value. 0..3 = Q1Q2 tariff class. */
	int			coinbox_tariff;		/* -1 = none, else tariff class 0..3 for frame 5b */

	/* dsp states */
	enum dsp_mode		dsp_mode;		/* current mode: audio, durable tone 0 or 1, paging */
	fsk_mod_t		fsk_mod;		/* fsk processing */
	fsk_demod_t		fsk_demod;
	int			super_samples;		/* number of samples in buffer for supervisory detection */
	goertzel_t		super_goertzel[5];	/* filter for supervisory decoding */
	sample_t		*super_filter_spl;	/* array with sample buffer for supervisory detection */
	int			super_filter_pos;	/* current sample position in filter_spl */
	double			super_phaseshift65536[4];/* how much the phase of sine wave changes per sample */
	double			super_phase65536;	/* current phase */
	int			super_print;		/* counts when to print result */
	double			dial_phaseshift65536;	/* how much the phase of sine wave changes per sample */
	double			dial_phase65536;	/* current phase */
	uint16_t		rx_sync;		/* shift register to detect sync */
	int			rx_in_sync;		/* if we are in sync and receive bits */
	int			rx_mute;		/* mute count down after sync */
	char			rx_frame[141];		/* receive frame (one extra byte to terminate string) */
	int			rx_count;		/* next bit to receive */
	double			rx_level[256];		/* level infos */
	double			rx_quality[256];	/* quality infos */
	uint64_t		rx_bits_count;		/* sample counter */
	uint64_t		rx_bits_count_current;	/* sample counter of current frame */
	uint64_t		rx_bits_count_last;	/* sample counter of last frame */
	int			super_detected;		/* current detection state flag */
	int			super_seen;		/* supervisory signal was detected since the last reset */
	int			super_detect_count;	/* current number of consecutive detections/losses */
	char			tx_frame[166];		/* carries bits of one frame to transmit */
	int			tx_frame_length;
	int			tx_frame_pos;
	int			tx_last_frame_idle;	/* indicator to prevent debugging all idle frames */

	/* DMS/SMS states */
	dms_t			dms;			/* DMS states */
	sms_t			sms;			/* SMS states */
	char			smsc_number[33];	/* digits to match SMSC */
	struct osmo_timer_list		sms_timer;
};

void nmt_channel_list(int nmt_system);
int nmt_channel_by_short_name(int nmt_system, const char *short_name);
const char *chan_type_short_name(int nmt_system, enum nmt_chan_type chan_type);
const char *chan_type_long_name(int nmt_system, enum nmt_chan_type chan_type);
int nmt_create(int nmt_system, const char *country, const char *kanal, enum nmt_chan_type chan_type, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, int pre_emphasis, int de_emphasis, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, uint8_t ms_power, uint8_t traffic_area, uint8_t area_no, int compandor, int supervisory, const char *smsc_number, int send_callerid, int send_clock, int bs_period, int bs_group, int sis_demo, int coinbox_tariff, int cc_band_start, int cc_band_end, int tc_band_start, int tc_band_end, int loopback);
void nmt_check_channels(int nmt_system);
void nmt_destroy(sender_t *sender);
void nmt_go_idle(nmt_t *nmt);
void nmt_receive_frame(nmt_t *nmt, const char *bits, double quality, double level, int frames_elapsed);
const char *nmt_get_frame(nmt_t *nmt);
void nmt_rx_super(nmt_t *nmt, int tone, double quality);
void timeout_mt_paging(struct transaction *trans);
void deliver_sms(const char *sms);
/* the codepage of the SMS sent (--charset): its glyphs for the codes of the text */
extern const struct pager_charset *nmt_sms_charset;
int submit_sms(const char *sms);

/* MWI (Message Waiting Indicator)
 * See docs/NMT_MWI.md for command format and usage.
 *
 * Command format: <subscriber>,set,<indicators>
 *   subscriber: 7-digit NMT number
 *   indicators: space-separated text (sms voice fax email data) or numeric 0-31
 *
 * Clearing sequence (5c x2 then L(15) x4) is sent at call end per NMT 4.4.1.16.
 */
void deliver_mwi(const char *command);

/* SCIP (Switching Call In Progress) — move an active call to another voice (traffic) channel.
 * See docs/NMT_SCIP.md. Command format: <subscriber>[,<channel>]  (channel omitted = auto-select).
 * Sends frame 3a (channel change order, NMT Doc 450-3 4.3.2.2 / 5.4.5) on the current TC; the MS
 * retunes and re-identifies with frame 10b on the new TC. Falls back to the old TC on timeout.
 */
void deliver_move(const char *command);
void deliver_power_change(const char *command);

/* The same for the control socket: 0 or -errno with the reason in why.
 * flags: bit 0 SMS, 1 voice, 2 fax, 3 email, 4 data; channel 0: any free one; power: 0-3 */
int nmt_mwi_set(const char *number, uint8_t flags, char *why, size_t len);
int nmt_move(const char *number, int channel, char *why, size_t len);
int nmt_power(const char *number, int power, char *why, size_t len);

/* message waiting indicators sent to phones without a call */
typedef struct nmt_mwi_counters {
	unsigned long	confirmed;	/* the phone has acknowledged the clearing */
	unsigned long	failed;		/* no answer, or not acknowledged */
} nmt_mwi_counters_t;
extern nmt_mwi_counters_t nmt_mwi_counters;

