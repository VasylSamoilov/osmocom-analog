#include "../libsquelch/squelch.h"
#include "../libfsk/fsk.h"
#include "../libfilter/iir_filter.h"
#include "../libmobile/sender.h"
#include "../nmt/tx_limiter.h"

enum mpt1327_band {
	BAND_MPT1343_SUB1 = 0,
	BAND_MPT1343_SUB2,
	BAND_REGIONET43_SUB1,
	BAND_REGIONET43_SUB2,
	BAND_CUSTOM,		/* given by values */
};

enum mpt1327_chan_type {
	CHAN_TYPE_CC,		/* control channel */
	CHAN_TYPE_TC,		/* traffic channel */
	CHAN_TYPE_CC_TC,	/* combined CC + TC */
	CHAN_TYPE_MONITOR,	/* any channel, received only */
};

enum mpt1327_state {
	STATE_NULL = 0,
	STATE_IDLE,
	STATE_BUSY,
};

enum dsp_mode {
	DSP_MODE_OFF = 0,	/* no transmission, no reception */
	DSP_MODE_CONTROL,	/* send/receive codewords */
	DSP_MODE_TRAFFIC,	/* send/receive codewords and audio */
	DSP_MODE_MONITOR,	/* receive codewords of both channel types */
};

enum mpt1327_sched_state {
	/* states on control channel */
	SCHED_STATE_CC_IDLE,
	SCHED_STATE_CC_STARTUP,
	SCHED_STATE_CC_CCSC,
	SCHED_STATE_CC_ADDR,
	SCHED_STATE_CC_DATA,
	/* states on traffic channel */
	SCHED_STATE_TC_IDLE,
	SCHED_STATE_TC_SYNT,
	SCHED_STATE_TC_ADDR,
	SCHED_STATE_TC_DATA,
};

enum mpt1327_called_type {
	CALLED_TYPE_UNIT,	/* call to radio unit / line unit / group */
	CALLED_TYPE_INTERPFX,	/* same as above with different prefix */
	CALLED_TYPE_SYSTEM,	/* system wide call */
	CALLED_TYPE_PBX_SHORT,	/* call to short PBX extenstion */
	CALLED_TYPE_PBX_LONG,	/* call to long PBX extenstion */
	CALLED_TYPE_PSTN_PRE,	/* call to PSTN with prearranged number */
	CALLED_TYPE_PSTN_LONG1,	/* call to PSTN with 1..9 digits */
	CALLED_TYPE_PSTN_LONG2,	/* call to PSTN with 10..31 digits */
};

typedef struct mpt1327_sysdef {
	uint16_t		sys;			/* system idenity */
        int			wt;
	int			per;
	int			pon;
	double			timeout;
	int			framelength;
	int			bcast_slots;
} mpt1327_sysdef_t;

typedef struct mpt1327_tx_sched {
	enum mpt1327_sched_state state;			/* what was currently scheduled */
	int			frame_length;		/* number of slots in frame */
	int			frame_count;		/* current slot number */
	int			dummy_slot;		/* set, if next slot uses a dummy AHY */
	int			bcast_count;		/* counts slots until sending broadcast */
	uint64_t		data[4];		/* contents of the data codewords after the address codeword */
	int			data_num;		/* number of them, even on a control channel */
	int			data_count;		/* how many of them were sent */
} mpt1327_tx_sched_t;

typedef struct mpt1327_rx_sched {
	int			data_num;		/* set if N data words are awaited */
	int			data_count;		/* count data words */
	int			data_word;		/* what data word to parse */
	struct mpt1327_call	*call;			/* call whose called number was requested */
	struct mpt1327_transfer	*transfer;		/* message whose called address or data was requested */
} mpt1327_rx_sched_t;

#define MONITOR_SHOWN	32

typedef struct mpt1327_monitor {
	int			address_type;		/* type and IDENT1 of the last address codeword */
	int			address_ident1;
	int			data_count;		/* data codewords since then */
	int			data_max;		/* how many of them may belong to that address codeword */
	int			data_num;		/* data codewords of a short data message, 0: another message */
	uint64_t		data[4];		/* contents of them */
	uint64_t		shown[MONITOR_SHOWN];	/* repeated messages that were shown already */
	int			shown_next;		/* next entry to replace */
} mpt1327_monitor_t;

struct mpt1327;

/* a radio unit that was heard */
enum mpt1327_registration {
	REGISTRATION_NONE = 0,	/* it has not sent a registration request */
	REGISTRATION_ACCEPTED,
	REGISTRATION_DENIED,
	REGISTRATION_UNABLE,	/* it answered that it has no ability to register (MPT 1327 8.3.2.1 c) */
};

typedef struct mpt1327_unit {
	struct mpt1327_unit	*next;
	uint8_t			prefix;			/* unit's prefix */
	uint16_t		ident;			/* unit's ident */
	enum mpt1327_registration registration;		/* result of its last registration */
	time_t			demanded;		/* when it was told to register (MPT 1327 8.3.1), 0: never */
} mpt1327_unit_t;

enum mpt1327_call_state {
	CALL_NULL = 0,
	CALL_NUMBER,		/* the calling unit is asked for the called number */
	CALL_CHECK,		/* the called unit is asked for its availability */
	CALL_RINGING,		/* the user of the called unit is alerted */
	CALL_ASSIGN,		/* the radio units are being sent to the traffic channel */
	CALL_ACTIVE,		/* the traffic channel is in use */
	CALL_CLEAR,		/* the traffic channel is being cleared down */
};

#define MAX_PARTIES	16

/* a radio unit or a group on the traffic channel */
typedef struct mpt1327_party {
	uint8_t			prefix;
	uint16_t		ident;
	int			group;
} mpt1327_party_t;

/* availability check on a radio unit that waits for its call (MPT 1327 9.1.1.7) */
typedef struct mpt1327_caller_check {
	struct osmo_timer_list	timer;			/* the next check */
	struct timeval		heard;			/* when the radio unit's last message for the call was received */
	int			tries;			/* how often it may be asked again without a response */
	int			asked;			/* AHY was sent, no response yet */
} mpt1327_caller_check_t;

typedef struct mpt1327_call {
	struct mpt1327_call	*next;
	enum mpt1327_call_state	state;
	struct osmo_timer_list	timer;			/* timeout of the current state */
	mpt1327_caller_check_t	check;			/* of the calling unit until it is sent to the traffic channel */
	struct mpt1327		*cc;			/* control channel of the call's messages */
	struct mpt1327		*tc;			/* reserved traffic channel */
	uint8_t			prefix;			/* calling unit */
	uint16_t		ident;
	uint16_t		request_ident;		/* IDENT1 of all messages to the calling unit about this call */
	uint8_t			called_prefix;		/* called unit or group */
	uint16_t		called_ident;
	enum mpt1327_called_type called_type;
	char			called_number[33];	/* digits of a number outside of the radio network */
	int			from_network;		/* the calling party is not a radio unit */
	int			to_network;		/* the called party is not a radio unit */
	int			group;			/* the called party is a group */
	int			emergency;
	int			data;			/* the channel is used for data, not for speech */
	int			asked;			/* AHY was sent to the called unit */
	int			tries;			/* how often a request without response is sent again */
	int			sends;			/* number of clear-down messages left to send */
	int			caller_heard;		/* the calling unit was received on the traffic channel */
	uint32_t		callref;		/* PBX/PSTN link to call control, 0: none */
	mpt1327_party_t		party[MAX_PARTIES];	/* who uses the traffic channel, valid in state CALL_ACTIVE */
	int			party_num;
	struct mpt1327_include	*include;		/* request to let another party join, NULL: none */
} mpt1327_call_t;

/* the RX channel filter of a control channel (sender_set_rx_shape()): the FFSK's half width
 * (60 % of the maximum deviation + 1 kHz) and a radio unit's frequency tolerance (+-1.5 kHz, MPT 1343 4.1.3) */
#define MPT1327_RX_DATA_HZ(max_deviation)	(0.6 * (max_deviation) + 1000.0)
#define MPT1327_RX_TOL_HZ	1500.0
/* the received audio's high pass ahead of the FFSK demodulator: a carrier offset is DC in the
 * audio; past ~2.3 kHz it outgrew the 1.5 kHz FFSK and its remainder (at -1500 Hz in the tone
 * demodulator) broke the bits: nothing decoded from 2.5 kHz off, even at 30 dB. Chosen by A/B
 * (lib1x, 5 seeds, of 1405 at 6 dB, centred / 2 kHz / 3.3 kHz off): none 1006 / 21 / 0; 4th order
 * 300 Hz (NMT's) 959 / 917 / 163; 2nd 300 Hz 978 / 934 / 236; 4th 150 Hz 998 / 960 / 292; 2nd
 * 150 Hz 1005 / 960 / 327 (no cost centred; settles within a few bits of a burst's preamble) */
#define MPT1327_RX_HP_ORDER	2
#define MPT1327_RX_HP_HZ	150.0
/* order of the low pass for the speech that is sent again on the traffic channel */
#define REPEATER_LP_ORDER	4

typedef struct mpt1327 {
	sender_t		sender;
	enum mpt1327_band	band;
	enum mpt1327_chan_type	chan_type;

	/* sender's states */
	enum mpt1327_state	state;			/* current sender's state */
	mpt1327_call_t		*call;			/* call that has reserved or uses the channel */
	struct mpt1327_message	*queue;			/* messages to be sent on the control channel */

	/* display measurements */
	dispmeasparam_t		*dmp_frame_level;
	dispmeasparam_t		*dmp_frame_quality;
	dispmeasparam_t		*dmp_super_level;
	dispmeasparam_t		*dmp_super_quality;

	/* scheduler states */
	mpt1327_tx_sched_t	tx_sched;		/* downlink scheduler states, see above */
	mpt1327_rx_sched_t	rx_sched;		/* uplink scheduler states, see above */

	/* monitor */
	int			monitor_dir;		/* direction received: MPT_DOWN or MPT_UP */
	mpt1327_monitor_t	monitor;

	/* dsp states */
	int			repeater;		/* in repeater mode the received audio is repeated */
	jitter_t		repeater_dejitter;	/* forwarding audio */
	uint16_t		repeater_sequence;	/* sequence & ts for jitter buffer */
	uint32_t		repeater_timestamp;
	int			pressel_on;		/* set if somebody transmitting on TC */
	enum dsp_mode		dsp_mode;		/* current mode: audio, durable tone 0 or 1, paging */
	fsk_mod_t		fsk_mod;		/* fsk processing */
	fsk_demod_t		fsk_demod;
	iir_filter_t		rx_hp_filter[MPT1327_RX_HP_ORDER / 2];	/* Butterworth: the received offset's DC out */
	uint16_t		sync_word;		/* current sync word for channel */
	uint16_t		rx_sync;		/* shift register to detect sync */
	int			rx_in_sync;		/* if we are in sync and receive bits */
	int			rx_mute;		/* set, if currently receiving a message */
	uint64_t		rx_bits;		/* receive frame (one extra byte to terminate string) */
	int			rx_count;		/* next bit to receive */
	unsigned int		rx_pos;			/* monitor: next entry of the level and quality infos */
	double			rx_level[256];		/* level infos */
	double			rx_quality[256];	/* quality infos */
	uint64_t		tx_bits;		/* carries bits of one frame to transmit */
	int			tx_bit_num;		/* number of bits to tansmit, or 0, if no transmission */
	int			tx_count;		/* next bit to transmit */
	squelch_t		squelch;		/* squelch detection process */
	emphasis_t		speech_estate;		/* emphasis of the speech from and to the network, at 8 kHz */
	tx_limiter_t		tx_limiter;		/* limits the deviation of the speech that is sent */
	iir_filter_t		repeater_lp_filter[REPEATER_LP_ORDER / 2];	/* Butterworth: speech band of repeated audio */
	int			tx_limiter_active;	/* it has processed the previous samples */
} mpt1327_t;

double mpt1327_channel2freq(enum mpt1327_band band, int channel, int uplink);
double mpt1327_max_deviation(enum mpt1327_band band);
uint16_t mpt1327_channel2chan(enum mpt1327_band band, int channel);
int mpt1327_chan2channel(enum mpt1327_band band, int chan);
const char *mpt1327_number_valid(const char *number);
const char *mpt1327_band_name(enum mpt1327_band band);
void mpt1327_band_list(void);
int mpt1327_band_by_short_name(const char *short_name);
void mpt1327_channel_list(void);
int mpt1327_channel_by_short_name(const char *short_name);
const char *chan_type_short_name(enum mpt1327_chan_type chan_type);
const char *chan_type_long_name(enum mpt1327_chan_type chan_type);
int mpt1327_create(enum mpt1327_band band, const char *kanal, enum mpt1327_chan_type chan_type, const char *device, int use_sdr, int samplerate, double rx_gain, double tx_gain, const char *write_rx_wave, const char *write_tx_wave, const char *read_rx_wave, const char *read_tx_wave, int loopback, double squelch_db);
void mpt1327_monitor(int dir);
void mpt1327_check_channels(void);
void mpt1327_destroy(sender_t *sender);
mpt1327_t *search_free_tc(void);
mpt1327_t *search_cc(void);
void mpt1327_new_state(mpt1327_t *mpt1327, enum mpt1327_state new_state, mpt1327_call_t *call);
void mpt1327_go_idle(mpt1327_t *mpt1327);

