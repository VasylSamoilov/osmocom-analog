#ifndef FLEX_H
#define FLEX_H

#include "../libmobile/sender.h"
#include "../libmobile/afc.h"
#include "../libfilter/iir_filter.h"
#include "../libfsk/fsk_nrz.h"
#include "../libcontrol/pages.h"
#include "frame.h"

/* Number of independent polarity networks (NORMAL=0, INVERTED=1).
 * Each polarity is a separate logical network with independent
 * temp group tracking, reassembly, message history, and BIW state. */
#define FLEX_RX_POLARITIES	2
#define FLEX_POL_NORMAL		0
#define FLEX_POL_INVERTED	1
#define FLEX_RX_MAX_SUBFRAMES	4	/* max num_transmissions */

/* Per-subframe storage for one copy of a repeated transmission.
 * Stores only the subframe-local words (sf_words), not the full 88. */
typedef struct flex_rx_subframe {
	uint32_t		words[FLEX_WORDS_PER_FRAME];	/* sf_words decoded words (max 44 for 2x) */
	enum flex_word_status	status[FLEX_WORDS_PER_FRAME];	/* sf_words BCH statuses */
	int			word_count;			/* actual subframe word count */
	int			received;			/* 1 = this copy has data */
	int			copy_index;			/* which transmission (0=1st, 1=2nd, ...) */
	int			clean;				/* 1 = all words CLEAN or CORRECTED */
	int			uncorrectable_count;		/* number of UNCORRECTABLE words */
} flex_rx_subframe_t;

/* Subframe store for one phase's worth of repeated transmissions.
 * Accumulates N copies of the same subframe content across frames,
 * combines best-of per word, and releases when complete or timed out. */
typedef struct flex_rx_subframe_store {
	flex_rx_subframe_t	subframes[FLEX_RX_MAX_SUBFRAMES];
	int			num_expected;		/* fiw_num_transmissions (2/3/4) */
	int			num_received;		/* count of received copies */
	int			sf_words;		/* words per subframe (44/29/22) */
	int			decoded;		/* 1 = already decoded (early release) */
	uint32_t		base_frame;		/* frame number of first subframe */
	uint32_t		base_cycle;		/* cycle of first subframe */
	uint32_t		timeout_frame;		/* absolute frame for timeout */
	int			active;			/* 1 = accumulating subframes */
} flex_rx_subframe_store_t;

/* Message history for RX duplicates and retransmissions (Req 17-18): as a
 * pager, the last FLEX_RX_MSG_BACKLOG messages of each capcode, within the
 * window.  The window is shorter than the hour of the frame numbering (1920
 * frames), so that the age of an entry is not ambiguous */
#define FLEX_RX_MSG_HISTORY_MAX		1024
#define FLEX_RX_MSG_BACKLOG		16	/* messages of a capcode */
#define FLEX_RX_MSG_HISTORY_WINDOW	960	/* frames (30 minutes) */
#define FLEX_RX_MSG_MAX_WORDS		88	/* max words per message */

typedef struct flex_rx_msg_entry {
	/* Primary key fields */
	uint64_t		capcode;
	int			msg_num;		/* N (0-63) */
	int			vec_type;		/* FLEX_VECTOR_TYPE_* */
	int			rx_phase;		/* 0=A, 1=B, 2=C, 3=D */

	/* Validation fields (must match for retransmission confirmation) */
	int			word_count;		/* message word count (mw2 - mw1 + 1) */
	int			frag_count;		/* total fragments (from C/F flags) */
	int			is_long;		/* short vs long address format */
	int			blocking;		/* blocking value (hex messages) */

	/* Per-word data for cross-retransmission recovery */
	uint32_t		words[FLEX_RX_MSG_MAX_WORDS];
	enum flex_word_status	word_status[FLEX_RX_MSG_MAX_WORDS];
	int			has_uncorrectable;	/* 1 = at least one UNCORRECTABLE word */

	/* Housekeeping */
	uint32_t		frame_abs;		/* absolute frame when stored */
	int			active;			/* 1 = entry in use */
} flex_rx_msg_entry_t;

/* Message number sequence of an address on RX */
#define FLEX_RX_SEQ_MAX			1024
typedef struct flex_rx_seq_entry {
	uint64_t		capcode;
	int			n;			/* last number with R=1 */
	uint32_t		frame_abs;		/* absolute frame of that message */
	int			active;
} flex_rx_seq_entry_t;

/* Forward declarations */
struct flex;
struct flex_msg;

/* Message types.
 * Values MUST match the FLEX_FRAME_MSG_TYPE_* defines in frame.h —
 * those are the single source of truth for the integer constants.
 * frame.h uses #defines because it cannot include flex.h (circular). */
enum flex_msg_type {
	FLEX_MSG_TYPE_AUTO		= FLEX_FRAME_MSG_TYPE_AUTO,
	FLEX_MSG_TYPE_TONE		= FLEX_FRAME_MSG_TYPE_TONE,
	FLEX_MSG_TYPE_NUMERIC		= FLEX_FRAME_MSG_TYPE_NUMERIC,
	FLEX_MSG_TYPE_ALPHA		= FLEX_FRAME_MSG_TYPE_ALPHA,
	FLEX_MSG_TYPE_HEX		= FLEX_FRAME_MSG_TYPE_HEX,
	FLEX_MSG_TYPE_INSTRUCTION	= FLEX_FRAME_MSG_TYPE_INSTRUCTION,
	FLEX_MSG_TYPE_SHORT		= FLEX_FRAME_MSG_TYPE_SHORT,
	FLEX_MSG_TYPE_SECURE		= FLEX_FRAME_MSG_TYPE_SECURE,
	FLEX_MSG_TYPE_SPECIAL_NUM	= FLEX_FRAME_MSG_TYPE_SPECIAL_NUM,
	FLEX_MSG_TYPE_NUMBERED_NUM	= FLEX_FRAME_MSG_TYPE_NUMBERED_NUM,
	FLEX_MSG_TYPE_NUMBERED_SPECIAL	= FLEX_FRAME_MSG_TYPE_NUMBERED_SPECIAL,
};

/* Transmitter state machine states */
enum flex_state {
	FLEX_STATE_IDLE = 0,
	FLEX_STATE_ERS,			/* ERS re-sync burst at network start */
	FLEX_STATE_MESSAGE,
	/* Network mode states */
	FLEX_STATE_NET_ERS,		/* Initial ERS at network startup */
	FLEX_STATE_NET_FRAME,		/* Continuous frame transmission */
};

/* Instance of outgoing message (singly-linked list node) */
typedef struct flex_msg {
	struct flex_msg		*next;
	struct flex		*flex;
	uint64_t		capcode;
	enum flex_msg_type	msg_type;
	char			data[4096];		/* increased for long messages */
	int			data_length;

	/* per-message parameters (set from FIFO key=value fields or CLI defaults) */
	int			speed;			/* 1600, 3200, or 6400 (default 1600) */
	int			modulation_type;	/* FLEX_MOD_2FSK or FLEX_MOD_4FSK (default 2FSK) */
	double			polarity;		/* +1.0 = normal, -1.0 = inverted */
	int			priority;		/* 0 = normal, 1 = priority */
	int			is_temp_group;		/* 1 = deliver via Temporary Address (§5.2) */
	int			temp_delivery_slot;	/* internal: temp addr delivery slot (0-15)
						 * set by flex_tempgroup_enqueue(), -1 = normal.
						 * Frame builder uses FLEX_ADDR_TEMPORARY_MIN + slot
						 * as address word (§3.8.2.3). NOT user-settable. */
	int			pinned;			/* 1 = message has a hard frame deadline
						 * (temp group SETUP or DELIVERY).
						 * Scheduled in dedicated pass before normal
						 * messages to guarantee frame placement. */
	char			source_id[64];		/* source/callback identifier ('\0' = none) */
	int			short_msg_type;		/* FLEX_SMSG_TYPE_* (0-3, default 0=numeric) */
	int			short_msg_source;	/* source code S (0-7) for t=01/10 */
	int			short_msg_number;	/* message number N (0-63) for t=10 */
	int			short_msg_r;		/* retrieval flag R (0/1) for t=10 */
	int			blocking_length;	/* HEX/Binary B field: bits per character.
						 * 1-15 = that many bits, 0 = 16 bits.
						 * Default 1 (raw bits). */
	int			hex_display_rtl;	/* D: Display direction per Section 3.10.1.2.
						 * 0=left-to-right (default), 1=right-to-left.
						 * Only meaningful when blocking length != 1. */
	int			hex_header_msg;		/* H: Header message flag per Section 3.10.1.2.
						 * 1=displayable header, transparent data with
						 * same N follows. 0=normal (default). */
	int			hex_status_info;	/* I: Status info field enabler per Section 3.10.1.2.
						 * 0=standard HEX data (default), 1=first 8 data
						 * bits indicate encoding method (reserved). */
	int			mail_drop;		/* M flag in alpha/hex header word 1:
						 * 0 = ordinary message (default)
						 * 1 = mail drop — pager may store/handle
						 *     separately from ordinary messages.
						 * Applies to both alpha and hex types. */
	int			phase;			/* phase (channel) override:
						 * -1=auto (default, scheduler assigns
						 * from capcode per ARIB STD-43A),
						 * 0=A, 1=B, 2=C, 3=D.
						 * Only meaningful for multi-phase modes:
						 *   3200/2FSK: 0=A, 1=C
						 *   3200/4FSK: 0=A, 1=C
						 *   6400/4FSK: 0=A, 1=B, 2=C, 3=D */

	/* secure / numbered numeric per-message fields */
	int			secure_subtype;		/* t1t0 pager-side type tag (0-3), default 0.
						 * Independent of wire encoding (secure_encoding). */
	int			secure_encoding;	/* wire encoding: 0=7-bit alpha, 1=raw binary.
						 * Controls how body bytes are packed on the wire. */
	int			numbered_r;		/* retrieval flag R, default 1.
						 * Retransmission scheduler sets R=0
						 * on retransmissions with same N. */
	int			numbered_s;		/* special format flag S: set automatically
						 * from msg_type (0 for NUMBERED_NUM,
						 * 1 for NUMBERED_SPECIAL). Not operator-set. */
	int			numbered_msgnum;	/* message number N (0-63), -1 = auto-assign */

	/* fragmentation state (set by scheduler for long messages).
	 * All fragments of one message share the same retrieval_num,
	 * which becomes the N (message number) field in the alpha/hex
	 * header word.  Message numbers newly assigned to a message
	 * must be unique to identify fragments of the same message. */
	int			fragment_index;
	int			total_fragments;
	uint32_t		retrieval_num;	/* → N field (6 bits, 0-63) */
	int			fragment_sent;		/* 1 after this fragment has been transmitted */
	int			fragment_tx_phase;	/* phase index where the initial fragment
						 * (fragment_index==0) was actually transmitted.
						 * -1 = not yet transmitted (default).
						 * Continuation fragments (fragment_index > 0)
						 * must be placed on this same phase so the
						 * pager can reassemble the message.
						 * Set by the scheduler after encoding the
						 * initial fragment; propagated to all sibling
						 * fragments in the same retrieval group. */
	uint32_t		precomputed_sig;	/* whole-message signature for fragmented alpha/hex.
						 * Set by flex_fragment_queue() on the initial fragment
						 * (fragment_index==0). -1 (0xFFFFFFFF) = not set. */

	/* retransmission scheduling state */
	page_t			page;			/* on the control socket; of a message of several fragments: the last one */

	int			retransmit_max;		/* 0-15: retransmissions after initial TX (0=none) */
	int			retransmit_count;	/* retransmissions completed so far */
	int			retransmit_interval;	/* frames between retransmissions (1-1920, default 128) */
	int			send_delay;		/* frames to defer initial TX (0-1920, default 0) */
	uint32_t		next_send_frame;	/* sent from this frame on, counted since 1970; 0 = at once */
	int			assigned_n;		/* N assigned at initial TX (-1=unassigned, 0-63) */
	int			assigned_r;		/* R of the initial TX (one-shot passes) */

	/* System message transmission method (§3.9.2, Fig. 3.7.2-2).
	 *   'a' = BIW101 only (no operator address, vector at end of VF)
	 *   'b' = BIW101 + Operator Messaging Address (default for LSB 0-3)
	 *   'c' = Operator Messaging Address only (no BIW101)
	 *   0   = not a system message (normal pager message) */
	char			sysmsg_method;
} flex_msg_t;

/* TX temp group slot states */
#define FLEX_TG_FREE		0	/* slot available */
#define FLEX_TG_SETUP		1	/* SETUP instructions queued/sending */
#define FLEX_TG_DELIVERY	2	/* DELIVERY message queued/sending */

/* ===== Per-Polarity TX Scheduling State (Req 1, 7) =====
 *
 * Each polarity is an independent logical network with its own
 * message queue, N counters, fragment tracking, BIW carousel,
 * and temp group slots.  Indexed by FLEX_POL_NORMAL (0) or
 * FLEX_POL_INVERTED (1). */

/* TX polarity count — matches RX side */
#define FLEX_TX_POLARITIES	2

/* N_Counter table: per-(capcode, polarity) message numbering.
 * LRU-bounded to prevent unbounded memory growth. */
#define FLEX_N_COUNTER_MAX	25000
#define FLEX_N_COUNTER_BUCKETS	4096

/* Header messages waiting for their data message (STD-43A 3.10.1.2 H) */
#define FLEX_HEADER_N_SLOTS	16

/* Message queue depth limit per polarity */
#define FLEX_MSG_QUEUE_MAX	32768

/* BIW carousel: tracks last-transmitted frame per BIW type per phase.
 * Used for least-recently-transmitted rotation.
 * (enum flex_biw_type_id is defined in frame.h) */

typedef struct flex_biw_carousel {
	uint32_t	last_tx_abs[BIW_TYPE_COUNT];	/* absolute frame of last TX per type */
} flex_biw_carousel_t;

/* N_Counter entry: hash-chained + LRU doubly-linked list node */
typedef struct flex_n_counter {
	uint64_t	capcode;
	uint8_t		n_value;	/* 0-63, wrapping */
	uint32_t	last_used_abs;	/* absolute frame for LRU ordering */
	struct flex_n_counter *hash_next;	/* hash chain */
	struct flex_n_counter *lru_prev;	/* LRU doubly-linked list */
	struct flex_n_counter *lru_next;
} flex_n_counter_t;

/* In-flight fragment tracking entry (max FLEX_MAX_INFLIGHT per polarity) */
typedef struct flex_inflight_frag {
	uint64_t	capcode;
	uint32_t	retrieval_num;		/* N field (0-63) */
	int		total_fragments;
	int		last_sent_idx;		/* last fragment_index transmitted */
	uint32_t	last_sent_abs;		/* absolute frame of last fragment */
	uint32_t	first_sent_abs;		/* absolute frame of first fragment */
	int		active;			/* 1 = in progress */
} flex_inflight_frag_t;

/* Per-polarity TX scheduling state container */
typedef struct flex_tx_polarity {
	/* Message queue (singly-linked list) */
	flex_msg_t		*msg_list;
	int			msg_count;

	/* Per-capcode message numbering (LRU hash table) */
	flex_n_counter_t	**n_hash_buckets;	/* hash bucket array [FLEX_N_COUNTER_BUCKETS] */
	flex_n_counter_t	*n_lru_head;		/* most recently used */
	flex_n_counter_t	*n_lru_tail;		/* least recently used (eviction candidate) */
	int			n_counter_count;	/* current entries in table */

	/* Fragment retrieval counter (0-63, wrapping): identifies the fragments of
	 * one message in the queue; the message number N is assigned at the first
	 * transmission */
	uint32_t		frag_retrieval_seq;

	/* Message number of a HEX/binary header message (H=1), taken by the next
	 * HEX/binary message of the capcode (STD-43A 3.10.1.2 H) */
	struct {
		uint64_t	capcode;
		int		n;
		int		active;
	} header_n[FLEX_HEADER_N_SLOTS];

	/* In-flight fragment tracking */
	flex_inflight_frag_t	inflight[FLEX_MAX_INFLIGHT];
	int			n_inflight;

	/* BIW carousel state: per-phase rotation tracking */
	flex_biw_carousel_t	biw_carousel[FLEX_MAX_PHASES];

	/* TX temp group slots (16 slots) */
	struct {
		int		state;		/* FLEX_TG_FREE/SETUP/DELIVERY */
		uint64_t	capcodes[FLEX_TEMP_GROUP_MAX_MEMBERS];
		int		count;
		int		setups_sent;
		uint32_t	target_frame;
		uint32_t	setup_abs;
		flex_msg_t	*delivery_msg;
	} tx_temp[FLEX_TEMP_ADDR_SLOTS];

	/* Round-robin tracker for temp group slot allocation.
	 * Stores the last allocated slot index (0-15), or -1 if
	 * no slot has been allocated yet.  Initialized to -1 in
	 * flex_create() so first allocation starts at slot 0. */
	int			last_tg_slot;

	/* Last frame transmitted on this polarity */
	uint32_t		last_abs_frame;
} flex_tx_polarity_t;

/* Instance of FLEX transmitter — embeds sender_t as first member */
typedef struct flex {
	sender_t		sender;

	/* config */
	int			tx;
	const char		*default_message;
	uint64_t		default_capcode;
	enum flex_msg_type	default_msg_type;

	/* state machine */
	enum flex_state		state;
	int			idle_count;

	/* scan/loopback */
	uint64_t		scan_from, scan_to;
	uint64_t		scan_start;		/* initial scan_from for progress */
	double			scan_start_time;	/* wall clock at scan start */
	uint64_t		scan_last_progress;	/* last capcode when progress was printed */

	/* message queue (singly-linked list) */
	flex_msg_t		*msg_list;
	flex_msg_t		*msg_list_tail;	/* O(1) tail append */

	/* Sync buffer — S1 + FIW, always transmitted at 1600/2FSK.
	 * Per ARIB STD-43A Section 3.2, the sync portion is always
	 * at 1600 baud regardless of the frame's data speed.
	 * S1 = BS1(4) + Ax(4) + B(2) + Ax_inv(4) = 14 bytes
	 * FIW = 4 bytes (32-bit BCH codeword)
	 * Total: 18 bytes max */
	uint8_t			sync_buffer[20];
	int			sync_buffer_length;
	int			sync_buffer_pos;

	/* Data buffer — S2 + DATA, transmitted at the frame's target speed
	 * after the speed switch from 1600/2FSK (S1+FIW).
	 * S2 = BS2 + C(16 bits) + inv.BS2 + inv.C(16 bits)
	 * DATA = interleaved phase words (352/704/1408 bytes)
	 * Buffer is at the BIT level; the DSP layer converts bits to
	 * symbols (1:1 for 2FSK, 2 bits per symbol for 4FSK). */
	uint8_t			frame_buffer[FLEX_BUFFER_SIZE];
	int			frame_buffer_length;
	int			frame_buffer_pos;

	/* Target speed/modulation for the data portion (S2+DATA).
	 * S1+FIW always at 1600/2FSK; speed switches after FIW.
	 * frame_target_speed is the BIT rate (bps): 1600, 3200, or 6400.
	 * The DSP layer derives the symbol rate (baud) from this. */
	int			frame_target_speed;
	int			frame_target_mod_type;

	/* TX DSP: the symbols (2 and 4 levels, the symbol rate of the frame
	 * part, the polarity) and the samples of the word being sent */
	fsk_nrz_mod_t		fsk_mod;
	sample_t		*fsk_tx_buffer;
	int			fsk_tx_buffer_size;
	int			fsk_tx_buffer_length;
	int			fsk_tx_buffer_pos;
	int	dbg_frame_symbols;	/* debug: total symbols emitted this frame */
	int	dbg_frame_samples;	/* debug: total samples emitted this frame */

	/* network mode config */
	int			network_mode;		/* 0 = one-shot (default), 1 = network */
	int			collapse;		/* 0-7, default 0 */
	int			ers_cycles_override;	/* -1 = auto, >0 = manual override */
	int			no_ers;			/* skip ERS in single-shot mode */
	int			chan_setup_enabled;	/* BIW channel setup emission */
	int			hack_nonstandard_decoders; /* block-boundary fixup for PDW/multimon-ng */
	int			no_message_numbering;	/* the network does not number the messages: N 0 (or apart
						 * from the other messages of the address in progress), R=0 */
	int			max_message_number;	/* largest message number of the network, 0-63 */
	int			lpf_enabled;		/* baseband LPF */

	/* Multiple transmission config (Spec Section 3.4.2).
	 *
	 * When num_transmissions > 1, the 88-word frame is divided into
	 * N subframes, each transmitted at a repeat interval equal to
	 * the System Collapse cycle (2^m frames).
	 *
	 * Subframe sizes (Fig. 3.4.2-1):
	 *   2x: 44 words per subframe (2 subframes)
	 *   3x: 29 words per subframe (3 subframes, +1 extra word)
	 *   4x: 22 words per subframe (4 subframes)
	 *
	 * The repeat unit = num_transmissions × repeat_interval frames.
	 * Word numbering within each subframe starts at 0.
	 * Word 0 always contains the Block Information Word.
	 *
	 * FIW encoding: r=1, [t1,t0]=num_tx, [t3,t2]=td_collapse.
	 * Per spec: "Carry On is not allowed for multiple transmission." */
	int			num_transmissions;	/* 1 (default), 2, 3, or 4 */
	int			td_collapse;		/* -1=use system collapse (default),
						 * 5, 6, or 7 = TD Collapse override */

	/* Per-slot repeat state for multi-transmission scheduling (§3.4.2).
	 *
	 * The 88-word frame has N subframe slots (N = num_transmissions).
	 * Each slot carries independent content.  The same content in a
	 * slot is retransmitted N times across N frames in the repeat unit.
	 * Slot position = copy number for that content group.
	 *
	 * Scheduling flow per frame:
	 *   1. For each slot: if slot_copy > 0 and < num_transmissions,
	 *      re-emit cached content (next copy).  Increment slot_copy.
	 *   2. For free slots (slot_copy == 0 or == num_transmissions):
	 *      pick messages from queue, encode into subframe, cache.
	 *      Set slot_copy = 1.
	 *   3. If no messages for a free slot: emit idle BIW.
	 *   4. If all slots idle and queue empty: can switch to non-repeat.
	 *   5. Assemble N subframes into 88-word frame at their offsets.
	 *
	 * slot_copy[i]:
	 *   0 = free (no content, emit idle)
	 *   1..N = copy number transmitted so far
	 *   When slot_copy reaches num_transmissions, slot becomes free.
	 *
	 * slot_content[i]: cached encoded subframe words (sf_words long).
	 *   Stored after first encoding so copies 2..N are identical
	 *   ("the same bit stream" per spec). */
	int			slot_copy[FLEX_RX_MAX_SUBFRAMES];
	uint32_t		slot_content[FLEX_RX_MAX_SUBFRAMES][FLEX_WORDS_PER_FRAME];
	int			slot_content_words[FLEX_RX_MAX_SUBFRAMES];

	/* Parameter change guard (§3.4.2).
	 *
	 * "If the system has paging information being transmitted when
	 * changing the collapse cycle, transmission speed, modulation
	 * scheme or the number of repeated transmissions, the base
	 * station waits until transmission of the multiple transmission
	 * units for the paging information is completed, then changes
	 * these parameters.  Once the parameters are changed, Frames
	 * without paging information are transmitted for the duration
	 * of one repeat unit at the value before the change."
	 *
	 * States:
	 *   0 = normal (no pending change)
	 *   1 = draining: waiting for current repeat unit to complete
	 *   2 = cooldown: sending idle frames at old params for one repeat unit
	 */
	int			param_change_state;
	uint32_t		param_change_deadline;	/* absolute frame when current state ends */
	/* Snapshot of old parameters during change transition */
	int			old_collapse;
	int			old_num_transmissions;
	int			old_td_collapse;
	int			old_bitrate;
	int			old_mod_type;
	/* Pending new parameters (applied after cooldown) */
	int			pending_collapse;
	int			pending_num_transmissions;
	int			pending_td_collapse;

	/* per-message defaults (CLI -M message and FIFO fallback) */
	int			default_speed;		/* 1600, 3200, 6400 — default 1600 */
	double			default_polarity;	/* +1.0 = normal, -1.0 = inverted */
	int			default_phase;		/* -1=auto (scheduler), 0=A, 1=B, 2=C, 3=D */
	int			default_blocking_length; /* HEX/Binary B field default: 1-15 bits/char,
						  * 0=16. Default 1 (raw bits). */

	/* fixed-mode flags (CLI --speed / --polarity lock) */
	int			fixed_speed;		/* -1 = not fixed, else 1600/3200/6400 */
	int			fixed_mod_type;		/* FLEX_MOD_2FSK (default) or FLEX_MOD_4FSK */
	double			fixed_polarity;		/* 0.0 = not fixed, else +1.0(normal)/-1.0(inverted) */

	/* current frame parameters (set per-frame by scheduler/state machine) */
	int			current_frame_speed;
	int			current_frame_mod_type;	/* FLEX_MOD_2FSK or FLEX_MOD_4FSK */
	double			current_frame_polarity;

	/* roaming config — FIW n=1 flag.
	 * Set by --roaming CLI flag.  Requires both --biw-ssid1 and
	 * --biw-ssid2 to be set (validated at startup).
	 * Does NOT auto-activate from SSID options. */
	int			roaming_active;		/* FIW n flag */

	/* --biw-datetime config */
	int			biw_datetime_enabled;	/* 0=off (default), 1=on */
	time_t			biw_time_offset;	/* offset from wall clock (0 for auto) */
	int			biw_retro_time;		/* --retro-time: calendar-equiv year mapping */

	/* --biw-sysinfo config */
	int			biw_sysinfo_enabled;	/* 0=off (default), 1=on */
	int			biw_tz_code;		/* timezone zone code (0-31) */
	int			biw_dst;		/* DST flag: 0=DST active, 1=standard */
	int			biw_ext_sec;		/* ext_sec: 0-7, sub-second trim (0.9375s steps) */
	int			biw_time_mode;		/* 0=frame0 (default), 1=curframe (P2000-style) */
	int			biw_sysinfo_auto;	/* 1=auto-detect tz/dst from system */

	/* --biw-ssid1 config */
	int			biw_ssid1_enabled;	/* 0=off (default), 1=on */
	uint32_t		ssid1_local_id;		/* LID (0-511) */
	uint32_t		ssid1_coverage_id;	/* CZ (0-31) */

	/* --biw-ssid2 config */
	int			biw_ssid2_enabled;	/* 0=off (default), 1=on */
	uint32_t		ssid2_country_code;	/* CC (0-1023) */
	uint32_t		ssid2_tmf;		/* TMF (0-15) */

	/* scheduler state */
	uint32_t		sched_fallback_cycle;
	uint32_t		sched_fallback_frame;
	int			sched_ers_done;		/* network mode: ERS already sent */
	uint32_t		sched_last_cycle;
	uint32_t		sched_last_frame;
	uint32_t		sched_last_number;	/* the same frame, counted since 1970 */

	/* ERS streaming state (network mode and FIFO-triggered) */
	int			ers_total_cycles;	/* total ERS cycles to send */
	int			ers_sent_cycles;	/* ERS cycles sent so far */

	/* Dual-polarity ERS is unnecessary.
	 *
	 * The ERS cycle structure is BS + Ar + BS_inv + Ar_inv.
	 * Inverting all bits (= flipping polarity) produces
	 * BS_inv + Ar_inv + BS + Ar — the same continuous stream
	 * shifted by half a cycle (48 bits).  Both Ar and Ar_inv
	 * appear in every cycle, so a pager of either polarity will
	 * detect the re-sync pattern regardless of TX polarity.
	 *
	 * This is by design: Section 3.2 uses the A + inv.A structure
	 * precisely so that polarity is irrelevant for sync detection. */

	/* message numbering: per address in tx_pol[] (n_counter) */
	uint32_t		frag_retrieval_seq;	/* monotonic retrieval number for fragments (6-bit, 0-63) */

	/* Per-polarity TX scheduling state (Req 1, 7).
	 * tx_pol[0] = normal, tx_pol[1] = inverted.
	 * In single-polarity mode, only tx_pol[0] is used.
	 * The old global msg_list, frag_retrieval_seq,
	 * and tx_temp[] above are retained for backward compatibility
	 * during migration — new code should use tx_pol[]. */
	flex_tx_polarity_t	tx_pol[FLEX_TX_POLARITIES];
	int			last_tx_polarity;	/* 0=normal, 1=inverted — for round-robin */

	/* ===== TX Temporary Group Scheduling (§3.8.2.3, §3.9.6) =====
	 *
	 * Manages the 3-phase temp group protocol on the TX side:
	 *   SETUP → DELIVERY → TEARDOWN
	 *
	 * FIFO command: "tempgroup:cap1 cap2 cap3,type,options,message"
	 *
	 * Flow:
	 *   1. Allocate a free slot (0-15) on the target phase
	 *   2. Enqueue SETUP: instruction messages for each capcode
	 *      (individual addr + short instruction vector type=000)
	 *   3. Enqueue DELIVERY: temp address word + vector + message
	 *      (scheduled for target_frame from SETUP)
	 *   4. TEARDOWN: free slot when delivery completes (C=0)
	 *
	 * Per spec: "The first transmission of the Group message must
	 * be started within 128 Frames from the first transmission of
	 * the Short Instruction Vector." */

	/* TX temp group slot state */
	struct {
		int		state;		/* FLEX_TG_FREE/SETUP/DELIVERY */
		uint64_t	capcodes[FLEX_TEMP_GROUP_MAX_MEMBERS];
		int		count;		/* number of member capcodes */
		int		setups_sent;	/* SETUP instructions sent so far */
		uint32_t	target_frame;	/* frame for DELIVERY (f6-f0) */
		uint32_t	setup_abs;	/* absolute frame of first SETUP */
		flex_msg_t	*delivery_msg;	/* pointer to DELIVERY message in queue */
	} tx_temp[FLEX_TEMP_ADDR_SLOTS];	/* 16 slots (shared across phases for TX) */


	/* baseband LPF state */
	iir_filter_t		lpf;			/* IIR biquad lowpass */
	double			lpf_coeffs[64];		/* (unused, reserved) */
	double			lpf_history[64];	/* (unused, reserved) */
	int			lpf_taps;		/* (unused, reserved) */
	int			lpf_pos;		/* (unused, reserved) */

	/* wav-test mode: exit after TX completes */
	int			wav_test_mode;
	/* --oneshot, --wav-test: quit when the one-shot transmission is done */
	int			quit_after_tx;

	/* POCSAG mixing */
	int			pocsag_mix_enabled;
	uint8_t			pocsag_frame_slots[128]; /* 1 = POCSAG, 0 = FLEX */

	/* BCH(31,21) decode statistics — accumulated per frame across
	 * all BCH-protected fields (S1 A-code, FIW, data words).
	 * Reset at each new S1 sync detection. */
	struct {
		unsigned int	clean;		/* syndrome=0, no correction needed */
		unsigned int	corrected;	/* 1-2 bit errors, corrected by BCH */
		unsigned int	uncorrectable;	/* >2 bit errors, BCH failed */
		unsigned int	total;		/* total codewords processed */
	} bch_stats;

	/* RX state — standard-compliant FLEX decoder (ARIB STD-43A) */
	struct {
		int		enabled;
		int		afc_initialized;	/* 1 after AFC setup on first audio */
		struct fm_demod	*fm_demod;		/* cached pointer to FM demodulator (any backend) */

		/* PLL-based symbol timing recovery (per multimon-ng buildSymbol) */
		int		sample_freq;		/* audio sample rate (e.g. 48000) */
		int64_t		pll_phase;		/* phase accumulator */
		int		pll_locked;		/* 1 = locked to signal */
		double		pll_zero;		/* DC offset estimate */
		int		dc_held;		/* pll_zero is sync 1's fit: held to the frame end */
		double		dc_dev;			/* sync 1's fitted deviation (guard of the refits) */
		uint32_t	fiw_corrected;		/* the FIW as BCH corrected it (DC refit) */
		/* AFC (as SDRangel's radio paging demodulator): the levels are
		 * fitted by least squares to the known sync 1 (A, B, inv.A, 80
		 * symbols); the carrier offset found moves the channel's
		 * demodulator (sender_set_rx_trim()), so its filter stays on the
		 * signal. */
		double		sym_raw;		/* the last symbol's value (DC included) */
		afc_t		afc;			/* libmobile/afc.c, symbol history in step with the sync register */
		double		pll_envelope;		/* signal envelope estimate */
		double		pll_envelope_sum;	/* running sum for envelope */
		int		pll_envelope_count;	/* sample count for envelope */
		/* Positive/negative level tracking (from S1 sync) for
		 * asymmetry-aware normalization (EQUiSat technique) */
		double		pll_pos_sum;		/* sum of positive samples during S1 */
		int		pll_pos_count;		/* count of positive samples */
		double		pll_neg_sum;		/* sum of negative samples during S1 */
		int		pll_neg_count;		/* count of negative samples */
		double		pll_pos_level;		/* average positive level */
		double		pll_neg_level;		/* average negative level (negative value) */
		double		pll_last_sample;	/* previous sample for zero-crossing */
		int		pll_symcount[4];	/* symbol vote counters per period */
		/* Integrate-and-dump accumulator (center 50% of symbol period).
		 * More robust than per-sample voting for the inner 4FSK level
		 * decision (bit_b) because it averages out noise.  The mean
		 * sample value is thresholded to produce an alternate symbol
		 * that feeds alt_phase[] buffers.  During BCH decode, if the
		 * primary (majority-vote) word fails but the I&D alt succeeds,
		 * the alt word is substituted. */
		double		pll_iad_sum;		/* sample sum for I&D */
		int		pll_iad_n;		/* sample count for I&D */
		/* Per-frame diagnostics (DATA state) */
		int		data_sym_count[4];	/* symbol counts per level */
		double		data_sym_sum[4];	/* sample value sums per level */
		double		data_sym_sum2[4];	/* sample value squared sums (for stddev) */
		double		data_dc_sum;		/* running sum of samples */
		int		data_dc_count;		/* sample count */
		/* Per-bit margin tracking */
		int		data_bita_close;	/* symbols where bit_a vote was close */
		int		data_bitb_close;	/* symbols where bit_b vote was close */
		int		data_sym_total;		/* total decided symbols in DATA */
		/* Current symbol's per-bit low-confidence flags (set by
		 * demodulator, consumed by flex_rx_read_data) */
		int		sym_bita_low;		/* 1 = bit_a had close vote */
		int		sym_bitb_low;		/* 1 = bit_b had close vote */
		int		pll_nonconsec;		/* non-consecutive zero crossings */
		int		pll_timeout;		/* timeout counter */
		uint64_t	pll_sample_count;	/* total samples processed */
		uint64_t	pll_symbol_count;	/* total symbols produced */
		uint64_t	pll_lock_buf;		/* lock pattern shift register */

		/* Demodulator state */
		int		baud;			/* current symbol rate in baud (not bps) */
		int		polarity;		/* 0 = normal, 1 = inverted */

		/* State machine */
		int		rx_state;		/* RX_STATE_SYNC1..DATA */

		/* Sync detection — 128-bit shift register for full S1.
		 * S1 = BS1(32) + A(32) + B(16) + inv.A(32) = 112 bits.
		 * sync_buf_hi:sync_buf_lo form a single 128-bit register,
		 * shifted left 1 bit per symbol during SYNC1 and the first
		 * 16 symbols of FIW (to capture the full inv.A tail).
		 * Sync fires at bit 96 (after BS1+A+B+inv.A_upper16) when
		 * the marker appears in sync_buf_lo.  After 16 more shifts,
		 * the full inv.A is available for combined error correction. */
		uint64_t	sync_buf_hi;		/* upper 64 bits of 128-bit shift register */
		uint64_t	sync_buf_lo;		/* lower 64 bits (marker detection here) */
		uint32_t	sync_a_code;		/* A code extracted at sync detection */
		int		sync_baud;		/* symbol rate from sync (baud, not bps) */
		int		sync_levels;		/* 2=2FSK (1 bit/sym), 4=4FSK (2 bits/sym) */
		int		reflex;			/* 1 = ReFLEX sync detected (stub) */

		/* S1 tail state — 16 symbols after sync detection to
		 * complete inv.A reception.  Register keeps shifting. */
		int		s1_tail_count;		/* symbol counter (0..16) */

		/* FIW state (always 1600/2FSK, 1 bit per symbol) */
		int		fiw_count;		/* bit counter in FIW state (0..32) */
		uint32_t	fiw_rawdata;		/* accumulated FIW bits (32-bit codeword) */

		/* FIW decode result (Spec Section 3.6, Fig. 3.6-1) */
		uint32_t	fiw_cycle;
		uint32_t	fiw_frame;
		uint32_t	fiw_roaming;		/* n: 1=roaming allowed */
		uint32_t	fiw_repeat;		/* r: 1=multiple transmission active */
		uint32_t	fiw_traffic;		/* t3-t0: depends on r value */

		/* Multiple transmission state (Spec Section 3.4.2).
		 *
		 * When r=1, [t1,t0] encode the number of transmissions:
		 *   01=2x, 10=3x, 11=4x, 00=reserved.
		 * And [t3,t2] encode the TD Collapse cycle override:
		 *   00=use System Collapse, 01=value 6, 10=value 7, 11=value 5.
		 *
		 * When r=0, the number of transmissions is 1x and [t3-t0]
		 * are Low Traffic Flags per phase (Section 3.6).
		 *
		 * A Frame is divided into N subframes (N = num_transmissions).
		 * Subframe word counts: 2x=44, 3x=29(+1 extra), 4x=22.
		 * Each subframe is transmitted at a repeat interval equal
		 * to the System Collapse cycle (2^m frames). */
		int		fiw_num_transmissions;	/* 1, 2, 3, or 4 */
		int		fiw_td_collapse;	/* -1=use system, else 5/6/7 */

		/* S2 state — evidence-based timing correction.
		 * We scan the full S2 window + 2 symbols, recording where
		 * C and inv.C are found.  At the end, we combine both
		 * positions to decide whether to correct the data boundary.
		 * Correction is applied only when evidence is strong and
		 * the offset is within ±2 symbols of nominal. */
		int		sync2_count;		/* S2 symbol counter */
		uint16_t	sync2_shiftreg;		/* 16-bit shift register for C pattern */
		int		sync2_c_found;		/* 1 = C (first half) detected */
		int		sync2_c_pos;		/* symbol position where C was found */
		int		sync2_c_errs;		/* bit errors in C match */
		int		sync2_cinv_found;	/* 1 = inv.C (second half) detected */
		int		sync2_cinv_pos;		/* symbol position where inv.C was found */
		int		sync2_cinv_errs;	/* bit errors in inv.C match */
		unsigned char	sync2_sym_buf[4];	/* symbols from [nominal-2 .. nominal+2) */
		int		sync2_sym_buf_count;	/* symbols buffered */
		int		sync2_sym_buf_start;	/* symbol index of first buffered sym */

		/* Data state */
		int		data_count;		/* data symbol counter */
		/* after a frame the AFC (trim, narrow filter) is held for the
		 * next one; released when no sync came in this many samples */
		int		afc_hold;
		long		afc_hold_left;

		/* Per-phase channel data.
		 * Each phase is an independent channel with 88 words
		 * and per-word BCH status. */
		flex_phase_data_t phase[FLEX_MAX_PHASES];
		/* Alternate phase buffers from integrate-and-dump slicer.
		 * Populated in parallel with phase[] using the I&D symbol
		 * decision.  During BCH decode, words that fail in phase[]
		 * but succeed in alt_phase[] are substituted (dual-slicer
		 * merge).  This improves decode rate by 10-20% on noisy
		 * signals, especially for the inner 4FSK levels. */
		flex_phase_data_t alt_phase[FLEX_MAX_PHASES];
		int		phase_toggle;		/* alternates 0/1 at 3200 baud */
		int		data_bit_counter;	/* de-interleave index counter */

		/* Per-phase temporary group tracking.
		 *
		 * Temporary addresses (0x1F7800–0x1F780F) are 16 group slots.
		 * The system assigns pagers to a temp group in three phases:
		 *
		 * 1) SETUP: Each pager's individual address + short instruction
		 *    vector is transmitted.  The instruction tells the pager:
		 *    "listen on temp slot a3-a0 in frame f6-f0."
		 *    Multiple pagers receiving the same slot+frame = same group.
		 *    Standard: "the address and Short Instruction Vector for
		 *    each pager are transmitted first."
		 *
		 * 2) DELIVERY: In the designated frame, the temp address slot
		 *    appears with a vector + message.  All assigned pagers
		 *    receive it.
		 *    Standard: "Then all the pagers within the same group
		 *    receive the Temporary Address with vector and message
		 *    in the Frame designated by the Short Instruction Vector."
		 *    Standard: "The Temporary Address is valid until the Group
		 *    message ends. It is also possible to break down Group
		 *    messages which stretch over several Frames."
		 *    Standard: "All dynamic group messages using temporary
		 *    addresses are considered to be fragmented regardless of
		 *    message length."
		 *
		 * 3) TEARDOWN: Automatic — no explicit remove.
		 *    Standard: "When the complete message is built, the pager
		 *    automatically returns to normal operation."
		 *    Standard: "In cases when the Temporary Address is not
		 *    detected within the designated Frame, the pager must
		 *    automatically return to normal operation immediately."
		 *    Standard: "The first transmission of the Group message
		 *    must be started within 128 Frames from the first
		 *    transmission of the Short Instruction Vector."
		 *
		 * Assignments persist across frames until:
		 *   a) The group message completes (C=0 in alpha header, or
		 *      non-fragmented message type like tone/numeric), OR
		 *   b) 128 frames elapse without delivery (timeout, ~2 minutes).
		 *
		 * Slots are shared across all phases — SETUP instructions
		 * from any phase accumulate members into the same slot.
		 * The DELIVERY is sent once in one phase (determined by the
		 * temporary address capcode), and all members receive it
		 * regardless of which phase their SETUP appeared in.
		 * Each slot can have up to FLEX_TEMP_GROUP_MAX_MEMBERS
		 * capcodes assigned. */
		struct {
			uint64_t	capcodes[FLEX_TEMP_GROUP_MAX_MEMBERS];
			uint32_t	target_frame;	/* f6-f0 from instruction */
			uint32_t	setup_frame;	/* frame number where SETUP was observed */
			uint32_t	setup_cycle;	/* cycle number where SETUP was observed */
			int		count;		/* number of capcodes assigned */
			int		active;		/* 1 = assignment active, 0 = empty */
		} temp_addr_map[FLEX_RX_POLARITIES][FLEX_TEMP_ADDR_SLOTS];

		/* BIW state -- track SSID/coverage/timezone/date/time across frames.
		 * Log at NOTICE level when values change, DEBUG when repeated.
		 *
		 * Consistency voting: each time component uses validation
		 * before being promoted to "confirmed" (seen_*) state.
		 * - Time: FIW cross-check + 3 consecutive forward-ticking.
		 * - Date: calendar validation + history ring majority vote.
		 * - Timezone: esec FIW sanity gate + history ring identical match.
		 */
#define FLEX_VOTE_THRESHOLD	3
#define FLEX_VOTE_RING		8
		struct {
			uint32_t	local_id;
			uint32_t	coverage;
			uint32_t	country;
			uint32_t	tmf;
			int		seen;		/* 1 = at least one SSID1 received */
			int		seen_ssid2;	/* 1 = at least one SSID2 received */
			/* Date (type 001) -- confirmed */
			int		date_year;	/* decoded year (with equiv mapping) */
			uint32_t	date_month;
			uint32_t	date_day;
			int		seen_date;
			/* Time (type 010) -- confirmed */
			uint32_t	time_hour;
			uint32_t	time_minute;
			uint32_t	time_second;	/* raw 3-bit value (0-7, x7.5s) */
			int		seen_time;
			/* SysInfo timezone (type 101, A=0100/0101) -- confirmed */
			uint32_t	timezone_zone;	/* 5-bit zone code (Z4-Z0) */
			int		timezone_offset_min; /* UTC offset in minutes */
			int		timezone_dst;	/* L0: 0=DST, 1=standard time */
			uint32_t	timezone_extsec; /* S5-S3: extended seconds (0-7,
						  * 1/64 min = 0.9375s steps) */
			int		seen_timezone;
			/* SysInfo system message (type 101, A=0000~0011) */
			int		sysmsg_a_type;	/* -1=none, 0-3=A-type */

			/* --- Voting state for time --- */
			int		vote_time_count;
			uint32_t	vote_time_hour;
			uint32_t	vote_time_min;
			uint32_t	vote_time_sec;

			/* --- Date history ring --- */
			int		date_ring_count;
			int		date_ring_idx;
			int		date_ring_year[FLEX_VOTE_RING];
			uint32_t	date_ring_month[FLEX_VOTE_RING];
			uint32_t	date_ring_day[FLEX_VOTE_RING];

			/* --- Timezone history ring --- */
			int		tz_ring_count;
			int		tz_ring_idx;
			uint32_t	tz_ring_zone[FLEX_VOTE_RING];
			int		tz_ring_dst[FLEX_VOTE_RING];
			uint32_t	tz_ring_esec[FLEX_VOTE_RING];

			/* --- Time mode detection (standard vs direct) ---
			 * Standard: TIME constant for entire cycle.
			 * Direct: TIME changes every 4 frames (second ticks).
			 * Detect by comparing TIME across frames >= 4 apart
			 * in the same cycle. */
			int		tmode_detected;	/* -1=unknown, 0=standard, 1=direct */
			int		tmode_votes_std;
			int		tmode_votes_dir;
			uint32_t	tmode_last_min;
			uint32_t	tmode_last_sec;
			uint32_t	tmode_last_frame;
			uint32_t	tmode_last_cycle;
			int		tmode_last_valid;

			/* Last printed flextime line (suppress duplicates) */
			char		flextime_last[80];
		} biw[FLEX_RX_POLARITIES];

		/* Fragment reassembly state.
		 *
		 * Tracks in-progress fragmented messages per capcode.
		 * A fragment stream is identified by capcode + message number (N).
		 * Fragments arrive with C=1 (continued) until the final C=0.
		 * F cycles through modulo-3 sequence: 11,00,01,10,00,01,10,...
		 *
		 * Per spec: "The transmission interval between each fragment
		 * must be 32 Frames (equivalent to 1 minute) or less."
		 * We use a 64-frame timeout (generous) to expire stale entries. */
#define FLEX_REASM_SLOTS	16	/* max concurrent reassembly streams */
#define FLEX_REASM_MAX_LEN	4096	/* max reassembled message length */
#define FLEX_REASM_TIMEOUT	64	/* frames before expiry */
		struct {
			uint64_t	capcode;
			int		msg_num;	/* N field (0-63) */
			int		r_flag;		/* R field from initial fragment */
			int		expected_f;	/* next expected F value */
			int		msg_type;	/* FLEX_VECTOR_TYPE_ALPHA or _HEX_BINARY */
			int		blocking;	/* HEX/Binary B field from initial frag */
			int		display_rtl;	/* D: Display direction from initial frag */
			int		header_msg;	/* H: Header message flag from initial frag */
			int		status_info;	/* I: Status info field from initial frag */
			int		secure_subtype;	/* t1t0 value from secure message header
						 * (-1 = not a secure message) */
			/* HEX/Binary data bits of all fragments of the message
			 * end to end: 0, 1, or -1 for a bit of a lost word
			 * (STD-43A 3.10.1.2). */
			int8_t		bits[FLEX_REASM_MAX_LEN * 4];
			int		nbits;		/* data bits in bits[] */
			int		k_state;	/* K of all fragments: 0 OK, 1 FAIL, 2 incomplete */
			int		gap;		/* 1 = a fragment was missed */
			int		frag_count;	/* fragments received */
			int		mail_drop;	/* M of the first fragment */
			int		rsv_s;		/* s3-s0 of the first fragment */
			uint32_t	rx_sig;		/* signature from first fragment */
			uint32_t	sig_sum;	/* accumulated signature sum */
			int		sig_valid;	/* 1 = all fragments had clean/corrected words */
			char		word_status[256]; /* per-word BCH status across fragments */
			int		ws_len;		/* length of word_status */
			char		buf[FLEX_REASM_MAX_LEN];
			int		len;		/* bytes accumulated */
			uint32_t	last_frame;	/* frame number of last fragment */
			uint32_t	last_cycle;	/* cycle number of last fragment */
			int		active;		/* 1 = in progress */
		} reasm[FLEX_RX_POLARITIES][FLEX_REASM_SLOTS];

		/* Subframe combining state (Req 15-16).
		 * Per-phase storage for word-level results across repeated subframes.
		 * Only active when fiw_num_transmissions > 1.
		 * Key: (cycle, frame%repeat_interval, phase, collapse parameters).
		 * No message awareness — all 88 words benefit regardless of capcode. */
		flex_rx_subframe_store_t subframe_store[FLEX_RX_POLARITIES][FLEX_MAX_PHASES];

		/* Message history for retransmission detection (Req 17-18).
		 * Stores recently decoded messages keyed by (capcode, N, vec_type, phase)
		 * with validation fields (word_count, frag_count, is_long, blocking)
		 * for duplicate suppression and cross-retransmission word recovery.
		 * This is a separate structure from the subframe_store — it operates
		 * at the message layer after parsing, not at the frame/physical layer. */
		flex_rx_msg_entry_t msg_history[FLEX_RX_POLARITIES][FLEX_RX_MSG_HISTORY_MAX];
		flex_rx_msg_entry_t *msg_history_match;	/* the stored copy found by the last retransmission check */
		/* Last message number with R=1 of each address (STD-43A 3.10.1.3 N
		 * and R): numbers skipped tell missed messages */
		flex_rx_seq_entry_t msg_sequence[FLEX_RX_POLARITIES][FLEX_RX_SEQ_MAX];
	} rx;
} flex_t;

/* Instance lifecycle */
extern double flex_afc_range;	/* --afc-range (Hz), 0 = off */
extern int flex_rx_tone_only;	/* --rx-tone-only: print tone-only pages */

int flex_create(const char *kanal, double frequency, const char *device, int use_sdr,
		int samplerate, double rx_gain, double tx_gain, int tx, int rx,
		double deviation, double polarity, enum flex_msg_type msg_type,
		const char *message, uint64_t scan_from, uint64_t scan_to,
		const char *write_rx_wave, const char *write_tx_wave,
		const char *read_rx_wave, const char *read_tx_wave, int loopback);
void flex_destroy(sender_t *sender);

/* Message queue management */
flex_msg_t *flex_msg_create(flex_t *flex, uint64_t capcode,
			    enum flex_msg_type msg_type,
			    const char *data, int data_length);
void flex_msg_destroy(flex_msg_t *msg);
/* Set the polarity of a queued message: its count moves to that polarity (the polarity of the frames follows the counts) */
void flex_msg_set_polarity(flex_msg_t *msg, double polarity);

/* ERS (Emergency Re-Synchronization) trigger.
 * Polarity is irrelevant for ERS — the BS+Ar+BS_inv+Ar_inv cycle
 * structure ensures pagers of either polarity detect the re-sync. */
void flex_trigger_ers(flex_t *flex);

/* Frame buffer management */
int flex_get_next_frame(flex_t *flex);

/* Scan and loopback support */
int flex_scan_or_loopback(flex_t *flex);

/* Utility */
const char *flex_msg_type_name(enum flex_msg_type type);
const char *flex_number_valid(const char *number);

/* TX Temporary Group (§3.8.2.3) */
int flex_tempgroup_enqueue(flex_t *flex, const uint64_t *capcodes,
			   const int *collapses, int count,
			   enum flex_msg_type msg_type, const char *data,
			   int data_length, int speed, int modulation_type,
			   double polarity, int priority, int phase,
			   int mail_drop, char *why, size_t why_len);
void flex_tempgroup_tick(flex_t *flex, uint32_t abs_frame);

/* Dump the current scheduler queue and next-decision state to stderr.
 * Called from SIGUSR1 handler in main.c. */
void flex_dump_scheduler(flex_t *flex);

/* The options of a message */
typedef struct flex_page_opts {
	int		speed, modulation_type;	/* speed 0: not valid */
	double		polarity;
	int		priority;
	const struct pager_charset *charset;	/* NULL: not valid */
	int		kanji;
	int		is_temp_group;
	char		source_id[64];
	int		phase;			/* 0-3: A-D, -1: of the capcode */
	int		blocking_length;	/* bits of a character, 0: 16 */
	int		hex_display_rtl, hex_header_msg, hex_status_info;
	int		mail_drop;
	int		secure_encoding;	/* FLEX_SEC_ENC_*, -1: not valid */
	int		secure_subtype;
	int		numbered_msgnum;	/* 0-63, -1: the next one */
	int		numbered_r;		/* R flag, -1: 1 */
	int		chan_setup;		/* -1: not changed */
	int		retransmit;		/* transmissions after the first one */
	int		retransmit_interval;	/* frames */
	int		send_delay;		/* frames */
	int		short_msg_type;		/* FLEX_SMSG_TYPE_* */
	int		short_msg_source, short_msg_number;
	int		short_msg_r;		/* -1: not given */
	int		instr_type;		/* FLEX_INSTR_TYPE_*, -1: the text is the number of the instruction */
	int		instr_slot, instr_frame;
} flex_page_opts_t;

const char *flex_mod_name(int mod_type);
const char *flex_phase_name(int phase);
/* FLEX_MSG_TYPE_AUTO also for a name that is not known */
enum flex_msg_type flex_parse_msg_type(const char *s);

/* A name of the Kanji codepage */
int flex_kanji_key(const char *key);

/* The options of the program */
void flex_page_defaults(flex_page_opts_t *o);

/* Put a message for a capcode, or for a temporary group of several, into the queue. Its number, or -errno with the reason in why */
int flex_page(const char *to, const char *type, const flex_page_opts_t *opts, const char *text, int len, char *why, size_t why_len);
int flex_page_group(const char *members, const char *type, const flex_page_opts_t *opts, const char *text, int len, char *why, size_t why_len);
/* A system message (STD-43A 3.8.2.4): to = the last 4 bits of the Operator Messaging Address, method 'a', 'b' or 'c' */
int flex_page_system(int to, enum flex_msg_type type, char method, const char *text, int len, char *why, size_t why_len);

/* The fragment of a message that has its state: the first one, or NULL when that is sent and gone; another message itself */
const flex_msg_t *flex_msg_state(const flex_msg_t *msg);
/* A part of the message is on the air, and the others follow */
int flex_msg_under_way(const flex_msg_t *msg);
void flex_msg_cancel(flex_msg_t *msg);

extern const pages_ops_t flex_pages;

#endif /* FLEX_H */
