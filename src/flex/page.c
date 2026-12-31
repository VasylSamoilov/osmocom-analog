/* FLEX messages: the pager, type, text and options of one checked, and put into the queue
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

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <ctype.h>
#include <string.h>
#include <strings.h>
#include <inttypes.h>
#include <errno.h>
#include <osmocom/core/utils.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libpagercharset/pager_charset.h"
#include "flex.h"
#include "scheduler.h"
#include "frame.h"

/* The text of a message in its codepage: an alphanumeric message (a secure
 * message of 7-bit characters) as the codes of the codepage; with Kanji an
 * alphanumeric message as a HEX/binary message of 16-bit Shift JIS
 * characters (B = 0000), left to right.  The buffer holds 4 hex digits a
 * byte of the text.  Returns -1 if a character has no code. */
static int encode_text(const struct pager_charset *cs, int kanji, enum flex_msg_type *mtype,
		       int secure_alpha, char *buf, int buf_size, int *len,
		       int *blocking, int *display_rtl, char *why, size_t why_len)
{
	if (*len <= 0)
		return 0;

	if (kanji && *mtype == FLEX_MSG_TYPE_ALPHA) {
		char hex[buf_size];
		const char *error = NULL;
		int n = pager_kanji_encode(buf, *len, 16, hex, buf_size, &error);

		if (n < 0) {
			snprintf(why, why_len, "message refused: %s", error ? error : "Kanji");
			return -1;
		}
		memcpy(buf, hex, n + 1);
		*len = n;
		*mtype = FLEX_MSG_TYPE_HEX;
		*blocking = 0;
		*display_rtl = 0;
		return 0;
	}

	if (*mtype == FLEX_MSG_TYPE_ALPHA || (*mtype == FLEX_MSG_TYPE_SECURE && secure_alpha)) {
		uint8_t codes[*len + 1];
		const char *bad = NULL;
		int n = pager_charset_encode_text(cs, buf, *len, codes, sizeof(codes), &bad);

		if (n < 0) {
			snprintf(why, why_len, "message refused: character at '%.8s' has no code in codepage %s-%s-%s",
			     bad ? bad : "", cs->vendor, cs->model, cs->charset);
			return -1;
		}
		memcpy(buf, codes, n);
		buf[n] = '\0';
		*len = n;
	}
	return 0;
}

const char *flex_mod_name(int mod_type)
{
	return (mod_type == FLEX_MOD_4FSK) ? "4fsk" : "2fsk";
}

const char *flex_phase_name(int phase)
{
	static const char *names[] = { "A", "B", "C", "D" };
	if (phase < 0) return "auto";
	if (phase >= 0 && phase <= 3) return names[phase];
	return "?";
}

/*
 * ARIB STD-43A Appendix A Extended CAPCODE parser.
 *
 * CAPCODE is the unified notation for FLEX pager addressing that bundles
 * the numeric address with frame/phase/collapse metadata and pager type
 * information into a single string.
 *
 * Formats (Appendix A Section 1):
 *
 *   Plain numeric:
 *     1234567              — 7-digit short address (1 to 1,933,312)
 *     123456789            — 9-digit long address  (2,101,249 to 4,297,068,542)
 *
 *   With alpha prefix (standard or non-standard rule):
 *     [b]<alpha><digits>   — alpha prefix encodes pager type + phase rule
 *
 *   Form 1: fffbU1234567   — frame(fff) + collapse(b) + alpha + 7-digit short
 *   Form 2: U1234567       — alpha + 7-digit short (frame/collapse from system)
 *   Form 3: bA1234567      — collapse(b) + alpha + 7-digit short
 *   Form 4: A1234567       — alpha + 7-digit short
 *   (Same patterns with 9-digit for long addresses, 10-digit for extended)
 *
 * Alpha prefix meanings (Section 4):
 *   Standard rule (frame/phase embedded in address digits):
 *     A = Single Phase, subtract 0 (1st address)
 *     B = Single Phase, subtract 1 (2nd address)
 *     C = Single Phase, subtract 2 (3rd address)
 *     D = Single Phase, subtract 3 (4th address)
 *     E = Any Phase, subtract 0
 *     F = Any Phase, subtract 1
 *     G = Any Phase, subtract 2
 *     H = Any Phase, subtract 3
 *     I = All Phase, subtract 0
 *     J = All Phase, subtract 1
 *     K = All Phase, subtract 2
 *     L = All Phase, subtract 3
 *
 *   Non-standard (frame/phase NOT embedded, explicit assignment):
 *     U = Single Phase, Phase 0 (A)
 *     V = Single Phase, Phase 1 (B)
 *     W = Single Phase, Phase 2 (C)
 *     X = Single Phase, Phase 3 (D)
 *     Y = Any Phase
 *     Z = All Phase
 *
 *   2nd alpha (roaming capability, prepended as P/Q/R/S):
 *     P = no Frame Offset, no TMF
 *     Q = no Frame Offset, TMF capable
 *     R = Frame Offset capable, no TMF
 *     S = Frame Offset + TMF capable
 *
 * Collapse cycle 'b' (0-7):
 *   Pager wakes every 2^b frames.
 *   b=0: every frame, b=1: every 2, ..., b=7: every 128 frames.
 *
 * Frame/phase extraction (Section 3, standard rule A-L):
 *   phase = (address / 4) mod 4       → 0=A, 1=B, 2=C, 3=D
 *   frame = (address / 16) mod 128    → 0-127
 *
 * This function parses the string, extracts the numeric capcode,
 * and optionally populates metadata (collapse, phase override, etc.)
 * for human-readable logging.  The numeric capcode is what gets
 * passed to the encoder — the alpha prefix is informational.
 *
 * Returns 0 on success, -1 on parse error.
 */

/* Parsed CAPCODE metadata for logging */
typedef struct capcode_parsed {
	uint64_t	capcode;	/* numeric address for encoder */
	int		has_alpha;	/* 1 if alpha prefix was present */
	char		alpha;		/* primary alpha char (A-Z) */
	int		has_roaming;	/* 1 if 2nd alpha (P/Q/R/S) present */
	char		roaming;	/* 2nd alpha char */
	int		has_collapse;	/* 1 if collapse digit present */
	int		collapse;	/* collapse value 0-7 */
	int		has_frame;	/* 1 if fff prefix present */
	int		frame;		/* explicit frame 0-127 */
	/* Derived from standard rule (A-L) + numeric address */
	int		std_rule;	/* 1 if alpha is A-L (standard rule) */
	int		computed_phase;	/* phase from address: (addr/4)%4 */
	int		computed_frame;	/* frame from address: (addr/16)%128 */
	const char	*phase_type;	/* "Single", "Any", or "All" */
	int		subtract;	/* address offset (0-3) for multi-addr pagers */
} capcode_parsed_t;

/* Classify the alpha prefix per ARIB STD-43A Appendix A Section 4 */
static void classify_capcode_alpha(char alpha, const char **phase_type,
				   int *subtract, int *std_rule,
				   int *explicit_phase)
{
	*std_rule = 0;
	*explicit_phase = -1;
	*subtract = 0;

	switch (alpha) {
	/* Standard rule: frame/phase embedded in address */
	case 'A': *phase_type = "Single"; *subtract = 0; *std_rule = 1; break;
	case 'B': *phase_type = "Single"; *subtract = 1; *std_rule = 1; break;
	case 'C': *phase_type = "Single"; *subtract = 2; *std_rule = 1; break;
	case 'D': *phase_type = "Single"; *subtract = 3; *std_rule = 1; break;
	case 'E': *phase_type = "Any";    *subtract = 0; *std_rule = 1; break;
	case 'F': *phase_type = "Any";    *subtract = 1; *std_rule = 1; break;
	case 'G': *phase_type = "Any";    *subtract = 2; *std_rule = 1; break;
	case 'H': *phase_type = "Any";    *subtract = 3; *std_rule = 1; break;
	case 'I': *phase_type = "All";    *subtract = 0; *std_rule = 1; break;
	case 'J': *phase_type = "All";    *subtract = 1; *std_rule = 1; break;
	case 'K': *phase_type = "All";    *subtract = 2; *std_rule = 1; break;
	case 'L': *phase_type = "All";    *subtract = 3; *std_rule = 1; break;
	/* Non-standard: explicit phase assignment */
	case 'U': *phase_type = "Single"; *explicit_phase = 0; break;
	case 'V': *phase_type = "Single"; *explicit_phase = 1; break;
	case 'W': *phase_type = "Single"; *explicit_phase = 2; break;
	case 'X': *phase_type = "Single"; *explicit_phase = 3; break;
	case 'Y': *phase_type = "Any";    break;
	case 'Z': *phase_type = "All";    break;
	default:  *phase_type = "Unknown"; break;
	}
}

/* The part of an Extended CAPCODE before the letter of the address: a roaming letter P to S, up to 3 digits of the frame and one
 * of the collapse cycle, all optional */
static void parse_capcode_prefix(const char *str, int len, capcode_parsed_t *out)
{
	char digits[16];

	if (len <= 0 || len >= (int)sizeof(digits))
		return;
	if (strchr("PQRS", toupper((unsigned char)*str))) {
		out->has_roaming = 1;
		out->roaming = toupper((unsigned char)*str);
		str++;
		len--;
	}
	if (len == 0)
		return;

	if (str[len - 1] >= '0' && str[len - 1] <= '7') {
		out->has_collapse = 1;
		out->collapse = str[len - 1] - '0';
	}
	if (len == 1)
		return;
	memcpy(digits, str, len - 1);
	digits[len - 1] = '\0';
	out->frame = atoi(digits);
	out->has_frame = out->frame >= 0 && out->frame <= 127;
	if (!out->has_frame) {
		LOGP(DFLEX, LOGL_NOTICE, "CAPCODE: frame %d out of range (0-127), ignoring.\n", out->frame);
		out->frame = -1;
	}
}

static int parse_capcode_string(const char *str, capcode_parsed_t *out)
{
	const char *letter = NULL, *address, *c;
	int explicit_phase = -1;
	uint64_t first;
	char *end;

	memset(out, 0, sizeof(*out));
	out->collapse = -1;
	out->frame = -1;
	out->computed_phase = -1;
	out->computed_frame = -1;
	out->phase_type = "Unknown";

	if (!str || !*str)
		return -1;

	/* the last letter is the one before the address; a plain number has none */
	for (c = str; *c; c++) {
		if (isalpha((unsigned char)*c))
			letter = c;
	}
	address = letter ? letter + 1 : str;
	if (letter && strspn(address, "0123456789") != strlen(address))
		return -1;
	out->capcode = strtoull(address, &end, 10);
	if (*end != '\0')
		return -1;
	if (letter) {
		out->alpha = toupper((unsigned char)*letter);
		out->has_alpha = 1;
		classify_capcode_alpha(out->alpha, &out->phase_type, &out->subtract, &out->std_rule, &explicit_phase);
		parse_capcode_prefix(str, (int)(letter - str), out);
	}

	/* The addresses of a pager with several ones have the frame and phase of the first one */
	first = out->capcode;
	if (out->std_rule && out->subtract > 0 && first >= (uint64_t)out->subtract)
		first -= out->subtract;
	out->computed_frame = (int)((first / 16) % 128);
	out->computed_phase = (int)((first / 4) % 4);
	return 0;
}

/* Log human-readable Extended CAPCODE breakdown.
 * Called after successful parse to explain what the CAPCODE means. */
static void log_capcode_parsed(const capcode_parsed_t *cp, const char *raw_str)
{
	static const char *phase_names[] = { "A", "B", "C", "D" };
	static const char *roaming_desc[] = {
		[0] = "no FrameOffset, no TMF",		/* P */
		[1] = "no FrameOffset, TMF capable",	/* Q */
		[2] = "FrameOffset capable, no TMF",	/* R */
		[3] = "FrameOffset + TMF capable",	/* S */
	};

	if (!cp->has_alpha) {
		/* Plain numeric — just log computed frame/phase */
		LOGP(DFLEX, LOGL_INFO,
		     "CAPCODE: plain numeric %" PRIu64 " → frame=%d phase=%s (%s)\n",
		     cp->capcode,
		     cp->computed_frame,
		     (cp->computed_phase >= 0 && cp->computed_phase <= 3)
		       ? phase_names[cp->computed_phase] : "?",
		     flex_capcode_type_name(cp->capcode));
		return;
	}

	/* Extended CAPCODE — full breakdown */
	LOGP(DFLEX, LOGL_INFO,
	     "CAPCODE: parsed '%s' → address=%" PRIu64 " alpha=%c (%s Phase, subtract %d%s)\n",
	     raw_str, cp->capcode, cp->alpha,
	     cp->phase_type, cp->subtract,
	     cp->std_rule ? ", standard rule" : ", non-standard");

	if (cp->has_collapse)
		LOGP(DFLEX, LOGL_INFO,
		     "CAPCODE:   collapse=%d (wake every %d frames = %.1fs interval)\n",
		     cp->collapse, 1 << cp->collapse,
		     (1 << cp->collapse) * 1.875);

	if (cp->has_frame)
		LOGP(DFLEX, LOGL_INFO,
		     "CAPCODE:   explicit frame=%d (from CAPCODE prefix)\n",
		     cp->frame);

	if (cp->has_roaming) {
		int ri = cp->roaming - 'P'; /* P=0, Q=1, R=2, S=3 */
		LOGP(DFLEX, LOGL_INFO,
		     "CAPCODE:   roaming=%c (%s)\n",
		     cp->roaming,
		     (ri >= 0 && ri <= 3) ? roaming_desc[ri] : "unknown");
	}

	if (cp->std_rule) {
		LOGP(DFLEX, LOGL_INFO,
		     "CAPCODE:   standard rule → computed frame=%d phase=%s "
		     "(from address: frame=(%" PRIu64 "/16)%%128=%d, phase=(%" PRIu64 "/4)%%4=%d)\n",
		     cp->computed_frame,
		     (cp->computed_phase >= 0 && cp->computed_phase <= 3)
		       ? phase_names[cp->computed_phase] : "?",
		     cp->capcode, cp->computed_frame,
		     cp->capcode, cp->computed_phase);
	}

	LOGP(DFLEX, LOGL_INFO,
	     "CAPCODE:   address type: %s\n",
	     flex_capcode_type_name(cp->capcode));
}

/* Build a human-readable flags string like "[TGRP MAILDROP RETX]".
 * Returns pointer to static buffer. */
static const char *flex_flags_str(int is_temp_group,
				  int mail_drop, int secure_encoding,
				  int retransmit)
{
	static char buf[64];
	int pos = 0;

	buf[pos++] = '[';
	if (is_temp_group)   pos += sprintf(buf + pos, "TGRP ");
	if (mail_drop)       pos += sprintf(buf + pos, "MAILDROP ");
	if (secure_encoding) pos += sprintf(buf + pos, "SECBIN ");
	if (retransmit > 0)  pos += sprintf(buf + pos, "RETX ");
	/* trim trailing space */
	if (pos > 1 && buf[pos - 1] == ' ')
		pos--;
	buf[pos++] = ']';
	buf[pos] = '\0';
	return buf;
}

/* Log message payload: text preview for alpha/numeric, hex dump for hex type. */
static void flex_log_payload(enum flex_msg_type mtype,
			     const char *data, int len)
{
	if (len <= 0)
		return;

	if (mtype == FLEX_MSG_TYPE_HEX) {
		char hex_preview[1280]; /* 420 bytes * 3 chars + 1 */
		int i;
		for (i = 0; i < len && i < 420; i++)
			sprintf(hex_preview + i * 3, "%02X ", (unsigned char)data[i]);
		hex_preview[i * 3 - 1] = '\0';
		LOGP(DFLEX, LOGL_INFO,
		     "PAGE:   payload (hex): '%s'\n", hex_preview);
	} else {
		LOGP(DFLEX, LOGL_INFO,
		     "PAGE:   payload: '%.*s'\n", len, data);
	}
}

/* Log type-specific options for secure, numbered, and hex messages. */
static void flex_log_type_options(enum flex_msg_type mtype,
				  int secure_encoding, int secure_subtype,
				  int numbered_msgnum, int blocking_length,
				  int hex_display_rtl, int hex_header_msg,
				  int hex_status_info)
{
	switch (mtype) {
	case FLEX_MSG_TYPE_SECURE:
		LOGP(DFLEX, LOGL_INFO,
		     "PAGE:   secure options: sectype=%s sectag=%d\n",
		     secure_encoding ? "binary" : "alpha", secure_subtype);
		break;
	case FLEX_MSG_TYPE_NUMBERED_NUM:
	case FLEX_MSG_TYPE_NUMBERED_SPECIAL:
		LOGP(DFLEX, LOGL_INFO,
		     "PAGE:   numbered options: msgnum=%d\n",
		     numbered_msgnum);
		break;
	case FLEX_MSG_TYPE_HEX:
		LOGP(DFLEX, LOGL_INFO,
		     "PAGE:   hex options: blocking=%d display=%s header=%d statusinfo=%d\n",
		     blocking_length,
		     hex_display_rtl ? "rtl" : "ltr",
		     hex_header_msg,
		     hex_status_info);
		break;
	default:
		break;
	}
}

/* Parse message type string. Returns FLEX_MSG_TYPE_AUTO for unknown types. */
enum flex_msg_type flex_parse_msg_type(const char *s)
{
	if (!strcasecmp(s, "auto") || !strcmp(s, "0"))
		return FLEX_MSG_TYPE_AUTO;
	if (!strcasecmp(s, "tone") || !strcmp(s, "1"))
		return FLEX_MSG_TYPE_TONE;
	if (!strcasecmp(s, "numeric") || !strcasecmp(s, "num") || !strcmp(s, "2"))
		return FLEX_MSG_TYPE_NUMERIC;
	if (!strcasecmp(s, "alpha") || !strcasecmp(s, "alphanumeric") || !strcmp(s, "3"))
		return FLEX_MSG_TYPE_ALPHA;
	if (!strcasecmp(s, "hex") || !strcasecmp(s, "binary") || !strcmp(s, "4"))
		return FLEX_MSG_TYPE_HEX;
	if (!strcasecmp(s, "instruction") || !strcasecmp(s, "instr") || !strcmp(s, "5"))
		return FLEX_MSG_TYPE_INSTRUCTION;
	if (!strcasecmp(s, "short") || !strcmp(s, "6"))
		return FLEX_MSG_TYPE_SHORT;
	if (!strcasecmp(s, "secure") || !strcasecmp(s, "sec") || !strcmp(s, "7"))
		return FLEX_MSG_TYPE_SECURE;
	if (!strcasecmp(s, "special") || !strcasecmp(s, "snum") || !strcasecmp(s, "special_num") || !strcmp(s, "8"))
		return FLEX_MSG_TYPE_SPECIAL_NUM;
	if (!strcasecmp(s, "nnumeric") || !strcasecmp(s, "nnum") || !strcasecmp(s, "numbered_num") || !strcmp(s, "9"))
		return FLEX_MSG_TYPE_NUMBERED_NUM;
	if (!strcasecmp(s, "nspecial") || !strcasecmp(s, "nsnum") || !strcasecmp(s, "numbered_special") || !strcmp(s, "10"))
		return FLEX_MSG_TYPE_NUMBERED_SPECIAL;
	return FLEX_MSG_TYPE_AUTO; /* unknown */
}

/* The phase of the alpha of a capcode with a phase of its own (U to X), or -1 */
static int capcode_phase(const capcode_parsed_t *cp)
{
	if (cp->has_alpha && cp->alpha >= 'U' && cp->alpha <= 'X')
		return cp->alpha - 'U';
	return -1;
}

/* The type and the text of a message as they are sent. 0, or -errno with the reason in why */
static int prepare_text(const char *type, const flex_page_opts_t *opts, enum flex_msg_type *mtype, char *buf, int size, int *len,
			int *blocking, int *display_rtl, char *why, size_t why_len)
{
	if (!opts->charset || !opts->speed || opts->secure_encoding == -1) {
		snprintf(why, why_len, "an option is not valid");
		return -EINVAL;
	}
	*mtype = flex_parse_msg_type(type);
	if (*mtype == FLEX_MSG_TYPE_AUTO && strcasecmp(type, "auto") && strcmp(type, "0")) {
		snprintf(why, why_len, "invalid type '%s'. Use auto/tone/numeric/alpha/hex/instruction/short/secure/special/nnumeric/nspecial", type);
		return -EINVAL;
	}
	if (*mtype == FLEX_MSG_TYPE_AUTO)
		*mtype = *len ? flex_detect_msg_type(buf, *len) : FLEX_MSG_TYPE_TONE;
	if (encode_text(opts->charset, opts->kanji, mtype, opts->secure_encoding == 0, buf, size, len, blocking, display_rtl, why, why_len) < 0)
		return -EINVAL;
	return 0;
}

/* A transmitter locked to a speed or a polarity sends nothing else */
static int check_fixed_mode(const flex_t *flex, const flex_page_opts_t *opts, char *why, size_t why_len)
{
	if (flex->fixed_speed != -1 && (opts->speed != flex->fixed_speed || opts->modulation_type != flex->fixed_mod_type)) {
		snprintf(why, why_len, "fixed-mode: speed locked to %d/%s, discarding message with speed=%d/%s",
			 flex->fixed_speed, flex_mod_name(flex->fixed_mod_type), opts->speed, flex_mod_name(opts->modulation_type));
		return -EINVAL;
	}
	if (flex->fixed_polarity != 0.0 && opts->polarity != flex->fixed_polarity) {
		snprintf(why, why_len, "fixed-mode: polarity locked to %s, rejecting message with polarity=%s",
			 (flex->fixed_polarity < 0) ? "inverted" : "normal", (opts->polarity < 0) ? "inverted" : "normal");
		return -EINVAL;
	}
	return 0;
}

/* The data of a System Event Notification from the names of its flags (STD-43A 3.9.6) */
static uint32_t system_event_flags(const char *text)
{
	static const struct { const char *name; uint32_t flag; } flags[] = {
		{ "SSID_TMF", FLEX_SYSEVENT_FLAG_SSID_TMF },
		{ "NID_TMF", FLEX_SYSEVENT_FLAG_NID_TMF },
		{ "CHAN_SETUP", FLEX_SYSEVENT_FLAG_CHAN_SETUP },
		{ "NID_FREQ", FLEX_SYSEVENT_FLAG_NID_FREQ },
		{ "SSID_FREQ", FLEX_SYSEVENT_FLAG_SSID_FREQ },
	};
	char names[256], *name, *rest;
	uint32_t value = 0;
	size_t i;

	snprintf(names, sizeof(names), "%s", text);
	for (name = strtok_r(names, " ", &rest); name; name = strtok_r(NULL, " ", &rest)) {
		for (i = 0; i < ARRAY_SIZE(flags) && strcasecmp(name, flags[i].name); i++)
			;
		if (i < ARRAY_SIZE(flags))
			value |= flags[i].flag;
		else
			LOGP(DFLEX, LOGL_NOTICE, "PAGE: unknown sysevent flag '%s'\n", name);
	}
	return value;
}

/* The 14 bits of a short instruction from its options (STD-43A 3.9.6) */
static uint32_t instruction_data(const flex_page_opts_t *opts, const char *text)
{
	uint32_t data = (uint32_t)opts->instr_type & FLEX_INSTR_TYPE_MASK;

	switch (opts->instr_type) {
	case FLEX_INSTR_TYPE_TEMP_ADDR:
		data |= ((uint32_t)opts->instr_frame & FLEX_INSTR_FRAME_MASK) << FLEX_INSTR_FRAME_SHIFT;
		data |= ((uint32_t)opts->instr_slot & FLEX_INSTR_SLOT_MASK) << FLEX_INSTR_SLOT_SHIFT;
		return data;
	case FLEX_INSTR_TYPE_SYS_EVENT:
		return data | (system_event_flags(text) & 0x7FF) << FLEX_SYSEVENT_DATA_SHIFT;
	default:
		return 0;
	}
}

/* Set the options of a message.  Options that its type does not have are left out. */
static void set_message_options(flex_msg_t *msg, const flex_page_opts_t *opts)
{
	int number;

	msg->speed = opts->speed;
	msg->modulation_type = opts->modulation_type;
	/* Its count moves from the default polarity flex_msg_create counted it under */
	flex_msg_set_polarity(msg, opts->polarity);
	msg->priority = opts->priority;
	/* Tone-only addresses are always at the end of the address field, priority addresses at its top */
	if (msg->msg_type == FLEX_MSG_TYPE_TONE && msg->priority) {
		LOGP(DFLEX, LOGL_NOTICE, "PAGE: priority=1 ignored for tone-only message, tone addresses are always at the end of the address field.\n");
		msg->priority = 0;
	}
	msg->is_temp_group = opts->is_temp_group;
	msg->hex_header_msg = opts->hex_header_msg;
	msg->hex_status_info = opts->hex_status_info;
	msg->mail_drop = opts->mail_drop;
	msg->secure_encoding = opts->secure_encoding;
	msg->secure_subtype = opts->secure_subtype;
	msg->numbered_msgnum = opts->numbered_msgnum;
	if (opts->numbered_r >= 0)
		msg->numbered_r = opts->numbered_r;
	snprintf(msg->source_id, sizeof(msg->source_id), "%s", opts->source_id);
	msg->retransmit_max = opts->retransmit;
	msg->retransmit_interval = opts->retransmit_interval;
	msg->send_delay = opts->send_delay;
	msg->short_msg_type = opts->short_msg_type;
	msg->short_msg_source = opts->short_msg_source;
	msg->short_msg_number = opts->short_msg_number;
	msg->short_msg_r = (opts->short_msg_r >= 0) ? opts->short_msg_r : 0;
	/* stype=numbered takes its number like the other numbered
	 * types (STD-43A 8.4): the message field when given, as
	 * msgnum=, else the next number of the address; sr= is
	 * its R flag, as r= */
	if (msg->msg_type == FLEX_MSG_TYPE_SHORT && opts->short_msg_type == FLEX_SMSG_TYPE_NUMBERED) {
		if (msg->data_length > 0 && msg->numbered_msgnum < 0) {
			number = atoi(msg->data);
			if (number >= 0 && number <= 63)
				msg->numbered_msgnum = number;
			else
				LOGP(DFLEX, LOGL_NOTICE, "PAGE: short message number %d out of range (0-63), using auto-assign.\n", number);
		}
		if (opts->short_msg_r >= 0)
			msg->numbered_r = opts->short_msg_r;
	}
	/* only these types have the flags R and N */
	if (msg->retransmit_max > 0 &&
	    msg->msg_type != FLEX_MSG_TYPE_ALPHA &&
	    msg->msg_type != FLEX_MSG_TYPE_HEX &&
	    msg->msg_type != FLEX_MSG_TYPE_SECURE &&
	    msg->msg_type != FLEX_MSG_TYPE_NUMBERED_NUM &&
	    msg->msg_type != FLEX_MSG_TYPE_NUMBERED_SPECIAL) {
		LOGP(DFLEX, LOGL_NOTICE, "PAGE: retransmit=%d ignored for type %s (no R/N flag support).\n",
		     msg->retransmit_max, flex_msg_type_name(msg->msg_type));
		msg->retransmit_max = 0;
	}
}

/* buf: Kanji takes 4 hex digits a byte at most; an instruction is a number */
int flex_page_prepare(const char *to, const char *type, const flex_page_opts_t *opts, const char *text, int len, char *buf, int size,
		      flex_page_prepared_t *p, char *why, size_t why_len)
{
	flex_t *flex = (flex_t *)sender_head;
	int message_length = len, blocking = opts->blocking_length, display_rtl = opts->hex_display_rtl, phase = opts->phase;
	enum flex_msg_type mtype;
	capcode_parsed_t cp;
	uint64_t capcode;
	int rc;

	if (!flex || !flex->tx) {
		snprintf(why, why_len, "the transmitter is not enabled");
		return -ENODEV;
	}
	/* a plain number, or an Extended CAPCODE (ARIB STD-43A Appendix A): 3E007005031 is collapse 3,
	 * alpha E, address 007005031 */
	if (parse_capcode_string(to, &cp) < 0) {
		snprintf(why, why_len, "cannot parse capcode '%s', expected numeric or Extended CAPCODE format", to);
		return -EINVAL;
	}
	capcode = cp.capcode;
	if (!flex_capcode_valid(capcode)) {
		snprintf(why, why_len, "invalid capcode %" PRIu64 " from '%s' (valid: short %" PRIu64 "-%" PRIu64 ", long %" PRIu64 "-%" PRIu64 ")",
			 capcode, to, (uint64_t)FLEX_SHORT_ADDR_MIN, (uint64_t)FLEX_SHORT_ADDR_MAX,
			 (uint64_t)FLEX_LONG_ADDR_MIN, (uint64_t)FLEX_LONG_ADDR_MAX);
		return -EINVAL;
	}
	log_capcode_parsed(&cp, to);
	if (phase < 0) {
		phase = capcode_phase(&cp);
		if (phase >= 0)
			LOGP(DFLEX, LOGL_INFO, "CAPCODE: applying phase=%s from non-standard alpha '%c'.\n", flex_phase_name(phase), cp.alpha);
	}

	memcpy(buf, text, len);
	buf[len] = '\0';
	rc = prepare_text(type, opts, &mtype, buf, size, &message_length, &blocking, &display_rtl, why, why_len);
	if (rc < 0)
		return rc;

	if (check_fixed_mode(flex, opts, why, why_len) < 0)
		return -EINVAL;

	/* HEX/binary: the data end on a character boundary and D needs B != 1 */
	if (mtype == FLEX_MSG_TYPE_HEX && flex_hex_header_validate(message_length, blocking, display_rtl)) {
		snprintf(why, why_len, "rejecting hex capcode=%" PRIu64 ": %d bits with blocking=%d display=%s"
			 " (bits a multiple of the blocking length, right to left not with blocking 1)",
			 capcode, message_length * 4, blocking ? blocking : 16, display_rtl ? "rtl" : "ltr");
		return -EINVAL;
	}

	/* an instruction given by options is sent as the number of its data */
	if (mtype == FLEX_MSG_TYPE_INSTRUCTION && opts->instr_type >= 0)
		message_length = snprintf(buf, size, "%u", instruction_data(opts, buf));

	/* a registration acknowledgment is only its operation code (STD-43A 3.10.1.4) */
	if (mtype == FLEX_MSG_TYPE_SECURE && opts->secure_encoding == FLEX_SEC_ENC_REGACK)
		message_length = snprintf(buf, size, "%c", FLEX_SEC_REGACK_OPCODE);
	if (flex_msg_validate(mtype, buf, message_length, opts->secure_encoding)) {
		snprintf(why, why_len, "the text is not valid for type %s (length %d)", flex_msg_type_name(mtype), message_length);
		return -EINVAL;
	}
	p->capcode = capcode;
	p->msg_type = mtype;
	p->length = message_length;
	p->blocking = blocking;
	p->display_rtl = display_rtl;
	p->phase = phase;
	return 0;
}

int flex_page(const char *to, const char *type, const flex_page_opts_t *opts, const char *text, int len, char *why, size_t why_len)
{
	flex_t *flex = (flex_t *)sender_head;
	char msg_buf[len * 4 + 17];
	flex_page_prepared_t p;
	enum flex_msg_type mtype;
	uint64_t capcode;
	flex_msg_t *msg;
	int message_length, blocking, display_rtl, phase, rc;

	rc = flex_page_prepare(to, type, opts, text, len, msg_buf, sizeof(msg_buf), &p, why, why_len);
	if (rc < 0)
		return rc;
	capcode = p.capcode;
	mtype = p.msg_type;
	message_length = p.length;
	blocking = p.blocking;
	display_rtl = p.display_rtl;
	phase = p.phase;

	msg = flex_msg_create(flex, capcode, mtype, msg_buf, message_length);
	if (!msg) {
		snprintf(why, why_len, "the queue is full");
		return -EBUSY;
	}
	set_message_options(msg, opts);
	msg->phase = phase;
	msg->blocking_length = blocking;
	msg->hex_display_rtl = display_rtl;
	if (opts->chan_setup >= 0)
		flex->chan_setup_enabled = opts->chan_setup;
	if (msg->send_delay > 0) {
		msg->next_send_frame = flex->sched_last_number + msg->send_delay;
		LOGP(DFLEX, LOGL_DEBUG, "TX_DEFERRED: capcode=%" PRIu64 " send_delay=%d target_frame=%u\n",
		     capcode, msg->send_delay, msg->next_send_frame % 1920);
	}
	flex_scheduler_system_frame(msg);
	LOGP(DFLEX, LOGL_INFO,
	     "PAGE: enqueued capcode=%" PRIu64 " addr=%s type=%s speed=%d/%s polarity=%s priority=%d charset=%s tempgroup=%d phase=%s len=%d flags=%s\n",
	     capcode, flex_capcode_type_name(capcode), flex_msg_type_name(mtype),
	     opts->speed, flex_mod_name(opts->modulation_type),
	     (opts->polarity < 0) ? "inverted" : "normal", opts->priority,
	     opts->kanji ? "generic-generic-kanji" : opts->charset->charset,
	     opts->is_temp_group, flex_phase_name(phase), message_length,
	     flex_flags_str(opts->is_temp_group, opts->mail_drop, opts->secure_encoding, opts->retransmit));
	flex_log_payload(mtype, msg_buf, message_length);
	flex_log_type_options(mtype, opts->secure_encoding, opts->secure_subtype, opts->numbered_msgnum,
			      blocking, display_rtl, opts->hex_header_msg, opts->hex_status_info);
	rc = pages_add(&msg->page, msg);
	pages_text(&msg->page, text, len);
	return rc;
}

/* A message to a temporary group (STD-43A 3.8.2.3): an instruction to each member, then the message once */
int flex_page_group(const char *members, const char *type, const flex_page_opts_t *opts, const char *text, int len, char *why, size_t why_len)
{
	flex_t *flex = (flex_t *)sender_head;
	uint64_t capcodes[FLEX_TEMP_GROUP_MAX_MEMBERS];
	int collapses[FLEX_TEMP_GROUP_MAX_MEMBERS];
	char msg_buf[len * 4 + 17], token[64];
	int count = 0, n, phase = opts->phase, blocking = 0, display_rtl = 0, message_length = len, rc;
	enum flex_msg_type mtype;
	capcode_parsed_t cp;
	const char *p = members;
	flex_msg_t *msg;

	if (!flex || !flex->tx) {
		snprintf(why, why_len, "the transmitter is not enabled");
		return -ENODEV;
	}
	while (*(p += strspn(p, " "))) {
		n = strcspn(p, " ");
		if (count == FLEX_TEMP_GROUP_MAX_MEMBERS) {
			snprintf(why, why_len, "a group has at most %d members", FLEX_TEMP_GROUP_MAX_MEMBERS);
			return -EINVAL;
		}
		if (n >= (int)sizeof(token)) {
			snprintf(why, why_len, "tempgroup capcode is too long");
			return -EINVAL;
		}
		memcpy(token, p, n);
		token[n] = '\0';
		p += n;
		if (parse_capcode_string(token, &cp) < 0) {
			snprintf(why, why_len, "tempgroup cannot parse capcode '%s'", token);
			return -EINVAL;
		}
		log_capcode_parsed(&cp, token);
		collapses[count] = cp.has_collapse ? cp.collapse : -1;
		capcodes[count++] = cp.capcode;
		if (phase < 0 && capcode_phase(&cp) >= 0) {
			phase = capcode_phase(&cp);
			LOGP(DFLEX, LOGL_INFO, "PAGE: tempgroup applying phase=%s from capcode '%s' alpha '%c'.\n", flex_phase_name(phase), token, cp.alpha);
		}
	}
	if (!count) {
		snprintf(why, why_len, "tempgroup requires at least 1 capcode");
		return -EINVAL;
	}
	if (flex_parse_msg_type(type) == FLEX_MSG_TYPE_AUTO) {
		snprintf(why, why_len, "tempgroup unknown type '%s'", type);
		return -EINVAL;
	}
	/* Kanji would need the options of a HEX/binary header */
	if (opts->kanji && flex_parse_msg_type(type) == FLEX_MSG_TYPE_ALPHA) {
		snprintf(why, why_len, "tempgroup: Kanji (HEX/binary) is not supported for group messages");
		return -EINVAL;
	}
	memcpy(msg_buf, text, len);
	msg_buf[len] = '\0';
	rc = prepare_text(type, opts, &mtype, msg_buf, sizeof(msg_buf), &message_length, &blocking, &display_rtl, why, why_len);
	if (rc < 0)
		return rc;
	if (check_fixed_mode(flex, opts, why, why_len) < 0)
		return -EINVAL;
	/* before the members are told to listen for it */
	if (flex_msg_validate(mtype, msg_buf, message_length, 0)) {
		snprintf(why, why_len, "the text is not valid for type %s (length %d)", flex_msg_type_name(mtype), message_length);
		return -EINVAL;
	}
	rc = flex_tempgroup_enqueue(flex, capcodes, collapses, count, mtype, msg_buf, message_length, opts->speed, opts->modulation_type,
				    opts->polarity, opts->priority, phase, opts->mail_drop, why, why_len);
	for (msg = (rc > 0) ? flex->msg_list : NULL; msg; msg = msg->next) {
		if (msg->page.id == rc)
			pages_text(&msg->page, text, len);
	}
	return rc;
}

int flex_page_system(int to, enum flex_msg_type type, char method, const char *text, int len, char *why, size_t why_len)
{
	flex_t *flex = (flex_t *)sender_head;
	uint64_t capcode = (uint64_t)(FLEX_ADDR_OPER_MSG_MIN - FLEX_SHORT_ADDR_OFFSET + (uint32_t)to);
	flex_msg_t *msg;
	int rc;

	if (!flex || !flex->tx) {
		snprintf(why, why_len, "the transmitter is not enabled");
		return -ENODEV;
	}
	if (to < 0 || to > 15) {
		snprintf(why, why_len, "sysmsg lsb=%d out of range (0-15)", to);
		return -EINVAL;
	}
	if (method != 'c' && to > FLEX_BIW_SYSINFO_A_MSG_SSID) {
		if (method == 'a')
			LOGP(DFLEX, LOGL_NOTICE, "PAGE: sysmsg method=a only valid for lsb=0-3 (audience types), not %d. Using method=c instead.\n", to);
		method = 'c';
	}
	/* only short and long addresses are sent without a vector (STD-43A 3.8.1) */
	if (type == FLEX_MSG_TYPE_TONE) {
		snprintf(why, why_len, "a system message cannot be tone-only");
		return -EINVAL;
	}
	if (flex_msg_validate(type, text, len, 0)) {
		snprintf(why, why_len, "the text is not valid for type %s (length %d)", flex_msg_type_name(type), len);
		return -EINVAL;
	}
	msg = flex_msg_create(flex, capcode, type, text, len);
	if (!msg) {
		snprintf(why, why_len, "the queue is full");
		return -EBUSY;
	}
	msg->speed = (flex->fixed_speed != -1) ? flex->fixed_speed : 1600;
	msg->modulation_type = (flex->fixed_speed != -1) ? flex->fixed_mod_type : FLEX_MOD_2FSK;
	msg->priority = 1;
	msg->numbered_r = 0;	/* R=0 (STD-43A 3.9.2) */
	msg->sysmsg_method = method;
	flex_scheduler_system_frame(msg);
	LOGP(DFLEX, LOGL_INFO, "PAGE: sysmsg enqueued LSB=%d (%s) type=%s method=%c capcode=%" PRIu64 " len=%d R=0\n",
	     to, flex_oper_msg_subtype_name((uint32_t)(FLEX_ADDR_OPER_MSG_MIN + to)), flex_msg_type_name(type), method, capcode, len);
	rc = pages_add(&msg->page, msg);
	pages_text(&msg->page, text, len);
	return rc;
}
