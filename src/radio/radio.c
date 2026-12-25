/* main function
 *
 * (C) 2018 by Andreas Eversberg <jolly@eversberg.eu>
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

#define _GNU_SOURCE
#include <stdio.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <errno.h>
#include <pthread.h>
#include <unistd.h>
#include <libgen.h>
#include <limits.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include "../libclipper/clipper.h"
#include "../libsdr/sdr_config.h"
#include "../libtime/get_time.h"
#include "radio.h"
#include "rds_tables.h"
#include "../libfm/fm.h"
#include "audio_debug.h"

#define CLIP_POINT	0.85
#define DC_CUTOFF	30.0 // Wikipedia: UKW-Rundfunk
#define STEREO_BW	15000.0
#define PILOT_FREQ	19000.0
#define PHASE_ERROR_TOLERANCE	3.0	/* ITU-R BS.450-4 S2.2.2.5: +/-3deg */
#define PHASE_ERROR_AVG_SAMPLES	10000	/* samples to average for phase error */

/* Stereo pilot lock/unlock thresholds (fraction of full-scale FM deviation).
 * pilot_mag represents true injection level: 0.1 = 10% = 7.5 kHz deviation.
 * Standard broadcast pilot is 8-10% (6-7.5 kHz). Lock above LOCK_THR,
 * unlock below UNLOCK_THR (~6 dB hysteresis).
 *
 * Acquisition/loss require the signal to be continuously in-range for
 * PILOT_ACQUIRE_S / PILOT_LOSS_S seconds before the state changes.
 * This rejects noise spikes and brief dropouts.
 * IEC 62106 / ITU-R BS.450 consumer practice: 50-200 ms each direction.
 *
 * COOLDOWN_S: minimum hold time after any transition (prevents re-entry). */
#define PILOT_LOCK_THR		0.04	/* acquire: pilot must stay above this (~3 kHz) */
#define PILOT_UNLOCK_THR	0.02	/* loss:    pilot must stay below this (~1.5 kHz) */
#define PILOT_ACQUIRE_S		0.2	/* 200 ms continuous above thr to lock  */
#define PILOT_LOSS_S		0.2	/* 200 ms continuous below thr to unlock */
#define PILOT_COOLDOWN_S	0.1	/* seconds before next transition allowed */
/* Stereo blend from the signal quality: the multiplex CNR (rx_cnr). Audio SNR
 * measured over the CNR (CNR in 200 kHz, 1 kHz at 90 % deviation against
 * silence, 50 us, A-weighted, our RX; the same within 1 dB in SDRangel):
 * stereo ~ CNR + 15.5 dB, mono ~ CNR + 38 dB (CNR 16: 31.5 / 54.0, 22: 37.5 /
 * 60.0, 30: 45.6 / 68.0); our CNR estimate within 0.4 dB of it. Full stereo
 * while its SNR is still ~37 dB A (22 dB), mono where listeners hear the
 * stereo end, also where RDS barely decodes on real stations (16 dB, mono SNR
 * 54 dB), the difference above 3 kHz gone at 19 dB (highblend). Before: 42 /
 * 35 / 38.5 dB from a stereo against mono quality crossover: real stations
 * (B210, 16 - 35 dB) all mono. --rx-blend sets them. */
#define RX_BLEND_CNR_STEREO	22.0
#define RX_BLEND_CNR_MONO	16.0
#define RX_BLEND_CNR_HF_MONO	19.0	/* highblend: the difference above 3 kHz gone */
/* The blend's timing (first order): toward mono 2 s, toward stereo 5 s, the
 * high blend twice as fast; a dead band: the control's target moves only when
 * the CNR leaves +-1 dB around it (no pumping at steady reception, heard in
 * SDRangel with first order alone). It starts at full stereo when the pilot
 * locks (from mono it took 4 - 15 s to stereo on good stations). Before: 1 s
 * / 4 s, 0.5 s / 2 s (NXP TEF668X 'slow'), from mono. --rx-blend-time sets
 * them. */
#define RX_STEREO_ATTACK_S	2.0
#define RX_STEREO_RELEASE_S	5.0
#define RX_BLEND_DEADBAND_DB	1.0
#define RX_MUTE_ATTACK_S	0.12	/* soft mute (cmd 40) */
#define RX_MUTE_RELEASE_S	0.5
/* FM soft mute: below RX_SOFT_MUTE_START the audio is turned down by what the
 * hiss rose (so the hiss stays at its level there), at most --rx-soft-mute.
 * Measured (ideal BS.450 TX, white noise at the CNR in 200 kHz, our RX, mono,
 * ITU-R 468 weighted, re 68 kHz deviation), the tables are the rise over
 * CNR 15; the channel filter sets the threshold. Stereo reception (flat to
 * +-115 kHz): CNR 15 -42.1 dB, 13 -40.1, 12 -39.0 (4 clicks/min), 11 -37.8
 * (17), 10 -36.0 (111), 9 -32.1 (754), 8 -26.9 (2760), 6 -18.1. Mono
 * reception (flat to +-81 kHz, the threshold ~2 dB lower): 15 -42.1, 13
 * -40.1, 12 -39.1, 11 -38.0, 10 -37.0, 9 -35.8 (9), 8 -34.2 (107), 7 -31.4
 * (634), 6 -27.8 (1963), 5 -23.3. */
#define RX_SOFT_MUTE_DEFAULT_DB	20.0
#define RX_SOFT_MUTE_START	15.0
#define RX_SOFT_MUTE_POINTS	8
static const double rx_soft_mute_wide[RX_SOFT_MUTE_POINTS][2] = {	/* CNR (dB), attenuation (dB) */
	{ 15.0, 0.0 }, { 13.0, 2.0 }, { 12.0, 3.1 }, { 11.0, 4.3 }, { 10.0, 6.1 }, { 9.0, 10.0 }, { 8.0, 15.2 }, { 6.0, 24.0 },
};
static const double rx_soft_mute_narrow[RX_SOFT_MUTE_POINTS][2] = {
	{ 15.0, 0.0 }, { 13.0, 2.0 }, { 11.0, 4.1 }, { 9.0, 6.3 }, { 8.0, 7.9 }, { 7.0, 10.7 }, { 6.0, 14.3 }, { 5.0, 18.8 },
};

/* An effective CNR (c) following the estimate: toward a worse one with the
 * attack time constant, toward a better one with the release's (first order) */
static double radio_cnr_control(double c, double cnr, double dt, double attack, double release)
{
	double a = dt / ((cnr < c) ? attack : release);

	return c + ((a > 1.0) ? 1.0 : a) * (cnr - c);
}

/* the attenuation (dB, >= 0) at an effective CNR, at most max_db; wide: the
 * channel filter flat to 100 kHz or more (stereo reception) */
static double rx_soft_mute_db(double cnr, double max_db, int wide)
{
	const double (*t)[2] = wide ? rx_soft_mute_wide : rx_soft_mute_narrow;
	double db;
	int k;

	if (cnr >= t[0][0])
		return 0.0;
	/* below the last point: on with its slope */
	db = t[RX_SOFT_MUTE_POINTS - 1][1] + (t[RX_SOFT_MUTE_POINTS - 1][0] - cnr) *
	     (t[RX_SOFT_MUTE_POINTS - 1][1] - t[RX_SOFT_MUTE_POINTS - 2][1]) / (t[RX_SOFT_MUTE_POINTS - 2][0] - t[RX_SOFT_MUTE_POINTS - 1][0]);
	for (k = 1; k < RX_SOFT_MUTE_POINTS; k++) {
		if (cnr >= t[k][0]) {
			db = t[k][1] + (cnr - t[k][0]) * (t[k - 1][1] - t[k][1]) / (t[k - 1][0] - t[k][0]);
			break;
		}
	}
	return (db > max_db) ? max_db : db;
}
#define RX_FM_OUTPUT_LEVEL	0.5	/* the full deviation at -6 dBFS (headroom) */
/* the two-way level convention (radio.h) */
#define RADIO_REF_LEVEL		(SPEECH_LEVEL * 0.7079)	/* -16 dBm0 in a WAV (libsample: 0 dBm0 = 0.7079) */
#define RADIO_REF_FRACTION	0.6	/* of the rated deviation / 100 % AM: TIA-603-E's standard test modulation */
#define RADIO_TWO_WAY_MAX_DEV	15000.0	/* NFM: deviation below this */
/* AM broadcast: 1 kHz at the alignment level (EBU R68: -18 dBFS) is the reference modulation
 * (NRSC-1-C 8.6.4, IEC 60315-3: 30 %): 100 % at -7.5 dBFS; the permitted maximum level (BS.645:
 * +9 dB, -9 dBFS) at 84 %, US positive peaks 125 % (47 CFR 73.1570) at -5.6 dBFS */
#define RADIO_AMB_REF_LEVEL	0.12589	/* -18 dBFS */
#define RADIO_AMB_REF_FRACTION	0.30
#define RADIO_TWO_WAY_MAX_AM_BW	3500.0	/* AM: audio bandwidth up to this (walkie-talkie, airband, CB) */
#define RADIO_SCALER_RELEASE_S	1.5	/* two-way: the scaler's way back up (live and files) */
/* the scaler's target (of the limit); it runs at the signal rate, after the upsampling (at the
 * audio rate the upsampling of 8 kHz speech overshot it: 16 of 48 runs clipped) */
#define RADIO_SCALER_TARGET	0.98
/* the soft clipper bends from here (libclipper: the clip level, at most 0.99): counted from it */
#define RADIO_CLIP_KNEE(r)	(((r)->clip_level < 0.99) ? (r)->clip_level : 0.99)
/* AFC stabilization:
 * - deadband prevents chasing tiny/noisy offsets
 * - slew limit prevents runaway on weak/noisy stations */
#define AFC_DEADBAND_HZ		15.0
#define AFC_MAX_SLEW_HZ_PER_S	1200.0

/* ============================================================
 * RDS Preset Configuration System
 * Press 'f' during operation to cycle between presets.
 * 
 * Country is determined by PI prefix (first hex digit) + ECC combination.
 * See IEC 62106 Annex D for official tables.
 * TEF6686 lookup: docs/rds/TEF6686_ESP32/src/TEF6686.cpp lines 848-1155
 * Country name table: docs/rds/TEF6686_ESP32/src/TEF6686.h lines 111-340
 * ============================================================ */

typedef struct rds_preset {
	const char	*name;		/* Preset name for display */
	uint16_t	pi;		/* Programme Identification */
	const char	*ps;		/* Programme Service (8 chars max) */
	const char	*rt;		/* RadioText: 64 chars max (2A) or 32 chars max (2B), per IEC 62106 */
	uint8_t		pty;		/* Programme Type (0-31) */
	const char	*ptyn;		/* PTY Name (8 chars max or NULL) */
	uint8_t		tp;		/* Traffic Programme flag */
	uint8_t		ms;		/* Music/Speech (1=Music) */
	uint8_t		ecc;		/* Extended Country Code */
	uint8_t		lang;		/* Language Code */
	
	/* AF Method A - Human-readable format (IEC 62106 S3.2.1.6.3)
	 * Format: "91.0, 102.5, LF225, MF1008"
	 * - VHF frequencies in MHz (87.6-107.9)
	 * - LFxxx for LF band in kHz (153-279)
	 * - MFxxx for MF band in kHz (531-1602)
	 * LF/MF count as 2 slots each. Max 25 total slots. */
	const char	*af_method_a_str;
	
	/* AF Method B - Paired frequency lists (IEC 62106 S3.2.1.6.4)
	 * Format: "T89.3, 99.5, 88.8, R102.6, R89.0"
	 *   T prefix = tuning frequency (required first element)
	 *   R prefix = regional variant (F1 > F2 descending order)
	 *   No prefix = same programme (F1 < F2 ascending order)
	 * Max 12 AFs per list. Multiple lists transmitted sequentially. */
	const char	*af_method_b_str[RDS_AF_METHOD_B_MAX_LISTS];
	uint8_t		af_method_b_count;	/* Number of Method B lists */
	
	const char	*callsign;	/* RBDS Call Sign (overrides/sets PI if PI=0) */
	/* Group 1A PIN - Programme Item Number for THIS station (current PI)
	 * HISTORICAL: Enabled "VCR-like" radio recording (1984-1990s).
	 * Users entered PIN from published schedule; receiver triggered
	 * recording when transmitted PIN matched programme start.
	 * NOW OBSOLETE: Most stations transmit 0x0000 (no PIN). */
	uint8_t		pin_day;	/* Day of month 1-31 (0 = not used) */
	uint8_t		pin_hour;	/* Hour 0-23, or 24 = end time */
	uint8_t		pin_minute;	/* Minute 0-59 (prefer 00/15/30/45) */
	/* EON (Enhanced Other Networks) - Group 14A */
	struct {
		uint16_t	pi;		/* Other Network PI code */
		const char	*ps;		/* Other Network PS name */
		uint8_t		pty;		/* Other Network PTY */
		uint8_t		tp;		/* Other Network TP flag */
		uint8_t		ta;		/* Other Network TA flag (variant 13) */
		/* AF (variant 4) - AF codes 1-204 */
		uint8_t		af[2];		/* Two AF codes for Other Network */
		uint8_t		af_count;	/* 0-2 */
		/* Mapped AF (variants 5-9) */
		struct {
			uint8_t	tuned;		/* Tuned freq AF code */
			uint8_t	on;		/* ON freq AF code */
		} mapped_af[2];
		uint8_t		mapped_af_count; /* 0-2 */
		/* Linkage (variant 12) */
		uint8_t		linkage_la;	/* Linkage Actuator */
		uint16_t	linkage_lsn;	/* Linkage Set Number (12 bits) */
		/* PIN (variant 14) - Programme Item Number for Other Network
		 * This PIN applies to the LINKED station (eon.pi), NOT the current station.
		 * Day=0 means "no PIN" (IEC 62106 S6.1.5.2).
		 * Example: News bulletin starts at 14:30 on day 15 of month */
		uint8_t		pin_day;	/* Day 1-31 (0 = not used) */
		uint8_t		pin_hour;	/* Hour 0-23 (24 = end time) */
		uint8_t		pin_minute;	/* Minute 0-59 */
		/* Broadcaster data (variant 15) */
		uint16_t	broadcaster_data;
	} eon[2];				/* Up to 2 Other Networks per preset */
	uint8_t		eon_count;		/* Number of EON entries (0-2) */
	
	/* Group version selection (0=auto, 1=force A, 2=force B)
	 * Use RDS_GROUP_VERSION_AUTO/A/B from rds.h
	 * When 0 (AUTO): version auto-detected from data:
	 *   - Group 0: 0B if af_count==0, else 0A
	 *   - Group 1: 1B if ecc==0 && lang==0, else 1A
	 *   - Group 2: 2B if strlen(rt)<=32, else 2A */
	uint8_t		group0_version;		/* 0A vs 0B */
	uint8_t		group1_version;		/* 1A vs 1B */
	uint8_t		group2_version;		/* 2A vs 2B */
	
	/* RT+ (RadioText Plus) Configuration */
	struct {
		uint8_t		enabled;		/* 1 = enable RT+ ODA */
		uint8_t		carrier_group;		/* ODA carrier group (e.g., 22 for 11A) */
		uint16_t	message;			/* Group 3A message (cb, scb, template) */
		uint8_t		toggle;			/* Item toggle flag */
		uint8_t		item_running;		/* Item running flag */
		struct {
			uint8_t	content_type;		/* Content type (0-64) */
			uint8_t	start;			/* Start position in RT (0-63) */
			uint8_t	length;			/* Length of tag (1-64) */
		} tags[2];				/* Up to 2 tags */
		uint8_t		tag_count;		/* Number of tags (0-2) */
	} rtplus;
	
	/* eRT+ (Enhanced RadioText Plus) Configuration */
	struct {
		uint8_t		enabled;		/* 1 = enable eRT+ ODA */
		uint8_t		carrier_group;		/* ODA carrier group (e.g., 22 for 11A) */
		uint16_t	message;			/* Group 3A message (cb, scb, template) */
		uint8_t		toggle;			/* Item toggle flag */
		uint8_t		item_running;		/* Item running flag */
		struct {
			uint8_t	content_type;		/* Content type (0-64) */
			uint8_t	start;			/* Start position in eRT (0-127) */
			uint8_t	length;			/* Length of tag (1-128) */
		} tags[2];				/* Up to 2 tags */
		uint8_t		tag_count;		/* Number of tags (0-2) */
	} ert_plus;
	
	/* eRT (Enhanced RadioText) Configuration */
	struct {
		uint8_t		enabled;		/* 1 = enable eRT ODA */
		uint8_t		carrier_group;		/* ODA carrier group (e.g., 24 for 12A) */
		uint16_t	message;			/* Group 3A message (encoding, direction, chartable) */
		const char	*text;			/* eRT text (128 bytes max, UTF-8) */
	} ert;
	
	/* Dynamic PS (Scrolling Programme Service Name)
	 * If dps_text is non-NULL, dynamic PS is enabled for this preset.
	 * The PS field is still used as the initial/fallback static PS. */
	struct {
		const char	*text;		/* Full scrolling text (NULL = disabled) */
		uint8_t		mode;		/* RDS_DPS_SCROLL=0, RDS_DPS_WORD=1, RDS_DPS_PAGE=2 */
		uint8_t		repeat;		/* PS transmissions per step (1=fast, 3=normal, 5=safe) */
		char		delimiter;	/* Page delimiter for PAGE mode (0 = default '|') */
	} dps;

} rds_preset_t;

/* RDS Presets - add more as needed
 * RT max length: 64 chars (Group 2A) or 32 chars (Group 2B) - terminated with CR (0x0D)
 * PS max length: 8 chars (padded with spaces)
 * PTYN max length: 8 chars */
static const rds_preset_t rds_presets[] = {
	/* ============================================================
	 * Press 'f' to cycle to normal presets.
	 * ============================================================ */

	{
		.name     = "Ukraine (RDS)",
		/* PI Structure for Europe (IEC 62106):
		 * [Country(4)][Coverage(4)][Reference(8)]
		 * Coverage Codes:
		 *  0=Local, 1=International, 2=National, 3=Supra-regional
		 *  4-F = Regional Area 1-12
		 * Here: 6 (Ukraine) + A (Regional 7) + CE (Ref) */
		.pi       = 0x6ACE,
		.ps       = "Osmo RDS",
		/* 64-char RT (max for Group 2A).
		 * Space-padded to full 64 chars to avoid 0x0D CR terminator --
		 * some receivers handle CR poorly (EN 50067 S6.1.5.3). */
		.rt       = "osmocom-analog FM RDS Radio - Open Source Broadcast FM Encoder! ",
		.pty      = 10,		/* Pop music (RDS) */
		.ptyn     = "OsmoPTYN",
		.tp       = 1,
		.ms       = 1,
		.ecc      = 0xE4,	/* Ukraine with PI prefix 6 */
		.lang     = 73,		/* Ukrainian (LIC code from IEC 62106 Annex J) */
		/* AF Method A: VHF only -- LF/MF AF decodes fine with open-source
		 * RDS decoders but no hardware receiver to confirm tuning.
		 * EN 50067 Table 12 LF/MF codes (9 kHz, ITU Regions 1&3):
		 *   LF: code 1-15 -> freq = 144 + 9*code kHz (153-279 kHz)
		 *   MF: code 16-135 -> freq = 522 + 9*(code-15) kHz (531-1602 kHz)
		 * Encoded as [250, code] pair. */
		.af_method_a_str = "100.0, 104.5, 98.2",
		/* .af_method_a_str = "100.0, 104.5, 98.2, LF225", */
		/* Group 1A PIN - Legacy "VCR-like" recording feature (1984-1990s)
		 * Example: "Evening News" listed in newspaper as starting 18:00 on 15th.
		 * User enters PIN (day=15, 18:00) into receiver; when station transmits
		 * matching PIN, receiver triggers recording - compensating for overruns. */
		.pin_day  = 15, .pin_hour = 18, .pin_minute = 0,
		/* EON: Other Networks (Group 14A) - Full test configuration */
		.eon = {
			{
				.pi = 0x6B01, .ps = "UA News ", .pty = 1, .tp = 1, .ta = 1,
				/* AF variant 4: ON frequencies at 90.7 and 93.2 MHz */
				/* AF code = freq*10 - 875:  90.7*10-875=32, 93.2*10-875=57 */
				.af = { RDS_AF_MHZ(90.7), RDS_AF_MHZ(93.2) }, .af_count = 2,
				/* a network has an AF list or mapped AFs, not both */
				.mapped_af_count = 0,
				/* Linkage variant 12 */
				.linkage_la = 1, .linkage_lsn = 0x123,
				/* PIN variant 14 - Legacy cross-network recording (1980s-90s)
				 * Example: "World News" on linked station UA News (0x6B01)
				 * listed at 19:00 on 15th. Receiver could switch to linked
				 * station and record when that station's PIN matched. */
				.pin_day = 15, .pin_hour = 19, .pin_minute = 0,
				/* Broadcaster data variant 15 */
				.broadcaster_data = 0xABCD,
			},
			{
				.pi = 0x6C02, .ps = "Traffic1", .pty = 22, .tp = 1, .ta = 0,
				.af_count = 0,
				/* Mapped AF variants 5 and 6: 100.0 MHz (tuned) -> 94.7 and 97.2 MHz (ON) */
				.mapped_af = { { .tuned = RDS_AF_MHZ(100.0), .on = RDS_AF_MHZ(94.7) },
					       { .tuned = RDS_AF_MHZ(100.0), .on = RDS_AF_MHZ(97.2) } }, .mapped_af_count = 2,
				/* Linkage variant 12 */
				.linkage_la = 0, .linkage_lsn = 0x456,
				/* PIN variant 14 - Legacy cross-network recording
				 * Example: "Traffic Report" on Traffic1 (0x6C02) at 07:30
				 * on 16th. Advanced receivers could auto-tune and record. */
				.pin_day = 16, .pin_hour = 7, .pin_minute = 30,
				/* Broadcaster data variant 15 */
				.broadcaster_data = 0x1234,
			},
		},
		.eon_count = 2,
		/* RT+ (RadioText Plus) Configuration
		 * 
		 * RadioText: "osmocom-analog FM RDS Radio - Open Source Broadcast FM Encoder!"
		 *             ^0              ^15
		 * 
		 * Tag1: item.title (type=1) "osmocom-analog" at positions 0-13 (14 chars)
		 * Tag2: item.album (type=2) "FM RDS Radio" at positions 15-26 (12 chars)
		 * 
		 * NOTE: Group 11A is what we default for RT+.
		 * The spec allows any ODA group. */
		.rtplus = {
			.enabled = 1,
			.carrier_group = RDS_GROUP_11A,	/* Group 11A for RT+ ODA */
			.message = 0x0000,		/* 3A msg: cb=0 (no template), scb=0, template=0 */
			.toggle = 0,			/* Default per IEC 62106-6 A.5.3 NOTE 2 */
			.item_running = 1,		/* 1 = item is currently playing */
			.tags = {
				{ .content_type = RDS_RTPLUS_CT_ITEM_TITLE, .start = 0, .length = 14 },	/* "osmocom-analog" */
				{ .content_type = RDS_RTPLUS_CT_ITEM_ALBUM, .start = 15, .length = 12 },	/* "FM RDS Radio" */
			},
			.tag_count = 2,
		},
		/* eRT+ (Enhanced RadioText Plus) Configuration - Artist/Title tags
		 * IEC 62106-6:2018 Annex C: RT+ tags use CHARACTER positions (0-63 max)
		 * The 6-bit start marker limits tagging to first 64 CHARACTERS of eRT
		 * 
		 * eRT text: "osmocom-analog -- Analoge Funktechnik . Open Source FM RDS Encoder"
		 *            ^0               ^17                   ^40
		 * 
		 * Character positions (NOT byte positions):
		 *   - "osmocom-analog" at char 0-13 (14 chars)
		 *   - "Analoge Funktechnik" at char 17-35 (19 chars) */
		.ert_plus = {
			.enabled = 0,	/* Disabled for RT+ debugging */
			.carrier_group = RDS_GROUP_13A,	/* Group 13A for eRT+ ODA (different from RT+ on 11A) */
			.message = 0x0000,		/* cb=0, scb=0, template=0 (eRT+ default) */
			.toggle = 0,
			.item_running = 1,
			.tags = {
				{ .content_type = RDS_RTPLUS_CT_ITEM_ARTIST, .start = 0, .length = 14 },	/* "osmocom-analog" chars 0-13 */
				{ .content_type = RDS_RTPLUS_CT_ITEM_TITLE, .start = 17, .length = 19 },	/* "Analoge Funktechnik" chars 17-35 */
			},
			.tag_count = 2,
		},
		/* eRT (Enhanced RadioText) Configuration with UTF-8
		 * IEC 62106-6:2018 Annex C: eRT supports 128 bytes (32 segments x 4 bytes)
		 * but RT+ can only tag first 64 CHARACTERS
		 * 
		 * This text uses UTF-8 em-dash and middle dot to demonstrate
		 * eRT's extended character support beyond basic ASCII RadioText.
		 * 65 characters, 69 bytes (em-dash = 3 bytes, middle dot = 2 bytes)
		 * Terminated with CR if < 128 bytes */
		.ert = {
			.enabled = 0,	/* Disabled -- eRT eats 30% bandwidth, most receivers don't support it */
			.carrier_group = RDS_GROUP_12A,	/* Group 12A for eRT ODA (RT+ uses 11A) */
			.message = RDS_ERT_3A_MSG_UTF8_LTR_E3,	/* UTF-8 encoding, LTR direction, E3 chartable */
			.text = "osmocom-analog — Analoge Funktechnik · Open Source FM RDS Encoder",
		},
		/* ============================================================
		 * RT+ (RadioText Plus) and eRT (Enhanced RadioText) Examples
		 * ============================================================
		 * RT+ and eRT are configured via runtime API after encoder init.
		 * These examples show comprehensive configurations with field
		 * descriptions indicating where each value comes from.
		 * ============================================================
		 * 
		 * EXAMPLE 1: RT+ (RadioText Plus) - Comprehensive Example
		 * ============================================================
		 * RT+ tags semantic segments within standard RadioText (64 chars).
		 * 
		 * RadioText (from preset .rt field):
		 *   "osmocom-analog FM Radio - Open Source Broadcast FM RDS Encoder!"
		 *   Position: 0         1         2         3         4         5
		 *             012345678901234567890123456789012345678901234567890123
		 * 
		 * RT+ Configuration (after encoder init):
		 *   // Register RT+ ODA on Group 11A (carrier_group=22)
		 *   rds_enc_oda_add(&radio->rds_enc, RDS_GROUP_11A, RDS_ODA_AID_RT_PLUS, 0x0000);
		 *   
		 *   // RT and RT+ are independent -- set each separately:
		 *   rds_enc_set_rt(enc, "Bohemian Rhapsody - Queen");
		 *   rds_enc_rtplus_set_tags(enc,
		 *       RDS_RTPLUS_CT_ITEM_TITLE, 0, 18,
		 *       RDS_RTPLUS_CT_ITEM_ARTIST, 21, 5);
		 *   rds_enc_rtplus_set_toggle(enc, !old);
		 *   rds_enc_rtplus_set_item_running(enc, 1);
		 * 
		 * ============================================================
		 * EXAMPLE 2: eRT (Enhanced RadioText) - Comprehensive Example
		 * ============================================================
		 * eRT extends RadioText to 128 bytes with UTF-8/UCS-2 support.
		 * 
		 * eRT Configuration (after encoder init):
		 *   // Register eRT ODA on Group 12A (carrier_group=24)
		 *   // Group 3A message bits:
		 *   //   Bit 0: encoding=1 (UTF-8, from eRT encoding setting)
		 *   //   Bit 1: direction=0 (LTR, from text direction setting)
		 *   //   Bits 5-2: chartable=0 (E3, from character table setting)
		 *   uint16_t ert_msg = (1 << 0) | (0 << 1) | (0 << 2);  // UTF-8, LTR, E3
		 *   rds_enc_oda_add(&radio->rds_enc, 24, RDS_ODA_AID_ERT, ert_msg);
		 *   
		 *   // Set eRT text (128 bytes max, UTF-8 encoded)
		 *   const char *ert_text = "Now Playing: Artist Name - Song Title | Next: Upcoming Show";
		 *   rds_enc_set_ert(&radio->rds_enc, (const uint8_t *)ert_text, strlen(ert_text));
		 * 
		 * ============================================================
		 * Carrier Group Codes Reference:
		 *   8A = 16,  8B = 17,  9A = 18,  9B = 19,
		 *  10A = 20, 10B = 21, 11A = 22, 11B = 23,
		 *  12A = 24, 12B = 25, 13A = 26, 13B = 27,
		 *  14A = 28, 14B = 29, 15A = 30, 15B = 31
		 * ============================================================
		 */
	},
	/* ============================================================
	 * DYNAMIC PS DEMO PRESETS
	 * ============================================================
	 * Three presets demonstrating the three historical scrolling
	 * patterns used by European broadcasters. Press 'f' to cycle.
	 * ============================================================ */
	{
		/* Pattern 1: Window shift (character scroll) - de facto standard.
		 * Text slides through the 8-char display one character at a time.
		 * Most common pattern used by European commercial stations. */
		.name     = "DynPS Scroll",
		.pi       = 0x6AD1,
		.ps       = "SCROLL  ",	/* Initial static PS (shown briefly during warmup) */
		.rt       = "Dynamic PS Scroll Demo - Character-by-character window shift",
		.pty      = 10,
		.ms       = 1,
		.dps      = {
			.text   = "NOW PLAYING BOHEMIAN RHAPSODY BY QUEEN",
			.mode   = RDS_DPS_SCROLL,
			.repeat = RDS_DPS_REPEAT_NORMAL,	/* 3 PS tx/step */
		},
	},
	{
		/* Pattern 2: Word-step scrolling - receiver-friendly.
		 * Full words swapped instead of character scrolling.
		 * Popular on German and Nordic broadcasts. */
		.name     = "DynPS Word",
		.pi       = 0x6AD2,
		.ps       = "WORDSTEP",
		.rt       = "Dynamic PS Word Demo - Word-aligned page stepping",
		.pty      = 10,
		.ms       = 1,
		.dps      = {
			.text   = "OSMOCOM ANALOG OPEN SOURCE FM RADIO",
			.mode   = RDS_DPS_WORD,
			.repeat = RDS_DPS_REPEAT_NORMAL,
		},
	},
	{
		/* Pattern 3: Paging / alternating messages.
		 * Fixed 8-char strings alternate. Pages separated by '|'.
		 * Considered least abusive by regulators. */
		.name     = "DynPS Page",
		.pi       = 0x6AD3,
		.ps       = "PAGING  ",
		.rt       = "Dynamic PS Page Demo - Alternating fixed messages",
		.pty      = 10,
		.ms       = 1,
		.dps      = {
			.text   = "RADIO 1 |HOT HITS|98.5 FM ",
			.mode   = RDS_DPS_PAGE,
			.repeat = RDS_DPS_REPEAT_SAFE,	/* 5 PS tx/step - slow alternation */
		},
	},
	{
		/* Fast page demo: repeat=1 pushes speed to the absolute limit.
		 * Each page shown for only one PS cycle (~0.7s). Designed to
		 * look good on alphanumeric segmented displays (8-char LCD/VFD).
		 *
		 * Uses '\n' as page delimiter so '|' can appear on display
		 * (vertical bars make great curtain/border effects on VFD).
		 *
		 * ASCII animation effects:
		 *   - Curtain open (||| bars part from center)
		 *   - Typewriter text reveal with blinking cursor
		 *   - Wipe transition (========)
		 *   - Center pop with sparkle burst
		 *   - Bouncing dot (ping-pong)
		 *   - Expanding brackets with text fill
		 *   - Curtain close (||| bars close)
		 *   - Slot machine spin
		 *   - Strobe flash finale
		 *
		 * ~80 pages at ~0.7s each = ~56s full cycle. */
		.name     = "DynPS Fast",
		.pi       = 0x6AD4,
		.ps       = "FASTPAGE",
		.rt       = "Dynamic PS Fast Page Demo - ASCII animation on 8-char display",
		.pty      = 10,
		.ms       = 1,
		.dps      = {
			.delimiter = '\n',
			.text   =
			/* --- Act 1: Curtain open (| bars part from center) --- */
			"||||||||\n"
			"|||  |||\n"
			"||    ||\n"
			"|      |\n"
			"        \n"
			/* --- Act 2: Typewriter reveal "OSMO FM" --- */
			"O_      \n"
			"OS_     \n"
			"OSM_    \n"
			"OSMO_   \n"
			"OSMO _  \n"
			"OSMO F_ \n"
			"OSMO FM \n"
			"OSMO FM \n"  /* hold */
			/* --- Act 3: Wipe right erases --- */
			"=SMO FM \n"
			"==MO FM \n"
			"===O FM \n"
			"==== FM \n"
			"=====FM \n"
			"======M \n"
			"======= \n"
			"========\n"
			/* --- Act 4: Wipe continues right, clears --- */
			" =======\n"
			"  ======\n"
			"   =====\n"
			"    ====\n"
			"     ===\n"
			"      ==\n"
			"       =\n"
			"        \n"
			/* --- Act 5: Center pop "RDS" --- */
			"   *    \n"
			"  *R*   \n"
			" * R *  \n"
			"  RDS   \n"
			"  RDS   \n"  /* hold */
			/* --- Act 6: Sparkle around RDS --- */
			"* RDS  *\n"
			" *RDS*  \n"
			"* RDS *.\n"
			".*RDS*. \n"
			". RDS . \n"
			"  RDS   \n"
			/* --- Act 7: Bouncing dot --- */
			".       \n"
			" .      \n"
			"  .     \n"
			"   .    \n"
			"    .   \n"
			"     .  \n"
			"      . \n"
			"       .\n"
			"      . \n"
			"     .  \n"
			"    .   \n"
			"   .    \n"
			"  .     \n"
			" .      \n"
			".       \n"
			/* --- Act 8: Expanding brackets reveal RADIO --- */
			"   ..   \n"
			"  .  .  \n"
			" .    . \n"
			"[      ]\n"
			"[ R    ]\n"
			"[ RA   ]\n"
			"[ RAD  ]\n"
			"[ RADI ]\n"
			"[RADIO ]\n"
			"[RADIO ]\n"  /* hold */
			/* --- Act 9: Curtain close (| bars close from edges) --- */
			"|RADIO |\n"
			"|RADIO |\n"
			"||ADIO||\n"
			"||DIO ||\n"
			"|||IO|||\n"
			"||||O|||\n"
			"||||||||\n"
			"        \n"
			/* --- Act 10: Slot machine spin --- */
			"--OPEN--\n"
			"=SOURCE=\n"
			"--OPEN--\n"
			"=SOURCE=\n"
			"  -FM-  \n"
			" =RDS=  \n"
			"  -FM-  \n"
			/* --- Act 11: Strobe flash finale --- */
			"*OSMO*FM\n"
			"        \n"
			"*OSMO*FM\n"
			"        \n"
			"*OSMO*FM",
			.mode   = RDS_DPS_PAGE,
			.repeat = 2,	/* 2 PS tx/step (~1.4s) - fast but readable */
		},
	},
	{
		.name     = "USA (RBDS)",
		/*.pi       = 0xABCD,*/	/* PI=Axxx = USA/RBDS region */
		/* RBDS PI Codes (NRSC-4-B):
		 *  1000 - 994F: Computed from Call Sign (e.g. WNYC -> 796E)
		 *  9950 - 9EFF: 3-Letter Call Signs
		 *  AFxx / A0xx: Linked Stations / Regional
		 *  Bxxx, Dxxx, Exxx: Linked National Networks */
		.callsign = "WNYC",	/* Popular call sign (derived PI=796E) */
		.ps       = "OsmoRBDS",
		/* 64-char RT (max for Group 2A) - use full capacity for demo */
		.rt       = "osmocom-analog FM Radio - Open Source Broadcast FM RDBS Encoder",
		.pty      = 9,		/* Top 40 (RBDS) */
		.ptyn     = "Top 40  ",
		.tp       = 0,
		.ms       = 1,
		.ecc      = 0xA0,	/* USA (RBDS region) with PI prefix A */
		.lang     = 9,		/* English */
		.af_method_a_str = "92.5, 97.5, 102.5",
		/* RBDS MF AF (ITU Region 2, NRSC-4-B, no LF broadcasting):
		 *   MF code = 16 + (freq_kHz - 530) / 10 (10 kHz spacing)
		 *   e.g. 1010 kHz -> code 64
		 * vs RDS (ITU Regions 1&3, EN 50067 Table 12):
		 *   LF: code 1-15 -> 144 + 9*code kHz (153-279 kHz)
		 *   MF: code 16-135 -> 522 + 9*(code-15) kHz (531-1602 kHz)
		 * Both encoded as [250, code] pair. Decodes fine with
		 * open-source RDS decoders, no hardware receiver to test. */
		/* .af_method_a_str = "92.5, 97.5, 102.5, MF1010", */
		/* Group 1A PIN - not used (0x0000 = most common value)
		 * Many US stations don't use PIN, so we demonstrate day=0 */
		.pin_day  = 0, .pin_hour = 0, .pin_minute = 0,
		/* group*_version omitted = AUTO: 0A (has AF), 2A (RT>32), 1A (has ECC) */
		/* RT+: "osmocom-analog FM Radio - Open Source Broadcast FM RDBS Encoder"
		 *       ^0                        ^27
		 * Tag1: stationname.long @0+24 "osmocom-analog FM Radio"
		 * Tag2: info.other @27+37 "Open Source Broadcast FM RDBS Encoder" */
		.rtplus = {
			.enabled = 1,
			.carrier_group = RDS_GROUP_11A,
			.message = 0x0000,
			.toggle = 0,
			.item_running = 1,
			.tags = {
				{ .content_type = RDS_RTPLUS_CT_STATIONNAME_LONG, .start = 0, .length = 24 },
				{ .content_type = RDS_RTPLUS_CT_INFO_OTHER, .start = 27, .length = 37 },
			},
			.tag_count = 2,
		},
	},
	/* ============================================================
	 * MINIMAL PRESET - Mandatory Group 0 Only
	 * ============================================================
	 * Demonstrates: Minimum compliant RDS stream.
	 * Only Group 0B transmitted (PS name with PI repeat).
	 * No RT, No ECC, No PTYN, No EON -> those groups won't transmit.
	 * Use case: Small station, minimal bandwidth.
	 * ============================================================ */
	{
		.name     = "Minimal",
		.pi       = 0x1234,
		.ps       = "MINIMAL ",
		.ms       = 1,
		.group0_version = RDS_GROUP_VERSION_B,  /* Force 0B (no AF) */
		/* All other fields omitted = 0 = no data -> only Group 0 transmits */
	},
	/* ============================================================
	 * MOBILE PRESET - B Versions for Fast PI Identification
	 * ============================================================
	 * Demonstrates: All B versions for improved mobile reception.
	 * PI repeat in Block C of every group helps receivers lock faster.
	 * Trade-off: Less data capacity (32-char RT, no ECC).
	 * Use case: Mobile/in-car listening, weak signal areas.
	 * ============================================================ */
	{
		.name     = "Mobile",
		.pi       = 0x5678,
		.ps       = "MOBILE  ",
		.rt       = "Fast cycling RadioText",  /* <=32 chars for 2B */
		.pty      = 10,
		.ms       = 1,
		.group0_version = RDS_GROUP_VERSION_B,  /* 0B: PI repeat */
		.group2_version = RDS_GROUP_VERSION_B,  /* 2B: 32-char, faster */
		/* No ECC/Lang -> Group 1 won't transmit */
	},
	/* ============================================================
	 * MIXED PRESET - AF List + Fast RadioText (0A + 2B)
	 * ============================================================
	 * Demonstrates: Mixed A/B for different group types.
	 * 0A for AF list (need Block C for frequencies).
	 * 2B for fast RadioText cycling (trade 64->32 chars for speed).
	 * Use case: Regional station with AF, wants quick RT updates.
	 * ============================================================ */
	{
		.name     = "AF + Fast RT",
		.pi       = 0x9ABC,
		.ps       = "MIXED   ",
		.rt       = "Quick updates via 2B",
		.pty      = 3,
		.ms       = 1,
		.af_method_a_str = "90.5, 93.5, 96.5",
		.group0_version = RDS_GROUP_VERSION_A,  /* 0A: need AF list */
		.group2_version = RDS_GROUP_VERSION_B,  /* 2B: faster RT cycling */
	},
	/* ============================================================
	 * AUTO DEMO PRESET - Let Data Decide A/B Versions
	 * ============================================================
	 * Demonstrates: Auto-detection from data (all version fields = 0).
	 * - No AF -> auto-selects 0B
	 * - RT <=32 chars -> auto-selects 2B
	 * - No ECC/Lang -> auto-selects 1B (if PIN set)
	 * Use case: Understanding auto-detection behavior.
	 * ============================================================ */
	{
		.name     = "Auto Demo",
		.pi       = 0xDEF0,
		.ps       = "AUTODEMO",
		.rt       = "Short text for 2B",  /* <=32 chars -> auto: 2B */
		.pty      = 5,
		.ms       = 1,
		.pin_day  = 20, .pin_hour = 12, .pin_minute = 0,  /* PIN set -> Group 1 transmits */
		/* No AF -> auto: 0B
		 * No ECC/Lang -> auto: 1B (PIN only)
		 * RT <=32 -> auto: 2B
		 * group*_version all 0 = AUTO */
	},
	{
		.name     = "Method B Test",
		.pi       = 0xAFB1,
		.ps       = "AFMETHB ",
		.rt       = "Testing RDS AF Method B with regional variants",
		.pty      = 15,
		.ecc      = 0xE0,
		.lang     = 9,
		.ms       = 1,
		/* AF Method B: Example from IEC 62106 S3.2.1.6.4
		 * List 1: Tuning 89.3 MHz, AFs: 99.5, 101.7, 88.8 (same), R102.6, R89.0 (regional)
		 * List 2: Tuning 99.5 MHz, AFs: 89.3, 100.9 (same), R104.8, R89.1 (regional) */
		.af_method_b_str = {
			"T89.3, 99.5, 101.7, 88.8, R102.6, R89.0",
			"T99.5, 89.3, 100.9, R104.8, R89.1",
		},
		.af_method_b_count = 2,
		.group0_version = RDS_GROUP_VERSION_A,
	},
	/* ============================================================
	 * EXTENDED CHARACTER DEMO - German (IEC 62106 Annex E)
	 * ============================================================
	 * Demonstrates: German umlauts and ß from RDS charset.
	 * Characters: ä (0x91), ö (0x97), ü (0x99), ß (0x8D)
	 *             Ä (0xD1), Ö (0xD7), Ü (0xD9)
	 * ============================================================ */
	{
		.name     = "German Demo",
		.pi       = 0xD314,
		.ps       = "WÜRZBÜRG",
		.rt       = "Größe, Müller, Schöne Grüße! Fünf Äpfel für Österreich.",
		.pty      = 10,
		.ptyn     = "Größe   ",	/* PTYN with ö, ß */
		.ms       = 1,
		.ecc      = 0xE0,	/* Germany */
		.lang     = 8,		/* German */
		/* RT+: info.weather example -- common on German radio
		 * "Größe, Müller, Schöne Grüße! Fünf Äpfel für Österreich."
		 *  ^0                           ^29
		 * Tag1: info.news @0+28 "Größe, Müller, Schöne Grüße!"
		 * Tag2: info.weather @29+27 "Fünf Äpfel für Österreich." */
		.rtplus = {
			.enabled = 1,
			.carrier_group = RDS_GROUP_11A,
			.message = 0x0000,
			.toggle = 0,
			.item_running = 1,
			.tags = {
				{ .content_type = RDS_RTPLUS_CT_INFO_NEWS, .start = 0, .length = 28 },
				{ .content_type = RDS_RTPLUS_CT_INFO_WEATHER, .start = 29, .length = 27 },
			},
			.tag_count = 2,
		},
	},
	/* ============================================================
	 * EXTENDED CHARACTER DEMO - French (IEC 62106 Annex E)
	 * ============================================================
	 * Demonstrates: French accented chars from RDS charset.
	 * Characters: à (0x81), é (0x82), è (0x83), ê (0x92), ë (0x93)
	 *             î (0x94), ï (0x95), ô (0x96), û (0x98), ù (0x89)
	 *             ç (0x9B), œ (0xF3)
	 * ============================================================ */
	{
		.name     = "French Demo",
		.pi       = 0xF201,
		.ps       = "CAFÉ  FM",
		.rt       = "Bienvenue à Noël! Très bel été, où êtes-vous? Ça va!",
		.pty      = 14,		/* Classical */
		.ptyn     = "Évén't  ",	/* PTYN with é */
		.ms       = 1,
		.ecc      = 0xE1,	/* France */
		.lang     = 15,		/* French */
		/* RT+: info.event + info.weather -- common on French radio
		 * "Bienvenue à Noël! Très bel été, où êtes-vous? Ça va!"
		 *  ^0                ^18
		 * Tag1: info.event @0+17 "Bienvenue à Noël!"
		 * Tag2: info.weather @18+15 "Très bel été, où" */
		.rtplus = {
			.enabled = 1,
			.carrier_group = RDS_GROUP_11A,
			.message = 0x0000,
			.toggle = 0,
			.item_running = 1,
			.tags = {
				{ .content_type = RDS_RTPLUS_CT_INFO_EVENT, .start = 0, .length = 17 },
				{ .content_type = RDS_RTPLUS_CT_INFO_WEATHER, .start = 18, .length = 15 },
			},
			.tag_count = 2,
		},
	},
	/* ============================================================
	 * EXTENDED CHARACTER DEMO - Spanish + Euro (IEC 62106 Annex E)
	 * ============================================================
	 * Demonstrates: Spanish ñ and symbols from RDS charset.
	 * Characters: ñ (0x9A), Ñ (0x8A), € (0xA9), ¿ (0xB9), ¡ (0x8E)
	 * ============================================================ */
	{
		.name     = "Spanish Demo",
		.pi       = 0xE502,
		.ps       = "ESPAÑA  ",
		.rt       = "¡Buenas Señor! ¿Cuánto? Mañana €100. ¡Niño pequeño!",
		.pty      = 6,		/* Drama */
		.ptyn     = "Señales ",	/* PTYN with ñ */
		.ms       = 1,
		.ecc      = 0xE2,	/* Spain */
		.lang     = 14,		/* Spanish */
	},
	/* ============================================================
	 * EXTENDED CHARACTER DEMO - Nordic (IEC 62106 Annex E)
	 * ============================================================
	 * Demonstrates: Norwegian/Danish/Swedish special characters.
	 * Characters: Å (0xE1), Æ (0xE2), Ø (0xE7)
	 *             å (0xF1), æ (0xF2), ø (0xF7)
	 * ============================================================ */
	{
		.name     = "Nordic Demo",
		.pi       = 0xF503,
		.ps       = "ÅRHUS FM",
		.rt       = "Velkommen! Ål, Æble, Øl fra København. Blåbær og Rødgrød!",
		.pty      = 12,		/* Light classical */
		.ptyn     = "Søndags ",	/* Sunday in Danish with ø */
		.ms       = 1,
		.ecc      = 0xE2,	/* Denmark/Norway */
		.lang     = 7,		/* Danish */
	},
	/* ============================================================
	 * EXTENDED CHARACTER DEMO - Greek (IEC 62106 Annex E)
	 * ============================================================
	 * Demonstrates: Greek letters available in RDS charset.
	 * Note: RDS Annex E has very limited Greek: alpha (0xA1), pi (0xA8)
	 * Real Greek stations use Latin transliteration for RDS.
	 * ============================================================ */
	{
		.name     = "Greek Demo",
		.pi       = 0x1F01,
		.ps       = "ATHINA  ",
		.rt       = "Kalimera! To α kai to π einai ellinika. FM Ellada!",
		.pty      = 11,		/* Rock music */
		.ptyn     = "Mousiki ",	/* Music in transliterated Greek */
		.ms       = 1,
		.ecc      = 0xE1,	/* Greece */
		.lang     = 18,		/* Greek */
	},
	/* ============================================================
	 * AF METHOD A STRING DEMO (IEC 62106 S3.2.1.6.3)
	 * ============================================================
	 * Demonstrates: Human-readable AF Method A string format.
	 * Format: "freq_mhz, freq_mhz, LFxxx, MFxxx"
	 * LF/MF count as 2 slots each (encoded as [250, code] pairs).
	 * LF/MF decodes fine with open-source decoders, no HW receiver to test.
	 * ============================================================ */
	{
		.name     = "AF Method A Demo",
		.pi       = 0xAF01,
		.ps       = "AF DEMO ",
		.rt       = "Testing AF Method A with VHF, LF, and MF frequencies!",
		.pty      = 15,
		.ms       = 1,
		.ecc      = 0xE0,	/* Germany */
		.lang     = 8,		/* German */
		/* AF Method A: VHF only -- LF/MF AF decodes fine with open-source
		 * RDS decoders but no hardware receiver to confirm tuning.
		 * EN 50067 Table 12 LF/MF codes (9 kHz, ITU Regions 1&3):
		 *   LF: code 1-15 -> freq = 144 + 9*code kHz (153-279 kHz)
		 *   MF: code 16-135 -> freq = 522 + 9*(code-15) kHz (531-1602 kHz)
		 * Encoded as [250, code] pair. */
		.af_method_a_str = "91.0, 95.5, 102.3, 88.1, 106.7",
		/* .af_method_a_str = "91.0, 95.5, 102.3, LF225, MF1008", */
	},
	/* ============================================================
	 * Paging: only what EN 50067 requires of a station plus radio
	 * paging. Selected for --rds-paging-scan (must stay last, see
	 * RDS_PRESET_PAGING).
	 *  - PI/PTY/TP in every group; PI from --pi, PTY 0 (none), TP 0
	 *  - PS in type 0 groups (3.1.3); no AF, so 0B (3.1.5.1)
	 *  - ECC from --rds-ecc in 1A (Annex D), 1A forced (paging codes)
	 *  - no LIC, no PIN, no RT/PTYN/EON/ODA: 1A is variant 2 with
	 *    ECC in block 4 (M.3.2.5.2.1)
	 * ============================================================ */
	{
		.name     = "Paging",
		.pi       = 0x6ACE,	/* placeholder, --pi overrides */
		.ps       = "PAGING  ",
		.pty      = 0,
		.tp       = 0,
		.ms       = 0,
		.group1_version = RDS_GROUP_VERSION_A,
	},
	/* End of presets */
};

#define RDS_PRESET_COUNT (sizeof(rds_presets) / sizeof(rds_presets[0]))
#define RDS_PRESET_PAGING (RDS_PRESET_COUNT - 1)

/* Programme Item Number (PIN) is defined per-preset in rds_preset_t (.pin_day,
 * .pin_hour, .pin_minute); group versions per-preset (group0/1/2_version). The
 * station settings outside the presets are in radio->opts (radio_opts_t). */

/* the station sends / receives (radio_opts_t tx / rx); neither set: the
 * SDR's TX-only / RX-only mode decides, as before */
static int radio_sends(const radio_t *radio)
{
	if (radio->opts.tx || radio->opts.rx)
		return radio->opts.tx;
	return !sdr_config || !sdr_config->rx_only;
}

static int radio_receives(const radio_t *radio)
{
	if (radio->opts.tx || radio->opts.rx)
		return radio->opts.rx;
	return !sdr_config || !sdr_config->tx_only;
}

void radio_opts_init(radio_opts_t *opts)
{
	memset(opts, 0, sizeof(*opts));
	opts->rds_ct = 1;	/* Clock-Time enabled */
	opts->rds_rx_paging = RDS_RX_PAGING_AUTO;
	opts->polyphase = 1;	/* the flat resampler (--linear-resampler: the older one) */
	opts->rx_soft_mute_db = RX_SOFT_MUTE_DEFAULT_DB;
	opts->mpx_scale = 75000.0;
	opts->rx_blend_stereo = RX_BLEND_CNR_STEREO;
	opts->rx_blend_mono = RX_BLEND_CNR_MONO;
	opts->rx_blend_hf_mono = RX_BLEND_CNR_HF_MONO;
	opts->rx_blend_attack_s = RX_STEREO_ATTACK_S;
	opts->rx_blend_release_s = RX_STEREO_RELEASE_S;
	subaud_enc_cfg_defaults(&opts->tx_subaud, 5000.0);
	subaud_dec_cfg_defaults(&opts->rx_subaud);
	txctl_cfg_defaults(&opts->tx_ctl);
	msgrec_cfg_defaults(&opts->rx_rec);
}

/*
 * The transmitter's keying (libtxctl) and the received messages (libmsgrec)
 */

static void radio_err(char *err, size_t len, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void radio_err(char *err, size_t len, const char *fmt, ...)
{
	char buf[512];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	LOGP(DRADIO, LOGL_NOTICE, "%s\n", buf);
	if (err && len)
		snprintf(err, len, "%s", buf);
}

int radio_tx_key(radio_t *radio, int on, char *err, size_t len)
{
	if (err && len)
		err[0] = '\0';
	if (on)
		return txctl_key(&radio->txctl);
	if (radio->txctl.cfg.always) {
		txctl_cfg_t c = radio->txctl.cfg;

		c.always = 0;
		txctl_apply(&radio->txctl, &c);
		radio_err(err, len, "TX: always off (unkeyed)");
	}
	return txctl_unkey(&radio->txctl);
}

/* a file to send: the transmitter's audio rate, 1 or 2 channels; its length in signal samples */
static int radio_tx_file_len(radio_t *radio, const char *file, int64_t *len, char *err, size_t elen)
{
	wave_play_t p;
	wave_info_t info;
	int rate = (int)radio->tx_audio_samplerate, ch = radio->tx_audio_channels, rc;

	memset(&p, 0, sizeof(p));
	rc = wave_create_playback(&p, file, &rate, &ch, 1.0);
	if (rc < 0) {
		radio_err(err, elen, "TX: '%s' cannot be played (%s; the transmitter takes %.0f Hz)", file, strerror(-rc), radio->tx_audio_samplerate);
		return rc;
	}
	rc = wave_get_info(&p, &info);
	wave_destroy_playback(&p);
	if (rc < 0 || info.frames <= 0) {
		radio_err(err, elen, "TX: '%s': its length is not known", file);
		return -EINVAL;
	}
	*len = (int64_t)llround((double)info.frames * radio->signal_samplerate / radio->tx_audio_samplerate);
	return 0;
}

int radio_tx_play(radio_t *radio, const char *file, char *err, size_t len)
{
	int64_t n;
	int rc;

	if (err && len)
		err[0] = '\0';
	rc = radio_tx_file_len(radio, file, &n, err, len);
	if (rc < 0)
		return rc;
	rc = txctl_play(&radio->txctl, file, n, 1.0);
	if (rc < 0)
		radio_err(err, len, "TX: '%s' not queued (%s)", file, strerror(-rc));
	else
		LOGP(DRADIO, LOGL_NOTICE, "TX: '%s' (%.1f s) queued\n", file, n / radio->signal_samplerate);
	return rc;
}

int radio_tx_schedule(radio_t *radio, const char *when, double seconds, const char *file, char *err, size_t len)
{
	double in;
	int64_t n = 0, at;
	int rc;

	if (err && len)
		err[0] = '\0';
	/* the program's time (the sample clock in a run from and to files) */
	rc = txctl_parse_when(when, get_time(), &in);
	if (rc < 0) {
		radio_err(err, len, "TX schedule: '%s' is %s (+<seconds>, HH:MM[:SS], YYYY-MM-DDTHH:MM[:SS] or @<unix seconds>)", when,
			  (rc == -ERANGE) ? "in the past" : "not a time");
		return rc;
	}
	if (!(seconds >= 0.0) || (!file && !(seconds > 0.0))) {
		radio_err(err, len, "TX schedule: how long (seconds) is missing");
		return -EINVAL;
	}
	if (file) {
		rc = radio_tx_file_len(radio, file, &n, err, len);
		if (rc < 0)
			return rc;
	}
	/* the wall clock once: from now in samples sent */
	at = radio->txctl.st.now + (int64_t)llround(in * radio->signal_samplerate);
	rc = txctl_schedule(&radio->txctl, at, (int64_t)llround(seconds * radio->signal_samplerate), file, n, 1.0);
	if (rc < 0)
		radio_err(err, len, "TX schedule: not queued (%s)", strerror(-rc));
	else
		LOGP(DRADIO, LOGL_NOTICE, "TX: %s in %.1f s for %.1f s queued\n", file ? file : "live audio", in,
		     (file && seconds <= 0.0) ? n / radio->signal_samplerate : seconds);
	return rc;
}

int radio_tx_queue_text(radio_t *radio, const char *text, char *err, size_t len)
{
	char buf[TXCTL_NAME_MAX + 64], *a, *b, *save = NULL;

	if (!strncmp(text, "play ", 5))
		return radio_tx_play(radio, text + 5, err, len);
	if (!strncmp(text, "schedule ", 9)) {
		snprintf(buf, sizeof(buf), "%s", text + 9);
		a = strtok_r(buf, ",", &save);
		b = strtok_r(NULL, ",", &save);
		if (!a || !b) {
			radio_err(err, len, "TX schedule: '%s': <when>,<seconds>[,<file>] expected", text + 9);
			return -EINVAL;
		}
		return radio_tx_schedule(radio, a, atof(b), (save && *save) ? save : NULL, err, len);
	}
	radio_err(err, len, "TX: '%s': play or schedule expected", text);
	return -EINVAL;
}

int radio_tx_apply(radio_t *radio, const txctl_cfg_t *c, char *err, size_t len)
{
	const char *bad = NULL;
	int rc = txctl_cfg_check(c, &bad);

	if (err && len)
		err[0] = '\0';
	if (rc < 0) {
		radio_err(err, len, "TX control: %s is not valid", bad ? bad : "a setting");
		return rc;
	}
	return txctl_apply(&radio->txctl, c);
}

static const char *const txctl_state_names[] = { "idle", "on", "tail", "gap", "always" };

void radio_tx_status_line(radio_t *radio, char *buf, size_t len)
{
	txctl_status_t s;
	double r = radio->signal_samplerate;

	txctl_get_status(&radio->txctl, &s);
	snprintf(buf, len, "state=%s keyed=%d since=%.2f src=%s file=%s left=%.2f queued=%d next_in=%.2f batches=%lu files=%lu trimmed=%lu dropped=%lu",
		 txctl_state_names[s.state], s.keyed, (s.now - s.since) / r,
		 (const char *[]){ "none", "live", "file" }[s.src], s.file[0] ? s.file : "-",
		 (s.left >= 0) ? s.left / r : -1.0, s.queued, (s.next_at >= 0) ? (s.next_at - s.now) / r : -1.0,
		 s.batches, s.files, s.trimmed, s.dropped);
}

int radio_rx_record_apply(radio_t *radio, const msgrec_cfg_t *c, char *err, size_t len)
{
	const char *bad = NULL;
	subaud_dec_cfg_t dc;
	int rc;

	if (err && len)
		err[0] = '\0';
	rc = msgrec_cfg_check(c, &bad);
	if (rc < 0) {
		radio_err(err, len, "RX record: %s is not valid", bad ? bad : "a setting");
		return rc;
	}
	subaud_dec_get_cfg(&radio->rx_subaud, &dc);
	if (c->on && (radio->modulation != MODULATION_FM || (dc.mode == SUBAUD_OFF && radio->rx_sql.cfg.mode == FMSQL_OFF))) {
		radio_err(err, len, "RX record: a message is a squelch's opening: it needs CTCSS / DCS (--ctcss, --dcs, --rx-subaudible) or the noise squelch (--squelch, --rx-squelch)");
		return -EINVAL;
	}
	rc = msgrec_apply(&radio->rx_rec, c);
	if (rc == 0 && !c->on)
		radio->rx_rec_active = 0;
	if (rc == 0 && c->on)
		LOGP(DRADIO, LOGL_NOTICE, "RX record: each message into %s (the newest %d kept)\n", radio->rx_rec.st.dir, c->keep);
	return rc;
}

int radio_rx_squelch_apply(radio_t *radio, const fmsql_cfg_t *c, char *err, size_t len)
{
	const char *bad = NULL;
	int rc;

	if (err && len)
		err[0] = '\0';
	rc = fmsql_cfg_check(c, &bad);
	if (rc < 0) {
		radio_err(err, len, "RX squelch: %s is not valid", bad ? bad : "a setting");
		return rc;
	}
	if (c->mode != FMSQL_OFF && !radio->rx_sql_init) {
		radio_err(err, len, "RX squelch: needs mono FM with room for a noise band above the audio (-B + 800 Hz .. 0.9 x (-D + -B))");
		return -EINVAL;
	}
	if (!radio->rx_sql_init)
		return 0;
	rc = fmsql_apply(&radio->rx_sql, c);
	if (rc == 0 && c->mode != FMSQL_OFF)
		LOGP(DRADIO, LOGL_NOTICE, "RX squelch: noise, opens at %.1f dB SINAD, closes below %.1f (noise band %.0f .. %.0f Hz)\n",
		     c->open_db, c->close_db, radio->rx_sql.st.band_lo, radio->rx_sql.st.band_hi);
	return rc;
}

int radio_rx_am_squelch_apply(radio_t *radio, const amsql_cfg_t *c, char *err, size_t len)
{
	const char *bad = NULL;
	int rc;

	if (err && len)
		err[0] = '\0';
	rc = amsql_cfg_check(c, &bad);
	if (rc < 0) {
		radio_err(err, len, "RX AM squelch: %s is not valid", bad ? bad : "a setting");
		return rc;
	}
	if (c->mode != AMSQL_OFF && !radio->rx_amsql_init) {
		radio_err(err, len, "RX AM squelch: needs AM (DSB) with room for noise bands beside the channel");
		return -EINVAL;
	}
	if (!radio->rx_amsql_init)
		return 0;
	rc = amsql_apply(&radio->rx_amsql, c);
	if (rc == 0 && c->mode != AMSQL_OFF)
		LOGP(DRADIO, LOGL_NOTICE, "RX AM squelch: carrier, opens at %.1f dB carrier-to-noise in the channel, closes below %.1f (%d noise bands)\n",
		     c->open_db, c->close_db, radio->rx_amsql.st.bands);
	return rc;
}

void radio_rx_record_status_line(radio_t *radio, char *buf, size_t len)
{
	msgrec_status_t s;

	msgrec_get_status(&radio->rx_rec, &s);
	snprintf(buf, len, "on=%d recording=%d name=%s length=%.2f dir=%s messages=%lu short=%lu deleted=%lu errors=%lu",
		 radio->rx_rec.cfg.on, s.recording, s.name[0] ? s.name : "-", s.length_s, s.dir, s.messages, s.short_dropped, s.deleted, s.errors);
}

/* ---- SCA subcarriers (libsca): TX after RDS into the multiplex, RX from it where RDS is decoded */

#define RADIO_SCA_AUDIO_RATE	48000	/* RX audio, and TX without a file */
#define RADIO_SCA_LOG_S		10.0	/* a status line per subcarrier this often (RX) */

static void radio_conceal_fade(uint8_t *spl, int len, void *priv);

static int radio_sca_buf(struct radio_sca *s, int n)
{
	if (n > s->buf_size) {
		sample_t *b = realloc(s->buf, n * sizeof(*b));

		if (!b)
			return -ENOMEM;
		s->buf = b;
		s->buf_size = n;
	}
	return 0;
}

static const char *radio_sca_chan_name(int ch)
{
	return (ch == SCA_CH_LEFT) ? "left" : (ch == SCA_CH_RIGHT) ? "right" : "mono";
}

/* a subcarrier's sound card: opened once a way (another subcarrier on it shares it); the main
 * programme's card cannot be opened twice */
static int radio_sca_card_open(radio_t *radio, const char *name, int play, const char *main_dev)
{
	struct radio_sca_card *cd;
	int k;

	for (k = 0; k < radio->sca_card_n; k++)
		if (radio->sca_card[k].play == play && !strcmp(radio->sca_card[k].name, name))
			return k;
	if (main_dev && !strcmp(main_dev, name)) {
		LOGP(DRADIO, LOGL_ERROR, "SCA: '%s' is the main programme's %s device (-a): a card is opened once, give the subcarrier another\n",
		     name, play ? "playback" : "capture");
		return -EBUSY;
	}
#ifdef HAVE_ALSA
	cd = &radio->sca_card[radio->sca_card_n];
	memset(cd, 0, sizeof(*cd));
	snprintf(cd->name, sizeof(cd->name), "%s", name);
	cd->play = play;
	for (cd->channels = 2; cd->channels >= 1; cd->channels--) {
		cd->sound = sound_open(play ? SOUND_DIR_PLAY : SOUND_DIR_REC, name, NULL, NULL, NULL, cd->channels, 0.0, RADIO_SCA_AUDIO_RATE,
				       radio->buffer_size, 1.0, 1.0, 0.0, 2.0);
		if (cd->sound)
			break;
	}
	if (!cd->sound) {
		LOGP(DRADIO, LOGL_ERROR, "SCA: the sound card '%s' cannot be opened for %s\n", name, play ? "playback" : "capture");
		return -EIO;
	}
	LOGP(DRADIO, LOGL_NOTICE, "SCA: sound card '%s' for %s, %d channel(s), %d Hz\n", name, play ? "RX (playback)" : "TX (capture)", cd->channels,
	     RADIO_SCA_AUDIO_RATE);
	return radio->sca_card_n++;
#else
	(void)cd;
	LOGP(DRADIO, LOGL_ERROR, "SCA: no sound card support compiled in ('%s')\n", name);
	return -ENOTSUP;
#endif
}

static int radio_sca_link_init(struct radio_sca_link *l, int card)
{
	int rc;

	memset(l, 0, sizeof(*l));
	l->card = card;
	rc = asrc_init(&l->asrc, 1, RADIO_SCA_AUDIO_RATE, 0.050 * RADIO_SCA_AUDIO_RATE, 0.0, 0.0);
	if (rc < 0)
		return rc;
	l->asrc_on = 1;
	rc = jitter_create(&l->dejitter, "sca", RADIO_SCA_AUDIO_RATE, 0.050, 0.500, JITTER_FLAG_NONE);
	if (rc < 0)
		return rc;
	l->jitter_on = 1;
	return 0;
}

static void radio_sca_link_exit(struct radio_sca_link *l, double freq, const char *way)
{
	if (l->asrc_on) {
		LOGP(DRADIO, LOGL_INFO, "SCA %.0f Hz %s audio clock: %+.1f ppm against the sound card, %d re-centres\n", freq, way, asrc_ppm(&l->asrc),
		     l->asrc.recentres);
		asrc_exit(&l->asrc);
	}
	if (l->jitter_on)
		jitter_destroy(&l->dejitter);
	free(l->abuf);
	memset(l, 0, sizeof(*l));
	l->card = -1;
}

/* the fill after the audio was taken (the newest sample's end less the read position): the
 * ASRC holds it at 50 ms */
static void radio_sca_link_update(struct radio_sca_link *l, int taken, double freq, const char *way)
{
	struct timespec ts;
	double fill;

	if (!l->dejitter.window_valid)
		return;
	fill = (double)(int32_t)(l->ts - l->dejitter.window_timestamp);
	clock_gettime(CLOCK_MONOTONIC, &ts);
	asrc_update(&l->asrc, fill, ts.tv_sec + ts.tv_nsec * 1e-9);
	l->log_s += (double)taken / RADIO_SCA_AUDIO_RATE;
	if (l->log_s >= 10.0) {
		l->log_s = 0.0;
		LOGP(DRADIO, LOGL_INFO, "SCA %.0f Hz %s audio clock: %+.1f ppm against the sound card, buffer %.1f ms (target 50), %d re-centres\n",
		     freq, way, asrc_ppm(&l->asrc), fill * 1000.0 / RADIO_SCA_AUDIO_RATE, l->asrc.recentres);
	}
}

/* n samples (mono) through the link's ASRC into its jitter buffer */
static void radio_sca_link_save(struct radio_sca_link *l, sample_t *in, int n)
{
	sample_t *src[1] = { in }, *dst[1];
	jitter_frame_t *jf;
	int max, m;

	if (n <= 0)
		return;
	max = asrc_max_out(&l->asrc, n);
	if (max > l->abuf_size) {
		sample_t *b = realloc(l->abuf, max * sizeof(*b));

		if (!b)
			return;
		l->abuf = b;
		l->abuf_size = max;
	}
	dst[0] = l->abuf;
	m = asrc_process(&l->asrc, src, n, dst, max);
	if (m <= 0)
		return;
	jf = jitter_frame_alloc(NULL, NULL, (uint8_t *)l->abuf, m * sizeof(*l->abuf), 0, l->seq, l->ts, 123);
	if (jf)
		jitter_save(&l->dejitter, jf);
	l->seq++;
	l->ts += m;
}

/* n samples out of the link's jitter buffer (a gap fades to silence) */
static void radio_sca_link_load(struct radio_sca_link *l, sample_t *out, int n)
{
	if (n <= 0)
		return;
	jitter_load_samples(&l->dejitter, (uint8_t *)out, n, sizeof(*out), radio_conceal_fade, &l->conceal);
	if (!l->dejitter.in_conceal) {
		l->conceal.active = 0;
		l->conceal.last = out[n - 1];
	}
}

static int radio_sca_card_buf(struct radio_sca_card *cd, int n)
{
	int c;

	if (n <= cd->buf_size)
		return 0;
	for (c = 0; c < 2; c++) {
		sample_t *b = realloc(cd->buf[c], n * sizeof(*b));

		if (!b)
			return -ENOMEM;
		cd->buf[c] = b;
	}
	cd->buf_size = n;
	return 0;
}

static void radio_sca_exit(radio_t *radio)
{
	int k;

	for (k = 0; k < SCA_MAX; k++) {
		struct radio_sca *s = &radio->sca[k];

		if (s->tx_on) {
			sca_tx_status_t st;

			sca_tx_get_status(&s->tx, &st);
			if (st.limited)
				LOGP(DRADIO, LOGL_NOTICE, "SCA %.0f Hz TX: scaler %lu samples below gain 1 (least %.3f), peak %.3f of the rated deviation\n",
				     s->tx.cfg.freq, st.limited, st.gain_min, st.peak);
			sca_tx_exit(&s->tx);
			s->tx_on = 0;
		}
		if (s->rx_on) {
			sca_rx_exit(&s->rx);
			s->rx_on = 0;
		}
		if (s->play_open) {
			wave_destroy_playback(&s->play);
			s->play_open = 0;
		}
		if (s->rec_open) {
			wave_destroy_record(&s->rec);
			s->rec_open = 0;
		}
		free(s->buf);
		s->buf = NULL;
		s->buf_size = 0;
		if (s->tx_link.card >= 0 && s->tx_link.asrc_on)
			radio_sca_link_exit(&s->tx_link, s->tx.cfg.freq, "TX");
		if (s->rx_link.card >= 0 && s->rx_link.asrc_on)
			radio_sca_link_exit(&s->rx_link, s->rx.cfg.freq, "RX");
	}
	for (k = 0; k < radio->sca_card_n; k++) {
		struct radio_sca_card *cd = &radio->sca_card[k];

#ifdef HAVE_ALSA
		if (cd->sound)
			sound_close(cd->sound);
#endif
		cd->sound = NULL;
		free(cd->buf[0]);
		free(cd->buf[1]);
		cd->buf[0] = cd->buf[1] = NULL;
		cd->buf_size = 0;
	}
	radio->sca_card_n = 0;
}

static int radio_sca_init(radio_t *radio, const char *main_tx_dev, const char *main_rx_dev)
{
	int k, rc;

	for (k = 0; k < SCA_MAX; k++)
		radio->sca[k].tx_link.card = radio->sca[k].rx_link.card = -1;
	for (k = 0; k < radio->sca_n; k++) {
		const sca_cfg_t *c = &radio->opts.sca[k];
		struct radio_sca *s = &radio->sca[k];
		char src[200], dst[200];
		int fa = RADIO_SCA_AUDIO_RATE;

		snprintf(src, sizeof(src), "-");
		snprintf(dst, sizeof(dst), "-");
		if (radio_sends(radio)) {
			if (c->tx_dev[0] && c->tx_file[0]) {
				LOGP(DRADIO, LOGL_ERROR, "SCA %.0f Hz: tx-dev or tx-file, not both\n", c->freq);
				return -EINVAL;
			}
			if (c->tx_dev[0]) {
				rc = radio_sca_card_open(radio, c->tx_dev, 0, main_tx_dev);
				if (rc < 0)
					return rc;
				rc = radio_sca_link_init(&s->tx_link, rc);
				if (rc < 0)
					return rc;
				snprintf(src, sizeof(src), "sound card %s (%s)", c->tx_dev, radio_sca_chan_name(c->tx_ch));
			}
			if (c->tx_file[0]) {
				int rate = 0, ch = 0;

				memset(&s->play, 0, sizeof(s->play));
				rc = wave_create_playback(&s->play, c->tx_file, &rate, &ch, 1.0);
				if (rc < 0) {
					LOGP(DRADIO, LOGL_ERROR, "SCA %.0f Hz: tx-file '%s' cannot be played (%s)\n", c->freq, c->tx_file, strerror(-rc));
					return rc;
				}
				s->play_open = 1;
				s->play_channels = ch;
				wave_set_loop(&s->play, 1);
				fa = rate;
				snprintf(src, sizeof(src), "file %s (%d Hz, %d ch, %s, in a loop)", c->tx_file, rate, ch, radio_sca_chan_name(c->tx_ch));
			}
			if (!c->tx_file[0] && !c->tx_dev[0])
				snprintf(src, sizeof(src), "silence (no tx-dev or tx-file)");
			rc = sca_tx_init(&s->tx, fa, radio->signal_samplerate, c);
			if (rc < 0) {
				LOGP(DRADIO, LOGL_ERROR, "SCA %.0f Hz: TX cannot be set up at %d Hz audio / %.0f Hz signal (the audio rate must exceed 2 x (deviation + 5 kHz))\n",
				     c->freq, fa, radio->signal_samplerate);
				return rc;
			}
			s->tx_on = 1;
		}
		if (radio_receives(radio)) {
			if (c->rx_dev[0]) {
				rc = radio_sca_card_open(radio, c->rx_dev, 1, main_rx_dev);
				if (rc < 0)
					return rc;
				rc = radio_sca_link_init(&s->rx_link, rc);
				if (rc < 0)
					return rc;
			}
			rc = sca_rx_init(&s->rx, radio->signal_samplerate, RADIO_SCA_AUDIO_RATE, c);
			if (rc < 0) {
				LOGP(DRADIO, LOGL_ERROR, "SCA %.0f Hz: RX cannot be set up at %.0f Hz signal\n", c->freq, radio->signal_samplerate);
				return rc;
			}
			s->rx_on = 1;
			if (c->rx_file[0]) {
				rc = wave_create_record(&s->rec, c->rx_file, RADIO_SCA_AUDIO_RATE, 1, 1.0);
				if (rc < 0) {
					LOGP(DRADIO, LOGL_ERROR, "SCA %.0f Hz: rx-file '%s' cannot be written\n", c->freq, c->rx_file);
					return rc;
				}
				s->rec_open = 1;
			}
			snprintf(dst, sizeof(dst), "%s%s%s%s%s%s", c->rx_file[0] ? "file " : "", c->rx_file, c->rx_file[0] && c->rx_dev[0] ? " and " : "",
				 c->rx_dev[0] ? "sound card " : "", c->rx_dev, c->rx_dev[0] ? (c->rx_ch == SCA_CH_LEFT ? " (left)" : c->rx_ch == SCA_CH_RIGHT ? " (right)" : " (both channels)") : "");
			if (!dst[0])
				snprintf(dst, sizeof(dst), "measured only (no rx-dev or rx-file)");
		}
		{
			char emph[32];

			if (c->emph_us > 0.0)
				snprintf(emph, sizeof(emph), "%.0f us", c->emph_us);
			else
				snprintf(emph, sizeof(emph), "flat");
			LOGP(DRADIO, LOGL_NOTICE, "SCA %.0f Hz %s: +-%.0f Hz, %.1f %%, audio %.0f Hz, emphasis %s; TX %s; RX %s\n",
			     c->freq, c->mode == SCA_ON ? "on" : "off", c->deviation, c->injection, c->audio_bw, emph,
			     s->tx_on ? src : "-", s->rx_on ? dst : "-");
		}
	}
	return 0;
}

/* the subcarriers into the multiplex (n samples, units of the rated deviation) */
static void radio_sca_tx(radio_t *radio, sample_t *mpx, int n)
{
	sample_t *ch[WAVE_MAX_CHANNELS];
	int k, i, c;

#ifdef HAVE_ALSA
	/* the cards: read once, each subcarrier on it gets its channel (or the mix) through its
	 * ASRC into its jitter buffer */
	for (c = 0; c < radio->sca_card_n; c++) {
		struct radio_sca_card *cd = &radio->sca_card[c];
		int got, max = (int)((double)n * RADIO_SCA_AUDIO_RATE / radio->signal_samplerate) * 4 + 4800;

		if (cd->play || radio_sca_card_buf(cd, max) < 0)
			continue;
		got = sound_read(cd->sound, cd->buf, cd->buf_size, cd->channels, NULL);
		if (got < 0) {
			LOGP(DRADIO, LOGL_ERROR, "SCA: reading the sound card '%s' failed (%d)%s\n", cd->name, got, got == -EPIPE ? ", recovering" : "");
			continue;
		}
		for (k = 0; k < radio->sca_n; k++) {
			struct radio_sca *s = &radio->sca[k];

			if (!s->tx_on || s->tx_link.card != c || got <= 0 || radio_sca_buf(s, got) < 0)
				continue;
			for (i = 0; i < got; i++) {
				if (cd->channels == 1 || s->tx.cfg.tx_ch == SCA_CH_LEFT)
					s->buf[i] = cd->buf[0][i];
				else if (s->tx.cfg.tx_ch == SCA_CH_RIGHT)
					s->buf[i] = cd->buf[1][i];
				else
					s->buf[i] = 0.5 * (cd->buf[0][i] + cd->buf[1][i]);
			}
			radio_sca_link_save(&s->tx_link, s->buf, got);
		}
	}
#endif

	for (k = 0; k < radio->sca_n; k++) {
		struct radio_sca *s = &radio->sca[k];
		const sample_t *audio = NULL;
		int need;

		if (!s->tx_on)
			continue;
		need = sca_tx_need(&s->tx, n);
		if (s->tx_link.card >= 0 && need > 0) {
			/* taken also while off or on the tone: the card's buffer runs on */
			if (radio_sca_buf(s, need) < 0)
				continue;
			radio_sca_link_load(&s->tx_link, s->buf, need);
			radio_sca_link_update(&s->tx_link, need, s->tx.cfg.freq, "TX");
			audio = s->buf;
		}
		if (s->tx.cfg.mode != SCA_ON)
			continue;
		if (s->play_open && need > 0) {
			int nc = s->play_channels;

			if (radio_sca_buf(s, need * (nc + 1)) < 0)
				continue;
			for (c = 0; c < nc; c++)
				ch[c] = s->buf + (c + 1) * need;
			wave_read(&s->play, ch, need);
			/* the channel asked for, or all mixed */
			for (i = 0; i < need; i++) {
				if (nc == 1)
					s->buf[i] = ch[0][i];
				else if (s->tx.cfg.tx_ch == SCA_CH_LEFT)
					s->buf[i] = ch[0][i];
				else if (s->tx.cfg.tx_ch == SCA_CH_RIGHT)
					s->buf[i] = ch[1][i];
				else {
					double m = 0.0;

					for (c = 0; c < nc; c++)
						m += ch[c][i];
					s->buf[i] = m / nc;
				}
			}
			audio = s->buf;
		}
		sca_tx_process(&s->tx, audio, need, mpx, n);
	}
}

static void radio_sca_log(radio_t *radio, struct radio_sca *s, int level)
{
	sca_rx_status_t st;

	(void)radio;
	sca_rx_get_status(&s->rx, &st);
	LOGP(DRADIO, level, "SCA %.0f Hz RX readings: discriminator mean %+.1f Hz, rms %.0f Hz, peak %.0f Hz; level in the channel %.1f %%\n",
	     s->rx.cfg.freq, st.disc_mean_hz, st.disc_rms_hz, st.disc_peak_hz, st.chan_level);
}

/* the subcarriers from the multiplex (n samples, units of the rated deviation) */
static void radio_sca_rx(radio_t *radio, const sample_t *mpx, int n)
{
	int k, na;

	for (k = 0; k < radio->sca_n; k++) {
		struct radio_sca *s = &radio->sca[k];

		if (!s->rx_on || s->rx.cfg.mode != SCA_ON)
			continue;
		if (radio_sca_buf(s, sca_rx_max_out(&s->rx, n)) < 0)
			continue;
		na = sca_rx_process(&s->rx, mpx, n, s->buf);
		if (s->rec_open && na > 0) {
			sample_t *one[1] = { s->buf };

			wave_write(&s->rec, one, na);
		}
		if (s->rx_link.card >= 0)
			radio_sca_link_save(&s->rx_link, s->buf, na);
		s->log_at += (double)n / radio->signal_samplerate;
		if (s->log_at >= RADIO_SCA_LOG_S) {
			s->log_at = 0.0;
			radio_sca_log(radio, s, LOGL_INFO);
		}
	}
#ifdef HAVE_ALSA
	/* the cards: what each takes, from every subcarrier on it (its channel, or both), summed */
	for (int c = 0; c < radio->sca_card_n; c++) {
		struct radio_sca_card *cd = &radio->sca_card[c];
		int tosend, i;

		if (!cd->play)
			continue;
		tosend = sound_get_tosend(cd->sound, radio->signal_buffer_size);
		if (tosend == -EPIPE)
			tosend = sound_get_tosend(cd->sound, radio->signal_buffer_size);
		if (tosend <= 0 || radio_sca_card_buf(cd, tosend) < 0)
			continue;
		memset(cd->buf[0], 0, tosend * sizeof(sample_t));
		memset(cd->buf[1], 0, tosend * sizeof(sample_t));
		for (k = 0; k < radio->sca_n; k++) {
			struct radio_sca *s = &radio->sca[k];

			if (!s->rx_on || s->rx_link.card != c || radio_sca_buf(s, tosend) < 0)
				continue;
			radio_sca_link_load(&s->rx_link, s->buf, tosend);
			radio_sca_link_update(&s->rx_link, tosend, s->rx.cfg.freq, "RX");
			for (i = 0; i < tosend; i++) {
				if (cd->channels == 1 || s->rx.cfg.rx_ch != SCA_CH_RIGHT)
					cd->buf[0][i] += s->buf[i];
				if (cd->channels == 2 && s->rx.cfg.rx_ch != SCA_CH_LEFT)
					cd->buf[1][i] += s->buf[i];
			}
		}
		if (sound_write(cd->sound, cd->buf, NULL, tosend, NULL, NULL, cd->channels) < 0)
			LOGP(DRADIO, LOGL_ERROR, "SCA: writing to the sound card '%s' failed\n", cd->name);
	}
#endif
}

int radio_sca_apply(radio_t *radio, int idx, const sca_cfg_t *c, char *err, size_t len)
{
	sca_cfg_t all[SCA_MAX], *old;
	const char *bad = NULL;
	double total = 0.0, other_lo = 0.0, other_hi = 0.0;
	char why[256];
	int k, rc;

	if (err && len)
		err[0] = '\0';
	if (idx < 0 || idx >= radio->sca_n) {
		radio_err(err, len, "SCA: no subcarrier %d (there are %d)", idx, radio->sca_n);
		return -EINVAL;
	}
	old = &radio->opts.sca[idx];
	rc = sca_cfg_check(c, &bad);
	if (rc < 0) {
		radio_err(err, len, "SCA: %s is not valid", bad ? bad : "a setting");
		return rc;
	}
	if (strcmp(c->tx_dev, old->tx_dev) || strcmp(c->tx_file, old->tx_file) || strcmp(c->rx_dev, old->rx_dev) || strcmp(c->rx_file, old->rx_file)) {
		radio_err(err, len, "SCA: tx-dev, tx-file, rx-dev and rx-file are set at the start only");
		return -EINVAL;
	}
	memcpy(all, radio->opts.sca, sizeof(all));
	all[idx] = *c;
	for (k = 0; k < radio->sca_n; k++)
		if (all[k].mode == SCA_ON)
			total += all[k].injection / 100.0;
	if (total > radio->sca_total + 1e-9) {
		radio_err(err, len, "SCA: the subcarriers would take %.1f %%, the main programme was set up for %.1f %% (more needs a restart)",
			  total * 100.0, radio->sca_total * 100.0);
		return -ERANGE;
	}
	/* RDS (stream 0) at 57 +-2.4 kHz; RDS2's streams 1-3 (66.5 .. 76 kHz) are not sent, so they
	 * take no band */
	if (radio->rds || radio->rds2) {
		other_lo = 54600.0;
		other_hi = 59400.0;
	}
	if (sca_budget_check(radio->opts.sca_std, radio->stereo, radio->rds_level * 100.0, other_lo, other_hi, 0.0, all, radio->sca_n, why, sizeof(why)) < 0) {
		radio_err(err, len, "SCA: %s", why);
		return -ERANGE;
	}
	if (radio->sca[idx].tx_on && (rc = sca_tx_apply(&radio->sca[idx].tx, c)) < 0) {
		radio_err(err, len, "SCA %.0f Hz: TX cannot take it", c->freq);
		return rc;
	}
	if (radio->sca[idx].rx_on && (rc = sca_rx_apply(&radio->sca[idx].rx, c)) < 0) {
		radio_err(err, len, "SCA %.0f Hz: RX cannot take it", c->freq);
		return rc;
	}
	*old = *c;
	LOGP(DRADIO, LOGL_NOTICE, "SCA %d: %.0f Hz %s, +-%.0f Hz, %.1f %%, audio %.0f Hz, emphasis %.0f us\n",
	     idx, c->freq, c->mode == SCA_ON ? "on" : "off", c->deviation, c->injection, c->audio_bw, c->emph_us);
	return 0;
}

void radio_sca_status_line(radio_t *radio, int idx, char *buf, size_t len)
{
	struct radio_sca *s;
	sca_tx_status_t t;
	sca_rx_status_t r;
	const sca_cfg_t *c;

	if (idx < 0 || idx >= radio->sca_n) {
		snprintf(buf, len, "none");
		return;
	}
	s = &radio->sca[idx];
	c = &radio->opts.sca[idx];
	memset(&t, 0, sizeof(t));
	memset(&r, 0, sizeof(r));
	if (s->tx_on)
		sca_tx_get_status(&s->tx, &t);
	if (s->rx_on)
		sca_rx_get_status(&s->rx, &r);
	snprintf(buf, len, "index=%d freq=%.0f mode=%s dev=%.0f inj=%.1f tx=%d rx=%d disc_mean=%.1f disc_rms=%.0f disc_peak=%.0f chan_level=%.2f "
		 "tx_peak=%.3f tx_limited=%lu tx_gain_min=%.3f",
		 idx, c->freq, c->mode == SCA_ON ? "on" : "off", c->deviation, c->injection, s->tx_on, s->rx_on, r.disc_mean_hz,
		 r.disc_rms_hz, r.disc_peak_hz, r.chan_level, t.peak, t.limited, t.gain_min);
}

void radio_sca_reset_counters(radio_t *radio, int idx)
{
	if (idx >= 0 && idx < radio->sca_n && radio->sca[idx].tx_on)
		sca_tx_reset_counters(&radio->sca[idx].tx);
}

/* the received message: opens with the squelch, closes with it; its data */
static void radio_rx_record(radio_t *radio, sample_t **samples, int audio_num)
{
	subaud_dec_cfg_t dc;
	subaud_dec_status_t ds;
	int open;

	if (!radio->rx_rec.cfg.on || radio->modulation != MODULATION_FM)
		return;
	subaud_dec_get_cfg(&radio->rx_subaud, &dc);
	subaud_dec_get_status(&radio->rx_subaud, &ds);
	/* the tone / code squelch decides when set; else the noise squelch */
	if (dc.mode == SUBAUD_CTCSS || dc.mode == SUBAUD_DCS)
		open = ds.open;
	else if (radio->rx_sql.cfg.mode != FMSQL_OFF)
		open = radio->rx_sql.st.open;
	else
		open = (dc.mode == SUBAUD_ANY) && (ds.heard_hz > 0.0 || ds.heard_code >= 0);
	if (open && !radio->rx_rec_active) {
		radio->rx_rec_active = 1;
		radio->rx_rec_heard_hz = ds.heard_hz;
		radio->rx_rec_code = ds.heard_code;
		radio->rx_rec_sense = ds.heard_sense;
		radio->rx_rec_level_hz = ds.level_hz;
		radio->rx_rec_freq_err = ds.freq_err;
		radio->rx_rec_sinad = radio->rx_sql.st.sinad_db;
		radio->rx_rec_cnr_sum = 0.0;
		radio->rx_rec_cnr_n = 0;
		radio->rx_rec_cnr_min = 1e9;
		/* the program's time: an IQ file's own (its start time + samples) when read fast */
		msgrec_open(&radio->rx_rec, get_time());
	}
	if (radio->rx_rec_active && radio->rx_cnr.on && radio->rx_cnr.valid) {
		radio->rx_rec_cnr_sum += radio->rx_cnr.cnr_db;
		radio->rx_rec_cnr_n++;
		if (radio->rx_cnr.cnr_db < radio->rx_rec_cnr_min)
			radio->rx_rec_cnr_min = radio->rx_cnr.cnr_db;
	}
	if (radio->rx_rec_active && (open || radio->rx_rec.fp)) {
		/* the fields so far (a part split at max gets them) */
		char f[MSGREC_FIELDS_MAX];
		int n;
		double freq = radio->frequency_p ? *radio->frequency_p : radio->frequency;

		n = snprintf(f, sizeof(f), "\"frequency_hz\": %.0f,\n  \"modulation\": \"fm\",\n  \"deviation_hz\": %.0f,\n  \"squelch\": \"%s\"",
			     freq, radio->fm_deviation, (dc.mode == SUBAUD_CTCSS || dc.mode == SUBAUD_DCS) ? (dc.mode == SUBAUD_CTCSS ? "ctcss" : "dcs") :
			     (radio->rx_sql.cfg.mode != FMSQL_OFF) ? "noise" : "any");
		if (radio->rx_sql.cfg.mode != FMSQL_OFF)
			n += snprintf(f + n, sizeof(f) - n, ",\n  \"sinad_db_at_start\": %.1f", radio->rx_rec_sinad);
		if (radio->rx_rec_heard_hz > 0.0)
			n += snprintf(f + n, sizeof(f) - n, ",\n  \"ctcss_hz\": %.1f,\n  \"ctcss_error_percent\": %.2f", radio->rx_rec_heard_hz,
				      radio->rx_rec_freq_err * 100.0);
		if (radio->rx_rec_code >= 0 && radio->rx_rec_heard_hz <= 0.0)
			n += snprintf(f + n, sizeof(f) - n, ",\n  \"dcs\": \"%03o%s\"", radio->rx_rec_code, radio->rx_rec_sense ? "i" : "");
		if (radio->rx_rec_level_hz > 0.0)
			n += snprintf(f + n, sizeof(f) - n, ",\n  \"subaudible_deviation_hz\": %.0f", radio->rx_rec_level_hz);
		if (radio->rx_rec_cnr_n > 0)
			snprintf(f + n, sizeof(f) - n, ",\n  \"cnr_db\": %.1f,\n  \"cnr_min_db\": %.1f", radio->rx_rec_cnr_sum / radio->rx_rec_cnr_n,
				 radio->rx_rec_cnr_min);
		if (open) {
			msgrec_write(&radio->rx_rec, samples, audio_num);
			if (!radio->rx_rec.fp || radio->rx_rec.st.length_s < 0.5 || (radio->rx_rec.frames % (uint64_t)radio->rx_rec.rate) < (uint64_t)audio_num)
				msgrec_set_fields(&radio->rx_rec, f);
		} else {
			msgrec_status_t s;

			msgrec_close(&radio->rx_rec, f);
			msgrec_get_status(&radio->rx_rec, &s);
			LOGP(DRADIO, LOGL_NOTICE, "RX message %s: %.1f s\n", s.name, s.length_s);
		}
	}
	if (!open)
		radio->rx_rec_active = 0;
}

/* Apply current RDS preset to encoder (for runtime switching) */
/* Preset: identification, texts, programme type, flags, country, language and programme item number */
static void rds_preset_basic(radio_t *radio, const rds_preset_t *p, rds_encoder_t *enc)
{
	/* Update PI (will require receiver to re-sync) */
	uint16_t pi = p->pi;

	/* If PI is 0 in preset, try to derive from callsign */
	if (pi == 0 && p->callsign) {
		pi = rds_get_pi_from_callsign(p->callsign);
	}

	if (radio->opts.rds_pi)
		pi = radio->opts.rds_pi;
	else if (radio->opts.rds_callsign) {
		uint16_t cpi = rds_get_pi_from_callsign(radio->opts.rds_callsign);
		if (cpi) pi = cpi;
	}
	rds_enc_set_pi(enc, pi);
	
	/* Update PS using API */
	if (p->ps && p->ps[0] != '\0') {
		rds_enc_set_ps(enc, p->ps);
	} else {
		rds_enc_clear_ps(enc);
	}
	
	/* Update RadioText using the proper API which handles:
	 * - CR (0x0D) termination per EN 50067
	 * - A/B flag toggle to force receiver display update
	 * - Scheduler update for RT presence changes
	 * - RDS charset conversion from UTF-8 */
	if (p->rt && p->rt[0] != '\0') {
		rds_enc_set_rt(enc, p->rt);
	} else {
		rds_enc_clear_rt(enc);
	}
	
	/* Update PTY and PTYN using API */
	rds_enc_set_pty(enc, p->pty);
	if (p->ptyn && p->ptyn[0] != '\0') {
		rds_enc_set_ptyn(enc, p->ptyn);
	} else {
		rds_enc_clear_ptyn(enc);
	}
	
	/* Update traffic and mode flags using API */
	rds_enc_set_tp(enc, p->tp);
	rds_enc_set_ms(enc, p->ms);
	
	/* Update DI stereo flag based on broadcast mode (-S flag) */
	rds_enc_set_di_stereo(enc, radio->stereo);
	
	/* Update country codes using API (--rds-ecc overrides the preset) */
	if (radio->opts.rds_ecc != 0) {
		rds_enc_set_ecc(enc, radio->opts.rds_ecc);
	} else if (p->ecc != 0) {
		rds_enc_set_ecc(enc, p->ecc);
	} else {
		rds_enc_clear_ecc(enc);
	}
	if (p->lang != 0) {
		rds_enc_set_language(enc, p->lang);
	} else {
		rds_enc_clear_language(enc);
	}
	
	/* Update Group 1A PIN (Programme Item Number) for THIS station using API */
	if (p->pin_day != 0) {
		rds_enc_set_pin(enc, p->pin_day, p->pin_hour, p->pin_minute);
	} else {
		rds_enc_clear_pin(enc);
	}
}

/* Preset: alternative frequencies and other networks */
static void rds_preset_af_eon(const rds_preset_t *p, rds_encoder_t *enc)
{
	/* Update Alternative Frequencies using API */
	/* Clear existing AFs first */
	rds_enc_af_clear(enc);
	
	/* Load Method B if present (takes priority) */
	if (p->af_method_b_count > 0 && p->af_method_b_str[0]) {
		for (int i = 0; i < p->af_method_b_count && i < RDS_AF_METHOD_B_MAX_LISTS; i++) {
			if (p->af_method_b_str[i] && p->af_method_b_str[i][0]) {
				rds_enc_af_method_b_add(enc, p->af_method_b_str[i]);
			}
		}
	}
	
	/* Load Method A if no Method B */
	if (rds_enc_af_method_b_get_list_count(enc) == 0 && p->af_method_a_str && p->af_method_a_str[0]) {
		rds_enc_af_set_method_a(enc, p->af_method_a_str);
	}
	
	/* Update EON (Enhanced Other Networks) - Group 14A using API */
	rds_enc_eon_clear(enc);
	if (p->eon_count > 0) {
		for (int i = 0; i < p->eon_count && i < RDS_EON_MAX_ENTRIES; i++) {
			/* Add basic EON entry using API */
			if (rds_enc_eon_add(enc, p->eon[i].pi, p->eon[i].ps, p->eon[i].pty, p->eon[i].tp) == 0) {
				/* Set TA if needed */
				if (p->eon[i].ta) {
					rds_enc_eon_set_ta(enc, p->eon[i].pi, p->eon[i].ta);
				}
				
				/* The entry we just added, to set extended fields */
				{
					rds_eon_entry_t *eon = rds_enc_eon_ensure(enc, p->eon[i].pi);

					if (eon) {

						/* AF (variant 4) - convert to 0.1 MHz format */
						if (p->eon[i].af_count > 0) {
							for (int k = 0; k < p->eon[i].af_count && k < RDS_EON_MAX_AF; k++) {
								eon->af[k] = 875 + p->eon[i].af[k];  /* Convert code to 0.1MHz */
							}
							eon->af_count = p->eon[i].af_count;
						}
						
						/* Mapped AF (variants 5-9) */
						if (p->eon[i].mapped_af_count > 0) {
							for (int k = 0; k < p->eon[i].mapped_af_count && k < RDS_EON_MAX_MAPPED_AF; k++) {
								eon->mapped_af[k].tuned_af = p->eon[i].mapped_af[k].tuned;
								eon->mapped_af[k].on_af = p->eon[i].mapped_af[k].on;
							}
							eon->mapped_af_count = p->eon[i].mapped_af_count;
						}
						
						/* Linkage (variant 12) */
						eon->linkage_la = p->eon[i].linkage_la;
						eon->linkage_lsn = p->eon[i].linkage_lsn;
						
						/* PIN (variant 14) */
						eon->pin_day = p->eon[i].pin_day;
						eon->pin_hour = p->eon[i].pin_hour;
						eon->pin_minute = p->eon[i].pin_minute;
						
						/* Broadcaster data (variant 15) */
						eon->broadcaster_data = p->eon[i].broadcaster_data;
					}
				}
			}
		}
		rds_enc_eon_restart(enc);
	}
}

/* Preset: group versions A or B, RT+, eRT+ and eRT */
static void rds_preset_open_data(const rds_preset_t *p, rds_encoder_t *enc)
{
	/* --------------------------------------------------------
	 * Group Version Selection (A vs B)
	 * --------------------------------------------------------
	 * Priority: Manual override > Auto-detection
	 * AUTO (0) = detect from data, A (1) = force A, B (2) = force B
	 * -------------------------------------------------------- */
	
	{
		int use_0b, use_1b, use_2b;

		/* Group 0: 0A (with AF) vs 0B (PI repeat, no AF) */
		if (p->group0_version == RDS_GROUP_VERSION_AUTO)
			use_0b = (p->af_method_a_str == NULL || p->af_method_a_str[0] == '\0');  /* No AF -> 0B */
		else
			use_0b = (p->group0_version == RDS_GROUP_VERSION_B);

		/* Group 1: 1A (ECC/Lang/PIN) vs 1B (PIN only) */
		if (rds_enc_paging_get_enabled(enc))
			use_1b = 0;  /* radio paging codes are only in 1A */
		else if (p->group1_version == RDS_GROUP_VERSION_AUTO)
			use_1b = (rds_enc_get_ecc(enc) == 0 && p->lang == 0);  /* No ECC/Lang -> 1B */
		else
			use_1b = (p->group1_version == RDS_GROUP_VERSION_B);

		/* Group 2: 2A (64-char RT) vs 2B (32-char, faster) */
		if (p->group2_version == RDS_GROUP_VERSION_AUTO) {
			size_t rt_len = p->rt ? strlen(p->rt) : 0;
			use_2b = (rt_len > 0 && rt_len <= 32);  /* Short RT -> 2B */
		} else {
			use_2b = (p->group2_version == RDS_GROUP_VERSION_B);
		}
		rds_enc_set_group_versions(enc, use_0b, use_1b, use_2b);
	}
	
	/* Update RT+ (RadioText Plus) Configuration
	 *
	 * RT and RT+ are independent. RT is already set above.
	 * Per IEC 62106-6 A.5: 3A announces AID=0x4BD7 on carrier group,
	 * carrier group carries toggle + running + 2 tags. */
	if (p->rtplus.enabled) {
		/* Register RT+ ODA (adds 3A + carrier to scheduler) */
		rds_enc_oda_add(enc, p->rtplus.carrier_group, RDS_ODA_AID_RT_PLUS, p->rtplus.message);
		
		/* Set tags */
		if (p->rtplus.tag_count >= 1) {
			uint8_t ct2 = 0, s2 = 0, l2 = 0;
			if (p->rtplus.tag_count >= 2) {
				ct2 = p->rtplus.tags[1].content_type;
				s2 = p->rtplus.tags[1].start;
				l2 = p->rtplus.tags[1].length;
			}
			rds_enc_rtplus_set_tags(enc,
				p->rtplus.tags[0].content_type,
				p->rtplus.tags[0].start,
				p->rtplus.tags[0].length,
				ct2, s2, l2);
		}
		
		/* Set flags -- toggle=0 default per IEC 62106-6 A.5.3 NOTE 2 */
		rds_enc_rtplus_set_toggle(enc, p->rtplus.toggle);
		rds_enc_rtplus_set_item_running(enc, p->rtplus.item_running);
	} else {
		rds_enc_oda_remove(enc, RDS_ODA_AID_RT_PLUS);
		rds_enc_rtplus_clear_tags(enc);
	}
	
	/* Update eRT+ (Enhanced RadioText Plus) Configuration */
	if (p->ert_plus.enabled) {
		/* Register eRT+ ODA */
		rds_enc_oda_add(enc, p->ert_plus.carrier_group, RDS_ODA_AID_ERT_PLUS, p->ert_plus.message);
		
		/* Set eRT+ tags (1 or 2 tags) */
		if (p->ert_plus.tag_count >= 1) {
			uint8_t ct1 = p->ert_plus.tags[0].content_type;
			uint8_t start1 = p->ert_plus.tags[0].start;
			uint8_t len1 = p->ert_plus.tags[0].length;
			uint8_t ct2 = 0, start2 = 0, len2 = 0;
			if (p->ert_plus.tag_count >= 2) {
				ct2 = p->ert_plus.tags[1].content_type;
				start2 = p->ert_plus.tags[1].start;
				len2 = p->ert_plus.tags[1].length;
			}
			rds_enc_ertplus_set_tags(enc, ct1, start1, len1, ct2, start2, len2);
		}
		
		/* Apply toggle and item_running from preset */
		rds_enc_ertplus_set_item_running(enc, p->ert_plus.item_running);
		rds_enc_ertplus_set_toggle(enc, p->ert_plus.toggle);
		
		LOGP(DRADIO, LOGL_INFO, "RDS eRT+: Enabled on group %d%c with %d tag(s)\n",
		     p->ert_plus.carrier_group >> 1,
		     (p->ert_plus.carrier_group & 1) ? 'B' : 'A',
		     p->ert_plus.tag_count);
	} else {
		/* Remove eRT+ ODA if it was previously enabled */
		rds_enc_oda_remove(enc, RDS_ODA_AID_ERT_PLUS);
		rds_enc_ertplus_clear_tags(enc);
	}
	
	/* (the eRT from segment 0: rds_enc_restart above) */

	/* Update eRT (Enhanced RadioText) Configuration */
	if (p->ert.enabled && p->ert.text) {
		/* Register eRT ODA */
		rds_enc_oda_add(enc, p->ert.carrier_group, RDS_ODA_AID_ERT, p->ert.message);
		
		/* Set eRT text (UTF-8 encoded, up to 128 bytes)
		 * Note: rds_enc_set_ert() will handle UTF-8-aware truncation
		 * to avoid splitting multi-byte sequences */
		size_t ert_len = strlen(p->ert.text);
		rds_enc_set_ert(enc, (const uint8_t *)p->ert.text, ert_len);
		
		LOGP(DRADIO, LOGL_INFO, "RDS eRT: Enabled on group %d%c with %zu bytes (encoding=%s)\n",
		     p->ert.carrier_group >> 1,
		     (p->ert.carrier_group & 1) ? 'B' : 'A',
		     ert_len,
		     (p->ert.message & RDS_ERT_3A_ENCODING_MASK) == RDS_ERT_ENCODING_UTF8 ? "UTF-8" : "UCS-2");
	} else {
		/* Remove eRT ODA if it was previously enabled */
		rds_enc_oda_remove(enc, RDS_ODA_AID_ERT);
		rds_enc_clear_ert(enc);
	}
}

static void rds_apply_preset(radio_t *radio)
{
	const rds_preset_t *p = &rds_presets[radio->rds_current_preset];
	rds_encoder_t *enc = &radio->rds_enc;

	LOGP(DRADIO, LOGL_DEBUG, "RDS: Applying preset %d: %s\n", radio->rds_current_preset, p->name);
	
	rds_preset_basic(radio, p, enc);

	rds_preset_af_eon(p, enc);

	/* A new programme: PS and eRT from the first segment, group 0 only
	 * for ~5 seconds (the warmup) */
	rds_enc_restart(enc);
	
	rds_preset_open_data(p, enc);

	/* Debug test mode */
	LOGP(DRADIO, LOGL_INFO, "RDS Preset: %s (PI=%04X) Groups: %s/%s/%s\n",
	     p->name, rds_enc_get_pi(enc),
	     rds_enc_get_group_version_b(enc, 0) ? "0B" : "0A",
	     rds_enc_get_group_version_b(enc, 1) ? "1B" : "1A",
	     rds_enc_get_group_version_b(enc, 2) ? "2B" : "2A");
	     
	/* Rebuild group scheduler to reflect new configuration (e.g. enable/disable 10A PTYN) */
	rds_enc_scheduler_update(enc);
	
	/* Dynamic PS: must be applied AFTER scheduler update so timing
	 * estimates can inspect the actual group_sched_buffer[] */
	if (p->dps.text && p->dps.text[0]) {
		rds_enc_set_dynamic_ps(enc, p->dps.text,
		                       (rds_dynamic_ps_mode_t)p->dps.mode,
		                       p->dps.repeat ? p->dps.repeat : RDS_DPS_REPEAT_NORMAL,
		                       p->dps.delimiter);
	} else {
		rds_enc_clear_dynamic_ps(enc);
	}
}

/* Cycle to next RDS preset */
void rds_next_preset(radio_t *radio)
{
	radio->rds_current_preset = (radio->rds_current_preset + 1) % RDS_PRESET_COUNT;
	rds_apply_preset(radio);
}

void rds_flip_rt_ab(radio_t *radio)
{
	rds_enc_flip_rt_ab(&radio->rds_enc);
}

void rds_flip_rtplus_item_running(radio_t *radio)
{
	rds_enc_flip_rtplus_item_running(&radio->rds_enc);
}

void rds_flip_rtplus_toggle(radio_t *radio)
{
	rds_enc_flip_rtplus_toggle(&radio->rds_enc);
}

void radio_set_forced_mono(radio_t *radio, int forced)
{
	radio->rx_forced_mono = forced;
	LOGP(DRADIO, LOGL_INFO, "Forced mono: %s\n", forced ? "ON" : "OFF");
}

const char *radio_stereo_mode_name(int mode)
{
	switch (mode) {
	case RX_STEREO_AUTO: return "highblend";
	case RX_STEREO_BLEND: return "blend";
	case RX_STEREO_FULL: return "stereo";
	case RX_STEREO_MONO: return "mono";
	}
	return "?";
}

/* --rx-stereo at run time (key, XDR); the blend control goes on from where it is */
void radio_set_stereo_mode(radio_t *radio, int mode)
{
	if (mode == radio->opts.rx_stereo_mode)
		return;
	radio->opts.rx_stereo_mode = mode;
	LOGP(DRADIO, LOGL_NOTICE, "FM stereo reception: %s\n", radio_stereo_mode_name(mode));
}

/* soft mute on or off at run time (key 'u'): off ramps back to 1 in one block */
void radio_set_soft_mute(radio_t *radio, int on)
{
	if (radio->modulation != MODULATION_FM || radio->opts.rx_soft_mute_db <= 0.0 || !on == !radio->rx_mute_on)
		return;
	radio->rx_mute_on = on;
	radio->rx_mute_cnr = RX_SOFT_MUTE_START;
	LOGP(DRADIO, LOGL_NOTICE, "FM soft mute: %s\n", on ? "on" : "off");
}

void radio_set_rx_snr(radio_t *radio, double snr_db)
{
	if (!radio)
		return;
	radio->rx_input_snr_db = snr_db;
}

/* AFC control functions */
void radio_afc_enable(radio_t *radio, int enable)
{
	radio->afc.enabled = enable;
	if (!enable) {
		/* Reset AFC state and NCO offset when disabled */
		radio->afc.freq_error_hz = 0.0;
		radio->afc.correction_hz = 0.0;
		fm_demod_set_offset(&radio->fm_demod, 0.0);
	}
	LOGP(DRADIO, LOGL_INFO, "AFC: %s (tc=%.0fms, max=%.0fHz)\n", 
	     enable ? "ON" : "OFF",
	     radio->afc.time_constant_s * 1000.0,
	     radio->afc.max_correction_hz);
}

void radio_afc_set_time_constant(radio_t *radio, double tc_seconds)
{
	if (tc_seconds < 0.01) tc_seconds = 0.01;  /* Min 10ms */
	if (tc_seconds > 10.0) tc_seconds = 10.0;  /* Max 10s */
	radio->afc.time_constant_s = tc_seconds;
	LOGP(DRADIO, LOGL_INFO, "AFC time constant: %.0f ms\n", tc_seconds * 1000.0);
}

void radio_afc_set_max_correction(radio_t *radio, double max_hz)
{
	if (max_hz < 100.0) max_hz = 100.0;     /* Min 100 Hz */
	if (max_hz > 50000.0) max_hz = 50000.0; /* Max 50 kHz */
	radio->afc.max_correction_hz = max_hz;
	LOGP(DRADIO, LOGL_INFO, "AFC max correction: %.0f Hz\n", max_hz);
}

double radio_afc_get_correction(radio_t *radio)
{
	return radio->afc.correction_hz;
}

double radio_afc_get_freq_error(radio_t *radio)
{
	return radio->afc.freq_error_hz;
}

/* --polyphase-resampler (radio.h): flat to 15 kHz (or 0.4 of the lower rate), 80 dB from half
 * the lower rate on, so nothing folds or images into the audio */
static int radio_resamp_init(radio_resamp_t *rs, double in_rate, double out_rate)
{
	int in = (int)lround(in_rate), out = (int)lround(out_rate);
	double low = (in < out) ? in : out, pass = 15000.0, stop;

	memset(rs, 0, sizeof(*rs));
	rs->in_rate = in;
	rs->out_rate = out;
	if (in == out) {
		rs->bypass = 1;
		return 0;
	}
	if (pass > 0.4 * low)
		pass = 0.4 * low;
	/* down (RX): stopped from 18.5 kHz, before the 19 kHz pilot (the
	 * audio would carry it otherwise: -59 dB in mono, 11 dB more than the
	 * linear resampler); up (TX): from half the audio rate */
	stop = 0.5 * low;
	if (in > out && stop > 18500.0 && pass < 18500.0)
		stop = 18500.0;
	if (resamp_init_band(&rs->r, in, out, pass, stop, 80.0) < 0)
		return -EINVAL;
	rs->init = 1;
	if (resamp_max_out(&rs->r) > RADIO_RESAMP_CARRY) {
		LOGP(DRADIO, LOGL_ERROR, "Resampling %d -> %d Hz gives %d samples per input, more than %d\n", in, out, resamp_max_out(&rs->r), RADIO_RESAMP_CARRY);
		return -EINVAL;
	}
	return 0;
}

static void radio_resamp_exit(radio_resamp_t *rs)
{
	if (rs->init)
		resamp_exit(&rs->r);
	rs->init = 0;
}

/* the most input for n output samples, the most output for n input samples (buffer sizes) */
static int radio_resamp_in_bound(const radio_resamp_t *rs, int n)
{
	return (int)((long long)n * rs->in_rate / rs->out_rate) + 2;
}

static int radio_resamp_out_bound(const radio_resamp_t *rs, int n)
{
	return (int)((long long)n * rs->out_rate / rs->in_rate) + 2 + RADIO_RESAMP_CARRY;
}

/* the input that gives exactly m more output samples from the current state */
static int radio_resamp_need(const radio_resamp_t *rs, int m)
{
	int carried = rs->carry_n - rs->carry_pos;

	if (rs->bypass)
		return m;
	if (m <= carried)
		return 0;
	return resamp_need(&rs->r, m - carried);
}

/* in_r / out_r NULL: one channel. Returns the output samples written (at most max_out). */
static int radio_resamp_process(radio_resamp_t *rs, const sample_t *in_l, const sample_t *in_r, int n_in, sample_t *out_l, sample_t *out_r, int max_out)
{
	sample_t ol[RADIO_RESAMP_CARRY], orr[RADIO_RESAMP_CARRY];
	int k = 0, i, j, got;

	if (rs->bypass) {
		if (n_in > max_out)
			n_in = max_out;
		memmove(out_l, in_l, n_in * sizeof(*out_l));
		if (in_r && out_r)
			memmove(out_r, in_r, n_in * sizeof(*out_r));
		return n_in;
	}
	while (rs->carry_pos < rs->carry_n && k < max_out) {
		out_l[k] = rs->carry_l[rs->carry_pos];
		if (out_r)
			out_r[k] = rs->carry_r[rs->carry_pos];
		rs->carry_pos++;
		k++;
	}
	if (rs->carry_pos == rs->carry_n)
		rs->carry_pos = rs->carry_n = 0;
	for (i = 0; i < n_in; i++) {
		got = resamp_process(&rs->r, in_l[i], in_r ? in_r[i] : 0.0, ol, orr);
		for (j = 0; j < got; j++) {
			if (k < max_out) {
				out_l[k] = ol[j];
				if (out_r)
					out_r[k] = orr[j];
				k++;
			} else if (rs->carry_n < RADIO_RESAMP_CARRY) {
				rs->carry_l[rs->carry_n] = ol[j];
				rs->carry_r[rs->carry_n] = orr[j];
				rs->carry_n++;
			} else {
				/* not reached: the callers give no more input than
				 * their output takes (TX: radio_resamp_need(), RX: the
				 * buffer sized by radio_resamp_out_bound()); a caller
				 * that does is a bug, said once, counted */
				if (!rs->dropped++)
					LOGP(DRADIO, LOGL_ERROR, "Resampler: more output than the caller takes, samples dropped, please fix!\n");
			}
		}
	}
	return k;
}

/* The multiplex into a file (--write-rx-mpx [0], --write-tx-mpx [1]): float WAV, one channel,
 * full scale = --mpx-scale (Hz of deviation; a click or an overshoot above it is kept, not
 * clipped), at --mpx-rate (resampled, flat to 0.45 of it, 100 dB from its half) or the signal
 * rate. */
static int radio_mpx_out_open(radio_t *radio, int idx, const char *name)
{
	struct radio_mpx_out *o = &radio->mpx_out[idx];
	int rate = radio->opts.mpx_out_rate ? radio->opts.mpx_out_rate : (int)radio->signal_samplerate;
	wave_rec_opts_t w;
	int rc;

	memset(&w, 0, sizeof(w));
	w.container = wave_container_of_name(name);
	w.encoding = WAVE_ENC_FLOAT_32;
	if (rate != (int)radio->signal_samplerate) {
		/* the lower of the two rates sets the band (down: the file's; up: the images) */
		double low = (rate < radio->signal_samplerate) ? rate : radio->signal_samplerate;

		if (rate > 4 * (int)radio->signal_samplerate
		 || resamp_init_band(&o->rs, (int)radio->signal_samplerate, rate, 0.45 * low, 0.5 * low, 100.0) < 0) {
			LOGP(DRADIO, LOGL_ERROR, "MPX file '%s': no resampler %.0f -> %d Hz\n", name, radio->signal_samplerate, rate);
			return -EINVAL;
		}
		o->rs_on = 1;
	}
	/* created at the first samples (radio_mpx_out_write()): its start is their time (a file's
	 * recording time when one is read, the clock then runs from it); here only checked */
	rc = wave_output_check(name, w.container);
	/* its directory now: a wrong path ends the start, not a run later */
	if (rc == 0 && strcmp(name, "-")) {
		char path[PATH_MAX], *dir;

		snprintf(path, sizeof(path), "%s", name);
		dir = dirname(path);
		if (access(dir, W_OK | X_OK) < 0) {
			rc = -errno;
			LOGP(DRADIO, LOGL_ERROR, "MPX file '%s': its directory '%s' cannot be written (%s)\n", name, dir, strerror(errno));
		}
	}
	if (rc < 0) {
		if (o->rs_on)
			resamp_exit(&o->rs);
		o->rs_on = 0;
		return rc;
	}
	o->name = name;
	o->rate = rate;
	o->open = 1;
	LOGP(DRADIO, LOGL_NOTICE, "%s multiplex to '%s': %d Hz, float, full scale = %.1f kHz deviation\n", idx ? "TX" : "RX", name, rate,
	     radio->opts.mpx_scale / 1e3);
	return 0;
}

/* mpx: in units of the rated deviation (radio_rx() after the discriminator, radio_tx() before
 * the modulator) */
static void radio_mpx_out_write(radio_t *radio, int idx, const sample_t *mpx, int n)
{
	struct radio_mpx_out *o = &radio->mpx_out[idx];
	double g = radio->fm_deviation / radio->opts.mpx_scale;
	int need = o->rs_on ? n * resamp_max_out(&o->rs) + 1 : n, m = 0, i, c;

	if (!o->open || n <= 0)
		return;
	if (!o->created) {
		wave_rec_opts_t w;

		memset(&w, 0, sizeof(w));
		w.container = wave_container_of_name(o->name);
		w.encoding = WAVE_ENC_FLOAT_32;
		/* RX: the clock has advanced past these samples (their reader did it); TX: they are
		 * sent from now */
		w.start_time = get_time() - (idx ? 0.0 : (double)n / radio->signal_samplerate);
		/* WAV: its 'auxi' chunk keeps the time, with the station's frequency (as other
		 * programs' demodulated recordings) */
		w.centre_freq = radio->frequency_p ? *radio->frequency_p : radio->frequency;
		if (wave_create_record_opts(&o->rec, o->name, o->rate, 1, 1.0, &w) < 0) {
			LOGP(DRADIO, LOGL_ERROR, "MPX file '%s': cannot create it, not written\n", o->name);
			o->open = 0;
			return;
		}
		o->created = 1;
	}
	if (need > o->buf_size) {
		sample_t *b = realloc(o->buf, need * sizeof(*b));

		if (!b)
			return;
		o->buf = b;
		o->buf_size = need;
	}
	for (i = 0; i < n; i++) {
		if (o->rs_on) {
			sample_t oi[64], oq[64];

			c = resamp_process(&o->rs, mpx[i] * g, 0.0, oi, oq);
			for (int k = 0; k < c && m < o->buf_size; k++)
				o->buf[m++] = oi[k];
		} else
			o->buf[m++] = mpx[i] * g;
	}
	{
		sample_t *spl[1] = { o->buf };

		wave_write(&o->rec, spl, m);
	}
}

static void radio_mpx_out_close(radio_t *radio)
{
	for (int idx = 0; idx < 2; idx++) {
		struct radio_mpx_out *o = &radio->mpx_out[idx];

		if (o->created)
			wave_destroy_record(&o->rec);
		if (o->rs_on)
			resamp_exit(&o->rs);
		free(o->buf);
		memset(o, 0, sizeof(*o));
	}
}

/* FM RX: the channel filter's edges (linear phase): flat to 90 % of the
 * baseband extent, stopped from 120 % (within 0.45 of the rate). The SDR's
 * band filter (one station, main.c) has the same 90 / 120 %. */
static void radio_chan_filter_edges(const radio_t *radio, double *pass, double *stop)
{
	*stop = 1.2 * radio->baseband_extent;
	*pass = 0.9 * radio->baseband_extent;
	if (*stop > 0.45 * radio->signal_samplerate)
		*stop = 0.45 * radio->signal_samplerate;
	if (*pass > 0.75 * *stop)
		*pass = 0.75 * *stop;
}

/* FM RX carrier-to-noise from the multiplex (radio.h). Band centres and
 * the corners of 4 cascaded one-pole low-passes (63.5 kHz +-0.8: 4 kHz
 * from the RDS band's edge, below RDS2's 66.5 kHz, 56 dB down at 4 kHz
 * off; 100 kHz +-2); the cascade's (complex) noise bandwidth is 0.98 x
 * its corner. RADIO_CNR_K maps the density (MPX normalised to the
 * deviation, per Hz, / f^2) to the CNR in 200 kHz, calibrated on files with
 * a known CNR (white noise added to the IQ). A band is used only inside the
 * channel filter's flat part (flat: its edge, Hz): the noise at f in the
 * multiplex comes from the I/Q at +-f, a filter there lowers it and the
 * estimate read high (mono reception, flat to 81 kHz: 22 dB at a CNR of 9,
 * from the 100 kHz band). reach: the flat edge a band needs.
 *
 * SCA subcarriers (67 kHz, 92 kHz) fill 63.5 and 100 kHz, foreign ones
 * too (the receiver does not know them): measured 32 dB at a CNR of 40
 * (mono, 67k + 92k), 52 dB at 60 (stereo, 67k +-6 + 92k). Hence the
 * lowest of more bands: 45 kHz (no stereo: nothing there), 79.5 kHz +-0.5
 * (between 67k +-6 and 92k +-6, 78 .. 81 kHz free), 106.5 kHz (3.5 kHz
 * above 92k's 103 kHz). The new ones need about 10 kHz more than f + 2 x
 * the corner: at a deviation of 75 kHz the carrier swings, the noise at
 * +-f comes from further out (79.5 kHz at an 81 kHz edge read 1.5 dB high,
 * 106.5 kHz at 115 kHz 1.6 dB). */
#define RADIO_CNR_K	-153.8	/* calibrated: CNR 10 .. 60 dB within 0.3 dB, ideal and our TX alike */
static void radio_cnr_init(radio_cnr_t *c, double fs, double flat)
{
	static const double fc[RADIO_CNR_BANDS] = { 45000.0, 63500.0, 79500.0, 100000.0, 106500.0 };
	static const double bw[RADIO_CNR_BANDS] = { 800.0, 800.0, 500.0, 2000.0, 800.0 };
	static const double reach[RADIO_CNR_BANDS] = { 46600.0, 65100.0, 90000.0, 104000.0, 118000.0 };

	memset(c, 0, sizeof(*c));
	c->cnr_db = -1.0;
	for (int b = 0; b < RADIO_CNR_BANDS; b++) {
		double f = fc[b];

		c->band_db[b] = -1.0;
		if (f + 2.0 * bw[b] > 0.5 * fs || reach[b] > flat)
			f = 0.0;	/* the rate or the channel filter does not reach it: unused */
		c->rot_re[b] = cos(2.0 * M_PI * f / fs);
		c->rot_im[b] = sin(2.0 * M_PI * f / fs);
		c->ph_re[b] = 1.0;
		c->lp_a[b] = 1.0 - exp(-2.0 * M_PI * bw[b] / fs);
		c->norm[b] = (f > 0.0) ? 1.0 / (0.98 * bw[b] * f * f) : 0.0;
	}
	c->pow_a = 1.0 - exp(-1.0 / (0.2 * fs));
	/* no band within reach (narrow FM): no estimate, no soft mute */
	for (int b = 0; b < RADIO_CNR_BANDS; b++)
		if (c->norm[b] > 0.0)
			c->on = 1;
}

static void radio_cnr_process(radio_cnr_t *c, const sample_t *x, int n)
{
	double d, dmin = 0.0;
	int b, i;

	for (b = 0; b < RADIO_CNR_BANDS; b++) {
		double pr = c->ph_re[b], pi = c->ph_im[b], rr = c->rot_re[b], ri = c->rot_im[b];
		double *lr = c->lp_re[b], *li = c->lp_im[b], a = c->lp_a[b], p = c->pow[b], pa = c->pow_a;

		if (c->norm[b] == 0.0)
			continue;
		for (i = 0; i < n; i++) {
			double t = pr * rr - pi * ri, yr, yi;
			int k;

			pi = pr * ri + pi * rr;
			pr = t;
			/* x e^(-j w t), low-passed 4 times, its power smoothed */
			yr = x[i] * pr;
			yi = -x[i] * pi;
			for (k = 0; k < RADIO_CNR_POLES; k++) {
				lr[k] += a * (yr - lr[k]);
				li[k] += a * (yi - li[k]);
				yr = lr[k];
				yi = li[k];
			}
			p += pa * (yr * yr + yi * yi - p);
		}
		/* the phasor back to unit length (once per block) */
		{
			double m = sqrt(pr * pr + pi * pi);

			pr /= m;
			pi /= m;
		}
		c->ph_re[b] = pr; c->ph_im[b] = pi; c->pow[b] = p;
		d = p * c->norm[b];
		c->band_db[b] = (d > 0.0) ? RADIO_CNR_K - 10.0 * log10(d) : -1.0;
		if (d > 0.0 && (dmin == 0.0 || d < dmin))
			dmin = d;
	}
	if (dmin > 0.0) {
		c->cnr_db = RADIO_CNR_K - 10.0 * log10(dmin);
		c->valid = 1;
	}
}

/* zeroth order modified Bessel function of the first kind (Kaiser window) */
static double radio_bessel_i0(double x)
{
	double sum = 1.0, term = 1.0;

	for (int k = 1; k < 60; k++) {
		term *= (x / (2.0 * k)) * (x / (2.0 * k));
		sum += term;
		if (term < sum * 1e-15)
			break;
	}
	return sum;
}

/* A gap in the RX audio to the sound card (the jitter buffer has nothing: a
 * stall, or the two clocks apart): from the last sample delivered to silence
 * with a 2 ms time constant, then silence. The jitter buffer's own fill
 * (conceal NULL) repeats its last frame: measured, the last 17 ms again and
 * again, a buzz. Called per piece of the gap, in order. */
static void radio_conceal_fade(uint8_t *spl, int len, void *priv)
{
	struct radio_conceal *c = (struct radio_conceal *)priv;
	sample_t *s = (sample_t *)spl;
	double k = exp(-1.0 / (0.002 * 48000.0));
	int i;

	if (!c->active) {
		c->active = 1;
		c->gain = 1.0;
	}
	for (i = 0; i < len; i++) {
		c->gain *= k;
		s[i] = c->last * c->gain;
	}
}

/* High blend (FM RX, audio rate): the difference through a linear-phase low-pass
 * at RX_HB_CUT (Kaiser, -6 dB there), crossfaded with the unfiltered difference
 * by q (1 = full stereo, 0 = stereo only below the cut); sum and difference are
 * delayed by the filter's half length in every mode, so the matrix stays
 * aligned and a mode change does not jump. Measured (ideal chain, CNR 34-42 dB,
 * ITU-R 468 weighted): at the cut 3 kHz the hiss is +12.8 dB over mono against
 * +19.8 dB full stereo and +13.9 dB for the whole difference at 50 %, with the
 * full separation kept below 2 kHz (the 50 % blend: 9.5 dB everywhere); chosen
 * by ear on 101.5 MHz at CNR 21 dB and 107.9 MHz at 40 dB. */
#define RX_HB_CUT	3000.0
#define RX_HB_BETA	7.0	/* ~70 dB stop band */
static void radio_hb_init(radio_t *radio)
{
	int n = RADIO_HB_TAPS, m = (n - 1) / 2, k;
	double fc = RX_HB_CUT / radio->rx_audio_samplerate, sum = 0.0;

	for (k = 0; k < n; k++) {
		double t = k - m, r = (double)(k - m) / m;
		double s = (t == 0.0) ? 2.0 * fc : sin(2.0 * M_PI * fc * t) / (M_PI * t);
		radio->rx_hb_h[k] = s * radio_bessel_i0(RX_HB_BETA * sqrt(1.0 - r * r)) / radio_bessel_i0(RX_HB_BETA);
		sum += radio->rx_hb_h[k];
	}
	for (k = 0; k < n; k++)
		radio->rx_hb_h[k] /= sum;	/* unity at 0 Hz */
	memset(radio->rx_hb_m, 0, sizeof(radio->rx_hb_m));
	memset(radio->rx_hb_d, 0, sizeof(radio->rx_hb_d));
	radio->rx_hb_init = 1;
}

/* m: sum, d: difference (num samples, in place): both delayed by (taps - 1) / 2;
 * d = lo * low(d) + hi * (d - low(d)); the low-pass only when lo != hi */
static void radio_hb_process(radio_t *radio, sample_t *m, sample_t *d, int num, double lo, double hi)
{
	int n = RADIO_HB_TAPS, h = n - 1, half = h / 2, i, k;
	sample_t xm[h + num], xd[h + num];

	memcpy(xm, radio->rx_hb_m, sizeof(sample_t) * h);
	memcpy(xm + h, m, sizeof(sample_t) * num);
	memcpy(xd, radio->rx_hb_d, sizeof(sample_t) * h);
	memcpy(xd + h, d, sizeof(sample_t) * num);
	for (i = 0; i < num; i++) {
		double low = 0.0, dd = xd[i + half];
		if (lo != hi) {
			for (k = 0; k < n; k++)
				low += radio->rx_hb_h[k] * xd[i + k];
			d[i] = lo * low + hi * (dd - low);
		} else
			d[i] = lo * dd;
		m[i] = xm[i + half];
	}
	memcpy(radio->rx_hb_m, xm + num, sizeof(sample_t) * h);
	memcpy(radio->rx_hb_d, xd + num, sizeof(sample_t) * h);
}

/* FM TX: pre-emphasis + 15 kHz band limit (radio.h), designed at the audio
 * rate fs: the response 1 + j 2 pi f tau (tau 0: 1) up to the band edge, 0
 * above, sampled on 8192 points, its impulse response windowed (Kaiser,
 * beta 6.76: 70 dB); 1 at 1 kHz, as libemphasis */
static radio_txf_t *radio_txf_create(double fs, double time_constant_us, double audio_bandwidth)
{
	radio_txf_t *f = calloc(1, sizeof(*f));
	const int nfft = 8192, n = RADIO_TXF_TAPS;
	/* the band edge 0.8 kHz above the audio band (the window's transition
	 * is +-0.8 kHz): flat to it, stopped 1.6 kHz above (15 kHz broadcast:
	 * 15.8, -92 dB from 16.6 kHz; NFM -B 3000: 3.8 kHz) */
	double tau = time_constant_us / 1e6, fb = audio_bandwidth + 800.0, c = (n - 1) / 2.0, re = 0.0, im = 0.0, g;
	int kmax, i, k;

	if (!f)
		return NULL;
	if (fb > 0.42 * fs)
		fb = 0.42 * fs;	/* a low audio rate: below its Nyquist */
	kmax = (int)(fb * nfft / fs);
	for (i = 0; i < n; i++) {
		double s = 0.0, x = (i - c) / c;

		for (k = 0; k <= kmax; k++) {
			double a = 2.0 * M_PI * (k * fs / nfft) * tau, th = 2.0 * M_PI * k * (i - c) / nfft;

			s += ((k == 0) ? 1.0 : 2.0) * (cos(th) - a * sin(th));
		}
		f->h[i] = s / nfft * radio_bessel_i0(6.76 * sqrt(1.0 - x * x)) / radio_bessel_i0(6.76);
	}
	for (i = 0; i < n; i++) {
		re += f->h[i] * cos(2.0 * M_PI * 1000.0 / fs * i);
		im -= f->h[i] * sin(2.0 * M_PI * 1000.0 / fs * i);
	}
	g = sqrt(re * re + im * im);
	for (i = 0; i < n; i++)
		f->h[i] /= g;
	return f;
}

/* s0 (sum), s1 (diff, NULL in mono) in place */
static void radio_txf_process(radio_txf_t *f, sample_t *s0, sample_t *s1, int num)
{
	const int n = RADIO_TXF_TAPS;
	int i, k;

	for (i = 0; i < num; i++) {
		double y0 = 0.0, y1 = 0.0;
		const sample_t *x0, *x1;

		f->x[0][f->pos] = f->x[0][f->pos + n] = s0[i];
		if (s1)
			f->x[1][f->pos] = f->x[1][f->pos + n] = s1[i];
		if (++f->pos == n)
			f->pos = 0;
		/* newest at pos - 1 + n, older below */
		x0 = &f->x[0][f->pos - 1 + n];
		x1 = &f->x[1][f->pos - 1 + n];
		for (k = 0; k < n; k++)
			y0 += f->h[k] * x0[-k];
		s0[i] = y0;
		if (s1) {
			for (k = 0; k < n; k++)
				y1 += f->h[k] * x1[-k];
			s1[i] = y1;
		}
	}
}

/* two-way SSB RX: no carrier gives the level, so the received peak envelope is taken as the
 * rated (1.0, deviation units): an AGC - instant attack, hold 1 s, then 10 dB/s back up;
 * its gain at most what keeps the noise floor (the least of a 50 ms mean, rising 1 dB/s) 20 dB
 * below the rated, so pauses do not lift the noise. A steady tone comes back at the rated,
 * speech (its peaks near the rated by the TX scaler) as it was sent. */
#define SSB_AGC_HOLD_S		1.0
#define SSB_AGC_DECAY_DB_S	10.0
#define SSB_AGC_FLOOR_RISE_DB_S	1.0
#define SSB_AGC_FLOOR_BELOW	0.1	/* the noise floor at most -20 dB of the rated */
static void radio_ssb_agc(radio_t *radio, sample_t *audio, const sample_t *I, const sample_t *Q, int num)
{
	double fs = radio->signal_samplerate;
	double decay = pow(10.0, -SSB_AGC_DECAY_DB_S / 20.0 / fs), rise = pow(10.0, SSB_AGC_FLOOR_RISE_DB_S / 20.0 / fs);
	double avg_a = 1.0 / (0.050 * fs), scale = 0.7 * M_SQRT2 * radio->am_demod.gain;
	int i;

	for (i = 0; i < num; i++) {
		/* the envelope in the audio's scale ((I + Q) x 0.7 x gain: its peak |z| x 0.99 x gain) */
		double env = sqrt(I[i] * I[i] + Q[i] * Q[i]) * scale, g;

		if (env > radio->ssb_pk) {
			radio->ssb_pk = env;
			radio->ssb_hold = (int)(SSB_AGC_HOLD_S * fs);
		} else if (radio->ssb_hold > 0)
			radio->ssb_hold--;
		else
			radio->ssb_pk *= decay;
		radio->ssb_avg += (env - radio->ssb_avg) * avg_a;
		if (radio->ssb_avg < radio->ssb_floor || radio->ssb_floor <= 0.0)
			radio->ssb_floor = radio->ssb_avg;
		else
			radio->ssb_floor *= rise;
		g = (radio->ssb_pk > 0.0) ? 1.0 / radio->ssb_pk : 0.0;
		if (radio->ssb_floor > 0.0 && g > SSB_AGC_FLOOR_BELOW / radio->ssb_floor)
			g = SSB_AGC_FLOOR_BELOW / radio->ssb_floor;
		audio[i] *= g;
	}
}

/* the limiter (radio.h): look-ahead 5 ms, release rel_s; the true-peak
 * detector a 4 times interpolating windowed sinc, 32 taps (4 x 8) */
static radio_txlim_t *radio_txlim_create(double fs, double target, double rel_s)
{
	radio_txlim_t *l = calloc(1, sizeof(*l));
	const int nt = RADIO_TP_OS * RADIO_TP_TAPS;
	double h[RADIO_TP_OS * RADIO_TP_TAPS], c = (nt - 1) / 2.0;
	int i, p;

	if (!l)
		return NULL;
	l->d = (int)(fs * 0.005);
	if (l->d < 1)
		l->d = 1;
	if (l->d > RADIO_TXLIM_MAX)
		l->d = RADIO_TXLIM_MAX;
	l->dly = l->d + RADIO_TP_TAPS / 2;	/* the detector's delay: half its window */
	l->target = target;
	l->rel_alpha = 1.0 - exp(-1.0 / (rel_s * fs));
	l->g = l->g_min = 1.0;
	l->box = l->d;
	for (i = 0; i < l->d; i++)
		l->hist[i] = 1.0;
	/* interpolation low-pass at 4 fs, cut at 0.45 fs, gain 4 (zero stuffing) */
	for (i = 0; i < nt; i++) {
		double t = i - c, x = t / (c + 1.0);
		double s = 2.0 * 0.45 / RADIO_TP_OS * ((t == 0.0) ? 1.0 : sin(M_PI * 0.9 / RADIO_TP_OS * t) / (M_PI * 0.9 / RADIO_TP_OS * t));

		h[i] = RADIO_TP_OS * s * radio_bessel_i0(6.0 * sqrt(1.0 - x * x)) / radio_bessel_i0(6.0);
	}
	for (p = 0; p < RADIO_TP_OS; p++)
		for (i = 0; i < RADIO_TP_TAPS; i++)
			l->tp_h[p][i] = h[i * RADIO_TP_OS + p];
	return l;
}

/* s0 (sum), s1 (diff, NULL in mono) in place */
static void radio_txlim_process(radio_txlim_t *l, sample_t *s0, sample_t *s1, int num)
{
	const int nt = RADIO_TP_TAPS, d = l->d, dly = l->dly;
	int i, k, p;

	for (i = 0; i < num; i++) {
		double lev = 0.0, r, m, gb;
		const double *x0, *x1;
		sample_t o0, o1;

		/* true peak of |sum| + |diff| over the 4 interpolated points */
		l->tp_x[0][l->tp_pos] = l->tp_x[0][l->tp_pos + nt] = s0[i];
		l->tp_x[1][l->tp_pos] = l->tp_x[1][l->tp_pos + nt] = s1 ? s1[i] : 0.0;
		if (++l->tp_pos == nt)
			l->tp_pos = 0;
		x0 = &l->tp_x[0][l->tp_pos - 1 + nt];
		x1 = &l->tp_x[1][l->tp_pos - 1 + nt];
		for (p = 0; p < RADIO_TP_OS; p++) {
			double a = 0.0, b = 0.0;

			for (k = 0; k < nt; k++) {
				a += l->tp_h[p][k] * x0[-k];
				b += l->tp_h[p][k] * x1[-k];
			}
			/* AM broadcast: positive peaks may reach pos_scale (125 %), negative 1 (100 %) */
			if (a > 0.0 && l->pos_scale > 1.0)
				a /= l->pos_scale;
			if (fabs(a) + fabs(b) > lev)
				lev = fabs(a) + fabs(b);
		}
		r = (lev > l->target) ? l->target / lev : 1.0;
		/* the least gain over the last d + 1 samples (monotonic deque) */
		while (l->dq_tail != l->dq_head && l->dq_val[(l->dq_tail + RADIO_TXLIM_DQ - 1) % RADIO_TXLIM_DQ] >= r)
			l->dq_tail = (l->dq_tail + RADIO_TXLIM_DQ - 1) % RADIO_TXLIM_DQ;
		l->dq_val[l->dq_tail] = r;
		l->dq_idx[l->dq_tail] = l->n;
		l->dq_tail = (l->dq_tail + 1) % RADIO_TXLIM_DQ;
		while (l->dq_idx[l->dq_head] <= l->n - (d + 1))
			l->dq_head = (l->dq_head + 1) % RADIO_TXLIM_DQ;
		m = l->dq_val[l->dq_head];
		/* averaged over d: the gain is down when the sample needing it
		 * leaves the delay line (d, plus the detector's delay) */
		l->box += m - l->hist[l->pos];
		l->hist[l->pos] = m;
		if (++l->pos == d)
			l->pos = 0;
		if ((l->n & 0xfffff) == 0) {
			/* the running sum anew now and then (rounding) */
			l->box = 0.0;
			for (k = 0; k < d; k++)
				l->box += l->hist[k];
		}
		gb = l->box / d;
		if (gb < l->g)
			l->g = gb;
		else
			l->g += (gb - l->g) * l->rel_alpha;
		if (l->g < l->g_min)
			l->g_min = l->g;
		if (l->g < 0.9999)
			l->limited++;
		o0 = l->dl[0][l->dl_pos];
		o1 = l->dl[1][l->dl_pos];
		l->dl[0][l->dl_pos] = s0[i];
		l->dl[1][l->dl_pos] = s1 ? s1[i] : 0.0;
		if (++l->dl_pos == dly)
			l->dl_pos = 0;
		s0[i] = o0 * l->g;
		if (s1)
			s1[i] = o1 * l->g;
		l->n++;
	}
}

/* What a pre-emphasis adds at 1 kHz */
static double radio_preemphasis_gain_1k(double time_constant_us)
{
	double wt = 2.0 * M_PI * 1000.0 * time_constant_us / 1e6;

	return (time_constant_us > 0.0) ? sqrt(1.0 + wt * wt) : 1.0;
}

/* RX: the de-emphasis restores the flat response, a DC filter before it */
static void radio_deemphasis_init(radio_t *radio, double time_constant_us)
{
	int i;

	for (i = 0; i < (radio->stereo ? 2 : 1); i++) {
		if (fm_fast_math_enabled()) {
			init_emphasis_fast(&radio->fm_emphasis_fast_rx[i], radio->signal_samplerate, time_constant_us / 1e6, 12000.0);
			/* 30 Hz cutoff - low enough to preserve bass */
			init_dc_filter_fast(&radio->rx_dc_filter[i], radio->signal_samplerate, DC_CUTOFF);
		} else
			init_emphasis(&radio->fm_emphasis_rx[i], radio->signal_samplerate, timeconstant2cutoff(time_constant_us), DC_CUTOFF, radio->audio_bandwidth);
	}
	radio->rx_time_constant_us = time_constant_us;
}

/* two-way: the de-emphasis and the audio band at 1 kHz taken out (the fast one is 1 at DC: -0.4 dB at 1 kHz for
 * 50 us), so the reference comes back at its level; measured on a copy */
static void radio_two_way_gain(radio_t *radio)
{
	int n = (int)(radio->signal_samplerate * 0.2), k;
	sample_t *t = malloc(sizeof(*t) * n);
	double peak = 0.0;

	if (!t)
		return;
	for (k = 0; k < n; k++)
		t[k] = sin(2.0 * M_PI * 1000.0 * k / radio->signal_samplerate);
	if (radio->emphasis && fm_fast_math_enabled()) {
		emphasis_fast_t e = radio->fm_emphasis_fast_rx[0];

		de_emphasis_fast(&e, t, n);
	} else if (radio->emphasis) {
		emphasis_t e = radio->fm_emphasis_rx[0];

		de_emphasis(&e, t, n);
	}
	if (radio->rx_audio_lp_on) {
		iir_filter_t f = radio->rx_audio_lp;

		iir_process(&f, t, n);
	}
	for (k = n / 2; k < n; k++)
		if (fabs(t[k]) > peak)
			peak = fabs(t[k]);
	free(t);
	if (peak > 0.1) {
		radio->rx_level_gain = 1.0 / radio->tx_level_gain / peak;
		LOGP(DRADIO, LOGL_INFO, "Two-way: the de-emphasis and audio band are %+.2f dB at 1 kHz, taken out\n", 20.0 * log10(peak));
	}
}

void radio_set_deemphasis(radio_t *radio, double time_constant_us)
{
	radio->emphasis = 0;
	radio->rx_time_constant_us = 0.0;
	if (time_constant_us > 0.0) {
		radio_deemphasis_init(radio, time_constant_us);
		radio->emphasis = 1;
	}
	/* broadcast levels: the volume includes the emphasis at 1 kHz */
	if (!radio->scaled)
		radio->rx_volume = radio->volume_given * fmin(1.0, radio->audio_budget / (radio->audio_matrix_peak * radio_preemphasis_gain_1k(time_constant_us)));
	if (radio->rx_sql_init)
		fmsql_set_deemphasis(&radio->rx_sql, radio->rx_time_constant_us);
	if (radio->two_way) {
		/* the filter kept what it had received: the gain is measured from rest */
		iir_filter_t kept = radio->rx_audio_lp;

		if (radio->rx_audio_lp_on)
			iir_lowpass_init(&radio->rx_audio_lp, radio->audio_bandwidth, radio->signal_samplerate, 4);
		radio_two_way_gain(radio);
		radio->rx_audio_lp = kept;
	}
}

/* 1 kHz, in stereo 1 kHz left and 400 Hz right: the separation is seen, and the difference is always there */
static int radio_testtone_init(radio_t *radio)
{
	int i, n = radio->tx_audio_samplerate;
	double step = 2.0 * M_PI * 1000.0 / radio->tx_audio_samplerate;

	if (radio->testtone[0])
		return 0;
	radio->testtone[0] = calloc(n * 2, sizeof(sample_t));
	if (!radio->testtone[0])
		return -ENOMEM;
	radio->testtone[1] = radio->testtone[0] + n;
	radio->testtone_length = n;
	for (i = 0; i < n; i++) {
		radio->testtone[0][i] = sin(i * step);
		radio->testtone[1][i] = radio->stereo ? sin(i * (2.0 * M_PI * 400.0 / radio->tx_audio_samplerate)) : radio->testtone[0][i];
	}
	return 0;
}

int radio_set_test_signal(radio_t *radio, enum radio_test_signal signal)
{
	if (signal == RADIO_TEST_TONE && radio_testtone_init(radio) < 0)
		return -ENOMEM;
	if (signal == RADIO_TEST_CYCLE)
		testsig_init(&radio->testsig, radio->tx_audio_samplerate);
	radio->tx_test_signal = signal;
	return 0;
}

static void radio_test_samples(radio_t *radio, int cycle, sample_t **samples, int num)
{
	float buf[1024];
	int i, k, n;

	if (!cycle) {
		for (i = 0; i < num; i++) {
			samples[0][i] = radio->testtone[0][radio->testtone_pos];
			samples[1][i] = radio->testtone[1][radio->testtone_pos];
			radio->testtone_pos = (radio->testtone_pos + 1) % radio->testtone_length;
		}
		return;
	}
	for (i = 0; i < num; i += n) {
		n = (num - i > 1024) ? 1024 : num - i;
		testsig_render(&radio->testsig, buf, n);
		for (k = 0; k < n; k++)
			samples[0][i + k] = samples[1][i + k] = buf[k];
	}
}

/* The shares of the deviation: pilot, RDS, subcarriers and the audio; the clip level and the volume that follow */
static void radio_modulation_budget(const radio_opts_t *opts, enum modulation modulation, double deviation, double time_constant_us, int stereo, int rds, int rds2, int fm_compandor, double *volume, double *budget, double *matrix_peak, double *clip_level)
{
	double pilot_level = 0.0;
	double rds_level = 0.0;
	double audio_matrix_peak = 1.0;  /* mono FM: full scale */
	double preemph_gain_1k;
	double audio_budget, volume_scale;
	double sca_total = 0.0, bonus = 0.0;
	int k;

	if (stereo) {
		pilot_level = 0.10;       /* 10% pilot */
		audio_matrix_peak = 0.90; /* stereo matrix: 0.45 sum + 0.45 diff worst case */
	}
	if (rds || rds2)
		rds_level = RDS_INJECTION_NRSC * 2.0 * 0.5;
		/* RDS_INJECTION_NRSC = 5/75 = 0.0667, x2.0 gain in encoder,
		 * x0.5 for typical waveform peak (shaped biphase) ~= 0.067 */

	/* FM compandor mode: use commercial broadcast practice values.
	 * - Pilot 9% (ITU-R BS.450-4, commercial practice; not the conservative 10%)
	 * - FCC 73.1570(b)(2): with SCA/RDS subcarriers, peak modulation may
	 *   increase by 0.5% per 1% injection, up to 110% (+/-82.5 kHz).
	 *   Our RDS at 6.7% allows +3.3% -> 103.3% composite (+/-77.5 kHz).
	 *   We use a modest 101% (+/-75.75 kHz) to stay well within limits.
	 * These values are non-standard but match real-world commercial FM. */
	if (fm_compandor) {
		if (stereo) {
			pilot_level = 0.09;       /* 9% pilot -- commercial practice */
			audio_matrix_peak = 0.91; /* 1.0 - pilot */
		}
		LOGP(DRADIO, LOGL_NOTICE,
		     "FM compandor: using commercial broadcast modulation budget "
		     "(pilot=%.0f%%, matrix=%.0f%%)\n",
		     pilot_level * 100.0, audio_matrix_peak * 100.0);
	}

	/* Pre-emphasis gain at 1 kHz reference tone */
	preemph_gain_1k = radio_preemphasis_gain_1k(time_constant_us);

	/* SCA subcarriers take their injection from the main programme; with --sca-overmod
	 * the total may rise 0.5 % per 1 % of the subcarriers' injection (RDS included, it
	 * is one under 73.319), to 110 % (47 CFR 73.1570(b)(2)) */
	if (opts && modulation == MODULATION_FM) {
		for (k = 0; k < opts->sca_n; k++)
			if (opts->sca[k].mode == SCA_ON)
				sca_total += opts->sca[k].injection / 100.0;
		if (opts->sca_overmod && sca_total > 0.0) {
			bonus = 0.5 * (sca_total + rds_level);
			if (bonus > 0.10)
				bonus = 0.10;
		}
	}

	/* Audio budget = what's left after pilot + RDS + SCA */
	audio_budget = 1.0 + bonus - pilot_level - rds_level - sca_total;
	if (sca_total > 0.0)
		LOGP(DRADIO, LOGL_NOTICE, "FM modulation budget: SCA %.1f %%%s, the main programme %.1f %%\n",
		     sca_total * 100.0, bonus > 0.0 ? " (total up to 100 % + 0.5 x the subcarriers, 73.1570(b)(2))" : "",
		     audio_budget * 100.0);

	/* Layer 1: Set clipper threshold.
	 *
	 * Mono: composite = audio + RDS, so clip at (1.0 - rds) guarantees
	 *   audio_clipped + rds <= 1.0. No over-deviation possible.
	 *
	 * Stereo: composite = sum + pilot + diff*sin(2*theta) + rds*sin(3*theta).
	 *   Sum and diff are on different subcarriers (baseband vs 38 kHz).
	 *   Worst-case instantaneous: |sum| + |diff| + pilot + rds. BS.450
	 *   2.2.3.5: the deviation may under no circumstances exceed +-75 kHz.
	 *   So the limiter at the audio rate keeps |sum| + |diff| (the audio
	 *   part's peak) below audio_budget, and the multiplex's audio part is
	 *   held there as a last guard (radio_tx); the clipper per channel
	 *   at audio_budget is left nothing (counted). */
	*clip_level = audio_budget;

	/* Layer 2: Scale volume so 1kHz reference stays below clip threshold.
	 * This means clipper only activates on HF peaks from pre-emphasis. */
	volume_scale = audio_budget / (audio_matrix_peak * preemph_gain_1k);
	*budget = audio_budget;
	*matrix_peak = audio_matrix_peak;

	if (volume_scale < 1.0) {
		LOGP(DRADIO, LOGL_NOTICE,
		     "FM modulation budget: pilot=%.1f%% rds=%.1f%% audio_budget=%.1f%% "
		     "preemph_1kHz=%.3f matrix_peak=%.2f -> volume_scale=%.4f\n",
		     pilot_level * 100.0, rds_level * 100.0, audio_budget * 100.0,
		     preemph_gain_1k, audio_matrix_peak, volume_scale);
		*volume *= volume_scale;
	}

	LOGP(DRADIO, LOGL_INFO,
	     "FM deviation budget (+/-%.0f kHz): audio=%.1f kHz (%.1f%%) "
	     "pilot=%.1f kHz (%.1f%%) rds=%.1f kHz (%.1f%%) "
	     "clip_level=%.4f effective_volume=%.4f preemph_1kHz=+%.1fdB\n",
	     deviation / 1000.0,
	     audio_budget * deviation / 1000.0, audio_budget * 100.0,
	     pilot_level * deviation / 1000.0, pilot_level * 100.0,
	     rds_level * deviation / 1000.0, rds_level * 100.0,
	     *clip_level, *volume, 20.0 * log10(preemph_gain_1k));
}

/* The highest baseband frequency of the modulation and the check of the subcarriers */
static int radio_init_extent(radio_t *radio, double deviation, double bandwidth, int stereo, int rds, int rds2)
{
	int rc = -EINVAL;

	/* Calculate baseband_extent based on modulation type.
	 * This is the max frequency in baseband (one-sided). RF bandwidth = 2x this.
	 * FM: baseband_extent = deviation + highest_subcarrier
	 *   - Mono:   deviation + audio_bw (75k + 15k = 90 kHz)
	 *   - Stereo: deviation + 53k (pilot 19k + L-R up to 53k)
	 *   - RDS:    deviation + 60k (RDS subcarrier at 57k +/- 2.4k)
	 *   - RDS2:   deviation + 80k (additional subcarriers)
	 *   - SCA:    deviation + 67k/92k/100k (subsidiary carriers)
	 * AM: baseband_extent = audio_bandwidth */
	switch (radio->modulation) {
	case MODULATION_FM:
		radio->fm_deviation = deviation;
		radio->baseband_extent = deviation + bandwidth;
		if (radio->stereo) {
			radio->baseband_extent = deviation + 53000.0;  /* stereo L-R extends to 53 kHz */
			radio->audio_bandwidth = STEREO_BW;
		}
		if (radio->rds)
			radio->baseband_extent = deviation + 60000.0;  /* RDS at 57 kHz +/- 2.4 kHz */
		if (radio->rds2)
			radio->baseband_extent = deviation + 80000.0;  /* RDS2 additional subcarriers */
		/* SCA extends bandwidth further: up to its filters' stop edges */
		{
			char err[256];
			double other_lo = 0.0, other_hi = 0.0;
			int k;

			for (k = 0; k < radio->sca_n; k++)
				if (radio->opts.sca[k].mode == SCA_ON && deviation + sca_extent(&radio->opts.sca[k]) > radio->baseband_extent)
					radio->baseband_extent = deviation + sca_extent(&radio->opts.sca[k]);
			/* the rules: RDS (stream 0) at 57 +-2.4 kHz; RDS2's streams 1-3 (66.5 .. 76 kHz)
			 * are not sent, so they take no band */
			if (rds || rds2) {
				other_lo = 54600.0;
				other_hi = 59400.0;
			}
			if (radio->sca_n && radio->opts.sca_overmod && radio->opts.sca_std == SCA_STD_ITU) {
				LOGP(DRADIO, LOGL_ERROR, "SCA: --sca-overmod is the FCC's (73.1570(b)(2)); ITU-R BS.450 never lets the deviation pass 75 kHz\n");
				return rc;
			}
			if (radio->sca_n && sca_budget_check(radio->opts.sca_std, stereo, radio->rds_level * 100.0, other_lo, other_hi, 0.0,
							     radio->opts.sca, radio->sca_n, err, sizeof(err)) < 0) {
				LOGP(DRADIO, LOGL_ERROR, "SCA: %s\n", err);
				return rc;
			}
		}
		break;
	case MODULATION_AM_DSB:
	case MODULATION_AM_USB:
	case MODULATION_AM_LSB:
		/* level is 1.0, which is full amplitude */
		radio->baseband_extent = bandwidth;
		break;
	case MODULATION_NONE:
		LOGP(DRADIO, LOGL_ERROR, "Wrong modulation, please fix!\n");
		return rc;
	}

	return 0;
}

/* The audio level convention and the gains that follow from it */
static int radio_init_levels(radio_t *radio, enum modulation modulation, double deviation, double bandwidth, int stereo, int rds, int rds2)
{
	int rc = -EINVAL;

	/* the audio level convention (radio.h): two-way for walkie-talkies (NFM, narrow AM, SSB),
	 * AM broadcast for wider AM, full scale for FM broadcast (its own calibration) */
	if (radio->opts.audio_level == RADIO_LEVEL_TWO_WAY)
		radio->two_way = 1;
	else if (radio->opts.audio_level == RADIO_LEVEL_FULL_SCALE)
		radio->two_way = 0;
	else if (radio->opts.audio_level == RADIO_LEVEL_AM_BROADCAST)
		radio->am_broadcast = (modulation == MODULATION_AM_DSB);
	else if (modulation == MODULATION_FM)
		radio->two_way = (deviation < RADIO_TWO_WAY_MAX_DEV && !stereo && !rds && !rds2 && !radio->sca_n);
	else if (modulation == MODULATION_AM_DSB) {
		radio->two_way = (bandwidth <= RADIO_TWO_WAY_MAX_AM_BW);
		radio->am_broadcast = !radio->two_way;
	} else
		radio->two_way = 1;	/* SSB */
	if (radio->opts.audio_level == RADIO_LEVEL_AM_BROADCAST && !radio->am_broadcast) {
		LOGP(DRADIO, LOGL_ERROR, "--audio-level am-broadcast: AM (DSB) only\n");
		return rc;
	}
	/* the two scaled conventions: a reference at a level is a fraction of the rated, both ways,
	 * a look-ahead scaler (no clipping), the filters' 1 kHz gains taken out */
	radio->scaled = radio->two_way || radio->am_broadcast;
	radio->ref_fraction = radio->am_broadcast ? RADIO_AMB_REF_FRACTION : RADIO_REF_FRACTION;
	radio->am_pos_peak = (radio->am_broadcast && radio->opts.am_positive_peak > 100.0) ? radio->opts.am_positive_peak / 100.0 : 1.0;
	/* scaled: the TX filter is 1 at 1 kHz already, the scaler keeps the headroom: the volume as
	 * given (not broadcast FM's scaling by the pre-emphasis at 1 kHz: -0.4 dB at 50 us) */
	if (radio->scaled)
		radio->volume = radio->volume_given;
	radio->rx_volume = radio->volume;
	radio->tx_level_gain = radio->am_broadcast ? RADIO_AMB_REF_FRACTION / RADIO_AMB_REF_LEVEL :
			       radio->two_way ? RADIO_REF_FRACTION / RADIO_REF_LEVEL : 1.0;
	radio->tx_live_gain = radio->tx_level_gain;
	radio->tx_item_gain = 1.0;
	if (radio->scaled)
		radio->rx_level_gain = 1.0 / radio->tx_level_gain;	/* SSB: after its AGC */
	else
		radio->rx_level_gain = (modulation == MODULATION_FM) ? RX_FM_OUTPUT_LEVEL : 1.0;
	if (radio->am_broadcast)
		LOGP(DRADIO, LOGL_NOTICE, "Audio level: AM broadcast (1 kHz at -18 dBFS, the alignment level, is 30 %%; 100 %% at %.1f dBFS, both ways; positive peaks to %.0f %%)\n",
		     20.0 * log10(1.0 / radio->tx_level_gain), radio->am_pos_peak * 100.0);
	else
		LOGP(DRADIO, LOGL_NOTICE, "Audio level: %s\n", radio->two_way ?
		     "two-way (1 kHz at -19 dBFS = -16 dBm0 is 60 % of the rated deviation / modulation; the rated at -14.6 dBFS, both ways)" :
		     (modulation == MODULATION_FM) ? "full scale (0 dBFS = the rated deviation on TX, -6 dBFS on RX)" : "full scale (0 dBFS = 100 % both ways)");

	return 0;
}

/* The RF bandwidth and the sample rate it needs */
static void radio_init_required_rate(radio_t *radio, const radio_opts_t *opts, enum modulation modulation, double deviation, int samplerate)
{
	/* Derive RF bandwidth and required sample rate from baseband_extent */
	radio->rf_bandwidth = 2.0 * radio->baseband_extent;
	radio->required_samplerate = radio->rf_bandwidth / 0.75;  /* 25% filter margin */
	/* the multiplex from a file: its own rate, the multiplex's top below the half */
	if (opts && opts->mpx_in && modulation == MODULATION_FM)
		radio->required_samplerate = 2.0 * (radio->baseband_extent - deviation);
	/* a frequency-only transmitter (rpitx: the phase step of each IQ sample, librpitx sets the PLL
	 * to it) sends FM exactly while the instantaneous frequency stays inside +-rate/2 and the
	 * multiplex is below rate/2: the deviation (the limiter holds it, pilot and RDS included) and
	 * the multiplex's top, each 10 % from rate/2. The RF band is the transmitter's, not the
	 * samples'. Broadcast stereo + RDS: 165 kS/s instead of 360. */
	if (opts && opts->tx_frequency_only && modulation == MODULATION_FM) {
		double top = radio->baseband_extent - deviation;	/* the multiplex's highest frequency */

		radio->required_samplerate = 2.0 * 1.1 * ((deviation > top) ? deviation : top);
		/* the hold's inverse (radio_tx()): H(f) = 1 + 2a (1 - cos(2 pi f / rate)) = 1 / sinc(f / rate)
		 * at 38 kHz */
		{
			double u = M_PI * 38000.0 / (double)samplerate;
			double inv_sinc = u / sin(u);

			radio->tx_zoh_a = (inv_sinc - 1.0) / (2.0 * (1.0 - cos(2.0 * u)));
		}
	}
}

/* The audio source of the transmitter: test signal, file, sound card or test tone */
static int radio_init_tx_audio(radio_t *radio, const char *tx_wave_file, const char *tx_audiodev, enum modulation modulation, double time_constant_us, int __attribute__((unused)) stereo, int samplerate)
{
	int rc;

	if (radio->opts.tx_test_signal && radio_sends(radio) && !radio->opts.tx_ctl.always) {
		/* a measurement signal sent in batches is cut: not started without the carrier on all the
		 * time (the user's choice: refuse, not switch it on) */
		rc = -EINVAL;
		LOGP(DRADIO, LOGL_ERROR, "--tx-test-signal needs --tx-always (the test signal is sent all the time, not in batches)\n");
		return rc;
	}
	if (radio->opts.tx_test_signal) {
		/* the transmitter test signal (libcalibrate/testsig.h), made live (its frames carry the
		 * clocks when they are made), the same on both channels in stereo */
		radio->tx_audio_samplerate = 48000;
		radio->tx_audio_channels = (radio->stereo) ? 2 : 1;
		testsig_init(&radio->testsig, radio->tx_audio_samplerate);
		radio->tx_audio_mode = AUDIO_MODE_TESTSIG;
		LOGP(DRADIO, LOGL_NOTICE, "TX audio: the transmitter test signal (a %.0f s cycle: silence, 1 kHz, tones, PN, clock frames)%s\n",
		     TESTSIG_CYCLE_S, (time_constant_us > 0.0 && modulation == MODULATION_FM) ? "; with pre-emphasis on (-E 0 sends it flat)" : "");
	} else if (tx_wave_file) {
		/* open wave file */
		int _samplerate = 0;
		radio->tx_audio_channels = 0;
		rc = wave_create_playback(&radio->wave_tx_play, tx_wave_file, &_samplerate, &radio->tx_audio_channels, 1.0);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Failed to create WAVE playback instance!\n");
			return rc;
		}
		if (radio->tx_audio_channels != 1 && radio->tx_audio_channels != 2)
		{
			rc = -EINVAL;
			LOGP(DRADIO, LOGL_ERROR, "WAVE file must have one or two channels!\n");
			return rc;
		}
		radio->tx_audio_samplerate = _samplerate;
		radio->tx_audio_mode = AUDIO_MODE_WAVEFILE;
		/* the file or the list loops without a gap (each copy or round opened in advance) */
		wave_set_loop(&radio->wave_tx_play, 1);
		LOGP(DRADIO, LOGL_INFO, "TX audio mode: WAVEFILE (%s, %d Hz, %d ch)\n", tx_wave_file, _samplerate, radio->tx_audio_channels);
	} else if (tx_audiodev) {
#ifdef HAVE_ALSA
		/* open audio device */
		radio->tx_audio_samplerate = 48000;
		radio->tx_audio_channels = (stereo) ? 2 : 1;
		radio->tx_sound = sound_open(SOUND_DIR_REC, tx_audiodev, NULL, NULL, NULL, radio->tx_audio_channels, 0.0, radio->tx_audio_samplerate, radio->buffer_size, 1.0, 1.0, 0.0, 2.0);
		if (!radio->tx_sound) {
			rc = -EIO;
			LOGP(DRADIO, LOGL_ERROR, "Failed to open sound device!\n");
			return rc;
		}
		jitter_create(&radio->tx_dejitter[0], "left", radio->tx_audio_samplerate, 0.050, 0.500, JITTER_FLAG_NONE);
		jitter_create(&radio->tx_dejitter[1], "right", radio->tx_audio_samplerate, 0.050, 0.500, JITTER_FLAG_NONE);
		/* the sound card's clock to the SDR's: the ASRC holds the jitter buffer at its 50 ms */
		rc = asrc_init(&radio->tx_asrc, radio->tx_audio_channels, radio->tx_audio_samplerate, 0.050 * radio->tx_audio_samplerate, 0.0, 0.0);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Failed to init the TX audio clock converter!\n");
			return rc;
		}
		radio->tx_asrc_on = 1;
		radio->tx_audio_mode = AUDIO_MODE_AUDIODEV;
#else
		rc = -ENOTSUP;
		LOGP(DRADIO, LOGL_ERROR, "No sound card support compiled in!\n");
		return rc;
#endif
	} else {
		/* use built-in sample sound */
		radio->tx_audio_samplerate = samplerate;
		radio->tx_audio_channels = (radio->stereo) ? 2 : 1;
		rc = radio_testtone_init(radio);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Failed to allocate test sound buffer!\n");
			return rc;
		}
		radio->tx_audio_mode = AUDIO_MODE_TESTTONE;
		LOGP(DRADIO, LOGL_INFO, "TX audio mode: TESTTONE (1 kHz)\n");
	}

	return 0;
}

/* The audio sink of the receiver: file, sound card or none */
static int radio_init_rx_audio(radio_t *radio, const char *rx_wave_file, const char *rx_audiodev, int stereo)
{
	int rc;

	if (rx_wave_file) {
		/* open wave file */
		radio->rx_audio_samplerate = 48000;
		radio->rx_audio_channels = (radio->stereo) ? 2 : 1;
		rc = wave_create_record(&radio->wave_rx_rec, rx_wave_file, radio->rx_audio_samplerate, radio->rx_audio_channels, 1.0);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Failed to create WAVE record instance!\n");
			return rc;
		}
		radio->rx_audio_mode |= AUDIO_MODE_WAVEFILE;
	}
	if (rx_audiodev) {
#ifdef HAVE_ALSA
		/* open audio device */
		radio->rx_audio_samplerate = 48000;
		radio->rx_audio_channels = (stereo) ? 2 : 1;
		/* check if we use same device */
		radio->rx_sound = sound_open(SOUND_DIR_PLAY, rx_audiodev, NULL, NULL, NULL, radio->rx_audio_channels, 0.0, radio->rx_audio_samplerate, radio->buffer_size, 1.0, 1.0, 0.0, 2.0);
		if (!radio->rx_sound) {
			rc = -EIO;
			LOGP(DRADIO, LOGL_ERROR, "Failed to open sound device!\n");
			return rc;
		}
		jitter_create(&radio->rx_dejitter[0], "left", radio->rx_audio_samplerate, 0.050, 0.500, JITTER_FLAG_NONE);
		jitter_create(&radio->rx_dejitter[1], "right", radio->rx_audio_samplerate, 0.050, 0.500, JITTER_FLAG_NONE);
		/* the SDR's clock to the sound card's: the ASRC holds the jitter buffer at its 50 ms */
		rc = asrc_init(&radio->rx_asrc, radio->rx_audio_channels, radio->rx_audio_samplerate, 0.050 * radio->rx_audio_samplerate, 0.0, 0.0);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Failed to init the RX audio clock converter!\n");
			return rc;
		}
		radio->rx_asrc_on = 1;
		radio->rx_audio_mode |= AUDIO_MODE_AUDIODEV;
#else
		rc = -ENOTSUP;
		LOGP(DRADIO, LOGL_ERROR, "No sound card support compiled in!\n");
		return rc;
#endif
	}
	/* if no sink was selected, we use dummy settings */
	if (!rx_wave_file && !rx_audiodev) {
		radio->rx_audio_samplerate = 48000;
		radio->rx_audio_channels = (stereo) ? 2 : 1;
	}

	return 0;
}

/* CTCSS / DCS (FM): the encoder and decoder in units of the deviation; the level from it unless given (TIA-603-E Tables 3, 5) */
static int radio_init_subaudible(radio_t *radio)
{
	int rc;

	subaud_enc_cfg_t tc = radio->opts.tx_subaud;

	if (!radio->opts.tx_subaud_level_given)
		tc.level_hz = subaud_std_level(radio->fm_deviation, NULL, NULL);
	subaud_enc_init(&radio->tx_subaud, radio->signal_samplerate, radio->fm_deviation);
	subaud_dec_init(&radio->rx_subaud, radio->signal_samplerate, radio->fm_deviation);
	if (subaud_enc_apply(&radio->tx_subaud, &tc) < 0 || subaud_dec_apply(&radio->rx_subaud, &radio->opts.rx_subaud) < 0) {
		rc = -EINVAL;
		LOGP(DRADIO, LOGL_ERROR, "CTCSS / DCS: the settings are not valid\n");
		return rc;
	}
	for (int ch = 0; ch < 2; ch++) {
		subaud_hp_init(&radio->tx_subaud_hp[ch], radio->tx_audio_samplerate);
		subaud_hp_init(&radio->rx_subaud_hp[ch], radio->rx_audio_samplerate);
	}
	radio->rx_subaud_gain = (radio->opts.rx_subaud.mode == SUBAUD_CTCSS || radio->opts.rx_subaud.mode == SUBAUD_DCS) ? 0.0 : 1.0;
	if (tc.mode != SUBAUD_OFF) {
		subaud_enc_status_t s;

		subaud_enc_get_status(&radio->tx_subaud, &s);
		if (tc.mode == SUBAUD_CTCSS)
			LOGP(DRADIO, LOGL_NOTICE, "TX CTCSS %.1f Hz at %.0f Hz deviation%s, reverse burst %s\n", tc.ctcss_hz, tc.level_hz,
			     s.level_standard ? "" : " (outside TIA-603-E's range for this deviation)",
			     (const char *[]){ "off", "120 degrees", "180 degrees" }[tc.burst]);
		else
			LOGP(DRADIO, LOGL_NOTICE, "TX DCS %03o%s at %.0f Hz deviation%s\n", tc.dcs_code, tc.dcs_sense ? "i" : "", tc.level_hz,
			     s.level_standard ? "" : " (outside TIA-603-E's range for this deviation)");
	}
	if (radio->opts.rx_subaud.mode == SUBAUD_CTCSS)
		LOGP(DRADIO, LOGL_NOTICE, "RX CTCSS %.1f Hz: the audio only with it\n", radio->opts.rx_subaud.ctcss_hz);
	else if (radio->opts.rx_subaud.mode == SUBAUD_DCS)
		LOGP(DRADIO, LOGL_NOTICE, "RX DCS %03o%s: the audio only with it\n", radio->opts.rx_subaud.dcs_code,
		     (const char *[]){ "", "i", " (either sense)" }[radio->opts.rx_subaud.dcs_sense]);
	else if (radio->opts.rx_subaud.mode == SUBAUD_ANY)
		LOGP(DRADIO, LOGL_NOTICE, "RX CTCSS / DCS: reporting what is heard\n");

	return 0;
}

/* The squelches of the receiver, the keying of the transmitter and the recorder of received messages */
static int radio_init_squelch_keying(radio_t *radio, enum modulation modulation, double frequency, double time_constant_us)
{
	int rc;

	/* the FM noise squelch (libfmsql), mono FM: its noise band between the transmitters' audio
	 * edge (-B + 800 Hz) and the channel filter's flat part (0.9 of the baseband extent) */
	if (modulation == MODULATION_FM && !radio->stereo && !radio->opts.mpx_in) {	/* (it needs the I/Q) */
		if (fmsql_init(&radio->rx_sql, radio->signal_samplerate, radio->audio_bandwidth, 0.9 * radio->baseband_extent,
			       (time_constant_us > 0.0) ? time_constant_us : 0.0) == 0)
			radio->rx_sql_init = 1;
		radio->rx_sql_gain = 1.0;
	}
	/* --squelch sets both: each to its own modulation */
	if (radio->opts.rx_sql.mode != FMSQL_OFF && modulation == MODULATION_FM && radio_receives(radio)) {
		if (radio_rx_squelch_apply(radio, &radio->opts.rx_sql, NULL, 0) < 0) {
			rc = -EINVAL;
			return rc;
		}
	}
	/* AM (DSB): the carrier squelch (libamsql); the output muted for its first 50 ms (the
	 * demodulator divides by its carrier estimate, which starts from 0: full scale noise) */
	if (modulation == MODULATION_AM_DSB) {
		if (amsql_init(&radio->rx_amsql, radio->signal_samplerate, radio->audio_bandwidth) == 0)
			radio->rx_amsql_init = 1;
		radio->rx_amsql_gain = 1.0;
		radio->rx_am_settle = (int)(0.050 * radio->signal_samplerate);
	}
	if (radio->opts.rx_amsql.mode != AMSQL_OFF && modulation == MODULATION_AM_DSB && radio_receives(radio)) {
		if (radio_rx_am_squelch_apply(radio, &radio->opts.rx_amsql, NULL, 0) < 0) {
			rc = -EINVAL;
			return rc;
		}
	}

	/* the transmitter's keying (libtxctl): off until something is to be sent, then in batches;
	 * the received messages (libmsgrec) */
	radio->frequency = frequency;
	txctl_init(&radio->txctl, radio->signal_samplerate);
	if (radio_tx_apply(radio, &radio->opts.tx_ctl, NULL, 0) < 0) {
		rc = -EINVAL;
		return rc;
	}
	msgrec_init(&radio->rx_rec, radio->rx_audio_samplerate, radio->rx_audio_channels, "osmoradio");
	if (radio->opts.rx_rec.on && radio_receives(radio)) {
		if (radio_rx_record_apply(radio, &radio->opts.rx_rec, NULL, 0) < 0) {
			rc = -EINVAL;
			return rc;
		}
	} else {
		/* off: its other settings kept for an "on" later */
		msgrec_cfg_t rc_off = radio->opts.rx_rec;

		rc_off.on = 0;
		msgrec_apply(&radio->rx_rec, &rc_off);
	}
	if (radio_sends(radio)) {
		if (radio->opts.tx_ctl.always)
			LOGP(DRADIO, LOGL_NOTICE, "TX: the carrier on all the time (--tx-always)\n");
		else
			LOGP(DRADIO, LOGL_NOTICE, "TX: off until there is something to send (rigctl T 1, --tx-play, --tx-schedule; batches of %.0f s%s), --tx-always: on all the time\n",
			     radio->opts.tx_ctl.batch_s, radio->opts.tx_ctl.gap_s > 0.0 ? ", a gap between them" : "");
	}

	return 0;
}

/* The signal sample rate against the audio rates and the RF bandwidth */
static int radio_check_samplerate(radio_t *radio)
{
	int rc;

	/* check if sample rate is too low (only for linear resampler - polyphase handles any ratio) */
	if (!radio->opts.polyphase) {
		if (radio->tx_audio_samplerate > radio->signal_samplerate) {
			rc = -EINVAL;
			LOGP(DRADIO, LOGL_ERROR, "You have selected a signal processing sample rate of %.0f. Your audio sample rate is %.0f.\n", radio->signal_samplerate, radio->tx_audio_samplerate);
			LOGP(DRADIO, LOGL_ERROR, "Please select a sample rate that is higher or equal the audio sample rate!\n");
			LOGP(DRADIO, LOGL_ERROR, "Or leave out --linear-resampler (the polyphase one converts both ways).\n");
			return rc;
		}
		if (radio->rx_audio_samplerate > radio->signal_samplerate) {
			rc = -EINVAL;
			LOGP(DRADIO, LOGL_ERROR, "You have selected a signal processing sample rate of %.0f. Your audio sample rate is %.0f.\n", radio->signal_samplerate, radio->rx_audio_samplerate);
			LOGP(DRADIO, LOGL_ERROR, "Please select a sample rate that is higher or equal the audio sample rate!\n");
			LOGP(DRADIO, LOGL_ERROR, "Or leave out --linear-resampler (the polyphase one converts both ways).\n");
			return rc;
		}
	}
	if (radio->opts.mpx_in && radio->signal_samplerate <= radio->required_samplerate) {
		rc = -EINVAL;
		LOGP(DRADIO, LOGL_ERROR, "The multiplex file has %.0f Hz: too low for the multiplex up to %.1f kHz (stereo, RDS, subcarriers); "
		     "its half must be above it.\n", radio->signal_samplerate, radio->required_samplerate / 2e3);
		return rc;
	}
	if (radio->signal_samplerate < radio->required_samplerate) {
		rc = -EINVAL;
		LOGP(DRADIO, LOGL_ERROR, "Signal sample rate %.0f Hz too low for %.0f kHz RF bandwidth.\n",
		     radio->signal_samplerate, radio->rf_bandwidth / 1000.0);
		LOGP(DRADIO, LOGL_ERROR, "Need at least %.0f Hz sample rate (Nyquist + 33%% filter margin).\n",
		     radio->required_samplerate);
		return rc;
	}

	return 0;
}

/* The converters between the audio rates and the signal rate */
static int radio_init_resamplers(radio_t *radio)
{
	int rc;

	radio->use_polyphase = radio->opts.polyphase;

	if (radio->opts.polyphase) {
		/* the rational resampler (libchannels) - any input/output ratio */
		LOGP(DRADIO, LOGL_INFO, "Using the rational resampler for audio/signal rate conversion.\n");

		rc = radio_resamp_init(&radio->tx_rs, radio->tx_audio_samplerate, radio->signal_samplerate);
		if (rc < 0)
			return rc;
		rc = radio_resamp_init(&radio->rx_rs, radio->signal_samplerate, radio->rx_audio_samplerate);
		if (rc < 0)
			return rc;
	} else {
		/* the linear interpolation resampler - upsampling only */
		rc = init_samplerate(&radio->tx_resampler[0], radio->tx_audio_samplerate, radio->signal_samplerate, 15000.0);
		if (rc < 0)
			return rc;
		rc = init_samplerate(&radio->tx_resampler[1], radio->tx_audio_samplerate, radio->signal_samplerate, 15000.0);
		if (rc < 0)
			return rc;
		rc = init_samplerate(&radio->rx_resampler[0], radio->rx_audio_samplerate, radio->signal_samplerate, 15000.0);
		if (rc < 0)
			return rc;
		rc = init_samplerate(&radio->rx_resampler[1], radio->rx_audio_samplerate, radio->signal_samplerate, 15000.0);
		if (rc < 0)
			return rc;
	}

	return 0;
}

/* The RDS encoder of a sending station and the decoder of a receiving one, with the preset chosen by the emphasis */
static void radio_init_rds(radio_t *radio, double time_constant_us, int stereo, int rds_debug, int rds_verbose, int rds_force_rbds)
{
	/* Select preset based on emphasis (heuristic for region):
	 * 75us -> Americas (RBDS) - preset 1
	 * 50us and others -> Europe/World (RDS) - preset 0 */
	if (radio->opts.rds_paging_preset) {
		radio->rds_current_preset = RDS_PRESET_PAGING;
		LOGP(DRADIO, LOGL_INFO, "RDS: using paging preset\n");
	} else if (RDS_IS_RBDS_EMPHASIS(time_constant_us)) {
		radio->rds_current_preset = 1;  /* USA/RBDS (75us) */
		LOGP(DRADIO, LOGL_INFO, "Emphasis %.0fus detected: using RBDS (Americas) preset\n", time_constant_us);
	} else {
		radio->rds_current_preset = 0;  /* RDS (default, more common globally) */
		LOGP(DRADIO, LOGL_INFO, "Emphasis %.0fus detected: using RDS preset (default)\n", time_constant_us);
	}
	const rds_preset_t *p = &rds_presets[radio->rds_current_preset];

	/* Calculate PI with user overrides (same logic as rds_apply_preset) */
	uint16_t pi = p->pi;
	if (pi == 0 && p->callsign) {
		pi = rds_get_pi_from_callsign(p->callsign);
	}
	if (radio->opts.rds_pi)
		pi = radio->opts.rds_pi;
	else if (radio->opts.rds_callsign) {
		uint16_t cpi = rds_get_pi_from_callsign(radio->opts.rds_callsign);
		if (cpi) pi = cpi;
	}

	/* Initialize encoder with calculated PI and preset values
	 * (rds_apply_preset will overwrite these, but init needs valid values)
	 * Only initialize encoder for TX path: the station's own
	 * (several stations: not the SDR's mode of all of them) */
	if (radio_sends(radio)) {
		LOGP(DRADIO, LOGL_NOTICE, "RDS: Initializing encoder for TX path\n");
		rds_encoder_init(&radio->rds_enc, radio->signal_samplerate,
			pi, p->ps, p->rt, p->pty, p->ptyn);
		
		/* Set debug/verbose flags and DI flags before applying preset */
		rds_enc_set_logging(&radio->rds_enc, rds_debug, rds_verbose);
		rds_enc_init_di(&radio->rds_enc, stereo, radio->opts.rds_di_artificial_head,
				radio->opts.rds_di_compressed, radio->opts.rds_di_dynamic_pty);
		rds_enc_set_ta(&radio->rds_enc, radio->opts.rds_ta);
		rds_enc_set_ct_enabled(&radio->rds_enc, radio->opts.rds_ct);
		rds_tx_app_init(&radio->rds_tx_app);
		rds_tx_app_attach(&radio->rds_tx_app, &radio->rds_enc);
	} else {
		LOGP(DRADIO, LOGL_INFO, "RDS: Skipping encoder init (RX-only mode)\n");
	}
	
	/* Only initialize decoder for RX path (the station's own) */
	if (radio_receives(radio)) {
		LOGP(DRADIO, LOGL_NOTICE, "RDS: Initializing decoder for RX path\n");
		rds_decoder_init(&radio->rds_dec, radio->signal_samplerate, rds_debug, rds_verbose, time_constant_us, rds_force_rbds);
		rds_decoder_set_paging(&radio->rds_dec, radio->opts.rds_rx_paging);
		rds_rx_app_init(&radio->rds_app);
		rds_rx_app_attach(&radio->rds_app, &radio->rds_dec);
	} else {
		LOGP(DRADIO, LOGL_INFO, "RDS: Skipping decoder init (TX-only mode)\n");
	}

	
	/*
	 * TODO: RDS2 Encoder Initialization (IEC 62106-2:2021)
	 * ----------------------------------------------------
	 * If rds2 flag is set, initialize additional encoder for streams 2-4:
	 *
	 *   if (rds2) {
	 *       rds2_encoder_init(&radio->rds2_enc, radio->signal_samplerate);
	 *   }
	 *
	 * The rds2_encoder_t would handle:
	 * - Stream 2:  66.5 kHz subcarrier (independent NCO)
	 * - Stream 3:  71.25 kHz subcarrier (independent NCO)
	 * - Stream 4:  76 kHz subcarrier (4 x pilot, can be locked)
	 * - Group Type C encoding for extended data
	 * - UTF-8 Extended RadioText (128 bytes)
	 * - RDS2 File Transfer (RFT) protocol
	 *
	 * Note: The radio_t struct would need: rds2_encoder_t rds2_enc;
	 * See rds.c for stub implementation.
	 */
}

/* FM: emphasis, modulator, channel filter, demodulator, compandor, RDS, subcarriers and multiplex files */
static int radio_init_fm(radio_t *radio, int samplerate, double frequency, double time_constant_us, int stereo, int rds, int rds2, int rds_debug, int rds_verbose, int fm_compandor, int rds_force_rbds, const char *tx_audiodev, const char *rx_audiodev)
{
	int rc;

	if (time_constant_us > 0.0) {
		radio->emphasis = 1;
		LOGP(DRADIO, LOGL_INFO, "Using emphasis cut-off at %.0f Hz.\n", timeconstant2cutoff(time_constant_us));
	}
	/* TX: the pre-emphasis is in the audio-rate FIR (radio_txf) */
	if (radio->emphasis)
	radio_deemphasis_init(radio, time_constant_us);
	/* two-way FM RX: the audio band (-B), 8th order; its 1 kHz gain is taken out below with the
	 * de-emphasis' */
	if (radio->two_way && radio->modulation == MODULATION_FM && !radio->stereo) {
	iir_lowpass_init(&radio->rx_audio_lp, radio->audio_bandwidth, radio->signal_samplerate, 4);
	radio->rx_audio_lp_on = 1;
	}
	if (radio->two_way && radio->modulation == MODULATION_FM) {
	radio_two_way_gain(radio);
	}
	rc = fm_mod_init(&radio->fm_mod, radio->signal_samplerate, 0.0, 1.0);
	if (rc < 0)
		return rc;
	/* the channel filter, linear phase: in the SDR's band (one station,
	 * main.c), else here on the station's I/Q (several stations: the filter
	 * bank's or the chain's band is wider); never the demodulator's IIR (its
	 * phase cost stereo separation: 37 dB instead of 58+). Flat to 90 % of the
	 * baseband extent, stopped from 120 % (within 0.45 of the rate). */
	if (!radio->opts.rx_band_filtered && !radio->opts.mpx_in) {
		double stop, pass;
		radio_chan_filter_edges(radio, &pass, &stop);
		rc = resamp_init_filter(&radio->rx_chan_filt, (int)radio->signal_samplerate, pass, stop, 100.0);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Channel filter %.0f / %.0f Hz at %.0f Hz: no design\n", pass, stop, radio->signal_samplerate);
			return rc;
		}
		radio->rx_chan_filt_on = 1;
		LOGP(DRADIO, LOGL_INFO, "Channel filter: flat to +-%.0f kHz, stopped from +-%.0f kHz (linear phase, %d taps)\n",
		     pass / 1e3, stop / 1e3, radio->rx_chan_filt.taps);
	}
	rc = radio->opts.mpx_in ? 0 : fm_demod_init(&radio->fm_demod, radio->signal_samplerate, 0.0, 0.0);
	if (rc < 0)
		return rc;

	/* Initialize AFC for mono FM (disabled by default, enable with --afc) */
	memset(&radio->afc, 0, sizeof(radio->afc));
	radio->afc.time_constant_s = 0.3;      /* 300ms IIR time constant */
	radio->afc.max_correction_hz = 5000.0; /* +/-5 kHz max correction */
	
	/* Initialize FM compandor if enabled
	 * FM broadcast uses: attack 1ms, recovery 50ms
	 * Faster attack than AM to catch HF transients before pre-emphasis
	 * amplifies them. Longer recovery for natural-sounding dynamics.
	 */
	radio->fm_compandor = fm_compandor;
	if (fm_compandor) {
		compandor_init();
		setup_compandor(&radio->fm_compandor_state, radio->tx_audio_samplerate, 1.0, 50.0);	/* runs at the audio rate */
		LOGP(DRADIO, LOGL_INFO, "FM compandor enabled (attack=1ms, recovery=50ms)\n");
	}

	if (stereo) {
		sprintf(radio->freq_name[0], "%.4f MHz left", frequency / 1e6);
		sprintf(radio->freq_name[1], "%.4f MHz right", frequency / 1e6);
		display_wave_init(&radio->dispwav[1], samplerate, radio->freq_name[1]);
	}
	if (rds || rds2)
		radio_init_rds(radio, time_constant_us, stereo, rds_debug, rds_verbose, rds_force_rbds);
	/* SCA subcarriers: each its own source / output */
	if (radio->sca_n) {
		rc = radio_sca_init(radio, tx_audiodev, rx_audiodev);
		if (rc < 0)
			return rc;
	}
	/* the multiplex into files */
	if (radio->opts.mpx_rx_out && radio_receives(radio)) {
		rc = radio_mpx_out_open(radio, 0, radio->opts.mpx_rx_out);
		if (rc < 0)
			return rc;
	}
	if (radio->opts.mpx_tx_out && radio_sends(radio)) {
		rc = radio_mpx_out_open(radio, 1, radio->opts.mpx_tx_out);
		if (rc < 0)
			return rc;
	}

	return 0;
}

/* AM with carrier: band limit, modulator, demodulator and compandor */
static int radio_init_am(radio_t *radio, double modulation_index, int am_compandor)
{
	int rc;

	iir_lowpass_init(&radio->tx_am_bw_limit, radio->audio_bandwidth, radio->signal_samplerate, 1);
	/* the modulation index is the depth at full scale (audio 1.0): envelope =
	 * bias + gain x audio, depth gain / bias = I, the peak envelope bias + gain = 1:
	 *   I 1.0: bias 0.5, envelope +-0.5
	 *   I 0.5: bias 0.667, +-0.333
	 */
	{
		/* AM broadcast with positive peaks above 100 % (p): the peak envelope bias + gain x p
		 * = 1, so bias 1 / (1 + I p), gain I / (1 + I p) */
		double p = radio->am_pos_peak;
		double gain = modulation_index / (1.0 + modulation_index * p);
		double bias = 1.0 - gain * p;
		rc = am_mod_init(&radio->am_mod, radio->signal_samplerate, 0.0, gain, bias);
		if (rc < 0)
			return rc;
		rc = am_demod_init(&radio->am_demod, radio->signal_samplerate, 0.0, radio->baseband_extent, 1.0 / modulation_index);
		if (rc < 0)
			return rc;
	}
	/* Initialize AM compandor if enabled
	 * AM broadcast uses: attack 5ms, recovery 200ms
	 * This gives consistent modulation depth for varying audio levels
	 */
	radio->am_compandor = am_compandor;
	if (am_compandor) {
		compandor_init();
		setup_compandor(&radio->am_compandor_state, radio->signal_samplerate, 5.0, 200.0);
		LOGP(DRADIO, LOGL_INFO, "AM compandor enabled (attack=5ms, recovery=200ms)\n");
	}

	return 0;
}

/* Two-way AM and SSB: the gain of the transmitter's band limit at 1 kHz is taken out of the level gains, measured on a copy of the filter */
static void radio_am_tx_gain(radio_t *radio)
{
	int n = (int)(radio->signal_samplerate * 0.2), k;
	sample_t *t = malloc(sizeof(*t) * n);
	iir_filter_t f = radio->tx_am_bw_limit;
	double peak = 0.0;

	if (t) {
		for (k = 0; k < n; k++)
			t[k] = sin(2.0 * M_PI * 1000.0 * k / radio->signal_samplerate);
		iir_process(&f, t, n);
		for (k = n / 2; k < n; k++)
			if (fabs(t[k]) > peak)
				peak = fabs(t[k]);
		free(t);
		if (peak > 0.1) {
			radio->tx_level_gain /= peak;
			radio->tx_live_gain /= peak;
			LOGP(DRADIO, LOGL_INFO, "The AM TX band limit is %+.2f dB at 1 kHz, taken out\n", 20.0 * log10(peak));
		}
	}
}

/* Two-way AM: the gain of the envelope demodulator at 1 kHz is taken out of the level gain, measured on a copy of the demodulator */
static void radio_am_rx_gain(radio_t *radio, double modulation_index)
{
	int n = (int)(radio->signal_samplerate * 0.5), k;
	sample_t *a = malloc(sizeof(*a) * n * 4);
	float *bb = malloc(sizeof(*bb) * n * 2);
	am_demod_t d = radio->am_demod;
	double re = 0.0, im = 0.0, amp;

	if (a && bb) {
		for (k = 0; k < n; k++) {
			bb[2 * k] = 0.5 * (1.0 + radio->ref_fraction * modulation_index * sin(2.0 * M_PI * 1000.0 * k / radio->signal_samplerate));
			bb[2 * k + 1] = 0.0;
		}
		am_demodulate_complex(&d, a, n, bb, a + n, a + 2 * n, a + 3 * n);
		for (k = n / 2; k < n; k++) {
			re += a[k] * cos(2.0 * M_PI * 1000.0 * k / radio->signal_samplerate);
			im += a[k] * sin(2.0 * M_PI * 1000.0 * k / radio->signal_samplerate);
		}
		amp = 2.0 * sqrt(re * re + im * im) / (n - n / 2) / radio->ref_fraction;
		if (amp > 0.1) {
			radio->rx_level_gain /= amp;
			LOGP(DRADIO, LOGL_INFO, "The AM demodulator is %+.2f dB at 1 kHz, taken out\n", 20.0 * log10(amp));
		}
	}
	free(a);
	free(bb);
}

/* The audio buffer, the limiter or scaler of the transmitter and the items queued at the start */
static int radio_init_tx_chain(radio_t *radio, int buffer_size, double time_constant_us)
{
	int rc;

	/* audio buffers: how many sample for audio (rounded down) */
	int tx_size, rx_size;
	if (radio->use_polyphase) {
		tx_size = radio_resamp_in_bound(&radio->tx_rs, buffer_size);
		rx_size = radio_resamp_out_bound(&radio->rx_rs, buffer_size);
	} else {
		tx_size = (int)((double)buffer_size / radio->tx_resampler[0].factor);
		rx_size = (int)((double)buffer_size / radio->rx_resampler[0].factor);
	}

	if (tx_size > rx_size)
		radio->audio_buffer_size = tx_size + 16; /* Add padding for safety */
	else
		radio->audio_buffer_size = rx_size + 16;

	radio->audio_buffer = calloc(radio->audio_buffer_size * 2, sizeof(*radio->audio_buffer));
	if (!radio->audio_buffer) {
		LOGP(DRADIO, LOGL_ERROR, "No memory!!\n");
		rc = -ENOMEM;
		return rc;
	}

	/* FM TX at the audio rate (radio.h): pre-emphasis + band limit, the limiter: target 0.98 of the
	 * clip level (the true peak is interpolated, the upsampling adds a little), release 10 ms */
	radio->tx_time_constant_us = (radio->modulation == MODULATION_FM && radio->emphasis) ? time_constant_us : 0.0;
	if (radio->modulation == MODULATION_FM && radio->tx_audio_mode) {
		radio->tx_fir = radio_txf_create(radio->tx_audio_samplerate, radio->tx_time_constant_us, radio->audio_bandwidth);
		radio->tx_lim = radio_txlim_create(radio->tx_audio_samplerate, radio->clip_level * 0.98, 0.010);
		if (!radio->tx_fir || !radio->tx_lim) {
			LOGP(DRADIO, LOGL_ERROR, "No memory!!\n");
			rc = -ENOMEM;
			return rc;
		}
	}
	/* two-way (FM, AM, SSB): the scaler instead of the limiter - the same look-ahead true-peak
	 * gain, slow back up (no gain riding on speech), at the signal rate after the upsampling
	 * (nothing after it can overshoot), before the clip (never acts) and the CTCSS / DCS (its
	 * target leaves their share, radio_tx()) */
	if (radio->scaled && radio->tx_audio_mode) {
		radio->tx_scaler = radio_txlim_create(radio->signal_samplerate, RADIO_SCALER_TARGET, RADIO_SCALER_RELEASE_S);
		if (!radio->tx_scaler) {
			LOGP(DRADIO, LOGL_ERROR, "No memory!!\n");
			rc = -ENOMEM;
			return rc;
		}
		/* AM broadcast: positive peaks to am_pos_peak, negative to 100 % */
		radio->tx_scaler->pos_scale = radio->am_pos_peak;
	}

	/* the live source scaled: the test tone at the reference (60 % / 30 %), the test signal as
	 * it is (in deviation units); files and sound cards at the level convention, the scaler
	 * keeps them within the limit (no clipping); then the start's queue */
	if (radio->scaled) {
		if (radio->tx_audio_mode == AUDIO_MODE_TESTTONE)
			radio->tx_live_gain = radio->ref_fraction;
		else if (radio->tx_audio_mode == AUDIO_MODE_TESTSIG)
			radio->tx_live_gain = 1.0;
	}
	for (int i = 0; i < radio->opts.tx_start_n; i++) {
		rc = radio_tx_queue_text(radio, radio->opts.tx_start[i], NULL, 0);
		if (rc < 0)
			return rc;
	}

	return 0;
}

/* The buffers at the signal rate */
static int radio_init_signal_buffers(radio_t *radio, int buffer_size)
{
	int rc;

	/* signal buffers - separate TX and RX to prevent any potential race conditions */
	radio->signal_buffer_size = buffer_size;
	/* TX signal buffer: 3 channels (mono/stereo + temp) */
	radio->tx_signal_buffer = calloc(radio->signal_buffer_size * 3, sizeof(*radio->tx_signal_buffer));
	/* RX signal buffer: 3 channels (mono/stereo + temp) */
	radio->rx_signal_buffer = calloc(radio->signal_buffer_size * 3, sizeof(*radio->rx_signal_buffer));
	/* TX power buffer */
	radio->signal_power_buffer = calloc(radio->signal_buffer_size, sizeof(*radio->signal_power_buffer));
	if (!radio->tx_signal_buffer || !radio->rx_signal_buffer || !radio->signal_power_buffer) {
		LOGP(DRADIO, LOGL_ERROR, "No memory!!\n");
		rc = -ENOMEM;
		return rc;
	}

	/* temporary I/Q/carrier buffers, used while demodulating (RX-only) */
	radio->I_buffer = calloc(buffer_size, sizeof(*radio->I_buffer));
	radio->Q_buffer = calloc(buffer_size, sizeof(*radio->Q_buffer));
	radio->carrier_buffer = calloc(buffer_size, sizeof(*radio->carrier_buffer));
	if (!radio->I_buffer || !radio->Q_buffer || !radio->carrier_buffer) {
		LOGP(DRADIO, LOGL_ERROR, "No memory!!\n");
		rc = -ENOMEM;
		return rc;
	}

	return 0;
}

int radio_init(radio_t *radio, int buffer_size, int samplerate, double frequency, const char *tx_wave_file, const char *rx_wave_file, const char *tx_audiodev, const char *rx_audiodev, enum modulation modulation, double bandwidth, double deviation, double modulation_index, double time_constant_us, double volume, int stereo, int rds, int rds2, int rds_debug, int rds_verbose, int am_compandor, int fm_compandor, int rds_force_rbds, const radio_opts_t *opts)
{
	int rc = -EINVAL;
	double budget = 1.0, matrix_peak = 1.0;
	double clip_level = 1.0;  /* clipper threshold, reduced for pilot/RDS headroom */
	double volume_given;	/* -v as given (two-way: no broadcast volume scaling) */

	/* 
	 * FM COMPOSITE MODULATION BUDGET -- Zero Over-Deviation Design
	 * ============================================================
	 * ITU-R BS.412-9 / IEC 62106 deviation budget (+/-75 kHz = 1.0):
	 *
	 *   Component          Stereo    Mono (no pilot)
	 *   -----------------  --------  ---------------
	 *   Audio sum (L+R)    0.45      1.0
	 *   Audio diff (L-R)   0.45      --
	 *   Pilot 19 kHz       0.10      --
	 *   RDS 57 kHz         0.067     0.067
	 *
	 * Strategy: Two-layer protection ensures composite <= 1.0:
	 *
	 *   1. CLIPPER THRESHOLD = 1.0 - pilot - rds
	 *      The soft clipper (atan-based) limits each audio channel
	 *      BEFORE pilot and RDS are added. This guarantees the
	 *      composite never exceeds 1.0 even on HF transients
	 *      where pre-emphasis boosts peaks by up to +17 dB.
	 *
	 *   2. VOLUME SCALING for 1 kHz reference
	 *      Scale volume so a 1 kHz tone (after pre-emphasis) stays
	 *      below the clip threshold. This means the clipper only
	 *      activates on HF peaks, not on normal program content.
	 *
	 * Pre-emphasis gain: G(f) = sqrt(1 + (2*pi*f*tau)^2)
	 *   50us: G(1kHz)=1.046, G(5kHz)=2.62, G(15kHz)=7.13
	 *   75us: G(1kHz)=1.097, G(5kHz)=3.75, G(15kHz)=10.5
	 */
	volume_given = volume;
	radio_modulation_budget(opts, modulation, deviation, time_constant_us, stereo, rds, rds2, fm_compandor, &volume, &budget, &matrix_peak, &clip_level);

	/* Soft clipper at audio_budget level.
	 * Guarantees: audio_after_clip + pilot + RDS <= 1.0 (no over-deviation).
	 * Only activates on HF peaks from pre-emphasis, not normal content. */
	clipper_init(clip_level);

	memset(radio, 0, sizeof(*radio));
	if (opts)
		radio->opts = *opts;
	else
		radio_opts_init(&radio->opts);
	radio->buffer_size = buffer_size;
	radio->volume = volume;
	radio->volume_given = volume_given;
	radio->audio_budget = budget;
	radio->audio_matrix_peak = matrix_peak;
	radio->clip_level = clip_level;
	radio->stereo = stereo;
	radio->rx_input_snr_db = -1.0;
	radio->rds = rds;
	radio->rds2 = rds2;
	if (modulation == MODULATION_FM) {
		int k;

		radio->rds_level = (rds || rds2) ? RDS_INJECTION_NRSC * 2.0 * 0.5 : 0.0;
		for (k = 0; k < radio->opts.sca_n; k++)
			if (radio->opts.sca[k].mode == SCA_ON)
				radio->sca_total += radio->opts.sca[k].injection / 100.0;
		radio->sca_n = radio->opts.sca_n;
	}
	radio->tx_wave_file = tx_wave_file;
	radio->modulation = modulation;
	radio->signal_samplerate = samplerate;
	radio->audio_bandwidth = bandwidth;	/* Audio passband (Hz), e.g. 15kHz for FM */

	/* Initialize audio quality debug tracking */
	audio_debug_init(&g_rx_debug, 5.0);

	rc = radio_init_extent(radio, deviation, bandwidth, stereo, rds, rds2);
	if (rc < 0)
		goto error;

	rc = radio_init_levels(radio, modulation, deviation, bandwidth, stereo, rds, rds2);
	if (rc < 0)
		goto error;

	radio_init_required_rate(radio, opts, modulation, deviation, samplerate);

	rc = radio_init_tx_audio(radio, tx_wave_file, tx_audiodev, modulation, time_constant_us, stereo, samplerate);
	if (rc < 0)
		goto error;

	rc = radio_init_rx_audio(radio, rx_wave_file, rx_audiodev, stereo);
	if (rc < 0)
		goto error;
	/* FM stereo: the blend at the audio rate (radio_hb_process()) */
	if (modulation == MODULATION_FM && stereo)
		radio_hb_init(radio);
	/* the blend: full stereo when the pilot locks */
	radio->rx_blend_cnr = radio->rx_hiblend_cnr = radio->rx_blend_tgt = radio->opts.rx_blend_stereo;
	/* soft mute: none until the CNR is known */
	radio->rx_mute_cnr = RX_SOFT_MUTE_START;
	radio->rx_mute_gain = radio->rx_mute_target = 1.0;
	radio->rx_mute_on = (modulation == MODULATION_FM && radio->opts.rx_soft_mute_db > 0.0);

	if (modulation == MODULATION_FM) {
		rc = radio_init_subaudible(radio);
		if (rc < 0)
			goto error;
	}

	rc = radio_init_squelch_keying(radio, modulation, frequency, time_constant_us);
	if (rc < 0)
		goto error;

	rc = radio_check_samplerate(radio);
	if (rc < 0)
		goto error;

	iir_highpass_init(&radio->tx_dc_removal[0], DC_CUTOFF, radio->tx_audio_samplerate, 1);
	iir_highpass_init(&radio->tx_dc_removal[1], DC_CUTOFF, radio->tx_audio_samplerate, 1);

	/* init DC blocker state */
	radio->tx_dc_prev_x[0] = 0.0;
	radio->tx_dc_prev_x[1] = 0.0;
	radio->tx_dc_prev_y[0] = 0.0;
	radio->tx_dc_prev_y[1] = 0.0;

	/* stereo pilot tone phase */
	radio->pilot_phasestep = 2.0 * M_PI * PILOT_FREQ / radio->signal_samplerate;
	radio->pilot_level = fm_compandor ? 0.09 : 0.10;

	/* Initialize PLL for 19 kHz pilot tracking
	 * freq: 19000 / samplerate (normalized)
	 * bandwidth: 50 Hz / samplerate (narrow for clean tracking)
	 * min_signal: 0.01 (1% pilot level for lock)
	 */
	pll_init(&radio->rx_pilot_pll, 
	         PILOT_FREQ / radio->signal_samplerate,
	         50.0 / radio->signal_samplerate,
	         0.01);

	if (radio->modulation == MODULATION_FM) {
		double pass, stop;
		radio_chan_filter_edges(radio, &pass, &stop);
		if (radio->opts.mpx_in)
			pass = radio->signal_samplerate / 2.0;	/* no channel filter: the file's band */
		radio_cnr_init(&radio->rx_cnr, radio->signal_samplerate, pass);
		radio->rx_mute_wide = (pass >= 100000.0);
	}
	iir_lowpass_init(&radio->rx_lp_sum, STEREO_BW, radio->signal_samplerate, 2);
	iir_lowpass_init(&radio->rx_lp_diff, STEREO_BW, radio->signal_samplerate, 2);

	/* init sample rate conversion, use complete bandwidth for resample filter */
	/* 
	 * RECONSTRUCTION/ANTI-ALIASING FILTER
	 * -----------------------------------
	 * We use a strict 15kHz cutoff (Standard FM Bandwidth) for the upsampler.
	 * 
	 * JUSTIFICATION:
	 * 1. The previous default (audio_samplerate / 2) allowed ultrasonic images to pass 
	 *    through the 2nd order filter.
	 * 2. These ultrasonic images (e.g. at 24kHz+) folded back into the audible band 
	 *    during SDR modulation, creating "8-bit like" hiss and intermodulation noise.
	 * 3. 15kHz creates a clean, hard stop before the 19kHz stereo pilot, protecting
	 *    the pilot from interference and the audio from aliasing.
	 * 
	 * Note: Filter order was also increased to 4 in libsamplerate/samplerate.c
	 */
	rc = radio_init_resamplers(radio);
	if (rc < 0)
		goto error;

	/* init display of wave form */
	sprintf(radio->freq_name[0], "%.4f MHz", frequency / 1e6);
	display_wave_init(&radio->dispwav[0], radio->rx_audio_samplerate, radio->freq_name[0]);

	/* init filters (using signal sample rate) */
	switch (radio->modulation) {
	case MODULATION_FM:
		rc = radio_init_fm(radio, samplerate, frequency, time_constant_us, stereo, rds, rds2, rds_debug, rds_verbose, fm_compandor, rds_force_rbds, tx_audiodev, rx_audiodev);
		if (rc < 0)
			goto error;
		break;
	case MODULATION_AM_DSB:
		rc = radio_init_am(radio, modulation_index, am_compandor);
		if (rc < 0)
			goto error;
		break;
	case MODULATION_AM_USB:
		iir_lowpass_init(&radio->tx_am_bw_limit, radio->audio_bandwidth, radio->signal_samplerate, 1);
		rc = am_mod_init(&radio->am_mod, radio->signal_samplerate, 0.0, 1.0, 0.0);
		if (rc < 0)
			goto error;
		rc = am_demod_init(&radio->am_demod, radio->signal_samplerate, 0.0, radio->baseband_extent, 16.0);
		if (rc < 0)
			goto error;
		break;
	case MODULATION_AM_LSB:
		iir_lowpass_init(&radio->tx_am_bw_limit, radio->audio_bandwidth, radio->signal_samplerate, 1);
		rc = am_mod_init(&radio->am_mod, radio->signal_samplerate, 0.0, 1.0, 0.0);
		if (rc < 0)
			goto error;
		rc = am_demod_init(&radio->am_demod, radio->signal_samplerate, 0.0, radio->baseband_extent, 16.0);
		if (rc < 0)
			goto error;
		break;

	default:
		break;
	}

	if (radio->scaled && radio->modulation != MODULATION_FM)
		radio_am_tx_gain(radio);
	if (radio->scaled && radio->modulation == MODULATION_AM_DSB)
		radio_am_rx_gain(radio, modulation_index);

	if (radio->tx_audio_mode)
		LOGP(DRADIO, LOGL_INFO, "Bandwidth of audio source is %.0f Hz.\n", radio->tx_audio_samplerate / 2.0);
	if (radio->rx_audio_mode)
		LOGP(DRADIO, LOGL_INFO, "Bandwidth of audio sink is %.0f Hz.\n", radio->rx_audio_samplerate / 2.0);
	LOGP(DRADIO, LOGL_INFO, "Bandwidth of audio signal is %.0f Hz.\n", radio->audio_bandwidth);
	LOGP(DRADIO, LOGL_INFO, "RF bandwidth is %.0f kHz (baseband extent %.0f kHz, min samplerate %.0f Hz).\n",
	     radio->rf_bandwidth / 1000.0, radio->baseband_extent / 1000.0, radio->required_samplerate);
	if (radio->tx_audio_mode)
		LOGP(DRADIO, LOGL_INFO, "Sample rate of audio source is %.0f Hz.\n", radio->tx_audio_samplerate);
	if (radio->rx_audio_mode)
		LOGP(DRADIO, LOGL_INFO, "Sample rate of audio sink is %.0f Hz.\n", radio->rx_audio_samplerate);
	LOGP(DRADIO, LOGL_INFO, "Sample rate of signal is %.0f Hz.\n", radio->signal_samplerate);

	/* one or two audio channels */
	if (radio->tx_audio_channels != 1 && radio->tx_audio_channels != 2)
	{
		LOGP(DRADIO, LOGL_ERROR, "Wrong number of audio channels, please fix!\n");
		goto error;
	}

	rc = radio_init_tx_chain(radio, buffer_size, time_constant_us);
	if (rc < 0)
		goto error;

	rc = radio_init_signal_buffers(radio, buffer_size);
	if (rc < 0)
		goto error;

	/* Apply RDS preset after all initialization is complete
	 * This ensures the preset is applied when everything is fully ready
	 * Only apply preset for TX path (encoder only, not in rx_only mode) */
	if (radio_sends(radio) && (radio->rds || radio->rds2) && radio->modulation == MODULATION_FM) {
		/* Apply full preset configuration using the comprehensive function
		 * This ensures all preset fields are applied correctly, including
		 * EON, RT+, eRT+, eRT, group versions, etc. */
		rds_apply_preset(radio);

		/* Force A/B flags to 0 (group A) for initial transmission.
		 * rds_apply_preset() toggles A/B to signal "new text" to receivers,
		 * but on first load there's no previous text to distinguish from. */
		rds_enc_set_rt_ab(&radio->rds_enc, 0);
		rds_enc_set_ert_ab(&radio->rds_enc, 0);
	}

	return 0;

error:
	radio_exit(radio);
	return rc;
}

void radio_exit(radio_t *radio)
{
	radio_sca_exit(radio);
	radio_mpx_out_close(radio);
	/* a message being recorded is kept; a file being sent closed */
	msgrec_exit(&radio->rx_rec);
	if (radio->rx_sql_init) {
		fmsql_exit(&radio->rx_sql);
		radio->rx_sql_init = 0;
	}
	if (radio->rx_amsql_init) {
		amsql_exit(&radio->rx_amsql);
		radio->rx_amsql_init = 0;
	}
	if (radio->tx_item_open) {
		wave_destroy_playback(&radio->tx_item_play);
		radio->tx_item_open = 0;
	}
	if (radio->tx_scaler)
		LOGP(DRADIO, LOGL_NOTICE, "TX two-way: scaler %ld samples below gain 1 (least %.3f), clipper %ld samples, multiplex limit %ld\n",
		     radio->tx_scaler->limited, radio->tx_scaler->g_min, radio->tx_clipper_hits, radio->tx_mpx_clipped);
	else if (radio->tx_lim && (radio->tx_lim->limited || radio->tx_clipper_hits || radio->tx_mpx_clipped))
		LOGP(DRADIO, LOGL_NOTICE, "FM TX: limiter %ld samples below gain 1 (least %.3f), clipper %ld samples, multiplex limit %ld\n",
		     radio->tx_lim->limited, radio->tx_lim->g_min, radio->tx_clipper_hits, radio->tx_mpx_clipped);
	free(radio->tx_scaler);
	radio->tx_scaler = NULL;
	free(radio->tx_fir);
	radio->tx_fir = NULL;
	free(radio->tx_lim);
	radio->tx_lim = NULL;
	if (radio->rx_chan_filt_on) {
		resamp_exit(&radio->rx_chan_filt);
		radio->rx_chan_filt_on = 0;
	}
	if (radio->audio_buffer) {
		free(radio->audio_buffer);
		radio->audio_buffer = NULL;
	}
	if (radio->tx_signal_buffer) {
		free(radio->tx_signal_buffer);
		radio->tx_signal_buffer = NULL;
	}
	if (radio->rx_signal_buffer) {
		free(radio->rx_signal_buffer);
		radio->rx_signal_buffer = NULL;
	}
	if (radio->signal_power_buffer) {
		free(radio->signal_power_buffer);
		radio->signal_power_buffer = NULL;
	}
	if (radio->I_buffer) {
		free(radio->I_buffer);
		radio->I_buffer = NULL;
	}
	if (radio->Q_buffer) {
		free(radio->Q_buffer);
		radio->Q_buffer = NULL;
	}
	if (radio->carrier_buffer) {
		free(radio->carrier_buffer);
		radio->carrier_buffer = NULL;
	}
	if (radio->tx_audio_mode == AUDIO_MODE_WAVEFILE) {
		wave_destroy_playback(&radio->wave_tx_play);
		radio->tx_audio_mode = AUDIO_MODE_NONE;
	}
	if ((radio->rx_audio_mode & AUDIO_MODE_WAVEFILE)) {
		wave_destroy_record(&radio->wave_rx_rec);
		radio->rx_audio_mode = AUDIO_MODE_NONE;
	}
#ifdef HAVE_ALSA
	if (radio->tx_sound) {
		sound_close(radio->tx_sound);
		/* if same device was used */
		if (radio->tx_sound == radio->rx_sound)
			radio->rx_sound = NULL;
		radio->tx_sound = NULL;
		radio->tx_audio_mode = AUDIO_MODE_NONE;
	}
	if (radio->rx_sound) {
		sound_close(radio->rx_sound);
		radio->rx_sound = NULL;
		radio->rx_audio_mode = AUDIO_MODE_NONE;
	}
#endif
	jitter_destroy(&radio->tx_dejitter[0]);
	jitter_destroy(&radio->tx_dejitter[1]);
	jitter_destroy(&radio->rx_dejitter[0]);
	jitter_destroy(&radio->rx_dejitter[1]);
	if (radio->rx_asrc_on) {
		LOGP(DRADIO, LOGL_INFO, "RX audio clock: %+.1f ppm against the sound card, %d re-centres\n", asrc_ppm(&radio->rx_asrc), radio->rx_asrc.recentres);
		asrc_exit(&radio->rx_asrc);
		radio->rx_asrc_on = 0;
	}
	free(radio->rx_asrc_buf[0]);
	free(radio->rx_asrc_buf[1]);
	radio->rx_asrc_buf[0] = radio->rx_asrc_buf[1] = NULL;
	if (radio->tx_asrc_on) {
		LOGP(DRADIO, LOGL_INFO, "TX audio clock: %+.1f ppm against the sound card, %d re-centres\n", asrc_ppm(&radio->tx_asrc), radio->tx_asrc.recentres);
		asrc_exit(&radio->tx_asrc);
		radio->tx_asrc_on = 0;
	}
	free(radio->tx_asrc_buf[0]);
	free(radio->tx_asrc_buf[1]);
	radio->tx_asrc_buf[0] = radio->tx_asrc_buf[1] = NULL;
	free(radio->testtone[0]);
	radio->testtone[0] = radio->testtone[1] = NULL;
	if (radio->tx_audio_mode == AUDIO_MODE_TESTTONE)
		radio->tx_audio_mode = AUDIO_MODE_NONE;
	/* the rational resamplers if used */
	if (radio->use_polyphase) {
		radio_resamp_exit(&radio->tx_rs);
		radio_resamp_exit(&radio->rx_rs);
	}
	if (radio->modulation == MODULATION_FM)
		fm_mod_exit(&radio->fm_mod);
	else
		am_mod_exit(&radio->am_mod);
	/* RDS: paging queue and the call on air, biphase table, TX input
	 * files; decoder output files (hexrds, bitstream with its last byte).
	 * Both are zero when not initialised (radio_init clears the radio). */
	rds_encoder_exit(&radio->rds_enc);
	rds_decoder_exit(&radio->rds_dec);
	rds_rx_app_exit(&radio->rds_app);
	rds_tx_app_exit(&radio->rds_tx_app);
}

int radio_start(radio_t __attribute__((unused)) *radio)
{
#ifdef HAVE_ALSA
	int rc;

	/* start rx sound */
	if (radio->rx_sound) {
		rc = sound_start(radio->rx_sound);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Failed to start receiving from audio device..\n");
			return rc;
		}
	}

	/* start tx sound, if different device */
	if (radio->tx_sound && radio->tx_sound != radio->rx_sound)  {
		rc = sound_start(radio->tx_sound);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Failed to start transmitting to audio device..\n");
			return rc;
		}
	}
	/* the subcarriers' cards */
	for (int k = 0; k < radio->sca_card_n; k++) {
		rc = sound_start(radio->sca_card[k].sound);
		if (rc < 0) {
			LOGP(DRADIO, LOGL_ERROR, "SCA: the sound card '%s' did not start\n", radio->sca_card[k].name);
			return rc;
		}
	}
#endif

	return 0;
}

#if 0 /* TX pipeline debug instrumentation - uncomment to enable */
/* TX pipeline debug: compute peak, min, DC, and detect discontinuities */
static void tx_debug_stats(const char *stage, const sample_t *buf, int len, int ch,
                           double *prev_last, int *disc_count)
{
	double peak = 0.0, mn = 0.0, sum = 0.0, val;
	int i;
	int zero_count = 0;
	double max_jump = 0.0;

	if (len <= 0) return;

	mn = buf[0];
	for (i = 0; i < len; i++) {
		val = buf[i];
		if (fabs(val) > peak) peak = fabs(val);
		if (val < mn) mn = val;
		sum += val;
		if (val == 0.0) zero_count++;
		/* detect sample-to-sample jumps */
		if (i > 0) {
			double jump = fabs(val - buf[i - 1]);
			if (jump > max_jump) max_jump = jump;
		} else if (*prev_last != 0.0 || i == 0) {
			/* check jump from previous block's last sample */
			double jump = fabs(val - *prev_last);
			if (jump > max_jump) max_jump = jump;
		}
	}
	double dc = sum / len;

	/* detect discontinuity: jump > 0.3 is suspicious for audio */
	if (max_jump > 0.3 && disc_count)
		(*disc_count)++;

	LOGP(DRADIO, LOGL_DEBUG, "TX[%s] ch%d: n=%d peak=%.4f min=%.4f dc=%.6f maxjump=%.4f zeros=%d\n",
	     stage, ch, len, peak, mn, dc, max_jump, zero_count);

	if (len > 0)
		*prev_last = buf[len - 1];
}

/* Persistent inter-block boundary tracker for source audio */
static struct {
	double last_sample_ch0;
	double last_sample_ch1;
	int initialized;
	int boundary_pop_count;
} tx_boundary = { 0 };

/* TX debug state (persistent across calls) */
static struct {
	int call_count;
	int dump_interval;  /* dump every N calls */
	double prev_last[8]; /* last sample per stage/channel */
	int disc_count[8];   /* discontinuity counters */
	unsigned long total_audio_samples;
	unsigned long total_signal_samples;
} tx_dbg = { .dump_interval = 333 }; /* ~1s at 3ms blocks */
#endif /* TX pipeline debug instrumentation */

/* The keying of the transmitter for one block: files opened and closed, the tail, the log of what changed */
static void radio_tx_keying(radio_t *radio, int signal_num, txctl_out_t *ko)
{
	/* the keying (libtxctl): the carrier, what is sent (the live source, a file, silence),
	 * the tail at a batch's end (a reverse burst / turn-off code), decided per block */
	txctl_step(&radio->txctl, signal_num, ko);
	if (ko->close && radio->tx_item_open) {
		wave_destroy_playback(&radio->tx_item_play);
		radio->tx_item_open = 0;
	}
	if (ko->open) {
		int rate = (int)radio->tx_audio_samplerate, ch = radio->tx_audio_channels;
		wave_play_opts_t po;

		memset(&po, 0, sizeof(po));
		po.block = 1;	/* read in advance; a read waits for it (no gap at the start) */
		memset(&radio->tx_item_play, 0, sizeof(radio->tx_item_play));
		if (wave_create_playback_opts(&radio->tx_item_play, ko->name, &rate, &ch, 1.0, &po) < 0) {
			LOGP(DRADIO, LOGL_ERROR, "TX: '%s' cannot be played now: left out\n", ko->name);
			txctl_file_failed(&radio->txctl);
			ko->src = TXCTL_SRC_NONE;
		} else {
			radio->tx_item_open = 1;
			radio->tx_item_gain = ko->file_gain;
		}
	}
	if (ko->keyup && radio->modulation == MODULATION_FM)
		subaud_enc_reset(&radio->tx_subaud);	/* a new transmission: the tone / code from its start */
	if (ko->tail) {
		double tail_s = 0.0;

		if (radio->modulation == MODULATION_FM)
			tail_s = subaud_enc_tail(&radio->tx_subaud);
		ko->carrier = txctl_tail(&radio->txctl, (int64_t)llround(tail_s * radio->signal_samplerate));
	}
	if (radio->txctl.st.seq != radio->txctl_seq) {
		txctl_status_t ks;

		radio->txctl_seq = radio->txctl.st.seq;
		txctl_get_status(&radio->txctl, &ks);
		if (ko->keyup) {
			radio->tx_on_at = ks.now - signal_num;
			LOGP(DRADIO, LOGL_NOTICE, "TX on (batch %lu): %s%s\n", ks.batches, (ks.src == TXCTL_SRC_FILE) ? "playing " : "live audio",
			     (ks.src == TXCTL_SRC_FILE) ? ks.file : "");
		} else if (ko->open && ks.src == TXCTL_SRC_FILE)
			LOGP(DRADIO, LOGL_NOTICE, "TX: playing %s\n", ks.file);
		if (ko->tail)
			LOGP(DRADIO, LOGL_INFO, "TX: the tail\n");
		if (!ko->carrier && radio->tx_carrier_prev)
			LOGP(DRADIO, LOGL_NOTICE, "TX off (%.2f s on; %d queued)\n", (double)(ks.now - signal_num - radio->tx_on_at) / radio->signal_samplerate,
			     ks.queued);
	}
}

/* The audio of one block from the sound file of the station */
static void radio_tx_read_wave(radio_t *radio, sample_t **audio_samples, int audio_num)
{
	int wave_got = wave_read(&radio->wave_tx_play, audio_samples, audio_num);
#if 0 /* TX debug */
	/* Track short reads from wave file - these cause sample gaps and pops */
	if (wave_got < audio_num && wave_got > 0) {
		static int short_read_count = 0;
		short_read_count++;
		LOGP(DRADIO, LOGL_NOTICE, "TX WAVE SHORT READ #%d at call %d: requested=%d got=%d (gap=%d samples)\n",
		     short_read_count, tx_dbg.call_count, audio_num, wave_got, audio_num - wave_got);
	}
#endif
	(void)wave_got;

	/* the loop ended: a list from stdin read once, or an error (a bad
	 * entry, a read error): said once, silence from then on */
	if (!radio->wave_tx_play.left && !radio->tx_wave_ended) {
		int st = wave_play_status(&radio->wave_tx_play);
		if (st != 0) {
			radio->tx_wave_ended = 1;
			if (st < 0)
				LOGP(DRADIO, LOGL_ERROR, "TX audio '%s' stopped on an error (%s): silence from now on\n", radio->tx_wave_file, strerror(-st));
			else
				LOGP(DRADIO, LOGL_NOTICE, "TX audio '%s' ended: silence from now on\n", radio->tx_wave_file);
		}
	}
}

#ifdef HAVE_ALSA
/* The audio of one block from the sound card, through the clock converter and the jitter buffer. Returns -1 when the card cannot be read */
static int radio_tx_read_card(radio_t *radio, sample_t **audio_samples, int audio_num)
{
	jitter_frame_t *jf;
	int rc;

	rc = sound_read(radio->tx_sound, audio_samples, radio->audio_buffer_size, radio->tx_audio_channels, NULL);
	if (rc < 0) {
		LOGP(DRADIO, LOGL_ERROR, "Failed to read from sound device (rc = %d)!\n", rc);
		if (rc != -EPIPE)
			return -1;
		/* device reopened: nothing read this time, the jitter buffer bridges it */
		LOGP(DRADIO, LOGL_ERROR, "Trying to recover.\n");
		rc = 0;
	}
	{
		/* the card's clock to the SDR's (ASRC), then the jitter buffer */
		sample_t *in[2] = { audio_samples[0], audio_samples[1] };
		int in_num = rc, ch;
		if (radio->tx_asrc_on && rc > 0) {
			int max = asrc_max_out(&radio->tx_asrc, rc);
			if (max > radio->tx_asrc_buf_size) {
				for (ch = 0; ch < 2; ch++)
					radio->tx_asrc_buf[ch] = realloc(radio->tx_asrc_buf[ch], sizeof(sample_t) * max);
				radio->tx_asrc_buf_size = max;
			}
			in[0] = radio->tx_asrc_buf[0];
			in[1] = radio->tx_asrc_buf[1];
			in_num = asrc_process(&radio->tx_asrc, audio_samples, rc, in, max);
			if (in_num < 0)
				in_num = 0;
		}
		for (ch = 0; ch < radio->tx_audio_channels && ch < 2; ch++) {
			if (in_num > 0) {
				jf = jitter_frame_alloc(NULL, NULL, (uint8_t *)in[ch], in_num * sizeof(*(in[ch])), 0, radio->tx_sequence[ch], radio->tx_timestamp[ch], 123);
				if (jf)
					jitter_save(&radio->tx_dejitter[ch], jf);
				radio->tx_sequence[ch] += 1;
				radio->tx_timestamp[ch] += in_num;
			}
			/* a gap fades to silence (not the jitter buffer's repeat: a buzz) */
			jitter_load_samples(&radio->tx_dejitter[ch], (uint8_t *)audio_samples[ch], audio_num, sizeof(*(audio_samples[ch])), radio_conceal_fade, &radio->tx_conceal[ch]);
			if (!radio->tx_dejitter[ch].in_conceal && audio_num > 0) {
				radio->tx_conceal[ch].active = 0;
				radio->tx_conceal[ch].last = audio_samples[ch][audio_num - 1];
			}
		}
		/* the fill after the transmitter took its part: the newest
		 * sample's end less the jitter buffer's read position */
		if (radio->tx_asrc_on && radio->tx_dejitter[0].window_valid) {
			struct timespec ts;
			double fill = (double)(int32_t)(radio->tx_timestamp[0] - radio->tx_dejitter[0].window_timestamp);
			clock_gettime(CLOCK_MONOTONIC, &ts);
			asrc_update(&radio->tx_asrc, fill, ts.tv_sec + ts.tv_nsec * 1e-9);
			radio->tx_asrc_log += (double)audio_num / radio->tx_audio_samplerate;
			if (radio->tx_asrc_log >= 10.0) {
				radio->tx_asrc_log = 0.0;
				LOGP(DRADIO, LOGL_INFO, "TX audio clock: %+.1f ppm against the sound card, buffer %.1f ms (target %.0f), %d re-centres\n",
				     asrc_ppm(&radio->tx_asrc), fill * 1000.0 / radio->tx_audio_samplerate, 50.0, radio->tx_asrc.recentres);
			}
		}
	}

	return 0;
}
#endif

/* The audio channels of the source to what the modulation carries: sum and difference in stereo, the sum in mono */
static void radio_tx_matrix(radio_t *radio, sample_t **audio_samples, int audio_num)
{
	int i;

	if (radio->stereo && radio->tx_audio_channels == 1) {
		/* mono to stereo: scale sum to (1-pilot), differential signal is 0 */
		double sum_scale = radio->fm_compandor ? 0.91 : 0.9;
		for (i = 0; i < audio_num; i++) {
			audio_samples[0][i] *= sum_scale;
			audio_samples[1][i] = 0.0;
		}
	}
	if (radio->stereo && radio->tx_audio_channels == 2) {
		/* stereo: sum and diff each get (1-pilot)/2 */
		double half_scale = radio->fm_compandor ? 0.455 : 0.45;
		double left, right;
		for (i = 0; i < audio_num; i++) {
			left = audio_samples[0][i];
			right = audio_samples[1][i];
			audio_samples[0][i] = (left + right) * half_scale;
			audio_samples[1][i] = (left - right) * half_scale;
		}
	}
	if (!radio->stereo && radio->tx_audio_channels == 2) {
		/* stereo to mono: sum both channel */
		for (i = 0; i < audio_num; i++)
			audio_samples[0][i] = (audio_samples[0][i] + audio_samples[1][i]) / 2.0;
	}
}

/* The audio at its own rate: DC removal, volume, the high pass under CTCSS / DCS, and for FM compandor, pre-emphasis with band limit and limiter */
static void radio_tx_audio_rate(radio_t *radio, sample_t **audio_samples, int audio_num)
{
	int i;

	/* remove DC */
	// iir_process(&radio->tx_dc_removal[0], audio_samples[0], audio_num);
	// if (radio->stereo)
	// 	iir_process(&radio->tx_dc_removal[1], audio_samples[1], audio_num);
	
	/* DC blocker: y[n] = x[n] - x[n-1] + R * y[n-1]; its cut-off is (1 - R) x rate / (2 pi),
	 * 3.8 Hz at 48 kHz */
	{
		double R = 0.9995;
		double x, y;
		int i;
		
		/* Channel 0 (Left/Mono) */
		for (i = 0; i < audio_num; i++) {
			x = audio_samples[0][i];
			y = x - radio->tx_dc_prev_x[0] + R * radio->tx_dc_prev_y[0];
			radio->tx_dc_prev_x[0] = x;
			radio->tx_dc_prev_y[0] = y;
			audio_samples[0][i] = y;
		}

		/* Channel 1 (Right) */
		if (radio->stereo) {
			for (i = 0; i < audio_num; i++) {
				x = audio_samples[1][i];
				y = x - radio->tx_dc_prev_x[1] + R * radio->tx_dc_prev_y[1];
				radio->tx_dc_prev_x[1] = x;
				radio->tx_dc_prev_y[1] = y;
				audio_samples[1][i] = y;
			}
		}
	}



	/* gain volume */
	if (radio->volume != 1.0) {
		for (i = 0; i < audio_num; i++)
			audio_samples[0][i] *= radio->volume;
		if (radio->stereo) {
			for (i = 0; i < audio_num; i++)
				audio_samples[1][i] *= radio->volume;
		}
	}

	/* CTCSS / DCS sent: the voice above 300 Hz (clear of them) */
	if (radio->modulation == MODULATION_FM) {
		subaud_enc_status_t ss;

		subaud_enc_get_status(&radio->tx_subaud, &ss);
		if (ss.mode != SUBAUD_OFF) {
			subaud_hp_process(&radio->tx_subaud_hp[0], audio_samples[0], audio_num);
			if (radio->stereo)
				subaud_hp_process(&radio->tx_subaud_hp[1], audio_samples[1], audio_num);
		}
	}

	/* FM at the audio rate (radio.h): the compandor (an option), the
	 * pre-emphasis with the 15 kHz band limit, the limiter last */
	if (radio->tx_fir) {
		if (radio->fm_compandor) {
			compress_audio(&radio->fm_compandor_state, audio_samples[0], audio_num);
			if (radio->stereo)
				compress_audio(&radio->fm_compandor_state, audio_samples[1], audio_num);
		}
		radio_txf_process(radio->tx_fir, audio_samples[0], radio->stereo ? audio_samples[1] : NULL, audio_num);
		/* two-way: the scaler instead, at the signal rate (below) */
		if (!radio->tx_scaler)
			radio_txlim_process(radio->tx_lim, audio_samples[0], radio->stereo ? audio_samples[1] : NULL, audio_num);
	}
}

/* FM: the clipper as a guard after the limiter; in mono the audio held at the clip level and the CTCSS tone or DCS code added */
static void radio_tx_fm_clip(radio_t *radio, sample_t **signal_samples, int signal_num)
{
	int i;

	/* compandor, pre-emphasis, band limit and limiter ran at the
	 * audio rate (radio.h); the clipper stays as a guard, counted
	 * (the limiter leaves it nothing) */
	for (i = 0; i < signal_num; i++)
		if (fabs(signal_samples[0][i]) > RADIO_CLIP_KNEE(radio))
			radio->tx_clipper_hits++;
	clipper_process(signal_samples[0], signal_num);

	if (radio->stereo) {
		for (i = 0; i < signal_num; i++)
			if (fabs(signal_samples[1][i]) > radio->clip_level)
				radio->tx_clipper_hits++;
		clipper_process(signal_samples[1], signal_num);
	} else {
		/* mono: the audio held at the clip level (BS.450 2.2.3.5:
		 * never beyond +-75 kHz; RDS is added within its budget);
		 * a CTCSS tone / DCS code takes its share off the voice and is
		 * added after it (never beyond the rated deviation: TIA-603-E
		 * 3.4.10), not pre-emphasized */
		subaud_enc_cfg_t sc;
		subaud_enc_status_t ss;
		double clip = radio->clip_level;

		subaud_enc_get_cfg(&radio->tx_subaud, &sc);
		subaud_enc_get_status(&radio->tx_subaud, &ss);
		if (ss.mode != SUBAUD_OFF && ss.tail != 2)
			clip -= sc.level_hz / radio->fm_deviation;
		for (i = 0; i < signal_num; i++)
			if (fabs(signal_samples[0][i]) > clip) {
				signal_samples[0][i] = (signal_samples[0][i] > 0.0) ? clip : -clip;
				radio->tx_mpx_clipped++;
			}
		subaud_enc_add(&radio->tx_subaud, signal_samples[0], signal_num);
	}
}

/* FM: the multiplex from the audio: pilot and difference on 38 kHz, RDS, subcarriers, then scaled to the deviation (Hz) */
static void radio_tx_fm_multiplex(radio_t *radio, sample_t **signal_samples, int signal_num)
{
	int i;

	/* Advance pilot phase if Stereo OR RDS is enabled */
	if (radio->stereo || radio->rds || radio->rds2) {
		double phasestep = radio->pilot_phasestep;
		double phase = radio->tx_pilot_phase;
		double start_phase = phase; /* Capture start phase for RDS */
		
		for (i = 0; i < signal_num; i++) {
			/* Add pilot tone only if Stereo */
			if (radio->stereo) {
				/* pilot (19 kHz) and the difference on 38 kHz */
				double s19, s38, sc_cos, a;

				if (fm_fast_math_enabled()) {
					fm_fast_sincos(phase * (65536.0 / (2.0 * M_PI)), &s19, &sc_cos);
					fm_fast_sincos(phase * 2.0 * (65536.0 / (2.0 * M_PI)), &s38, &sc_cos);
				} else {
					s19 = sin(phase);
					s38 = sin(phase * 2);
				}
				/* the audio part of the multiplex held at the clip
				 * level (BS.450 2.2.3.5: never beyond +-75 kHz) */
				a = signal_samples[0][i] + signal_samples[1][i] * s38;
				if (fabs(a) > radio->clip_level) {
					a = (a > 0.0) ? radio->clip_level : -radio->clip_level;
					radio->tx_mpx_clipped++;
				}
				signal_samples[0][i] = a + s19 * radio->pilot_level;
			}
			
			phase += phasestep;
			if (phase >= 2.0 * M_PI)
				phase -= 2.0 * M_PI;
		}
		radio->tx_pilot_phase = phase;

		/* Add RDS subcarrier if enabled (phase-locked to pilot at 3x frequency) */
		if (radio->rds || radio->rds2) {
			rds_encoder_process(&radio->rds_enc, signal_samples[0], signal_num,
					    start_phase, radio->pilot_phasestep);
			
			/*
			 * TODO: RDS2 Additional Subcarriers (IEC 62106-2:2021)
			 * ---------------------------------------------------
			 * If rds2 flag is set, we should add 3 more BPSK streams:
			 *
			 *   Stream 2:  66.5 kHz   (free-running, NOT pilot harmonic)
			 *   Stream 3:  71.25 kHz  (free-running, NOT pilot harmonic)
			 *   Stream 4:  76.0 kHz   (4 x pilot, CAN be phase-locked)
			 *
			 * Implementation would look like:
			 *   if (radio->rds2) {
			 *       rds2_encoder_process(&radio->rds2_enc, signal_samples[0],
			 *                            signal_num, start_phase, 
			 *                            radio->pilot_phasestep);
			 *   }
			 *
			 * Note: Streams 2 & 3 require independent NCOs because:
			 *   - 66.5 kHz = 19 kHz x 3.5   (not integer harmonic)
			 *   - 71.25 kHz = 19 kHz x 3.75 (not integer harmonic)
			 *
			 * Stream 4 can use: sin(pilot_phase * 4) for 76 kHz
			 *
			 * Injection level: ~2-5% per stream (same as original RDS)
			 * Total RDS2 injection: up to 4 x 5% = 20% (aggressive)
			 *
			 * See rds.c for rds2_encoder_t stub structure.
			 */
		}
	}
	/* SCA subcarriers: their injection is outside the audio budget (radio_init) */
	if (radio->sca_n)
		radio_sca_tx(radio, signal_samples[0], signal_num);
	if (radio->tx_tap)
		radio->tx_tap(radio->tx_tap_arg, signal_samples[0], signal_num);
	/* the multiplex into a file (--write-tx-mpx): as the modulator takes it */
	if (radio->mpx_out[1].open)
		radio_mpx_out_write(radio, 1, signal_samples[0], signal_num);
	for (i = 0; i < signal_num; i++)
		signal_samples[0][i] *= radio->fm_deviation;
}

/* AM with carrier: compandor, the guard against overshoot, the band limit and the modulator */
static void radio_tx_am(radio_t *radio, sample_t **signal_samples, uint8_t *signal_power, int signal_num, float *baseband)
{
	int i;

	/* Apply compandor (audio compressor) if enabled - before clipping (two-way: before
	 * the scaler, above) */
	if (radio->am_compandor && !radio->tx_scaler)
		compress_audio(&radio->am_compandor_state, signal_samples[0], signal_num);
	if (radio->am_broadcast && radio->tx_scaler) {
		/* AM broadcast: the scaler held negative peaks at 100 %, positive at the option
		 * (up to 125 %): a guard there only, counted (the symmetric soft clipper would cut
		 * the positive peaks at 100 %) */
		for (i = 0; i < signal_num; i++) {
			if (signal_samples[0][i] > radio->am_pos_peak) {
				signal_samples[0][i] = radio->am_pos_peak;
				radio->tx_clipper_hits++;
			} else if (signal_samples[0][i] < -1.0) {
				signal_samples[0][i] = -1.0;
				radio->tx_clipper_hits++;
			}
		}
	} else {
		/* also clip to prevent overshooting after audio filtering (counted) */
		for (i = 0; i < signal_num; i++)
			if (fabs(signal_samples[0][i]) > RADIO_CLIP_KNEE(radio))
				radio->tx_clipper_hits++;
		clipper_process(signal_samples[0], signal_num);
	}
	iir_process(&radio->tx_am_bw_limit, signal_samples[0], signal_num);
	/* Debug: show peak audio level going into AM modulator */
	{
		static int am_dbg_cnt = 0;
		if (++am_dbg_cnt >= 100) {
			double peak = 0.0;
			for (int j = 0; j < signal_num; j++)
				if (fabs(signal_samples[0][j]) > peak)
					peak = fabs(signal_samples[0][j]);
			LOGP(DRADIO, LOGL_DEBUG, "AM audio peak: %.3f (mod depth %.0f%%)\n", peak, peak * 100.0);
			am_dbg_cnt = 0;
		}
	}
	am_modulate_complex(&radio->am_mod, signal_samples[0], signal_power, signal_num, baseband);
}

int radio_tx(radio_t *radio, float *baseband, int signal_num)
{
	int i;
	int audio_num;
	sample_t *audio_samples[2];
	sample_t *signal_samples[3];
	uint8_t *signal_power;
	txctl_out_t ko;
	int src_mode, off;
	enum radio_test_signal test_signal;
#if 0 /* TX debug */
	int tx_debug_this_call;
#endif
#if 0 /* TX debug */
	tx_dbg.call_count++;
	tx_debug_this_call = (tx_dbg.call_count % tx_dbg.dump_interval == 0);
#endif

	if (signal_num > radio->buffer_size) {
		LOGP(DRADIO, LOGL_ERROR, "signal_num > buffer_size, please fix!.\n");
		abort();
	}

	/* audio samples: exactly those the resampler takes from its state to
	 * give signal_num samples, so the signal is signal_num, never more
	 * (the caller's buffer holds signal_num) */
	if (radio->use_polyphase)
		audio_num = radio_resamp_need(&radio->tx_rs, signal_num);
	else
		audio_num = samplerate_upsample_input_num(&radio->tx_resampler[0], signal_num);

	if (audio_num > radio->audio_buffer_size) {
		LOGP(DRADIO, LOGL_ERROR, "audio_num > audio_buffer_size (%d > %d), please fix!\n", audio_num, radio->audio_buffer_size);
		abort();
	}

	/* Skip processing if no audio samples to process.
	 * This happens when tosend is very small (3-6 signal samples) and rounds
	 * down to 0 audio samples. Processing zero audio through the resampler
	 * produces ~10 orphan signal samples from stale filter state, which
	 * create micro-glitches (pops) in the FM output that real receivers hear. */
	if (audio_num <= 0) {
		return 0;
	}
	audio_samples[0] = radio->audio_buffer;
	audio_samples[1] = radio->audio_buffer + radio->audio_buffer_size;

	/* Use TX-only signal buffer */
	signal_samples[0] = radio->tx_signal_buffer;
	signal_samples[1] = radio->tx_signal_buffer + radio->signal_buffer_size;
	signal_samples[2] = radio->tx_signal_buffer + radio->signal_buffer_size * 2;
	signal_power = radio->signal_power_buffer;

	radio_tx_keying(radio, signal_num, &ko);
	/* off (not the block that ramps it down): nothing sent, nothing processed; a sound card's
	 * path still runs (its clock converter and jitter buffer follow the card: no old audio at
	 * the next key-up), its audio dropped */
	off = (!ko.carrier && !radio->tx_carrier_prev);
	if (off && radio->tx_audio_mode != AUDIO_MODE_AUDIODEV) {
		memset(baseband, 0, sizeof(float) * 2 * signal_num);
		return signal_num;
	}
	radio->tx_carrier_prev = ko.carrier;
	/* the live source is read only while it is sent (a file goes on where it stopped); a sound
	 * card always */
	test_signal = (ko.src == TXCTL_SRC_LIVE) ? radio->tx_test_signal : RADIO_TEST_OFF;
	src_mode = ((ko.src == TXCTL_SRC_LIVE && !test_signal) || radio->tx_audio_mode == AUDIO_MODE_AUDIODEV) ? (int)radio->tx_audio_mode : -1;

	/* get audio to be sent */
	switch (src_mode) {
	case -1:
		break;
	case AUDIO_MODE_WAVEFILE:
		radio_tx_read_wave(radio, audio_samples, audio_num);
		break;
#ifdef HAVE_ALSA
	case AUDIO_MODE_AUDIODEV:
		if (radio_tx_read_card(radio, audio_samples, audio_num) < 0)
			return 0;
		break;
#endif
	case AUDIO_MODE_TESTTONE:
	case AUDIO_MODE_TESTSIG:
		radio_test_samples(radio, src_mode == AUDIO_MODE_TESTSIG, audio_samples, audio_num);
		break;
	default:
		LOGP(DRADIO, LOGL_ERROR, "Wrong audio mode, please fix!\n");
		return -EINVAL;
	}
	if (off) {
		/* the sound card read: nothing sent */
		memset(baseband, 0, sizeof(float) * 2 * signal_num);
		return signal_num;
	}
	if (test_signal)
		radio_test_samples(radio, test_signal == RADIO_TEST_CYCLE, audio_samples, audio_num);
	/* a file played once, or silence (the tail, a sound card's audio not sent) */
	if (ko.src == TXCTL_SRC_FILE && radio->tx_item_open)
		wave_read(&radio->tx_item_play, audio_samples, audio_num);
	else if (ko.src != TXCTL_SRC_LIVE) {
		memset(audio_samples[0], 0, sizeof(sample_t) * audio_num);
		memset(audio_samples[1], 0, sizeof(sample_t) * audio_num);
	}
	/* the level convention (radio.h): the audio in deviation units (1.0 = rated) */
	{
		double g = (ko.src == TXCTL_SRC_FILE) ? radio->tx_level_gain * radio->tx_item_gain :
			   (ko.src == TXCTL_SRC_LIVE) ? radio->tx_live_gain : 1.0;

		/* the levels that a station started with this signal has */
		if (test_signal)
			g = (test_signal == RADIO_TEST_TONE && radio->scaled) ? radio->ref_fraction : 1.0;
		if (g != 1.0)
			for (i = 0; i < audio_num; i++) {
				audio_samples[0][i] *= g;
				audio_samples[1][i] *= g;
			}
	}

#if 0 /* TX debug: boundary pop detection */
	/* === TX DEBUG: Check EVERY call for inter-block boundary pops === */
	if (audio_num > 1 && tx_boundary.initialized) {
		double boundary_jump = fabs(audio_samples[0][0] - tx_boundary.last_sample_ch0);
		/* Compare boundary jump to the max intra-block jump */
		double max_intra_jump = 0.0;
		for (i = 1; i < audio_num; i++) {
			double j = fabs(audio_samples[0][i] - audio_samples[0][i-1]);
			if (j > max_intra_jump) max_intra_jump = j;
		}
		/* A real pop: boundary jump is significantly larger than any jump within the block.
		 * This means the discontinuity is at the block boundary, not in the audio content. */
		if (boundary_jump > 0.1 && boundary_jump > max_intra_jump * 2.0) {
			tx_boundary.boundary_pop_count++;
			LOGP(DRADIO, LOGL_NOTICE, "TX POP #%d at call %d: boundary=%.4f vs intra=%.4f (ratio=%.1fx) prev_last=%.4f first=%.4f\n",
			     tx_boundary.boundary_pop_count, tx_dbg.call_count,
			     boundary_jump, max_intra_jump, boundary_jump / (max_intra_jump + 1e-9),
			     tx_boundary.last_sample_ch0, audio_samples[0][0]);
		}
	}
	if (audio_num > 0) {
		tx_boundary.last_sample_ch0 = audio_samples[0][audio_num - 1];
		if (radio->tx_audio_channels == 2)
			tx_boundary.last_sample_ch1 = audio_samples[1][audio_num - 1];
		tx_boundary.initialized = 1;
	}

	/* === TX DEBUG: Stage 1 - After audio source read === */
	if (tx_debug_this_call) {
		LOGP(DRADIO, LOGL_DEBUG, "TX call #%d: audio_num=%d signal_num=%d mode=%d\n",
		     tx_dbg.call_count, audio_num, signal_num, radio->tx_audio_mode);
		tx_debug_stats("1_src", audio_samples[0], audio_num, 0, &tx_dbg.prev_last[0], &tx_dbg.disc_count[0]);
		if (radio->tx_audio_channels == 2)
			tx_debug_stats("1_src", audio_samples[1], audio_num, 1, &tx_dbg.prev_last[1], &tx_dbg.disc_count[1]);
	}
#endif

	radio_tx_matrix(radio, audio_samples, audio_num);

#if 0 /* TX debug: Stage 2 */
	/* === TX DEBUG: Stage 2 - After stereo matrix === */
	if (tx_debug_this_call) {
		tx_debug_stats("2_matrix", audio_samples[0], audio_num, 0, &tx_dbg.prev_last[2], &tx_dbg.disc_count[2]);
		if (radio->stereo)
			tx_debug_stats("2_matrix", audio_samples[1], audio_num, 1, &tx_dbg.prev_last[3], &tx_dbg.disc_count[3]);
	}
#endif

	radio_tx_audio_rate(radio, audio_samples, audio_num);

#if 0 /* TX debug: Stage 3 */
	/* === TX DEBUG: Stage 3 - After DC removal + volume === */
	if (tx_debug_this_call) {
		tx_debug_stats("3_dc_vol", audio_samples[0], audio_num, 0, &tx_dbg.prev_last[4], &tx_dbg.disc_count[4]);
	}
#endif

	/* upsample (or resample with polyphase) */
	if (radio->use_polyphase) {
		signal_num = radio_resamp_process(&radio->tx_rs, audio_samples[0], radio->stereo ? audio_samples[1] : NULL, audio_num,
						  signal_samples[0], radio->stereo ? signal_samples[1] : NULL, signal_num);

	} else {
		/* audio_num is what signal_num outputs take (input_num above) */
		samplerate_upsample(&radio->tx_resampler[0], audio_samples[0], audio_num, signal_samples[0], signal_num);
		if (radio->stereo)
			samplerate_upsample(&radio->tx_resampler[1], audio_samples[1], audio_num, signal_samples[1], signal_num);
	}

	/* two-way: the scaler (radio.h) on what is modulated, its limit the rated deviation less the
	 * CTCSS / DCS share, or 100 % AM / the SSB peak: the clips after it never act */
	if (radio->tx_scaler) {
		double lim = (radio->modulation == MODULATION_FM) ? radio->clip_level : 1.0;

		/* the AM compandor before the scaler (after it, it lifted the audio into the clip) */
		if (radio->modulation == MODULATION_AM_DSB && radio->am_compandor)
			compress_audio(&radio->am_compandor_state, signal_samples[0], signal_num);
		if (radio->modulation == MODULATION_FM) {
			subaud_enc_cfg_t sc;
			subaud_enc_status_t ss;

			subaud_enc_get_cfg(&radio->tx_subaud, &sc);
			subaud_enc_get_status(&radio->tx_subaud, &ss);
			if (ss.mode != SUBAUD_OFF && ss.tail != 2)
				lim -= sc.level_hz / radio->fm_deviation;
		}
		radio->tx_scaler->target = lim * RADIO_SCALER_TARGET;
		radio_txlim_process(radio->tx_scaler, signal_samples[0], NULL, signal_num);
	}

	/* prepare baseband; the carrier off ramps down in this block (the modulator's ramp) */
	memset(baseband, 0, sizeof(float) * 2 * signal_num);
	memset(signal_power, ko.carrier ? 1 : 0, signal_num);

#if 0 /* TX debug: Stage 4 */
	/* === TX DEBUG: Stage 4 - After upsample === */
	if (tx_debug_this_call) {
		tx_debug_stats("4_upsamp", signal_samples[0], signal_num, 0, &tx_dbg.prev_last[5], &tx_dbg.disc_count[5]);
	}
#endif

	/* filter audio (remove DC, remove high frequencies, pre-emphasis)
	 * and modulate */
	switch (radio->modulation) {
	case MODULATION_FM:
		radio_tx_fm_clip(radio, signal_samples, signal_num);

#if 0 /* TX debug: Stage 5 - clipper */
		/* === TX DEBUG: Stage 5 - After pre-emphasis + clipper === */
		if (tx_debug_this_call) {
			double peak5 = 0.0;
			for (i = 0; i < signal_num; i++) {
				double v = fabs(signal_samples[0][i]);
				if (v > peak5) peak5 = v;
			}
			LOGP(DRADIO, LOGL_DEBUG,
			     "TX CLIPPER: sum_peak=%.4f clip_at=%.4f %s\n",
			     peak5, radio->clip_level,
			     (peak5 >= radio->clip_level - 0.01) ? "(clipper active)" : "(no clipping)");
			tx_debug_stats("5_emph_clip", signal_samples[0], signal_num, 0, &tx_dbg.prev_last[6], &tx_dbg.disc_count[6]);
		}
#endif
		
		radio_tx_fm_multiplex(radio, signal_samples, signal_num);

#if 0 /* TX debug: Stage 6 - deviation */
		/* === TX DEBUG: Stage 6 - Final composite (after pilot+RDS, before FM mod) === */
		if (tx_debug_this_call) {
			/* Measure peak composite BEFORE deviation scaling (normalized 0..1) */
			double peak_norm = 0.0;
			for (i = 0; i < signal_num; i++) {
				double v = fabs(signal_samples[0][i]) / radio->fm_deviation;
				if (v > peak_norm) peak_norm = v;
			}
			double peak_khz = peak_norm * radio->fm_deviation / 1000.0;
			int clipping = (peak_norm > 1.0);
			LOGP(DRADIO, LOGL_DEBUG,
			     "TX DEVIATION: peak=%.3f (%.1f kHz / +/-%.0f kHz = %.1f%%)%s\n",
			     peak_norm, peak_khz, radio->fm_deviation / 1000.0,
			     peak_norm * 100.0, clipping ? " ** OVER-DEVIATION **" : "");

			tx_debug_stats("6_composite", signal_samples[0], signal_num, 0, &tx_dbg.prev_last[7], &tx_dbg.disc_count[7]);
			/* Summary: discontinuity counts across all stages */
			LOGP(DRADIO, LOGL_DEBUG, "TX disc counts: src=%d matrix=%d dc_vol=%d upsamp=%d emph=%d composite=%d\n",
			     tx_dbg.disc_count[0], tx_dbg.disc_count[2], tx_dbg.disc_count[4],
			     tx_dbg.disc_count[5], tx_dbg.disc_count[6], tx_dbg.disc_count[7]);
			tx_dbg.total_audio_samples += audio_num;
			tx_dbg.total_signal_samples += signal_num;
			LOGP(DRADIO, LOGL_DEBUG, "TX totals: calls=%d audio_samples=%lu signal_samples=%lu\n",
			     tx_dbg.call_count, tx_dbg.total_audio_samples, tx_dbg.total_signal_samples);
		}
#endif

		/* a frequency-only transmitter (rpitx) holds each sample's frequency for a sample
		 * period: the multiplex reaches the air through that hold, sin(x)/x, -0.4 dB at 38 kHz
		 * at 228 kS/s - L-R weaker than L+R, separation at most ~33 dB (measured 31 on air).
		 * The inverse: [-a, 1 + 2a, -a] (one sample of delay), exact at 38 kHz, within 0.1 %
		 * at 19 kHz and 0.2 dB at 57 kHz (radio_init()). */
		if (radio->tx_zoh_a > 0.0) {
			double a = radio->tx_zoh_a;

			for (int i = 0; i < signal_num; i++) {
				sample_t x = signal_samples[0][i];

				signal_samples[0][i] = (1.0 + 2.0 * a) * radio->tx_zoh_x1 - a * (x + radio->tx_zoh_x2);
				radio->tx_zoh_x2 = radio->tx_zoh_x1;
				radio->tx_zoh_x1 = x;
			}
		}
		fm_modulate_complex(&radio->fm_mod, signal_samples[0], signal_power, signal_num, baseband);
		break;
	case MODULATION_AM_DSB:
		radio_tx_am(radio, signal_samples, signal_power, signal_num, baseband);
		break;
	case MODULATION_AM_USB:
		/* also clip to prevent overshooting after audio filtering (counted) */
		for (i = 0; i < signal_num; i++)
			if (fabs(signal_samples[0][i]) > RADIO_CLIP_KNEE(radio))
				radio->tx_clipper_hits++;
		clipper_process(signal_samples[0], signal_num);
		iir_process(&radio->tx_am_bw_limit, signal_samples[0], signal_num);
		am_modulate_ssb(&radio->am_mod, signal_samples[0], signal_power, signal_num, baseband, 1);
		break;
	case MODULATION_AM_LSB:
		/* also clip to prevent overshooting after audio filtering (counted) */
		for (i = 0; i < signal_num; i++)
			if (fabs(signal_samples[0][i]) > RADIO_CLIP_KNEE(radio))
				radio->tx_clipper_hits++;
		clipper_process(signal_samples[0], signal_num);
		iir_process(&radio->tx_am_bw_limit, signal_samples[0], signal_num);
		am_modulate_ssb(&radio->am_mod, signal_samples[0], signal_power, signal_num, baseband, 0);
		break;
	default:
		break;
	}

	return signal_num;
}

#ifdef AUDIO_DEBUG
static void calc_audio_metrics(const sample_t *in, int n, double *peak, double *rms, double *hf_rms)
{
	int i;
	double p = 0.0, e = 0.0, hf_e = 0.0;

	if (!in || n <= 0) {
		*peak = 0.0;
		*rms = 0.0;
		*hf_rms = 0.0;
		return;
	}

	for (i = 0; i < n; i++) {
		double v = in[i];
		double a = fabs(v);
		if (a > p)
			p = a;
		e += v * v;
		if (i > 0) {
			double d = v - in[i - 1];
			hf_e += d * d;
		}
	}

	*peak = p;
	*rms = sqrt((e + 1e-12) / (n + 1e-12));
	*hf_rms = sqrt((hf_e + 1e-12) / ((n > 1 ? n - 1 : 1) + 1e-12));
}
#endif

/* FM: the CTCSS / DCS decoder and the noise squelch on the discriminator output of one block */
static void radio_rx_fm_squelch(radio_t *radio, sample_t **samples, float *baseband, int signal_num)
{
	subaud_dec_cfg_t dc;

	subaud_dec_get_cfg(&radio->rx_subaud, &dc);
	if (dc.mode != SUBAUD_OFF)
		subaud_dec_process(&radio->rx_subaud, samples[0], signal_num);
	/* the noise squelch from the same discriminator and the I/Q it was fed; when the
	 * carrier goes, the tone / code decoder starts anew (no leftover from the last
	 * transmission at the next) */
	if (radio->rx_sql_init && radio->rx_sql.cfg.mode != FMSQL_OFF) {
		fmsql_process(&radio->rx_sql, samples[0], baseband, signal_num);
		radio->rx_sql_log += signal_num;
		if (radio->rx_sql_log >= radio->signal_samplerate) {
			radio->rx_sql_log = 0;
			LOGP(DRADIO, LOGL_DEBUG, "RX squelch: SINAD %.1f dB, %s\n", radio->rx_sql.st.sinad_db, radio->rx_sql.st.open ? "open" : "closed");
		}
		if (radio->rx_sql.st.seq != radio->rx_sql_seq) {
			radio->rx_sql_seq = radio->rx_sql.st.seq;
			if (radio->rx_sql.st.open && !radio->rx_sql_was_open)
				LOGP(DRADIO, LOGL_INFO, "RX squelch open (SINAD %.1f dB)\n", radio->rx_sql.st.sinad_db);
			else if (!radio->rx_sql.st.open && radio->rx_sql_was_open) {
				LOGP(DRADIO, LOGL_INFO, "RX squelch closed (SINAD %.1f dB, opened %lu times)\n", radio->rx_sql.st.sinad_db,
				     radio->rx_sql.st.opens);
				if (dc.mode != SUBAUD_OFF)
					subaud_dec_reset(&radio->rx_subaud);
			}
			radio->rx_sql_was_open = radio->rx_sql.st.open;
		}
	}
}

/* FM: the carrier-to-noise ratio of the block and what follows from it (soft mute, the periodic log) */
static void radio_rx_fm_quality(radio_t *radio, sample_t **samples, int signal_num)
{
	radio_cnr_process(&radio->rx_cnr, samples[0], signal_num);
	radio->rx_cnr_log += signal_num;
	if (radio->rx_cnr_log >= radio->signal_samplerate) {
		radio->rx_cnr_log = 0;
		if (radio->rx_mute_on)
			LOGP(DRADIO, LOGL_INFO, "RX quality: CNR %.1f dB, soft mute %.1f dB (its CNR %.1f)\n", radio->rx_cnr.cnr_db,
			     20.0 * log10(radio->rx_mute_target), radio->rx_mute_cnr);
		else
			LOGP(DRADIO, LOGL_INFO, "RX quality: CNR %.1f dB\n", radio->rx_cnr.cnr_db);
		LOGP(DRADIO, LOGL_DEBUG, "RX quality: CNR per band 45k %.1f, 63.5k %.1f, 79.5k %.1f, 100k %.1f, 106.5k %.1f dB (-1: unused)\n",
		     radio->rx_cnr.band_db[0], radio->rx_cnr.band_db[1], radio->rx_cnr.band_db[2], radio->rx_cnr.band_db[3],
		     radio->rx_cnr.band_db[4]);
		/* a multiplex file: its level is --mpx-scale's; the pilot (stations 8 .. 10 %) checks it */
		if (radio->opts.mpx_in && radio->stereo)
			LOGP(DRADIO, LOGL_INFO, "Multiplex file: pilot %.2f %% (at --mpx-scale %.0f Hz)%s\n", 100.0 * radio->rx_pilot_mag_avg,
			     radio->opts.mpx_scale, radio->rx_pilot_locked ? "" : ", not locked");
	}
	/* soft mute: the control (RX_MUTE_*: down 120 ms, up 500 ms);
	 * the gain is ramped at the audio rate */
	if (radio->rx_mute_on && radio->rx_cnr.valid) {
		double dt = (double)signal_num / radio->signal_samplerate, cnr = radio->rx_cnr.cnr_db;
		double c = radio_cnr_control(radio->rx_mute_cnr, cnr, dt, RX_MUTE_ATTACK_S, RX_MUTE_RELEASE_S);

		/* above the start it does nothing: no need to follow higher */
		if (c > RX_SOFT_MUTE_START)
			c = RX_SOFT_MUTE_START;
		radio->rx_mute_cnr = c;
		radio->rx_mute_target = pow(10.0, -rx_soft_mute_db(c, radio->opts.rx_soft_mute_db, radio->rx_mute_wide) / 20.0);
	} else
		radio->rx_mute_target = 1.0;
}

/* FM: the frequency error of the block from the I/Q, and the correction of the demodulator that follows it slowly */
static void radio_rx_afc(radio_t *radio, float *baseband, int signal_num)
{
	int i;

	/* FLL: Process IQ samples to measure average frequency
	 * freq = d(phase)/dt = (phase[n] - phase[n-1]) per sample
	 * IIR filter gives average frequency = carrier offset */
	
	/* Compute FLL alpha from configured AFC time constant */
	if (radio->afc.fll_alpha == 0.0) {
		/* alpha = 1 / (time_constant * samplerate) */
		double tc_seconds = radio->afc.time_constant_s;
		if (tc_seconds < 0.1)
			tc_seconds = 0.1;
		radio->afc.fll_alpha = 1.0 / (tc_seconds * radio->signal_samplerate);
	}
	
	/* Process each IQ sample through FLL */
	for (i = 0; i < signal_num; i++) {
		double re = baseband[i * 2];
		double im = baseband[i * 2 + 1];
		
		/* Get phase of current sample */
		double phase = atan2(im, re);
		
		if (radio->afc.fll_initialized) {
			/* Compute instantaneous frequency (phase difference) */
			double delta_phase = phase - radio->afc.fll_last_phase;
			
			/* Normalize to [-pi, +pi] */
			while (delta_phase <= -M_PI) delta_phase += 2.0 * M_PI;
			while (delta_phase > M_PI) delta_phase -= 2.0 * M_PI;
			
			/* IIR filter: freq = alpha * delta_phase + (1-alpha) * freq */
			radio->afc.fll_freq = radio->afc.fll_alpha * delta_phase + 
			                      (1.0 - radio->afc.fll_alpha) * radio->afc.fll_freq;
		} else {
			radio->afc.fll_initialized = 1;
		}
		
		radio->afc.fll_last_phase = phase;
	}
	
	/* Convert FLL frequency (rad/sample) to Hz */
	double fll_freq_hz = (radio->afc.fll_freq * radio->signal_samplerate) / (2.0 * M_PI);
	
	/* Protect against NaN */
	if (!isfinite(fll_freq_hz))
		fll_freq_hz = 0.0;
	
	radio->afc.freq_error_hz = fll_freq_hz;
	
	/* Pilot accuracy measurement (when stereo/RDS active)
	 * This measures how accurate the station's 19 kHz pilot is - NOT tuning error!
	 * The pilot is always at 19 kHz in the FM baseband regardless of carrier offset.
	 * Useful for diagnosing station transmitter issues. */
	double pilot_accuracy_hz = 0.0;
	if (radio->stereo || radio->rds || radio->rds2) {
		pilot_accuracy_hz = pll_get_freq_error_hz(&radio->rx_pilot_pll, radio->signal_samplerate);
		if (!isfinite(pilot_accuracy_hz))
			pilot_accuracy_hz = 0.0;
	}
	
	/* Apply correction with confidence gate + deadband + slew limit.
	 * When pilot lock is unavailable (stereo/RDS modes), decay back to 0
	 * instead of following noisy FLL estimates. */
	double target_correction = radio->afc.freq_error_hz;
	int afc_confident = 1;
	if (radio->stereo || radio->rds || radio->rds2) {
		if (!pll_is_locked(&radio->rx_pilot_pll))
			afc_confident = 0;
	}
	if (!afc_confident)
		target_correction = 0.0;
	if (target_correction > radio->afc.max_correction_hz)
		target_correction = radio->afc.max_correction_hz;
	else if (target_correction < -radio->afc.max_correction_hz)
		target_correction = -radio->afc.max_correction_hz;
	if (fabs(target_correction) < AFC_DEADBAND_HZ)
		target_correction = 0.0;

	{
		double block_seconds = (double)signal_num / radio->signal_samplerate;
		double max_step = AFC_MAX_SLEW_HZ_PER_S * block_seconds;
		double delta = target_correction - radio->afc.correction_hz;
		if (delta > max_step)
			delta = max_step;
		else if (delta < -max_step)
			delta = -max_step;
		radio->afc.correction_hz += delta;
	}
	radio->afc.update_count++;
	
	/* Update FM demodulator NCO offset to correct carrier offset */
	fm_demod_set_offset(&radio->fm_demod, radio->afc.correction_hz);
	
	/* Track peak error for debug */
	double abs_err = fabs(radio->afc.freq_error_hz);
	if (abs_err > radio->afc.peak_error_hz)
		radio->afc.peak_error_hz = abs_err;

	/* Periodic AFC status log (every 10s) */
	{
		static double afc_log_timer = 0.0;
		struct timespec _ts;
		clock_gettime(CLOCK_MONOTONIC, &_ts);
		double now = _ts.tv_sec + _ts.tv_nsec / 1e9;
		if (afc_log_timer == 0.0) afc_log_timer = now;
		if (now - afc_log_timer >= 10.0) {
			LOGP(DRADIO, LOGL_INFO,
			     "AFC: err=%+.1fHz corr=%+.1fHz peak=%.1fHz pilot=%+.1fHz lock=%d\n",
			     radio->afc.freq_error_hz, radio->afc.correction_hz,
			     radio->afc.peak_error_hz, pilot_accuracy_hz,
			     pll_is_locked(&radio->rx_pilot_pll));
			radio->afc.peak_error_hz = 0.0;
			afc_log_timer = now;
		}
	}
	
	/* Update audio debug stats */
#ifdef AUDIO_DEBUG
	audio_debug_afc(&g_rx_debug,
	                radio->afc.freq_error_hz, radio->afc.correction_hz,
	                pilot_accuracy_hz,
	                0, pll_is_locked(&radio->rx_pilot_pll));
#endif
}

/* FM stereo: the pilot, its lock, the blend and the difference signal of one block */
static void radio_rx_stereo(radio_t *radio, sample_t **samples, int signal_num)
{
	
	/* Get pilot level and lock status from PLL */
	double pilot_mag = pll_get_level(&radio->rx_pilot_pll);
	int pll_locked = pll_is_locked(&radio->rx_pilot_pll);
	double freq_error_hz = pll_get_freq_error_hz(&radio->rx_pilot_pll, radio->signal_samplerate);
	
	/* IIR-smooth pilot magnitude (~100ms time constant) for hysteresis */
#define PILOT_MAG_SMOOTH_TC_S	0.1		/* 100 ms IIR time constant */
	{
		double alpha = (double)signal_num / (PILOT_MAG_SMOOTH_TC_S * radio->signal_samplerate);
		if (alpha > 1.0) alpha = 1.0;
		radio->rx_pilot_mag_avg += alpha * (pilot_mag - radio->rx_pilot_mag_avg);
	}
	
	/* Expose pilot magnitude for external use */
	radio->rx_pilot_mag = pilot_mag;
	
	/* Periodic debug: pilot magnitude, frequency error, lock state */
	{
		static double dbg_accum = 0.0;
		dbg_accum += signal_num;
		if (dbg_accum >= radio->signal_samplerate) {
			dbg_accum = 0.0;
			LOGP(DRADIO, LOGL_DEBUG,
			     "Stereo PLL: mag=%.4f avg=%.4f freq_err=%.1fHz pll_lock=%d "
			     "stereo=%d blend=%.0f%% hf=%.0f%% cnr=%.1fdB eff=%.1fdB hf eff=%.1fdB "
			     "above=%.0fms below=%.0fms cooldown=%.0fms\n",
			     pilot_mag,
			     radio->rx_pilot_mag_avg,
			     freq_error_hz,
			     pll_locked,
			     radio->rx_pilot_locked,
			     radio->rx_blend_lo * 100.0,
			     radio->rx_blend_hi * 100.0,
			     radio->rx_cnr.cnr_db,
			     radio->rx_blend_cnr,
			     radio->rx_hiblend_cnr,
			     radio->rx_pilot_above_samples / radio->signal_samplerate * 1000.0,
			     radio->rx_pilot_below_samples / radio->signal_samplerate * 1000.0,
			     (radio->rx_pilot_cooldown > 0.0 ? radio->rx_pilot_cooldown : 0.0) / radio->signal_samplerate * 1000.0);
		}
	}

	/* --- Pilot lock/unlock with integrating hysteresis + cooldown ---
	 *
	 * We use both PLL lock status AND pilot magnitude for robust detection.
	 * The PLL provides fast lock detection, but we add hysteresis to prevent
	 * rapid switching on weak/noisy signals.
	 *
	 * IEC 62106 / ITU-R BS.450 consumer practice: 50-200 ms each way.
	 */
	if (radio->rx_pilot_cooldown > 0.0)
		radio->rx_pilot_cooldown -= signal_num;

	if (!radio->rx_pilot_locked) {
		/* Trying to acquire stereo -- use smoothed magnitude to ignore noise dips */
		if (radio->rx_pilot_mag_avg >= PILOT_LOCK_THR && pll_locked) {
			radio->rx_pilot_above_samples += signal_num;
			radio->rx_pilot_below_samples  = 0.0;
			if (radio->rx_pilot_cooldown <= 0.0 &&
			    radio->rx_pilot_above_samples >= PILOT_ACQUIRE_S * radio->signal_samplerate) {
				radio->rx_pilot_locked        = 1;
				radio->rx_pilot_above_samples = 0.0;
				radio->rx_pilot_cooldown      = PILOT_COOLDOWN_S * radio->signal_samplerate;
				LOGP(DRADIO, LOGL_NOTICE, "Stereo pilot locked (mag=%.4f avg=%.4f freq_err=%.1fHz)\n",
				     pilot_mag, radio->rx_pilot_mag_avg, freq_error_hz);
			}
		} else {
			radio->rx_pilot_above_samples = 0.0;
		}
	} else {
		/* Monitoring for pilot loss */
		if (radio->rx_pilot_mag_avg < PILOT_UNLOCK_THR || !pll_locked) {
			radio->rx_pilot_below_samples += signal_num;
			radio->rx_pilot_above_samples  = 0.0;
			if (radio->rx_pilot_cooldown <= 0.0 &&
			    radio->rx_pilot_below_samples >= PILOT_LOSS_S * radio->signal_samplerate) {
				radio->rx_pilot_locked        = 0;
				radio->rx_pilot_below_samples = 0.0;
				radio->rx_pilot_cooldown      = PILOT_COOLDOWN_S * radio->signal_samplerate;
				LOGP(DRADIO, LOGL_NOTICE, "Stereo pilot lost (mag=%.4f avg=%.4f), switching to mono\n",
				     pilot_mag, radio->rx_pilot_mag_avg);
				/* Reset PLL when lock is lost */
				pll_reset(&radio->rx_pilot_pll);
			}
		} else {
			radio->rx_pilot_below_samples = 0.0;
		}
	}

	/* the audio band: the polyphase resampler stops it linearly (flat to
	 * 15 kHz, stopped before the pilot); these two IIRs only for the linear
	 * resampler, which has no such filter (they peaked +0.75 dB at 8 kHz and
	 * drooped -4.3 dB at 14 kHz) */
	if (!radio->use_polyphase) {
		iir_process(&radio->rx_lp_sum, samples[0], signal_num);
		iir_process(&radio->rx_lp_diff, samples[1], signal_num);
	}

	/* DEBUG: Track levels after stereo decode */
#ifdef AUDIO_DEBUG
	audio_debug_stage(&g_rx_debug, RX_STAGE_STEREO_DECODE, samples[0], signal_num);
	audio_debug_stage(&g_rx_debug, RX_STAGE_STEREO_DECODE, samples[1], signal_num);
#endif

	/* Stereo blend (RX_BLEND_*): the control here, applied at the audio
	 * rate (radio_hb_process()); mono without pilot lock, when forced, in
	 * mono mode and while the CNR is not known yet */
	{
		double dt = (double)signal_num / radio->signal_samplerate, cnr = radio->rx_cnr.cnr_db;
		double c = radio->rx_blend_cnr, ch = radio->rx_hiblend_cnr, lo, hi;
		double st = radio->opts.rx_blend_stereo, mo = radio->opts.rx_blend_mono, hm = radio->opts.rx_blend_hf_mono;
		double att = radio->opts.rx_blend_attack_s, rel = radio->opts.rx_blend_release_s;
		int mode = radio->opts.rx_stereo_mode;

		if (!radio->rx_pilot_locked || radio->rx_forced_mono || mode == RX_STEREO_MONO || (mode != RX_STEREO_FULL && !radio->rx_cnr.valid)) {
			lo = hi = 0.0;
			c = ch = radio->rx_blend_tgt = st;	/* full stereo when it starts again */
		} else if (mode == RX_STEREO_FULL) {
			lo = hi = 1.0;	/* full stereo whenever the pilot is locked, no blend */
		} else {
			/* the target moves when the CNR leaves the dead band
			 * around it; the stereo blend (the difference below 3
			 * kHz, all of it in blend mode) and the high blend
			 * (twice as fast) follow it */
			if (fabs(cnr - radio->rx_blend_tgt) > RX_BLEND_DEADBAND_DB)
				radio->rx_blend_tgt = cnr;
			c = radio_cnr_control(c, radio->rx_blend_tgt, dt, att, rel);
			ch = radio_cnr_control(ch, radio->rx_blend_tgt, dt, att / 2.0, rel / 2.0);
			lo = (c - mo) / (st - mo);
			hi = (ch - hm) / (st - hm);
			lo = (lo < 0.0) ? 0.0 : (lo > 1.0) ? 1.0 : lo;
			hi = (hi < 0.0) ? 0.0 : (hi > 1.0) ? 1.0 : hi;
			/* above 3 kHz never more stereo than below */
			if (mode == RX_STEREO_BLEND || hi > lo)
				hi = lo;
		}
		radio->rx_blend_cnr = c;
		radio->rx_hiblend_cnr = ch;
		radio->rx_blend_lo = lo;
		radio->rx_blend_hi = hi;
		radio->rx_stereo_blend = lo;
	}
}

/* FM: DC removal and de-emphasis of one block */
static void radio_rx_deemphasis(radio_t *radio, sample_t **samples, int signal_num)
{
	/* RX path: DC filter -> de-emphasis
	 * DC blocking removes any DC offset from FM demodulator output.
	 * De-emphasis restores flat frequency response. */
	if (fm_fast_math_enabled()) {
		dc_filter_fast(&radio->rx_dc_filter[0], samples[0], signal_num);
		/* Use RX-only filters for de-emphasis */
		de_emphasis_fast(&radio->fm_emphasis_fast_rx[0], samples[0], signal_num);
		if (radio->stereo) {
			dc_filter_fast(&radio->rx_dc_filter[1], samples[1], signal_num);
			de_emphasis_fast(&radio->fm_emphasis_fast_rx[1], samples[1], signal_num);
		}
	} else {
		/* Use RX-only filters for de-emphasis */
		dc_filter(&radio->fm_emphasis_rx[0], samples[0], signal_num);
		de_emphasis(&radio->fm_emphasis_rx[0], samples[0], signal_num);
		if (radio->stereo) {
			dc_filter(&radio->fm_emphasis_rx[1], samples[1], signal_num);
			de_emphasis(&radio->fm_emphasis_rx[1], samples[1], signal_num);
		}
	}
}

/* AM with carrier: the carrier squelch on the I/Q and the envelope demodulator */
static void radio_rx_am(radio_t *radio, sample_t **samples, float *baseband, int signal_num)
{
	/* TODO: Implement Synchronous AM (SAM) detection with carrier PLL tracking.
	 * This would enable AFC for AM by tracking the carrier frequency.
	 * Current envelope detection doesn't produce DC offset proportional to
	 * frequency error, so AFC is not practical with envelope detection.
	 * SAM approach: PLL locks to carrier, provides coherent demodulation
	 * and frequency error estimate. */
	/* the carrier squelch on the channel's I/Q (its noise bands beside the channel) */
	if (radio->rx_amsql_init && radio->rx_amsql.cfg.mode != AMSQL_OFF) {
		amsql_process(&radio->rx_amsql, baseband, signal_num);
		if (radio->rx_amsql.st.seq != radio->rx_amsql_seq) {
			radio->rx_amsql_seq = radio->rx_amsql.st.seq;
			if (radio->rx_amsql.st.open && !radio->rx_amsql_was_open)
				LOGP(DRADIO, LOGL_INFO, "RX AM squelch open (carrier-to-noise %.1f dB)\n", radio->rx_amsql.st.cnr_db);
			else if (!radio->rx_amsql.st.open && radio->rx_amsql_was_open)
				LOGP(DRADIO, LOGL_INFO, "RX AM squelch closed (carrier-to-noise %.1f dB, opened %lu times)\n",
				     radio->rx_amsql.st.cnr_db, radio->rx_amsql.st.opens);
			radio->rx_amsql_was_open = radio->rx_amsql.st.open;
		}
		radio->rx_amsql_log += signal_num;
		if (radio->rx_amsql_log >= radio->signal_samplerate) {
			radio->rx_amsql_log = 0;
			LOGP(DRADIO, LOGL_DEBUG, "RX AM squelch: carrier-to-noise %.1f dB, %s\n", radio->rx_amsql.st.cnr_db,
			     radio->rx_amsql.st.open ? "open" : "closed");
		}
	}
	am_demodulate_complex(&radio->am_demod, samples[0], signal_num, baseband, radio->I_buffer, radio->Q_buffer, radio->carrier_buffer);
	/* the start: muted while the carrier estimate settles */
	if (radio->rx_am_settle > 0) {
		int k = (radio->rx_am_settle < signal_num) ? radio->rx_am_settle : signal_num;

		memset(samples[0], 0, sizeof(sample_t) * k);
		radio->rx_am_settle -= k;
	}
}

/* The gates on the audio of one block: CTCSS / DCS, the FM and AM squelch, the FM soft mute */
static void radio_rx_gates(radio_t *radio, sample_t **samples, int audio_num)
{
	int i;

	/* CTCSS / DCS decoded: the tone / code out of the audio (300 Hz high-pass) and the audio
	 * only while it is heard (the gate from where it was to open / closed, linear over the
	 * block: no click) */
	if (radio->modulation == MODULATION_FM && audio_num > 0) {
		subaud_dec_cfg_t dc;
		subaud_dec_status_t ds;

		subaud_dec_get_cfg(&radio->rx_subaud, &dc);
		if (dc.mode != SUBAUD_OFF) {
			int ch, nch = radio->stereo ? 2 : 1;
			double g0 = radio->rx_subaud_gain, g1, step;

			subaud_dec_get_status(&radio->rx_subaud, &ds);
			/* what changed (an opening, a closing, another tone / code heard) */
			if (ds.seq != radio->rx_subaud_seq) {
				radio->rx_subaud_seq = ds.seq;
				if (ds.heard_hz > 0.0)
					LOGP(DRADIO, LOGL_INFO, "RX CTCSS %.1f Hz heard (%.0f Hz deviation, %+.2f %%)%s\n", ds.heard_hz, ds.level_hz,
					     ds.freq_err * 100.0, (dc.mode == SUBAUD_ANY) ? "" : ", audio on");
				else if (ds.heard_code >= 0)
					LOGP(DRADIO, LOGL_INFO, "RX DCS %03o%s heard%s\n", ds.heard_code, ds.heard_sense ? "i" : "",
					     (dc.mode == SUBAUD_ANY) ? " (or an alias of it)" : ", audio on");
				else if (dc.mode != SUBAUD_ANY && !ds.open)
					LOGP(DRADIO, LOGL_INFO, "RX CTCSS / DCS: not heard, audio off (opened %lu times, reverse bursts %lu, turn-off codes %lu)\n",
					     ds.opens, ds.bursts, ds.turnoffs);
			}
			g1 = ds.open ? 1.0 : 0.0;
			step = (g1 - g0) / audio_num;
			for (ch = 0; ch < nch; ch++) {
				subaud_hp_process(&radio->rx_subaud_hp[ch], samples[ch], audio_num);
				if (g0 != 1.0 || g1 != 1.0)
					for (i = 0; i < audio_num; i++)
						samples[ch][i] *= g0 + step * (i + 1);
			}
			radio->rx_subaud_gain = g1;
		}
		/* the noise squelch's gate when no tone / code decides (TIA-603-E 3.4.1: with CTCSS /
		 * CDCSS the opening is theirs, below 8 / 10 dB SINAD) */
		if (radio->rx_sql_init && radio->rx_sql.cfg.mode != FMSQL_OFF && dc.mode != SUBAUD_CTCSS && dc.mode != SUBAUD_DCS) {
			int ch, nch = radio->stereo ? 2 : 1;
			double g0 = radio->rx_sql_gain, g1 = radio->rx_sql.st.open ? 1.0 : 0.0, step = (g1 - g0) / audio_num;

			if (g0 != 1.0 || g1 != 1.0)
				for (ch = 0; ch < nch; ch++)
					for (i = 0; i < audio_num; i++)
						samples[ch][i] *= g0 + step * (i + 1);
			radio->rx_sql_gain = g1;
		}
	}

	/* the AM carrier squelch's gate (ramped per block) */
	if (radio->rx_amsql_init && radio->rx_amsql.cfg.mode != AMSQL_OFF && audio_num > 0) {
		double g0 = radio->rx_amsql_gain, g1 = radio->rx_amsql.st.open ? 1.0 : 0.0, step = (g1 - g0) / audio_num;

		if (g0 != 1.0 || g1 != 1.0)
			for (i = 0; i < audio_num; i++)
				samples[0][i] *= g0 + step * (i + 1);
		radio->rx_amsql_gain = g1;
	}

	/* FM soft mute: the gain from where it was to the control's target, linear
	 * over the block (no step); at 1 nothing is touched */
	if (audio_num > 0 && (radio->rx_mute_gain != 1.0 || radio->rx_mute_target != 1.0)) {
		double g0 = radio->rx_mute_gain, g1 = radio->rx_mute_target, step = (g1 - g0) / audio_num, g;
		int ch, nch = radio->stereo ? 2 : 1;

		for (ch = 0; ch < nch; ch++) {
			g = g0;
			for (i = 0; i < audio_num; i++) {
				g += step;
				samples[ch][i] *= g;
			}
		}
		radio->rx_mute_gain = g1;
	}
}

#ifdef HAVE_ALSA
/* The audio of one block to the sound card, through the clock converter and the jitter buffer. Returns -1 when the card cannot be written */
static int radio_rx_write_card(radio_t *radio, sample_t **samples, int audio_num)
{
	jitter_frame_t *jf;

	if ((radio->rx_audio_mode & AUDIO_MODE_AUDIODEV) && audio_num > 0) {
		/* the SDR's clock to the sound card's (ASRC), then the jitter buffer */
		sample_t *card[2] = { samples[0], samples[1] };
		int card_num = audio_num;
		if (radio->rx_asrc_on) {
			int max = asrc_max_out(&radio->rx_asrc, audio_num), ch;
			if (max > radio->rx_asrc_buf_size) {
				for (ch = 0; ch < 2; ch++)
					radio->rx_asrc_buf[ch] = realloc(radio->rx_asrc_buf[ch], sizeof(sample_t) * max);
				radio->rx_asrc_buf_size = max;
			}
			card[0] = radio->rx_asrc_buf[0];
			card[1] = radio->rx_asrc_buf[1];
			card_num = asrc_process(&radio->rx_asrc, samples, audio_num, card, max);
			if (card_num < 0)
				card_num = 0;
		}
		if (card_num > 0) {
			jf = jitter_frame_alloc(NULL, NULL, (uint8_t *)card[0], card_num * sizeof(*(card[0])), 0, radio->rx_sequence[0], radio->rx_timestamp[0], 123);
			if (jf)
				jitter_save(&radio->rx_dejitter[0], jf);
			radio->rx_sequence[0] += 1;
			radio->rx_timestamp[0] += card_num;
			if (radio->rx_audio_channels == 2) {
				jf = jitter_frame_alloc(NULL, NULL, (uint8_t *)card[1], card_num * sizeof(*(card[1])), 0, radio->rx_sequence[1], radio->rx_timestamp[1], 123);
				if (jf)
					jitter_save(&radio->rx_dejitter[1], jf);
				radio->rx_sequence[1] += 1;
				radio->rx_timestamp[1] += card_num;
			}
		}
	}
	if ((radio->rx_audio_mode & AUDIO_MODE_AUDIODEV)) {
		int ch;
		audio_num = sound_get_tosend(radio->rx_sound, radio->signal_buffer_size);
		if (audio_num < 0) {
			LOGP(DDSP, LOGL_ERROR, "Failed to get number of samples in buffer (rc = %d)!\n", audio_num);
			if (audio_num != -EPIPE)
				return -1;
			/* device reopened: ask again how much it takes (an empty buffer) */
			LOGP(DRADIO, LOGL_ERROR, "Trying to recover.\n");
			audio_num = sound_get_tosend(radio->rx_sound, radio->signal_buffer_size);
			if (audio_num < 0)
				return -1;
		}
		for (ch = 0; ch < radio->rx_audio_channels && ch < 2; ch++) {
			jitter_load_samples(&radio->rx_dejitter[ch], (uint8_t *)samples[ch], audio_num, sizeof(*samples), radio_conceal_fade, &radio->rx_conceal[ch]);
			/* out of a gap (or none): the next one fades from here */
			if (!radio->rx_dejitter[ch].in_conceal && audio_num > 0) {
				radio->rx_conceal[ch].active = 0;
				radio->rx_conceal[ch].last = samples[ch][audio_num - 1];
			}
		}
		/* the fill after the card took its part: the newest sample's end less
		 * the jitter buffer's read position (exact also after a window move) */
		if (radio->rx_asrc_on && radio->rx_dejitter[0].window_valid) {
			struct timespec ts;
			double fill = (double)(int32_t)(radio->rx_timestamp[0] - radio->rx_dejitter[0].window_timestamp);
			clock_gettime(CLOCK_MONOTONIC, &ts);
			asrc_update(&radio->rx_asrc, fill, ts.tv_sec + ts.tv_nsec * 1e-9);
			radio->rx_asrc_log += (double)audio_num / radio->rx_audio_samplerate;
			if (radio->rx_asrc_log >= 10.0) {
				radio->rx_asrc_log = 0.0;
				LOGP(DRADIO, LOGL_INFO, "RX audio clock: %+.1f ppm against the sound card, buffer %.1f ms (target %.0f), %d re-centres\n",
				     asrc_ppm(&radio->rx_asrc), fill * 1000.0 / radio->rx_audio_samplerate, 50.0, radio->rx_asrc.recentres);
			}
		}
		audio_num = sound_write(radio->rx_sound, samples, NULL, audio_num, NULL, NULL, radio->rx_audio_channels);
		if (audio_num < 0) {
			LOGP(DRADIO, LOGL_ERROR, "Failed to write to sound device (rc = %d)!\n", audio_num);
			if (audio_num == -EPIPE)
				LOGP(DRADIO, LOGL_ERROR, "Trying to recover.\n");
			else
				return -1;
		}
	}

	return 0;
}
#endif

int radio_rx(radio_t *radio, float *baseband, int signal_num)
{
	int i;
	int audio_num;
	sample_t *samples[3];
#ifdef AUDIO_DEBUG
	double fm_pre_peak = 0.0, fm_pre_rms = 0.0, fm_pre_hf = 0.0;
	double fm_post_peak = 0.0, fm_post_rms = 0.0, fm_post_hf = 0.0;
	int fm_diag_valid = 0;
#endif

	if (signal_num > radio->buffer_size) {
		LOGP(DRADIO, LOGL_ERROR, "signal_num > buffer_size, please fix!.\n");
		abort();
	}

	if (signal_num > radio->signal_buffer_size) {
		LOGP(DRADIO, LOGL_ERROR, "signal_num > signal_buffer_size, please fix!.\n");
		abort();
	}
	/* No IQ available this cycle: avoid running full RX chain on empty blocks.
	 * This prevents misleading debug output with repeated AUDIO_OUT zeros. */
	if (signal_num <= 0)
		return signal_num;
	if (radio->iq_tap)
		radio->iq_tap(radio->iq_tap_arg, baseband, signal_num);
	/* Use RX-only signal buffer */
	samples[0] = radio->rx_signal_buffer;
	samples[1] = radio->rx_signal_buffer + radio->signal_buffer_size;
	samples[2] = radio->rx_signal_buffer + radio->signal_buffer_size * 2;

	/* DEBUG: Track raw SDR IQ levels (baseband is interleaved I/Q floats) */
	{
		double peak_iq = 0;
		for (i = 0; i < signal_num * 2; i++) {
			double v = fabs(baseband[i]);
			if (v > peak_iq) peak_iq = v;
		}
#ifdef AUDIO_DEBUG
		/* Store in samples[2] temporarily for stage tracking */
		for (i = 0; i < signal_num && i < 1000; i++)
			samples[2][i] = sqrt(baseband[i*2] * baseband[i*2] + baseband[i*2+1] * baseband[i*2+1]);
		audio_debug_stage(&g_rx_debug, RX_STAGE_SDR_RAW, samples[2], (signal_num < 1000) ? signal_num : 1000);
#endif
	}

	switch (radio->modulation) {
	case MODULATION_FM:
		/* the station's channel filter (several stations; one station: in the band) */
		if (radio->rx_chan_filt_on) {
			for (i = 0; i < signal_num; i++) {
				sample_t oi, oq;
				resamp_process(&radio->rx_chan_filt, baseband[i * 2], baseband[i * 2 + 1], &oi, &oq);
				baseband[i * 2] = oi;
				baseband[i * 2 + 1] = oq;
			}
		}
		if (radio->opts.mpx_in) {
			/* the multiplex from a file (I; full scale = --mpx-scale Hz of deviation) */
			double g = radio->opts.mpx_scale / radio->fm_deviation;

			for (i = 0; i < signal_num; i++)
				samples[0][i] = baseband[i * 2] * g;
		} else {
			fm_demodulate_complex(&radio->fm_demod, samples[0], signal_num, baseband, radio->I_buffer, radio->Q_buffer);
			for (i = 0; i < signal_num; i++)
				samples[0][i] /= radio->fm_deviation;
		}
		if (radio->rx_tap)
			radio->rx_tap(radio->rx_tap_arg, 0, samples, signal_num);
		/* the multiplex into a file (--write-rx-mpx): as the discriminator gives it */
		if (radio->mpx_out[0].open)
			radio_mpx_out_write(radio, 0, samples[0], signal_num);
		radio_rx_fm_squelch(radio, samples, baseband, signal_num);
		if (radio->rx_cnr.on) {
			radio_rx_fm_quality(radio, samples, signal_num);
		}

		/* DEBUG: Track levels after FM demod */
#ifdef AUDIO_DEBUG
		audio_debug_stage(&g_rx_debug, RX_STAGE_FM_DEMOD, samples[0], signal_num);
#endif
		/* AFC (Automatic Frequency Control) for FM
		 * Uses FLL (Frequency-Locked Loop) on IQ samples.
		 * Based on SDRangel's FreqLockComplex implementation.
		 * 
		 * The FLL measures instantaneous frequency by tracking phase
		 * differences between consecutive IQ samples. The IIR-filtered
		 * average frequency IS the carrier offset from center.
		 * 
		 * This runs on the raw IQ baseband samples, measuring the average
		 * phase rotation rate which equals the frequency offset.
		 *
		 * TODO: NFM (Narrow FM) support - same FLL approach works.
		 */
		if (radio->afc.enabled) {
			radio_rx_afc(radio, baseband, signal_num);
		}
		
		/* Process PLL and stereo demodulation together
		 * The PLL tracks the 19 kHz pilot and provides phase-locked outputs for:
		 * - Stereo demodulation (38 kHz = 2x pilot)
		 * - RDS decoding (57 kHz = 3x pilot)
		 */
		if (radio->stereo || radio->rds || radio->rds2) {
			double pll_outputs[4];
			
			for (i = 0; i < signal_num; i++) {
				/* Feed FM baseband to PLL - it tracks the 19 kHz pilot */
				pll_process(&radio->rx_pilot_pll, samples[0][i]);
				
				/* Stereo demodulation using PLL's 38 kHz carrier */
				if (radio->stereo) {
					pll_get_stereo_outputs(&radio->rx_pilot_pll, pll_outputs);
					/* pll_outputs[1] = sin(2*phase) = 38 kHz carrier
					 * DSB-SC demod produces (L-R)/2, but L/R matrix also divides by 2,
					 * so no extra gain needed here - the math works out correctly */
					samples[1][i] = samples[0][i] * pll_outputs[1];
				}
			}
		}
		
		/* Decode RDS from FM baseband if enabled */
		if (radio->rds || radio->rds2) {
			/* Use PLL phase for RDS decoding. RDS at 57 kHz = 3 x pilot.
			 * The PLL tracks frequency drift, so no manual offset needed. */
			double rds_pilot_phase = pll_get_phase(&radio->rx_pilot_pll);
			double pll_freq = pll_get_freq(&radio->rx_pilot_pll);
			rds_decoder_process(&radio->rds_dec, samples[0], signal_num,
			                    rds_pilot_phase, pll_freq);
		}
		/* SCA subcarriers from the multiplex (units of the rated deviation) */
		if (radio->sca_n)
			radio_sca_rx(radio, samples[0], signal_num);

		if (radio->stereo) {
			radio_rx_stereo(radio, samples, signal_num);
		}
		/* Snapshot mono-equivalent channel before RX deemphasis. */
#ifdef AUDIO_DEBUG
		calc_audio_metrics(samples[0], signal_num, &fm_pre_peak, &fm_pre_rms, &fm_pre_hf);
#endif
		if (radio->emphasis) {
			radio_rx_deemphasis(radio, samples, signal_num);
		}
		/* two-way: the audio band only (above it the discriminator's noise rises with f^2:
		 * 4 - 8 kHz was louder than all the noise in the band) */
		if (radio->rx_audio_lp_on)
			iir_process(&radio->rx_audio_lp, samples[0], signal_num);
		/* DEBUG: Track levels after de-emphasis */
#ifdef AUDIO_DEBUG
		audio_debug_stage(&g_rx_debug, RX_STAGE_DEEMPHASIS, samples[0], signal_num);
		if (radio->stereo)
			audio_debug_stage(&g_rx_debug, RX_STAGE_DEEMPHASIS, samples[1], signal_num);
		calc_audio_metrics(samples[0], signal_num, &fm_post_peak, &fm_post_rms, &fm_post_hf);
		fm_diag_valid = 1;
#endif
		break;
	case MODULATION_AM_DSB:
		radio_rx_am(radio, samples, baseband, signal_num);
		break;
	case MODULATION_AM_USB:
	case MODULATION_AM_LSB:
		/* Use Product Detection (SSB) */
		am_demodulate_ssb(&radio->am_demod, samples[0], signal_num, baseband, radio->I_buffer, radio->Q_buffer);
		if (radio->two_way)
			radio_ssb_agc(radio, samples[0], radio->I_buffer, radio->Q_buffer, signal_num);
		break;
	default:
		break;
	}

	/* downsample (or resample with polyphase) */
	/* downsample (or resample with polyphase) */
	if (radio->use_polyphase) {
		/* Use audio_buffer for output to support upsampling (output > input) 
		 * and avoid in-place overwrite issues. */
		sample_t *out_left = radio->audio_buffer;
		sample_t *out_right = radio->audio_buffer + radio->audio_buffer_size;
		
		audio_num = radio_resamp_process(&radio->rx_rs, samples[0], radio->stereo ? samples[1] : NULL, signal_num,
						 out_left, radio->stereo ? out_right : NULL, radio->audio_buffer_size);
		samples[0] = out_left;
		if (radio->stereo)
			samples[1] = out_right;

		/* DEBUG: Track resampling ratio */
#ifdef AUDIO_DEBUG
		audio_debug_resample(&g_rx_debug, signal_num, audio_num, 
		                     radio->rx_audio_samplerate / radio->signal_samplerate);
#endif
	} else {
		audio_num = samplerate_downsample(&radio->rx_resampler[0], samples[0], signal_num);
		
		/* DEBUG: Track resampling ratio */
#ifdef AUDIO_DEBUG
		audio_debug_resample(&g_rx_debug, signal_num, audio_num,
		                     radio->rx_audio_samplerate / radio->signal_samplerate);
#endif
		
		if (radio->stereo)
			samplerate_downsample(&radio->rx_resampler[1], samples[1], signal_num);
	}

	/* DEBUG: Track levels after resampling - BOTH channels for stereo */
#ifdef AUDIO_DEBUG
	audio_debug_stage(&g_rx_debug, RX_STAGE_RESAMPLE, samples[0], audio_num);
	if (radio->stereo) {
		/* Track channel 1 separately to see if it has higher peaks */
		double peak_ch1 = 0;
		for (i = 0; i < audio_num; i++) {
			double v = fabs(samples[1][i]);
			if (v > peak_ch1) peak_ch1 = v;
		}
		if (peak_ch1 > 1.0) {
			LOGP(DRADIO, LOGL_DEBUG, "RESAMPLE ch1 peak=%.4f (>1.0!)\n", peak_ch1);
		}
	}

	/* FM artifact diagnostics */
	if (fm_diag_valid && radio->modulation == MODULATION_FM) {
		double out_peak = 0.0, out_rms = 0.0, out_hf = 0.0;
		calc_audio_metrics(samples[0], audio_num, &out_peak, &out_rms, &out_hf);
		audio_debug_fm_hf(&g_rx_debug,
		                  fm_pre_peak, fm_pre_rms, fm_pre_hf,
		                  fm_post_peak, fm_post_rms, fm_post_hf,
		                  out_peak, out_rms, out_hf,
		                  radio->signal_samplerate, radio->rx_audio_samplerate,
		                  radio->rx_stereo_blend, 1.0,
		                  radio->stereo && !radio->rx_forced_mono);
	}
#endif

	/* FM stereo blend on the difference (the control in the stereo section) */
	if (radio->rx_hb_init && audio_num > 0)
		radio_hb_process(radio, samples[0], samples[1], audio_num, radio->rx_blend_lo, radio->rx_blend_hi);

	radio_rx_gates(radio, samples, audio_num);

	/* apply volume (multiply, not divide!) */
	if (radio->rx_volume != 1.0) {
		for (i = 0; i < audio_num; i++)
			samples[0][i] *= radio->rx_volume;
		if (radio->stereo) {
			for (i = 0; i < audio_num; i++)
				samples[1][i] *= radio->rx_volume;
		}
	}

	/* convert mono/stereo, (from differential signal) */
	if (radio->stereo && radio->rx_audio_channels == 1) {
		/* stereo to mono: just use sum channel (L+R), ignore diff
		 * The sum channel is already mono-compatible */
		/* samples[0] already contains sum, nothing to do */
	}
	if (radio->stereo && radio->rx_audio_channels == 2) {
		/* The stereo matrix (BS.450): the multiplex carries M = (L + R) / 2
		 * and S = (L - R) / 2 on 38 kHz; the product with the 38 kHz
		 * carrier gives diff = S / 2. So L = M + 2 diff, R = M - 2 diff,
		 * at the level of mono (L = R = M): no step when stereo comes or
		 * goes (before: (M / 2 +- diff) * 1.414, 2.9 dB quieter in stereo). */
		if (radio->rx_pilot_locked && !radio->rx_forced_mono) {
			double sum, diff;
			for (i = 0; i < audio_num; i++) {
				sum = samples[0][i];
				diff = samples[1][i];
				samples[0][i] = sum + 2.0 * diff;	/* L */
				samples[1][i] = sum - 2.0 * diff;	/* R */
			}
		} else {
			/* mono: the sum on both channels */
			for (i = 0; i < audio_num; i++)
				samples[1][i] = samples[0][i];
		}
	}
	if (!radio->stereo && radio->rx_audio_channels == 2) {
		/* mono to stereo: clone channel */
		for (i = 0; i < audio_num; i++)
			samples[1][i] = samples[0][i];
	}

	/* the output level (radio.h): broadcast FM at the full deviation (75 kHz) -6 dBFS, mono
	 * and stereo alike - stations over-modulate (101.5 MHz: +2.7 dB peaks over 75 kHz in
	 * 140 s), the file or stream must not clip; two-way the rated at -14.6 dBFS, the same as
	 * TX (a received WAV sent again gives what was received) */
	if (radio->rx_level_gain != 1.0) {
		for (i = 0; i < audio_num; i++)
			samples[0][i] *= radio->rx_level_gain;
		if (radio->rx_audio_channels == 2) {
			for (i = 0; i < audio_num; i++)
				samples[1][i] *= radio->rx_level_gain;
		}
	}

#ifdef AUDIO_DEBUG
	audio_debug_stage(&g_rx_debug, RX_STAGE_AUDIO_OUT, samples[0], audio_num);
	if (radio->stereo && radio->rx_audio_channels == 2)
		audio_debug_stage(&g_rx_debug, RX_STAGE_AUDIO_OUT, samples[1], audio_num);
	audio_debug_report(&g_rx_debug);
#endif

	if (radio->rx_tap)
		radio->rx_tap(radio->rx_tap_arg, 1, samples, audio_num);
	/* display wave */
	display_wave(&radio->dispwav[0], samples[0], audio_num, 1.0);
	if (radio->stereo && radio->rx_audio_channels == 2)
		display_wave(&radio->dispwav[1], samples[1], audio_num, 1.0);

	/* store received audio */
	if ((radio->rx_audio_mode & AUDIO_MODE_WAVEFILE))
		wave_write(&radio->wave_rx_rec, samples, audio_num);
	/* a message per opening of the squelch: its audio and data */
	if (audio_num > 0)
		radio_rx_record(radio, samples, audio_num);
#ifdef HAVE_ALSA
	if (radio_rx_write_card(radio, samples, audio_num) < 0)
		return 0;
#endif

	return signal_num;
}



