/* monitor: show the messages of a network, nothing is sent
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

#define CHAN mpt1327->sender.kanal

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "../libsample/sample.h"
#include "../liblogging/logging.h"
#include <osmocom/core/timer.h>
#include "mpt1327.h"
#include "message.h"
#include "monitor.h"

/* Messages the control channel repeats all the time: they are shown once. */
static int is_repeated(enum mpt1327_codeword_type type)
{
	switch (type) {
	case MPT_ALH:
	case MPT_ALHS:
	case MPT_ALHD:
	case MPT_ALHE:
	case MPT_ALHR:
	case MPT_ALHX:
	case MPT_ALHF:
	case MPT_MARK:
	case MPT_BCAST0:
	case MPT_BCAST1:
	case MPT_BCAST2:
	case MPT_BCAST3:
	case MPT_BCAST4:
	case MPT_BCAST5:
	case MPT_CCSC:
		return 1;
	default:
		return 0;
	}
}

/* The message is remembered; 1: it was among the last ones already. */
static int already_shown(mpt1327_monitor_t *monitor, const mpt1327_codeword_t *codeword, uint64_t bits)
{
	uint64_t key = bits & ~0xffffULL; /* without check bits */
	int i;

	if (codeword->type >= MPT_ALH && codeword->type <= MPT_ALHF) {
		/* the Aloha number (bits 45 to 48) changes with every frame */
		key &= ~0xf0000ULL;
		/* the address (bits 2 to 21) has a meaning only if M is not 0 */
		if (!codeword->params[MPT_M])
			key &= ~0x7ffff80000000000ULL;
	}

	for (i = 0; i < MONITOR_SHOWN; i++) {
		if (monitor->shown[i] == key)
			return 1;
	}
	monitor->shown[monitor->shown_next] = key;
	monitor->shown_next = (monitor->shown_next + 1) % MONITOR_SHOWN;
	return 0;
}

/* The most data codewords that follow this address codeword */
static int data_words(const mpt1327_codeword_t *codeword)
{
	switch (codeword->type) {
	case MPT_ACKT:
		if (codeword->params[MPT_QUAL])
			return 0;
		if (codeword->params[MPT_IDENT1] == IDENT_PSTNGI)
			return 3;
		return (codeword->params[MPT_IDENT1] == IDENT_PABXI || codeword->params[MPT_IDENT1] == IDENT_IPFIXI);
	case MPT_AHY:
	case MPT_AHYD:
	case MPT_SACK:
		return codeword->params[MPT_AD];
	case MPT_AHYQ:
		return (codeword->params[MPT_IDENT2] == IDENT_IPFIXI);
	case MPT_SAMIS:
		/* 3 is reserved (5.6.1.2.2) */
		return (codeword->params[MPT_DESC] == 1 && (codeword->params[MPT_PARAMETERS2] >> 16) < 3) ? codeword->params[MPT_PARAMETERS2] >> 16 : 0;
	case MPT_HEAD:
		return codeword->params[MPT_LEN] + 1;
	default:
		return 0;
	}
}

/* The type of a data codeword is given by the address codeword before it, -1: none expected */
static int data_type(const mpt1327_monitor_t *monitor, uint64_t bits)
{
	/* an odd number of data codewords is followed by a filler (3.3.3.2) */
	if (monitor->data_count > monitor->data_max + (monitor->data_max & 1))
		return -1;
	switch (monitor->address_type) {
	case MPT_ACKT:
		switch (monitor->address_ident1) {
		case IDENT_PSTNGI:
			return MPT_ACKT_DT1;
		case IDENT_PABXI:
			/* bit 12 tells the format of the extension number */
			return ((bits >> 52) & 1) ? MPT_ACKT_DT3 : MPT_ACKT_DT2;
		case IDENT_IPFIXI:
			return MPT_ACKT_DT4;
		}
		return -1;
	case MPT_AHY:
		return MPT_AHY_DT;
	case MPT_AHYQ:
		return MPT_AHYQ_DT;
	case MPT_SAMIS:
		return MPT_SAMIS_DT;
	case MPT_HEAD:
		return MPT_HEAD_DT;
	case MPT_AHYD:
		return MPT_AHYD_DT;
	case MPT_SACK:
		return MPT_SACK_DT;
	default:
		return -1;
	}
}

/* Digits, most significant first, up to the first unused one */
static void add_digits(char *text, uint64_t bcd, int num)
{
	int i, len = strlen(text);

	for (i = num - 1; i >= 0; i--) {
		if (!mpt1327_bcd[(bcd >> (i * 4)) & 0xf])
			break;
		text[len++] = mpt1327_bcd[(bcd >> (i * 4)) & 0xf];
	}
	text[len] = '\0';
}

/* What the fields of the message say, in plain words */
static void explain(const mpt1327_t *mpt1327, const mpt1327_codeword_t *codeword, char *text, int size)
{
	const mpt1327_monitor_t *monitor = &mpt1327->monitor;
	int channel;

	text[0] = '\0';
	switch (codeword->type) {
	case MPT_GTC:
	case MPT_BCAST0:
	case MPT_BCAST1:
	case MPT_BCAST4:
	case MPT_BCAST5:
		channel = mpt1327_chan2channel(mpt1327->band, codeword->params[MPT_CHAN]);
		if (channel)
			snprintf(text, size, "channel %d, %.4f MHz", channel, mpt1327_channel2freq(mpt1327->band, channel, 0) / 1e6);
		break;
	case MPT_SAMIS:
		switch (codeword->params[MPT_DESC]) {
		case 0:
			snprintf(text, size, "called %d/%d", (int)codeword->params[MPT_PARAMETERS1] >> 13, (int)codeword->params[MPT_PARAMETERS1] & 0x1fff);
			break;
		case 2:
			if (codeword->params[MPT_PARAMETERS2] >> 17) {
				snprintf(text, size, "extension %d", (int)codeword->params[MPT_PARAMETERS1] & 0x1fff);
				break;
			}
			/* fall through */
		case 1:
			snprintf(text, size, "digits ");
			add_digits(text, codeword->params[MPT_PARAMETERS1] << 16 | (codeword->params[MPT_PARAMETERS2] & 0xffff), 9);
			break;
		}
		break;
	case MPT_ACKT_DT2:
		/* the second one fills up the slot */
		if (monitor->data_count > 1)
			break;
		snprintf(text, size, "digits ");
		add_digits(text, codeword->params[MPT_PARAMETERS], 9);
		break;
	case MPT_ACKT_DT1:
		if (monitor->data_count > monitor->data_num)
			break;
		/* fall through */
	case MPT_SAMIS_DT:
		snprintf(text, size, "digits ");
		add_digits(text, codeword->params[MPT_BCD11], 11);
		break;
	case MPT_HEAD_DT:
		/* the message is shown with its last codeword */
		if (monitor->data_num && monitor->data_count == monitor->data_num)
			mpt1327_data_to_text(monitor->data, monitor->data_num, text);
		break;
	default:
		;
	}
}

void mpt1327_monitor_codeword(mpt1327_t *mpt1327, uint64_t bits, double quality, double level)
{
	mpt1327_monitor_t *monitor = &mpt1327->monitor;
	mpt1327_codeword_t codeword;
	char text[512], words[SHORT_DATA_TEXT];
	int type = -1;

	if (!(bits >> 63)) {
		if (mpt1327_is_ccsc(bits))
			type = MPT_CCSC;
		else {
			if (monitor->data_count < monitor->data_num)
				monitor->data[monitor->data_count] = (bits >> 16) % (1ULL << DATA_CONTENT_BITS);
			monitor->data_count++;
			type = data_type(monitor, bits);
			if (type < 0) {
				LOGP_CHAN(DMPT1327, LOGL_NOTICE, "%s data %012llx\n", mpt1327_dir_name(mpt1327->monitor_dir), (unsigned long long)bits >> 16);
				return;
			}
		}
	}
	if (mpt1327_decode_codeword(&codeword, type, mpt1327->monitor_dir, bits) < 0)
		return;

	/* the first codeword of a diversion number tells how many follow */
	if (codeword.type == MPT_ACKT_DT1 && monitor->data_count == 1)
		monitor->data_num = monitor->data_max = (codeword.params[MPT_FCW] < 3) ? codeword.params[MPT_FCW] + 1 : 3;

	/* a data codeword belongs to the last address codeword, the CCSC may be between two messages */
	if ((bits >> 63)) {
		monitor->address_type = codeword.type;
		monitor->address_ident1 = codeword.params[MPT_IDENT1];
		monitor->data_count = 0;
		monitor->data_num = (codeword.type == MPT_HEAD) ? codeword.params[MPT_LEN] + 1 : 0;
		monitor->data_max = data_words(&codeword);
	}

	mpt1327_codeword_text(&codeword, bits, text, sizeof(text));
	explain(mpt1327, &codeword, words, sizeof(words));
	if (is_repeated(codeword.type) && already_shown(monitor, &codeword, bits))
		return;
	LOGP_CHAN(DMPT1327, LOGL_NOTICE, "%s %s%s%s%s (level %.0f%%, quality %.0f%%)\n", mpt1327_dir_name(mpt1327->monitor_dir), text, (words[0]) ? " [" : "", words, (words[0]) ? "]" : "", level * 100.0, quality * 100.0);
}
