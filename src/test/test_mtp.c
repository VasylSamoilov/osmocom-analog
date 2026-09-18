/* The bits of the MTP link (ITU-T Q.703, clause 2): after five bits 1 of a signal unit comes a bit 0, also
 * when the five are the last bits of the unit, before the flag 01111110 */

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <osmocom/core/timer.h>
#include "../liblogging/logging.h"
#include "../libmtp/mtp.h"

#define MESSAGES	2000
#define UNIT_MAX	300

static int fails;

static void check(int ok, const char *what)
{
	printf("%s  %s\n", ok ? "ok  " : "FAIL", what);
	fails += !ok;
}

static void to_layer3(void __attribute__((unused)) *inst, enum mtp_prim __attribute__((unused)) prim, uint8_t __attribute__((unused)) slc, uint8_t __attribute__((unused)) *data, int __attribute__((unused)) len)
{
}

/* The rest that the check of ITU-T Q.703 clause 2.2.7 gives over a unit with its check bits, if it has no errors */
#define CRC_GOOD	0xf0b8

static uint16_t crc16(const uint8_t *data, int len)
{
	uint16_t crc = 0xffff;
	int i;

	while (len--) {
		crc ^= *data++;
		for (i = 0; i < 8; i++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}
	return crc;
}

int main(void)
{
	static mtp_t mtp;
	uint8_t unit[UNIT_MAX], data[8];
	int bits = 0, ones = 0, in_unit = 0, messages = 0, good = 0, bad = 0, tail = 0, tail_stuffed = 0, last_five = 0;
	int i, n, bit;
	long total;

	logging_init();
	loglevel = LOGL_ERROR;
	if (mtp_init(&mtp, "test", NULL, to_layer3, 64000, 1, 0xcd, 1, 2) < 0)
		return 1;
	mtp_l2_new_state(&mtp, MTP_L2STATE_IN_SERVICE);
	mtp.tx_lssu = -1;
	srand(1);

	/* a receiver that ends a unit only at a flag that comes after a whole number of octets */
	for (total = 0; total < 20000000 && good + bad < MESSAGES; total++) {
		if (!mtp.tx_queue && messages < MESSAGES) {
			n = 1 + rand() % (int)sizeof(data);
			for (i = 0; i < n; i++)
				data[i] = rand();
			mtp_l3l2(&mtp, MTP_PRIM_DATA, 0xcd, data, n);
			messages++;
		}
		bit = mtp_send_bit(&mtp);
		if (bit) {
			ones++;
		} else if (ones == 5) {
			/* left out; it may be the one before the flag */
			ones = 0;
			continue;
		} else if (ones == 6) {
			/* a flag: its first 0 and its six 1 are in the unit's bits */
			ones = 0;
			bits -= 7;
			if (in_unit && bits > 0) {
				last_five = bits >= 8 && bits % 8 == 0 && (unit[bits / 8 - 1] & 0xf8) == 0xf8;
				tail += last_five;
				if (bits % 8 == 0 && crc16(unit, bits / 8) == CRC_GOOD) {
					good += bits > 40;
					tail_stuffed += last_five;
				} else {
					bad++;
				}
				/* the message is acknowledged */
				if (mtp.tx_queue && mtp.tx_queue->transmitted) {
					struct mtp_msg *msg = mtp.tx_queue;

					mtp.tx_queue = msg->next;
					free(msg);
				}
			}
			in_unit = 1;
			bits = 0;
			continue;
		} else {
			ones = 0;
		}
		if (bits / 8 >= UNIT_MAX) {
			bits = 0;
			in_unit = 0;
		}
		if (bits % 8 == 0)
			unit[bits / 8] = 0;
		unit[bits / 8] |= bit << (bits % 8);
		bits++;
	}
	printf("%d messages, %d signal units not on octets or with a wrong check, %d units end in five bits 1\n", good, bad, tail);
	check(bad == 0, "every unit is a whole number of octets with a right check");
	check(good > 0 && tail > 0 && tail_stuffed == tail, "also those that end in five bits 1");
	mtp_exit(&mtp);
	return fails != 0;
}
