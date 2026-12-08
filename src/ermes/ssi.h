/* ERMES supplementary system information (SSI) schedule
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

#ifndef ERMES_SSI_H
#define ERMES_SSI_H

#include <time.h>
#include "frame.h"

/* --ssi: the SSI schedule. HOLD is the network schedule (default); the others are for tests of
 * receivers only, as is one SSIT (ERMES_SSIT_*) in every batch */
#define ERMES_SSI_HOLD		-5	/* network: 0000 / 0001 by turns per subsequence from the
					 * hour start (--ssi-hold) */
#define ERMES_SSI_ALTERNATE	-1	/* test: 0000 / 0001 by turns every batch */
#define ERMES_SSI_CYCLE		-2	/* test: the 13 types of edition 2, one a batch */
#define ERMES_SSI_STRICT	-3	/* test: 0000 0001 by turns every batch, from a batch counter */
#define ERMES_SSI_PAIRS		-4	/* test: 0000 0000 0001 0001 ... */
#define ERMES_SSI_LIST		-6	/* test: the SSITs of --ssi list:..., one a batch, in turn */
extern int ermes_ssi_hold;
extern int ermes_ssi_mode;
/* --ssi list:<t>,<t>,...: the types in turn, each 0..15 */
#define ERMES_SSI_LIST_MAX	32
extern int ermes_ssi_list[ERMES_SSI_LIST_MAX];
extern int ermes_ssi_list_len;
/* --ssi-field <t>=<field>: a fixed 14 bit field for this type instead of its value; -1 = its
 * value (the time, the version, zero for a reserved type) */
extern int ermes_ssi_field[1 << ERMES_SSIT_BITS];
/* "list:0,1,2" onto ermes_ssi_list; "<t>=<field>" onto ermes_ssi_field. 0 or -1 */
int ermes_parse_ssi_list(const char *s);
int ermes_parse_ssi_field(const char *s);

/* --network-version MM.SS (ed.2): the I1 version of the network, (MVR1 << 7) | SVR1 (§5.3.2.4
 * Fig.9 p.17), >= 02.01 (§4.6.1 p.14); 0 = not set: an I1 01.00 network, no version sent (§4.6.2)
 * and no edition 2 payloads (types alpha2, numeric2). Set: sent as SSIT 0010 in the cycle of the
 * 13 SSI types (§5.3.2.1 p.16), the schedule of such a network. */
extern int ermes_network_version;
#define ERMES_VERSION(main, sub)	(((main) << 7) | (sub))
#define ERMES_VERSION_ED2		ERMES_VERSION(2, 1)
/* "MM.SS" -> version, -1 if not one (each 0..127) */
int ermes_parse_version(const char *s);

/* --year-from: SSI year moved into [year, year+27] by 28-year steps (0 = off) */
extern int ermes_year_from;

/* The SSI of a batch at network time now (local time), by --ssi. counter is the running batch
 * counter of the test schedules (strict, pairs, cycle), kept by the caller, 0 at start. */
void ermes_ssi_select(const ermes_network_t *net, const ermes_batch_time_t *t, time_t now, int *counter,
		      ermes_ssi_t *ssi);

#endif /* ERMES_SSI_H */
