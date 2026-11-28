/* Scheduling priority of the threads on the live radio path, for every SDR driver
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
 *
 * The work and the log line: ../libmobile/radio_priority.h; the map and why:
 * docs/SDR-BACKEND.md, "Real-time priority".
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "sdr_config.h"
#include "sdr_priority.h"

void sdr_priority_radio(int tx)
{
	static int done;

	if (done++)
		return;
	radio_priority_start(DSDR, "SDR", sdr_config ? sdr_config->realtime : SDR_PRIORITY_RT, tx);
}
