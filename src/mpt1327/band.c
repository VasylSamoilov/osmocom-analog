/* bands, channel numbers and frequencies
 *
 * (C) 2021 by Andreas Eversberg <jolly@eversberg.eu>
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
#include <string.h>
#include <errno.h>
#include <math.h>
#include "../libsample/sample.h"
#include <osmocom/core/timer.h>
#include "mpt1327.h"

/* The frequency of a channel is the base frequency + channel number * step. */
static struct mpt1327_band_def {
	const char *name;
	const char *description;
	double tx_base, rx_base;	/* base station's side (Hz) */
	double step;			/* channel spacing (Hz) */
	int first, last;		/* channel numbers */
	int chan_offset;		/* CHAN field of a codeword = channel number + this */
} mpt1327_band_def[] = {
	{ "MPT1343/1", "MPT1343 Sub Band 1", 176.4875e6, 184.4875e6, 12500.0, 58, 560, 455 },
	{ "MPT1343/2", "MPT1343 Sub Band 2", 200.4875e6, 192.4875e6, 12500.0, 58, 560, -57 },
	{ "Regionet43/1", "Regionet43 410-430 MHz (German band)", 420.0e6, 410.0e6, 12500.0, 1, 799, 0 },
	{ "Regionet43/2", "Regionet43 445-448 MHz (rarely used in Germany)", 445.0e6, 440.0e6, 12500.0, 1, 239, 0 },
	{ "custom", NULL, 0.0, 0.0, 12500.0, 1, 1023, 0 },
	{ NULL, NULL, 0.0, 0.0, 0.0, 0, 0, 0 }
};

const char *mpt1327_band_name(enum mpt1327_band band)
{
	return mpt1327_band_def[band].name;
}

/* one number that takes the whole string; 0 or -EINVAL */
static int parse_number(const char *string, double *value)
{
	char *end;

	*value = strtod(string, &end);
	if (end == string || *end || !isfinite(*value))
		return -EINVAL;
	return 0;
}

/* Fill BAND_CUSTOM from "tx=<MHz>,rx=<MHz>[,step=<kHz>][,channels=<first>-<last>]" */
static int mpt1327_band_custom(const char *values)
{
	struct mpt1327_band_def def = mpt1327_band_def[BAND_CUSTOM];
	char buffer[128], *p = buffer, *item, *value;
	double number;
	int first, last, len;

	if (strlen(values) >= sizeof(buffer))
		return -EINVAL;
	strcpy(buffer, values);

	def.tx_base = def.rx_base = 0.0;
	while ((item = strsep(&p, ","))) {
		value = strchr(item, '=');
		if (!value)
			return -EINVAL;
		*value++ = '\0';
		if (!strcasecmp(item, "channels")) {
			len = 0;
			if (sscanf(value, "%d-%d%n", &first, &last, &len) != 2 || value[len])
				return -EINVAL;
			def.first = first;
			def.last = last;
			continue;
		}
		if (parse_number(value, &number) < 0 || number <= 0.0)
			return -EINVAL;
		if (!strcasecmp(item, "tx"))
			def.tx_base = round(number * 1e6);
		else if (!strcasecmp(item, "rx"))
			def.rx_base = round(number * 1e6);
		else if (!strcasecmp(item, "step"))
			def.step = round(number * 1e3);
		else
			return -EINVAL;
	}
	/* the CHAN field has 10 bits, 0 is not a channel */
	if (def.first < 1 || def.last > 1023 || def.first > def.last)
		return -EINVAL;
	/* the base station receives while it transmits */
	if (def.tx_base == 0.0 || def.rx_base == 0.0 || def.tx_base == def.rx_base || def.step <= 0.0)
		return -EINVAL;

	mpt1327_band_def[BAND_CUSTOM] = def;
	return BAND_CUSTOM;
}

/* The band of a name of the list or of the values of an own band; -1: neither */
int mpt1327_band_by_short_name(const char *name)
{
	int i;

	if (strchr(name, '=')) {
		i = mpt1327_band_custom(name);
		return (i < 0) ? -1 : i;
	}

	for (i = 0; i < BAND_CUSTOM; i++) {
		if (!strcasecmp(mpt1327_band_def[i].name, name))
			return i;
	}

	return -1;
}

void mpt1327_band_list(void)
{
	const struct mpt1327_band_def *def;

	printf("Name\t\tChannels\tBase TX / RX (MHz)\t\tDescription\n");
	printf("------------------------------------------------------------------------\n");
	for (def = mpt1327_band_def; def < &mpt1327_band_def[BAND_CUSTOM]; def++)
		printf("%s\t%d-%d\t\t%.4f / %.4f + n * %.4f\t%s\n", def->name, def->first, def->last, def->tx_base / 1e6, def->rx_base / 1e6, def->step / 1e6, def->description);
}

/* Frequency of a channel (Hz): uplink = 0: base station's TX, 1: RX, 2: the distance of RX to TX;
 * 0: no such channel */
double mpt1327_channel2freq(enum mpt1327_band band, int channel, int uplink)
{
	const struct mpt1327_band_def *def = &mpt1327_band_def[band];

	if (channel < def->first || channel > def->last)
		return 0.0;

	if (uplink == 2)
		return def->rx_base - def->tx_base;

	return (uplink ? def->rx_base : def->tx_base) + channel * def->step;
}

/* Maximum frequency deviation (Hz) for the channel spacing of the band (ITU-R M.478-5, table 3;
 * the lower of the two values for 20 kHz) */
double mpt1327_max_deviation(enum mpt1327_band band)
{
	double step = mpt1327_band_def[band].step;

	if (step >= 25000.0)
		return 5000.0;
	if (step >= 20000.0)
		return 4000.0;
	return 2500.0;
}

/* convert channel to chan field */
uint16_t mpt1327_channel2chan(enum mpt1327_band band, int channel)
{
	return channel + mpt1327_band_def[band].chan_offset;
}

/* convert chan field to channel; 0: not a channel of the band */
int mpt1327_chan2channel(enum mpt1327_band band, int chan)
{
	const struct mpt1327_band_def *def = &mpt1327_band_def[band];
	int channel = chan - def->chan_offset;

	return (channel < def->first || channel > def->last) ? 0 : channel;
}
