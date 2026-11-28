/* systemd-timesyncd's last NTP exchange from timedatectl's output: parser and error bound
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

#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <time.h>
#include "clock_ntp_parse.h"

/* a span longer is nonsense here (offsets, delays, poll intervals) */
#define SPAN_MAX_S	(7.0 * 86400.0)
/* timesyncd's longest poll interval (2048 s) when none is given */
#define POLL_MAX_S	2048.0

static const struct unit {
	const char	*name;
	double		s;
} units[] = {
	/* longest names first: "ms" before "s", "min" before "m"... */
	{ "usec", 1e-6 }, { "us", 1e-6 }, { "\xc2\xb5s", 1e-6 },
	{ "msec", 1e-3 }, { "ms", 1e-3 },
	{ "min", 60.0 }, { "sec", 1.0 }, { "s", 1.0 },
	{ "h", 3600.0 }, { "d", 86400.0 }, { "w", 604800.0 },
	{ NULL, 0.0 }
};

int ntp_parse_timespan(const char *s, const char **end, double *out)
{
	const char *p = s, *q;
	double sum = 0.0, sign = 1.0;
	int parts = 0, i;
	size_t len;

	while (*p == ' ')
		p++;
	if (*p == '+' || *p == '-') {
		sign = (*p == '-') ? -1.0 : 1.0;
		p++;
	}
	for (;;) {
		double v;

		if (!isdigit((unsigned char)*p))
			break;
		v = strtod(p, (char **)&q);
		if (q == p || !isfinite(v))
			return -1;
		p = q;
		for (i = 0; units[i].name; i++) {
			len = strlen(units[i].name);
			if (!strncmp(p, units[i].name, len) && !isalpha((unsigned char)p[len]))
				break;
		}
		if (!units[i].name) {
			/* a bare number: only "0" (systemd prints a zero span so) */
			if (parts || v != 0.0 || isalpha((unsigned char)*p))
				return -1;
			parts++;
			break;
		}
		sum += v * units[i].s;
		p += strlen(units[i].name);
		parts++;
		/* "34min 8s": another part after one space */
		if (*p == ' ' && isdigit((unsigned char)p[1]))
			p++;
		else
			break;
	}
	if (!parts || sum > SPAN_MAX_S)
		return -1;
	if (end)
		*end = p;
	*out = sign * sum;
	return 0;
}

static void copy_word(char *dst, size_t size, const char *src, size_t n)
{
	if (n >= size)
		n = size - 1;
	memcpy(dst, src, n);
	dst[n] = '\0';
}

static int parse_long(const char *s, size_t n, long min, long max, long *out)
{
	char buf[32], *e;
	long v;

	if (!n || n >= sizeof(buf))
		return -1;
	memcpy(buf, s, n);
	buf[n] = '\0';
	v = strtol(buf, &e, 10);
	if (e == buf || *e || v < min || v > max)
		return -1;
	*out = v;
	return 0;
}

static int parse_span(const char *s, size_t n, double *out)
{
	char buf[64];
	const char *e;

	if (!n || n >= sizeof(buf))
		return -1;
	memcpy(buf, s, n);
	buf[n] = '\0';
	if (ntp_parse_timespan(buf, &e, out) < 0 || *e)
		return -1;
	return 0;
}

/* "Sat 2026-11-28 17:45:54 UTC" (TZ=UTC; another zone is not taken) */
static int parse_date(const char *s, size_t n, long long *out)
{
	char buf[64], zone[8];
	struct tm tm;
	int y, mo, d, h, mi, se;
	time_t t;

	if (!n || n >= sizeof(buf))
		return -1;
	memcpy(buf, s, n);
	buf[n] = '\0';
	if (sscanf(buf, "%*3s %d-%d-%d %d:%d:%d %7s", &y, &mo, &d, &h, &mi, &se, zone) != 7 || strcmp(zone, "UTC"))
		return -1;
	if (y < 1970 || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59 || se > 60 || h < 0 || mi < 0 || se < 0)
		return -1;
	memset(&tm, 0, sizeof(tm));
	tm.tm_year = y - 1900;
	tm.tm_mon = mo - 1;
	tm.tm_mday = d;
	tm.tm_hour = h;
	tm.tm_min = mi;
	tm.tm_sec = se;
	t = timegm(&tm);
	if (t == (time_t)-1)
		return -1;
	*out = (long long)t;
	return 0;
}

/* one key=value of NTPMessage */
static int message_field(ntp_timesync_t *t, const char *k, size_t kn, const char *v, size_t vn)
{
	long l;
	double d;

#define KEY(name) (kn == strlen(name) && !strncmp(k, name, kn))
	if (KEY("Leap")) {
		if (parse_long(v, vn, 0, 3, &l) < 0)
			return 0;
		t->leap = (int)l;
		t->have |= NTP_HAVE_LEAP;
	} else if (KEY("Stratum")) {
		if (parse_long(v, vn, 0, 255, &l) < 0)
			return 0;
		t->stratum = (int)l;
		t->have |= NTP_HAVE_STRATUM;
	} else if (KEY("Precision")) {
		if (parse_long(v, vn, -128, 127, &l) < 0)
			return 0;
		t->precision = (int)l;
		t->have |= NTP_HAVE_PRECISION;
	} else if (KEY("RootDelay")) {
		if (parse_span(v, vn, &d) < 0 || d < 0.0)
			return 0;
		t->root_delay = d;
		t->have |= NTP_HAVE_ROOT_DELAY;
	} else if (KEY("RootDispersion")) {
		if (parse_span(v, vn, &d) < 0 || d < 0.0)
			return 0;
		t->root_dispersion = d;
		t->have |= NTP_HAVE_ROOT_DISP;
	} else if (KEY("DestinationTimestamp")) {
		if (parse_date(v, vn, &t->dest_utc) < 0)
			return 0;
		t->have |= NTP_HAVE_DEST;
	} else if (KEY("Ignored")) {
		if (vn == 2 && !strncmp(v, "no", 2))
			t->ignored = 0;
		else if (vn == 3 && !strncmp(v, "yes", 3))
			t->ignored = 1;
		else
			return 0;
		t->have |= NTP_HAVE_IGNORED;
	} else if (KEY("PacketCount")) {
		if (parse_long(v, vn, 0, 0x7fffffffL, &l) < 0)
			return 0;
		t->packets = l;
		t->have |= NTP_HAVE_PACKETS;
	} else if (KEY("Jitter")) {
		if (parse_span(v, vn, &d) < 0 || d < 0.0)
			return 0;
		t->jitter = d;
		t->have |= NTP_HAVE_JITTER;
	} else
		return 0;
#undef KEY
	return 1;
}

static int parse_message(ntp_timesync_t *t, const char *v, size_t vn)
{
	const char *p = v, *e = v + vn, *f, *eq, *ke;
	int n = 0;

	if (vn < 2 || v[0] != '{' || v[vn - 1] != '}')
		return 0;
	p++;
	e--;
	while (p < e) {
		while (p < e && *p == ' ')
			p++;
		f = memchr(p, ',', e - p);
		if (!f)
			f = e;
		eq = memchr(p, '=', f - p);
		if (eq) {
			const char *vs = eq + 1, *ve = f;

			ke = eq;
			while (ve > vs && ve[-1] == ' ')
				ve--;
			n += message_field(t, p, ke - p, vs, ve - vs);
		}
		p = f + 1;
	}
	return n;
}

static const char *next_line(const char *p, const char **end)
{
	const char *e = strchr(p, '\n');

	if (!e)
		e = p + strlen(p);
	*end = e;
	return (*e) ? e + 1 : e;
}

int ntp_parse_show(const char *text, ntp_timesync_t *t)
{
	const char *p = text, *e, *next, *eq;
	long l;
	double d;
	int n = 0;

	while (*p) {
		next = next_line(p, &e);
		eq = memchr(p, '=', e - p);
		if (eq) {
			size_t kn = eq - p, vn = e - eq - 1;
			const char *v = eq + 1;

			if (vn && v[vn - 1] == '\r')
				vn--;
#define KEY(name) (kn == strlen(name) && !strncmp(p, name, kn))
			if (KEY("NTPMessage"))
				n += parse_message(t, v, vn);
			else if (KEY("ServerName") && vn) {
				copy_word(t->server_name, sizeof(t->server_name), v, vn);
				t->have |= NTP_HAVE_SERVER_NAME;
				n++;
			} else if (KEY("ServerAddress") && vn) {
				copy_word(t->server_address, sizeof(t->server_address), v, vn);
				t->have |= NTP_HAVE_SERVER_ADDR;
				n++;
			} else if (KEY("PollIntervalUSec")) {
				if (parse_span(v, vn, &d) == 0 && d > 0.0) {
					t->poll_interval = d;
					t->have |= NTP_HAVE_POLL;
					n++;
				}
			} else if (KEY("Frequency")) {
				/* the kernel's (struct timex freq): 2^-16 ppm */
				if (parse_long(v, vn, -500L * 65536L, 500L * 65536L, &l) == 0) {
					t->frequency_ppm = l / 65536.0;
					t->have |= NTP_HAVE_FREQ;
					n++;
				}
			}
#undef KEY
		}
		p = next;
	}
	return n;
}

int ntp_parse_status(const char *text, ntp_timesync_t *t)
{
	const char *p = text, *e, *next, *k, *c, *v;
	double d;
	long l;
	int n = 0;

	while (*p) {
		next = next_line(p, &e);
		k = p;
		while (k < e && *k == ' ')
			k++;
		c = memchr(k, ':', e - k);
		if (c) {
			size_t kn = c - k, vn;

			v = c + 1;
			while (v < e && *v == ' ')
				v++;
			vn = e - v;
			if (vn && v[vn - 1] == '\r')
				vn--;
#define KEY(name) (kn == strlen(name) && !strncmp(k, name, kn))
			if (KEY("Offset")) {
				if (parse_span(v, vn, &d) == 0) {
					t->offset = d;
					t->have |= NTP_HAVE_OFFSET;
					n++;
				}
			} else if (KEY("Delay")) {
				if (parse_span(v, vn, &d) == 0 && d >= 0.0) {
					t->delay = d;
					t->have |= NTP_HAVE_DELAY;
					n++;
				}
			} else if (KEY("Root distance")) {
				/* "1.037ms (max: 5s)" */
				const char *pe;
				char buf[64];

				if (vn < sizeof(buf)) {
					memcpy(buf, v, vn);
					buf[vn] = '\0';
					if (ntp_parse_timespan(buf, &pe, &d) == 0 && d >= 0.0 && (!*pe || *pe == ' ')) {
						t->root_distance = d;
						t->have |= NTP_HAVE_ROOT_DIST;
						n++;
					}
				}
			} else if (KEY("Jitter") && !(t->have & NTP_HAVE_JITTER)) {
				if (parse_span(v, vn, &d) == 0 && d >= 0.0) {
					t->jitter = d;
					t->have |= NTP_HAVE_JITTER;
					n++;
				}
			} else if (KEY("Packet count")) {
				if (parse_long(v, vn, 0, 0x7fffffffL, &l) == 0) {
					t->packets_status = l;
					t->have |= NTP_HAVE_PACKETS_ST;
					n++;
				}
			}
#undef KEY
		}
		p = next;
	}
	return n;
}

int ntp_timesync_eps(const ntp_timesync_t *t, double now_utc, double *eps, const char **why)
{
	double root, poll, age;

	*eps = -1.0;
	if (!(t->have & NTP_HAVE_OFFSET) || !(t->have & NTP_HAVE_DELAY)) {
		*why = "no offset and delay from timesyncd";
		return -1;
	}
	if ((t->have & NTP_HAVE_ROOT_DELAY) && (t->have & NTP_HAVE_ROOT_DISP))
		root = t->root_delay / 2.0 + t->root_dispersion;
	else if (t->have & NTP_HAVE_ROOT_DIST)
		root = t->root_distance;
	else {
		*why = "no root delay and dispersion from timesyncd";
		return -1;
	}
	/* the two outputs read one after the other: an exchange in between mixes two */
	if ((t->have & NTP_HAVE_PACKETS) && (t->have & NTP_HAVE_PACKETS_ST) && t->packets != t->packets_status) {
		*why = "timesyncd's values changed while read";
		return -1;
	}
	if ((t->have & NTP_HAVE_LEAP) && t->leap == 3) {
		*why = "the NTP server is not synchronised (leap 3)";
		return -1;
	}
	if ((t->have & NTP_HAVE_STRATUM) && (t->stratum < 1 || t->stratum > 15)) {
		*why = "the NTP server's stratum is not valid";
		return -1;
	}
	if (!(t->have & NTP_HAVE_DEST)) {
		*why = "no time of timesyncd's last exchange";
		return -1;
	}
	poll = (t->have & NTP_HAVE_POLL) ? t->poll_interval : POLL_MAX_S;
	age = now_utc - (double)t->dest_utc;
	/* timesyncd lost its server: two polls missed (the clock may run free since) */
	if (age > 3.0 * poll + 120.0) {
		*why = "timesyncd's last exchange is too old";
		return -1;
	}
	*eps = fabs(t->offset) + t->delay / 2.0 + root;
	return 0;
}
