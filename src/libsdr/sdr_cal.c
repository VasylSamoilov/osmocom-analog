/* Calibration store: the measured crystal error of each SDR, with its history
 *
 * (C) 2026 by Vasyl Samoilov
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
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <dirent.h>
#include <pwd.h>
#include <sys/stat.h>
#include <sys/types.h>
#include "../liblogging/logging.h"
#include "sdr_cal.h"
#include "sdr_config.h"

void sdr_cal_entry_init(sdr_cal_entry_t *e)
{
	memset(e, 0, sizeof(*e));
	e->time = time(NULL);
	e->uncert_ppm = -1.0;
	e->temp_c = NAN;
}

/* a value without blanks (method, by): blanks become '_' */
static void word(char *dst, size_t size, const char *src)
{
	size_t i;

	for (i = 0; src[i] && i + 1 < size; i++)
		dst[i] = (src[i] == ' ' || src[i] == '\t' || src[i] == '\n' || src[i] == '\r') ? '_' : src[i];
	dst[i] = '\0';
}

int sdr_cal_format(const sdr_cal_entry_t *e, char *line, size_t size)
{
	char w[32];
	int n;

	n = snprintf(line, size, "%lld ppm=%.4f", (long long)e->time, e->ppm);
	if (e->clock[0]) {
		word(w, sizeof(w), e->clock);
		n += snprintf(line + n, (size > (size_t)n) ? size - n : 0, " clock=%s", w);
	}
	if (e->method[0]) {
		word(w, sizeof(w), e->method);
		n += snprintf(line + n, (size > (size_t)n) ? size - n : 0, " method=%s", w);
	}
	if (e->freq_hz > 0.0)
		n += snprintf(line + n, (size > (size_t)n) ? size - n : 0, " freq=%.0f", e->freq_hz);
	if (e->uncert_ppm >= 0.0)
		n += snprintf(line + n, (size > (size_t)n) ? size - n : 0, " uncert=%.4f", e->uncert_ppm);
	if (!isnan(e->temp_c))
		n += snprintf(line + n, (size > (size_t)n) ? size - n : 0, " temp=%.1f", e->temp_c);
	if (e->by[0]) {
		word(w, sizeof(w), e->by);
		n += snprintf(line + n, (size > (size_t)n) ? size - n : 0, " by=%s", w);
	}
	return ((size_t)n < size) ? 0 : -ENOSPC;
}

int sdr_cal_parse(const char *line, sdr_cal_entry_t *e)
{
	char buf[512], *tok, *save, *end;
	long long seconds;
	int have_ppm = 0;

	while (*line == ' ' || *line == '\t')
		line++;
	if (!*line || *line == '#' || *line == '\n' || *line == '\r')
		return 1;
	snprintf(buf, sizeof(buf), "%s", line);
	buf[strcspn(buf, "\r\n")] = '\0';

	sdr_cal_entry_init(e);
	tok = strtok_r(buf, " \t", &save);
	if (!tok || tok[0] < '0' || tok[0] > '9')
		return -EINVAL;
	errno = 0;
	seconds = strtoll(tok, &end, 10);
	if (*end || errno)
		return -EINVAL;
	e->time = (time_t)seconds;
	while ((tok = strtok_r(NULL, " \t", &save))) {
		char *eq = strchr(tok, '=');
		double v;

		if (!eq)
			continue;
		*eq++ = '\0';
		if (!strcmp(tok, "method")) {
			snprintf(e->method, sizeof(e->method), "%s", eq);
			continue;
		}
		if (!strcmp(tok, "clock")) {
			snprintf(e->clock, sizeof(e->clock), "%s", eq);
			continue;
		}
		if (!strcmp(tok, "by")) {
			snprintf(e->by, sizeof(e->by), "%s", eq);
			continue;
		}
		v = strtod(eq, &end);
		if (end == eq || *end || !isfinite(v))
			continue;	/* unknown or bad values: a later writer's, skipped */
		if (!strcmp(tok, "ppm")) {
			e->ppm = v;
			have_ppm = 1;
		} else if (!strcmp(tok, "freq"))
			e->freq_hz = v;
		else if (!strcmp(tok, "uncert"))
			e->uncert_ppm = v;
		else if (!strcmp(tok, "temp"))
			e->temp_c = v;
	}
	return (have_ppm) ? 0 : -EINVAL;
}

/* the user's home: under sudo the invoking user's (rpitx runs as root) */
static int home_of(char *buf, size_t size, uid_t *uid, gid_t *gid)
{
	const char *sudo_user = getenv("SUDO_USER"), *home;
	struct passwd *pw;

	*uid = (uid_t)-1;
	*gid = (gid_t)-1;
	if (geteuid() == 0 && sudo_user && *sudo_user && (pw = getpwnam(sudo_user))) {
		*uid = pw->pw_uid;
		*gid = pw->pw_gid;
		snprintf(buf, size, "%s", pw->pw_dir);
		return 0;
	}
	home = getenv("HOME");
	if (home && *home) {
		snprintf(buf, size, "%s", home);
		return 0;
	}
	if ((pw = getpwuid(getuid()))) {
		snprintf(buf, size, "%s", pw->pw_dir);
		return 0;
	}
	return -ENOENT;
}

static int dir_owner(char *buf, size_t size, uid_t *uid, gid_t *gid)
{
	const char *dir = getenv("OSMOCOM_CALIBRATION_DIR");
	char home[512];
	int rc;

	*uid = (uid_t)-1;
	*gid = (gid_t)-1;
	if (dir && *dir) {
		snprintf(buf, size, "%s", dir);
		return 0;
	}
	rc = home_of(home, sizeof(home), uid, gid);
	if (rc < 0)
		return rc;
	if ((size_t)snprintf(buf, size, "%s/.config/osmocom/calibration", home) >= size)
		return -ENAMETOOLONG;
	return 0;
}

int sdr_cal_dir(char *buf, size_t size)
{
	uid_t uid;
	gid_t gid;

	return dir_owner(buf, size, &uid, &gid);
}

/* driver and id as a file name: [A-Za-z0-9._-], others '_' */
static void name_part(char *dst, size_t size, const char *src)
{
	size_t i;

	for (i = 0; src[i] && i + 1 < size; i++) {
		char c = src[i];

		dst[i] = ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '-' || c == '_') ? c : '_';
	}
	dst[i] = '\0';
	if (dst[0] == '.')
		dst[0] = '_';	/* no hidden files, no .. */
}

static int path_owner(const char *driver, const char *id, char *buf, size_t size, uid_t *uid, gid_t *gid)
{
	char dir[512], d[64], i[128];
	int rc;

	if (!driver || !*driver || !id || !*id)
		return -EINVAL;
	rc = dir_owner(dir, sizeof(dir), uid, gid);
	if (rc < 0)
		return rc;
	name_part(d, sizeof(d), driver);
	name_part(i, sizeof(i), id);
	if ((size_t)snprintf(buf, size, "%s/%s-%s", dir, d, i) >= size)
		return -ENAMETOOLONG;
	return 0;
}

int sdr_cal_path(const char *driver, const char *id, char *buf, size_t size)
{
	uid_t uid;
	gid_t gid;

	return path_owner(driver, id, buf, size, &uid, &gid);
}

/* mkdir -p, each new directory given to the user (under sudo) */
static int make_dirs(const char *path, uid_t uid, gid_t gid)
{
	char p[512];
	size_t i;

	snprintf(p, sizeof(p), "%s", path);
	for (i = 1; ; i++) {
		if (p[i] == '/' || p[i] == '\0') {
			char c = p[i];

			p[i] = '\0';
			if (mkdir(p, 0755) == 0) {
				if (uid != (uid_t)-1) {
					int ignored = chown(p, uid, gid);	/* works anyway */

					(void)ignored;
				}
			} else if (errno != EEXIST)
				return -errno;
			p[i] = c;
			if (!c)
				break;
		}
	}
	return 0;
}

static int trim(const char *path, uid_t uid, gid_t gid);

int sdr_cal_append(const char *driver, const char *id, const sdr_cal_entry_t *e)
{
	char path[640], dir[512], line[512], out[600];
	struct stat st;
	uid_t uid;
	gid_t gid;
	int rc, fd, created, n;

	rc = path_owner(driver, id, path, sizeof(path), &uid, &gid);
	if (rc < 0)
		return rc;
	rc = dir_owner(dir, sizeof(dir), &uid, &gid);
	if (rc < 0)
		return rc;
	rc = make_dirs(dir, uid, gid);
	if (rc < 0)
		return rc;
	rc = sdr_cal_format(e, line, sizeof(line));
	if (rc < 0)
		return rc;
	created = (stat(path, &st) < 0);
	fd = open(path, O_WRONLY | O_CREAT | O_APPEND, 0644);
	if (fd < 0)
		return -errno;
	if (created) {
		n = snprintf(out, sizeof(out), "# osmocom SDR calibration: %s %s. One line per measurement, newest last;\n"
			     "# ppm is absolute, as --sdr-ppm takes it (positive: the crystal is slow).\n", driver, id);
		if (write(fd, out, n) != n) {
			rc = -errno;
			close(fd);
			return (rc) ? rc : -EIO;
		}
		if (uid != (uid_t)-1) {
			int ignored = fchown(fd, uid, gid);	/* readable anyway (0644) */

			(void)ignored;
		}
	}
	n = snprintf(out, sizeof(out), "%s\n", line);
	if (write(fd, out, n) != n) {
		rc = -errno;
		close(fd);
		return (rc) ? rc : -EIO;
	}
	if (close(fd) < 0)
		return -errno;
	return trim(path, uid, gid);
}

/* the history: the newest SDR_CAL_KEEP entries (by their place: newest
 * last); comments and other lines stay. Rewritten beside it and renamed
 * over it (a crash leaves the old or the new one) */
static int trim(const char *path, uid_t uid, gid_t gid)
{
	char tmp[700], line[512];
	sdr_cal_entry_t x;
	FILE *in, *out;
	int entries = 0, drop, rc = 0;

	in = fopen(path, "r");
	if (!in)
		return -errno;
	while (fgets(line, sizeof(line), in))
		if (sdr_cal_parse(line, &x) == 0)
			entries++;
	if (entries <= SDR_CAL_KEEP) {
		fclose(in);
		return 0;
	}
	drop = entries - SDR_CAL_KEEP;
	snprintf(tmp, sizeof(tmp), "%s.new", path);
	out = fopen(tmp, "w");
	if (!out) {
		rc = -errno;
		fclose(in);
		return rc;
	}
	rewind(in);
	while (fgets(line, sizeof(line), in)) {
		if (drop && sdr_cal_parse(line, &x) == 0) {
			drop--;
			continue;
		}
		fputs(line, out);
	}
	fclose(in);
	if (uid != (uid_t)-1) {
		int ignored = fchown(fileno(out), uid, gid);

		(void)ignored;
	}
	if (fclose(out) != 0 || rename(tmp, path) < 0) {
		rc = -errno;
		unlink(tmp);
		return rc;
	}
	return 0;
}

/* a clock source by its name in the store, the device's own as "internal" */
static void clock_name(char *dst, size_t size, const char *clock)
{
	word(dst, size, (clock && *clock) ? clock : "internal");
}

int sdr_cal_latest(const char *driver, const char *id, const char *clock, sdr_cal_entry_t *e)
{
	char path[640], line[512], want[32], has[32];
	sdr_cal_entry_t x;
	FILE *fp;
	int rc, found = 0;

	clock_name(want, sizeof(want), clock);
	rc = sdr_cal_path(driver, id, path, sizeof(path));
	if (rc < 0)
		return rc;
	fp = fopen(path, "r");
	if (!fp)
		return (errno == ENOENT) ? -ENOENT : -errno;
	while (fgets(line, sizeof(line), fp)) {
		if (sdr_cal_parse(line, &x) != 0)
			continue;
		clock_name(has, sizeof(has), x.clock);
		if (clock && strcasecmp(has, want))
			continue;
		/* the newest by its time; of equal times the later line */
		if (!found || x.time >= e->time) {
			*e = x;
			found = 1;
		}
	}
	fclose(fp);
	return (found) ? 0 : -ENOENT;
}

int sdr_cal_serial_generic(const char *serial)
{
	static const char *generic[] = { "00000001", "00000000", "0", "1", "N/A", "none", NULL };
	int i;

	if (!serial || !*serial)
		return 1;
	for (i = 0; generic[i]; i++)
		if (!strcasecmp(serial, generic[i]))
			return 1;
	return 0;
}

int sdr_cal_board_serial(char *buf, size_t size)
{
	char line[256];
	FILE *fp;
	size_t n;

	/* the device tree's (a Pi), else /proc/cpuinfo's "Serial" */
	fp = fopen("/sys/firmware/devicetree/base/serial-number", "r");
	if (fp) {
		n = fread(line, 1, sizeof(line) - 1, fp);
		fclose(fp);
		line[n] = '\0';
		line[strcspn(line, "\r\n")] = '\0';
		if (line[0] && !sdr_cal_serial_generic(line)) {
			snprintf(buf, size, "%s", line);
			return 0;
		}
	}
	fp = fopen("/proc/cpuinfo", "r");
	if (!fp)
		return -ENOENT;
	while (fgets(line, sizeof(line), fp)) {
		char *c;

		if (strncmp(line, "Serial", 6) || !(c = strchr(line, ':')))
			continue;
		c++;
		while (*c == ' ' || *c == '\t')
			c++;
		c[strcspn(c, "\r\n")] = '\0';
		if (*c && !sdr_cal_serial_generic(c)) {
			snprintf(buf, size, "%s", c);
			fclose(fp);
			return 0;
		}
	}
	fclose(fp);
	return -ENOENT;
}

/* a sysfs attribute of a USB device (one line) */
static int usb_attr(const char *dev, const char *attr, char *buf, size_t size)
{
	char path[512];
	FILE *fp;

	snprintf(path, sizeof(path), "/sys/bus/usb/devices/%s/%s", dev, attr);
	fp = fopen(path, "r");
	if (!fp)
		return -ENOENT;
	if (!fgets(buf, size, fp))
		buf[0] = '\0';
	fclose(fp);
	buf[strcspn(buf, "\r\n")] = '\0';
	return 0;
}

int sdr_cal_usb_port(unsigned vendor, const unsigned *products, int n_products, const char *serial, char *buf, size_t size)
{
	DIR *d = opendir("/sys/bus/usb/devices");
	struct dirent *de;
	int found = 0, p;

	if (!d)
		return -ENOENT;
	while ((de = readdir(d))) {
		char v[16], pr[16], s[128];
		unsigned vv, pp;

		/* devices only (3-2.1), not interfaces (3-2.1:1.0) or hubs (usb3) */
		if (de->d_name[0] == '.' || strchr(de->d_name, ':') || !strncmp(de->d_name, "usb", 3))
			continue;
		if (usb_attr(de->d_name, "idVendor", v, sizeof(v)) || usb_attr(de->d_name, "idProduct", pr, sizeof(pr)))
			continue;
		vv = (unsigned)strtoul(v, NULL, 16);
		pp = (unsigned)strtoul(pr, NULL, 16);
		if (vv != vendor)
			continue;
		for (p = 0; p < n_products; p++)
			if (products[p] == pp)
				break;
		if (p == n_products)
			continue;
		if (usb_attr(de->d_name, "serial", s, sizeof(s)))
			s[0] = '\0';
		if (strcmp(s, (serial) ? serial : ""))
			continue;
		if (found++ == 0)
			snprintf(buf, size, "%s", de->d_name);
	}
	closedir(d);
	if (!found)
		return -ENOENT;
	return (found == 1) ? 0 : -EEXIST;
}

int sdr_cal_rtl_port(const char *serial, char *buf, size_t size)
{
	/* Realtek's ids of the RTL2832U (librtlsdr's list has more vendors;
	 * these are the sticks sold as RTL-SDR) */
	static const unsigned realtek[] = { 0x2832, 0x2838 };

	return sdr_cal_usb_port(0x0bda, realtek, 2, serial, buf, size);
}

/* what sdr_cal_device() found, per direction */
static struct found {
	int valid;
	char driver[32], id[128], clock[32];
} found_tx, found_rx;

void sdr_cal_reset(void)
{
	memset(&found_tx, 0, sizeof(found_tx));
	memset(&found_rx, 0, sizeof(found_rx));
}

int sdr_cal_found(int tx, char *driver, size_t dsize, char *id, size_t isize)
{
	const struct found *f = tx ? &found_tx : &found_rx;

	if (!f->valid)
		return -ENOENT;
	snprintf(driver, dsize, "%s", f->driver);
	snprintf(id, isize, "%s", f->id);
	return 0;
}

const char *sdr_cal_clock(int tx)
{
	const struct found *f = tx ? &found_tx : &found_rx;

	return f->clock[0] ? f->clock : "internal";
}

static void age_text(time_t t, char *buf, size_t size)
{
	double s = difftime(time(NULL), t);

	if (s < 0.0)
		snprintf(buf, size, "in the future");
	else if (s < 3600.0)
		snprintf(buf, size, "%.0f min old", s / 60.0);
	else if (s < 2.0 * 86400.0)
		snprintf(buf, size, "%.1f h old", s / 3600.0);
	else
		snprintf(buf, size, "%.0f days old", s / 86400.0);
}

void sdr_cal_device(const char *driver, const char *serial, const char *port, const char *clock, int tx, int rx)
{
	char id[128], path[640], age[32], when[32], source[32];
	const char *how;
	sdr_cal_entry_t e;
	struct tm tm;
	int rc, want_tx, want_rx;

	if (!driver || (!tx && !rx))
		return;
	clock_name(source, sizeof(source), clock);
	if (tx)
		snprintf(found_tx.clock, sizeof(found_tx.clock), "%s", source);
	if (rx)
		snprintf(found_rx.clock, sizeof(found_rx.clock), "%s", source);
	/* the identity: the given one, the serial, else the port */
	if (sdr_config && sdr_config->calibration_id) {
		snprintf(id, sizeof(id), "%s", sdr_config->calibration_id);
		how = "--sdr-calibration-id";
	} else if (!sdr_cal_serial_generic(serial)) {
		snprintf(id, sizeof(id), "%s", serial);
		how = "serial";
	} else if (port && *port) {
		snprintf(id, sizeof(id), "usb-%s", port);
		how = "USB port";
		LOGP(DSDR, LOGL_NOTICE, "Calibration: the %s device has no unique serial ('%s'); its calibration is tied to USB port %s. One that follows the device: give it a serial (RTL-SDR: rtl_eeprom -s <name>) or --sdr-calibration-id <name>.\n",
		     driver, (serial) ? serial : "", port);
	} else {
		LOGP(DSDR, LOGL_NOTICE, "Calibration: the %s device has no unique serial ('%s') and no single USB port: no stored calibration (give --sdr-calibration-id <name>).\n",
		     driver, (serial) ? serial : "");
		return;
	}
	if (tx) {
		found_tx.valid = 1;
		snprintf(found_tx.driver, sizeof(found_tx.driver), "%s", driver);
		snprintf(found_tx.id, sizeof(found_tx.id), "%s", id);
	}
	if (rx) {
		found_rx.valid = 1;
		snprintf(found_rx.driver, sizeof(found_rx.driver), "%s", driver);
		snprintf(found_rx.id, sizeof(found_rx.id), "%s", id);
	}
	if (!sdr_config || sdr_config->no_calibration)
		return;
	want_tx = tx && !sdr_config->tx_ppm_given;
	want_rx = rx && !sdr_config->rx_ppm_given;
	if (!want_tx && !want_rx)
		return;	/* --sdr-ppm given: it wins */

	sdr_cal_path(driver, id, path, sizeof(path));
	rc = sdr_cal_latest(driver, id, source, &e);
	if (rc == -ENOENT && sdr_cal_latest(driver, id, NULL, &e) == 0) {
		clock_name(when, sizeof(when), e.clock);
		LOGP(DSDR, LOGL_NOTICE, "Calibration: the correction stored for %s %s was measured on the clock source '%s', the device runs on '%s': not used (%s).\n",
		     driver, id, when, source, path);
		return;
	}
	if (rc == -ENOENT) {
		LOGP(DSDR, LOGL_INFO, "Calibration: none stored for %s %s (%s; %s).\n", driver, id, how, path);
		return;
	}
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "Calibration: cannot read %s: %s\n", path, strerror(-rc));
		return;
	}
	gmtime_r(&e.time, &tm);
	strftime(when, sizeof(when), "%Y-%m-%d %H:%M UTC", &tm);
	age_text(e.time, age, sizeof(age));
	/* a stored correction is shown; it is used only when asked for: it may
	 * be stale, or measured against another of our own devices */
	if (!sdr_config->calibration_apply) {
		LOGP(DSDR, LOGL_NOTICE, "Calibration stored for %s %s: %s %.3f (%s%s%s, %s, %s; %s), not applied: give that option, or --sdr-calibration-apply.\n",
		     driver, id, (want_tx && want_rx) ? "--sdr-ppm" : (want_tx) ? "--sdr-tx-ppm" : "--sdr-rx-ppm", e.ppm,
		     (e.method[0]) ? e.method : "method unknown", (e.by[0]) ? " by " : "", e.by, when, age, path);
		return;
	}
	if (want_tx)
		sdr_config->tx_ppm = e.ppm;
	if (want_rx)
		sdr_config->rx_ppm = e.ppm;
	if (want_tx && want_rx)
		sdr_config->ppm = e.ppm;
	LOGP(DSDR, LOGL_NOTICE, "Calibration: --sdr-ppm %.3f%s from %s (%s%s%s, %s, %s; the tuning only).\n",
	     e.ppm, (want_tx && want_rx) ? "" : (want_tx) ? " (TX)" : " (RX)", path,
	     (e.method[0]) ? e.method : "method unknown", (e.by[0]) ? " by " : "", e.by, when, age);
	if (difftime(time(NULL), e.time) > SDR_CAL_OLD_DAYS * 86400.0)
		LOGP(DSDR, LOGL_NOTICE, "Calibration: it is older than %d days; recalibrate gives a fresh one.\n", SDR_CAL_OLD_DAYS);
}
