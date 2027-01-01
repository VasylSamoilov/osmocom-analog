/* test of the calibration store (libsdr/sdr_cal.c): the line format, the
 * history (newest by time), the file, the identity of a device and which
 * ppm wins (given, stored, none). Works in a directory of its own
 * ($OSMOCOM_CALIBRATION_DIR), the user's store is not touched. */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <sys/stat.h>
#include "../libsdr/sdr_config.h"
#include "../libsdr/sdr_cal.h"
#include "../liblogging/logging.h"

/* defined here: the store alone is linked, not the configuration and the drivers */
sdr_config_t *sdr_config = NULL;
/* liblogging's hook into libosmocc, not linked here (as recalibrate's stub) */
void osmo_cc_set_log_cat(int cc_log_cat);
void osmo_cc_set_log_cat(int __attribute__((unused)) cc_log_cat) {}

static int failures;

static void check(int ok, const char *what)
{
	printf("  %-100s %s\n", what, ok ? "ok" : "FAILED");
	if (!ok)
		failures++;
}

static char dir[256];

static void write_file(const char *name, const char *text)
{
	char path[512];
	FILE *fp;

	snprintf(path, sizeof(path), "%s/%s", dir, name);
	fp = fopen(path, "w");
	if (fp) {
		fputs(text, fp);
		fclose(fp);
	}
}

static int lines_of(const char *name)
{
	char path[512], line[512];
	FILE *fp;
	int n = 0;

	snprintf(path, sizeof(path), "%s/%s", dir, name);
	fp = fopen(path, "r");
	if (!fp)
		return -1;
	while (fgets(line, sizeof(line), fp))
		n++;
	fclose(fp);
	return n;
}

/* a fresh configuration: nothing given but --sdr-calibration-apply (the
 * cases below test what is applied; the default, only shown, has its own) */
static void config_reset(void)
{
	memset(sdr_config, 0, sizeof(*sdr_config));
	sdr_config->calibration_apply = 1;
	sdr_cal_reset();
}

int main(void)
{
	sdr_cal_entry_t e, x;
	char line[512], path[640], driver[32], id[128];
	int rc;

	logging_init();	/* LOGP needs the categories */
	snprintf(dir, sizeof(dir), "%s/test_sdr_cal.%d", getenv("TMPDIR") ? getenv("TMPDIR") : ".", (int)getpid());
	mkdir(dir, 0755);
	setenv("OSMOCOM_CALIBRATION_DIR", dir, 1);
	sdr_config = calloc(1, sizeof(*sdr_config));

	printf("Line format:\n");
	sdr_cal_entry_init(&e);
	e.time = 1796112000;	/* 2026-12-01 08:00:00 UTC */
	e.ppm = -4.4125;
	snprintf(e.method, sizeof(e.method), "gsm carrier");	/* a blank: becomes '_' */
	e.freq_hz = 950200000.0;
	e.uncert_ppm = 0.05;
	snprintf(e.by, sizeof(e.by), "recalibrate");
	check(sdr_cal_format(&e, line, sizeof(line)) == 0, "an entry formats");
	check(!strcmp(line, "1796112000 ppm=-4.4125 method=gsm_carrier freq=950200000 uncert=0.0500 by=recalibrate"), line);
	rc = sdr_cal_parse(line, &x);
	check(rc == 0 && x.time == e.time && fabs(x.ppm - e.ppm) < 1e-9 && !strcmp(x.method, "gsm_carrier") && x.freq_hz == e.freq_hz
	      && fabs(x.uncert_ppm - 0.05) < 1e-9 && isnan(x.temp_c) && !strcmp(x.by, "recalibrate"), "it parses back the same");
	check(sdr_cal_parse("1796115600 ppm=1.5 future=whatever temp=21.5\n", &x) == 0 && x.ppm == 1.5 && x.temp_c == 21.5
	      && x.uncert_ppm < 0.0 && !x.method[0], "an unknown key is skipped, unknown values stay unknown");
	check(sdr_cal_parse("# a comment\n", &x) == 1, "a comment is not an entry");
	check(sdr_cal_parse("   \n", &x) == 1, "an empty line is not an entry");
	check(sdr_cal_parse("1796115600 method=gsm-carrier\n", &x) == -EINVAL, "a line without ppm is refused");
	check(sdr_cal_parse("yesterday ppm=1.0\n", &x) == -EINVAL, "a line without a time is refused");
	check(sdr_cal_parse("2026-12-01T09:00:00Z ppm=1.5\n", &x) == -EINVAL && sdr_cal_parse("1796115600.5 ppm=1.5\n", &x) == -EINVAL
	      && sdr_cal_parse("-5 ppm=1.5\n", &x) == -EINVAL, "a time that is not whole seconds since 1970 is refused");
	check(sdr_cal_parse("1796115600 ppm=nan\n", &x) == -EINVAL, "a ppm that is not a number is refused");

	printf("The file and the history:\n");
	check(sdr_cal_latest("uhd", "TESTSERIAL", "", &x) == -ENOENT, "no file: nothing stored");
	e.ppm = -4.40;
	e.time = 1796112000;
	check(sdr_cal_append("uhd", "TESTSERIAL", &e) == 0, "an entry appended (directory and file made)");
	e.ppm = -4.45;
	e.time = 1796115600;	/* an hour later */
	check(sdr_cal_append("uhd", "TESTSERIAL", &e) == 0, "a second entry appended");
	check(lines_of("uhd-TESTSERIAL") == 4, "the file: two comment lines (once) and two entries");
	check(sdr_cal_latest("uhd", "TESTSERIAL", "", &x) == 0 && fabs(x.ppm + 4.45) < 1e-9, "the newest is the later one");
	write_file("rtl-OLDER", "# comments and junk are skipped\n"
		   "1796119200 ppm=2.0 by=a\n"
		   "garbage line\n"
		   "1793527200 ppm=9.0 by=b\n"	/* added later, measured earlier */
		   "1796119200 ppm=2.5 by=c\n");	/* the same time: the later line */
	check(sdr_cal_latest("rtl", "OLDER", "", &x) == 0 && fabs(x.ppm - 2.5) < 1e-9, "the newest by its time, not by its place; the same time: the later line");
	rc = sdr_cal_path("rtl", "../../etc/x y", path, sizeof(path));
	check(rc == 0 && !strncmp(path, dir, strlen(dir)) && path[strlen(dir)] == '/' && !strchr(path + strlen(dir) + 1, '/')
	      && !strncmp(path + strlen(dir) + 1, "rtl-", 4), "an id cannot leave the directory (no '/' in the file name)");
	check(sdr_cal_append("", "x", &e) == -EINVAL && sdr_cal_append("uhd", "", &e) == -EINVAL, "no driver or no id: refused");
	{
		int i, ok = 1;

		for (i = 0; i < SDR_CAL_KEEP + 5; i++) {
			e.time = 1796112000 + i * 3600;
			e.ppm = i;
			ok &= (sdr_cal_append("uhd", "HIST", &e) == 0);
		}
		check(ok && lines_of("uhd-HIST") == 2 + SDR_CAL_KEEP, "the history: the newest entries kept, the comments too");
		check(sdr_cal_latest("uhd", "HIST", "", &x) == 0 && x.ppm == SDR_CAL_KEEP + 4, "... the newest one is still the latest");
		snprintf(path, sizeof(path), "%s/uhd-HIST", dir);
		{
			FILE *fp = fopen(path, "r");
			char l[512];
			int n = 0;

			while (fp && fgets(l, sizeof(l), fp))
				if (sdr_cal_parse(l, &x) == 0 && n++ == 0)
					check(x.ppm == 5.0, "... the oldest five dropped");
			if (fp)
				fclose(fp);
		}
	}

	printf("Identity:\n");
	check(sdr_cal_serial_generic("00000001") && sdr_cal_serial_generic("") && sdr_cal_serial_generic(NULL), "00000001 and an empty serial are generic");
	check(!sdr_cal_serial_generic("30AA038"), "a real serial is not");
	config_reset();
	sdr_cal_device("rtl", "00000001", NULL, NULL, 0, 1);
	check(sdr_cal_found(0, driver, sizeof(driver), id, sizeof(id)) == -ENOENT && sdr_config->rx_ppm == 0.0,
	      "a generic serial without a port: no identity, nothing applied");
	config_reset();
	write_file("rtl-usb-3-2.1", "1796119200 ppm=1.25\n");
	sdr_cal_device("rtl", "00000001", "3-2.1", NULL, 0, 1);
	check(sdr_cal_found(0, driver, sizeof(driver), id, sizeof(id)) == 0 && !strcmp(id, "usb-3-2.1") && sdr_config->rx_ppm == 1.25,
	      "a generic serial with a port: named by the port, its entry applied");

	printf("Which ppm wins:\n");
	config_reset();
	sdr_cal_device("uhd", "TESTSERIAL", NULL, NULL, 1, 1);
	check(sdr_config->tx_ppm == -4.45 && sdr_config->rx_ppm == -4.45 && sdr_config->ppm == -4.45, "--sdr-calibration-apply: the stored one, TX and RX");
	config_reset();
	sdr_config->calibration_apply = 0;
	sdr_cal_device("uhd", "TESTSERIAL", NULL, NULL, 1, 1);
	check(sdr_config->tx_ppm == 0.0 && sdr_config->rx_ppm == 0.0 && sdr_config->ppm == 0.0
	      && sdr_cal_found(0, driver, sizeof(driver), id, sizeof(id)) == 0 && !strcmp(id, "TESTSERIAL"),
	      "nothing given (the default): only shown, nothing applied, the identity known");
	config_reset();
	sdr_config->ppm = sdr_config->tx_ppm = sdr_config->rx_ppm = 3.0;
	sdr_config->tx_ppm_given = sdr_config->rx_ppm_given = 1;
	sdr_cal_device("uhd", "TESTSERIAL", NULL, NULL, 1, 1);
	check(sdr_config->tx_ppm == 3.0 && sdr_config->rx_ppm == 3.0, "--sdr-ppm given: it wins");
	check(sdr_cal_found(0, driver, sizeof(driver), id, sizeof(id)) == 0 && !strcmp(id, "TESTSERIAL"), "... the identity is still known (recalibrate stores under it)");
	config_reset();
	sdr_config->tx_ppm = 1.0;
	sdr_config->tx_ppm_given = 1;
	sdr_cal_device("uhd", "TESTSERIAL", NULL, NULL, 1, 1);
	check(sdr_config->tx_ppm == 1.0 && sdr_config->rx_ppm == -4.45, "--sdr-tx-ppm given: TX keeps it, RX gets the stored one");
	config_reset();
	sdr_config->no_calibration = 1;
	sdr_cal_device("uhd", "TESTSERIAL", NULL, NULL, 1, 1);
	check(sdr_config->tx_ppm == 0.0 && sdr_config->rx_ppm == 0.0, "--sdr-no-calibration: nothing applied");
	config_reset();
	sdr_cal_device("uhd", "TESTSERIAL", NULL, NULL, 1, 0);
	check(sdr_config->tx_ppm == -4.45 && sdr_config->rx_ppm == 0.0 && sdr_cal_found(0, driver, sizeof(driver), id, sizeof(id)) == -ENOENT,
	      "a TX device: its TX only, no RX identity");
	config_reset();
	sdr_config->calibration_id = "my-b210";
	write_file("uhd-my-b210", "1796119200 ppm=-7.0\n");
	sdr_cal_device("uhd", "TESTSERIAL", NULL, NULL, 1, 1);
	check(sdr_config->rx_ppm == -7.0 && sdr_cal_found(0, driver, sizeof(driver), id, sizeof(id)) == 0 && !strcmp(id, "my-b210"),
	      "--sdr-calibration-id: wins over the serial");
	config_reset();
	sdr_cal_device("uhd", "NOTSTORED", NULL, NULL, 1, 1);
	check(sdr_config->rx_ppm == 0.0 && sdr_cal_found(0, driver, sizeof(driver), id, sizeof(id)) == 0, "nothing stored for it: none applied, the identity known");

	printf("The clock source:\n");
	sdr_cal_entry_init(&e);
	e.time = 1796112000;
	e.ppm = 0.02;
	e.temp_c = 38.5;
	snprintf(e.clock, sizeof(e.clock), "gpsdo");
	check(sdr_cal_format(&e, line, sizeof(line)) == 0 && !strcmp(line, "1796112000 ppm=0.0200 clock=gpsdo temp=38.5"), line);
	check(sdr_cal_parse(line, &x) == 0 && !strcmp(x.clock, "gpsdo") && x.temp_c == 38.5, "the clock source and the temperature parse back");
	write_file("uhd-CLOCKS", "1796112000 ppm=4.4\n1796115600 ppm=4.5 clock=internal\n1796119200 ppm=0.1 clock=external\n");
	check(sdr_cal_latest("uhd", "CLOCKS", "internal", &x) == 0 && x.ppm == 4.5, "on the internal clock: the newest measured on it, not the newest of all");
	check(sdr_cal_latest("uhd", "CLOCKS", "external", &x) == 0 && x.ppm == 0.1, "on the external clock: its own");
	check(sdr_cal_latest("uhd", "CLOCKS", "gpsdo", &x) == -ENOENT, "on a clock without a measurement: none");
	check(sdr_cal_latest("uhd", "CLOCKS", NULL, &x) == 0 && x.ppm == 0.1, "of any clock: the newest");
	config_reset();
	sdr_cal_device("uhd", "CLOCKS", NULL, "internal", 1, 1);
	check(sdr_config->rx_ppm == 4.5 && sdr_config->tx_ppm == 4.5 && !strcmp(sdr_cal_clock(0), "internal"), "a device on its internal clock gets that correction");
	config_reset();
	sdr_cal_device("uhd", "CLOCKS", NULL, "gpsdo", 1, 1);
	check(sdr_config->rx_ppm == 0.0 && sdr_config->tx_ppm == 0.0 && !strcmp(sdr_cal_clock(0), "gpsdo"), "on the GPS clock nothing is applied");
	config_reset();
	sdr_cal_device("uhd", "TESTSERIAL", NULL, "external", 1, 1);
	check(sdr_config->rx_ppm == 0.0, "a line without a clock source counts as internal: not applied on the external clock");
	config_reset();
	sdr_cal_device("uhd", "TESTSERIAL", NULL, "internal", 1, 1);
	check(sdr_config->rx_ppm == -4.45, "... and applied on the internal one");
	config_reset();
	sdr_cal_device("uhd", "TESTSERIAL", NULL, SDR_CAL_CLOCK_UNKNOWN, 1, 1);
	check(sdr_config->rx_ppm == 0.0 && !strcmp(sdr_cal_clock(0), SDR_CAL_CLOCK_UNKNOWN), "a clock source that is not known gets none");
	sdr_cal_reset();
	check(!strcmp(sdr_cal_clock(0), "internal"), "nothing is open");
	sdr_cal_device("soapy", "", NULL, "external", 0, 1);
	check(sdr_cal_found(0, driver, sizeof(driver), id, sizeof(id)) < 0 && !strcmp(sdr_cal_clock(0), "external"), "a device without an identity tells its clock source");

	/* clean up */
	{
		const char *f[] = { "uhd-TESTSERIAL", "rtl-OLDER", "rtl-usb-3-2.1", "uhd-my-b210", "uhd-HIST", "uhd-CLOCKS", NULL };
		int i;

		for (i = 0; f[i]; i++) {
			snprintf(path, sizeof(path), "%s/%s", dir, f[i]);
			unlink(path);
		}
		rmdir(dir);
	}

	printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}
