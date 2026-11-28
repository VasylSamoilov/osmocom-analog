/* RTL-SDR: the stream's real centre and the NCO that moves it back (rtl_centre.h) */

#define _GNU_SOURCE	/* dladdr() */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <limits.h>
#include <dlfcn.h>
#include "../liblogging/logging.h"
#include "sdr_config.h"
#include "sdr_lo.h"
#include "rtl_centre.h"

int rtl_centre_usb_strings(void *lib, unsigned index, char *manufact, char *product)
{
	int (*strings)(uint32_t, char *, char *, char *);
	char serial[256];

	manufact[0] = product[0] = '\0';
	if (!lib)
		return -1;
	*(void **)&strings = dlsym(lib, "rtlsdr_get_device_usb_strings");
	if (!strings)
		return -1;
	return strings(index, manufact, product, serial);
}

/* The formulas are the osmocom librtlsdr's Hz rounding (f5978e8, in 2.0.2 and 2.0.3, soname
 * .so.0), with the PLL reference at 28.8 MHz: the R820T's, and the RTL-SDR Blog V4's R828D
 * (librtlsdr keeps 28.8 MHz for it). Not corrected: RTL-SDR Blog's own library (kHz truncation;
 * it exports rtlsdr_check_dongle_model(), osmocom's keeps it internal), osmocom 2.0.0/2.0.1 (kHz,
 * soname .so.2: not found as .so.0), 0.6.0 and older (kHz, without rtlsdr_set_bias_tee_gpio()),
 * another R828D (16 MHz reference). */
const char *rtl_centre_refused(void *lib, const char *tuner, const char *manufact, const char *product, int *v4)
{
	*v4 = 0;
	if (!tuner || !(strstr(tuner, "R820T") || strstr(tuner, "R828D")))
		return "a tuner other than the R820T / R828D";
	if (!lib)
		return "librtlsdr.so.0 not found loaded";
	if (dlsym(lib, "rtlsdr_check_dongle_model"))
		return "RTL-SDR Blog's librtlsdr";
	if (!dlsym(lib, "rtlsdr_set_bias_tee_gpio"))
		return "a librtlsdr older than 2.0";
	if (strstr(tuner, "R828D")) {
		/* only the Blog V4: the EEPROM strings as librtlsdr's rtlsdr_check_dongle_model()
		 * compares them (exactly "RTLSDRBlog" / "Blog V4") */
		if (!manufact || !product || strcmp(manufact, "RTLSDRBlog") || strcmp(product, "Blog V4"))
			return "an R828D other than the RTL-SDR Blog V4 (its PLL reference is 16 MHz, not known here)";
		*v4 = 1;
	}
	return NULL;
}

void rtl_centre_version(rtl_centre_t *c, void *lib)
{
	Dl_info info;
	void *sym = lib ? dlsym(lib, "rtlsdr_open") : NULL;
	char real[PATH_MAX] = "";
	int version[3] = { 0, 0, 0 }, known = 0, setting = sdr_config ? sdr_config->rtl_correction : -1;

	if (sym && dladdr(sym, &info) && info.dli_fname && realpath(info.dli_fname, real))
		known = sdr_rtl_lib_version(real, version);
	c->enabled = sdr_rtl_correction_on(setting, known, version);
	if (known)
		LOGP(DSDR, LOGL_INFO, "RTL-SDR: librtlsdr %d.%d.%d (%s)\n", version[0], version[1], version[2], real);
	if (setting < 0 && !c->enabled) {
		char v[32];

		if (known)
			snprintf(v, sizeof(v), "%d.%d.%d", version[0], version[1], version[2]);
		else
			snprintf(v, sizeof(v), "(version unknown)");
		LOGP(DSDR, LOGL_NOTICE, "WARNING: librtlsdr %s is newer than the version the R82xx LO offset was verified with (%d.%d.%d): correction off; check with osmocalibrate (carrier vs frame timing) and enable with --sdr-rtl-correction 1 if needed\n",
		     v, SDR_RTL_VERIFIED_MAJOR, SDR_RTL_VERIFIED_MINOR, SDR_RTL_VERIFIED_PATCH);
	}
}

void rtl_centre_update(rtl_centre_t *c)
{
	double bw, centre, err;

	if (!c->allowed || c->freq <= 0.0 || c->rate <= 0.0)
		return;
	/* the V4 below 28.8 MHz: librtlsdr tunes f + 28.8 MHz and the board's upconverter
	 * mixes it back; not measured, not corrected */
	if (c->v4 && c->freq < 28.8e6) {
		if (c->on || c->err != 0.0)
			LOGP(DSDR, LOGL_INFO, "RTL-SDR Blog V4 below 28.8 MHz (upconverter): the stream's centre is not corrected\n");
		c->err = 0.0;
		c->on = 0;
		return;
	}
	bw = (c->bw > 0.0) ? c->bw : c->rate;
	centre = sdr_rtl_centre(c->freq, bw);
	err = centre - c->freq;
	if (fabs(err) > 1e3) {
		/* not what the formulas know: leave it */
		LOGP(DSDR, LOGL_NOTICE, "RTL-SDR: the computed centre is %.0f Hz off %.0f Hz, not used\n", err, c->freq);
		c->on = 0;
		return;
	}
	if (!c->enabled) {
		LOGP(DSDR, LOGL_DEBUG, "RTL-SDR: the stream's centre computed %+.2f Hz off %.0f Hz (the R820T / R828D PLL grid, the DDC's step, tuner bandwidth %.0f Hz), not corrected\n",
		     err, c->freq, bw);
		c->err = err;
		c->on = 0;
		return;
	}
	if (err != c->err || !c->on)
		LOGP(DSDR, LOGL_INFO, "RTL-SDR: the stream's centre is %+.2f Hz off %.0f Hz (the R820T / R828D PLL grid, the DDC's step, tuner bandwidth %.0f Hz): our NCO moves it back\n",
		     err, c->freq, bw);
	/* a signal at F arrives at F - (freq + err), it is wanted at F - freq */
	c->err = err;
	c->re = 1.0;
	c->im = 0.0;
	c->step_re = cos(2.0 * M_PI * err / c->rate);
	c->step_im = sin(2.0 * M_PI * err / c->rate);
	c->on = (err != 0.0);
}

void rtl_centre_apply(rtl_centre_t *c, float *buff, int count)
{
	double re = c->re, im = c->im, t, a;
	int i;

	if (!c->on || count <= 0)
		return;
	for (i = 0; i < count; i++) {
		double x = buff[2 * i], y = buff[2 * i + 1];

		buff[2 * i] = (float)(x * re - y * im);
		buff[2 * i + 1] = (float)(x * im + y * re);
		t = re * c->step_re - im * c->step_im;
		im = re * c->step_im + im * c->step_re;
		re = t;
	}
	/* keep the phasor on the unit circle */
	a = 1.0 / sqrt(re * re + im * im);
	c->re = re * a;
	c->im = im * a;
}
