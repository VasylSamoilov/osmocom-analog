#ifndef RTL_CENTRE_H
#define RTL_CENTRE_H

/* RTL-SDR: the stream's real centre for what was set (sdr_rtl_centre(): the R820T / R828D PLL
 * grid with the measured quarter SDM step, the DDC's step) and the NCO on the received samples
 * that moves it back. Used by both RTL paths: rtl.c (librtlsdr) and soapy.c (SoapyRTLSDR).
 * docs/SDR-CLOCK-CALIBRATION.md, section E. */
typedef struct rtl_centre {
	int	allowed;	/* tuner, board and library are the ones the formulas know */
	int	v4;		/* RTL-SDR Blog V4: below 28.8 MHz (upconverter) not corrected */
	int	enabled;	/* --sdr-rtl-correction, or by the library's version (rtl_centre_version()) */
	double	freq;		/* asked for (Hz, after --sdr-ppm), 0: not tuned */
	double	bw;		/* the tuner bandwidth set (0: the rate) */
	double	rate;		/* the sample rate */
	double	err;		/* the real centre - freq (Hz) */
	int	on;		/* the NCO runs */
	double	re, im, step_re, step_im;
} rtl_centre_t;

/* Why the centre cannot be corrected, NULL if it can: lib is a dlopen() handle of the
 * librtlsdr in use (NULL: not found), tuner the tuner's name ("R820T", "R828D", ...),
 * manufact / product the stick's EEPROM strings (needed for an R828D). Sets *v4. */
const char *rtl_centre_refused(void *lib, const char *tuner, const char *manufact, const char *product, int *v4);
/* After rtl_centre_refused() let it: whether the correction is on. --sdr-rtl-correction given
 * decides; else on only for librtlsdr up to the version the quarter step was measured with
 * (2.0.3, from the real file name of the library loaded), with a WARNING otherwise. */
void rtl_centre_version(rtl_centre_t *c, void *lib);
/* the EEPROM strings of stick index through lib's rtlsdr_get_device_usb_strings(): 0 ok */
int rtl_centre_usb_strings(void *lib, unsigned index, char *manufact, char *product);
/* after a tune, a rate or a bandwidth change: the error, and the NCO on (--sdr-rtl-correction)
 * or the error only logged at debug */
void rtl_centre_update(rtl_centre_t *c);
/* the NCO over interleaved float IQ */
void rtl_centre_apply(rtl_centre_t *c, float *buff, int count);

#endif
