/* Where the SDR's local oscillator and its DC go, and what each device's stream carries
 * (sdr_lo.c) */

/* the decision for one direction */
typedef struct sdr_lo_plan {
	double	lo_offset;	/* to the driver: RF LO at the centre + this (0 = none) */
	int	lo_outside;	/* that puts the LO (its DC, leakage) outside the stream (|offset| >= rate / 2) */
	double	band_shift;	/* channels = 0: the band this far above the centre of the stream, the device tuned that much lower */
	int	band_no_room;	/* channels = 0: a shift was needed but the band would leave the usable band */
} sdr_lo_plan_t;

/* the automatic LO offset: beyond half the SDR rate, where the device's last halfband has
 * taken its leakage down (0.60: 66 dB, landing at +0.40; docs/SDR-FRONTENDS.md) */
double sdr_lo_offset_auto(int sdr_rate);

/* given: an --sdr-lo-offset was given (offset, also 0 = none), else automatic;
 * lo_applies: the driver moves its RF LO by the offset and back in its DSP
 * (UHD: yes; SoapySDR: only an offset given is handed over, the automatic one
 * not, since only at open is it known whether the device can; rpitx: no LO at
 * all, the offset is 0 and no shift); band_rate: the IQ rate of the band of a
 * program with channels = 0 (0: channels, or a backend's device - the
 * channels' placement keeps them off the centre); lo_fits: the shifted band
 * fits the device's output (UHD B2xx: the master clock at least 4 x the rate,
 * sdr_uhd_lo_fits()), else no automatic offset: the LO in the middle;
 * usable_half: the usable band each side of the centre (Hz, sdr_usable_half()). */
void sdr_lo_plan(sdr_lo_plan_t *p, int sdr_rate, int given, double offset, int lo_applies, int no_lo, int band_rate, int lo_fits, double usable_half);

/* UHD (B200/B210): UHD picks the master clock MCR = rate x 2^k (at most 61.44 MHz, one channel
 * per direction), a multiplier of 2 taken as 1; above MCRmax / 4 (15.36 MS/s) the decimation is
 * 1 and the AD9361 output is the stream: an LO offset outside it cannot be shifted back */
int sdr_uhd_lo_fits(double rate);
/* A driver's LO offset read back: applied (1) when its RF LO is at
 * frequency + offset (1 kHz) and the total still at frequency (100 Hz) */
int sdr_lo_offset_applied(double frequency, double offset, double rf, double total);

/* What a device's stream carries (docs/SDR-FRONTENDS.md, "Usable fraction" and "Analog
 * bandwidth"): the first rule that matches - UHD by the API, Soapy by a substring of the device
 * args (driver=...), rpitx by the API, else "unknown" */
enum sdr_api { SDR_API_UHD = 1, SDR_API_SOAPY = 2, SDR_API_RPITX = 3, SDR_API_RTL = 4, SDR_API_FILE = 5 };
typedef struct sdr_device_rule {
	const char	*name;
	int		api;
	const char	*soapy_args;	/* Soapy: a device args substring (NULL: any) */
	double		usable_fraction;/* the usable band each side of the centre, of the rate */
	double		usable_max_hz;	/* and at most this (0: no limit; RTL: its FIR) */
	double		bw_fraction;	/* the analog bandwidth asked for: this x the rate (0: the rate) */
	double		bw_span_factor;	/* or the channels' span x this (0: not) ... */
	double		bw_min_hz;	/* ... at least this */
	int		uhd_mcr;	/* UHD B2xx: the LO offset only where sdr_uhd_lo_fits() */
	int		rtl_pll;	/* RTL-SDR (R820T): the true centre from librtlsdr's formulas */
} sdr_device_rule_t;

const sdr_device_rule_t *sdr_device_rule(int api, const char *device_args);
/* the usable band each side of the centre (Hz) */
double sdr_usable_half(const sdr_device_rule_t *r, double rate);
/* the analog bandwidth to ask for when none is given, with the LO at the centre (Hz): span is
 * what the channels take (both sides, 0: not known) */
double sdr_device_bandwidth(const sdr_device_rule_t *r, double rate, double span);

/* RTL-SDR (R820T/R820T2, 28.8 MHz): the centre of the stream librtlsdr (2.0.3, also the RTL-SDR
 * Blog build) really sets for the centre frequency asked for (Hz, SoapyRTLSDR takes it as an
 * integer) and the tuner bandwidth (Hz: the one set, or the rate when none): the tuner's LO is
 * the frequency + its IF on the fractional-N PLL grid (878.9 Hz / mix divider), the RTL2832U's
 * DDC takes the IF off in 6.87 Hz steps, truncated. In units of the nominal crystal (the real
 * centre is that x (1 + its error), as the tuner, the DDC and the rate share the crystal).
 * docs/SDR-FRONTENDS.md, "Tuning accuracy". */
double sdr_rtl_centre(double frequency, double bandwidth);

/* The librtlsdr version from the real file name of the library loaded (librtlsdr.so.2.0.3 ->
 * 2, 0, 3); 0 if the name carries none. The quarter step (sdr_rtl_centre()) is measured with
 * 2.0.3: a newer library may correct it itself, so the correction is applied by default only up
 * to that version; unknown counts as newer. */
#define SDR_RTL_VERIFIED_MAJOR	2
#define SDR_RTL_VERIFIED_MINOR	0
#define SDR_RTL_VERIFIED_PATCH	3
int sdr_rtl_lib_version(const char *path, int version[3]);
/* the correction on? setting: --sdr-rtl-correction (-1 not given, 0, 1); version_known and
 * version[]: as above */
int sdr_rtl_correction_on(int setting, int version_known, const int version[3]);
