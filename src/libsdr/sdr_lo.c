/* Where the SDR's local oscillator and its DC go.
 *
 * The programs' channels are made at their DSP rate around 0 Hz; it is the
 * SDR layer that places them and keeps the device's DC (LO leakage, DC
 * offset) off them:
 *  - an LO offset the driver applies (UHD: RF LO at centre + offset, its
 *    DSP moves the signal back): automatic at 0.60 x the SDR rate, the LO
 *    outside the stream where the last halfband takes its leakage down 66
 *    dB; an --sdr-lo-offset given is used as given (0 = none). Not above
 *    the master clock / 4 on a B2xx (decimation 1: the AD9361 output is the
 *    stream, an offset outside it can't be shifted back): the LO in the
 *    middle;
 *  - without one (SoapySDR: only an offset given is handed over, since
 *    only at open is it known whether the device can apply it; an offset
 *    of 0, or one inside the stream) the DC is at the centre of the stream
 *    (or at centre + offset): programs with channels have them placed off
 *    it (sdr.c), a program that takes one band (channels = 0: osmoradio,
 *    tv, dcf77) gets its band shifted above the centre by half its IQ rate
 *    and a guard, the device tuned that much lower - when the band stays in
 *    the device's usable band;
 *  - rpitx makes its carrier itself: no LO, no offset, no shift.
 * The usable band and the analog bandwidth per device: the table below. */

#include <string.h>
#include <stdint.h>
#include <math.h>
#include "sdr_lo.h"

/* the automatic LO offset beyond half the rate, of the SDR rate: the B210's last halfband (hb47)
 * takes the leakage down 66 dB there, landing at +0.40 (0.04 gave 20 dB at +0.46) */
#define LO_AUTO_GUARD	0.10
/* the band's guard off the DC, of the SDR rate */
#define DC_GUARD	0.04
/* the band's signal of its IQ rate, one side (the channelizer's passband) */
#define BAND_HALF	0.4
/* UHD B2xx: the master clock at most (one channel per direction) */
#define UHD_MCR_MAX	61.44e6

double sdr_lo_offset_auto(int sdr_rate)
{
	return -(0.5 + LO_AUTO_GUARD) * sdr_rate;
}

int sdr_uhd_lo_fits(double rate)
{
	return rate * 4.0 <= UHD_MCR_MAX + 0.5;
}

int sdr_lo_offset_applied(double frequency, double offset, double rf, double total)
{
	if (!isfinite(rf) || !isfinite(total))
		return 0;
	return fabs(rf - (frequency + offset)) < 1000.0 && fabs(total - frequency) <= 100.0;
}

void sdr_lo_plan(sdr_lo_plan_t *p, int sdr_rate, int given, double offset, int lo_applies, int no_lo, int band_rate, int lo_fits, double usable_half)
{
	p->lo_offset = 0.0;
	p->lo_outside = 0;
	p->band_shift = 0.0;
	p->band_no_room = 0;
	if (no_lo)
		return;
	if (given)
		p->lo_offset = offset;
	else if (lo_applies && lo_fits)
		p->lo_offset = sdr_lo_offset_auto(sdr_rate);
	p->lo_outside = (lo_applies && fabs(p->lo_offset) >= 0.5 * sdr_rate);
	if (!band_rate || p->lo_outside)
		return;
	/* the DC in the stream (at the centre, or at centre + offset if the
	 * driver applies one inside it): the band above it by half its rate
	 * and a guard */
	{
		double dc = lo_applies ? p->lo_offset : 0.0;
		double shift = dc + 0.5 * band_rate + DC_GUARD * sdr_rate;

		if (fabs(shift) + BAND_HALF * band_rate > usable_half) {
			p->band_no_room = 1;
			return;
		}
		p->band_shift = shift;
	}
}

/* docs/SDR-FRONTENDS.md, "Usable fraction (per side of the centre)" and "Analog bandwidth" */
static const sdr_device_rule_t device_rules[] = {
	/* B200/B210: the FPGA's halfbands (power-of-2 decimation >= 4): flat to +-0.40, 64 dB
	 * alias-free to +-0.417; at decimation 1 the AD9361 FIR, +-0.42. Analog: 1.5 x the rate
	 * with the LO at the centre (flat to 0.1 dB; UHD caps it at the master clock); with the LO
	 * outside, the rate + 2 |offset| (sdr.c) */
	{ "USRP B200/B210 (UHD)", SDR_API_UHD, NULL, 0.40, 0.0, 1.5, 0.0, 0.0, 1, 0 },
	{ "USRP (SoapyUHD)", SDR_API_SOAPY, "uhd", 0.40, 0.0, 1.5, 0.0, 0.0, 1, 0 },
	/* RTL2832U: its FIR runs at 28.8 MHz, flat to +-0.85 MHz at any rate; the tuner picks its
	 * filter from the rate */
	{ "RTL-SDR", SDR_API_SOAPY, "rtlsdr", 0.40, 0.85e6, 0.0, 0.0, 0.0, 0, 1 },
	{ "RTL-SDR (librtlsdr)", SDR_API_RTL, NULL, 0.40, 0.85e6, 0.0, 0.0, 0.0, 0, 1 },
	/* LMS7002M: 75 dB to +-0.30; its LPF at least 1.4 MHz, the span x 1.2 */
	{ "LimeSDR", SDR_API_SOAPY, "lime", 0.30, 0.0, 0.0, 1.2, 1.4e6, 0, 0 },
	/* AD9363: about 59 dB to +-0.40 (to measure) */
	{ "PlutoSDR", SDR_API_SOAPY, "plutosdr", 0.40, 0.0, 0.0, 0.0, 0.0, 0, 0 },
	/* MAX2837: no digital alias filter, the analog one at 0.75 x the rate (the vendor's) */
	{ "HackRF", SDR_API_SOAPY, "hackrf", 0.30, 0.0, 0.75, 0.0, 0.0, 0, 0 },
	{ "Airspy", SDR_API_SOAPY, "airspy", 0.40, 0.0, 0.0, 0.0, 0.0, 0, 0 },
	/* rpitx makes its carrier itself: as before (0.375) */
	{ "rpitx", SDR_API_RPITX, NULL, 0.375, 0.0, 0.0, 0.0, 0.0, 0, 0 },
	/* an IQ file (sdr_file.c): the whole band to the rate's edges (what the recorder's filter left is
	 * the recording's; the outer 10 % noticed) */
	{ "IQ file", SDR_API_FILE, NULL, 0.50, 0.0, 0.0, 0.0, 0.0, 0, 0 },
	{ "unknown device", 0, NULL, 0.35, 0.0, 0.0, 0.0, 0.0, 0, 0 },
};

const sdr_device_rule_t *sdr_device_rule(int api, const char *device_args)
{
	int n = sizeof(device_rules) / sizeof(device_rules[0]), i;

	if (!device_args)
		device_args = "";
	for (i = 0; i < n - 1; i++) {
		if (device_rules[i].api != api)
			continue;
		if (api == SDR_API_SOAPY && !(device_rules[i].soapy_args && strstr(device_args, device_rules[i].soapy_args)))
			continue;
		return &device_rules[i];
	}
	return &device_rules[n - 1];
}

double sdr_usable_half(const sdr_device_rule_t *r, double rate)
{
	double h = r->usable_fraction * rate;

	if (r->usable_max_hz > 0.0 && h > r->usable_max_hz)
		h = r->usable_max_hz;
	return h;
}

/* librtlsdr's r82xx_set_bandwidth(): the IF for a bandwidth */
static const int r82xx_lpf_bw[] = { 1700000, 1600000, 1550000, 1450000, 1200000, 900000, 700000, 550000, 450000, 350000 };
#define R82XX_HP_BW1	350000
#define R82XX_HP_BW2	380000

static uint32_t r82xx_if(int bw)
{
	int real_bw = 0, i, n = sizeof(r82xx_lpf_bw) / sizeof(r82xx_lpf_bw[0]);
	uint32_t int_freq;

	if (bw > 7000000)
		return 4570000;
	if (bw > 6000000)
		return 4570000;
	if (bw > r82xx_lpf_bw[0] + R82XX_HP_BW1 + R82XX_HP_BW2)
		return 3570000;
	int_freq = 2300000;
	if (bw > r82xx_lpf_bw[0] + R82XX_HP_BW1) {
		bw -= R82XX_HP_BW2;
		int_freq += R82XX_HP_BW2;
		real_bw += R82XX_HP_BW2;
	}
	if (bw > r82xx_lpf_bw[0]) {
		bw -= R82XX_HP_BW1;
		int_freq += R82XX_HP_BW1;
		real_bw += R82XX_HP_BW1;
	}
	for (i = 0; i < n; i++) {
		if (bw > r82xx_lpf_bw[i])
			break;
	}
	--i;
	if (i < 0)
		i = 0;	/* librtlsdr would read before the table: not reached for bw > 1.7 MHz */
	real_bw += r82xx_lpf_bw[i];
	int_freq -= real_bw / 2;
	return int_freq;
}

#define RTL_XTAL	28800000ULL

double sdr_rtl_centre(double frequency, double bandwidth)
{
	uint32_t f = (uint32_t)frequency, int_freq = r82xx_if((int)bandwidth);
	uint64_t lo = (uint64_t)f + int_freq, vco_freq, vco_div;
	uint32_t freq_khz = (uint32_t)((lo + 500) / 1000);
	unsigned mix_div = 2;
	double lo_real, if_real;
	int32_t if_reg;

	/* r82xx_set_pll() */
	while (mix_div <= 64) {
		if (freq_khz * mix_div >= 1770000 && freq_khz * mix_div < 3540000)
			break;
		mix_div <<= 1;
	}
	vco_freq = lo * mix_div;
	vco_div = (RTL_XTAL + 65536 * vco_freq) / (2 * RTL_XTAL);
	/* measured, not in the driver: with the SDM on (sdm != 0) the R820T's LO is a quarter of the
	 * SDM's step above 2 xtal (nint + sdm / 65536) / mix_div: +13.7 Hz at mix divider 16 (169 MHz,
	 * against the B210, the tuner's error 0.0805 ppm above its sample clock's), +110 Hz at 2
	 * (950 MHz, GSM and LTE carrier against their frame timing); docs/SDR-CLOCK-CALIBRATION.md E */
	lo_real = 2.0 * (double)RTL_XTAL * ((double)vco_div + ((vco_div % 65536) ? 0.25 : 0.0)) / 65536.0 / mix_div;
	/* rtlsdr_set_if_freq(): a double truncated to an int32 */
	if_reg = (int32_t)(((double)int_freq * (double)(1ULL << 22)) / (double)RTL_XTAL);
	if_real = (double)if_reg * (double)RTL_XTAL / (double)(1ULL << 22);
	return lo_real - if_real;
}

int sdr_rtl_lib_version(const char *path, int version[3])
{
	const char *p, *s;
	int n;

	version[0] = version[1] = version[2] = 0;
	if (!path)
		return 0;
	/* the file name only */
	s = strrchr(path, '/');
	s = s ? s + 1 : path;
	p = strstr(s, "librtlsdr.so.");
	if (!p)
		return 0;
	p += strlen("librtlsdr.so.");
	/* three numbers: the release, not the soname's 0 alone */
	n = 0;
	while (n < 3) {
		if (*p < '0' || *p > '9')
			return 0;
		version[n] = 0;
		while (*p >= '0' && *p <= '9')
			version[n] = version[n] * 10 + (*p++ - '0');
		n++;
		if (n < 3) {
			if (*p != '.')
				return 0;
			p++;
		}
	}
	return 1;
}

int sdr_rtl_correction_on(int setting, int version_known, const int version[3])
{
	static const int verified[3] = { SDR_RTL_VERIFIED_MAJOR, SDR_RTL_VERIFIED_MINOR, SDR_RTL_VERIFIED_PATCH };
	int i;

	if (setting >= 0)
		return setting;
	if (!version_known)
		return 0;
	for (i = 0; i < 3; i++) {
		if (version[i] != verified[i])
			return version[i] < verified[i];
	}
	return 1;
}

double sdr_device_bandwidth(const sdr_device_rule_t *r, double rate, double span)
{
	double bw;

	if (r->bw_span_factor > 0.0) {
		if (span <= 0.0)
			span = 2.0 * sdr_usable_half(r, rate);
		bw = span * r->bw_span_factor;
		return (bw < r->bw_min_hz) ? r->bw_min_hz : bw;
	}
	if (r->bw_fraction > 0.0)
		return r->bw_fraction * rate;
	return rate;
}
