/* test of the LO offset decision (sdr_lo.c): the automatic offset beyond
 * half the SDR rate, the band (channels = 0) off the DC where the driver
 * does not certainly move the LO out of the stream, room checks, rpitx. */

#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include "../libsdr/sdr_lo.h"

static int failures;

static void check(int ok, const char *what)
{
	printf("  %-100s %s\n", what, ok ? "ok" : "FAILED");
	if (!ok)
		failures++;
}

/* the usable band of the stream for the band's room: 75 % of the rate (the old single fraction),
 * unless a case sets another */
static double usable = 0.375;
static int fits = 1;

static void one(const char *what, int rate, int given, double offset, int applies, int no_lo, int band,
		double want_lo, int want_outside, double want_shift, int want_no_room)
{
	sdr_lo_plan_t p;
	char text[256];

	sdr_lo_plan(&p, rate, given, offset, applies, no_lo, band, fits, usable * rate);
	snprintf(text, sizeof(text), "%s: LO %.0f Hz%s, band shift %+.0f Hz%s", what, p.lo_offset, p.lo_outside ? " (outside)" : "",
		 p.band_shift, p.band_no_room ? " (no room)" : "");
	check(fabs(p.lo_offset - want_lo) < 0.5 && p.lo_outside == want_outside && fabs(p.band_shift - want_shift) < 0.5 && p.band_no_room == want_no_room, text);
}

int main(void)
{
	printf("=== LO offset decision ===\n");
	/* the programs' settings of the B210 runs: 1.92 MS/s, UHD (was -1 MHz) */
	/* the automatic offset at -0.60 x the rate (was -0.54: the leakage only 20 dB down) */
	one("NMT / AMPS on UHD 1.92 MS/s (channels)", 1920000, 0, 0, 1, 0, 0, -1152000, 1, 0, 0);
	one("osmoradio on UHD 1.92 MS/s, band 240 k", 1920000, 0, 0, 1, 0, 240000, -1152000, 1, 0, 0);
	one("the backend on UHD 1.92 MS/s (no band)", 1920000, 0, 0, 1, 0, 0, -1152000, 1, 0, 0);
	one("ERMES on UHD 0.96 MS/s", 960000, 0, 0, 1, 0, 0, -576000, 1, 0, 0);
	/* the old -1 MHz given: as before (outside at 1.92 MS/s) */
	one("-1 MHz given on UHD 1.92 MS/s", 1920000, 1, -1e6, 1, 0, 240000, -1e6, 1, 0, 0);
	/* at 5 MS/s the old -1 MHz was inside the stream; automatic is outside */
	one("UHD 5 MS/s (LimeSDR preset rate)", 5000000, 0, 0, 1, 0, 0, -3000000, 1, 0, 0);
	one("-1 MHz given on UHD 5 MS/s, band 480 k: LO inside, band above it", 5000000, 1, -1e6, 1, 0, 480000, -1e6, 0, -1e6 + 240000 + 200000, 0);
	/* UHD above the master clock / 4: no automatic offset, the LO in the middle */
	fits = 0;
	one("UHD 20 MS/s (decimation 1): the LO in the middle (channels)", 20000000, 0, 0, 1, 0, 0, 0, 0, 0, 0);
	one("UHD 20 MS/s, band 2 M: the band off the DC", 20000000, 0, 0, 1, 0, 2000000, 0, 0, 1000000 + 800000, 0);
	one("UHD 20 MS/s, an offset given: as given", 20000000, 1, -12e6, 1, 0, 0, -12e6, 1, 0, 0);
	fits = 1;
	/* SoapySDR: the automatic offset is not handed over (only at open is it known whether
	 * the device applies it, and the filter would not be widened): the band off the DC */
	one("osmoradio on SoapySDR 1.92 MS/s, band 240 k", 1920000, 0, 0, 0, 0, 240000, 0, 0, 120000 + 76800, 0);
	one("osmoradio on SoapySDR 2.4 MS/s (RTL), band 480 k", 2400000, 0, 0, 0, 0, 480000, 0, 0, 240000 + 96000, 0);
	one("SoapySDR 0.96 MS/s, band 480 k: no room", 960000, 0, 0, 0, 0, 480000, 0, 0, 0, 1);
	one("SoapySDR, band = SDR rate: no room", 240000, 0, 0, 0, 0, 240000, 0, 0, 0, 1);
	one("SoapySDR channels: no band shift (placement)", 1920000, 0, 0, 0, 0, 0, 0, 0, 0, 0);
	/* the --limesdr presets: 5 MS/s with 15 MHz given, wide enough (sdr.c: applies) */
	one("--limesdr preset: Soapy 5 MS/s, bandwidth 15 MHz given: the automatic offset applied", 5000000, 0, 0, 1, 0, 0, -3000000, 1, 0, 0);
	/* SoapySDR with an offset given: taken as applied (sdr.c), so outside and the filter widened */
	one("SoapySDR, -1.2 MHz given at 1.92 MS/s: applied, outside", 1920000, 1, -1.2e6, 1, 0, 240000, -1.2e6, 1, 0, 0);
	/* the room by the device's usable band: the LimeSDR's +-0.30 */
	usable = 0.30;
	one("LimeSDR 1.92 MS/s, band 480 k: room at +-0.30", 1920000, 0, 0, 0, 0, 480000, 0, 0, 240000 + 76800, 0);
	one("LimeSDR 1.92 MS/s, band 960 k: no room at +-0.30", 1920000, 0, 0, 0, 0, 960000, 0, 0, 0, 1);
	usable = 0.375;
	/* 0 given: none; a band then off the DC on UHD too */
	one("0 given on UHD, band 240 k", 1920000, 1, 0, 1, 0, 240000, 0, 0, 120000 + 76800, 0);
	/* rpitx: no LO */
	one("rpitx, band", 1920000, 0, 0, 0, 1, 240000, 0, 0, 0, 0);
	one("rpitx, -1 MHz given", 1920000, 1, -1e6, 0, 1, 0, 0, 0, 0, 0);

	printf("=== the device table (docs/SDR-FRONTENDS.md) ===\n");
	{
		const sdr_device_rule_t *r;
		char text[256];

		check(sdr_uhd_lo_fits(15.36e6) && sdr_uhd_lo_fits(1.92e6) && !sdr_uhd_lo_fits(16e6) && !sdr_uhd_lo_fits(20e6),
		      "UHD: the LO offset up to 15.36 MS/s (master clock / 4), not above");
		r = sdr_device_rule(SDR_API_UHD, "type=b200");
		snprintf(text, sizeof(text), "UHD: %s, +-%.0f Hz at 1.92 MS/s, bandwidth %.0f Hz", r->name, sdr_usable_half(r, 1.92e6), sdr_device_bandwidth(r, 1.92e6, 0));
		check(r->uhd_mcr && fabs(sdr_usable_half(r, 1.92e6) - 768000) < 1 && fabs(sdr_device_bandwidth(r, 1.92e6, 0) - 2.88e6) < 1, text);
		r = sdr_device_rule(SDR_API_SOAPY, "driver=rtlsdr");
		snprintf(text, sizeof(text), "%s: +-%.0f Hz at 2.4 MS/s, +-%.0f at 2.048, bandwidth %.0f", r->name, sdr_usable_half(r, 2.4e6), sdr_usable_half(r, 2.048e6), sdr_device_bandwidth(r, 2.4e6, 0));
		check(r->rtl_pll && fabs(sdr_usable_half(r, 2.4e6) - 850000) < 1 && fabs(sdr_usable_half(r, 2.048e6) - 819200) < 1 && sdr_device_bandwidth(r, 2.4e6, 0) == 2.4e6, text);
		r = sdr_device_rule(SDR_API_RTL, "serial=00000001");
		snprintf(text, sizeof(text), "%s: +-%.0f Hz at 2.4 MS/s, the same rule as via Soapy", r->name, sdr_usable_half(r, 2.4e6));
		check(r->api == SDR_API_RTL && r->rtl_pll && fabs(sdr_usable_half(r, 2.4e6) - 850000) < 1 && sdr_device_bandwidth(r, 2.4e6, 0) == 2.4e6, text);
		r = sdr_device_rule(SDR_API_SOAPY, "driver=lime,serial=1");
		snprintf(text, sizeof(text), "%s: +-%.0f Hz at 5 MS/s, bandwidth %.0f for a 200 k span, %.0f for 2 M", r->name, sdr_usable_half(r, 5e6), sdr_device_bandwidth(r, 5e6, 200e3), sdr_device_bandwidth(r, 5e6, 2e6));
		check(fabs(sdr_usable_half(r, 5e6) - 1.5e6) < 1 && sdr_device_bandwidth(r, 5e6, 200e3) == 1.4e6 && fabs(sdr_device_bandwidth(r, 5e6, 2e6) - 2.4e6) < 1, text);
		r = sdr_device_rule(SDR_API_SOAPY, "driver=hackrf");
		snprintf(text, sizeof(text), "%s: +-%.0f Hz at 8 MS/s, bandwidth %.0f", r->name, sdr_usable_half(r, 8e6), sdr_device_bandwidth(r, 8e6, 0));
		check(fabs(sdr_usable_half(r, 8e6) - 2.4e6) < 1 && sdr_device_bandwidth(r, 8e6, 0) == 6e6, text);
		r = sdr_device_rule(SDR_API_SOAPY, "driver=plutosdr");
		check(r->usable_fraction == 0.40, "PlutoSDR: +-0.40");
		r = sdr_device_rule(SDR_API_SOAPY, "driver=airspy");
		check(r->usable_fraction == 0.40, "Airspy: +-0.40");
		r = sdr_device_rule(SDR_API_SOAPY, "driver=uhd,type=b200");
		check(r->usable_fraction == 0.40 && r->uhd_mcr, "a B210 via SoapyUHD: +-0.40, the master clock rule");
		r = sdr_device_rule(SDR_API_SOAPY, "driver=bladerf");
		snprintf(text, sizeof(text), "unknown (bladerf): %s +-%.2f, bandwidth = the rate", r->name, r->usable_fraction);
		check(r->usable_fraction == 0.35 && sdr_device_bandwidth(r, 4e6, 0) == 4e6, text);
		r = sdr_device_rule(SDR_API_SOAPY, NULL);
		check(r->usable_fraction == 0.35, "Soapy without args: unknown, +-0.35");
		r = sdr_device_rule(SDR_API_RPITX, NULL);
		check(r->usable_fraction == 0.375, "rpitx: +-0.375 as before");
	}

	printf("=== the RTL-SDR's real centre (R820T, librtlsdr 2.0.3) ===\n");
	{
		double f, err, worst2 = 0, worst4 = 0, bw, sum2 = 0, sum4 = 0;
		char text[256];
		int bad = 0, n2 = 0, n4 = 0;

		/* the PLL step: 878.9 Hz / mix divider (2 above 885 MHz of LO, 4 from 442 MHz); half of
		 * it either side of the measured quarter step above, plus the DDC's 6.87 Hz step
		 * (truncated) at most */
		for (bw = 2.048e6; bw <= 2.41e6; bw += 0.352e6) {
			for (f = 450e6; f < 1700e6; f += 123457.0) {
				err = sdr_rtl_centre(f, bw) - (double)(uint32_t)f;
				if (f + 2.5e6 > 885e6) {
					if (fabs(err) > worst2)
						worst2 = fabs(err);
					sum2 += err;
					n2++;
				}
				if (f + 2.5e6 < 880e6) {
					if (fabs(err) > worst4)
						worst4 = fabs(err);
					sum4 += err;
					n4++;
				}
				if (f + 2.5e6 < 1770e6 && fabs(err) > 0.75 * ((f + 2.5e6 > 885e6) ? 439.5 : 219.7) + 7.0)
					bad++;
			}
		}
		snprintf(text, sizeof(text), "the error at most %.1f Hz (LO 885..1770 MHz, step 439.5) and %.1f Hz (442..885, step 219.7)", worst2, worst4);
		check(!bad && worst2 > 300 && worst2 <= 329.6 + 7 && worst4 <= 164.8 + 7 && worst4 > 140, text);
		/* on average a quarter step above (the grid's rounding averages out; the DDC truncates
		 * by 3.4 Hz on average, the stream's centre lands that much higher) */
		snprintf(text, sizeof(text), "the mean error %+.1f Hz (quarter step 109.9) and %+.1f Hz (54.9)", sum2 / n2, sum4 / n4);
		check(fabs(sum2 / n2 - 109.9 - 3.4) < 10 && fabs(sum4 / n4 - 54.9 - 3.4) < 6, text);
		/* the same frequency gives the same centre; a step of the PLL grid moves it by one */
		err = sdr_rtl_centre(950e6, 2.4e6) - 950e6;
		snprintf(text, sizeof(text), "950 MHz at 2.4 MS/s: the centre %+.2f Hz off", err);
		check(fabs(err - 152.6) < 0.1, text);
	}
	printf("=== the RTL correction by the librtlsdr version (verified with 2.0.3) ===\n");
	{
		static const struct { const char *path; int known, v0, v1, v2; } names[] = {
			{ "/usr/lib/x86_64-linux-gnu/librtlsdr.so.2.0.3", 1, 2, 0, 3 },
			{ "/usr/local/lib/librtlsdr.so.2.0.10", 1, 2, 0, 10 },
			{ "librtlsdr.so.2.1.0", 1, 2, 1, 0 },
			{ "/usr/lib/librtlsdr.so.0", 0, 0, 0, 0 },	/* the soname only: unknown */
			{ "/usr/lib/librtlsdr.so.0.6", 0, 0, 0, 0 },
			{ "/opt/x/librtlsdr.so.2.0.3/libfoo.so", 0, 0, 0, 0 },	/* not the file name */
			{ NULL, 0, 0, 0, 0 },
		};
		static const struct { int setting, known, v0, v1, v2, on; const char *what; } cases[] = {
			{ -1, 1, 2, 0, 3, 1, "2.0.3, not given: on" },
			{ -1, 1, 2, 0, 2, 1, "2.0.2, not given: on" },
			{ -1, 1, 2, 0, 4, 0, "2.0.4, not given: off (newer)" },
			{ -1, 1, 2, 1, 0, 0, "2.1.0, not given: off" },
			{ -1, 1, 3, 0, 0, 0, "3.0.0, not given: off" },
			{ -1, 0, 0, 0, 0, 0, "unknown, not given: off" },
			{ 1, 0, 0, 0, 0, 1, "unknown, --sdr-rtl-correction 1: on" },
			{ 1, 1, 2, 1, 0, 1, "2.1.0, --sdr-rtl-correction 1: on" },
			{ 0, 1, 2, 0, 3, 0, "2.0.3, --sdr-rtl-correction 0: off" },
		};
		char text[256];
		int v[3], k, i;

		for (i = 0; names[i].path; i++) {
			k =sdr_rtl_lib_version(names[i].path, v);
			snprintf(text, sizeof(text), "%s: %s %d.%d.%d", names[i].path, k ? "version" : "unknown", v[0], v[1], v[2]);
			check(k == names[i].known && (!k || (v[0] == names[i].v0 && v[1] == names[i].v1 && v[2] == names[i].v2)), text);
		}
		k = sdr_rtl_lib_version(NULL, v);
		check(!k, "no path: unknown");
		for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); i++) {
			v[0] = cases[i].v0;
			v[1] = cases[i].v1;
			v[2] = cases[i].v2;
			check(sdr_rtl_correction_on(cases[i].setting, cases[i].known, v) == cases[i].on, cases[i].what);
		}
	}
	printf("\n=== a SoapySDR driver's LO offset read back (docs/SOAPY-DRIVERS.md) ===\n");
	{
		double f = 938.8e6, off = -1.15e6;

		check(sdr_lo_offset_applied(f, off, f + off, f), "UHD: RF at f+off, the DSP back to f: applied");
		check(!sdr_lo_offset_applied(f, off, f, f), "LMS7 / LimeNG: OFFSET dropped, RF at f: not applied");
		check(!sdr_lo_offset_applied(f, off, f + off, f + off), "Pluto / bladeRF / HackRF: the LO moved, nothing compensates: not applied");
		check(!sdr_lo_offset_applied(f, off, f + off, f + off + 0.01), "XTRX: BB read back as a fraction, the total at f+off: not applied");
		check(!sdr_lo_offset_applied(f, off, NAN, f), "a getter that throws (NAN): not applied");
		check(sdr_lo_offset_applied(f, off, f + off + 500.0, f + 50.0), "within the tolerances (RF 1 kHz, total 100 Hz): applied");
	}

	printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
	return failures ? 1 : 0;
}
