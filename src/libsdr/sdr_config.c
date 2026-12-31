/* Config for SDR
 *
 * (C) 2017 by Andreas Eversberg <jolly@eversberg.eu>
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

enum paging_signal;

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <errno.h>
#include <math.h>
#include <dirent.h>
#include "../libsample/sample.h"
#include "../liboptions/options.h"
#include "../liblogging/logging.h"
#include "sdr_lo.h"
#include "sdr.h"
#include "sdr_config.h"
#include "sdr_priority.h"
#ifdef HAVE_SOAPY
#include "soapy.h"
#include <SoapySDR/Constants.h>
#endif
#ifdef HAVE_UHD
#include "uhd.h"
#endif
#ifdef HAVE_RTLSDR
#include "rtl.h"
#endif
#include "rpitx.h"
#include "sdr_file.h"
#include "../libwave/wave.h"

static int got_init = 0;
static char **rx_file_source;	/* where the names are from (config file, command line) */
extern int use_sdr;
sdr_config_t *sdr_config = NULL;

/* the LO offset: as given (--sdr-lo-offset, also 0 = none), else
 * automatic (sdr_lo.c: where the driver applies one, just beyond half the
 * SDR rate; the SDR layer keeps the DC off the channels / the band) */
void sdr_config_init(void)
{
	sdr_config = calloc(1, sizeof(*sdr_config));
	memset(sdr_config, 0, sizeof(*sdr_config));
	sdr_config->device_args = "";
	sdr_config->stream_args = "";
	sdr_config->tune_args = "";
	sdr_config->timestamps = 1;
	sdr_config->rpitx_ratio = RPITX_DEFAULT_RATIO;
	sdr_config->rpitx_drive = RPITX_DEFAULT_DRIVE;
	sdr_config->rpitx_keying = 1;
	sdr_config->rtl_correction = -1;	/* not given: by the librtlsdr version */
	sdr_config->filter_bank = -1;
	sdr_config->iq_status = 1;
	sdr_config->ppm_accuracy = -1.0;	/* not given: SDR_PPM_ACCURACY_DEFAULT (sdr.c) */

	got_init = 1;
}

void sdr_config_print_help(void)
{
	printf("\nSDR options:\n");
	/*      -                                                                             - */
#ifdef HAVE_UHD
	printf("    --sdr-uhd\n");
	printf("        Force UHD driver\n");
#endif
#ifdef HAVE_SOAPY
	printf("    --sdr-soapy\n");
	printf("        Force SoapySDR driver\n");
#endif
#ifdef HAVE_RPITX
	printf("    --sdr-rpitx\n");
	printf("        Force rpitx driver (Raspberry Pi GPIO TX, TX-only)\n");
#endif
	printf("    --sdr-channel <channel #>\n");
	printf("        Give channel number for multi channel SDR device (default = %d)\n", sdr_config->channel);
	printf("    --sdr-device-args <args>\n");
	printf("    --sdr-stream-args <args>\n");
	printf("    --sdr-tune-args <args>\n");
	printf("        Optional SDR device arguments, separated by comma\n");
	printf("        e.g. --sdr-device-args <key>=<value>[,<key>=<value>[,...]]\n");
	printf("    --sdr-samplerate <samplerate>\n");
	printf("        Sample rate to use with SDR. By default it equals the regular sample\n");
	printf("        rate.\n");
	printf("    --sdr-lo-offset <Hz>\n");
	printf("        Give frequency offset in Hz to move the local oscillator away from the\n");
	printf("        target frequency, 0 = none. (default: automatic - where the driver\n");
	printf("        applies one, just beyond half the sample rate, so the LO is outside\n");
	printf("        the received / sent band; the channels are kept off the DC anyway)\n");
	printf("    --sdr-bandwidth <bandwidth>\n");
	printf("        Give IF filter bandwidth to use. If not, sample rate is used.\n");
	printf("    --sdr-rx-antenna <name>\n");
	printf("        SDR device's RX antenna name, use 'list' to get a list\n");
	printf("    --sdr-tx-antenna <name>\n");
	printf("        SDR device's TX antenna name, use 'list' to get a list\n");
	printf("    --sdr-clock-source <name>\n");
	printf("        SDR device's clock sourc name, use 'list' to get a list\n");
	printf("    --sdr-rx-gain <gain>\n");
	printf("        SDR device's RX gain in dB (default = %.1f)\n", sdr_config->rx_gain);
	printf("    --sdr-tx-gain <gain>\n");
	printf("        SDR device's TX gain in dB (default = %.1f)\n", sdr_config->tx_gain);
	printf("    --write-iq-rx-wave <file>\n");
	printf("        Record what the device receives (IQ at the SDR rate), with its centre\n");
	printf("        frequency and start time: WAV (auxi), .sdriq or SigMF by the name;\n");
	printf("        --sdr-rx-file reads it back. (Not FLAC: it is for audio.)\n");
	printf("    --write-iq-tx-wave <file>\n");
	printf("        Record what the device sends, the same way. (To send a file:\n");
	printf("        osmoconvert -i <file> -o sdr.)\n");
	printf("    --sdr-rx-file <file>\n");
	printf("        An IQ recording is the RX device (no SDR): WAV/RF64 (auxi), SDRangel\n");
	printf("        .sdriq, SigMF, or raw samples (--sdr-file-format). More than once, a\n");
	printf("        glob in quotes, a .m3u or @<file>: a list, read without gaps (each with\n");
	printf("        the same rate and centre). Its centre frequency is the device's: from\n");
	printf("        the file (auxi, .sdriq, SigMF), else from its name (SDR#, HDSDR, SDR++,\n");
	printf("        GQRX), else --sdr-file-centre; none: an error. The channels are offsets\n");
	printf("        from it, anywhere in the file's band (centre +- rate / 2). The rate is\n");
	printf("        the file's. --sdr-ppm: the recorder's crystal error (not corrected when\n");
	printf("        it recorded): the centre scaled by it. At the end the program stops\n");
	printf("        (exit 0), the last samples decoded. Without a TX device nothing is\n");
	printf("        sent (RX only); a live TX device with it: --sdr-tx-uhd, --sdr-tx-soapy,\n");
	printf("        --sdr-tx-rpitx (its rate:\n");
	printf("        --sdr-tx-samplerate, else --sdr-samplerate, else the DSP rate).\n");
	printf("    --sdr-tx-file <file>\n");
	printf("        An IQ file is the TX device: every channel at its offset, their sum\n");
	printf("        (scaled so it does not clip) with its centre frequency and start time:\n");
	printf("        WAV 16 bit with auxi (--sdr-file-format cf32: float), .sdriq, SigMF\n");
	printf("        (.sigmf-data), or raw by the extension (.cs16, .cf32, .cu8 ...). The\n");
	printf("        rate: the RX file's, else --sdr-samplerate, else the DSP rate. Without an\n");
	printf("        RX device nothing is received (TX only); a live RX device with it:\n");
	printf("        --sdr-rx-uhd, --sdr-rx-soapy, --sdr-rx-rtl. A file to transmit on a\n");
	printf("        live device: osmoconvert -i <file> -o sdr.\n");
	printf("    --sdr-file-centre <Hz>\n");
	printf("        The IQ file's centre frequency; wins over the file's (logged).\n");
	printf("    --sdr-file-format <type>\n");
	printf("        Raw IQ samples of this type: cu8, cs8, cs16, cs16be, cs24, cs32, cf32,\n");
	printf("        cf64 ... (their rate: --sdr-samplerate; a GQRX name gives both).\n");
	printf("    --sdr-file-pace real | fast\n");
	printf("        real: the samples at their rate, as from a device; fast: as fast as\n");
	printf("        the channels take them, the program's clock follows the samples (from\n");
	printf("        the file's start time). (default = real)\n");
	printf("    --sdr-file-loop\n");
	printf("        At the end the file (or list) again, without a gap.\n");
	printf("    --sdr-file-seconds <time>\n");
	printf("        Only this much of the RX file (seconds, or with s, m, h); a TX file\n");
	printf("        without an RX file: this much is written, then the program stops.\n");
	printf("    --sdr-swap-links\n");
	printf("        Swap RX and TX frequencies for loopback tests over the air.\n");
	printf("    --sdr-timestamps 1 | 0\n");
	printf("        Use TX timestamps on UHD device. (default = %d)\n", sdr_config->timestamps);
	printf("\nSplit device options (mutually exclusive with unified options above):\n");
	printf("    --sdr-tx-device-args <args>\n");
	printf("        TX SDR device arguments (enables split mode)\n");
	printf("    --sdr-tx-samplerate <rate>\n");
	printf("        TX sample rate\n");
	printf("    --sdr-tx-bandwidth <Hz>\n");
	printf("        TX IF bandwidth, also with one device for both directions\n");
	printf("    --sdr-tx-lo-offset <Hz>\n");
	printf("        TX LO frequency offset (default: automatic, as --sdr-lo-offset)\n");
	printf("    --sdr-rx-device-args <args>\n");
	printf("        RX SDR device arguments (enables split mode)\n");
	printf("    --sdr-rx-samplerate <rate>\n");
	printf("        RX sample rate\n");
	printf("    --sdr-rx-bandwidth <Hz>\n");
	printf("        RX IF bandwidth, also with one device for both directions\n");
	printf("    --sdr-rx-lo-offset <Hz>\n");
	printf("        RX LO frequency offset (default: automatic, as --sdr-lo-offset)\n");
	printf("\n  Mode options:\n");
	printf("    --sdr-tx-only\n");
	printf("        TX-only mode (no RX device needed)\n");
	printf("    --sdr-rx-only\n");
	printf("        RX-only mode (no TX device needed)\n");
	printf("    --sdr-filter-bank auto | on | off\n");
	printf("        How the channels are taken from / put into the SDR stream: a\n");
	printf("        polyphase FFT filter bank shared by all channels (cost does not grow\n");
	printf("        with the number of channels) or a channelizer per channel. 'auto'\n");
	printf("        uses the bank for two or more channels when the rates fit it.\n");
	printf("        (default = auto)\n");
	printf("    --sdr-iq-status on | off\n");
	printf("        IQ level, peak and clipping counters over every SDR sample (the\n");
	printf("        status). They cost ~4 %% of a core at 10 MS/s on a PC, more on a\n");
	printf("        small board. (default = on)\n");
	printf("    --sdr-rx-channel-filter auto | iir | linear | linear:<pass>,<stop>\n");
	printf("        The FM channels' filter before the demodulator. auto: by the channel's\n");
	printf("        type from the program: linear phase where measured better (voice at\n");
	printf("        Carson, data channels without AFC as wide as the data and the offset\n");
	printf("        their carrier may have), else libfm's IIR at half the Carson bandwidth\n");
	printf("        (pagers too). iir / linear: that one on every channel. linear:<pass>,\n");
	printf("        <stop>: fixed edges, factors of half the bandwidth (measurements).\n");
	printf("        Pagers with a neighbour channel 12.5 kHz away: use linear (it holds a\n");
	printf("        neighbour 20 dB stronger, the IIR not 10 dB; costs ~1 dB of sensitivity\n");
	printf("        and ~20 %% more CPU).\n");
	printf("        (default = auto)\n");
	printf("    --sdr-rx-tolerance <Hz> | <ppm>ppm\n");
	printf("        The frequency error a phone's carrier may have (its standard): a data\n");
	printf("        channel's linear filter passes it. (default = the program's, see the log)\n");
	printf("    --sdr-ppm-accuracy <ppm>\n");
	printf("        How exact our own frequency is: a data channel's linear filter passes\n");
	printf("        that too. (default = 5.0, with or without --sdr-ppm: calibration sets\n");
	printf("        the tuning, not the tolerances; then measured from the bursts received,\n");
	printf("        see the log)\n");
	printf("    --sdr-realtime rt | nice | off\n");
	printf("        The priority of the threads on the radio path of a run that transmits\n");
	printf("        (the main loop making the TX samples, TX/RX streaming, the device\n");
	printf("        driver's), so other load on the PC does not delay the TX feed (an\n");
	printf("        RX-only run stays normal): rt = real-time SCHED_FIFO if the process may,\n");
	printf("        else nice -10 if it may, else normal; nice = only that; off = normal.\n");
	printf("        Checked and logged at the start, with how to allow it: the group usrp\n");
	printf("        (sudo groupadd usrp; sudo usermod -aG usrp $USER; log in again: UHD's\n");
	printf("        /etc/security/limits.d/uhd.conf grants it rtprio 99), or sudo setcap\n");
	printf("        cap_sys_nice+ep <program> after each build. Why: docs/SDR-BACKEND.md,\n");
	printf("        Real-time priority. (default = rt)\n");
	printf("    --sdr-backend <socket>\n");
	printf("        Do not open a device: register the channels on an SDR backend that\n");
	printf("        owns the radio (docs/SDR-BACKEND.md). '@name' is an abstract socket.\n");
	printf("\n  Per-device overrides (split mode only):\n");
	printf("    --sdr-tx-channel <channel #>\n");
	printf("        TX device channel number\n");
	printf("    --sdr-rx-channel <channel #>\n");
	printf("        RX device channel number\n");
	printf("    --sdr-tx-stream-args <args>\n");
	printf("        TX device stream arguments\n");
	printf("    --sdr-rx-stream-args <args>\n");
	printf("        RX device stream arguments\n");
	printf("    --sdr-tx-tune-args <args>\n");
	printf("        TX device tune arguments\n");
	printf("    --sdr-rx-tune-args <args>\n");
	printf("        RX device tune arguments\n");
	printf("    --sdr-tx-clock-source <name>\n");
	printf("        TX device clock source\n");
	printf("    --sdr-rx-clock-source <name>\n");
	printf("        RX device clock source\n");
	printf("\n  Per-device driver selection (split mode only):\n");
#ifdef HAVE_UHD
	printf("    --sdr-tx-uhd\n");
	printf("        Use UHD driver for TX device\n");
	printf("    --sdr-rx-uhd\n");
	printf("        Use UHD driver for RX device\n");
#endif
#ifdef HAVE_SOAPY
	printf("    --sdr-tx-soapy\n");
	printf("        Use SoapySDR driver for TX device\n");
	printf("    --sdr-rx-soapy\n");
	printf("        Use SoapySDR driver for RX device\n");
#endif
#ifdef HAVE_RPITX
	printf("    --sdr-tx-rpitx\n");
	printf("        Use rpitx driver for TX device (Raspberry Pi GPIO, TX-only)\n");
	printf("    rpitx notes:\n");
	printf("        --sdr-tx-gain is not used (see --sdr-rpitx-drive).\n");
	printf("        Sample rate 10000..250000 S/s (192000 measured best for two channels).\n");
	printf("        One or two FM channels (two are experimental). AM channels only get\n");
	printf("        the carrier keyed.\n");
	printf("    --sdr-rpitx-ratio <ratio>\n");
	printf("        With two channels, the level of the second one relative to the first\n");
	printf("        one, 0.2 .. 0.8. Give first the channel that stays on (control\n");
	printf("        channel), second the one that is keyed on and off (traffic/voice):\n");
	printf("        when the first one keys off, the second one gets a short glitch.\n");
	printf("        (default = %.2f)\n", sdr_config->rpitx_ratio);
	printf("    --sdr-rpitx-drive <0..7>\n");
	printf("        GPIO4 drive level, 0 = 2 mA .. 7 = 16 mA. Less for a receiver next\n");
	printf("        to the Pi; the pin still switches fully, so it is a coarse step\n");
	printf("        (measured: 0 = -16 dB, 1 = -10 dB relative to 7).\n");
	printf("        (default = %d)\n", sdr_config->rpitx_drive);
	printf("    --sdr-rpitx-keying 1 | 0\n");
	printf("        1: the carrier is keyed on and off by the IQ level. 0: once on, the\n");
	printf("        carrier stays on; where the IQ level is low (a burst's ramp, a guard\n");
	printf("        period) the frequency is held. For a carrier that never stops (a GSM\n");
	printf("        BCCH carrier).\n");
	printf("        (default = %d)\n", sdr_config->rpitx_keying);
#endif
#ifdef HAVE_RTLSDR
	printf("    --sdr-rx-rtl\n");
	printf("        Use an RTL-SDR (RTL2832U) straight on librtlsdr for the RX device, RX\n");
	printf("        only (loaded at run time: librtlsdr.so.0). Alone it is an RX-only SDR;\n");
	printf("        with a TX device (--sdr-tx-uhd, --sdr-tx-rpitx, ...) the split pair.\n");
	printf("        --sdr-rx-device-args index=<n> or serial=<serial> (default: the first),\n");
	printf("        --sdr-rx-gain <dB> (not given or 0: the tuner's automatic gain); the\n");
	printf("        rate and bandwidth as for every device. Via SoapySDR it works too\n");
	printf("        (--sdr-rx-soapy, driver=rtlsdr), with more CPU.\n");
	printf("    --sdr-rtl-buffer <ms>\n");
	printf("        The length of one USB transfer, in ms of samples. Shorter: less\n");
	printf("        latency (a program that answers in time, a transceiver), more\n");
	printf("        transfers. (default: 131072 samples, as SoapyRTLSDR)\n");
	printf("    --sdr-rtl-bias-tee 0 | 1\n");
	printf("        5 V DC on the antenna port (bias tee) for an active antenna or LNA.\n");
	printf("        WARNING: never into a TX output, a loopback cable, an attenuator or a\n");
	printf("        DC-coupled input: measure 0 V on the port before cabling it to another\n");
	printf("        device. (default = 0: off, switched off at every open)\n");
	printf("    --sdr-rtl-direct-sampling 0 | 1 | 2\n");
	printf("        HF below 28.8 MHz on the RTL2832U's ADC directly (1: I, 2: Q branch),\n");
	printf("        for sticks with that mod (the RTL-SDR Blog V3 uses 2); the tuner is off,\n");
	printf("        no centre correction. Not for the Blog V4 (it upconverts HF itself).\n");
	printf("        (default = 0)\n");
#endif
#if defined(HAVE_RTLSDR) || defined(HAVE_SOAPY)
	printf("    --sdr-rtl-correction 0 | 1\n");
	printf("        RTL-SDR (R820T, R828D on the RTL-SDR Blog V4, osmocom librtlsdr 2.0.2+):\n");
	printf("        move the stream back by what its centre is off the frequency asked for\n");
	printf("        (the tuner's PLL grid, up to 330 Hz at 900 MHz; docs/SDR-CLOCK-\n");
	printf("        CALIBRATION.md E); --sdr-rx-rtl and SoapySDR alike. Other tuners and\n");
	printf("        libraries are left as they are. Not given: on with librtlsdr up to\n");
	printf("        2.0.3 (the version it was verified with), off with a newer or unknown\n");
	printf("        one (it may correct the offset itself; check with recalibrate,\n");
	printf("        carrier against frame timing). 1 forces it on with any version.\n");
#endif
	printf("\nUpconverter options:\n");
	printf("    --sdr-upconverter <Hz>\n");
	printf("        Upconverter offset (Hz) for both TX and RX. Can be positive or negative.\n");
	printf("        SDR tunes to (target + offset). E.g., 125000000 for Ham-It-Up.\n");
	printf("    --sdr-tx-upconverter <Hz>\n");
	printf("        TX-specific upconverter offset (Hz).\n");
	printf("    --sdr-rx-upconverter <Hz>\n");
	printf("        RX-specific upconverter offset (Hz).\n");
	printf("\nFrequency correction:\n");
	printf("    --sdr-ppm <correction>\n");
	printf("        Error of the crystal oscillator in PPM (parts per million): positive\n");
	printf("        when it is slow (the frequencies asked for are raised by as much),\n");
	printf("        negative when it is fast; the value recalibrate prints. The carrier\n");
	printf("        only, not the sample rate. Applies to both TX and RX, or unified device.\n");
	printf("    --sdr-tx-ppm <correction>\n");
	printf("        PPM correction for TX device (split mode only).\n");
	printf("    --sdr-rx-ppm <correction>\n");
	printf("        PPM correction for RX device (split mode only).\n");
	printf("    Calibration store: without these, a device's newest stored measurement\n");
	printf("    (recalibrate stores them) is shown with its age and the option that\n");
	printf("    gives it; it is the correction only with --sdr-calibration-apply (the\n");
	printf("    tuning only). One file per device in ~/.config/osmocom/calibration/\n");
	printf("    (under sudo the user's; $OSMOCOM_CALIBRATION_DIR), named by its serial,\n");
	printf("    or its USB port when the serial is not unique.\n");
	printf("    --sdr-no-calibration\n");
	printf("        Do not read the calibration store.\n");
	printf("    --sdr-calibration-apply\n");
	printf("        Use the stored correction. Without it, it is only shown, with the\n");
	printf("        option that gives it (a stored value may be stale, or measured\n");
	printf("        against another of our own devices).\n");
	printf("    --sdr-calibration-id <name>\n");
	printf("        The device's name in the store, instead of its serial (one device;\n");
	printf("        not with split TX / RX devices).\n");
	printf("\nClock monitor (UHD: the device clock against the PC's and NTP's UTC):\n");
	printf("    --sdr-clock-trim off | dry | on\n");
	printf("        Steer the TX carrier by the drift against NTP's UTC, very slowly: steps of\n");
	printf("        at most 0.1 ppm, after 30 min or more of NTP synchronised and only when the\n");
	printf("        error is well beyond its uncertainty. dry: log what it would do. The\n");
	printf("        carrier only (as --sdr-ppm), not the symbol rate. (default off)\n");
	printf("    --sdr-clock-log <file>\n");
	printf("        Append the monitor's points (every 10 s) to this file, for analysis.\n");
	printf("    The clock status on demand: SIGUSR1 (kill -USR1 <pid>); also at the end.\n");
	printf("    NTP's error: the kernel's estimate (chrony, ntpd), or for systemd-timesyncd\n");
	printf("    the bound of its last exchange (timedatectl, read at the start and every\n");
	printf("    10 min); none: NOT synchronised, no drift against UTC, no trim, no re-lock.\n");
}

void sdr_config_print_hotkeys(void)
{
	printf("Press 'q' key to toggle display of RX I/Q vector.\n");
	printf("Press 's' key to toggle display of RX spectrum.\n");
	printf("Press 'b' key to remove DC level.\n");
}

#define	OPT_SDR_UHD		1500
#define	OPT_SDR_SOAPY		1501
#define	OPT_SDR_CHANNEL		1502
#define	OPT_SDR_DEVICE_ARGS	1503
#define	OPT_SDR_STREAM_ARGS	1504
#define	OPT_SDR_TUNE_ARGS	1505
#define	OPT_SDR_RX_ANTENNA	1506
#define	OPT_SDR_TX_ANTENNA	1507
#define	OPT_SDR_CLOCK_SOURCE	1508
#define	OPT_SDR_RX_GAIN		1509
#define	OPT_SDR_TX_GAIN		1510
#define	OPT_SDR_SAMPLERATE	1511
#define	OPT_SDR_LO_OFFSET	1512
#define	OPT_SDR_BANDWIDTH	1513
#define	OPT_WRITE_IQ_RX_WAVE	1514
#define	OPT_WRITE_IQ_TX_WAVE	1515
#define	OPT_SDR_SWAP_LINKS	1518
#define	OPT_SDR_TIMESTAMPS	1519
/* Split device options */
#define	OPT_SDR_TX_DEVICE	1520
#define	OPT_SDR_TX_SAMPLERATE	1521
#define	OPT_SDR_TX_BANDWIDTH	1522
#define	OPT_SDR_TX_LO_OFFSET	1523
#define	OPT_SDR_RX_DEVICE	1524
#define	OPT_SDR_RX_SAMPLERATE	1525
#define	OPT_SDR_RX_BANDWIDTH	1526
#define	OPT_SDR_RX_LO_OFFSET	1527
/* Upconverter options */
#define	OPT_SDR_UPCONVERTER	1528
#define	OPT_SDR_TX_UPCONVERTER	1529
#define	OPT_SDR_RX_UPCONVERTER	1530
/* TX/RX mode and per-device override options */
#define	OPT_SDR_TX_ONLY		1531
#define	OPT_SDR_RX_ONLY		1532
#define	OPT_SDR_TX_CHANNEL	1533
#define	OPT_SDR_RX_CHANNEL	1534
#define	OPT_SDR_TX_STREAM_ARGS	1535
#define	OPT_SDR_RX_STREAM_ARGS	1536
#define	OPT_SDR_TX_TUNE_ARGS	1537
#define	OPT_SDR_RX_TUNE_ARGS	1538
#define	OPT_SDR_TX_CLOCK_SOURCE	1539
#define	OPT_SDR_RX_CLOCK_SOURCE	1540
#define	OPT_SDR_TX_UHD		1541
#define	OPT_SDR_TX_SOAPY	1542
#define	OPT_SDR_RX_UHD		1543
#define	OPT_SDR_RX_SOAPY	1544
#ifdef HAVE_RPITX
#define	OPT_SDR_RPITX		1545
#define	OPT_SDR_TX_RPITX	1546
#endif
/* PPM frequency correction */
#define	OPT_SDR_PPM		1547
#define	OPT_SDR_TX_PPM		1548
#define	OPT_SDR_RX_PPM		1549
#ifdef HAVE_RPITX
#define	OPT_SDR_RPITX_RATIO	1550
#define	OPT_SDR_RPITX_DRIVE	1571
#endif
#define	OPT_SDR_FILTER_BANK	1551
#define	OPT_SDR_BACKEND		1552
#define	OPT_SDR_IQ_STATUS	1553
#define	OPT_SDR_CLOCK_TRIM	1554
#define	OPT_SDR_CLOCK_LOG	1555
#define	OPT_SDR_RX_RTL		1556
#define	OPT_SDR_RTL_CORRECTION	1557
#define	OPT_SDR_RTL_BIAS_TEE	1558
#define	OPT_SDR_RTL_DIRECT_SAMPLING 1559
#define	OPT_SDR_REALTIME	1560
#define	OPT_SDR_RX_FILE		1561
#define	OPT_SDR_FILE_CENTRE	1562
#define	OPT_SDR_FILE_FORMAT	1563
#define	OPT_SDR_FILE_PACE	1564
#define	OPT_SDR_FILE_LOOP	1565
#define	OPT_SDR_FILE_SECONDS	1566
#define	OPT_SDR_TX_FILE		1567
#define	OPT_SDR_RX_CHAN_FILTER	1568
#define	OPT_SDR_RX_TOLERANCE	1569
#define	OPT_SDR_PPM_ACCURACY	1570
#define	OPT_SDR_NO_CALIBRATION	1572
#define	OPT_SDR_CALIBRATION_ID	1573
#define	OPT_SDR_RPITX_KEYING	1574
#define	OPT_SDR_RTL_BUFFER	1575
#define	OPT_SDR_CALIBRATION_APPLY 1576

void sdr_config_add_options(void)
{
	/* a backend's options only where it is built in */
#ifdef HAVE_UHD
	option_add(OPT_SDR_UHD, "sdr-uhd", 0);
#endif
#ifdef HAVE_SOAPY
	option_add(OPT_SDR_SOAPY, "sdr-soapy", 0);
#endif
#ifdef HAVE_RPITX
	option_add(OPT_SDR_RPITX, "sdr-rpitx", 0);
#endif
	option_add(OPT_SDR_CHANNEL, "sdr-channel", 1);
	option_add(OPT_SDR_DEVICE_ARGS, "sdr-device-args", 1);
	option_add(OPT_SDR_STREAM_ARGS, "sdr-stream-args", 1);
	option_add(OPT_SDR_TUNE_ARGS, "sdr-tune-args", 1);
	option_add(OPT_SDR_SAMPLERATE, "sdr-samplerate", 1);
	option_add(OPT_SDR_LO_OFFSET, "sdr-lo-offset", 1);
	option_add(OPT_SDR_BANDWIDTH, "sdr-bandwidth", 1);
	option_add(OPT_SDR_RX_ANTENNA, "sdr-rx-antenna", 1);
	option_add(OPT_SDR_TX_ANTENNA, "sdr-tx-antenna", 1);
	option_add(OPT_SDR_CLOCK_SOURCE, "sdr-clock-source", 1);
	option_add(OPT_SDR_RX_GAIN, "sdr-rx-gain", 1);
	option_add(OPT_SDR_TX_GAIN, "sdr-tx-gain", 1);
	option_add(OPT_WRITE_IQ_RX_WAVE, "write-iq-rx-wave", 1);
	option_add(OPT_WRITE_IQ_TX_WAVE, "write-iq-tx-wave", 1);
	option_add(OPT_SDR_SWAP_LINKS, "sdr-swap-links", 0);
	option_add(OPT_SDR_TIMESTAMPS, "sdr-timestamps", 1);
	/* Split device options */
	option_add(OPT_SDR_TX_DEVICE, "sdr-tx-device-args", 1);
	option_add(OPT_SDR_TX_SAMPLERATE, "sdr-tx-samplerate", 1);
	option_add(OPT_SDR_TX_BANDWIDTH, "sdr-tx-bandwidth", 1);
	option_add(OPT_SDR_TX_LO_OFFSET, "sdr-tx-lo-offset", 1);
	option_add(OPT_SDR_RX_DEVICE, "sdr-rx-device-args", 1);
	option_add(OPT_SDR_RX_SAMPLERATE, "sdr-rx-samplerate", 1);
	option_add(OPT_SDR_RX_BANDWIDTH, "sdr-rx-bandwidth", 1);
	option_add(OPT_SDR_RX_LO_OFFSET, "sdr-rx-lo-offset", 1);
	/* Upconverter options */
	option_add(OPT_SDR_UPCONVERTER, "sdr-upconverter", 1);
	option_add(OPT_SDR_TX_UPCONVERTER, "sdr-tx-upconverter", 1);
	option_add(OPT_SDR_RX_UPCONVERTER, "sdr-rx-upconverter", 1);
	/* TX/RX mode and per-device override options */
	option_add(OPT_SDR_TX_ONLY, "sdr-tx-only", 0);
	option_add(OPT_SDR_RX_ONLY, "sdr-rx-only", 0);
	option_add(OPT_SDR_TX_CHANNEL, "sdr-tx-channel", 1);
	option_add(OPT_SDR_RX_CHANNEL, "sdr-rx-channel", 1);
	option_add(OPT_SDR_TX_STREAM_ARGS, "sdr-tx-stream-args", 1);
	option_add(OPT_SDR_RX_STREAM_ARGS, "sdr-rx-stream-args", 1);
	option_add(OPT_SDR_TX_TUNE_ARGS, "sdr-tx-tune-args", 1);
	option_add(OPT_SDR_RX_TUNE_ARGS, "sdr-rx-tune-args", 1);
	option_add(OPT_SDR_TX_CLOCK_SOURCE, "sdr-tx-clock-source", 1);
	option_add(OPT_SDR_RX_CLOCK_SOURCE, "sdr-rx-clock-source", 1);
#ifdef HAVE_UHD
	option_add(OPT_SDR_TX_UHD, "sdr-tx-uhd", 0);
	option_add(OPT_SDR_RX_UHD, "sdr-rx-uhd", 0);
#endif
#ifdef HAVE_SOAPY
	option_add(OPT_SDR_TX_SOAPY, "sdr-tx-soapy", 0);
	option_add(OPT_SDR_RX_SOAPY, "sdr-rx-soapy", 0);
#endif
#ifdef HAVE_RPITX
	option_add(OPT_SDR_TX_RPITX, "sdr-tx-rpitx", 0);
	option_add(OPT_SDR_RPITX_RATIO, "sdr-rpitx-ratio", 1);
	option_add(OPT_SDR_RPITX_DRIVE, "sdr-rpitx-drive", 1);
	option_add(OPT_SDR_RPITX_KEYING, "sdr-rpitx-keying", 1);
#endif
	/* PPM frequency correction */
	option_add(OPT_SDR_PPM, "sdr-ppm", 1);
	option_add(OPT_SDR_TX_PPM, "sdr-tx-ppm", 1);
	option_add(OPT_SDR_RX_PPM, "sdr-rx-ppm", 1);
	option_add(OPT_SDR_NO_CALIBRATION, "sdr-no-calibration", 0);
	option_add(OPT_SDR_CALIBRATION_APPLY, "sdr-calibration-apply", 0);
	option_add(OPT_SDR_CALIBRATION_ID, "sdr-calibration-id", 1);
	option_add(OPT_SDR_CLOCK_TRIM, "sdr-clock-trim", 1);
	option_add(OPT_SDR_CLOCK_LOG, "sdr-clock-log", 1);
	option_add(OPT_SDR_FILTER_BANK, "sdr-filter-bank", 1);
	option_add(OPT_SDR_BACKEND, "sdr-backend", 1);
	option_add(OPT_SDR_IQ_STATUS, "sdr-iq-status", 1);
	option_add(OPT_SDR_REALTIME, "sdr-realtime", 1);
	option_add(OPT_SDR_RX_CHAN_FILTER, "sdr-rx-channel-filter", 1);
	option_add(OPT_SDR_RX_TOLERANCE, "sdr-rx-tolerance", 1);
	option_add(OPT_SDR_PPM_ACCURACY, "sdr-ppm-accuracy", 1);
	option_add(OPT_SDR_RX_FILE, "sdr-rx-file", 1);
	option_add(OPT_SDR_TX_FILE, "sdr-tx-file", 1);
	option_add(OPT_SDR_FILE_CENTRE, "sdr-file-centre", 1);
	option_add(OPT_SDR_FILE_FORMAT, "sdr-file-format", 1);
	option_add(OPT_SDR_FILE_PACE, "sdr-file-pace", 1);
	option_add(OPT_SDR_FILE_LOOP, "sdr-file-loop", 0);
	option_add(OPT_SDR_FILE_SECONDS, "sdr-file-seconds", 1);
#ifdef HAVE_RTLSDR
	option_add(OPT_SDR_RX_RTL, "sdr-rx-rtl", 0);
	option_add(OPT_SDR_RTL_BIAS_TEE, "sdr-rtl-bias-tee", 1);
	option_add(OPT_SDR_RTL_BUFFER, "sdr-rtl-buffer", 1);
	option_add(OPT_SDR_RTL_DIRECT_SAMPLING, "sdr-rtl-direct-sampling", 1);
#endif
#if defined(HAVE_RTLSDR) || defined(HAVE_SOAPY)
	option_add(OPT_SDR_RTL_CORRECTION, "sdr-rtl-correction", 1);
#endif
}

/* the RX device's options: an IQ file has no such settings (logged once by sdr_configure()) */
static const struct { int opt; const char *name; } rx_hw_options[] = {
	{ OPT_SDR_CHANNEL, "--sdr-channel" }, { OPT_SDR_DEVICE_ARGS, "--sdr-device-args" }, { OPT_SDR_STREAM_ARGS, "--sdr-stream-args" },
	{ OPT_SDR_TUNE_ARGS, "--sdr-tune-args" }, { OPT_SDR_LO_OFFSET, "--sdr-lo-offset" }, { OPT_SDR_BANDWIDTH, "--sdr-bandwidth" },
	{ OPT_SDR_RX_ANTENNA, "--sdr-rx-antenna" }, { OPT_SDR_CLOCK_SOURCE, "--sdr-clock-source" }, { OPT_SDR_RX_GAIN, "--sdr-rx-gain" },
	{ OPT_SDR_TIMESTAMPS, "--sdr-timestamps" }, { OPT_SDR_RX_BANDWIDTH, "--sdr-rx-bandwidth" }, { OPT_SDR_RX_LO_OFFSET, "--sdr-rx-lo-offset" },
	{ OPT_SDR_UPCONVERTER, "--sdr-upconverter" }, { OPT_SDR_RX_UPCONVERTER, "--sdr-rx-upconverter" },
	{ OPT_SDR_CLOCK_TRIM, "--sdr-clock-trim" }, { OPT_SDR_RTL_CORRECTION, "--sdr-rtl-correction" },
	{ OPT_SDR_RTL_BIAS_TEE, "--sdr-rtl-bias-tee" }, { OPT_SDR_RTL_DIRECT_SAMPLING, "--sdr-rtl-direct-sampling" },
};

static void note_rx_hw_option(int opt)
{
	static char names[512];
	int i;

	for (i = 0; i < (int)(sizeof(rx_hw_options) / sizeof(rx_hw_options[0])); i++) {
		if (rx_hw_options[i].opt != opt || strstr(names, rx_hw_options[i].name))
			continue;
		if (strlen(names) + strlen(rx_hw_options[i].name) + 3 < sizeof(names)) {
			if (names[0])
				strcat(names, ", ");
			strcat(names, rx_hw_options[i].name);
		}
		sdr_config->hw_ignored = names;
	}
}

/* The parameter of a frequency correction (ppm): a finite number of at most SDR_MAX_PPM. 0 or -EINVAL */
static int parse_ppm(const char *opt, const char *arg, double *ppm)
{
	char *end;
	double v;

	errno = 0;
	v = strtod(arg, &end);
	if (end == arg || *end || errno || !isfinite(v) || fabs(v) > SDR_MAX_PPM) {
		fprintf(stderr, "%s: a number of ppm from -%.0f to %.0f, not '%s'\n", opt, SDR_MAX_PPM, SDR_MAX_PPM, arg);
		return -EINVAL;
	}
	*ppm = v;
	return 0;
}

int sdr_config_handle_options(int short_option, int argi, char **argv)
{
	note_rx_hw_option(short_option);
	switch (short_option) {
	case OPT_SDR_UHD:
#ifdef HAVE_UHD
		sdr_config->uhd = 1;
		use_sdr = 1;
#else
		fprintf(stderr, "UHD SDR support not compiled in!\n");
		return -EINVAL;
#endif
		break;
	case OPT_SDR_SOAPY:
#ifdef HAVE_SOAPY
		sdr_config->soapy = 1;
		use_sdr = 1;
#else
		fprintf(stderr, "SoapySDR support not compiled in!\n");
		return -EINVAL;
#endif
		break;
#ifdef HAVE_RPITX
	case OPT_SDR_RPITX:
		sdr_config->rpitx = 1;
		use_sdr = 1;
		break;
#endif
	case OPT_SDR_CHANNEL:
		sdr_config->channel = atoi(argv[argi]);
		break;
	case OPT_SDR_DEVICE_ARGS:
		sdr_config->device_args = options_strdup(argv[argi]);
		break;
	case OPT_SDR_STREAM_ARGS:
		sdr_config->stream_args = options_strdup(argv[argi]);
		break;
	case OPT_SDR_TUNE_ARGS:
		sdr_config->tune_args = options_strdup(argv[argi]);
		break;
	case OPT_SDR_SAMPLERATE:
		sdr_config->samplerate = atoi(argv[argi]);
		sdr_config->sdr_samplerate_given = 1;
		break;
	case OPT_SDR_LO_OFFSET:
		sdr_config->lo_offset = atof(argv[argi]);
		sdr_config->lo_offset_given = 1;
		break;
	case OPT_SDR_BANDWIDTH:
		sdr_config->bandwidth = atof(argv[argi]);
		sdr_config->bandwidth_given = 1;
		break;
	case OPT_SDR_RX_ANTENNA:
		sdr_config->rx_antenna = options_strdup(argv[argi]);
		break;
	case OPT_SDR_TX_ANTENNA:
		sdr_config->tx_antenna = options_strdup(argv[argi]);
		break;
	case OPT_SDR_CLOCK_SOURCE:
		sdr_config->clock_source = options_strdup(argv[argi]);
		break;
	case OPT_SDR_RX_GAIN:
		sdr_config->rx_gain = atof(argv[argi]);
		break;
	case OPT_SDR_TX_GAIN:
		sdr_config->tx_gain = atof(argv[argi]);
		break;
	case OPT_WRITE_IQ_RX_WAVE:
		sdr_config->write_iq_rx_wave = options_strdup(argv[argi]);
		break;
	case OPT_WRITE_IQ_TX_WAVE:
		sdr_config->write_iq_tx_wave = options_strdup(argv[argi]);
		break;
	case OPT_SDR_RX_FILE:
		/* more than once: a list; the command line replaces the config file's */
		sdr_config->rx_file = wave_name_option(sdr_config->rx_file, argv, argi, &rx_file_source);
		use_sdr = 1;
		break;
	case OPT_SDR_TX_FILE:
		sdr_config->tx_file = options_strdup(argv[argi]);
		use_sdr = 1;
		break;
	case OPT_SDR_FILE_CENTRE:
		sdr_config->file_centre = atof(argv[argi]);
		sdr_config->file_centre_given = 1;
		break;
	case OPT_SDR_FILE_FORMAT:
		sdr_config->file_format = options_strdup(argv[argi]);
		break;
	case OPT_SDR_FILE_PACE:
		if (!strcmp(argv[argi], "real"))
			sdr_config->file_fast = 0;
		else if (!strcmp(argv[argi], "fast"))
			sdr_config->file_fast = 1;
		else {
			fprintf(stderr, "--sdr-file-pace: real or fast\n");
			return -EINVAL;
		}
		break;
	case OPT_SDR_FILE_LOOP:
		sdr_config->file_loop = 1;
		break;
	case OPT_SDR_FILE_SECONDS:
		if (wave_parse_duration(argv[argi], &sdr_config->file_seconds) < 0 || sdr_config->file_seconds <= 0.0) {
			fprintf(stderr, "--sdr-file-seconds: a duration (seconds, or with s, m, h)\n");
			return -EINVAL;
		}
		break;
	case OPT_SDR_SWAP_LINKS:
		sdr_config->swap_links = 1;
		break;
	case OPT_SDR_TIMESTAMPS:
		sdr_config->timestamps = atoi(argv[argi]);
		break;
	/* Split device options */
	case OPT_SDR_TX_DEVICE:
		sdr_config->tx_device_args = options_strdup(argv[argi]);
		sdr_config->split_mode = 1;
		break;
	case OPT_SDR_TX_SAMPLERATE:
		sdr_config->tx_samplerate = atoi(argv[argi]);
		break;
	case OPT_SDR_TX_BANDWIDTH:
		sdr_config->tx_bandwidth = atof(argv[argi]);
		sdr_config->tx_bandwidth_given = 1;
		break;
	case OPT_SDR_TX_LO_OFFSET:
		sdr_config->tx_lo_offset = atof(argv[argi]);
		sdr_config->tx_lo_offset_given = 1;
		break;
	case OPT_SDR_RX_DEVICE:
		sdr_config->rx_device_args = options_strdup(argv[argi]);
		sdr_config->split_mode = 1;
		break;
	case OPT_SDR_RX_SAMPLERATE:
		sdr_config->rx_samplerate = atoi(argv[argi]);
		break;
	case OPT_SDR_RX_BANDWIDTH:
		sdr_config->rx_bandwidth = atof(argv[argi]);
		sdr_config->rx_bandwidth_given = 1;
		break;
	case OPT_SDR_RX_LO_OFFSET:
		sdr_config->rx_lo_offset = atof(argv[argi]);
		sdr_config->rx_lo_offset_given = 1;
		break;
	/* Upconverter options */
	case OPT_SDR_UPCONVERTER:
		sdr_config->tx_upconverter = atof(argv[argi]);
		sdr_config->rx_upconverter = sdr_config->tx_upconverter;
		break;
	case OPT_SDR_TX_UPCONVERTER:
		sdr_config->tx_upconverter = atof(argv[argi]);
		break;
	case OPT_SDR_RX_UPCONVERTER:
		sdr_config->rx_upconverter = atof(argv[argi]);
		break;
	/* TX/RX mode options */
	case OPT_SDR_TX_ONLY:
		sdr_config->tx_only = 1;
		break;
	case OPT_SDR_RX_ONLY:
		sdr_config->rx_only = 1;
		break;
	case OPT_SDR_FILTER_BANK:
		if (!strcmp(argv[argi], "auto"))
			sdr_config->filter_bank = -1;
		else if (!strcmp(argv[argi], "on"))
			sdr_config->filter_bank = 1;
		else if (!strcmp(argv[argi], "off"))
			sdr_config->filter_bank = 0;
		else {
			fprintf(stderr, "--sdr-filter-bank: 'auto', 'on' or 'off', not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_SDR_BACKEND:
		sdr_config->backend = options_strdup(argv[argi]);
		use_sdr = 1;
		break;
	case OPT_SDR_RX_CHAN_FILTER: {
		double p, s;
		char *end;

		if (!strcmp(argv[argi], "auto"))
			sdr_config->rx_chan_filter = SDR_RX_FILTER_AUTO;
		else if (!strcmp(argv[argi], "iir"))
			sdr_config->rx_chan_filter = SDR_RX_FILTER_IIR;
		else if (!strcmp(argv[argi], "linear"))
			sdr_config->rx_chan_filter = SDR_RX_FILTER_LINEAR;
		else if (!strncmp(argv[argi], "linear:", 7) && (p = strtod(argv[argi] + 7, &end)) > 0.0 && *end == ','
		      && (s = strtod(end + 1, &end)) > p && !*end) {
			/* fixed edges as factors of the bandwidth / 2 (measurements) */
			sdr_config->rx_chan_filter = SDR_RX_FILTER_LINEAR;
			sdr_config->rx_chan_pass = p;
			sdr_config->rx_chan_stop = s;
		} else {
			fprintf(stderr, "--sdr-rx-channel-filter: 'auto', 'iir', 'linear' or 'linear:<pass>,<stop>', not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		break;
	}
	case OPT_SDR_RX_TOLERANCE: {
		double v;
		char *end;

		v = strtod(argv[argi], &end);
		if (end == argv[argi] || v < 0.0 || (*end && strcasecmp(end, "ppm") && strcasecmp(end, "hz"))) {
			fprintf(stderr, "--sdr-rx-tolerance: <Hz> or <ppm>ppm, not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		sdr_config->rx_tol_ppm = (!strcasecmp(end, "ppm")) ? v : 0.0;
		sdr_config->rx_tol_hz = (!strcasecmp(end, "ppm")) ? 0.0 : v;
		sdr_config->rx_tol_given = 1;
		break;
	}
	case OPT_SDR_PPM_ACCURACY:
		sdr_config->ppm_accuracy = atof(argv[argi]);
		if (sdr_config->ppm_accuracy < 0.0) {
			fprintf(stderr, "--sdr-ppm-accuracy: not negative\n");
			return -EINVAL;
		}
		break;
	case OPT_SDR_REALTIME:
		if (!strcmp(argv[argi], "rt"))
			sdr_config->realtime = SDR_PRIORITY_RT;
		else if (!strcmp(argv[argi], "nice"))
			sdr_config->realtime = SDR_PRIORITY_NICE;
		else if (!strcmp(argv[argi], "off"))
			sdr_config->realtime = SDR_PRIORITY_OFF;
		else {
			fprintf(stderr, "--sdr-realtime: 'rt', 'nice' or 'off', not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		break;
	case OPT_SDR_IQ_STATUS:
		if (!strcmp(argv[argi], "on"))
			sdr_config->iq_status = 1;
		else if (!strcmp(argv[argi], "off"))
			sdr_config->iq_status = 0;
		else {
			fprintf(stderr, "--sdr-iq-status: 'on' or 'off', not '%s'\n", argv[argi]);
			return -EINVAL;
		}
		break;
	/* Per-device split override options */
	case OPT_SDR_TX_CHANNEL:
		sdr_config->tx_channel = atoi(argv[argi]);
		sdr_config->tx_channel_given = 1;
		break;
	case OPT_SDR_RX_CHANNEL:
		sdr_config->rx_channel = atoi(argv[argi]);
		sdr_config->rx_channel_given = 1;
		break;
	case OPT_SDR_TX_STREAM_ARGS:
		sdr_config->tx_stream_args = options_strdup(argv[argi]);
		break;
	case OPT_SDR_RX_STREAM_ARGS:
		sdr_config->rx_stream_args = options_strdup(argv[argi]);
		break;
	case OPT_SDR_TX_TUNE_ARGS:
		sdr_config->tx_tune_args = options_strdup(argv[argi]);
		break;
	case OPT_SDR_RX_TUNE_ARGS:
		sdr_config->rx_tune_args = options_strdup(argv[argi]);
		break;
	case OPT_SDR_TX_CLOCK_SOURCE:
		sdr_config->tx_clock_source = options_strdup(argv[argi]);
		break;
	case OPT_SDR_RX_CLOCK_SOURCE:
		sdr_config->rx_clock_source = options_strdup(argv[argi]);
		break;
	/* Per-device driver selection options */
	case OPT_SDR_TX_UHD:
#ifdef HAVE_UHD
		sdr_config->tx_uhd = 1;
		sdr_config->split_mode = 1;
		use_sdr = 1;
#else
		fprintf(stderr, "UHD SDR support not compiled in!\n");
		return -EINVAL;
#endif
		break;
	case OPT_SDR_TX_SOAPY:
#ifdef HAVE_SOAPY
		sdr_config->tx_soapy = 1;
		sdr_config->split_mode = 1;
		use_sdr = 1;
#else
		fprintf(stderr, "SoapySDR support not compiled in!\n");
		return -EINVAL;
#endif
		break;
#ifdef HAVE_RPITX
	case OPT_SDR_TX_RPITX:
		sdr_config->tx_rpitx = 1;
		sdr_config->split_mode = 1;
		use_sdr = 1;
		break;
	case OPT_SDR_RPITX_RATIO:
		sdr_config->rpitx_ratio = atof(argv[argi]);
		/* rpitx.c keys the carrier on above |IQ| 0.10 and off below 0.05:
		 * the second channel alone (r / (1 + r)) must key it on, and the
		 * lowest point of the sum ((1 - r) / (1 + r)) must not key it off */
		if (sdr_config->rpitx_ratio < 0.2 || sdr_config->rpitx_ratio > 0.8) {
			fprintf(stderr, "--sdr-rpitx-ratio must be 0.2 .. 0.8\n");
			return -EINVAL;
		}
		break;
	case OPT_SDR_RPITX_DRIVE:
	{
		char *end;
		long l = strtol(argv[argi], &end, 10);

		if (end == argv[argi] || *end || l < 0 || l > 7) {
			fprintf(stderr, "--sdr-rpitx-drive must be 0 .. 7\n");
			return -EINVAL;
		}
		sdr_config->rpitx_drive = (int)l;
		break;
	}
	case OPT_SDR_RPITX_KEYING:
		sdr_config->rpitx_keying = !!atoi(argv[argi]);
		break;
#endif
	case OPT_SDR_RX_UHD:
#ifdef HAVE_UHD
		sdr_config->rx_uhd = 1;
		sdr_config->split_mode = 1;
		use_sdr = 1;
#else
		fprintf(stderr, "UHD SDR support not compiled in!\n");
		return -EINVAL;
#endif
		break;
	case OPT_SDR_RX_SOAPY:
#ifdef HAVE_SOAPY
		sdr_config->rx_soapy = 1;
		sdr_config->split_mode = 1;
		use_sdr = 1;
#else
		fprintf(stderr, "SoapySDR support not compiled in!\n");
		return -EINVAL;
#endif
		break;
#ifdef HAVE_RTLSDR
	case OPT_SDR_RX_RTL:
		sdr_config->rx_rtl = 1;
		sdr_config->split_mode = 1;
		use_sdr = 1;
		break;
	case OPT_SDR_RTL_BIAS_TEE:
		sdr_config->rtl_bias_tee = !!atoi(argv[argi]);
		break;
	case OPT_SDR_RTL_BUFFER:
		sdr_config->rtl_buffer_ms = atof(argv[argi]);
		if (sdr_config->rtl_buffer_ms < 0.0 || sdr_config->rtl_buffer_ms > 1000.0) {
			fprintf(stderr, "--sdr-rtl-buffer must be 0 .. 1000 ms\n");
			return -EINVAL;
		}
		break;
	case OPT_SDR_RTL_DIRECT_SAMPLING:
		sdr_config->rtl_direct_sampling = atoi(argv[argi]);
		if (sdr_config->rtl_direct_sampling < 0 || sdr_config->rtl_direct_sampling > 2) {
			fprintf(stderr, "--sdr-rtl-direct-sampling must be 0, 1 or 2\n");
			return -EINVAL;
		}
		break;
#endif
#if defined(HAVE_RTLSDR) || defined(HAVE_SOAPY)
	case OPT_SDR_RTL_CORRECTION:
		sdr_config->rtl_correction = !!atoi(argv[argi]);
		break;
#endif
	/* PPM frequency correction */
	case OPT_SDR_PPM:
		if (parse_ppm("--sdr-ppm", argv[argi], &sdr_config->ppm))
			return -EINVAL;
		sdr_config->tx_ppm = sdr_config->ppm;
		sdr_config->rx_ppm = sdr_config->ppm;
		sdr_config->ppm_given = 1;
		sdr_config->tx_ppm_given = sdr_config->rx_ppm_given = 1;
		break;
	case OPT_SDR_TX_PPM:
		if (parse_ppm("--sdr-tx-ppm", argv[argi], &sdr_config->tx_ppm))
			return -EINVAL;
		sdr_config->tx_ppm_given = 1;
		break;
	case OPT_SDR_RX_PPM:
		if (parse_ppm("--sdr-rx-ppm", argv[argi], &sdr_config->rx_ppm))
			return -EINVAL;
		sdr_config->ppm_given = 1;
		sdr_config->rx_ppm_given = 1;
		break;
	case OPT_SDR_NO_CALIBRATION:
		sdr_config->no_calibration = 1;
		break;
	case OPT_SDR_CALIBRATION_APPLY:
		sdr_config->calibration_apply = 1;
		break;
	case OPT_SDR_CALIBRATION_ID:
		if (!argv[argi][0]) {
			fprintf(stderr, "--sdr-calibration-id needs a name\n");
			return -EINVAL;
		}
		sdr_config->calibration_id = options_strdup(argv[argi]);
		break;
	case OPT_SDR_CLOCK_TRIM:
		if (!strcasecmp(argv[argi], "off"))
			sdr_config->clock_trim = 0;
		else if (!strcasecmp(argv[argi], "dry"))
			sdr_config->clock_trim = 1;
		else if (!strcasecmp(argv[argi], "on"))
			sdr_config->clock_trim = 2;
		else {
			fprintf(stderr, "--sdr-clock-trim takes off, dry or on.\n");
			return -EINVAL;
		}
		break;
	case OPT_SDR_CLOCK_LOG:
		sdr_config->clock_log = options_strdup(argv[argi]);
		break;
	default:
		return -EINVAL;
	}

	return 1;
}

/* An IQ file as the device of one or both directions. Returns 1 when no live device is left to configure */
static int sdr_configure_file(int samplerate, int have_unified_driver)
{
	int rx_live = sdr_config->rx_uhd || sdr_config->rx_soapy || sdr_config->rx_rtl
		|| (sdr_config->rx_device_args && sdr_config->rx_device_args[0]);
	int tx_live = sdr_config->tx_uhd || sdr_config->tx_soapy
#ifdef HAVE_RPITX
		|| sdr_config->tx_rpitx
#endif
		|| (sdr_config->tx_device_args && sdr_config->tx_device_args[0]);
	static int logged;
	int rc, rate;

	if (have_unified_driver) {
		fprintf(stderr, "With an IQ file device the live one is given by its direction: --sdr-tx-uhd, --sdr-tx-soapy, --sdr-tx-rpitx (TX) or --sdr-rx-uhd, --sdr-rx-soapy, --sdr-rx-rtl (RX)\n");
		exit(1);
	}
	if ((sdr_config->rx_file && rx_live) || (sdr_config->tx_file && tx_live)) {
		fprintf(stderr, "One device per direction: --sdr-rx-file and a live RX device, or --sdr-tx-file and a live TX device, are two\n");
		exit(1);
	}
	if (sdr_config->file_fast && (rx_live || tx_live)) {
		fprintf(stderr, "--sdr-file-pace fast: not with a live device (it has its own pace)\n");
		exit(1);
	}
	if ((sdr_config->rx_file && sdr_config->tx_only) || (sdr_config->tx_file && sdr_config->rx_only)) {
		fprintf(stderr, "--sdr-rx-file receives, --sdr-tx-file sends: not with --sdr-tx-only / --sdr-rx-only of their direction\n");
		exit(1);
	}
	if (sdr_config->rx_file) {
		rc = sdr_file_rx_open();
		if (rc < 0)
			exit(1);
		/* a rate given for the file (raw: that is its rate) */
		if (!sdr_config->file_format && ((!tx_live && sdr_config->sdr_samplerate_given && sdr_config->samplerate != sdr_file_rx_rate())
		 || (sdr_config->rx_samplerate && sdr_config->rx_samplerate != sdr_file_rx_rate()))) {
			fprintf(stderr, "The IQ file has %d S/s, not the rate given (--sdr-samplerate / --sdr-rx-samplerate)\n", sdr_file_rx_rate());
			exit(1);
		}
	}
	if (sdr_config->hw_ignored && !rx_live && !logged)
		LOGP(DSDR, LOGL_NOTICE, "IQ file device: ignored (device settings): %s.\n", sdr_config->hw_ignored);
	/* fast: the recordings (the TX file too) wait for the disk instead of dropping */
	if (sdr_config->file_fast)
		wave_set_blocking(1);
	sdr_config->clock_trim = (rx_live || tx_live) ? sdr_config->clock_trim : 0;
	sdr_config->auto_selection_done = 1;
	if (!rx_live && !tx_live) {
		/* files only (a direction without a file: none) */
		sdr_config->split_mode = 0;
		if (!sdr_config->tx_file) {
			if (!logged)
				LOGP(DSDR, LOGL_NOTICE, "IQ file device: no TX device, what the program sends is not made (RX only).\n");
			sdr_config->rx_only = 1;
		}
		if (!sdr_config->rx_file) {
			if (!logged)
				LOGP(DSDR, LOGL_NOTICE, "IQ file device: no RX device, nothing is received (TX only).\n");
			sdr_config->tx_only = 1;
		}
		if (sdr_config->rx_file && sdr_config->write_iq_tx_wave && !sdr_config->tx_file && !logged)
			LOGP(DSDR, LOGL_NOTICE, "IQ file device: there is no TX, --write-iq-tx-wave does nothing.\n");
		/* the rate: the RX file's (the TX file the same), else the one given, else the DSP rate */
		rate = sdr_config->rx_file ? sdr_file_rx_rate() : (sdr_config->sdr_samplerate_given ? sdr_config->samplerate : samplerate);
		sdr_config->samplerate = rate;
		sdr_config->sdr_samplerate_given = 1;
		sdr_config->bandwidth = (double)rate;
		logged = 1;
		if (rate < samplerate) {
			fprintf(stderr, "The IQ file's rate %d S/s is below the DSP rate %d S/s (-s)\n", rate, samplerate);
			exit(1);
		}
		return 1;
	}
	/* one direction live: split mode; the live device's rate is --sdr-tx-samplerate /
	 * --sdr-rx-samplerate, else --sdr-samplerate, else the DSP rate (not queried) */
	sdr_config->split_mode = 1;
	rate = sdr_config->sdr_samplerate_given ? sdr_config->samplerate : samplerate;
	if (sdr_config->rx_file) {
		sdr_config->rx_samplerate = sdr_file_rx_rate();
		if (!sdr_config->tx_samplerate)
			sdr_config->tx_samplerate = rate;
	} else {
		if (!sdr_config->rx_samplerate)
			sdr_config->rx_samplerate = rate;
		if (!sdr_config->tx_samplerate)
			sdr_config->tx_samplerate = rate;
	}
	sdr_config->samplerate = rate;
	if (!logged)
		LOGP(DSDR, LOGL_NOTICE, "IQ file device for %s, live device for %s (%d S/s).\n", sdr_config->rx_file ? "RX" : "TX",
		     sdr_config->rx_file ? "TX" : "RX", sdr_config->rx_file ? sdr_config->tx_samplerate : sdr_config->rx_samplerate);
	logged = 1;
	/* the caller goes on with the live device's checks */

	return 0;
}

/* The choice of one driver for both directions and of one direction only */
static void sdr_configure_unified_driver(void)
{
	if ((sdr_config->uhd == 1 && sdr_config->soapy == 1)) {
		fprintf(stderr, "You must choose which one you want: --sdr-uhd or --sdr-soapy\n");
		exit(EXIT_FAILURE);
	}
#ifdef HAVE_RPITX
	if ((sdr_config->uhd == 1 && sdr_config->rpitx == 1) || (sdr_config->soapy == 1 && sdr_config->rpitx == 1)) {
		fprintf(stderr, "You must choose one driver: --sdr-uhd, --sdr-soapy, or --sdr-rpitx\n");
		exit(EXIT_FAILURE);
	}
	/* rpitx is TX-only: force tx_only mode in unified mode */
	if (sdr_config->rpitx && !sdr_config->split_mode) {
		LOGP(DSDR, LOGL_NOTICE, "rpitx driver: forcing TX-only mode\n");
		sdr_config->tx_only = 1;
	}
#endif

	/* tx_only and rx_only are mutually exclusive */
	if (sdr_config->tx_only && sdr_config->rx_only) {
		LOGP(DSDR, LOGL_ERROR, "Cannot use --sdr-tx-only and --sdr-rx-only together\n");
		fprintf(stderr, "Cannot use --sdr-tx-only and --sdr-rx-only together\n");
		exit(EXIT_FAILURE);
	}
}

/* A receive-only run with a device given for RX alone: its settings become the unified ones */
static void sdr_configure_rx_to_unified(void)
{
	/* This is valid: RX-only with RX-specific driver */
	LOGP(DSDR, LOGL_NOTICE, "RX-only mode: converting to unified mode with RX driver\n");
	sdr_config->split_mode = 0;
	/* Copy RX settings to unified settings */
	if (sdr_config->rx_device_args &&
	    (!sdr_config->device_args || sdr_config->device_args[0] == '\0'))
		sdr_config->device_args = sdr_config->rx_device_args;
	if (sdr_config->rx_soapy) {
		sdr_config->soapy = 1;
		sdr_config->rx_soapy = 0;
	}
	if (sdr_config->rx_uhd) {
		sdr_config->uhd = 1;
		sdr_config->rx_uhd = 0;
	}
	if (sdr_config->rx_rtl) {
		sdr_config->rtl = 1;
		sdr_config->rx_rtl = 0;
	}
	/* and the RX rate, bandwidth, LO offset and PPM, which unified mode reads */
	if (sdr_config->rx_samplerate && !sdr_config->samplerate)
		sdr_config->samplerate = sdr_config->rx_samplerate;
	if (sdr_config->rx_bandwidth != 0.0 && sdr_config->bandwidth == 0.0) {
		sdr_config->bandwidth = sdr_config->rx_bandwidth;
		sdr_config->bandwidth_given = sdr_config->rx_bandwidth_given;
	}
	if (sdr_config->rx_lo_offset_given) {	/* given (also 0): wins over the unified default */
		sdr_config->lo_offset = sdr_config->rx_lo_offset;
		sdr_config->lo_offset_given = 1;
	}
	if (sdr_config->rx_ppm != 0.0 && sdr_config->ppm == 0.0)
		sdr_config->ppm = sdr_config->rx_ppm;
	sdr_config->rx_device_args = NULL;
}

/* A transmit-only run with a device given for TX alone: its settings become the unified ones */
static void sdr_configure_tx_to_unified(void)
{
	/* This is valid: TX-only with TX-specific driver */
	LOGP(DSDR, LOGL_NOTICE, "TX-only mode: converting to unified mode with TX driver\n");
	sdr_config->split_mode = 0;
	/* Copy TX settings to unified settings */
	if (sdr_config->tx_device_args &&
	    (!sdr_config->device_args || sdr_config->device_args[0] == '\0'))
		sdr_config->device_args = sdr_config->tx_device_args;
	if (sdr_config->tx_soapy) {
		sdr_config->soapy = 1;
		sdr_config->tx_soapy = 0;
	}
	if (sdr_config->tx_uhd) {
		sdr_config->uhd = 1;
		sdr_config->tx_uhd = 0;
	}
#ifdef HAVE_RPITX
	/* the TX driver may be rpitx */
	if (sdr_config->tx_rpitx)
		sdr_config->rpitx = 1;
	sdr_config->tx_rpitx = 0;
#endif
	/* and the TX rate, bandwidth, LO offset and PPM, which unified mode reads */
	if (sdr_config->tx_samplerate && !sdr_config->samplerate)
		sdr_config->samplerate = sdr_config->tx_samplerate;
	if (sdr_config->tx_bandwidth != 0.0 && sdr_config->bandwidth == 0.0) {
		sdr_config->bandwidth = sdr_config->tx_bandwidth;
		sdr_config->bandwidth_given = sdr_config->tx_bandwidth_given;
	}
	if (sdr_config->tx_lo_offset_given) {	/* given (also 0): wins over the unified default */
		sdr_config->lo_offset = sdr_config->tx_lo_offset;
		sdr_config->lo_offset_given = 1;
	}
	if (sdr_config->tx_ppm != 0.0 && sdr_config->ppm == 0.0)
		sdr_config->ppm = sdr_config->tx_ppm;
	sdr_config->tx_device_args = NULL;
}

/* Split mode with --sdr-tx-only / --sdr-rx-only: allowed with a device for that direction alone */
static void sdr_configure_split_one_direction(void)
{
	/* Check if we have actual split devices (both TX and RX specified; an IQ file is one) */
	int have_tx_device = sdr_config->tx_device_args || sdr_config->tx_uhd || sdr_config->tx_soapy || sdr_config->tx_file
#ifdef HAVE_RPITX
		|| sdr_config->tx_rpitx
#endif
		;
	int have_rx_device = sdr_config->rx_device_args || sdr_config->rx_uhd || sdr_config->rx_soapy || sdr_config->rx_rtl || sdr_config->rx_file;

	/* a device that can only receive (RTL) or only send (rpitx) alone is
	 * an RX-only or TX-only SDR */
	if (sdr_config->rx_rtl && !have_tx_device && !sdr_config->tx_only)
		sdr_config->rx_only = 1;
#ifdef HAVE_RPITX
	if (sdr_config->tx_rpitx && !have_rx_device && !sdr_config->rx_only)
		sdr_config->tx_only = 1;
#endif
	/* Only error if trying to use tx_only/rx_only with actual split TX+RX devices */
	if (sdr_config->tx_only && have_tx_device && have_rx_device) {
		LOGP(DSDR, LOGL_ERROR, "Cannot combine --sdr-tx-only with both TX and RX device specifications\n");
		fprintf(stderr, "Cannot combine --sdr-tx-only with both TX and RX device specifications\n");
		exit(EXIT_FAILURE);
	}
	if (sdr_config->rx_only && have_tx_device && have_rx_device) {
		LOGP(DSDR, LOGL_ERROR, "Cannot combine --sdr-rx-only with both TX and RX device specifications\n");
		fprintf(stderr, "Cannot combine --sdr-rx-only with both TX and RX device specifications\n");
		exit(EXIT_FAILURE);
	}
	
	/* If rx_only with only RX driver specified, convert to unified mode for simplicity */
	if (sdr_config->rx_only && have_rx_device && !have_tx_device)
		sdr_configure_rx_to_unified();
	/* If tx_only with only TX driver specified, convert to unified mode for simplicity */
	if (sdr_config->tx_only && have_tx_device && !have_rx_device)
		sdr_configure_tx_to_unified();
}

/* The options of one direction need split mode; one driver per direction; what the program needs */
static void sdr_configure_check_split_options(void)
{
	/* Per-device split options require split_mode */
	if (!sdr_config->split_mode) {
		if (sdr_config->tx_channel_given || sdr_config->rx_channel_given) {
			fprintf(stderr, "Option --sdr-tx-channel/--sdr-rx-channel requires split device mode (--sdr-tx-device-args/--sdr-rx-device-args)\n");
			exit(EXIT_FAILURE);
		}
		if (sdr_config->tx_stream_args || sdr_config->rx_stream_args) {
			fprintf(stderr, "Option --sdr-tx-stream-args/--sdr-rx-stream-args requires split device mode\n");
			exit(EXIT_FAILURE);
		}
		if (sdr_config->tx_tune_args || sdr_config->rx_tune_args) {
			fprintf(stderr, "Option --sdr-tx-tune-args/--sdr-rx-tune-args requires split device mode\n");
			exit(EXIT_FAILURE);
		}
		if (sdr_config->tx_clock_source || sdr_config->rx_clock_source) {
			fprintf(stderr, "Option --sdr-tx-clock-source/--sdr-rx-clock-source requires split device mode\n");
			exit(EXIT_FAILURE);
		}
		if (sdr_config->tx_uhd || sdr_config->tx_soapy || sdr_config->rx_uhd || sdr_config->rx_soapy
#ifdef HAVE_RPITX
		    || sdr_config->tx_rpitx
#endif
		) {
			fprintf(stderr, "Per-device driver options (--sdr-tx-uhd/--sdr-tx-soapy/--sdr-rx-uhd/--sdr-rx-soapy"
#ifdef HAVE_RPITX
				"/--sdr-tx-rpitx"
#endif
				") require split device mode\n");
			exit(EXIT_FAILURE);
		}
	}

	/* Conflicting per-device driver flags */
	if (sdr_config->tx_uhd + sdr_config->tx_soapy
#ifdef HAVE_RPITX
	    + sdr_config->tx_rpitx
#endif
	    > 1) {
		fprintf(stderr, "Cannot use more than one of --sdr-tx-uhd, --sdr-tx-soapy"
#ifdef HAVE_RPITX
			", --sdr-tx-rpitx"
#endif
			"\n");
		exit(EXIT_FAILURE);
	}
	if (sdr_config->rx_uhd + sdr_config->rx_soapy + sdr_config->rx_rtl > 1) {
		fprintf(stderr, "Cannot use more than one of --sdr-rx-uhd, --sdr-rx-soapy, --sdr-rx-rtl\n");
		exit(EXIT_FAILURE);
	}

	/* Application-level mode restriction */
	if (sdr_check_separate_device_support(sdr_config->tx_only, sdr_config->rx_only, sdr_config->split_mode)) {
		fprintf(stderr, "This application needs both TX and RX (not --sdr-tx-only / --sdr-rx-only): one full-duplex SDR\n"
			"(preferred: TX paced by its time stamps where the device has them), or a TX and an RX device\n"
			"(--sdr-tx-... / --sdr-rx-... options).\n");
		exit(EXIT_FAILURE);
	}
}

/* Split mode: each direction's parameters and driver, the unified ones where none is given */
static void sdr_configure_split_defaults(void)
{
	int have_tx = sdr_config->tx_device_args || sdr_config->tx_uhd || sdr_config->tx_soapy
#ifdef HAVE_RPITX
		|| sdr_config->tx_rpitx
#endif
		;
	int have_rx = sdr_config->rx_device_args || sdr_config->rx_uhd || sdr_config->rx_soapy || sdr_config->rx_rtl;
	if (!have_tx && !have_rx) {
		fprintf(stderr, "Split mode requires at least --sdr-tx-device-args/--sdr-tx-uhd/--sdr-tx-soapy"
#ifdef HAVE_RPITX
			"/--sdr-tx-rpitx"
#endif
			" or --sdr-rx-device-args/--sdr-rx-uhd/--sdr-rx-soapy\n");
		exit(EXIT_FAILURE);
	}
	/* Set empty device args if not specified (for auto-detect) */
	if (!sdr_config->tx_device_args)
		sdr_config->tx_device_args = "";
	if (!sdr_config->rx_device_args)
		sdr_config->rx_device_args = "";
	/* the split sample rate defaults are applied after the rate selection (sdr_configure_split_rates()) */
	/* Resolve per-device parameters with unified fallback */
	if (!sdr_config->tx_channel_given)
		sdr_config->tx_channel = sdr_config->channel;
	if (!sdr_config->rx_channel_given)
		sdr_config->rx_channel = sdr_config->channel;
	if (!sdr_config->tx_stream_args)
		sdr_config->tx_stream_args = sdr_config->stream_args;
	if (!sdr_config->rx_stream_args)
		sdr_config->rx_stream_args = sdr_config->stream_args;
	if (!sdr_config->tx_tune_args)
		sdr_config->tx_tune_args = sdr_config->tune_args;
	if (!sdr_config->rx_tune_args)
		sdr_config->rx_tune_args = sdr_config->tune_args;
	if (!sdr_config->tx_clock_source)
		sdr_config->tx_clock_source = sdr_config->clock_source;
	if (!sdr_config->rx_clock_source)
		sdr_config->rx_clock_source = sdr_config->clock_source;
	/* Resolve per-device driver selection */
	if (!sdr_config->tx_uhd && !sdr_config->tx_soapy
#ifdef HAVE_RPITX
	    && !sdr_config->tx_rpitx
#endif
	) {
		sdr_config->tx_uhd = sdr_config->uhd;
		sdr_config->tx_soapy = sdr_config->soapy;
#ifdef HAVE_RPITX
		sdr_config->tx_rpitx = sdr_config->rpitx;
#endif
	}
	if (!sdr_config->rx_uhd && !sdr_config->rx_soapy && !sdr_config->rx_rtl) {
		sdr_config->rx_uhd = sdr_config->uhd;
		sdr_config->rx_soapy = sdr_config->soapy;
	}
}

/* The rates of the TX and the RX device selected from what they offer (split mode) */
static void sdr_configure_auto_rate_split(int samplerate)
{
	int selected_rate = 0;
	/* Split mode: query TX and RX devices separately */
	int tx_rate = 0, rx_rate = 0;
#ifdef HAVE_SOAPY
	sdr_rate_info_t bw_info = {0};
#endif
	double tx_bw = 0, rx_bw = 0;

	/* If user specified -s, use that as DSP rate constraint so
	 * both TX and RX SDR rates are >= DSP rate (and ideally
	 * integer multiples of it). */
#if defined(HAVE_UHD) || defined(HAVE_SOAPY) || defined(HAVE_RTLSDR)
	int split_dsp_rate = sdr_config->samplerate_given ? samplerate : sdr_config->rate_unit;
	sdr_rate_info_t rates = {0};
#else
	(void)samplerate;
#endif

	/* Query TX device */
	if (sdr_config->tx_device_args && sdr_config->tx_device_args[0]) {
#ifdef HAVE_SOAPY
		if (!tx_rate && sdr_config->tx_soapy) {
			double min_if_bw = 0;
			LOGP(DSDR, LOGL_INFO, "Querying TX SoapySDR device...\n");
			if (soapy_query_device_info(sdr_config->tx_device_args, 0, sdr_config->tx_channel, &rates, &bw_info) == 0) {
				min_if_bw = bw_info.min_rate;
				if (sdr_select_optimal_rate(sdr_config->bandwidth_hint, min_if_bw, split_dsp_rate, &rates, sdr_device_rule(SDR_API_SOAPY, sdr_config->tx_device_args), &tx_rate) == 0) {
					LOGP(DSDR, LOGL_INFO, "TX device: selected rate %d Hz\n", tx_rate);
					if (bw_info.num_rates > 0 || bw_info.is_continuous) {
						if (soapy_select_bandwidth(sdr_config->bandwidth_hint, &bw_info, &tx_bw) == 0)
							LOGP(DSDR, LOGL_INFO, "TX device: selected bandwidth %.0f Hz\n", tx_bw);
					}
				}
				sdr_rate_info_free(&rates);
			}
			sdr_rate_info_free(&bw_info);
		}
#endif
#ifdef HAVE_UHD
		if (!tx_rate && sdr_config->tx_uhd) {
			LOGP(DSDR, LOGL_INFO, "Querying TX UHD device for supported rates...\n");
			if (uhd_query_sample_rates(sdr_config->tx_device_args, 0, sdr_config->tx_channel, &rates) == 0) {
				if (sdr_select_optimal_rate(sdr_config->bandwidth_hint, 0, split_dsp_rate, &rates, sdr_device_rule(SDR_API_UHD, sdr_config->tx_device_args), &tx_rate) == 0)
					LOGP(DSDR, LOGL_INFO, "TX device supports rate: %d Hz\n", tx_rate);
				sdr_rate_info_free(&rates);
			}
		}
#endif
	}

	/* Query RX device */
	if (sdr_config->rx_device_args && sdr_config->rx_device_args[0]) {
#ifdef HAVE_SOAPY
		if (!rx_rate && sdr_config->rx_soapy) {
			double min_if_bw = 0;
			LOGP(DSDR, LOGL_INFO, "Querying RX SoapySDR device...\n");
			if (soapy_query_device_info(sdr_config->rx_device_args, 1, sdr_config->rx_channel, &rates, &bw_info) == 0) {
				min_if_bw = bw_info.min_rate;
				if (sdr_select_optimal_rate(sdr_config->bandwidth_hint, min_if_bw, split_dsp_rate, &rates, sdr_device_rule(SDR_API_SOAPY, sdr_config->rx_device_args), &rx_rate) == 0) {
					LOGP(DSDR, LOGL_INFO, "RX device: selected rate %d Hz\n", rx_rate);
					if (bw_info.num_rates > 0 || bw_info.is_continuous) {
						if (soapy_select_bandwidth(sdr_config->bandwidth_hint, &bw_info, &rx_bw) == 0)
							LOGP(DSDR, LOGL_INFO, "RX device: selected bandwidth %.0f Hz\n", rx_bw);
					}
				}
				sdr_rate_info_free(&rates);
			}
			sdr_rate_info_free(&bw_info);
		}
#endif
#ifdef HAVE_UHD
		if (!rx_rate && sdr_config->rx_uhd) {
			LOGP(DSDR, LOGL_INFO, "Querying RX UHD device for supported rates...\n");
			if (uhd_query_sample_rates(sdr_config->rx_device_args, 1, sdr_config->rx_channel, &rates) == 0) {
				if (sdr_select_optimal_rate(sdr_config->bandwidth_hint, 0, split_dsp_rate, &rates, sdr_device_rule(SDR_API_UHD, sdr_config->rx_device_args), &rx_rate) == 0)
					LOGP(DSDR, LOGL_INFO, "RX device supports rate: %d Hz\n", rx_rate);
				sdr_rate_info_free(&rates);
			}
		}
#endif
	}
#ifdef HAVE_RTLSDR
	/* the RTL's exact rates (no device args needed: the first stick) */
	if (!rx_rate && sdr_config->rx_rtl && rtl_query_rates(&rates) == 0) {
		if (sdr_select_optimal_rate(sdr_config->bandwidth_hint, 0, split_dsp_rate, &rates, sdr_device_rule(SDR_API_RTL, NULL), &rx_rate) == 0)
			LOGP(DSDR, LOGL_INFO, "RX device (RTL-SDR): selected rate %d Hz\n", rx_rate);
		sdr_rate_info_free(&rates);
	}
#endif

	/* Store auto-selected bandwidths for later use */
	sdr_config->tx_auto_bandwidth = tx_bw;
	sdr_config->rx_auto_bandwidth = rx_bw;

	/* Set TX/RX rates if found */
	if (tx_rate > 0 && sdr_config->tx_samplerate == 0)
		sdr_config->tx_samplerate = tx_rate;
	if (rx_rate > 0 && sdr_config->rx_samplerate == 0)
		sdr_config->rx_samplerate = rx_rate;
	/* the master rate below from the rates in use: a given
	 * --sdr-tx/rx-samplerate, else the selected one */
	if (sdr_config->tx_samplerate > 0)
		tx_rate = sdr_config->tx_samplerate;
	if (sdr_config->rx_samplerate > 0)
		rx_rate = sdr_config->rx_samplerate;

	/* Set master SDR rate for the sdr.c open check.
	 * When user specified -s, DSP rate is fixed, so master rate
	 * must be >= DSP rate.  Use the smaller of TX/RX (both are
	 * already >= DSP rate thanks to split_dsp_rate constraint).
	 * When user did NOT specify -s, DSP rate will be adjusted
	 * to match, so use the smaller rate. */
	if (tx_rate > 0 && rx_rate > 0) {
		selected_rate = (tx_rate < rx_rate) ? tx_rate : rx_rate;
		LOGP(DSDR, LOGL_NOTICE, "Split mode: TX=%d Hz, RX=%d Hz, DSP=%d Hz (no resample on %s path)\n",
		     tx_rate, rx_rate, selected_rate, (tx_rate < rx_rate) ? "TX" : "RX");
	} else if (tx_rate > 0) {
		selected_rate = tx_rate;
		LOGP(DSDR, LOGL_NOTICE, "Split mode: TX=%d Hz, DSP=%d Hz\n", tx_rate, selected_rate);
	} else if (rx_rate > 0) {
		selected_rate = rx_rate;
		LOGP(DSDR, LOGL_NOTICE, "Split mode: RX=%d Hz, DSP=%d Hz\n", rx_rate, selected_rate);
	}

	if (selected_rate > 0)
		sdr_config->samplerate = selected_rate;
}

/* The rate of the device selected from what it offers (one device) */
static void sdr_configure_auto_rate_unified(int samplerate)
{
	sdr_rate_info_t rates = {0};
	int have_rates = 0;
	int selected_rate = 0;
	/* Unified mode: query single device */
#if defined(HAVE_UHD) || defined(HAVE_SOAPY)
	const char *dev_args = sdr_config->device_args;
#endif
	sdr_rate_info_t bw_info = {0};
	double min_if_bw = 0;
	double auto_bw = 0;

#ifdef HAVE_SOAPY
	if (!have_rates && sdr_config->soapy) {
		LOGP(DSDR, LOGL_INFO, "Querying SoapySDR device...\n");
		have_rates = (soapy_query_device_info(dev_args, 0, sdr_config->channel, &rates, &bw_info) == 0);
		if (have_rates)
			min_if_bw = bw_info.min_rate;
	}
#endif
#ifdef HAVE_UHD
	if (!have_rates && sdr_config->uhd) {
		LOGP(DSDR, LOGL_INFO, "Querying UHD device for supported rates...\n");
		have_rates = (uhd_query_sample_rates(dev_args, 0, sdr_config->channel, &rates) == 0);
	}
#endif
#ifdef HAVE_RTLSDR
	if (!have_rates && sdr_config->rtl)
		have_rates = (rtl_query_rates(&rates) == 0);
#endif

	if (have_rates) {
		if (sdr_config->samplerate_given) {
			/* User set -s: find SDR rate that is integer multiple of DSP rate */
			LOGP(DSDR, LOGL_INFO, "User specified DSP rate %d Hz, finding compatible SDR rate\n", samplerate);
			if (sdr_select_optimal_rate(sdr_config->bandwidth_hint, min_if_bw, samplerate, &rates, sdr_config_device_rule(0), &selected_rate) == 0) {
				sdr_config->samplerate = selected_rate;
				LOGP(DSDR, LOGL_NOTICE, "Auto-selected SDR rate: %d Hz (oversample=%dx)\n",
				     selected_rate, selected_rate / samplerate);
#ifdef HAVE_SOAPY
				/* Select optimal bandwidth >= required bandwidth */
				if (bw_info.num_rates > 0 || bw_info.is_continuous) {
					if (soapy_select_bandwidth(sdr_config->bandwidth_hint, &bw_info, &auto_bw) == 0)
						LOGP(DSDR, LOGL_INFO, "Selected bandwidth: %.0f Hz\n", auto_bw);
				}
#endif
			}
		} else {
			/* User didn't set -s: find smallest supported SDR rate */
			LOGP(DSDR, LOGL_INFO, "No explicit DSP rate (-s), finding smallest supported SDR rate\n");
			if (sdr_select_optimal_rate(sdr_config->bandwidth_hint, min_if_bw, sdr_config->rate_unit, &rates, sdr_config_device_rule(0), &selected_rate) == 0) {
				sdr_config->samplerate = selected_rate;
				LOGP(DSDR, LOGL_NOTICE, "Auto-selected SDR rate: %d Hz\n", selected_rate);
				LOGP(DSDR, LOGL_NOTICE, "DSP rate will be adjusted to match (oversample=1, no resampling)\n");
#ifdef HAVE_SOAPY
				/* Select optimal bandwidth >= required bandwidth */
				if (bw_info.num_rates > 0 || bw_info.is_continuous) {
					if (soapy_select_bandwidth(sdr_config->bandwidth_hint, &bw_info, &auto_bw) == 0)
						LOGP(DSDR, LOGL_INFO, "Selected bandwidth: %.0f Hz\n", auto_bw);
				}
#endif
			}
		}
		sdr_rate_info_free(&rates);
	} else {
		LOGP(DSDR, LOGL_NOTICE, "Could not query device rates, using default rate %d Hz\n",
		     sdr_config->samplerate);
	}

	/* Store auto-selected bandwidth (same for TX and RX in unified mode) */
	sdr_config->tx_auto_bandwidth = auto_bw;
	sdr_config->rx_auto_bandwidth = auto_bw;
	sdr_rate_info_free(&bw_info);
}

/* Split mode: rate and bandwidth of each direction where none is given */
static void sdr_configure_split_rates(void)
{
	if (sdr_config->tx_samplerate == 0)
		sdr_config->tx_samplerate = sdr_config->samplerate;
	if (sdr_config->rx_samplerate == 0)
		sdr_config->rx_samplerate = sdr_config->samplerate;
	/* Use auto-selected bandwidth if available, else use samplerate */
	if (sdr_config->tx_bandwidth == 0.0) {
		if (sdr_config->tx_auto_bandwidth > 0)
			sdr_config->tx_bandwidth = sdr_config->tx_auto_bandwidth;
		else
			sdr_config->tx_bandwidth = (double)sdr_config->tx_samplerate;
	}
	if (sdr_config->rx_bandwidth == 0.0) {
		if (sdr_config->rx_auto_bandwidth > 0)
			sdr_config->rx_bandwidth = sdr_config->rx_auto_bandwidth;
		else
			sdr_config->rx_bandwidth = (double)sdr_config->rx_samplerate;
	}
}

int sdr_configure(int samplerate)
{
	int have_unified_driver = sdr_config->uhd || sdr_config->soapy || sdr_config->rtl
#ifdef HAVE_RPITX
		|| sdr_config->rpitx
#endif
		;
	int have_split_driver = sdr_config->tx_uhd || sdr_config->tx_soapy ||
#ifdef HAVE_RPITX
	                        sdr_config->tx_rpitx ||
#endif
	                        sdr_config->rx_uhd || sdr_config->rx_soapy || sdr_config->rx_rtl;

	if (!got_init) {
		fprintf(stderr, "sdr_config_init was not called, please fix!\n");
		abort();
	}

	/* channels on a backend: the device and its options are the backend's */
	if (sdr_config->backend) {
		if (have_unified_driver || have_split_driver) {
			fprintf(stderr, "--sdr-backend: the backend owns the device, do not select a driver as well\n");
			exit(EXIT_FAILURE);
		}
		if (sdr_config->rx_file || sdr_config->tx_file) {
			fprintf(stderr, "An IQ file device (--sdr-rx-file, --sdr-tx-file) is the device: no --sdr-backend with it\n");
			exit(1);
		}
		return 1;
	}

	/* an IQ file as a direction's device (sdr_file.c): RX its rate and centre, TX the summed band with
	 * its centre; the other direction a file too, none, or live (split: --sdr-tx-uhd ... / --sdr-rx-rtl ...) */
	if ((sdr_config->rx_file || sdr_config->tx_file) && sdr_configure_file(samplerate, have_unified_driver))
		return 1;

	/* no sdr selected -> return 0 */
	if (!have_unified_driver && !have_split_driver)
		return 0;

	sdr_configure_unified_driver();

	/* tx_only/rx_only cannot be combined with split_mode when using separate TX/RX devices.
	 * However, we allow rx_only with rx-specific driver (e.g., --sdr-rx-soapy) and
	 * tx_only with tx-specific driver (e.g., --sdr-tx-soapy) since that's a valid use case
	 * for RX-only or TX-only SDR devices. */
	if (sdr_config->split_mode)
		sdr_configure_split_one_direction();

	/* one name for one device: with split TX / RX devices it would mix their calibrations */
	if (sdr_config->split_mode && sdr_config->calibration_id) {
		fprintf(stderr, "--sdr-calibration-id names one device; with split TX / RX devices each is found by its serial (or USB port).\n");
		return -EINVAL;
	}

	sdr_configure_check_split_options();

	/* Check mutual exclusivity: unified vs split mode */
	if (sdr_config->split_mode && sdr_config->device_args[0] != '\0') {
		fprintf(stderr, "Cannot use --sdr-device-args with --sdr-tx-device-args or --sdr-rx-device-args (mutually exclusive)\n");
		exit(EXIT_FAILURE);
	}

	/* Validate split mode has at least one device or driver */
	if (sdr_config->split_mode)
		sdr_configure_split_defaults();

	if (sdr_config->samplerate == 0)
		sdr_config->samplerate = samplerate;
	if (sdr_config->bandwidth == 0.0)
		sdr_config->bandwidth = (double)sdr_config->samplerate;

	/* A rate the user gave wins: --sdr-samplerate as given,
	 * else -s sets the SDR rate too (the line above). Auto-selection only
	 * when neither was given. In split mode an unset TX/RX rate is the SDR
	 * rate. */
	if (sdr_config->bandwidth_hint_set && !sdr_config->auto_selection_done
	 && (sdr_config->samplerate_given || sdr_config->sdr_samplerate_given)) {
		if (sdr_config->split_mode) {
			if (sdr_config->tx_samplerate == 0)
				sdr_config->tx_samplerate = sdr_config->samplerate;
			if (sdr_config->rx_samplerate == 0)
				sdr_config->rx_samplerate = sdr_config->samplerate;
		}
		LOGP(DSDR, LOGL_INFO, "SDR sample rate as given: %d Hz (no auto-selection)\n", sdr_config->samplerate);
		sdr_config->auto_selection_done = 1;
	}

	/* Auto-select sample rates if bandwidth hint is set and not already done */
	if (sdr_config->bandwidth_hint_set && !sdr_config->auto_selection_done) {
		LOGP(DSDR, LOGL_INFO, "Auto-selecting SDR sample rate based on bandwidth hint %.0f Hz\n",
		     sdr_config->bandwidth_hint);

		if (sdr_config->split_mode)
			sdr_configure_auto_rate_split(samplerate);
		else
			sdr_configure_auto_rate_unified(samplerate);

		/* Mark auto-selection as done so we don't re-query on second sdr_configure() call */
		sdr_config->auto_selection_done = 1;
	}

	/* Apply split mode sample rate defaults AFTER auto-selection (so they use auto-selected rate) */
	if (sdr_config->split_mode)
		sdr_configure_split_rates();

	/* Update bandwidth to match final sample rate if not explicitly set */
	if (sdr_config->bandwidth == (double)samplerate && sdr_config->samplerate != samplerate) {
		/* Use auto-selected bandwidth if available, else use samplerate */
		if (sdr_config->tx_auto_bandwidth > 0)
			sdr_config->bandwidth = sdr_config->tx_auto_bandwidth;
		else
			sdr_config->bandwidth = (double)sdr_config->samplerate;
	}

	/* sdr selected -> return 1 */
	return 1;
}

/* Weak symbol — applications override to restrict modes */
int __attribute__((weak)) sdr_check_separate_device_support(
    int tx_only, int rx_only, int split_mode)
{
	(void)tx_only;
	(void)rx_only;
	(void)split_mode;
	return 0;  /* Default: allow all modes */
}

const sdr_device_rule_t *sdr_config_device_rule(int tx)
{
	int split = sdr_config->split_mode;
	const char *args = sdr_config->device_args;
	int api;

	if (split && tx && sdr_config->tx_device_args)
		args = sdr_config->tx_device_args;
	if (split && !tx && sdr_config->rx_device_args)
		args = sdr_config->rx_device_args;
	if ((!tx && sdr_config->rx_file) || (tx && sdr_config->tx_file))
		api = SDR_API_FILE;
	else if (tx && (sdr_config->rpitx || sdr_config->tx_rpitx))
		api = SDR_API_RPITX;
	else if (!tx && (split ? sdr_config->rx_rtl : sdr_config->rtl))
		api = SDR_API_RTL;
	else if (split ? (tx ? sdr_config->tx_uhd : sdr_config->rx_uhd) : sdr_config->uhd)
		api = SDR_API_UHD;
	else
		api = SDR_API_SOAPY;
	return sdr_device_rule(api, args);
}

sdr_mode_t sdr_get_mode(void)
{
	if (sdr_config->tx_only) return SDR_MODE_TX_ONLY;
	if (sdr_config->rx_only) return SDR_MODE_RX_ONLY;
	if (sdr_config->split_mode) return SDR_MODE_SPLIT;
	return SDR_MODE_SINGLE;
}



/* Free rate info structure */
void sdr_rate_info_free(sdr_rate_info_t *info)
{
	if (!info)
		return;
	if (info->rates) {
		free(info->rates);
		info->rates = NULL;
	}
	info->num_rates = 0;
}

/* Check if a rate is supported by the device */
static int rate_is_supported(const sdr_rate_info_t *info, double rate)
{
	int i;

	if (info->is_continuous) {
		return (rate >= info->min_rate && rate <= info->max_rate);
	} else {
		for (i = 0; i < info->num_rates; i++) {
			if (fabs(info->rates[i] - rate) < 1.0)
				return 1;
		}
		return 0;
	}
}

/* Find smallest supported rate >= min_rate */
static double find_smallest_supported(const sdr_rate_info_t *info, double min_rate)
{
	int i;
	double best = 0;

	if (info->is_continuous) {
		/* For continuous range, just use min_rate if it's within range */
		if (min_rate >= info->min_rate && min_rate <= info->max_rate)
			return min_rate;
		if (min_rate < info->min_rate)
			return info->min_rate;
		return 0; /* min_rate exceeds max supported */
	}

	/* For discrete rates, find smallest >= min_rate */
	for (i = 0; i < info->num_rates; i++) {
		if (info->rates[i] >= min_rate) {
			if (best == 0 || info->rates[i] < best)
				best = info->rates[i];
		}
	}
	return best;
}

/**
 * Select optimal SDR sample rate
 *
 * @param min_bandwidth  Minimum required bandwidth (Hz)
 * @param min_if_bw      Minimum IF bandwidth supported by device (Hz), 0 if no constraint
 * @param dsp_rate       DSP sample rate (Hz), 0 if not set by user
 * @param info           Device rate capabilities
 * @param out_rate       Output: selected SDR rate
 * @return 0 on success, -1 on failure
 */
int sdr_select_optimal_rate(double min_bandwidth, double min_if_bw, int dsp_rate, const sdr_rate_info_t *info, const sdr_device_rule_t *rule, int *out_rate)
{
	double usable = 2.0 * rule->usable_fraction;	/* the usable part of the rate, both sides */
	double min_required;
	int multipliers[] = {1, 2, 4, 8, 16, 32, 64};
	int num_mult = sizeof(multipliers) / sizeof(multipliers[0]);
	int best_rate = 0;
	int i;
	double candidate;

	if (!info || !out_rate)
		return -1;

	/* Minimum rate from bandwidth requirement */
	min_required = min_bandwidth / usable;

	/* If device has minimum IF bandwidth, sample rate must be >= that
	 * (because IF bandwidth is typically set to sample rate) */
	if (min_if_bw > 0 && min_if_bw > min_required) {
		LOGP(DSDR, LOGL_INFO, "Rate selection: min_bandwidth=%.0f Hz, min_required=%.0f Hz, min_if_bw=%.0f Hz\n",
		     min_bandwidth, min_required, min_if_bw);
		LOGP(DSDR, LOGL_INFO, "Device min IF bandwidth %.0f Hz > min_required, using IF bandwidth as floor\n",
		     min_if_bw);
		min_required = min_if_bw;
	} else {
		LOGP(DSDR, LOGL_INFO, "Rate selection: min_bandwidth=%.0f Hz, min_required=%.0f Hz (bandwidth/%.2f, %s)\n",
		     min_bandwidth, min_required, usable, rule->name);
	}

	/* If DSP rate is set, SDR rate must be integer multiple */
	if (dsp_rate > 0) {
		LOGP(DSDR, LOGL_INFO, "DSP rate set to %d Hz, finding integer multiple SDR rate\n", dsp_rate);

		/* Ensure min_required is at least dsp_rate */
		if (min_required < dsp_rate)
			min_required = dsp_rate;

		/* Try integer multiples of DSP rate */
		for (i = 0; i < num_mult; i++) {
			candidate = (double)dsp_rate * multipliers[i];

			/* Must meet minimum requirement */
			if (candidate < min_required) {
				LOGP(DSDR, LOGL_DEBUG, "  Candidate %d Hz (x%d) < min_required %.0f Hz, skipping\n",
				     (int)candidate, multipliers[i], min_required);
				continue;
			}

			/* Must be supported by device */
			if (!rate_is_supported(info, candidate)) {
				LOGP(DSDR, LOGL_DEBUG, "  Candidate %d Hz (x%d) not supported by device, skipping\n",
				     (int)candidate, multipliers[i]);
				continue;
			}

			/* First valid candidate is smallest */
			best_rate = (int)candidate;
			LOGP(DSDR, LOGL_INFO, "  Selected SDR rate: %d Hz (x%d oversample)\n",
			     best_rate, multipliers[i]);
			break;
		}

		/* If no integer multiple works, try any supported rate */
		if (best_rate == 0) {
			double any_rate = find_smallest_supported(info, min_required);
			if (any_rate > 0) {
				best_rate = (int)any_rate;
				LOGP(DSDR, LOGL_NOTICE, "No integer multiple of DSP rate %d available, using %d Hz\n",
				     dsp_rate, best_rate);
				LOGP(DSDR, LOGL_NOTICE, "Warning: Non-integer oversample ratio may cause audio artifacts\n");
			}
		}
	} else {
		/* No DSP rate constraint - find smallest supported rate >= min_required */
		LOGP(DSDR, LOGL_INFO, "No DSP rate constraint, finding smallest supported rate >= %.0f Hz\n", min_required);

		double rate = find_smallest_supported(info, min_required);
		if (rate > 0) {
			best_rate = (int)rate;
			LOGP(DSDR, LOGL_INFO, "  Selected rate: %d Hz (will set DSP rate to match)\n", best_rate);
		}
	}

	if (best_rate == 0) {
		LOGP(DSDR, LOGL_ERROR, "No suitable sample rate found! Device range: %.0f - %.0f Hz, required: >= %.0f Hz\n",
		     info->min_rate, info->max_rate, min_required);
		return -1;
	}

	*out_rate = best_rate;
	return 0;
}

void sdr_config_directions(int tx, int rx)
{
	if (!sdr_config)
		return;
	sdr_config->dir_given = 1;
	sdr_config->dir_tx = tx;
	sdr_config->dir_rx = rx;
}

/* sdr_open() calls it, the devices chosen (sdr_configure()) */
int sdr_config_apply_directions(void)
{
	if (!sdr_config || !sdr_config->dir_given)
		return 0;
	if ((sdr_config->rtl && sdr_config->dir_tx && !sdr_config->tx_file) || (sdr_config->rpitx && sdr_config->dir_rx && !sdr_config->rx_file)) {
		LOGP(DSDR, LOGL_ERROR, "%s, but the program is to %s. Use another radio for this, or change -T / -R.\n",
		     sdr_config->rtl ? "An RTL-SDR only receives" : "rpitx only sends", sdr_config->rtl ? "send" : "receive");
		return -1;
	}
	/* given (--sdr-tx-only / --sdr-rx-only) or the IQ file device's: they win */
	if (sdr_config->tx_only || sdr_config->rx_only)
		return 0;
	if (sdr_config->dir_tx && sdr_config->dir_rx)
		return 0;
	if (sdr_config->dir_rx) {
		sdr_config->rx_only = 1;
		LOGP(DSDR, LOGL_NOTICE, "RX only (-R): no TX device.\n");
		return 0;
	}
	/* TX only: the TX takes its time from the RX stream where it is time
	 * stamped (uhd/soapy_get_tosend()); without the stream it falls back to
	 * send() pacing without time stamps. Keep the stream there, as a clock. */
	if (!sdr_config->backend && !sdr_config->split_mode && sdr_config->timestamps
	 && (sdr_config->uhd || sdr_config->soapy) && !sdr_config->tx_file && !sdr_config->rx_file) {
		sdr_config->rx_clock_only = 1;
		/* SoapySDR: decided when the device is open (soapy_open()) */
		if (sdr_config->uhd)
			LOGP(DSDR, LOGL_NOTICE, "TX only (-T): the RX stream stays as the clock of the time-stamped TX; nothing is received.\n");
		return 0;
	}
	sdr_config->tx_only = 1;
	LOGP(DSDR, LOGL_NOTICE, "TX only (-T): no RX device.\n");
	return 0;
}

/**
 * Set bandwidth hint for auto rate selection
 *
 * Called by applications before sdr_configure() to declare bandwidth requirements.
 *
 * @param max_deviation   Maximum FM deviation (Hz)
 * @param max_modulation  Maximum modulation bandwidth (Hz)
 * @param num_channels    Number of channels
 * @param channel_spacing Channel spacing (Hz), 0 for single channel
 */
void sdr_config_set_bandwidth(double max_deviation, double max_modulation, int num_channels, double channel_spacing)
{
	double channel_bw;
	double total_bw;

	if (!sdr_config) {
		LOGP(DSDR, LOGL_ERROR, "sdr_config_set_bandwidth called before sdr_config_init!\n");
		return;
	}

	/* Per-channel bandwidth: 2 * (deviation + modulation) */
	channel_bw = 2.0 * (max_deviation + max_modulation);

	/* Total bandwidth for all channels */
	if (num_channels > 1 && channel_spacing > 0) {
		/* Multiple channels: span from first to last + channel bandwidth */
		total_bw = (num_channels - 1) * channel_spacing + channel_bw;
	} else {
		total_bw = channel_bw;
	}

	sdr_config->bandwidth_hint = total_bw;
	sdr_config->bandwidth_hint_set = 1;

	LOGP(DSDR, LOGL_INFO, "Bandwidth hint set: %.0f Hz total (%d channels, %.0f Hz each, spacing %.0f Hz)\n",
	     total_bw, num_channels, channel_bw, channel_spacing);
	LOGP(DSDR, LOGL_INFO, "  Per-channel: 2 * (%.1f deviation + %.1f modulation) = %.0f Hz\n",
	     max_deviation, max_modulation, channel_bw);
}


/**
 * Early SDR rate selection - call BEFORE creating senders
 *
 * This function sets the bandwidth hint and calls sdr_configure() to select
 * the optimal SDR sample rate. If auto-selection finds a rate different from
 * the default dsp_samplerate, it updates the passed dsp_samplerate pointer.
 *
 * @param required_bandwidth  Pre-calculated required bandwidth (Hz)
 * @param dsp_samplerate      Pointer to DSP sample rate (updated if auto-selected)
 * @return 0 if no SDR selected, 1 if SDR configured, <0 on error
 */
int sdr_select_rate(double required_bandwidth, int *dsp_samplerate)
{
	int rc;
	int original_rate;

	if (!sdr_config || !dsp_samplerate) {
		LOGP(DSDR, LOGL_ERROR, "sdr_select_rate: invalid parameters\n");
		return -EINVAL;
	}

	original_rate = *dsp_samplerate;

	LOGP(DSDR, LOGL_INFO, "=== SDR Rate Selection ===\n");
	LOGP(DSDR, LOGL_INFO, "Required bandwidth: %.0f Hz (%.1f kHz)\n",
	     required_bandwidth, required_bandwidth / 1e3);
	LOGP(DSDR, LOGL_INFO, "Initial DSP rate: %d Hz\n", original_rate);
	LOGP(DSDR, LOGL_INFO, "User set -s: %s, User set --sdr-samplerate: %s\n",
	     sdr_config->samplerate_given ? "YES" : "NO",
	     sdr_config->sdr_samplerate_given ? "YES" : "NO");

	/* Set bandwidth hint directly (pre-calculated by caller) */
	sdr_config->bandwidth_hint = required_bandwidth;
	sdr_config->bandwidth_hint_set = 1;

	/* Call sdr_configure to do the actual rate selection */
	rc = sdr_configure(original_rate);
	if (rc < 0) {
		LOGP(DSDR, LOGL_ERROR, "sdr_configure failed!\n");
		return rc;
	}
	if (rc == 0) {
		LOGP(DSDR, LOGL_DEBUG, "No SDR selected\n");
		return 0;
	}

	/* Check if auto-selection changed the rate */
	if (!sdr_config->samplerate_given && !sdr_config->sdr_samplerate_given &&
	    sdr_config->bandwidth_hint_set && sdr_config->samplerate != original_rate) {
		LOGP(DSDR, LOGL_NOTICE, "Auto-selected SDR rate: %d Hz (was %d Hz)\n",
		     sdr_config->samplerate, original_rate);
		LOGP(DSDR, LOGL_NOTICE, "Updating DSP rate to match SDR rate (oversample=1, no resampling)\n");
		*dsp_samplerate = sdr_config->samplerate;
	} else {
		LOGP(DSDR, LOGL_INFO, "Using DSP rate: %d Hz, SDR rate: %d Hz\n",
		     *dsp_samplerate, sdr_config->samplerate);
	}

	LOGP(DSDR, LOGL_INFO, "=== SDR Rate Selection Complete ===\n");
	return 1;
}

/* The USB speed (Mbit/s, from sysfs) of the SDR on the bus: the slowest of
 * the devices of these vendors (USB vendor IDs); 0 if none is found (a
 * network device, another vendor). */
static int sdr_usb_speed(const char *const *vendors)
{
	DIR *dir = opendir("/sys/bus/usb/devices");
	struct dirent *de;
	int best = 0;

	if (!dir)
		return 0;
	while ((de = readdir(dir))) {
		char path[512], buf[32];
		FILE *fp;
		int v, match = 0;

		snprintf(path, sizeof(path), "/sys/bus/usb/devices/%s/idVendor", de->d_name);
		fp = fopen(path, "r");
		if (!fp)
			continue;
		if (fgets(buf, sizeof(buf), fp))
			for (v = 0; vendors[v]; v++)
				if (!strncmp(buf, vendors[v], 4))
					match = 1;
		fclose(fp);
		if (!match)
			continue;
		snprintf(path, sizeof(path), "/sys/bus/usb/devices/%s/speed", de->d_name);
		fp = fopen(path, "r");
		if (!fp)
			continue;
		if (fgets(buf, sizeof(buf), fp) && atoi(buf) > 0 && (!best || atoi(buf) < best))
			best = atoi(buf);
		fclose(fp);
	}
	closedir(dir);
	return best;
}

int sdr_rx_widest_rate(int base, int max_wanted, sdr_rate_widest_t *info)
{
	sdr_rate_info_t rates = { 0 };
	int have = 0, best = 0, i, bytes, speed;
	double dev_max, bus_max, practical;

	memset(info, 0, sizeof(*info));
	if (!sdr_config)
		return -EINVAL;
#ifdef HAVE_SOAPY
	if (!have && sdr_config->soapy) {
		sdr_rate_info_t bw = { 0 };

		have = (soapy_query_device_info(sdr_config->device_args, SOAPY_SDR_RX, sdr_config->channel, &rates, &bw) == 0);
		sdr_rate_info_free(&bw);
	}
#endif
#ifdef HAVE_UHD
	if (!have && sdr_config->uhd)
		have = (uhd_query_sample_rates(sdr_config->device_args, 0, sdr_config->channel, &rates) == 0);
#endif
#ifdef HAVE_RTLSDR
	if (!have && sdr_config->rtl)
		have = (rtl_query_rates(&rates) == 0);
#endif
	if (!have) {
		snprintf(info->why, sizeof(info->why), "the device's rates cannot be queried");
		return -EIO;
	}
	/* the bus: bytes per sample on the wire (8 bit IQ for the RTL2832, 16 bit
	 * else), what a USB 2 / 3 link carries in practice, half of it used */
	bytes = (sdr_config->rtl || (sdr_config->soapy && strstr(sdr_config->device_args, "rtlsdr"))) ? 2 : 4;
	{
		/* the device's vendor (Ettus, Realtek RTL2832, Lime / Great Scott
		 * / Airspy, Nuand); not known: all of them, the slowest */
		static const char *const ettus[] = { "2500", NULL }, *const rtl[] = { "0bda", NULL },
			*const lime[] = { "1d50", "0403", NULL },
			*const any[] = { "2500", "0bda", "1d50", "0403", "2cf0", NULL };
		const char *const *v = any;

		if (sdr_config->uhd)
			v = ettus;
		else if (sdr_config->rtl || strstr(sdr_config->device_args, "rtlsdr"))
			v = rtl;
		else if (strstr(sdr_config->device_args, "lime"))
			v = lime;
		speed = sdr_usb_speed(v);
	}
	if (speed >= 5000)
		practical = 300e6;
	else
		practical = 35e6;	/* USB 2, also when unknown */
	bus_max = 0.5 * practical / bytes;
	/* the device: below its top rate (the RTL2832 drops samples at 3.2 MS/s) */
	dev_max = rates.is_continuous ? rates.max_rate : 0.0;
	for (i = 0; i < rates.num_rates; i++)
		if (rates.rates[i] > dev_max)
			dev_max = rates.rates[i];
	dev_max *= 0.8;
	info->device_max = dev_max;
	info->bus_max = bus_max;
	info->usb_speed = speed;
	info->bytes_per_sample = bytes;
	if (rates.is_continuous) {
		/* base * 2^k */
		for (double r = base; r <= max_wanted && r <= dev_max && r <= bus_max && r <= rates.max_rate; r *= 2)
			if (r >= rates.min_rate)
				best = (int)r;
	} else {
		for (i = 0; i < rates.num_rates; i++) {
			double r = rates.rates[i];

			if (r <= max_wanted && r <= dev_max && r <= bus_max && r >= base && r > best)
				best = (int)r;
		}
		/* none that small (an RTL2832 lists 1.024 MS/s, not 1): the
		 * smallest above it within the limits */
		if (!best) {
			for (i = 0; i < rates.num_rates; i++) {
				double r = rates.rates[i];

				if (r > max_wanted && r <= dev_max && r <= bus_max && (!best || r < best))
					best = (int)r;
			}
		}
	}
	sdr_rate_info_free(&rates);
	if (!best) {
		snprintf(info->why, sizeof(info->why), "no rate from %d Hz up within the device's %.0f Hz (80 %% of its top) and the bus's %.0f Hz (half of USB %s at %d bytes per sample)",
			 base, dev_max, bus_max, (speed >= 5000) ? "3" : "2", bytes);
		return -EINVAL;
	}
	info->rate = best;
	info->bus_load = (double)best * bytes / practical;
	return best;
}
