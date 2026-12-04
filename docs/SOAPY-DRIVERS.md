# What SoapySDR drivers really do, call by call (for libsdr's soapy.c)

Read-only study of the driver sources (nothing was built or run). The caller is
`~/projects/osmocom-analog-trx/src/libsdr/soapy.c` (CF32, one channel, `activateStream(flags 0, time 0)`,
`readStream` with a 0 timeout, `writeStream` with a 1 s timeout plus `HAS_TIME` when timestamps are on,
`readStreamStatus` with a 0 timeout, and most setters verified by their getter).

Sources (paths are relative to `scratchpad/soapy-src/` unless they are absolute):

| column | source read | installed here (Debian/local) |
|---|---|---|
| SoapySDR defaults | SoapySDR-core/SoapySDR master cf0c0eb, `lib/Device.cpp`, `lib/DeviceC.cpp` | libsoapysdr 0.8.1-5 (the same default code for these calls [inferred]) |
| UHD | SoapyUHD 162df5c (master) | soapysdr0.8-module-uhd 0.4.1, libuhd 4.8.0 |
| PlutoUp | SoapyPlutoSDR upstream 0496575 | not installed |
| PlutoPG | github.com/pgreenland/SoapyPlutoSDR c16932b (pgreenland fork, timestamps) | /usr/local/lib/SoapySDR/modules0.8/libPlutoSDRSupport.so, libiio 0.26, libad9361 0.3 |
| LMS7 | LimeSuite 3c53defa, SoapyLMS7 | soapysdr0.8-module-lms7 / liblimesuite 23.11 |
| LimeNG | LimeSuiteNG 3a4d157, plugins/soapysdr | not installed |
| BladeRF | SoapyBladeRF 14c165f | module 0.4.2, libbladeRF 2024.05 |
| XTRX | libxtrx d9599fb, soapy/ (Fairwaves) | not installed |
| HackRF | SoapyHackRF 0b8d3f6 | module 0.3.4, libhackrf 2024.02.1 |
| RTL | SoapyRTLSDR 2085cbd | module 0.3.3, librtlsdr 2.0.3 (the osmocom one: its exported symbols match exactly) |
| RedPitaya | SoapyRedPitaya b095e5b | module 0.1.1 |
| Remote | SoapyRemote bd10a2e (client) | module 0.5.2 |
| Airspy, AirspyHF, SDRPlay3, NetSDR, Audio | SoapyAirspy 9a906ca, SoapyAirspyHF 0b3daf0, SoapySDRPlay3 48bd8b4, SoapyNetSDR 14b6e71, SoapyAudio fe708b4 | airspy 0.2.0, audio 0.1.1 installed; the others are not |

The cells follow the master clones. Where the installed release differs in a way that matters, a footnote says so
(footnotes RTL-V, HRF-V, ASP-V; the BladeRF intro; the UHD and Remote "H" sections).

## 1. Legend

| code | meaning |
|---|---|
| **Y** | implemented: does what the API says and reads back real values |
| **P** | partly: works with a restriction, quirk or bug (see the footnote) |
| **I** | accepted but ignored: the driver has the call, it returns success (C API 0), and nothing happens or the value is dropped |
| **E** | returns an error code (`SOAPY_SDR_NOT_SUPPORTED` and similar) |
| **T** | throws; the C API turns that into -1, NAN, NULL, `npos` or `SOAPY_SDR_STREAM_ERROR` and sets `SoapySDRDevice_lastError()` |
| **D** | not overridden: SoapySDR's default runs (see below) |
| **?** | could not tell from the source |
| **L** | (`setFrequency.OFFSET` row only) the LO is moved by OFFSET and nothing compensates: the signal sits OFFSET away from the centre. The overall getter shows f+OFFSET, so a check can see it |
| **M** | (`setFrequency.OFFSET` row only) mistune: the remainder goes into a component that is not a Hz tuner (RTL CORR in ppm), and the getter hides it |

A number after the letter is a footnote of that driver in the appendix. Column X's footnote `n` is **X-n**; for
HackRF it is **HRF-n**, for Airspy **ASP-n** and for RTL **RTL-n**. A full id (e.g. `PlutoUp-3` in the PlutoPG
column) points at another driver's footnote.

### What "D" does: SoapySDR's defaults (Device.cpp, master cf0c0eb)

- **Inert defaults (silent, success):**
  - These setters do nothing and the C API returns 0: `setAntenna` :167, `setSampleRate` :516, `setBandwidth` :545,
    `setClockSource` :609, `setGainMode` :282, `setDCOffsetMode` :186, `setDCOffset` :201, `setIQBalance` :216,
    named `setFrequency(name)` :400 and named `setGain(name)` :318. `setHardwareTime` :648 forwards only `what=="CMD"`,
    to a no-op.
  - These getters return empty values: `getAntenna` "", `getClockSource` "", `getSampleRate` / `getBandwidth` 0,
    `getFrequency(name)` 0, `hasGainMode` / `hasDCOffsetMode` / `hasIQBalance` / `hasHardwareTime` false,
    `getHardwareTime` 0, `getNumChannels` 0, `getStreamArgsInfo` empty, and `getStreamMTU` **1024** :95.
  - `activateStream` / `deactivateStream` return 0 when flags==0, else NOT_SUPPORTED :101-109.
  - `readStream`, `writeStream` and `readStreamStatus` return NOT_SUPPORTED :111-124.
- **Composite defaults (they call the driver's own component methods, so they can work, or do the wrong thing):**
  - Overall `setFrequency(dir,ch,f,args)` :360-398 walks `listFrequencies()` in order:
    - the first component gets f+OFFSET;
    - every later component gets the remainder (f minus what the earlier ones read back);
    - a component named in `args` is set to that value instead, or skipped with "IGNORE".
    - The remainder lands in the **next listed component whatever it is**: CORR in ppm on RTL-SDR. With one component
      it is lost.
  - Overall `getFrequency` :405 = the **sum** of all components (including a CORR ppm value!).
  - Overall `setGain` :292 spreads the gain over `listGains()` (RX: the first element first, TX: the last first).
    `getGain` :323 = sum(element − element minimum). `getGainRange` :345 = (0, sum of spans). The overall range
    therefore starts at 0 even when the elements have non-zero minimums.
  - `getFrequencyRange` :429 = the RF range widened by the later components' ranges, clipped to ±bandwidth/2.
  - `getSampleRateRange` / `getBandwidthRange` :531 / :560 = each list entry as a [x,x] range.
  - `has/set/getFrequencyCorrection` :241-267 use a "CORR" component when one is listed. Without one,
    `setFrequencyCorrection` is a silent no-op.
- **C API facts (DeviceC.cpp) that matter for verification:**
  - A void setter returns 0 unless the driver throws, so **0 never proves "applied"**.
  - A throwing getter returns NAN (`getFrequency`, `getSampleRate`, `getGain`, `getBandwidth`), NULL (`getAntenna`,
    `getClockSource`, `getDriverKey`, lists), `npos` (`getStreamMTU`, `getNumChannels`) or -1 (`getHardwareTime`).
  - `fabs(NAN - x) > tol` is **false**, so a NAN readback passes soapy.c's checks.
  - `strcasecmp(x, NULL)` crashes.

## 2. Call tables

### Identity

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `make` | Y 1 | P 1 | P 1 | Y 1 | Y 1 | Y 1 | Y 1 | Y 1 | Y 1 | P 1 | Y 2 | Y 1 | Y | Y | P 1 | P 1 |
| `unmake` | D 1 | Y 1 | P 1 | Y 1 | Y 1 | D 2 | D 1 | Y | Y | Y | Y 2 | Y | Y | Y | Y | Y |
| `enumerate` | Y 2 | Y 2 | P 2 | Y 1 | Y 1 | Y | Y 1 | Y 1 | Y 1 | P 1 | Y 2 | Y 1 | Y | Y 1 | Y 1 | P 1 |
| `getDriverKey` | Y 2 | Y 3 | Y PlutoUp-3 | P 2 | Y 2 | Y | P 2 | Y | Y | Y 2 | Y 1 | Y | Y | Y 1 | Y 1 | Y |
| `getHardwareKey` | Y | P 3 | P PlutoUp-3 | Y 2 | Y 2 | Y 3 | P 2 | Y 2 | Y 2 | Y 2 | Y 1 | P 1 | Y | Y 1 | Y 1 | Y |
| `getHardwareInfo` | Y 2 | Y 3 | Y PlutoUp-3 | Y 2 | Y 2 | Y | I 2 | Y 2 | P 2 | D | Y 1 | P 1 | P 1 | Y | I 1 | Y |
| `getNumChannels` | Y | P 4 | P PlutoUp-4 | Y 2 | Y 2 | Y | P 2 | Y 3 | Y 3 | Y | Y 1 | Y | Y | Y 1 | Y | Y |

### Streams

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `getStreamArgsInfo` | Y 3 | P 5 | P 3 | P 3 | P 3 | P 4 | P 3 | Y 4 | Y 4 | D 3 | P 3 | P 2 | Y 2 | Y 2 | D 2 | Y 2 |
| `setupStream` | Y 3 | Y 4,5,6 | Y 3,PlutoUp-4 | Y 3 | P 3 | Y 4 | P 3 | Y 4 | Y 4 | P 3 | Y 3 | Y 2 | Y 2 | P 2 | P 2 | Y 2 |
| `getStreamMTU` | Y 3 | Y 7 | Y 4 | Y 3 | P 3 | Y 5 | P 4 | Y 4 | Y 4 | D 3 | Y 4 | Y 2 | P 2 | P 2 | Y 2 | Y 2 |
| `activateStream` | Y 4 | Y 6 | Y 5 | P 4 | P 4 | P 6 | P 5 | P 5 | P 5 | P 4 | Y 1,5 | P 3 | Y | Y | P 3 | Y 3 |
| `deactivateStream` | Y 4 | Y 6 | Y 5 | Y 4 | Y 4 | P 6 | Y 5 | Y 5 | Y | Y 4 | Y 1,5 | Y | Y | I 3 | Y 3 | Y |
| `closeStream` | Y 5 | Y 6 | Y PlutoUp-6 | Y 4 | Y 4 | Y | I 5 | Y | Y | Y | Y 1,5 | P 3 | Y | Y 3 | I 3 | Y |
| `readStream` | Y 6 | Y 8 | Y 6 | Y 5 | Y 5 | Y 7 | P 6 | P 6 | Y 6 | P 5 | P 6 | P 3 | Y 3 | Y 4 | P 4 | P 3 |
| `readStream.HAS_TIME` | Y 6 | I 8 | P 6,7 | Y 5,6 | Y 5,6 | Y 8 | P 7 | I 6 | P 7,V | I 5 | P 6 | I 3 | I 3 | I 4 | I 4 | I 3 |
| `readStream.timeout0` | Y 6 | P 8 | P 6 | P 5 | P 5 | P 9 | I 6 | P 6 | Y 6 | Y 5 | Y 6 | Y 3 | Y 3 | Y 4 | P 4 | Y 3 |
| `writeStream` | Y 7 | P 9 | P 8 | Y 7 | Y 7 | P 10 | P 8 | P 7 | D 3 | P 6 | P 7 | D 6 | D | D | D | D |
| `writeStream.HAS_TIME` | Y 7 | I 9 | P 7,8 | P 7,6 | Y 7 | Y 11 | P 9 | I 7 | D 3 | I 6 | Y 7 | D 6 | D | D | D | D |
| `writeStream.END_BURST` | Y 7 | P 9 | P 8 | Y 7 | Y 7 | P 11 | I 9 | I 7 | D 3 | I 6 | P 7 | D 6 | D | D | D | D |
| `readStreamStatus` | P 8 | E 10 | E 9 | P 8 | P 8 | P 12 | I 10 | P 8 | D 3 | D 6 | Y 8 | D 6 | D | D | D | D |

### Frequency and LO offset

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `setFrequency.overall` | Y 9 | D 11 | D PlutoUp-11 | P 9 | P 9 | D 13 | D 11 | D 9 | D 8 | D 7 | Y 1,9 | D 4 | D 4 | P 5 | P 5 | D 4 |
| `setFrequency.OFFSET` | Y 9 | L 11 | L PlutoUp-11 | I 9 | I 9 | L 13 | P 11 | L 9 | M 9 | L 7 | Y 1,9 | L 4 | L 4 | I 5 | I 5 | L 4 |
| `getFrequency` | Y 10 | Y 12 | Y PlutoUp-12 | P 10 | Y 10 | D 14 | D 12 | D 9 | D 9 | D 8 | Y 1 | D 4 | D 4 | P 5 | D 6 | D 4 |
| `listFrequencies` | Y 10 | Y 11 | Y PlutoUp-11 | Y 10 | Y 10 | Y 13 | Y 11 | Y 9 | Y 8 | Y | Y 1 | Y 4 | Y | Y | Y | Y |
| `getFrequencyComponent.RF` | Y 10 | Y 12 | Y PlutoUp-12 | Y 10 | Y 10 | Y 14,15 | P 13 | P 10 | Y 10 | Y 8 | Y 1 | P 4 | Y 4 | Y 5 | D 6 | Y 4 |
| `getFrequencyComponent.BB` | Y 10 | P 12 | P PlutoUp-12 | P 11 | P 11 | I 16 | P 12,14 | I 10 | I 10 | I 8 | Y 1 | I 4 | I | I | D 6 | I |
| `getFrequencyComponent.CORR` | D 10,18 | P 12 | P PlutoUp-12 | T 10 | T 10 | T 16 | T 15 | T 10 | Y 11 | T 8 | Y 1 | I 4 | I | Y 5 | D 6 | I |
| `getFrequencyRange` | Y 11 | P 13 | P PlutoUp-13 | P 12 | P 12 | D 17 | Y 16 | D 11 | D 12,V | D 9 | Y 1 | D 4 | D 5 | Y 6 | Y 7 | D 4 |

### Sample rate

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `setSampleRate` | Y 12 | P 14 | P PlutoUp-14,10 | P 13 | P 13 | P 18,19 | P 17 | Y 12 | Y 13 | P 10 | Y 1 | I 5 | P 6 | P 7 | Y 8 | P 5 |
| `getSampleRate` | Y 12 | Y 15 | Y PlutoUp-15 | Y 13 | P 13 | Y 18 | P 17 | P 12 | Y 13 | P 10 | Y 1 | P 5 | P 6 | Y 7 | Y 8 | P 5 |
| `listSampleRates` | P 13 | P 16 | P PlutoUp-16 | P 14 | P 14 | P 20 | P 18 | P 12 | Y 13 | Y 10 | Y 1 | Y 5 | Y 6 | Y 7 | P 8 | Y 5 |
| `getSampleRateRange` | Y 12 | P 16 | P PlutoUp-16 | Y 14 | Y 14 | P 20 | P 18 | Y 12,V | Y 13 | D | Y 1 | D 5 | D | P 7 | D 8 | D |

### Bandwidth

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `setBandwidth` | Y 14 | Y 17 | Y PlutoUp-17 | P 15 | P 15 | Y 21 | P 19 | P 13 | P 14 | D | Y 1 | D 5 | I 7 | Y 8 | P 9 | I |
| `getBandwidth` | Y 14 | Y 17 | Y PlutoUp-17 | P 15 | P 15 | Y | P 19 | P 13 | P 14 | D | Y 1 | D 5 | I 7 | Y | P 9 | I |
| `listBandwidths` | P 13 | P 17 | P PlutoUp-17 | D 15 | Y 15 | P 21 | D 19 | Y 13 | P 14 | D | Y 1 | P 5 | Y 7 | Y | P 9 | Y |
| `getBandwidthRange` | Y 14 | D 17 | D PlutoUp-17 | P 15 | Y 15 | Y | Y | D 13 | P 14 | D | Y 1 | D 5 | D | Y | D | D |

### Gain

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `setGain` | Y 15 | P 18 | P PlutoUp-18 | P 16 | P 16 | Y 22 | P 20 | Y 14 | D 15 | D 11 | Y 1 | D 7 | D 8 | D 9 | P 10 | I 6 |
| `getGain` | Y 15 | Y 18 | Y PlutoUp-18 | Y 16 | Y 16 | Y | D 20 | D 14 | D 15 | D 11 | Y 1 | D 7 | D 8 | D 9 | P 10 | D 6 |
| `listGains` | Y | Y 18 | Y PlutoUp-18 | Y 16 | Y 16 | Y | Y | Y 14 | Y 15 | D 11 | Y 1 | Y 7 | Y 8 | Y 9 | Y | Y 6 |
| `getGainRange` | Y 15 | P 18 | P PlutoUp-18 | Y 16 | Y 16 | Y 22 | P 20 | D 14 | D 15 | D 11 | Y 1 | D 7 | D 8 | D 9 | Y 10 | D 6 |
| `getGainElementRange` | Y 15 | P 18 | P PlutoUp-18 | Y 16 | Y 16 | Y | Y 21 | P 14 | P 16 | D 11 | Y 1 | Y 7 | Y 8 | Y 9 | Y | P 6 |
| `hasGainMode` | Y 16 | Y 19 | Y PlutoUp-19 | D 16 | D 16 | P 23 | D 22 | D 15 | Y | D | Y 1 | Y | P 8 | Y | D | I 6 |
| `setGainMode` | P 16 | P 19 | P PlutoUp-19 | D 16 | D 16 | P 23 | D 22 | I 15 | P 16 | D | Y 1 | P 7 | P 8 | Y | I | I 6 |

### Antenna

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `setAntenna` | Y | P 20 | P PlutoUp-20 | Y 17 | P 17 | I 24 | P 23 | I 16 | I 17 | D | Y 1 | I 6 | I | P 10 | I | I |
| `getAntenna` | Y | P 20 | P PlutoUp-20 | Y 17 | Y 17 | Y 24 | P 23 | Y 16 | Y 17 | D | Y 1 | Y | Y | Y | Y | Y |
| `listAntennas` | Y | P 20 | P PlutoUp-20 | Y 17 | Y 17 | Y 24 | Y 23 | Y 16 | Y 17 | D | Y 1 | Y | Y | Y | Y | Y |

### Clock and time

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `listClockSources` | Y 17 | D 21 | D PlutoUp-21 | Y 18 | D 18 | Y 25 | P 24 | D 17 | D 18 | D | Y 1 | D 6 | D | D 11 | D | D |
| `setClockSource` | Y 17 | D 21 | D PlutoUp-21 | P 18 | D 18 | P 25 | P 24 | D 17 | D 18 | D | Y 1 | D 6 | D | D 11 | D | D |
| `getClockSource` | Y 17 | D 21 | D PlutoUp-21 | P 18 | D 18 | Y 25 | P 24 | D 17 | D 18 | D | Y 1 | D 6 | D | D | D | D |
| `hasHardwareTime` | Y 17 | D 21 | P 11 | Y 6 | Y 6 | Y | P 25 | D 17 | Y 7 | D | Y 1 | D 6 | D | D | D | D |
| `getHardwareTime` | Y 17 | D 21 | T 11 | P 6 | P 6 | Y 26 | I 25 | D 17 | P 7 | D | Y 1 | D 6 | D | D | D | D |
| `setHardwareTime` | Y 17 | D 21 | T 11 | P 6 | I 6 | P 26 | I 25 | D 17 | P 7 | D | Y 1 | D 6 | D | D | D | D |

### Corrections

| call | UHD | PlutoUp | PlutoPG | LMS7 | LimeNG | BladeRF | XTRX | HackRF | RTL | RedPitaya | Remote | Airspy | AirspyHF | SDRPlay3 | NetSDR | Audio |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| `hasFrequencyCorrection` | D 18 | D 22 | D PlutoUp-22 | D 19 | D 19 | D 27 | D 22 | D 18 | Y 11 | D | Y 1 | D 6 | D | Y | D | D |
| `setFrequencyCorrection` | D 18 | D 22 | D PlutoUp-22 | D 19 | D 19 | D 27 | D 22 | D 18 | P 11 | D | Y 1 | D 6 | D | Y 5 | D | D |
| `hasDCOffsetMode` | Y 19 | Y 23 | Y PlutoUp-23 | Y 20 | Y 20 | D 27 | Y 26 | Y 18 | Y 19 | D | Y 1 | Y 6 | Y | Y | D | Y |
| `setDCOffsetMode` | P 19 | D 23 | D PlutoUp-23 | P 20 | P 20 | D 27 | I 26 | D 18 | D 19 | D | Y 1 | D 6 | D | P 12 | D | D |
| `setDCOffset` | P 19 | D 23 | D PlutoUp-23 | Y 20 | Y 20 | Y 28 | I 26 | D 18 | D 19 | D | Y 1 | D 6 | D | D | D | D |
| `hasIQBalance` | Y 19 | D 23 | D PlutoUp-23 | Y 20 | Y 20 | Y | Y 26 | D 18 | D 19 | D | Y 1 | D 6 | D | D | D | D |
| `setIQBalance` | P 19 | D 23 | D PlutoUp-23 | Y 20 | Y 20 | P 28 | I 26 | D 18 | D 19 | D | Y 1 | D 6 | D | D | D | D |


Notes on reading the tables:
- For `has*` rows, **Y** means the driver overrides the call; the value it returns (often `false`) is in the footnote.
- **D** in a `has*` row means the default `false`.
- `setFrequency.OFFSET` asks: is the "OFFSET" tune arg applied as an LO offset that DSP compensates?
- `readStream.timeout0` asks: does a 0 timeout really return at once?

## 3. LO offset (the RTL-SDR case, osmocom-analog 0bbf334)

**The RTL-SDR case:**
- SoapyRTLSDR lists `["RF","CORR"]` and does not override the overall `setFrequency`.
- SoapySDR's default (Device.cpp:360-398) set RF to f+OFFSET, then put the remainder (−OFFSET = +1 000 000) into CORR.
- CORR is `rtlsdr_set_freq_correction()` in **ppm**. The xtal correction doubled the tuner/demod reference, and the R82xx PLL went out of lock.
- `tuner_r82xx.c:581-585` returns 0 on "PLL not locked", so nothing failed.
- The overall `getFrequency` (the default sums the components, Device.cpp:405) = (f−1e6) + 1e6 = **f**. **soapy.c's 100 Hz readback check passed** (RTL-9).

How each driver handles the "OFFSET" tune arg:

| driver | 1. components (order, units) | 2. overall setFrequency(…, args) | 3. where the OFFSET remainder goes, OFFSET = −1 MHz | 4. readback | libsdr today (`has_tuning_stage`, soapy.c:221) |
|---|---|---|---|---|---|
| UHD | RF Hz, BB Hz (FPGA DSP) | **own**, reads OFFSET → `tune_request_t(f, off)` (SoapyUHDDevice.cpp:631-634) | **applied right**: LO f−1 MHz, DSP −(−1 MHz) back to f | overall = device; RF/BB = cached tune result (UHD-10) | passes OFFSET; works. A retune (`soapy_set_rx/tx_frequency`, soapy.c:913, 949) sends **empty** tune args, so the LO goes back onto the carrier |
| PlutoUp / PlutoPG | RF Hz only | default | **lost**: LO at f−1 MHz, nothing compensates, the signal sits at +1 MHz in the IQ | hardware read; `getFrequency("BB"/"CORR")` **returns the RF LO** (name ignored, PlutoUp-12) | RF only → no OFFSET sent; fine |
| LMS7 | RF Hz (SX PLL), BB Hz (TSP NCO) | **own, never reads args** (Settings.cpp:331-342) | **silently dropped**: LO at f, success, getter f | registers (overall excludes BB) | sends OFFSET; `check_lo_offset` sees RF≈f and logs "NOT applied" — correct |
| LimeNG | RF Hz, BB Hz (NCO) | **own, args `[[maybe_unused]]`** (Settings.cpp:367-383) | silently dropped, as LMS7 | registers; RX BB readback sign inverted (LimeNG-11) | same as LMS7 |
| BladeRF | RF Hz only ("BB" accepted, ignored, not listed) | default | lost: LO at f−1 MHz, no NCO used | `bladerf_get_frequency` | no OFFSET sent; fine |
| XTRX | RF Hz, BB (NCO; set in Hz, **get returns freq/ADC-clock, a fraction**) | default | **applied right in hardware** (NCO +1 MHz) | RF = echo of request (clamped 30 MHz-3.8 GHz), BB = fraction (XTRX-12) → **overall ≈ f−1 MHz** | sends OFFSET, then the 100 Hz readback check (soapy.c:568) fails → **open returns -EINVAL** although the tune is right [inferred from the code paths] |
| HackRF | RF Hz only | default | lost: LO at f−1 MHz | cache (even when `hackrf_set_freq` failed) | no OFFSET sent; fine |
| RTL | RF Hz, **CORR ppm** | default | **into CORR as ppm**: mistune, PLL unlock, no error; also every plain tune resets CORR to 0 (RTL-9) | cache; overall = RF+CORR sum (mixed units) | since 0bbf334 no OFFSET is sent (CORR is not counted as a stage); fine |
| RedPitaya | RF Hz | default | lost; also silently skipped if f−1 MHz < rate/2 | cache | no OFFSET sent |
| Remote | the server driver's | own: forwards OFFSET | whatever the server's driver does | forwarded | as for the server's driver |
| Airspy, AirspyHF, Audio | RF Hz | default | lost (LO moved) | cache | no OFFSET sent |
| SDRPlay3 | RF Hz, CORR ppm | **own**, ignores OFFSET (Settings.cpp:684-691) | dropped (LO at f); without the override it would have hit CORR | cache | RF+CORR → no OFFSET sent |
| NetSDR | RF Hz | own, ignores OFFSET | dropped | **always 0.0 via the C API**: the non-const getters do not override (NetSDR-6) | the frequency check always fails |

Summary: **only UHD applies OFFSET correctly *and* reads it back right.**
- XTRX applies it but reports it wrong.
- LMS7, LimeNG, SDRPlay3 and NetSDR drop it silently.
- Every single-component driver moves the LO without compensating it.
- RTL-SDR (and any driver with a CORR component and no override) mistunes.

## 4. Sample rates, and the GSM rates 13e6/12 = 1083333.33 and 13e6/48 = 270833.33

| driver | what the list/range says vs. what is really set | getSampleRate | 1083333.33 | 270833.33 | TX ≠ RX rate |
|---|---|---|---|---|---|
| UHD | the range is UHD's; `listSampleRates` = only [min,max] (UHD-13) | real | B2xx: exact with `master_clock_rate=26e6` (26e6/24); X3xx/N2xx round (200e6/185…) with only a UHD warning [known] | B2xx exact (26e6/96) | yes (one MCR per mboard) |
| PlutoUp/PG | fixed range; rate truncated to integer Hz; < 520833 uses the FPGA ×8 path; all iio errors ignored (PlutoUp-14) | real, integer | 1083333 (−0.31 ppm) | 270833 via phy 2166664 (−1.23 ppm) | shared AD9361 BBPLL: setting TX changes RX (only ×8 differs) |
| LMS7 | 100 kHz…61.44 MHz (Mini 30.72), the list is only a 0.5 MHz display grid; CGEN = 128·f fractional-N | real register readback (double) | 1083333.3206 (−11.7 ppb) | 270833.3326 | USB: power-of-2 ratios only; Mini: both = last set |
| LimeNG | as LMS7; **throws while a stream runs**, always sets both directions | integer | ≈ −10 ppb, reads 1083333 | ≈ −27 ppb | no |
| BladeRF | `uint64_t(rate-integer)*den` → the fraction is always dropped (bladeRF_Settings.cpp:666); every set resets the FPGA counter and restores the approximate time as a software offset (bladeRF_Settings.cpp:669, 691, 932); streams that are already running see the counter jump | real rational | 1083333 (−0.31 ppm); natively exact via `bladerf_set_rational_sample_rate` | bladeRF2: only if libbladeRF switches the FIR by itself | bladeRF1 yes; bladeRF2 shared clock |
| XTRX | static list/range; real = CGEN/decimation (power of 2) | **echo** | RX exact (echo); TX via ×2 host interpolation | RX ok; **TX refused** (×8) on MMCM FPGAs | constrained (one CGEN); **throws while streaming** |
| HackRF | min 2 MS/s documented, lower accepted | **echo** | exact rational 3250000/3 | exact 812500/3 (below the filter minimum: aliasing) | half duplex, separate caches |
| RTL | (225k,300k] and (900k,3.2M], else throws; truncated to uint32 | integer request | 1083333.009 (−0.30 ppm) | 270833.002 (−1.2 ppm) | RX only |
| RedPitaya | fixed list {20k,50k,100k,250k,500k,1.25M} | **echo** | **silently 20 kS/s** (RedPitaya-10) | silently 20 kS/s | per direction |
| Remote | the server driver's | forwarded | as the server | as the server | as the server |
| SDRPlay3 | table ≤ 2 MHz, any above | real (the old value) | **refused with only a log line; the old rate stays** | refused | RX only |
| Airspy / AirspyHF | fixed device list | echo / cached | not reachable; set only cached (Airspy) or ignored (AirspyHF) | same | RX only |
| NetSDR | the radio rounds | real (from the reply) | rounded | rounded | RX only |
| Audio | sound-card rates | echo | activateStream throws | same | RX only |

soapy.c checks `fabs(got - rate) > 1.0` (soapy.c:522):
- Integer truncation (Pluto, BladeRF, RTL, LimeNG) passes.
- An echo (XTRX, HackRF, RedPitaya, AirspyHF, Audio) passes even when the hardware runs at another rate.
- RedPitaya at 20 kS/s passes.

## 5. Frequency range: reported vs. real (details in each driver's section E)

| driver | getFrequencyRange reports | real | gap / problem |
|---|---|---|---|
| UHD | UHD's ranges; the RF component range = the overall range | B2xx 70 MHz–6 GHz; N/X per daughterboard [known] | none from the driver |
| Pluto | constant 70 MHz–6 GHz | stock AD9363 profile 325–3800 MHz [known] | out-of-range tunes dropped silently, getter shows the old LO |
| LMS7 / LimeNG | 0/100 kHz–3.8 GHz overall, RF 30 MHz–3.8 GHz | SX ≥ 29.7 MHz; below that LO 30 MHz + NCO (LMS7 only; LimeNG throws) | Mini RF ports band-limited |
| BladeRF | `bladerf_get_frequency_range` | x40/x115 237.5 MHz–3.8 GHz (XB-200 lower); 2.0 47/70 MHz–6 GHz | does not follow the xb200 setting |
| XTRX | constant 30 MHz–3.8 GHz | LMS7002M | out of range **clamped silently** |
| HackRF | 0–7.25 GHz | 1 MHz–6 GHz [known] | over-reported |
| RTL | tuner-dependent table (master); installed 0.3.3: everything except E4000/FC001x = 24–1764 MHz | R820T ≈24–1766; E4000 52–2200 with a gap ≈1100–1250 MHz (not reported); R828D V4 HF via upconverter | E4000 gap not reported; master's 0–1764 for R82xx over-reports HF with the osmocom lib |
| RedPitaya | rate/2 … 60 MHz | same | tunes outside are skipped silently |
| AirspyHF | 9 kHz–31 MHz, 60–260 MHz | same | the gap is reported |

## 6. Interfaces, formats, channels

| driver | host link | practical rate | MTU (getStreamMTU) | formats / native (full scale) | channels | full duplex |
|---|---|---|---|---|---|---|
| UHD | B2xx USB3; N2xx GigE; X3xx 1/10 GigE, PCIe; E3xx embedded | B2xx 56/61.44 MS/s; USB2 ≈ 8 | `get_max_num_samps` (≈2000 on B2xx USB3) | CS8/CS12/CS16/CF32/CF64; CS16 32768 | B210 2×2, X3xx 2 per slot | yes |
| Pluto | libiio: USB2, ip: (iiod over RNDIS/Ethernet), local; PG also raw USB/UDP (`direct=1`) | ≈4–5 MS/s USB2 [known] | buffer size (32768 upstream) | CS8/CS12/CS16/CF32; CS16, RX 2048, TX 32768 | 1 (2 only as a 2-channel stream) | yes |
| LMS7 | FX3 USB3 (USB), FT601 USB3 (Mini, LimeNET Micro), SPI, Xillybus PCIe | 61.44 (USB), 30.72 (Mini) | from the stream | CF32/CS12/CS16; CS16 32767 | USB 2×2 | yes, one shared FPGA stream |
| LimeNG | FX3, FT601, LitePCIe (XTRX, X3, MMX8) | same | fixed 8160 | same | per board | yes |
| BladeRF | USB3 FX3 (USB2 fallback ≈ 8–10 MS/s) | 40 (x40), 61.44 (2.0, 1ch) | buflen samples (4096) | CS16/CF32 (no SC8); CS16 2048 | 1/1 or 2/2 | yes |
| XTRX | PCIe Gen2 x2 (or USB3 via USB3380) | up to 80 MS/s advertised | 4096 | CF32/CS16/CS8(RX); RX 2048, TX 32768 | 2×2 | yes |
| HackRF | USB2 | ≤ 20 MS/s 8-bit | 131072 | CS8/CS16/CF32/CF64 | 1 | **no (half duplex)** |
| RTL | USB2 | ≤ 2.4 MS/s | 131072 | CS8/CS16/CF32; CS8 128 (really unsigned, offset 127.4) | 1 RX | no |
| RedPitaya | 4 TCP sockets to port 1001 (sdr_transceiver) | 1.25 MS/s | default 1024 | CF32 raw | 1+1 | yes |
| Remote | TCP RPC + UDP (or TCP) data | GigE ≈ 25–30 MS/s CS16 | one datagram (357 samples at mtu 1500) | the server's + CF32; `remote:format=CS8` | the server's | yes |

## 7. Capabilities that matter for a base station (details in each driver's section G)

- **UHD:**
  - sensors (lo_locked, ref_locked, gps_*, temp);
  - GPIO, `setCommandTime`, time sources incl. PPS;
  - settings for the frontend;
  - `master_clock_rate` via `setMasterClockRate`.
- **LMS7 / LimeNG:**
  - sensors (lms7_temp, lo_locked…);
  - settings: calibration, OVERSAMPLING, TSP/NCO, VCTCXO DAC (NG), skipCal;
  - registers.
- **BladeRF:**
  - settings: biastee (readback is fake), xb200, sampling_mode, loopback, trim_dac (clone only), rx/tx_fir;
  - **device args can reset or flash the device** (BladeRF-1);
  - sensors (bladeRF2).
- **XTRX:**
  - only board_temp;
  - lock sensors **always "true"**;
  - `setClockSource("external")` ignored (only the misspelt "extrernal" works).
- **Pluto:**
  - sensors (xadc temp, adm1177);
  - no settings beyond the stream args;
  - no clock source;
  - PG adds `timestamp_every`/direct-stream args.
- **RTL:**
  - settings direct_samp, offset_tune, iq_swap, digital_agc, testmode, biastee;
  - CORR ppm.
- **HackRF:**
  - settings bias_tx;
  - clock: "external" via `hackrf_get_clkin_status` only;
  - no timestamps.
- **RedPitaya, NetSDR:** none.

## 8. Native libraries vs. the Soapy wrappers (details in each driver's section H)

| library | what native gives that Soapy hides or does worse |
|---|---|
| libuhd (libsdr has `uhd.c`) | Nearly nothing extra: SoapyUHD is a thin wrapper with OFFSET, timestamps, END_BURST, async TX status, sensors and clock/time. Missing: start_of_burst, full RX metadata, `target_*`/clipped tune results (cached component getters), USB reset of a wedged B2xx (uhd.c does it via sysfs). **libsdr's uhd.c already covers everything SoapyUHD can.** |
| librtlsdr (libsdr has `rtl.c`) | `rtlsdr_set_xtal_freq` (exact calibration; Soapy has only int ppm, reset on every tune), per-stage IF gain (the Soapy gain bug), real tuner-gain readback, EEPROM, no Soapy byte-count timestamps (installed 0.3.3: 2× fast). rtl.c refuses non-exact rates instead of −0.3 ppm and hands ring overflows on as gaps (rtl.c:294, 400-409). |
| libbladeRF | **exact rational rates** (Soapy truncates), sync stream timeout (fixed 1000 ms in Soapy), SC8_Q7 8-bit format, AGC modes, quick tune / scheduled retune at a timestamp, auto-cal (bladeRF1 `bladerf_calibrate_dc`), RF port/mux, VCTCXO tamer, separate RX/TX timestamps, timestamp not reset on a rate change |
| LimeSuite C API (osmo-trx-lms uses it) | fifoSize / throughputVsLatency (Soapy LMS7 only via `bufferLength`/`latency`; NG not at all), `LMS_GetStreamStatus` with FIFO fill, under/overrun and dropped counts, NCO table with error codes (Soapy swallows BB errors), explicit calibration instead of the multi-second auto-cal on `activateStream`, VCTCXO trim, TX timestamps ≤ 0 allowed |
| LimeSuiteNG C++ | StreamConfig: FIFO size, packets per batch, timestamp type, status callback, `late` statistics; access to all LMS chips (X3); the Soapy plugin has fixed 0.25 s FIFO, sticky cumulative `readStreamStatus`, no setHardwareTime |
| libiio / libad9361 (Pluto) | kernel buffer count (`iio_device_set_kernel_buffers_count`, latency), non-blocking or poll fd (Soapy ignores timeouts), custom FIR (`ad9361_set_bb_rate_custom_filter_*` for narrow channels), fastlock profiles, calib_mode, tracking enables, xo_correction (ppm) — none exposed; integer-Hz rates in both |
| libhackrf | `hackrf_set_sample_rate_manual`, explicit baseband filter, TX flush / block-complete callbacks, underrun/overrun limits, hw sync start, transfer size/queue depth (Soapy adds a 15×131072-sample ring ≈ 1.8 s at 1.08 MS/s), clkout/clkin status; no timestamps anywhere |
| libxtrx | non-blocking RX (`RCVEX_DONT_WAIT`, timeout), overflow events, TX timeouts and late-discard reporting, runtime rate change, GPS/PPS time, temperature/RSSI/VCTCXO DAC, DC/IQ correction — the Soapy wrapper uses none (flags=0) |

## 9. Variants (a summary; each family's table is in section I of its appendix part)

| family | variants that matter | stock Soapy / native | what breaks for a generic caller (soapy.c) |
|---|---|---|---|
| Lime | USB (FX3, 2×2, 61.44), Mini 1.x / 2.0 / 2.2 (FT601, 1×1, 30.72; Mini 2.x fixed only after LimeSuite 23.11), LimeNET Micro, LimeSDR XTRX and X3 (**LimeSuiteNG only**), PCIe/QPCIe (LimeSuite only) | LMS7 = LimeSuite (installed); LimeNG for the new boards | OFFSET dropped; LMS7 auto-calibrates on activate (`skipCal=true`); 4 Mi-sample TX FIFO (seconds of latency) unless `bufferLength`; rate change while streaming resets time; NG: sticky `readStreamStatus`, rate set throws while streaming |
| USRP | B200/B210, B200mini/B205mini (AD936x, USB3), N2xx (GigE, fixed 100 MHz MCR), X3xx (200/184.32 MHz MCR), E3xx (embedded), B210 clones [known: need the matching FPGA image and UHD; clones often have a poorer TCXO/clock] | SoapyUHD = libuhd; libsdr has uhd.c | GSM rates exact only on AD936x boards with `master_clock_rate`; X3xx/N2xx round with only a warning; driver key is "b200"/"x300" |
| HackRF | One r1–r10, PortaPack (Mayhem only matters for standalone use), clones [known] | no board gating in SoapyHackRF | half duplex: a read stops TX and a write stops RX; no timestamps; ≥121 ms TX buffering |
| bladeRF | x40/x115 (LMS6002D, 237.5 MHz–3.8 GHz), 2.0 micro xA4/xA5/xA9 (AD9361) | `_isBladeRF1/2` board checks (BladeRF Settings.cpp:131-132); FPGA image by size [known] | fractional rate truncated; counter reset on every rate set (the time is restored approximately); `readStream(timeout 0)` blocks; device args can flash or reset |
| RTL-SDR | R820T/T2, R828D (Blog V4: HF upconverter), E4000 (gap), FC0012/13, Blog V3 (direct sampling, bias-T); librtlsdr forks: osmocom (installed), rtl-sdr-blog, librtlsdr/librtlsdr, keenerd | SoapyRTLSDR; libsdr has rtl.c | OFFSET→CORR mistune; CORR reset on every tune; byte-count timestamps (installed 0.3.3); integer rates |
| Pluto | ADALM-Pluto rev B/C/D (AD9363, 325–3800 MHz stock; AD9364 hack 70 MHz–6 GHz [known]), PlutoPlus (Ethernet, 2 ch), LibreSDR / AntSDR E200/E310 clones; firmware: plutosdr-fw, tezuka, pgreenland timestamp FPGA, Manawyrm osmo-trx-pluto-fw (see section 9a) | one VID:PID, no chip/firmware checks | frequency range claims 70 MHz–6 GHz on stock firmware; failed iio writes ignored; channel 1 not configurable; PG timestamps are garbage on a stock FPGA |
| XTRX | Fairwaves XTRX (CS/Pro, libxtrx/SoapyXTRX), Lime XTRX (LimeSuiteNG) | different drivers | getter reports f+OFFSET; timeouts ignored; no under/overflow reporting; HW time 0 |
| RedPitaya | STEMlab 125-10/125-14, SDRlab 122-16 [known]; needs Pavel Demin's sdr_transceiver server on port 1001 [known] | no board checks | rate silently 20 kS/s for any non-listed rate; 0–60 MHz only |
| Others | Airspy / AirspyHF / SDRplay / NetSDR / audio: RX only; FreeSRP via SoapyOsmo; FCDPP RX only | — | see the tables |


## 9a. Pluto firmware and driver combinations (details: the appendix part "Pluto firmware/driver combinations")

| | stock plutosdr-fw + upstream SoapyPlutoSDR | pgreenland timestamp fw + PG Soapy fork (installed) | Manawyrm osmo-trx-pluto-fw | tezuka fw (F5OEO) + SoapyPlutoPAPR |
|---|---|---|---|---|
| where the app runs | host | host | **osmo-trx on the Pluto ARM** (libiio `local:`); the host speaks TRX UDP | host |
| libiio | stock v0.2x | stock v0.2x | stock v0.2x | stock v0.2x |
| FPGA timestamps | none | 64-bit counter in RX-sample units, in-band 8 bytes per block, enabled by register 0x800000BC | the same pgreenland FPGA (built on its v0.38 release); writes 0xBC=5000 on both cores | **none**; 0xBC means something else (sync bits) |
| RX / TX HAS_TIME via Soapy | no / ignored | only with the stream arg `timestamp_every=N` (default 0 = off, PG PlutoSDR_Settings.cpp:80-81, 918-938). Register 0x800000BC is written only by the `direct=1` USB/IP gadget streamers (`update_device_timestamp_every`, PlutoSDR_RXStreamerUSBGadget.cpp:96, …IPGadget.cpp:89, TX :84/:92), **never by the plain-iio streamers** (PlutoSDR_Streaming.cpp:344-577, 684-820; checked by grep). So on plain iio the RX 'time' is sample data unless something else wrote 0xBC. With `timestamp_every` set, a TX write without HAS_TIME throws (PlutoSDR_Streaming.cpp:813-818) | n/a (no Soapy) | ignored / ignored |
| late / underflow reporting | none | none via Soapy; FPGA drop counter at 0x800000B8 | never reported | `readStreamStatus` returns 0 with nothing filled |
| TX queue | 4 kernel buffers × 32768 ≈ 150 ms [known count] | as upstream / direct | 5002-frame buffers | 327680 × 45 ≈ 13.6 s |
| boards | Pluto (and clones via the same driver) | ADALM-Pluto | ADALM-Pluto only | 15 configs: Pluto, PlutoPlus, E200/E310, LibreSDR… |

Verdict:
- **Through Soapy:** only the pgreenland FPGA with its Soapy fork in `direct=1` mode gives TX timed on the device clock.
- **For a native libsdr Pluto driver:** use stock libiio on the pgreenland FPGA (pgreenland's or Manawyrm's image). Write 0xBC on both cores after every rate change, use 2N+2-frame buffers and keep the TX lead below 16·N samples. Read the drop counter at 0xB8, and calibrate the RX→TX offset (Manawyrm guesses 100 samples).
- **Manawyrm's PlutoDevice.cpp** (381 lines) is the reference implementation.
- **tezuka** is unsuitable for a cell as it stands.

## 10. Consequences for soapy.c

[R] = read in the source, [I] = inferred.

1. **Never trust a 0 return from a void setter.** It means "no exception", nothing more [R DeviceC.cpp]. Verify every set
   with its getter, but know which getters only echo the request.
   - Echoing getters: XTRX `getSampleRate`/`getBandwidth`/`getFrequency("RF")`; HackRF `getSampleRate`/`getBandwidth`/`getFrequency`;
     RTL `getGain`/`getSampleRate` (integer request); RedPitaya `getSampleRate`; AirspyHF; Audio.
   - For these, a getter check cannot catch a failure [R].
2. **NAN passes the checks.** `fabs(NAN - x) > tol` is false [R soapy.c:522, 568, 586].
   - Add `isnan(got)` → error, or log `SoapySDRDevice_lastError()`.
   - `getAntenna`/`getClockSource` can return NULL on a throw: guard before `strcasecmp` (soapy.c:504, 436) [R].
   - NetSDR's `getFrequency` always returns 0 [R], so the check rightly fails.
3. **LO offset.** Keep `has_tuning_stage`, and judge the result by `getFrequencyComponent("RF")` as `check_lo_offset` does [R soapy.c:236-260]. Also:
   - XTRX: the overall `getFrequency` includes the BB fraction, so the 100 Hz check rejects a correct offset tune [R XTRX-12, I for the open failing].
     Compare RF + the requested offset there, or treat a non-Hz BB as unknown.
     Generic rule: when OFFSET was sent, verify `RF ≈ f+off` and the overall total, and skip a component whose readback is < 1 Hz in magnitude.
   - LMS7/LimeNG drop OFFSET [R]. The generic workaround is to set the components yourself:
     `setFrequencyComponent("RF", f+off)`, then `setFrequencyComponent("BB", -off)`, then read both back
     (the BB sign is inverted on LimeNG RX, LimeNG-11).
   - The retune paths `soapy_set_rx/tx_frequency` send empty tune args [R soapy.c:913, 949], so the offset is lost
     after the first retune. Keep the tune args in the instance.
   - Never send OFFSET when the second listed component is CORR, or anything that is not a Hz tuner [R, Device.cpp:369-397].
4. **ppm correction.** Keep scaling the frequency yourself (as now). The reasons:
   - `setFrequencyCorrection` is a silent no-op on every driver without a "CORR" component (UHD, Pluto, Lime, BladeRF, XTRX, HackRF) [R Device.cpp:248-256].
   - On RTL it is reset by the next plain tune [R RTL-9].
   - `hasFrequencyCorrection()` tells only whether a CORR component exists.
5. **Sample rate.**
   - Expect integer truncation (Pluto, BladeRF, RTL, LimeNG) or ppb errors (LMS7). Compute the timeline from `getSampleRate()`, not from the request.
   - The `1e9 % rate` test (soapy.c:281, 880) disables timestamps at the GSM rates anyway.
   - For RedPitaya, check the rate against `listSampleRates()` **before** the set, because the getter lies [R RedPitaya-10].
   - On SDRPlay3, a refused rate leaves the old one; the getter shows it [R].
   - On LimeNG and XTRX, `setSampleRate` throws while streaming [R]. soapy_set_rx_rate (soapy.c:864) deactivates first,
     which helps for RX. On LimeNG the TX stream must be stopped too, because the rate set is shared [R LimeNG].
   - LMS7 resets the hardware time to about 0 on a rate change while streaming. BladeRF resets the counter and restores the approximate time through an offset [R bladeRF_Settings.cpp:669-691]. Restart the timeline after `soapy_set_rx_rate` either way.
6. **Gain.**
   - The default overall `getGainRange` starts at 0, not at the element minimums [R Device.cpp:345].
   - RTL `getGain` echoes, and its IF stage bug exists [R].
   - SDRPlay3 gains are reductions [R].
   - Pluto/HackRF manual gain while AGC is on is dropped [R PlutoUp-18/19].
   - Call `setGainMode(false)` first (as now), then read back.
7. **Bandwidth.** Many getters echo or return a cached clamp (LMS7 returns -1 if never set). Keep the current "continue anyway" (soapy.c:587).
8. **Antenna / clock.** Default drivers (RedPitaya) return "" from `getAntenna` and `getClockSource`. Notes:
   - soapy.c treats "" as a mismatch → -EINVAL. That is right for a non-empty request, but log it as "driver has no antenna API" [R].
   - XTRX ignores "external" [R].
   - LimeNG has no clock API: the default "" [R].
9. **Streams.**
   - `getStreamMTU`: on a throw it returns `npos`, not 0 (check `== 0 || == (size_t)-1`).
   - Remote's MTU is one datagram (357 samples). Read/write in MTU chunks (soapy.c already does) [R].
   - `readStream` with timeout 0 is not non-blocking on Pluto (≈30 ms per buffer), BladeRF (≥2 buffers, infinite above 8.192 MS/s) and XTRX (blocks) [R].
     Run reads in their own thread, or use a timeout greater than 0.
   - On LMS7, empty polls raise false RX "underflow" [R]. On LimeNG they spam ERROR logs [R].
   - **Installed Pluto (PG fork):**
     - Without `timestamp_every` it behaves like upstream: no timing [R].
     - With `timestamp_every` but without `direct=1`, the RX times are sample data [R, 9a].
     - With `timestamp_every`, soapy.c's `1e9 % rate` test (soapy.c:281, 880) switches timestamps off at both GSM rates. `soapy_send` then passes flags=0, so every TX write throws and the C API returns `SOAPY_SDR_STREAM_ERROR` [R PG PlutoSDR_Streaming.cpp:813-818, DeviceC.cpp:213; I for the end result].
     - So at GSM rates either leave `timestamp_every` unset, or make soapy.c keep HAS_TIME, computing time in ticks rather than integer ns.
   - `readStream.HAS_TIME`: trust it only on UHD, LMS7/LimeNG, BladeRF, and PlutoPG with `timestamp_every`, `direct=1` and the timestamp FPGA. Even then:
     - LMS7 converts with the requested rate;
     - RTL is a software counter, 2× fast in the installed 0.3.3 (libsdr already forces the software clock);
     - Remote drops the time on partial reads;
     - XTRX counts from the stream start [R].
   - `writeStream HAS_TIME`: honoured by UHD, LMS7 (refuses timeNs ≤ 0), LimeNG, BladeRF and PlutoPG (requires it, else -2). Ignored by PlutoUp, HackRF and RedPitaya [R]. Ignored means TX timing is the host's.
   - `END_BURST`: dropped by HackRF, XTRX and RedPitaya; by BladeRF when the write > buflen; by Remote when the write is cut short.
     PlutoUp pads a whole buffer [R].
   - `readStreamStatus`: NOT_SUPPORTED on Pluto and the defaults (handled [R soapy.c:999]); UHD RX → NOT_SUPPORTED. Other drivers:
     - LimeNG is sticky after the first event [R], so count only changes;
     - XTRX always returns TIMEOUT (no underflow ever) [R];
     - Remote stops reporting after one NOT_SUPPORTED [R].
10. **Stream args.** Pass buffer and latency per driver:

    | driver | stream args |
    |---|---|
    | LMS7 | `bufferLength`, `latency`, `skipCal` |
    | BladeRF | `buffers`, `buflen` (samples, not bytes), `transfers` |
    | RTL | `buffers`, `bufflen` |
    | Pluto | `bufflen` (see PlutoUp-5) |
    | Remote | `remote:mtu`, `remote:window`, `remote:format` |
    | UHD | `spp`, plus frame sizes as **device** args |

    `getStreamArgsInfo` lists most of these, but its names, units and defaults are wrong in places (BladeRF "bytes", the "meta" entry in 0.4.2) [R]. LimeNG ignores `bufferLength` [R].
11. **Hardware time.** `hasHardwareTime()` true is not enough:
    - XTRX returns 0 forever;
    - PlutoPG `getHardwareTime`/`setHardwareTime` always throw;
    - LimeNG `setHardwareTime` is a no-op;
    - LMS7 `setHardwareTime` shifts only `getHardwareTime`, not the stream times, and `getHardwareTime` with no stream running resets the counter [R].
    Verify it by reading the time twice, and against a readStream timestamp, before relying on it [I].
12. **DC/IQ.** `hasDCOffsetMode`/`hasIQBalance` false → skip. Otherwise:
    - XTRX accepts all sets and does nothing [R];
    - UHD TX `setDCOffsetMode` is a no-op [R];
    - BladeRF `setIQBalance(1+0j)` is not the identity [R BladeRF-28].
    Use these only for drivers where the column says Y.

## 11. Which native libsdr drivers to write first

libsdr already has native `uhd.c` and `rtl.c`. SoapyUHD adds nothing over uhd.c, and rtl.c already avoids SoapyRTLSDR's CORR, rate and timestamp traps.

1. **LimeSDR (the main Soapy user), via LimeSuite's C API** (installed 23.11; osmo-trx-lms is the precedent), later LimeSuiteNG for XTRX and X3. The Soapy path is the worst of the TX drivers for a cell:
   - OFFSET is dropped silently;
   - multi-second auto-calibration runs on activate;
   - the default TX FIFO is 4 Mi samples (seconds of latency);
   - timeout-0 reads raise false underflows;
   - timestamps are converted with the cached rate and reset by a rate change;
   - NG has a sticky `readStreamStatus`.
   The native API gives FIFO size and latency, stream status with FIFO fill and drop counts, the NCO with error codes, explicit calibration and VCTCXO trim.
2. **bladeRF via libbladeRF** (tier 1). Native gives:
   - exact rational GSM rates (Soapy truncates them);
   - sync timeouts (Soapy blocks);
   - scheduled retune, separate RX/TX timestamps, and no counter reset on a rate change.
   It is a small, clean API.
3. **Pluto via libiio on the pgreenland timestamp FPGA** (tier 2, see 9a). Soapy cannot do timed TX here except on the PG `direct=1` path. A native libiio driver needs about 400 lines (cf. Manawyrm's PlutoDevice.cpp).

Lower priority:
- **HackRF:** half duplex and no timestamps anywhere, so native gains only buffer and latency control.
- **XTRX:** libxtrx fixes timeouts, time and events, but the hardware is rare.

## Appendix: footnotes and details per driver

Each part below is the per-driver study, with its footnotes (B), LO offset (C), rates (D), frequency range (E), interface (F), capabilities (G), native comparison (H) and variants (I). Its `cells` block is the source of the tables above.

### uhd_remote: SoapyUHD (DRV UHD) and SoapyRemote client (DRV Remote)

Paths relative to soapy-src/ unless absolute. Clone = master. Installed: soapysdr0.8-module-uhd 0.4.1-5 and libuhd 4.8.0 (/usr/include/uhd/version.hpp:24 `UHD_VERSION 4080099`); soapysdr0.8-module-remote 0.5.2-4 (dpkg -l).
SoapyUHD/UHDSoapyDevice.cpp goes the other way (Soapy devices shown inside UHD), so it is not relevant here.

---------------------------------------------------------------------
#### UHD (SoapyUHD/SoapyUHDDevice.cpp)

##### A. CELLS
```cells UHD
make|Y|UHD-1
unmake|D|UHD-1
enumerate|Y|UHD-2
getDriverKey|Y|UHD-2
getHardwareKey|Y|
getHardwareInfo|Y|UHD-2
getNumChannels|Y|
getStreamArgsInfo|Y|UHD-3
setupStream|Y|UHD-3
getStreamMTU|Y|UHD-3
activateStream|Y|UHD-4
deactivateStream|Y|UHD-4
closeStream|Y|UHD-5
readStream|Y|UHD-6
readStream.HAS_TIME|Y|UHD-6
readStream.timeout0|Y|UHD-6
writeStream|Y|UHD-7
writeStream.HAS_TIME|Y|UHD-7
writeStream.END_BURST|Y|UHD-7
readStreamStatus|P|UHD-8
setFrequency.overall|Y|UHD-9
setFrequency.OFFSET|Y|UHD-9
getFrequency|Y|UHD-10
listFrequencies|Y|UHD-10
getFrequencyComponent.RF|Y|UHD-10
getFrequencyComponent.BB|Y|UHD-10
getFrequencyComponent.CORR|D|UHD-10,UHD-18
getFrequencyRange|Y|UHD-11
setSampleRate|Y|UHD-12
getSampleRate|Y|UHD-12
listSampleRates|P|UHD-13
getSampleRateRange|Y|UHD-12
setBandwidth|Y|UHD-14
getBandwidth|Y|UHD-14
listBandwidths|P|UHD-13
getBandwidthRange|Y|UHD-14
setGain|Y|UHD-15
getGain|Y|UHD-15
listGains|Y|
getGainRange|Y|UHD-15
getGainElementRange|Y|UHD-15
hasGainMode|Y|UHD-16
setGainMode|P|UHD-16
setAntenna|Y|
getAntenna|Y|
listAntennas|Y|
listClockSources|Y|UHD-17
setClockSource|Y|UHD-17
getClockSource|Y|UHD-17
hasHardwareTime|Y|UHD-17
getHardwareTime|Y|UHD-17
setHardwareTime|Y|UHD-17
hasFrequencyCorrection|D|UHD-18
setFrequencyCorrection|D|UHD-18
hasDCOffsetMode|Y|UHD-19
setDCOffsetMode|P|UHD-19
setDCOffset|P|UHD-19
hasIQBalance|Y|UHD-19
setIQBalance|P|UHD-19
```

##### B. Footnotes
- **UHD-1** :1142-1155 make: checks that the UHD ABI string matches what the module was built against and throws otherwise (:1144-1153); `multi_usrp::make(all args)`; the constructor reads `args.at("type")` (:40), which throws if the args have no "type". Normally the type comes from enumerate, which SoapySDR::Device::make merges in (SoapySDR-core/SoapySDR/lib/Factory.cpp:145-157). Optional `rx_subdev`/`tx_subdev` (:43-44). unmake: no destructor (`grep ~SoapyUHD` finds nothing), so the generic factory deletes the device and the multi_usrp sptr is released.
- **UHD-2** :1110-1140 enumerate = `uhd::device::find(args, USRP)` with a guard against recursing into UHDSoapyDevice (:1113-1115). It adds the label "product serial". getDriverKey returns the UHD **type** (e.g. "b200"), not "uhd" (:50-53). getHardwareKey = mboard name (:55-58). getHardwareInfo combines the tx/rx info dicts (keys tx0_*/rx0_*, plus unprefixed keys such as mboard_serial), fw_version and fpga_version (:60-89).
- **UHD-3** getStreamArgsInfo advertises spp, WIRE (sc8/sc16), peak, recv/send_buff_size (network devices only, :177), recv/send_frame_size, num_recv/send_frames, fullscale, and underflow_policy (TX only). It advertises mtu only when UHD_VERSION >= 4.10 (:219-228), so the installed UHD 4.8 does not show it. setupStream copies **all** user args into `stream_args.args` (:248) and reads WIRE itself (:249). It throws on an unknown format character (:242). Formats: CS8/CS12/CS16/CF32/CF64; the native format is CS16 with fullScale 32768 (:117-132). [known] UHD reads frame_size/num_frames/buff_size for USB/Ethernet transports from the **device** (make) args, not the stream args. As stream args they may be ignored, so put them in the device string. getStreamMTU = `get_max_num_samps()` (:272-278), a real streamer value.
- **UHD-4** :280-315 TX activate and deactivate are NOPs that return 0 (:283, :305). RX activate with numElems=0 starts continuous streaming; `stream_now` unless HAS_TIME is set; time = ns→time_spec (:286-298). RX deactivate stops continuous streaming, timed if HAS_TIME is set.
- **UHD-5** :266-270 closeStream only deletes the wrapper. It issues no stop command, so a caller that skips deactivateStream relies on UHD's streamer destructor [inferred].
- **UHD-6** :317-344 readStream = `rx->recv(buffs, n, md, timeoutUs/1e6, ONE_PACKET)`. Flags are **reset to 0**, then HAS_TIME, END_BURST and MORE_FRAGMENTS come from md. timeNs = `md.time_spec.to_ticks(1e9)`: real device time in ns (the FPGA tick counter), not an echo of host time. Errors map as follows: OVERFLOW→SOAPY_SDR_OVERFLOW (the returned sample count is lost), TIMEOUT→TIMEOUT, BAD_PACKET/ALIGNMENT→CORRUPTION, LATE_COMMAND→TIME_ERROR, BROKEN_CHAIN→STREAM_ERROR. With timeout 0, UHD returns what is buffered; with nothing buffered md is TIMEOUT, so the call returns -1 (SOAPY_SDR_TIMEOUT) [known UHD behaviour]. A UHD exception (for example a USB transfer error) makes the C API return SOAPY_SDR_STREAM_ERROR (SoapySDR-core/SoapySDR/lib/DeviceC.cpp:202-207).
- **UHD-7** :346-365 writeStream: `md.has_time_spec = HAS_TIME`, `md.end_of_burst = END_BURST`, time = ns. Both flags are **honoured**. `start_of_burst` is **never set** (stays false by default, /usr/include/uhd/types/metadata.hpp:175, 196). `send()` returning 0 → SOAPY_SDR_TIMEOUT. A partial count on timeout is returned as is. Output flags are cleared. With HAS_TIME on every call, the time applies to the first sample of that call; UHD timestamps packets accordingly [known]. Late timed packets are reported only asynchronously (UHD-8).
- **UHD-8** :367-394 readStreamStatus works on **TX streams only**. An RX stream gets SOAPY_SDR_NOT_SUPPORTED (:369), so RX overflow is visible only as a readStream return. TX: `recv_async_msg(timeoutUs/1e6)`; nothing pending → TIMEOUT. chanMask = 1<<channel. BURST_ACK → returns 0 with END_BURST set. UNDERFLOW and UNDERFLOW_IN_PACKET → SOAPY_SDR_UNDERFLOW. SEQ_ERROR and SEQ_ERROR_IN_BURST → CORRUPTION. TIME_ERROR → TIME_ERROR (late packet). USER_PAYLOAD → 0.
- **UHD-9** :627-663 setFrequency overrides the overall call; there is **no** Device.cpp:360-398 composite distribution. With `OFFSET` it builds `tune_request_t(f, OFFSET)` (:631-634). Per /usr/include/uhd/types/tune_request.hpp:34-42 that means the RF LO is MANUAL at f+OFFSET and the DSP is AUTO and moves the passband back to f. Optional `RF=<Hz>` sets the RF LO manually (`RF=` with a non-number → RF policy NONE, i.e. RF left untouched, :635-646). `BB=<Hz>` likewise for the DSP (:647-658). All args also go to UHD as tune args (`mode_n`, `int_n_step`, advertised :745-768) (:659). `std::stod` on a bad OFFSET throws. The per-component setFrequency(name) (:665-685) builds a request with the other component's policy NONE. For any name other than RF or BB, **both** policies are NONE, so the call changes nothing [inferred: UHD tune with NONE/NONE leaves both LO and DSP as they are].
- **UHD-10** :689-717 listFrequencies = ["RF","BB"] (Hz, Hz); there is no CORR. Overall getFrequency = `get_rx/tx_freq()` from UHD (actual RF minus DSP; a real readback). getFrequency("RF"/"BB") returns **cached** `actual_rf_freq`/`actual_dsp_freq` from the last tune_result (:699-708). Those are what UHD actually set, but they are not re-read; another tune path (another process, setFrequency(name) with NONE) is not reflected [inferred]. Before any tune, RF = overall freq and BB = 0 (:699-703). Any other name (CORR) → base Device::getFrequency(name) = 0.0 (SoapySDR-core/SoapySDR/lib/Device.cpp:419-422).
- **UHD-11** :719-743 the overall range comes from UHD's `get_*_freq_range()` (meta_range list). The **RF component range returns the same overall range** (comment "close enough", :730), not the bare LO range. BB comes from the property tree `/mboards/0/{rx,tx}_dsps/<ch>/freq/range` when that exists, else ±rate/2 (:737-741). For RFNoC devices under UHD 4 (X3xx/E3xx/N3xx) the path probably does not exist, so BB = ±rate/2 [inferred].
- **UHD-12** :774-799 set/get call `set_*_rate`/`get_*_rate` directly. get returns UHD's actual rate (MCR/decimation), a real readback, e.g. 1083333.333… for a request of 1083333 (see osmocom-analog/src/libsdr/uhd.c:740-746: a B210 at 1083333 S/s runs 0.003 ppm off the requested value). Rounding is silent: UHD only logs a warning [known], and the set does not fail. getSampleRateRange = `get_*_rates()` meta range (with step).
- **UHD-13** listSampleRates/listBandwidths use `metaRangeToNumericList` (SoapyUHD/TypeHelpers.hpp:75-93). For a single continuous range (B2xx [known]) it returns **only [min, max]**: a two-element "list" that is not a set of discrete supported values.
- **UHD-14** :801-826 set/get bandwidth go straight to UHD. get reads the frontend property (real for AD936x, whose analog filter is clipped to its range [known]). On daughterboards with a fixed filter, UHD set_bandwidth may only warn or clip [known].
- **UHD-15** :583-621 overall setGain = `set_*_gain(value)`, UHD's own distribution (not the Soapy RX-first/TX-last default). The overall getGainRange is UHD's overall range, so it does **not** have the Soapy default's (0, sum of spans) offset. getGainElementRange = getGainRange(name) (:609-614).
- **UHD-16** :567-581 hasGainMode: RX only, when `dboards/<db>/rx_frontends/<sd>/gain/agc/enable` exists (B2xx has it [known]). setGainMode(RX) → `set_rx_agc`. setGainMode(TX) → base no-op (Device.cpp:282-285): **accepted and silently ignored**.
- **UHD-17** :842-901 clock and time use mboard 0 only. setClockSource/getClockSource map to UHD set/get (a real readback). listTimeSources/setTimeSource also exist (:857-870), as does setMasterClockRate (:832-840). hasHardwareTime is true for ""/"PPS" (:876-879). getHardwareTime("") = `get_time_now()` ns and "PPS" = `get_time_last_pps()`. setHardwareTime: "PPS" → set_time_next_pps, "UNKNOWN_PPS" → set_time_unknown_pps, "CMD" → set/clear_command_time, anything else → set_time_now (:887-895).
- **UHD-18** No hasFrequencyCorrection/setFrequencyCorrection in SoapyUHDDevice.cpp (`grep Correction` finds nothing), and listFrequencies has no "CORR", so the defaults apply: hasFrequencyCorrection = false and setFrequencyCorrection = a **silent no-op** (Device.cpp:241-256). The C API returns 0. For a ppm trim, use the LO plus DSP: setFrequency with args `RF=<cached RF>` to keep the LO and move only the DSP (UHD-9), as uhd.c:1599-1612 does natively.
- **UHD-19** :424-554 hasDCOffsetMode: RX only, when `dc_offset/enable` exists in the mboard or dboard frontend tree. setDCOffsetMode(TX) does nothing (:438-441, no else). setDCOffset/setIQBalance call `set_*_dc_offset`/`set_*_iq_balance` for both directions. Where the tree has no such node (e.g. TX on B2xx), UHD's multi_usrp only logs "not possible on this device" and returns [known]: **set succeeds without effect**. hasDCOffset/hasIQBalance check the mboard frontend tree only (:469-472, :496-499). getDCOffset/getIQBalance read the tree, a real value (:480-521).

##### C. LO offset facts
1. listFrequencies = ["RF" (Hz, the analog LO), "BB" (Hz, the FPGA DSP/CORDIC shift)] (:711-717). There is no CORR.
2. Yes. It overrides the overall setFrequency(dir,ch,f,args) (:627) and reads "OFFSET" (:631-634) → `tune_request_t(f, off)`: RF MANUAL at f+off, DSP AUTO. Device.cpp:360-398 is **not** used.
3. No. The offset goes to the RF LO and UHD's DSP removes it, so nothing is lost or mistuned. Concretely, OFFSET=-1e6 at f=900 MHz gives RF LO = 899.000 MHz (subject to synthesizer resolution) and DSP ≈ -1.000 MHz (sign per UHD convention); overall getFrequency ≈ 900 MHz. This needs the DSP range to cover 1 MHz, i.e. MCR/2 > 1 MHz [known]. If |OFFSET| exceeds the DSP range, UHD clips the DSP and the overall frequency differs from f. Nothing errors (UHD logs a warning) [known], so verify with getFrequency. This matches what libsdr's native uhd.c does (uhd.c:772-778, 1004-1010).
4. Overall getFrequency reads UHD (the property tree, i.e. what was applied). getFrequency("RF"/"BB") is the cached tune_result (UHD-10).

##### D. Rates
- The module has no rate grid of its own; everything is UHD's (UHD-12). [known] B2xx (AD936x): rate = MCR/decim. UHD picks the MCR automatically when `master_clock_rate` is not given; the MCR can be up to 61.44 MHz (56 MHz with 2 channels). Setting the device arg `master_clock_rate=26e6` (or setMasterClockRate(26e6), :832) makes 1083333.33 = 26e6/24 and 270833.33 = 26e6/96 **exact**. The auto pick usually also lands on an exact value, but UHD's choice is not documented to be exact [known: osmo-trx forces the MCR on B2xx]. getSampleRate returns the real MCR/decim value (a double), so asking for "1083333" yields 1083333.333…, which uhd.c treats as a 0.003 ppm difference (uhd.c:740-746).
- X3xx: MCR is fixed at 200 MHz or 184.32 MHz with integer decimation. 13e6/12 is **not** reachable: it rounds to 200e6/185 = 1081081.08 or 200e6/184 = 1086956.52, with a UHD warning and no error [known]. N2xx: MCR 100 MHz → 1086956.52 (/92) or 1075268.82 (/93) [known]. osmo-trx resamples on these [known]. E31x/E320 are AD936x, the same as B2xx [known].
- TX and RX at different rates: yes, both are set separately (:776-777). On one mboard they share the MCR, and each rate must be MCR/integer [known].

##### E. Frequency range
- The overall range comes from UHD; the RF component range is the **same** overall range (UHD-11). [inferred] UHD's `get_rx_freq_range` is the frontend range, possibly extended by DSP coverage. Real LO ranges are B2xx 70 MHz-6 GHz [known]; N2xx/X3xx depend on the daughterboard (WBX 50-2200 MHz, SBX 400-4400 MHz, UBX 10-6000 MHz, CBX 1.2-6 GHz, TwinRX RX only) [known]. Gaps: none in a single AD936x; some dboards report several ranges. metaRangeToRangeList keeps them all (TypeHelpers.hpp:38-46).

##### F. Interface
- Host link per device: B2xx USB3 (USB2 is about 8 MS/s CS16 practically [known]), N2xx GigE, X3xx 1/10 GigE or PCIe, E3xx embedded (the host is the ARM) [known]. Network device args are recv/send_frame_size and buff sizes; recv/send_buff_size is shown only when `addr` is in the make args (:41, :177).
- MTU = `get_max_num_samps` (UHD-3); B2xx USB3 is about 2000 samples sc16 [known]. Formats: CS8/CS12/CS16/CF32/CF64 (:117-126). Native: CS16, full scale 32768 (:128-132); WIRE sc8/sc16 (:147-157). Channels come from UHD (:107-112): B210 has 2x2 MIMO, X3xx has 2 per dboard slot. Full duplex: yes (separate rx/tx streamers). getFullDuplex is not overridden (`grep getFullDuplex` finds nothing), so it returns the Soapy default.

##### G. Capabilities
- Sensors (:907-941): listSensors is the mboard list (B2xx: ref_locked, plus gps_* with a GPSDO; X3xx: ref_locked, gps_*) and the per-channel list (lo_locked, rssi, temp on AD936x) [known names]. libsdr uhd.c already polls ref_locked, gps_locked and temp (uhd.c:286-295). Values come back as strings (`.value`) and ArgInfo types are mapped (TypeHelpers.hpp:103-118).
- GPIO (:964-999): `writeGPIO("BANK:ATTR")` writes CTRL/DDR/ATR_* and OUT (default); readGPIO is READBACK; banks come from `get_gpio_banks(0)` (B210 "FP0" [known]).
- Registers and settings: **none**. There is no listRegisterInterfaces, getSettingInfo or writeSetting (grep finds nothing). Tune args: mode_n and int_n_step (:745-768). Time sources: listTimeSources/setTimeSource (:857-870). Master clock: :832-840. getNativeDeviceHandle returns the `multi_usrp*` (:1005-1008).

##### H. Native libuhd / libsdr uhd.c vs SoapyUHD
| item | libuhd / libsdr uhd.c | SoapyUHD path |
|---|---|---|
| LO offset | uhd.c: tune_request RF MANUAL=f+lo_offset, DSP AUTO (uhd.c:772-778) | identical through `OFFSET` (:631-634) |
| ppm trim without LO retune | uhd.c: RF MANUAL = cached actual_rf, DSP AUTO (uhd.c:1599-1612) | possible: setFrequency(f', {RF: cached}) (:635-646). setFrequencyCorrection is a silent no-op (UHD-18) |
| tune result (target and actual RF/DSP) | full `uhd_tune_result_t` (uhd.c:474-478) | only actual_rf/actual_dsp through getFrequency(name), cached (UHD-10). No target_* or clipped_rf_freq |
| TX timestamps | secs+frac per chunk (uhd.c:1656-1659) | ns long long; same effect (:353-355) |
| TX start_of_burst | uhd.c sets it in the TX probe burst (uhd.c:1201) | **cannot** be set (UHD-7) [inferred low impact: UHD's streamers mostly derive burst starts themselves] |
| TX async events | recv_async_msg: underflow/seq/time/BURST_ACK (uhd.c:1215-1222, 1744-1762) | readStreamStatus on the TX stream: the same codes (UHD-8). USER_PAYLOAD is dropped |
| TX error text | `uhd_tx_streamer_last_error` (uhd.c:1686) | exception text through SoapySDRDevice_lastError; the return is just STREAM_ERROR (DeviceC.cpp:209-214) |
| RX metadata | full rx_metadata (out_of_sequence, fragment offset, start_of_burst) | only HAS_TIME/END_BURST/MORE_FRAGMENTS plus an error code (UHD-6) |
| buffer/latency args | device args (frame sizes, num frames), stream args (spp) | the same strings pass through (make args :1155; stream args :248). Device-level transport args must go in the make string (UHD-3) |
| actual rate | uhd.c uses got_rate for its time math (uhd.c:740-746) | getSampleRate is a real readback (:780-785) |
| sensors, clock/time source, serial | uhd.c (uhd.c:190-300, 843-855) | listSensors/readSensor, get/setClockSource, getHardwareInfo mboard_serial |
| USB reset of a wedged B2xx | uhd.c does it through sysfs outside UHD (uhd.c:1090-1165) | not in Soapy; a caller can do the same outside |
| GPIO, command time, time_next_pps, MCR | available | available (UHD-17, G) |
- Soapy-only extras: none of substance; it is a thin multi_usrp wrapper. Soapy adds generic multi-driver code at the cost of the cached component getters and the [min,max] lists.
- Installed 0.4.1-5 vs master 0.4.2: master's Changelog lists 0.4.2 "Minor fixes / CMake" and a "0.4.1 (pending)" block with "Fix getBandwidthRange() for RX" and "Fix get_tree() for X300 on UHD 4.0" (SoapyUHD/Changelog.txt:1-14). These may be missing from the Debian 0.4.1 build [inferred], so getBandwidthRange(RX) may differ. The `mtu` arg (UHD≥4.10) and EVENT_CODE_OK (UHD≥4.9) are compiled out with UHD 4.8 anyway.

##### I. Variants
SoapyUHD has **no** product or variant checks: it only distinguishes network devices by the `addr` arg (:41) and uses prop-tree paths. All variant handling is in UHD.
| variant | chip | freq range | max rate | interface | support |
|---|---|---|---|---|---|
| B200 / B210 | AD9364 / AD9361 (2x2) | 70 MHz-6 GHz | 56 MS/s (61.44 MHz MCR) | USB3 | stock SoapyUHD plus UHD; FPGA image must match the UHD version [known] |
| B200mini / B205mini | AD9364 | 70 MHz-6 GHz | 56 MS/s | USB3 | stock; separate b2xxmini images [known] |
| N200/N210 | dboard (WBX/SBX/UBX...) | per dboard | 25 MS/s sc16 (50 sc8) | GigE | stock; UHD 4 still supports the USRP2/N2xx class [known]; MCR 100 MHz, so GSM rates are inexact |
| X300/X310 | dboards | per dboard | 200 MS/s | 1/10 GigE, PCIe | stock; RFNoC in UHD 4, so the BB range falls back to ±rate/2 (UHD-11); MCR 200/184.32, so GSM rates are inexact |
| E310/E312/E320 | AD9361 | 70 MHz-6 GHz | 61.44 MS/s | embedded ARM (runs UHD locally) | stock on device; remote use through SoapyRemote [known] |
| cheap B210 clones (e.g. "B210 mini"/LibreSDR-style) | AD9361/AD9363 and other FPGAs | AD9363 nominally 325 MHz-3.8 GHz [known] | varies | USB3 | often need the vendor's FPGA image or a patched UHD; AD9363 parts may be software-unlocked; unreliable USB/clock [known] |
What breaks for a generic caller: getDriverKey is "b200", "x300" and so on, not "uhd" (UHD-2). setFrequencyCorrection is a silent no-op (UHD-18). TX setGainMode/setDCOffsetMode are silent no-ops (UHD-16/19). readStreamStatus on RX returns NOT_SUPPORTED (UHD-8). listSampleRates is [min,max] (UHD-13). Rates on X3xx/N2xx round silently (D). On B2xx, retuning or changing rate can change the MCR when it is auto [known], so set master_clock_rate explicitly.

---------------------------------------------------------------------
#### Remote (SoapyRemote/client/*.cpp, common/*)

##### A. CELLS
```cells Remote
make|Y|Remote-2
unmake|Y|Remote-2
enumerate|Y|Remote-2
getDriverKey|Y|Remote-1
getHardwareKey|Y|Remote-1
getHardwareInfo|Y|Remote-1
getNumChannels|Y|Remote-1
getStreamArgsInfo|P|Remote-3
setupStream|Y|Remote-3
getStreamMTU|Y|Remote-4
activateStream|Y|Remote-1,Remote-5
deactivateStream|Y|Remote-1,Remote-5
closeStream|Y|Remote-1,Remote-5
readStream|P|Remote-6
readStream.HAS_TIME|P|Remote-6
readStream.timeout0|Y|Remote-6
writeStream|P|Remote-7
writeStream.HAS_TIME|Y|Remote-7
writeStream.END_BURST|P|Remote-7
readStreamStatus|Y|Remote-8
setFrequency.overall|Y|Remote-1,Remote-9
setFrequency.OFFSET|Y|Remote-1,Remote-9
getFrequency|Y|Remote-1
listFrequencies|Y|Remote-1
getFrequencyComponent.RF|Y|Remote-1
getFrequencyComponent.BB|Y|Remote-1
getFrequencyComponent.CORR|Y|Remote-1
getFrequencyRange|Y|Remote-1
setSampleRate|Y|Remote-1
getSampleRate|Y|Remote-1
listSampleRates|Y|Remote-1
getSampleRateRange|Y|Remote-1
setBandwidth|Y|Remote-1
getBandwidth|Y|Remote-1
listBandwidths|Y|Remote-1
getBandwidthRange|Y|Remote-1
setGain|Y|Remote-1
getGain|Y|Remote-1
listGains|Y|Remote-1
getGainRange|Y|Remote-1
getGainElementRange|Y|Remote-1
hasGainMode|Y|Remote-1
setGainMode|Y|Remote-1
setAntenna|Y|Remote-1
getAntenna|Y|Remote-1
listAntennas|Y|Remote-1
listClockSources|Y|Remote-1
setClockSource|Y|Remote-1
getClockSource|Y|Remote-1
hasHardwareTime|Y|Remote-1
getHardwareTime|Y|Remote-1
setHardwareTime|Y|Remote-1
hasFrequencyCorrection|Y|Remote-1
setFrequencyCorrection|Y|Remote-1
hasDCOffsetMode|Y|Remote-1
setDCOffsetMode|Y|Remote-1
setDCOffset|Y|Remote-1
hasIQBalance|Y|Remote-1
setIQBalance|Y|Remote-1
```

##### B. Footnotes
- **Remote-1 (fwd)** Forwarded 1:1 over TCP RPC to the server's driver; the behaviour is the server driver's. Every setter and getter in client/Settings.cpp follows the same pattern: pack the call id and args, then `SoapyRPCUnpacker` waits for the reply (e.g. setFrequency :612-624, getFrequency :641-670, setSampleRate :737-748, hasFrequencyCorrection :371-384, setFrequencyCorrection :429-440). Nothing is cached or echoed on the client. Mapping of failures:
  - An exception in the server driver comes back as SOAPY_REMOTE_EXCEPTION, and the client throws `RemoteError: <msg>` (common/SoapyRPCUnpacker.cpp:137-144). In the C API that becomes -1/NAN/NULL plus lastError. A setter the server driver ignores still returns 0.
  - RPC reply timeout: 30 s by default (common/SoapyRPCUnpacker.hpp:20). The client checks every 3 s that the server is alive (SoapyRPCUnpacker.cpp:21, 46-54), and a dead server throws.
  - A call the server does not know throws "unknown call" on the server (server/ClientHandler.cpp:1618), which reaches the client as a RemoteError (T). So calls added after the server's version fail against older servers. Example: IQ balance auto / reference clock rate were added in 0.5.3 (Changelog.txt:8-14); the installed client 0.5.2 does not have them.
  - Each RPC is serialised by `_mutex`, including calls from the stream thread (activate/deactivate) [Streaming.cpp:378].
  - getDriverKey returns the **server's** driver key (e.g. "b200", "rtlsdr"), not "remote" (Settings.cpp:78-89).
- **Remote-2** make (client/Registration.cpp:162-181) needs `remote=<url>` (default scheme tcp, default service). translateArgs drops local driver/type and strips the `remote:` prefix from keys (Registration.cpp:17-45): `remote:driver=uhd` → `driver=uhd` on the server. Client-side device args: `timeout` (connect µs, Settings.cpp:22-24) and `prot` (default stream protocol, :44-45); these arrive as `remote:timeout`/`remote:prot` before the prefix is stripped. Enumerate uses SSDP/mDNS or `remote=` (Registration.cpp:57-72; `remote:timeout`, `remote:ipver`) and renames the server's driver/type keys to remote:driver/remote:type (:140-152). unmake: the destructor sends UNMAKE plus HANGUP and only logs on failure (Settings.cpp:48-70).
- **Remote-3** getStreamArgsInfo = the server driver's list **plus** remote:format (default native, options = the server's formats), remote:scale, remote:mtu (1500), remote:window (42 MiB; 16 KiB on Apple, common/SoapyRemoteDefs.hpp:47-51), remote:priority (0.5) and remote:prot (udp/tcp/none) (client/Streaming.cpp:63-135). It does not advertise remote:timeout. setupStream reads the following locally:
  - `remote:prot` (else the device-arg default, :146-148). `none` → bypass: SETUP_STREAM_BYPASS, with **no endpoint created** (:151-165). getStreamMTU, readStream and writeStream then dereference a null endpoint [inferred crash; endpoint initialised to nullptr in ClientStreamData.cpp:11-13].
  - `remote:format` (default = the server's native format when the client can convert it, :173-188).
  - `remote:scale` (default = native fullScale, :190-194).
  - `remote:mtu` (udp 1500, tcp 4096 = SOCKET_BUFFMAX, :205-208).
  - `remote:window` (:210-213).
  The server also reads mtu, window, priority and prot (server/ClientHandler.cpp:311-327), then passes **all** args, including the remote:* keys, to the device's setupStream (:330); SoapyUHD forwards unknown keys to UHD (UHD-3). Conversions on the client: CF32←CS16/CS12/CS8/CU8, CS16←CS12/CS8, or memcpy (:219-229). Other pairs throw. getStreamFormats adds CF32 when convertible (:33-45).
- **Remote-4** getStreamMTU is **local**: the endpoint buffer in elements = ((mtu − 48 − 24)/nchan)/elemSize (common/SoapyStreamEndpoint.cpp:16-19, 42-45; client/Streaming.cpp:357-362). With the defaults (UDP, CS16 on the wire, 1 channel) that is (1452−24)/4 = **357**. TCP gives 1006. It is not the device's MTU.
- **Remote-5** activate/deactivate forward flags, timeNs and numElems (Streaming.cpp:364-430). On master (0.5.4) an RPC failure is caught and returned as SOAPY_SDR_STREAM_ERROR (Changelog "#112"). Installed 0.5.2 predates that, so it throws, and the C API maps the exception to an error code [inferred]. closeStream sends CLOSE_STREAM and only logs on failure (:330-355).
- **Remote-6** readStream (Streaming.cpp:432-473) returns at most **one datagram** (≤357 elems by default) per call. With a fresh datagram, flags and timeNs are the **server's** values from its first device readStream for that datagram (ServerStreamData.cpp:184-222), so HAS_TIME and the ns time pass through as the server driver produced them. The flags still include END_BURST/ONE_PACKET/END_ABRUPT from a second non-blocking fill (:204-218). If the caller asks for fewer elements than the datagram holds, the **remainder call does not set flags or timeNs**: they keep the caller's input values, plus MORE_FRAGMENTS (:443-470). With libsdr, which passes flags=0 (soapy.c:1107, 1120), the remainder comes back **without HAS_TIME**, i.e. the time is lost for that call. Timeout 0: `waitRecv(0)` = select(0) → SOAPY_SDR_TIMEOUT if no datagram is queued (SoapyStreamEndpoint.cpp:166-171, Streaming.cpp:542). A gratuitous ACK is sent until the first packet arrives. Server-side errors (OVERFLOW etc.) arrive as a negative elems count and are returned as the code (SoapyStreamEndpoint.cpp:229-266). **UDP datagram loss or reordering is not an error**: it only logs "S" (:238-243); detect it from HAS_TIME gaps.
- **Remote-7** writeStream (Streaming.cpp:475-500) sends **at most one datagram** (≤357 elems with the defaults) per call and returns that count, so it is a partial write whenever numElems > MTU. **END_BURST is removed** when the call was truncated (:492). HAS_TIME and timeNs go into the datagram header unchanged (SoapyStreamEndpoint.cpp:324-341). The server writes with HAS_TIME on the first device write of that datagram only and clears it for the rest (ServerStreamData.cpp:120-140). So each datagram is timed correctly as long as the caller advances timeNs by the returned count (libsdr does, soapy.c:1074). The client's timeout is flow control only (waitSend, SoapyStreamEndpoint.cpp:286-299). Device errors (late, underflow) **never** come back from writeStream: the server reports them on the status channel (ServerStreamData.cpp:126-129) and **drops the rest of that datagram**. They can be read with readStreamStatus (Remote-8). The server retries a device TIMEOUT forever (:125).
- **Remote-8** readStreamStatus reads the status socket with select(timeoutUs) → TIMEOUT, or code/chanMask/flags/time as the server's device readStreamStatus produced them (Streaming.cpp:502-513, SoapyStreamEndpoint.cpp:374-400). It also carries the server's writeStream errors (Remote-7). If the server's device returns NOT_SUPPORTED (e.g. SoapyUHD RX, UHD-8), that code is sent **once** and the server's status thread exits (ServerStreamData.cpp:236-243). After that the client sees only TIMEOUT.
- **Remote-9** setFrequency forwards f and **the whole args map**, OFFSET included (Settings.cpp:612-624). OFFSET is handled by the server's driver (Y with UHD, the composite default with others), not by the client.

##### C. LO offset facts
1. listFrequencies is forwarded (Settings.cpp:672-685), so the components and units are the server driver's (for UHD: RF Hz, BB Hz).
2. The overall setFrequency is overridden only to forward it (Settings.cpp:612-624), with "OFFSET" passed in args. The server's driver decides; the client never applies Device.cpp:360-398 locally.
3. Same as the server driver: with UHD the offset is absorbed by the DSP (UHD C.3); with a composite-default driver the remainder can land in CORR (as on RTL-SDR).
4. getFrequency and getFrequency(name) are forwarded (Settings.cpp:641-670). Whether they read hardware or a cache depends on the server driver.

##### D. Rates
- All rate calls are forwarded (Settings.cpp:737-797), so the server driver's grid and rounding apply. The practical ceiling is the network (F). TX and RX rates are independent when the server driver allows it.

##### E. Frequency range
- Forwarded (Settings.cpp:687-716); the server driver's ranges.

##### F. Interface
- Link: TCP for control RPC; the stream uses UDP (default) or TCP to the same server (Streaming.cpp:196-202, 241-320). UDP datagram = remote:mtu (1500 by default; jumbo frames need remote:mtu=9000 [known]). The receive socket buffer is remote:window = 42 MiB, which needs `net.core.rmem_max/wmem_max` raised, or it logs "got N KiB" (SoapyStreamEndpoint.cpp:72-89) [known sysctl]. Flow control: the receiver ACKs every maxInFlight/8 sequences (8 buffers; SoapyRemoteDefs.hpp:83, SoapyStreamEndpoint.cpp:95-106, 248-252).
- Rate limit: GigE carries about 25-30 MS/s CS16 one-way [known]. Lower the wire format with remote:format=CS8 (the client converts to CF32, :225). Formats: the server's plus CF32. Native format: the server's (forwarded, :47-61). Channels: the server's; MIMO is supported, with channels packed in one datagram (SoapyStreamEndpoint.cpp:59-69, 329-332). Full duplex: yes (separate streams, each with its own sockets).

##### G. Capabilities
- Forwarded: sensors (Settings.cpp:1069-1155), registers (:1161-1257), settings (:1263-1345), GPIO (:1351-1440), I2C/SPI/UART (:1446-1535), time and clock sources and master/reference clock (:861-1063). Client-local: the log acceptor forwards server logs into the client's SoapySDR log (client/LogAcceptor.cpp).

##### H. Native vs wrapper
- The client adds one extra layer: timestamps pass through as ns; TX async/late errors arrive only through readStreamStatus; packet loss is only a log "S"; partial reads and writes are capped at one datagram. Latency: the server's device readStream has a 100 ms timeout followed by a non-blocking fill (ServerStreamData.cpp:178-218), and writes block up to 100 ms per retry (SoapyRemoteDefs.hpp:70).
- Installed 0.5.2 vs master 0.5.4: master adds the RPC-failure-to-error-code handling for activate/deactivate/closeStream (#112), peer-controlled length checks in acquireRecv (#114; SoapyStreamEndpoint.cpp:204-236), fail-on-peer-close (#113), and the IQ balance auto and ref clock API (0.5.3) (Changelog.txt:1-14). So with 0.5.2, a dead server during activate throws, a malformed datagram is not bounds-checked, and IQ balance mode / ref clock calls fall back to the Soapy defaults on the client [inferred: not overridden in 0.5.2].

##### I. Variants (protocol)
| variant | notes |
|---|---|
| remote:prot=udp (default) | separate stream and status UDP sockets, client binds, server connects (Streaming.cpp:244-320); loss is only logged (Remote-6) |
| remote:prot=tcp | reliable; mtu 4096 chunking (:205), status over a second TCP connection (:284-301); timeout only before the header (MSG_WAITALL afterwards, SoapyStreamEndpoint.cpp:190-191) |
| remote:prot=none | bypass: the server sets up the device stream but the client creates no endpoint, so stream calls on the client dereference null [inferred crash] (Streaming.cpp:151-165) |
| server version | one RPC version constant 0x000400 (SoapyRemoteDefs.hpp:104); calls added later raise "unknown call" on older servers (ClientHandler.cpp:1618), which the client sees as T |

### GROUP pluto — SoapyPlutoSDR upstream (PlutoUp) vs pgreenland fork (PlutoPG)

Sources:
- PlutoUp = `SoapyPlutoSDR/` (pothosware, commit 0496575). Paths below without a prefix are relative to `soapy-src/SoapyPlutoSDR/`.
- PlutoPG = `github.com/pgreenland/SoapyPlutoSDR` (commit c16932b, "Integrate timestamping support with iio"). Cited as `PG:<file>:<line>`.
- PlutoPG is the module that is actually installed: `/usr/local/lib/SoapySDR/modules0.8/libPlutoSDRSupport.so`. Its build has libad9361 and libusb (`PG:build/CMakeCache.txt:244-259`), so `HAS_AD9361_IIO` and `HAS_LIBUSB1` are defined.
- Native libraries: libiio 0.26 and libad9361 0.3 (dpkg).

What `diff -ru` shows:
- PG forks an older upstream. It lacks upstream's RX buffer doubling above 10 Msps, the `-19` scan fix and the refcounted ctx.
- PG adds:
  - timestamps in the plain-iio streamers;
  - USB "sdrgadget" and UDP "direct" streamers (`*Gadget.cpp`, FIFO.hpp);
  - stream/device args `timestamp_every`, `direct`/`usb_direct`, `udp_packet_size`, `loopback`;
  - `hasHardwareTime`, `getHardwareTime`, `setHardwareTime`;
  - activateStream on the TX streamer.
- PG changes:
  - a fixed 4096-sample TX buffer;
  - a cached enumerate;
  - the destructor.
- Gain, frequency, antenna, bandwidth, sensor and settings code is byte-identical apart from line offsets (PG Settings.cpp ≈ upstream +54 lines).

```cells PlutoUp
make|P|PlutoUp-1
unmake|Y|PlutoUp-1
enumerate|Y|PlutoUp-2
getDriverKey|Y|PlutoUp-3
getHardwareKey|P|PlutoUp-3
getHardwareInfo|Y|PlutoUp-3
getNumChannels|P|PlutoUp-4
getStreamArgsInfo|P|PlutoUp-5
setupStream|Y|PlutoUp-4,PlutoUp-5,PlutoUp-6
getStreamMTU|Y|PlutoUp-7
activateStream|Y|PlutoUp-6
deactivateStream|Y|PlutoUp-6
closeStream|Y|PlutoUp-6
readStream|Y|PlutoUp-8
readStream.HAS_TIME|I|PlutoUp-8
readStream.timeout0|P|PlutoUp-8
writeStream|P|PlutoUp-9
writeStream.HAS_TIME|I|PlutoUp-9
writeStream.END_BURST|P|PlutoUp-9
readStreamStatus|E|PlutoUp-10
setFrequency.overall|D|PlutoUp-11
setFrequency.OFFSET|D|PlutoUp-11
getFrequency|Y|PlutoUp-12
listFrequencies|Y|PlutoUp-11
getFrequencyComponent.RF|Y|PlutoUp-12
getFrequencyComponent.BB|P|PlutoUp-12
getFrequencyComponent.CORR|P|PlutoUp-12
getFrequencyRange|P|PlutoUp-13
setSampleRate|P|PlutoUp-14
getSampleRate|Y|PlutoUp-15
listSampleRates|P|PlutoUp-16
getSampleRateRange|P|PlutoUp-16
setBandwidth|Y|PlutoUp-17
getBandwidth|Y|PlutoUp-17
listBandwidths|P|PlutoUp-17
getBandwidthRange|D|PlutoUp-17
setGain|P|PlutoUp-18
getGain|Y|PlutoUp-18
listGains|Y|PlutoUp-18
getGainRange|P|PlutoUp-18
getGainElementRange|P|PlutoUp-18
hasGainMode|Y|PlutoUp-19
setGainMode|P|PlutoUp-19
setAntenna|P|PlutoUp-20
getAntenna|P|PlutoUp-20
listAntennas|P|PlutoUp-20
listClockSources|D|PlutoUp-21
setClockSource|D|PlutoUp-21
getClockSource|D|PlutoUp-21
hasHardwareTime|D|PlutoUp-21
getHardwareTime|D|PlutoUp-21
setHardwareTime|D|PlutoUp-21
hasFrequencyCorrection|D|PlutoUp-22
setFrequencyCorrection|D|PlutoUp-22
hasDCOffsetMode|Y|PlutoUp-23
setDCOffsetMode|D|PlutoUp-23
setDCOffset|D|PlutoUp-23
hasIQBalance|D|PlutoUp-23
setIQBalance|D|PlutoUp-23
```

#### PlutoUp footnotes

General rule for both drivers: every setter calls `iio_*_write` and ignores its return value. Out-of-range or invalid values (frequency, rate, bandwidth, gain, antenna) are rejected by the kernel and dropped silently, and the C API returns 0. Only the getters show it.

- **PlutoUp-1** Settings.cpp:6-48, 50-81
  - The IIO context is a file-static `ctx` that is shared by every instance (:6, :17).
  - A second `make` reuses the first context and ignores its own `uri`/`hostname`, so two Plutos cannot be opened in one process.
  - Open order: `uri` > `hostname` > `iio_create_default_context` (:19-27).
  - The constructor forces RX antenna "A_BALANCED", manual gain and TX antenna "A" (:44-46).
  - unmake (the destructor):
    - closes the streams;
    - restores the FPGA rate when ×8 decimation or interpolation was on (:60-70);
    - destroys ctx at refcount 0.
- **PlutoUp-2** Registration.cpp:10-152
  - Scans the backends "local", "usb=0456:b673" and "ip" (:21).
  - The USB scan first checks VID:PID 0456:b673 with libusb, then sleeps 500 ms (:24-74).
  - A context is accepted only if it has the IIO devices `ad9361-phy`, `cf-ad9361-lpc` and `cf-ad9361-dds-core-lpc` (:127-131).
  - `hostname` is tried only when a backend scan finds 0 contexts (:98-116).
  - A `uri` filter must match exactly (:133).
  - Error -19 is skipped (:84).
- **PlutoUp-3** Settings.cpp:87-121
  - The driver key is "PlutoSDR". The hardware key is the constant "ADALM-PLUTO" for any AD9361 IIO target, clones included.
  - HardwareInfo returns the libiio and backend versions plus all context attributes (firmware version, model, serial, uri and so on).
- **PlutoUp-4** Settings.cpp:128-131 and Streaming.cpp:336-343, 620-628
  - `getNumChannels` is always 1.
  - setupStream ignores the channel IDs: N requested channels enable the first 2N IIO channels (voltage0..). `channels={1}` therefore streams channel 0.
  - Two channels (`{0,1}`) work only on 2R2T firmware [inferred].
  - Every gain, frequency, antenna and bandwidth call uses `voltage0` only (e.g. Settings.cpp:350, 430, 578), so the second channel cannot be controlled.
- **PlutoUp-5** Streaming.cpp:40-45, 345-356, 630-641
  - getStreamArgsInfo returns an empty list.
  - The only stream arg setupStream reads is `bufflen` (samples, RX and TX). It sets a fixed buffer size and MTU that survive rate changes.
  - A non-numeric `bufflen` is ignored silently.
  - Formats: CS8, CS12, CS16, CF32. Anything else throws (:108-111).
- **PlutoUp-6** Streaming.cpp:84-140, 142-167, 185-228, 513-554
  - setupStream powers up the RX or TX LO (`altvoltage0/1 powerdown=false`, :118, :130). closeStream powers it down (:151, :163).
  - The RX streamer constructor already creates the IIO buffer (:350/:363 → :571), so DMA runs from setupStream.
  - activateStream:
    - any flag other than END_BURST returns NOT_SUPPORTED (:191), so HAS_TIME in activate is refused;
    - timeNs and numElems are ignored;
    - for RX it destroys and recreates the buffer (:513-534);
    - for TX it does nothing and returns 0.
  - deactivate: for RX it cancels and destroys the buffer; for TX it pushes the partial buffer, zero-padded (:222, :846-878).
- **PlutoUp-7** Streaming.cpp:169-183, 276-314, 665-692
  - MTU equals the buffer size.
  - Auto size is the next power of 2 ≥ rate/60. RX doubles it once above 10 Msps if the buffer is under 25 ms (cap 2^19). TX uses the same rule without doubling.
  - At the GSM rates (sizes are the same for RX and TX):

    | Rate | Buffer | Duration |
    |---|---|---|
    | 1083333 | 32768 | 30.2 ms |
    | 270833 | 8192 | 30.2 ms |

  - setSampleRate re-sizes the buffer: it destroys and recreates it, and any TX samples still queued in it are dropped (:701-724).
- **PlutoUp-8** Streaming.cpp:383-511 (recv)
  - Ignores `timeoutUs`.
  - When its buffer is empty it calls blocking `iio_buffer_refill`. The buffer is in default blocking mode; `iio_buffer_set_blocking_mode` is never called (grep). The call waits for a whole buffer, about 30 ms at the GSM rates.
  - Later calls are served from memory.
  - `readStream(timeout=0)` therefore blocks for up to one buffer period.
  - Any refill error is returned as TIMEOUT (:402-403). With no buffer it returns 0 (:394-396).
  - `flags` and `timeNs` are never written, so no HAS_TIME, and `flags` comes back with whatever the caller passed in.
  - No OVERFLOW is ever reported: kernel DMA overruns are invisible.
  - CF32 conversion is /2048: RX samples are 12-bit LSB-aligned.
- **PlutoUp-9** Streaming.cpp:730-844, 851-878 (send)
  - Ignores `timeNs`, `HAS_TIME` and `timeoutUs`; `iio_buffer_push` blocks.
  - Writes are partial: it accepts min(free space in the buffer, numElems) and returns that count.
  - Samples stay in host memory until the buffer is full (32768 at 1.08 Msps, about 30 ms) and only then are pushed. Kernel buffers add more queue on top (count not settable, see H).
  - END_BURST: the buffer is pushed only if the whole request fit (`numElems==items`, :830). The rest of the buffer is zero-padded (:857-864), so each burst costs one full buffer of air time. Without timestamps this shifts all later samples, so TDMA timing cannot be held.
  - A short push returns SOAPY_SDR_ERROR (:837-839).
  - CF32 is scaled ×32767.999 (MSB-aligned) with no clipping. Note that `(int16_t)` of a value ≥ 1.0 overflows.
- **PlutoUp-10** Streaming.cpp:266-274: readStreamStatus always returns NOT_SUPPORTED, so there is no TX underflow or late reporting.
- **PlutoUp-11** listFrequencies returns `{"RF"}` only (Settings.cpp:535-540). Overall setFrequency is not overridden (hpp count-grep: 0), so the Device.cpp:360-398 default runs. See C.
- **PlutoUp-12** Named set/get ignore `name`.
  - setFrequency (Settings.cpp:484-499) truncates to `long long` and writes `frequency` on `altvoltage0` (RX LO) or `altvoltage1` (TX LO).
  - getFrequency (:501-525) reads the same attribute back from hardware (PLL-quantized [known]). It returns 0 if the read fails.
  - So `getFrequency(…,"BB")` and `getFrequency(…,"CORR")` return the RF LO, not 0.
  - `setFrequency(…,"BB"/"CORR",x)` retunes the RF LO to x Hz. A small or negative x is rejected by the kernel and dropped silently.
  - getFrequencyArgsInfo is empty (:527-533).
- **PlutoUp-13** Settings.cpp:542-546
  - Constant 70 MHz–6 GHz for RX and TX, any name. The overall default (Device.cpp:419-458) adds nothing, because there is only one component.
  - Not variant-aware: see E.
- **PlutoUp-14** Settings.cpp:551-614. See D.
- **PlutoUp-15** Settings.cpp:616-639
  - Reads `sampling_frequency` of the FPGA core: `cf-ad9361-lpc` for RX, `cf-ad9361-dds-core-lpc` for TX.
  - This is a real readback of the post-decimation rate, as integer Hz.
- **PlutoUp-16** Settings.cpp:641-676
  - listSampleRates: {65105, 1e6, 2e6, …, 10e6}.
  - Range: [25e6/384 = 65104.17, 61.44e6] with libad9361, or [25e6/96 = 260416.7, 61.44e6] without it.
  - The 61.44e6 maximum is not sustainable over USB2 [known].
- **PlutoUp-17** Settings.cpp:678-732
  - setBandwidth writes `rf_bandwidth` on ad9361-phy voltage0 (truncated). The kernel clamps it [known].
  - getBandwidth reads it back.
  - listBandwidths: {0.2e6, 1e6, …, 10e6}.
  - getBandwidthRange is not overridden (hpp count-grep: 0). The default (Device.cpp:560) turns that list into 11 zero-width ranges, although the hardware is continuous [known: AD9363 200 kHz–20 MHz; AD9361/4 up to 56 MHz].
- **PlutoUp-18** Settings.cpp:388-478
  - listGains: {"PGA"}, both directions.
  - The overall setGain is overridden (:425), and setGain(name) forwards to it, ignoring the name (:443-446).
  - Gain is truncated to an integer dB (:427).
  - RX: writes `hardwaregain`.
    - The range is a constant (0, 73). The real range depends on LO frequency [known: about −1..73 below 1.3 GHz, −3..71 to 4 GHz, −10..62 above].
    - While AGC is on, the kernel rejects manual writes [known], and they are dropped silently.
  - TX: writes `hardwaregain = value − 89`, i.e. attenuation −89..0 dB. The range is reported as (0, 89); the 0.25 dB attenuation steps are lost to truncation.
  - getGain reads `hardwaregain` from hardware (+89 for TX). The overall getGain default is the same value, because min = 0.
- **PlutoUp-19** Settings.cpp:395-423
  - hasGainMode: true for RX, false for TX.
  - setGainMode(RX) writes `gain_control_mode`: "slow_attack" or "manual". The fast_attack and hybrid modes are not reachable.
  - The flag `gainMode` is shared by both directions and is written even for TX, which does no hardware change (:405). getGainMode returns this echo, not a hardware read.
- **PlutoUp-20** Settings.cpp:338-373
  - setAntenna writes `rf_port_select` with any string; invalid names are dropped silently.
  - listAntennas: {"A_BALANCED"} for RX, {"A"} for TX.
  - getAntenna returns those constants whatever is actually selected (constant, not a readback).
- **PlutoUp-21** No ClockSource or HardwareTime methods (hpp count-grep: 0). Defaults apply:
  - listClockSources: empty;
  - setClockSource: no-op;
  - getClockSource: "";
  - hasHardwareTime: false;
  - getHardwareTime: 0;
  - setHardwareTime: no-op (Device.cpp:648).
- **PlutoUp-22** No FrequencyCorrection method (count 0) and no "CORR" component, so hasFrequencyCorrection is false and setFrequencyCorrection is a no-op (Device.cpp:241-257). The README says to set `xo_correction` in the Pluto config.txt instead.
- **PlutoUp-23** hasDCOffsetMode is overridden to return false (Settings.cpp:379-382). setDCOffsetMode, setDCOffset, hasIQBalance and setIQBalance are not overridden (count 0), so they are no-ops / false. The AD9361 runs hardware BB/RF DC and quadrature tracking by default [known], and none of it is exposed.

```cells PlutoPG
make|P|PlutoPG-1
unmake|P|PlutoPG-1
enumerate|P|PlutoPG-2
getDriverKey|Y|PlutoUp-3
getHardwareKey|P|PlutoUp-3
getHardwareInfo|Y|PlutoUp-3
getNumChannels|P|PlutoUp-4
getStreamArgsInfo|P|PlutoPG-3
setupStream|Y|PlutoPG-3,PlutoUp-4
getStreamMTU|Y|PlutoPG-4
activateStream|Y|PlutoPG-5
deactivateStream|Y|PlutoPG-5
closeStream|Y|PlutoUp-6
readStream|Y|PlutoPG-6
readStream.HAS_TIME|P|PlutoPG-6,PlutoPG-7
readStream.timeout0|P|PlutoPG-6
writeStream|P|PlutoPG-8
writeStream.HAS_TIME|P|PlutoPG-7,PlutoPG-8
writeStream.END_BURST|P|PlutoPG-8
readStreamStatus|E|PlutoPG-9
setFrequency.overall|D|PlutoUp-11
setFrequency.OFFSET|D|PlutoUp-11
getFrequency|Y|PlutoUp-12
listFrequencies|Y|PlutoUp-11
getFrequencyComponent.RF|Y|PlutoUp-12
getFrequencyComponent.BB|P|PlutoUp-12
getFrequencyComponent.CORR|P|PlutoUp-12
getFrequencyRange|P|PlutoUp-13
setSampleRate|P|PlutoUp-14,PlutoPG-10
getSampleRate|Y|PlutoUp-15
listSampleRates|P|PlutoUp-16
getSampleRateRange|P|PlutoUp-16
setBandwidth|Y|PlutoUp-17
getBandwidth|Y|PlutoUp-17
listBandwidths|P|PlutoUp-17
getBandwidthRange|D|PlutoUp-17
setGain|P|PlutoUp-18
getGain|Y|PlutoUp-18
listGains|Y|PlutoUp-18
getGainRange|P|PlutoUp-18
getGainElementRange|P|PlutoUp-18
hasGainMode|Y|PlutoUp-19
setGainMode|P|PlutoUp-19
setAntenna|P|PlutoUp-20
getAntenna|P|PlutoUp-20
listAntennas|P|PlutoUp-20
listClockSources|D|PlutoUp-21
setClockSource|D|PlutoUp-21
getClockSource|D|PlutoUp-21
hasHardwareTime|P|PlutoPG-11
getHardwareTime|T|PlutoPG-11
setHardwareTime|T|PlutoPG-11
hasFrequencyCorrection|D|PlutoUp-22
setFrequencyCorrection|D|PlutoUp-22
hasDCOffsetMode|Y|PlutoUp-23
setDCOffsetMode|D|PlutoUp-23
setDCOffset|D|PlutoUp-23
hasIQBalance|D|PlutoUp-23
setIQBalance|D|PlutoUp-23
```

#### PlutoPG footnotes

Where a row cites PlutoUp-n, PlutoPG behaves the same as PlutoUp-n: gain, frequency, rate, bandwidth, antenna, sensor and settings code is identical.

- **PlutoPG-1** PG:PlutoSDR_Settings.cpp:19, 27-87, 89-135
  - Same static shared ctx as PlutoUp-1, but there is no instance refcount: every destructor calls `iio_context_destroy(ctx)` (:104-107).
  - The destructor destroys ctx *before* resetting the streams (:115-121), so the stream destructors call `iio_buffer_destroy` on a dead context [inferred: use-after-free].
  - It does not call closeStream, so the LOs are not powered down.
  - The constructor additionally parses `direct`/`usb_direct`, `loopback` and `timestamp_every`; these can throw (:83-86).
- **PlutoPG-2** PG:PlutoSDR_Registration.cpp:10-14: `results` is a file-static vector returned as-is once it is non-empty. Later enumerates ignore their args, including the `uri` filter and `hostname`, and never rescan.
- **PlutoPG-3** PG:PlutoSDR_Streaming.cpp:36-41, 109-112, 121-175; PG:PlutoSDR_Settings.cpp:811-939
  - getStreamArgsInfo is still empty, but setupStream reads:
    - `bufflen` (now throws if non-numeric);
    - `timestamp_every` (samples between timestamps, per direction);
    - `direct` or legacy `usb_direct` ("0"/"1");
    - `udp_packet_size` (default 1472);
    - `loopback` (0 = off, 1 = digital, 2 = analog; written via the debug attr "loopback" and sticky across streams).
  - `direct=1` selects a streamer by the iio context name:
    - "usb" → libusb bulk on the "sdrgadget" interface;
    - "network" → UDP control/data on ports 30432/30433 (:23-24).
    - Both need the pgreenland firmware.
  - Without `direct`, the plain iio streamers are used.
- **PlutoPG-4**
  - RX MTU = buffer − timestamp_size_samples (PG:PlutoSDR_Streaming.cpp:657-660). TX MTU = buf_size − timestamp_size_samples (:796-799).
  - timestamp_size_samples is 2 for one channel even with timestamps off, so the MTU is 32766 or 8190, and 4094 for TX.
  - The RX auto size has no >10 Msps doubling (:321-342).
  - TX default is a fixed 4096 samples (:752-755) instead of upstream's rate-based size: 3.8 ms at 1.083 Msps, 15 ms at 270.8 ksps. Lower latency than upstream.
  - With timestamps, both buffers are `timestamp_every`+2 samples, and `bufflen` must equal that or setupStream throws (:397-405, :735-743).
- **PlutoPG-5**
  - activateStream: same flag check (NOT_SUPPORTED for HAS_TIME, :233-234). It now also calls TX `start`, which is a no-op for iio (PG:SoapyPlutoSDR.hpp:79-83) and starts a worker thread for the gadgets.
  - deactivate TX calls `stop` = flush (hpp:84-87).
- **PlutoPG-6** PG:PlutoSDR_Streaming.cpp:436-586
  - iio path: same blocking `iio_buffer_refill`, `timeoutUs` ignored, so `timeout=0` blocks for up to one buffer.
  - `flags` is now cleared on every call (:573).
  - With `timestamp_every>0`, the first 8 bytes of each buffer are taken as a u64 tick count (:465-472). Each call sets HAS_TIME with `timeNs = ticksToTimeNs(ticks, sample_rate)`, where `sample_rate` is the cached FPGA-side rate. Ticks advance by the samples returned (:574-582).
  - The time is a device sample counter converted to ns, not wall-clock or PPS.
  - Gadget path:
    - recv pops a 16-deep queue and is non-blocking when timeoutUs=0, returning TIMEOUT if empty (PG:PlutoSDR_RXStreamerUSBGadget.cpp:124-131; PG:FIFO.hpp:91-116).
    - The queue overwrites the oldest entry when full (`queue(16,true)`, RXStreamerUSBGadget.cpp:19, :374), so overflows are silent; timestamp jumps are the only sign.
    - The first 32 buffers are dropped (:363).
- **PlutoPG-7 (timestamps need FPGA support; iio path never configures it)**
  - `update_device_timestamp_every()` writes FPGA register 0x800000BC: bits 31:1 = interval, bit 0 = decimator enable (PG:PlutoSDR_TimestampEvery.hpp:8-40).
  - It is called only from the four gadget streamers (RXStreamerIPGadget.cpp:89, RXStreamerUSBGadget.cpp:96, TXStreamerIPGadget.cpp:84, TXStreamerUSBGadget.cpp:92).
  - grep finds no call in PlutoSDR_Streaming.cpp or PlutoSDR_Settings.cpp.
  - So with plain iio plus `timestamp_every`, the driver still strips or overwrites 8 bytes per buffer and claims HAS_TIME, but the FPGA's timestamp mode depends on whatever earlier state left in that register.
  - On stock FPGA firmware, the RX "time" is two samples of IQ data and TX sends the 8-byte timestamp as two garbage samples [inferred].
- **PlutoPG-8** iio TX send, PG:PlutoSDR_Streaming.cpp:801-976
  - With `timestamp_every>0`, HAS_TIME is mandatory; without it the driver throws (:815-819). C writeStream then returns SOAPY_SDR_STREAM_ERROR (SoapySDR lib/DeviceC.cpp:209-214, ErrorHelpers.hpp:17-19).
  - If the buffer is partly filled, the gap `timeNs − next tick` is zero-filled, clipped to the free space (:822-855).
  - A late or backwards time makes the unsigned diff wrap, so the rest of the buffer is zero-filled and pushed, and a new buffer is started at the late timestamp. There is no error or late report.
  - An empty buffer gets the u64 timestamp in its first 2 sample slots (:858-867).
  - END_BURST is as upstream: pushed only if `numElems==items`, zero-padded to the full buffer (:962-972). With timestamps the next burst re-anchors, so padding no longer shifts timing.
  - `timeoutUs` is ignored (blocking push).
  - TX ticks use `sample_rate` read once at construction (:707), and the iio `set_samplerate` is a no-op (PG:SoapyPlutoSDR.hpp:89-91). setSampleRate after setupStream therefore leaves TX tick conversion at the old rate.
  - Gadget TX:
    - queue push honours timeoutUs and returns TIMEOUT when full (TXStreamerUSBGadget.cpp:283-295);
    - USB bulk errors are swallowed (:384-387);
    - IP gadget: HAS_TIME is optional, and without it the timestamps continue (TXStreamerIPGadget.cpp:145-156);
    - USB gadget: a new buffer always takes `timeNs` whether HAS_TIME is set or not (TXStreamerUSBGadget.cpp:162-175).
- **PlutoPG-9** readStreamStatus is still NOT_SUPPORTED (PG:PlutoSDR_Streaming.cpp:311-319). No underflow, late or overflow reporting on any path.
- **PlutoPG-10** PG:PlutoSDR_Settings.cpp:605-668: same as PlutoUp-14, with one bug. The TX branch passes `decimation ? rate/8 : rate`, the RX flag (:660), to `tx_stream->set_samplerate`. That is a no-op for iio, but the gadget TX gets ×8 the rate when TX uses interpolation and RX does not.
- **PlutoPG-11** PG:PlutoSDR_Settings.cpp:792-805
  - `hasHardwareTime(what)` ignores `what`. It returns true if `timestamp_every` was given at make or in any setupStream (sticky members).
  - `getHardwareTime` and `setHardwareTime` always throw "not yet implemented", so the C API returns −1. A caller that trusts hasHardwareTime will fail here.

#### C. LO offset facts (both drivers identical)

1. **Components:** listFrequencies = `["RF"]` only, in Hz, for both RX and TX (Settings.cpp:535-540; PG:Settings.cpp:589-594). There is no BB, CORR or second LO.
2. **No override:** neither driver overrides overall `setFrequency(dir,ch,f,args)` (hpp count-grep: 0), and neither reads "OFFSET" (grep). The default Device.cpp:360-398 runs:
   - `freq = f + OFFSET`, and `setFrequency("RF", f+OFFSET)` sets the LO there;
   - `freq -= getFrequency("RF")`, then `-= OFFSET`, leaving a remainder of about −OFFSET plus the PLL quantization error;
   - the loop ends, so the remainder is **lost**.
3. **Where the remainder goes: nowhere.** There is no DSP or CORR stage, so no correction is applied anywhere.
   - With `OFFSET=-1e6` and f = 935.2 MHz, the RX LO is at 934.2 MHz and the wanted carrier appears at **+1 MHz** in the IQ stream. For TX, the TX LO is at f−1 MHz and baseband at 0 Hz is radiated at f−1 MHz.
   - Correct reception or transmission needs the caller to mix by +1 MHz (RX) or pre-shift by +1 MHz (TX) itself.
   - Overall getFrequency = the RF readback = f−1e6, so a getter check sees the mismatch.
   - Side hazard: `args` like `{"BB":"…"}` are ignored (no BB component). An explicit named `setFrequency("BB"/"CORR", x)` retunes the RF LO to x (PlutoUp-12).
4. **Getters read hardware:** getFrequency and getFrequencyComponent read `frequency` of altvoltage0/1 from hardware (Settings.cpp:501-525), with no cache. But `name` is ignored, so the BB and CORR "components" return the RF LO value, and summing components would double the frequency.

#### D. Rates

Values reported:
- listSampleRates and the range are as in PlutoUp-16. With libad9361, the range minimum 65104.17 is reachable only through FPGA ×8 decimation.

What `setSampleRate` really does (Settings.cpp:551-614; PG:605-668):
1. `(long long)rate` truncates the request.
2. If rate < 25e6/(12·fir), where fir = 4 with libad9361 (threshold 520833.3) or 1 without it (2083333.3), it sets decimation/interpolation and rate×8.
3. Below 25e6/48/8 = 65104 it logs CRITICAL but still writes, and does not throw.
4. It writes `ad9361-phy voltage0 sampling_frequency` = rate (or ×8). It then writes the FPGA core `sampling_frequency` = rate (or ×8/8, which selects the ×8 FPGA FIR decimator/interpolator [known]).
5. It calls `ad9361_set_bb_rate(dev, rate or ×8)` (ad9361.h:124), which loads one of three generic FIRs and sets the rate. Failure is logged ERROR only.

All iio return values are ignored.

The AD9361 baseband rate (phy) is common to RX and TX [known], and `ad9361_set_bb_rate` is called for either direction. So:
- Setting TX also sets the RX phy rate.
- RX and TX can differ only by the FPGA ×8 decimation/interpolation flag. For example, RX 1083333 and TX 270833 leaves both phy rates at 2166664, and the RX rate silently changes. getSampleRate(RX) does show it, because it reads the FPGA core.

getSampleRate is a real readback in integer Hz (PlutoUp-15).

GSM rates, assuming the installed build with libad9361:

| Requested | Path | Phy rate | Delivered / readback | Error |
|---|---|---|---|---|
| 1083333.33 (13e6/12) | truncated to 1083333; ≥ 520833, no decimation | 1083333 (FIR ×4 loaded by `ad9361_set_bb_rate`) | 1083333 | −0.333 Hz = −0.31 ppm |
| 270833.33 (13e6/48) | truncated to 270833; < 520833, ×8 path | 2166664 | 270833 (FPGA ÷8) | −1.23 ppm |

- 1083333.33: −0.31 ppm is about 1 GSM symbol of drift every ~12 s. The getter returns 1083333, never 13e6/12.
- 270833.33: the truncation is baked in by the ×8 path.
- Without libad9361, 1083333 would take the ×8 path too, with phy 8666664.
- Exact rates are impossible through this API, because sysfs and `ad9361_set_bb_rate` both take integer Hz.
- Whether the AD9361 BBPLL hits the integer request exactly is not in these sources [inferred: residual error is BBPLL fractional quantization, which is very small].

Exact workaround [inferred]: request an integer multiple and decimate in software. Examples:
- 3.25e6 = 13e6/4, then ÷3 → 1083333.33 or ÷12 → 270833.33;
- 6.5e6 or 13e6;
- phy 26e6 with FPGA ÷8 = 3.25e6.

#### E. Frequency range

- `getFrequencyRange` returns a constant [70e6, 6e9] for RX and TX (Settings.cpp:542-546). The overall range is the same (one component).
- Real ranges [known]:

  | Configuration | RX | TX |
  |---|---|---|
  | Stock ADALM-Pluto firmware (AD9363 profile) | 325–3800 MHz | 325–3800 MHz |
  | With the "ad9364" env hack, or AD9361/AD9364 clones | 70 MHz–6 GHz | ≈47 MHz–6 GHz |

- On stock firmware, values outside the real range are rejected by the kernel and dropped silently, and the LO stays where it was. getFrequency shows the old LO.
- No gaps inside the range.
- The driver has no chip or firmware detection.

#### F. Interface

- Host links, all through libiio:
  - `usb:` (USB2 HS, libiio USB backend);
  - `ip:` (iiod over TCP: USB RNDIS/ECM network gadget at 192.168.2.1 by default [known], or Ethernet on PlutoPlus/clones);
  - `local:` (running on the Pluto's own ARM).
- PG `direct=1` adds a raw USB bulk "sdrgadget" interface or UDP (packet 1472 B default, jumbo 8972) — firmware-specific.
- Practical rate: about 4–5 Msps CS16 single channel over USB2, lower in full duplex and over iiod/TCP [known]. Upstream comments report losses at 13–15 Msps over GbE without larger buffers (Streaming.cpp:294-298).
- MTU = buffer size (PlutoUp-7, PlutoPG-4).
- Formats: CS8, CS12, CS16, CF32 (Streaming.cpp:17-27).
- Native format is CS16 (:29-38).
  - RX full scale 2048 (12-bit LSB-aligned).
  - TX full scale 32768 (12-bit MSB-aligned).
- CS12 TX needs the direct-copy layout or it throws (:783-786).
- `getFullDuplex` is true (Settings.cpp:133-136).
- Channels: `getNumChannels` is 1. Multi-channel streams are possible only by passing `channels={0,1}` (PlutoUp-4).

#### G. Capabilities

- Sensors (Settings.cpp:210-305):
  - names: `xadc_temp0`, `xadc_voltage0..8`, `adm1177_current0`, `adm1177_voltage0`, `ad9361-phy_temp0`, `ad9361-phy_voltage2`;
  - value = `input`, or (`raw`+`offset`)·`scale`, then /1000, so °C, V or A;
  - an unknown device (e.g. a clone without adm1177) returns "".
- There are no lo_locked, ref_locked or GPS sensors.
- Settings: getSettingInfo is empty, writeSetting is a no-op and readSetting returns "" (Settings.cpp:312-332; identical in PG).
- No GPIO, register access or time-source API is overridden (count-grep: 0).
- In PG, register access is used internally only (FPGA reg 0x800000BC; debug attr `loopback`).

#### H. Native libraries vs the Soapy wrapper

libiio (`/usr/include/iio.h`) offers things the wrapper does not use:
- `iio_device_set_kernel_buffers_count` (iio.h:1105) is not called, so the kernel default count applies (4 [known]). TX latency is up to (kernels + 1)×buffer, about 150 ms at upstream's 32768 at 1.08 Msps.
- `iio_buffer_set_blocking_mode` (:1496) and `iio_buffer_get_poll_fd` (:1483) are not used, so readStream/writeStream timeouts cannot be honoured (grep: no calls in either driver).
- `iio_context_set_timeout` (:621) is not used, so the backend default applies.
- The cyclic TX buffer (`iio_device_create_buffer(…, cyclic)`, :1465) is unused, which is fine.
- `iio_device_reg_write` / debug attrs (:1964, :1926) are used only by PG.

libad9361 (`/usr/include/ad9361.h`):
- `ad9361_set_bb_rate` (:124) is used; its generic FIRs are "very wide band" (:121-123).
- Unused:
  - `ad9361_set_bb_rate_custom_filter_auto` / `_manual` (:183, :195: custom FIR with Fpass/Fstop/analog BW, useful for a 200 kHz channel);
  - `ad9361_calculate_rf_clock_chain` (:157, which would show the real path clocks);
  - `ad9361_set_trx_fir_enable` (:131).

AD9361 IIO attributes not exposed by either driver [known]:
- fastlock profiles (`fastlock_store`/`fastlock_recall`, for fast retune or hopping);
- `calib_mode` (auto/manual/tx_quad);
- `quadrature_tracking_en`, `rf_dc_offset_tracking_en`, `bb_dc_offset_tracking_en`;
- AGC `fast_attack`/`hybrid`;
- `xo_correction` (ppm; README says to set it in config.txt);
- the RX/TX `rf_port_select` alternatives;
- external LO.

Timestamps:
- Stock HDL and libiio have no sample timestamps [known]. Upstream has none.
- PG needs the pgreenland FPGA/firmware (PlutoPG-7).
- The rate/LO interface is integer Hz in both the native library and the wrapper (no rate precision gain natively).
- Getting nanosecond-coherent RX/TX timing natively means running both buffers continuously and counting samples (no hardware time API).

#### I. Variants

What the code knows:
- one VID:PID, 0456:b673 (Registration.cpp:21, 54);
- three IIO device names (:127-129);
- constant hardware key "ADALM-PLUTO";
- Pluto-specific sensor names.

There is no chip, revision, FPGA or firmware version check. The rows below are [known].

| Variant | Chip | Freq range | Max rate (practical) | Interface | Support |
|---|---|---|---|---|---|
| ADALM-Pluto rev B | AD9363 (1R1T) | 325–3800 MHz stock; 70–6000 with ad9364 hack (BW 20 → 56 MHz) | 61.44 Msps chip, ~4–5 Msps USB2 | USB2 (libiio usb / RNDIS ip) | stock module |
| ADALM-Pluto rev C/D | AD9363, 2R2T pins (u.FL), ext clock input | as rev B | as rev B | USB2 | stock module (2nd channel: stream only, PlutoUp-4) |
| PlutoPlus | AD9363/AD9361, 2R2T | as chip | GbE ~10–15 Msps | Ethernet + USB | stock module via `ip:`/`hostname` |
| LibreSDR (Zynq 7020) | AD9361/AD9363 2R2T | 70 MHz–6 GHz (AD9361) | GbE | Ethernet/USB | stock module via Pluto-compatible fw |
| AntSDR E200 / E310 | AD9361 / AD9363 | 70 MHz–6 GHz (AD9361) | GbE | Ethernet (+USB on E310) | stock module with Pluto fw (E200 also has a UHD fw) |
| plutosdr-fw (ADI) | — | — | — | — | stock |
| F5OEO "tezuka" fw | multi-board ADI fork | — | — | — | stock module (IIO-compatible) |
| pgreenland timestamp FPGA/fw | — | — | — | adds sdrgadget USB/UDP | needs PlutoPG |

What breaks for a generic caller:
1. The frequency range claims 70 MHz–6 GHz on stock AD9363 firmware, and out-of-range tunes are dropped silently.
2. Gain and bandwidth ranges are fixed and not LO- or chip-aware.
3. Second channel: stream only; gain, LO and antenna for channel 1 cannot be set; `getNumChannels`=1.
4. Two devices in one process share the first ctx (PlutoUp-1). The PG destructor kills the shared ctx.
5. Clones with different `rf_port_select` names work via setAntenna, but getAntenna and listAntennas still report Pluto constants.
6. Sensors for missing chips (adm1177) return "".
7. PG timestamps silently produce garbage without the matching FPGA and register state (PlutoPG-7).

### Pluto firmware/driver combinations for a GSM cell (timed TX on the device clock)

Read with `notes/pluto.md` (upstream SoapyPlutoSDR = "Up", pgreenland Soapy fork = "PG"; cells/footnotes PlutoUp-n / PlutoPG-n live there).

#### Sources (all cloned `--depth 1`, read only; nothing built or run)

| Tag | Repo | Commit | Dir under `soapy-src/` |
|---|---|---|---|
| Up | pothosware/SoapyPlutoSDR | 0496575 | SoapyPlutoSDR |
| PG | pgreenland/SoapyPlutoSDR (installed) | c16932b | github.com/pgreenland/SoapyPlutoSDR |
| MFW | Manawyrm/osmo-trx-pluto-fw | d5b715f183194a1d0a48ab3e5a517e2e71e1d648 | osmo-trx-pluto-fw |
| MTRX | Manawyrm/osmo-trx-pluto (pinned by Manawyrm's buildroot) | e672ec28964cef636bd3fddef301e246d5d7090b | osmo-trx-pluto |
| MBR | Manawyrm/osmo-trx-pluto-buildroot (read via `gh api`, not cloned) | 5b74f8061152b2a6e23b695e2824bd753092da28 | — |
| PGFW | pgreenland/plutosdr-fw, tag v0.38_with_timestamping | 1eb4eeeceb88a46b71b2e638ff176ba46d474821 | pg-plutosdr-fw |
| PGHDL | pgreenland/plutosdr-hdl (PGFW submodule `hdl`; sparse: axi_ad9361, common, projects/pluto) | 1283650fcbe26b9f6d1ab479a8262c4a1d413cae | pg-plutosdr-hdl |
| PGQ | pgreenland/plutosdr-hdl-quantulum (PGFW submodule) | d70102267713f5bbc99805be5f4f08b0a07766cb | pg-hdl-quantulum |
| PGG | pgreenland/pluto-sdr-usb-gadget (Pluto-side "sdrgadget" daemon) | 7339ab52678459da4c52a457f3259d52e7adf007 | pg-sdr-usb-gadget |
| TZ | F5OEO/tezuka_fw | 49403b9899903cd740a6e0286af5f82098d51023 | tezuka_fw |
| PAPR | F5OEO/SoapyPlutoPAPR (tezuka's Soapy module, README:81) | cb67f0dae6ea1da90707df8703a69804fd7a9429 | SoapyPlutoPAPR |
| MAIA | F5OEO/maia-sdr, branch main (sparse: maia-hdl/projects/pluto) | c49db1fc6a4ffdf40e6c283b7d4dbbf1987298ad | f5oeo-maia-sdr |

TZ's `package/soapyplutosdr/soapyplutosdr.mk:2-3` pins PAPR 95f3139; `gh api compare` shows HEAD cb67f0d is 1 commit ahead, README.md only, so the code read is what TZ pins. TZ ships the FPGA only as prebuilt `board/tezuka/<board>/bitstream/tezuka.xsa`; its source project `maia-hdl/projects/tezuka` (doc/fpga_usage.md:4-5, doc/templateboard.md:50-87) is **not** on the public MAIA main branch (branches: main, gpio, maia-iio, refactor, sweep). MAIA `projects/pluto` is the older public variant of the same CS8 logic.

#### Comparison table

| Row | stock plutosdr-fw + Up | PG fork (on pgreenland timestamp fw) | Manawyrm osmo-trx-pluto-fw | tezuka + PAPR |
|---|---|---|---|---|
| Where osmo-trx / app runs | host [a] | host [a] | **on the Pluto ARM** (Zynq A9); osmo-bts-trx on the host over TRXC/TRXD UDP via the USB network link [M1] | host (Soapy); tezuka also runs on-board apps (Maia, DVB, sweep) [T1] |
| Backend | libiio (usb:/ip:/local:) | libiio, or direct USB bulk "sdrgadget" / UDP [PlutoPG-3] | osmo-trx's own `PlutoDevice` on libiio `local:` + libad9361 [M2] | libiio [T2] |
| FPGA timestamps (how, register/format) | none [known] | needs PGHDL: 64-bit sample counter inserted as first 8 bytes of each RX DMA block; TX holds a block until its 8-byte stamp ≤ counter. Reg 0x800000BC bits31:1 = timestamp_every (64-bit beats), bit0 = FIR dec/int [H1-H4]. PG writes it only in gadget streamers [PlutoPG-7] | same PGHDL/PGFW bitstream (MFW downloads PG's v0.38_with_timestamping release) [M3]; osmo-trx writes 0xBC = 5000 (2500 beats) on both RX and TX devices [M4] | none: no timestamp logic in TZ or MAIA; on tezuka bitstreams 0x790200BC (= ADC 0xBC) bits 1/2 are multi-board sync controls instead [T3] |
| RX HAS_TIME | no [PlutoUp-8] | yes with `timestamp_every`, but correct only if 0xBC was programmed (iio path never does) [PlutoPG-6/7] | n/a (internal: every 5002-frame buffer starts with its stamp; feeds smpl_buf by timestamp) [M5] | no; flags/timeNs never written [P1] |
| TX HAS_TIME | ignored [PlutoUp-9] | mandatory when timestamps on; gap zero-fill; late → silently discarded in FPGA [PlutoPG-8, H5] | internal: each 5000-sample block stamped `ts − 100` (offset "guesstimated") [M6] | ignored [P2] |
| END_BURST | push only if whole request fits; zero pad to full buffer [PlutoUp-9] | same; with stamps padding no longer shifts timing [PlutoPG-8] | n/a (continuous TX stream) | **ignored**: push only when buffer full [P2] |
| TX buffering / latency | 32768 smp (30 ms) host + 4 kernel buffers ≈ 150 ms [PlutoUp-7, pluto.md H] | 4096 smp (3.8 ms), 4 kernel buffers; with stamps buffer = timestamp_every+2 [PlutoPG-4] | 5002-frame buffers (4.6 ms), TX kernel count default (4) ⇒ ≤ ~23 ms queued; FPGA rejects stamps > 16×timestamp_every samples ahead (≈ 37 ms) [M5, H5] | **327 680 smp (302 ms) × 45 kernel buffers ≈ 13.6 s** at any rate [P3] |
| MTU / buffer | MTU = buffer, 32768 at 1.083 Msps | RX MTU = buffer−2; TX 4094 [PlutoPG-4] | n/a | RX buffer 33 792 smp (31 ms) × 64 kernel buffers (≈ 2 s) at 1.083 Msps; RX MTU = buffer (or 65536 if `bufflen` given); TX MTU hard-coded 4096 [P3] |
| Rate readback / precision | integer Hz, FPGA readback [PlutoUp-15, D] | same | `ad9361_set_bb_rate(1083333)` (GSMRATE×4 rounded); no readback; 4 sps only [M7] | integer Hz readback as Up; PAPR moves the FPGA rate write after `ad9361_set_bb_rate` (fix) but drops the TX buffer resize [P4] |
| LO offset | listFrequencies {"RF"}, OFFSET remainder lost [C] | same | integer Hz, cached getter, no offset [M7] | same as Up (`"RF"` only, PlutoSDR_Settings.cpp:547-551); range now 46 MHz–6 GHz [P4] |
| get/set/hasHardwareTime | defaults (false/0/no-op) | has=true if timestamp_every; get/set throw [PlutoPG-11] | n/a (initialRead/WriteTimestamp = first RX stamp + 5000) [M5] | defaults (false/0/no-op) [P1] |
| readStreamStatus / underflow | NOT_SUPPORTED | NOT_SUPPORTED | none: `*underrun`/`*overrun` from hardware never set; FPGA discard counter (DAC reg 0xB8) unread [M8, H5] | returns **0** without filling flags/timeNs (callers may see a phantom event); 0x80000088 overflow poll commented out [P5] |
| Formats | CS8/CS12/CS16/CF32 (host conversion of 16-bit wire) | same | CS16 internal (fullscale 2047) | std fw: as Up, but TX only CS16 written (buggy) [P6]; tezuka fw + `tezuka_format=CS8`: 8-bit I/Q on the wire, presented as CS8/CS16/CF32/CS12 [P7, T4] |
| Boards | any Pluto-compatible IIO target | ADALM-Pluto (PGFW `pluto` target); PlutoPlus per Quantulum blog [M3] | ADALM-Pluto only (pluto.its, zynq-pluto dtbs, DFU 0456:b673) [M3] | 15 board configs: Pluto, PlutoPlus, E200, E310, LibreSDR, Fishball 7010/7020, PlutoSky R2, SignalSDR Pro, Nano, PCIe 7010, OpenSDRLab mini… [T5] |
| Firmware base | ADI plutosdr-fw | PGFW = ADI plutosdr-fw v0.38 + PGHDL/PGQ + sdrgadget | PGFW v0.38_with_timestamping release, rootfs replaced by MBR build [M3] | own buildroot 2026.05.2 external tree, maia-hdl based FPGA [T6] |
| Host link | USB2 (libiio usb / RNDIS ip), Ethernet on clones | + sdrgadget USB bulk / UDP | USB network: osmo-bts-trx ↔ 192.168.2.1 TRX UDP; MBR also enables SDR_USB_GADGET [M1] | USB, GbE on most boards; README claims 14 MHz USB / 45 MHz GbE in CS8 mode [T1] |

##### Footnotes

- **[a]** The host runs osmo-trx (or libsdr) with the Soapy driver; no Pluto-side code.
- **M1** osmo-trx-pluto-fw README.md:13-14 ("run osmo-trx directly on the ARM core"), :37-50 (osmo-bts-trx config with `osmotrx ip remote 192.168.2.1`), :29-35 (second core needs `fw_setenv maxcpus`). Disclaimers :3-9, :52-57: timing buggy, EDGE/Viterbi break osmo-trx, "hardcoded sample offset of 100 … guesstimated", RX gain hardcoded, no GSM FIR, 4 sps only. MBR HEAD commit message "reenable BR2_PACKAGE_SDR_USB_GADGET".
- **M2** MTRX Transceiver52M/device/pluto/PlutoDevice.cpp (381 lines, the only Pluto-specific code; configure.ac:208-214 `--with-pluto` needs libiio ≥ 0.24; Transceiver52M/Makefile.am:205-213 builds `osmo-trx-pluto`). Default URI `local:` (:37, :51), so it is meant to run on the Pluto; any `ip:` URI would also work from a host [inferred].
- **M3** osmo-trx-pluto-fw build.sh:78-79 downloads `pgreenland/plutosdr-fw` release `v0.38_with_timestamping`; :91-96 builds Manawyrm's buildroot rootfs; :100-103 extracts FPGA/kernel/dtbs from PG's `pluto.frm`; :109-114 repacks with ADI `pluto.its` and DFU 0456:b673. So FPGA and kernel are exactly PGFW's. MBR `package/libiio/libiio.mk` pins ADI libiio 38483f3 (same as PGFW's buildroot) and `package/osmo-trx-pluto/osmo-trx-pluto.mk` pins MTRX e672ec2. Credits pgreenland/Quantulum (README:66-69).
- **M4** PlutoDevice.cpp:22-35 (`PLUTO_TIMESTAMP_REG 0x800000BC`, 2 frames per 64-bit stamp, `PLUTO_TIMESTAMP_EVERY 5000` = 8 timeslots at 4 sps, buffer 5002 frames); :101-115 writes `(5000/2)<<1` preserving bit0 on **both** `cf-ad9361-lpc` and `cf-ad9361-dds-core-lpc`.
- **M5** PlutoDevice.cpp:156 `iio_device_set_kernel_buffers_count(rx_dev, 64)` (TX left at default); :158-159 both buffers 5002 frames; :161-164 first RX stamp + 5000 = initial read **and** write timestamp; :166 blocking mode; :206-227 readSamples writes each block into `smpl_buf` at `block_ts − ts_base` (gaps/overflow handled by smpl_buf); :373-376 `minLatency()` = `GSM::Time(0,2)`.
- **M6** PlutoDevice.cpp:46 `ts_offset(100)`; :237-255 stamp `tx_accum_ts − ts_offset` into the first 8 bytes, push; :257-284 accumulates 5000 samples, takes the timestamp only when a block starts (assumes a contiguous TX stream).
- **M7** PlutoDevice.cpp:70-99 (rate `GSMRATE*4`, `ad9361_set_bb_rate((unsigned long)(rate+0.5))`, rf_bandwidth 1.5×GSMRATE, manual gain, DC/quad tracking on); :286-308 LO via `altvoltage0/1 frequency` as integer Hz; :357-371 getters return cached values.
- **M8** PlutoDevice.cpp:203-204, :260: `*overrun`/`*underrun` start false; overrun only from smpl_buf (:220-222); underrun never set, so osmo-trx cannot raise its latency on late TX.
- **H1** PGHDL projects/pluto/system_bd.tcl:238-240, :286-289: one 64-bit `c_counter_binary` on `l_clk`, CE = `rx_fir_decimator/valid_out_0`, feeds **both** cpack (RX) and upack (TX) timestamp modules. Units = RX output samples (post FPGA FIR).
- **H2** system_bd.tcl:291-299: `timestamp_every` = `up_adc_gpio_out[31:1]` (RX) and `up_dac_gpio_out[31:1]` (TX), with bit 0 forced 0 in the value; bit 0 of the same registers still drives FIR decimation/interpolation (:322-323, :363-364). common/up_adc_common.v:416-417, :501 and up_dac_common.v:397-398, :461: GPIO_OUT is word 0x2F = byte 0xBC; DAC GPIO_IN (word 0x2E = 0xB8) reads `discarded_block_count` (system_bd.tcl:352, up_dac_common.v:460).
- **H3** PGQ util_cpack2_timestamp.v:91, :104-163: each FIFO word carries the counter sampled with its data; every `timestamp_every` 64-bit blocks the module emits the counter of the *next* data block instead of data. ADC DMA `SYNC_TRANSFER_START` true (system_bd.tcl:232) and `fifo_wr_sync` from the stamp (:402-410) start each DMA transfer on a stamp. With 1 RX (I+Q, 32 bit) a 64-bit block = 2 samples, so the stamp = 2 sample slots and timestamp_every(blocks) = samples/2 (PGG sdr_usb_gadget_types.h:20-30 says the same).
- **H4** Stock ADI fw already uses 0xBC bit 0 for the ×8 FIR (same wiring) [known]. Whether the kernel's `sampling_frequency` write on `cf-ad9361-lpc` rewrites the whole 0xBC word (clearing timestamp_every) is not in the code read; osmo-trx sets the rate first and writes 0xBC afterwards, preserving bit 0 [inferred: write 0xBC after every rate change].
- **H5** PGQ util_upack2_timestamp.v:8 `TIMESTAMP_LIMIT_EVERY_MULTIPLE = 16`; :213-216 a block is discarded if `stamp < counter` (late) or `stamp > counter + 16×timestamp_every` (too early; counter in samples, timestamp_every in blocks ⇒ window = 8 buffers of payload, 40 000 samples ≈ 37 ms for osmo-trx's 2500); :226-240 counts discards; :250-255 discarded data is still drained; :322 output held until `stamp ≤ counter`; :192-194 block counter resets when the DMA transfer request drops. TX underflow still goes to `dac_dunf` (system_bd.tcl:361) → DAC reg 0x88 bit 0 (up_dac_common.v:458); RX overflow → ADC reg 0x88 bit 2 (up_adc_common.v:496).
- **T1** TZ README.md:16-24 (47.5 MHz–6 GHz, CS8 "14 MHz over USB and 45 MHz over GbE", SD boot, Maia-SDR, WireGuard), :77-82 (SoapyPlutoPAPR, F5OEO SDR++/SatDump forks).
- **T2** PAPR uses only libiio + libad9361 (README.md:15-19, CMakeLists find modules). TZ does not enable PAPR or PGG on the device: no `SOAPYPLUTOSDR=y` or `SDR_USB_GADGET=y` in any `configs/*` (grep), though `package/sdr_usb_gadget/sdr_usb_gadget.mk:1-5` packages PGG 7339ab5.
- **T3** grep for timestamp / 0x800000BC in TZ: no FPGA hits; MAIA `git ls-tree` has no timestamp module. TZ doc/monitoring.txt:49-56: `devmem 0x790200BC 32 2` enables sync input, `… 4` sends a trigger, i.e. the same GPIO_OUT register means something else on tezuka bitstreams [inferred: PG/osmo-trx 0xBC writes would misconfigure a tezuka FPGA].
- **T4** MAIA projects/pluto/cs12_cs8.v:1-29 (12→8 bit with rounding, `{Q8,I8}` in one 16-bit word); system_bd.tcl:866-890 (RX mux selects CS8 when `enable_1` (Q0) is **disabled**), :892-930 (TX: same word split back to I/Q MSBs). TZ doc/fpga_usage.md:30-39 lists `cs12_8mux_chan0/1` in the current tezuka build.
- **T5** TZ boards.json (15 entries); README.md:39-54 hardware matrix.
- **T6** TZ buildroot.version (BR 2026.05.2); configs/pluto_maiasdr_defconfig:111-119 (stock buildroot libiio + iiod + USB iiod); package/libad9361-iio/libad9361-iio.mk:1 (v0.4.0); package/board-fpga/board-fpga.mk (prebuilt xsa); fw_version string `tezuka-<git describe>` (board/tezuka/common/post-build.sh:36-37, `fw_version` in /etc/libiio.ini via overlay api_controller.sh:25).
- **P1** PAPR PlutoSDR_Streaming.cpp:419-446 (recv: blocking refill, `flags`/`timeNs` untouched, timeout ignored); SoapyPlutoSDR.hpp has no HardwareTime override (defaults).
- **P2** PAPR PlutoSDR_Streaming.cpp:781-855: `timeNs`, `flags`, `timeoutUs` unused; push only at `items_in_buffer==buffer_size` (:841-851), so END_BURST never flushes; partial buffer pushed zero-padded only in `send_buf` on deactivate (:863-880).
- **P3** RX: PlutoSDR_Streaming.cpp:319-336 `blockSize = rate/8`, rounded to 4096, kernel count `min(60e6/blockSize, 64)`, buffer `blockSize/4` → 33 792 samples, 64 kernel buffers at 1.083 Msps. TX: :951-975 fixed `1024*1280` → 327 680 samples, 45 kernel buffers, independent of rate. `bufflen` sets 8 kernel buffers (:384-391, :735-744) but RX MTU is not updated (:355). TX MTU constant 4096 (:205). Kernel count via `iio_device_set_kernel_buffers_count` (:666, :934).
- **P4** PAPR PlutoSDR_Settings.cpp:593-599, :623-629 (`ad9361_set_bb_rate` then FPGA rate, per direction; TX buffer is no longer resized); :556 (46 MHz–6 GHz); :487 (RX gain 0..71); listSampleRates 0..60 MHz step 1 MHz incl. 0 Hz (:663); listBandwidths 0..55 MHz incl. 0 (:744).
- **P5** PAPR PlutoSDR_Streaming.cpp:295-317 returns 0; `iio_device_reg_read(rx_dev, 0x80000088)` bit 2 poll is commented out.
- **P6** PAPR PlutoSDR_Streaming.cpp:799-812: CS16 TX copies `dst[j]=I_j; dst[j+1]=Q_j` (index j, not 2j), so after the loop the buffer holds I_0,I_1,…,I_{n−1},Q_{n−1} in the first n int16 slots and stale data in the rest: **TX CS16 is corrupt** [inferred from code]. CS16_TEZUKA (:817-834) has the same indexing bug. CF32/CS8/CS12 TX have no branch at all: count advances, buffer content stale. `has_direct_copy()` returns true unconditionally (:685, :897).
- **P7** PAPR PlutoSDR_Settings.cpp:47-69: Tezuka formats only if `fw_version` starts with "tezuka" **and** arg `tezuka_format=CS8`; PlutoSDR_Streaming.cpp:370-376, :721-730 disable channel 1 (Q) to select the FPGA CS8 mux; RX conversions :498-545. Registry key is `"tezuka"`, not `"plutosdr"` (PlutoSDR_Registration.cpp:160). Constructor prints `args.at("uri")` unconditionally (PlutoSDR_Settings.cpp:17) [inferred: throws `std::out_of_range` when opened with `hostname=` only]. PAPR forks an older upstream: no ctx refcount, destructor no longer closes streams (diff vs Up Settings.cpp:6-7, 50-57).

#### IIO level (below Soapy; what a native libiio driver sees)

| Row | stock plutosdr-fw | pgreenland timestamp fw (PGFW) | Manawyrm osmo-trx-pluto-fw | tezuka |
|---|---|---|---|---|
| libiio version / fork | ADI libiio v0.2x on device; host: Debian libiio 0.26 [known; pluto.md:7] | ADI libiio at commit 38483f3 (upstream ADI repo, not a fork; buildroot file comments out v0.25) [I1] | same 38483f3 (MBR libiio.mk) [M3] | buildroot 2026.05.2's stock libiio package, not pinned by TZ [T6] |
| libad9361 | v0.2/0.3 [known] | v0.2 (PG buildroot) [I1] | from MBR (PG-derived) + used by osmo-trx for `ad9361_set_bb_rate` [M2] | v0.4.0 [T6] |
| IIO devices/channels changed | ad9361-phy; cf-ad9361-lpc in_voltage0..3 (RX I0,Q0,I1,Q1); cf-ad9361-dds-core-lpc out_voltage0..3 + DDS altvoltage [known] | unchanged names/channels; **no timestamp channel or scan element**: the stamp is in-band in the DMA data [H3] | as PGFW | same names (Pluto-compatible IIO); plus Maia devices/kmod [T6] |
| Timestamp channel / attr / register | none | in-band 8 bytes at block start; enable via `iio_device_reg_write(dev, 0x800000BC, (every_blocks<<1)|bit0)` on **both** RX and TX devices; discard count via `iio_device_reg_read(tx_dev, 0x800000B8)` [H2-H5] | same (written by osmo-trx itself) [M4] | none; 0xBC used for sync bits [T3] |
| Sample formats on the wire | le 16-bit; RX 12-bit LSB-aligned sign-extended, TX 12-bit MSB-aligned [pluto.md F] | same, plus 2 stamp "samples" per buffer | same | same in normal mode; CS8 mode = enable only voltage0, each 16-bit word = {Q8,I8} [T4] |
| Kernel buffer count / size | libiio default 4; size per `iio_device_create_buffer` | same; buffer **must** = timestamp_every×2 + 2 samples (1 RX/TX ch) or stamps fall mid-buffer [H3, PlutoPG-4] | RX 64 × 5002, TX 4 × 5002 frames [M5] | PAPR: RX 64 × 33 792, TX 45 × 327 680 at GSM rate [P3] |
| TX–RX time relation | none (free-running DMA; only by counting samples) | one counter for both, in RX output-sample units; TX block released when counter ≥ stamp; late/too-early blocks dropped and counted [H1, H5]. Constant RX→TX pipeline offset (FIR, DAC, AD9361) must be calibrated [inferred] | as PGFW; offset hard-coded 100 samples, not measured [M6] | none |
| Extra transports | iiod TCP (USB RNDIS/ECM; Ethernet on clones) | + PGG USB FunctionFS bulk daemon (raw iio buffers incl. stamps; uses `iio_buffer_get_poll_fd`) [I2]; UDP streamer on PG Soapy side [PlutoPG-3] | iiod + PGG enabled; but osmo-trx itself exports TRXC/TRXD UDP, not samples [M1] | iiod (+ USB iiod); PGG packaged but not enabled [T2] |
| What a native libiio driver must do | count samples from stream start; keep both buffers running; no late detection | open `cf-ad9361-lpc`/`dds-core-lpc`, set rate first, then write 0xBC on both (keep bit0), create RX buffer = 2·N+2 frames with more kernel buffers, read u64 at buffer start; build TX buffers with u64 stamp in RX-sample units, keep lead < 16·N samples; poll 0xB8 for late, ADC/DAC 0x88 for overflow/underflow | same as PGFW (proven working in osmo-trx, README:18) | as stock; check `fw_version` "tezuka" and never write PG's 0xBC layout |

- **I1** `gh api` on pgreenland/plutosdr-buildroot @79a8629 (PGFW submodule): package/libiio/libiio.mk `LIBIIO_VERSION = 38483f3…`, `LIBIIO_SITE = …analogdevicesinc/libiio.git` (v0.25 line commented out); package/libad9361-iio/libad9361-iio.mk v0.2.
- **I2** PGG thread_read.c:156-208 (`iio_create_local_context`, `cf-ad9361-lpc`, plain `iio_device_create_buffer`, epoll on `iio_buffer_get_poll_fd`), thread_write.c:150-200, :409-420 (memcpy USB buffer → iio buffer, push). The daemon never writes 0xBC; the host (PG Soapy gadget streamers) does via iiod [PlutoPG-7].
- libiio v1.x replaced the buffer API (iio_buffer/iio_block/iio_stream) [known]; all four stacks and the host package use the v0.2x API, so a native libsdr driver should target v0.2x first.

#### Conclusion

- **(a) Through Soapy:** the only combination with device-clock TX is **PG Soapy fork + pgreenland timestamp fw (or Manawyrm's fw, same FPGA)**, and only with `direct=1` (USB/UDP gadget) or after something else has written 0xBC; its plain-iio path never enables the FPGA stamps, getHardwareTime throws, and there is no late/underflow reporting. Upstream Soapy has no timing. tezuka + PAPR is worst for GSM: no timestamps, ~14 s TX queue, corrupt CS16 TX, readStreamStatus returns a phantom 0.
- **(b) Native libsdr driver:** target the **pgreenland FPGA** (PGFW or MFW image), through stock libiio v0.2x (`usb:`/`ip:`). Write 0xBC on both cores after each rate change, use 2N+2-frame buffers, u64 RX/TX stamps in RX-sample units, keep TX lead < 16·N samples, read the discard counter (0xB8) and overflow/underflow (0x88). Calibrate the RX→TX offset instead of using Manawyrm's guessed 100. This is the path MTRX PlutoDevice.cpp proves works, in 381 lines.
- **Manawyrm's route vs Soapy:** the *firmware* is the right base. It is the PG timestamp FPGA plus an on-device osmo-trx, and its host iiod still works for a native driver. Its *architecture* (osmo-trx on the Pluto ARM, TRX UDP to the host) bypasses any host sample API, so libsdr cannot use it except by running on the Pluto itself. For libsdr it beats every Soapy option only as a reference implementation and as a firmware image. Avoid tezuka for the cell unless timestamps are added to its FPGA. Its 0xBC register means something else there.

### lime: SoapyLMS7 in LimeSuite (DRV LMS7) and LimeSuiteNG's Soapy plugin (DRV LimeNG)

Paths relative to soapy-src/ unless absolute. Clones: LimeSuite master 3c53defa (29 commits after tag v23.11.0, `git log v23.11.0..HEAD`), LimeSuiteNG shallow clone 3a4d157 (upstream myriadrf/LimeSuiteNG).
Installed (dpkg -l): limesuite / liblimesuite23.11-1 / soapysdr-module-lms7 23.11.0+dfsg-3+b2; osmo-trx-lms 1.8.0 (native LimeSuite C API user). LimeSuiteNG is NOT installed.
Registry names: LimeSuite registers Soapy driver "lime" (LimeSuite/SoapyLMS7/Registration.cpp:76); NG registers "limesuiteng" (LimeSuiteNG/plugins/soapysdr/Registration.cpp:117). Both can coexist; `driver=lime` vs `driver=limesuiteng` picks one.
Visible clone-vs-23.11 differences that matter: (a) device arg `channel` and stream-arg-info `channel` (Streaming.cpp:109-118,159-185) came with c5bb3c61 (2025, "Allow channel selection by using the subdev device argument"), so 23.11 does not have them; (b) d676b495 "mini v2: always enable adc, dac clocks" (LimeSuite/src/API/LimeSDR_mini.cpp). The rest of what is described here is the same in 23.11 as far as `git log v23.11.0..HEAD -- SoapyLMS7 src/API src/protocols src/lms7002m` shows (only those 2 commits plus 2 MSVC/flash fixes).

---------------------------------------------------------------------
#### LMS7 (LimeSuite/SoapyLMS7/{SoapyLMS7.h,Settings.cpp,Streaming.cpp,Registration.cpp} -> LimeSuite/src/API/lms7_device.cpp, LimeSDR_mini.cpp, src/lms7002m/LMS7002M.cpp, src/protocols/{Streamer.cpp,fifo.h})

##### A. CELLS
```cells LMS7
make|Y|LMS7-1
unmake|Y|LMS7-1
enumerate|Y|LMS7-1
getDriverKey|P|LMS7-2
getHardwareKey|Y|LMS7-2
getHardwareInfo|Y|LMS7-2
getNumChannels|Y|LMS7-2
getStreamArgsInfo|P|LMS7-3
setupStream|Y|LMS7-3
getStreamMTU|Y|LMS7-3
activateStream|P|LMS7-4
deactivateStream|Y|LMS7-4
closeStream|Y|LMS7-4
readStream|Y|LMS7-5
readStream.HAS_TIME|Y|LMS7-5,LMS7-6
readStream.timeout0|P|LMS7-5
writeStream|Y|LMS7-7
writeStream.HAS_TIME|P|LMS7-7,LMS7-6
writeStream.END_BURST|Y|LMS7-7
readStreamStatus|P|LMS7-8
setFrequency.overall|P|LMS7-9
setFrequency.OFFSET|I|LMS7-9
getFrequency|P|LMS7-10
listFrequencies|Y|LMS7-10
getFrequencyComponent.RF|Y|LMS7-10
getFrequencyComponent.BB|P|LMS7-11
getFrequencyComponent.CORR|T|LMS7-10
getFrequencyRange|P|LMS7-12
setSampleRate|P|LMS7-13
getSampleRate|Y|LMS7-13
listSampleRates|P|LMS7-14
getSampleRateRange|Y|LMS7-14
setBandwidth|P|LMS7-15
getBandwidth|P|LMS7-15
listBandwidths|D|LMS7-15
getBandwidthRange|P|LMS7-15
setGain|P|LMS7-16
getGain|Y|LMS7-16
listGains|Y|LMS7-16
getGainRange|Y|LMS7-16
getGainElementRange|Y|LMS7-16
hasGainMode|D|LMS7-16
setGainMode|D|LMS7-16
setAntenna|Y|LMS7-17
getAntenna|Y|LMS7-17
listAntennas|Y|LMS7-17
listClockSources|Y|LMS7-18
setClockSource|P|LMS7-18
getClockSource|P|LMS7-18
hasHardwareTime|Y|LMS7-6
getHardwareTime|P|LMS7-6
setHardwareTime|P|LMS7-6
hasFrequencyCorrection|D|LMS7-19
setFrequencyCorrection|D|LMS7-19
hasDCOffsetMode|Y|LMS7-20
setDCOffsetMode|P|LMS7-20
setDCOffset|Y|LMS7-20
hasIQBalance|Y|LMS7-20
setIQBalance|Y|LMS7-20
```

##### B. Footnotes
- **LMS7-1** Registration.cpp:59-76 — find/make via LimeSuite ConnectionRegistry; match keys module, media, name, addr, serial, index (:31-36). Constructor Settings.cpp:33-85: LMS7_Device::CreateDevice, Init(), enables all channels both directions, register cache OFF unless device arg `enableCache=1` (`cacheCalibrations` deprecated alias) :62-73, then setGain(RX,32)/setGain(TX,0) per channel :76-80. Destructor powers all channels down :87-96.
- **LMS7-2** getDriverKey returns the *connection module* name (handle.module, e.g. FX3/FT601), not "lime" (Settings.cpp:101-104). getHardwareKey = deviceName ("LimeSDR-USB", "LimeSDR-Mini", ...) :106-109. getHardwareInfo: expansionName, firmware/hardware/protocol/gatewareVersion, boardSerialNumber :111-127. getNumChannels: 2 (lms7_device.cpp:280-283), Mini/LimeNET Micro 1 (LimeSDR_mini.cpp:115-118); ignores direction.
- **LMS7-3** getStreamArgsInfo advertises bufferLength(0), latency(0.5), linkFormat(CS16|CS12), skipCal, channel, alignPhase (Streaming.cpp:56-132). setupStream really reads stream args `skipCal`, `alignPhase`, `linkFormat`, `bufferLength`, `latency` (clamped 0..1) (:149-233) and *device* args `rxBufferLength`/`txBufferLength` (:213-217, not advertised) and *device* arg `channel` (:160-173; advertised as a stream arg but a stream arg `channel` is ignored). Formats CF32/CS16/CS12 else throws (:196-199). bufferLength = host FIFO in samples; 0 -> 4 MiSamples (Streamer.cpp:35), i.e. ~3.9 s at 1.083 Msps, min 4 packets (:37-38). Packet = 1020 samples (I16) / 1360 (I12) (protocols/dataTypes.h:23-24). latency sets USB batch: batch = largest power of 2 < (rate_MHz+5)*latency*nStreams (Streamer.cpp:236-243), rate read from the chip at setup time, so setupStream before setSampleRate sizes the batch for the old rate. getStreamMTU = elemMTU = 1020*batch/streamSize (Streaming.cpp:240,265-269; Streamer.cpp:266-278); e.g. 1.083 Msps, latency 0.5, 1 ch -> batch 2 -> MTU 2040 [computed]. setupStream marks the channels for auto-calibration on activate (:243-247).
- **LMS7-4** activateStream: throws if neither rate was ever set via setSampleRate (:280-281); runs DC/IQ calibration (MCU) for every pending (dir,ch) unless stream arg skipCal=true (:288-297); pending set is filled by setupStream, setAntenna (Settings.cpp:164), setFrequency(name="RF") (:361), setBandwidth (:557) — not by overall setFrequency or setSampleRate. Calibration bw = last LPF bw or sample rate, min 2.5 MHz (:292-293); return code ignored (:294). flags/timeNs/numElems stored for RX burst emulation (:299-302). Starting the first stream resets the FPGA timestamp to 0 (Streamer.cpp:598-607). deactivateStream ignores flags/time (:313-330). closeStream stops + destroys (:251-263) but never `delete`s the IConnectionStream (leak, harmless).
- **LMS7-5** readStream (:415-495) -> RingFIFO::pop_samples (protocols/fifo.h:138-178). timeout passed as timeoutUs/1000 ms (:445), so any timeout < 1 ms behaves as 0. With 0: returns whatever is buffered (partial allowed, any count) or SOAPY_SDR_TIMEOUT if empty (:364); BUT each empty pop increments the FIFO's underflow counter (fifo.h:147-150), which readStreamStatus on the RX stream then reports as SOAPY_SDR_UNDERFLOW (LMS7-8). Not activated -> sleeps until timeout then TIMEOUT (:428-435). ONE_PACKET clips to MTU (:438-441). Never returns OVERFLOW; host FIFO overflow silently drops oldest packet (fifo.h:61-79) and shows up only as a timestamp jump / readStreamStatus. HAS_TIME on activateStream: discards samples before the requested tick, TIME_ERROR if already late (:444-469); numElems burst -> END_BURST (:472-485).
- **LMS7-6** Time. readStream always sets HAS_TIME (Streamer.cpp:122-123; Streaming.cpp:490); timeNs = ticksToTimeNs(FPGA sample counter, sampleRate[RX]) where sampleRate[RX] is the *requested* RX rate cached by setSampleRate (Settings.cpp:463) or, if only TX was set, GetRate(RX) at activate (Streaming.cpp:282-283). Counter = RX sample count since stream start (real hardware timestamp from packet header, Streamer.cpp:878,892); reset to 0 whenever streaming (re)starts from fully stopped (Streamer.cpp:598-607), which includes setSampleRate while streaming (it deactivates+reactivates all streams, Settings.cpp:439-457) -> time jumps back to ~0. hasHardwareTime("") = true (Settings.cpp:634-639). getHardwareTime: throws if RX rate never set (:645-648); when no stream thread runs it *stops streaming, resets the FPGA timestamp and returns 0* (Streamer.cpp:280-290, side effect); otherwise last RX packet timestamp + offset (:293). setHardwareTime only stores an offset used by getHardwareTime (Streamer.cpp:297-300); RX packet timestamps and TX timestamps are NOT shifted, so after setHardwareTime(t) readStream times and getHardwareTime disagree. TX-only streaming: no RX thread -> rxLastTimestamp stays 0 (Streamer.cpp:585-595 stops RX thread when no active RX stream).
- **LMS7-7** writeStream (:497-536): HAS_TIME with timeNs <= 0 -> SOAPY_SDR_TIME_ERROR (:505-506) (so a burst at time 0 is refused); TX ticks computed with sampleRate[**RX**] (:512) — wrong if TX rate != RX rate. Samples go to host FIFO (push_samples, fifo.h:88-130), packet-granular: a partial packet waits in the FIFO until 1020 samples or END_BURST (fifo.h:116-121). Per packet the FPGA gets the timestamp and an "ignore timestamp" bit if HAS_TIME absent (Streamer.cpp:757-760). END_BURST honoured: flushes the partial packet, zero-pads to a 16/48-byte multiple (Streamer.cpp:740-756). Late packets: FPGA drops them and flags it in RX packet headers (byte0 bit3), counted as TX pktLost (Streamer.cpp:856-866) -> readStreamStatus TIME_ERROR; requires an active RX stream. With the 4 MiS default FIFO a 1 s writeStream timeout essentially never blocks; latency control only via bufferLength/latency stream args. CF32 -> int16 by *32767 (2047 for CS12 link) without clipping (Streamer.cpp:56-63): |x|>1 wraps.
- **LMS7-8** readStreamStatus (:538-578): polls StreamChannel::GetInfo of the given stream: droppedPackets -> TIME_ERROR, overrun -> OVERFLOW, underrun -> UNDERFLOW; counters are read-and-clear (fifo.h:36-46, Streamer.cpp:128-139). timeout 0: one check, then TIMEOUT (:564-566). TX underflow = TX worker found FIFO empty for 100 ms (fifo.h:180-190). RX stream: every empty readStream(timeout 0) counts as "underflow" (LMS7-5). timeNs = last TX timestamp sent (or last RX), not the event time (Streamer.cpp:141-148); flags always HAS_TIME; chanMask untouched.
- **LMS7-9** Overall setFrequency(dir,ch,f,args) is overridden (Settings.cpp:331-342): `args` is never read -> OFFSET (and any tune arg) silently ignored, LO goes to f. Calls LMS7_Device::SetFrequency (lms7_device.cpp:1299-1366): f < 30 MHz -> LO=30 MHz + automatic NCO offset 30e6-f (may raise oversampling via SetRate(...,2)) (:1343-1356); two channels of one chip at different f within 31*rate -> LO at mid point + NCO per channel (:1315-1339); else plain SX, TDD (shared SX) when other direction is within 0.1 Hz (:1308-1311). Mini overrides with auto RF switch (LimeSDR_mini.cpp:120-163). Errors -> throw. Then re-tunes the analog LPF if bw set (:340-341). Does not queue calibration.
- **LMS7-10** listFrequencies = ["RF","BB"] both Hz (:400-406). getFrequency overall = SX LO read from registers minus the driver's own automatic NCO offset (lms7_device.cpp:1368-1380); user BB set via setFrequency("BB") is NOT included, so overall != RF+BB (unlike Soapy's composite default). RX in TDD (SXR powered down) returns SXT (:1374-1376). getFrequency("RF") = SXR/SXT from registers (Settings.cpp:378-382, LMS7002M.cpp:1746-1764). "CORR" or any other name -> throws (:371,391).
- **LMS7-11** setFrequency("BB"): SetNCOFreq(NCO index 0, TX +f / RX -f) (:365-369); return value ignored — |f| > TSP clock/2 is rejected inside (LMS7002M.cpp:1772-1773) and the call still "succeeds". getFrequency("BB") reads NCO0 FCW from chip and sign (lms7_device.cpp:1247-1256) even if the CMIX is bypassed, so it can report a stale non-zero value (overall setFrequency >= 30 MHz bypasses the NCO without clearing FCW, :1359-1360). A later setSampleRate changes CGEN without rescaling a user-set NCO (retain_nco only when the driver's own cF_offset_nco is non-zero, lms7_device.cpp:393-396,592), so the BB offset in Hz silently changes with the rate.
- **LMS7-12** getFrequencyRange overall = [0, 3.8e9] hardcoded for every board (Settings.cpp:425-430); "RF" = [30e6, 3.8e9] hardcoded (:411-414); "BB" = +-TSP clock/2 (rate*oversampling/2, i.e. far more than +-rate/2) (:415-421). Library: Mini GetFrequencyRange 10e6-3.5e9 (LimeSDR_mini.cpp:310-313) not used by Soapy; SX VCO limits 3.8-7.714 GHz / 2..128 (LMS7002M.cpp:35) -> LO ~29.7 MHz..3.857 GHz; below that only via the NCO trick (LMS7-9).
- **LMS7-13** setSampleRate (Settings.cpp:436-465): deactivates active streams, LMS7_Device::SetRate(tx, rate, OVERSAMPLING setting) (lms7_device.cpp:359-620), auto LPF = rate when bandwidth never set (:447-454), reactivates (=> calibration of pending channels, timestamp reset), throws on failure, caches the *requested* rate. CGEN = rate*2^(1+dec)*4 (RX) with auto oversampling 32 at GSM rates; one CGEN for both directions, so setting TX re-derives the TX/RX clock divider (div_index -1..5, lms7_device.cpp:432-552); if TX/RX are not power-of-2 related the *other* direction's rate silently changes (getSampleRate shows it, sampleRate[] cache does not). Mini/LimeNET: SetRate(bool,...) -> SetRate(f, os) sets BOTH directions (LimeSDR_mini.cpp:272-275, comment "different rates for TX and Rx are not supported"). getSampleRate reads HBD/HBI and CGEN registers (lms7_device.cpp:662-686) = real rate (double).
- **LMS7-14** getSampleRateRange: LMS_GetSampleRateRange -> 100e3..61.44e6 (lms7_device.cpp:688-691), Mini 100e3..30.72e6 (LimeSDR_mini.cpp:305-308). Soapy passes `direction == SOAPY_SDR_RX` as dir_tx (inverted, harmless: dir unused). listSampleRates: min, then 0.5 MHz grid, max (Settings.cpp:474-502), but `range.step` is never written by LMS_GetSampleRateRange (lms7_api.cpp:157-166) -> uninitialised stack value used in max(5e5, step) [inferred UB; usually 0.5 MHz grid]. Any rate in range is accepted and rounded only by CGEN quantisation (section D).
- **LMS7-15** setBandwidth: bw==0 ignored (:545); setBBLPF adds 2*(30e6-f) when LO < 30 MHz, max 60 MHz (:526-531), skips if within 10 kHz of last (:532); library clamps to 1.4001-130 MHz RX / 5-130 MHz TX with only a warning and success (lms7_device.cpp:742-786) -> no error. getBandwidth returns the *requested* value cached (Settings.cpp:560-564), -1 if never set (even though setSampleRate programmed an LPF). getBandwidthRange RX from lib (1.4001e6-130e6), TX hardcoded [5-40 MHz, 50-130 MHz] (:576-580) while lib accepts 5-130. setBandwidth queues a calibration. listBandwidths: no override in SoapyLMS7.h (grep listBandwidths -> none) -> D(empty).
- **LMS7-16** listGains RX [TIA, LNA, PGA], TX [PAD, IAMP] (:264-279). Overall setGain -> LMS7_Device::SetGain (lms7_device.cpp:993-1093): RX table over value+12 into LNA/TIA/PGA; TX: PAD=value then IAMP=value-PAD; return value ignored by Soapy (Settings.cpp:285,300) -> silent. getGain reads registers (LNA+TIA+PGA / PAD+IAMP) (:1095-1125). Ranges (non NEW_GAIN_BEHAVIOUR, default OFF CMakeLists.txt:9): overall RX -12..61, TX -12..64; elements LNA 0-30, TIA 0-12, PGA -12..19, PAD 0-52, IAMP -12..12 (:1127-1143). hasGainMode/setGainMode: not in SoapyLMS7.h (grep GainMode -> none) -> D(false / no-op). Constructor sets RX 32 dB, TX 0 dB.
- **LMS7-17** listAntennas: USB RX [NONE,LNAH,LNAL,LNAW,LB1,LB2], TX [NONE,BAND1,BAND2] (lms7_device.cpp:693-699); Mini RX [NONE,LNAH,LNAL_NC,LNAW,Auto], TX [NONE,BAND1,BAND2,Auto] (LimeSDR_mini.cpp:165-171), Mini default auto path switched by LO (LimeSDR_mini.cpp:159-161). setAntenna unknown name -> throws; SetPath return ignored (Settings.cpp:163); queues calibration. getAntenna reads registers; on Mini after "Auto" it returns the real path name, not "Auto".
- **LMS7-18** listClockSources ["internal","external"] (:610-612). setClockSource("external") -> SetClockFreq(EXTREF, setReferenceClockRate value, default 10 MHz) which programs the ADF4002 on LimeSDR-USB (lms7_device.cpp:1614-1638); Mini: only a warning/error that HW mod R59/R62 is needed and it then sets the *reference value* (LimeSDR_mini.cpp:315-326); return value ignored (Settings.cpp:624-628) -> silent. getClockSource / getReferenceClockRate echo the cached request (:595-601). Present since 23.10 (Changelog.txt "SoapyLMS7: added reference clock and clock source functions").
- **LMS7-19** No CORR component, no hasFrequencyCorrection/setFrequencyCorrection in SoapyLMS7.h (grep FrequencyCorrection -> none) -> D: hasFrequencyCorrection false, setFrequencyCorrection no-op. No ppm/VCTCXO trim exposed (LMS_VCTCXOWrite exists natively, section H).
- **LMS7-20** hasDCOffsetMode RX only (:187-190); setDCOffsetMode writes DC_BYP_RXTSP (digital RX DC tracking), TX silently ignored (:192-197). setDCOffset/getDCOffset and setIQBalance/getIQBalance write/read LMS7002M correction registers both directions (:212-258) — these are what the MCU calibration also sets, so a later auto-calibration overwrites them.

##### C. LO offset facts
1. listFrequencies = RF (Hz, SX PLL), BB (Hz, TSP NCO index 0) (Settings.cpp:400-406). No CORR.
2. Overall setFrequency is overridden (Settings.cpp:331-342) and never reads `args`, so "OFFSET" is ignored. Default Device.cpp:360-398 is not used.
3. Nothing receives the remainder: with OFFSET=-1e6 the LO is put exactly on f, setFrequency returns 0, getFrequency returns f (within PLL resolution) -> verify passes, the requested LO offset is silently lost (DC/LO-leak lands on the carrier). Only automatic NCO use: f<30 MHz or 2-channel mid-point (LMS7-9). To get an offset a caller must call setFrequency("RF", f+off) then setFrequency("BB", -off) itself; BB errors are swallowed (LMS7-11) and getFrequency(overall) won't include BB.
4. getFrequency overall and "RF" read SX registers (cache disabled by default, enableCache=0); "BB" reads NCO FCW registers + sign bit; the automatic NCO offset subtracted in overall is a library cache (rx/tx_channels[].cF_offset_nco).

##### D. Rates
- Grid: any double in 100e3..61.44e6 (USB) / ..30.72e6 (Mini) is accepted; listSampleRates is a 0.5 MHz grid display only. Real rate = CGEN / (4 * 2^(1+dec)) RX, CGEN fractional-N with 20-bit FRAC truncated (LMS7002M.cpp:1104-1150), ref 30.72 MHz on LimeSDR-USB/LimeNET-Micro (LimeNET_micro.cpp:21, [known] for USB), Mini ref detected from {10,30.72,38.4,40,52} MHz (FPGA_common/FPGA_common.cpp:907) [Mini = 40 MHz, known]. Auto oversampling: USB RX n=640e6/(4f) -> 32 at GSM rates (lms7_device.cpp:388-392), Mini os=640e6/(16f) -> dec 32 (LimeSDR_mini.cpp:240-241). Both give CGEN = 128*f.
- 1083333.33 (13e6/12): USB(30.72 MHz) -> 1083333.3206 Hz (-11.7 ppb); Mini(40 MHz) -> 1083333.3246 (-8.0 ppb). 270833.33 (13e6/48): USB -> 270833.3326 (-2.7 ppb); Mini -> 270833.3305 (-10.5 ppb). [computed with the driver's CGEN formula, scratchpad cgen.py; not exact, slightly low, never refused]. getSampleRate returns this real value (double), so a getter==request check needs a tolerance >= ~0.02 Hz.
- getSampleRate is a real register readback (LMS7-13); the timestamp conversion uses the cached *requested* rate (LMS7-6).
- TX != RX: USB only power-of-2 ratios via the shared CGEN (div_index), else the other direction changes; Mini/LimeNET: no (both set to the last rate).
- Oversampling stream/device setting: writeSetting("OVERSAMPLING", 0|1|2|4|8|16|32) re-applies both rates (Settings.cpp:942-949); 1 on USB with >62 MHz means bypass (LimeSDR.cpp:26-55).

##### E. Frequency range
Advertised overall 0-3.8 GHz, RF 30 MHz-3.8 GHz for every board (LMS7-12). Real: SX 29.69 MHz-3.857 GHz (VCO table LMS7002M.cpp:35); below 30 MHz the driver uses LO=30 MHz + NCO, limited by +-TSP/2 (fails if oversampling cannot cover it, lms7_device.cpp:304-312/394-404). 0 Hz requests are "accepted" in range but need NCO 30 MHz offset -> TSP clock >= 60 MHz. Mini datasheet range 10 MHz-3.5 GHz (LimeSDR_mini.cpp:310) but RF switch paths: LNAH 2-2.6 GHz, LNAW 0.7-0.9 GHz in code comments (:277-285) [matching board's matched ports; out-of-band still tunes, with loss]. No gaps in the synthesizer range.

##### F. Interface
LimeSDR-USB: Cypress FX3 USB3 (LimeSuite ConnectionFX3Entry.cpp:137, VID:PID 04b4:00f1/00f3, 1d50:6108), 2x2 MIMO, up to 61.44 Msps (lib range). Mini 1.x/2.x and LimeNET-Micro: FTDI FT601 USB3 (0403:601f, ConnectionFT601Entry.cpp:112-114), 1x1, 30.72 Msps; LimeNET-Micro also via on-board SPI/RPi (ConnectionSPI.cpp:412). LimeSDR-PCIe/QPCIe: Xillybus PCIe. Packets 4096 B = 16 B header + 1020 I16 / 1360 I12 samples (dataTypes.h:23-24). getStreamFormats CF32, CS12, CS16 (Streaming.cpp:41-48); native CS16 fullScale 32767 (:50-54) (12-bit converters left-justified in the 16-bit link [known]). Full duplex true (Settings.cpp:138-141). One Streamer (one FPGA stream) per RF chip shared by RX/TX; link format shared, setting up a stream with a different linkFormat while running fails (Streamer.cpp:220-227).

##### G. Capabilities
Sensors: global clock_locked (CGEN lock), lms7_temp (°C); per-channel lo_locked (SX lock) (Settings.cpp:679-758). Registers: "BBIC" (FPGA), "RFIC0.." (LMS7002M SPI) (:764-811). GPIO bank "MAIN" via connection GPIO (:1118-1151). Settings: global SAVE_CONFIG, LOAD_CONFIG (.ini), OVERSAMPLING (advertised); also accepted but not advertised: RXTSP_CONST/TXTSP_CONST, CALIBRATE_TX/CALIBRATE_RX (bw Hz, throws on failure), ENABLE_/DISABLE_{RX,TX}_GFIR_LPF, RXTSG_NCO/TXTSG_NCO (:848-958); any other key -> written to all RX channels as an LMS7002M register field name via WriteParam (:951-957, :1072-1078) — raw chip access by field name. Per channel: TSP_CONST, CALIBRATE (2.5-120 MHz), ENABLE_GFIR_LPF, TSG_NCO (-1/4/8) (:960-1002). readSetting of CALIBRATE/ENABLE_GFIR_LPF/TSP_CONST returns cached values (:1102-1107). Device args: enableCache, rxBufferLength/txBufferLength, channel (post-23.11). No GPS/PPS/time-source API.

---------------------------------------------------------------------
#### LimeNG (LimeSuiteNG/plugins/soapysdr/{Soapy_limesuiteng.h,Settings.cpp,Streaming.cpp,Registration.cpp} -> LimeSuiteNG/src/boards/LMS7002M_SDRDevice.cpp + boards/*, src/streaming/TRXLooper.cpp, embedded/lms7002m/lms7002m.c)

##### A. CELLS
```cells LimeNG
make|Y|LimeNG-1
unmake|Y|LimeNG-1
enumerate|Y|LimeNG-1
getDriverKey|Y|LimeNG-2
getHardwareKey|Y|LimeNG-2
getHardwareInfo|Y|LimeNG-2
getNumChannels|Y|LimeNG-2
getStreamArgsInfo|P|LimeNG-3
setupStream|P|LimeNG-3
getStreamMTU|P|LimeNG-3
activateStream|P|LimeNG-4
deactivateStream|Y|LimeNG-4
closeStream|Y|LimeNG-4
readStream|Y|LimeNG-5
readStream.HAS_TIME|Y|LimeNG-5,LimeNG-6
readStream.timeout0|P|LimeNG-5
writeStream|Y|LimeNG-7
writeStream.HAS_TIME|Y|LimeNG-7
writeStream.END_BURST|Y|LimeNG-7
readStreamStatus|P|LimeNG-8
setFrequency.overall|P|LimeNG-9
setFrequency.OFFSET|I|LimeNG-9
getFrequency|Y|LimeNG-10
listFrequencies|Y|LimeNG-10
getFrequencyComponent.RF|Y|LimeNG-10
getFrequencyComponent.BB|P|LimeNG-11
getFrequencyComponent.CORR|T|LimeNG-10
getFrequencyRange|P|LimeNG-12
setSampleRate|P|LimeNG-13
getSampleRate|P|LimeNG-13
listSampleRates|P|LimeNG-14
getSampleRateRange|Y|LimeNG-14
setBandwidth|P|LimeNG-15
getBandwidth|P|LimeNG-15
listBandwidths|Y|LimeNG-15
getBandwidthRange|Y|LimeNG-15
setGain|P|LimeNG-16
getGain|Y|LimeNG-16
listGains|Y|LimeNG-16
getGainRange|Y|LimeNG-16
getGainElementRange|Y|LimeNG-16
hasGainMode|D|LimeNG-16
setGainMode|D|LimeNG-16
setAntenna|P|LimeNG-17
getAntenna|Y|LimeNG-17
listAntennas|Y|LimeNG-17
listClockSources|D|LimeNG-18
setClockSource|D|LimeNG-18
getClockSource|D|LimeNG-18
hasHardwareTime|Y|LimeNG-6
getHardwareTime|P|LimeNG-6
setHardwareTime|I|LimeNG-6
hasFrequencyCorrection|D|LimeNG-19
setFrequencyCorrection|D|LimeNG-19
hasDCOffsetMode|Y|LimeNG-20
setDCOffsetMode|P|LimeNG-20
setDCOffset|Y|LimeNG-20
hasIQBalance|Y|LimeNG-20
setIQBalance|Y|LimeNG-20
```

##### B. Footnotes
- **LimeNG-1** Registration.cpp:98-117; match keys media, name, addr, serial only (no index/module) (:39-65). Constructor (Settings.cpp:32-82): DeviceRegistry::makeDevice, Init(), enable all channels, cache off unless enableCache. Unlike LMS7 it does NOT set default gains. Destructor powers down + freeDevice (:84-94). Board factories: FX3 / FTDI / PCIe (src/boards/DeviceFactory*.cpp, section I).
- **LimeNG-2** getDriverKey "limesuiteng" (:99-102); getHardwareKey descriptor.name; getHardwareInfo same keys as LMS7 (:109-132); getNumChannels = rfSOC[0].channelCount (2, Mini/LimeNET 1) — only RF chip 0 (`socIndex = 0`, :27) is reachable through Soapy (X3's 2nd/3rd LMS and MMX8 modules are not).
- **LimeNG-3** getStreamArgsInfo advertises only linkFormat (Streaming.cpp:58-101; skipCal/alignPhase commented out). setupStream reads only `linkFormat` (:156-171); bufferLength/latency/rx/txBufferLength are commented out (:180-195) -> ignored, FIFO is fixed at 0.25 s of data (TRXLooper.cpp:501,1161; config.bufferSize forced 0 at Streaming.cpp:125). RX and TX share one bidirectional hardware stream (header :276-282): setting up a direction twice throws, setting up while running throws, both directions must use the same format and linkFormat (:113-116,174-178). hintSampleRate = cached RX rate or chip readback (:200-202). getStreamMTU = 8/nch*1020 (=8160 CS16, 10880 CS12) fixed guess (:210-212, "TODO"), not the real batch (RX batch = floor(1e-4*rate/1020) packets, TRXLooper.cpp:469-470).
- **LimeNG-4** activateStream: no auto-calibration at all (commented out, :263-273); recreates the hardware stream if the RX rate changed since setup (:277-283); starts the shared stream only on the first activated direction (:291-293); HAS_TIME/END_BURST in flags make an RX burst request (:286-289); flags otherwise ignored. A second activate of the same direction returns 0 without anything (:249-250). deactivateStream stops the hardware only when both directions are inactive (:297-308). closeStream tears down when both closed (:221-236).
- **LimeNG-5** readStream (:313-410) -> TRXLooper::StreamRxTemplate (TRXLooper.cpp:961-1026) with timeout in µs (no ms truncation). timeout 0: PacketsFIFO::pop waits 0 -> false -> returns 0 -> SOAPY_SDR_TIMEOUT (:379-380), but logs `lime::error("No samples or timeout")` on every empty poll (TRXLooper.cpp:978-981) -> forwarded as SOAPY_SDR_ERROR log (Registration.cpp:23-25): log spam for a timeout-0 poller. Non-empty: copies at least one staged packet then returns because elapsed > 0 (TRXLooper.cpp:1015-1017) -> partial reads. Never returns OVERFLOW except RX burst start mismatch (:385-395). rfstream null -> STREAM_ERROR (:317-318).
- **LimeNG-6** readStream always sets HAS_TIME (:404-406); timeNs = ticksToTimeNs(FPGA sample counter, cached requested RX rate); timestampType SAMPLE_TICKS (StreamConfig.h:95), 1 tick/sample (TRXLooper.cpp:234-238). hasHardwareTime("") true (:605-610). getHardwareTime: throws if RX rate unset, 0 if no stream, else last RX timestamp + offset (:612-628, TRXLooper.cpp:144-147). setHardwareTime: throws if RX rate unset, otherwise returns without doing anything in both branches (:630-647, "TODO") -> I (silently ignored).
- **LimeNG-7** writeStream (:412-455): HAS_TIME with timeNs < 0 -> TIME_ERROR (0 allowed, unlike LMS7); ticks via cached RX rate (:430); waitForTimestamp = HAS_TIME, END_BURST -> flushPartialPacket (:431-432) -> partial packet flushed & padded (TRXLooper.cpp:1457-1466,1663-1667). Each writeStream call starts a new staging packet with its own timestamp (TRXLooper.cpp:1625-1632). Blocks up to timeout pushing into a 0.25 s FIFO; partial count on timeout. Late detection: host-side txAdvance<=0 vs RX now -> underrun (TRXLooper.cpp:1503-1521); FPGA drop flag -> mTx.stats.loss (TRXLooper.cpp:871-875). CF32 conversion at TRXLooper Interleave.
- **LimeNG-8** readStreamStatus (:457-519) reads StreamStats that are *cumulative and never cleared* (TRXLooper.cpp:1724-1748 copies mTx/mRx.stats; no reset anywhere in streaming/*.cpp — grep). So after the first loss/underrun/overrun every later call returns an error immediately (sticky), and a fresh error cannot be told from an old one. Mapping: loss -> UNDERFLOW (TX) / OVERFLOW (RX), overrun -> OVERFLOW, underrun -> UNDERFLOW; late TX packets therefore surface as UNDERFLOW, never TIME_ERROR (StreamStats.late exists, StreamConfig.h:38, unused). timeout 0 -> one check then TIMEOUT. timeNs from stats.timestamp; chanMask untouched.
- **LimeNG-9** Overall setFrequency (Settings.cpp:367-383): `args` [[maybe_unused]] -> OFFSET ignored; LMS7002M_SDRDevice::SetFrequency = plain SX + TDD if other LO within 20 Hz (LMS7002M_SDRDevice.cpp:142-151). No NCO trick below 30 MHz, no Mini auto RF switch. Throws on failure. setFrequency("RF") same call (:399-408).
- **LimeNG-10** listFrequencies RF, BB (Hz) (:442-449). getFrequency overall and "RF" = SX LO from registers (LMS7002M_SDRDevice.cpp:130-140), NCO not included. CORR/unknown -> throws (:416,432).
- **LimeNG-11** setFrequency("BB") -> SetNCOFrequency(index 0, TX f / RX -f) (:410-414); OpStatus ignored -> out-of-range NCO silently "succeeds". getFrequency("BB") returns GetNCOFrequency raw (:426-430) without undoing the RX negation that the setter applied, so RX BB readback has the opposite sign of what was set [inferred from code symmetry with LMS7, Settings.cpp:388 there negates back].
- **LimeNG-12** getFrequencyRange overall and RF = descriptor frequencyRange: 100e3-3.8e9 default (LMS7002M_SDRDevice.cpp:1001), Mini/LimeNET 10e6-3.5e9 (LimeSDR_Mini.cpp:211, LimeNET_Micro.cpp:129). Real SX range 29.69 MHz-3.857 GHz (lms7002m.c:1071-1072, div 2..128); below ~29.7 MHz setFrequency throws although the range says OK. BB +-TSP/2 (:459-465).
- **LimeNG-13** setSampleRate (:482-509): throws while any stream is running (:487-496); LimeSDR-USB/Mini call LMS7002M_SetSampleRate(f, os, os) and ignore `trx` -> sets RX and TX to the same rate (LimeSDR.cpp:245-248, LimeSDR_Mini.cpp:388-398, LMS7002M_SDRDevice.cpp:1163-1230); cache stores only the given direction. CGEN target passed as uint32 Hz (lms7002m.c:342) -> sub-Hz part of rate*128 truncated. getSampleRate reads registers but via uint32 arithmetic and always channel 0 (:511-516; lms7002m.c:1709-1726 returns uint32): 1083333 / 270833 exactly (integer, truncated/rounded), never the fractional value.
- **LimeNG-14** getSampleRateRange = descriptor 100e3..61.44e6 (Mini 30.72e6). listSampleRates = 100e3, 1.1e6, 2.1e6 ... (1 MHz steps from min, max excluded) (:518-527).
- **LimeNG-15** setBandwidth: 0 ignored; SetLowPassFilter clamps to 1.4001-130 MHz RX / 5-130 MHz TX with warning and Success (LMS7002M_SDRDevice.cpp:272-310). getBandwidth = library cache of the clamped value, 0 if never set (:266-270) — echo, no hardware read. listBandwidths 1 MHz grid (:569-578); getBandwidthRange descriptor. setSampleRate does not touch the LPF (no auto bw).
- **LimeNG-16** listGains RX [LNA, PGA, TIA], TX [PAD, IAMP] (LMS7002M_SDRDevice.cpp:1093-1102). Overall setGain: RX table like LMS7 (SetGenericRxGain :517-553), TX = PAD only (:511-515); status ignored by Soapy (Settings.cpp:281,311). getGain throws on failure. Ranges: overall RX -12..61, TX 0..52 (PAD); elements as LMS7 (:1104-1118). No GainMode in Soapy_limesuiteng.h (grep) -> D.
- **LimeNG-17** listAntennas from descriptor: RX [None,LNAH,LNAL,LNAW,LB1,LB2], TX [None,Band1,Band2] (LMS7002M_SDRDevice.cpp:997-998); Mini RX [NONE,LNAH,LNAL_NC,LNAW] (LimeSDR_Mini.cpp:209), no "Auto"; X3 per-chip TDD/FDD names (LimeSDR_X3.cpp:226-242). setAntenna: unknown -> throws; SetAntenna status ignored (Settings.cpp:170); no calibration ("TODO" :172-173).
- **LimeNG-18** No listClockSources/setClockSource/getClockSource in Soapy_limesuiteng.h (grep ClockSource -> none) -> D (empty / no-op / ""). Reference clock only via native SDRConfig.referenceClockFreq.
- **LimeNG-19** No CORR, no FrequencyCorrection override (grep) -> D(false / no-op). VCTCXO DAC only as native custom parameter (LimeSDR_Mini.cpp:195-201).
- **LimeNG-20** DC mode RX only; setDCOffsetMode(TX) returns NotSupported which Soapy ignores (Settings.cpp:206, LMS7002M_SDRDevice.cpp:626-637). DC offset / IQ balance read/write chip registers (:220-255).

##### C. LO offset facts
1. RF (Hz, SX), BB (Hz, NCO0) (:442-449).
2. Overall setFrequency overridden (Settings.cpp:367-383), args unused -> OFFSET not read; Device.cpp:360-398 not used.
3. OFFSET=-1e6: LO set to f, returns success, getFrequency = f -> offset silently lost, as LMS7. Manual RF+BB works but BB errors are swallowed and RX BB readback sign is inverted (LimeNG-11).
4. getFrequency/RF/BB read chip registers (cache off by default).

##### D. Rates
Same CGEN = 128*f scheme at GSM rates (LMS7002M_SDRDevice.cpp:1175-1192, CGEN_MAX 640e6 LMS7002M.h:45). Integer target (lms7002m.c:342-396): USB 1083333.33 -> 1083333.3206 (-11.7 ppb), 270833.33 -> 270833.3261 (-26.8 ppb); Mini 1083333.3246 (-8.0 ppb), 270833.3262 (-26.2 ppb) [computed, cgen_ng.py]. getSampleRate reports 1083333 and 270833 (integer). TX/RX always equal on USB/Mini via Soapy (TX interpolation = RX decimation). No OVERSAMPLING effect other than as `oversample` arg (writeSetting re-applies, :940-951).

##### E. Frequency range
See LimeNG-12: advertised 100 kHz (USB/XTRX/X3 default) / 10 MHz (Mini, LimeNET) to 3.8/3.5 GHz; below 29.7 MHz throws. XTRX antenna bands LNAH 3.3-3.8 GHz, LNAL 0.3-2.2, LNAW 0.7-2.6, TX Band1 3.3-3.8, Band2 0.03-1.9 GHz (LimeSDR_XTRX.cpp:193-200) — no auto switch on tune.

##### F. Interface
Same formats CF32/CS12/CS16, native CS16 32767 (Streaming.cpp:43-56). Packets 1020/1360 samples (:210). FX3 USB3 (04b4:00f1, 04b4:00f3, 1d50:6108, DeviceFactoryFX3.cpp:26), FT601 USB3 (0403:601f, DeviceFactoryFTDI.cpp:23), PCIe LitePCIe "trx*" endpoints for XTRX/X3/MMX8 (DeviceFactoryPCIe.cpp:85-121). One shared RX+TX stream per Soapy device; full duplex true.

##### G. Capabilities
Sensors clock_locked, lms7_temp (Mini v1 has none -> error, LimeSDR_Mini.cpp:377-386), lo_locked (Settings.cpp:653-735). Registers BBIC/RFICn (:741-808). GPIO MAIN. Settings same key set as LMS7 (SAVE/LOAD_CONFIG, OVERSAMPLING, *TSP_CONST, CALIBRATE*, *GFIR_LPF, *TSG_NCO, raw LMS7002M field names via SetParameter :1084-1089); CALIBRATE return value ignored (:1023,1032) -> silent failure. No GPS/PPS in Soapy (native GetGPSLock, waitPPS, UNIX-epoch timestamps exist).

---------------------------------------------------------------------
#### H. Native libraries vs Soapy wrappers
LimeSuite C API (LimeSuite/src/lime/LimeSuite.h; installed liblimesuite 23.11, used natively by osmo-trx-lms):
- Stream: lms_stream_t.fifoSize (samples) and throughputVsLatency (LimeSuite.h:1080-1096) = Soapy bufferLength/latency (available in LMS7 Soapy, not in NG Soapy). LMS_SendStream meta.timestamp/waitForTimestamp/flushPartialPacket (:1045-1056) = HAS_TIME/END_BURST; no "timestamp <= 0" restriction there (that is SoapyLMS7 only, Streaming.cpp:505). LMS_GetStreamStatus gives fifoFilledCount, fifoSize, underrun, overrun, droppedPackets, sampleRate, linkRate, timestamp (:1124-1136) — Soapy collapses this to one error code and hides FIFO fill (useful for TX latency control).
- Rates: LMS_SetSampleRate(rate, oversample) both dirs, LMS_SetSampleRateDir (:620), LMS_GetSampleRate(host & RF rate) (:221); same CGEN quantisation.
- Tuning: LMS_SetLOFrequency, LMS_SetNCOFrequency/Index/Phase (16-entry NCO table) (:638-713) with return codes (Soapy swallows BB errors). LMS_VCTCXOWrite/Read (:969-980) = reference trim (Soapy has none). LMS_SetClockFreq (CGEN/ref/ext ref).
- Calibration: LMS_Calibrate(dir,ch,bw,flags) explicit, LMS_SetGFIRLPF/LMS_SetGFIR*, LMS_SetLPFBW; native never auto-calibrates, SoapyLMS7 does on activateStream (LMS7-4).
LimeSuiteNG native C++ (src/include/limesuiteng/SDRDevice.h, StreamConfig.h): SDRDevice::Configure(SDRConfig) bulk config, per-module access (all LMS chips on X3/MMX8), SetNCOFrequency with phase, GetNCOOffset; StreamCreate(StreamConfig) with bufferSize (FIFO samples), hintSampleRate, timestampType (SAMPLE_TICKS / REALTIME_SECONDS / UNIX_EPOCH), statusCallback, extraConfig rx/tx samplesInPacket & packetsInBatch, usePoll, waitPPS (StreamConfig.h:51-95); StreamStats incl. `late` and FIFO fill (:19-39); CustomParameterWrite (VCTCXO DAC); GetGPSLock. None of bufferSize/packetsInBatch/statusCallback/late/FIFO are reachable through the NG Soapy plugin. NG also ships a LimeSuite-compatible legacy C API (src/legacyapi).

#### I. Variants
| variant | chip | freq range (code) | max rate (code) | interface | support |
|---|---|---|---|---|---|
| LimeSDR-USB (LMS_DEV_LIMESDR=14) | LMS7002M x1, 2x2 | 100k-3.8G lib / RF 30M-3.8G Soapy; SX >=29.7M | 61.44 Msps (lms7_device.cpp:690) | FX3 USB3 04b4:00f1/00f3, 1d50:6108 | LimeSuite (LMS7_LimeSDR, lms7_device.cpp:65-66) and NG (DeviceFactoryFX3.cpp:26, LimeSDR class) |
| LimeSDR-Mini 1.x (17) | LMS7002M, 1x1, MAX10 | 10M-3.5G (LimeSDR_mini.cpp:310) | 30.72 Msps | FT601 USB3 0403:601f | LimeSuite (LMS7_LimeSDR_mini, lms7_device.cpp:55-56) and NG (DeviceFactoryFTDI.cpp:137-140) |
| LimeSDR-Mini 2.0/2.2 (LMS_DEV_LIMESDRMINI_V2=25) | LMS7002M, 1x1, ECP5 | same | 30.72 Msps | FT601 USB3 | LimeSuite since 22.09 ("Add LimeSDR-mini-v2 support", Changelog.txt) incl. d676b495 fix (post-23.11!); NG (temp sensor, VCTCXO DAC v2, LimeSDR_Mini.cpp:195-201) |
| LimeNET Micro (22) | LMS7002M 1x1 + RPi CM3 | 10M-3.5G | 30.72 Msps | FT601 USB / on-board SPI | LimeSuite (LMS7_LimeNET_micro : LMS7_LimeSDR_mini, lms7_device.cpp:61-62; ConnectionSPI.cpp:412) and NG (DeviceFactoryFTDI.cpp:135-136) |
| LimeSDR XTRX (LMS_DEV_LIMESDR_XTRX=27) | LMS7002M 2x2 | 100k-3.8G | 61.44 MIMO, >61.44 SISO (LimeSDR_XTRX.cpp:374-387) | PCIe (LitePCIe driver) | NG only (DeviceFactoryPCIe.cpp:103-108); LimeSuite's LMSBoards.h ends at 25 -> unknown -> LMS7_Generic at best, no PCIe transport for it. Fairwaves XTRX is libxtrx/SoapyXTRX, not this |
| LimeSDR X3 (26) | 3x LMS7002M (+CDCM clocking) | 100k-3.8G per chip | per descriptor | PCIe | NG only (DeviceFactoryPCIe.cpp:117-118); Soapy sees only chip 0 (`socIndex=0`) |
| LimeSDR-PCIe / QPCIe (15/16), Core-SDR (23) | LMS7002M | | | Xillybus PCIe / FX3 | LimeSuite only |

What breaks for a generic caller:
- OFFSET tune arg silently dropped by both (LO on carrier, verify-by-getter passes).
- LMS7: activateStream runs a multi-second MCU calibration (may emit test tones/LO on TX [known]) unless skipCal=true; setSampleRate while streaming restarts streams and resets timestamps to ~0; writeStream HAS_TIME refuses timeNs<=0; TX timestamp/time conversions use the RX rate; 4 MiS default TX FIFO -> seconds of latency unless bufferLength is set; readStream timeout 0 inflates the RX "underflow" count; getHardwareTime when idle resets the FPGA timestamp; setHardwareTime does not move stream timestamps; getBandwidth returns the request (or -1); rates rounded ~1e-8 (getter != request); Mini forces TX rate = RX rate.
- NG: readStreamStatus becomes permanently non-zero after the first event (cumulative stats) and reports late TX as UNDERFLOW; timeout-0 readStream spams ERROR logs; setSampleRate throws while any stream runs and always sets both directions; getSampleRate integer (1083333); setHardwareTime no-op; bufferLength/latency ignored (fixed 0.25 s FIFO); getStreamMTU fixed 8160; no clock-source API; LO < 29.7 MHz throws despite 100 kHz/10 MHz advertised range; Mini has no automatic RF switch ("Auto" path absent) — caller must setAntenna LNAH/LNAW and Band1/Band2 for the band; no auto-calibration (DC/IQ uncorrected unless CALIBRATE written).
- Both: BB NCO errors swallowed; overall getFrequency excludes BB; gain set errors swallowed; LPF clamped silently.

### GROUP bladerf_xtrx — SoapyBladeRF and SoapyXTRX (read-only source study)

Paths are relative to `soapy-src/` unless they are absolute. "Dev.cpp" means `SoapySDR-core/SoapySDR/lib/Device.cpp`.
SoapyBladeRF clone = master 14c165f (0.4.4, Changelog.txt:1). The installed module is 0.4.2 (taken to be f214a6d, the "changelog entry for 0.4.2" commit [inferred]). Differences visible in `git diff f214a6d HEAD`: the `trim_dac`, `rx_fir` and `tx_fir` settings exist only in the clone (Settings.cpp:1264-1276, 1313-1341, 1660-1711). The `getStreamArgsInfo` "meta" entry is broken in 0.4.2: it overwrote `xfersArg` (so "transfers" is advertised under key "meta") and pushed an empty `metaArg`. 0.4.2 also accepted only channel 0 for a 1-channel stream (fixed in Streaming.cpp:108).
SoapyXTRX = `libxtrx/soapy/` (no separate version). Frontend code is in `libxtrx/xtrx_fe_nlms7.c` (the stock "lms7" frontend, xtrx_fe.c:71).

---------------------------------------------------------------------------------------------------
#### 1. SoapyBladeRF (DRV id BladeRF)

##### A. CELLS
```cells SoapyBladeRF
make|Y|BladeRF-1
unmake|D|BladeRF-2
enumerate|Y|
getDriverKey|Y|
getHardwareKey|Y|BladeRF-3
getHardwareInfo|Y|
getNumChannels|Y|
getStreamArgsInfo|P|BladeRF-4
setupStream|Y|BladeRF-4
getStreamMTU|Y|BladeRF-5
activateStream|P|BladeRF-6
deactivateStream|P|BladeRF-6
closeStream|Y|
readStream|Y|BladeRF-7
readStream.HAS_TIME|Y|BladeRF-8
readStream.timeout0|P|BladeRF-9
writeStream|P|BladeRF-10
writeStream.HAS_TIME|Y|BladeRF-11
writeStream.END_BURST|P|BladeRF-11
readStreamStatus|P|BladeRF-12
setFrequency.overall|D|BladeRF-13
setFrequency.OFFSET|D|BladeRF-13
getFrequency|D|BladeRF-14
listFrequencies|Y|BladeRF-13
getFrequencyComponent.RF|Y|BladeRF-14,BladeRF-15
getFrequencyComponent.BB|I|BladeRF-16
getFrequencyComponent.CORR|T|BladeRF-16
getFrequencyRange|D|BladeRF-17
setSampleRate|P|BladeRF-18,BladeRF-19
getSampleRate|Y|BladeRF-18
listSampleRates|P|BladeRF-20
getSampleRateRange|P|BladeRF-20
setBandwidth|Y|BladeRF-21
getBandwidth|Y|
listBandwidths|P|BladeRF-21
getBandwidthRange|Y|
setGain|Y|BladeRF-22
getGain|Y|
listGains|Y|
getGainRange|Y|BladeRF-22
getGainElementRange|Y|
hasGainMode|P|BladeRF-23
setGainMode|P|BladeRF-23
setAntenna|I|BladeRF-24
getAntenna|Y|BladeRF-24
listAntennas|Y|BladeRF-24
listClockSources|Y|BladeRF-25
setClockSource|P|BladeRF-25
getClockSource|Y|BladeRF-25
hasHardwareTime|Y|
getHardwareTime|Y|BladeRF-26
setHardwareTime|P|BladeRF-26
hasFrequencyCorrection|D|BladeRF-27
setFrequencyCorrection|D|BladeRF-27
hasDCOffsetMode|D|BladeRF-27
setDCOffsetMode|D|BladeRF-27
setDCOffset|Y|BladeRF-28
hasIQBalance|Y|
setIQBalance|P|BladeRF-28
```

##### B. Footnotes
- **BladeRF-1** Registration.cpp:103-112: make opens the device with `bladerf_open_with_devinfo` (Settings.cpp:123). It then calls `writeSetting` for every device arg whose key is a setting key. Device args can therefore trigger `reset`, `load_fpga`, `flash_fpga`, `flash_firmware`, `erase_stored_fpga` or `jump_to_bootloader` (Settings.cpp:1533-1631). The constructor sets both rates to 4 MS/s (Settings.cpp:139-140).
- **BladeRF-2** No unmake is registered (Registration.cpp:117 has 4 args), so the registry default deletes the device and the destructor calls `bladerf_close` (Settings.cpp:143-147).
- **BladeRF-3** Settings.cpp:152-155 returns `bladerf_get_board_name()`: "bladerf1" or "bladerf2". getHardwareInfo returns serial, fpga_size, fw_version and fpga_version (:157-188).
- **BladeRF-4** getStreamArgsInfo advertises `buffers` (default 32), `buflen` (default 4096; described as "bytes, multiple of 1024", Streaming.cpp:58-65), `transfers` (0..32, units wrongly given as "bytes") and `meta` (auto/meta/normal) (:45-89). setupStream reads exactly these 4 keys (:101, :129, :134, :139).
  - `buflen` is passed to `bladerf_sync_config` as `buffer_size`, which is in **samples** (/usr/include/libbladeRF.h:2711-2714), so the "bytes" label is wrong. It is rounded up to a multiple of 1024 (:136).
  - `transfers` 0 means buffers/2, capped at 32. buffers=1 becomes 2.
  - The sync stream timeout is fixed at 1000 ms (:152).
  - Meta "auto" means META (timestamps) for 1 channel and non-META for 2 channels (:111, :116).
  - setupStream also calls `bladerf_enable_module(true)` (:160-168).
  - Formats are CS16 and CF32 only (:124-126).
- **BladeRF-5** Streaming.cpp:223-227: MTU = buflen in samples (default 4096). readStream and writeStream clip numElems to it (:299, :423).
- **BladeRF-6** activateStream (Streaming.cpp:229-252):
  - RX: only pushes a command (flags, time, numElems) into a queue. The hardware already runs from setupStream / the first `sync_rx`.
  - TX: flags!=0 returns NOT_SUPPORTED; flags==0 returns 0 and does nothing.
  - deactivateStream (:254-288): any flags returns NOT_SUPPORTED. RX only clears the queue, **the module stays enabled** (only closeStream disables it, :198-206), so the hardware keeps streaming into libbladeRF buffers. TX sends a 1-sample BURST_END if a burst is open.
- **BladeRF-7** readStream (Streaming.cpp:290-409):
  - If there is no queued command (no activateStream) it returns TIMEOUT.
  - It always uses `BLADERF_META_FLAG_RX_NOW` unless the activate command had HAS_TIME (:324). Then `bladerf_sync_rx` runs.
  - CF32 = int16/2048 (:355).
  - An overrun (`md.status & OVERRUN`) is reported on the **next** call as OVERFLOW with HAS_TIME = expected next tick (:311-317, :388-392).
  - Errors return TIMEOUT, TIME_ERROR or STREAM_ERROR.
  - The sync API fills the full request unless there is a discontinuity (libbladeRF.h:2478-2485).
- **BladeRF-8** Streaming.cpp:384-385 always sets HAS_TIME, with `timeNs = ticksToTimeNs(md.timestamp, _rxSampRate) + _timeNsOffset`. This is the real RX sample counter (FPGA) in ns at the cached RX rate.
  - In non-meta mode (meta=normal, or 2 channels) `md` stays memset 0 unless libbladeRF fills it, so HAS_TIME would carry a bogus time [inferred: libbladeRF source not in tree].
  - The tick-to-ns scale uses `_rxSampRate` as stashed by the last RX `setSampleRate` (:680-683).
- **BladeRF-9** Streaming.cpp:334 uses `timeoutMs = max(_rxMinTimeoutMs, timeoutUs/1000)`, with `_rxMinTimeoutMs = long(2*1000*buflen/rate)` (hpp:353-357). With timeout 0 the call blocks up to about 2 buffers: 7 ms at 1083333 S/s, 30 ms at 270833 S/s (buflen 4096). It is **not** a non-blocking poll.
  - If rate > 2000*buflen (8.192 MS/s for 4096), `_rxMinTimeoutMs` truncates to 0 and `bladerf_sync_rx(timeout 0)` means **infinite** (libbladeRF.h:2798-2799).
- **BladeRF-10** writeStream (Streaming.cpp:411-541):
  - It clips to buflen and returns the clipped count.
  - CF32 becomes `int16_t(x*2048)` without saturation (:477), so 1.0 gives 2048, outside SC16Q11's ±2047 [inferred].
  - The timeout is timeoutUs/1000 ms (:506), so libsdr's 1 s gives 1000 ms. A timeout <1000 µs gives 0, which libbladeRF treats as infinite (libbladeRF.h:2760-2761).
  - Samples reach the FPGA only when a full buflen buffer is filled, or at BURST_END (libbladeRF.h:2737-2739 and 2365-2371). That adds TX latency of up to 1 buffer.
- **BladeRF-11** TX timing:
  - The first write starts a burst: `TX_BURST_START`, with `md.timestamp` from HAS_TIME, else `TX_NOW` (:442-459).
  - Later writes inside the burst with HAS_TIME use `TX_UPDATE_TIMESTAMP`: libbladeRF zero-pads up to that tick (:431-439; libbladeRF.h:2396-2414). HAS_TIME is honoured.
  - END_BURST maps to `TX_BURST_END` (:462-465), but it is **silently dropped when numElems > buflen** (:420), because the buffer is clipped.
  - Without END_BURST the burst never ends (`_inTxBurst` stays true, :517). That suits libsdr (HAS_TIME on every write).
  - A timestamp in the past returns TIME_ERROR (:508).
- **BladeRF-12** readStreamStatus (Streaming.cpp:543-587): RX returns NOT_SUPPORTED. TX reports only the driver's own queue:
  - UNDERFLOW, if `bladerf_sync_tx` set `md.status` UNDERRUN (:520-527). libbladeRF.h lists UNDERRUN as a possible `status` flag (:2470-2476), but only `actual_count` is documented as unused by `sync_tx` (:2489). Whether `sync_tx` ever sets UNDERRUN is "?" (libbladeRF source is not in the tree).
  - An emulated END_BURST event, released only once `getHardwareTime()` passes the burst end (:562-566). Each poll does a USB timestamp read.
  - With timeout 0 it sleeps `min(1000, ≤0)` µs, then returns TIMEOUT when the queue is empty or the event is not yet due (:569-575).
- **BladeRF-13** listFrequencies = {"RF"} only (Settings.cpp:608-611). grep shows no overall `setFrequency(dir,ch,double,args)` in bladeRF_SoapySDR.hpp (only the named one, :189), so the default Dev.cpp:360-398 applies.
  - The tune args `saveQuickTune`, `reuseQuickTune` and `timestamp` reach the named setter through the default (Settings.cpp:529-576). `timestamp` is passed as **raw ticks**, without ns conversion, to `bladerf_schedule_retune` (:573, :648). This is bladeRF2 only; on bladeRF1 it throws (:532-536, :559-563).
  - OFFSET: see C.
- **BladeRF-14** grep shows no overall `getFrequency(dir,ch)` in the hpp, so the default (Dev.cpp:405) sums the components = RF only. RF reads `bladerf_get_frequency` from libbladeRF (Settings.cpp:598-605), not a cached value.
- **BladeRF-15** `setFrequency("RF")` rounds to integer Hz and calls `bladerf_set_frequency` (Settings.cpp:583-591). It throws on error (e.g. out of range).
- **BladeRF-16** Settings.cpp:516, 595, 615: `setFrequency("BB")` returns without doing anything ("for compatibility"), `getFrequency("BB")` = 0, and `getFrequencyRange("BB")` = [0,0]. "BB" is not listed, so the composite never uses it.
  - Any other name (e.g. "CORR") throws "unknown name" (:517, :596, :616).
- **BladeRF-17** grep shows no overall `getFrequencyRange(dir,ch)` in the hpp, so the default Dev.cpp:429 returns the RF range = `bladerf_get_frequency_range` (Settings.cpp:613-626).
- **BladeRF-18** setSampleRate (Settings.cpp:661-694) builds a `bladerf_rational_rate` with `num = uint64_t(rate - integer) * den` (:666). The cast truncates the fraction (<1) to 0 **before** multiplying, so `num` is always 0 and the fractional part is lost.
  - It calls `bladerf_set_rational_sample_rate` and throws on error.
  - It then **reads back** with `bladerf_get_rational_sample_rate` (:696-707) and stashes the result as `_rx/_txSampRate`.
  - getSampleRate is a real library readback, including any rational fraction libbladeRF reports.
- **BladeRF-19** Side effect: every setSampleRate reads `getHardwareTime()` (:669) and then calls `setHardwareTime(timeNow)` (:691). That **resets the FPGA timestamp counters** with the GPIO toggle (:932-934) and re-bases `_timeNsOffset`. Calling it while streaming makes the timestamps jump/restart [inferred].
- **BladeRF-20** getSampleRateRange (Settings.cpp:709-727) takes libbladeRF's overall range and splits it into 3 artificial sub-ranges: [min, max/4] with step max/16, [max/4, max/2] with step max/8, and [max/2, max] with step max/4 ("suggested by gr-osmosdr" authors).
  - listSampleRates (:729-741) enumerates those coarse grids. The GSM rates are not in the list. The hardware actually accepts any integer Hz in range.
- **BladeRF-21** setBandwidth (Settings.cpp:747-764): a request above the range maximum sets `BLADERF_LPF_BYPASSED` and returns (return code unchecked). Otherwise it sets LPF normal + `bladerf_set_bandwidth` (rounded to integer, throws on error).
  - listBandwidths (:790-806): for 2-channel boards (bladeRF2) it returns {min, max} of the range. For bladeRF1 it returns a hard-coded list of 16 values (1.5-28 MHz).
- **BladeRF-22** Overall setGain is `bladerf_set_gain` on the libbladeRF overall gain, rounded to integer dB (:442-450). getGainRange is the libbladeRF overall range (:486-496), not the Soapy summed range.
- **BladeRF-23** hasGainMode (Settings.cpp:351-380): TX returns false. RX **probes by actually switching** to AUTOMATIC and restoring the mode (a hardware side effect).
  - setGainMode (:382-411): TX is silently ignored. A failure of manual mode is not thrown (:387); only the result is logged.
- **BladeRF-24** setAntenna returns without doing anything ("nothing to set", Settings.cpp:213-216). listAntennas/getAntenna return the constant "RX" or "TX" (:208-221). bladeRF2's `bladerf_set_rf_port` (libbladeRF.h:4026) is not used.
- **BladeRF-25** listClockSources = {internal} on bladeRF1, {internal, ref_in} on bladeRF2 (Settings.cpp:857-863).
  - setClockSource on bladeRF1 does nothing (:867). On bladeRF2 any string other than "ref_in" means PLL off/internal, without error (:869).
  - getClockSource on bladeRF2 reads `bladerf_get_pll_enable`. On bladeRF1 it is the constant "internal" (:879-894).
- **BladeRF-26** getHardwareTime reads `bladerf_get_timestamp(BLADERF_RX)` (a real USB read) and converts it with `_rxSampRate + _timeNsOffset` (Settings.cpp:907-920).
  - setHardwareTime **cannot set an arbitrary time**: it resets the counters to 0 with the GPIO toggle and stores timeNs as an offset (:922-943).
  - A non-empty `what` goes to the default (Dev.cpp:648, CMD only).
- **BladeRF-27** grep finds no `FrequencyCorrection` or `DCOffsetMode` in bladeRF_SoapySDR.hpp. hasFrequencyCorrection = false (no "CORR" component, Dev.cpp:241-246) and setFrequencyCorrection does nothing. hasDCOffsetMode = false and setDCOffsetMode does nothing.
  - The VCTCXO trim is reachable only as setting `trim_dac` (clone only, see G).
- **BladeRF-28** setDCOffset/getDCOffset: ×2048 into `BLADERF_CORR_DCOFF_I/Q`, clipped only at >1.0 (Settings.cpp:232-285). hasDCOffset is true.
  - setIQBalance maps **real→`CORR_GAIN`×4096 and imag→`CORR_PHASE`×4096** (:292-321). libbladeRF defines GAIN as a correction in [-1,1] (0 = none) and PHASE as ±10° (libbladeRF.h:1978-1988). A Soapy "identity" balance (1+0j) therefore sets the **maximum** gain correction (+1.0), not "no correction". This is a semantic mismatch.

##### C. LO offset facts
1. listFrequencies = ["RF"] (Hz) only (Settings.cpp:608-611). "BB" is accepted by the named setter/getter as a do-nothing / 0 (:516, :595) but is not listed. No CORR.
2. No override of overall `setFrequency(dir,ch,f,args)` (the hpp has only the named one, :189). "OFFSET" is not read by the driver; the default Dev.cpp:360-398 handles it.
3. The remainder has **no component to go to**, so it is simply lost. With OFFSET=-1e6:
   - RF is tuned to f-1e6 (Dev.cpp:374, 389).
   - remainder = f-1e6 - getFrequency(RF) ≈ 0, and the offset is subtracted, giving -(-1e6) = +1e6 (:393, :396). The loop then ends.
   - Result: no error, and the LO sits 1 MHz below f, so the wanted signal appears at +1 MHz in baseband (DC spur avoided, no digital shift).
   - getFrequency (overall) returns f-1e6, so a getter-verifying caller **does** see the 1 MHz mismatch.
4. getFrequency(RF) calls `bladerf_get_frequency` (a library/hardware value, Settings.cpp:598-605). getFrequency(BB) is a constant 0.

##### D. Rates
- The driver range is libbladeRF's `get_sample_rate_range`, cut into 3 coarse step grids (BladeRF-20). The real setter accepts any integer Hz. The fraction is truncated by the bug at Settings.cpp:666, so **1083333.33 → 1083333 Hz** and **270833.33 → 270833 Hz** (−0.31 ppm and −1.23 ppm, i.e. 0.33 Hz low). getSampleRate shows the exact achieved rational, so a verify-by-getter caller sees 1083333 (or the rational libbladeRF achieves), not 1083333.33.
- bladeRF1 (LMS6002D, Si5338 clock): min 80 kHz (/usr/include/bladeRF1.h:47), recommended max 40 MS/s (:54). The Si5338 multisynth produces rationals of the 38.4 MHz ref, so 1083333 is achievable exactly [known]. A caller that passes `bladerf_rational_rate{1083333,1,3}` natively would get 13e6/12 exactly [known/inferred]. RX and TX use separate Si5338 outputs, so the rates can differ [known].
- bladeRF2 (AD9361): the BBPLL/dividers give integer-Hz rates near the request [known]. The minimum without the AD9361 FIR decimation is ~520.834 kS/s. libbladeRF switches the RX FIR to dec4 / TX FIR to int4 by itself below ~521 kS/s (setting description Settings.cpp:56-57, :1690, :1702), so **270833 is reachable only with a libbladeRF that does this** (a recent 2.x [known]). 1083333 is reachable directly. RX and TX on the AD9361 share the BBPLL/ADC clock chain, so setting one rate can change the other [known]. The cached `_rx/_txSampRate` used for the timestamp↔ns conversion then goes stale [inferred].
- Every setSampleRate resets the timestamp counters (BladeRF-19).

##### E. Frequency range
- The overall range = RF = `bladerf_get_frequency_range` (BladeRF-17). bladeRF1: 237.5 MHz–3.8 GHz (bladeRF1.h:84, :90); with an XB-200 attached, down to 0 (bladeRF1.h:78; rated ~50-60 MHz [known]). The driver's reported range does not change with the `xb200` setting [inferred].
- bladeRF2 (AD9361): ~47 MHz/70 MHz – 6 GHz (TX/RX) [known]. There are no gaps reported by the driver. LMS6002D/AD9361 band switching is internal to libbladeRF (`bladerf_select_band`, libbladeRF.h:1244-1259) [known].

##### F. Interface
- USB 3.0 SuperSpeed through the Cypress FX3; USB 2.0 fallback works at reduced rate (~8-10 MS/s practical) [known]. libbladeRF backends: libusb / cyusb (`backend` arg, Registration.cpp:33).
- SC16Q11 = 4 bytes/sample on the wire; the practical max is 40 MS/s (bladeRF1) and 61.44 MS/s on bladeRF2 1ch, 2ch ~2×30.72 MS/s [known]. 8-bit SC8_Q7 formats exist in libbladeRF (libbladeRF.h:2260, 2301) but are **not** exposed.
- getStreamFormats = CS16, CF32 (Streaming.cpp:34-37). Native = CS16, fullScale 2048 (:39-43).
- MTU = buflen samples (default 4096). Channels: `bladerf_get_channel_count` (Settings.cpp:194-197): 1 RX/1 TX on bladeRF1, 2/2 on bladeRF2 (MIMO via a 2-channel stream, meta off). getFullDuplex is always true (:199-202).

##### G. Capabilities
- Sensors:
  - Global "RFIC_TEMP" (bladeRF2 only, °C, `bladerf_get_rfic_temperature`) (Settings.cpp:949-986).
  - Per-channel RX "PRE_RSSI" and "SYM_RSSI" (bladeRF2 only, `bladerf_get_rfic_rssi`) (:988-1037).
  - bladeRF1 has **no** sensors. There is no lo_locked/ref_locked sensor.
- Registers: "LMS" (bladeRF1, `bladerf_lms_read/write`) and "RFIC" (bladeRF2, AD9361 SPI) (:1042-1098).
- GPIO: banks "CONFIG" (FPGA config GPIO; also holds the timestamp-enable bit) and "EXPANSION" (with masked writes) (:1722-1818).
- Master clock: bladeRF2 only. `setMasterClockRate` = `bladerf_set_pll_refclk` (the ref-in PLL reference frequency), not a sample clock (:812-855). bladeRF1 ignores it silently and reports 0.
- Settings (getSettingInfo :1104-1279; writeSetting :1348-1716):
  - `xb200` (bladeRF1): attach the XB-200 + filterbank. Invalid values are only logged (:1453-1458).
  - `sampling_mode` (bladeRF1): internal / external (direct sampling J60/J61). Invalid values are only logged.
  - `loopback`: modes from libbladeRF. An unsupported value is only logged.
  - `reset`, `erase_stored_fpga`, `flash_firmware`, `flash_fpga`, `jump_to_bootloader`, `load_fpga`: destructive operations, also triggerable from device args (BladeRF-1).
  - `biastee_tx` / `biastee_rx` (`bladerf_set_bias_tee`; on bladeRF1 the call fails and throws [inferred]). readSetting for both always returns "false" (:1309-1312), a **fake readback**.
  - `trim_dac` (clone only): VCTCXO DAC, read and write.
  - `rx_fir` / `tx_fir` (clone only): AD9361 FIR, advertised on every board. On bladeRF1 the libbladeRF call fails and throws [inferred].
  - readSetting of unknown keys warns and returns "" (:1344-1345). writeSetting of unknown keys throws (:1714).
- Time source: the FPGA sample counters only. No PPS/GPS in the wrapper.

##### H. libbladeRF vs SoapyBladeRF
| Feature | libbladeRF (/usr/include/libbladeRF.h, bladeRF1.h, bladeRF2.h) | Wrapper |
|---|---|---|
| Rate precision | `bladerf_set_rational_sample_rate` exact rationals (:1086-1091) | fraction truncated to 0 (Settings.cpp:666) → integer Hz only |
| Sync buffers | num_buffers / buffer_size / num_transfers / stream_timeout (:2723-2729); `bladerf_set_stream_timeout` (:3075) | buffers / buflen / transfers exposed; timeout fixed 1000 ms (Streaming.cpp:152) |
| TX latency | `TX_BURST_END` flushes, `TX_UPDATE_TIMESTAMP` gap fill (:2384, :2414) | used; END_BURST dropped if write > buflen (Streaming.cpp:420) |
| Timestamps | `bladerf_get_timestamp` per direction (:2649); separate RX/TX counters | RX counter only for getHardwareTime; set = reset to 0 + offset |
| Retune | `bladerf_get_quick_tune` / `bladerf_schedule_retune` at timestamp (:1887, :1930) | via tune args saveQuickTune/reuseQuickTune/timestamp (raw ticks), bladeRF2 only |
| Tuning mode | `bladerf_set_tuning_mode` HOST/FPGA (:3593-3629) | not exposed |
| 8-bit / oversample | `BLADERF_FORMAT_SC8_Q7(_META)` (:2260, :2301), `BLADERF_FEATURE_OVERSAMPLE` 122.88 MS/s (:4082) | not exposed (CS16/CF32 only) |
| Gain modes | `bladerf_get_gain_modes` (:916): default / mgc / fast / slow / hybrid AGC | only auto/manual boolean |
| Calibration | bladeRF1 `bladerf_calibrate_dc` (bladeRF1.h:1271), `bladerf_lms_set_dc_cals` (:1539); cal images (libbladeRF.h:3397) | only raw DC/IQ correction values; no auto-cal call |
| Ref clock | bladeRF1 SMB clock in/out (bladeRF1.h:550-637), VCTCXO tamer (libbladeRF.h:3497-3523), trim DAC (:3559) | trim DAC only (clone); no tamer / SMB |
| RF port / mux | `bladerf_set_rf_port` (:4026), `bladerf_set_rx_mux` counters / loopback (:1785) | not exposed (antenna is a do-nothing) |

##### I. Variants
| variant | chip | freq range | max rate | interface | support |
|---|---|---|---|---|---|
| bladeRF x40 / x115 (bladeRF1; FPGA size reported as `fpga_size`, Settings.cpp:168-172) | LMS6002D + Si5338 | 237.5 MHz–3.8 GHz (bladeRF1.h:84-90); +XB-200 to ~0 | 40 MS/s (bladeRF1.h:54), 1x1 | USB3 (FX3) | stock module |
| bladeRF 2.0 micro xA4 / xA5 / xA9 (bladeRF2) | AD9361 | ~47/70 MHz–6 GHz [known] | 61.44 MS/s (122.88 with 8-bit oversample, native only) [known], 2x2 | USB3 | stock module; FIR / trim settings need ≥0.4.3 / 0.4.4 |
- Board checks in code: `_isBladeRF1/_isBladeRF2` from the board-name strings (Settings.cpp:131-132).
  - bladeRF1-only: xb200 and sampling_mode (:1132, :1146), LMS registers (:1045).
  - bladeRF2-only: quick tune (:532, :559), pll refclk/clock "ref_in" (:814, :827, :843, :861, :867, :881), sensors (:952, :991-992), RFIC registers (:1046).
  - listBandwidths branches on channel count (:794).
  - No FPGA/firmware version gating in the wrapper. libbladeRF returns `BLADERF_ERR_UPDATE_FPGA/FW` (hpp:323-324) and the driver maps it to an exception [known: an FPGA image matching the size (40/115 or A4/A5/A9) must be loaded or autoloaded].
- What breaks for a generic caller:
  - fractional rates are truncated;
  - OFFSET mistunes silently (no BB);
  - readStream timeout 0 blocks (or is infinite at high rates);
  - setSampleRate resets the HW time;
  - TX END_BURST is lost if the write is > buflen;
  - setIQBalance(1+0j) is not identity;
  - biastee readback is fake;
  - device args can flash or reset the device.

---------------------------------------------------------------------------------------------------
#### 2. SoapyXTRX (DRV id XTRX)

##### A. CELLS
```cells SoapyXTRX
make|Y|XTRX-1
unmake|D|XTRX-1
enumerate|Y|XTRX-1
getDriverKey|P|XTRX-2
getHardwareKey|P|XTRX-2
getHardwareInfo|I|XTRX-2
getNumChannels|P|XTRX-2
getStreamArgsInfo|P|XTRX-3
setupStream|P|XTRX-3
getStreamMTU|P|XTRX-4
activateStream|P|XTRX-5
deactivateStream|Y|XTRX-5
closeStream|I|XTRX-5
readStream|P|XTRX-6
readStream.HAS_TIME|P|XTRX-7
readStream.timeout0|I|XTRX-6
writeStream|P|XTRX-8
writeStream.HAS_TIME|P|XTRX-9
writeStream.END_BURST|I|XTRX-9
readStreamStatus|I|XTRX-10
setFrequency.overall|D|XTRX-11
setFrequency.OFFSET|D|XTRX-11
getFrequency|D|XTRX-12
listFrequencies|Y|XTRX-11
getFrequencyComponent.RF|P|XTRX-13
getFrequencyComponent.BB|P|XTRX-12,XTRX-14
getFrequencyComponent.CORR|T|XTRX-15
getFrequencyRange|Y|XTRX-16
setSampleRate|P|XTRX-17
getSampleRate|P|XTRX-17
listSampleRates|P|XTRX-18
getSampleRateRange|P|XTRX-18
setBandwidth|P|XTRX-19
getBandwidth|P|XTRX-19
listBandwidths|D|XTRX-19
getBandwidthRange|Y|
setGain|P|XTRX-20
getGain|D|XTRX-20
listGains|Y|
getGainRange|P|XTRX-20
getGainElementRange|Y|XTRX-21
hasGainMode|D|XTRX-22
setGainMode|D|XTRX-22
setAntenna|P|XTRX-23
getAntenna|P|XTRX-23
listAntennas|Y|XTRX-23
listClockSources|P|XTRX-24
setClockSource|P|XTRX-24
getClockSource|P|XTRX-24
hasHardwareTime|P|XTRX-25
getHardwareTime|I|XTRX-25
setHardwareTime|I|XTRX-25
hasFrequencyCorrection|D|XTRX-22
setFrequencyCorrection|D|XTRX-22
hasDCOffsetMode|Y|XTRX-26
setDCOffsetMode|I|XTRX-26
setDCOffset|I|XTRX-26
hasIQBalance|Y|XTRX-26
setIQBalance|I|XTRX-26
```

##### B. Footnotes
- **XTRX-1** Enumerate (Registration.cpp:5-31) uses `xtrx_discovery` and returns `driver=xtrx`, `dev=<uniqname>`, `media=<proto>` and a label with the bus speed.
  - make (:33-36, SoapyXTRX.cpp:52-82) reads the args `dev`, `loglevel`, `refclk`, `extclk` (`xtrx_set_ref_clk`, return unchecked). The handle is shared per `dev` string (`XTRXHandle::get`, :24-35).
  - No unmake is registered (:38), so the default delete applies. The handle closes when the last user goes away (:47-50).
- **XTRX-2** getDriverKey = "xtrxsoapy" (≠ the registry/enumerate key "xtrx") (SoapyXTRX.cpp:91-94). getHardwareKey = the constant "xtrxdev" (:96-99). getHardwareInfo returns an **empty** map (:101-105). getNumChannels is the constant 2 in both directions (:110-113), whatever board or multi-device string.
- **XTRX-3** getStreamArgsInfo advertises `floatScale` (default 1.0) and `linkFormat` (CS16; RX also CS8) (SoapyXTRX.cpp:946-984). setupStream also reads the **unadvertised** `syncRxTxStreamsAct` (true/false) (:1076-1086).
  - `linkFormat` is honoured only for CF32. CS16 host forces WF_16 and CS8 forces WF_8 (:1047-1062). CS12 is accepted as a linkFormat (:1037) but is not advertised.
  - Formats: CF32, CS16; CS8 for RX only (:924-934).
  - setupStream calls `xtrx_stop(dir)` (:1016, :1026) and **forces the antenna to RX_AUTO / TX_AUTO for all channels** (:1014, :1024, :1112). That undoes an earlier setAntenna while getAntenna still echoes the old cache.
  - The "already allocated" check constructs a `runtime_error` but never throws it (:1008-1010, :1018-1020).
  - Channel 1 alone = SISO with `SWAP_AB` (:1093-1095).
- **XTRX-4** getStreamMTU is the constant 4096 (SoapyXTRX.cpp:1133-1139). The real TX packet (DMA buffer) is `paketsize << tx_host_inter`, which is 8192 wire samples when paketsize=0 (xtrx.c:1137-1141, `MAX_TX_MSPS` 8192 at :939). RX packet size = numElems from activateStream (0 means the libxtrx default).
- **XTRX-5** activateStream (SoapyXTRX.cpp:1141-1225):
  - numElems > 32767 throws. numElems becomes `paketsize` (uint16).
  - RX: if no rate is set, it silently sets RX 2.1 MS/s (:1165-1168). HAS_TIME sets `rx_stream_start` ticks, else 32768 (:1170-1174), so the RX counter starts at 32768.
  - TX: no rate set throws (:1182-1183). HAS_TIME seeds the internal TX tick counter, else 32768 (:1189-1193).
  - The `xtrx_run_ex` error maps to NOT_SUPPORTED (:1224).
  - deactivateStream: `xtrx_stop(dir)`; STREAM_ERROR if not active (:1227-1256).
  - closeStream does nothing (:1126-1131).
- **XTRX-6** readStream (SoapyXTRX.cpp:1261-1291):
  - **timeoutUs is ignored** (:1270).
  - `rex.timeout` is left **uninitialised** and the flags are only `RCVEX_DONT_INSER_ZEROS` (:1276-1280). Neither `RCVEX_DONT_WAIT` nor `RCVEX_TIMOUT` is set (xtrx_api.h:518, :528), so `xtrx_recv_sync_ex` waits for DMA buffers until the request is filled or the low-level timeout fires (xtrx.c:1633-1643).
  - Timeout 0 is **not honoured**: the call blocks.
  - Every error (timeout, -EPIPE, -EINTR...) returns TIMEOUT (:1290). Unknown low-level errors `abort()` the process (xtrx.c:1663-1665).
  - Overflow (`RCVEX_EVENT_OVERFLOW`, `out_events`) is **never reported**. libxtrx resumes by itself (xtrx.c:1645-1655).
  - With DONT_INSER_ZEROS a gap fast-forwards the counter. A gap in the middle of a request returns a short count (xtrx.c:1723-1738).
- **XTRX-7** `flags |= HAS_TIME` (not cleared first). `timeNs = ticksToTimeNs(out_first_sample, _actual_rx_rate)` (:1287-1288). `out_first_sample` is the RX sample counter since the stream start, beginning at 32768 (xtrx.c:1040, 1681). It is the actual sample position (gaps are reflected), but it is **not comparable to getHardwareTime** (always 0), and the rate used is the computed rate (XTRX-17).
- **XTRX-8** writeStream (SoapyXTRX.cpp:1293-1329):
  - It always returns `numElems` on success. `out_samples` is not checked.
  - `nfo.flags=0` (:1316), so `XTRX_TX_TIMEOUT` is not set and `timeout_ms = ~0` (**infinite**, xtrx.c:1375). The 1 s timeout is ignored.
  - With the "late" detection in libxtrx (cur_late > 8 buffers, or the skip window), the buffer is **discarded** and libxtrx returns 0 with `XTRX_TX_DISCARDED_TO`. The wrapper reports success (xtrx.c:1404-1423 vs SoapyXTRX.cpp:1328).
  - DMA getfree errors other than EIO/EBUSY/ETIMEDOUT `abort()` (xtrx.c:1385-1388).
  - Errors return TIMEOUT.
  - `XTRX_TX_DONT_BUFFER` is not set, so samples sit in the host DMA buffer until a full packet (8192 wire samples; 4096 user samples with ×2 host interpolation) is collected (xtrx.c:1551-1557). That adds latency.
- **XTRX-9** TX is always timestamped: HAS_TIME uses timeNs→ticks at the computed TX rate, else the internal counter (:1308-1309).
  - The counter increment test is `if (~(flags & HAS_TIME))`, which is always true (:1324-1326), so the internal counter also advances on timed writes (harmless when the caller always uses HAS_TIME).
  - A DMA buffer is posted with the `ts` of the call that **completes** it (`cur_wts` from `info->ts`, xtrx.c:1370, 1556). With writes that are not packet-aligned, the carried-over samples get the later call's timestamp [inferred: TX timing error unless each write = 1 packet].
  - END_BURST is never read and there is no burst concept.
- **XTRX-10** readStreamStatus always returns TIMEOUT (SoapyXTRX.cpp:1331-1345), so it never reports underflow, late or burst-ack.
- **XTRX-11** listFrequencies = ["RF","BB"] (SoapyXTRX.cpp:462-468). grep shows no overall `setFrequency(dir,ch,double,args)` in SoapyXTRX.h (only the named one, :168), so the default Dev.cpp:360-398 applies. The named setter ignores args (:400).
- **XTRX-12** grep shows no overall `getFrequency(dir,ch)` in SoapyXTRX.h, so the default (Dev.cpp:405) returns RF + BB. getFrequency(BB) returns `_actual_bb_*`, which libxtrx fills with **`rel_freq` = freq / ADC-clock, a dimensionless fraction (−0.5…0.5), not Hz** (xtrx_fe_nlms7.c:1116, 1139, 1167-1168). The overall getter is therefore wrong by ≈ −BB.
- **XTRX-13** setFrequency(RF) **silently clamps** to 30e6…3.8e9 (SoapyXTRX.cpp:409-411). It uses `xtrx_tune` RX_FDD or TX_FDD on **all channels** (xtrx.c:736-740). The frontend tunes `(unsigned)freq` and reports `res_freq = freq` (the request, "TODO") as actual (xtrx_fe_nlms7.c:1336-1344). getFrequency(RF) is that cached echo (SoapyXTRX.cpp:442-449). freq 0 disables the synthesizer (xtrx_fe_nlms7.c:1322-1327).
- **XTRX-14** setFrequency(BB) uses `xtrx_tune_ex(BB_RX/BB_TX, chan)` (SoapyXTRX.cpp:423-434). The NCO value = freq / (cgen_clk / {rx,tx}cgen_div) × 2^32, i.e. relative to the **ADC/DAC clock** (the cgen/4 clock for RX), not the sample rate. Beyond ±0.5 it returns -EINVAL and the wrapper throws (xtrx_fe_nlms7.c:1115-1123, 1138-1146).
  - The value is stored and written to hardware only if the stream is running (:1130-1136, 1153-1159). Otherwise it is applied at stream start (dd_configure :953-956, 1004-1007).
  - **Before any setSampleRate**, `cgen_clk = rxcgen_div = 0` (memset, xtrx_fe_nlms7.c:278), so rel = NaN. The range check passes, the NCO word is undefined, and actual = NaN with no error [inferred]. libsdr sets the rate before the frequency (soapy.c:513 before :559), so it is not affected.
  - The stored word is a ratio, so a later rate change that changes CGEN moves the NCO in Hz [inferred]. For RX=TX=1083333 CGEN stays 138.67 MHz in both steps [inferred from :491-521].
  - NCO sign convention (cmix) is "?" (the lms7 library is not read).
- **XTRX-15** "CORR" is not listed. setFrequency/getFrequency with any name other than RF/BB throws (SoapyXTRX.cpp:435, :459).
- **XTRX-16** The overall getFrequencyRange is overridden: a constant [30e6, 3.8e9] (SoapyXTRX.cpp:490-495). RF is the same constant. BB = ±`XTRX_LMS7_DATA_RATE`/2 = ±ADC (or DAC) clock/2 (:478-486; xtrx_fe_nlms7.c:1439-1447), or [0,0] on error.
- **XTRX-17** setSampleRate (SoapyXTRX.cpp:501-532): RX and TX are set **together**, with `xtrx_set_samplerate(cgen=0, _tmp_rx, _tmp_tx, flags 0)`.
  - The first RX call passes tx=0 (TX disabled in the computation).
  - A request within 10 Hz of the current actual returns early and does nothing (:508-509, :514-515).
  - With flags 0 (no `XTRX_SAMPLERATE_FORCE_UPDATE`) it fails with -EPERM while any stream runs (xtrx_fe_nlms7.c:557-560), so the wrapper throws.
  - The actual rate = `cgen_rate/div/4/host_div` (:606, :625), where `actualmaster` is the **requested** CGEN, not a PLL readback ("TODO FIXME", :586-587). CGEN is derived from the request (×2·4, doubled until decimation hits 32, :502-521), so the result echoes the request exactly.
  - getSampleRate returns these cached computed values (SoapyXTRX.cpp:534-548).
- **XTRX-18** getSampleRateRange: RX [0.2e6, 56.25e6], TX [2.1e6, 56.25e6], plus [61.4375e6, 80e6] (SoapyXTRX.cpp:550-563). listSampleRates = integer MHz 2…56 (:565-573), which contains no GSM rate.
  - Real limits: decimation/interpolation must be a power of 2 up to 32 (xtrx_fe_nlms7.c:230-246, 530-544).
  - TX below 2.1 MS/s gets ×2 host interpolation when the FPGA TX port uses MMCM (`tx_gen`, from HWID) (:470-483). More than ×2 returns -EINVAL. So **TX 1083333 is accepted (via ×2 host interp)** although it is below the advertised range, and **TX 270833 is refused on tx_gen boards** (needs ×8) [inferred from the code path; HWID-dependent].
- **XTRX-19** setBandwidth: bw==0 is silently ignored (SoapyXTRX.cpp:580). The `xtrx_tune_*_bandwidth` return is **not checked** (:588, :592). "actual" = the request (xtrx_fe_nlms7.c:1207-1209, 1214-1216), so getBandwidth is an echo of the cached request (:598-613). grep shows no listBandwidths in SoapyXTRX.h, so the default returns empty (Dev.cpp:555-558).
- **XTRX-20** Overall setGain RX (SoapyXTRX.cpp:285-298) puts the **whole value into LNA** with `xtrx_set_gain(LNA)`. The frontend clamps it to 0..30 (xtrx_fe_nlms7.c:1255). The return code and the actual value are discarded (into a local variable, :293-294), so the LNA cache is **not updated**.
  - The overall RX range is (-12, 61) (:362-370), inconsistent with an LNA-only setter.
  - Overall TX uses the default composite over {PAD} (range (0,52), Dev.cpp:292-316, 345).
  - grep shows no overall `getGain(dir,ch)` in SoapyXTRX.h, so the default sums the cached element values (Dev.cpp:323) and goes **stale** after an overall RX setGain.
  - Element setGain ignores the `xtrx_set_gain` return code (:308-327).
  - **TIA makes no hardware call**: the frontend just echoes it (xtrx_fe_nlms7.c:1259-1261).
  - PAD > 0 is clamped to 0 (:1272-1273).
- **XTRX-21** Static element ranges: LNA 0..30, TIA 0..12, PGA -12..19, PAD -52..0 (SoapyXTRX.cpp:372-380). The name "LB" is accepted as LNA for set/get (:306, :339).
- **XTRX-22** grep finds no `GainMode` or `FrequencyCorrection` in SoapyXTRX.h, so the defaults apply: hasGainMode false, setGainMode a no-op, hasFrequencyCorrection false (no CORR), setFrequencyCorrection a no-op.
  - The VCTCXO DAC (`XTRX_VCTCXO_DAC_VAL`, xtrx_api.h:579) is not exposed.
- **XTRX-23** setAntenna sets the antenna for **both channels** (`xtrx_set_antenna` = CH_ALL, xtrx.c:841-844), regardless of the channel argument (SoapyXTRX.cpp:140-172). It accepts the aliases RXH/RXL/RXW, B1/B2/BAND1/BAND2 and AUTO (AUTO is not listed). getAntenna echoes a cache (:174-199) that setupStream invalidates (XTRX-3). listAntennas: RX LNAH/LNAL/LNAW, TX TXH/TXW (:123-138).
- **XTRX-24** listClockSources = "internal", "**extrernal**" (misspelled), "ext+pps" (SoapyXTRX.cpp:665-668). setClockSource ignores any other string, **including "external"**, silently (:679-680). The `xtrx_set_ref_clk` return is unchecked (:682). getClockSource echoes the cache (:685-694). setMasterClockRate does nothing, getMasterClockRate = 0 (:636-655).
- **XTRX-25** hasHardwareTime("") returns true (:700-705), but getHardwareTime returns **0** (:707-717) and setHardwareTime("") **does nothing** (:719-728). Non-empty `what` throws.
- **XTRX-26** hasDCOffsetMode is true for RX (:205-208), but setDCOffsetMode does nothing (the code is commented out, :210-216) and getDCOffsetMode = false. hasDCOffset is true for TX, but setDCOffset does nothing (:233-239) and getDCOffset = 0. hasIQBalance is true, but setIQBalance does nothing ("TODO", :254-257) and getIQBalance = 0.
  - Sensors: "clock_locked" and per-channel "lo_locked" always return "true", "lms7_temp" always returns "0.0" (:775-831). Only "board_temp" is real (`XTRX_BOARD_TEMP`/256).

##### C. LO offset facts
1. listFrequencies = ["RF" (Hz), "BB" (Hz on set; **a fraction of the ADC/DAC clock on get**)] (SoapyXTRX.cpp:462-468; xtrx_fe_nlms7.c:1168).
2. No override of overall setFrequency, so the default Dev.cpp:360-398 applies. The driver does not read "OFFSET" (the named setter ignores args, :400).
3. The remainder lands in "BB", the LMS7002M RxTSP/TxTSP NCO (a real DSP tuner, in Hz). With OFFSET=-1e6:
   - RF is tuned to f-1e6 (clamped to 30 MHz-3.8 GHz). getFrequency(RF) echoes f-1e6.
   - remainder = f-(f-1e6) = +1e6, so setFrequency(BB, +1e6) programs the NCO correctly in hardware. The NCO sign convention is "?".
   - Dev.cpp:393 then subtracts getFrequency(BB) = 1e6/ADCclk (e.g. 0.0288 at a 34.67 MHz ADC clock). That is harmless, because it is the last component.
   - The tune itself is right, but **overall getFrequency = f-1e6+0.0288 ≈ f-1e6**, so a getter-verifying caller sees a −1 MHz mismatch and may wrongly reject a correct tune.
   - The BB range is ±ADC/2 (±17 MHz at the GSM rates [inferred]), so ±1 MHz fits.
4. RF and BB getters are caches: RF = the requested value (xtrx_fe_nlms7.c:1338), BB = the fraction (:1168). Nothing reads the hardware.

##### D. Rates
- The reported ranges and list are static (XTRX-18). The real setter: CGEN = 8×rate (RX), doubled while decimation ≤32 for rates <2 MS/s (xtrx_fe_nlms7.c:502-521). Decimation/interpolation must be a power of 2 (1-32) (:234-246, 530-544). The actual = request echo (XTRX-17).
- **RX 1083333.33**: CGEN = 138.67 MHz, ADC 34.67 MHz, decim 32, so getSampleRate returns 1083333.33 exactly (echo). The real CGEN PLL error is unknown [inferred].
- **RX 270833.33**: CGEN 34.67 MHz, decim 32, so the result is exact (echo) [inferred].
- **TX 1083333.33**: ×2 host interpolation (MIN_TX_RATE 2.1e6, xtrx_fe_nlms7.c:35, 470-483), accepted although below the advertised 2.1e6 minimum.
- **TX 270833.33**: needs ×8 host interpolation, which returns -EINVAL, so it is refused on `tx_gen` (MMCM) FPGA builds. On non-MMCM builds it may pass through the LMS interpolation (32) [inferred, HWID-dependent].
- TX and RX: computed jointly with one CGEN. The ratio sets dacdiv (`get_dacdiv`, :367-381), so different rates are possible only in power-of-2-compatible combinations [inferred]. Setting one direction re-runs the computation with the cached other rate. A rate change is refused (-EPERM, so the wrapper throws) while a stream runs.

##### E. Frequency range
- The driver reports a constant 30 MHz–3.8 GHz overall and RF (XTRX-16). Requests outside it are clamped silently (XTRX-13).
- LMS7002M covers ~100 kHz–3.8 GHz. XTRX is rated 30 MHz–3.8 GHz, and the RF switch/matching paths (H/L/W) are band-dependent [known].
- RX/TX each have one LO shared by channels A/B [known]. The wrapper tunes CH_ALL (xtrx.c:739).

##### F. Interface
- PCIe Gen2 x2 (mini-PCIe form factor), or USB3 through the USB3380 PCIe bridge adapter ("usb3380" device string, xtrx_api.h:117; media = `proto` in enumerate) [known: the USB3 variant is rate-limited].
- Max rate: the driver advertises up to 80 MS/s (SoapyXTRX.cpp:561). The LML high-drive mode is used above 40 MS/s (xtrx_fe_nlms7.c:633-635).
- Wire formats: 16, 12 or 8 bit (xtrx_api.h:287-291); TX 16-bit only (xtrx.c:994-998). getStreamFormats CF32 / CS16 / CS8 (RX).
- Native CS16 fullScale: RX 2048, TX 32768 (SoapyXTRX.cpp:936-944). TX float is scaled ×32767 (xtrx.c:1152) and RX by 1/2048 (:1092).
- MTU is reported as 4096 (XTRX-4). Channels: 2x2 MIMO (A/B), plus multi-board through the ';' device string (xtrx_api.h:107-124), which the wrapper does not account for. getFullDuplex is true (SoapyXTRX.cpp:115-118).

##### G. Capabilities
- Sensors: global "clock_locked" (constant "true"), "lms7_temp" (constant "0.0") and "board_temp" (real, `XTRX_BOARD_TEMP`/256). Per-channel "lo_locked" (constant "true") (SoapyXTRX.cpp:734-831). The fake lock sensors are **always true**.
- Registers, I2C and SPI all throw "FAIL" (:837-909). Settings: getSettingInfo is empty and writeSetting throws for every key (:852-885). No GPIO API in the wrapper.
- Time sources: none. "ext+pps" only selects `XTRX_CLKSRC_EXT_W1PPS_SYNC` for the reference (:677-678). GPS/PPS time (`xtrx_gtime_op`, xtrx_api.h:377-396) is not exposed.

##### H. libxtrx vs SoapyXTRX
| Feature | libxtrx (`libxtrx/xtrx_api.h`, `xtrx.c`) | Wrapper |
|---|---|---|
| RX timeout / non-blocking | `RCVEX_DONT_WAIT`, `RCVEX_TIMOUT` + `timeout` (xtrx_api.h:518, 528, 547) | not used; timeout field uninitialised |
| Overflow events | `out_events` OVERFLOW / FILLED_ZERO, `out_overrun_at` / `out_resumed_at` (:533-555) | ignored |
| TX timeout / latency | `XTRX_TX_TIMEOUT`, `XTRX_TX_DONT_BUFFER`, `XTRX_TX_NO_DISCARD`, `out_flags` DISCARDED_TO, `out_txlatets` (:479-504) | `flags=0`: infinite wait, full-packet buffering, silent discards |
| TX packet size | `paketsize` (:342) | from activateStream numElems (≤32767) |
| Rate | flags `FORCE_UPDATE` (runtime change), `AUTO_DECIM`, `FORCE_TX_INTR` / `FORCE_RX_DECIM`, explicit `cgen_rate` (:167-209) | `cgen=0`, `flags=0` (SoapyXTRX.cpp:522-524) |
| Tuning | `XTRX_TUNE_TX_AND_RX_TDD`, `XTRX_TUNE_EXT_FE`, per-channel `xtrx_tune_ex` (:220-236) | FDD only, CH_ALL; BB per channel |
| Antenna | per channel `xtrx_set_antenna_ex`, loopback, `RX_ADC_EXT` (:266-285) | CH_ALL only; forced AUTO at setupStream |
| Gain | `XTRX_RX_LB_GAIN` loopback (:259) | "LB" maps to LNA instead |
| Time | GPS/PPS gtime ops, `XTRX_RUN_GTIME`, `RCVEX_REPORT_GTIME` (:309, 377-396, 530); `XTRX_TX_TIME` (:589) | none (HW time 0) |
| Sensors / cal | `XTRX_LMS7_TEMP`, `XTRX_LMS7_RSSI`, `XTRX_IC_TEMP`, `XTRX_VCTCXO_DAC_VAL`, `XTRX_RFIC_CORR_DC_EN`, `XTRX_LMS7_XSP_DC_IQ`, RFIC regs (:560-605) | only board_temp; DC/IQ no-ops |
| Streams | `XTRX_RSP_NO_DC_CORR`, `SWAP_IQ`, test signals, digital loopback (:306-329) | not exposed |

##### I. Variants
| variant | chip | freq range | max rate | interface | support |
|---|---|---|---|---|---|
| Fairwaves XTRX CS (XC7A35T) [known] | LMS7002M | 30 MHz–3.8 GHz (driver clamp) | ~80 MS/s advertised (SoapyXTRX.cpp:561); 2x2 | mini-PCIe Gen2 x2 / USB3 via USB3380 | stock SoapyXTRX (libxtrx) |
| Fairwaves XTRX Pro (XC7A50T) [known] | LMS7002M (+ GPS/PPS) | same | same | same | stock SoapyXTRX; GPS time only native |
| Octo variants (octoRFX6 / octoCAL frontends) | LMS7002M + external FE | FE-dependent | — | multi-board | native fe=… (xtrx_fe.c:69-71); the Soapy wrapper is unaware |
| Lime XTRX (LimeSDR XTRX, 2023) [known] | LMS7002M (Artix-7, M.2/PCIe) | ~30 MHz–3.8 GHz [known] | ~120 MS/s [known] | PCIe (LiteX) | LimeSuiteNG driver ("lime"); **not** libxtrx [known] |
- Code-level variant checks: the FPGA port layout from HWID (`l1_pid` / `l2_pid`) decides the RX/TX port, the MMCM use and whether RX/TX exist (xtrx_fe_nlms7.c:397-449). These change the TX host interpolation path (:470) and so which TX rates work. The multi-board HWID must match (xtrx.c:683-697). The reference clock is auto-detected from {10, 19.2, 26, 30.72, 38.4, 40} MHz within 1% (xtrx.c:562, 591-623); an odd ref returns -ENOENT unless `refclk=` is given.
- What breaks for a generic caller:
  - OFFSET tunes correctly, but the getter reports ≈f+OFFSET (BB returned as a fraction), so verification fails;
  - readStream/writeStream timeouts are ignored (blocking / infinite);
  - no overflow/underflow/late reporting, and TX discards are reported as success;
  - HW time is always 0 although hasHardwareTime is true;
  - setClockSource("external") is silently ignored;
  - lock sensors are always true;
  - DC/IQ/TIA sets are silently ignored;
  - setSampleRate throws while streaming;
  - getSampleRate, getFrequency(RF) and getBandwidth echo the request;
  - the TX timestamp is wrong for writes that are not packet-aligned [inferred];
  - TX at 270833 S/s is refused.

### SoapyHackRF / SoapyRTLSDR / SoapyAirspy: driver behaviour (GROUP hackrf_rtl_airspy)

Sources (paths relative to soapy-src/ unless absolute). The cells describe the master clones:
SoapyHackRF 0b8d3f6 (0.3.6), SoapyRTLSDR 2085cbd (0.3.4 + #65/#85), SoapyAirspy 9a906ca (0.2.1).
Installed: hackrf 0.3.4, rtlsdr 0.3.3, airspy 0.2.0. The installed differences are footnotes HRF-V, RTL-V and ASP-V.
Native libs: /usr/include/libhackrf/hackrf.h (installed 2024.02.1). libhackrf source exists only as an upstream
**2026** copy, a local copy, which is newer than the installed lib (marked [2026src]).
librtlsdr: a local copy (osmocom 797f814 "Release 2.0.3"). Installed
lib = osmocom 2.0.3 OBS nightly 202611181800. The local OBS .dsc is 202611271800, a slightly different nightly [inferred: same code].
In this file, RTLLIB = a local copy
Device.cpp = SoapySDR-core/SoapySDR/lib/Device.cpp.

---------------------------------------------------------------------------------------------------
#### SoapyRTLSDR (DRV id RTL)

##### A. CELLS
```cells SoapyRTLSDR
make|Y|RTL-1
unmake|Y|
enumerate|Y|RTL-1
getDriverKey|Y|
getHardwareKey|Y|RTL-2
getHardwareInfo|P|RTL-2
getNumChannels|Y|RTL-3
getStreamArgsInfo|Y|RTL-4
setupStream|Y|RTL-4
getStreamMTU|Y|RTL-4
activateStream|P|RTL-5
deactivateStream|Y|
closeStream|Y|
readStream|Y|RTL-6
readStream.HAS_TIME|P|RTL-7,RTL-V
readStream.timeout0|Y|RTL-6
writeStream|D|RTL-3
writeStream.HAS_TIME|D|RTL-3
writeStream.END_BURST|D|RTL-3
readStreamStatus|D|RTL-3
setFrequency.overall|D|RTL-8
setFrequency.OFFSET|P|RTL-9
getFrequency|D|RTL-9
listFrequencies|Y|RTL-8
getFrequencyComponent.RF|Y|RTL-10
getFrequencyComponent.BB|I|RTL-10
getFrequencyComponent.CORR|Y|RTL-11
getFrequencyRange|D|RTL-12,RTL-V
setSampleRate|Y|RTL-13
getSampleRate|Y|RTL-13
listSampleRates|Y|RTL-13
getSampleRateRange|Y|RTL-13
setBandwidth|P|RTL-14
getBandwidth|P|RTL-14
listBandwidths|P|RTL-14
getBandwidthRange|P|RTL-14
setGain|D|RTL-15
getGain|D|RTL-15
listGains|Y|RTL-15
getGainRange|D|RTL-15
getGainElementRange|P|RTL-16
hasGainMode|Y|
setGainMode|P|RTL-16
setAntenna|I|RTL-17
getAntenna|Y|RTL-17
listAntennas|Y|RTL-17
listClockSources|D|RTL-18
setClockSource|D|RTL-18
getClockSource|D|RTL-18
hasHardwareTime|Y|RTL-7
getHardwareTime|P|RTL-7
setHardwareTime|P|RTL-7
hasFrequencyCorrection|Y|RTL-11
setFrequencyCorrection|P|RTL-11
hasDCOffsetMode|Y|RTL-19
setDCOffsetMode|D|RTL-19
setDCOffset|D|RTL-19
hasIQBalance|D|RTL-19
setIQBalance|D|RTL-19
```

##### B. Footnotes
- **RTL-1** Registration.cpp:51-82. enumerate gives label, product, serial, manufacturer and tuner. To read the tuner it opens each device (get_tuner :34-49, cached per serial; a device already open elsewhere shows "unavailable"). The constructor Settings.cpp:31-104 opens the device by serial (:65-77) and caches the xtal (:82-87, 28.8 MHz fallback). tunerType comes **from the "tuner" kwarg** (:71); without the kwarg it stays R820T (:35). The gain list and E4000 gain logic use that cached value, not the chip.
- **RTL-2** getHardwareKey asks the chip for the tuner each time (Settings.cpp:121-142): "R820T", "R828D", "E4000", "FC0012", "FC0013", "FC2580", "UNKNOWN" or "OTHER". There is no Blog-V4 marker. getHardwareInfo returns only origin and index (:144-154).
- **RTL-3** getNumChannels gives RX 1, TX 0 (Settings.cpp:160-163); getFullDuplex is false (:165). The header has no writeStream or readStreamStatus (`grep writeStream\|readStreamStatus SoapyRTLSDR.hpp` finds nothing), so both are D -> NOT_SUPPORTED.
- **RTL-4** getStreamArgsInfo advertises bufflen (default 16*32*512 = 262144 B), buffers (15) and asyncBuffs (0) (Streaming.cpp:55-94, hpp:42-43). setupStream reads exactly those three keys (:228-270); a value <=0 or non-numeric is silently ignored. Formats are CS8, CS16 and CF32 (:171-190). CF32 = (u8-127.4)/128 through a LUT (:199-200). **CS16 with iq_swap is broken**: :222-223 reads vs16i before assigning it, so the swap LUT holds garbage/zeros [inferred from code]. getStreamMTU = bufflen/2 = 131072 samples (:304-307). setupStream sets tunerGain = rtlsdr_get_tuner_gain/10 and resets IFGain (:271-283).
- **RTL-5** activateStream: flags!=0 -> NOT_SUPPORTED. timeNs and numElems are ignored. It sets resetBuffer, so readStream drops all queued buffers (Streaming.cpp:309-327). rtlsdr_reset_buffer and the async thread start only on the first activation; the read_async return is ignored (:110).
- **RTL-6** readStream (Streaming.cpp:340-452) returns min(numElems, remainder of the 131072-sample USB buffer) and sets MORE_FRAGMENTS if part is left. With timeout 0, wait_for(0) checks the predicate once and returns TIMEOUT if nothing is queued (:498-503). On overflow (ring of 15 full) the callback drops the new buffer but still advances ticks (:119-126). The next read drains **all** queued buffers and returns OVERFLOW once (:488-495). setSampleRate and activate drain the queue too (:479-485).
- **RTL-7** HAS_TIME is always set (Streaming.cpp:369-370, :509-511). timeNs = ticksToTimeNs(ticks, sampleRate). ticks is a **software counter** of samples delivered by USB callbacks (:119, `fetch_add(len / BYTES_PER_SAMPLE)`): ns at the *nominal* rate, starting at 0 at open, not reset by activate. Dropped buffers still count (:119 runs before :122), so gaps are visible. Nothing is tied to the ADC clock. setSampleRate rescales ticks to keep the ns value (Settings.cpp:482-496). hasHardwareTime is true for ""/"sw_ticks" (:584-587). getHardwareTime is the same counter (:589-592). setHardwareTime **ignores `what`** and overwrites ticks (:594-597), so setHardwareTime(x,"CMD") rewrites the stream clock. Installed 0.3.3: see RTL-V (counter in bytes, so time runs 2x fast).
- **RTL-8** listFrequencies = {"RF","CORR"} in that order (Settings.cpp:409-415). There is no overall setFrequency override: grep in SoapyRTLSDR.hpp finds only the name-taking setFrequency, so the composite Device.cpp:360-398 applies. setFrequency(name) (:361-392): "RF" -> rtlsdr_set_center_freq((uint32_t)f) (truncates to integer Hz). A nonzero return throws. The readback centerFrequency = rtlsdr_get_center_freq is the cached integer request (RTLLIB/librtlsdr.c:899-900), not the PLL-real LO. "CORR" -> rtlsdr_set_freq_correction(dev,(int)f): ppm, **int-truncated, no clamp** (the advertised -1000..1000 at :460-463 is not enforced). -2 ("unchanged") returns silently (:382-385); other nonzero values throw. Any other name is silently ignored.
- **RTL-9** OFFSET: the composite (Device.cpp:366-396) sets RF = f+OFFSET, then remainder = f - RF_read - OFFSET ≈ -OFFSET, and sets **CORR = (int)(-OFFSET) ppm**. Overall getFrequency = RF + CORR (Device.cpp:405) = (f+OFFSET) + (-OFFSET) = **f**, so the mixed-units sum matches the request and **a getter check cannot see the mistune**. Without OFFSET the remainder is the fractional Hz, so CORR is set to 0 on every tune. That **wipes any earlier setFrequencyCorrection** (the libsdr comment at ~/projects/osmocom-analog-trx/src/libsdr/soapy.c:443-447 agrees).
- **RTL-10** getFrequency("RF") = cached centerFrequency (Settings.cpp:396-399; echo of the integer request). Any other name returns 0 (:406). "BB" is not listed, its setFrequency is ignored and it reads 0.
- **RTL-11** CORR / FrequencyCorrection: getFrequency("CORR") and getFrequencyCorrection return the cached `ppm` (Settings.cpp:401-404, :222-225), refreshed from rtlsdr_get_freq_correction after each successful set (:219, :390). setFrequencyCorrection (:208-220) calls rtlsdr_set_freq_correction(int(value)): fractional ppm is truncated, there is no clamp, -2 is swallowed, and the next overall setFrequency resets it to 0 (RTL-9). In librtlsdr (RTLLIB/librtlsdr.c:915-938) it writes the resampler correction as int16 `ppm*(-1)*2^24/1e6` (:716, computed in double; out of int16 range for |ppm|>1953; for 1e6 ppm it is -16777216, which wraps to 0 on x86 [inferred]). The tuner xtal becomes xtal*(1+ppm/1e6) (:769-775), and the RF is retuned with errors ORed.
- **RTL-12** getFrequencyRange overall is D (Device.cpp:429ff): RF range widened by the CORR "range" ±1000 (ppm treated as Hz), clipped by getBandwidth. Per component (master, Settings.cpp:417-465): with direct_samp != 0 it is 0..xtal. Otherwise Blog V4/V4L (USB strings) and **R820T both report 0-1764 MHz**. The comment at :447 says "librtlsdr auto-switches R820T to Q-ADC below 24 MHz", but that switch exists only in the rtl-sdr-blog fork (a local copy:904). The installed osmocom rtlsdr_set_center_freq has no such switch (RTLLIB/librtlsdr.c:884-905). **With the installed lib, master over-reports R820T below ~24 MHz.** E4000 52-2200 MHz, FC0012 22-1100 MHz, FC0013 22-948.6 MHz, everything else (R828D non-V4, FC2580) 24-1764 MHz. CORR is -1000..1000.
- **RTL-13** setSampleRate (Settings.cpp:480-497): `sampleRate` is **uint32_t** (hpp:247), so the request is truncated to integer Hz. rtlsdr_set_sample_rate returning -EINVAL or anything else nonzero throws. The readback is rtlsdr_get_sample_rate = dev->rate = (uint32_t)real_rate (RTLLIB/librtlsdr.c:1115, :1141-1147). That is the real rate integer-truncated, and nominal (ppm is applied separately). getSampleRate returns that readback (:499-502). listSampleRates lists 10 values 0.25-3.2 MHz (:504-520). getSampleRateRange gives [225001,300000] and [900001,3200000] (:522-530), matching librtlsdr's check (librtlsdr.c:1100-1104). See D for the grid.
- **RTL-14** setBandwidth calls rtlsdr_set_tuner_bandwidth(bw) and throws on a nonzero return (Settings.cpp:532-540). bw=0 means auto = sample rate (librtlsdr.c:1019). The tuner rounds to its filter set; the value actually applied is not read back. A tuner without set_bw returns 0 without applying anything (librtlsdr.c:1017). getBandwidth echoes the request, or **sampleRate when 0** (:542-547). listBandwidths is empty (:549-554). getBandwidthRange is a stub 0..8 MHz (:556-564, "not sure what the sensible ranges are").
- **RTL-15** setGain overall calls SoapySDR::Device::setGain (Settings.cpp:268-273), i.e. D(composite): RX distributes over listGains first element first. For E4000 that means **IF1..IF6 are filled before TUNER**. getGain/getGainRange overall are not overridden, so D (sum element-min; (0, sum of spans)). listGains = [IF1..IF6 if tunerType==E4000] + "TUNER" (:231-249), where tunerType is the cached kwarg (RTL-1). setGain("TUNER") does `rtlsdr_set_tuner_gain(dev, (int) tunerGain * 10.0)` (:301): the **cast binds first, so the dB value is truncated to an integer** (49.6 -> 490). The return is ignored. The library picks the nearest table gain. getGain("TUNER") echoes the request (:327-330). **setGain("IFn") bug**: `stage` is never assigned from stage_in (:279-287; compare getGain :316-318), so **every IF write goes to stage 1**. The IF return is also ignored (:294).
- **RTL-16** getGainRange(name) (Settings.cpp:335-355): TUNER = [min,max] of rtlsdr_get_tuner_gains/10 read at open (:90-97), with no step. The table is non-uniform (R820T has 29 values) [known]. E4000 IF stages have fixed ranges. setGainMode calls rtlsdr_set_tuner_gain_mode(dev, auto?0:1) and ignores the return (:256-261). getGainMode is an echo (:263-266). The "digital_agc" setting (RTL2832 AGC) is separate (RTL-G).
- **RTL-17** listAntennas/getAntenna = "RX" (Settings.cpp:174-192). setAntenna(RX, anything) does nothing and returns; direction TX throws (:181-187).
- **RTL-18** Not in SoapyRTLSDR.hpp (`grep ClockSource` finds nothing), so D: empty, no-op, "". Time sources: listTimeSources/getTimeSource = "sw_ticks" (Settings.cpp:570-582).
- **RTL-19** hasDCOffsetMode is false (Settings.cpp:198-201). There is no setDCOffsetMode, setDCOffset or IQBalance in the hpp (grep finds nothing), so D no-op / false.
- **RTL-V** (installed 0.3.3 = 80c93fb, Debian 0.3.3-1, no patch): (a) The callback does `ticks.fetch_add(len)` (`git show 80c93fb:Streaming.cpp`:119) and **counts bytes**, so HAS_TIME ns run **2x real time**. Fixed in #69 (34dfa3a, 2023-06-16). **This confirms the libsdr claim** ("timestamps are USB buffer byte positions", ~/projects/osmocom-analog-trx/src/libsdr/soapy.c:363-372) for the installed module. Master is a sample counter (still software, nominal rate). (b) getFrequencyRange(RF) uses the cached kwarg tunerType: E4000/FC0012/FC0013 as in master, **everything else 24-1764 MHz**. There is no V4 or direct-sampling awareness (80c93fb:Settings.cpp:395-418). (c) No "dithering" setting (added in 96cbba8). It would also need rtlsdr_set_dithering, which the installed osmocom lib does not export (nm), so it would stay compiled out. (d) The IF stage bug and the gain cast are the same as in master.

##### C. LO offset facts
1. "RF" in Hz, then "CORR" in **ppm** (Settings.cpp:409-415).
2. There is no overall override and the driver never reads "OFFSET". The default Device.cpp:360-398 applies.
3. Yes, the remainder lands in CORR (ppm). With OFFSET=-1e6, RF = f-1 MHz. Then CORR = +1,000,000 ppm: rtlsdr_set_freq_correction(1000000) doubles the corrected xtal seen by the tuner and the demod NCO (RTLLIB/librtlsdr.c:769-775). The IF NCO is set from the doubled xtal (:697-707). The resampler correction register gets an out-of-range int16 (:716). The RF is retuned (:934-935). R82xx "PLL not locked" **returns 0** (RTLLIB/tuner_r82xx.c:581-585), so no error reaches Soapy, nothing throws and the C API returns 0. The result is a mistuned, wrong-rate stream (observed: no reception). Overall getFrequency still shows f (RTL-9).
4. Both are caches. RF holds the integer request as accepted by librtlsdr, not the PLL-real LO (the R82xx PLL grid error is up to a few hundred Hz [known]; libsdr's rtl_centre.c corrects it). CORR holds the ppm read back from librtlsdr's cache.

##### D. Rates
Grid: rsamp_ratio = floor(28.8e6*2^22/fs) & 0x0ffffffc. Real = 28.8e6*2^22/ratio, with bit 27 mirrored into bit 28 (RTLLIB/librtlsdr.c:1106-1110). Near 1.08 MS/s the step is ≈0.04 Hz [computed]. The Soapy request is first truncated to uint32 (hpp:247).
- 13e6/12 = 1083333.33: sent as 1083333, ratio 0x6a56a78, real **1083333.0093 Hz** (**-0.30 ppm** vs 13e6/12). getSampleRate = 1083333 (integer, nominal).
- 13e6/48 = 270833.33 (inside 225001-300000): sent as 270833, real **270833.0021 Hz** (**-1.2 ppm**). getSampleRate = 270833.
- Range: (225000,300000] and (900000,3200000]; outside throws (Settings.cpp:487-494). Above ~2.4-2.56 MS/s samples drop [known]. Frequency correction (ppm) also scales the real rate via the resampler correction (librtlsdr.c:712-724, :1128). RX only, single rate.

##### E. Frequency range
See RTL-12. Real ranges [known]: R820T/T2 ≈24-1766 MHz. R828D (Blog V4) adds an HF upconverter: below 28.8 MHz the lib tunes freq+28.8 MHz on the HF input (RTLLIB/tuner_r82xx.c:1141-1145, :1168-1201), so with the installed lib V4 really covers ~0.5-28.8 MHz. Plain R828D boards (dual input) are reported as 24-1764 MHz. E4000 ≈52-2200 MHz with a gap ≈1100-1250 MHz (not in the reported range). FC0012 ≈22-948 MHz (driver claims 1100). FC0013 22-1100 MHz (the driver's 948.6 and 1100 look swapped relative to FC0012) [known, unsure]. Direct sampling (direct_samp=1/2): 0..28.8 MHz NCO (aliased).

##### F. Interface
USB 2.0 bulk, librtlsdr async with asyncBuffs (0 = lib default 15) × bufflen. Practical rate ≤2.4 MS/s without drops [known]. MTU 131072 samples (RTL-4). Formats CS8/CS16/CF32 (Streaming.cpp:35-43). Native CS8 with fullScale 128 (:45-53); the data are really unsigned bytes offset 127.4. 1 RX channel, no TX, getFullDuplex false (Settings.cpp:165-168).

##### G. Capabilities
No sensors, GPIO or registers (no listSensors/readRegister in hpp). Settings (Settings.cpp:603-689 info, :691-745 write; every write ignores the lib return):
- direct_samp 0/1/2: rtlsdr_set_direct_sampling. It is also a make kwarg (:100-103). Ranges follow it.
- offset_tune: rtlsdr_set_offset_tuning. **R820T/R828D return -2**, ignored, so on R82xx it is a silent no-op while readSetting says "true" (librtlsdr.c:1244-1246).
- iq_swap: software swap in readStream (see the CS16 bug in RTL-4).
- digital_agc: rtlsdr_set_agc_mode (RTL2832 AGC).
- testmode: rtlsdr_set_testmode (counter pattern instead of samples).
- biastee (if rtlsdr_set_bias_tee exists; the installed lib has it): rtlsdr_set_bias_tee, GPIO0.
- dithering (if rtlsdr_set_dithering exists; the installed osmocom lib lacks it, so it is absent).
readSetting echoes the cached values (:747-771). Time source "sw_ticks" (RTL-7).

##### H. librtlsdr vs SoapyRTLSDR
- **Installed lib identity**: the exported symbols of /lib/x86_64-linux-gnu/librtlsdr.so.0 (37 functions) are **identical** to the osmocom 2.0.3 rtl-sdr.h. rtl-sdr-blog additionally exports rtlsdr_check_dongle_model. librtlsdr/librtlsdr exports 25 more (set_center_freq64, set_tuner_sideband, set_harmonic_rx, set_tuner_band_center, set_and_get_tuner_bandwidth, gpio, ds_mode, set_opt_string, is_tuner_PLL_locked, set_dithering, i2c register access, ...). The "RTL-SDR Blog V4" strings come from osmocom's own V4 support (RTLLIB/librtlsdr.c:1567-1580). **Verdict: osmocom rtl-sdr 2.0.3 (gitea.osmocom.org), OBS build, not the blog fork** (no rtlsdr_check_dongle_model export, no auto direct-sampling).
- What the lib can do that Soapy hides or does worse: rtlsdr_set_xtal_freq (explicit xtal/tuner Hz calibration; Soapy only has int ppm); rtlsdr_get_xtal_freq; rtlsdr_read_sync; rtlsdr_set_tuner_if_gain properly per stage (Soapy bug); rtlsdr_read_eeprom; set_bias_tee_gpio; real tuner gain readback (rtlsdr_get_tuner_gain; Soapy echoes). Timestamps: none in any lib; only callback byte counts. No PLL-lock status in osmocom (librtlsdr/librtlsdr has rtlsdr_is_tuner_PLL_locked).
- libsdr native ~/projects/osmocom-analog-trx/src/libsdr/rtl.c (read only): it dlopens librtlsdr.so.0 (:1-13, :98-104) and **requires the readback rate == the request** (:294, :430), refusing non-integer-exact rates instead of silently using -0.3 ppm. It never calls rtlsdr_set_freq_correction (ppm is done by scaling the frequency, :8). Gaps from a full ring are handed on as a sample gap so the timeline is kept (:11-12, :400-409); Soapy drains everything and returns OVERFLOW without a count. It corrects the R82xx PLL-grid centre error (rtl_centre.c, :241, :396). The bias tee is set explicitly at each open (:265-266). Digital AGC is forced off (:299).

##### I. Variants
| variant | chip | freq | max rate | if | support |
|---|---|---|---|---|---|
| generic R820T/R820T2 | RTL2832U+R820T | 24-1766 MHz [known] | 3.2 (2.4 stable) MS/s | USB2 | stock |
| RTL-SDR Blog V3 | R820T2 + direct-sampling Q branch, bias-T | 0.5-28.8 MHz via direct_samp=2, then 24-1766 | same | USB2 | stock (bias via "biastee"); blog fork auto-DS <24 MHz |
| RTL-SDR Blog V4 / V4L | R828D + HF upconverter, 28.8 MHz xtal | ~0.5-1766 MHz | same | USB2 | osmocom ≥2.0.2 / blog fork; detected by USB strings "RTLSDRBlog"/"Blog V4" (Settings.cpp:437-446) |
| other R828D boards | R828D 16 MHz tuner xtal | 24-1766 | same | USB2 | stock (librtlsdr.c:1615-1616) |
| E4000 | Elonics | 52-2200, gap ~1.1-1.25 GHz [known] | same | USB2 | stock; Soapy IF-stage bug (RTL-15) |
| FC0012/FC0013/FC2580 | Fitipower | ~22-948/1100 MHz [known] | same | USB2 | stock, old dongles |
Forks [known]: **osmocom** (reference, V4 merged in 2.0.x). **rtl-sdr-blog** (V4 support first, auto direct-sampling <24 MHz on R820T, check_dongle_model). **librtlsdr/librtlsdr** (big API: 64-bit freq, sideband/harmonic, bandwidth readback, GPIO, rtl_tcp extensions). **keenerd** (experimental: offset/no-mod tuning, >1.7 GHz tricks, rtl_power improvements; not present locally).
What breaks for a generic caller: OFFSET mistunes silently (C3). Ppm correction is reset by every tune (RTL-9). Timestamps are 2x fast on the installed 0.3.3 (RTL-V). The E4000 IF stage bug. The master range over-reports R820T HF with the osmocom lib. Rates are integer-truncated with ~ppm-level rate error.

---------------------------------------------------------------------------------------------------
#### SoapyHackRF (DRV id HRF)

##### A. CELLS
```cells SoapyHackRF
make|Y|HRF-1
unmake|Y|
enumerate|Y|HRF-1
getDriverKey|Y|
getHardwareKey|Y|HRF-2
getHardwareInfo|Y|HRF-2
getNumChannels|Y|HRF-3
getStreamArgsInfo|Y|HRF-4
setupStream|Y|HRF-4
getStreamMTU|Y|HRF-4
activateStream|P|HRF-5
deactivateStream|Y|HRF-5
closeStream|Y|
readStream|P|HRF-6
readStream.HAS_TIME|I|HRF-6
readStream.timeout0|P|HRF-6
writeStream|P|HRF-7
writeStream.HAS_TIME|I|HRF-7
writeStream.END_BURST|I|HRF-7
readStreamStatus|P|HRF-8
setFrequency.overall|D|HRF-9
setFrequency.OFFSET|P|HRF-9
getFrequency|D|HRF-9
listFrequencies|Y|HRF-9
getFrequencyComponent.RF|P|HRF-10
getFrequencyComponent.BB|I|HRF-10
getFrequencyComponent.CORR|T|HRF-10
getFrequencyRange|D|HRF-11
setSampleRate|Y|HRF-12
getSampleRate|P|HRF-12
listSampleRates|P|HRF-12
getSampleRateRange|Y|HRF-12,HRF-V
setBandwidth|P|HRF-13
getBandwidth|P|HRF-13
listBandwidths|Y|HRF-13
getBandwidthRange|D|HRF-13
setGain|Y|HRF-14
getGain|D|HRF-14
listGains|Y|HRF-14
getGainRange|D|HRF-14
getGainElementRange|P|HRF-14
hasGainMode|D|HRF-15
setGainMode|I|HRF-15
setAntenna|I|HRF-16
getAntenna|Y|HRF-16
listAntennas|Y|HRF-16
listClockSources|D|HRF-17
setClockSource|D|HRF-17
getClockSource|D|HRF-17
hasHardwareTime|D|HRF-17
getHardwareTime|D|HRF-17
setHardwareTime|D|HRF-17
hasFrequencyCorrection|D|HRF-18
setFrequencyCorrection|D|HRF-18
hasDCOffsetMode|Y|HRF-18
setDCOffsetMode|D|HRF-18
setDCOffset|D|HRF-18
hasIQBalance|D|HRF-18
setIQBalance|D|HRF-18
```

##### B. Footnotes
- **HRF-1** find_HackRF (HackRF_Registration.cpp:28-110) opens each device and reports device=board_id name, version, part_id, serial and label. It filters by serial and by "hackrf"=index. Claimed (open) serials come from a cache (:101-107). The constructor (HackRF_Settings.cpp:32-80) requires "serial" and calls hackrf_open_by_serial. It **does not configure** rate, frequency or gain at open (all cached as 0).
- **HRF-2** getHardwareKey = hackrf_board_id_name(board_id) (HackRF_Settings.cpp:107-115). getHardwareInfo: version, part id, serial, and "clock source" guessed from si5351c register 0 == 0x51 (:118-151; a heuristic, not hackrf_get_clkin_status).
- **HRF-3** getNumChannels = 1 for both directions (HackRF_Settings.cpp:158-161). getFullDuplex = false (:164-167). One shared LO/ADC/DAC, so the driver is half-duplex (HRF-5).
- **HRF-4** getStreamArgsInfo advertises only "buffers" (BUF_NUM 15) (HackRF_Streaming.cpp:109-123). setupStream reads only "buffers" (>0) for RX/TX (:189-203, :230-246). Formats are CS8/CS16/CF32/CF64, scaled 1/127 (:91-101, readbuf/writebuf :515-580). Native CS8, fullScale 128 (:103-107). One stream per direction; a second throws (:168-170, :209-211). getStreamMTU = BUF_LEN/2 = **131072 samples**, hardcoded 262144 B (hpp:33, Streaming.cpp:269-278). It is not taken from hackrf_get_transfer_buffer_size (hackrf.h:2013).
- **HRF-5** activateStream (HackRF_Streaming.cpp:280-478) ignores timeNs and ignores flags, except TX with END_BURST and numElems≠0, which arms burst_end **only if the current mode is RX** (:386-393). Activating RX while TX runs stops TX (waiting for the drain only if burst_end) and re-applies the RX rate/freq/amp/bw if they differ (:295-340). Activating TX stops RX (:398-437). If streaming reports EXIT_CALLED, the device is **closed and reopened** and settings re-applied (:358-374, :450-467; the TX path restores the amp from _rx_stream at :461). The start_rx/start_tx return is only logged. deactivateStream stops the streamer only if that direction is the current mode (:481-513).
- **HRF-6** readStream (HackRF_Streaming.cpp:583-650) copies from 131072-sample buffers and returns min(numElems, MTU). **It never sets HAS_TIME or timeNs.** Overflow: the callback overwrites the oldest buffer, which may be the one the reader holds (:47-53). The next acquire returns OVERFLOW plus END_ABRUPT once (:792-796), with no gap length. **Implicit mode switch**: acquireReadBuffer, when the mode is not RX, waits up to timeoutUs for the TX ring to drain and then **activates RX, stopping TX** (:771-782). With timeout 0 and a non-empty TX ring it returns TIMEOUT. With an empty ring, a poll read with timeout 0 **kills an active TX**. No data: wait_for(0) returns TIMEOUT (:786-790).
- **HRF-7** writeStream (HackRF_Streaming.cpp:653-719) fills the 131072-sample buffer and **hands it to USB only when it is full** (:711-715). A partial write just sits there: latency ≥131072/fs (**121 ms at 1.0833 MS/s**), plus up to 15 queued buffers (**~1.8 s**) and the lib's USB transfers [2026src hackrf.c:146-147: 4×262144 B]. **flags and timeNs are ignored**: releaseWriteBuffer drops them (:857-870), so **HAS_TIME and END_BURST on writeStream are ignored**. A write also implicitly activates TX and stops RX (acquireWriteBuffer :829-832). The TX callback zero-fills on underrun and keeps transmitting (carrier/LO leakage) (:66-69). Ending a burst only works via activateStream(END_BURST, numElems) (HRF-5).
- **HRF-8** readStreamStatus handles TX only; RX gives NOT_SUPPORTED (HackRF_Streaming.cpp:722-755). It reports UNDERFLOW once per flag. It polls in 1 ms sleeps; with timeout 0 it sleeps 0 and returns TIMEOUT. There are no time or chanMask outputs.
- **HRF-9** listFrequencies = {"RF"} (HackRF_Settings.cpp:516-521). There is no overall setFrequency override (the hpp has only the named one), so the composite Device.cpp:360-398 applies: RF = f+OFFSET, and **the remainder (-OFFSET) has no next component and is lost**. Overall getFrequency = RF = **f+OFFSET**, so the mistune is visible to a getter check. setFrequency("RF") (:456-485) caches the value in the per-direction stream struct as **uint64 (truncated Hz)** and calls hackrf_set_freq **immediately, whatever the current mode** (shared LO): **setting the TX frequency retunes a running RX** and vice versa. **A hackrf_set_freq failure is only logged, never thrown** (:478-483).
- **HRF-10** getFrequency("RF") echoes the per-direction cache, even after a failed set (HackRF_Settings.cpp:488-507). "BB": setFrequency returns silently and getFrequency gives 0 (:458-459, :490-491), although BB is not listed. Any other name (CORR) **throws** "unknown name" (:460-461, :492-493).
- **HRF-11** getFrequencyRange("RF") = 0..7.25 GHz (HackRF_Settings.cpp:524-531). Overall is D. The real HackRF One spec is 1 MHz-6 GHz; the 0-1 MHz and 6-7.25 GHz parts work poorly or are uncharacterised [known].
- **HRF-12** setSampleRate calls hackrf_set_sample_rate(double) and **throws on failure** (HackRF_Settings.cpp:538-562). It is applied immediately (shared clock; TX and RX rates are cached separately and swapped on mode switch, HRF-5). The lib picks a divider i<32 such that fs*i is near-integer, then freq_hz=round(fs*i) / i, via hackrf_set_sample_rate_manual [2026src hackrf.c:1920-1958; same algorithm assumed in 2024.02.1, inferred]. getSampleRate is an **echo** of the double request (:565-579). listSampleRates = 1..20 MHz in 1 MHz steps (:582-590). That includes 1 MHz, below getSampleRateRange [2e6,20e6] (:593-598). Neither is enforced; the lib only warns in docs (hackrf.h:1566, :1585).
- **HRF-13** setBandwidth (HackRF_Settings.cpp:601-632): bw>0 calls hackrf_set_baseband_filter_bandwidth(**unrounded** uint32) and throws on error. The MAX2837 picks a filter from its list [known]. bw<=0 only sets `_auto_bandwidth`, which is **never read** (grep: only :56, :616, :629), so nothing changes. getBandwidth **echoes** the request, 0 initially (:635-649). hackrf_set_sample_rate re-sets the filter to ≤0.75·fs inside the lib (hackrf.h:1569, :1586, :244), so **after setSampleRate the filter no longer matches getBandwidth**. A mode switch re-applies bw only if it differs (:335-339, :432-436). bw=0 there calls the lib with 0 [inferred: smallest filter 1.75 MHz]. listBandwidths = 16 MAX2837 values 1.75-28 MHz (:652-672). getBandwidthRange is not in the hpp, so D = point ranges from that list.
- **HRF-14** listGains: RX LNA, AMP, VGA; TX VGA, AMP (HackRF_Settings.cpp:249-270). setGain overall is overridden (:286-347) with its own split (LNA/VGA/AMP, integer dB); lib errors are only logged. getGain/getGainRange overall are not in the hpp, so D: sum(element-min) and RX (0, 40+14+62=116), TX (0, 47+14=61). setGain(name) (:350-410): AMP is clipped to 0/14. LNA, VGA and TX VGA are passed unrounded (firmware rounds LNA to 8 dB and VGA to 2 dB [known]). Errors are only logged. getGain(name) echoes the request (:413-435). getGainRange(name) (:438-449): AMP 0..14 step 14, LNA 0..40 step 8, RX VGA 0..62 step 2, TX VGA 0..47 step 1.
- **HRF-15** hasGainMode is not in the hpp (`grep hasGainMode SoapyHackRF.hpp` finds nothing), so D false. setGainMode is an empty override (HackRF_Settings.cpp:273-276). getGainMode false (:279-283).
- **HRF-16** listAntennas/getAntenna = "TX/RX" (HackRF_Settings.cpp:214-231). setAntenna is an empty body (:222-225); any name is accepted.
- **HRF-17** None of listClockSources/setClockSource/getClockSource/hasHardwareTime/getHardwareTime/setHardwareTime is in SoapyHackRF.hpp (grep finds nothing), so all D: empty, no-op, "", false, 0, no-op. The hardware switches to CLKIN automatically when a 10 MHz reference is present [known].
- **HRF-18** "CORR" is not listed, so D hasFrequencyCorrection is false and D setFrequencyCorrection is a no-op (Device.cpp:241-256). hasDCOffsetMode is false (HackRF_Settings.cpp:239-242). setDCOffsetMode, setDCOffset and IQBalance are not in the hpp, so D no-op/false.
- **HRF-V** (installed 0.3.4): (a) **No getSampleRateRange** (added 636c923, tag 0.3.6 only), so D = point ranges 1,2,...,20 MHz from listSampleRates. **1083333.33 is not inside any advertised range** (it is still accepted by setSampleRate). (b) Old auto-bandwidth (`git show soapy-hackrf-0.3.4:HackRF_Settings.cpp`:560-562): setSampleRate with _auto_bandwidth sets bw = hackrf_compute_baseband_filter_bw_round_down_lt(fs) and **stores it**, so getBandwidth reflects it. setBandwidth rounds via hackrf_compute_baseband_filter_bw (:617). That was fixed or changed in 8dab6e5 (0.3.5). (c) setGain("AMP") only touched hardware when that direction was the current mode (fixed in 5866f81, 0.3.5). (d) closeStream did not deactivate (d8f4479, 0.3.5).

##### C. LO offset facts
1. Only "RF" (Hz) (HackRF_Settings.cpp:516-521). "BB" is accepted and ignored but not listed.
2. There is no overall override and the driver never reads OFFSET; the default Device.cpp:360-398 applies.
3. Nothing receives the remainder: **the offset is simply lost**. With OFFSET=-1e6 the LO goes to f-1 MHz and the stream is centred at f-1 MHz. No DSP shift exists in the HackRF path (no NCO in the CPLD/firmware for RX/TX [known]). The caller must shift by +1 MHz itself. getFrequency returns f-1e6, so the offset is detectable.
4. Cache (per-direction uint64 echo, even if hackrf_set_freq failed). There is no hardware readback.

##### D. Rates
fs = freq_hz/divider, divider 1..31 (hackrf.h:1577-1580). Si5351 fractional synthesis gives near-exact rational rates [known].
- **13e6/12 = 1083333.33: exact** as 3250000/3 [computed with the 2026src algorithm].
- **13e6/48 = 270833.33: exact** as 812500/3.
- Both are below the 2 MHz documented minimum (hackrf.h:1585). They are accepted, but the baseband filter's minimum is 1.75 MHz and the 8-bit ADC has no decimation, so aliasing and poorer performance follow [known]. The usual practice is fs≥2 MS/s with host decimation (e.g. 4×1083333.33 = 4333333.33 = 13000000/3, exact).
- getSampleRate echoes the request, not the realised rational. TX and RX can have different rates in the cache; they are swapped on each mode switch (HRF-5). Never simultaneous.

##### E. Frequency range
Reported 0-7.25 GHz (HRF-11). The real HackRF One is 1 MHz-6 GHz. The RFFC5072 mixer + MAX2837 IF bands change at ~2150/2750 MHz with an image/LO path switch [known]. hackrf_set_freq_explicit (hackrf.h:1557) allows manual IF/LO/filter choice, which Soapy does not expose.

##### F. Interface
USB 2.0 HS bulk, ≤20 MS/s 8-bit IQ (≈40 MB/s) [known]. MTU 131072 samples. Formats CS8/CS16/CF32/CF64. 1 channel, **half-duplex** (getFullDuplex false; shared LO; the driver stops one direction to start the other, HRF-5/6/7).

##### G. Capabilities
No sensors, registers, GPIO or time API in the hpp. One setting: **"bias_tx"** calls hackrf_set_antenna_enable (antenna-port 3.3 V bias; the name says tx but it applies in both modes). An error is only logged at INFO, and readSetting echoes the request (HackRF_Settings.cpp:173-209). hackrf_set_clkout_enable and hackrf_set_hw_sync_mode are not exposed.

##### H. libhackrf (2024.02.1 header) vs SoapyHackRF
Not exposed by Soapy:
- hackrf_set_sample_rate_manual (exact freq/divider, hackrf.h:1577).
- hackrf_compute_baseband_filter_bw* (:1726-1741).
- hackrf_set_freq_explicit (:1557).
- **TX control**: hackrf_enable_tx_flush (end-of-TX callback, :1213), hackrf_set_tx_block_complete_callback (:1198), hackrf_set_tx_underrun_limit and hackrf_set_rx_overrun_limit (auto-stop, :1251, :1266).
- hackrf_get_m0_state (:1236; buffer level / M0 counters, usable as a crude sample counter) [inferred].
- hackrf_set_hw_sync_mode (:1754; hardware trigger start).
- hackrf_set_clkout_enable and hackrf_get_clkin_status (:1924, :1939).
- hackrf_get_transfer_buffer_size and hackrf_get_transfer_queue_depth (:2013, :2022; Soapy hardcodes 262144).
- Sweep: hackrf_init_sweep, hackrf_start_rx_sweep (:1774, :2001).
- Opera Cake (:1794-1910).
- hackrf_set_user_bias_t_opts (:2099), hackrf_set_leds, hackrf_set_ui_enable (PortaPack UI) (:2073, :1987).
- hackrf_board_rev_read and hackrf_supported_platform_read (:2033, :2055).
The lib has **no timestamps** at all. TX latency can only be cut by the lib's fixed transfer size; Soapy adds its own 15×131072-sample ring on top.

##### I. Variants
The driver has **no board_id/rev gating**. `grep -n "board_rev\|BOARD_ID_\|platform" SoapyHackRF/*.cpp` finds only BOARD_ID_INVALID as the initialiser and hackrf_board_id_name for labels (HackRF_Settings.cpp:110-114, HackRF_Registration.cpp:43-54). Behaviour is identical for all variants.
| variant | id | freq | rate | if | support |
|---|---|---|---|---|---|
| HackRF One r1-r8 | BOARD_ID_HACKRF1_OG=2, rev OLD/R6-R8 (hackrf.h:660, :700-712) | 1 MHz-6 GHz | 20 MS/s | USB2 | stock |
| HackRF One r9/r10 | BOARD_ID_HACKRF1_R9=4, rev R9/R10 (:668, :716-720); GSG-made flag 0x80 (:619) | same; different clock chip/firmware build [known] | 20 | USB2 | stock (needs fw ≥2023.01 [known]) |
| HackRF Pro ("PRALINE") | BOARD_ID_PRALINE, only in [2026src hackrf.c:2575-2605] | [known: new 2025/26 board] | ? | USB2 | the installed 2024.02.1 lib has no ID, so it reports "unrecognized"/"unknown" [inferred]; needs a newer lib/fw |
| Jawbreaker / rad1o / Jellybean | 1 / 3 / 0 (:652-664) | rad1o: badge variant | | USB2 | stock |
| PortaPack H1/H2/H4 + Mayhem | enumerates as HackRF One in "HackRF mode" [known] | same | same | USB2 | stock; the UI can be disabled via hackrf_set_ui_enable (not exposed) |
| clones (r9-style, "HackRF One" boards with TCXO) | report OG or R9 ids [known] | often worse above 3 GHz [known] | | USB2 | stock |
What breaks for a generic caller: half-duplex auto-switching (a read stops TX, a write stops RX); TX latency ≥1 buffer, plus a burst end needing activateStream; no timestamps; set failures only logged; and a TX freq/rate set retunes the live RX.

---------------------------------------------------------------------------------------------------
#### SoapyAirspy (DRV id ASP), RX only

##### A. CELLS
```cells SoapyAirspy
make|Y|ASP-1
unmake|Y|
enumerate|Y|ASP-1
getDriverKey|Y|
getHardwareKey|P|ASP-1
getHardwareInfo|P|ASP-1
getNumChannels|Y|
getStreamArgsInfo|P|ASP-2
setupStream|Y|ASP-2
getStreamMTU|Y|ASP-2
activateStream|P|ASP-3
deactivateStream|Y|
closeStream|P|ASP-3
readStream|P|ASP-3
readStream.HAS_TIME|I|ASP-3
readStream.timeout0|Y|ASP-3
writeStream|D|ASP-6
writeStream.HAS_TIME|D|ASP-6
writeStream.END_BURST|D|ASP-6
readStreamStatus|D|ASP-6
setFrequency.overall|D|ASP-4
setFrequency.OFFSET|P|ASP-4
getFrequency|D|ASP-4
listFrequencies|Y|ASP-4
getFrequencyComponent.RF|P|ASP-4
getFrequencyComponent.BB|I|ASP-4
getFrequencyComponent.CORR|I|ASP-4
getFrequencyRange|D|ASP-4
setSampleRate|I|ASP-5
getSampleRate|P|ASP-5
listSampleRates|Y|ASP-5
getSampleRateRange|D|ASP-5
setBandwidth|D|ASP-5
getBandwidth|D|ASP-5
listBandwidths|P|ASP-5
getBandwidthRange|D|ASP-5
setGain|D|ASP-7
getGain|D|ASP-7
listGains|Y|ASP-7
getGainRange|D|ASP-7
getGainElementRange|Y|ASP-7
hasGainMode|Y|
setGainMode|P|ASP-7
setAntenna|I|ASP-6
getAntenna|Y|
listAntennas|Y|
listClockSources|D|ASP-6
setClockSource|D|ASP-6
getClockSource|D|ASP-6
hasHardwareTime|D|ASP-6
getHardwareTime|D|ASP-6
setHardwareTime|D|ASP-6
hasFrequencyCorrection|D|ASP-6
setFrequencyCorrection|D|ASP-6
hasDCOffsetMode|Y|ASP-6
setDCOffsetMode|D|ASP-6
setDCOffset|D|ASP-6
hasIQBalance|D|ASP-6
setIQBalance|D|ASP-6
```

##### B. Footnotes
- **ASP-1** enumerate (Registration.cpp:30-70) gives a hex serial and the label "AirSpy One [...]". The constructor opens by serial or the first device and applies matching setting keys from the kwargs (Settings.cpp:28-81). getHardwareKey is the constant "Airspy" (:97-100). getHardwareInfo has only the serial (:102-114). No board/variant query.
- **ASP-2** getStreamArgsInfo is empty (Streaming.cpp:48-72) and setupStream reads no keys (:124-171). Formats are CS16/CF32 only (:33-41, :138-148). The lib converts (airspy_set_sample_type). Native CS16, fullScale 32767 (:43-46). MTU = 262144/4 = 65536 samples (:158, :178-181; hpp:41). The ring holds 8 buffers (hpp:42).
- **ASP-3** activateStream: flags≠0 gives NOT_SUPPORTED. It applies a pending rate (airspy_set_samplerate, return ignored), then airspy_start_rx (return ignored) (Streaming.cpp:183-203). closeStream does not stop streaming (:173-176). readStream **returns 0 (not TIMEOUT) if not streaming** (:224-226). A rate change pending while streaming triggers stop/set/start inside readStream (:228-233). **No HAS_TIME**: flags=0 (:316). Timeout 0 gives TIMEOUT if empty (:305-310). Overflow drains everything and returns OVERFLOW (:295-302). A frequency change drains the queue (Settings.cpp:259).
- **ASP-4** listFrequencies = {"RF"} (Settings.cpp:275-280). The composite default applies: an **OFFSET shifts the LO and the remainder is lost**, as on HackRF. getFrequency overall shows f+OFFSET. setFrequency("RF") truncates to uint32 and calls airspy_set_freq **with the return ignored** (:249-263). getFrequency("RF") echoes the cache (:265-273). Other names: set is ignored, get returns 0. getFrequencyRange RF is 24-1800 MHz (:282-293).
- **ASP-5** setSampleRate **only caches** (uint32 truncation, hpp:213) and flags a change (Settings.cpp:308-317). It is applied at activate/readStream with the return ignored, so an unsupported rate is never reported. getSampleRate echoes. listSampleRates comes from airspy_get_samplerates (:324-341), e.g. R2 10/2.5 MS/s and Mini 6/3 MS/s [known]. getSampleRateRange is not in the hpp, so D gives point ranges. **13e6/12 and 13e6/48 are not reachable** (fixed rates; libairspy otherwise fails [known]). setBandwidth/getBandwidth explicitly call the base class: no-op and 0 (:343-351). listBandwidths is empty.
- **ASP-6** No writeStream, readStreamStatus, clock/time, correction, DC or IQ API in SoapyAirspy.hpp (grep finds nothing), so all D. setAntenna is an empty TODO (Settings.cpp:136-139). hasDCOffsetMode is false (:150-153).
- **ASP-7** listGains LNA, MIX, VGA (Settings.cpp:159-170). setGain overall calls the base, so it is D composite (:192-197). Element set does a uint8 cast and calls airspy_set_*_gain with the return ignored; get echoes (:199-234). The range is 0..15 for each (:236-243). Overall getGainRange is D (0,45). setGainMode toggles LNA and mixer AGC, returns ignored (:177-185).
- **ASP-V** Installed 0.2.0 vs 0.2.1: the Changelog says only "Minor fixes, Updated CMake builds" (Changelog.txt:1-10). There is no tag for 0.2.0 in the clone, so the diff could not be checked.

##### C-I (short)
C: 1 RF only (Hz). 2 No override and OFFSET is not read; the default applies. 3 The remainder is lost; with OFFSET=-1e6 the LO sits at f-1 MHz with no compensation. 4 Cache.
D: Fixed rate list from the device, no arbitrary rates. Real IQ is produced by the lib's DDC/decimation from a 20/12 MHz real ADC [known]. GSM rates need host resampling.
E: Reported 24-1800 MHz. R820T2 tuner [known].
F: USB2. Lib conversion to CS16/CF32 (12-bit), with "bitpack" saving 25% USB. One channel, RX only.
G: Settings "biastee" (airspy_set_rf_bias, 4.5 V) and "bitpack" (airspy_set_packing). Returns are ignored and readSetting echoes (Settings.cpp:364-420).
H: airspy.h is not installed on this machine, so there is nothing to cite. [known] libairspy also has linearity/sensitivity gain presets, the R820T/Si5351 register API, conversion-filter control and board-partid/serial reads; none of these are exposed. There are no timestamps.
I: [known] Airspy R0/R2 (10/2.5 MS/s), Mini (6/3 MS/s), HF+ (a different driver, SoapyAirspyHF). The driver code has no variant checks.

### GROUP small: SoapyRedPitaya, SoapyAirspyHF, SoapySDRPlay3, SoapyNetSDR, SoapyAudio

Paths are relative to `soapy-src/`. Base = `SoapySDR-core/SoapySDR/lib/Device.cpp`, C API = `SoapySDR-core/SoapySDR/lib/DeviceC.cpp`.
Row conventions used here: `setGain`/`getGain`/`getGainRange` = the OVERALL (no-name) calls, which is what libsdr uses. Per-element behaviour is in the footnotes. `readStream.HAS_TIME` = I means the driver never sets SOAPY_SDR_HAS_TIME and never writes timeNs. A component getter for a name the driver does not list: I = returns 0 silently, T = throws (C API gives NAN).
Absence checks ("D" cells) come from one grep per module for every API name (listClockSources, set/getClockSource, has/get/setHardwareTime, readStreamStatus, writeStream, getStreamArgsInfo, getStreamMTU, setDCOffset*, *IQBalance, *FrequencyCorrection, get*Range, *Bandwidth*, setAntenna, listGains, hasGainMode, setGainMode, getHardwareInfo, sensors/GPIO/registers/settings). For each driver, the names below are not defined in its .hpp/.cpp. NetSDR has commented-out declarations at SoapyNetSDR.hpp:105-109, :116, :164, :175, which count as absent.

---------------------------------------------------------------------
#### 1. SoapyRedPitaya (DRV RedPitaya), RX + TX, single file SoapyRedPitaya/SoapyRedPitaya.cpp

```cells RedPitaya
make|P|RedPitaya-1
unmake|Y|
enumerate|P|RedPitaya-1
getDriverKey|Y|RedPitaya-2
getHardwareKey|Y|RedPitaya-2
getHardwareInfo|D|
getNumChannels|Y|
getStreamArgsInfo|D|RedPitaya-3
setupStream|P|RedPitaya-3
getStreamMTU|D|RedPitaya-3
activateStream|P|RedPitaya-4
deactivateStream|Y|RedPitaya-4
closeStream|Y|
readStream|P|RedPitaya-5
readStream.HAS_TIME|I|RedPitaya-5
readStream.timeout0|Y|RedPitaya-5
writeStream|P|RedPitaya-6
writeStream.HAS_TIME|I|RedPitaya-6
writeStream.END_BURST|I|RedPitaya-6
readStreamStatus|D|RedPitaya-6
setFrequency.overall|D|RedPitaya-7
setFrequency.OFFSET|D|RedPitaya-7
getFrequency|D|RedPitaya-8
listFrequencies|Y|
getFrequencyComponent.RF|Y|RedPitaya-8
getFrequencyComponent.BB|I|RedPitaya-8
getFrequencyComponent.CORR|T|RedPitaya-8
getFrequencyRange|D|RedPitaya-9
setSampleRate|P|RedPitaya-10
getSampleRate|P|RedPitaya-10
listSampleRates|Y|RedPitaya-10
getSampleRateRange|D|
setBandwidth|D|
getBandwidth|D|
listBandwidths|D|
getBandwidthRange|D|
setGain|D|RedPitaya-11
getGain|D|RedPitaya-11
listGains|D|RedPitaya-11
getGainRange|D|RedPitaya-11
getGainElementRange|D|RedPitaya-11
hasGainMode|D|
setGainMode|D|
setAntenna|D|
getAntenna|D|
listAntennas|D|
listClockSources|D|
setClockSource|D|
getClockSource|D|
hasHardwareTime|D|
getHardwareTime|D|
setHardwareTime|D|
hasFrequencyCorrection|D|
setFrequencyCorrection|D|
hasDCOffsetMode|D|
setDCOffsetMode|D|
setDCOffset|D|
hasIQBalance|D|
setIQBalance|D|
```

- **RedPitaya-1** :65-88, :530-554: the constructor only stores `addr` (default 192.168.1.100) and `port` (default 1001). It does not touch the network, so make() succeeds even when the board is absent. enumerate does not probe or discover anything: it returns the args unchanged only when `driver=redpitaya` is given (:535-539), and an empty list otherwise (:543-553). The first network contact is activateStream, which throws "could not connect" after a 5 s select timeout (:472-488), and the C API turns that into SOAPY_SDR_STREAM_ERROR (DeviceC.cpp:187-189).
- **RedPitaya-2** :101-109: both keys are "redpitaya". There is no variant or board detection anywhere in the driver.
- **RedPitaya-3** :138-147: setupStream accepts only "CF32" (anything else throws) and ignores both `channels` and `args`. It returns a heap int holding the direction. getStreamArgsInfo, getStreamFormats and getStreamMTU are not defined except getStreamFormats/getNativeStreamFormat = CF32 with full scale 1.0 (:125-136), so MTU is the base value of 1024 (Device.cpp:95).
- **RedPitaya-4** :154-192: activateStream ignores flags, timeNs and numElems, and returns 0 for any flags (the base would return NOT_SUPPORTED for flags != 0). It opens 2 TCP connections per direction (RX = sockets 0 and 1, TX = sockets 2 and 3). On each it first sends a uint32 role id (0 = RX control, 1 = RX data, 2 = TX control, 3 = TX data). It then replays the cached frequency and rate (:188-189). A second activate on an already open direction returns 0 and does nothing (:178). deactivateStream (:194-229) closes both sockets of that direction.
- **RedPitaya-5** :231-274: readStream uses FIONREAD on the RX data socket. If fewer than 8*numElems bytes are queued, it sleeps for timeoutUs via `select(0,...)` and checks once more. It never returns a partial read: the result is either all numElems (blocking `recv(MSG_WAITALL)`) or SOAPY_SDR_TIMEOUT. With timeout 0 it returns TIMEOUT immediately when not enough is queued. It never touches flags or timeNs: no HAS_TIME, no MORE_FRAGMENTS, no overflow reporting. The stream handle is not used, so it always reads `_sockets[1]`. On a closed socket, ioctl fails and size stays 0, so it returns TIMEOUT forever with no error.
- **RedPitaya-6** :276-297: writeStream does a blocking `send` of the raw CF32 bytes on TX data socket 3. flags, timeNs and timeoutUs are all ignored, so HAS_TIME and END_BURST are silently dropped. The call can block for as long as the TCP send buffer is full, regardless of the 1 s timeout. A short send returns SOAPY_SDR_TIMEOUT even though part of the buffer has already been sent, which leaves the I/Q stream misaligned. readStreamStatus is not defined (base returns NOT_SUPPORTED), so underflows are never reported.
- **RedPitaya-7** :303-328: setFrequency(name) does nothing for "BB" and throws for any name other than "RF". For RF it rounds to whole Hz and sends that as a uint32 on the control socket. It silently returns, without caching or erroring, when f < rate/2 or f > 60 MHz (:314, :322). The value is cached only after an in-range send. While the stream is inactive, sendCommand is a silent no-op (:507) but the value is still cached and replayed at activate. The overall setFrequency is the base composite over the single component "RF", so the RF setting is f+OFFSET and there is no next component for the remainder.
- **RedPitaya-8** :330-347: getFrequency("RF") returns the per-direction cache `_freq[]`, which is an echo and does not read the hardware. "BB" returns 0.0 and any other name throws, so CORR → C API NAN (DeviceC.cpp:520-525). The overall getFrequency is the base sum over listFrequencies, which is RF only, so it equals RF = f+OFFSET (not f).
- **RedPitaya-9** :356-373: the RF range is (rate/2, 60 MHz), and the minimum moves with the cached rate. The overall range is the base, which equals the RF range because there is only one component.
- **RedPitaya-10** :379-432: setSampleRate maps exact doubles {20e3, 50e3, 100e3, 250e3, 500e3, 1.25e6} to codes 0-5, sent as `code | 1<<28`. Any other rate leaves `command = 0`, so the server is switched to 20 kSPS, while `_rate[dir]` still caches the requested value (:396, :402). getSampleRate echoes that cache (:406-420). The result is a silent mis-rate that the getter cannot reveal. The rate is stored per direction (`_rate[2]`).
- **RedPitaya-11**: no gain functions exist (grep shows only getFrequencyRange and writeStream among the checked names). The overall setGain is the base, distributed over an empty list, so it is a no-op. getGain = 0 and getGainRange = (0,0). The TX output level cannot be controlled through Soapy.

**C. LO offset**
1. listFrequencies = ["RF"] (Hz), :349-354.
2. The driver does not override the overall setFrequency, so the base Device.cpp:360-398 applies. RF is set to f+OFFSET, and the remainder loop then ends because there is only one component.
3. Nothing receives the remainder. With OFFSET=-1e6, RF is tuned to f-1 MHz (if that stays inside rate/2..60 MHz), and getFrequency() returns f-1e6. The receive window is genuinely shifted by -1 MHz, the caller must mix the 1 MHz back digitally, and nothing reports this. If f-1e6 < rate/2, the tune is silently skipped (RedPitaya-7).
4. Both getters return the cache (RedPitaya-8).

**D. Rates**: The list is {20k, 50k, 100k, 250k, 500k, 1.25M} for both RX and TX. Neither 1083333.33 nor 270833.33 is in it, so both silently become 20 kSPS on the wire while getSampleRate echoes the request (RedPitaya-10). No GSM-friendly rate exists; the nearest usable rate is 1.25 MSPS with host resampling (the ratio 1.25e6/1083333.33 = 15/13). The RX and TX rates are independent per direction in the driver (:392-403), and the server keeps separate RX and TX rate registers [known].

**E. Frequency**: RF range is rate/2 to 60 MHz, both directions, with no gaps. This is the server's limit for a 125 MSPS ADC and DAC below Nyquist [known]. There is no GSM band without an external converter.

**F. Interface**
- Link: Ethernet TCP to `addr:port` (default 192.168.1.100:1001), with 4 TCP connections tagged by role (RedPitaya-4).
- Protocol: control is uint32 little-endian host order. A frequency is sent as an integer in Hz below 2^28. A rate is sent as `code | 1<<28`. Data is raw interleaved float32 I/Q, 8 bytes per sample, in both directions (:242, :289).
- The wire format is native CF32 with full scale 1.0 (:132-136).
- One channel per direction. Full duplex is supported because RX and TX use separate sockets (getFullDuplex is not overridden).
- The practical limit is 1.25 MSPS × 8 B = 10 MB/s, about 80 Mbit/s on Gigabit Ethernet.

**G. Capabilities**: none. There are no sensors, GPIO, registers, settings, time or clock functions (grep).

**H. Native vs wrapper**: there is no native library, only a raw TCP protocol. The server is Pavel Demin's red-pitaya-notes **sdr_transceiver** application (FPGA bitstream plus the `sdr-transceiver` server on port 1001) [known]. The copyright line at :3 names Pavel Demin. The wrapper exposes no TX buffer or latency control: latency is whatever the TCP socket buffer and server FIFO hold. There are no timestamps and no gain, and rates use fixed codes. A libsdr backend could speak the same 4-socket protocol directly and get the same features, plus control over SO_SNDBUF and a correct partial-write handling [inferred].

**I. Variants**: the driver code has no checks for board, FPGA or firmware (whole file).

| variant | chip | freq | max rate (sdr_transceiver) | interface | support |
|---|---|---|---|---|---|
| STEMlab 125-14 | Zynq-7010, LTC2145-14 ADC 125 MSPS, AD9767 14-bit DAC [known] | to 60 MHz | 1.25 MSPS | GbE TCP | stock module plus the red-pitaya-notes sdr_transceiver SD-card image [known] |
| STEMlab 125-10 | Zynq-7010, 10-bit ADC/DAC [known] | same | same if a 125-10 build of sdr_transceiver is used [known: red-pitaya-notes targets 125-14 first; 125-10 build availability unverified] | GbE | needs a matching server image |
| SDRlab 122-16 | Zynq-7020, 16-bit 122.88 MSPS ADC [known] | ~to 60 MHz [known] | separate 122.88 server project with its own rate table [known, unverified] | GbE | the module may run but its hard-coded rate codes 0-5 would map to different actual rates [inferred]. Rate echo hides this. |

What breaks for a generic caller:
- Any rate outside the 6-value list silently becomes 20 kSPS.
- An out-of-range frequency is silently not tuned, but the getter shows the stale value, so a verify step catches it.
- TX timestamps and burst flags are ignored.
- A blocking TCP write can exceed the write timeout.
- Partial-send misalignment is possible.
- make() always succeeds, even with the board offline.

---------------------------------------------------------------------
#### 2. SoapyAirspyHF (DRV AirspyHF), RX only

```cells AirspyHF
make|Y|
unmake|Y|
enumerate|Y|
getDriverKey|Y|
getHardwareKey|Y|
getHardwareInfo|P|AirspyHF-1
getNumChannels|Y|
getStreamArgsInfo|Y|AirspyHF-2
setupStream|Y|AirspyHF-2
getStreamMTU|P|AirspyHF-2
activateStream|Y|
deactivateStream|Y|
closeStream|Y|
readStream|Y|AirspyHF-3
readStream.HAS_TIME|I|AirspyHF-3
readStream.timeout0|Y|AirspyHF-3
writeStream|D|
writeStream.HAS_TIME|D|
writeStream.END_BURST|D|
readStreamStatus|D|
setFrequency.overall|D|AirspyHF-4
setFrequency.OFFSET|D|AirspyHF-4
getFrequency|D|AirspyHF-4
listFrequencies|Y|
getFrequencyComponent.RF|Y|AirspyHF-4
getFrequencyComponent.BB|I|
getFrequencyComponent.CORR|I|
getFrequencyRange|D|AirspyHF-5
setSampleRate|P|AirspyHF-6
getSampleRate|P|AirspyHF-6
listSampleRates|Y|AirspyHF-6
getSampleRateRange|D|
setBandwidth|I|AirspyHF-7
getBandwidth|I|AirspyHF-7
listBandwidths|Y|AirspyHF-7
getBandwidthRange|D|
setGain|D|AirspyHF-8
getGain|D|AirspyHF-8
listGains|Y|AirspyHF-8
getGainRange|D|AirspyHF-8
getGainElementRange|Y|AirspyHF-8
hasGainMode|P|AirspyHF-8
setGainMode|P|AirspyHF-8
setAntenna|I|
getAntenna|Y|
listAntennas|Y|
listClockSources|D|
setClockSource|D|
getClockSource|D|
hasHardwareTime|D|
getHardwareTime|D|
setHardwareTime|D|
hasFrequencyCorrection|D|
setFrequencyCorrection|D|
hasDCOffsetMode|Y|
setDCOffsetMode|D|
setDCOffset|D|
hasIQBalance|D|
setIQBalance|D|
```
- **AirspyHF-1** Settings.cpp:111-123: the only key is `serial`. `serial` is assigned only when the `serial` arg is given (:53-67). If the device is opened by `airspyhf_open` without a serial, the value is uninitialised garbage.
- **AirspyHF-2** Streaming.cpp:52-76, :128-178: getStreamArgsInfo returns an empty list, and setupStream reads no args, so the two are consistent. Formats are any converter target of native CF32 (full scale 1.0). Only channel 0 is accepted. getStreamMTU = 65536 (bufferLength), but each readStream returns at most one libairspyhf transfer. The buffer is resized to `t->sample_count` (:105), so the MTU is an upper bound and not the chunk size.
- **AirspyHF-3** Streaming.cpp:217-321:
  - Data passes through a callback queue of 8 buffers.
  - Timeout 0 means `wait_for(0)`, which returns TIMEOUT when the queue is empty.
  - Overflow returns SOAPY_SDR_OVERFLOW once and drops the whole queue (:296-303).
  - flags is set to 0, plus MORE_FRAGMENTS on partial reads. HAS_TIME and timeNs are never set.
  - setFrequency and setSampleRate set resetBuffer, so queued samples are dropped on the next read.
  - A pending rate change stops and restarts the device inside readStream (:228-233).
- **AirspyHF-4** Settings.cpp:240-286: setFrequency("RF") truncates to a uint32 and calls `airspyhf_set_freq`. The return value is ignored. Other names are a silent no-op. getFrequency("RF") returns the cached `centerFrequency`, which is an echo of the truncated request. Other names return 0. The overall get and set are the base composite over ["RF"].
- **AirspyHF-5** Settings.cpp:274-286: the RF ranges are [9 kHz, 31 MHz] and [60 MHz, 260 MHz]. The overall range is the base, equal to the RF list.
- **AirspyHF-6** Settings.cpp:301-336, Streaming.cpp:195-198, :228-233: setSampleRate stores `uint32_t sampleRate = rate` (truncated) and marks it dirty. The value is applied only at activate or on the next readStream, and the `airspyhf_set_samplerate` return value is ignored at both places. getSampleRate echoes the stored value. listSampleRates comes from `airspyhf_get_samplerates()` on the device, so it is real. A rate not in that list is rejected by libairspyhf [known], the device keeps its previous rate, and getSampleRate still reports the requested value. The result is a silent mis-rate.
- **AirspyHF-7** Settings.cpp:338-353: setBandwidth and getBandwidth just call the base (no-op, return 0). listBandwidths is empty.
- **AirspyHF-8** Settings.cpp:169-234: gains exist only when compiled with HASGAINS (CMakeLists.txt:65-71, via `airspyhf_set_hf_att`) and only when that call succeeds at open (:75-81).
  - Elements: LNA range (0,6) is effectively on/off: value >= 3 means on, and the getter returns 0 or 6. RF range (-48,0,step 6) is an HF attenuator, rounded to 6 dB steps and stored as attenuation. Both getters return the cached values.
  - Without gains, listGains is empty and setGain is a no-op.
  - The overall setGain is the base RX distribution, LNA first then RF, and the overall range is (0,54).
  - hasGainMode returns true even without gains (:183-186), but setGainMode only acts when gains exist (AGC on/off through `airspyhf_set_hf_agc`). getGainMode echoes the cache.

**C. LO offset**
1. ["RF"] (Hz).
2. Overall setFrequency is not overridden, so the base Device.cpp:360-398 applies: RF = f+OFFSET.
3. There is no second component, so the remainder is dropped. With OFFSET=-1e6, the tuner centre is f-1 MHz and getFrequency returns f-1e6. Inside, libairspyhf already applies its own IF offset and DSP shift [known], which is invisible to Soapy.
4. The getters return the cache (AirspyHF-4).

**D. Rates**: The library reports the list: HF+ Dual Port and Discovery typically report 912k/768k/456k/384k/256k/192k, plus low rates such as 64k-36.6k with newer firmware [known]. 1083333.33 and 270833.33 are not available: setting them is silently ignored, and the getter echoes the requested value (AirspyHF-6). Use a listed rate (for example 768000 or 912000) and resample on the host. The device is RX only.

**E. Frequency**: the driver reports 9 kHz-31 MHz and 60-260 MHz with a gap from 31 to 60 MHz. These are fixed and not variant dependent (Settings.cpp:282-283). The Discovery's real HF range starts near 0.5 kHz [known]. No GSM band is covered.

**F. Interface**: USB2 (libairspyhf). The maximum is about 912 kSPS, or about 1 MSPS on some models [known]. The native format is CF32 delivered by the library. One RX channel, no TX.

**G. Capabilities**: getSettingInfo is empty, and writeSetting and readSetting do nothing (Settings.cpp:359-375). There are no sensors, GPIO or time functions.

**H. Native vs wrapper**: libairspyhf provides several controls that the wrapper does not expose: `airspyhf_set_calibration` (ppb), `airspyhf_set_lib_dsp`, `airspyhf_set_frontend_options` and bias-T, and `airspyhf_set_user_output` [known]. The callback carries no timestamp. The header is not installed here, so this is [known].

**I. Variants**: the code has no product or firmware checks. Only the HASGAINS build flag and the runtime success of `set_hf_att` matter.

| variant | freq | max rate | iface | support |
|---|---|---|---|---|
| HF+ (Dual Port) | 9 kHz-31 MHz, 60-260 MHz [known] | 768/912k [known] | USB2 | stock |
| HF+ Discovery | ~0.5 kHz-31 MHz, 60-260 MHz [known] | 912k [known] | USB2 | stock. The gain elements need a libairspyhf that has `set_hf_att`. |

What breaks: rates and frequencies are echoed rather than verified. hasGainMode=true even when the hardware has no gains.

---------------------------------------------------------------------
#### 3. SoapySDRPlay3 (DRV SDRPlay3), RX only

The driver key is **"SDRplay"** (Settings.cpp:155) and the registry name is "sdrplay" (Registration.cpp:182).

```cells SDRPlay3
make|Y|
unmake|Y|
enumerate|Y|SDRPlay3-1
getDriverKey|Y|SDRPlay3-1
getHardwareKey|Y|SDRPlay3-1
getHardwareInfo|Y|
getNumChannels|Y|SDRPlay3-1
getStreamArgsInfo|Y|SDRPlay3-2
setupStream|P|SDRPlay3-2
getStreamMTU|P|SDRPlay3-2
activateStream|Y|
deactivateStream|I|SDRPlay3-3
closeStream|Y|SDRPlay3-3
readStream|Y|SDRPlay3-4
readStream.HAS_TIME|I|SDRPlay3-4
readStream.timeout0|Y|SDRPlay3-4
writeStream|D|
writeStream.HAS_TIME|D|
writeStream.END_BURST|D|
readStreamStatus|D|
setFrequency.overall|P|SDRPlay3-5
setFrequency.OFFSET|I|SDRPlay3-5
getFrequency|P|SDRPlay3-5
listFrequencies|Y|
getFrequencyComponent.RF|Y|SDRPlay3-5
getFrequencyComponent.BB|I|
getFrequencyComponent.CORR|Y|SDRPlay3-5
getFrequencyRange|Y|SDRPlay3-6
setSampleRate|P|SDRPlay3-7
getSampleRate|Y|SDRPlay3-7
listSampleRates|Y|SDRPlay3-7
getSampleRateRange|P|SDRPlay3-7
setBandwidth|Y|SDRPlay3-8
getBandwidth|Y|
listBandwidths|Y|
getBandwidthRange|Y|
setGain|D|SDRPlay3-9
getGain|D|SDRPlay3-9
listGains|Y|SDRPlay3-9
getGainRange|D|SDRPlay3-9
getGainElementRange|Y|SDRPlay3-9
hasGainMode|Y|
setGainMode|Y|
setAntenna|P|SDRPlay3-10
getAntenna|Y|
listAntennas|Y|
listClockSources|D|SDRPlay3-11
setClockSource|D|SDRPlay3-11
getClockSource|D|
hasHardwareTime|D|
getHardwareTime|D|
setHardwareTime|D|
hasFrequencyCorrection|Y|
setFrequencyCorrection|Y|SDRPlay3-5
hasDCOffsetMode|Y|
setDCOffsetMode|P|SDRPlay3-12
setDCOffset|D|
hasIQBalance|D|
setIQBalance|D|
```
- **SDRPlay3-1** Registration.cpp:54-150: enumerate returns `serial` and `label`. For an RSPduo, one entry per `mode` (ST/DT/MA/MA8/SL). getHardwareKey returns the model (RSP1/1A/1B/2/RSPduo/RSPdx/RSPdx-R2), Settings.cpp:158-168. getNumChannels(RX) = 2 only for an RSPduo in Dual Tuner mode, otherwise 1. TX = 0 (:187-193).
- **SDRPlay3-2** Streaming.cpp:30-51, :232-274, :321-325: getStreamArgsInfo returns an empty list, and setupStream reads no args.
  - setupStream does not check direction: a TX setupStream returns an RX stream object.
  - Formats are CS16 (native, full scale 32767) and CF32, scaled with /32768.
  - MTU = 65536. Internally, a buffer is handed over only when it reaches about bufferLength/decimation (Streaming.cpp:108). For CF32 without decimation that is about 65536 samples, about 30 ms at 2.17 MSPS.
- **SDRPlay3-3** Streaming.cpp:385-394: deactivateStream is a no-op that returns 0, so streaming continues. Only closeStream stops it, through `sdrplay_api_Uninit` (:304-318). That loop retries every 10 s while an RSPduo slave is open.
- **SDRPlay3-4** Streaming.cpp:396-550:
  - Before activation, readStream sleeps timeoutUs and returns TIMEOUT.
  - With timeout 0, `wait_for(0)` returns TIMEOUT when the queue is empty.
  - A rate or format change, or an overflow, drops all buffers. An overflow returns OVERFLOW.
  - flags = 0, plus MORE_FRAGMENTS. No HAS_TIME, although the API supplies `firstSampleNum` ((local path):59).
- **SDRPlay3-5** Settings.cpp:684-776:
  - **The overall setFrequency is overridden** and calls setFrequency("RF", f, args) directly (:684-691), so **OFFSET and all other args are ignored**. The tuner lands on f exactly, not on f+OFFSET, and no error is raised.
  - RF out of range: logs a warning and returns (:707-711), so C API = 0.
  - The value is truncated to a uint32 and written into the API param struct. While streaming it is pushed with `sdrplay_api_Update`, waiting up to 500 ms for the callback. A failed update only logs.
  - Only the RX direction acts. TX is a silent no-op.
  - "CORR" sets `devParams->ppm`, which is skipped on an RSPduo slave (:739-747).
  - getFrequency overall = RF only (:751-755). Getters return the param struct values, which echo the truncated request.
- **SDRPlay3-6** Settings.cpp:786-806: the range is static: 1 kHz-2 GHz, or 10 kHz-2 GHz for RSP1. CORR has no range.
- **SDRPlay3-7** Settings.cpp:824-1061:
  - The requested rate is converted to **uint32**.
  - Allowed rates ≤ 2 MHz are only 62.5k/125k/250k/500k/1M/2M (low-IF, fs 6 MHz or 8 MHz for MA8, with decimation) and 96k/192k/384k/768k (zero-IF with decimation). Any other rate ≤ 2 MHz returns -1, logs "Sample rate unchanged" and returns, so the C API reports 0.
  - A rate > 2 MHz is taken as fsHz directly with no decimation. **There is no upper-bound check**, although getSampleRateRange advertises 2e6-10.66e6.
  - An RSPduo in a non-single mode allows only the 6 low-IF rates.
  - getSampleRate is computed from the param struct (fsHz/decimation, with an IF special case). It **throws** on inconsistent states (:916-923), and the C API then returns NAN.
  - The rate change also sets bwType from the rate (:841).
- **SDRPlay3-8** Settings.cpp:1067-1153: setBandwidth picks the largest enum ≤ bw from 200k/300k/600k/1.536M/5/6/7/8 MHz. bw = 0 means "derive from the sample rate". getBandwidth returns the enum value (cache). The 5-8 MHz values are hidden for an RSPduo in dual, master or slave mode.
- **SDRPlay3-9** Settings.cpp:536-678: the gain elements are **gain reductions**.
  - IFGR is gRdB, range (20,59). It is ignored with a warning while AGC is on (:583-595).
  - RFGR is the LNAstate index, range 0..3/8/9/27 by model.
  - The overall setGain is the base RX distribution (Device.cpp:292-316). For example setGain(40) gives IFGR=59 (maximum reduction) and RFGR=1, so **a higher "gain" means more attenuation**. The overall range is (0, 39+N).
- **SDRPlay3-10** Settings.cpp:199-487: setAntenna is a silent no-op for RSP1/1A/1B and for TX (:260-262). Names are per model.
- **SDRPlay3-11**: no clock API. The external reference is only available as a setting, `extref_ctrl` (RSP2 and RSPduo), Settings.cpp:1467-1498, :1673.
- **SDRPlay3-12** Settings.cpp:498-505: setDCOffsetMode sets both DCenable and IQenable but calls no `sdrplay_api_Update`, so it has no effect until the next Init.

**C. LO offset**
1. ["RF" (Hz), "CORR" (ppm)], Settings.cpp:778-784.
2. **Overridden.** The driver does not read OFFSET, and the base Device.cpp:360-398 is never reached (:684-691).
3. With the default composite, an OFFSET remainder would have gone into CORR (ppm). Because of the override, nothing goes there and the OFFSET is lost instead. With OFFSET=-1e6, the tuner is at f, and getFrequency returns f. A caller that mixes digitally by +1 MHz expecting the LO at f-1 MHz therefore ends up mistuned by 1 MHz, with no error.
4. Both getters return the param-struct cache (truncated request), not a hardware readback.

**D. Rates**: 1083333.33 becomes 1083333, which is ≤ 2 MHz and not in the table, so it is **refused silently** and the previous rate stays. The getter shows the old rate, so a verify step catches it. 270833.33 behaves the same way. Workarounds: 2166666.67 (13e6/6) becomes fsHz=2166666 (truncated, -0.31 ppm, zero-IF), and 4333333 (13e6/3) works the same way. Both can then be decimated on the host. The device is RX only.

**E. Frequency**: 1 kHz-2 GHz (RSP1 10 kHz), with no gaps reported. In the hardware, band and filter switching is internal [known].

**F. Interface**:
- Link: USB2 through the closed-source sdrplay_api service. Isochronous by default, or bulk if compiled with STREAMING_USB_MODE_BULK (CMakeLists.txt:42-45, Streaming.cpp:368-371).
- Maximum about 10.66 MSPS.
- Formats: native CS16 (14-bit ADC [known]), plus CF32.
- Channels: 1, or 2 on an RSPduo in DT mode. RX only.

**G. Capabilities**: settings exist, but there are no sensors, GPIO or time functions.
- `rfgain_sel`: only with RF_GAIN_IN_MENU.
- `iqcorr_ctrl`.
- `agc_setpoint` (dBfs).
- `extref_ctrl`: RSP2 and RSPduo.
- `biasT_ctrl`.
- `rfnotch_ctrl` (FM/MW notch).
- `dabnotch_ctrl`.
- `hdr_ctrl`: RSPdx and RSPdx-R2.

All are at Settings.cpp:1265-1620 (write at :1623-1865, read at :1866-1950).

**H. Native vs wrapper**: the native API offers several things the wrapper hides or degrades:
- `fsHz` is a double (sdrplay_api_dev.h:19), but the wrapper truncates it to uint32.
- `syncUpdate` (sample-synchronous parameter changes, sdrplay_api_dev.h:20/41) is not exposed.
- `firstSampleNum` sample counter: unused.
- Overload events are only acknowledged (Streaming.cpp:173-186) and never reported to the caller.
- `ppm` is exposed.

**I. Variants** (hwVer checks throughout Settings.cpp):

| variant | freq (driver) | max rate | iface | notes |
|---|---|---|---|---|
| RSP1 | 10 kHz-2 GHz | 10.66 MSPS | USB2 | RFGR 0-3, single antenna |
| RSP1A / RSP1B | 1 kHz-2 GHz | 10.66 | USB2 | RFGR 0-9, bias-T, notches |
| RSP2 | 1 kHz-2 GHz | 10.66 | USB2 | Antenna A/B/Hi-Z, extref |
| RSPduo | 1 kHz-2 GHz | 10.66 single tuner; 2 MSPS output in dual/master/slave | USB2 | modes ST/DT/MA/MA8/SL; 2 RX channels in DT |
| RSPdx / RSPdx-R2 | 1 kHz-2 GHz | 10.66 | USB2 | Antenna A/B/C, RFGR 0-27, HDR |

Support: stock module plus the proprietary sdrplay_api service [known].

What breaks for a generic caller:
- OFFSET is silently ignored.
- Gain works as attenuation.
- Rates off the table are refused silently.
- deactivateStream does not stop streaming.
- getSampleRate can throw.

---------------------------------------------------------------------
#### 4. SoapyNetSDR (DRV NetSDR), RX only

**const issue verified**: SoapyNetSDR.hpp:141 and :143 declare `double getFrequency(int, size_t)` and `double getFrequency(int, size_t, const std::string&)` **without `const`**. The definitions at NetSDR_Settings.cpp:617 and :640 are also non-const. The base virtuals are `const` (SoapySDR-core/SoapySDR/include/SoapySDR/Device.hpp:829, :838), so the driver functions do **not override** them; they only hide them, and nothing marks them `override`.

The C API calls through `const SoapySDR::Device*` (DeviceC.cpp:513-525):
- `SoapySDRDevice_getFrequency` reaches the base Device.cpp:403-414. That sums `this->getFrequency(dir,ch,"RF") const`, which resolves to the base Device.cpp:416-419, so it **always returns 0.0** with no error.
- `SoapySDRDevice_getFrequencyComponent` (any name) also returns **0.0**.

The driver's real hardware readback (it queries the radio over TCP, :617-662) is unreachable through Soapy.

```cells NetSDR
make|P|NetSDR-1
unmake|Y|
enumerate|Y|NetSDR-1
getDriverKey|Y|NetSDR-1
getHardwareKey|Y|NetSDR-1
getHardwareInfo|I|NetSDR-1
getNumChannels|Y|
getStreamArgsInfo|D|NetSDR-2
setupStream|P|NetSDR-2
getStreamMTU|Y|NetSDR-2
activateStream|P|NetSDR-3
deactivateStream|Y|NetSDR-3
closeStream|I|NetSDR-3
readStream|P|NetSDR-4
readStream.HAS_TIME|I|NetSDR-4
readStream.timeout0|P|NetSDR-4
writeStream|D|
writeStream.HAS_TIME|D|
writeStream.END_BURST|D|
readStreamStatus|D|
setFrequency.overall|P|NetSDR-5
setFrequency.OFFSET|I|NetSDR-5
getFrequency|D|NetSDR-6
listFrequencies|Y|
getFrequencyComponent.RF|D|NetSDR-6
getFrequencyComponent.BB|D|NetSDR-6
getFrequencyComponent.CORR|D|NetSDR-6
getFrequencyRange|Y|NetSDR-7
setSampleRate|Y|NetSDR-8
getSampleRate|Y|NetSDR-8
listSampleRates|P|NetSDR-8
getSampleRateRange|D|NetSDR-8
setBandwidth|P|NetSDR-9
getBandwidth|P|NetSDR-9
listBandwidths|P|NetSDR-9
getBandwidthRange|D|
setGain|P|NetSDR-10
getGain|P|NetSDR-10
listGains|Y|
getGainRange|Y|NetSDR-10
getGainElementRange|Y|
hasGainMode|D|
setGainMode|I|
setAntenna|I|
getAntenna|Y|
listAntennas|Y|
listClockSources|D|
setClockSource|D|
getClockSource|D|
hasHardwareTime|D|
getHardwareTime|D|
setHardwareTime|D|
hasFrequencyCorrection|D|
setFrequencyCorrection|D|
hasDCOffsetMode|D|
setDCOffsetMode|D|
setDCOffset|D|
hasIQBalance|D|
setIQBalance|D|
```
- **NetSDR-1** NetSDR_Settings.cpp:17-183, NetSDR_Registration.cpp:54-89:
  - make **requires** `netsdr=host:port` (`args.at` throws otherwise, :41). It connects over TCP, retrying up to 10 times with 4 s sleeps when the connection is refused (:242-258).
  - It **binds UDP port 50000 on INADDR_ANY** (:61-72), so only one instance per host can run.
  - It identifies the product by ID (:89-105) and prints its info to stderr.
  - enumerate uses UDP broadcast discovery (ports 48321/48322, Registration.cpp:31-32) and returns name, serial, label and netsdr.
  - getDriverKey = "netSDR" and getHardwareKey = "NetSDR" for all variants (:664, :734). getHardwareInfo is empty (:739-746).
- **NetSDR-2** NetSDR_Streaming.cpp:9-25, :260-283: setupStream reads no args and ignores channels. For TX or any format other than CF32 it **returns NULL without throwing**, so the C API gives NULL with no error text. getStreamArgsInfo is not defined. MTU = datasize: 240 below 1.333 MSPS (24-bit packets), otherwise 256. Formats: CF32 only, native CF32 with full scale 1.0.
- **NetSDR-3** :157-172, :241-258: activateStream ignores flags, timeNs and numElems and always returns 0. It sends "start", choosing 24-bit mode when rate ≤ 1333333. The transaction result is ignored. deactivateStream sends "stop". closeStream does nothing.
- **NetSDR-4** :174-239, :27-155:
  - The UDP socket is blocking. readStream first drains its 1-packet carry buffer, then calls `select(timeoutUs)`. With timeout 0 and no packet ready, it returns the partial count or TIMEOUT.
  - Once **one** packet is readable, it loops on blocking `recvfrom` until all remaining whole packets are read (:217-224). It **ignores the timeout** and can block indefinitely: processUDP returning ≤ 0 never advances nn (FIXME at :219).
  - Packet loss is printed to stdout and not reported (:48-51).
  - No flags or time are set.
  - The data path accepts 16-bit (header 0x8404/0x8204) and 24-bit (0x85A4/0x8184) packets.
- **NetSDR-5** :407-451:
  - The **overall setFrequency is overridden** and ignores args, so **OFFSET is ignored**, and it also ignores direction.
  - The value is truncated to a uint32 and sent as the NCO frequency. The transaction result is ignored.
  - setFrequency(name, ...) ignores the name, so setting "CORR" or "BB" re-tunes the NCO to that value.
- **NetSDR-6**: the non-const getters are hidden (see above). Through the C API, getFrequency and getFrequencyComponent always return 0.0. A verify-by-getter check will always fail.
- **NetSDR-7** :674-722: the range list is queried from the radio once in the constructor (:182). Range overloads ignore the name. A variant with converter options reports several ranges [known].
- **NetSDR-8** :452-505, :754-774, :823-829: setSampleRate sends the rate as a uint32. **The radio replies with the rate it actually set**, which is cached in `_sample_rate`, so getSampleRate is a real readback. A mismatch is printed to stderr only. A failed transaction throws. If streaming, the radio is stopped and restarted around the change. listSampleRates is a hard-coded list (20k..2M), not the device's grid. getSampleRateRange is not defined, so the base builds discrete ranges from that list.
- **NetSDR-9** :357-383, :612-615, :831-836: only 0 (automatic filter by NCO) and 34e6 (bypass) are recognised. Any other value sends the "auto" filter code while `_bandwidth` keeps its old value, so getBandwidth reports something that is not in effect. listBandwidths lists only 34e6.
- **NetSDR-10** :563-605, :776-821: the overall and named setGain both map to 4 attenuator steps (0/-10/-20/-30 dB; SDR-IQ uses a different code table). getGain returns the requested value, not the quantised one (the hardware query is commented out at :797-818). Range is (-30,0).

**C. LO offset**
1. ["RF"] (Hz), :838-843.
2. **Overridden** (:429-451). OFFSET is not read.
3. The OFFSET is lost. With OFFSET=-1e6 the NCO is at f, while a caller expecting f-1 MHz is 1 MHz off. The readback returns 0 in all cases, so the mistune cannot be seen.
4. The driver's own getters read the hardware over TCP, but they are unreachable (NetSDR-6). The C API returns 0.0.

**D. Rates**: the radio rounds the request to its own grid. For NetSDR and SDR-IP that is roughly 80 MHz/N, and for SDR-IQ 66.666 MHz/N [known; check the RFSPACE interface spec for the exact N constraint]. Because the reply is cached, getSampleRate tells the truth.
- 1083333.33 → 1083333 requested. 80e6/1083333 = 73.85 is not an integer, so the rate is not exact. The actual value is whatever the radio reports, for example 1.081 M or 1.111 M [inferred].
- 270833.33 → 80e6/270833 ≈ 295.4, so it is also inexact [inferred].

RX only.

**E. Frequency**: the device reports the ranges, typically 0-34 MHz on NetSDR and SDR-IP, 0-30 MHz on SDR-IQ, and extended ranges with converter boards [known]. No GSM band.

**F. Interface**: TCP control (default device port 50000 [known]) and UDP data to local port 50000. Packets are 1028 B (256 × 16-bit I/Q) or 1444 B (240 × 24-bit I/Q). The maximum is about 2 MSPS (list maximum). The NetSDR can do dual channel with the X2 option, but `_nchan` is hard-coded to 1 (:23), so only 1 channel is used. getFullDuplex = false.

**G. Capabilities**: none. No sensors, settings, GPIO or time functions. The constructor only prints the X2/U/D/R/S option bits (:111-126).

**H. Native vs wrapper**: there is no native library, only the RFSPACE TCP/UDP protocol. The wrapper hides the following:
- the real rate is visible, but the real frequency readback is unreachable (NetSDR-6);
- the 24-bit and 16-bit mode choice cannot be overridden;
- the UDP sequence numbers (usable as a sample counter) are not turned into timestamps;
- the dual-channel and X2 modes, the hardware-triggered pulse mode (`if (0)` at :531-535) and the AGC are not exposed.

**I. Variants** (product ID checks at :95-102):

| variant | ADC | freq | max rate | iface | support |
|---|---|---|---|---|---|
| SDR-IQ (0x5affa500) | 14-bit 66.67 MHz [known] | 0-30 MHz [known] | ~196 kSPS [known] | USB, needs a TCP server such as CuteSDR `siqs` (comment :12) | stock module via a server |
| SDR-IP (0x53445203) | 16-bit 80 MHz [known] | 0-34 MHz | 2 MSPS | Ethernet | stock |
| NetSDR (0x53445204) | 16-bit 80 MHz [known] | 0-34 MHz, more with options | 2 MSPS | Ethernet | stock; X2 dual channel not exposed |
| CloudIQ (0x434C4951) | [known: low-cost NetSDR-protocol radio] | per device | per device | Ethernet | stock |

What breaks for a generic caller:
- The frequency getters always return 0.
- OFFSET is ignored.
- A non-CF32 or TX setupStream returns NULL with no error.
- readStream can block despite timeout 0.
- UDP port 50000 is fixed, so only one instance per host.

---------------------------------------------------------------------
#### 5. SoapyAudio (DRV Audio), RX only (sound-card I/Q)

```cells Audio
make|P|Audio-1
unmake|Y|
enumerate|P|Audio-1
getDriverKey|Y|
getHardwareKey|Y|
getHardwareInfo|Y|
getNumChannels|Y|
getStreamArgsInfo|Y|Audio-2
setupStream|Y|Audio-2
getStreamMTU|Y|Audio-2
activateStream|Y|Audio-3
deactivateStream|Y|
closeStream|Y|
readStream|P|Audio-3
readStream.HAS_TIME|I|Audio-3
readStream.timeout0|Y|Audio-3
writeStream|D|
writeStream.HAS_TIME|D|
writeStream.END_BURST|D|
readStreamStatus|D|
setFrequency.overall|D|Audio-4
setFrequency.OFFSET|D|Audio-4
getFrequency|D|Audio-4
listFrequencies|Y|
getFrequencyComponent.RF|Y|Audio-4
getFrequencyComponent.BB|I|
getFrequencyComponent.CORR|I|
getFrequencyRange|D|Audio-4
setSampleRate|P|Audio-5
getSampleRate|P|Audio-5
listSampleRates|Y|Audio-5
getSampleRateRange|D|
setBandwidth|I|
getBandwidth|I|
listBandwidths|Y|
getBandwidthRange|D|
setGain|I|Audio-6
getGain|D|Audio-6
listGains|Y|Audio-6
getGainRange|D|Audio-6
getGainElementRange|P|Audio-6
hasGainMode|I|Audio-6
setGainMode|I|Audio-6
setAntenna|I|
getAntenna|Y|
listAntennas|Y|
listClockSources|D|
setClockSource|D|
getClockSource|D|
hasHardwareTime|D|
getHardwareTime|D|
setHardwareTime|D|
hasFrequencyCorrection|D|
setFrequencyCorrection|D|
hasDCOffsetMode|Y|
setDCOffsetMode|D|
setDCOffset|D|
hasIQBalance|D|
setIQBalance|D|
```
- **Audio-1** Registration.cpp:29-97, Settings.cpp:31-66: enumerate lists RtAudio input devices with `device_id` = **loop index i**, but RtAudio 6 device IDs start at 129 (RtAudio/RtAudio.cpp:644, `getDeviceIds` at Registration.cpp:35). The constructor and `inputParameters.deviceId` (Streaming.cpp:168) then use that index as an ID, so they may pick no device or the wrong one [inferred]. make throws if `device_id` is missing. The optional hamlib rig args (`rig`, `rig_rate`, `rig_port`) need USE_HAMLIB, which is OFF by default (CMakeLists.txt:18).
- **Audio-2** Streaming.cpp:47-75, :126-218: the advertised stream arg `chan` matches what setupStream reads. **The default `mono_l` gives Q = 0**, a real-only signal. Pass `chan=stereo_iq` or `chan=stereo_qi` for I/Q. Formats are CS8, CS16 and CF32. getNativeStreamFormat claims CS16 with full scale 65536 (:42-45), but RtAudio is opened as FLOAT32 (:238), so both the native format and the full scale are misreported. MTU = 2048.
- **Audio-3** :220-253, :271-311, :628-675: activateStream throws when RtAudio openStream fails (for example an unsupported rate), and the C API returns STREAM_ERROR. readStream **returns 0 (not TIMEOUT) when the stream is not running**. With timeout 0 it returns TIMEOUT when the queue is empty. An overflow returns OVERFLOW. A rate change re-opens RtAudio inside readStream, and errors from that are ignored (:283-293). The RtAudio `streamTime` is available in the callback (:90) but is not used, so there is no HAS_TIME.
- **Audio-4** Settings.cpp:246-301: "RF" is only stored (uint32), unless a hamlib rig is active, in which case the rig is tuned and read back (:258-264, :272-276). getFrequency echoes the stored value. The range is a fake 0-6 GHz. The overall get and set are the base composite over ["RF"].
- **Audio-5** Settings.cpp:316-346: setSampleRate stores a uint32 (echo). It is applied only when RtAudio opens. listSampleRates comes from the RtAudio device info. The Pulse backend supports 8k-192k (RtAudio.cpp:9121-9122).
- **Audio-6** Settings.cpp:184-240: listGains is empty, so the overall setGain is a no-op. setGain("AUDIO") stores the value, but nothing applies it. getGain(name) compares `substr(0,2) == "AUDIO"`, which is never true, so it always returns 0 (:229). The range is (0,100) for any name. hasGainMode=true, but agcMode is only stored.

**C. LO offset**
1. ["RF"] (Hz, nominal).
2. Not overridden, so the base applies: RF = f+OFFSET.
3. There is no next component. With OFFSET=-1e6 the stored RF value is f-1e6, which only matters when hamlib tunes a rig, and then the rig really moves by -1 MHz.
4. The getters return the cache, or the rig readback when hamlib is active.

**D. Rates**: only the sound-card rates are available, for example 48k, 96k and 192k. 1083333 and 270833 make RtAudio openStream fail, so activate throws [inferred from Audio-3]. The getter echoes the requested value.

**E. Frequency**: no RF of its own, 0-6 GHz fake.

**F. Interface**: RtAudio (Pulse by default, ALSA or JACK optional, CMakeLists.txt:115-143). Stereo I/Q over a sound card. RX only.

**G. Capabilities**: one setting, `sample_offset` (-2..2 L/R sample skew, Settings.cpp:369-398), plus the hamlib rig keys when built with hamlib.

**H. Native vs wrapper**: the RtAudio buffer size, the device ID and the stream time are available natively but not exposed.

**I. Variants**: any sound card. The rate is limited by the card and backend.

---------------------------------------------------------------------
#### Others / TX-capable devices not in our list (one line each)
- **LibreSDR / AntSDR (E200/E310) / Pluto clones**: Zynq + AD9361/AD9363 boards running Pluto-compatible firmware. They are used through **SoapyPlutoSDR** (libiio) and behave like the Pluto, TX included [known].
- **SoapyFCDPP** (present): FUNcube Dongle Pro+, **RX only** (SoapyFCDPP/SoapyFCDPP/SoapyFCDPP.cpp:55-58), using ALSA audio plus HID control (SoapyFCDPP/README.md).
- **SoapyOsmo** (present): wraps gr-osmosdr backends as Soapy drivers (SoapyOsmo/GrOsmoSDRRegister.in.cpp:92). It builds OsmoSDR, MiriSDR and FreeSRP by default. FreeSRP (AD9364) is TX-capable [known]. The RTL, HackRF, bladeRF, RFSPACE, Airspy and RedPitaya backends are OFF by default (SoapyOsmo/CMakeLists.txt:348-430) because native Soapy modules exist for them.
- **SoapyMultiSDR** (present): a meta-driver ("multi") that combines several Soapy devices into one multi-channel device (SoapyMultiSDR/README.md, Registration.cpp:152). Its TX capability depends on the underlying devices.
- **Other TX-capable Soapy modules outside soapy-src** [known]:
  - SoapyCaribouLite: Raspberry Pi HAT, AT86RF215, TX up to ~6 GHz.
  - SoapyIris: Skylark Iris-030.
  - SoapySidekiq: Epiq.
  - SoapyXTRX (libxtrx is in soapy-src but belongs to another group).
  - SoapyRemote: network bridge, carries TX for any remote device.
