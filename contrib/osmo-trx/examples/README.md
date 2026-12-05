# osmo-trx-sdr example configurations

These are the configurations that ran (2026-12):

| file | what |
|---|---|
| `osmo-trx-sdr-pi-rpitx-rtl.cfg` | Raspberry Pi 4: rpitx TX on GPIO4, an RTL-SDR RX. 1 sps, `--trx-startup-measure` (the RX must hear our TX), `--trx-afc 3000`, RX gain 20. Run as root (rpitx). Phones register, calls work at any time after the start, SMS both ways (2026-12-05). |
| `osmo-bts-trx-pi.cfg` | The osmo-bts-trx next to it. Set `oml remote-ip` to your BSC; the cell is ARFCN 10 (GSM-900). `osmotrx maxdly 40` / `maxdlynb 20`: the RACH / normal-burst delay osmo-bts accepts (the tested values). |
| `osmo-trx-sdr-b210.cfg` | An Ettus B210 through libsdr (UHD for RX and TX: the TX timeline comes from the device clock). 4 sps. Add `--sdr-device-args serial=...` for one device of several. |
| `osmo-trx-sdr-iq-files.cfg` | No hardware: RX from an IQ file, looped (`rx.cf32`, complex float32 at 1083333 S/s, centred on the uplink), TX into `tx.cf32`. |

**A device without TX time stamps needs `--trx-startup-measure`** (or a measured `--trx-timing-adj`): UHD with `--sdr-timestamps 0`, SoapySDR at a GSM rate (its time stamps need a whole number of ns per sample), a Pluto, any split of two devices. libsdr then paces TX by the device's send() and measures the device's buffer (what send() takes before it first blocks: about 63000 samples, 58 ms, on a B210 at 4 sps), but not the rest of the TX path: about 0.4-0.55 ms more on a B210, the same at every start. Only a loop back measures that; without one the TX is that far off the RX (about 110-150 symbols: a phone gets through RACH but not SDCCH). The RX must hear our TX for it (an antenna near, or a cable with an attenuator). UHD with time stamps (the default) is exact without it.

At 1 sps the SDR rate should be a whole multiple of the DSP rate (270833 S/s: 1083332, not 1083333): a rational resampler between them stalled osmo-trx's clock on a B210.

An RTL-SDR through SoapySDR (SoapyRTLSDR) reads in 120 ms chunks by default; `--sdr-rx-stream-args bufflen=32768` makes them smaller and cuts osmo-trx's latency from 52 to 30 frames (split B210 TX + RTL RX, measured 2026-12-04; with it no late samples from the start). The native RTL driver (`--sdr-rx-rtl`, its buffer `--sdr-rtl-buffer`) does not need it.

osmo-trx-sdr is osmo-trx with a libsdr device, in its own repository: https://github.com/VasylSamoilov/osmo-trx, branch `libsdr` (a fork of osmocom/osmo-trx; its master is upstream's). Known good with this tree: osmo-trx dada622 with osmocom-analog d6bd4d5 (2026-12-05). It is built with `./configure --with-libsdr=<a built osmocom-analog tree>`; `contrib/osmo-trx/build.sh` does it after osmocom-analog's own build: it clones or fetches the branch into its build directory, or copies a local checkout given with `--osmo-trx DIR`. The VTY (4237) and CTRL (4236) ports are osmo-trx's defaults: a second osmo-trx on the same host needs its own (`line vty` / `bind 127.0.0.1 <port>`, `ctrl` / `bind 127.0.0.1 <port>`) and its own `base-port`. The libsdr device options go on the `dev-args` line, together with the device's own options:

| option | what |
|---|---|
| `--trx-timing-adj <samples>` | TX later (+) or earlier (-) than the RX clock |
| `--trx-startup-measure` | at start the RX listens to our TX: sets the TX timing and the RX trim, then checks them |
| `--trx-afc <Hz>` | the RX follows the bursts' frequency offset, at most this far |
| `--trx-buffer-ms <ms>` | libsdr's buffer |
| `--trx-latency <frames>` | the transceiver's latency |
| `--trx-rssi-offset <dB>` | the RSSI offset |
| `--trx-loopback-measure` | the RX hears our TX (a cable): logs the lag and the frequency |
| `--trx-rx-freq <Hz>` | the RX on this frequency (a loop back) |

The two startup and AFC options are described further at the top of `Transceiver52M/device/libsdr/SdrDevice.h`.
