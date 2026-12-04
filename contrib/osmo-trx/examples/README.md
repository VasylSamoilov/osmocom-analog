# osmo-trx-sdr example configurations

These are the configurations that ran (2026-12):

| file | what |
|---|---|
| `osmo-trx-sdr-pi-rpitx-rtl.cfg` | Raspberry Pi 4: rpitx TX on GPIO4, an RTL-SDR RX. 1 sps, `--trx-startup-measure` (the RX must hear our TX), `--trx-afc 6000`. Run as root (rpitx). Phones register and calls work. |
| `osmo-bts-trx-pi.cfg` | The osmo-bts-trx next to it. Set `oml remote-ip` to your BSC; the cell is ARFCN 10 (GSM-900). |
| `osmo-trx-sdr-b210.cfg` | An Ettus B210 through libsdr (UHD for RX and TX: the TX timeline comes from the device clock). 4 sps. Add `--sdr-device-args serial=...` for one device of several. |
| `osmo-trx-sdr-iq-files.cfg` | No hardware: RX from an IQ file, looped (`rx.cf32`, complex float32 at 1083333 S/s, centred on the uplink), TX into `tx.cf32`. |

osmo-trx-sdr is built from osmo-trx with `./configure --with-libsdr=<a built osmocom-analog tree>`; in this tree `contrib/osmo-trx/build.sh` does it from the subtree `contrib/osmo-trx/osmo-trx` (after osmocom-analog's own build). The VTY (4237) and CTRL (4236) ports are osmo-trx's defaults: a second osmo-trx on the same host needs its own (`line vty` / `bind 127.0.0.1 <port>`, `ctrl` / `bind 127.0.0.1 <port>`) and its own `base-port`. The libsdr device options go on the `dev-args` line, together with the device's own options:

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
