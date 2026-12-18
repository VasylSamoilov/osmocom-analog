# Real Palm VII vs osmocom base, 2026-12-15 00:12–00:52

- Base: tools/mobitex/sdr/base-run.sh (B210, DL ch 3981 = 939.7625 MHz, UL ch 861 = 900.7625 MHz, TX gain 40, base 1 area 1), osmocom with the
  CFlags-2 filler fix and the idle-tick clock fix. Log + uplink IQ: run-20261215-001213/.
- Palm VII (unactivated, GMAN 0x23): Diagnostics showed Base Station 1/1, Signal 100 % (locked on our base).
- RTL-SDR uplink recording (900.7625 MHz, -p 4): rtl-20261215-001536/ (1.024 MS/s cu8, 2212 s).
- **5 uplink bursts on our channel** (bursts.txt; cut-outs in bursts/), 54–55 ms, ~41 dB SNR, −0.6 kHz:
  t = 339.07, 586.07, 1112.59, 1196.10, 1199.61 s after 00:15:36 (≈ 00:21:15, 00:25:22, 00:34:08, 00:35:32, 00:35:35).
  FSK ±2.5 kHz at 8 kb/s; 4 of 5 contain the **mobile bitsync 0x3333 followed by frame sync 0xB433** → Mobitex uplink frames
  from the Palm (≈437 bits ≈ preamble + sync + header + 1 block).
- osmocom's own receiver (B210) decoded **none** of them ("Signal received: 2"); osmocom decoding the RTL cut-outs (direction mobile)
  also found nothing. → next fix is osmocom's uplink receiver, not the Palm.
- B210 clock against NTP at the end: −4.6 ppm (±30 ppm uncertainty over 40 min) — consistent with "ppm about 4"; try --sdr-ppm 4.6.
- Full recordings deleted 2026-12-15 (disk space); kept: bursts/ (0.7 s cu8 cut-outs around each burst), base.log.
- Stopped at the user's request ("transmitter battery don't hold"): Palm VII transmitter NiCd needs charging.

## Burst decode (tools/mobitex/burstdec: bits.py → pydec.py F8E7 2A5D *.bits), 2026-12-15
Header (all 5): base 1, area 1, CFlags 0. Block 0 after descrambling (seed 0x1E, started after the header):
| burst | CRC | link control |
|---|---|---|
| 1112.593 | ok | 00 00 2b 06 0e 01 00 00 … |
| 1199.613 | ok (6 FEC corr.) | 00 00 2a 06 0e 01 01 00 … |
| 339.074 / 586.072 / 1196.098 | bad (8–11 FEC) | same structure, MAN 2a/2b |
→ MAN = 0x00002A / 0x00002B (temporary GMAN, re-drawn per net open), frame id 0x06 = **ABD (access request, data)**,
seq 14, block length 1. The Palm (Activate) asks for access to send a longer message (osmocom --max-access 1).
Next for the base: answer ABD with the access grant (check numbering: osmocom ATD=0x08/ATL=0x09, MobyMon/real data 9 = ATD).
The C harness (dec.c, linking frame.o) does NOT descramble: its mobitex_t layout differs from frame.o's (config defines) — use pydec.py.
