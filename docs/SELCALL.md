# selcall: selective calling

`selcall` sends and receives selective calls on an FM channel: the
sequential tone sets (one tone per digit) and the German BOS 5-Ton-Folge
with its siren functions. It replaces `5-ton-folge` (src/fuenf).

## Use

Send a call of a tone set (TX is the default; -T, -R or both):

    selcall -k 101 -Y ccir1 12345

Receive: without `-Y` the receiver listens to every tone set and to BOS
at once and reports each call with the sets that read it:

    selcall -k 101 -R

    Received call '33417' (zvei1, pzvei); or '3F417' (zvei2, zvei2-tait, zvei3-tait); ...

Readings are ordered: fewer special tones first (a call is mostly digits),
then the order of `-Y list` (the more common set first). Sets that share
their tones cannot be told apart by one call; sets with the same tones and
different tone periods are (CCIR-1 100 ms, CCIR-2 70 ms, EEA 40 ms).

`-Y list` shows every set with its tones, timing and sources. `-Y <set>`
sends and receives that set only. Without `-Y` the program sends the BOS
5-Ton-Folge with the function of `-F`, as 5-ton-folge did.

A call is the digits dialed (and the set's special tones A-D, F); the
second of two equal digits is sent as the repeat tone (E). After the
tones the channel stays open and the caller talks to the called radio
(as after a BOS 'Ruf'); hanging up ends it. `-S` scans a range of calls
(tones only).

## Tone sets

| Set | Tones | Period | Sources |
|---|---|---|---|
| zvei1 | 0..9 2400, 1060..2200; E 2600 | 70 ms | TR BOS 03/2000 A 3; CMX7141, CMX813, Tait T2000 (A-F) |
| zvei2 | ZVEI digits; E 970 | 70 ms | CMX7141, CMX813, Midian |
| zvei2-tait | as zvei2, B 825 | 70 ms | Tait T2000 |
| zvei2-wavecom | lowered digits; E 2400 | 70 ms | Wavecom decoder help (secondary) |
| zvei3-tait | ZVEI digits; E 970 | 70 ms | Tait T2000 |
| pzvei | ZVEI digits; E 2600 | 70 ms | CMX813, Tait T2000, Midian |
| dzvei (zvei3 of CML, modified-zvei) | lowered digits 2200, 970..2000; E 2400 | 70 ms | CMX813, Tait T2000, Midian; Motorola R2001D |
| ccir1 (ccir) | 1981, 1124..1860; E 2110 | 100 ms | ITU-R M.257-3; CMX7141, CMX813, Tait (A-F) |
| ccir2 | as ccir1 | 70 ms | Midian, Connect, Motorola R2001D |
| eea | CCIR digits; C 2247, F 2400 | 40 ms | CMX7141, CMX813 |
| eea-tait | CCIR digits; C 2400, F 2247 | 40 ms | Tait T2000, Midian |
| eia | 600, 741..1869; E 459 | 33 ms | CMX7141, CMX813, Motorola R2001D |
| natel | 1633, 631..1477; E 1805; A-D, F | 70 ms | Tait T2000, Midian, Connect |
| modat | 637.5 + 150 n; E 487.5 (7 digits) | 40 ms | Connect, Midian |
| euro | 979.8..470.8; E 1062.9 (6 digits) | 100 ms | Connect, Midian (the network: program eurosignal) |

Where documents differ, each version is its own set, named by its source.
MODAT and EURO have digits and the repeat tone only: their special tones
are given by one secondary source only. NATEL's special tones are Tait's
and Midian's (they agree; Wavecom's differ). dzvei is CML's "ZVEI3/DZVEI"
(CMX813); Midian's own ZVEI3 column differs (A 885 Hz, B-F blank). The
tables were checked value by value against the documents (2026-12-09).

Documents:

- ITU-R M.257-3 (10/95): https://www.itu.int/dms_pubrec/itu-r/rec/m/R-REC-M.257-3-199510-W!!PDF-E.pdf
- TR BOS "Geraete fuer die Funkalarmierung" (03/2000): https://dhpol.de/microsite/pti/medien/downloads/richtlinien/richtlinien/tr-bos-digitale-funkalarm/Analoge_Funkalarmierung_002.pdf
- CML CMX7131/CMX7141 datasheet (2013): https://www.cmlmicro.com/Content/Downloads/CMX7131_7141_FI8_ds.pdf
- MX-COM CMX813 (2000), CML CMX881 (2002), CML FX203 (1998) datasheets
- Tait T2000 Programming Application User's Manual (2002), Table 2: https://manuals.repeater-builder.com/2004/T2000/T2000%20programming%20manual/T2000%20Programming%20Application%20User's%20Manual.pdf
- Midian "Tone signaling charts": https://www.sigidwiki.com/images/f/f3/Tone-signaling-charts.pdf
- Connect Systems paging terminal Programming Manual (2003): https://www.sigidwiki.com/images/a/a4/Programming_Manual.pdf
- Motorola R2001D maintenance manual 68P81060E20, Table 1-2, Fig. 1-2
- Wavecom decoder online help (zvei2-wavecom only; secondary)

## Receiver

The receiver does not depend on the signal level: every few ms it looks at
the last window of audio (8 kHz) and takes a tone when it holds at least
half the window's energy and stands four times above the set's other tones.
The tone's frequency is measured from its phase advance between two steps
and must be within the set's tolerance (ZVEI-1 +-2 %: TR BOS B 5.1; the
other ZVEI sets +-1.5 %, CCIR and EEA +-1 %, EIA +-16 Hz: Midian, FX203;
MODAT, EURO and NATEL have none in their sources, 1 % and 1.5 % are
used). A run of one tone is a digit when its length fits the set's tone
period with the encoder's tolerance and 10 ms for the measurement; for
ZVEI-1 that is TR BOS's decoder window, not under 50 or over 90 ms. The
window is long enough to tell the set's closest tones apart and at most
0.6 of the tone; the step at most a twelfth of the tone.

The BOS functions (the siren tone pairs after the call) are still decoded
by the old BOS decoder when no set is given.

## Tests (2026-12-09)

- Every set: calls with all its tones, repeats and neighbouring tones,
  encoder to decoder, at 0.5 % frequency error: all decoded at 20 dB SNR
  (0-4 kHz band); at 3 dB all but EIA (33 ms) and MODAT (40 ms), which
  need about 6..10 dB.
- No calls from 600 s of white noise through all sets, nor from two
  recorded dispatch channels (speech, tones).
- Real recordings: an off-air ZVEI call (467.55 MHz, sigidwiki): 27 calls
  '12345' (the old BOS decoder: none, the tones were too weak for its level
  threshold and digit 1, 1060 Hz, below its band); a ZVEI-1 call with
  siren tone (Wikimedia Commons): '88022' twice (old: none); a CCIR
  baseband clip: 'A12345'.
- BOS: the TX of -F 0..7 is byte identical to 5-ton-folge; its decoder
  gives the same lines on a noise ladder (the old decoder loses the call
  at 10 dB CNR, the tone sets read it down to 3 dB).

## Limits

- An Ericsson C700 call (700 ms first tone) is not read: framed formats
  (long first tone, lead-in tones, X slot of Motorola 5/6-tone, maritime
  M.257 double calls) are a separate mode, not yet done.
- Two-tone paging, DTMF and the siren pairs by frequency are next.
