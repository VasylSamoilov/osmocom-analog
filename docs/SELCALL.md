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

## Called radio (selective squelch)

With `-R --address <code>` the receiver is the called radio: a call to
its code opens the squelch and the received audio goes to the listener
(the console, or the call interface) as an incoming call. It closes on a
call to a `--close` code, after `--open-time` seconds (default 30), or
when the listener hangs up. This is the radios' behaviour as their
manuals describe it: Motorola GM300 Selling Guide sec. 13.1 ("Start Auto
Reset decode starts the auto reset timer and opens the squelch so that
voice messages are heard. Stop Auto Reset decode ('Cleardown' or 'Remote
Close') ends the auto reset timer and returns the radio to the 'Receive
Squelch'"), Tait T2000 "Radio Monitor Reset sequence". The timer is
programmable there; 30 s is TR BOS's speaker time (C 5.4.1). No source
makes one special tone the reset for all sets, so none is assumed.

    selcall -k 101 -R -Y ccir1 --address 12345 --close 99999 --open-time 20

The code is read in the set of `-Y` only (without `-Y` as ZVEI-1, BOS):
in another set the same tones are another code. Listen only: the program
does not transmit while open.

With an SDR (or an IQ file) the timer waits while the carrier is there
and runs from its end (TR BOS C 5.4.1: the speaker off 30 s + 5 s after
the carrier ends, breaks under 1 s not counted): the carrier is the FM
noise squelch of libfmsql (TIA-603-E: opens at 10 dB, closes below 7 dB
SINAD), between the audio edge and the channel filter's flat part. Audio
input carries no carrier information: there the timer runs from the
call. Tested (IQ, 3 s timer): a 0.5 s break does not close, the squelch
closes 3.0 s after the carrier ends, with the end as no signal or as
noise at 20 and 6 dB CNR.

## BOS (German 5-Ton-Folge)

Without `-Y` a call is a BOS call (TR BOS "Geraete fuer die
Funkalarmierung", 03/2000, A 4, A 7, A 8, Anlage 1): 600 ms after keying,
the 5 ZVEI-1 digits (70 ms each), 600 ms, the digits again, 600 ms, then

- `-F ruf` (or a 6th dialed digit 0): the channel-busy tone, 2600 Hz,
  5 x 0.8 s with 0.3 s pauses (5.2 s; "5 s +-250 ms intermittierend,
  z. B. 0,8 s Ton und 0,3 s Pause"), then the caller speaks;
- a siren tone: two tones at once for 5 s;

and 70 ms. Every tone has the digits' level (A 6.1: within 2 dB).

Siren tones (`-F list`), named only where a document gives them:

| Digit | -F | German plan | Austrian plan |
|---|---|---|---|
| 1 | feuer | 675+1240 Hz Feueralarm (TR BOS) | 675+1240 Hz Feuer |
| 2 | probe | 675+1860 Hz Probealarm (Swissphone, PSE) | 675+1860 Hz Probe |
| 3 | warnung | 675+825 Hz Warnung der Bevoelkerung (TR BOS) | 675+2280 Hz Warnung |
| 4 | entwarnung | - | 675+1010 Hz Entwarnung |
| 5 | alarm | - | 675+825 Hz Alarm |

Austrian plan: utility model AT 8097 U2 (Stranner, 2005) p.2. Any other
pair is sent with `-F <f1>+<f2>` (e.g. 1240+1860: some German receivers
take it as ABC-Alarm, but no document says so; the trail of ABC-Alarm,
Entwarnung 825+1860 and Katastrophenalarm 825+1240 ends at one receiver
tested by a hobbyist in 2005). `--plan at` chooses the Austrian plan.
`--scan-single`: a scan sends each call once with nothing after it, a
test tool to find a receiver's address, in no standard.

The receiver reads the call with the ZVEI-1 set and then listens 8 s
(TR BOS C 4.6: 6 s + 2 s) for a siren tone, both tones together for 2 s
(675 +-6, 825 +-6, 1240 +-10 Hz: C 4.6; the others +-10 Hz), or 1 s of
the channel-busy tone:

    BOS call '12345': siren tone 675+1240 Hz, Feueralarm (DE), Feuer (AT).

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
| eia-tait | as eia, B 2433, D 2292, F 1091 | 33 ms | Tait T2000, Midian (also en.wikipedia "Selcall") |
| ericsson-c700 | CCIR (Q, T, D, S, R = A-E) | 100 ms, first tone 700 ms (RX 0.3..3 s) | Ericsson C700 Kodningsbeskrivning (1997) 15.1.1, 15.1.2 |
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

What follows a ZVEI-1 call (BOS) is read as above (src/selcall/bos.c).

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
- BOS: every function sent and received (ruf, the siren tones of both
  plans, a pair by frequencies); the recordings of 5-ton-folge's eight
  functions read (its ABC, Entwarnung and Katastrophe pairs by their
  frequencies). Noise ladder (5 seeds): call and function read in every
  run down to 3 dB CNR, none at 0 dB; 5-ton-folge's decoder read none
  already at 20 dB.
- A Wikimedia Commons recording ('Sirenenalarm', ZVEI-1 57253 with
  675+1240 Hz) is not read: its fifth tone is 105..135 ms long, and TR BOS
  B 5.1 forbids a receiver to take a tone over 90 ms (5-ton-folge did not
  read it either). The sigidwiki EURO clip repeats 5 tones without a gap
  (synthetic, no call).

## Limits

- The one real Ericsson recording (Wikimedia Commons, "repeater opening")
  also holds 3380, 3600 and 3820 Hz tones that are in no document read;
  its CCIR reading cannot be checked against it.
- Not yet done: Motorola 5/6-tone paging framing (690 ms preamble, X
  slot), maritime M.257 (double calls, all-ships call), REACH, calls of
  another length than the set's.
- Two-tone paging and DTMF are next.
