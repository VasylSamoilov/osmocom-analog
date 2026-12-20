# Palm i705: battery saving and the channel scans

What the emulated Palm i705 does with its radio between transactions, read in its ROM (RAM NetIFRM `neti`/`ram_`
= N:offset, Radio Library `libr`/`rdio` = R:offset, offsets in the resources) and seen in the emulator's DSP log.

## The radio sleeps after each SVP6

With the base's default SVP6 (`--battery-saving medium`: cycle time 40, time to next 39, in 250 ms) the i705
powers its DSP down about 10 s apart: after each SVP6 it scans its neighbour channels (command 0x36, answer 0x0D)
and sends 0x34 (power down), then powers up, re-initialises the DSP (0x18, 0x30, 0x09-0x0D, 0x07, 0x08, 0x44,
0x21) and receives again shortly before the next SVP6. This is Mobitex battery saving, not an emulator fault:

- An SVP frame (id 15) of type 6 (N:803C-806A) sets the sleep: in the basic protocol (REVISION INFO 0, FRI byte
  17 = 0) the sleep time is (time to next x 25 - 150) x 2 timer units (N:825C-82B4), state 0x0B: the next wake-up
  1.5 s before the time the SVP6 announced. With time to next 6 or less it is 0: the i705 never sleeps
  (`--battery-saving fast`), as the base's help says. With REVISION INFO 1 the extended protocol's sleep
  (N:808C-81F2, from the own MAN and the low bits of the SVP6's byte 13) applies; the emulated i705 then slept
  69 s at a time.
- Some states of the interface skip the sleep (N:8A7C-8AAA), among them an own MAN of 0x2F or below.
- The power-down itself: N:8B44 -> N:4FCC -> Radio Library lib05 -> R:23A (command 0x34). Traced in the emulator:
  every power-down came from N:8B90, right after the 0x36 scan of the SVP6.
- The 0x36 scan and its answer only refresh the signal of the channels the interface knows (N:5646 matches each
  answered channel with its channel table and stores the RSSI); they do not decide the sleep.

What it means for the tests:

- A request still goes out within about a second of the tap: the interface powers the radio up for it. Measured
  in i705-pages (tap from the screenshot times, uplink from base.log): ABD 0.5 to 1 s after each tap; in MbxTest
  TCP 1.4 to 2 s from the payload's creation (its tick count) to the 0x37 transmit.
- An answer can wait for the next SVP6: the base does not know the i705's mode (it sends no MODE), holds the
  traffic and lists the i705 in the SVP6 (`SVP6 lists 1 mobile(s) with traffic waiting`); the i705 wakes for it.
  Seen: 1.7 s from the request to the answer's first frame.
- The second ACTIVE about a minute after the first in the PalmI705 baseline is the i705's answer to the base's
  SVP5 poll (`no MPAK for 63 s, polled so that a stuck send queue goes on`), not a re-registration.

## Channel scans

| command | what the radio library sends | what it reads from the answer |
|---|---|---|
| 0x19 scan (version 0x103, 0x104, 0x20F) | RSSI threshold word | 0x14: count, count x (channel word, raw RSSI word) |
| 0x36 neighbour scan | n (at most 3), threshold word, n block numbers | 0x0D: the same list, into 6-byte entries (R:385C-38B2) |
| 0x41 (factory) | threshold word, a byte | 0x0D: at most 10 entries read (R:34AA) |
| 0x42 (factory) | n (at most 40), threshold word, n channel words | 0x0E: the list (R:3518-3672) |
| 0x43 (old DSP versions) | threshold word, part 0 to 10 | 0x0F: the interface asks for the 11 parts in turn, joins the answers, drops an answer of 10 or more entries and sorts the list by the signal (N:5530-55FE) |
| 0x4B (factory) | n, a word, n x (word, byte, byte): 4 + 4n bytes | 0x0B after up to n x 100 ms (R:3D22-3DDA) |

A block number of 0x36 is (channel - 0xE11) / 20, and channels 0xE59 and 0xE5C count as block 20 (N:6198-61F6):
3981 is in block 19 (the scan the emulator logs as `360108f813`). The emulator answers every list with the
channels of `PALM_CHANNELS` (the bridge passes its downlink) that pass the threshold and, for 0x36, lie in a block
named, each with the strong signal of its calibration; command 0x40 gives no signal on any other channel.
