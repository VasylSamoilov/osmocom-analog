# BlackBerry (RIM 950/957) mail over Mobitex

The RIM 950 and 957 (2000-2002, the first BlackBerry handhelds) sent and received e-mail over
Mobitex through their operator's BlackBerry gateway (BellSouth Wireless Data, later Cingular
Interactive, in the USA). Our gateway for them is `tools/mobitex/bramble`. This page gives the
format as Bramble implements it.

Reference capture: Kingpin, "Research In Motion's BlackBerry Wireless E-Mail Devices: Decoding
the Mobitex protocol", @stake, January 2002: one mail sent by a RIM 950 (Internet Edition),
received off the air. All eight blocks pass the Mobitex block CRC, and every byte is accounted
for below. It is the self-test of `tools/mobitex/bramble/rimproto.py`.

## Layers

| layer | carries | in the capture |
|---|---|---|
| Mobitex MRM | frame of 8 blocks, link control 0x81 (MRM, RE), seq 8 | `FD2368 81 B8 08` |
| MPAK | DATA (class 0, type 2) from the handheld to the gateway MAN; time 0 from the handheld | `FD2368 0186BF 00 02 000000` |
| MDP (RIM transport) | datagram id, part, parts, flags, ports | `25 00 00 00 0002 0002` |
| GME (gateway envelope) | version, fields, transaction id, content type, command | `20 20 07 "G101101" 00 07AFFFAB 50 05 "CMIME" 03 40 80808054` |
| container | key/cipher/compression | `00 00 00 10`, then `C0 004C` + 76 bytes, `10` |
| CMIME | the mail | `02 10` fields, `00`, body part |

The gateway MAN in the capture is 100031 (0x0186BF); the Palm.Net proxy was 100005 (0x0186A5) on
the same network. A handheld learns its gateway from its configuration ("service book").

### MDP

The handheld's transport over MPAKs (port 2 carries the gateway envelope):

| byte | first part | further parts |
|---|---|---|
| 0 | datagram id, 1 to 127 | same |
| 1 | part number 0; bit 7: acknowledge this part | part number |
| 2 | number of parts - 1 (up to 31) | same |
| 3 | flags: bit 7 = acknowledge the datagram; bits 0-2 = control type (0 = data) | data |
| 4-5 | source port, big endian | |
| 6-7 | destination port | |
| 8.. | data, up to 504 bytes | from byte 3, up to 509 bytes |

Acknowledgements are MPAKs of their own: one byte (the datagram id) when the whole datagram
arrived, two (id, part) for a part. A part with byte 1 = 0x7F is a control answer (code in byte 2;
1 = too many parts). A receiver drops a datagram it already has.

### GME

Strings are a length and the bytes; lengths and other varints use 7 bits a byte, most
significant first, bit 7 set on all but the last byte.

- version: 0x20
- fields until a 0 tag: tag and a string. From the handheld: 0x20 (or 0x21) = a service id
  it sends for (the capture: `G101101`), 0x10 = its own MAN in decimal (not in the capture). From
  the gateway: 0x10 (or 0x11) = the service id the handheld looks up; it skips 0x20/0x21 there.
- transaction id: 4 bytes
- `P` (0x50), the content type as a string (`CMIME`), a command byte:
  - 3: data: 0x40, the content length as a varint (the handheld pads it to 4 bytes:
    `80 80 80 54` = 84), the content
  - 0xFD: an error from the gateway (two varints: what and the error code)
  - 0xFC: service records
- a repeated transaction id is a repeat and is dropped

### Container

`00`, the key algorithm (0: none), the key alias (a string; empty), a coding byte: high nibble 1
= compressed, low nibble the cipher (0: none; 9: triple DES, Enterprise Edition). Compressed data
is a series of blocks, each coding up to 4096 bytes of the content:

| first byte | block |
|---|---|
| `2x` + 2-byte length | LZ77 with a 16-byte window: bit 0 + 8-bit literal, or bit 1 + 5-bit distance + 4-bit length; bits most significant first, zero padded |
| `C0` + 2-byte length | stored: the bytes as they are |
| `CA` + 2-byte index + 5 bytes | Burrows-Wheeler (the index), move-to-front, run lengths, Huffman with 10 four-bit weights for 11 symbol groups |
| `1x` | end |

The handheld picks per 4096-byte piece: LZ if that comes out under 2/5 of the piece, else
Burrows-Wheeler, else stored (and always stored for 10 bytes or less). The coded stream is padded
with zeros to a multiple of 8 bytes; the handheld's decoder reads it in groups of 8 and fails on a
short last group. `tools/mobitex/bramble/rimlz.py` codes and decodes all kinds and gives the
handheld's own block choice. The capture is one stored block of 76 bytes and the end byte: 80 bytes.

### CMIME

The content starts with a command byte:

| command | direction | content |
|---|---|---|
| 1, 2 | both (the handheld sends 2) | a message: version 0x10, header fields until a 0 tag, body parts |
| 4 | from the handheld | "More": ref id, part id, bytes it has, bytes wanted (0x800, or all) |
| 5 | to the handheld | more text: ref id, part id, offset, total, a byte (0), the text (string); the handheld asks with 0x800 wanted and joins the pieces at the offsets |
| 0xF7, 0xF8, 0xF9 | to the handheld | a notice in its inbox: "System Message", "Network Error Message", "Registration"; the text, ending with a 0 byte |
| 0xFB | to the handheld | delivered: ref id, then `@` and the address of each delivered recipient exactly as the handheld wrote it (`PHN:5551234`, not `5551234`), 0 |
| 0xFE | to the handheld | failed: ref id, code, optional `@` and a text. 0x23 invalid address, 0x24 body, 0x25 structure, 0x26 unknown attachment, 0x31 original not found (a reply or forward the gateway cannot complete), 0x42 to 0x44 "More" errors |

The numbers of commands 4, 5, 0xFB and 0xFE are "30-ints": 0x30, a length (1, 2 or 4) and the
value, big endian.

Header fields (tag, varint length, value):

| tag | field | capture |
|---|---|---|
| 1, 2, 3 | From, Sender, Reply-To | `16589672\0` (the handheld's MAN, then its owner's name) |
| 4, 5, 6 | To, Cc, Bcc | `kingpin@atstake.com` |
| 7 | date, 4 bytes, seconds since 1970 | 0x3C1116E4 = 2001-12-07 19:22:12 UTC |
| 8 | Subject | `Foo` |
| 9, 10 | message id, original message id | |
| 0x0B | priority: 1 normal, 2 high | 01 |
| 0xF1 | message reference id, 4 bytes | 4B831794 |
| 0xF2 | the original's reference id: a reply or forward whose original text the gateway adds | |
| 0xF6 | 2 reply, 4 forward | |
| 0xF8 | confirmations asked: bit 0 delivery, bit 1 read receipt | |
| 0xF9 | notification level | |

An address is `address[\0name]`. Prefixes: `PHN:` phone, `FAX:` fax (`FAX:number\0name`),
`TAP:` one-way pager, `IVR:` voice call, `IAP:` another pager, `PIN:` a handheld; 6 to 8 digits are
a handheld's PIN (its MAN). The handheld offers these only when its mail service record says it
serves them (below). A message to a PIN goes to the gateway too, encrypted with the handhelds' own
PIN key, with the PIN in the envelope's tag 0x20; the gateway passes it on unchanged to the MAN =
PIN, the tag 0x20 replaced by 0x10 and the sender's PIN.

A body part: fields (tag 1: kind and encoding, `02 01` = text; 0xF0 total length; 0xF1 part id;
0xF2 file name) until 0, then the data as a string. Kinds: 1 multipart (the data holds parts), 2
text, 3 attachment, 4 receipt (tag, 1-byte length, value until 0: 0xF1 the original's ref id,
0xF9 the recipient, 0xFA status 0x10 read, 0x20 delivered, 0x40 error). A text part with a total
larger than its data is "more available": the handheld fetches the rest with command 4. In the
capture: `01 02 [02 01] 00`, then `0F "Sell the farm.\n"`.

Bramble: mail to the handheld carries a reference id, Cc, Reply-To, priority, attachment names
and the first 2048 bytes of a long text (the rest by "More"); a read receipt is asked for when the
mail has `Disposition-Notification-To`; notices come from inbox files with
`X-Bramble-Notice: system|network|registration`. From the handheld it takes e-mail, phone, fax,
pager, voice and pager-network recipients (`X-Bramble-Route` in the outbox file), confirms them
(0xFB) or refuses invalid addresses (0xFE 0x23), adds the original text to replies and forwards
(0xFE 0x31 when it no longer has it), and stores read receipts. Pager, phone, fax and voice
recipients go to hook programs (`BRAMBLE_HOOKS`, one a route; the example pager hook sends a
POCSAG page): a hook's exit 0 is confirmed (0xFB), a failure refused (0xFE 0x23 with its error
line); one message can get both, for its different recipients. `IAP:<n>` is taken as another
handheld of ours (n its MAN in decimal) and gets the message as a mail in its inbox.
Bramble takes datagrams only from its base (`BRAMBLE_BASE`, host[:port], default 127.0.0.1);
a base on another machine must be named there. Its other settings are in
`tools/mobitex/bramble/README.md`.

### Address lookup (ALP)

The 2.5 handheld software can search the gateway's directory. A record with the content id `ALP`
in the service book enables it; requests and answers are envelopes with the content type `ALP`
(command 3, container as for mail). A STR is a varint length and the bytes, an INT a varint length
and the shortest big-endian value.

- Request: `10 | query id (4) | 01 | 02 STR(query) | 08 STR(sort order) | [05 INT(offset)] |
  [06 INT(number wanted)] | [07 STR(fields wanted)] | 00`
- Answer: `10 | query id (4) | 02 | {01 varint length + record} | 03 INT(results here) |
  04 INT(results available) | 00`; a record is pairs of a field type byte and a STR (1 e-mail, 3
  fax, 6 work, 7 home, 8 mobile phone, 9 pager, 10 PIN, 32 name, 33 company; 2 is not shown). An error: command 0x80, `81 STR(text)`,
  `82 INT(code)`.

Bramble sends the ALP record (UID `A101101`) with the mail record and searches
`spool/addressbook.txt` (`name;email;phone;fax;pager;pin;company`) in name, e-mail and company.

### Web browser (IPPP)

The 2.5 handheld's browser speaks HTTP through the gateway: a service record with the content id
`IPPP`, and envelopes with the content type `IPPP` (command 3, container as for mail), each
carrying one datagram of at most 1024 bytes:

`10 | connection id (4, signed) | sequence (1) | flags (1) | 00000000 | [address] | payload`

- address (flags bit 0, the first datagram): `STR("httpc") 06 10 STR(host) port (2)`, STR = a
  2-byte length and the text
- flags from the handheld: 01 the first datagram, 00 the next ones, 04 it dropped the connection;
  from the gateway exactly: 00 data, 04 the last datagram, 80 abort; 01/05 open a connection to
  the handheld (push, negative connection id, port 7874)
- sequence numbers count datagrams per direction from 0; a request is complete when its headers
  and its Content-Length bytes are in
- payload: compact HTTP: `10`, the start line (with a dictionary of common words) and 0, header
  fields (a token 0x80 + n for 58 known names with a typed value, or `name\0value\0`), 0, body

The browser takes `text/plain` and WML (WMLC) only. Bramble (`ippp.py`) assembles a request,
fetches it from the web (`BRAMBLE_WEB=1`, the default), turns the page into WMLC (`wml.py`) and
sends the answer back in datagrams; push is not done. An `https://` link comes as the same
request in clear, only with the protocol `https` in the address header: the gateway fetches it
over TLS. `mailto:` links open the handheld's mail compose screen.

What the browser reads as WMLC: WBXML version below 4 (we send 1.1), public id 2, 4, 9 or 10 (we
send 4, WML 1.1), charset exactly 4 (ISO-8859-1, so the text is Latin-1), WML 1.1 tokens of code
page 0. It refuses a code-page switch, drops character entities and cannot follow literal tags,
so those are never sent. It builds wml, card, p, br, a, anchor, go, prev, noop, refresh, do,
onevent, template, head, access, timer, setvar, postfield, img, input, select, option, table, tr
and td; b, i, u, em, strong, big, small and the like are passed over (their text stays). The card
title is the page title on the screen (about 26 characters show); `a href` links work (Bramble
makes them absolute), and `#card` links within a deck too. The screen puts no space between paragraphs
and ignores `<br/>` on an empty line; a paragraph holding a blank is an empty line. A WMLC body is
shown whatever the status, so errors go as a small card. 8 kB decks display whole.

HTML becomes one card: the title, paragraphs, headings with an empty line above, lists as lines
with "- " or "1. ", links as `<a href>` (made absolute; fragment and javascript links as text),
images as their alt text; scripts, styles and form fields are left out. Plain text files become a
card too (title = the file name; text/plain would show under the title "Error"). A page larger
than about 2.8 kB of WMLC is cut into pages, each ending in a "More (n/m)" link to
`http://more.bramble/<id>/<n>?<url>`, which Bramble answers itself (from the pages it kept, or by
fetching the URL again).

## Radio link to the base

What a RIM 950/957 needs from the base's downlink. A real RIM 957 registers on the base and
exchanges mail (see Open).

- **Idle cadence.** The base sends its SVP group (SVP3, SVP6, SVP1) once per cycle on the network
  clock's grid, and a free cycle (FRI) between groups, the cadence a recorded Mobitex network
  sends (`15-standard-conformance.md`, idle cadence; `08-palm-vii-timing.md` §11.4). No SVP is sent
  between two groups: a battery-saving handheld times its sleep by the first SVP after a pause, so
  an extra SVP between groups can make it miss the next group. The grid is kept on the PC clock, so
  the groups fall on the same moments and keep their numbering across a base restart.
- **Network time** (the DTESERV "Time" message) is sent on registration only with
  `--time-on-register 1`: date and time to the minute, as minutes of local time since 1985, no
  time-zone field. The 957 receives it but does not set its clock from it (the clock is set on the
  unit); see Open.

- **FRI control flags.** It starts counting its access slots on an FRI whose frame header has
  control flag bit 2 set (0x04, as the real network's FRIs), and never sends without one.
- **Slot 0 starts 38 ms after the FRI's frame head.** The base keeps the free cycle open that
  much longer than its slots.
- **Free slots.** It counts the free slots of FRI byte 7 (FREE_SLOTS); a Palm VII counts byte 6
  (RAND_SLOTS). The base sends the same value in both.
- **SVP6 traffic list length.** It reads SVP6 byte 0xC as the number of MANs in the list, as a
  dedicated Mobitex modem does too; a Palm VII reads it as the number of list
  blocks (08 §11.6). The base sends the number of MANs with as
  many list blocks as MANs by default (`--svp6-count both`), which both read right; `blocks` and
  `mans` send one reading only.

## Open

- **Network time into the clock.** The 957 has no handler for the "Time" message, so it keeps the
  time set on the unit. A small program loaded onto the unit can read the message and set the
  clock; it is meant to correct only a drift of more than two minutes (the message carries whole
  minutes).
- The calendar (`CICAL`) is not done. The browser gateway is tested against a stand-in and a real
  handheld's browser has not run against it.
- Contacts and attachment content are not carried to the handheld; notification-level control (the
  header's notification tag) is not set.
