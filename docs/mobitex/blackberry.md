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

A command byte (2: a mail), the version (0x10), fields until a 0 tag, then body parts:

| tag | field | capture |
|---|---|---|
| 1 | From | `16589672` (the handheld's MAN, with a trailing 0) |
| 2, 3 | other sender fields | |
| 4, 5, 6 | To, Cc, Bcc | `kingpin@atstake.com` |
| 7 | date, 4 bytes, seconds since 1970 | 0x3C1116E4 = 2001-12-07 19:22:12 UTC |
| 8 | Subject | `Foo` |
| 0x0B | (1 byte) | 01 |
| 0xF1 | (4 bytes, an id) | 4B831794 |

A body part: its fields (tag 1, 2 bytes: kind and encoding, `02 01` = text), a 0, then the data
as a string: `Sell the farm.\n`.

## Open

- The downlink as Bramble builds it is not checked against a handheld: the service id under tag
  0x10, the mail command byte 2 (the handheld sends 2; it also accepts 1), and the trailing 0 on
  the From address (copied from the handheld's own-MAN form).

- What a handheld needs before it sends at all (its service records, "Handheld is not
  registered"), and what the gateway sends back besides mail (delivery confirmations, errors).
- Encryption (Enterprise Edition: the container's key and cipher).
- No real handheld or simulator has run against the base yet.
