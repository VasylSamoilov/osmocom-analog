# Bramble: a BlackBerry mail gateway for the Mobitex base

Bramble does for a RIM BlackBerry 950/957 (Mobitex, handheld software 2.x) what Elaine does
for the Palm VII: it is the mail server behind the gateway MAN the handheld writes to. Elaine
stays the Palm's; Bramble is a separate program on its own socket.

```
handheld --DATA MPAKs--> base (--gateway-term) --UDP--> bramble.py --> spool/outbox/<MAN>/*.eml
handheld <-DATA MPAKs--- base <------------------UDP--- bramble.py <-- spool/inbox/<MAN>/*.txt
```

The format, layer by layer, is in `docs/mobitex/blackberry.md` and at the top of `rimproto.py`.

## Run

```sh
python3 rimproto.py              # self-test: decodes the 2002 capture of a RIM 950's mail
python3 rimlz.py                 # self-test of the compression
python3 bramble.py               # listens on 127.0.0.1:4062, spool ./spool
src/mobitex/mobitex ... --gateway-term 127.0.0.1:4062 [--gateway-term-man 0x0186BF]
```

Settings (environment): `BRAMBLE_LISTEN` (host:port, default 127.0.0.1:4062), `BRAMBLE_SPOOL`,
`BRAMBLE_MAN` (default 0x0186BF, the gateway MAN in the capture), `BRAMBLE_SERVICE` (service id
in the envelope, default `G101101`), `BRAMBLE_STORED` (1: mail in stored blocks as the handheld
sends it; 0: uncoded).

A handheld that has no gateway yet registers first: Bramble answers its registration request
(to the registration MAN 0x018C0A) with the gateway MAN as its default gateway.

Before its first mail to a handheld (or when a handheld first sends something) Bramble sends it
a service book: its e-mail service record with the gateway route (`spool/state/<MAN>.json`
remembers it). The base says hello to Bramble when it starts, so mail can go to a handheld that
has not sent anything.

Address lookup (handheld software 2.5): `spool/addressbook.txt`, one line a person:
`name;email;phone;fax;pager;pin;company`; the handheld searches it by name, e-mail or company.

Web browsing (handheld software 2.5): the browser's requests are fetched from the web (HTML
turned into text; `BRAMBLE_WEB=0` answers "off"). `ippp.py` is the browser's protocol; its
self-test: `python3 ippp.py`.

Mail to a handheld: a file `spool/inbox/<MAN in hex>/<name>.txt` with header lines (`From:`,
`To:`, `Subject:`), an empty line and the body. It goes out once the base has passed anything to
Bramble; when the handheld acknowledges the datagram the file moves to `spool/delivered/<MAN>/`.
Mail from a handheld lands in `spool/outbox/<MAN>/<time>-<transaction id>.eml`.

## Tested

- `rimlz.py`: the compression (LZ, Burrows-Wheeler, stored); its self-test round trips and codes
  the capture's 76-byte mail to the very 80 bytes the handheld sent.
- `rimproto.py`: the capture from Kingpin's "Research In Motion's BlackBerry Wireless E-Mail
  Devices: Decoding the Mobitex protocol" (@stake, January 2002), a RIM 950 sending a mail: every
  layer decodes, and the encoders rebuild it.
- Through the base: that capture's eight blocks played into the base as an uplink burst of MAN
  FD2368 (`ul_inject.fifo` of `tools/mobitex/bridge`, with `FAKE_MANS=FD2368`): the base passed
  the DATA MPAK to Bramble, Bramble stored the mail and sent a mail back, which the base sent as
  an 8-block MRM.
- Returns: a mail to a MAN that does not answer came back from the base (traffic state 3) and
  Bramble sent it again a minute later.
- RIM's BlackBerry SDK 2.5 simulator (957, under wine; it exchanges whole MPAKs through a shared
  directory, bridged to Bramble's socket): after a service book over the air, mail from Bramble
  showed in its Messages list, and mail and replies written on it reached Bramble.
- Not yet against a real handheld.

## Not done

- Encryption (Enterprise Edition), delivery confirmations, gateway error answers.
