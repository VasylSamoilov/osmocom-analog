# Bramble: a BlackBerry mail gateway for the Mobitex base

Bramble does for a RIM BlackBerry 950/957 (Mobitex, handheld software 2.x) what Elaine does
for the Palm VII: it is the mail server behind the gateway MAN the handheld writes to. Elaine
stays the Palm's; Bramble is a separate program on its own socket.

```
handheld --DATA MPAKs--> base (--gateway-term) --UDP--> bramble.py --> spool/outbox/<MAN>/*.eml
handheld <-DATA MPAKs--- base <------------------UDP--- bramble.py <-- spool/inbox/<MAN>/*.txt
```

The format, layer by layer, is in `docs/mobitex/blackberry.md` and at the top of `rimproto.py`.

Files: `bramble.py` (the datagrams from the base and the loop), `settings.py` (the environment
and the log), `handheld.py` (what is kept per handheld), `delivery.py` (datagrams to the
handheld, resends and give-ups), `mailin.py` and `mailout.py` (mail from and to the handheld),
`service_book.py` (the service records and their status),
`services.py` (registration, browser, PIN messages, address lookup), `rimproto.py` and
`rimlz.py` (the formats), `ippp.py` and `wml.py` (the browser's protocol and pages).

## Run

```sh
python3 rimproto.py              # self-test: decodes the 2002 capture of a RIM 950's mail
python3 rimlz.py                 # self-test of the compression
python3 bramble.py               # listens on 127.0.0.1:4062, spool ./spool
src/mobitex/mobitex ... --gateway-term 127.0.0.1:4062 [--gateway-term-man 0x0186BF]
```

Settings (environment): `BRAMBLE_LISTEN` (host:port, default 127.0.0.1:4062), `BRAMBLE_BASE`
(host[:port] of the base, default 127.0.0.1; datagrams from any other address are dropped, so a
base on another machine must be named here), `BRAMBLE_SPOOL`,
`BRAMBLE_MAN` (default 0x0186BF, the gateway MAN in the capture), `BRAMBLE_SERVICE` (service id
in the envelope, default `G101101`), `BRAMBLE_STORED` (1: mail in stored blocks as the handheld
sends it; 0: uncoded).

A handheld that has no gateway yet registers first: Bramble answers its registration request
(to the registration MAN 0x018C0A) with the gateway MAN as its default gateway.

Before its first mail to a handheld (or when a handheld first sends something) Bramble sends it
a service book: its e-mail service record with the gateway route (`spool/state/<MAN>.json`
remembers it). A registration request makes Bramble send the service book again: a wiped handheld
sends one on its own, and the menu item Register Now in its Network Settings sends one too. The base
says hello to Bramble when it starts, so mail can go to a handheld that has not sent anything. A state
file that cannot be read is kept as `<MAN>.json.bad`, and the handheld's mails get reference ids from
the clock, not again from 1.

A record that is new or whose contents have changed (name, gateway, address, key) is sent at the next
contact without a request. When the handheld has acknowledged it, one mail, "Services updated", names the
services and asks the user to accept bold entries; there is none for the first set of records. The mail
is not encrypted, so that it can be read before a new key is accepted. The status of each service:

```sh
BRAMBLE_SPOOL=spool python3 service_book.py
```

It shows when the record was sent and received, and when the user was notified and that mail was
received. These times start again when a service is new or changes. "Received" is the handheld's
acknowledgement; whether the user has accepted the record is not reported to Bramble.

Encrypted mail: `BRAMBLE_KEYS=<dir>` names a directory with a file `<MAN>.key` (MAN in hex) per
handheld: 32 hex digits, its master key, and after a space its e-mail address if it is not
`<MAN in decimal>@<domain>`. Such a handheld gets a mail service record of its own
(`BRAMBLE_KEY_SERVICE`, default `G101102`), named "Bramble secure", with the key; its mail waits
until it has acknowledged the record, and is sent Triple-DES encrypted from then on. A handheld that
already has a plain mail record goes on sending through that one, not encrypted, until the new record
is accepted on it. Bramble logs a warning for each such mail; `key_in_use` in `spool/state/<MAN>.json`
says whether its last mail was encrypted. The record itself is not protected: whoever
receives the downlink while it is sent has the key. An example directory is `keys.example/`
(`abcdef.key` for the demo MAN 0xABCDEF, `ED6903.key` and `EE866E.key` of two test handhelds). These
keys are public and protect nothing; make new ones for real mail. Needs the Python package pycryptodome.

Address lookup (handheld software 2.5): `spool/addressbook.txt`, one line a person:
`name;email;phone;fax;pager;pin;company`; the handheld searches it by name, e-mail or company.

Web browsing (handheld software 2.5): the browser's requests are fetched from the web, HTML
and text pages turned into WML cards (compiled WML, WMLC) with a title and working links, long
pages cut into pages with a "More" link; `BRAMBLE_WEB=0` answers "off". `ippp.py` is the
browser's protocol, `wml.py` the WMLC writer and the HTML converter; self-tests: `python3 ippp.py`,
`python3 wml.py` (`python3 wml.py html page.html http://host/page.html` shows the cards of a page).
Bramble fetches any host a handheld names, also 127.0.0.1 and addresses of the local network: a
handheld on the base reaches what the machine running Bramble reaches. Where that is not wanted,
run Bramble with `BRAMBLE_WEB=0`, or where it cannot reach the local network.

Recipients that are not e-mail: `BRAMBLE_HOOKS=<dir>` names a directory of hook programs, run
per recipient: `<dir>/pager` (`TAP:`), `phone` (`PHN:`), `fax` (`FAX:`), `voice` (`IVR:`), if the
file exists and is executable. Arguments: the number (and the name of a fax); the text on stdin;
`BRAMBLE_FROM`, `BRAMBLE_SUBJECT`, `BRAMBLE_MAN` (the sender's, hex) and `BRAMBLE_SPOOL` in the
environment; `BRAMBLE_HOOK_TIMEOUT` seconds (default 60). Exit 0 confirms the recipient (0xFB);
anything else refuses it (0xFE 0x23, the first line of the hook's stderr as the text). Without a
hook the recipient is only in the outbox file and confirmed, as before. The examples in `hooks/`
are not enabled by default:

- `hooks/pager`: one page with our POCSAG transmitter (`src/pocsag/pocsag --oneshot`); the number
  is the RIC, or mapped in `spool/pagers.txt` (`number;ric[;numeric|alpha|tone]`); numeric when
  the text is only digits, else alphanumeric, cut to `POCSAG_MAX_NUMERIC`/`POCSAG_MAX_ALPHA`
  (40/240). Channel and radio: `POCSAG_ARGS` (default `-k 466.230`), e.g.
  `-k 466.230 -a none --write-tx-wave page.wav --overwrite` for a file. Letters outside ASCII
  lose their accents (`POCSAG_ASCII=0`: kept, for a `--charset`); no text: a tone page. One page
  at a time, each `pocsag` with a FIFO of its own.
- `hooks/phone` (`fax`, `voice` link to it): write the message to `spool/hooks/<route>.log`.

`IAP:<n>` (another interactive pager) is a handheld of ours: n is its MAN in decimal, 6 to 8
digits, one Bramble has heard from. Bramble puts the message in its inbox
(`spool/inbox/<MAN>/…-iap-….txt`, From `<sender MAN>@<BRAMBLE_DOMAIN>`) and confirms it to the
sender; unknown or invalid: 0xFE 0x23. A mail to `<MAN in decimal>@<BRAMBLE_DOMAIN>` of such a handheld (a reply to an IAP mail) goes
the same way.

Mail to a handheld: a file `spool/inbox/<MAN in hex>/<name>.txt` with header lines (`From:`,
`To:`, `Subject:`), an empty line and the body. It goes out once the base has passed anything to
Bramble; when the handheld acknowledges the datagram the file moves to `spool/delivered/<MAN>/`.
A file Bramble cannot send (for example a text part in an unknown charset) moves to
`spool/failed/<MAN>/`, with the reason in the log.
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
- `test_routes.py`: Bramble on its own port and spool, the base played on 127.0.0.1: a pager
  hook that takes the message (0xFB) and a phone hook that refuses it (0xFE 0x23 with its error),
  a fax without a hook, a voice hook that hangs (ended after `BRAMBLE_HOOK_TIMEOUT`, 0xFE 0x23,
  while a mail sent after it is confirmed at once), `IAP:` to another handheld (the mail arrives, is acknowledged, 0xFB) and
  to an unknown one (0xFE 0x23). `python3 test_routes.py --hooks hooks` with
  `POCSAG_ARGS="-k 466.230 -a none --write-tx-wave page.wav --overwrite"` runs the example hooks;
  `src/pocsag/pocsag -a none --read-rx-wave page.wav -R -k 466.230` decodes the page back
  ("Lunch: At noon, table 5.").
- On air: a real RIM 957 registers through the base and exchanges mail both ways. The browser and
  the calendar have not run on a real handheld, and the encrypted round trip is confirmed on the
  simulator and on a real unit.

## Flow control

At most four datagrams are in flight to a handheld; the rest wait for its acknowledgements. A
datagram the network returns goes again with the same envelope (transaction id) after 10, 20,
40 ... s (mail from the inbox after a minute, a service book with the next contact); one never
acknowledged counts as lost after three minutes. After a return nothing new goes to that handheld
until the resend time, so the rest of a long answer is not sent while it is out of reach.

## Not done

- Encryption (Enterprise Edition).
- Whether a handheld shows both a confirmation (0xFB) and an error (0xFE) for one message with
  recipients that went out and others that did not.
