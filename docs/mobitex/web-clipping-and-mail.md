# Web clipping and mail with Elaine: what the Palm does

Behaviour of the Palm VIIx (Palm OS 3.5, emulated, unmodified ROM) against Elaine (`tools/mobitex/elaine/`), as seen
in tests on 2026-12-15, and what Elaine does about it.

## Page cache (Clipper)

- Every page Clipper loads is stored on the Palm under its URL. Pages whose transfer failed are not kept.
- **No lifetime:** a stored page never expires. The cache has a size limit; when Clipper exits it removes pages,
  oldest first, until it is under it.
- When the Palm asks the server:

| action | asks the server? |
|---|---|
| tap a link (also to a page already stored) | **yes, always** |
| Back arrow | no: the stored copy |
| History list (every fetch, with its time) | no: the stored copy |
| submit a form | yes |
| pages inside a web clipping app (PQA) | no: they are part of the app |

- **To reload a page**, tap a link to it again. Back and History never reload; Clipper has no Reload or Clear Cache
  command (its Options menu: Info, About Web Clipping).
- A server cannot give a page a lifetime or make the Palm drop it.

## Forms

- GET forms put the fields into the URL (`...?a=1&b=2`); POST forms send them as the request's post data. Elaine
  passes both to its pages; `http://test.mobitex/form` has one of each, `http://test.mobitex/echo` shows what arrived.
- Clipper sends the fields of **every form on the page**, not only of the form whose button was tapped.
- It escapes `&` as `%26` and leaves spaces as they are (no `+`).
- Forms of the built-in apps work the same way, e.g. Moviefone's ZIP form (`...&ZID=94043`, with `DEVID=[...]`, the
  device ID the Palm fills in itself) and Fidelity's selection form.
- A password field crashes the Palm inside Activate's pages (Fatal Alert); use a text field there.

## Missing pages

- A page missing on a host Elaine serves (`test.mobitex`, `pages/<host>/`) gets the error reply: the Palm shows
  "Page not found. (404)". A host Elaine has no pages for at all gets the test index, so the built-in apps (ABCNEWS,
  Moviefone, ...) still reach the tests.

## Long requests

- A request longer than one datagram (483 bytes) comes in several. Elaine joins them (any order; leftovers are dropped
  after 60 s) and answers the whole request. Seen with a 1 KB mail from iMessenger (2 datagrams).
- The Palm sends such a request only after it has received a reply since it started: before that it reports
  "Your handheld could not connect to the server. (iNet 1413)" without sending anything. Any short exchange first
  (a mail check, a web page) avoids it.

## Long incoming mail (More...)

- A mail body longer than `ELAINE_BODY_MAX` (default 5000 characters) goes out cut. iMessenger then shows a
  **More...** button; it opens *Retrieve More* ("About N characters left", **Get Next** / **Get Rest**; a short rest
  gives a simpler *Get Rest* dialog).
- Elaine answers Get Next with the next part (`ELAINE_BODY_MAX` characters) and Get Rest with all of the rest,
  appended to the message, until it ends in iMessenger's own `<Message Complete>`.

## Mail accounts and errors

- On the Mobitex network iMessenger sends **no user name or password** (its Preferences have none): a Palm is known by
  its MAN. Elaine's accounts are the ones its activation made (`spool/accounts.json`).
- By default every MAN may check and send mail. `ELAINE_MAIL_AUTH=strict` refuses a MAN without an account: iMessenger
  shows *Authentication Error, Suggested Action: Check your username and password*, and in Details
  `Server Error:(0x00000226) (Server Error Text: No account for this handheld.)`. When a request does carry a user name
  or password (other network configurations), they must be the account's.
- A sent mail to an address without `@` that is not one of our users is refused: *Some of your messages were not able
  to be sent and are still in the Outbox*; it stays there. A mail longer than `ELAINE_SEND_MAX` (default 20000
  characters) is refused the same way ("Request too big").
- **Mail between Palms:** a mail to one of our users (`user`, `user@<ELAINE_DOMAIN>`) also goes into that Palm's inbox,
  from `<sender's user>@<ELAINE_DOMAIN>`.

## Diagnostics tests

- **Options → Wireless Test** sends a TEXT message to the Palm's own MAN; the base switches it back: *The Wireless Test
  was successful.*
- **Options → System Test** pings the proxy address (ICMP echo); the gateway answers: *The System Test was successful.*
  Run it once the Palm has registered (right after the radio comes up it may report *timeout (Net 1212)*).

## Channel list (Diagnostics → Options → Channel List)

- The Palm keeps a **current channel list**: the channel in use, then the channels the base lists in its SVP3, then the
  channel in use again. The second column is the signal.
- Without a list (or before one arrives) a Palm looking for a network scans its own fixed table of the 3601–3990
  channels in blocks of ten (3701–3710 first, our usual 3981 only in the seventh block): finding a base can take long.
- **What to send:** osmocom's base lists its own channel (when its channel numbers are set; else the list is empty). With more than one base, give each the others:
  `--svp3-channel <downlink channel>[,<uplink channel>]` (repeat, up to 30). Only the downlink channel matters to a
  Palm: it ignores the uplink (default downlink − 3120; giving one prints a warning).
- **What to expect:** after the next SVP3 the list holds them in that order (seen on the emulator:
  `--svp3-channel 3601 --svp3-channel 3741 ...` → 3981, 3601, 3741, ...). The list is taken only from an SVP3 received
  without errors.
- On the emulator the channel in use reads 3701 whatever the base's channel: the emulated radio hears the base on any
  channel. A real Palm shows the base's channel.

## INetLib applications: raw data and CTP's test commands

Applications other than Clipper use INetLib directly (Palm OS SDK, `INetMgr.h`; Palm's INetLow sample). They
can ask the proxy for the content in its own format instead of CML (`inetSettingConvAlgorithm`, CTP extension
`ConvertTo`, 133), with or without the HTTP response header (extension 1). Elaine answers:

| ConvertTo | Elaine |
|---|---|
| 0 CML, 1 CML in 8-bit form | CML (both are CML; the 8-bit form only uses 8-bit text runs) |
| 3 none (native) | the bytes as they are: files under `pages/<host>/`, and on test.mobitex the index (HTML), `echo` and `size/N` (text). Response extension ContentType (128), the HTTP header in front when asked |
| 2 none with LZ77 (SDK 4.0 `ctpConvNoneLZ77`) | the same bytes in Palm's LZ77 format (`tools/mobitex/elaine/lz77.py`), ContentEncoding `lz77`; the application expands them with Palm's Lz77 library (`Lz77Mgr.h`). A response that would not fit carries the longest prefix that does, compressed |

A response longer than the client's maximum (`inetSettingMaxRspSize`) is cut so that the whole response fits:
result ctpWarnTruncated (0x8000) and extension UntruncatedSize (131). INetLow's buffer is exactly its maximum
and it gives up when the data fills it. For LZ77 it allocates 8 times the compressed size to expand into,
so the compressor keeps every match to at most 16 bytes (17 could expand past that).

CTP's three test commands (Palm.Net patent US 2001/0032254 A1, "CTP Commands"; `CTP.h`) are answered too:
**Echo** (2) sends the request's data back, **MsgGen** (3) returns the number of bytes asked for (0, 1, 2, ...),
**Discard** (4) returns an empty response. No ROM application sends them; MbxTest's **CTP** button does
(`tools/mobitex/palm-test/`).

| | |
|---|---|
| ![](inetlib/raw-with-header.png) INetLow, http://test.mobitex/ raw with the HTTP header. | ![](inetlib/raw-truncated.png) 6000 bytes asked for, 4 KB maximum: the first part. |
| ![](inetlib/ctp-test-commands.png) MbxTest CTP: echo, message generation, discard. | ![](inetlib/lz77-20000.png) LZ77: 20000 bytes from a 2562-byte response, expanded by Palm's Lz77 library. |
