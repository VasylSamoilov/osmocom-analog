# Palm VII (Palm OS 3.2) against osmocom: test results

This is the test set first run on the emulated Palm VIIx (Palm OS 3.5; see `activation-test-states.md`,
`activation-workflow.md` and `web-clipping-and-mail.md`), repeated on the emulated **Palm VII** (Palm OS 3.2,
unmodified ROM, CloudPilot with the Palm VII radio). The other side was the osmocom base (`mbxbridge.py`) and Elaine,
on 2026-12-15/16. The screenshots are in `palm-vii/`. Every difference from the VIIx is listed below.

## Summary

| test | Palm VII (3.2) | difference from the VIIx (3.5) |
|---|---|---|
| Activation, fresh unit end to end | works | the texts say "Palm VII" and "3Com"; Activate shows an "Encrypting secure data" step; the account page's title is *Transmitter Progress* |
| Grant codes 0, 4, 5, 6, 8, 9, 11, 41, 42, 60, 61, 1, 123, 9999, man0 | work, same screens and error numbers | none |
| Grant code 7 | works | once, Activate ignored the answer and timed out: base sequence numbers (§1.3) |
| Grant code 10 | works | *Invalid Form of Payment* instead of *Credit Card Verification Failure* |
| `none`, `baddev` | Transaction Timed Out | none |
| `return 2..6` | same alerts (Net 1254..1258) | none |
| `return 7` | alert "wireless network is busy (Net 1259)", then Activation Failed | the VIIx ignores it and times out after 90 s |
| Cancel while waiting | Incomplete Activation | none |
| Pre-activated, unknown device | Need To Register | none |
| Pre-activated, known device | works | our page asked for the password first (no password in the URL); whether the VIIx run's URL had one was not determined |
| Deactivation over the air, re-activation | works | none seen (the Net 1253 alert has the same text) |
| Web clipping (test index, all pages, forms, 404, https) | works | none seen |
| Page cache | same as the VIIx | none |
| Long request as the first request after start | Net 127E, then works on the next try (the Palm learns the proxy's multi-packet address); MbxTest sends again by itself | the VIIx had the address already |
| Long request after a reply (606-byte mail, 2 datagrams) | works | none |
| iMessenger Check & Send, receive, send | works | none |
| Long mail, Get Next / Get Rest | works. Failed sometimes (iNet 145D) before an emulator fix: §4.2 | none |
| Unknown recipient, mail auth error | same texts and details | none |
| Diagnostics: Wireless Test, System Test, Channel List | work | none |
| Diagnostics Details | works | other values differ (software version, AAA batteries, MSN format); see §5 |
| MbxTest All, Info (new build, without Diagnostics first) | 8 of 8 passed | none |

## 0. Running the Palm VII emulator

- Start from the image made after Setup and never networked (`palm-vii-32-setupdone.img`), give the NV preferences
  in a file (`PALM_NVPREFS`), and **soft-reset first** (`EMU_CMDS='reset-soft;...'`). Started from that image
  without the reset, Activate and Diagnostics asked to raise the antenna ("Raise the antenna to perform wireless
  transactions", Diagnostics: "Please raise the antenna now"); the antenna key did not help, a soft reset did.
- A fresh activation: `'SECU','PK'` (our key) is the only line in the NV file and `PALM_MAN` is empty; the unit picks
  its own temporary MAN.
- **Opening the network:** on a fresh 3.2 unit, the `.Default` network configuration alias points to no configuration
  (MbxTest Info: `.Default = 0 -> 65535`). So a plain "open the default network" fails with 0x120C. Diagnostics and
  MbxTest (current build) open `.CTPWireless` by name and work from the start. The built-in applications (Activate,
  Clipper, iMessenger) were always started after Diagnostics had run for about 30 s; they were not tried without it.

## 1. Activation

### 1.1 Fresh unit, end to end

**Works.** The same screens in the same order as on the VIIx, and the same contents, apart from these:
- The Welcome screen says "Palm VII™ connected organizer" (VIIx: "Palm VIIx").
- The Terms of Service say "If 3Com accepts your application" (VIIx: "If Palm, Inc. accepts").
- After the send, the progress screen first shows **"Encrypting secure data"** with no Cancel button for a few
  seconds, then "Sending..." and "Waiting..." with Cancel. The VIIx screenshots show "Connecting..." with Cancel
  at that point instead.
- Our account page has the title **Transmitter Progress** (VIIx: *Activation Status*). Finish stores the user name
  and returns to the launcher, as on the VIIx.

Run: the unit (device 0b09c861000000) got MAN 01B001 and user `testos`. Afterwards the NV file holds the new MAN and
`'inet','UN'`, and Diagnostics Details shows *Service Activated Yes* and MAN 110593.

| | |
|---|---|
| ![](palm-vii/welcome.png) Welcome. | ![](palm-vii/security.png) Security note. |
| ![](palm-vii/billing-intro.png) Billing intro. | ![](palm-vii/pre-terms.png) Terms of Service ("If 3Com accepts"). |
| ![](palm-vii/name.png) 1 of 6. | ![](palm-vii/address.png) 2 of 6. |
| ![](palm-vii/contact.png) 3 of 6. | ![](palm-vii/service-intro.png) Service & billing intro. |
| ![](palm-vii/expiry.png) 4 of 6, expiry date. | ![](palm-vii/billing.png) 4 of 6. |
| ![](palm-vii/username-intro.png) User name intro. | ![](palm-vii/username.png) 5 of 6. |
| ![](palm-vii/confirm.png) 6 of 6: Next sends. | ![](palm-vii/encrypting.png) "Encrypting secure data" (no Cancel). |
| ![](palm-vii/sending.png) Sending. | ![](palm-vii/page.png) Granted: our page, titled *Transmitter Progress*. |
| ![](palm-vii/after-finish.png) Finish: the launcher. | ![](palm-vii/diag-details-activated.png) Diagnostics Details after the activation (taken before the emulator fix in §5: signal and base station still empty). |

### 1.2 Grant states (`spool/grant-test.txt`)

Each state was produced with one line in `grant-test.txt`, as in `activation-test-states.md`.

| code | Palm VII (3.2) | same as the VIIx? | screenshot |
|---|---|---|---|
| 0 | granted: takes the MAN, opens the account page | yes | ![](palm-vii/page.png) |
| 0, MAN 0 | "Invalid device ID. (Actv 2011)", Activation Failed | yes | ![](palm-vii/g0-man0.png) |
| 4 | *Unable to Activate*: Check Info / Try Again / Cancel | yes | ![](palm-vii/g04-unable.png) |
| 5 | *Duplicate Username*, three new names ("Usernames taken. Please try again."), OK, 6 of 6 again, Next sends | yes | ![](palm-vii/g05-duplicate.png) ![](palm-vii/g05-new-names.png) |
| 6 | *Need To Register*, OK → Welcome | yes | ![](palm-vii/g06-need-register.png) |
| 7 | *Invalid Corp Acct Number*, OK → 4 of 6 | yes (the first try timed out, see 1.3) | ![](palm-vii/g07-corp-account.png) |
| 8 | *Unable to Activate*, as 4 | yes | ![](palm-vii/g08-unable.png) |
| 9 | "...same ID as another handheld... (Actv 2006)" | yes | ![](palm-vii/g09-same-id.png) |
| 10 | **"Invalid Form of Payment"**: "You entered an invalid form of payment. Acceptable forms of payment are Visa, MasterCard, American Express, or a corporate account number." OK → 4 of 6 | **no**: the VIIx shows *Credit Card Verification Failure* | ![](palm-vii/g10-card.png) |
| 11 | "The device has never been registered... (Actv 2008)" | yes | ![](palm-vii/g11-never-registered.png) |
| 41 | "The security key could not be updated for this transaction. (Actv 2012)"; our key in `'SECU','PK'` stays unchanged | yes | ![](palm-vii/g41-key-not-updated.png) |
| 42 | "Security Error. (Actv 200A)" | yes | ![](palm-vii/g42-security-error.png) |
| 60, 61 | *Invalid Promotion Name*, OK → 4 of 6 | yes | ![](palm-vii/g60-promotion.png) ![](palm-vii/g61-promotion.png) |
| 9999 | "Developer Alert Error. (Actv 200D)" | yes | ![](palm-vii/g9999-developer.png) |
| 1, 123 (others) | "Invalid Registration Response. (Actv 201C)" | yes | ![](palm-vii/g-other-invalid-response.png) |

| | |
|---|---|
| ![](palm-vii/failed-form.png) *Activation Failed* after every alert (Try Again / Save & Exit / Exit). | ![](palm-vii/back-to-billing.png) Back to 4 of 6 (7, 10, 60, 61). |
| ![](palm-vii/back-to-welcome.png) Back to Welcome (6); the entries are kept. | ![](palm-vii/check-info.png) *Check Info* (4, 8): back to 1 of 6. |

### 1.3 The code-7 answer that Activate ignored (base issue, fixed)

The first code-7 try timed out after 90 s, although the Palm acknowledged the answer. The second try showed the
screen. The cause is the MRM sequence number. Temporary MANs cycle 0x20..0x2F, so by then the Palm was on temporary
MAN 0x25 for the second time. The base keeps a downlink seq **per MAN** and went on from its last MRM to MAN 0x25
(seq 1, the pre-activated answer much earlier), so it sent seq 2. The Palm's last received MRM, the answer to MAN
0x24, was **also seq 2**. The radio took the new MRM as a repeat: it acknowledged it and dropped it.

```
 597.677 TX MRM: MAN=000024 seq=2 5 blocks          (answer to the previous try, shown)
 643.807 Gateway: HPDATA of 280 bytes from MAN=000025 to MAN=000015 (HPID 127) to the server.
 644.208 TX MRM: MAN=000025 seq=2 5 blocks (last 11 bytes).
 644.658 MRM seq=2 to MAN=000025 acknowledged.        -> Activate goes on waiting, Transaction Timed Out
```
The base already covers this case for a MAN it has **never** sent to: it goes on from the last seq it sent to anyone
(`link.c`). It did not cover a temporary MAN that comes round again after 16 tries. Nothing here is specific to
3.2, so a VIIx would drop the MRM the same way.

**Fixed:** when the MAN changes, the base no longer gives the next MRM the seq of the one just sent. Checked with
18 activation tries (17 answered with code 4, then success): the temporary MANs went 0x21 .. 0x2F, 0x20, 0x21,
0x22; MAN 0x21 came round with seq 3 instead of 2 (2 had just gone to MAN 0x20), MAN 0x22 with 4; every answer
arrived and the last try activated the unit.

### 1.4 Network returns the request, no answer, cancel

| how | Palm VII (3.2) | same as the VIIx? | screenshot |
|---|---|---|---|
| `return 2` | "illegal logout (Net 1254)" | yes | ![](palm-vii/ret2.png) |
| `return 3` | "The Palm.Net™ service is busy or unavailable... (Net 1255)" | yes | ![](palm-vii/ret3.png) |
| `return 4` | "We received a request to deactivate this handheld..." OK / Cancel (Net 1256); Cancel → Activation Failed | yes | ![](palm-vii/ret4.png) |
| `return 5` | "The wireless network is busy or unavailable... (Net 1257)" | yes | ![](palm-vii/ret5.png) |
| `return 6` | as 5 (Net 1258) | yes | ![](palm-vii/ret6.png) |
| `return 7` | **"The wireless network is busy or unavailable. Try your transaction again later. (Net 1259)"**, then Activation Failed | **no**: the VIIx ignores it (Transaction Timed Out after 90 s) | ![](palm-vii/ret7.png) |
| `none` | *Transaction Timed Out* after about 90 s: Activate / Save & Exit / Exit | yes | ![](palm-vii/timed-out.png) |
| `baddev` | ignored: Transaction Timed Out | yes | ![](palm-vii/timed-out.png) |
| Cancel while waiting | *Incomplete Activation*: Activate / Save & Exit / Exit | yes | ![](palm-vii/cancel.png) |

### 1.5 Pre-activated path

Options → Pre-activated → Terms of Service → sends at once, as on the VIIx.

| | |
|---|---|
| ![](palm-vii/pre-menu.png) Options → Pre-activated. | ![](palm-vii/pre-terms.png) Terms of Service. |
| ![](palm-vii/pre-sending.png) Encrypting, then sending (no Cancel during "Encrypting"). | ![](palm-vii/pre-unknown.png) Unknown device: *Need To Register* (6), OK → Welcome. Same as the VIIx. |
| ![](palm-vii/pre-password.png) Known device (after an over-the-air deactivation): MAN 01B001 again. The request carries no password, so our page asks for it. | ![](palm-vii/pre-page.png) Then the usual page; Finish stores `tosmocom`. |

The VIIx screenshot of the known device goes straight to the page. On 3.2 the request for the page had no
password (`activation page: MAN 01B001, no password` in Elaine's log), so our page asked for it. Whether the VIIx
run's URL carried one was not determined.

## 2. Deactivation over the air and re-activation

**Works.** `echo testos > spool/deactivate.txt`: Elaine sent the order, and the unit confirmed within seconds:
```
00:14:49 deactivate testos (MAN 01B001, device 0b09c861000000): order sent
  unit testos (MAN 01B001) confirms: deactivated
```
Diagnostics, which was open, showed the alert at once: "We received a request to deactivate this handheld. Your
handheld is now deactivated... (Net 1253)". This is the same text as on the VIIx. OK closes Diagnostics. The NV
identity has MAN 0 again; `'inet','UN'` is kept.

Activate then starts again from Welcome with all entries empty (they had been kept after every refused grant; here a
completed activation with Finish came before the deactivation, so either may have cleared them). Filled in again and
sent, the unit got **the same MAN 01B001** with user name `tosmocom`, and Finish stored it. A second
deactivation and then the pre-activated path (1.5) also gave MAN 01B001 again. Web and mail work on the re-activated
unit.

| | |
|---|---|
| ![](palm-vii/deactivated.png) Deactivated (Net 1253). | ![](palm-vii/reactivated-page.png) Re-activated: same MAN. |

## 3. Web clipping

**Works.** Launcher → ABCNEWS → US leads to Elaine's test index. Every entry was loaded on MAN 01B001:

| page | Palm VII (3.2) | screenshot |
|---|---|---|
| index | 15 links, the https one with the lock icon | ![](palm-vii/web-index.png) |
| all features | heading, bold/italic/underline, big, list, link, table, text field, check box, button | ![](palm-vii/web-features.png) |
| minimal page | empty page, the URL as title | ![](palm-vii/web-minimal.png) |
| max size 1024, over the limit | the full pages ("Max !!", "Over !!") | ![](palm-vii/web-max.png) ![](palm-vii/web-over.png) |
| text and wrapping | wrapping, punctuation, Latin-1, mono-spaced | ![](palm-vii/web-text.png) |
| 1024, 2048, 4096, 8192 bytes | all loaded (8192: 17 datagrams) | ![](palm-vii/web-1024.png) ![](palm-vii/web-8192.png) |
| embedded images | 16x16, 64x32, full width, centred, border, alt text | ![](palm-vii/web-images.png) |
| error reply | "Page not found. (404)" | ![](palm-vii/web-error.png) |
| forms (GET, POST) | both arrive; the fields of **both** forms are sent, `&` as `%26`, space kept: `q=hello&name=&note=a b%26c`. Same as the VIIx | ![](palm-vii/web-form.png) ![](palm-vii/web-form-get.png) ![](palm-vii/web-form-post.png) |
| horizontal rules | left, centre, right, default | ![](palm-vii/web-hr.png) |
| missing page | "Page not found. (404)" | ![](palm-vii/web-404.png) |
| secure page (https) | "This page came encrypted." (key version 100, our key from `'SECU','PK'`). The activation page (https) worked too | ![](palm-vii/web-https.png) |

**https:** works on 3.2 with our key, given the same way as on the VIIx (`PALM_SECU_PK` from `palmsec.py pub`,
also kept in the NV file).

**Page cache:** the same as the VIIx. Counting Elaine's requests:

| action | request to the server? |
|---|---|
| Back arrow | no |
| History list: open it, pick an entry | no (stored copy) |
| tap a link to a page already stored (1024 bytes) | yes |
| submit a form | yes |

![](palm-vii/web-history.png)

## 4. iMessenger

| test | Palm VII (3.2) | screenshot |
|---|---|---|
| Check & Send, receive | works. With a short and a 16000-character mail waiting, the first check got the short one and showed "1 Messages have been retrieved. This is the maximum amount able to be received at one time. You have more messages..."; the next check got the long one | ![](palm-vii/mail-more-waiting.png) ![](palm-vii/mail-inbox.png) |
| long incoming mail | the first 5000 characters, then **More...** | ![](palm-vii/mail-long-more.png) |
| Retrieve More | "About 11000 characters left to receive", Get Next ("next 5050 characters") / Get Rest ("next 6000 characters"). Same dialog as the VIIx | ![](palm-vii/mail-retrieve-more.png) ![](palm-vii/mail-get-rest.png) |
| Get Next / Get Rest | works; failed sometimes before the emulator fix, see 4.2 | ![](palm-vii/mail-getnext-145D.png) ![](palm-vii/mail-get-rest-done.png) |
| sending | works: a 606-byte mail in 2 datagrams, joined by Elaine (`RMP: ... complete, 2 datagrams, 606 bytes`) | |
| unknown recipient (`nosuchuser`) | "Some of your messages were not able to be sent and are still in the Outbox"; Details: `(0x00000226)Message Error Suggested Action: Verify the Internet addresses...`. Same as the VIIx | ![](palm-vii/mail-unknown-recipient.png) ![](palm-vii/mail-unknown-recipient-details.png) |
| `ELAINE_MAIL_AUTH=strict`, MAN without an account (01B002) | "Authentication Error, Suggested Action: Check your username and password"; Details: `Server Error:(0x00000226) (Server Error Text: No account for this handheld.)`. Same as the VIIx | ![](palm-vii/mail-auth-error.png) ![](palm-vii/mail-auth-error-details.png) |

### 4.1 Long request as the first request: Net 127E (explained; works when the application sends again)

A request of more than one datagram (RMP) goes to the proxy's **multi-packet address**, which the INet library learns
from the sender of any reply and keeps in its preferences (the VIIx had one from earlier replies). A fresh unit has
none, so the long request fails at once with netErrStaleMultiPktAddr (0x127F) and nothing is sent. **Closing that
socket** then sends a short request for the empty URL `http:///`, learns the address from the answer and returns
**0x127E** (netErrMultiPktAddrReset): "the address is new, send the request again". iMessenger shows that code as
**"Your handheld needs an updated server address. Try your transaction again. (Net 127E)"**; the next Check & Send
goes through.

Elaine first answered `http:///` with the test index (2 datagrams); only the first one is read, the rest came back
undelivered. Elaine now answers it with the smallest page (one datagram). MbxTest's Mail sends again after 0x127E
and passes on a fresh unit with a 645-byte (2-datagram) mail as its first request.

```
00:53:37 request MAN=01B001 port 23335 -> 0: 803a000445120000
  ... url=http:/// checkmail=(0, 0)
```

![](palm-vii/mail-long-first-127E.png)

### 4.2 The Palm stopped receiving partway through a long mail reply (emulator fault, fixed)

Get Next and Get Rest answers are 2..8 datagrams of 512 bytes, each one MRM of 30 blocks. The Palm VII sometimes
acknowledges the first few, then stops receiving altogether: after each received frame the Palm normally switches
its receiver on again, and after the last acknowledged MRM it does not do so for about 30 s. No ACK or REB comes
back. The base repeats each MRM
4 times, returns the datagram (NO_TRANSFER), then sends AKT. After about 50 s iMessenger shows **"Your handheld lost
connection with the server. Wait a few minutes and try again. (iNet 145D)"**. Trying again often works.

| try | answer | result |
|---|---|---|
| Get Next (5000 characters), twice | 7 datagrams | 2 acknowledged, then nothing: iNet 145D, both times |
| Get Rest (6000 characters) | 8 datagrams | all acknowledged (seq 14 → 1 included): the mail complete |
| `ELAINE_BODY_MAX=1500`: Get Next | 2 datagrams | works (![](palm-vii/mail-get-next-1500.png) ![](palm-vii/mail-get-next-1500-done.png)) |
| `ELAINE_BODY_MAX=1500`: Get Rest | 8 datagrams | 6 acknowledged, then nothing: iNet 145D; tried again: all 8, complete (![](palm-vii/mail-get-rest-retry-done.png)) |
| first Check & Send of the 16000-character mail | 7 datagrams | all acknowledged |

```
 274.404 TX MRM: MAN=01B001 seq=13 30 blocks    275.606 ... acknowledged.
 275.606 TX MRM: MAN=01B001 seq=14 30 blocks    276.808 ... acknowledged.
 276.808 TX MRM: MAN=01B001 seq=1 30 blocks     (no answer; repeated at 279.2, 281.7, 284.1)
 286.477 Gateway: returned datagram for MAN=01B001 port 23338 (traffic state 3) to the server.
 296.147 Base: sending AKT to MAN=01B001 (2 failures).
```
The sequence number is not the cause: the same 14 → 1 wrap passed in the Get Rest that worked, and in the second
failure the Palm stopped at seq 6. It was not seen on the VIIx: its logs show such long replies acknowledged through
(including the 14 → 1 wrap).

**Cause: the emulated radio's timer came late.** The Palm VII uses a timer in its radio DSP for short waits: after
a received frame, and before it keys the transmitter for the ACK, it asks the DSP for a few milliseconds (2.6 to
7.6 ms) and waits for the DSP's interrupt. It also gives each such wait a timeout of its own, about 20 to 30 ms.
When the timeout comes first, the Palm treats the radio as failed: it stops where it is, sends nothing, and leaves
the receiver off until it restarts the DSP about 30 s later. That is the gap above. The emulator only checked the
DSP timer every 32768 instructions while the Palm was busy (as it is right after a 30-block frame), so the timer
came up to 22 ms late. Mostly that was still in time; now and then it lost the race. Neither the Palm VII's
software nor the base nor Elaine was at fault. Long replies made it likely because each one has many such waits
while the Palm is busy. A real Palm VII does not have this delay.

The emulator now handles the DSP's timer (and its other timed events) at their emulated time, at most 0.5 ms
late. Checks, with a 9000-character mail (9 datagrams on the first Check & Send):

| emulator | runs | result |
|---|---|---|
| old timer handling | 6 | 2 stalled as above (datagrams returned, AKT, iNet 145D). In each, the timer came 22 ms after the Palm set it for 5.6 ms, and the Palm had already given up |
| old handling, one timer in 97 made 30 ms late on purpose | 1 | stalled at the late timer, the same way |
| fixed | 4, plus a Get Rest of 4000 characters | all acknowledged, nothing returned, no AKT |

## 5. Diagnostics

| test | Palm VII (3.2) | same as the VIIx? | screenshot |
|---|---|---|---|
| Options menu | Wireless Test, System Test, Channel List..., About Diagnostics | yes | ![](palm-vii/diag-menu.png) |
| Wireless Test | "The Wireless Test was successful." | yes | ![](palm-vii/diag-wireless-test.png) |
| System Test | "The System Test was successful." (base: `ICMP echo request from MAN=01B002 ..., answered`) | yes | ![](palm-vii/diag-system-test.png) |
| Channel List, `BASE_ARGS='--svp3-channel 3601 --svp3-channel 3741 --svp3-channel 3802'` | 3701 (in use, signal 37), 3981, 3601, 3741, 3802, 3701 | yes (the channel in use reads 3701 on the emulator, as on the VIIx) | ![](palm-vii/diag-channel-list.png) |
| Details | Service Activated Yes, Signal Strength % 100, Software Version v.3.3, AAA 2.50, Transmitter Charge 5.50, Scheduled Charge "Not Scheduled", Base Station "1 1", MSN 11/2/116833/0, MAN Number | yes for Signal Strength and Base Station. Other values differ: Software Version v.3.3 (VIIx v.5.0), AAA 2.50 (VIIx 3.06); the MSN has 4 fields (VIIx: 6). Both units now show "Not Scheduled" (see below) | ![](palm-vii/diag-details.png) |

Signal Strength % and Base Station used to stay empty, with Scheduled Charge "Charging". The emulator answers the
transmitter charge-state query with "not charging, nothing scheduled", but a fault in the emulator's memory fill
cleared only every other 4 bytes of the answer, so the charging flag came from leftover memory. Details does not
read the radio values while the transmitter charges. Fixed in the emulator; the base was not involved. The charge
state is still the emulator's fixed answer, not a modelled charger. A real Palm VII (3.2) with a fresh transmitter
battery also shows "Not Scheduled".

## 6. MbxTest (final regression)

The current MbxTest build opens `.CTPWireless` by name. It was started straight after a soft reset, **without
Diagnostics first**, after all the other tests.

- **Info:** `open .CTPWireless: 0x0000`, my IP 10.1.176.1, MAN 110593 (0x0001B001), proxy 10.1.134.165 port 5002,
  configurations 0 `.Default`, 1 `.DefWireline`, 2 `.DefWireless`, 3 `.CTPWireline`, 4 `.CTPWireless`,
  5 `_RAMCTP`, `.Default = 0 -> 65535`, radio on with a channel, signal −73 dBm / 100 %, base 0x00000101,
  radio ID 0B09C861 0001B001. Battery and network load: "-".
- **All:** TCP 10/8, TCP host, UDP host, ping 10/8, ping host, CTP, Web, Mail: **8 of 8 passed**.

| | | |
|---|---|---|
| ![](palm-vii/mbxtest-info-1.png) | ![](palm-vii/mbxtest-info-2.png) | ![](palm-vii/mbxtest-info-3.png) |
| ![](palm-vii/mbxtest-all-2.png) | ![](palm-vii/mbxtest-all.png) 8 of 8 passed. | |

## 7. Open points

1. ~~Net 127E~~ (4.1): explained (multi-packet address); Elaine answers the empty URL with one datagram.
2. ~~Receive stops~~ (4.2): an emulator fault (the DSP timer came late), fixed in the emulator.
3. ~~Base: a temporary MAN that comes round again gets a seq equal to the radio's last one~~ (1.3): fixed.
4. ~~Diagnostics Details: signal and base station fields stay empty on 3.2~~ (§5): an emulator fault (the charge state came back half cleared), fixed in the emulator.
