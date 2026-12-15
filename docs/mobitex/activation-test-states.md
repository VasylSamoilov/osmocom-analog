# Producing every activation answer from the osmocom side

The network decides what the Palm's Activate shows. With a test file on the server and one base feature, osmocom can
produce every answer Activate knows: each grant status, the network returning the request, no answer, a wrong answer.
All states below were produced this way on the emulated Palm VIIx (Palm OS 3.5, unmodified ROM); the screenshots are
from those runs. The normal flow is in `activation-workflow.md`.

## 1. How

Elaine's activation server (`tools/mobitex/elaine/activation.py`) reads **`<spool>/grant-test.txt`** for every
activation request. Each request takes the first line and removes it; with the file missing or empty, the real decision
applies. Lines (`#` starts a comment):

| line | the answer |
|---|---|
| `N` | grant status N (0 with the MAN the server would grant) |
| `man0` | grant status 0, but MAN 0 |
| `none` | no answer at all |
| `baddev` | an answer for another device (another device identity in the answer) |
| `return T` | the base returns the request to the Palm with traffic state T (2..7), as the network does with an MPAK it cannot deliver |

`return` uses a gateway datagram (`0x41`, `src/mobitex/gateway.c`): the server asks the base to send the Palm's own
MPAK back to it, sender and addressee unchanged, the traffic state in the flags octet (MASC/MPAK traffic states).

```
echo 9 > tools/mobitex/elaine/spool/grant-test.txt              # next request: grant status 9
printf '41\nreturn 3\nnone\n' > tools/mobitex/elaine/spool/grant-test.txt   # the next three requests
```
Elaine logs each use: `TEST from grant-test.txt: 9 (instead of grant status 0)`. Without `ELAINE_SPOOL` the spool is
`tools/mobitex/elaine/spool/`.

On the Palm side: Activate's own buttons. From an error screen **Try Again** (or **Activate** on *Transaction Timed
Out*) sends again at once; screens that go back to an entry screen need **Next** up to *6 of 6*, then **Next** sends.
Each try uses the next temporary MAN (0x20..0x2F, then round again).

## 2. Grant status codes

*Alert*: an error alert with the Palm's error number (`Actv 20xx`), then **Activation Failed** (Try Again /
Save & Exit / Exit). The other codes have their own screen and no number. Our server's real decision uses 0, 4, 5 and 6 only.

| code | error number | what Activate shows, then | screenshot |
|---|---|---|---|
| **0** | granted | takes the MAN, moves to it, shows the account page | ![](activation/34-page.png) |
| 0, MAN 0 | Actv 2011 | alert, Activation Failed | ![](activation/states/g0-man0.png) |
| **4** | — | *Unable to Activate*: Check Info (back to 1 of 6) / Try Again / Cancel. Our server: password under 4 characters | ![](activation/states/g04-unable.png) |
| **5** | — | *Duplicate Username*, three new names, sends again. Our server: all three names taken | ![](activation/29-after-send.png) |
| **6** | — | *Need To Register*, OK → back to the Welcome screen. Our server: a pre-activated unit it does not know | ![](activation/states/g06-need-register.png) |
| 7 | — | *Invalid Corp Acct Number*, OK → back to 4 of 6 (billing) | ![](activation/states/g07-corp-account.png) |
| 8 | — | *Unable to Activate*, as 4 | ![](activation/states/g08-unable.png) |
| 9 | Actv 2006 | alert "Your handheld cannot be activated because it has the same ID as another handheld", Activation Failed | ![](activation/states/g09-same-id.png) |
| 10 | — | *Credit Card Verification Failure*, OK → back to 4 of 6 | ![](activation/states/g10-card.png) |
| 11 | Actv 2008 | alert "The device has never been registered", Activation Failed | ![](activation/states/g11-never-registered.png) |
| 41 | Actv 2012 | a new server key follows the answer, signed by Palm. Ours (a dummy) is refused: alert "The security key could not be updated", Activation Failed | ![](activation/states/g41-key-not-updated.png) |
| 42 | Actv 200A | alert "Security Error", Activation Failed | ![](activation/states/g42-security-error.png) |
| 60 | — | *Invalid Promotion Name*, OK → back to 4 of 6 | ![](activation/states/g60-promotion.png) |
| 61 | — | as 60 | ![](activation/states/g61-promotion.png) |
| 9999 | Actv 200D | alert "Developer Alert Error", Activation Failed | ![](activation/states/g9999-developer.png) |
| any other (1, 2, 3, 12, ...) | Actv 201C | alert "Invalid Registration Response", Activation Failed | ![](activation/states/g-other-invalid-response.png) |

| | |
|---|---|
| ![](activation/states/failed-form.png) *Activation Failed*, after every alert. | ![](activation/states/back-to-billing.png) Back to the billing entries (7, 10, 60, 61). |
| ![](activation/states/back-to-welcome.png) Back to the Welcome screen (6). | |

## 3. The network returns the request

`return T`: the request comes back to the Palm undelivered, with traffic state T. Activate reports the network error
(`Net 12xx`) as an information alert, then Activation Failed.

| T | traffic state | what the Palm shows | screenshot |
|---|---|---|---|
| 2 | IN_MAIL | "illegal logout (Net 1254)" | ![](activation/states/ret2.png) |
| 3 | NO_TRANSFER | "The Palm.Net service is busy or unavailable. Try your transaction again later. (Net 1255)" | ![](activation/states/ret3.png) |
| 4 | ILLEGAL | "We received a request to deactivate this handheld. If you canceled your service, tap OK..." OK / Cancel (Net 1256). **On an activated unit OK would deactivate it.** | ![](activation/states/ret4.png) |
| 5 | CONGEST | "The wireless network is busy or unavailable. Try your transaction again later. (Net 1257)" | ![](activation/states/ret5.png) |
| 6 | ERROR | as 5 (Net 1258) | ![](activation/states/ret6.png) |
| 7 | (not defined) | ignored: Transaction Timed Out after 90 s | ![](activation/states/timed-out.png) |

## 4. No answer, wrong answer, cancel

| how | what the Palm shows | screenshot |
|---|---|---|
| `none` (no answer) | *Transaction Timed Out* after 90 s: Activate (sends again) / Save & Exit / Exit | ![](activation/states/timed-out.png) |
| `baddev` (answer for another device) | ignored, so the same: Transaction Timed Out | ![](activation/states/timed-out.png) |
| **Cancel** while waiting | *Incomplete Activation*: Activate / Save & Exit / Exit | ![](activation/states/cancel.png) |

## 5. The pre-activated path

Activate's **Options** menu (silkscreen Menu button on the Welcome screen) has **Pre-activated**: for a unit whose
owner registered beforehand. After the Terms of Service it sends at once, without contact, billing or user names (the
request carries four fixed fields and the pre-activated mark only). Our server: a device it knows (in
`spool/accounts.json`) gets its MAN again, and then the account page as usual; an unknown one gets code 6.

| | |
|---|---|
| ![](activation/states/pre-menu.png) Options → Pre-activated. | ![](activation/states/pre-terms.png) Terms of Service: I accept. |
| ![](activation/states/pre-connecting.png) Sends straight away. | ![](activation/states/pre-page.png) Known device: its MAN, the account page, Finish. |
| ![](activation/states/pre-unknown.png) Unknown device: Need To Register (6). | |

## 6. Deactivating a unit over the air

The network's own way to end a unit's service: an HPDATA packet (HPID 0x7F, type 4) from MAN 0x15 with the unit's
device identity encrypted under the activation key. The Palm checks that the identity is its own, marks itself
deactivated and answers (HPID 0x7F, type 2, its identity encrypted the same way). Elaine sends one for each line of
**`<spool>/deactivate.txt`** (a user name or a MAN in hex, from `spool/accounts.json`), then empties the file:

```
echo tosmocom > tools/mobitex/elaine/spool/deactivate.txt
```
```
19:55:31 deactivate tosmocom (MAN 01B001, device 0b1c21d100001a): order sent
19:55:34 activation request from MAN=01B001 to MAN=000015, 37 bytes: ...
  unit tosmocom (MAN 01B001) confirms: deactivated
```
The account gets a `deactivated` time. Elaine sends through the base's gateway, which it learns from the base's first
datagram; give it at start with `ELAINE_GATEWAY=127.0.0.1:4060` (the base's `--gateway-bind`) so an order goes out
before the base has sent anything.

The unit then refuses all wireless traffic (Net 1253); the next application that uses the radio shows it:

| | |
|---|---|
| ![](activation/states/deactivated.png) Diagnostics after the order. | ![](activation/states/reactivated.png) Activate offers a new activation; it went through, same user name and MAN. |

Unlike `return 4` (§3) no confirmation is asked of the user. A unit that is off or out of reach does not get the order
(it is sent once).

## 7. Notes

- A test file left behind changes real activations: delete `grant-test.txt` after testing (an empty file is fine).
- `return 4` on an activated unit is the network's way to deactivate it; use it on purpose only.
- Our server never sends 41 for real: a key update over the air needs Palm's signature (a ROM change is on the to-do
  list). Keys go on by HotSync (`palm-ident.py set-key`).
