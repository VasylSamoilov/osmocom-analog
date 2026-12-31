# Error replies and the texts the Palm VIIx 3.5 shows (Clipper, iMessenger)

This file maps each error result a CTP server (Elaine) can send to what the Palm puts on screen. Wire formats are in `10-ctp.md` §4 and §9 and `11-cml-clipper.md` §2.2. All texts below are the US English texts of the Palm VIIx 3.5, quoted verbatim (`\n` = line break).

Notation:
- `[inf]` marks an inference.
- "#n" numbers a text in the Palm's iNet error text list (n = low byte of the inetErr, §2.1) or in iMessenger's result text list (§2.2).
- "unverified" means not yet seen on the emulator; see §5 for what has been seen. Unverified statements are [inf].

---

## 1. How the texts are built

### 1.1 ErrAlertCustom, used by Clipper and by iMessenger for INet errors

Prototype: `ErrAlertCustom(err, errMsgP, preMsgP, postMsgP)` (SDK `ErrorBase.h`).

1. **Alert choice by class** (err & 0xFF00):
   - Classes 0x7F00 (errInfoClass), 0x1200 Net, 0x1400 iNet, 0x1A00 Web and 0x1E00 Pwr default to **Information** alerts.
   - Every other class gets **Error** alerts.
   - Class 0x7F00 also sets err = 0, so no code is appended.
2. **Text:**
   - If errMsgP is NULL, the text is entry err & 0xFF of the system's error text list for the class (err >> 8); class 0x8000 uses list 0. A text starting with `<*` redirects to another code.
   - Otherwise the text is a copy of errMsgP.
3. **Code suffix**, only if err ≠ 0:
   - The suffix is `" (" + class name + " " + last 4 digits of StrIToH(err) + ")"`. For example ` (iNet 1447)`.
   - The suffix is appended **before** the directives below are removed.
4. **Leading directives** `<..>` are parsed and stripped:
   - `<TE>` gives Error alerts, `<TI>` Information, `<TW>` Warning, `<TC>` Confirmation.
   - `<1>` gives the OK+Cancel variant.
   - `<0>`/`<1>` also mark per-button follow-up texts.
5. **Display:** `FrmCustomAlert(alert, pre, text, post)`. The alert message is `^1^2^3`, so the screen shows **pre + text + post**. A NULL pre or post becomes "".

### 1.2 Clipper: response result → alert (unverified)

1. INet stores the result, the 32-bit detail and the reason text.
   - It reads the `F(32)` detail only if rspSize ≥ 4.
   - It then takes the rest of the datagram (and further reads) as the reason text.
2. `INetLibSockHTTPAttrGet`:
   - attribute 14 (Result) returns the result translated with the detail into an inetErr (the table in §2.1);
   - 15 returns the detail;
   - 16 returns the reason, only when one was received.
3. The Web Library, when it renders the response:
   - reads Result;
   - **reads the detail only if Result ≠ 0**;
   - **reads the reason only if detail ≠ 0**;
   - for Result 0x1444 (truncated) it sets a flag and clears the error, so the page is still rendered;
   - it passes the error on to Clipper.
4. Clipper:
   - Errors 0x1A05 and 0x145B are not shown. 0x126A becomes 0x126C.
   - **No reason** (detail was 0): `ErrAlertCustom(err, NULL, NULL, "")`. The screen shows the iNet error text + ` (iNet 14xx)`.
   - **Reason present:** the post string is `" (%ld)"` if detail < 1000, else `" (%08LX)"`. Then `ErrAlertCustom(0x7F00, reason, NULL, post)`. The screen is an **Information** alert with **server text + " (detail)"**, and no built-in text.
     - A server text that starts with `<TE>` or `<TW>` changes the alert type (§1.1 step 4) [inf].
     - Whether StrPrintF honours `%08LX` with a capital L is not checked [inf].

**Consequence:**
- The Palm's own texts are reached **only with detail = 0** (or rspSize < 4).
- Any non-zero detail shows the server's text instead. With an empty text the alert shows only ` (detail)`.
- So the detail → inetErr table in `11-cml-clipper.md` §2.2 (HTTP 404 → 0x1430, 0xC2070001 → 0x144C, …) decides the inetErr, but **Clipper never shows that inetErr's text**.
- 11 §2.2's advice ("use result 4 with the HTTP status for a page-specific message") therefore produces the server's text, not the Palm's 404 text.

### 1.3 iMessenger

Two places show results:
- The **Transaction Results** form shows a summary.
- The **Details** button opens the **iMessenger Log**, which shows the log text. The button is hidden when there is no error. [inf: the Details → Log link.]
- On a header error, the Results form comes up with the error branches below.

**Server error code (`F(32)` in an error header or in an ack):**
```
bits 31..28  ignored
bits 27..16  num     shown as "(0x" + 8 hex digits + ")" (StrIToH). The value is free: the Palm defines no numbers
bit  15      resume  -> the next Check & Send resumes
bits 14..8   action  index into the "Suggested Action" list; 0 = no line
bits  7..0   class   index into the class list; 0 = no line
num == 0xFFF -> class 2, action 2, resume 1, whatever the other bits are
```

Class texts:

| # | text |
|---|---|
| 1 | `Server Busy` |
| 2 | `Server Error` |
| 3 | `Authentication Error` |
| 4 | `A message in your mailbox is corrupt and cannot be downloaded to your handheld` |
| 5 | `Configuration Error` |
| 6 | `Message Unavailable. Partially viewed messages are deleted from your mailbox after 30 days` |
| 7 | `Memory Error` |
| 8 | `Request too big` |
| 9 | `Message Error ` (with a trailing space) |
| 10 | `Application Error` |

Action texts:

| # | text |
|---|---|
| 1 | `Wait a few minutes and try again.` |
| 2 | `Wait a few minutes and try again.  If problem persists, note the error code and contact Customer Care.` |
| 3 | `Verify the Internet addresses in your message and try again.` |
| 4 | `Note the error code and contact Customer Care.` |
| 5 | `Check your username and password and try again.` |
| 6 | `You need to update your version of the iMessenger application.  Visit www.palm.net for more information.` |
| 7 | `Free memory on your handheld.  Purging deleted messages frees memory.` |
| 8 | `Please make a smaller request.` |

**Server text:**
- In a **result 7** header, the text is CML-decoded, so it **must be CML-text** (10-ctp §9.1).
- For any other result it is used raw. It is taken exactly as received, with no NUL added, so add a trailing 0x00 [inf].
- Ack texts are always CML-decoded.
- Server text appears **only in the Details log**, as `(Server Error Text: ` + text + `)\n\n`, and only when the hidden
  "verbose errors" preference is on. Seen on the emulated Palm VII (2026-12-31): with it on
  `(Server Error Text: Cannot deliver to: nobody)`, with it off no such line.

### 1.4 Files on the Palm VIIx: Exg 1502

Clipper hands a response that is neither CML nor a picture to the Exchange Manager. On the VIIx this always ends in
*Exg 1502*:
1. The radio driver sets bit 0 of the system global `commActivityFlags` (2FBh) when the radio starts and clears it
   after the connection has closed.
2. The Web Library calls ExgPut before it closes the connection.
3. The exchange library's start returns 1502h while the bit is set, also for a transfer inside the Palm.

With the bit cleared by hand in the emulator's debugger the same response is offered to Memo Pad, so the response is
right and no server can avoid the error. A response without the URL field gives *Exg 1501* (no name for the file).

---

## 2. Table: server reply → text shown

### 2.1 Clipper (URL response, header: `U rspSize, U result, ALIGN, F(32) detail, reason text`)

The texts are the Palm's iNet error texts #n with the `<TE>` prefix removed, and each is followed by the code suffix. "Error" and "Info" are the alert types of §1.1.

| result / detail | inetErr | alert | exact text |
|---|---|---|---|
| 0, or 0x8000 ctpWarnTruncated | 0 / 0x1444 | none | the page is rendered; the truncated flag is set |
| any result 1..0x7FFF with **detail ≠ 0** (rspSize ≥ 4) | (not shown) | Info | **server reason text** + ` (<detail>)`, decimal if < 1000, else `%08LX` |
| 1 ctpErrMalformedRequest, detail 0 | 0x1442 | Error | `The request was rejected by the web clipping proxy server because its format is invalid.\n\nNote the error code and contact Customer Care. (iNet 1442)` (#66) |
| 2 ctpErrUnknownCmd, detail 0 | 0x1443 | Error | same text as #66, `(iNet 1443)` (#67) |
| 3 ctpErrProxy, detail 0 | 0x1447 | Error | `An error occurred while processing your request.\n\nNote the error code and contact Customer Care. (iNet 1447)` (#71). **This is what elaine `url_error()` produced** with its old default detail 0, so its text was never shown (fixed, §4) |
| 4 ctpErrServer, detail 0 | 0x143C | Error | `The Web server was unable to process the request due to an error on the server.\n\nNote the error code and contact the developer of this application. (iNet 143C)` (#60) |
| 5 ctpErrSecSeqNumberBad, detail 0 | 0x1428 | Info | `The server has updated the security sequence number.\n\nTry your transaction again.    (iNet 1428)` (#40). On an https request INet first resets SecLib |
| 6 ctpErrSecPublicKeyBad | 0x1429 | Info | `The server has updated the security key.\n\nTry your transaction again.    (iNet 1429)` (#41). On https the data is treated as a signed key (11 §4) |
| 7 ctpErrMsgProxy or any other value, detail 0 | 0x1445 | Error | `An error occurred while processing your request.\n\nNote the error code and contact Customer Care. (iNet 1445)` (#69) |
| no reply (read timeout) | 0x1413 | Info | `Your handheld could not connect to the server.\n\nWait a few minutes and try again. (iNet 1413)` (#19) [inf: assumes the error reaches the same path] |
| reply stops part-way | 0x145D | Info | `Your handheld lost connection with the server.\n\nWait a few minutes and try again. (iNet 145D)` (#93) [inf as above] |

**Texts that exist but cannot be reached from Clipper**, because they need detail ≠ 0, which selects the server-text path:

| detail | inetErr | text |
|---|---|---|
| HTTP 404 (result 4) | 0x1430 | `The clipping you requested is not available.\n\nVerify that the query you submitted is correct.  If you receive this message again, note the error code and contact the developer of this application.` (#48) |
| 0xC2070001 (result 3) | 0x144C | `Your handheld cannot connect to the iMessenger™ server at this time.\n\nTry again later.` (#76; ™ is 0x99) |
| 408 (result 4) | 0x1434 | `Your transaction has timed out.  The network may be busy. \n\nTry your transaction again.` (#52) |
| 0xC100000A / 0xC2060000 | 0x1448 | `You tried to access the web using an invalid address.\n\nNote the error code and contact Customer Care.` (#72) |
| 0xC201000C/0D | 0x1449 | `The query application you are using does not match its counterpart on the server.\n\nNote the error code and contact the developer of this application.` (#73) |
| 0xC2010018..24 | 0x144E..0x145A | `Content conversion error - …` (#78–#90) |

- [inf] Another INet client that shows the Result attribute with ErrAlert would show these texts; Clipper does not.
- Whether iMessenger can show 0x144C is open.

### 2.2 iMessenger (mail response)

The Results text is shown on the Transaction Results form; the Log text appears behind Details. `<class[c]>` and `<action[a]>` are the class and action texts of §1.3; "#n" numbers iMessenger's result texts.

| reply | Results text | Log (Details) text |
|---|---|---|
| header result 7, code (num, action a, class c) | `An error occurred.\n` + [`<class[c]>\n`] + [`Suggested Action: <action[a]>\n`] + `\nTap the Details button for more information.\n` | `Server Error:(0x<num, 8 hex>)\n` + [`(Server Error Text: <text>)\n\n`] + [`<class[c]>\n`] + [`Suggested Action: <action[a]>\n`] |
| header result ≠ 0 and ≠ 7 (1–6, 0x8000 …) | `An error occurred.\nServer Busy\nSuggested Action: Wait a few minutes and try again.\n\nTap the Details button for more information.\n`. The class and action are **fixed** to 1/1, and the code is ignored | `Proxy Error:(0x<result, 8 hex>)\n` + [`(Server Error Text: <raw text>)\n\n`] + `Server Busy\nSuggested Action: Wait a few minutes and try again.\n` |
| ack type 1 (send), code ≠ 0 | `Some of your messages were not able to be sent and are still in the Outbox.\n\n` + `\nTap the Details button for more information.\n` (#19, #23). The class and action are **not** on this screen | per message: `---------------\nTo: <to>\nSubject: <subj>\nStatus: Error (0x<num>)` + [server text] + [`<class[c]>\n`] + [`Suggested Action: <action[a]>\n`]. **The message stays in the Outbox and is sent again at the next Check & Send** (10-ctp §9.4) |
| ack type 1, code 0 | (no line of its own) | `Status: Message Sent OK.` (#16, #17) |
| ack type 0 (new-mail check), code ≠ 0 | `Could not check for new mail.\n\n` + `\nTap the Details…` (#20, #23) | `Could not check for new mail.\nGet Mail Error:(0x<num>)\n` + [text] + [class] + [action] |
| ack type 2 (Get More), code ≠ 0 | [inf] | `There was a problem updating this message.` / `Get More Error:(0x<num>)` … (#11, #12) |
| INet errors (timeout, …) | ErrAlertCustom alert as in §2.1 [inf: which INet errors reach it] | |

---

## 3. The five cases: reply bytes and screen text

- Each hex string is the **whole UDP payload** (RMP header `80` + CTP), as Elaine sends it after its 8-byte MAN/port prefix.
- Generator: `python3 -I` with `sys.path` set to `tools/mobitex/elaine`, then `import ctp, rmp`; a reply is `rmp.header(True, 0)` + `ctp.url_error(...)` or `ctp.mail_error(...)`.
- "unmodified" means a direct call of an existing Elaine function.
- Mail codes are `(num<<16) | (resume<<15) | (action<<8) | class`. The `num` values (SMTP-like 450/421/550/552) are a free choice [inf].

### 3.1 Page not found (Clipper)

- Palm-defined code: ctpErrServer (4) + HTTP 404, which INet translates to 0x1430 inetErrHTTPNotFound.
- Because the detail is ≠ 0, Clipper shows the server's text and **not** the built-in text #48 (§1.2).

**Recommended reply** (result 4: `url_error('Page not found.', 404, result=4)`):
```
80 ca d0 00 00 01 94 50 61 67 65 20 6e 6f 74 20 66 6f 75 6e 64 2e        (22 bytes)
80 | U rspSize=21 | U result=4 | ALIGN | F(32) 0x00000194=404 | "Page not found."
```
Shown: **Information** alert, `Page not found. (404)` (seen on the emulator, §5).

**Unmodified** `rmp.header(True, 0) + url_error('Page not found.', 404)` (result 3) shows exactly the same:
```
80 ca cc 00 00 01 94 50 61 67 65 20 6e 6f 74 20 66 6f 75 6e 64 2e
```

### 3.2 Server busy

- There is no dedicated ctpErr value.
- **iMessenger** has a dedicated text: class #1 `Server Busy` with action #1.

**iMessenger.** Header result 7, code 0x01C20101 (num 450, action 1, class 1).
- Unmodified `mail_error('', 0x01C20101)`, no text:
```
80 a5 c0 01 c2 01 01
80 | U length=4 | U result=7 | ALIGN | F(32) 0x01C20101
```
- With a log text (CML-coded): `80 c9 5c 01 c2 01 01 12 69 9d 12 e1 57 da ae 53 eb 1e 11 70 00`.
- Results: `An error occurred.\nServer Busy\nSuggested Action: Wait a few minutes and try again.\n\nTap the Details button for more information.\n`
- Log: `Server Error:(0x000001C2)\n` + [`(Server Error Text: Mail server busy.)\n\n`] + `Server Busy\nSuggested Action: Wait a few minutes and try again.\n`

**Clipper.** Unmodified `url_error('Server busy. Try again later.', 1)`:
```
80 d1 cc 00 00 00 01 53 65 72 76 65 72 20 62 75 73 79 2e 20 54 72 79 20 61 67 61 69 6e 20 6c 61 74 65 72 2e
```
- Shown: Information alert `Server busy. Try again later. (1)`.
- With detail 0 (`url_error('', 0)`, payload `80 b4 c0 00 00 00 00`), the generic #71 text `… (iNet 1447)` is shown instead.

### 3.3 Mail server down (iMessenger)

- There is no mail-specific ctpErr value.
- inetErrCTPMailServerDown 0x144C (#76, "cannot connect to the iMessenger™ server") exists only in the URL translation path, where Clipper cannot show it (§2.1).
- Closest: header result 7, class 2 `Server Error`, action 2. Code 0x01A50202 (num 421).

Unmodified `mail_error('', 0x01A50202)`:
```
80 a5 c0 01 a5 02 02
```
- With a CML log text: `80 ca 5c 01 a5 02 02 12 69 9d 12 e1 57 da ae 57 60 a9 a7 26 22 e0 00`.
- Results: `An error occurred.\nServer Error\nSuggested Action: Wait a few minutes and try again.  If problem persists, note the error code and contact Customer Care.\n\nTap the Details button for more information.\n`
- Log: `Server Error:(0x000001A5)\n` + [`(Server Error Text: Mail server is down.)\n\n`] + `Server Error\nSuggested Action: Wait a few minutes and try again.  If problem persists, note the error code and contact Customer Care.\n`
- Variant: num 0xFFF forces class 2, action 2 and resume (§1.3).

**The Palm-defined code**, result 3 (ctpErrProxy) + detail 0xC2070001, which INet translates to 0x144C:
- **Clipper**, unmodified `url_error('Mail server is down.', 0xC2070001)`:
  ```
  80 cd 4c c2 07 00 01 4d 61 69 6c 20 73 65 72 76 65 72 20 69 73 20 64 6f 77 6e 2e
  ```
  Shown: Information alert `Mail server is down. (C2070001)`, if `%08LX` prints as hex [inf]. Not #76 (§1.2).
- **iMessenger**, mail header `U length=4, U result=3, ALIGN, F(32) 0xC2070001`:
  ```
  80 a4 c0 c2 07 00 01
  ```
  - Build this with `Writer`, not with `url_error()`. url_error's size counts the whole response, so INet would wait for text bytes that never come.
  - iMessenger does not look at the code for result ≠ 7. It shows the fixed "Server Busy" row of §2.2, and the log shows `Proxy Error:(0x00000003)`.
- So the result 7 / class 2 reply above is the better substitute.

### 3.4 Unknown user (iMessenger)

The account is not known to the server. Header result 7, class 3 `Authentication Error`, action 5. Code 0x02260503 (num 550). This works for any Check & Send.

Unmodified `mail_error('', 0x02260503)`:
```
80 a5 c0 02 26 05 03
```
- With a CML log text ("No such user."): `80 c7 dc 02 26 05 03 12 75 0b 8d 21 a5 d6 15 71 17 00`.
- Results: `An error occurred.\nAuthentication Error\nSuggested Action: Check your username and password and try again.\n\nTap the Details button for more information.\n`
- Log: `Server Error:(0x00000226)\n` + [text] + `Authentication Error\nSuggested Action: Check your username and password and try again.\n`

**Variant: unknown recipient** of a sent message.
- Ack code 0x02260309 (class 9 `Message Error `, action 3 `Verify the Internet addresses in your message and try again.`).
- Bytes, as in §3.5 with this code: `80 c4 80 07 8f 81 13 01 84 80`.
- Results shows only #19 (the message stays in the Outbox). The class and action appear only in the log.

### 3.5 Message too large (iMessenger send)

Reply to a Check & Send that carried **exactly one** send: unmodified `ctp.mail_response([MailAck(0x02280808)], count=0)`, which builds one type-1 ack.
- With more sends, one ack is needed per send, in order. An extra ack hits "Invalid Response Count".
- Code 0x02280808: num 552, action 8, class 8.
```
80 c4 80 07 8f 81 14 04 04 00                                             (10 bytes)
80 | U length=9 | U result 0 | ALIGN | F(2)0 U count 0 U 0 U flags 0 | 1 wire 3 | U type 1 | U code 0x02280808 | U 0 U 0 U dataLen 0 | 0 end
```
- Results: `Some of your messages were not able to be sent and are still in the Outbox.\n\n\nTap the Details button for more information.\n`
- Log (per message): `---------------\nTo: …\nSubject: …\nStatus: Error (0x00000228)Request too big\nSuggested Action: Please make a smaller request.\n`
- The message stays in the Outbox and is resent at every Check & Send until the server acks it with code 0.

---

## 4. Findings for Elaine (`tools/mobitex/elaine/`)

- **`ctp.url_error(text)`** had a default detail of 0, so its text was never shown (Clipper showed #71 `… (iNet 1447)`). Fixed: the default detail is 1 and the result is a parameter (`url_error(text, detail, result)`).
- **`ctp.mail_error(text, code)`** sent raw Latin-1 text with result 7, which iMessenger CML-decodes (`Mail server busy.` came out as `dpkqmvngptbgtfm\rtrmf`). Fixed: the text is CML-coded with `mailtext.encode`.
  - `mail_error` answers a mail request that fails authentication (`mail.authentication_error`, §3.4).
- **`ctp.mail_response` acks (`MailAck`) carry a type (1 send, 2 Get More) and a code, no text.** A type-0 ack (new-mail error) and ack texts would need a change.

## 5. Verified vs unverified

| item | status |
|---|---|
| Clipper `(iNet 1447)` suffix for result 3, detail 0 | seen on the emulator (11 §2.2). The text body #71 is unverified |
| Clipper detail ≠ 0 → server-text rule | **seen on the emulator** (2026-12-15): result 4, detail 404, "Page not found." (Elaine `http://test.mobitex/error`) shows an Information alert `Page not found. (404)` |
| all other Clipper texts, `%08LX`, `<TE>` in server text | unverified; can be checked on the emulator by serving §3.1/§3.2 replies |
| iMessenger: refused send, Outbox retention, server text in the log, out-of-sync dialog | **seen on the emulated Palm VII** (2026-12-31) |
| all other iMessenger Results and Log texts, code bit layout | unverified; can be checked on the emulator (Check & Send with §3.2–§3.5 replies, then Details) |
| texts in §2.1 "cannot be reached" | unverified. They follow from the reason being read only when detail ≠ 0 (§1.2) |
| INet timeout / lost-connection rows | [inf] |
