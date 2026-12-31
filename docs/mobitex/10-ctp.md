# CTP (Palm "Compressed Transport Protocol") between INetLib and the Elaine proxy: wire format as the Palm VIIx (Palm OS 3.5) uses it

Sources:
- Palm OS 3.5 SDK headers: CTP.h, INetMgr.h, NetMgr.h, NetBitUtils.h.
- Captures of the Palm's requests (§6, §9.4) and replies tested against iMessenger and Clipper in the emulator.

Notation:
- `[inf]` marks an inference.
- Bit fields are written MSB-first in transmission order.
- `U` is a UIntV (variable-length unsigned integer, §1).
- `F(n)` is an n-bit fixed field.
- `ALIGN` means zero bits up to the next byte boundary.

---

## 0. Protocol stack: the UDP payload is **RMP + CTP**, not bare CTP

| layer | evidence |
|---|---|
| INet "CTPWireless" config: proxy `"10.1.134.165"`, port **5002**, socket type **4 = netSocketTypeReliableMsg (SOCK_RDM)**, protocol **0x11 = UDP** | The proxy address can be overridden by the NV pref `'inet'`,`'IP'` [inf]. `NetMgr.h:187` names type 4 |
| NetLib hands SOCK_RDM to a plug-in, the RMP NetPlugIn | registered for INET 2 / RDM 4 / UDP 0x11 |
| The RMP plug-in runs over a plain UDP socket connected to the proxy | captures: every request is one or more UDP datagrams to proxy:5002 |
| SDK naming | `NetMgr.h:153` `netSocketOptSockMultiPktAddr = 0x2002 // for SOCK_RDM (RMP) sockets ... Mobitex MAN # to use for multiple packet requests` |

So every datagram in either direction is `RMP header ‖ CTP bytes`.

## 1. Bit primitives (Net Library)

- **Bit order: MSB first.** Bit offset 0 is bit 7 of byte 0.
- BitPutFixed(value, n) writes the low n bits of the value.
- Values are packed back to back with no alignment unless the format says `ALIGN`.

**UIntV encoding** (NetLibBitPutUIntV / NetLibBitGetUIntV, `NetBitUtils.h:37`):

| value | bits on the wire | total |
|---|---|---|
| 0 | `0` | 1 |
| 1–7 | `10` + 3 bits | 5 |
| 8–63 | `110` + 6 bits | 9 |
| 64–65535 | `1110` + 16 bits | 20 |
| ≥ 65536 | `1111` + 32 bits | 36 |

- The value 0 is sent only in the 1-bit form. A decoder may accept `10000` (5 bits) as 0 too [inf].
- `NetBitUtils.h:37` ("1111 Bit[32]", 36 bits max) agrees.

## 2. RMP header (one per UDP datagram, both directions)

```
F(1) last      1 = last datagram of this message
U    seq       datagram number, 0,1,2,... per socket
ALIGN          to a byte; the CTP bytes follow
```

**Sender:**
- Each datagram starts with F(1)=0, U seq (per socket, counting from 0), ALIGN.
- Payload is appended until the datagram holds **483 bytes, RMP header included**.
- A full datagram goes out with last=0.
- When the socket is shut down after the request, the last datagram goes out with bit 0 set to 1.
- On netErrOutOfPackets a send is retried up to 40× with a 25-tick delay [inf].
- **There are no ACKs and no retransmissions in RMP.**
  - Palm's design (patent US 2001/0032254 A1, "Re-transmission of Lost Packets") has a re-transmit request: a
    datagram with lastDg = 1 and dgIndex = 0xFFFF, then UInt16 numSegments and (startDg, numDgs) pairs, sent by
    a receiver whose multi-datagram message is still incomplete after a timeout. The VIIx's RMP does not
    implement it: on a timeout the receive call returns netErrTimeout (0x1212) and sends nothing, and an incoming
    dgIndex 0xFFFF would be taken as an ordinary datagram. The proxy must not send one.
- For a non-last datagram, when MultiPktAddr (socket option level 0xFFFF, opt 0x2002) is set, the destination IP is replaced by that address. With no address the send fails with netErrNoMultiPktAddr (`NetMgr.h:981`).

**Receiver:**
- At most **512 bytes** are read per datagram.
- The source IP of a received datagram becomes the MultiPktAddr for later multi-packet sends.
- F(1) last, U seq, ALIGN; the payload follows.
- Packets with seq below the next expected one (starting at 0) are dropped. So are duplicates. The rest are kept sorted by seq.
- Data is delivered strictly in order from the expected seq.
- When a packet flagged last is fully consumed, the socket is at EOF: reads return 0 bytes.
- **Reassembly of multi-packet responses is RMP's job:** the CTP response is one byte stream cut into datagrams at arbitrary byte boundaries, seq 0..n, last=1 on the final one.

INet sets MultiPktAddr after connect and reads it back after the first received bytes, for mail and URL requests.

Reply source address:
- **Safe choice: answer from 10.1.134.165 UDP port 5002 to the Palm's source port.**
- Whether the Palm filters on the source is unverified. The UDP socket under RMP is connected to proxy:5002, but each reply's source IP is recorded as MultiPktAddr and INet keeps that IP apart from the proxy IP. That suggests Elaine replies could come from another address [inf].

## 3. CTP request

### 3.1 Common head (all commands)
| field | mail | URL |
|---|---|---|
| U version = 0 (ctpHeaderVersion, CTP.h) | 0 | 0 |
| U command (CTP.h: 0 ReqURL, 1 ReqMail) | constant **1** | constant **0** |
| U contentVersion-like field | app value; iMessenger always sends **2** | HTTP attr `inetHTTPAttrReqContentVersion` (`INetMgr.h:501`) |
| F(1) encrypted | **always 0** for mail | set for scheme inetSchemeHTTPS (`INetMgr.h:259-264`), unless the socket flags force it off (or on, for any scheme) |
| if encrypted: U keyIndex (0), ALIGN | — | the rest of the request is encrypted with the Security Library (§5) |

The name "contentVersion" for the 3rd field is [inf]. For mail it is an app value (2), for URL it is the ReqContentVersion attribute.

### 3.2 ReqMail body, as iMessenger builds it
Field names in the box are this document's own.

```
U   r1       = 0                              always 0 in iMessenger
U   lowmem   = free DB memory/2 if it is below 0x2800 bytes, else 0   [inf: response size limit when RAM is low]
U   r2       = 0
F(7) time    = hour*5 + minute/12, device local time  [12-minute slots]
U   cont_w \  "continuation" = id of the last received NewMsg (id_w, id_l) when iMessenger resumes,
U   cont_l /  else (0,1) for a normal check-mail, (0,n) after "out of sync", or (0,0) for send only (§9.3)
if (cont_w || cont_l):
    U cont_date = date of that last message
    U blob_len  = length of an optional "server data CML" blob
    if blob_len: ALIGN, then blob_len raw bytes
-- then 0..n commands:
F(1)=1, F(2) type
  type 1 send mail:  F(2) 0, U 0, U len, ALIGN, len bytes
  type 2 get more:   U id_w, U id_l, U max (=6000), U cursor, U len, [ALIGN, len bytes]
  type 3 (not used by iMessenger):  U a, U len, [ALIGN, len bytes]
-- end:
F(1)=0                                         end of commands
F(1) ext-present                               0 if nothing below, else 1
  [0x80][4][32-bit netID]   if netID != 0      ctpExtNetID (CTP.h); iMessenger sends 0
  [0x83][strlen+1][name\0]  if name != ""      ctpExtUserName; iMessenger: the user name from its prefs or the NV pref 'inet','UN', cut at '@'
  [0x82][0x10][MD5(pw)]     if pw != ""        ctpExtUserPW, MD5 digest of the password string
  [0x84][1][flags]          if flags != 0      ctpExtServer flags; iMessenger sends 4 or 0 [inf: meaning]
  [0x00]                                       terminator
ALIGN
```
- Each extension byte is F(8), bit-packed with no alignment.
- Bytes are sent as they accumulate.
- After the request, the socket is shut down, so RMP flushes with last=1.
- iMessenger uses a send timeout of 3000 ticks.

### 3.3 ReqURL body (Clipper / Web library path)
After the common head, in the clear or encrypted (§5):
```
U  max(maxRspSize,1024) rounded up to KB, minus 1
                                                    (a hint to the proxy only: the device reads any length, 11 §5)
U  WhichPart  (HTTP attr 6)                         (always 0, 11 §5)
U  1                                                meaning [inf]
U  (screenWidth - 160)/16
F(1)=1
URL  in the CTP URL encoding (11 §1.1)
F(1) ext-present; if 1: [0x85][1][conv] if conv != 0; [0x01] if IncHTTP (HTTP attr 7) (id <128: no length byte); [0x00]
                    (Palm OS 4.1 also: [0x87][1][7] ctpExtCompressSupported after conv 4, bit 4 = LZ77 with
                     Primer1, 11 §1; more ids, the emulated i705's Clipper requests carry 0x02, 0x8C and 0x8D.
                     3.2 and 3.5 write no id above 0x85: their requests are byte for byte the same)
U  CheckMailHi (HTTP attr 8)
U  CheckMailLo (HTTP attr 9)
F(1) post-data-present, U postLen, ALIGN, postLen raw bytes
```
HTTP attribute numbers as in the enum order in `INetMgr.h:477-540`.

## 4. CTP response

### 4.1 Mail response (what INet parses for iMessenger)
- The bytes from RMP form one continuous bit stream.
- INet parses the header first, then the records one by one.
- If the stream ends before a header or record is complete, the reply fails with inetErrInvalidResponse.

**Header:**
```
U  length
U  result (ctpErr)
if result != 0:
    if length >= 4: ALIGN, F(32) errCode, length -= 4, ALIGN
    -> the next `length` bytes are passed raw to the app as the error text.
       So length = 4 + text length.
else:
    ALIGN
    F(2)  h1        unused by iMessenger (§9.2)
    U     count     number of new messages in this reply
                    (iMessenger: "message %d of %d"; 0 → "No new messages")
    U     h2        unused by iMessenger (§9.2)
    U     flags     bit0/bit1 select result texts and the "more mail waiting" state (§9.2)
(no ALIGN here: the first record follows directly)
```
- Records align to byte boundaries of the *original* stream.
- In effect: **every record ends with ALIGN relative to the start of the response, and raw data starts on a byte boundary.**

**Records.** Kind numbers and names as the app sees them:
```
F(1) more            0 → kind 0 inetMailRspEnd, nothing else is read
F(2) wireType
 wireType 1 → kind 1 inetMailRspNewMsg:
    U id_w  U id_l  F(2) rcpt  U cursor  F(32) date  U total  U notes  U dataLen   ALIGN
 wireType 2 → kind 3 inetMailRspUpdMsg:
    U id_w  U id_l  U cursor  U notes  U dataLen   ALIGN
 wireType 3 → kind 4 inetMailRspAck:
    U type  U code  U a  U b  U dataLen   ALIGN only if dataLen != 0
 wireType 0 → error inetErrInvalidResponse
then dataLen raw bytes
```
- For NewMsg, iMessenger stores (id_w, id_l, date) as the continuation. They come back in the next request's head (cont_w, cont_l, cont_date), so id_w/id_l work as a message id and date as a date [inf].
- The NewMsg data is the message text: CML-text-coded tagged fields. **Decoded in §9.**
- The continuation is echoed only when iMessenger resumes (§9.3); after a complete transfer the next request carries (0,1).

**End of transaction:** the record with more=0 (kind 0) makes iMessenger close the socket, show results and finish. INet does not use the header `length` on success.

### 4.2 URL response
```
U  rspSize   = inetHTTPAttrRspSize "entire ... size including header and data" (INetMgr.h:513)
U  result    = ctpErr
if result in 1..0x7FFF:
   5 ctpErrSecSeqNumberBad and secure → the sequence number is reset, inetErr 0x1428 (retry)
   6 ctpErrSecPublicKeyBad and secure → ALIGN, rspSize bytes → the Security Library as a signed key, 0x1429
   else if rspSize >= 4: ALIGN, F(32) errDetail, rest of buffer = reason text
else (0 or ctpWarnTruncated 0x8000):
   if secure request: ALIGN, the rest is encrypted
   F(1) url-present → URL (11 §1.1)
   F(1) ext-present → loop { F(8) id; 0 = end; id>=0x80 → F(8) len; 128 ContentType(≤31),
        129 ContentEncoding(≤15), 130 UncompressSize(4), 131 UntruncatedSize(4), 132 ContentVersion(2) }
        (unknown ids are not skipped on 3.2 and 3.5: don't send them; 4.1 skips unknown ids and
         reads 133 CompressedWith(1), a conversion number: 0 5-bit CML, 1 8-bit, 5 LZ77 with Primer1)
   ALIGN; content follows; ContentLength = rspSize − header bytes
        (informational: reading ends at the RMP EOF, not at this length; rspSize drives only
         "N bytes received" and Clipper's " !!" mark, 11 §5.6)
```
- A file for the Exchange Manager (any other ContentType) needs the URL field: the Palm takes the file name from it.
  Without it the VIIx shows Exg 1501. The i705 takes files; the VIIx refuses them (13-errors §1.4).
- ContentType `"image/palmos"` or `"application/cml"` selects the content kind. With no ContentType, the default follows the conversion type.
- The end of the content is the RMP EOF.

### 4.3 Timeouts and errors (INet)
| item | value |
|---|---|
| read timeout | given per INetLibSockRead; iMessenger uses **3000 ticks** |
| send timeout | given by MailReqCreate / HTTPReqSend; iMessenger 3000 ticks |
| DNS/connect timeout | capped at 3000 ticks |
| read timeout with no bytes yet | 0x1413 inetErrReadTimeout. With some bytes already received: 0x145D inetErrHostConnectionLost (`INetMgr.h:93,200`) |
| network bounces 0x1255/0x1258/0x1259 (netErrReturned…) | alert 0x145C and return 0x145B, **only if the proxy is not the default 10.1.134.165**. With the default proxy the error passes through unchanged |
| 0x1256 netErrReturnedIllegal | default proxy: alert 0x142B and a Palm.Net setting is changed. Else alert 0x142C and revert to the default proxy |
| 0x1255 on an RDM send | first time: return 0x127F netErrStaleMultiPktAddr (caller may retry) |
| retransmission | **none** in INet or RMP (§2) |

## 5. Encryption and signing
- **Mail requests are never encrypted**: the head's F(1) is constant 0.
- **URL requests are encrypted** for https, or when the socket flags ask for it; the flags can also turn it off for https:
  - the head is in the clear: version, cmd, field3, F(1) encrypted, U keyIndex, ALIGN;
  - all following bytes are encrypted to the server's public key (ECDH on sect163r1, DES-X in CFB, a 4-byte SHA-1 MIC); the same key for every proxy address. Format: 11-cml-clipper §4.
- Responses are decrypted only when the request was encrypted. The first two response UIntVs (size, result) are always in the clear and are checked before any decryption.
- **Consequences for a server:**
  - Answer mail and plain http requests with no crypto at all.
  - An https request cannot be decrypted without the private half of the Palm's key. A clear error result (for example ctpErrServer = 4 + 32-bit detail + text) is still parsed without decryption.
  - ctpErrSecPublicKeyBad hands the data to the Palm as a new key, accepted only with Palm's signature.
  - On a unit we control, NV pref `'SECU','PK'` gives the Palm our key, and the server reads and answers https (11-cml-clipper §4.5).

## 6. Test vector: iMessenger "Check & Send", UDP src port 6346, payload `80 46 40 bd 10`

```
80 = 1 | 0 | 000000                 RMP: last=1, U seq=0, ALIGN (6 pad bits)
46 40 bd 10 = 0100 0110 0100 0000 1011 1101 0001 0000   (CTP, 32 bits, exactly consumed)
bit 0        0        U version  = 0
bits 1-5     10001    U command  = 1 ReqMail
bits 6-10    10010    U field3   = 2                (iMessenger always sends 2)
bit 11       0        F(1) encrypted = 0
bit 12       0        U r1 = 0
bit 13       0        U lowmem = 0 (enough free RAM)
bit 14       0        U r2 = 0
bits 15-21   0101111  F(7) time = 47 → 09:24–09:35 local
bit 22       0        U cont_w = 0
bits 23-27   10001    U cont_l = 1                  (normal check-mail, §9.3)
bits 28      0        U cont_date = 0
bit 29       0        U blob_len = 0 (no server-data blob)
bit 30       0        end of commands (no outbox mail)
bit 31       0        no extensions (user name empty)
                      already byte-aligned
```

## 7. Minimal "no new mail" reply (from the parsers above)

UDP from 10.1.134.165:5002 to the Palm's source port, payload **`80 90 00`**:
- `80` is the RMP header: last=1, seq=0.
- `90 00` is the CTP:
  - `10010` U length = 2 (unused on success; total CTP length is used here, as in URL RspSize [inf]);
  - `0` U result = 0;
  - `00` ALIGN;
  - `00` F(2) h1;
  - `0` U count = 0;
  - `0` U h2 = 0;
  - `0` U flags = 0;
  - `0` record more=0 → inetMailRspEnd;
  - `00` pad.
- Expected effect: iMessenger takes the header with result 0, closes on the End record and shows its results; with count 0 that is "No new messages".
- **Verified in the emulator**: iMessenger shows "No new messages".
- If the request carried an outbox message (send command), this reply leaves it in the Outbox: no ack record → "Some of your messages were not able to be sent and are still in the Outbox." See §9.4.

Error reply variant:
- `U length=4+n, U result=7 (ctpErrMsgProxy) or 3, ALIGN, F(32) code, n bytes text`.
- iMessenger then takes the error path and reads n bytes of text.

## 8. Open questions
- How long the Palm waits for the *first* response byte overall. Only the per-read 3000-tick timeout is established.
- "Mail is never encrypted" is shown only at the CTP layer, not for the message body.
- CTP itself carries no request ID or sequence number. Matching a reply to its request rests on the per-request socket and port plus RMP seq.
- Meanings of request head fields r1 / r2 / field3 = 2.
- ~~The NewMsg data format~~: decoded in §9.
- ~~Response header F(2) h1 and U h2~~: unused by iMessenger (§9.2).
- Whether Elaine counted the header in the mail `length`. INet uses it only on error (as 4 + text length).
- The exact source-address check for replies, and how the Palm fills the source IP/port when it converts a downlink CUDP MPAK.

---

## 9. Mail: receive and send

iMessenger converts the message text to and from "CML text" with the Web Library. The coding below decodes the live capture in §9.4 exactly.

### 9.1 Message text = tagged fields, carried as "CML text"

**Field format.** The message is a simple text: a list of fields, each `<tag><value>\r`.
- Outgoing: tag byte, value, terminator `0x0D`; the text is NUL-terminated.
- Incoming: iMessenger decodes the record data to text, turns each `\r` into a NUL and walks the fields:
  - tag = one byte `a`–`z`, except `q` and `y`, which are errors;
  - `x` takes one more tag byte (`x?`);
  - the value runs to the NUL.
- **So a value can never contain CR. Line breaks inside the body must be LF (0x0A).**

**Incoming tags:**

| tag | goes to | meaning |
|---|---|---|
| `f` | From | **From** ("From:") |
| `s` | Subject | **Subject** ("Subj:"). If NewMsg notes bit 2 is set, it is stored with an ellipsis |
| `t`, `k` | To | **To** ("To:") |
| `c` | CC | **CC** |
| `a` | BCC | **BCC** |
| `l`/`u`, `v`, `e` | To / CC / BCC | stored with an ellipsis and marked truncated; iMessenger then shows "Distribution list truncated" [inf: server-truncated lists] |
| `r` | Reply-To | reply-to: Reply uses it (seen on the emulated Palm VII). The record field order subject, from, to, cc, bcc, replyTo, sentTo, body matches the Palm Mail DB; outgoing `r` is the "Reply To Address:" preference |
| `n` | attachments | names of unsupported attachments, LF-separated. Shown as "The attachment(s): … are not supported" |
| `z` | server data | **opaque server data** for this message. It is kept with the message and comes back in requests: §9.3, §9.5 |
| `b` | Body | **Body** |
| `h` `i` `j` `o` | body | extra body parts: `h` adds "--- start forwarded message: ---"; `j` = h + end marker; `i` = end marker; `o` = text attachment "name\n<line>\n<text>", shown as "--- text attachment "%s" follows ---" |
| `d g m p w x?` | — | ignored |

**Date is not a text field.** It is F(32) in the record (§9.2).

**CML text coding:**
- MSB-first 5-bit codes, starting at bit 0 of the data and ending with code 0, then zero-padded to a byte.
- No other compression is applied, and there is no header.

| 5-bit code | meaning |
|---|---|
| 0 | end of text |
| 1 | CML tag follows (1 bit; if 0 → 7 more bits, if 1 → back up 1 bit and read 16). Tag **0x70** = start of an 8-bit run: 8-bit chars until a 0x00 byte. Other tags are skipped with no parameters |
| 2 | one 8-bit char follows |
| 3 | `^` (decoder: v+0x5B; the encoder never emits it) |
| 4 | CR 0x0D |
| 5 | space |
| 6–31 | `a`–`z` (char − 0x5B) |

- Encoder choice: when a non-[a-z space CR] char is followed within the next 4 chars by a lowercase letter, space, CR or NUL, it uses code 2. Otherwise it opens a run with `1, 0x70`.
- Any mix of the two forms decodes.
- NUL cannot be carried.
- Avoid the byte 0x01 inside runs: the decoder treats it oddly [inf].
- Charset: Palm Latin-1 bytes [inf].

### 9.2 Receiving: the NewMsg record (wire type 1 → kind 1)

```
F(1) 1   F(2) 1
U    id_w      message id, first part; kept as the continuation (§9.3)
U    id_l      message id, second part
F(2) rcpt      0/1/2 = append own user name to To/CC/BCC; 3 = append nothing
U    cursor    0 = complete; ≠0 = more on the server ("truncated"). Sent back by Get More (§9.5)
F(32) date     compared with the device clock against 730 days
               → Palm seconds since 1904-01-01, device local time [inf: local]
U    total     iMessenger shows total − characters held as the remaining body
               → full message size in characters [inf]. Use the sum of field value lengths for "complete"
U    notes     bit 2 = subject truncated; 0x10 → "Unsupported MIME message"; other bits → other notes [inf]. Send 0
U    dataLen   must be > 0: with 0, iMessenger shows "Invalid Params"
ALIGN          relative to the start of the CTP response (§4.1)
dataLen bytes  CML text of the fields (§9.1)
```

**Duplicates.** iMessenger drops a message whose (id_w, id_l) already exists in its DB. This is done only when header flags bit 2 or bit 3 is set, or in some resume states.
- A dropped message is not counted, and still updates the continuation.
- So **ids must be unique per mailbox**.

**Header** (§4.1):
- **F(2) h1 and U h2 are not used** by iMessenger. Send 0.
- **count** must equal the number of NewMsg records. Otherwise iMessenger shows "Received %d new message(s) although %d messages were sent…" and sets its resume flag.
- **flags:**
  - bit 0 = more mail waiting on the server. The text is a low-memory one if the request reported low memory, otherwise "…more messages that will be retrieved at the next Check & Send". It also sets the resume flag.
  - bit 1 = the same text; it sets the resume flag only if the previous request was already a resume.
  - bits 2/3 = turn on duplicate dropping [inf: for re-sends].
  - 0 = "Received %d new message(s)" or, with count 0, "No new messages".

**Size limits:**
- Each UDP datagram must be ≤ 512 bytes including the RMP header (§2). Longer replies are split with RMP seq 0..n.
- When free DB memory is below 0x2800 bytes, the request field lowmem = free/2; keep the reply under it [inf].
- Get More asks for at most 6000 chars.
- Strings are 16-bit lengths. iMessenger's help text mentions "truncated at 5,000 characters" (server-side text) [inf: keep a body ≤ 5000].

### 9.3 The request's message id: what is echoed and when

iMessenger sets the head fields cont_w / cont_l / cont_date as follows:

| condition | cont_w | cont_l | cont_date |
|---|---|---|---|
| no check-mail (send only) | 0 | 0 | — |
| check-mail, resume flag clear (normal) | 0 | **1** | 0 |
| check-mail, resume flag set, saved id ≠ 0 | last stored id_w | last stored id_l | its date (+ the message's `z` server data as the CML blob) |
| check-mail, resume flag set, no saved id | 0 | 2/5/9/16 | 0 |

- The last row is set by the "out of sync" dialog: All / 3 / 7 / 14 days. So the value is days+2, and 2 = all; 7 days were seen as (0,9) on the emulated Palm VII.
- The resume flag is set:
  - at the end of a check, on a count mismatch, flags bit 0, or a message that could not be added;
  - when a check is interrupted;
  - and it survives leaving and restarting the app.
- Server design [inf]:
  - (0,1) means "the previous reply arrived completely": forget what was delivered, then send the next batch.
  - (w,l,date) means "I hold everything up to (w,l)": resend what follows.
  - Use id_w ≥ 1 so that an id never looks like (0,1).

### 9.4 Sending: decoding of the live capture, and the ack iMessenger needs

Capture: Outbox message To test@example.com, Subj Hello, Body "First message over our base", then Check & Send. UDP payload:
`80 46 40 dd 12 8d 38 ce 55 8c 89 01 5d 34 ab 15 08 b9 14 91 30 24 85 46 34 21 c4 8c eb e3 25 92 b1 83 31 45 a6 d5 72 d3 57 29 cd 85 10 00 00 00`

Bit offsets below are counted from the start of the CTP (after the RMP byte `80` = last 1, seq 0):

| bits | field | value | see |
|---|---|---|---|
| 0 / 1-5 / 6-10 / 11 | U version / U cmd / U field3 / F(1) enc | 0 / 1 / 2 / 0 | §3.1 |
| 12 / 13 / 14 | U r1 / U lowmem / U r2 | 0 / 0 / 0 | §3.2 |
| 15-21 | F(7) time slot | 55 = 11:00–11:11 local | |
| 22 / 23-27 | U cont_w / U cont_l | 0 / **1** → normal check-mail | §9.3 |
| 28 / 29 | U cont_date / U blob_len | 0 / 0 | |
| 30 / 31-32 | F(1) command present / F(2) type | 1 / **1 send mail** | §3.2 |
| 33-34 | F(2) | 0 | |
| 35 | U 0 (constant) | 0 | |
| 36-44 | U length | **39** = size of the CML text | |
| 45-47 | ALIGN | | |
| bytes 6–44 | CML text | `ce 55 8c … 85 10 00` | §9.1 |
| 360 / 361 | F(1) end of commands / F(1) no extensions | 0 / 0 | §3.2 |

- The CML decodes to `ttest@example.com\rsHello\rbFirst message over our base\r`.
- **Outgoing tags**, in order: `t` To (separators `,;\t` become LF), `r` Reply-To (the preference, only if set), `s` Subject, `z` original's server data (only for a reply or forward of a received message that had one), `b` Body.
- **No From, CC or BCC is sent.** The server must take From from the account: CTP ext user name, or the Mobitex MAN# (CTP.h:157-163) [inf].
- One type-1 command is sent per outbox message.
- Per request: ≤ 50 messages and ≤ 5000 estimated text bytes; the rest wait for the next Check & Send.

**Why the message stayed in the Outbox:**
- iMessenger registers each send as a transaction whose status starts as "no response".
- It deletes an outbox record only when its transaction has a response **and** code 0.
- With no ack, the transaction counts as unsent, and iMessenger says so.

**The ack record:** wire type 3 → kind 4.
```
F(1) 1  F(2) 3
U type        0 = error for the new-mail check, 1 = send, 2 = get more
U code        0 = success. Stored as the transaction's status; 0 → outbox record deleted
U a           unused → send 0
U b           unused → send 0
U dataLen     0, or CML text of an error/status message; ALIGN only if dataLen ≠ 0
```
- **Acks are matched by position, not by id.**
  - The n-th type-1/2 ack answers the n-th command in the order the commands were added to the request: sends first, then Get More.
  - The `type` field is not checked against the command.
  - Never send more type-1/2 acks than there were commands: the extra one gives the fatal "Invalid Response Count" error.
- Non-zero codes are shown as server texts (Server Busy, Authentication Error, …). The code → text mapping is not decoded.

**Reply that acknowledges the one sent message (no new mail)**: UDP payload **`80 a0 07 88 00`**
```
80                RMP last=1 seq=0
a0 = 10100|0|00   U length=4 [inf: total CTP bytes, unused on success] | U result 0 | ALIGN
07 = 00|0|0|0|1|11  F(2)=0 | U count 0 | U h2 0 | U flags 0 | record more=1 | wire type 3
88 = 10001|0|0|0    U type=1 (send) | U code=0 | U 0 | U 0
00 = 0|0|000000     U dataLen=0 (no ALIGN) | End record (more=0) | pad
```
- The `length` value is [inf] (ignored on success, §4.1).
- These exact bytes were not replayed. Elaine's `ctp.mail_response()` builds replies of this form; with them iMessenger sends and receives mail on the emulator.

**Reply for the same Check & Send that both acks the send and delivers one message** (54 bytes):
`80 da 80 22 78 85 8c 77 3a 36 e2 06 c1 a7 5e 55 8c 89 01 5d 34 ab 15 08 b9 14 91 30 24 85 46 34 21 c4 8c eb e3 25 92 b1 83 31 45 a6 d5 72 d3 57 29 cd 85 10 00 00`
- Ack record first, then the NewMsg (fields as in §9.6), then End.
- Record order does not matter: iMessenger handles each record by its kind.
- These exact bytes were not replayed. Elaine's `ctp.mail_response()` builds replies of this form; with them iMessenger sends and receives mail on the emulator.

### 9.5 Get More (type 2) and UpdMsg (wire type 2), briefly

- Get More:
  - `U id_w, U id_l, U max = 6000 or less, U cursor (from the NewMsg), U len, ALIGN, CML("z"+server data)`;
  - one transaction per command (type 2), so the server answers with an ack (type 2, code) and/or an UpdMsg.
- UpdMsg: `U id_w, U id_l, U cursor, U notes, U dataLen`. iMessenger finds the message by id, decodes the CML fields, appends the body and stores the new cursor and notes.

### 9.6 Worked example: one new message, no send

From test@example.com, subject "Hello", body "First message over our base". Reply to a check-mail request with (0,1), UDP from 10.1.134.165:5002 to the Palm's port.

**Payload (53 bytes):**
`80 da 00 22 58 c7 73 a3 6e 20 6c 1a 70 5e 55 8c 89 01 5d 34 ab 15 08 b9 14 91 30 24 85 46 34 21 c4 8c eb e3 25 92 b1 83 31 45 a6 d5 72 d3 57 29 cd 85 10 00 00`

```
byte 0 = 80                     RMP last=1 seq=0                                   certain (§2)
CTP bits
  0-  8  110110100   U length = 52 (total CTP bytes)                               [inf] value; unused on success
  9      0           U result = 0                                                  certain
 10- 15  000000      ALIGN                                                         certain
 16- 17  00          F(2) h1 = 0                                                   certain unused
 18- 22  10001       U count = 1                                                   certain (must equal # NewMsg)
 23      0           U h2 = 0                                                      certain unused
 24      0           U flags = 0 (nothing more waiting)                            certain
 25      1           record follows                                                certain
 26- 27  01          wire type 1 = NewMsg                                          certain
 28- 32  10001       U id_w = 1                                                    value [inf]: any unique id, w≥1
 33- 37  10001       U id_l = 1                                                    value [inf]
 38- 39  11          F(2) rcpt = 3 (don't add own name to To/CC/BCC)               certain path; 0 would add it to To
 40      0           U cursor = 0 (message complete)                               certain
 41- 72  E746DC40    F(32) date = 2026-12-15 12:00:00, s since 1904                [inf] epoch/local time
 73- 81  110110000   U total = 48 (16+5+27 chars held → 0 left)                    [inf] meaning
 82      0           U notes = 0                                                   certain
 83- 91  110100111   U dataLen = 39                                                certain
 92- 95  0000        ALIGN (absolute)                                              certain
bytes 13..51 (39 B)  CML of "ftest@example.com\rsHello\rbFirst message over our base\r"  certain (the coding decodes the live capture)
byte 52 = 00         End record (more=0) + pad                                     certain
```
- The CML is the same as the captured outgoing text except its first byte. `f` = code 0x0B gives `5e`; `t` = 0x19 gives `ce`. The rest, `55 8c 89 …`, is "test@example.com" and so on, using code 2 escapes for `@ . H F`.
- These exact bytes were not replayed. Elaine's `ctp.mail_response()` builds replies of this form; with them iMessenger sends and receives mail on the emulator.

### 9.7 Push / notification of new mail: none found

All of this section is [inf].

- iMessenger handles only these launch codes: 0, 1, 2, 3, 5, 11 and 0x13 (sysAppLaunchCmdAddRecord) (values from `SystemMgr.h:119-269`).
  - It does not handle AlarmTriggered (6) or DisplayAlarm (7).
  - It has no custom launch codes.
- iMessenger sets no alarms and registers for no notifications.
- INet Library:
  - registers only for the antenna notification 'tena';
  - launches apps only for file: URLs and for mailto: (iMessenger, to compose mail);
  - opens the mail socket only inside a user transaction (§3.2).
- The radio stack posts only the key event vchrRadioCoverageOK (`Chars.h:207`) to applications.
- **Conclusion [inf]:** the server cannot make iMessenger fetch mail. Mail moves only when the user taps Check & Send. The flags bits 0/1 just tell the user to check again.
- Not checked: Launcher, the "Buttons" panel, and the activation apps, for an antenna-up auto-check.

### 9.8 The fields by name (INetMgrMail.h) and what iMessenger does with them

The application side of this protocol is the INet library's mail socket (INetLibSockMailReqCreate,
...ReqAdd, ...ReqSend, then INetLibSockRead of the decoded reply). Its parameter blocks and reply records are
described in `INetMgrMail.h` of the Palm OS 3.0 SDK (1998); later SDKs keep only the trap numbers. Palm OS
3.5 reads the same blocks except the first, which is 0x68 bytes there. MbxTest's Mail button uses this API
(`tools/mobitex/palm-test/`).

Calls, as iMessenger makes them: INetLibSettingSet proxy type CTP (1) and proxy port 5002, INetLibSockOpen
with scheme `inetSchemeMail`, **INetLibSockConnect** (with the proxy set it only records it; without it the
request calls fail with inetErrInvalidRequest 0x140A), INetLibSockMailReqCreate (the "new mail" block),
one INetLibSockMailReqAdd per command, INetLibSockMailReqSend, then reads.

Request:

| wire (§3.2, §9) | name | what iMessenger sends |
|---|---|---|
| CTP head field 3 | contentVersion | 2 |
| U m1 | truncationSize | 0 |
| U m2 | availMemory | 0; free memory / 2 when below 10240 bytes (it also selects the "memory getting low" text) |
| U m3 | – | 0 |
| U id_w, U id_l | id (the patent's checkNewMailID) | (0,0) no mail check; (0,1) normal check; the last stored message's id to resume; (0, days+2) from the out-of-sync dialog: 2 all, 5 / 9 / 16 = 3 / 7 / 14 days |
| U date, U len + data | – | only with an id: the message's time stamp and CML of `z` + its server data |
| command 1, send | INetMailSendType | F(2) priority, always 0; U 0 (attachments: none); the CML text. The read and delivery confirmations of the 1998 block are not on the wire |
| command 2, Get More | INetMailGetMoreType | id, then **max: 0 Get Next, 1 Get Rest, 6000 Get Rest capped at 6000 characters**, then the cursor (bodyEndOffset) and `z` |
| command 3 | INetMailServerType (serverCmd, params) | never sent by any ROM application |
| ext 0x83 / 0x82 / 0x84 / 0x80 | username / MD5(password) / server flags / networkID | user (cut at `@`); password only with a user; flags 4 with a hidden "verbose errors" preference; networkID never |

Reply:

| wire | name | meaning |
|---|---|---|
| header U length / U result / [F(32)] | rspSize / proxyErr / serverErr | result 7 with a code: the code's texts (13-errors); other non-zero results show "Server Busy" |
| header F(2) | contentType | 0 |
| header U | newMsgs | NewMsg records + duplicates dropped + command-0 acks; a mismatch makes the Palm resume, newMsgs > 0 with nothing received is an error |
| header U | updMsgs | not used |
| header flags | moreMailAvail | bit 0 more mail waiting; bit 1 the same for a resumed request; bits 2/3 drop messages the Palm already holds |
| NewMsg F(2) | addrType | 0/1/2: the Palm adds its own user name to To/CC/BCC; 3: nothing (the safe value) |
| NewMsg U cursor | bodyEndOffset | 0 complete; else where Get More continues |
| NewMsg F(32) | timeStamp | the message's date, seconds since 1904, local time |
| NewMsg U total | **serverMsgSize** | the size of everything the server sent for the message: every field value (the whole body, `z` included). The Palm subtracts what it holds to show "characters left" (unsigned: too small a value shows ~4294967000) |
| NewMsg / UpdMsg U notes | serverNoteID | bits: 0x01 don't infer the Get Next size again, 0x02 heading only, 0x04 Subject truncated, 0x10 Unsupported MIME message, 0x20 encrypted, 0x40 Unsupported MIME type, 0x80 Unsupported encoding |
| Ack U cmd, U code | cmd, serverErr | one per command in request order (sends, then Get More); a send leaves the Outbox only with code 0; command 0 = "Could not check for new mail" |

There is no field for the Get Next part size: the Palm takes it from what the server sent. A Get More for a
message the server no longer has: code class 6, "Message Unavailable. Partially viewed messages are deleted
from your mailbox after 30 days".

### 9.9 Open questions (mail)
- The trigger of iMessenger's "Connection Timeout" text.
- What Palm's server brought back for the out-of-sync request (0, days+2). Elaine sends the mails of those days (30 days
  for All) and all that were not confirmed; the Palm VII stores them, and nothing comes twice at the next check.
