# Web Clipping on the Palm VIIx 3.5: CTP URL request, URL response, CML content, https

This file covers what an Elaine-compatible proxy must do to answer **Clipper**. It continues `10-ctp.md`, which covers RMP, UIntV, the CTP request head, and the URL request/response skeleton.

**Sources:**

- SDK headers: `sdk-5r4/include/Core/System/CMLConst.h` (CML tag enum and flag bits; it exists only in 5r4), `sdk-3.5/include/Core/System/CTP.h`, and `sdk-3.5/include/Libraries/INet/INetMgr.h`.
- Ground truth: the 15 PQAs (`pqa `/`clpr` record databases) that come with the Palm VIIx. The CML layouts below decode **every CML record of all 15 PQAs**, ending 0–7 bits before the end of the data, i.e. at byte padding.
- Emulator observations: the live request vector of §1.2, the Clipper screens.
- `[inf]` marks an inference.

---

## 1. CTP URL request

### 1.1 URL field encoding

The Palm encodes the URL twice, once in 8-bit mode and once in 5-bit mode, and uses 5-bit mode only if that result is **strictly shorter**.

```
F(3) scheme   0 "http://"  1 "https://"  2 "ftp://"  7 none            (CTP.h CTPSchemeEnum)
              - The prefix is removed before encoding.
              - Scheme 7 keeps the whole string, e.g. "file:..." or "palm:...".
              - A URL with no ':' at all is coded as scheme 0, with the string kept as is.
F(1) mode     0 = 8-bit, 1 = 5-bit
mode 0: the string bytes and the terminating 0x00, 8 bits each          ((len+1)*8 bits)
mode 1: a sequence of F(5) codes, checked in this order:
        ".com" -> 2    "www." -> 3    '/' -> 4    '.' -> 5    'a'..'z' -> c-0x5B (6..31)
        any other byte -> 1 then F(8) byte  (upper case, digits, ':', '?', '=', '&', '%', ...)
        end -> 0
```
- Decoding is the exact inverse. In mode 0 the bytes run up to 0x00.
- There are **no base-26 numbers in the CTP URL field itself**.
- Base-26 numbers (digits 'a'..'z' = 0..25, most significant first) are used only by the `file:` scheme (§3.5) and for form ids (§3.4).

### 1.2 Live test vector: ABCNEWS, "US" link (emulator, payload to 10.1.134.165:5002)

Payload: `803a0004451198e89ab982b282254d19130a465d49e09ac11d34aba56e651000` (32 bytes).

| bits | field | value |
|---|---|---|
| 0 / 1 / 2-7 | RMP last / U seq / ALIGN | 1 / 0 |
| 8 | U version | 0 |
| 9 | U command | 0 = ctpCmdReqURL |
| 10-29 | U contentVersion (`inetHTTPAttrReqContentVersion`) | 0x8001 = ctpContentVersion1 |
| 30 | F(1) encrypted | 0 |
| 31 | U maxRspSize KB−1 | **0 → "1 KB"**: Clipper's default Max size of 1000; a hint only, see §5.1–§5.2 |
| 32 | U WhichPart | 0 |
| 33-37 | U (const) | 1 |
| 38 | U (width−160)/16 | 0 → 160 px |
| 39 | F(1) | 1 |
| 40-42 | F(3) scheme | 0 http:// |
| 43 | F(1) mode | 1 (5-bit) |
| 44-248 | 5-bit codes | `3`www. `6`a `7`b `8`c `19`n `10`e `28`w `24`s `5`. `12`g `20`o `2`.com `4`/ `21`p `6`a `17`l `18`m `4`/ … `4`/ `14`i `19`n `9`d `10`e `29`x `5`. `13`h `25`t `18`m `17`l `0`end |
| | URL | `http://www.abcnews.go.com/palm/sections/us/index.html` |
| 249 | F(1) ext-present | **0: no extensions, so no ctpExtConvertTo, so conversion = ctpConvCML (5-bit)** |
| 250 / 251 | U CheckMailHi / Lo | 0 / 0 |
| 252 | F(1) post-data | 0 |
| 253-255 | pad | 000 |

- The URL is exactly the `href` of the "US" hyperlink in the built-in abcnews.pqa `index.html` (§3.3 decode). Clipper passes PQA hrefs through unchanged.
- **Response size limit.**
  - The request asks for "1 KB" only because Clipper's MaxRspSize preference defaults to 1000. It can be changed only in the hidden debug-mode Open URL dialog (§5.1).
  - The device enforces no limit: INet and the Web Library read to RMP EOF, and ctpWarnTruncated is accepted silently (§5.2, §5.3).
  - Larger CML pages display completely: 2–8 KB should be safe, and tens of KB is the zone of possible memory errors [inf].

### 1.3 What Clipper sets per request

INet settings (INetMgr.h) per request:

| setting | value |
|---|---|
| 9 MaxRspSize | Clipper's preference (§5.1) |
| 10 ConvAlgorithm | **0 (ctpConvCML)**, or **3 (ctpConvNone)** for a link flagged "no conversion" (§5.8) |
| 11 ContentWidth | 0xA0 = 160 |

Then the request is sent:
- **http/https, or any URL with POST data:**
  - INetLibSockOpen;
  - SockSettingSet(12 = inetSockSettingFlags, flags);
  - HTTPReqCreate with `"GET"` or `"POST"`. POST is used when post data is present.
  - HTTPReqSend(postData, StrLen).
- **Otherwise** (`file:`, `palm:`, `mailto:` …): INetLibURLOpen.

A conversion type ≠ 0 goes into the request as extension `[0x85][1][conv]` (10-ctp §3.3). By default there is no extension.

The link → request path:
- A tapped link is resolved with INetLibURLsAdd against the current page URL.
- Clipper then requests that URL, with the link's post data and with `inetOpenURLFlagKeepInCache` set.
- A Back or History entry is shown from the cache instead (§5.7).

**LZ77.**
- The Palm VIIx 3.5 software has no LZ77/LZSS decoder [inf].
- Conversion → compression id: 0→1 BitPacked, 1→0 None, 2→2 LZ77, 3→0.
- Clipper only ever asks for 0 or 3 on the VIIx 3.5; the VII 3.2 asks only for 0; the i705 (4.1) asks for 4 (`ctpConvBest`) by default.
- The `ctpConvBest`/`LZ77Primer1` values and the `ctpExtCompressSupported` extension of the 5r4 CTP.h are later additions. VIIx 3.5 never sends them.
- **A server answering the VIIx 3.5 must send 5-bit CML** for conv 0.

**Primer1 LZ77 (Palm i705, OS 4.1).**
- With conv 4 the i705 sends request extension `0x87 ctpExtCompressSupported` = 7 (bit 4 = LZ77 with Primer1; 3 without the Lz77 library) and needs response extension `0x85 CompressedWith` (133). CompressedWith is a conversion number: 0 → 5-bit CML, 1 → 8-bit, 5 → LZ77 with Primer1 (INetLib 4.1 0xB220).
- With CompressedWith 5 the Web Library code in Clipper expands the body with the Lz77 library, the Primer1 dictionary of Clipper_enUS `tbin` 0x300D (2019 bytes expanded) in its ring, into a buffer of max(2019, UncompressSize), and parses the result as 8-bit CML.
- The ring: the primer at positions 1 to 2019, the page's first byte at 2020. Shown on the emulated i705 (2026-12-21): Elaine's pages compressed this way drew pixel for pixel as the 5-bit pages.
- Response extension `130 UncompressSize` (4 bytes) sizes that buffer: a page longer than 2019 bytes of 8-bit CML needs it (the sample applications page, 2129 bytes, drew with it).
- Elaine (`ELAINE_LZ77_PRIMER`: the resource file or its expansion, taken from a unit's ROM, never in the repository) sends the shorter of 5-bit CML (CompressedWith 0) and Primer1 LZ77 (CompressedWith 5, UncompressSize when over 2019 bytes); pages made for an exact size stay 5-bit, and https pages stay 5-bit.

---

## 2. CTP URL response that Clipper renders

The response header (10-ctp §4.2):
```
RMP header (last, seq, ALIGN) on every datagram
U  rspSize        whole CTP response, header + content (does not limit reading; shown as "N bytes received" and as " !!" from 1000 up, §5.6)
U  result = 0     (or 0x8000 ctpWarnTruncated)
F(1) url-present = 0       (1 → a CTP URL as in §1.1 follows)
F(1) ext-present = 0       (1 → extensions: 128 ContentType, 129 ContentEncoding, 130/131 4-byte sizes, 132 ContentVersion 2 bytes)
ALIGN
CML content to RMP EOF
```

Defaults when there are no extensions:
- content type = 4 (application/cml);
- compression = 1 (BitPacked) for conv 0.

The Web Library then:
- renders only content type 4 (CML) or 5 (image/palmos);
- requires content version (sock setting 0xE) **0 or 0x8001**, else error 0x1A10;
- parses 5-bit CML if compression id = 1 and 8-bit CML otherwise.

### 2.1 Minimal page: title "Hello", text "Hello", one link

Built from the layouts of §3, and decodes back with them:
```
UDP payload (46 bytes):
80 c7 80 12 42 a3 1a 00 49 0a 8c 68 40 88 84 01 70 68 74 74 70 3a 2f 2f 31 30 2e 30 2e 30 2e 31
2f 62 2e 68 74 6d 6c 00 04 5d 38 00 2e 20

80            RMP last=1 seq=0
c7 80         110101101 U rspSize=45 | 0 U result=0 | 0 no URL | 0 no ext | ALIGN
12 42 ...     CML (43 bytes):
  00010 01001000 01010 10001 10001 10100 00000   title: ESC 'H', e,l,l,o, END       (TextZ)
  00010 01001000 01010 10001 10001 10100 00100   text "Hello", LINEBREAK
  00001 00010001 0000100000                      START tag 0x11 Hyperlink, F(10) flags=0x020 HasHref
  00001 01110000 "http://10.0.0.1/b.html" 00000000 00000   href: START tag 0x70 (8-bit run), bytes, 0x00 ends run, END ends TextZ
  01011 10111 10011 10001 00000                  text "link", END (closes the Hyperlink)
  00001 01110001                                 START tag 0x71 cmlTagCMLEnd
  00000                                          pad
```

- The link is an absolute href, so tapping it sends a CTP request for `http://10.0.0.1/b.html`. A relative href is resolved by INetLibURLsAdd.
- Why CMLEnd: without it the parser hits the end of data and returns 0x1A08 "need more data". It keeps the position to resume, which suits streaming. Only tag 0x71 sets the done state (0x1A03). [inf: a page without CMLEnd stays "loading" until the socket closes.]
- Not yet run on the emulator.

### 2.2 Error replies (answers the 0x1447 question)

INet maps (ctp result, 32-bit detail) to the inetErr that Clipper shows. Names are from `INetMgr.h:140-190`; inetErrorClass = 0x1400.

| result | detail | inetErr |
|---|---|---|
| 0 | – | 0 |
| 1 ctpErrMalformedRequest | – | 0x1442 CTPMalformedRequest |
| 2 ctpErrUnknownCmd | – | 0x1443 CTPUnknownCommand |
| 3 ctpErrProxy | 0xC100000A, 0xC2060000 | 0x1448 CTPInvalidURL |
| 3 | 0xC2010003-05, 08-0A, 0E, 0F | 0x144A CTPBadRequest |
| 3 | 0xC201000C, 0D | 0x1449 CTPReferringPageOutOfDate |
| 3 | 0xC2010018 … 0xC2010024 | 0x144E … 0x145A (inetErrCTPContentInvalidTag … CTPContentImageTooLarge, `INetMgr.h` classes 78–90) |
| 3 | 0xC2070001 | 0x144C CTPMailServerDown |
| 3 | 11001 | 0x1430 |
| 3 | **any other detail < 0x10000** (incl. 0, 10053/10054/10060/10064 Winsock codes) | **0x1447 inetErrCTPSocketErr** |
| 3 | any other detail ≥ 0x10000 | 0x1446 CTPProxyError |
| 4 ctpErrServer | HTTP status 400,401,403,404,405..415,500 | 0x142D..0x143C (inetErrHTTP*); default 0x143C |
| 5 | – | 0x1428 NeedRetryEncSeqNum |
| 6 | – | 0x1429 NeedRetryEncPublicKey |
| 0x8000 | – | 0x1444 CTPTruncated (only in this translate path) |
| other | – | 0x1445 CTPUnknownError |

- So the observed `(iNet 1447)` comes from result 3 with detail 0.
- The inetErr chosen here is not what Clipper shows when the detail is non-zero: then it shows the server's reason text + " (detail)" instead (13-errors.md §1.2). For a page-specific message send the text with a non-zero detail, e.g. result 4, detail 404, "Page not found." → `Page not found. (404)`; with detail 0 Clipper shows its built-in text for the inetErr above.
- Clipper shows the reason text in its error alert (§5.3).

---

## 3. CML (Compressed Markup Language)

### 3.1 Character layer

Bits are MSB-first, as in NetLib BitGetFixed. The character width `w` is 5 in a 5-bit document and 8 in an 8-bit one (CmlConvCML8Bit / compression id 0).

| code (w bits) | meaning |
|---|---|
| 0 cmlCharEnd | Inside an 8-bit run of a 5-bit doc: ends the run (w=5). Otherwise: **end tag**. It pops the element stack and closes the element; in a string it ends the TextZ |
| 1 cmlCharStart | (an 8-bit run ends first) then **F(8) tag**. Tag 0x70 starts an **8-bit run** (w=8 until a 0 or 1 byte). Any other tag is processed (§3.2) |
| 2 cmlCharEsc | the next char is read as **one 8-bit literal**, then w=5 again |
| 3 cmlCharFormFeed | paragraph break |
| 4 cmlCharLineBreak | line break. Inside an attribute string 3/4 become '\n' |
| 5 | space |
| 6..31 (w=5) | 'a'..'z' (chr(0x5B+c)) |
| any (w=8) | literal byte (0x0A is skipped in body text) |

- Text is Palm Latin (single bytes). The PQAs use 0xA0 nbsp and 0xA9 ©.
- A body text run ends at a tag, an end tag or a break.
- Upper case, digits and punctuation need ESC (13 bits each) or an 8-bit run (`1`,`0x70`, bytes, `0x00`: 18 + 8n bits).
- In an 8-bit run, avoid the byte values 0x01 and 0x02 [inf]. 0x01 ends the run and starts a tag; 0x02 is ESC, whose literal then forces w back to 5.
- **An 8-bit document** (compression id 0) is one byte per character. Codes 0 to 5 keep their meanings (5 is a space, as 0x20 is), so text cannot carry the bytes 0x01 to 0x05. It has no 8-bit runs: a 0 after tag 0x70 is an end tag. It has no ESC either: the reader at 3.5 Web Library 0xB520/0xB5EE switches to 5-bit after the escaped character whatever the document.
- Elaine writes an 8-bit document by reading its 5-bit page and writing every character and field again at the 8-bit widths (`cml.eight_bit`). It answers conversion 1 (ctpConvCML8Bit) with it; the Palm reads conv 1 as compression id 0. The Palm i705 (4.1) viewer drew the index, minimal, size, images, error, features, text, max and forms pages from Elaine's 8-bit documents (sent with CompressedWith 1) pixel for pixel as from the 5-bit ones (2026-12-21). The 3.2 and 3.5 viewers use the same primitives (Web Library 3.5 0x8A1C Boolean, 0x8A6E Fixed, 0x8AD8 UIntV, 0x8B24 UInt16, 0x8B72 UInt8); no ROM application of theirs asks for conversion 1.
- **The 8-bit layouts differ in one place:** the image's hspace and vspace are read as UIntV by 3.2 and 3.5 (32 bits in an 8-bit document) and as UInt8 by 4.1 (Clipper Web code 0x57AC-0x57EC; 8 bits). In 5-bit documents both are UIntV. The 3.5 and 4.1 viewers make 72 primitive calls each, in the same order, the same but for these two. The 3.2 viewer makes 71, the same as 3.5 without the UIntV at 3.5 0xA932, which reads the bit length of an unknown tag to skip it (how 3.2 treats an unknown tag was not read). On the i705, a 32-bit hspace turned the rest of the news sample page into garbage. Elaine writes the 4.1 layout for a request with an extension above 0x85, which only 4.1 sends (10-ctp §3.3): Clipper's requests carry 0x87, 0x8C and 0x8D, and those of an INetLib application (MbxTest, conversions 2 and 3) 0x8C and 0x8D.

**Document start:**
- The first item is the **page title**: a TextZ string.
- It goes to `inetSockSettingTitle` (SockSettingSet setting 9) and becomes the page title.
- An empty title gives a default title.
- The element stack holds at most 25 entries; deeper nesting gives error 0x1A02.

**Attribute primitives.** They depend on whether the document is 5-bit:

| name | 5-bit document | 8-bit document |
|---|---|---|
| Bool | 1 bit | 8 bits |
| Fixed(n) | n bits | n rounded up to a multiple of 8 |
| UIntV / U16 / U8 | NetLib UIntV | F(32) / F(16) / F(8) |
| TextZ | characters per the table above, terminated by char 0 | same |
| colour bytes | always F(8) | always F(8) |

### 3.2 Tags (names from CMLConst.h `enum CMLTag`)

"push" means the element stays open until a char-0 end tag.

| tag | name | attributes, in order | push |
|---|---|---|---|
| 00 | Anchor | TextZ name | – |
| 01 / 02 | BGColor / TextColor | F(8) F(8) F(8) [inf: R G B; PQAs use (255,255,255)] | – |
| 03 | LinkColor | Fixed(2) which (CmlLinkColorEnum), F(8)×3; parsed and ignored | – |
| 04 | TextSize | Fixed(3) (PQAs: 1..7, 3 = normal) | – |
| 05/06/07 | Bold / Italic / Underline | – | yes |
| 08 | ParagraphAlign | Fixed(2) CmlAlignEnum | – |
| 09 | HorizontalRule | Fixed(5) flags (1 custom, 6 align, 8 noshade, 0x10 percent); if custom: U16 size, then (percent ? Fixed(8) : U16) width | – |
| 0A–0F | H1–H6 | Bool hasAlign; [Fixed(2) align] | yes |
| 10 | BlockQuote | – | yes |
| 11 | **Hyperlink** | Fixed(10) flags (cmlFlagLink*), §3.4 | yes |
| 12 | Address | – | yes |
| 13/14/15/16 | Strike / Mono / Sub / Sup | – | yes |
| 17 | Clear | Fixed(2) | – |
| 18 | HistoryListText | TextZ; sets inetSockSettingTitle | – |
| 19 | IsIndex | Bool hasAction; TextZ prompt; [TextZ action] | – |
| 1A | ListOrdered | Fixed(3) CmlListEnum; U16 start | yes |
| 1B | ListUnordered | Fixed(3) | yes |
| 1C | ListDefinition | – | yes |
| 1D | ListItemCustom | Fixed(2) (1 modType, 2 modValue); [Fixed(3)]; [U16] | – |
| 1E/1F/20 | ListItem / Term / Definition | – | – |
| 21 | **Form** | U16 formIndex; Fixed(3) flags (1 Standalone, 2 Secure, 4 LocalAction); if Standalone: Bool b, TextZ s1, TextZ action | yes |
| 22/23 | InputTextLine / Password | U16 size; U16 maxlength; Fixed(2) (1 name, 2 value); [TextZ name]; [TextZ value] | – |
| 24 | InputRadio | U16; Fixed(4) (1 name, 2 value, 4 checked, 8 text); [name] [value] [text] | – |
| 25 | InputCheckBox | Fixed(4) as Radio; [name] [value] [text] | – |
| 26 | InputSubmit | Fixed(2) (1 name, 2 value); [name] [value] | – |
| 27 | InputReset | Fixed(1); [TextZ value] | – |
| 28 | InputHidden | Fixed(2); [name] [value] | – |
| 29 | InputTextArea | U16 rows; U16 cols; Fixed(1); [name]; TextZ text | – |
| 2A | Select | Fixed(2) (1 name, 2 multiple); U16 size; [name] | yes |
| 2B | SelectItemNormal | TextZ text | – |
| 2C | SelectItemCustom | Fixed(2) (1 selected, 2 value); [TextZ value]; TextZ text | – |
| 2D/2E | DatePicker / TimePicker | Fixed(1) hasName; UIntV value; [TextZ name] | – |
| 2F | Table | Fixed(7) (1 align, 2 width, 4 border, 8 spacing, 0x10 padding, 0x20 keepRow, 0x40 keepCol); [Fixed(2)] [U16] [U8]×5. A nested table gives error 0x1A11 | yes |
| 30 | TableRow | Bool; [Fixed(2) h, Fixed(2) v] | yes |
| 31 | Caption | Bool | yes |
| 32/33 | TableData / TableHeader | Fixed(7) (1 h, 2 v, 4 colspan, 8 rowspan, 0x10 height, 0x20 width, 0x40 nowrap); [Fixed(2)] [Fixed(2)] [U8] [U8] [U16] [U16] | yes |
| 34 | **Image** | §3.4 | – |
| 70 | 8BitEncoding | the 8-bit run, §3.1 | – |
| 71 | CMLEnd | ends rendering | – |
| other | unknown | **UIntV n, then n bits are skipped**. A server may add tags this way safely | – |

### 3.3 Ground truth: abcnews.pqa `index.html` (rec 0)

Decoded with the layouts above; the decode consumes 5713 of 5720 bits. Excerpt:
```
TITLE 'ABCNEWS.com'   <HistoryListText 'ABCNEWS.com Home'>   <Image flags=0x80 pqaimg=1>  FORMFEED
<ParagraphAlign 1> <Hyperlink 0x20 href='http://www.abcnews.go.com/palm/newsflash/index.html'> <TextSize 7> 'Headlines' <TextSize 3> END
<Table flags=31 align=1 width=150 border=0 spacing=0 padding=0> <TR> <TD 0x21 h=0 width=10> '\xa0' END ...
<Hyperlink 0x20 href='http://www.abcnews.go.com/palm/sections/us/index.html'> 'US' END BR
<Hyperlink 0x104 page=2> 'Finance' END ...   '© 2000 ABC News Internet Ventures' BR 'v2.0' ... CMLEnd
```

Tag counts over all PQA CML pages:
- 613 TD, 493 Hyperlink, 302 SelectItemCustom, 165 Image, 151 InputHidden, 63 Form.
- Every tag decodes with the layouts above.

### 3.4 Links, images, forms, history

**Hyperlink** flags F(10) (CMLConst.h:93-102). Field order:
```
if SameDoc(0x40):      [Fragment(0x08): TextZ fragment]
elif Internal(0x04):   U16 pageIndex; [Fragment: TextZ fragment]
elif HasHref(0x20):    TextZ href
else:                  U16, U16          (meaning not known) [inf]
[HasTitle(0x02): TextZ title]
render flags: IsButton 0x01, IsSecure 0x10, FakeRemote 0x80, Internal|SameDoc|LocalRef(0x144), IsBinary 0x200
```

Seen in the PQAs:
- 0x104 Internal|LocalRef: `page` = **record index in the same PQA**. In abcnews, page 2/3/4 = records `finance.html`/`about.html`/`legal.html`.
- 0x20 href: absolute http, `file:/AskJeeves.pqa/About.htm`, or `mailto:`.
- 0x30 Secure|HasHref: an `https://` Amazon link.
- 0x48 SameDoc|Fragment: `#anchor`.

For a server-generated page, the simple choice is **0x20 + absolute or relative href**. The device resolves it (INetLibURLsAdd) and sends a new CTP request as in §1.

Hrefs may contain `%deviceid` / `%zipcode`. These substitutions are done on the device (Clipper also has `&date`/`&time`).

**Image** Fixed(8) flags (CMLConst.h:115-122), fields in this order:
```
LocalPQA(0x80): U16 index             → image record in the PQA (INetLibSockFileGetByIndex)
HasAlign(0x02): Fixed(3) (default 6 = none)
HasBorder(0x04): U8    HasHSpace(0x08): UIntV    HasVSpace(0x10): UIntV   (4.1: both U8, §3.1)
HasSrc(0x20): TextZ src               → URLsAdd + INetLibURLOpen
HasAlt(0x40): TextZ alt
Embedded(0x01): ALIGN (relative to content start), then a Palm OS BitmapType inline
```
- Embedded bitmap size: if flags byte +6 bit 7 (compressed) is set, size = word@+0x10 + 0x12; otherwise rowBytes(+4) × height(+2) + 0x10. The parser skips that many bytes.
- **Embedded is the way for a server to send a picture inside a page.**
- Version 2 bitmaps (compressionType at +13: 1 RLE, 2 PackBits; the 16-bit count at +0x10 is of the bytes after it, as the skip rule above needs) are drawn by the Palm i705 (4.1): every picture of the test pages `images` and `apps` sent as RLE, and again as PackBits, drew pixel for pixel as the version 1 pictures (emulator, 2026-12-21). Elaine sends them to Palm OS 4.1 requests (an extension above 0x85, 10-ctp §3.3) only when `ELAINE_BITMAP_V2` is set: `rle` or `packbits` sends every picture in that compression, `auto` the shortest of uncompressed, scanline, RLE and PackBits; unset (the default) leaves the pictures as they are. It is off because it saves little: on Elaine's pictures RLE was never shorter than scanline or uncompressed, and PackBits only once (the weather page's 153 x 20 picture, 312 bytes against 372; 60 bytes less for the page and nothing with Primer1 LZ77). The Palm VIIx (3.5) could only be told from the VII (3.2, scanline only) by its MAN: their requests are byte for byte the same, so neither gets version 2 bitmaps.
- A separate `image/palmos` response (content type 5) also exists. It is used for PQA image records.

**Forms.**

All 63 PQA forms are Standalone (flags 1) with s1 = "" and an absolute action URL:
- `Form n=0 flags=1 b=1 action='http://harvest.weather.com/cgi-bin/3com/palm/palm_zip_search.pl'`
- `InputHidden zip=%zipcode`
- `InputSubmit Go='My Weather'`

The b flag is 0 in abcnews and AskJeeves and 1 in Amazon, bn and Weather [inf: method, 1 = POST].

Building the submission string:
- **Non-standalone form:** the prefix is `"?*"` + base-26 form index ('a' = 0, most significant first) + `"/"`, and fields are separated by `/`. Otherwise the prefix is `"?"` and the separator `&` [inf: which form attribute selects this, method or standalone].
- **Pairs:** `name=value`.
- **Escaping:** space → `+`; `% & + * / : ; = ? @ [` → `%25 %26 %2B %2A %2F %3A %3B %3D %3F %40 %5B`. `%name` substitutions are applied first.

[inf] The non-standalone form (`?*b/…`) belongs to proxy-generated pages. Elaine remembers the page it converted and maps the form index back; `inetErrCTPReferringPageOutOfDate` (§2.2) fits this. A server of our own can avoid it completely by emitting **Standalone forms with an absolute action**.

[inf] GET forms append the string to the action URL, so the CTP URL field carries the query, mostly as 5-bit/escaped bytes. POST forms put it in the request's post-data field (10-ctp §3.3 last line).

**History / title.**
- The CML title and `HistoryListText` set the socket title (inetSockSettingTitle). [inf] Clipper's history list is kept on the device.
- The server sends nothing else for history.

### 3.5 PQA record format (from the built-in PQAs)

```
+0 UInt32 nameOffset (0x14)   +4 UInt16 nameLen   +6 UInt16 0   +8 UInt16 dataOffset
+0xA UInt16 dataLen   +0xC UInt8 contentType (4 CML, 5 image/palmos)   +0xD UInt8 compression (1 = 5-bit)
+0x10 UInt16 [inf: uncompressed size]   +0x14 name   data
```
- +0xC/+0xD become the page's content type and compression.
- A file URL is `file:<db>/<page name>`.
- A fragment `#*<base26>` selects a record by index.

---

## 4. https (encrypted clippings)

Checked on the emulated Palm VIIx (2026-12-15) with a key of our own: Clipper rendered an https page served by Elaine, and the values the Palm computed (shared secret, session key, MIC) equal those of `tools/mobitex/elaine/palmsec.py`.

### 4.1 Framing
- INet encrypts a URL request when the scheme is https, or when the URL-open flags force it: 0x08 ForceEncOn / 0x10 ForceEncOff (`INetMgr.h:216,218`). Clipper does not force it off: every `https://` link (shown with a key icon) is sent encrypted.
- Request: the CTP head in the clear (10-ctp 3.1), `F(1)=1`, `U keyIndex` (0), ALIGN, then the encrypted block below. Its plaintext is the URL body of 10-ctp 3.3 from bit 0.
- Response: `U rspSize, U result` in the clear, ALIGN, then the encrypted block; its plaintext is `F(1) url, F(1) ext, ALIGN, content`, as in a clear response. An error result is sent and read in the clear.
- Mail is never encrypted (10-ctp 5).

### 4.2 Keys
- Curve **sect163r1** (SEC 2), polynomial basis z^163 + z^7 + z^6 + z^3 + 1.
- A field element is 21 bytes: a big-endian number whose low 163 bits hold the polynomial's coefficients in **reverse** order (the coefficient of z^i is bit 162 − i).
- Server public key, a **Key2 record** of 54 bytes: `'Key2' | UInt16 0 | UInt16 version | UInt16 42 | UInt16 0 | x (21) | y (21)`.
- The Palm uses the NV pref **`'SECU','PK'`** when it holds such a record (it is not signature-checked); otherwise its built-in Palm.Net key (version 9 on the Palm VIIx with Palm OS 3.5, version 2 on the Palm VII with Palm OS 3.2).
- The Palm caches the expanded key in the RAM database **"Local Security Database"** (type `dbse`, creator `secu`), together with its sequence number. A cached key is used even when the pref has changed: after changing `'SECU','PK'`, delete that database (it is created again).
- A key from the server (result 6, ctpErrSecPublicKeyBad) is accepted only with a signature by Palm's signing key, so a server of our own cannot install its key over the air.
- The key does not depend on the proxy address: one key is used for every proxy.

### 4.3 Request
```
UInt16 key version | UInt8 21 | x of the Palm's ephemeral public key (21) | UInt16 seq | 0 | 0
ciphertext
MIC (4)
```
- secret = SHA-1(x of d_server · R_ephemeral, as 21 bytes): 20 bytes. Only x is sent; x of the product does not depend on the sign of R.
- key = secret[0:16] | SHA-1(secret)[0:16] = K | K1 | K2 | IV, 8 bytes each.
- Cipher: **DES-X in 64-bit CFB**: keystream block = K2 ⊕ DES_K(register ⊕ K1), ciphertext = plaintext ⊕ keystream, register = the ciphertext block (IV first). A short last block is cut to its length: no padding.
- MIC = SHA-1(the 28-byte header | plaintext)[0:4], in the clear.
- seq counts the Palm's https requests.

### 4.4 Response
```
UInt16 0 | UInt8 0 | UInt16 seq of the request | 0 | 0
ciphertext
MIC (4)
```
- The same K, K1, K2; the cipher starts again from IV.
- MIC = SHA-1(the 7-byte header | plaintext)[0:4].
- A different seq or a wrong MIC fails the page.

### 4.5 Server
- Without Palm.Net's private key a server cannot read an https request; it can still answer it with a clear CTP error.
- With our own key in `'SECU','PK'` (a unit we control) Elaine serves https: `ELAINE_KEYS` = key files of `palmsec.py genkey`, picked by the request's key version.

### 4.6 Proxy address: one entry and a factory default
- The Palm has one proxy address, NV pref `'inet','IP'` (no pref: 10.1.134.165). The SDK's `'DP'` (inetDefaultFlashProxyID) is not used by Palm OS 3.5 or 3.2 on these units, and there is no list of proxies.
- It is edited in **Prefs → Wireless**: "Proxy: a.b.c.d"; tapping it opens **Edit Proxy** (four numbers, OK, Cancel, **Default** = 10.1.134.165, "Tap Default to go back to the factory settings").
- With an address other than 10.1.134.165, a request the network returns as illegal makes INet show an alert and go back to the default proxy (10-ctp 4.3).
- The **osmocom provider keeps the default address** 10.1.134.165 (a private 10/8 address; the base's default `--gateway-man` 0x0186A5) and only changes the key:
  - `'SECU','PK'` = our key;
  - Elaine with that key.
  Nothing to edit in the Wireless panel, and the revert to the default proxy cannot take the Palm anywhere else.
- Without `'SECU','PK'` the Palm uses its built-in Palm.Net key again. The built-in address and key are not changed.
- Another address also works (tested on the emulator: 10.79.83.77 with `PALM_IP=0x0A4F534D` and the base's `--gateway-man 0x4F534D`; the Wireless panel shows it), but it is not needed.
- Emulator: env `PALM_SECU_PK=<Key2 hex>` (tools/mobitex/README.md).
- A real unit: `tools/mobitex/palm-dlp/palm-ident.py set-key` over HotSync writes `'SECU','PK'` and deletes "Local Security Database". Step by step: `server-key.md`.

---

## 5. Response size and multi-part responses

Summary: **the Palm enforces no response size limit and has no multi-part protocol.**
- The request's max-size field is only a hint to the proxy.
- INet and the Web Library read to RMP EOF, however long the response is.
- `ctpWarnTruncated` is accepted silently.
- Clipper never asks for a second part.
- The practical limit is memory: the whole page has to be held in one block of the dynamic heap.

### 5.1 Where Clipper's MaxRspSize comes from (setting 9)

MaxRspSize is the first long of Clipper's app preference `'clpr'` id 0. That preference is 12 bytes:

| offset | field | default |
|---|---|---|
| 0 | MaxRspSize | 1000 |
| 4 | "Open URL warning" flag [inf] | 1 |
| 6 | history storage | 0xC800 |

- The defaults apply only when no preference exists yet.

The only place it changes is the **"Max size:" list in the Open URL dialog**:
- The list values are **250, 500, 1000, 2000, 4000, 10000, 0xFFFF**.
- The list labels are "250 characters" … "10000 characters", "No maximum".

INet turns the value into the request field as max(v,1024) rounded up to a whole KB, minus 1:

| value | 250 | 500 | 1000 (default) | 2000 | 4000 | 10000 | 65535 |
|---|---|---|---|---|---|---|---|
| request field | 0 | 0 | 0 | 1 | 3 | 9 | 63 |

- INet's own default, if an app never sets it, is 1024.
- The Open URL command is only in Clipper's debug-mode menu bar ("Page: Open URL, Reload" … "Options: Info, Preferences"). The normal menu bar has no Page menu.
- **So on a normal unit MaxRspSize is always 1000 → request field 0**. That is the live `max_kb=0`.
- It is one global value for every request. It is not per link, per page or per PQA. No CML tag or PQA attribute changes it.
- Clipper's own help text says: *"The Max size setting is ignored if you are linking to a PalmPilot friendly site."* So Palm's proxy applied the limit only to converted (non-CML) web pages [inf from the text: that is server policy, not device behaviour].

### 5.2 What the device does with a long response

**INet** [inf for the internals]:
- MaxRspSize is used only for the request field. Nothing on the receive side compares a byte count with it.
- After the CTP header, each `INetLibSockRead` returns the content bytes, at most the caller's length per read.
- The header `rspSize`/ContentLength is **not** used to stop reading.
- The end is the RMP EOF: a read of 0 bytes.

**INet cache** (link taps set `inetOpenURLFlagKeepInCache`):
- After the header, a cache record is created with a 0x2A-byte header plus the URL.
- Every received chunk is appended to it.
- A failed append in the normal path is ignored, so a page too big for the cache record still displays.
- Only a failed write of the bytes that came in with the header sets the error [inf: that path aborts the load].
- A page read back from the cache has a 16-bit length [inf: cached copies are limited to < 64 KB].

**Web Library:**
- The whole content is collected in **one movable handle**. It starts at 0x414 bytes and grows by 0x414 whenever less than 0x400 is free.
- Data is read in 0x400-byte SockReads, each with a **30 s timeout**.
- The CML parser runs incrementally over the bytes so far. Bit offsets are 32-bit.
- If MemHandleResize fails, the error (memErrNotEnoughSpace 0x0102) ends the load with an error event.

**Real maximum** [inf]:
- No limit exists below what a single dynamic-heap chunk can hold. That is just under 64 KB on Palm OS 3.5, minus the rendered page objects, which share the same dynamic heap.
- Pages of 2, 4 and 8 KB should load completely.
- Tens of KB is the zone where memory errors become possible. That is not measured.

### 5.3 `ctpWarnTruncated` (0x8000) and the other result codes

- INet handles **any** result ≥ 0x8000 as success and parses the URL, extensions and content.
- 0x8000 maps to **0x1444 inetErrCTPTruncated**. Every other value ≥ 0x8000 maps to 0x1445.
- The Web Library reads attr 14 (Result). For 0x1444 it clears the error, so the page renders normally; the truncation is remembered nowhere that the user sees [inf].
- `ctpExtUntruncatedSize` (ext 131, 32 bits) is readable as attr 29. **Nothing reads attr 29** [inf]. The Web Library asks only for attrs 12, 14, 15, 16 and 31.
- **Result: a truncated page shows exactly like a complete one.** There is no message and no "More" link. Any other value ≥ 0x8000 becomes error 0x1445 after the page was parsed.
- Error alerts (answers §2.2's open point):
  - The Web Library fetches the reason text (attr 16 → setting 11) only when errDetail (attr 15 → setting 10) is **non-zero**.
  - With a reason text, Clipper shows the reason text followed by " (detail)": `" (%ld)"` when the detail is below 1000, else `" (%08LX)"`.
  - Without a reason text, it shows its built-in text for that error code.
  - 0x126A is shown as 0x126C. There is no alert for 0x1A05 or 0x145B.
  - **So the server's text is shown only when the 32-bit detail before it is non-zero.**

### 5.4 The request's `WhichPart` field: no multi-part protocol

- WhichPart is HTTP attr 6, set only by `INetLibSockHTTPAttrSet`.
- Neither Clipper, the Web Library nor iMessenger sets it [inf].
- So WhichPart is always 0.
- Clipper has no "More"/next-part command (menus above) and never requests the same URL with another part.
- A response is one CTP message that RMP carries in as many datagrams as needed (10-ctp §2). Nothing exists at CTP level for multiple parts.
- 2/4/8 KB test pages are therefore ordinary single responses split by RMP.

### 5.5 RMP receive reassembly limits (extends 10-ctp §2)

- **No limit on queued datagrams.** Each received datagram is held in its own 512-byte buffer, kept in order of seq.
- If no buffer can be allocated: error 0x1207.
- The seq is compared as an unsigned 16-bit number.
- Seq values below the next expected one are dropped, and so are duplicates.
- **A gap stalls delivery.** Data is handed out only from the next expected seq. Otherwise more datagrams are received until the caller's timeout, then 0x1212 netErrTimeout is returned.
- There is no skip, no NAK and no retransmission request.
- INet maps 0x1212 → 0x1413 inetErrReadTimeout. For a page the timeout is the Web Library's 30 s per SockRead.
- So a lost datagram fails the page about 30 s after the last progress. Datagrams arriving out of order are fine.
- Each datagram is received into 512 bytes. **Anything beyond 512 bytes in one UDP datagram is lost.**
- The RMP header is 1 byte for seq 0–7, 2 bytes for seq 8–63 and 3 bytes for seq 64–65535. With 512-byte datagrams the payload per datagram is 511/510/509 bytes.

### 5.6 The " !!" title mark and "bytes received"

Summary: **" !!" means "this response is 1000 bytes or more", nothing else.** It is not "incomplete", not "more parts", not "still receiving". It is set once, when the load ends, from the size the proxy *declared*. Nothing on the device checks completeness, so there is nothing more a server can send to clear it.

**What builds the title:**
- The form title is made like this:
  - " !!" is added when the size is ≥ 1000, a **fixed** threshold.
  - It is *not* compared with the MaxRspSize preference (§5.1). The default MaxRspSize is also 1000, which is a coincidence [inf].
  - The title is measured in the bold font against 74 px, with room kept for " !!". A long title is cut and gets an ellipsis. Then " !!" is appended.
- The Info dialog text is title + "\n" + size + " bytes received".
  - The size line is added only if the size is not 0.
  - In debug mode, "\n" + URL is also added when the URL differs from the title.
- The " !!" in the title and the "N bytes received" in Info always show the same number.

**When it is set:**

| when | size |
|---|---|
| the load has finished, OK or with an error (right after the progress indicator is cleared) | the page size, below |
| again, only when the load ended with an error | the page size |
| status changes: "Connecting..." (inetStatus 1–4 and 11), "Sending..." (5), "Waiting..." (6), "Receiving..." (7); statuses 0 and 8–10 change nothing. A page from the cache shows "Waiting..." | **0** |
| the form closes | 0 |

- **During loading the title is only "Receiving..." etc., never " !!".**
  - The CML title is stored when it is parsed, together with the page URL, but the form title is not set then.
  - So the page title and " !!" appear together, **once, when the load has ended**.
- The load ends on every way out: RMP EOF, error or read timeout.
- The Stop button also ends the load [inf: the button is hidden at load end]. A stopped, half-loaded page therefore gets its title with " !!" (if declared ≥ 1000) and **no** alert (error 0x1A05 is not shown).
- A page that has no title keeps the previous page's title. If there is none, the title stays "Receiving..." [inf: not tested].

**Where the size comes from:**
- **Fetched page:** it is set once per page, when the first data arrives.
  - The value is INet attr 12 **inetHTTPAttrRspSize**: the CTP header's rspSize UIntV, "entire response size including header and data" (INetMgr.h; 10-ctp: ContentLength = rspSize − header).
  - INet has the whole header before the first body bytes are given out, so the value is the **declared** rspSize. It is known with the first datagram and never updated: no running count, no final count.
  - This happens only for scheme http/https. For any other scheme, e.g. `file:` for pages inside the PQA, the size is 0 → no size line and never " !!".
- **Cached page** (Back, History): the size is the cache record's 16-bit content length. That is the byte count actually stored, without the CTP header [inf: so the same page can lack " !!" from the cache when its declared rspSize was just over 1000].

**Completeness is never checked or shown:**
- The end of a page is only the RMP EOF (§5.2). Nothing compares bytes received with rspSize.
- The truncation result is cleared and attr 29 (untruncated size) is never read (§5.3). Error 0x1444 shows no alert.
- There is no title or Info decoration for "incomplete" or "still receiving". The only progress cues are the status texts above and the progress indicator, which is cleared when the load ends.
- **" !!" can also show on an incomplete page.** If a datagram is lost, RMP stalls and the 30 s read fails with 0x1413 (§5.5). The load then ends with the error: Clipper sets the title (with " !!" if the *declared* rspSize ≥ 1000), then shows the error alert. The part already parsed stays on screen [inf: what remains visible after the alert was not tested].
- A wrong rspSize changes only the " !!" and the "N bytes received" number. Reading, parsing and the cache use the bytes up to RMP EOF.

**No documentation explains it:** no Clipper help text mentions " !!". Nothing was found in the SDK headers or in the docs and PDFs under the project. The project has no copy of Palm's Web Clipping developer guide. The meaning above comes from Clipper's behaviour only. The intent is probably to warn about the cost and airtime of a big page [inf].

**What a server should send:** a correct rspSize (the total CTP response, header + content) and RMP last=1 on the final datagram. That is all.
- There is no "complete" signal to add, and the device would ignore one.
- A page ≥ 1000 bytes always shows " !!". The only way to avoid it is to keep the response under 1000 bytes. Declaring a smaller rspSize also hides it, but that is a lie, and it also shows a wrong "bytes received".
- This corrects the [inf] in §2 that rspSize is unused on success. It does not change how much is read, but it is what the user sees.

### 5.7 Page cache: no TTL, Back and History never refetch, links always fetch

**Store** [inf for the record layout]:
- Pages are cached in a record database that Clipper opens and passes to INetLibOpen [inf].
- A page is stored when the request has `inetOpenURLFlagKeepInCache`. Every Clipper link/URL request has it.
- Each record is a 0x2A-byte header, then the URL, then the title, then the content. The header holds:
  - content type and compression id (+0xC/+0xD);
  - create and view times (TimGetSeconds);
  - an alias flag (bit 0 of +0x1C) and the master cache id (+0x24).
- Records are sorted by URL. The '#fragment' is stripped for lookups.
- If the response carried a URL (§5.8), the page is stored under that URL. The URL that was asked for becomes an **alias** record pointing to it.

**Lifetime:**
- **No TTL, expiry or max-age was found.** Cache lookups make no time comparison; the times are only stamps.
- When the socket closes, the record is finalized. If the transfer ended with an error, the record is deleted. So incomplete pages are not kept.
- An alias whose master record no longer exists is deleted at lookup.
- `inetHTTPAttrContentExpires` (attr 26) is not implemented: reading it returns 0x141C.
- CTP has no expiry extension: the response accepts only 128–132 (§5.8).
- **A server cannot set a lifetime or invalidate a cached page.**

**Size and eviction:**
- The limit is Clipper's preference "History list storage" (default 0xC800 = 51200 bytes, §5.1). It can be edited in the Preferences form, which is reachable only from the debug menu bar (§5.1).
- It is passed to INetLibOpen, and set again as setting 4 CacheSize when Clipper exits.
- Setting CacheSize compacts the cache: while the database is larger than the limit, records are removed (busy ones are skipped), then the rest is sorted by URL again. [inf: oldest viewed first.]
- Nothing else compacts the cache [inf]. So the cache can grow past the limit during a session and is trimmed when Clipper exits [inf].

**Reuse (Clipper):**
- **Back and History** open the page with the cache id saved in the history entry, render it from the cache and **send no request**. This is the observed "Back shows the old copy".
- The cached page's "size" (used for "bytes received" and " !!") is the cached 16-bit content length.
- [inf] If the record was evicted, an error is shown instead. Not yet seen.
- **Link taps** send a request without `inetOpenURLFlagLookInCache`, the only flag that would make INet look in the cache on the HTTP request path [inf].
  - **So every link tap to an http URL sends a new request**, even when the URL is already cached.
- The exception is a **same-document link** (href starting with '#'). Clipper handles it without a request [inf: the Web Library scrolls to the anchor].
- **This conflicts with the observation** that a link to the same URL seemed to show the cached copy. It is not reproduced. Possible explanations [inf]: the link was a '#' link, or a request was sent and answered with the same page. The bridge/Elaine log should show whether a request went out.

**For a server:**
- Fresh content is fetched on every link tap.
- Back and History always show the stored copy, and nothing in CTP can change that.
- To make the user get new data, give them a link (e.g. "Refresh") to the page.

### 5.8 Optional fields of the URL response (and request)

Response, after `U rspSize`, `U result`:

| field | encoding | what the device does |
|---|---|---|
| F(1) url-present | 1 → a CTP URL as in §1.1 (scheme F(3), mode F(1), 8-bit or 5-bit string) | [untested on the emulator] It replaces the requested URL and is returned as sock setting 10 inetSockSettingURL. The Web Library uses it as the **page URL**: it is the base for relative links and the URL kept in history/Back. It is also the cache key (the request URL becomes an alias, §5.7). **This works as a redirect/canonical-URL mechanism without a second request.** |
| F(1) ext-present | 1 → a list of extensions, each `F(8) id`; id ≥ 0x80 is followed by `F(8) len` and the value; `00` ends the list | An unknown id, or a length other than expected, is **not skipped** and breaks the parse. |
| ext 128 ContentType | len ≤ 31, ASCII MIME | `"application/cml"` → type 4, `"image/palmos"` → 5, anything else → 6. The Web Library renders 4 and 5. **Any other type is handed to the Exchange Manager**: ExgPut/ExgSend with localMode, and the socket `name` = the file name taken from the URL [inf: the receiving app is chosen by the name's extension, e.g. a download]. |
| ext 129 ContentEncoding | len ≤ 15, ASCII | Stored as sock setting 2. It does not change the compression id, so it is informational. |
| ext 130 UncompressSize | len 4, 32 bits | attr 24. On 3.2 and 3.5 read by nobody [inf]; the 4.1 Web Library sizes its Primer1 LZ77 buffer by it (§1, LZ77). |
| ext 133 CompressedWith | len 1, a conversion number | 4.1 only, required after conv 4 (§1, LZ77). **3.2 and 3.5 cannot skip it: never send it to them.** |
| ext 131 UntruncatedSize | len 4, 32 bits | attr 29. Read by nobody [inf] (§5.3). |
| ext 132 ContentVersion | len 2, 16 bits | sock setting 14. The Web Library requires 0 or 0x8001, else error 0x1A10. |
| (no ext) | — | Content type 4 (CML), compression from the requested conversion: conv 0 → 5-bit. |

There is no field for expiry, charset, cookies, title or "more parts":
- The title comes from the CML itself.
- The character set is fixed Palm Latin-1 [inf].
- Request extensions the Palm VIIx can send (10-ctp §3.3):
  - `0x85 ConvertTo`: conv 3 = ctpConvNone. Sent when the link's href has bit 7 set in its first byte.
  - `0x01 IncHTTPResponse`: never set by Clipper.
- Other request fields: `CheckMailHi/Lo` (attrs 8/9, never set by Clipper → 0), the post data (forms, §3.4), the constant `U 1` and the width.
- `ctpExtLocale` (134), cookies and user ids are not sent in URL requests.

### 5.9 What an Elaine proxy should do

- **Size:**
  - Local and CML ("PalmPilot friendly") pages may be sent whole, whatever `max_kb` says. That matches Palm's help text.
  - Keep pages well under about 32 KB, because of the dynamic heap [inf]. 2–8 KB is safe.
  - Apply `(max_kb+1)*1024` total bytes only to pages converted from HTML, if at all.
- **rspSize:** set it to the true total length of the CTP response. It shows as "N bytes received", and from 1000 up it triggers " !!".
- **Splitting:**
  - The response is one byte stream cut at any byte boundary into UDP datagrams of **≤ 512 bytes including the RMP header**: seq 0..n, last=1 on the final one.
  - Datagrams may arrive in any order.
  - A lost one fails the page after 30 s, because RMP has no retransmission.
  - Pace the datagrams if the radio path can drop bursts [inf: NetLib's UDP queue depth under a burst is not known].
- **Truncation:** if a page is cut, cut at a CML element boundary, set result 0x8000 and optionally ext 131 (4-byte untruncated size). The device will show the page with no indication, so add a visible "(truncated)" line or a link to the rest inside the CML yourself.
- **Caching:** the server cannot set a lifetime or force a refetch. Back and History always show the stored copy, and links are always fetched (§5.7).
- **Optional fields:** send url-present=1 with the canonical URL when a request should be treated as a redirect (§5.8). Send ext 128 only with a correct MIME type, because an unknown type goes to the Exchange Manager. Keep extension lengths exact.
- **Part requests:** WhichPart is always 0 from the Palm VIIx. Answering a non-zero WhichPart is not needed. If wanted, the natural meaning is "the Nth max-size chunk" [inf, unused by the Palm].

---

## 6. Open questions
- ~~Behaviour when a response exceeds the requested 1 KB~~: there is no device limit, and truncation is silent (§5).
- ~~Whether the rspSize UIntV must be exact on success~~: it is not used for reading. It is shown as "N bytes received" and from 1000 up as " !!" (§5.6). Send the true total.
- The real upper page size: the dynamic heap free space and the chunk limit on a VIIx with a page rendered. It has not been measured on the emulator.
- NetLib/RMP behaviour when many downlink datagrams arrive in a burst (socket receive queue depth). Not yet known.
- The order in which cache compaction removes records, and whether the cache is also trimmed when it is opened.
- Which app receives a non-CML/non-image response through ExgPut (by file name extension).
- Cache: where the cached object's 16-bit length comes from, and eviction against the cache size setting.
- The minimal page in §2.1 has not been run on the emulator yet.
- Hyperlink with no SameDoc/Internal/HasHref: the meaning of its two U16 values.
- The Form `b` flag and `s1` string, and which form attribute selects the `?*n/` or `?`/`&` submission format. The GET-vs-POST split is [inf].
- The "no conversion" request (conv None): it is used when the href's first byte has bit 7 set. Which CML construct produces such an href is still open.
- A link to an already cached URL seemed to show the cached copy on the emulator, which conflicts with §5.7. Reproduce it with the Elaine log.
- https: Certicom point encoding, KDF/MIC details (see §4).
