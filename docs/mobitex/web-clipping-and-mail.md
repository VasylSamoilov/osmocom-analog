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
  "Page not found. (404)".
- The hosts of the built-in apps (ABCNEWS, Moviefone, ...) get demo pages with a link to the test index ("Original web
  clippings: demo pages" below). With `ELAINE_EMULATE_PALM_CLIPS=0` those under palm.com, palm.net and abcnews.go.com
  get the test index at once, the others are treated like any other host.
- Any other host is fetched from the web (web-clipping-pages.md, "Pages from the web"), or gets the test index with
  `ELAINE_WEB=0`.

## Your own pages

- **Where:** one folder per host name under `tools/mobitex/elaine/pages/` (or `ELAINE_PAGES`):
  `pages/<host>/index.html` is `http://<host>/`, `pages/<host>/a/b.html` is `http://<host>/a/b.html`. A path
  also finds `<path>.html` and `<path>/index.html`, so `http://<host>/apps` and `http://<host>/apps/weather` can
  both exist. Nothing outside the host's folder is served. Files are read as Latin-1; pictures next to them.
- **How to reach them:** the test index ("Test pages" at the end of any built-in app's demo page)
  ends with "Pages from files": a link to `http://<host>/` for every folder, sorted. A new folder shows at the next
  load of the index; the Palm keeps the old index in its cache until the index link is tapped again.
- **Examples:** `pages/demo.mobitex/` is a small sample site that uses every tag below (pictures made by
  `images/demo.py`, CC0, `images/demo.txt`). `pages/html.mobitex/` holds an HTML twin of every page Elaine builds
  in Python: `http://html.mobitex/` mirrors `http://test.mobitex/` path for path, the sample applications included
  (see "HTML twins" below).
- **The HTML subset** (Web Clipping Developer's Guide, appendix A and its HTML 3.2 DTD), converted to CML on the
  proxy when the page is asked for:
  - head: `TITLE` (the title bar), `META NAME="HistoryListText" CONTENT="... &date &time"`; other META tags are
    accepted and change nothing.
  - body: `BODY BGCOLOR TEXT`; the four shades black, gray (#808080), silver (#C0C0C0), white, by name or #RRGGBB.
  - text: `B STRONG I EM CITE DFN VAR U S STRIKE TT CODE SAMP KBD`, `FONT SIZE (1..7, +n, -n) COLOR`, `BIG SMALL`,
    `H1..H6 ALIGN`, `P ALIGN`, `DIV ALIGN`, `CENTER`, `BR CLEAR`, `HR WIDTH (pixels or %) SIZE ALIGN`, `BLOCKQUOTE`,
    `ADDRESS`, `PRE` (also `XMP LISTING PLAINTEXT`), character entities.
  - lists: `UL TYPE (disc square circle)`, `OL TYPE (1 a A i I) START`, `LI TYPE VALUE`, `DL DT DD`.
  - links: `A HREF` (http, https, `#anchor`, `mailto:`, `palm:`, `file:`), `A NAME`, `A TITLE`, `A BUTTON` (a
    button). Relative links and form actions are made absolute against the page's own URL.
  - pictures: `IMG SRC ALT ALIGN (left right top middle bottom)`; `SRC` a file next to the page (PNG, GIF, JPEG,
    BMP: anything Pillow reads) is embedded in the page; another server's picture shows its `ALT` text.
  - tables (not nested): `TABLE ALIGN WIDTH BORDER CELLSPACING CELLPADDING`, `CAPTION`, `TR ALIGN`,
    `TD`/`TH ALIGN COLSPAN ROWSPAN WIDTH HEIGHT`.
  - forms: `FORM ACTION METHOD (GET POST)`, `INPUT TYPE` text, password, checkbox, radio, submit, reset, hidden,
    datepicker (`VALUE="MM/DD/YY"`), timepicker (`VALUE="HH:MM"`), `SIZE MAXLENGTH VALUE CHECKED`,
    `TEXTAREA ROWS COLS`, `SELECT NAME SIZE MULTIPLE`, `OPTION VALUE SELECTED`.
  - beyond the Guide, from HTML 3.2, for what CML can show: `SUB`, `SUP` (drawn as plain text by the Palm VII),
    `IMG BORDER HSPACE VSPACE`, `IMG ALIGN=center`, `TR VALIGN`, `TD VALIGN NOWRAP`, `HR NOSHADE`.
  - white space as in HTML: runs become one space, none at the start or end of a line.
- **Picture depth** follows the picture file: a black and white file (1-bit, or only pure black and pure white
  pixels) is sent with 1 bit per pixel; a file with any grey or colour with 2 bits, every pixel set to the nearest
  of the four greys (255, 170, 85, 0). Transparent pixels are white. A picture wider than 153 pixels is scaled
  down to 153 (a 1-bit picture is then dithered back to black and white). Each picture is scanline-compressed when
  that is smaller. For clean greys draw the picture in the four levels (as `images/demo.py` and `art.py` do).
- **Forms on file pages have no server side:** Elaine only serves files. Point the form's `ACTION` at a program
  that answers, e.g. `http://test.mobitex/echo`, which shows the fields that were sent (the demo site does so).
- Pages are sent whole; keep them small (the Palm VII's Clipper asks for 1 KB; more arrives but costs air time).

## HTML twins (`html_twins.py`)

- `html_twins.py generate` writes `pages/html.mobitex/` from the Python pages (`pages.py`, `apps.py`) on a fixed
  date (some sample figures depend on the day), with the pictures as PNG files in `pictures/`. It **overwrites**
  the folder: run it only to start over, the twins are normal files to edit. Links to pages with a twin go to
  `html.mobitex`; form actions and links with a query stay on `test.mobitex`, where Python answers them.
- `html_twins.py compare [-v]` converts every twin with the HTML converter and compares its CML calls with the
  Python page's (URLs mapped back, pictures compared by their pixels and depth): identical, or why not.
- Differences the HTML subset cannot express (2026-12-20: 10 of 44 pages identical, the others differ only in
  these):
  - a rule with a width and no alignment (the sample apps' footers): HTML centres such a rule, so the HTML page
    sends alignment centre where the Python page sends none. On the Palm VII a 100 % rule looks the same; the
    50 % rule "none given" of the test page `hr` is drawn left by the Python page and centred by the HTML one;
  - a radio button's or check box's own label text (a CML field): the HTML has the text after the control. The
    Palm VII draws radio buttons with their own text as a row of push buttons (Flights: "One way", "Round trip")
    and radio buttons without text as small squares before the text;
  - the form number: HTML numbers the forms of a page 0, 1, ...; the Python test page `form` gives both forms 0;
  - runs of spaces (`text`, two pages of the apps): HTML joins them;
  - pictures of the test page `images`: the Python page sends them uncompressed, the HTML page compressed when
    that is smaller (the same pixels); the HTML page is then under 1000 bytes, so its title has no " !!";
  - a space between a table cell and a pop-up list on the flights page, which HTML leaves out.
- On the emulated Palm VII (2026-12-20) every Python page and its twin were opened one after the other and
  scrolled through: apart from the points above they look the same, the 2-bit pictures and the full-screen
  photograph included. The test index differs only in the "Pages from files" rows, which depend on the
  folders present when it is asked for.

| | | |
|---|---|---|
| ![](palm-vii/demo-index.png) demo.mobitex | ![](palm-vii/demo-lists.png) lists, headings, anchors | ![](palm-vii/demo-table.png) table |
| ![](palm-vii/demo-pictures.png) 1-bit and grey pictures, float | ![](palm-vii/demo-form.png) forms to the echo page | |
| ![](palm-vii/twin-weather.png) weather: Python, HTML twin | ![](palm-vii/twin-flights.png) radio buttons with and without own text | ![](palm-vii/twin-hr.png) a rule without alignment |

## Original web clippings: demo pages

The Palms came with web clipping applications (ABCNEWS, Fidelity, MapQuest, ...; on the i705 also the links of MyPalm)
whose servers are gone. Elaine answers their requests with small demo pages (`clips.py`):

- Every link and form of these applications is in a catalog for each Palm (`elaine/clips/vii.json`, `viix.json`,
  `i705.json`). `http://test.mobitex/clips`, "Original clippings" in the test index, lists them with a link to each
  demo page.
- Each demo page starts with "Demo, not from <service>" and ends with **Test pages**, the link to the test index.
  That is the way to the test pages from any built-in application.
- A request to a host of a catalog never goes to the Internet, also when its path is not in the catalog. Among these
  hosts are www.google.com and www.amazon.com: with the demo pages on, they cannot be opened as web pages.
- What is typed into fields for names, passwords, accounts, addresses and messages is dropped and not logged.
- `ELAINE_EMULATE_PALM_CLIPS=0` turns the demo pages off: see "Missing pages" above.

Opened on the emulated Palms (2026-12-31): ABCNEWS on the VII and VIIx, Fidelity's quote form on the VIIx, the News
link of MyPalm on the i705, and the catalog.

## Files for the Palm

`http://test.mobitex/files`, "files for the Palm" in the test index, lists the files in `tools/mobitex/elaine/files/`
(or `ELAINE_FILES`). A file is at most 65535 bytes; its name has one dot and otherwise letters, digits, `-` and `_`.

| Palm | what it can take |
|---|---|
| i705 | programs and databases (`.prc`, `.pdb`, `.pqa`): installed by the ROM's Download application. Memos (`.txt`), addresses (`.vcf`), date book entries (`.vcs`): the Palm asks and gives them to the application |
| VIIx | nothing: its ROM refuses each file with *Exg 1502*, as the radio is still on when it stores it (13-errors §1.4) |
| VII | nothing: Palm OS 3.2 cannot ask for a file |

On the emulated i705 databases of 4096 and 8192 bytes arrived byte for byte, a download that was interrupted started
again and completed, and a 60 KB text took about 2.5 minutes (Memo Pad splits it into 16 memos).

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

## Sending a mail to a Palm (`mbxmail.py`)

`tools/mobitex/elaine/mbxmail.py` works on Elaine's spool; give it the same `ELAINE_SPOOL` and `ELAINE_DOMAIN`. The
Palm is named by its user name, its address or its MAN; an unknown one gives an error and the list of users.

```
mbxmail.py send user2 -s "Lunch" "At one?"        a short mail; -f sets the sender
mbxmail.py deliver user2 < mail.eml               a complete mail from any mail program
mbxmail.py status                                 the Palms and what became of their mails
mbxmail.py announce user2 7                       another notice to an i705 for the mail with id 7
mbxmail.py check                                  try the Internet mail accounts and fetch new mail now
```

- `status` shows for each Palm its last request, the mails waiting in the inbox and those announced but not fetched,
  then a line for each mail given to MultiMail:

  ```
  MAN     User   Mail program  Last request      Waiting  Not fetched
  01B001  user1  iMessenger    12:31             2        0
  01B002  user2  MultiMail     10:27             0        1

  01B002 id 7   announced 10:02, not fetched
  01B002 id 8   announced 10:13, fetched 10:14 (45 s)
  ```

- A mail that was announced and not fetched is not lost: Get Mail brings it. It is not announced again by itself.
- Of a mail with several forms the plain text is shown, else the HTML as text; a forwarded mail follows the text; each
  attachment becomes a line with its name and size. A file with only `From:`, `Subject:`, an empty line and the text
  (UTF-8) also works, or only the text.
- The same mail sent again from MultiMail within 3 minutes counts as a repeat after a lost answer: it is delivered once.
  A second mail with exactly the same recipients, subject and text is therefore lost in that time.
- The Palm shows the characters of code page 1252. Ukrainian text is written in Latin letters for it (the official
  transliteration, resolution 55 of 2010); the stored mail keeps the original.
- MultiMail gets at most about 9500 characters of a mail, ending in `[<sent> of <all> characters]`.
- A mail file that cannot be read goes to `spool/failed/<MAN>/`; the others are delivered.
- Elaine's log has the time on each line. `ELAINE_DEBUG=1` adds mail contents and the datagrams in hex. In them
  are also the passwords of the mail accounts set up on an i705: do not pass such a log on.

## Mail accounts and errors

- On the Mobitex network iMessenger sends **no user name or password** (its Preferences have none): a Palm is known by
  its MAN. Elaine's accounts are the ones its activation made (`spool/accounts.json`).
- By default every MAN may check and send mail. `ELAINE_MAIL_AUTH=strict` refuses a MAN without an account: iMessenger
  shows *Authentication Error, Suggested Action: Check your username and password*, and in Details
  `Server Error:(0x00000226) (Server Error Text: No account for this handheld.)`. When a request does carry a user name
  or password (other network configurations), they must be the account's.
- A sent mail with a recipient that is neither one of our users nor, for a user with an Internet mail account (next
  section), an Internet address is refused as a whole, so nobody gets it twice when it is sent again. iMessenger:
  *Some of your messages were not able to be sent and are still in the Outbox*; it stays there. The i705's MultiMail:
  *No acceptable recipients 5001*. A mail longer than `ELAINE_SEND_MAX` (default 20000 characters) is refused the same
  way ("Request too big", MultiMail 5002).
- **Reply-To (iMessenger):** the address in Preferences, "Reply To Address", goes out as the mail's Reply-To, and Reply
  on another Palm uses it. When it is no valid address, every mail of that Palm is refused and stays in its Outbox
  until the address is corrected.
- **Out of sync (iMessenger):** when the Palm asks how much to get again, 3, 7 or 14 days bring the mails of these days
  and all that were not confirmed; All goes back 30 days.
- **Mail between Palms:** a mail to one of our users (`user`, `user@<ELAINE_DOMAIN>`) also goes into that Palm's inbox,
  from `<sender's user>@<ELAINE_DOMAIN>`.

## Internet mail

Each user can have a mail account on the Internet: Elaine sends the user's mail through it by SMTP and brings its new
mail to the Palm by IMAP or POP3 (on the i705 with a notice, so it arrives by itself). The accounts are in a JSON file
that `ELAINE_MAIL_ACCOUNTS` names, by user name or MAN; without it mail stays in our network.

```
{
  "user1": {
    "email": "user1@example.org",
    "smtp":  {"host": "smtp.example.org", "user": "user1@example.org", "password": "app password"},
    "fetch": {"protocol": "imaps", "host": "imap.example.org",
              "user": "user1@example.org", "password": "app password"}
  }
}
```

1. Make the file outside the repository and `chmod 600` it: it holds the passwords in plain text. Providers with
   two-step sign-in want an *app password*; accounts that allow only OAuth2 do not work.
2. `ELAINE_MAIL_ACCOUNTS=FILE python3 tools/mobitex/elaine/mbxmail.py check` logs in to both servers and shows `ok` or
   the error. It also fetches new mail.
3. Start Elaine with the same `ELAINE_MAIL_ACCOUNTS`. Later changes in the file need no restart.

| setting | meaning |
|---|---|
| `email` | the sender's address; default: `smtp` `user` |
| `smtp`: `port`, `security` | `starttls` (default, port 587), `ssl` (465) or `none` |
| `fetch`: `protocol` | `imaps` (993), `imap` (143), `pop3s` (995), `pop3` (110); `imap` and `pop3` use STARTTLS unless `security` is `none` |
| `fetch`: `folder` | IMAP folder, default `INBOX` |
| `fetch`: `interval` | seconds between two looks, default 300, at least 10 |
| `fetch`: `after` | what happens to a mail on the server once taken: `keep` (default, unchanged), `seen` (marked read, IMAP only), `delete` (a server without UIDPLUS only marks it as deleted) |
| `fetch`: `initial` | how many of the newest mails the first look takes, default 5, 0 for all; older ones never come |
| `verify_tls` | `false` accepts any certificate: only for a server of your own |

- With `starttls` a server that does not offer it gets no password.
- To, cc and bcc of MultiMail work; blind copies are not named in the mail.
- "Sent" on the Palm means Elaine has the mail. It is in `spool/outbound/` until the mail server takes it; after an
  error, a wrong password included, it is tried again every 15 minutes for a day. When the server refuses it, or the
  day is over, the Palm gets a mail *Not delivered: <subject>* with the address and the server's words.
- `mbxmail.py status` shows the last look at each account and the mails that wait to be sent.
- A mail that the mail server fails to give at three looks is left out, and the Palm gets a mail that says so.
- Each mail is taken once (`spool/fetch/`). Everything that comes to the account goes over the radio, about a minute for
  each mail: a separate account, or a folder with a filter, keeps newsletters away from the Palm.

## Palm i705: own POP3 and IMAP accounts

An account that the user adds in MultiMail (Options, Servers..., connection Palm Wireless) is read by Elaine
(`ownmail.py`) from the server that the account names. The Wireless Email Gateway under More... must be
`mailgateway.glb.palm.net:81`.

- The server must offer TLS with a valid certificate: port 995 for POP3, 993 for IMAP.
- Fetch, the rest of a long mail and delete work. Elaine stores neither the mails nor the password.
- Sending does not work: the Palm names no server for outgoing mail in its request.
- Attachments show only as a line of text.

Tested with the Palm's ROM code and test servers, not yet on a whole emulated or real i705.

## Palm i705: the Business account

MultiMail's second account, "Business", is encrypted from the user's PC to the Palm. Palm's Desktop Link ran on the PC;
here it is `desklink.py`. The key is made on the PC and written to the Palm at a HotSync. Elaine never has it: it only
passes encrypted mails on.

```
mailbox (IMAP, SMTP) <-> desklink.py <-> spool/business/<MAN>/ <-> Elaine <-> base <-> MultiMail
```

1. The Palm is activated on our network and has its Palm.com account. The PC needs `pycryptodome`.
2. Put the i705 into its cradle, start the command, then press HotSync:

   ```
   tools/mobitex/palm-dlp/palm-ident.py -p usb business set user1@example.org
   ```

   It writes the key and the address to the Palm and makes `business-key-<MAN>.json`. Keep this file private.
   `business show` prints the state, `business new-key` makes another key, `business remove --yes` deletes it.
3. Make an accounts file as in "Internet mail", with `smtp` and an `imaps` or `imap` `fetch`, and `chmod 600` it.
   POP3 is not enough: it has no Sent folder and no search for the original of a reply.
4. Start the PC side with Elaine's spool:

   ```
   ELAINE_SPOOL=/path/to/spool tools/mobitex/elaine/desklink.py -a accounts.json -k business-key-01B001.json run
   ```

   The files can also be given in `ELAINE_DESKLINK_ACCOUNTS` and `ELAINE_DESKLINK_KEY`.
5. In MultiMail choose Accounts, Business, then Get Mail. The first mail is "Welcome".

- **To the Palm:** each new mail of the mailbox, with a notice, attachments included.
- **From the Palm:** new mails, replies and forwards go out through the user's SMTP server; a copy goes to the Sent
  folder. When the server refuses an address, the Palm gets a *Non-Delivery Report*.
- **Delete:** with "Also delete message on server" the mail first goes to the Palm's Trash. Message, Empty Trash, Both
  deletes it in the mailbox (it moves to the Trash folder there).
- **Filters:** Options, Filters, list "Connected". With a filter only the mails that match it go to the Palm.
- **New key:** the welcome mail and all unread mails are sent again with it. Mail made with the old key can no longer be
  read.
- **Notices on and off:** the Palm sets this at a server named MobileReg; Elaine answers for it (`mobilereg.py`). Palm's
  own Windows installer asks MobileReg directly on TCP port 80, which Elaine does not serve.

All of these but the HotSync and MobileReg were run on the emulated i705 with MultiMail 1.0 of the ROM (2026-12-31). The HotSync
commands were run against a simulated Palm only. MultiMail 1.2 (Palm's update) was not tested.

## Palm i705: new mail notices

The i705's MultiMail fetches mail when it is told that some has arrived. Elaine (`mmgateway.py`) writes a notice for
each new file in `spool/inbox/<MAN>/` to the base's message FIFO, and the base sends it as a TEXT message:

- Start the base with `--fifo PATH` and Elaine with `ELAINE_BASE_FIFO=PATH`. Without it mail waits for Get Mail.
- Notices go only to units known to use MultiMail: one that was activated here, fetched its settings from
  `http://setup.mobitex/` or used MultiMail before.
- The line in the FIFO is `TEXTHEX <MAN> <hex>`, a text message of any bytes: the byte 2, `rfc822/message` and a zero
  byte, then message id, source, key, sender, subject and date, each ending in a zero byte (an empty one is two zero
  bytes).
- The base's mailbox (on by default, `--mailbox 0` turns it off) keeps a notice for a Palm that is off the air.
- The Palm fetches the mail about 40 s after the notice. On a real i705, radio Always On, three in a row were fetched
  43 or 44 s after it (2026-12-31).
- The 40 s are an alarm on the Palm. On a real i705 with the clock in December 1999 after a loss of power the alarms
  did not run until the date and time were set (`palm-ident.py set-clock`). The cause is not known: on the emulated one
  they run with that date too.
- **Known fault:** now and then the Palm asks for airtime, gets it and sends nothing (5 of about 50 requests on
  2026-12-31, cause not known). The mail then stays on the server until Get Mail
  (`mbxmail.py status`: "not fetched").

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
| 2 none with LZ77 (SDK 4.0 `ctpConvNoneLZ77`) | the same bytes in Palm's LZ77 format (`tools/mobitex/elaine/lz77.py`), ContentEncoding `lz77`; the application expands them itself: with Palm's add-on Lz77 library (`Lz77Mgr.h`, Lz77lib.prc from the INetLow sample; the VII and VIIx ROMs have no LZ77 decoder) or its own expander (MbxTest, `palm-test/web.c`). A response that would not fit carries the longest prefix that does, compressed |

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
| ![](inetlib/ctp-test-commands.png) MbxTest CTP: echo, message generation, discard. | ![](inetlib/lz77-20000.png) LZ77: 20000 bytes from a 2562-byte response, expanded by the add-on Lz77lib.prc from Palm's INetLow sample, installed on the emulated VIIx (the VII and VIIx ROMs have no LZ77 decoder). MbxTest's LZ77 test uses its own expander (`palm-test/web.c`): it tests our compressor and our expander over the air, not ROM support. |
