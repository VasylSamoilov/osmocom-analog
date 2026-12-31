# What a web clipping page can show on the Palm VII (Palm OS 3.2)

Every Web Clipping feature, where it is defined, and how the emulated Palm VII (Palm OS 3.2, the ROM of a
real unit) draws it, tried on 2026-12-20 against Elaine. Elaine's sample applications
(`http://test.mobitex/apps`, "sample applications" in the test index; `tools/mobitex/elaine/apps.py`) use all of
them. The CML layouts are in `11-cml-clipper.md` section 3.

## Sources

| key | source |
|---|---|
| G | Web Clipping Developer's Guide (Palm, 1999): the HTML subset, Palm META tags and extensions, graphics limits. `mobitex/docs-txt/sdk-web-clipping-developers-guide.txt` |
| F | Palm File Format Specification, PQA and CML (document 3008-002, 2000): every CML tag and its fields. `mobitex/docs-txt/sdk-palm-file-format-spec-pqa-cml.txt` |
| H | SDK `CMLConst.h` (tag numbers, flags, list, alignment and clear kinds), `INetMgr.h` (settings 7 RadioID, 8 BaseStationID) |
| P | The web clipping applications of the real Palm VII (RAM databases from its HotSync backup, `mobitex/realpalm/backup-20261219/*.pqa`; the ROM holds none, `romdb.txt`): ABCNEWS, ESPN, Fidelity, MapQuest, People Search, Travelocity, USWEST, Weather, palmnet, wsj.com. Every CML record decoded; the tags they use and the bit depth of their pictures |
| W | Web Library code: the Palm VII ROM's Web Library holds the strings `zipcode` and `deviceid`; the code that replaces them was read in the Palm VIIx 3.5 Web Library |
| E | The emulated Palm VII, this document's screenshots (`palm-vii/app-*.png`) |

## Features

| feature | CML | sources | on the Palm VII (E) | sample page |
|---|---|---|---|---|
| page title, title bar | TextZ title | F, G | shown in the title bar; " !!" from 1000 bytes (11-cml 5.6) | all |
| History list text with `&date` `&time` | HistoryListText | G, F, P | the list shows the text with the date and time put in (`Transfer 12/20 1:11 am`); Clipper adds the time to entries without them | every page; `app-history.png` |
| headings H1 to H6, with alignment | H1..H6 | F, G, P | six bold sizes | styles, news story |
| text sizes 1 to 7 | TextSize | F, G, P | seven sizes | styles, quotes |
| bold, italic, underline, strike, mono | Bold, Italic, Underline, Strike, Mono | F, G, P | as named; mono is a narrow fixed font | styles, reference |
| superscript, subscript | Sup, Sub | F (G has no SUP or SUB) | **drawn as plain text** on the base line: the viewer (3.2 and 3.5) sets a style bit that no drawing code reads | reference (m2, H2O), flight results |
| address, block quote | Address, BlockQuote | F, G, P | address bold italic; block quote indented | reference, news story, styles |
| paragraph alignment left, centre, right | ParagraphAlign | F, G, P | as named | styles, all footers |
| line and paragraph breaks | characters 4 and 3 | F | a paragraph break leaves a half line | all |
| horizontal rule: width in pixels or per cent, size, alignment, no shade | HorizontalRule | F, G, P | all drawn; without attributes a full-width line | styles, all footers |
| grey text and background: black, gray (#808080), silver (#C0C0C0), white | TextColor, BGColor | G (four shades), F, P | text in dark grey, light grey and white; silver page background; white pixels of pictures show the background | styles, styles/silver, quotes (falls in grey) |
| link colour | LinkColor | F | parsed and ignored (11-cml 3.2) | not used |
| lists: bullets disc, square, circle; numbers 1, a, A, i, I; start number; per-item kind or number | ListUnordered, ListOrdered, ListItemNormal, ListItemCustom | F, H, G, P | all eight kinds; disc and square both a small square, circle an "o" | styles, maps (last step a bullet), scores, news |
| definition list | ListDefinition, Term, Definition | F, G | term flush left, definition indented | reference, maps |
| tables: width, alignment, border, cell spacing, cell padding, caption | Table, Caption | F, G, P | the border is drawn about twice the value thick; the caption goes **under** the table wherever it is in the page; no nested tables (G, error 0x1A11) | quotes, flights, cart, accounts |
| table cells: header (bold), alignment, vertical alignment, column span, row span, width, height, no wrap; row alignment for all its cells; cell spacing | TableHeader, TableData, TableRow, Table | F, G, P | all as named | scores (row span), cart (column span), weather (vertical alignment), styles (spacing, row alignment, height, no wrap) |
| pictures, 1 bit and **2 bits (four greys)**, embedded in the page | Image, Embedded | F, G (1 or 2 bits, at most 153 pixels wide, 63 KB), P (most PQA pictures are 2-bit) | four levels: white, light grey, dark grey, black | every app; `art.py` |
| compressed pictures (scanline compression) | Image, BitmapFlags compressed | P (every PQA picture), F | drawn; the first row must have every byte sent (no row above it), else the columns left out are garbage | every picture is sent compressed when that is smaller |
| full-screen picture | Image | G (content area 153 x 144) | 153 x 144 fills the content area under the title bar | photo |
| picture alignment: left and right float (text around), centre, top, middle, bottom | Image align | F, H, P | floats with the text wrapping round them; top, middle and bottom all sit on the text line | news (left), shop (right), styles (top, middle, bottom) |
| picture spacing | Image hspace, vspace | F, P | space beside, above and below the picture | news, shop (hspace), styles (vspace) |
| floats ended | Clear | F, G (BR CLEAR) | the next text starts below the floating picture | news, shop |
| picture border | Image border | F | a 1-pixel frame for any value but 0, drawn outside the picture's line: the next line covers its bottom edge (MBX-7, below) | test page `images` |
| alternative text | Image alt | F, G, P | shown when there is no picture | test page `images`; weather icons have one |
| picture inside a link | Hyperlink around Image | G, P | the picture is tappable | apps home |
| link to a page over the air, with the over-the-air mark | Hyperlink href | F, G, P | underlined, the mark after it | all |
| secure link (https), with the key mark | Hyperlink href https | F, G, P | the key mark; the page comes encrypted (our key, `server-key.md`) | flights (book), shop (check out), bank |
| link title | Hyperlink HasTitle | F, G | nothing shown | styles (Silver page link) |
| button link | Hyperlink IsButton | G (BUTTON attribute), F, P | a rounded button | all footers, news (Prev, Next), cart |
| link to an anchor of the same page, no request | Hyperlink SameDoc + Anchor | F, G, P | scrolls to the anchor | reference (A to E, ^), news story (Top) |
| mailto: link | Hyperlink href + LocalRef | G, P | opens iMessenger's New Message with To and Subject filled in; no over-the-air mark with the LocalRef flag | search results |
| palm: link (start another application) | Hyperlink href + LocalRef | G | Memo Pad opens | search results |
| file: link to another PQA | Hyperlink href | G, P | opens that PQA's page | not used on the sample pages (they would name a real application) |
| link to a page of the same PQA | Hyperlink Internal | F, P | only inside a PQA | not used (Elaine serves pages, not a PQA) |
| forms, GET and POST | Form (stand-alone) | F, G, P | both; Clipper sends the fields of every form of the page (`web-clipping-and-mail.md`) | every app |
| text field with size and maximum length | InputTextLine | F, G, P | dotted line | quotes, flights, maps |
| password field | InputPassword | F, G, P | "-Unassigned-", tapped: a Password dialog; then "-Assigned-" | bank, flights (book) |
| radio buttons | InputRadio | F, G | **a row of push buttons**, one selected | flights, shop |
| check boxes | InputCheckBox | F, G, P | check box with its text, both tappable | flights, search, check out |
| pop-up list | Select size 0 + SelectItem / SelectItemCustom (value, selected) | F, G, P | a pop-up trigger with the selected item | weather, quotes, scores, flights, bank |
| multiple choice | Select multiple | F, G | a check box per item, its text right-aligned with a colon added ("First:", "Second:"): the viewer's layout | styles |
| list box, one choice | Select size > 0 | F, G | **faulty** (below): the first item stays highlighted after another is tapped, the frame is cut; the value sent is right. The built-in PQAs use only pop-ups | not used: styles has a pop-up |
| text area | InputTextArea | F, G | dotted lines, scrolls as one writes | check out, bank |
| hidden field | InputHidden | F, G, P | sent with the form | shop (item number), weather, bank |
| submit and reset buttons | InputSubmit, InputReset | F, G, P | buttons; reset restores the first values | flights, bank |
| date picker | DatePicker | G, F, P | today's date (12/20/26), tapped: the date dialog; sent as `2026-12-20` | weather, flights, bank |
| time picker | TimePicker | G, F | the time (8:00 am), tapped: the time dialog; sent as `08%3A00` (24 hours) | flights |
| %zipcode | in a field value, select value or URL | G, W | the Palm sends `[z` + base station ID in base 26 (a = 0) + `]`, for the proxy to replace: `[zjx]` = 257 = area 1, base 1 | weather (hidden), search (select value) |
| %deviceid | in a field value or URL | G, W | `[d` + MAN in base 26 + `.` + the other half of the radio ID + `]`: `[dghpp.ppgoll]` = MAN 01B001 | bank (hidden) |
| HistoryListText, PalmComputingPlatform, PalmLauncherRevision, LocalIcon META tags | (HTML) | G | only HistoryListText becomes a CML tag. PalmComputingPlatform told Palm's proxy to send the page whole with its pictures; PalmLauncherRevision and LocalIcon are for building a PQA. Elaine's pages are CML already, so they need none | |
| SMALLSCREENIGNORE | (HTML) | G | a proxy rule: content to leave out; nothing on the Palm | |
| IsIndex (search prompt) | IsIndex | H, 11-cml 3.2 | **nothing drawn** | not used |
| image maps, frames, scripts, style sheets, cookies, nested tables, named fonts | none | G (not supported) | | |
| %email | none | | no such substitution in the Web Library (only zipcode and deviceid) | |

## Pictures in four greys

- Palm OS BitmapType version 1, pixelSize 2, levels 0 white, 1 light grey, 2 dark grey, 3 black, rows in
  whole 16-bit words (`cml.palm_bitmap(depth=2)`); the built-in PQAs keep most of their pictures this way.
- Scanline compression (flag 0x8000): a 16-bit count of the bytes after it, then per row and per group of
  8 bytes a flag byte (bit 7 = the first byte) and the bytes that differ from the row above. The Palm has
  no row above the first one: send all its bytes (flags 0xFF), as the PQAs do.
- `art.py` draws the sample pictures at four times their size and scales them down, then every pixel goes
  to the nearest of the four levels. The photograph (`images/lake.png`, CC0, `images/lake.txt`) was made
  with `images/photo.py`: cut to 153 x 144, stretched, half equalized, sharpened, error-diffusion dithered.
  Ordered dithering was compared on the emulator: flat areas smoother, but trees and reflections turn into a
  mesh; error diffusion kept (5073 bytes compressed, 5776 raw).

## Palm i705: pages in LZ77 with Primer1

With `ELAINE_LZ77_PRIMER` set (11-cml-clipper.md section 1, LZ77), Elaine answers the i705's conversion 4
with the page as 8-bit CML in LZ77, the Primer1 dictionary in the ring, when that is shorter than 5-bit CML.
Measured on the emulated i705 (2026-12-21), the same pages drawn pixel for pixel; blocks from the base's log
(30 ms each on air):

| page | 5-bit CML: bytes, MPAKs, blocks | Primer1 LZ77: bytes, MPAKs, blocks |
|---|---|---|
| test index | 653, 2, 40 | 333, 1, 20 |
| images | 1103, 3, 66 | 413, 1, 25 |
| max size 1024 | 1031, 3, 62 | 221, 1, 14 |
| forms | 177, 1, 12 | 133, 1, 9 |
| sample applications (2129 bytes of 8-bit CML, with UncompressSize) | 1938, 4, 114 | 1315, 3, 78 |
| Weather | 1431, 3, 84 | 1009, 2, 59 |
| News | 1014, 2, 60 | 732, 2, 44 |
| Flights | 663, 2, 40 | 542, 2, 33 |
| features, text, minimal (LZ77 longer: 5-bit sent) | 354, 3, 24 | 354, 3, 24 |
| all eleven | 8364, 23, 502 (15.1 s) | 5052, 16, 306 (9.2 s) |

The primer file is JSON, like the https key of `ELAINE_KEYS`: `{"name": "Primer1", "source": ..., "length":
2019, "sha256": hex of the expanded bytes, "primer": base64 of the expanded bytes}`. Elaine checks the length
and sha256 when it loads it; a file that does not match is logged as an error and no Primer1 is sent. The
dictionary is resource tbin 0x300D of Clipper_enUS in the i705's ROM, so the file is made from a ROM extract
of one's own and never goes into the repository; its usual place is `local/mobitex-test/primer1.json`:

```
python3 tools/mobitex/elaine/palmprimer.py extract Clipper_enUS.prc > local/mobitex-test/primer1.json
python3 tools/mobitex/elaine/palmprimer.py show local/mobitex-test/primer1.json
ELAINE_LZ77_PRIMER=local/mobitex-test/primer1.json python3 tools/mobitex/elaine/elaine.py
```

`extract` takes the resource database or the tbin resource on its own (a 16-bit length, then the LZ77 data).

The size test pages keep their exact sizes in 5-bit CML. "max size 1024" and "over the limit" are not
sized pages: with the primer they no longer test Clipper's 1 KB hint.

## MBX-7: the bottom edge of an image border

Seen on the real Palm VII: on the test page `images` the frame of "border 2" round the plus had no bottom
edge. The same on the emulated Palm VII (same ROM). Measured on its screen:

- Border values 1, 2, 3 and 5 all draw a 1-pixel frame; 0 draws none. The value is not the thickness
  (F says "width minus 1"; the Palm VII does not follow that). From the Web Library code (3.2, the same
  in 3.5): the border is stored as sent, and a nonzero value draws one simple frame
  (WinDrawRectangleFrame, frame type 1) then the bitmap; there is no loop and no inward frame, so the
  bitmap hides nothing.
- The frame lies one pixel outside the picture (the frame routine moves each edge out by 1), but the
  picture's area is bitmap + 2 x hspace by bitmap + 2 x vspace, without the border, and the line is
  exactly that tall. The frame's bottom row is the first row of the next line, which the next line
  paints over; a picture below puts its own top frame row in the last row of the one above.
- vspace does not help: the picture is drawn at the top left of its area, so all of 2 x vspace goes
  below it, inside the frame. A paragraph break after the picture, or the picture as the last thing on
  the page, leaves the edge whole.
- Pictures from a PQA record keep only bit 0 of the border (read from the ROM's code, not tried): border 2
  draws no frame there. Only tables draw an N-pixel frame (inward, N rings).

Elaine's page and conversion are correct (the bitmap and the border field decode as sent). It is how the
viewer lays out a bordered picture. The test page now has a paragraph break after the bordered picture
(label "border", value 1); its frame is whole (`palm-vii/web-images.png`). Frames that must be drawn round a
picture can also use a table with a border (the cell gets the right height).

## List box (one choice): stale highlight and cut frame

Seen on the real Palm VII on the styles page (a SELECT of size 3 with three items, no MULTIPLE), and the
same on the emulated Palm VII (`palm-vii/app-listbox.png`):

- The first item is drawn highlighted when the page appears, with or without a SELECTED item. Tapping
  another item highlights it but leaves the first one highlighted; tapping the first one again clears the
  other. The form sends the item last tapped (`x=bbb` after tapping bbb, echo page), so only the drawing
  is wrong: the viewer draws the first highlight itself and the list does not know it [inf].
- The frame is one row taller than the items and parts of it are missing: on the left edge of the page
  its left side is off the content area, and its right side below the last item is cut where the next
  line or control is drawn (the same kind of overlap as MBX-7) [inf]. With nothing beside it the frame
  is whole; with more items than its size the size is ignored and every item is shown.
- Nothing in the CML is wrong: Select flags 1 (name, no multiple), size 3, SelectItem or
  SelectItemCustom with the selected flag decode as sent. The built-in PQAs never use a list box (every
  Select has size 0). The styles page now shows a pop-up for one choice and keeps the check-box list for
  several; the check boxes' texts are right-aligned with a colon added by the viewer ("First:",
  "Second:", "Third:"), which is why the shorter ones start further right.

## Sample applications

`http://test.mobitex/apps` (test index: "sample applications"). Names, places and figures are invented.

| page | shows |
|---|---|
| apps | 2-bit pictures as links in a 3-column table, small text, history with date and time |
| weather, weather/forecast | banner, picture and huge temperature in a table with vertical alignment, forecast table with pictures and grey lows, pop-up of cities, %zipcode decoded, date picker |
| news, news/N, news/section | left-floating picture with hspace, square bullets, story pages with heading, italic byline, centred picture, block quote, anchor link, Prev/Next buttons, numbered list |
| stocks, stocks/quote | text field with maximum length, pop-up with values, bordered table with caption, links in cells, grey falls, chart picture, large price |
| sports | table with row span, bold winners, numbered standings with mono figures, pop-up with the selected item |
| travel, travel/search, travel/book, travel/booked | POST form: radio buttons, text fields, date and time pickers, pop-ups, check box, reset; results with secure links and superscript; https form with a password |
| maps | 150 x 96 map picture, numbered list with a custom last item, definition list, GET form |
| search, search/results | check boxes, %zipcode as a select value, mailto: and palm: links without the over-the-air mark |
| reference | anchor index A to E, definition list, mono, strike, superscript, subscript, underline, italic, address |
| shop, shop/cart, shop/checkout, shop/ordered | right-floating product picture, rating picture, radio buttons, hidden field, POST, bordered table with column span, secure button, https form with a text area and a check box |
| bank, bank/accounts, bank/transfer | https only: password field, hidden %deviceid decoded, account table, transfer form (pop-ups, date picker, text area) |
| photo | the full-screen photograph in four greys |
| styles, styles/silver | headings 1 to 6, sizes 1 to 7, text styles, grey text, alignments, rule kinds, all list kinds, block quote; a silver page with grey and white text |

Screenshots (emulated Palm VII, 2026-12-20):

| | | |
|---|---|---|
| ![](palm-vii/app-home.png) home | ![](palm-vii/app-weather.png) weather | ![](palm-vii/app-forecast.png) forecast (%zipcode) |
| ![](palm-vii/app-news.png) news | ![](palm-vii/app-story.png) story | ![](palm-vii/app-quotes.png) quotes |
| ![](palm-vii/app-scores.png) scores | ![](palm-vii/app-flights.png) flights | ![](palm-vii/app-flights-found.png) flights found |
| ![](palm-vii/app-maps.png) maps | ![](palm-vii/app-search-results.png) search results | ![](palm-vii/app-reference.png) reference |
| ![](palm-vii/app-shop.png) shop | ![](palm-vii/app-accounts.png) bank (https) | ![](palm-vii/app-photo.png) photo |
| ![](palm-vii/app-styles.png) styles | ![](palm-vii/app-styles-forms.png) styles: pictures, table, lists | ![](palm-vii/app-silver.png) silver page |
| ![](palm-vii/app-history.png) History list | ![](palm-vii/app-chart.png) quote, chart view | ![](palm-vii/app-section.png) news section |
| ![](palm-vii/app-booked.png) booked (https POST) | ![](palm-vii/app-listbox.png) list box: two items highlighted | |

## Pages from the web

Elaine fetches a page it has no page for from the Internet and converts it to CML
(`tools/mobitex/elaine/web.py`). With `ELAINE_WEB=0`, such a URL gets the test index.

### Which URLs go to the web

- Elaine's own pages come first: `test.mobitex`, the sample applications and the hosts in `pages/`. A
  missing page of these hosts is still "Page not found. (404)".
- The hosts of the web clipping applications the Palms came with get demo pages, unless `ELAINE_EMULATE_PALM_CLIPS=0`
  (web-clipping-and-mail.md, "Original web clippings: demo pages").
- Hosts ending in one of `BUILT_IN_HOSTS` (`pages.py`: `palm.com`, `palm.net`, `abcnews.go.com`) keep
  the test index, so the Palm's built-in applications still reach it.
- Every other URL is fetched live, GET or POST, with a timeout of `ELAINE_WEB_TIMEOUT` seconds. At most
  `ELAINE_WEB_HTML_MAX` bytes of HTML are read; the rest is cut. A reply that is not HTML, XML or text is
  refused ("not a page: image/png"); plain text is shown as preformatted text.
- The last 8 fetched pages are kept in memory, so the next pages of one page are not fetched again.

### How a page is made light

- Hosts in `LIGHT_HOSTS` (`web.py`: sites made for old computers and slow links) are used as they are.
- A feed (RSS or Atom, a reply that starts with `<?xml`, `<rss` or `<feed`) becomes a list of headline
  links: at most 30 items, each with its date, a summary of up to 160 characters and one picture (the
  item's thumbnail, its image enclosure or media content, else the first picture in its text). The picture
  stands in a table cell left of the headline.
- A site's home page (path `/`, `index.html` or `index.htm`) that names a feed in a `<link>` tag becomes
  that feed, if the feed can be read.
- Any other page goes through reader mode: only its title and main text are kept. When the main text is
  shorter than 1000 characters the page is not an article; if it names a feed, the feed is shown, else
  the page as it is.
- Wikipedia articles (`<lang>.wikipedia.org/wiki/...` and `<lang>.m.wikipedia.org/wiki/...`, GET) come
  from Wikipedia's API: the title, the lead picture and the article text without tables, infoboxes and
  references.

### Errors

A page that cannot be fetched gives an error reply with detail 502, shown by the Palm as
"Could not open <URL>: <reason>. (502)", the URL and the reason cut to 60 characters each. Reasons are
the HTTP status ("Not Found 404"), the network error, "not a page: <type>" or `no article "<title>"`
for a Wikipedia article that does not exist. A failed Wikipedia search shows "Wikipedia: <reason>.".

### Pagination

- A page goes out in parts of at most `ELAINE_WEB_CML_MAX` bytes of CML each.
- Every part but the first carries the page's title and starts with the line "« Previous Page n Next »";
  every part ends with that line. The links are `http://test.mobitex/open?url=<URL>&at=<n>`, n the character
  of the HTML the part starts at.
- A part is cut at the end or start of an HTML block (paragraph, list item, heading, table row, table,
  list, division, block quote, line break, ...), at the longest one that fits. If no block fits, it is cut
  at the end of any tag.
- A part asked for out of order is found by cutting the parts before it
  in order, as the Palm saw them.

### Pictures

- Up to `ELAINE_WEB_PICTURES` pictures are fetched per part (http and https only), each up to
  `ELAINE_WEB_PICTURE_MAX` bytes; a larger one is left out and shows its `ALT` text. Pictures smaller than
  8 pixels on a side (spacers, counters) are left out.
- Each is scaled to fit 153 × `ELAINE_WEB_PICTURE_HEIGHT` (100) pixels, and to 76 pixels wide in a table
  cell, so that two fit side by side.
- A black-and-white picture (only black and white pixels) is sent with 1 bit. Others get four greys: a
  photo (over 256 colours in the original) is Floyd–Steinberg dithered over the four greys; graphics,
  clipart and text images take the nearest grey for each pixel and keep sharp edges.

### Text and HTML

- Text is written in the Palm OS Latin encoding: code page 1252 (SDK `CharLatin.h`). Typographic quotes,
  dashes, the ellipsis and the bullet show. The euro sign is written as "EUR" (0x80 is a numeric space up
  to Palm OS 3.2), and Ž and ž as Z and z (0x8E and 0x9E are undefined). Other letters lose their
  accents; a character with no Latin letter becomes "?". This holds for every CML page Elaine writes.
- The text of `<script>` and `<style>` is left out.
- CML has no nested tables: the cells of a table inside a table become text in the outer cell.
- A width of a table or cell wider than the screen (153 pixels) or given in per cent is dropped; the Palm
  then fits the element itself. A malformed number attribute takes its default.

### The test index's Web section

Without `ELAINE_WEB=0` the test index (`http://test.mobitex/`) ends with a Web section:

- Links: FrogFind search, 68k.news, wiby.me search, DuckDuckGo lite, Legible News, CNN lite, BBC News
  (with pictures), NPR News (with pictures), TheOldNet. The two news links are RSS feeds.
- **Open URL**: a text field for any address; `http://` is added when no scheme is given.
- **Wikipedia**: a search field and a language field (default `en`, e.g. `de`, `uk`). The result is up to
  10 matching articles as links; an article opens as above.
- **Old web (Protoweb)**: an address (default `www.yahoo.com`) fetched through Protoweb's HTTP proxy
  (`ELAINE_WEB_PROTOWEB_PROXY`), its pictures too. The page is used as it is, and its links and form
  actions are rewritten to go through the proxy again (`http://test.mobitex/protoweb?url=...`), so one
  stays in the old web. Only the sites Protoweb has restored are available.

### Settings

| variable | default | what |
|---|---|---|
| `ELAINE_WEB` | `1` | pages Elaine does not have are fetched from the web; `0`: they are not |
| `ELAINE_WEB_TIMEOUT` | 60 | seconds a fetch may take |
| `ELAINE_WEB_HTML_MAX` | 2000000 | bytes of HTML read at most |
| `ELAINE_WEB_CML_MAX` | 8000 | bytes of CML per part of a page |
| `ELAINE_WEB_PICTURES` | 20 | pictures fetched per part; 0: none |
| `ELAINE_WEB_PICTURE_MAX` | 20000000 | bytes downloaded per picture |
| `ELAINE_WEB_PICTURE_HEIGHT` | 100 | the tallest picture on the Palm, pixels |
| `ELAINE_WEB_PROTOWEB_PROXY` | `wayback.protoweb.org:7851` | Protoweb's HTTP proxy (host:port) |

### Privacy

Every URL browsed on a Palm is fetched from the Internet by the PC that runs Elaine, with the User-Agent
"Mozilla/4.0 (compatible; Elaine web clipping proxy)" and no cookies. Proxy settings of the environment
are not used. Pages opened from FrogFind and TheOldNet go through those services; the Old web box goes
through Protoweb; Wikipedia articles and searches go to Wikipedia's API.

### Dependencies

- Pillow, as for the sample applications, for the pictures.
- python3-readability (Debian package) for reader mode. Without it reader mode fails (logged as
  "reader mode failed"): a page that names a feed is shown as that feed, any other page as it is.
