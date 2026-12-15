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
