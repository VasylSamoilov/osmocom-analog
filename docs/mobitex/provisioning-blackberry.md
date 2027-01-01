# Provisioning a BlackBerry 957: from no gateway to mail

What a RIM 957 and our side send each other, in order, from the moment the handheld hears the base
until its mail works. To set it up, follow `quick-start-blackberry.md`; the byte formats of the
mail are in `blackberry.md`.

The sequence below was observed on the air with two RIM 957 units with handheld software 2.1. Where
something was not observed, the text says so.

## Overview

There are three separate steps. Each needs the one before it.

| step | the handheld gets | who answers | carried in |
|---|---|---|---|
| 1. Network | coverage, and the right to send | the base | DTESERV MPAKs to MAN 1 |
| 2. Gateway | the MAN of its gateway | Bramble, as the registration MAN | DATA MPAKs, MDP port 3 |
| 3. Services | a service record for each program | Bramble, as the gateway MAN | DATA MPAKs, MDP port 2 |

A handheld that already has a gateway skips the request of step 2. One that already has its service
records needs nothing in step 3.

No step checks who the handheld is: the base does not check the ESN, and Bramble answers every
handheld that asks.

## 1. The network

### What the base sends all the time

- **Frame head**: the bit sync, the frame sync of the network (`--frsync`, default 0xB433, the US
  network), the base and area numbers.
- **The SVP group**, once per cycle on a grid of the PC clock (10 s in our runs): SVP3, SVP5 when a
  handheld is polled, SVP6 and SVP1, back to back. SVP1 and SVP3 carry the signal limits and the
  link parameters, SVP6 the cycle and the list of the handhelds with traffic waiting.
- **SVP2**, the channel order, at the end of every fourth group: the base's own channel pair.
- **FRI**, about every half second between the groups: it opens the free slots in which a handheld
  may start to send.

The 957 takes its transmit channel from the base. Without the uplink channel announced the unit we
tried showed full signal and never transmitted; with it, it did. SVP2 and SVP3 both announce it. The
base therefore does not transmit without `--upfreq <uplink channel>`, normally the downlink channel −
3120 (861 for 3981). A Palm VII/VIIx always uses that distance, and the base warns about another one.

### What the handheld sends

Once it accepts the base, the handheld reports to MAN 1:

| MPAK | when | the base's answer |
|---|---|---|
| ROAM | it comes to this base from another one | link acknowledgement |
| ACTIVE | it is switched on or is back in coverage; also its answer to an SVP5 poll | link acknowledgement; mail waiting in the base goes out |
| MODE | it changes its power mode; 1 = battery saving | link acknowledgement; from then on its traffic is sent after an SVP6 that lists it |
| INACTIVE | it goes off the network | link acknowledgement; its traffic waits or goes back to the sender, and it is not polled |
| BORN | it was never activated on any network | LIVE, then GROUPLIST |

BORN is the standard's case for a new terminal. Our two units had been in service before and did
not send it. Neither sent a LOGINREQ: that MPAK logs a personal subscription in at a terminal and is
not part of a terminal's own registration.

A longer message does not fit a free slot. The handheld asks for time with ABD, the base grants it
with ATD, the handheld sends the message and the base acknowledges it.

### Network time

The base sends a TIME MPAK at registration only with `--time-on-register 1`, and to everyone at each
full hour only with `--time-hourly 1`. Both are off by default.

TIME counts minutes of local time since 1985 in 24 bits, which ran out in November 2016. The
base therefore sends an earlier year with the same calendar (`--retro-time 1`, the default), so 2027
goes out as 2010: the day, month, weekday and time are right, the year is not.

The 957 does not set its clock from TIME. Set the clock on the unit.

## 2. The gateway

A handheld without a gateway asks the registration MAN for one (0x018C0A, `BRAMBLE_REG_MAN`). The
base passes the request to Bramble only when that MAN is given with `--gateway-term-man`.

Request, a DATA MPAK to the registration MAN. After the 3 bytes of the time stamp:

```
43 00 00 00  00 03  00 03  22 07
|  |  |  |   |      |      registration request, software 2.1
|  |  |  |   |      destination port 3
|  |  |  |   source port 3
|  |  |  flags
|  |  number of parts - 1
|  part number
datagram id
```

Software 2.0 sends `21 07`. Software 2.5 sends `30 07 80 28` and then its version, MAN, model and
ESN.

Bramble answers from the same registration MAN, port 3 to port 3, with one route:

```
10 08  00 00 00 01  <gateway MAN, 4 bytes>  00 00 00 00
```

`00 00 00 01` is the number of routes. The handheld keeps the gateway MAN (`BRAMBLE_MAN`) as its
default gateway and then sends two messages to that MAN:

1. A transport control message with a text: model and software version, some numbers and the gateway
   MAN in decimal, for example `RIM957/2.1.000 0101 062 00100047`.
2. An envelope with the content type `RIM_REG`, command 0x0A. It shows that the handheld took the
   route. Bramble logs it as `registration confirmed (RIM_REG)` and sends no answer of its own.

Both come again when the handheld returns to the network later, without a new request.

## 3. The services

With a gateway the handheld can reach Bramble, but a program without a service record has no
service. Bramble sends the records when the first DATA MPAK from the handheld reaches the gateway
MAN, or before the first mail to it, whichever comes first:

| record | content id | for | setting |
|---|---|---|---|
| `G101101` | `CMIME` | mail, not encrypted | `BRAMBLE_SERVICE` |
| `G101102` | `CMIME` | mail, encrypted; sent instead of `G101101` to a handheld with a key file | `BRAMBLE_KEY_SERVICE` |
| `A101101` | `ALP` | address lookup (software 2.5) | `BRAMBLE_ALP_SERVICE` |
| `I101101` | `IPPP` | web browser (software 2.5) | `BRAMBLE_IPPP_SERVICE` |

Each record is a datagram of its own: an envelope with the content type `SERVICE_BOOK`. The record is
the version byte 0x10, then fields of tag, length and value, then 0:

| tag | field |
|---|---|
| 0x01 | name, shown in the list of records |
| 0x02 | the handheld's e-mail address |
| 0x04, 0x05 | gateway MAN and port |
| 0x06 | UID, for example `G101101` |
| 0x08 | content id |
| 0x28 | route to the gateway |
| 0x09 | for mail: the address types served (e-mail, phone, fax, pager and so on) |
| 0x0A, 0x0B | compression and encryption mode: 1 never, 2 always |
| 0x14 | the key, only in the encrypted mail record |
| 0x32 | description |

The handheld acknowledges each datagram. Bramble then notes the UID in `spool/state/<MAN>.json` and
does not send that record again until its contents change or the handheld sends a new registration
request. After a change a mail, "Services updated", tells the user. `service_book.py` prints for each
service when the record and that mail were sent and acknowledged. The handheld sends the request on its
own when it has no gateway, for example after a wipe, and with the menu item Register Now in Options >
Network Settings. A record that is not acknowledged within two minutes is sent again at the next
occasion.

### Changing a record

A record sent again with the same UID replaces the old one on software 2.1: on a real unit Register Now
changed the name of the mail record from "Bramble" to "Bramble secure". A record sent again can appear as
a second entry in bold, titled "Verify New Service Record" and with Gateway MAN `<No Gateway>`. Open it and
choose Accept: the bold entry disappears and the normal entry with that UID stays. Software 2.5 in the
simulator ignored a record with a UID it had.

### Encrypted mail needs a step on the handheld

An acknowledgement means that the record arrived, not that the handheld uses it. On the unit we gave
an encrypted record in addition to its plain one:

1. Bramble noted `G101102` as acknowledged and sent mail encrypted from then on.
2. The handheld listed the new record in bold. Its replies still went out through `G101101`, not
   encrypted.
3. The user opened the bold entry (View Entry, titled "Verify New Service Record") and chose Accept.
4. The next reply came through `G101102`, encrypted, and Bramble read it.

The plain record is named "Bramble", the encrypted one "Bramble secure". A handheld that got its
encrypted record under the old name "Bramble" gets the new name with Register Now. From outside,
Bramble's log warns about each mail that a handheld with a key sends unencrypted, and `key_in_use` in
`spool/state/<MAN>.json` says whether its last mail was encrypted.

The key travels in the record unprotected. Whoever receives the downlink at that moment has it.

## A complete run

One unit without a gateway, times from Bramble's log:

| time | from | message |
|---|---|---|
| before | handheld | ROAM to MAN 1 |
| 0 s | handheld | registration request `22 07` to the registration MAN |
| 0 s | Bramble | the route with the gateway MAN |
| 3 s | handheld | the control message with its version |
| 3 s | Bramble | the records `G101101`, `A101101`, `I101101` |
| 4 s | handheld | `RIM_REG` |
| 6 s | handheld | acknowledges the mail record, then the other two |

After that, mail went both ways.

## When it stops

| what you see | the step | what to check |
|---|---|---|
| Full signal on the handheld, nothing from it in `base.log` | 1 | `--upfreq` |
| ROAM or ACTIVE, but no `registration request` in Bramble's log | 2 | the handheld may already have a gateway: route that MAN with `--gateway-term-man`. If not, route the registration MAN |
| `registration request` again and again, no `RIM_REG` | 2 | the answer does not reach the handheld: look for returned MPAKs in `base.log` |
| `RIM_REG`, but a program has no service | 3 | the record's `acknowledged (sb:...)` in Bramble's log |
| Mail arrives, replies are not encrypted | 3 | accept the bold record on the handheld |

## Not known or not done

- Deleting a record over the air has not been tried. Records can be deleted on the handheld; whether it
  then takes a record with the same UID again is not known.
- What the handheld does with the address lookup and browser records on software 2.1: it
  acknowledges them, but neither program has been used on a real unit.
- Our units also send HPDATA with protocol id 5 to MAN 0x018AA0. It is not IPv4 and the base drops
  it, so the program that sends it gets no answer and repeats it. It is not part of provisioning.
