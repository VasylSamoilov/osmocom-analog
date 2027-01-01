# The control socket

A running program can be read and changed over a socket: its settings, what it measures, and
actions such as starting a measurement. `osmo-ctl` is the client for the command line and for
scripts; the protocol is one JSON object per line, so any other client is easy to write.

Programs with the socket: all networks and pagers, the time announcement, `osmoradio`,
`osmo-sdr-backend`, `dcf77`, `osmo-phone`, `osmo-sound`, and with an SDR also `osmotv` and `osmoconvert`. All but
`osmo-phone` and `osmo-sound` offer the SDR (addresses below `sdr`), `osmoradio` also its receivers and transmitters.
The other programs, and the networks' own settings, follow. `osmoconvert` measures the levels only
with `--sdr-iq-status on`.

## Using osmo-ctl

    osmo-ctl                               the running programs
    osmo-ctl nmt hello                     version, kind, limits and components
    osmo-ctl nmt list sdr/rx               what can be read, set and done there
    osmo-ctl nmt get sdr/rx/level          values below a path
    osmo-ctl nmt get sdr/rx/ch0.offset     one value
    osmo-ctl nmt watch sdr/rx 1            the values, then changes, at most once a second
    osmo-ctl nmt history nmt/sms           what has happened there, the last 100 of each kind
    osmo-ctl nmt do sdr/bias.calibrate     an action
    osmo-ctl nmt stream nmt/ch0.wave 10 >f the samples of 10 s, float
    osmo-ctl osmo-phone send phone/calls/1.microphone f    such samples to the program

`--json` before the program's name prints the answers as they were sent. The exit status is 0 when
it was done, 1 when the program refused, 2 without a connection or with a wrong command line.

`osmo-console` (docs/CONSOLE.md) shows the same in a terminal, `osmo-web` (docs/WEB.md) in a browser.

## Where the socket is

`$XDG_RUNTIME_DIR/osmocom/<program>.sock` (without that variable `/run/user/<user id>/osmocom/`, for root `/run/osmocom/`).
A second process of the same program gets `<program>-<process id>.sock`. The option `--control`
changes it:

| `--control` | socket |
|---|---|
| `<name>` | `<program>-<name>.sock` in the same directory |
| `<path>` (with a `/`) | this path |
| `tcp:127.0.0.1:<port>` | TCP, on a loopback address only, with a secret (below) |
| `none` | none |

The socket file is only accessible to the user who started the program; it has no login. If the
socket cannot be opened, the program says so in its log and runs without it.

A program that is killed leaves its socket file behind. The next start of the same program takes
`<program>.sock` over when no process listens there, and removes the `<program>-<process id>.sock`
files whose process is gone. A client that looks into the directory tries to connect: a file
that refuses the connection is no running program.

### The secret of the TCP port

The TCP port asks for a secret, because every user and every program of the computer reaches it.
The secret is 64 hexadecimal digits in the file `control.secret` in the directory of the sockets
(`$XDG_RUNTIME_DIR/osmocom/control.secret`). The program makes the file with mode 0600 when it
starts with a TCP socket and the file is missing; all programs of a user share it, and it lasts as
long as that directory (until the user's last session ends). A file that belongs to another user
or that others can read is not taken, the program then runs without the socket.

The first request of every TCP connection, also of one that is meant for a stream, is

    {"op":"hello","secret":"<the 64 digits>"}

and its answer is the one of `hello`. Any other first request and a wrong secret get the error
`EACCES`, then the connection is closed and nothing else of it is carried out. A first line that
is not a request (a JSON object with `op`) closes the connection without an answer, so a page in
a web browser cannot use the port.

`osmo-ctl` sends the secret itself. It reads the file in the directory of the sockets, or the file
that the environment variable `OSMO_CONTROL_SECRET` names: for a program on another computer
behind a tunnel, copy the file (keep mode 0600) and name the copy there. A web interface or another
tool that runs as the same user reads the file the same way, or it uses the Unix socket, which
asks for no secret.

## Addresses

`<component>.<name>`: the component is a path (`sdr/rx`), the name one of its settings, status
fields or actions. A path without a name means everything of that component and below it.
A name is one thing in its component: a counter beside an event of the same matter ends in
`_count` (`sent_count` beside the event `sent`).

| component | what |
|---|---|
| `sdr` | the backend's socket, time stamps, filter bank; state, DSP rate, number of channels, whether the device's time stamps are in use (`timestamps_used`); `reset_counters` |
| `sdr/rx`, `sdr/tx` | file or device arguments, rate, gain, bandwidth, antenna, correction; driver, what the radio can do (`duplex`: `rx`, `tx`, `half`, `full`), centre, oscillator, lost samples |
| `sdr/rx/level`, `sdr/tx/level` | peak, rms, clipping, DC and noise of the last second |
| `sdr/rx/ch<n>`, `sdr/tx/ch<n>` | frequency, level, offset, deviation, carrier on |
| `sdr/rpitx` | with rpitx: drive level, keying, ratio of two carriers |
| `sdr/bias` | the DC of the receiver; `calibrate` measures it and takes it off, `clear` takes nothing off again |
| `sdr/rx/record`, `sdr/tx/record` | the samples of the device into a file: set `file` to start, empty to stop; `next_file` goes on in a new one |
| `sdr/rx/file`, `sdr/tx/file` | an IQ file as the device: how far it is, the moment of the recording there (`time`), at its end or not |
| `sdr/rx/calibration`, `sdr/tx/calibration` | the correction stored for this device by `recalibrate`: ppm, the moment `measured_at`, method, whether it is in use; `use` takes it as `ppm` |
| `calibration` | `recalibrate` while it measures: the band, how many carriers, base stations and agreeing ones so far and the clock error they tell (`ppm`); events `carrier` for each that is measured and `ended` with the result or the reason; `stop` ends the run with what it has. Such a result is stored only if as many towers agree as were asked for (`--towers`) |
| `sdr/clock` | reference and lock of the device's clock, temperature |
| `sdr/clock/drift` | networks and pagers: the device's clock against the PC's and UTC, error of the TX carrier, what the network needs, `trim`; `report` writes it to the log |

What can be changed while the program runs:

| address | what |
|---|---|
| `sdr/rx.gain`, `sdr/tx.gain` | the gain in dB, from `gain_min` to `gain_max` of the device, which `list` tells as `min` and `max` once the device is open. With `--sdr-rx-rtl` 0 is the automatic gain |
| `sdr/rx.bandwidth`, `sdr/tx.bandwidth` | the analog filter in Hz; a device may lose or disturb some samples while it sets the filter |
| `sdr/rx.antenna`, `sdr/tx.antenna` | one of `antennas`, in `list` its `choices`; not with `--sdr-rx-rtl` |
| `sdr/rx.ppm`, `sdr/tx.ppm` | the frequency correction. A USRP changes it without a gap, other devices are tuned anew. A trim by `--sdr-clock-trim` starts anew from it |
| `sdr/clock/drift.trim` | `off`, `dry` or `on`: steer the TX carrier by the drift against UTC (USRP only). `off` takes the trim back |
| `sdr/rpitx.drive`, `sdr/rpitx.keying` | rpitx: the drive level of the pin (0 to 7), and whether the level of the samples switches the carrier |
| `sdr/rx/record.file`, `sdr/tx/record.file` | a recording of the samples; also with an IQ file |

A device may round a value: the answer has the one in use. An IQ file has none of these
except the recording, rpitx only its own and the recording. Several settings of a component can be given as one change
(`osmo-ctl osmoradio set sdr/rx antenna=RX2 gain=40`): if one is refused, none is changed.

A recording (`.wav`, `.sdriq`, `.sigmf-meta`) is written with the rights of the program, into a file
that must not exist yet (unless the program was started with `--overwrite`). If the disk gets full,
`state` tells it and the program goes on, unlike with `--write-iq-rx-wave`. A file has one centre
frequency: after the device was tuned elsewhere, `next_file` gives one with the new centre.

`osmo-ctl <program> list sdr` shows it for the device in use: `restart` stands at what can only be
given at the start.

A program on an SDR backend shows `sdr`, its channels, and in `sdr/rx` and `sdr/tx` the state and
gain, bandwidth, antenna and ppm of the backend's device. A `set` of these is passed on: the backend
does it if no other program is on it, else it refuses with `EBUSY` and names the others; changes for
all are made on the backend's own socket. Level, DC and clock are at the backend, and only the
backend's `config.save` keeps these settings. `osmoradio` with several stations on a backend shows
only its stations. `osmo-sdr-backend` also has:

| component | what |
|---|---|
| `client` | `tune` (default on, `--client-tune yes` or `no`): a program gets another receive or transmit frequency when it asks for it, also when it starts. Within the band of the device only its own channel moves; beyond it the device is tuned, but only for the only program on it. `now`: the number of programs on it; `socket`: what a program names with `--sdr-backend` to come to it |
| `client/<name>/<n>` | a program on it: rate, channels and the lists of their frequencies in Hz (`rx_freq`, `tx_freq`), samples lost between the two |
| `airtime/<Hz>` | a frequency that programs share: who has the air time, who waits and sends, seconds without a grant; `force_release` takes the air time from its holder |

`osmoradio` puts each station below its channel; the first station is `ch0`:

| component | what |
|---|---|
| `sdr/rx/ch<n>`, `sdr/tx/ch<n>` | `freq`, the station's frequency on the air: `set` tunes the SDR while it runs; a station with both directions moves with both. Not with several stations or on rpitx; an SDR backend may refuse it (its `client.tune`) |
| `sdr/rx/ch<n>` | with FM also `search`: tune to the next station `up` or `down` (`direction`), muted meanwhile, after the end of the band from its other end. A station has a carrier to noise of `min_cnr` (default 20 dB) or more and its carrier within half a `step` (default 100 kHz, 50 kHz at most) of the channel, so the channels beside a strong station are passed over. `low` and `high` are the band (default 87.5 to 108 MHz), channels are counted from `low`. `searching` is true meanwhile, the event `search_done` tells `found`, `freq` and `cnr`. Without a station, or after `search_stop`, the receiver is where the search began; setting `freq` ends it too. An empty channel takes about 0.16 s. Refused where `freq` cannot be set, and for a station that also transmits |
| `sdr/rx/ch<n>/receiver` | stereo mode and blend, soft mute, AFC, de-emphasis (50 or 75 us in stereo; what is sent keeps the pre-emphasis of the start); level, carrier to noise, pilot |
| `sdr/rx/ch<n>/squelch` | the noise squelch (mono FM) or carrier squelch (AM) |
| `sdr/rx/ch<n>/subaudible`, `sdr/tx/ch<n>/subaudible` | CTCSS tone or DCS code: what opens the receiver, what it hears, what is sent |
| `sdr/rx/ch<n>/record` | a recording of each received message |
| `sdr/rx/ch<n>/rds` | RDS received: PI, name, text, enhanced text (`ert`), the marked parts of both (`tags`, `ert_tags`: lists with `type`, as `item.title` or `item.artist`, and `text`), programme type and its name, flags, country, language, programme item, `clock`, the moment last received, and `clock_offset`, the hours of the station's local time against UTC, errors, and in `networks` the list of other networks the station tells of (EON), each with `pi`, `name`, `pty`, `tp`, `ta` and the list `af` of its frequencies as the action `network` takes them; `name` and `pty` are `null` until they have arrived. The service of traffic messages (RDS-TMC, ALERT-C) in the values `traffic_...`: `traffic_table`, the number of the location table, `traffic_country` and `traffic_extended_country`, `traffic_service`, `traffic_provider`, `traffic_scope`, a list of `international`, `national`, `regional`, `urban`, `traffic_all_frequencies`, `traffic_gap`, `traffic_encrypted` and `traffic_encryption_identifier`; what the station has not told is `null`, a provider `""`, a scope `[]`. With an encrypted service `traffic_table` is the table before encryption, `null` until it is told |
| `sdr/rx/ch<n>/sca<k>`, `sdr/tx/ch<n>/sca<k>` | a subcarrier; its settings are the same ones on both sides |
| `sdr/tx/ch<n>/rds` | RDS sent: PI, name, text, programme type, flags, country, clock, enhanced radio text (`ert`; sent instead of `text`, which goes on when `ert` is empty), alternative frequencies (`af`), programme item (`item`), and a longer text that runs through the name (`run_text`, `run_mode`, `run_repeat`; `ps_now` is what is sent); `marked_text` sends a radio text and marks title, artist or other parts of it (RadioText Plus), with `enhanced` in the enhanced radio text, a new `text` or `ert` has no marks; other networks (EON): `network` tells of one with name, type, frequencies and linkage, `network_ta` starts and ends its traffic announcement, `network_remove`; `networks` lists them, more than can be told in two minutes (`networks_round`) are refused, as is an `ert` that leaves them no time; the text is UTF-8, characters that RDS does not have are refused |
| `sdr/tx/ch<n>/modulation` | what limits the modulation: samples held down by the limiter, its least gain, samples cut by the clipper and in the multiplex; stream `mpx` (FM): what the modulator gets, in Hz |
| `sdr/tx/ch<n>/test` | `signal`: a test signal in place of the audio while the transmitter is on, `tone` or `cycle` (the signal of `--tx-test-signal`, only with `keying.always`); `off`: the audio again, if the station has any |
| `sdr/tx/ch<n>/keying` | when the transmitter is on; `key`, `unkey`, `play`, `schedule`, `clear` |

    osmo-ctl osmoradio set sdr/rx/ch0/receiver.stereo mono
    osmo-ctl osmoradio do sdr/tx/ch0/keying.play file=/home/me/message.wav
    osmo-ctl osmoradio do sdr/tx/ch0/rds.network pi=5678 name=Next pty=3 tp=true af=98.5,101.2
    osmo-ctl osmoradio do sdr/tx/ch0/rds.network_ta pi=5678

The networks and pagers show their channels, `nmt/ch0` for the first one of `nmt`:

| component | what |
|---|---|
| `<network>/ch<n>/squelch` | A-, B-Netz, IMTS, Jolly and MPT 1327 with `--squelch`: a fixed `threshold` or `auto`, which measures the noise anew when it is switched on (nobody may transmit in that half second) and leaves the threshold where it is when it is switched off; level, threshold in use, open, lost |
| `<network>/ch<n>/signal` | what the protocol's receiver measures, as the display of key `m` shows it: level and quality of the last frame, of the supervisory tone; averages and peaks are those of the last second of the clock, which is more or less than a second of samples when files run faster or slower. Level, offset and deviation of the radio signal are at `sdr/rx/ch<n>` |
| `sdr/rx.iq` | a stream (see Protocol): the samples of the device, I and Q, 1 is full scale; for a program on an SDR backend it is at the backend |
| `sdr/rx.spectrum` | a stream: 10 frames per second with 1024 levels in dBFS; level k belongs to `sdr/rx.centre` + (k - 512) x rate / 1024, with the rate of `sdr/rx.iq`. 0 is a carrier at full scale, one between two of the frequencies shows up to 1.4 dB less. A frame is the mean of up to 16 transforms spread over its time. As `sdr/rx.iq` it is at the backend |
| `sdr/rx/ch<n>.iq` | a stream: the samples of a channel before they are demodulated, I and Q, 1 is full scale; for `osmoradio` those of the station |
| `sdr/rx/ch<n>/receiver.mpx`, `sdr/rx/ch<n>/receiver.audio` | streams of `osmoradio`: what the discriminator gives in Hz (FM), and the received audio with one or two channels, 1 is full scale |
| `<network>/ch<n>.wave` | a stream (see Protocol): the received signal as the decoder of the channel gets it, demodulated, after gain and de-emphasis; 1 is the deviation of speech level |
| `<network>/ch<n>.sent` | a stream: what modulates the transmitter of the channel, in Hz with FM, also while the carrier is off |
| `<network>/ch<n>` | channel number, type (`CC`, `TC`, ...) and state in the words of the status display (all of them are the `choices` in `list`, without MPT 1327), the phones or pagers that are served or wait on it (`subscribers`, a list of the first 32, each with `number` and `state`; `subscriber_count`: all of them), frequencies, its channels on the SDR (`iq_tx` and `iq_rx`, the paths of the components `sdr/tx/ch<k>` and `sdr/rx/ch<k>`; `null` without one, with a sound card). A subscriber is told a new state and new phones at once, not at its `every`; `ermes`, `golay` and `mobitex` show no state |
| `config` | the config file, how many settings were changed since the start and not saved (`changed`) and which (`unsaved`); `save`, `revert` |
| `program` | every program: `root`, the path of its own components (`nmt`, empty for a tool); `kind`: `network`, `pager`, `radio`, `backend` or `tool`; `started_at`, seconds since 1970. Event `exit` with the exit `code` when the program ends, before the connections are closed |
| `sdr.tx_broken` | an event: the device takes no more samples to send, the program ends with the exit `code` that follows in `program.exit` |
| `<network>/calls` | not with pagers: calls at present, made, received and answered since the start, cause of the last end; events `ended` with numbers, `channel` and `channel_path`, `started_at`, `answered_at`, `duration` (seconds from the answer to the end, not known: never answered) and cause, and `digit` for each DTMF digit a phone sends in a call (AMPS, NMT) |
| `<network>/calls/<n>` | a call: state, direction, numbers, radio channel (`channel` its name, `channel_path` its component `<network>/ch<n>`), codec, hold, the moments `started_at` and `answered_at` (not known: not yet); `release` ends it on both sides, `cause` is the one of ITU-T Q.850 (16 without it). A subscriber gets `added` when the call is set up, each change of its state at once, and at its end the event `ended` of `<network>/calls`, then `removed`; also for a call that ends at once. Channel, codec and hold are looked at once per `every` |
| `<network>/calls/<n>.from_phone`, `<network>/calls/<n>.to_phone` | streams: the audio of a call, 8000 per second, 1 is full scale: what the phone says, and what comes from the other side, also while the phone has it on hold. Without what the network adds for the phone: digits and the tone of a waiting call. There are samples only while the speech path is open |
| `<network>/calls/echo`, `<network>/calls/<n>/echo` | AMPS, TACS, JTACS and NMT: the echo suppressor: settings for calls to come, and of one call while it goes on: `on`, `threshold`, `attenuation`, `hangover`, `double_talk`, `auto_delay`, `delay`; with a call the levels of both sides, gain, the delay measured, how much was suppressed |
| `phone.call` | `osmo-phone`: dial `to`, with `from` as the caller if it is given; the result `call` is its number in the list. Refused with `EBUSY` when there are 8 calls |
| `phone/calls` | `osmo-phone`: calls at present, from and to phones and answered since the start, cause of the last end; event `ended` with numbers, `started_at`, `answered_at`, `duration` and cause, as with a network |
| `phone/calls/<n>` | `osmo-phone`: a call: state (`setup`, `alerting`, `active`, `disconnect`), direction, `caller`, `called`, `started_at`, `answered_at` (not known: not yet), `microphone_dropped` and `microphone_filled` (samples, see below); `answer` for a call that rings here, `release` with `cause` (16 without it) ends or refuses it |
| `phone/calls/<n>.received` | a stream of `osmo-phone`: what the other side says, and the tones of the network, 8000 per second, 1 is full scale |
| `phone/calls/<n>.microphone` | a stream to `osmo-phone`: what the other side hears, 8000 per second, 1 is full scale; one client at a time |
| `sound` | `osmo-sound`: `output` and `input`, the devices for a sound that names none; `play` a stream of a program (`program`, `stream`, `output`, `level`), `send` the sound of an input to a stream of a program (`program`, `stream`, `input`, `level`), the result `sound` is its number; `scan` looks for the devices again; event `ended` with the number, program, stream and why |
| `sound/out/<id>`, `sound/in/<id>` | `osmo-sound`: an output, an input: `level`, `mute`, `rate`; its name, state (`closed`, `opening`, `running`, `failed` with `why`), how many sounds, rate and channels of the device, highest level, samples above or at full scale (`clipped`), times that it was not served in time (`late`) |
| `sound/plays/<n>`, `sound/sends/<n>` | `osmo-sound`: a sound that is played, one that is sent to a program: `level`, `mute`; program, stream, device, state, rate, highest level, delay, `clock_ppm`, gaps, samples cut and lost; `stop` |
| `<pager>.page` | `ermes`, `flex` (program `flexpager`), `golay`, `pocsag`: send a message, the result `msg` is its number in the queue |
| `<pager>.check` | `flex`, `golay`, `pocsag`: the arguments of `page`, but nothing is queued or sent. The result tells whether `page` would take them (`ok`, else the `reason`) and what would be sent: address, type, codepage, length and the codes of the text. It does not look at the queue, which can still be full; `flex` does not check a temporary group (`status` is `unsupported`) |
| `<pager>.received` | the same programs: an event for each message the receiver decodes, with the pager (`to`), type, text, `whole` or only a `part`, codewords corrected and lost, details as in the log |
| `sdr/rx/ch<n>/rds.received` | an event for each RDS paging message a station's receiver gets, with the pager (`to`), the text in UTF-8 |
| `sdr/rx/ch<n>/rds.traffic_received` | an event for each new traffic message (RDS-TMC, ALERT-C) a station's receiver gets; repetitions are not told, a message that has not come for 15 minutes is new again, and one of which more groups arrive later comes again with them. `event` and `location` are the codes of ISO 14819-2 and -3, `table` and `country` tell the location table of the codes (`null`: not told), `direction` is `positive` or `negative`, `extent` 0 .. 31 steps, `diversion`, `duration` the code 0 .. 7 (`null`: none was sent). `contents` is the list of the optional contents in the order sent, each with `type` (`duration`, `control`, `length`, `speed_limit`, `quantifier`, `supplementary`, `start_time`, `stop_time`, `event`, `diversion`, `destination`, `precise_location`, `cross_linkage`, `separator`, `telephone`, `other`), `code`, the number as sent, and `text`, its meaning, the number of a telephone service, or `null` where a table is needed for it. Quantifiers, supplementary information and a duration belong to the event before them. `start_time` and `stop_time` are codes of ISO 14819-1: 0 .. 95 quarters of an hour of the day, 96 .. 200 hours from the next midnight, 201 .. 231 day of the month, 232 .. 255 half months. With `encrypted` all location codes of the message are encrypted and cannot be used; the rest of it can. With `complete` false the last groups are missing. Event 2047 cancels the messages for its location, 65535 for all locations |
| `sdr/tx/ch<n>/rds.page`, `sdr/tx/ch<n>/rds/queue` | `osmoradio --rds-paging`: the same for the RDS paging of a station. A call does not turn the transmitter on: while the carrier is off (no `--tx-always`, no batch) calls stay in the queue with the state `waiting_for_carrier` and can be cancelled; one that was cut by the end of a batch is sent again from its start |
| `<pager>/queue`, `<pager>/queue/<n>` | how many messages wait (`waiting`), were given (`taken`) and cancelled, and the transmissions since the start (`sent_count`); each one with its pager (`to`), its `text` in UTF-8 as it was given (POCSAG and FLEX: with the characters in place of names like `<LF>`, and only up to a NUL), state (`waiting`, `sending`, with RDS paging also `waiting_for_carrier`), transmissions, `queued_at`, the moment it was given, and `due_at`, the moment it may be sent (not known: at once; a moment that has passed stays until the next transmission); `cancel`; event `sent` after each transmission. A subscriber gets `added` when a message is taken, its count and state right after each transmission, and `removed` when it goes; a message that is sent at once still gives `added`, `sent`, `removed`. FLEX and ERMES send by frames and by the time of the network: there `due`, seconds until the message may be sent, takes the place of `due_at`; it counts and is marked `ticks` |
| `nmt.move`, `nmt.power` | the call of a phone goes on on another traffic channel (`channel`, 0: any free one); output power of a phone in a call (`level` 0 .. 3) |
| `nmt/sms`, `nmt/sms/queue/<n>` | `send`: a short message to a phone. It waits in the queue until the phone has taken it: tried every `interval` seconds (60), after a call of the phone or when the phone has memory again, for `keep` seconds (a day); 0: one try. How many were taken by phones (`confirmed_count`), refused (`failed_count`), given up (`expired_count`) and received from phones (`received_count`); the last message from a phone; `cancel`; events `received`, `confirmed` (a phone has taken a message), `failed`, `expired` |
| `nmt/mwi` | `set`: message waiting indicators of a phone (`sms`, `voice`, `fax`, `email`, `data`), at once or in its call; how many were confirmed and not answered (`confirmed_count`, `failed_count`); events `confirmed`, `failed`. The network can only set them, the phone resets them |
| `amps.<order>` | also `tacs`, `jtacs`: an order to a phone (`to`, 10 digits): `alert`, `abbreviated_alert`, `stop_alert`, `release`, `reorder`, `intercept`, `audit`, `power`, `handoff`, `retry`, `rescan`, `flash` (a text), `called_address`, `maintenance`, `silent_page`, `serial_number`, `capability`, `parameter_update`, `local`. One that the phone does not take in its present state is refused, with the state it needs; events `confirmed` with the phone's answer, `failed`, both with the phone the order went to (`to`) |
| `amps/mwi` | `set`: how many messages wait for a phone (`count` 0 .. 31, 0: none) |
| `amps/overhead` | what the control channels tell all phones, from the next overhead train on: access overload classes, tries of an access, new access channel, SDCC, BSCAP, BSPC |
| `amps/test` | orders to try phones with, not in TIA/EIA-553-A or not for service |
| `mobitex.received` | an event for each frame received: base, type, MAN of sender and addressee, contents as in the log |
| `dcf77/time` | with the receiver on: the last time received and its age, minutes received and with errors; event `received` once a minute |
| `dcf77/signal` | with the receiver on: level of the input and of the carrier, quality, the second that is received; stream `wave`: what the decoder gets |
| `<network>/subscribers` | networks whose phones tell their number (AMPS and TACS, B-Netz, C-Netz, IMTS, MPT 1327, NMT, Radiocom 2000, RTMS): how many are known and registered, the file; `forget_all`; the events `heard` (a phone registered, deregistered, called or answered: `number`, `state`, `how`, `channel`) and `gone` (it no longer answers) |
| `<network>/subscribers/<number>` | a phone that was heard: `registered`, `deregistered` (switched off), `seen` (it only called or answered), `gone` (C-Netz: no longer answers); other identities by name (`ids`: `{"esn":"...","scm":"..."}`), radio channel (`channel` its name, `channel_path` its component), the moments `first_at` and `last_at` it was heard, its call; `name` and `note`, given with `describe` {`name`, `note`} (one that is left out becomes empty) and kept in the file; `forget`. A subscriber gets `added` for a phone that is heard for the first time and what has changed each time it is heard again, at once |

    osmo-ctl nmt watch nmt
    osmo-ctl pocsag do pocsag.page to=1234567B text="Call the office" repeat=1 interval=60
    osmo-ctl nmt do nmt/calls/3.release cause=31
    osmo-ctl nmt do nmt/mwi.set to=5123456 voice=true
    osmo-ctl amps do amps.power to=5551234567 level=3
    osmo-ctl amps set amps/overhead max_busy=3 sdcc1=1
    osmo-ctl nmt do nmt/sms.send to=5123456 from=767 text="Call the office"

The arguments of `page`: `to` (the pager), `type` and `text` (UTF-8; a character also by its code as
`<0xNN>`, with POCSAG also by its name as `<LF>`); what else a system has shows
`osmo-ctl <pager> list <pager>`. An argument that is marked `required` there must be given, in the form of
its `pattern` (an extended regular expression for the whole text) if it has one; without it an action is
refused with `EINVAL`. `result` lists the members of an action's result, for a message `msg`, its number in
the queue. `priority` has the same words in every system: `default`, `low`, `normal` and `high`; only ERMES
has all of them, with the others `default` and `low` are `normal`. POCSAG and RDS paging know no priority on the
air: a message with `high` goes to the top of the queue, behind those with `high` that wait already. The
speed, polarity and frames of POCSAG and the windows of RDS battery saving stay as they are, only the first
transmission of an RDS call is moved forward:
- POCSAG: `charset`, `repeat` (transmissions after the first one), `interval` and `delay` in seconds,
  `priority`, `polarity`, `speed`. A message without priority also waits while it would still be on the air in the
  frame of one with `high`
- Golay: `priority`, `polarity`
- FLEX: several capcodes in `to` are a temporary group; `charset`, `priority`, `polarity`, `speed`, `phase`,
  with `--network` also `repeat`, `interval`, `delay`; the options of the types (hex, secure, numbered, short,
  instruction). Also the actions `flex.sysmsg` (system message), `flex.ers` (pagers synchronize again) and
  `flex.network_change`: other values of `collapse`, `transmissions`, `td_collapse` and `speed` while the
  network is on air (`--network`); a value that is not given, or -1 or `unchanged`, stays. The messages that
  are under way are completed, then frames without messages follow for one repeat unit of the old values
  (the number of transmissions times the collapse cycle), then the new values are sent. Messages given
  meanwhile wait, a temporary group is refused. The result `idle_frames` is the number of those frames, the
  event `flex.network_changed` tells when the new values are on air. One change at a time
- RDS paging: `repeat`, `interval`, `priority`, `tonetype`; `ni`, `cc` and `opc` for an international message. The types
  `vnum` and `functions` and `ni=1` are enhanced paging, which not every pager has. `charset` of an alpha
  text: `standard` (table E.1 of EN 50067) or `pager`, the table read from the display of a pager: only the
  characters it shows, and `$` is code 0x24, which the standard table has as `¤`
- ERMES: `charset`, `priority`, `repeat`, `interval`, `delay`, `at` and the other options of a FIFO line

A message that cannot be sent is refused with the reason; one that is being sent cannot be cancelled.
The FIFO (`--fifo`) takes the same way.

`flex/queue` has the setting `size` (option `--queue-size`, 32 to 262144, default 32768): the messages
that may wait in the queue of each polarity. A message beyond that is refused with "the queue is
full". A smaller value takes nothing out of the queue: new messages are refused until it is shorter.
A message that is longer than a frame waits whole until all its parts fit.

The command FIFOs are by default in the directory of the sockets, made with mode 0600, so that
only the user can write to them, as with the socket: `pocsag_msg_send`, `flex_msg_send`,
`golay_msg_send`, `ermes_msg_send`, `nmt_sms_deliver`, `nmt_cmd`, `mpt1327_cmd`, `amps_control` and
`rds_paging_send` in `$XDG_RUNTIME_DIR/osmocom/`. A path given with the option of the FIFO is
used as it is, and that FIFO gets the mode that the mask of the process leaves of 0666.
A FIFO that another program reads stays with it: the program started later says so and runs without one, unless
it gets another path. A FIFO that nobody reads is replaced. A path with a file that is no FIFO is refused.

A call between two phones of the network (`-x`) is two calls, one for each phone.

The phones are kept over a restart in `~/.osmocom/analog/<network>.subscribers` (`--subscribers`),
until `forget`; `heard` is false for one that is only known from the file. The list is
not used to decide about calls. A second process of the same network needs a file of its own,
without one it keeps its phones only while it runs.

`list` tells how a setting applies: `live` (while running), `reinit` (with a short gap) or `restart`
(only by the command line at the start; a `set` is refused with `ENOTSUP`). Of the
SDR the settings in the table above are `live`, the others `restart`; those of the stations are
`live` or `reinit`.

## The operator's telephone

`osmo-phone` is a telephone on the Osmo-CC socket of a network. It has no sound card and no keyboard:
it dials phones and answers their calls over its control socket.

    osmo-ctl osmo-phone do phone.call to=5550101 from=100
    osmo-ctl osmo-phone watch phone/calls
    osmo-ctl osmo-phone do phone/calls/1.answer
    osmo-ctl osmo-phone do phone/calls/1.release cause=17
    osmo-ctl osmo-phone stream phone/calls/1.received 10 >sound.f32
    osmo-ctl osmo-phone send phone/calls/1.microphone sound.f32

The network must offer its calls on Osmo-CC: `--headless` or `-o`. A program takes the first free port from
4200 on, and looks for the other one at 4201 if it has 4200 itself, else at 4200. So when a network and
`osmo-phone` are the only Osmo-CC programs of the computer, they find each other without options, whichever
starts first:

    nmt ... --headless -t 0
    osmo-phone

With more Osmo-CC programs both get their ports, and each names the other one's:

    nmt ... --headless -t 0 --cc "local 127.0.0.1:4210" --cc "remote 127.0.0.1:4211"
    osmo-phone --cc "local 127.0.0.1:4211" --cc "remote 127.0.0.1:4210"

Without a network behind the socket a call ends at once with cause 41.

- `-t` of the network decides what the states mean. With `-t 0` it tells when the phone rings (`alerting`) and
  when it answers (`active`), and a call that fails is in `disconnect` while the network plays the tone. With
  `-t 1`, the default, the network answers every call at once and plays the tones: the call is `active` and
  has its `answered_at` before the phone rings.
- `disconnect`: the other side has ended the call and a tone or an announcement can still be heard. The
  call ends when no packet of sound has come for 2 s, or with `release`. Its cause is that of the disconnect.
- A call from a phone rings until it is answered, refused or given up; nothing answers it by itself.
- There are 8 calls at most. A client can hold 8 streams, so both directions of 4 calls. A further call from a phone is refused
  with cause 17 (busy).
- The other side gets silence as long as no client sends to `microphone`. What comes before the answer is not
  sent later.
- `osmo-phone` sends a packet of 20 ms by its own clock and keeps some samples of the client in between. The sound
  begins when 60 ms are there: two parts of 20 ms from the client and one packet. With more than 120 ms the oldest
  samples go until 60 ms are left; `microphone_dropped` counts them. When nothing is left, silence is sent until
  60 ms are there again; `microphone_filled` counts it, also at the end of a sound while the client keeps the
  stream. A client whose clock is 1 percent fast or slow has 80 samples dropped or filled in a second.
- `received` has the time of the sender: silence stands for packets that were lost. PCMA, PCMU and L16 are
  understood.

## The sound devices

`osmo-sound` plays streams of the other programs on the sound devices of the computer: the calls of
`osmo-phone` and of a network, the receivers of `osmoradio`. It sends the sound of a microphone to a call of
`osmo-phone`. It is built with ALSA.

    osmo-sound
    osmo-ctl osmo-sound get sound/out
    osmo-ctl osmo-sound do sound.play program=osmo-phone stream=phone/calls/1.received
    osmo-ctl osmo-sound do sound.play program=osmoradio stream=sdr/rx/ch0/receiver.audio level=-6
    osmo-ctl osmo-sound set sound/plays/1.level -10
    osmo-ctl osmo-sound do sound.send program=osmo-phone stream=phone/calls/1.microphone
    osmo-ctl osmo-sound do sound/plays/1.stop

- The output and the input `default` are what ALSA has as its default, with a sound server those chosen there. The
  others are the devices themselves; one that another program uses is `failed` with the reason and tried again
  every second. `--device <ALSA device>` adds one that is not found by itself.
- A device is open only while a sound is played there or taken from it, a microphone only after `send`. There are
  16 sounds at most.
- Several sounds on an output are added. What is above full scale then is cut off and counted in `clipped`.
- The sample rates are converted. The clocks of a program and of a device are never equal: the sound is converted
  by the difference too (`clock_ppm`, 1000 ppm at most), so that nothing is lost or missing after hours.
- The delay of a sound that is played is about 60 ms in `osmo-sound` and 50 ms in the device, of one that is sent
  about 30 ms.
- A sound that has gaps goes on by itself. It ends with the stream, for example with its call, or with `stop`.
- `config.save` keeps the devices chosen, their levels and rates, not the sounds.

## Keeping changes

A change lasts until the program ends. `osmo-ctl <program> do config.save` writes the settings
that are not as they were at the start, whatever has changed them, into the config file of the
program (`config.file`), as the command line option with the same value. All other lines of the file stay as they are; a line of
the same option is replaced. Names on the socket have no dash: `dcs_sense` of `subaudible` and `tx_dev`, `tx_ch`, `tx_file`,
`rx_dev`, `rx_ch`, `rx_file` of a subcarrier are `dcs-sense`, `tx-dev` ... in the lists of the command line and of the file.
The values of an `enum` are single words as well (`disk_full`, `not_synchronised`, `waiting_for_carrier`). The answer lists what is `saved` and what is `not_saved`, with the
reason.

- Saved are gain, bandwidth, antenna and ppm of `sdr/rx` and `sdr/tx`, `sdr/rpitx`, the trim of
  `sdr/clock/drift`, `<network>/overhead` of AMPS, TACS and JTACS, `<network>/calls/echo`
  (`auto_delay` only when it is switched off), and with one channel its `squelch`
  (`squelch auto` or the threshold; 0 dB is written as -0.01, as 0 means auto there). Of a station of
  osmoradio also `squelch`, `subaudible`, `record`, `keying`, `receiver` except `mono`,
  `rds` of the transmitter (`--rds-set <name>=<value>`, `--pi`, `--rds-ecc`) and the subcarriers
  `sdr/rx/ch<n>/sca<k>` and `sdr/tx/ch<n>/sca<k>` (`--sca-set <k>.<name>=<value>`; both directions are one
  subcarrier and one line).
- osmoradio with several stations writes each setting as a line of its station:
  `station <number> <option> [<value>]`, the number counts the `-f` from 1 (`sdr/rx/ch1` is station 2).
  The next start reads such a line for that station only, after the lines for all stations and the
  options before the first `-f`, and before the options after the station's `-f`. With one station the
  lines are written without `station`, unless the file already has a line of station 1 for the option:
  that line is replaced. Lines of a station that is not started are not used (a notice). The frequency
  of one of several stations is its `-f` and is not saved.
- Not saved, as they have no option: `sdr/rx/record.file` and `sdr/tx/record.file`, `receiver.mono`,
  `test.signal`. They are listed in `not_saved`.
- The command line is read after the file. `command_line_wins` is true for an option that was
  also on the command line: with the same command line the next start uses that value. For a line of a
  station these are the options after its `-f`.
- `config.save` is refused with `--no-config`. osmoconvert reads no config file and has no `config`.

`config.unsaved` lists the settings that `config.save` would write, each with its address (`setting`), the value it had
at the start or when it was saved (`saved`) and the one in use (`value`). `config.revert` gives them the saved values
again, also with `--no-config`: all of them, one (`setting=sdr/rx.gain`) or those of a component and all below it
(`setting=sdr/rx`). The settings of one component change together. The answer lists what is `reverted`, and what is
`not_reverted` with the reason. The config file is not read again and not written.

## Protocol

Requests and answers are lines of UTF-8 that end with a line feed. A request has an `op`; an `id`,
if given, comes back in the answer.

    {"id":1,"op":"get","addr":"sdr/rx.rate"}
    {"id":1,"ok":true,"value":250000}

    {"id":2,"op":"set","addr":"sdr/rx.rate","value":500000}
    {"id":2,"ok":false,"error":"ENOTSUP","reason":"rate: only at the start of the program"}

| `op` | members | answer |
|---|---|---|
| `hello` | over TCP `secret` | `program`, `version`, `protocol`, `pid`; `root` and `kind` as in the component `program`; `has`: which of the shared tables the program has directly below its root, of `channels`, `calls`, `subscribers`, `queue`; `limits`: the most `clients`, `streams` of one client, `values` in a request, bytes of a request `line` and of `output` that a client has not read, and the most rows shown of `calls`, `messages`, `subscribers` where the program has them; `components` |
| `list` | `addr` (optional) | `components`: settings, status, actions and events with type, unit, range, help. A row of a table has a `kind`: `channel`, `call`, `subscriber`, `message`, `client`, `airtime`, `iq_channel` (`sdr/rx/ch<n>`, `sdr/tx/ch<n>`), also `program` and `config`. `owner` is `backend` where the settings are those of the SDR backend and are passed on to it |
| `get` | `addr` (optional) | `value` of one, or `values` by address |
| `set` | `addr` and `value`; or the `addr` of a component and `values` by name | the value now in use, `applied`: `live` or `reinit`, or `unchanged` when the values were in use already; `notice` if it was limited |
| `do` | `addr`, `args` by name | `result`, if the action has one |
| `subscribe` | `addr` of a path or of one value, `every` (seconds, 0.05 or more, default 0.1) | `every`, `covers`: the components that it covers now; then events, see below |
| `unsubscribe` | `addr` as subscribed | |
| `history` | `addr` (optional) of a path or of one event, `after` (optional): the number of an event | `events`: what has happened, see below |
| `stream` | `addr` of a stream | `stream`: format, channels, rate, unit, frames of the ring; with a descriptor, see below |
| `unstream` | `addr` of a stream | |

Several `values` in one `set` are one change: all are applied, or none. A value that is not known is
`null`. Errors have the name of a system error (`EINVAL`, `ERANGE`, `ENOENT`, `EBUSY`, `ENOTSUP`
...) and a `reason` for people. A line that is no JSON object is answered with `EINVAL`, one with
more than 512 values or more than 8 levels with `E2BIG`; nothing of such a line was read, so the
answer has no `id`. Answers come in the order of the requests. Events that a `set` or a `do`
causes come to the client that asked after the answer of that request.

A client may close its sending side after its requests, as a shell pipe into the socket does: all
of them are answered, then the program closes the connection. Half a request at the end is
dropped. The client has 5 s to take these last answers.

When the program closes a connection for a reason of its own, its last line says why. The line
has no `seq` and no time, and there is no answer to it:

    {"event":"closing","reason":"too many clients"}

| `reason` | |
|---|---|
| `too many clients` | 16 are connected, this one is refused |
| `idle` | the connection has sent no request in its first 30 s. One that has sent a request may stay silent as long as it likes |
| `output not read` | more than 4 MB of answers and events wait for the client. The line that is being sent is completed, the later ones are dropped; the client has 5 s to take the rest |
| `program ends` | the program ends. What waits for the clients is sent first, for at most 0.2 s for all of them together. A client that has subscribed to `program` gets the event `program.exit` with the exit code before this line |

A connection that has become a stream over TCP has only chunks and gets no such line.

    {"id":3,"op":"subscribe","addr":"sdr/rx","every":1}
    {"id":3,"ok":true,"every":1,"covers":1}

A path covers the component there and all below it. A path where no component is now is accepted
with `covers` 0: components may come there later, calls and queued messages do. The address of one
value (`sdr/rx.overflows`) gives only that value. An address with a name that is no setting and no
status of its component is refused with `ENOENT`.

The subscriptions of one connection may cover the same values: a change is told once to the
connection, and where two cover a component the shorter `every` counts. Each `subscribe` has its
whole snapshot; changes that the earlier subscriptions still had to tell come before its answer.

After `subscribe` every value comes as an event `snapshot`, then `synced`, then `changed` for each
value that has changed, at most once per `every`. Events have a number `seq` that counts up for the
connection, and the time `t` when the line was written: seconds since 1970 (UTC) as a number, to the
ms. `osmo-ctl watch` shows it as local date and time, with `-j` as it came:

    {"event":"changed","addr":"sdr/rx.overflows","seq":80,"t":1798078203.12,"value":1}

A status of the type `list` is a JSON list, of numbers, of strings or of objects with the same
members each; one of the type `json` is an object with the members that are known. A member without a
value is `null`.

A moment is a value of the type `time`: seconds since 1970 (UTC) as a number, with a fraction where
the program knows it, `null` when it is not known. A value that counts time, the position in a file
or the length of a recording, is marked `ticks` in `list`: `get`, the snapshot and `added` have it,
`changed` never comes for it, also not for a subscription to this one value. A client that shows it
asks with `get`. Marked are: `position` and `time` of an IQ file, `seconds` of a recording, `span` of
`sdr/clock/drift`, `since`, `left` and `next` of `keying`, `length` of a message that is recorded, `held` of
the air time of the backend, `due` of a FLEX or ERMES message.

A component that is offered after `synced`, a queued message or a call, comes as one event `added`
with all its values by name, at most 5 ms after the program has offered it. `removed` names a
component that is gone, at the moment it goes; changes of it that were not told yet come before.
A component that goes right after it came still has both lines. A subscription to one value has no
`added`, its value comes as `changed`.

    {"event":"added","addr":"pocsag/queue/1","seq":41,"t":1798078203.5,"kind":"message","values":{"to":"1234567B","type":"alpha","text":"Call the office","state":"waiting","sent":0,"repeat":1,"due_at":null,"queued_at":1798078203.5}}
    {"event":"removed","addr":"pocsag/queue/1","seq":44,"t":1798078204.9}

What happens at one moment, a message received, is told once, at once, as `happened`; `list` shows the
`events` of a component:

    {"event":"happened","addr":"nmt/sms.received","seq":81,"t":1798078204.31,"number":12,"values":{"from":"5123456","to":"555","text":"Hello"}}

`number` counts the events of the program from 1, the same for every client. The program keeps the last
100 events of each address, 1 MB of all, for clients that come later. `history` gives them, the oldest first,
with `after` only those with a higher number. A client that wants all subscribes first and asks then: an
event that comes both ways has the same number.

    {"id":4,"op":"history","addr":"nmt/sms","after":10}
    {"id":4,"ok":true,"events":[{"addr":"nmt/sms.received","number":12,"t":1798078204.31,"values":{"from":"5123456","to":"555","text":"Hello"}}]}

### Streams

A stream goes from the program to its clients, or from one client to the program. The second kind has
`"direction":"to_program"` in `list` and in the answer to `stream`, and is described at the end of this section.

Samples do not go through the socket: a program writes them into shared memory, and any number of
clients read it there. `list` shows the `streams` of a component with channels, rate and unit. The
answer to `stream` carries a file descriptor (`SCM_RIGHTS`) with its first byte, so a client that
uses streams reads the socket with `recvmsg()`. The descriptor can only be read. It is a header of
4096 bytes and a ring of frames; a frame has one `float` per channel. `src/libcontrol/stream.h` has
the header and the functions to read it.

The header has two counts: `written` frames are complete, `begun` includes those being written at
this moment. Frame n is at place n modulo the size of the ring, and its time is n divided by the
rate. The program never waits for a reader. One that is late by more than the ring (a second, but at
most 16 MiB) loses the oldest frames; it sees that, and how many, from the counts: after copying,
frames older than `begun` less the size of the ring are no longer valid.

The program does nothing for a stream that nobody holds. A client holds it until `unstream` or until
it disconnects; the event `stream_ended` tells it that the component is gone. A client may hold 8 streams.

Over TCP the samples follow the answer. A stream takes a connection of its own there (it begins with
`hello` and the secret like every TCP connection): from the answer
on it has only chunks and takes no more requests; the client closes it when it has enough. A chunk
begins with 16 bytes: the number of its first frame (64 bits), its frames (32 bits)
and the bytes that follow (32 bits); then come the frames. All have the byte order of the computer the program
runs on, little endian on PCs and the Raspberry Pi. A client that is too slow finds a number
that is higher than expected, the frames between are lost. The program closes the connection when the
component is gone. Each stream counts as one of the 16 clients.

A stream to the program is asked for with `stream` as well, and it ends in the same ways. Only one client can hold it,
any further request is refused with `EBUSY`. The samples are float, 1 is full scale; the program limits them to
-1..1 and takes a value that is no number, or infinite, as 0.

- The descriptor can be written here: the client maps the memory and writes the ring and the two counts, as the
  program does for its own streams; `stream_writer_attach()` and `stream_write()` do it. The size of the memory
  cannot be changed. The program reads only the counts and the frames, never the size or the format.
- Over TCP the client sends chunks after the answer: the head of 16 bytes in the byte order of the program's
  computer, then the frames; `stream_chunk_make()` writes one. A chunk has 65536 bytes at most with its head. The number
  of the first frame is not used. A chunk without frames, a longer one, or one whose bytes are not those of its frames
  closes the connection.
- The client sends at the rate of the stream. The memory holds one second, how much of it is used is up to the
  program. What the program has not read when the client gives the stream back is lost, so a client
  waits 50 ms after its last samples.

Limits: 16 clients, 65536 bytes in a request, 30 s until the first request. A client that leaves more than 4 MB of answers unread
is disconnected with `closing`. `protocol` in `hello` is counted up when something is removed or changes its
meaning; new members and components can appear at any time, so a client ignores what it does not
know. It is 2 since the moments: the type `time` and the mark `ticks`, `queued_at` and `due_at` of a message in
place of `waiting` and `due`; the types `list` and `json`; counters named `<what>_count` where a state or an
event had the same name (`sent_count`, `confirmed_count`), `to` for the pager or phone a message goes to in place
of `address`, and single words without a dash for names and states (`dcs_sense`, `tx_dev`, `waiting_for_carrier`,
`disk_full`).
