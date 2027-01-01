# The programs in a web browser

`osmo-web` serves a few pages and carries what they ask to the control sockets of the running
programs (docs/CONTROL.md). It keeps no state of the programs and knows none of their fields: what
a page shows is what the program's `list` and `subscribe` give. It can also start and stop the
programs of this package, so that a radio is set up and put to use from the browser.

    osmo-web
    osmo-web: open http://127.0.0.1:8074/?token=<64 characters>

Open the address it prints. The first request stores the token as a cookie and leaves an address
without it.

## The pages

| Page | What it is for |
|---|---|
| Start | opened first: the three steps on one screen with the state of each - the picked radios and what uses them, their clocks and corrections, the running programs - and the next thing to do as the highlighted button. Each task is a link that opens page 3 with it chosen; one that no picked radio can do says what it needs. Nothing is set here. |
| 1 Radios | the devices that are found, and those added by hand (UHD, RTL-SDR, SoapySDR, Raspberry Pi GPIO, IQ file), each as a card: name, arguments, sample rate, clock correction, and gain and antenna for each direction, as the programs take them. An empty field leaves the choice to the device and the program. "Read parameters" opens the radio for a moment; after it a gain is a number within the radio's range and an antenna one of its list. See "The settings of a radio". "Run a radio" starts one (`osmo-sdr-backend`), or two, one for each direction, so that several programs can use it; the running ones are listed with their centres, the programs on them, "Programs may tune it" (`client.tune`) and Stop. While a radio is in use, a changed gain, antenna or typed ppm goes to the program that has it open at once, and a value that it refuses gives way to the one before; the rest is for the next start. "Read parameters" and a calibration need a radio that is stopped. |
| 2 Check | the radio of a running program: spectrum, levels, counters, clock, DC; settings and actions of the `sdr` components; clock calibration with `recalibrate`: while it measures, the band, the carriers so far and "Stop measuring", which ends it with what it has; its result as a table (clock error in ppm, towers used, stored or not, each carrier measured). |
| 3 Use | what runs, chosen by task: listen (FM broadcast radio with RDS, pager messages) or run (FM broadcast transmitter with RDS, a pager network, Eurosignal, a telephone network of NMT, AMPS, TACS, JTACS, C-Netz, B-Netz, A-Netz, Radiocom 2000, IMTS or RTMS, MPT 1327 trunked radio), and the running radio that it uses (`--sdr-backend` with the socket that the radio tells as `client.socket`, and its sample rate). No setting of a radio is here. The last choice, "none: the program opens a radio itself", is for a radio that one program has alone; then the radios to receive and send with are chosen from those picked. A task that listens starts its program with `--no-config`: a line `tx` in the config file would turn the transmitter on. The command that is started is shown, and in one line why it cannot be started. When the program answers, its page opens; when it ends with an error, its last lines are shown at the Start button. |
| FM radio | each station of `osmoradio`: tuning while it runs (a frequency in MHz, steps, a click into the spectrum, or a search for the next station; not with several stations; a running radio may refuse it), the spectrum of this program or of the running radio that it uses, frequency, level, signal to noise, pilot, stereo; RDS as received (name, text, PI, type, clock, traffic flags, errors), its service of traffic messages (RDS-TMC) and a table of those received, with the codes of the standard; the received audio in the browser with a level meter; receiver settings; for a sent station the RDS that is sent, changeable while it runs. The sound goes on while another page is shown, "Mute" in the header stops it; so does that of a call. |
| Pager | send a message, the queue, what was sent and received. |
| Phones | a phone network on one screen: at the left its channels with state, phones, received level and signal, and the phones that were heard; at the right the telephone, the calls with "Release" and "Listen" (both sides in the browser), and "Activity", the last 30 events, the newest first. Below are the phone that is open, the calls that are over with their cause, and the short messages. In a narrow window all of it is in one column. "Open" shows a phone: a name and a note for it (kept by the program with its list of phones), its identities, the orders to it (power, another channel, indicators, a short message, as far as the network has them) and what has happened with it. For NMT the short messages: send, the queue, received and delivered ones. "Telephone" dials phones and answers their calls, see "The telephone". |
| Sound | the sound devices of the computer on which the programs run, see "Sound at the computer" |
| Overview | all running programs, their radio, channels and counts; the programs started from the pages with their output. |
| All values | every component of a program with its settings, status and actions; one request as JSON; the events, with those from before the page was opened (the program keeps the last 100 of each kind). |

At the top of the pages FM radio, Pager, Phones, Sound and All values is the number of settings of the program that
were changed and not saved. Opened, the line lists them with the value before and the value now.
"Save the settings" writes them into the config file (`config.save`), "Undo" gives one its value
again and "Undo all" all of them (`config.revert`). A program that was started with `--no-config` can only undo.

The radios that were picked are kept by `osmo-web` in a file (`--radios-file`), so a restart of
`osmo-web` or another browser has them. The last entries of a task are kept by the browser (local
storage).

A time is carried and kept as a number of seconds since 1970 (UTC); only the page turns it into
local date and time.

### The telephone

"Start" on the page Phones starts `osmo-phone` (docs/CONTROL.md) without options, so it finds the network when
both are the only Osmo-CC programs of the computer. With more of them, start it with `--cc` options in another
way; the page shows each one that runs.

- "Call" dials the number; the caller is what the phone is told. A call from a phone rings: the header of every
  page tells it, with a link to "Answer" and "Refuse" (cause 21, call rejected).
- The sound of a call is played after "Call" and "Answer", "Stop listening" ends it.
- "Open the microphone" sends the sound of this browser to the phone, for one call at a time and only while it is
  answered. The header of every page shows that it is open and closes it. It also closes with the call, the
  program and the connection. Another client that sends already keeps it.
- Echo cancelling, noise reduction and automatic level of the browser are off. Use a headset, or the phone hears
  itself from the loudspeaker.
- A browser gives a microphone only to a page at `127.0.0.1` or `localhost` or over HTTPS. For another computer use the
  option `--tls` (see "HTTPS") or the tunnel of ssh, for a telephone or a tablet `--tls`. Listening works at any
  address.

### Sound at the computer

"Listen" and "Open the microphone" use the sound of the browser. "Play at the computer" and "Open the computer's
microphone" use the sound devices of the computer on which the programs run, which can be another one. They are at a
received station, at the calls of a network and at those of the telephone. The program `osmo-sound`
(docs/CONTROL.md, "The sound devices") does it and is started by the first of these buttons.

- Both can be used at the same time, but a call takes only one microphone: the second one is refused, and the page
  shows why.
- The head of every page shows how many sounds are played and whether the microphone is open there.
- The page Sound has the sounds of now with their level, "Mute" and "Stop", any other sound of a program on any
  device, and the outputs and inputs with level, "Mute" and sample rate. "The usual output" and "The usual input" are
  used by the buttons on the other pages. "Save the settings" keeps the settings of the devices for the next start.
- A device is open only while a sound uses it.

### The settings of a radio

A sample rate is typed in S/s, or as `480k` or `1.92M`.

What a radio can do at once is told by `osmo-sdr-list --probe`: full duplex (it receives and sends at
the same time), half duplex (one of them at a time), receives only, sends only. Without that it is
taken as full duplex. A task gets only the settings of the directions it uses:

| Radio | Options for a task |
|---|---|
| full duplex | "Use for" RX and TX: gain and antenna of the directions of the task. RX only or TX only: `--sdr-rx-only` or `--sdr-tx-only`, and the radio is offered for that direction alone. |
| half duplex | `--sdr-rx-only` or `--sdr-tx-only` by the task; one program at a time |
| two radios for a task with both directions | the options of each direction: `--sdr-rx-uhd`, `--sdr-rx-soapy` or `--sdr-rx-rtl` and `--sdr-tx-uhd`, `--sdr-tx-soapy` or `--sdr-tx-rpitx`, with `--sdr-rx-device-args`, `--sdr-rx-samplerate`, `--sdr-rx-gain`, `--sdr-rx-antenna`, `--sdr-rx-ppm` and the same with `tx`. "More options" of both radios are passed; an option for one device only (`--sdr-device-args`, `--sdr-calibration-id`) is refused by the program. |

A pager network that sends with time stamps on a full-duplex radio keeps the receiver open as the
clock, so the receive antenna stays among its options.

"TX time stamps" (`--sdr-timestamps`) is offered for UHD and SoapySDR radios that have them, the two
drivers that use the option. They need the receive stream of the same radio: with TX only and with
two radios the programs send without them, and the choice is not passed.

"Clock source" (`--sdr-clock-source`, with two radios `--sdr-rx-clock-source` and `--sdr-tx-clock-source`) is
one of those that the radio has, once its parameters are read. Left at default the device decides. A
calibration measures this clock source, or another one chosen beside it on the Check page, and is used on
that one only. The line "Clock" of the card tells the source in use, whether its reference and the GPS are
locked and the temperature: from the program that runs on the radio, else from the last reading of the
parameters. A calibration on an external source that is not locked is not stored.

"Clock correction" is one of:

- none: a measurement in the calibration store is not used (the program only names it in its output);
- stored measurement: `--sdr-calibration-apply`, the newest one that `recalibrate` has stored for this
  device on the clock source it runs on. While a program runs on the radio, the card shows the correction in use, or that the store has none. With two
  radios the option is for both, so one that is set to none gets a correction of 0.
- typed ppm: `--sdr-ppm`, with two radios `--sdr-rx-ppm` or `--sdr-tx-ppm`.

An IQ file has no such choice. A Raspberry Pi that sends on its GPIO pin measures its crystal against
the NTP time of the computer and corrects the carrier by itself; it has no stored measurement.

## Options

| Option | Meaning |
|---|---|
| `--listen <address>[:<port>]` | where browsers connect, default `127.0.0.1:8074`. Another address of the computer lets other computers in; they need the token. |
| `--token-file <file>` | the file with the token, default `$XDG_RUNTIME_DIR/osmocom/web.token`. It is made with a random token and mode 0600 if it is missing. A file that others can read is not taken. |
| `--tls` | HTTPS instead of HTTP, see "HTTPS" |
| `--tls-cert <file>`, `--tls-key <file>` | a certificate of your own for HTTPS and its key, both in PEM form, the certificate with its chain if it has one, the key without a password. They turn HTTPS on. |
| `--dir <directory>` | the directory of the control sockets, default the private one of docs/CONTROL.md |
| `--web-root <directory>` | the directory of the page files, default the installed one; if that does not exist, the directory `www` beside the `osmo-web` executable, which is where the pages are in the source tree |
| `--bin-dir <directory>` | the directory of the programs to start, default where `osmo-web` itself is. A program that is not there is looked for in its directory of the source tree (`../<directory>/<program>`), so `osmo-web` started from the built source tree needs no option. |
| `--radios-file <file>` | the file of the picked radios, default `~/.osmocom/analog/web-radios.json` beside the configuration files of the programs. It is read at the start and written with mode 0600 at each change: `{"saved_at":<seconds since 1970>,"radios":[...]}`. A file of another form is not read and not replaced. |

## Who may use it

Every request needs the token: the page files, and the WebSocket. It is taken from the cookie
`osmo_web_token`, from `Authorization: Bearer <token>`, or from `?token=<token>` in the address.
Without it the answer is 401. A WebSocket is only made for a page that came from `osmo-web` itself
(the `Origin` of the request is its own address), otherwise the answer is 403.

Who has the token can do what the user of `osmo-web` can do with the programs of this package:
change them, start them with any options, stop those that were started from the pages. The
connection is not encrypted without `--tls`. For another computer, use `--tls` or carry it through a
tunnel of ssh:

    ssh -L 8074:127.0.0.1:8074 <computer with the radio>

Limits: 16 browsers at once, a request line and headers of 8192 bytes, a message of 65536 bytes,
page files only from the one directory and without sub-directories. A connection that has not sent a
whole request after 30 seconds is closed, with `--tls` also one that has not finished the handshake
after 10 seconds. A browser that is gone without closing its connection, such as a telephone that has left
the WLAN, is given up after about 30 seconds. The page asks after 5 seconds without a message whether the
connection is alive, and connects again when no answer comes within 8 seconds.

### HTTPS

    osmo-web --tls --listen 192.168.1.10
    Open https://192.168.1.10:8074/?token=<64 characters>
    Certificate /home/<user>/.osmocom/analog/web-tls.crt, SHA-256 fingerprint 3F:0A:...

With `--tls` a telephone, a tablet or another computer can use the microphone. The port then speaks HTTPS
only (TLS 1.2 and 1.3); a request without encryption is answered with 400.

The certificate is self-signed, so the browser of each device warns once. Compare the SHA-256
fingerprint that it shows with the printed one, then accept it. The certificate and its key
(`web-tls.key`, mode 0600) are made at the first start and kept. The certificate names `localhost`, the
loopback addresses, the host name of the computer and the addresses of its interfaces at that time.

- It is valid for a little more than a year. When it is over, or does not name the one address given with
  `--listen`, the next start makes a new one for the same key and says so. Then each device has to accept it
  again.
- A key that others can read, a certificate without its key, and files of another form or of another user
  are not taken and not replaced: `osmo-web` ends with a message and exit code 2.
- To use a certificate of your own, give `--tls-cert` and `--tls-key`.

HTTPS needs GnuTLS when the package is built (`libgnutls28-dev`; `./configure --without-gnutls` leaves
it out).

## Starting and stopping programs

The pages start: `osmo-sdr-backend`, `recalibrate`, `osmoradio`, the pagers (`pocsag`, `flexpager`,
`golay`, `ermes`, `mobitex`, `eurosignal`), the networks (`nmt`, `amps`, `tacs`, `jtacs`, `cnetz`,
`bnetz`, `anetz`, `radiocom2000`, `imts`, `mpt1327`, `rtms`), `selcall`, `osmo-phone`, `osmo-sound`, and `osmo-sdr-list` for the
search of devices. No other program is started and no shell is used: the options go to the program as
they are. The page Use starts the telephone networks with `-t 0`: a call then shows when the phone rings and
when it answers, and the network plays no tones to the other side. A program runs without the console; what it
prints is kept (the last 64 KiB) and shown. At most 16 run at once. File names in options are relative to the directory where `osmo-web` was
started. Stop sends the signal to end; a program that has not ended after 3 seconds is killed.
When `osmo-web` ends, the programs it started are stopped too. A program that was started in
another way is shown and can be changed, but not stopped from the pages.

`osmo-sdr-list [--driver uhd|soapy|rtl] [--args <arguments>]` prints the devices that the drivers
find (UHD, SoapySDR and RTL-SDR, each one that the package was built with; `--driver` asks one
only) as one line of JSON, without opening one. `args` is what selects the device with that driver:

    {"devices":[{"driver":"soapy","args":"driver=rtlsdr,serial=1","values":{...},"label":"...","serial":"1","connection":"usb"}],"drivers":["uhd","soapy","rtl"]}

`connection` is `usb`, `network`, `local` (the program runs on the radio itself) or empty when the
driver does not tell. A radio that is reached by USB and by the network at once is listed twice,
once for each.

`osmo-sdr-list --probe <driver> <arguments>` opens that one device for a moment and prints its
parameters; a direction that the device has not is `null`, rates are ranges of lowest and highest
(S/s), gains are in dB. `duplex` is `full`, `half` (one direction at a time), `rx`, `tx` or `none`;
`time_stamps` tells whether the device has hardware time, `null` when that is only known while it
runs (docs/SDR-FRONTENDS.md, "Directions and time stamps"):

    {"probe":{"driver":"uhd","args":"serial=...","duplex":"rx","time_stamps":true,"rx":{"gain_min":0,"gain_max":76,"gain_step":1,"antennas":["TX/RX","RX2"],"rates":[[200000,56000000]]},"tx":null,"clock_sources":["internal","external"],"clock":{"source":"internal","reference":"locked","gps":null,"temperature":38.4}}}

`--clock-source <name>` before `--probe` sets that clock source and waits up to 3 s for its lock.
`reference` and `gps` are `locked`, `unlocked` or `null` when the device does not tell.

Exit code 0, 1 when the device cannot be opened, 2 when the driver is not built in. The Radios
page runs it on "Read parameters", keeps the result with the radio and then takes a gain
only within its range and an antenna only from the list. No program may use the radio meanwhile.

## The WebSocket

`ws://<address>/ws`, with `--tls` `wss://<address>/ws`. A text message is the name of a program, one blank, and one line of the
control socket (docs/CONTROL.md), in both directions and unchanged:

    > pocsag {"id":1,"op":"subscribe","addr":"","every":0.5}
    < pocsag {"id":1,"ok":true,"covers":14}
    < pocsag {"event":"snapshot","addr":"pocsag/queue.waiting","value":0}

The first message for a program connects to its socket; each browser connection has its own
connection to each program, so subscriptions and streams of two browsers do not meet.

The name `osmo-web` is the bridge itself:

| Request | Meaning |
|---|---|
| `{"op":"programs"}` | the names of the running programs |
| `{"op":"children"}` | the programs started from the pages: number, program, options, process, state (`running`, `stopping`, `ended`), start time, exit code or signal |
| `{"op":"start","program":"pocsag","args":["-T","-k","466.075"]}` | starts a program of the list |
| `{"op":"stop","child":1}` | stops one that was started |
| `{"op":"forget","child":1}` | drops an ended one from the list |
| `{"op":"output","child":1}` | what it has printed |
| `{"op":"radios"}` | the picked radios, when they were saved (seconds since 1970, 0: never) and the `revision` of the list |
| `{"op":"radios_save","radios":[{...}]}` | replaces the picked radios (a list of objects, kept as given) and writes the file. With `revision`, that of the list which was changed, it is refused with `ESTALE` when another browser has saved meanwhile |

and it tells without being asked: `programs` (when the list changes; a socket that nobody answers
is not listed), `children`, `radios` (at the connection and when a browser has saved them), `output` (new text of a started program), `disconnected` (the
connection to a program has ended, with the reason), `refused` (a message that was not carried).

A stream (`{"op":"stream","addr":...}`) is opened by the program as for any client; the bridge
tells its number once

    < osmo-web {"event":"stream","program":"osmoradio","addr":"sdr/rx/ch0/receiver.audio","stream":1,"channels":2,"rate":48000}

and sends the samples as binary messages every 50 ms: the number of the stream and the number of
channels as two unsigned 32-bit numbers, then the samples as 32-bit floats, all in the byte order
of the computer. A stream of up to 400000 values a second (audio, spectrum) is sent whole; of a
faster one (IQ, FM multiplex) only the first 16384 values of each interval are sent, enough for a
picture. `unstream` or the end of the connection ends it.

A stream to the program (`"direction":"to_program"` in `list` and in the event, one holder at a time) is asked for in the
same way. The browser then sends binary messages of the same form: the number of the stream, the number of
channels, the samples. The bridge passes them on as they come. A message for a stream that is not held is left
out; one of another form, for a stream from the program or in several frames closes the connection.
