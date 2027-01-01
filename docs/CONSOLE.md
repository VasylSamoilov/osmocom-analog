# The running programs in a terminal

`osmo-console` shows the programs that run, their values and events, changes their settings and runs
their actions. It uses their control sockets (docs/CONTROL.md) as `osmo-ctl` and `osmo-web` do, so
it works beside them, and it can be started and ended at any time: the programs go on running.

    osmo-console                             the programs of this user
    osmo-console tcp:127.0.0.1:4711          and one with a TCP control socket

It also starts programs, which go on running when it ends, and stops those it has started. Calls and
receivers are heard through `osmo-sound`.

| Option | Meaning |
|---|---|
| `--dir <directory>` | the directory of the control sockets, default the private one of docs/CONTROL.md |
| `--bin-dir <directory>` | the programs that are started here, default the directory of `osmo-console` |
| `--radios-file <file>` | the radios picked on the pages of `osmo-web`, default `~/.osmocom/analog/web-radios.json`. It is only read. |
| `tcp:<address>:<port>` | a program on TCP, also several of them. The secret is read as `osmo-ctl` does it, from the file that `OSMO_CONTROL_SECRET` names, else from `control.secret` in the private directory. The console connects again when the connection ends. |

## The pages

**Overview** has a row for each program: version, process, start, state and driver of the radio, channels
with their state, transmit and receive frequencies of the radio, waiting and sent messages, calls, and the
number of settings that were changed and not saved. Below are the last events of all programs. A program
that starts comes in by itself, one that ends is taken off. One that has not answered for 5 seconds
is marked.

**The page of a pager program** has the messages: above the queue, with the number, address, text, state,
transmissions and the moment each one is to be sent, below what was sent and received, newest first. `m`
opens the form of a new message with everything that the system takes, `c` takes the selected message out
of the queue, Enter shows all of a message. A program that only receives has the lower list alone. `v`
changes to the page of its components and back.

**The page of a phone network** has its channels with the phones on them, the phones it knows, the calls,
the short messages that wait and the last events, side by side from 130 columns on. In a window too low
for all lists only the one with the keys is shown. `a` opens what can be done with the selected row: the
name and note of a phone and the orders to it, the release of a call, the cancelling of a message. `s`
sends a short message to the selected phone, Enter shows everything about the row, for a phone also what
has happened with it. `v` changes to the page of its components and back.

**The page of the telephone** (osmo-phone) has its calls and those that are over. `d` dials, `a` answers
the selected call or the one that rings, `h` hangs up; a call that rings here is refused with cause 21 of ITU-T Q.850. A call
that rings is told above the keys of every page, with the key of the page to answer it on. `l` listens
to the selected call, `m` speaks to it with the microphone; the same key again stops it.

**Sound**: `l` listens to the selected call on the page of the telephone and, to both of its sides, on that of a
network, to the selected channel on the page of the radio, and to the selected component on the page of a
program, as a receiver of `osmoradio`. `l` again stops it. `osmo-sound` (docs/CONTROL.md, The sound devices)
plays it on this computer; the console starts it when it does not run. The header tells how many sounds are heard
and when the microphone is on. The page of `osmo-sound` has the devices, and the level of each sound. Programs
on `tcp:` are not heard.

**The page of the radio**, key `r` on the page of any program that has one, shows both directions side by
side from 110 columns on: gain, antenna, analog bandwidth, frequency correction and recording, each with
what the device uses, the levels and the counters of lost samples. Below are the clock and the channels.
In a narrower window Tab goes from one list to the next. Enter changes a setting; one that counts only at
the start of the program is read only. On the stored correction Enter takes it into use. The page of an SDR backend opens with it.

**The page of a program** has its components at the left (above, in a terminal with less than 100
columns) and what the selected one has at the right: settings, status, actions, streams and events
as `osmo-ctl <program> list` tells them, with their values, and the last events of the component. Below
is the selected row with its whole value, range and default.

## Start and stop a program

`n` opens the start dialog on any page:

- **Command**: the program and its options as in a shell, as `pocsag -T -k 466.075`. Words with blanks
  stand between `"` or `'`, nothing else of a shell is known. The line stays for the next start.
- **Receive with**, **Send with**: a radio that was picked and set up on the pages of `osmo-web`
  (docs/WEB.md), or an `osmo-sdr-backend` that runs. Choose the directions that the program uses; one
  radio for both, or two. With `nothing` in both only the typed options count.

The whole command is shown below before Enter starts it.

The program gets a session of its own: it goes on running when the console ends or its terminal is
closed. What it writes is kept in `log/<program>-<process>.log` in the directory of the control sockets,
the last 256 to 512 KB. The log is removed when the program ends with exit status 0. When it fails, the
console shows the end of the log, and the file stays.

`X` stops the selected program after a question, with SIGTERM; 3 seconds later `X` offers to kill it. This
is only for programs that this console has started since it was opened. Others are stopped where they were
started, or with `kill` and the process number of the overview.

## Keys

| Key | |
|---|---|
| `0`, `1` to `9` | the overview, the page of a program by the number in its tab |
| Up, Down, PgUp, PgDn, Home, End | another row |
| Tab | the other panel; the one with the double line has the keys |
| Enter | open the program or the component; edit the setting; run the action; show the whole value |
| `n`, `X` | start a program; stop the selected one |
| `m`, `c` | of a pager program: a new message; take the selected one out of the queue |
| `d`, `a`, `h` | of the telephone: dial, answer, hang up |
| `r` | the radio of a program, and back |
| `a`, `s` | of a phone network: what can be done with the selected row; a short message |
| `v` | of a pager program or a phone network: its own page, or all its components |
| `/` | show only the components, settings and so on with a text in their name |
| `:` | a request in the words of `osmo-ctl`: `get`, `set`, `do`, `list`, `history`, `hello`, as `do pocsag.page to=1234567 text="Call the office"` |
| `S` | save the changed settings in the configuration file (`config.save`) |
| Esc | back, or leave a dialog without a change |
| `?` | help |
| `q`, Ctrl-C | end |
| Ctrl-L, Ctrl-Z | write the screen anew; stop until `fg` |

A new value is sent as it was typed, and the program decides whether it takes it. The page shows the
value that the program answers, which a device may have rounded; a refusal is shown with its reason
where the value was typed. A setting with `[at start]` counts only when the program starts and
cannot be changed here.

## The terminal

- Any size works and may change at any time. In a narrow window columns are left out, the least
  important ones first; below 40 columns or 10 rows only "too small" is shown.
- With a UTF-8 locale lines and texts are shown as they are, else in ASCII with `?` for other
  characters. Without colours when `NO_COLOR` is set to a text.
- Texts of the programs, such as received messages, cannot control the terminal: a control character
  is shown by its number (`<0x1B>`), CR and LF as `␍` and `␊`, a character that changes the direction of
  the text as `<U+202E>`.
- Times are shown as local time.

A program is asked only for what the page shows: on the overview at most once a second, for
the selected component twice a second; events come at once. Of each program the last 1000 events are
kept, at most 1 MB.

Exit code 0, 2 with a wrong command line or without a terminal.
