# bb-desktop

One program in place of the BlackBerry desktop software and the serial loading program, for the
RIM BlackBerry 950 and 957 with handheld software 2.x in the serial cradle. It saves and restores the
databases, moves organizer data to and from open formats, sets the clock, and reads, loads and erases
applications and the file system.

It needs Python 3.11 or newer and pyserial.

    python3 bbdesktop.py -p PORT list
    python3 bbdesktop.py -p PORT COMMAND --help

**It has not been used with a real handheld yet.** What it has been tested against is in the table
below. Start with `list`, then make a `backup`.

## Before you use it

- Commands that change the handheld say what they will do and stop there. They go on with `--yes`.
- `restore`, `load-files` and `wipe-files` also want `--backup FILE` or `--no-backup`. The backup is made
  and checked in the same call, before the first change. Files are never overwritten.
- **Ten wrong passwords erase the handheld.** The program sends a password only with `--ask-password`,
  and only once in each call. Run `info` without it first: on a handheld with a password it stops, and
  says how many attempts are left. That costs no attempt. Whether this is also true for the commands in
  the second table is not known, so give those the password at once. On the desktop link the password
  travels as plain text, which is how the handheld wants it.
- The commands in the second table stop the handheld software for the time of the command; afterwards
  the handheld restarts. The commands in the first table do not.
- An interrupted `load` or `erase` leaves the applications unusable. `dir` tells when that is so. Run
  `repair`, which makes it work again with all applications that are complete, or repeat the `load`. This
  was tried in the tests for a stop at every single step. When `repair` says that an application needs
  another one, load that one. An interrupted `load-files` or `wipe-files` is repeated.
- The program cannot write or erase the operating system, and has no command for it.

Options before the command: `--baud` (9600 to 115200), `--ask-password`, `--trace FILE` (all bytes of the
session; this includes your data and the password), `--no-modem-lines` for a pseudo terminal.

## Commands for the running handheld

The handheld has to be on and at its home screen.

| Command | What it does | Tested against |
|---|---|---|
| `info` | software version, clock, free memory | RIM's simulator |
| `list` | databases and their number of records | RIM's simulator |
| `clock` | shows the clock | RIM's simulator |
| `backup FILE.ipd [--database NAME]` | saves all or some databases | RIM's simulator |
| `export KIND FILE` | writes organizer data to a file | RIM's simulator |
| `import KIND FILE --yes` | adds organizer data; what is there already is left out | RIM's simulator |
| `restore FILE.ipd --database NAME --yes` | replaces the named databases | RIM's simulator |
| `set-clock [--zone NAME] --yes` | sets the clock to the time of the computer | RIM's simulator |

RIM's simulator runs the original handheld software (2.5) on a PC. A handheld password, a wrong one and
none at all were tried there too. Backup files have the IPD format; sample files from elsewhere are read
and written back without a difference.

`KIND` and the end of the file name choose the format:

| Kind | Files | Notes |
|---|---|---|
| `contacts` | `.vcf` (vCard), `.csv` | |
| `memos` | `.txt`, `.csv` | text: the title is the first line, a form feed stands between memos |
| `calendar` | `.ics` (iCalendar) | |
| `autotext` | `.csv` | an empty language means all languages |

- Text is limited to the Windows character set 1252. Other characters become `?`.
- Handheld software 2.5 stores the second phone numbers, the home address, the third address line and
  the URL of a contact, but does not show them.
- Appointments can repeat daily, weekly on chosen days, monthly or yearly by date or by weekday, with or
  without an end. An appointment that repeats in another way (a number of times, several weekdays in a
  month, single days left out) is not imported, and its name is printed.
- `--zone` is the time zone for all-day appointments and for times without a zone. It should be the zone
  that is set in the handheld. Without it the zone of the computer is used.
- Appointments that repeat are exported with the IANA name of their zone, without a VTIMEZONE part.

## Commands for the flash

| Command | What it does | Tested against |
|---|---|---|
| `hardware` | model and memory sizes | simulated loader |
| `dir [-v]` | applications with version and size | original program: same applications and sizes |
| `map` | what is where in flash and RAM | original program: same addresses and sizes |
| `save-files FILE` | saves the whole file system | original program: same file, same read requests |
| `load FILE... [--join] --yes` | loads applications (DLL files) | original program: same flash content |
| `erase NAME... --yes` | erases applications | original program: same flash content |
| `repair --yes` | finishes an interrupted `load` or `erase` | simulated loader |
| `load-files FILE --yes` | replaces the whole file system, then compares it | original program: same bytes sent up to the comparison |
| `wipe-files --yes` | erases the whole file system | original program: same bytes sent |

"Original program" means: RIM's loading program and this one did the same job on the same simulated
handheld (`mock_loader.py`), and the results were compared. The simulated handheld is a model of what
the original program expects, so the answers of a real one are still unproven. This holds most of all for
the checksum command, which the original program never used in these runs; when a checksum does not match,
this program reads the data back and compares that.

- `load` puts all files into one group. A group is at least 64 KiB and is freed only when all its
  applications are erased. `--join` adds the files to the last group of the handheld. An application with
  the same name is replaced.
- `load` checks that all libraries and functions are there. It does not compare the versions that
  applications ask of each other.
- `save-files` writes a second file, `FILE.json`, with the model and a checksum. `load-files` uses it to
  refuse a file of another model or size. For a file without it, give the model with `--model 957`. The
  number of the 950 is not known here; `hardware` shows it.

## Missing

- The list of module versions of the original program: `dir -v` shows the version of each application and
  the names of the libraries it needs, not the versions that it asks for.
- Writing and wiping the operating system: left out on purpose, a failure can make the unit useless.
- Everything on a real handheld, and on a 950 in any form.
- Synchronisation in both directions with conflict handling. `import` only adds; it does not change or
  delete entries.
- Tasks, messages, service books and settings are only in `backup` and `restore`, not in open formats.
- The options of the handheld, the mail redirection and the key generation of the desktop software.
- Loading without relocation data, debug symbols, and packages with a loader configuration file.

## Tests

    python3 test_bbdesktop.py

The tests run the command line against `mock_loader.py` and `mock_desktop.py`. They need no handheld and
none of RIM's files.

## Files

| File | Contents |
|---|---|
| `bbdesktop.py` | command line |
| `desktop_commands.py`, `loader_commands.py`, `console.py` | the commands |
| `transport.py`, `checksums.py` | serial line, checksums |
| `desktop_link.py`, `databases.py` | desktop link: frames, login, database requests |
| `organizer.py`, `zones.py`, `ipd.py` | records, time zones, backup files |
| `vcard.py`, `icalendar.py`, `contentlines.py`, `tables.py` | open formats |
| `loader.py`, `flash.py`, `filesystem.py` | loader protocol, flash layout, file system |
| `dll.py`, `linker.py`, `apps.py` | reading, linking, loading and erasing applications |
| `mock_*.py`, `test_bbdesktop.py` | tests |

The numbers of the record fields were compared with the Barry project (GPL version 2); no code was taken
from it.
