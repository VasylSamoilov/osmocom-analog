# Network clock for the BlackBerry 957

The handheld's own software ignores the time that a Mobitex network sends. `bbclock.dll` is a small
program for the handheld that waits in the background for the network's TIME packet and sets the clock
from it when the clock is off by more than 2 minutes. It has no icon and no screen.

It was tested in the 957 simulator of the SDK 2.5 only, not yet on a handheld, and not for the 950.

- The network time has whole minutes only, so the clock is compared by its minutes: a difference of 3 or
  more sets it, 0 to 2 leaves it alone. When the clock is set, the seconds start at 30, which is at most
  half a minute off.
- The network sends local time without a time zone. The time zone in the handheld's options stays as it is.
- All other packets are left to the other programs.

## The year

The packet counts the minutes since 1985 in 24 bits, which ran out in November 2016. From then on the base
sends an earlier year with the same calendar (`--retro-time 1`, the default), for example 2010 for 2027.
`bbclock.dll` takes every year before its minimum year as such a stand-in, and uses the first year from the
minimum on that has the same length and begins on the same weekday. The minimum is the year of the build.

Two years with the same calendar are at least 6 years apart, so the year is right for at least 6 years from
the minimum; after that build and load it again. `make test` prints the exact range: a program built with
2027 is right up to 2034, and would take 2035 for 2029.

With `--retro-time 0` the count starts again from 1985 and the program sets a wrong date. Do not use the two
together.

The clock of the handheld holds the years 1998 to 2090.

## Build

Needed: the MinGW compiler (`i686-w64-mingw32-gcc`) and the BlackBerry handheld SDK 2.0 SP3 in its Linux
packaging (`rimsdk-linux-bb2.0sp3`), which is not part of this repository. The program uses only system calls
that are in both SDK 2.0 and SDK 2.5.

    make BB_SDK=<SDK directory with include/ and lib/> BUILD=<output directory>
    make test                      # the date arithmetic on the PC, without the SDK

`MIN_YEAR=<year>` sets another minimum year; run `make clean` first when the year changes. Without `BUILD` the output goes to `/tmp/bb-clock`.

## Load

Put the handheld in its serial cradle and use `Programmer.exe` from the SDK (`-P1` is COM1; it also runs under
Wine, with `dosdevices/com1` linked to the serial port). Save the handheld's data first:

    Programmer.exe -P1 SAVEFS backup.dmp
    Programmer.exe -P1 LOAD -D bbclock.dll
    Programmer.exe -P1 DIR

With `-D` the load fails when the handheld lacks a system call that the program needs; without it the program
would load and stop the handheld with an error at that call.

The program has about 2 KB of code and data. Loaded on its own, as above, it forms its own group and is expected
to occupy one 64 KB flash sector, because flash is given back only when a whole group is erased. `DIR` shows the
flash and RAM it really takes. `LOAD -D -G bbclock.dll` puts it into the last group instead, which costs less flash,
but then the space is not given back until that group is erased.

Remove it again:

    Programmer.exe -P1 ERASE bbclock.dll

## Send the time

The base sends TIME when a terminal registers with `--time-on-register 1`, every hour with `--time-hourly 1`, or on
the control FIFO line `TIME <MAN>`. All are off or unused by default. The hourly TIME goes
to all terminals (MAN 7), which a handheld accepts only with MAN 7 in its group list; the base sends that list after
the handheld registers with BORN.
