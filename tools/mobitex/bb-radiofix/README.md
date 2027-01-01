# Radio repair for the BlackBerry 957

`radiofix.dll` is a small program for a BlackBerry 957 with software 2.1 that has no Radio icon and whose radio
goes off at every restart. The handheld keeps a mark that it was erased after too many wrong passwords, and never
clears it. The program clears that one mark.

When to use it, how to load, use and remove it, and how the mark works:
`docs/mobitex/blackberry-radio-repair.md`.

## Build

Needed: the MinGW compiler (`i686-w64-mingw32-gcc`, Debian package `gcc-mingw-w64-i686`) and the BlackBerry
handheld SDK 2.0 SP3 in its Linux packaging (`rimsdk-linux-bb2.0sp3`), which is not part of this repository.

    make BB_SDK=<SDK directory with include/ and lib/> BUILD=<output directory>

The result is `<output directory>/radiofix.dll`. Without `BUILD` it goes to `/tmp/bb-radiofix`.
