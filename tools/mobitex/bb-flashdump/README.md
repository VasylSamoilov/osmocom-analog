# Complete flash copy of a BlackBerry 957

`flashdump.py` copies the whole flash of a BlackBerry 957 for Mobitex over its serial cradle: the files, the
programs, the operating system, the settings and the boot code. Programmer's `SAVEFS` saves the files and
leaves the other areas blank. `flashdump.py` only reads: it has no function to write, erase or restore.

It was used on one BlackBerry 957 with software 2.1 and boot code 1.0.13.0: two whole copies, no address refused,
and the handheld confirmed the checksums of all 79 sectors of the second one. The program `flashcopy.dll` (see "The
other way") was only tried in the 957 simulator of the SDK 2.5. The tool is for the 957 only: it checks the flash type
and stops at any other.

## An image is private

An image holds everything the handheld stores: mail, addresses, keys and its identity, and deleted mail may
still be in it. A used handheld may hold the mail of its previous owner. Keep images, the files next to them
and extracted programs out of the repository, for example under `local/`, and do not pass them on. The tool
makes them readable for their owner only.

## The copy

Needed: Python 3 and pyserial. Nothing is loaded into the handheld. The tool talks to the loader in the
handheld's boot code, as Programmer does.

1. Use fresh batteries or a supply. Put the handheld in the cradle and close every program that uses the port.
2. Save the files with Programmer, in case anything goes wrong: `Programmer.exe -P1 SAVEFS unit.dmp`
3. Switch the password off in the handheld's Options. The tool never sends a password, because a handheld
   erases itself after too many wrong ones.
4. Copy, check, and best copy a second time and compare:

       ./flashdump.py copy --port /dev/ttyUSB0 <private dir>/unit.img
       ./flashdump.py copy --port /dev/ttyUSB0 <private dir>/unit-2.img
       ./flashdump.py check <private dir>/unit.img --savefs unit.dmp --second <private dir>/unit-2.img

While it is copied the handheld does nothing else. At the end it starts its software again, as after `SAVEFS`. The
radio may be off then. The files change at each start, so two copies differ there; the other areas must be the same.

At 115200 bit/s the handheld sent 10.8 kB/s, which is 8 minutes for the whole flash; with the checksums allow more
than 10. A USB adapter that has no low latency mode takes longer, about 16 minutes by calculation.

The flash is read in blocks of 508 bytes, each with a CRC-16; bad and lost blocks are asked for again. At the
end the handheld computes a CRC-32 over each 64 KiB, and sectors that differ are read again. Programmer uses
this checksum command after loading, but not for `SAVEFS`. `--no-checksum` leaves it out; then the second copy
is the only check of the whole.

Ctrl-C stops after the current block. An unfinished copy is kept in `unit.img.part` and `unit.img.part.json`,
and the same command goes on after the last complete 64 KiB. If the tool is killed or the cable is pulled, the
handheld may stay in its loader. Reset it if it does not answer or does not start again, then repeat the command.

An existing image is never overwritten. `unit.img.json` lists the range, the size, the SHA-256 of the whole and
of each area, and whether the handheld confirmed the checksums.

If the handheld refuses to read a part, the tool lists the refused addresses and leaves the copy unfinished. It
never fills in blank data. `--range START-END` copies only a part.

## Check and programs

    ./flashdump.py check unit.img [--savefs FILE] [--second FILE] [--sdk DIR ...]
    ./flashdump.py modules unit.img [--extract DIR]

`check` looks for the allocation log and the boot code, and compares the checksum that stands in the flash for
each program with its content. A wrong or blank copy does not pass that. `--savefs` compares the areas that
`SAVEFS` saves; they differ when the handheld has run in between. `--sdk` shows for each program how much of it is
also in the file of the same name in the SDK. Programs of the same version have 35 to 80 % in common, because
loading changes the addresses in the code. Programs of other versions have less.

`modules` lists the programs with their versions. `--extract` saves each one as it stands in the flash, with its
addresses fixed for that place. Such a file is for study; Programmer cannot load it.

## The flash

| addresses | content |
|---|---|
| 0x3B10000 | files, then free sectors, then programs up to the operating system |
| 0x3FF0000 | settings, two sectors of 8 KiB |
| 0x3FF4000 | allocation log, 8 KiB: the sizes of the areas |
| 0x3FF6000 | jump table between the programs, up to three sectors of 8 KiB |
| 0x3FFC000 | boot code, 16 KiB, up to 0x4000000 |

These are 79 sectors of 64 KiB, 5,177,344 bytes. Nothing outside is ever read: other addresses may belong to the
hardware, where a read can have effects.

## The other way: a program on the handheld

Only if the loader refuses a part of the flash. `flashcopy.dll` runs on the handheld and sends the flash while
the handheld's software keeps running. It only reads, but **loading it changes the flash**:

- it takes one free 64 KiB sector below the other programs (the program has 5 KB), and 2.2 KB of RAM for
  its data besides the stack;
- Programmer also rewrites two sectors of the jump table, which all programs use. If the power or the cable
  fails at that moment, the handheld may not start until all programs are loaded again.

Programmer puts it into a free sector of the program area. It does not touch the files or other programs. When
no such sector is free, `LOAD` ends with an error and changes nothing. `LOAD -G` then puts the program into the free
rest of the last group, but that flash is not given back until the other programs of the group are erased too. **Do
not use `WIPE`**, which the error message suggests: it erases the files and all programs.

Build it with the MinGW compiler and the handheld SDK 2.0 SP3 for Linux, which is not part of this repository. It
uses only calls that are in both SDK 2.0 and 2.5.

    make BB_SDK=<SDK directory with include/ and lib/> BUILD=<output directory>

Make the copy with the loader first, so that the state before loading is saved, and keep a copy of the `.part`
files. Then:

    Programmer.exe -P1 SAVEFS unit.dmp
    Programmer.exe -P1 MAP                      there must be a [free] sector below the programs
    Programmer.exe -P1 LOAD -D flashcopy.dll
    ./flashdump.py copy --link program --no-checksum --port /dev/ttyUSB0 <private dir>/unit.img
    Programmer.exe -P1 ERASE flashcopy.dll

With `-D` Programmer refuses the program when the handheld lacks a call that it needs. "Flash Copy" has no icon: it
comes to the front by itself every 8 seconds until a key is pressed in it. Press S there; Q stops the copy, and Esc
opens the list of running programs, where "Ribbon" is the home screen. To get back after that, reset the handheld.
The same image name continues the unfinished copy, and
`--no-checksum` keeps the sectors that were read before loading. A whole copy takes about 10 minutes. The files
can change meanwhile, so switch the radio off and leave the handheld alone.

`ERASE` frees the sector and clears the program's entries in the jump table. The release number at the start of that
table, which `DIR` shows, can keep a new value. If the loader refused the jump table itself, the image holds it as it
is with the program loaded.

## Tests

`make test` runs the tool against simulated handhelds on pseudo terminals. It needs no SDK and no handheld.
