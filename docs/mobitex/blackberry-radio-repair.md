# BlackBerry 957: no Radio icon, radio off after every restart

How to repair a BlackBerry 957 with software 2.1 whose radio can only be switched on from a program such as a
browser. The tool is `tools/mobitex/bb-radiofix`.

## Is it this fault?

All of these are true:

- The home screen has no Radio icon.
- Options → Network Settings has no line "Radio:" between "Roaming:" and "Status:".
- The radio is off after every restart. It works once another program has switched it on.
- The handheld has no password now, and was erased at some time after ten wrong passwords.

The program checks the mark itself and changes nothing when it is not set.

## What you need

- the handheld in its serial cradle
- `radiofix.dll`, built as below
- `Programmer.exe` from the handheld SDK, on Windows or under Wine

### Build

With the MinGW compiler (`i686-w64-mingw32-gcc`) and the handheld SDK 2.0 SP3 for Linux, which is not part of
this repository:

    cd tools/mobitex/bb-radiofix
    make BB_SDK=<SDK directory with include/ and lib/> BUILD=<output directory>

### The serial port under Wine

`-P1` is COM1. Link it to the port of the cradle, for example:

    ln -sf /dev/ttyUSB0 ~/.wine/dosdevices/com1

No other program may use the port.

## Repair

Each command of `Programmer.exe` restarts the handheld. Leave it in the cradle until the command has ended.

1. **Save the data of the handheld.** The file holds its messages and keys, so keep it private.

       wine Programmer.exe -P1 SAVEFS backup.dmp

2. **Look at the programs and the free flash.** Keep the list to compare later.

       wine Programmer.exe -P1 DIR
       wine Programmer.exe -P1 MAP

3. **Load the program.**

       wine Programmer.exe -P1 LOAD -D radiofix.dll

   With `-D` the load fails when the handheld lacks a system call that the program needs.

   "Flash fragmented or applications not properly grouped" means that no 64 KB sector is free. Nothing was
   changed then. Load the program into the free rest of the last group instead; it needs 2.6 KB:

       wine Programmer.exe -P1 LOAD -D -G radiofix.dll

   Do not use `WIPE -A`, which the message suggests: it erases all programs and the operating system.

4. **Clear the mark.** "Radio Fix" comes to the front by itself about 8 seconds after the restart. It shows one of
   these:

   | Screen | Meaning |
   |---|---|
   | Mark is SET: radio blocked | press **C**; the mark is cleared and the handheld restarts |
   | Mark is clear: all good | nothing to do, or already repaired |
   | any other text, "Nothing is changed" | the settings are not as expected, for example a password is set; the program does nothing |
   | FAILED, not restarted | the mark could not be cleared |

   After the restart it must show "Mark is clear: all good".

5. **Leave it with Esc.** That opens the list of running programs. "Ribbon" is the home screen. The Radio icon is
   there again, and the line "Radio:" in Options → Network Settings.

6. **Remove the program.**

       wine Programmer.exe -P1 ERASE radiofix.dll
       wine Programmer.exe -P1 DIR

   The list must be the same as in step 2. After `LOAD -G` the 2.6 KB stay in use until the other programs of that
   group are erased too.

7. **Switch the radio on** with the Radio icon. If the handheld shows an antenna but finds no signal, switch the
   radio off and on again.

## How it works

Found by reading the code of software 2.1 in a flash copy of a handheld, and confirmed on that handheld by the
repair. Addresses are flash addresses of that copy; they depend on where the programs were loaded.

The home screen program (`ribbon.dll`, here at 0x3F3F100) also does the password lock. It keeps its settings in the
database "Password", which has one record. It reads the record at every start (0x3F4CA07) and holds a copy in RAM.

The record has 45 bytes: a zero byte and the 44 bytes of settings.

| Offset in the record | Content |
|---|---|
| 0x00 | zero |
| 0x01 to 0x14 | hash of the password, zero without a password |
| 0x15 | 1 = a password is set |
| 0x16 | number of wrong passwords |
| 0x17 | timeout of the lock, 0x19 on this handheld |
| 0x23 to 0x2A | limits, `01 04 01 3C 01 00 00 00` by default |
| 0x2B | **mark: 1 = erased after too many wrong passwords** |

- At the tenth wrong password (0x3F4BE7A) the programs erase their data. The password is cleared, the mark is set
  and saved, the icons Radio and Lock are removed and the radio is switched off.
- At every start with the mark set (0x3F40DC3) the home screen adds no Radio icon and switches the radio off.
- The message program asks for the mark through `SecurityHasBeenAttacked` each time it opens the Network Settings
  page (0x3F5CD98), and leaves out the line "Radio:" when it is set.
- No code was found that clears the mark. It stays over restarts and after the password is gone.

`radiofix.dll` changes the record only if all of this holds: there is exactly one record of 45 bytes, no password is
set, no wrong passwords are counted, the limits have their default values, and the mark is 0 or 1. It turns the one
bit from 1 to 0, which flash allows without erasing. Then it restarts the handheld at once, because the home screen
would otherwise write its old copy back at the next change.

Software 2.5 keeps its mark in another database, "System Attack DB Wiped", which this program does not change. In
2.0 no such mark was found.

## Tested

- One BlackBerry 957 with software 2.1: the mark was set, C cleared it, and it stayed clear after the restart. The
  Radio icon and the line "Radio:" came back. The program was loaded with `-G` and removed again; the handheld then
  signed on to the base and exchanged mail.
- In the simulator of SDK 2.5 with the data of that handheld: with the mark set, only its byte changed in the
  database; with the mark clear or a password set, nothing did.
- Not tested: the BlackBerry 950, and a restart with the radio on after the repair.

While the program was loaded, the handheld stopped once with "Device Error 109" when the browser was used. The cause
is not known. Remove the program after the repair.
