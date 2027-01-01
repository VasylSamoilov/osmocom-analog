# Mobitex test harness

Tests of the base (`src/mobitex/mobitex`) against real Palm VII recordings and against emulated Palm
VII, VIIx and i705 units talking to the Elaine gateway through the bridge (`../bridge/mbxbridge.py`).
Each test reduces its logs to a short summary and compares it with a stored baseline.

## Scripts

| Script | What it does |
|---|---|
| `regress.sh` | Runs the base's receiver on seven uplink recordings of a real Palm VII and on a synthetic LOGOUT from a subscription not logged in, and compares what it decoded with `baselines/recordings.txt`. No emulator; takes about a minute. |
| `synth.sh SCENARIO...` | The base against scripted synthetic terminals (`synth.py`), no emulator: the base runs as the bridge runs it (IQ through named pipes, real time, `GATEWAY=off`), the terminals are the bridge's synthetic mobiles, which acknowledge every MRM and AKT unless muted and send the MPAKs a scenario gives them as MRMs in the free cycle after an FRI, again until the base acknowledges them. A scenario checks the base's log and the MPAKs decoded on the downlink and prints `PASS` or `FAIL`. Each run has a network namespace of its own with a TUN device `mbxs0`. `synth.sh all` runs every scenario; logs in `MBX_TEST_OUT/synth/<scenario>/`. |
| `cu8-to-cf32.py IN OUT` | Converts a recording (unsigned 8-bit IQ, 1.024 MS/s) into the base's file input (complex float, 240 kS/s, silence before and after). `regress.sh` calls it. |
| `check.sh SLOT TAG [SECS] [DEVICE]` | One emulator run: Elaine, bridge, base and an emulated `PalmVII` (default), `PalmVIIx` or `PalmI705`, `SECS` seconds long (default 100). Without user actions it opens Diagnostics, which registers the unit (the Palm i705 has no Diagnostics: its image has the radio set to Always On, and it registers by itself after the soft reset), and compares with `baselines/<DEVICE>.txt`. The comment at its top lists the settings for user actions (`CMDS`, `TAPS`, `SHOTS`, `MAILS`, `SETS`, `SUM_EXTRA`, `KEEP_SPOOL`, `SAVE_BACKUP`, `EXPECT_TAG`). |
| `scenarios.sh NAME [SLOT]` | One scenario: a `check.sh` run with scripted taps, compared with `baselines/<NAME>.txt`. `scenarios.sh list` names them, `scenarios.sh all [SLOT]` runs the activation and the repeatable scenarios at once on SLOT (default 4) and the next slots. |
| `act.sh SLOT full` | Over-the-air activation of a never-activated Palm VIIx, then a deactivation order from Elaine; compared with `baselines/activation.txt`. Single steps (`start`, `fresh`, `fill`, `shot`, `tap`, `stop`) help when a tap position has to be found. |
| `mbx-ocr.sh PNG...` | Reads the output field of the MbxTest Palm application from full-screen screenshots by text recognition (`tesseract`). |
| `mbx-memos.py BACKUP` | Prints the MbxTest memos (each test run's output, which MbxTest copies into Memo Pad) in an emulator backup zip file. |
| `mbx.sh SLOT TAG SECS DEVICE` | One MbxTest run (`../palm-test`), called by `scenarios.sh`: the base routes the Palm's IP through the TUN device `mbx0` to `echo-server.py`, the emulator saves a backup at the end for `mbx-sum.sh`, and a screenshot is taken every 3 s. The run has a network namespace of its own (`unshare -rn`, no root needed) with its own `mbx0`, so the host needs no TUN device and runs on several slots do not meet. |
| `mbx-sum.sh RUN_DIR TAG SUMMARY` | Adds an MbxTest run's own events to its summary (the base's TUN routing, what the echo server answered, MbxTest's results read from its memos in the emulator's backup) and fails the run when MbxTest reports a failure. `check.sh` runs it as `APP_SUM`. |
| `lib.sh` | Settings and helpers the scripts share. |

Scenarios:

| Name | Device | What it does |
|---|---|---|
| `vii-imsg` | Palm VII | iMessenger: a mail from Elaine's spool arrives (`data/spool1.txt`), a new mail goes out |
| `viix-web` | Palm VIIx | the test index page, a secure (https) page, a page that does not exist |
| `viix-pages` | Palm VIIx | every test page of the index: error, images, oversized, 4 KB and 8 KB pages |
| `vii-apps` | Palm VII | the sample applications (`test.mobitex/apps`): their page, Weather, then the full-screen photograph (2-bit pictures, 5 KB) |
| `activation` | Palm VIIx | `act.sh SLOT full` |
| `vii-ulbad` | Palm VII | a long mail with 40 % of the uplink blocks damaged |
| `viix-dlbad` | Palm VIIx | the index page with 10 % of the downlink blocks damaged |
| `viix-drop` | Palm VIIx | the index page with 30 % of the downlink frames lost |
| `mbx-tcp` | Palm VIIx | MbxTest TCP to 172.31.255.254 (raw IP), then to 10.255.255.254 (compressed UDP/IP form) |
| `mbx-udp` | Palm VIIx | MbxTest UDP to 172.31.255.254 |
| `mbx-ping` | Palm VIIx | MbxTest ping to 172.31.255.254, then to 10.255.255.254 |
| `mbx-ctp` | Palm VIIx | MbxTest CTP echo, message generator and discard to Elaine |
| `mbx-all` | Palm VIIx | MbxTest All: TCP, UDP, ping, CTP, Web, Mail, all eight compared |
| `mbx-all-vii` | Palm VII | MbxTest All, all eight compared |
| `mbx-all-i705` | Palm i705 | MbxTest All |
| `i705-web` | Palm i705 | MyPalm's News link (the test index), the missing page, the secure (https) page |
| `i705-pages` | Palm i705 | test pages of the index: minimal, 1, 4 and 8 KB, images, error reply |
| `i705-mail` | Palm i705 | MultiMail: Get Mail with a mail in Elaine's spool, then the e-mail address set in Options, Servers... and a new mail sent |

`scenarios.sh mbx [S1 S2 S3]` runs the seven MbxTest scenarios, three at a time on slots 12, 13 and 14 or
the slots given; it first builds `../palm-test/MbxTest.prc` with `make` (prc-tools), as does a single
MbxTest scenario. Their summaries add the base's TUN routing (`tun:`), what `echo-server.py` answered
(`echo:`) and MbxTest's results (`app:`); a test MbxTest reports as FAILED fails the run before the
comparison, and its summary is never stored as a baseline. On the Palm i705 MbxTest reports its three tests
to the host outside 10/8 as `n/a` and counts only the other five: its Net Library never routes IP outside 10/8
to the Mobitex interface (`../palm-test/README.md`).

The Palm i705 saves its battery by the base's SVP6: after each SVP6 it scans its neighbour channels and powers
the radio down until shortly before the next one (`docs/mobitex/palm-i705-battery-saving.md`). A request still
goes out within about a second of the tap; an answer may wait for the next SVP6, which lists the i705 as having
traffic. The i705's activation is not a scenario: its activation key is checked on the unit and made from the unit's
own identity, so `palm-i705-man01C705.img` was activated once over the air (Elaine's activation, the
`/PrcDL` download) and set to Always On.

Synthetic terminal scenarios (`synth.sh`, no emulator, about two minutes each):

| Name | What it checks |
|---|---|
| `hpid` | `--gateway-tun`: HPDATA to a MAN that is no terminal with the higher protocol IDs 147, 3, 4, 12 and 64 goes back to the sender with NO_TRANSFER; the Palm's CUDP short form and a CUDP TCP segment go to the TUN device |
| `live` | `--mailbox 0`: ACTIVE gets no LIVE; a LIVE ordered (`--fifo`) while the terminal is inactive, and one that fails MAX_REP to a terminal not heard yet, wait in the mailbox and go out FROM_MAIL when the terminal sends ACTIVE; a DIE from the FIFO or from the server of `--gateway-term` is not sent, only logged |
| `die` | with `MOBITEX_ALLOW_DIE=1` a DIE from the FIFO goes to the terminal |
| `mailbox` | the mailbox: a terminal's TEXT with MAILBOX_F to a terminal that is inactive (IN_MAIL to the sender, FROM_MAIL at the addressee's ACTIVE, then the positive acknowledgement FROM_MAIL), to one not heard yet and to a subscription logged in nowhere (IN_MAIL), to MAN 7 (NO_TRANSFER, the group still works); the later returns to the sending terminal: NO_TRANSFER at mailbox expiry, CONGEST at a full queue, NO_TRANSFER after MAX_REP. About five minutes |

The loss scenarios (`vii-ulbad`, `viix-dlbad`, `viix-drop`) inject loss. The emulated Palm does not
answer damaged frames the same way on every run, so their summaries vary; they have no stored baseline
and are not part of `all`. Run them with `MBX_STORE_BASELINE=1` and `MBX_BASELINES` set to a scratch
directory, and read the summary.

## Settings

| Variable | Default | Meaning |
|---|---|---|
| `MOBITEX_BIN` | `src/mobitex/mobitex` of this tree | the base under test |
| `MBX_TEST_OUT` | a new directory from `mktemp -d` | logs, summaries, screenshots, converted recordings |
| `MBX_BASELINES` | `baselines/` here | where baselines are read and stored |
| `MBX_STORE_BASELINE` | not set | set: a missing baseline is stored from this run's summary instead of failing the run |
| `MBX_RECORDINGS` | none, required by `regress.sh` | directory with the recordings `b339.074.cu8`, `b586.072.cu8`, `b1112.593.cu8`, `b1196.098.cu8`, `b1199.613.cu8`, and `u130106-536.117.cu8`, `u130106-569.164.cu8` (an access request, then an MRM longer than it asked for, or one whose MPAK sender is not known to the base) |
| `PALM_DIR` | none, required by the emulator runs | the patched emulator (`cloudpilot-bin`, `emu.sh`, see `../emu/`) and the session images `palm-vii-32-setupdone.img`, `palm-viix-man01ABCD.img` and `palm-i705-man01C705.img` (the Palm i705 activated over the air on MAN 01C705, radio Always On; its ROM is a unit's own and stays private) |
| `MBX_KEYS` | none, required by the emulator runs | the gateway's key file for secure pages (`../elaine/palmsec.py genkey`) |
| `MBX_I705_NV` | none, required by the Palm i705 runs | the NV preferences of the activated Palm i705 of `palm-i705-man01C705.img`, in the same form (the server key record, the activation records 'sofp' 'SP' and 'skyw' 'EM', the radio identity); kept outside the repository |
| `MBX_VII_NV` | none, required by the Palm VII runs | the NV preferences of an activated Palm VII, one record per line (creator, ID, hex data): the gateway's public key record and the unit's activation record, which must match `MBX_KEYS`; kept outside the repository |
| `MBX_PAGES` | an empty directory | Elaine's pages from files (`ELAINE_PAGES`); empty by default so that the test index the scenarios tap has no rows for the host folders of `elaine/pages/` |
| `MBX_ACT_KEY` | the units' activation key | DES key Elaine uses on activation pages, 16 hex digits |
| `MBX_DISPLAY_BASE` | 79 | X display number of slot 0 |
| `MBX_IGNORE` | set by the scenario | MbxTest runs: summary lines (extended regular expression) moved to `summary-<tag>.txt.ignored` and not compared |
| `MBX_GCOV` | not set | MbxTest runs with a coverage build of the base: the directory its counters are written to (`GCOV_PREFIX`) |

A slot is one run's X display (`MBX_DISPLAY_BASE` + slot), gateway ports (4060 + 2 x slot and the next)
and directories in `MBX_TEST_OUT`. Runs on different slots can run at the same time. A missing X display
is started as a private Xvfb with `/dev/dri` hidden, which some GPU drivers need; it keeps running after
the test (its PID is in `MBX_TEST_OUT/xvfb-<number>.pid`). A display that exists but does not answer is
reported; choose another slot or `MBX_DISPLAY_BASE`.

## Running

```
export PALM_DIR=/path/to/emulator MBX_KEYS=/path/to/gateway-key.json MBX_VII_NV=/path/to/palm-vii-nv.txt MBX_TEST_OUT=/tmp/mbx
tools/mobitex/test/scenarios.sh viix-web 4
tools/mobitex/test/check.sh 5 diag-viix 100 PalmVIIx
MBX_RECORDINGS=/path/to/recordings tools/mobitex/test/regress.sh
```

Each prints `PASS`, or `FAIL` with the difference from the baseline, then the summary and the path of
the last screenshot. The base's own logs are in `MBX_TEST_OUT/run-<slot>/bridge-<time>/base.log`.

The emulator is checked as well, so that its faults are not taken for the base's: an emulator that
does not answer its command line is started once more, and a run in which an app launch hung the
emulator (the Palm then has no app open and sends nothing) is made once more.

## Baselines

A summary is a sorted list of the events in the base's log (frames received and sent, access requests,
acknowledgements, gateway messages) and of Elaine's mail and page requests, with ids and times removed.
Scenarios list each event once; the plain `check.sh` run counts them. The summary is written to
`MBX_TEST_OUT/summary-<tag>.txt` and compared with `MBX_BASELINES/<tag>.txt` line by line.

When the baseline file does not exist, the run fails. With `MBX_STORE_BASELINE=1` it stores the summary
as the new baseline instead and reports `baseline stored`. To accept a changed behaviour, delete the
baseline file and run the test again with `MBX_STORE_BASELINE=1`, then check the new file before keeping
it.
