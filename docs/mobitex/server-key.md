# Our own https server key on the Palm VII / VIIx / i705: manual

This manual covers what the key is, the protocol and algorithms behind it, and how to make it, install it, use it,
check it and change it. The tools are in `tools/mobitex/`.

## Contents

1. What it is, in short
2. The protocol: where the encryption sits
3. The algorithms, step by step
4. Where the Palm keeps the key
5. What you need
6. Step by step: make the key
7. Step by step: install it on a real Palm (HotSync)
8. Step by step: the emulated Palm
9. Step by step: run the proxy
10. Use it and check it
11. Changing the key, more than one key
12. Undo
13. Troubleshooting
14. Key change over the air: only for a provisioned unit
15. Status
16. Code map

---

## 1. What it is, in short

- A Palm VII / VIIx encrypts every **https** request to a **server public key** it holds. That includes web clippings
  with an `https://` URL and the activation exchange.
- Out of the box that key is **Palm.Net's**. Its private half is gone with Palm.Net, so nobody can decrypt those
  requests any more.
- So we make **our own key pair**. The Palm gets the public half, and our proxy (Elaine) keeps the private half.
- It is a **bare public key, not a certificate**. There is no chain of trust and no signature: the Palm keeps the
  key as it is given.
- The proxy address stays at the factory default, 10.1.134.165. Only the key changes.

```
   Palm VII / VIIx                      base (osmocom mobitex)             Elaine (proxy)
   'SECU','PK' = our public key  --radio-->  --gateway 127.0.0.1:4061 -->   ELAINE_KEYS = our private key
   encrypts the https request                passes datagrams through        decrypts, answers encrypted
```

## 2. The protocol: where the encryption sits

The Palm talks to the proxy in **CTP** (`10-ctp.md`), carried in RMP datagrams over Mobitex MPAKs. The base station
does not take part in the encryption; it only passes the datagrams on.

### 2.1 Which requests are encrypted

- A URL request is encrypted when its scheme is `https`, or when the URL-open flags force it (0x08 ForceEncOn,
  0x10 ForceEncOff, `INetMgr.h`). Clipper never forces it off, so every `https://` link is sent encrypted. Clipper
  shows such links with a key icon.
- The **activation** request and the activation page (`.../cgi-bin/activation.cgi`) also go over https.
- **Mail is never encrypted.**

### 2.2 Request framing

```
CTP head (in the clear, 10-ctp §3.1)
F(1) = 1            encrypted
U    keyIndex = 0
ALIGN
encrypted block (§3.4): its plaintext is the URL body of 10-ctp §3.3, from bit 0
```

### 2.3 Response framing

```
U rspSize
U result            0 = page; anything else is an error, sent and read in the clear (13-errors.md)
ALIGN
encrypted block (§3.5): its plaintext is  F(1) url, F(1) ext, ALIGN, content   (as in a clear response)
```

Elaine sends errors in the clear, because the Palm reads the result before it decrypts anything.

## 3. The algorithms, step by step

### 3.1 Curve

- **sect163r1** (SEC 2). It is a binary curve y² + xy = x³ + a·x² + b over GF(2^163).
- Field polynomial: z^163 + z^7 + z^6 + z^3 + 1.

```
a = 0x07B6882CAAEFA84F9554FF8428BD88E246D2782AE2
b = 0x0713612DCDDCB40AAB946BDA29CA91F73AF958AFD9
G = (0x0369979697AB43897789566789567F787A7876A654, 0x00435EDB42EFAFB2989D51FEFCE3C80988F41FF883)
n = 0x03FFFFFFFFFFFFFFFFFFFF48AAB689C29CA710279B
```

### 3.2 Field elements on the wire

- A field element is **21 bytes**, read as a big-endian number.
- Its low 163 bits hold the polynomial's coefficients in **reverse order**: the coefficient of z^i is bit (162 − i).
- So the integer has to be **bit-reversed** (over 163 bits) to turn it into the usual SEC 2 representation, and back.
  This is the one non-standard detail. Get it wrong and every point looks like it is not on the curve.

### 3.3 Key pair and the Key2 record

- The private key d is a random number, 1 ≤ d < n.
- The public key is Q = d·G.
- The Palm stores Q as a **Key2 record** of 54 bytes:

```
offset size  field
 0      4    'Key2'
 4      2    0
 6      2    key version        (big-endian; ours 100 by default, Palm.Net's 9 on the VIIx, 2 on the VII)
 8      2    42                 (length of x | y)
10      2    0
12     21    x of Q             (§3.2 encoding)
33     21    y of Q
```

### 3.4 Request (Palm → proxy)

```
UInt16 key version | UInt8 21 | x of the Palm's ephemeral public key R (21) | UInt16 seq | 0 | 0      28-byte header
ciphertext
MIC (4)
```

What the Palm does, and what the proxy does in reverse:

1. The Palm makes an ephemeral key e and R = e·G, and sends only **x of R**.
2. The proxy picks its private key d by the **key version** in the header.
3. The proxy checks that x is a point of the curve. It does this by solving for y with the half-trace; which of the
   two points it gets does not matter.
4. Shared x: S = x of (d·R). The Palm computes the same value as x of (e·Q). Only x is used, and x of the product
   does not depend on the sign of R. (palmsec.py does this with a Montgomery ladder on x alone, López–Dahab.)
5. secret = SHA-1(S as 21 bytes, §3.2 encoding). That is 20 bytes.
6. key material = secret[0:16] | SHA-1(secret)[0:16]. That is 32 bytes, split into 8 bytes each:
   **K | K1 | K2 | IV**.
7. Cipher: **DES-X in 64-bit CFB mode**.
   ```
   register = IV
   for each 8-byte block P:
       keystream = K2 xor DES_encrypt_K(register xor K1)
       C = P xor keystream
       register = C                  (the ciphertext block)
   ```
   A short last block is cut to its length. There is no padding.
8. MIC = SHA-1(the 28-byte header | **plaintext**)[0:4]. It is sent in the clear after the ciphertext. If the MIC does
   not match, the key was wrong or the data was damaged.
9. seq counts the Palm's https requests. The reply has to carry the same seq.

### 3.5 Response (proxy → Palm)

```
UInt16 0 | UInt8 0 | UInt16 seq of the request | 0 | 0       7-byte header
ciphertext
MIC (4)
```

- The proxy uses the same K, K1 and K2, and starts the cipher again from IV.
- MIC = SHA-1(the 7-byte header | plaintext)[0:4].
- If the seq is different or the MIC is wrong, the Palm fails the page.

### 3.6 Check

`palmsec.py selftest` runs all of the above both ways: the Palm's side and the proxy's. On the emulated Palm VIIx the
values the Palm computed (shared secret, session key, MIC) were the same as palmsec.py's.

### 3.7 Palm i705 (Palm OS 4.1): scheme 1

The i705 keeps the key in the same place (§4: NV preference `'SECU','PK'`, the same Key2 record, read by its
Security Library through HwrNVPrefGet) and uses the same curve, key derivation, cipher and MIC. Its INetLib uses a
second encryption scheme of the Security Library:

- The request's CTP key index is **1** (the Palm VII and VIIx send 0). This is how the proxy tells the schemes apart.
- Before each https request the Palm sends **CTP command 5** and reads at most 32 bytes of the reply: U 8, U result,
  ALIGN, then 8 bytes. Those 8 bytes (a nonce) replace bytes 12 to 19 of the 32-byte key material, the second half
  of K1 and the first half of K2, for the request and its response. Any other reply gives 8 zero bytes; a failed
  read stops the https request.
- The Palm does not check the seq of a scheme 1 response.

Elaine refuses command 5 with an error reply, so the i705 uses the zero nonce, and `palmsec.open_request` is called
with the request's key index.

Where the i705 looks for the key: its Security Library reads `'SECU','PK'` with HwrNVPrefGet and, on one error
code (0x1D09), falls back to the application preference `'SECU','PK'` (Saved Preferences) instead; with no key of
ours it falls back to the Key2 records in its ROM (versions 9 and 0 are there; which one it takes was not
traced). On the emulator the preset NV preference was
used (the https request named key version 100). On a real i705 `palm-ident.py -p usb set-key` wrote the record and
read it back.

## 4. Where the Palm keeps the key

| Where | What |
|---|---|
| NV preference **`'SECU','PK'`** | our Key2 record. It survives resets and is not signature-checked. No preference: the Palm uses its **built-in Palm.Net key**. |
| RAM database **"Local Security Database"** (type `dbse`, creator `secu`) | the expanded key the Palm used last, with its seq. **The Palm keeps using this cache even after `'SECU','PK'` changes.** After every key change, delete it; the Palm makes it again at the next https request. |
| `'inet','IP'` | the proxy address (none: 10.1.134.165). The key does not depend on it: one key is used for every proxy. |

## 5. What you need

- Python 3 and **pycryptodome** (`pip install pycryptodome`). It is needed by `palmsec.py`, `elaine.py` and
  `activation.py`.
- For a real Palm:
  - a HotSync **cradle or serial cable**, and a USB-serial adapter that shows up as `/dev/ttyUSB0`;
  - your user in the `dialout` group;
  - optionally pilot-link, for a full backup with `pilot-xfer`.
- For the emulator: CloudPilot with `tools/mobitex/emu/cloudpilot-palmviix-mobitex.patch` (`tools/mobitex/README.md`).

## 6. Step by step: make the key

```
python3 tools/mobitex/elaine/palmsec.py selftest                               # prints: selftest ok
python3 tools/mobitex/elaine/palmsec.py genkey ~/osmocom-key.json              # version 100
python3 tools/mobitex/elaine/palmsec.py genkey ~/osmocom-key-101.json 101      # or with a version of your choice
python3 tools/mobitex/elaine/palmsec.py pub ~/osmocom-key.json                 # the Key2 record again (hex)
```

- `genkey` writes the key file with **mode 600**, as JSON:
  ```
  { "curve": "sect163r1", "version": 100, "d": "<private key, hex>", "record": "<Key2 record, hex>" }
  ```
  It also prints the Key2 record (108 hex digits) for the Palm.
- **The key file is secret.** Keep it out of the repo and make a backup. If you lose it, every unit has to get a new
  key over HotSync.
- The version must be different from Palm.Net's (9 / 2), so a request can never be mistaken for one of theirs. 100 or
  more is fine.
- When a key file is loaded, palmsec.py checks that the record is a 42-byte Key2 record, that the point is on the
  curve, and that d really belongs to it.

## 7. Step by step: install it on a real Palm (HotSync)

`tools/mobitex/palm-dlp/palm-ident.py` is a HotSync client written in plain Python, using only the standard library.

- It speaks SLP, PADP, CMP and DLP itself.
- It runs the Palm's own system calls through **DLP RPC**: `HwrNVPrefGet` / `HwrNVPrefSet` (trap numbers from the
  Palm OS SDK).
- Nothing is installed on the Palm.
- `palm-ident.c` does the same through pilot-link.
- A Palm on USB (the i705's cradle): `-p usb` instead of the port. Its ports exist only during a HotSync; the tool
  waits for them.

1. **Back up** the Palm, and press HotSync when asked:
   `pilot-xfer -p /dev/ttyUSB0 -b palm-backup/`
2. **Look at it**:
   `python3 tools/mobitex/palm-dlp/palm-ident.py -p /dev/ttyUSB0 info`
   This shows the ROM version, HotSync user, identity (MAN), proxy address, server key and batteries.
3. **Install the key**:
   `python3 tools/mobitex/palm-dlp/palm-ident.py -p /dev/ttyUSB0 set-key ~/osmocom-key.json`
   - It accepts the key file, or the Key2 record as hex. Anything other than a 54-byte record starting with `Key2` is
     refused.
   - It writes `'SECU','PK'`, then **deletes "Local Security Database"**, then shows the key it just wrote.
   - It sets the Palm's clock and time zone to this computer's (alone: `set-clock`; `activation-workflow.md` §2).
4. **Check it**:
   `palm-ident.py -p /dev/ttyUSB0 read-key` should show `Key2 record, key version 100`.
5. Leave the proxy address at the default, 10.1.134.165 (Prefs → Wireless → Proxy → Default).

Options:
- `-b` sets the speed: 9600, 19200, 38400, 57600 (the default) or 115200.
- `-d` prints every packet.

Every command waits for the HotSync button and ends the HotSync session itself.

## 8. Step by step: the emulated Palm

The patched emulator keeps NV preferences, so no HotSync is needed:

```
cd tools/mobitex
ELAINE_KEYS=~/osmocom-key.json python3 elaine/elaine.py &
PALM_SECU_PK=$(python3 elaine/palmsec.py pub ~/osmocom-key.json) \
PALM_DIR=<palm dir> EMU_CMDS='launch Launcher' python3 bridge/mbxbridge.py 300 <image copy>
```

- `PALM_SECU_PK` = the Key2 record in hex, placed in `'SECU','PK'`. If it is not set, the Palm uses its built-in key.
- With `PALM_NVPREFS=<file>` the preferences are kept across runs, like a unit's NV memory. What the file holds wins
  over the environment variables, including `PALM_SECU_PK`.
- An image that has already made an https request with **another** key still has that key cached. Use a fresh image,
  or delete its "Local Security Database".
- For activation, start from a fresh unit: `PALM_MAN=0x20 PALM_USER= PALM_NVPREFS=/tmp/nv.txt EMU_CMDS=reset-hard`
  (`activation-workflow.md` §9).

## 9. Step by step: run the proxy

```
cd tools/mobitex/elaine
ELAINE_KEYS=~/osmocom-key.json python3 elaine.py                         # one key
ELAINE_KEYS=~/osmocom-key.json:~/osmocom-key-101.json python3 elaine.py  # several, ':'-separated
```

- At start-up Elaine logs `elaine: https key version 100 from ...` for each key it loads.
- For each https request it then does the following:
  1. reads the key version and picks the matching private key;
  2. decrypts the request and checks its MIC;
  3. answers the URL as it would a clear request;
  4. encrypts the reply with the same session key and the request's seq.
- Every request is answered:
  - With no key loaded, an https request gets the clear error "Secure pages are not served by this proxy."
  - A CTP command other than URL gets "CTP command N is not served by this proxy."
  - If a request cannot be decrypted (unknown key version, bad point, wrong MIC), the log shows
    `https request not decrypted: ...` and the Palm gets an error reply.
- **Activation** (`activation.py`) needs `ELAINE_KEYS` too. The identity block in the activation request is also
  encrypted with a DES key that is the same in every Palm VIIx; it is built in, and `ELAINE_ACT_KEY` overrides it. See
  `activation-workflow.md`.
- The base station passes the Palm's datagrams to Elaine: `mobitex ... --gateway 127.0.0.1:4061`, and
  `--gateway-act-man 0x15` for activation.

## 10. Use it and check it

1. On the Palm, open any clipping that reaches the test index, for example ABCNEWS → Science.
2. Tap **"secure page (https)"**. The link has a key icon.
3. The Palm shows **"Secure test"**.
4. Elaine's log shows the request decrypted and the reply sent. If something is wrong, see §13.

## 11. Changing the key, more than one key

1. Make a new key with a **new version**: `palmsec.py genkey ~/osmocom-key-101.json 101`.
2. Load both in Elaine: `ELAINE_KEYS=~/osmocom-key.json:~/osmocom-key-101.json`. Units with the old key and units with
   the new one are both served, each picked by its key version.
3. On each unit, run `palm-ident.py set-key ~/osmocom-key-101.json`. The cache is cleared automatically.
4. When every unit has the new key, remove the old file from `ELAINE_KEYS`, and keep or destroy it.

If two key files have the same version, the one listed last in `ELAINE_KEYS` wins. Give each key its own version.

## 12. Undo

- `palm-ident.py del-key` empties `'SECU','PK'` and deletes the cache. The Palm is back on its built-in Palm.Net key.
- The tool ends each HotSync properly, also after an error and after Ctrl-C (`activation-workflow.md` §2).
- `palm-ident.py deactivate` sets MAN 0 and no user name (VII, VIIx), so Activate runs again.
- Or restore the `pilot-xfer` backup.

## 13. Troubleshooting

| What you see | Why | Fix |
|---|---|---|
| "Secure pages are not served by this proxy." | Elaine has no key | start it with `ELAINE_KEYS` |
| Log: `request for key version 9, have [100]` | the Palm still uses Palm.Net's key (version 9; 2 on the VII) | `set-key` was not done or did not take; `read-key` |
| Log: `request for key version 100, have [101]` | the Palm has a key Elaine was not given | add that key file to `ELAINE_KEYS` |
| Log: `MIC mismatch (wrong key?)` | same version number, different key; or damaged data | check that the Palm's record is `palmsec.py pub` of the file Elaine has |
| The Palm keeps using the old key after a change | "Local Security Database" was not deleted | `set-key` again (it deletes it), or delete it yourself |
| Emulator ignores `PALM_SECU_PK` | `PALM_NVPREFS` file wins over the variables | edit or delete the NV file |
| Activation fails at the security step | Elaine without `ELAINE_KEYS`, or the key is not on the Palm | `activation-workflow.md` §8 |
| "The security key could not be updated" | the server sent a key over the air the unit cannot verify (§14) | for an unmodified unit use HotSync; with a provisioned unit check `ELAINE_SIGNED_KEY` |

## 14. Key change over the air: only for a provisioned unit

- CTP has a way for the server to send a new key: result 6, ctpErrSecPublicKeyBad (`13-errors.md`). Activation also
  has one, grant 41.
- The Palm accepts such a key only with a valid **signature** (ECNR over sect163r1) by the signing ("auth") key it
  holds.
- **An unmodified unit** holds Palm's signing key, which we cannot sign with. A key we push is refused, and the Palm
  shows "The security key could not be updated" (`activation-test-states.md`). For such a unit **HotSync `set-key`
  is the only way** to put our key on it or change it.
- **A unit provisioned with our auth public key** accepts a key we sign. `palmsign.py presign AUTH_KEY SERVER_KEY
  OUT.bin` signs the server key offline (the running proxy never holds the auth private key), and Elaine returns the
  90-byte payload on activation grant 41 when `ELAINE_SIGNED_KEY` names it. Without `ELAINE_SIGNED_KEY` Elaine sends
  a dummy key that every unit refuses. How a unit is provisioned is not covered here.

## 15. Status

| What | State |
|---|---|
| `palmsec.py` crypto, both directions | `selftest`, and the same values as the emulated Palm |
| https pages with our key, emulated Palm VIIx (unmodified Palm OS 3.5) | works |
| https pages with our key, emulated Palm i705 (unmodified Palm OS 4.1, scheme 1 §3.7) | works (`test.mobitex/secure`, and the sample bank's https form: its sign-in POST to `apps/bank/accounts` gives the accounts page with the handheld's MAN from `%deviceid`); the key preset through `PALM_SECU_PK` / `PALM_NVPREFS` |
| `palm-ident.py -p usb` `read` and `set-key` on a real i705 (USB cradle) | works (2026-12-31): the key was written and read back; `https://test.mobitex/secure`: the server opened the request and answered encrypted, the screen was not checked |
| Over-the-air activation with our key, emulated Palm VIIx | works end to end (`activation-workflow.md`) |
| Over-the-air activation, real Palm i705 | works (2026-12-31); its request does not use the server key (`activation-workflow.md` §10) |
| `palm-ident.py` (all commands) | tested against a simulated Palm, on a real i705 `read`, `set-key`, `deactivate`, `clock` and `set-clock` (the clock setting inside `set-key` and `activate`: simulated Palm only) |
| Key change over the air | refused by an unmodified unit; accepted by a unit provisioned with our auth key (§14) |

## 16. Code map

| File | What |
|---|---|
| `tools/mobitex/elaine/palmsec.py` | curve arithmetic, Key2 record, key files (`genkey`, `pub`, `selftest`), `open_request` / `seal_response` (proxy side), `seal_request` / `open_response` (Palm side, for tests) |
| `tools/mobitex/elaine/elaine.py` | `Keys` (`ELAINE_KEYS`), `secure_answer()`; CTP framing and error replies in `ctp.py` |
| `tools/mobitex/elaine/activation.py` | activation over https |
| `tools/mobitex/elaine/palmsign.py` | ECNR signatures over sect163r1: a pre-signed key payload for the grant-41 trailer (`ELAINE_SIGNED_KEY`) |
| `tools/mobitex/palm-dlp/palm-ident.py` | HotSync client: `read-key`, `set-key`, `del-key` (`nvpref_set`, `drop_key_cache`) |
| `tools/mobitex/palm-dlp/palm-ident.c` | the same on pilot-link |
| `tools/mobitex/emu/cloudpilot-palmviix-mobitex.patch` | emulator NV preferences, `PALM_SECU_PK`, `PALM_NVPREFS` |

Related documents: `11-cml-clipper.md` §4 (protocol reference), `10-ctp.md` (CTP), `13-errors.md`,
`activation-workflow.md`, `activation-test-states.md`.
