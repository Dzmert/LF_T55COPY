# LF_T55COPY — standalone T55xx raw block cloner

A Proxmark3 standalone mode that reads a source **T5577** card block-for-block and
writes the exact same blocks onto a blank target card — entirely from the button,
with no computer attached.

Because it copies the **raw blocks**, it faithfully reproduces whatever the reader
treats as the card's "unique ID". This works even when the card does not decode as
any known format (HID / EM / AWID / …) — the common case for reader systems that
only check the raw LF bitstream.

- Author: see file header (`armsrc/Standalone/lf_t55copy.c`)
- License: GPLv3 (same as the Proxmark3 project)

---

## Requirements

- A Proxmark3 (tested on **PM3 Easy / PM3GENERIC**).
- The Iceman Proxmark3 firmware source tree with the ARM toolchain set up
  (`arm-none-eabi-gcc`). If you can already build stock firmware, you're ready.

---

## 1. Install the files

If you cloned this from a fork, the files are already in place. If you're adding the
mode to an existing tree, you need:

| File | Purpose |
|------|---------|
| `armsrc/Standalone/lf_t55copy.c`     | the mode implementation |
| `armsrc/Standalone/Makefile.hal`     | registers `LF_T55COPY` in the mode list |
| `armsrc/Standalone/Makefile.inc`     | build rule that selects `lf_t55copy.c` |

The two Makefiles need these entries.

**`Makefile.hal`** — add `LF_T55COPY` to the `STANDALONE_MODES` list:

```make
STANDALONE_MODES += ... LF_T55DUMP LF_T55COPY LF_MULTIHID ...
```

**`Makefile.inc`** — add the build rule:

```make
ifneq (,$(findstring WITH_STANDALONE_LF_T55COPY,$(APP_CFLAGS)))
    SRC_STANDALONE = lf_t55copy.c
endif
```

---

## 2. Configure & build

Select the standalone mode at build time with `STANDALONE=LF_T55COPY`.

```sh
cd <proxmark3-tree>
make clean                        # required when changing standalone mode
make -j STANDALONE=LF_T55COPY
```

You can also set it permanently in `Makefile.platform`:

```make
PLATFORM=PM3GENERIC
STANDALONE=LF_T55COPY
```

then just `make clean && make -j`.

To confirm which mode is compiled in, look for this line in the build banner:

```
Standalone mode:   LF_T55COPY
```

---

## 3. Flash

```sh
./pm3-flash-fullimage
```

Verify after reconnecting:

```
[usb] pm3 --> hw status
...
[#] Installed StandAlone Mode
[#]   LF T55xx raw block copy  (read source, then clone to target)
```

---

## 4. Use it

Standalone mode runs when **no client is connected**. Everything is driven by the
single button; a *hold* (~280 ms) advances each step.

| Step  | LED  | Action |
|-------|------|--------|
| READ  | **A** on | Place the **source** card on the LF antenna, hold the button. |
| —     | A ×3 blink | Source captured OK → now in WRITE state. |
| —     | **B** error blink | Read failed (no card / unsupported modulation). |
| WRITE | **D** on | Place the **blank T5577** on the antenna, hold the button. |
| —     | D ×3 blink | Clone written → back to READ state. |
| exit  | all LEDs blink | Client reconnected; shell handed back. |

Typical flow:

1. Boot with USB disconnected (or disconnect the client).
2. Hold button → read source (LED A, then A ×3).
3. Swap in the blank target.
4. Hold button → write (LED D, then D ×3).
5. Reconnect USB to return to the shell; verify with `lf t55xx dump`.

---

## Supported cards

- **FSK** family: FSK1, FSK1a, FSK2, FSK2a (HID, AWID, and most FSK prox).
- **ASK / Manchester** (EM410x-on-T5577, ASK Indala, etc.).

## Not supported

- PSK / Indala-PSK and NRZ modulations.
- Password-protected tags (read and write assume no password).
- Only page-0 blocks `0..maxblock` are copied (page 1 is read-only trace data).

---

## How it works (brief)

1. **Capture** — `T55xxReadBlock` powers the tag and samples its response into BigBuf.
2. **Demodulate on-device** — using the shared `lfdemod` primitives
   (`fskdemod` / `askdemod_ext`).
3. **Detect config** — reads block0 and locks the bit-offset by validating the
   T55x7 block0 field layout (reserved nibble = 0, valid bitrate, matching
   modulation). This is the same approach as the client's `test()`.
4. **Read data blocks** — blocks `1..maxblock` are extracted at the locked offset.
5. **Write target** — `T55xxWriteBlock` writes the data blocks first, then block0
   (config) last.

---

## Troubleshooting

**"could not detect/read source"**
- Lay the card flat, centered on the LF antenna; nudge it to find the sweet spot.
- Remove other cards / metal nearby.
- Confirm the card is FSK or ASK (with a client: `lf t55xx detect`). PSK/Indala-PSK
  and password-protected tags are not handled.

**Diagnostics.** `lf_t55copy.c` has a compile-time switch:

```c
#define T55COPY_DEBUG 1
```

When set to `1`, a failed read prints per-candidate demod bit counts and a 64-offset
dump of the demod buffer over USB (`hw status` / flasher console). Use it to see
whether demodulation is producing bits and what the block stream looks like. Set it
to `0` for normal use.

**Write didn't take.** Ensure the target is a writable **T5577** (not a read-only
EM4100), well-coupled to the antenna, and not password-locked.
