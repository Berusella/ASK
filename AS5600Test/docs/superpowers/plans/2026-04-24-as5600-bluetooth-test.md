# AS5600 Bluetooth Test Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.
>
> **AVR-specific guidance:** Engage the `atmega328p-specialist` skill for all tasks. The user has explicitly requested it for this project. It covers `Wire`/SoftwareSerial coexistence, fuses, ISR timing, avrdude/USBasp flashing, and PlatformIO quirks for bare chips.

**Goal:** Build a disposable test program that proves an AS5600 magnetic encoder is wired correctly to a bare ATmega328P-PU @ 8 MHz and reports its position/health over Bluetooth LE on demand.

**Architecture:** Single `src/main.cpp` under PlatformIO + Arduino framework. Reuses the BLE UART line-reader / dispatcher pattern verbatim from the sibling `BluetoohTest` project. Adds a tiny inline AS5600 I²C driver (`Wire` on PC4/PC5, hardware TWI, 100 kHz) and three sensor commands: `?`, `STATUS`, `HELP`. No dynamic allocation, no `String`, no extra libraries beyond `Wire` and `SoftwareSerial` (both in the Arduino AVR core). Verification is manual against physical hardware — there are no on-target unit tests, so the TDD cycle in this plan is "write code → build → flash → exercise from a BLE terminal → confirm expected reply". Each task ends with a concrete manual checkpoint instead of `git commit` because the repository is not git-initialised.

**Tech Stack:** ATmega328P-PU (DIP-28) · internal 8 MHz RC · PlatformIO · Arduino framework · `Wire` · `SoftwareSerial` · USBasp programmer · HM-10 / MLT-BT05 BLE-UART · AMS AS5600 (I²C, fixed addr `0x36`)

**Spec:** `firmware/AS5600Test/docs/superpowers/specs/2026-04-24-as5600-bluetooth-test-design.md`

**Reference:** `firmware/BluetoohTest/src/main.cpp` (known-good BLE UART skeleton)

---

## File structure

| File | Responsibility |
|------|----------------|
| `firmware/AS5600Test/platformio.ini` | Chip target, 8 MHz fuse set, USBasp programmer, 9600 monitor baud. One env, no variants. |
| `firmware/AS5600Test/src/main.cpp` | Everything else: setup, SoftwareSerial instance, line buffer, command dispatcher, inline AS5600 driver (3 read helpers), `loop()`. |

No separate header files. Inline-everything is appropriate here: the driver is <80 lines, used in one place, and keeping it inline matches the `BluetoohTest` precedent and avoids PlatformIO library-discovery quirks.

---

## Hardware prerequisites (checklist before flashing)

Before starting Task 5 (first flash), confirm:

- [ ] AS5600 SDA wired to **ATmega pin 27** (PC4). *This is the corrected wiring — on the prototype it was previously on pin 28.*
- [ ] AS5600 SCL wired to **ATmega pin 28** (PC5). *Previously on pin 27.*
- [ ] AS5600 VCC to 5 V rail, GND to common ground, DIR pin tied to GND.
- [ ] I²C pull-ups present (either on the AS5600 breakout, or external 4.7 kΩ on SDA and SCL to VCC).
- [ ] BLE module unchanged from `BluetoohTest` wiring: module-TX → ATmega pin 13 (PD7), module-RX → ATmega pin 14 (PB0), VCC to 5 V rail, GND common.
- [ ] USBasp connected to the ATmega's ISP header (MISO/MOSI/SCK/RESET/VCC/GND).

---

## Task 1: Scaffold the project and verify an empty build

**Files:**
- Create: `firmware/AS5600Test/platformio.ini`
- Create: `firmware/AS5600Test/src/main.cpp`

- [ ] **Step 1: Create `platformio.ini`**

Write exactly this content (identical to `BluetoohTest/platformio.ini`):

```ini
[env:atmega328p_8mhz]
platform = atmelavr
board = ATmega328P
framework = arduino
board_build.f_cpu = 8000000L

; Fuses for internal 8 MHz RC, no CKDIV8, BOD off.
; Only applied when running `pio run -t fuses`.
board_fuses.lfuse = 0xE2
board_fuses.hfuse = 0xD9
board_fuses.efuse = 0xFF

; --- Flashing ---
upload_protocol = usbasp
upload_flags =
    -P usb
    -B8

monitor_speed = 9600
```

Notes: `board = ATmega328P` (bare chip), **not** `uno` which implies 16 MHz + bootloader. `-B8` sets USBasp SCK period to 8 µs — needed because the fresh fuse default is an 8 MHz / 8 = 1 MHz internal clock, and USBasp's default SCK is too fast for that. After the fuses are written once, `-B8` is still harmless.

- [ ] **Step 2: Create a minimal `src/main.cpp`**

```cpp
#include <Arduino.h>

void setup() {}
void loop() {}
```

- [ ] **Step 3: Build the project**

```bash
cd firmware/AS5600Test
pio run
```

Expected: `[SUCCESS]`, zero warnings, a `.pio/build/atmega328p_8mhz/firmware.hex` file produced.

- [ ] **Step 4: Checkpoint**

Confirm `firmware.hex` exists. Do not flash yet — we have nothing useful to run.

---

## Task 2: Port the BLE UART skeleton from `BluetoohTest`

**Files:**
- Modify: `firmware/AS5600Test/src/main.cpp` (full replacement)

This task brings over the line reader, dispatcher frame, and `READY` greeting — stripping out the LED commands from the reference because we don't have an LED on this board.

- [ ] **Step 1: Replace `src/main.cpp` with the BLE skeleton**

```cpp
#include <Arduino.h>
#include <SoftwareSerial.h>

static constexpr uint8_t  PIN_BT_RX  = 7;   // SoftSerial RX — module TX → MCU PD7
static constexpr uint8_t  PIN_BT_TX  = 8;   // SoftSerial TX — MCU PB0 → module RX
static constexpr uint32_t BT_BAUD    = 9600;
static constexpr uint8_t  LINE_BUF_SIZE = 32;

SoftwareSerial btSerial(PIN_BT_RX, PIN_BT_TX);

static char    lineBuf[LINE_BUF_SIZE];
static uint8_t lineLen = 0;
static bool    overflowed = false;

static bool equalsIgnoreCase(const char *a, const char *b) {
    while (*a && *b) {
        char ca = *a, cb = *b;
        if (ca >= 'a' && ca <= 'z') ca = (char)(ca - 'a' + 'A');
        if (cb >= 'a' && cb <= 'z') cb = (char)(cb - 'a' + 'A');
        if (ca != cb) return false;
        a++; b++;
    }
    return *a == '\0' && *b == '\0';
}

// Drop any bytes currently in the SoftwareSerial RX buffer. Called after
// every reply to discard phantom bytes latched by crosstalk between
// adjacent PB0 (TX) and PD7 (RX) pins during the TX burst.
static void drainRx() {
    while (btSerial.available() > 0) {
        (void)btSerial.read();
    }
}

static void handleLine(const char *line) {
    btSerial.print(F("ERR UNKNOWN: '"));
    btSerial.print(line);
    btSerial.print(F("'\r\n"));
    drainRx();
}

static void resetLine() {
    lineLen = 0;
    lineBuf[0] = '\0';
    overflowed = false;
}

static void pumpSerial() {
    while (btSerial.available() > 0) {
        char c = (char)btSerial.read();

        if (c == '\r' || c == '\n') {
            if (overflowed) {
                btSerial.print(F("ERR OVERFLOW\r\n"));
                drainRx();
                resetLine();
                continue;
            }
            if (lineLen == 0) continue;  // Ignore empty lines (CRLF).
            lineBuf[lineLen] = '\0';
            handleLine(lineBuf);
            resetLine();
            continue;
        }

        if (overflowed) continue;

        if (lineLen >= LINE_BUF_SIZE - 1) {
            overflowed = true;
            continue;
        }

        lineBuf[lineLen++] = c;
    }
}

void setup() {
    btSerial.begin(BT_BAUD);
    resetLine();
    btSerial.print(F("READY\r\n"));
}

void loop() {
    pumpSerial();
}
```

- [ ] **Step 2: Build**

```bash
pio run
```

Expected: `[SUCCESS]`, no warnings. Flash usage roughly 3–4 KB.

- [ ] **Step 3: Checkpoint — build-only milestone**

No flashing yet; Task 5 handles the first flash. Keep going.

---

## Task 3: Add the AS5600 driver (three read helpers)

**Files:**
- Modify: `firmware/AS5600Test/src/main.cpp`

- [ ] **Step 1: Add `#include <Wire.h>` near the top**

At the top of `src/main.cpp`, alongside the existing includes:

```cpp
#include <Arduino.h>
#include <SoftwareSerial.h>
#include <Wire.h>
```

- [ ] **Step 2: Add AS5600 register and address constants**

Insert after the existing `static constexpr` block:

```cpp
static constexpr uint8_t AS5600_ADDR       = 0x36;
static constexpr uint8_t AS5600_REG_STATUS = 0x0B;  // bit3 MD, bit4 ML, bit5 MH
static constexpr uint8_t AS5600_REG_ANGLE_H = 0x0E; // ANGLE (filtered) high byte
// ANGLE low byte is at 0x0F; read as 2 bytes.
static constexpr uint8_t AS5600_REG_AGC    = 0x1A;  // 0-255

static constexpr uint32_t I2C_CLOCK_HZ = 100000;    // standard mode
```

- [ ] **Step 3: Add three driver functions**

Insert before `handleLine()`:

```cpp
// Common helper: point AS5600 at `reg`, then read `nBytes` into `buf`.
// Returns true on success. Any I2C error (NACK, timeout) → false.
static bool as5600_readRegs(uint8_t reg, uint8_t *buf, uint8_t nBytes) {
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(reg);
    // endTransmission(false) issues a repeated start — AS5600 requires it.
    uint8_t err = Wire.endTransmission(false);
    if (err != 0) return false;

    uint8_t got = Wire.requestFrom((uint8_t)AS5600_ADDR, nBytes);
    if (got != nBytes) return false;

    for (uint8_t i = 0; i < nBytes; i++) {
        buf[i] = (uint8_t)Wire.read();
    }
    return true;
}

static bool as5600_readAngle(uint16_t &out) {
    uint8_t b[2];
    if (!as5600_readRegs(AS5600_REG_ANGLE_H, b, 2)) return false;
    out = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];   // 12-bit, 0..4095
    return true;
}

static bool as5600_readStatus(uint8_t &out) {
    return as5600_readRegs(AS5600_REG_STATUS, &out, 1);
}

static bool as5600_readAgc(uint8_t &out) {
    return as5600_readRegs(AS5600_REG_AGC, &out, 1);
}
```

- [ ] **Step 4: Initialise `Wire` in `setup()`**

Change `setup()` to:

```cpp
void setup() {
    Wire.begin();
    Wire.setClock(I2C_CLOCK_HZ);

    btSerial.begin(BT_BAUD);
    resetLine();
    btSerial.print(F("READY\r\n"));
}
```

- [ ] **Step 5: Build**

```bash
pio run
```

Expected: `[SUCCESS]`. Flash usage jumps ~1 KB from the `Wire` library.

- [ ] **Step 6: Checkpoint**

Build only. The driver exists but no command uses it yet. Continue to Task 4.

---

## Task 4: Wire the three commands into the dispatcher

**Files:**
- Modify: `firmware/AS5600Test/src/main.cpp` (replace `handleLine`)

- [ ] **Step 1: Replace `handleLine` with the full dispatcher**

```cpp
static void replyAngle() {
    uint16_t raw;
    if (!as5600_readAngle(raw)) {
        btSerial.print(F("ERR I2C\r\n"));
        drainRx();
        return;
    }
    // Convert to degrees with one decimal place without using float prints
    // (SoftwareSerial + %f is heavy). deg10 = raw * 3600 / 4096 → 0..3599.
    uint16_t deg10 = (uint32_t)raw * 3600UL / 4096UL;
    uint16_t whole = deg10 / 10;
    uint8_t  frac  = deg10 % 10;

    btSerial.print(F("ANGLE="));
    btSerial.print(raw);
    btSerial.print(F(" DEG="));
    btSerial.print(whole);
    btSerial.print('.');
    btSerial.print(frac);
    btSerial.print(F("\r\n"));
    drainRx();
}

static void replyStatus() {
    uint8_t status;
    uint8_t agc;
    if (!as5600_readStatus(status) || !as5600_readAgc(agc)) {
        btSerial.print(F("ERR I2C\r\n"));
        drainRx();
        return;
    }
    bool md = (status & (1 << 5)) != 0;   // magnet detected
    bool ml = (status & (1 << 4)) != 0;   // magnet too weak (too far)
    bool mh = (status & (1 << 3)) != 0;   // magnet too strong (too close)

    btSerial.print(F("MAG="));
    if (!md)       btSerial.print(F("NONE"));
    else if (mh)   btSerial.print(F("HIGH"));
    else if (ml)   btSerial.print(F("LOW"));
    else           btSerial.print(F("OK"));

    btSerial.print(F(" AGC="));
    btSerial.print(agc);
    btSerial.print(F("\r\n"));
    drainRx();
}

static void replyHelp() {
    btSerial.print(F("CMDS: ? STATUS HELP\r\n"));
    drainRx();
}

static void handleLine(const char *line) {
    if (equalsIgnoreCase(line, "?")) {
        replyAngle();
        return;
    }
    if (equalsIgnoreCase(line, "STATUS")) {
        replyStatus();
        return;
    }
    if (equalsIgnoreCase(line, "HELP")) {
        replyHelp();
        return;
    }
    btSerial.print(F("ERR UNKNOWN: '"));
    btSerial.print(line);
    btSerial.print(F("'\r\n"));
    drainRx();
}
```

Note on the status bit positions: the AS5600 datasheet numbers them MD=bit5, ML=bit4, MH=bit3 inside register `0x0B`. Confirm by reading the datasheet table "Register STATUS (0x0B)" before flashing — this is exactly the kind of off-by-one bit that the `atmega328p-specialist` should sanity-check. If the test at Step 4 in Task 6 shows `HIGH` when you'd expect `LOW` (or vice versa), swap the three bit numbers here.

- [ ] **Step 2: Build**

```bash
pio run
```

Expected: `[SUCCESS]`. No warnings. Total flash should be comfortably under 8 KB.

- [ ] **Step 3: Checkpoint**

Build succeeded. Code is complete. Next step is the first flash.

---

## Task 5: Fuse write (first time only) and initial flash

- [ ] **Step 1: Verify programmer connection**

```bash
pio pkg exec -- avrdude -c usbasp -p m328p -B8 -n
```

Expected: prints the device signature (e.g. `Device signature = 0x1e950f`) and `avrdude done. Thank you.` If you get `could not find USB device "USBasp"`, check cabling / Zadig driver before proceeding.

- [ ] **Step 2: Write fuses (skip if already at 8 MHz internal, no CKDIV8)**

```bash
pio run -t fuses
```

Expected output includes lines writing LFUSE=0xE2, HFUSE=0xD9, EFUSE=0xFF, each verified. After this the chip runs at 8 MHz from internal RC — matches `f_cpu = 8000000L`.

If fuses were already correct (e.g. you ran the `BluetoohTest` fuses step on this same chip), you can skip this step.

- [ ] **Step 3: Flash the program**

```bash
pio run -t upload
```

Expected: `Writing | ... | 100%`, `Reading | ... | 100%`, `avrdude done. Thank you.`

- [ ] **Step 4: Checkpoint — `READY` greeting**

Open a BLE terminal app on the phone (*Serial Bluetooth Terminal* → BLE tab, or nRF Connect with notifications enabled on characteristic `FFE1` inside service `FFE0`). Connect to the module.

Expected: within ~1 s you see `READY` on the phone. If not, the problem is in the BLE path, not AS5600 — go back and compare against `BluetoohTest`, which must still work.

---

## Task 6: Manual acceptance tests (the 12-point checklist)

The spec defines 12 manual acceptance checks. Each is a checkbox here. Execute in order; a failure at any point stops the run and sends you to the troubleshooting notes at the end.

- [ ] **AT-1: Build.** `pio run` → `[SUCCESS]`, no warnings. (Already done in Task 4.)
- [ ] **AT-2: Greeting.** Covered in Task 5 Step 4.
- [ ] **AT-3: No magnet.** Remove any magnet. Send `STATUS`. Expected reply contains `MAG=NONE`.
- [ ] **AT-4: Magnet OK.** Place the diametrically-magnetised disc ~1 mm above the chip, centred. Send `STATUS`. Expected: `MAG=OK AGC=<mid-range ~60–180>`.
- [ ] **AT-5: Magnet too far.** Lift magnet to ~5 mm. Send `STATUS`. Expected: `MAG=LOW`.
- [ ] **AT-6: Magnet too close.** Press magnet onto chip surface. Send `STATUS`. Expected: `MAG=HIGH`.
- [ ] **AT-7: Angle readout.** Return magnet to OK position. Send `?`. Expected: `ANGLE=<0-4095> DEG=<0.0-359.9>`.
- [ ] **AT-8: Rotation sweep.** Rotate magnet slowly through a full 360°, sending `?` every ~45°. Expected: readings traverse the full 0–4095 range monotonically and wrap around once.
- [ ] **AT-9: Unknown command.** Send `FOO`. Expected: `ERR UNKNOWN: 'FOO'`.
- [ ] **AT-10: Overflow.** Send 40 printable characters without a newline, then a newline. Expected next reply: `ERR OVERFLOW`.
- [ ] **AT-11: I²C fault.** With power on, briefly disconnect SDA (pin 27 wire). Send `?`. Expected: `ERR I2C` (no hang). Reconnect SDA → subsequent `?` returns a normal reading.
- [ ] **AT-12: Stability.** Run a free-form 2-minute session with 30+ mixed commands. Expected: no dropped replies, no hangs, no garbage characters.

All 12 passing ⇒ firmware is accepted. The AS5600 driver (the three `as5600_read*` functions) is now known-good and can be lifted verbatim into the real `input_device` firmware.

---

## Troubleshooting notes

- **`ERR I2C` on every `?`:** Almost always wiring. Verify (a) SDA on pin 27, SCL on pin 28 — not swapped; (b) pull-ups present; (c) AS5600 VCC and GND connected. Scan the bus with a quick sanity sketch or by running a one-off `avrdude -c usbasp -p m328p -U eeprom:r:-:h` to confirm the MCU itself is healthy.
- **`MAG=LOW` at what feels like a correct distance:** The AS5600 wants a very small gap (<3 mm for the stock 6 mm disc). Try moving closer.
- **`MAG=HIGH` for any magnet position:** Probable bit-position mistake in `replyStatus`. The datasheet is authoritative — re-check STATUS register layout (MD/ML/MH bits).
- **Garbage or dropped characters on the BLE link but `READY` appears fine:** Re-check the `BluetoohTest` project still works on this chip; if it does, the BLE link is innocent and the problem is in the new code (most likely a long blocking call in `replyAngle`/`replyStatus` starving SoftwareSerial — there shouldn't be any, but a stray `delay()` would do it).
- **Build works but flash fails with "target doesn't answer":** USBasp SCK too fast. Confirm `-B8` is in `upload_flags`. If chip is fresh from the factory, fuses are set for 1 MHz internal and SCK must be ≤ 250 kHz, i.e. `-B8` or higher.

---

## Self-review notes

Coverage check against the spec:

| Spec section                       | Covered by                         |
|------------------------------------|------------------------------------|
| Hardware table / pin mapping       | Hardware prerequisites checklist + Task 1 platformio.ini |
| `setup()` components               | Task 3 Step 4 |
| AS5600 driver (3 helpers)          | Task 3 Steps 2–3 |
| Line reader                        | Task 2 |
| Command dispatcher (`?`, `STATUS`, `HELP`, unknown, I²C err) | Task 4 |
| `loop()` non-blocking pump         | Task 2 |
| Data flow diagram                  | Implicit in Tasks 2 + 4 |
| Concurrency (SoftSerial + TWI)     | `Wire.setClock(100000)` in Task 3 Step 4 + absence of blocking calls |
| `platformio.ini`                   | Task 1 |
| 12-point acceptance test plan      | Task 6 |

No placeholders. No "TBD", no "handle appropriately", no code blocks that reference undefined identifiers. All identifier names (`as5600_readAngle`, `as5600_readStatus`, `as5600_readAgc`, `as5600_readRegs`, `replyAngle`, `replyStatus`, `replyHelp`, `handleLine`, `pumpSerial`, `drainRx`, `resetLine`, `equalsIgnoreCase`) are consistent between declaration and use.
