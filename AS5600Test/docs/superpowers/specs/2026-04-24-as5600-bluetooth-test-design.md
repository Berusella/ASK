# AS5600 Magnetic Encoder BLE Test Program — Design

**Date:** 2026-04-24
**Target:** bare ATmega328P-PU (DIP-28), internal 8 MHz RC oscillator
**Toolchain:** PlatformIO + Arduino framework
**Sensor:** AMS AS5600 12-bit magnetic rotary encoder (I²C, fixed address `0x36`)
**BLE link:** reused from the `BluetoohTest` project — HM-10 / MLT-BT05
(Botland MOD-09515) on SoftwareSerial pins PD7/PB0 @ 9600 8N1

## Goal

Prove that an AS5600 is wired correctly to the ATmega328P and that both the
sensor and the BLE link work end-to-end, by letting a phone (via a BLE
terminal app) query the magnet's angular position and the sensor's
magnet-health status on demand.

The firmware is a **disposable test program**, intentionally isolated from
the future `input_device` firmware. Once all acceptance checks pass, the
AS5600 driver code becomes a known-good building block for the real
project.

## Hardware

| Signal                 | MCU pin (DIP) | AVR name | Notes                                        |
|------------------------|---------------|----------|----------------------------------------------|
| AS5600 SDA             | 27            | PC4      | hardware TWI; 4.7 kΩ pull-up to VCC¹         |
| AS5600 SCL             | 28            | PC5      | hardware TWI; 4.7 kΩ pull-up to VCC¹         |
| AS5600 VCC             | —             | —        | 5 V (breakout board has on-module LDO)       |
| AS5600 GND             | —             | —        | common ground                                |
| AS5600 DIR             | —             | —        | tied to GND (CCW-positive) for the test      |
| BLE module TX → MCU RX | 13            | PD7      | SoftwareSerial RX (PCINT23)                  |
| MCU TX → BLE module RX | 14            | PB0      | SoftwareSerial TX                            |
| HW USART (unused)      | 2, 3          | PD0/PD1  | reserved for future debug                    |
| Clock                  | internal 8 MHz RC       |            | no crystal                               |

¹ Most AS5600 breakout boards already include 10 kΩ pull-ups on SDA/SCL.
If yours does, skip the external 4.7 kΩ; the parallel combination is
still well within I²C spec.

**I²C addressing:** The AS5600 has a fixed address `0x36`. There are no
address-select pins, so only one AS5600 can share a single I²C bus. This
is a test program with a single sensor, so the limitation does not apply
here. Multi-sensor designs are discussed below in "Future work".

**Magnet:** diametrically-magnetized 6 mm disc, centered over the chip
die at 0.5–3 mm. Outside that gap range the AS5600 reports `ML` (too far)
or `MH` (too close) in its status register.

**Why hardware TWI (not software I²C):** The ATmega328P's TWI peripheral
is hard-wired inside the chip to PC4/PC5. Using it keeps the code small,
coexists cleanly with SoftwareSerial (different peripherals, different
pins, different ISRs), and matches every AS5600 reference online. The
current prototype wiring had SDA/SCL swapped; this is resolved by moving
two wires on the breadboard before bring-up.

## Software architecture

Single file, `src/main.cpp`, PlatformIO + Arduino framework. No dynamic
allocation, no `String` class. Line reader and dispatcher reuse the
pattern from `BluetoohTest/src/main.cpp` verbatim.

### Components

1. **`setup()`**
   - `Wire.begin()` — joins the I²C bus as master on PC4/PC5.
   - `Wire.setClock(100000)` — standard-mode 100 kHz; safe at F_CPU = 8 MHz
     with SoftwareSerial running.
   - `SoftwareSerial btSerial(7, 8)` @ 9600 8N1.
   - Emits `READY\r\n` on the BLE link.

2. **AS5600 driver** — inline in `main.cpp`, no separate library:
   - `bool as5600_readAngle(uint16_t &out)` — reads registers `0x0E`/`0x0F`
     (filtered `ANGLE`), returns 12-bit value 0–4095 in `out`. Returns
     `false` on I²C error.
   - `bool as5600_readStatus(uint8_t &out)` — reads register `0x0B`,
     returns the raw status byte (bits `MD`, `ML`, `MH`).
   - `bool as5600_readAgc(uint8_t &out)` — reads register `0x1A` (0–255).
   - Each function performs a two-phase I²C transaction:
     `beginTransmission(0x36)` → register pointer → `endTransmission(false)`
     (repeated start) → `requestFrom(0x36, N)`.
   - `endTransmission` return value is checked; non-zero → function
     returns `false`, no further bus activity in that call.

3. **Line reader** — identical to `BluetoohTest`: 32-byte fixed `char`
   buffer, accumulates until `\r` or `\n`. Empty lines ignored. Buffer
   full without terminator → discard buffer and reply `ERR OVERFLOW`.

4. **Command dispatcher** — case-insensitive:

   | Command  | Reply                                                   |
   |----------|---------------------------------------------------------|
   | `?`      | `ANGLE=<0-4095> DEG=<0.0-359.9>`                        |
   | `STATUS` | `MAG=OK\|LOW\|HIGH\|NONE AGC=<0-255>`                   |
   | `HELP`   | one line listing the three commands                     |
   | other    | `ERR UNKNOWN: '<line>'`                                 |
   | I²C fail | `ERR I2C`                                               |

   Status interpretation (from register `0x0B`):
   - `MD=1, ML=0, MH=0` → `OK`
   - `MD=1, ML=1`       → `LOW`  (magnet too far)
   - `MD=1, MH=1`       → `HIGH` (magnet too close)
   - `MD=0`             → `NONE` (no magnet detected — legitimate state,
     not an error)

5. **`loop()`** — pumps the line reader; no blocking delays; no periodic
   sampling. All reads are on-demand, driven by the phone.

### Data flow

```
phone ──BLE (FFE1)──> BT module ──UART@9600──> PD7 (SoftSerial RX)
                                                   │
                                                   ▼
                                             line buffer ──► dispatcher
                                                                │
                                                                ▼
                                                  Wire txn ──► AS5600 @ 0x36
                                                   (PC4/PC5)        │
                                                                    ▼
                                                         registers 0x0B,
                                                         0x0E–0x0F, 0x1A
                                                                    │
                                                                    ▼
                                                       reply string ──► PB0 (SoftSerial TX)
                                                                        │
                                                      BT module <──UART─┘
                                                          │
                                                          └──BLE (FFE1 notify)──► phone
```

### Concurrency

SoftwareSerial and TWI share the CPU but use different peripherals and
different pins. A BLE byte arriving mid-I²C-transaction is buffered by
SoftwareSerial's PCINT handler and read out by the line reader on the
next loop iteration. No interrupts need to be disabled around a `Wire`
transaction at 100 kHz and F_CPU = 8 MHz.

### Baud

9600 8N1 — factory default for HM-10 / MLT-BT05 clones, matching the
existing `BluetoohTest` setup.

### Out of scope (YAGNI)

- Streaming / periodic sampling modes
- Writing AS5600 configuration registers (`ZPOS`, `MPOS`, `CONF`, `MANG`)
- The one-shot `BURN_ANGLE` / `BURN_SETTING` commands
- Raw vs filtered angle toggle (registers `0x0C`/`0x0D` vs `0x0E`/`0x0F`)
- `MAGNITUDE` register (`0x1B`)
- Debug output on the hardware USART
- On-target unit tests

## Project layout

```
firmware/AS5600Test/
├── platformio.ini
├── src/
│   └── main.cpp
└── docs/superpowers/specs/
    └── 2026-04-24-as5600-bluetooth-test-design.md
```

## `platformio.ini`

Identical to `BluetoohTest/platformio.ini` — same chip, fuses, programmer,
baud. No extra library dependencies; `Wire` and `SoftwareSerial` are in
the Arduino AVR core.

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

## Acceptance / manual test plan

Verification is manual — no on-target unit tests.

1. **Build** — `pio run` succeeds, no warnings.
2. **Greeting** — open a BLE terminal (Serial Bluetooth Terminal → BLE
   tab, or nRF Connect with notifications enabled on characteristic
   `FFE1` within service `FFE0`), connect to the module, observe `READY`
   within ~1 s.
3. **No magnet** — with no magnet present, `STATUS` → reply contains
   `MAG=NONE`.
4. **Magnet detected (OK)** — place magnet ~1 mm above the chip →
   `STATUS` → `MAG=OK AGC=<mid-range, ~60–180>`.
5. **Magnet too far** — lift magnet to ~5 mm → `STATUS` → `MAG=LOW`.
6. **Magnet too close** — press magnet onto the chip surface → `STATUS`
   → `MAG=HIGH`.
7. **Angle readout** — with magnet `OK`, `?` → reply of form
   `ANGLE=<0-4095> DEG=<0.0-359.9>`.
8. **Rotation sweep** — rotate magnet slowly through 360°; successive
   `?` readings traverse the full 0–4095 range monotonically and wrap.
9. **Unknown command** — `FOO` → `ERR UNKNOWN: 'FOO'`.
10. **Overflow** — send 40 chars without newline, then a newline →
    next response is `ERR OVERFLOW`.
11. **I²C fault** — disconnect SDA mid-session; next `?` → `ERR I2C`,
    MCU does not hang; reconnecting SDA restores normal operation.
12. **Stability** — 2-minute session, 30+ mixed commands, no dropped
    replies, no hangs.

All 12 passing ⇒ AS5600 wiring, driver, and BLE link are all proven
good, and the driver code is ready to be lifted into the `input_device`
firmware.

## Future work (out of scope here)

- **Multiple AS5600s.** Because the I²C address is fixed at `0x36`, more
  than one AS5600 cannot share a single bus. Options for the real
  `input_device` firmware: (a) a TCA9548A I²C multiplexer (one mux, up
  to 8 sensors, all on `0x36`); (b) the AS5600L variant with a
  programmable address; (c) additional software-I²C buses on other pin
  pairs (e.g., PC2/PC3), at the cost of CPU time per read.
- **Streaming mode** once a host-side logger/plot pipeline exists.
- **Configuration burn** (`ZPOS` / `MPOS` / `CONF`) once the mechanical
  zero is finalized on the real device.
