# Board ↔ Host Sync Design — ASK Firmware

**Date:** 2026-05-11
**Scope:** Connect `FinalCode/ask.py` (PyOpenGL 3D hand renderer) to the ATmega328P-based 4-sensor board (`AS5600Test/`) over Bluetooth serial so finger curl in the 3D model tracks four AS5600 magnetic encoders in real time. Add a hardware button for two-step calibration. Show errors on screen, treat a faulted sensor's angle as 0.

## 1. Architecture

```
[4× AS5600] --SoftI2C--> [ATmega328P] --SoftSerial 9600 + BT module--> [PC: ask.py]
                              ^
                          [Button PB1 / DIP-15 / Arduino D9]
```

**Board (ATmega328P)** owns all sensor math:
- 4 multi-turn integrators (one per AS5600) updated every loop iteration by detecting wrap of the 12-bit raw angle.
- Per-finger calibration state (`UNCAL` / `OPEN_CAPTURED` / `ACTIVE`) plus stored open & closed multi-turn endpoints.
- Button on PB1 (DIP-15, Arduino D9) with debounce; press advances the calibration FSM for every healthy sensor (faulted sensors stay in their current state).
- Streams one compact frame every ~33 ms (~30 Hz). No request/response.

**Host (`ask.py`)** is a pure renderer:
- Background thread reads frames from the COM port; main thread samples the latest snapshot each frame.
- Parses normalized curl 0–1000 per finger → maps to the existing per-finger curl pipeline.
- Pygame overlay shows calibration prompts and per-finger fault labels.
- Keyboard control is kept as a fallback when serial is not connected; the thumb is always keyboard-controlled.

**Digit mapping (locked):**
- M1 → fore finger (`_fi`=3)
- M2 → middle (`_fi`=2)
- M3 → ring (`_fi`=1)
- M4 → little (`_fi`=0)
- Thumb: keyboard-only, no sensor.

## 2. Wire Protocol

### 2.1 Board → Host (streamed, ~30 Hz)

```
A,<f1>,<f2>,<f3>,<f4>,<s1><s2><s3><s4>,<cal>\n
```

- `f1..f4`: normalized curl, integer **0…1000**, where 0 = "open" endpoint, 1000 = "closed" endpoint. Clamped. For any sensor not in `ACTIVE` state, the board sends `0`.
- `s1..s4`: a single ASCII char per sensor, in fixed position (4 chars, no separator):
  - `O` = OK
  - `N` = no magnet (`MAG=NONE`)
  - `W` = weak (`MAG=LOW`)
  - `H` = too strong (`MAG=HIGH`)
  - `I` = I2C error
  - `U` = uncalibrated (state `UNCAL` or `OPEN_CAPTURED`, sensor otherwise healthy)
- `cal`: overall calibration phase derived from the per-sensor states:
  - `U` = no healthy sensor has captured open yet → prompt: "Open your hand and press the button"
  - `O` = at least one sensor has captured open, none yet active → prompt: "Now close your hand and press the button"
  - `A` = all healthy sensors are active → no prompt
  - `M` = mixed (some active, some still waiting because of faults during capture) → prompt: "Some sensors still need calibration"

Example: `A,0,742,1000,15,OOON,A\n` → fore=0%, middle=74.2%, ring=100%, little=1.5%; little has no magnet; remaining sensors are calibrated and active.

### 2.2 Host → Board (optional, low rate)

- `ZERO\n` → equivalent to a physical button press; advances the per-sensor FSM identically.
- `PING\n` → board replies with `PONG\n` (sanity-check the link from a serial monitor).
- The legacy `?`, `STATUS`, `HELP` commands from the prototype are removed; the stream frame carries everything they returned.

### 2.3 Framing and robustness

- Lines delimited by `\n`. Host discards any line that does not start with `A,` and have the expected field count. Partial / garbled lines are skipped; previous snapshot is retained.
- Boot banner `READY\n` is emitted once on board reset and is not in the `A,` schema, so the host parser ignores it naturally.

### 2.4 Bandwidth budget

A typical frame is ~25 bytes. At 9600 baud SoftwareSerial with 10 bits/byte that is ~38 frames/s of raw capacity. We target **30 Hz** (period 33 ms) for jitter headroom. Higher rates would require reconfiguring the Bluetooth module baud — out of scope here.

## 3. Board Firmware

### 3.1 Project layout

Stay in `AS5600Test/`. `src/main.cpp` is rewritten; the prototype's request/response code paths are removed.

### 3.2 Compile-time configuration (top of `main.cpp`)

- Existing pin map for the four `SoftwareWire` buses and the `SoftwareSerial` Bluetooth link is unchanged.
- `PIN_BUTTON = 9` (Arduino D9 = PB1 = DIP-15), configured `INPUT_PULLUP`, active LOW.
- `STREAM_PERIOD_MS = 33`.
- `DEBOUNCE_MS = 25`.
- `WRAP_THRESHOLD = 2048` (half-scale, for 12-bit wrap detection).

### 3.3 Per-sensor state

```cpp
struct Sensor {
    SoftwareWire *bus;
    int32_t  turns;          // signed turn counter
    uint16_t lastRaw;        // last good raw (0..4095), for wrap detection
    bool     hasLastRaw;     // false until first good read after a fault
    int32_t  openAbs;        // calibration: open endpoint (turns*4096 + raw)
    int32_t  closedAbs;      // calibration: closed endpoint
    enum { UNCAL, OPEN_CAPTURED, ACTIVE } cal;
    char     status;         // 'O' 'N' 'W' 'H' 'I' 'U' for the wire format
};
```

There are four instances, one per AS5600 bus, in fixed order (`sensors[0]` = M1 = fore, …, `sensors[3]` = M4 = little).

### 3.4 Main loop (no `delay`)

Every iteration:

1. **Read all 4 sensors.** For each, read the status register first → derive `MAG` health; if healthy, read the 12-bit angle. Update the integrator with the wrap rule:
   ```
   delta = raw − lastRaw
   if delta >  +WRAP_THRESHOLD: turns--
   if delta <  −WRAP_THRESHOLD: turns++
   lastRaw = raw; hasLastRaw = true
   abs = turns * 4096 + raw
   ```
   On I2C fault or `MAG=NONE`, set `hasLastRaw = false` so the next good read re-anchors without a spurious wrap, and set `status` to `N`/`W`/`H`/`I`.

2. **Poll the button.** Edge-detect on press only, with `DEBOUNCE_MS` debounce. On a confirmed press → `advanceCalibration()`.

3. **Drain incoming serial commands** (`ZERO`, `PING`) using the prototype's line-buffer logic, trimmed.

4. **Emit a stream frame** if `millis() − lastTx ≥ STREAM_PERIOD_MS`. For `ACTIVE` sensors:
   ```
   span = closedAbs − openAbs;          // signed, non-zero by construction
   num  = (abs − openAbs) * 1000;
   curl = clamp(num / span, 0, 1000);
   ```
   For non-`ACTIVE` sensors, curl = 0. Build `A,...\n` and write it.

### 3.5 `advanceCalibration()` — per-sensor independent FSM

For each sensor independently:
- Healthy sensor in `UNCAL` → snapshot `openAbs = abs`; transition to `OPEN_CAPTURED`. `status` becomes `U`.
- Healthy sensor in `OPEN_CAPTURED` → snapshot `closedAbs = abs`. If `closedAbs == openAbs` (no movement between presses), stay in `OPEN_CAPTURED`. Otherwise transition to `ACTIVE`; `status` becomes `O`.
- Healthy sensor in `ACTIVE` → restart cycle: transition to `UNCAL` and immediately snapshot `openAbs = abs` (so a third press in `ACTIVE` becomes the new "open" capture in one motion).
- Unhealthy sensor: state unchanged. It will catch up on the next press when healthy.

### 3.6 Determining the `cal` field

```
healthy_states = [s.cal for s in sensors if s.status in healthy_chars]
if every healthy state == ACTIVE and there is at least one healthy:  'A'
elif every state == UNCAL:                                           'U'
elif any state == ACTIVE:                                            'M'
else:                                                                'O'
```

### 3.7 Code removed from prototype

`replyAngleFor`, `replyAngle`, `replyStatusFor`, `replyStatus`, `replyHelp`, the deg10 math, and the `?`/`STATUS`/`HELP` branches in `handleLine`. The line buffer, `drainRx`, and overflow handling are kept and reused for `ZERO`/`PING`.

## 4. Host (`ask.py`)

### 4.1 Module split

- `ask.py` — entry point, pygame/OpenGL loop, overlay drawing (existing code stays, lightly modified).
- `board_link.py` *(new)* — owns the serial port, parser, thread-safe latest-snapshot.
- `hand_driver.py` *(new)* — translates a snapshot into calls on `Hand`.

### 4.2 `board_link.py` interface

```python
@dataclass(frozen=True)
class Snapshot:
    curls: tuple[int, int, int, int]              # 0..1000, indexed M1..M4
    statuses: tuple[str, str, str, str]           # 'O'/'N'/'W'/'H'/'I'/'U'
    cal_phase: str                                # 'U'/'O'/'A'/'M'
    connected: bool                               # False until first valid frame
    last_frame_ms: int                            # for stale-link detection


class BoardLink:
    def __init__(self, port: str, baud: int = 9600): ...
    def start(self) -> None: ...
    def stop(self) -> None: ...
    def snapshot(self) -> Snapshot: ...           # never blocks
```

The frame parser is split out as a pure function `parse_frame(line: str) -> Snapshot | None` so it is unit-testable without a port.

### 4.3 Reader thread behavior

- Opens the COM port with a 50 ms read timeout so `stop()` returns promptly.
- Reads line-by-line; discards lines that do not match the `A,...` schema; on a good frame, atomically replaces the snapshot under a `threading.Lock`.
- On `serial.SerialException` (port disappears), sets `connected = False`, sleeps ~1 s, and retries the open.
- If no valid frame arrives for >500 ms, `connected` becomes `False` but the last `curls` are kept so the hand does not snap on a single missed frame.

### 4.4 `hand_driver.py`

```python
SENSOR_TO_FINGER = {0: 3, 1: 2, 2: 1, 3: 0}   # M1→fore, M2→middle, M3→ring, M4→little

def apply_snapshot(hand: Hand, snap: Snapshot) -> None:
    for sensor_idx, finger_idx in SENSOR_TO_FINGER.items():
        if snap.statuses[sensor_idx] == 'O' and snap.cal_phase in ('A', 'M'):
            curl_frac = snap.curls[sensor_idx] / 1000.0
            _set_finger_curl(hand, finger_idx, curl_frac)
        else:
            _set_finger_curl(hand, finger_idx, 0.0)
```

`_set_finger_curl(hand, finger_idx, frac)` writes `hand.root[finger_idx]`, `hand.first[finger_idx]`, `hand.second[finger_idx]` directly, using the existing `Hand._RATIO` and `Hand._LIM_*` constants — i.e. an absolute counterpart to `Hand.curl(delta)`.

The keyboard `curl()` path is kept for the thumb and for the no-serial fallback.

### 4.5 `ask.py` main-loop changes

- Add a `SERIAL_PORT` config constant near the top (default `"COM5"`), overridable with `--port COM7`.
- Construct `BoardLink(SERIAL_PORT).start()` before the main loop, in a `try` block; on failure, log and keep going with keyboard control only.
- Each frame:
  ```python
  snap = link.snapshot()
  hand_driver.apply_snapshot(hand, snap)
  draw_status_overlay(snap)
  ```
- Keyboard `1`–`4` finger selection is retained; the thumb still uses it. For sensor-driven fingers it has no visible effect because the board overwrites them each frame.

### 4.6 `draw_status_overlay(snap)`

Built on the existing `glDrawPixels` overlay pattern. A single RGBA `pygame.Surface` is rebuilt each frame with:

- **Calibration prompt** (top-center, large): driven by `snap.cal_phase`:
  - `U` → "Open your hand and press the button"
  - `O` → "Now close your hand and press the button"
  - `M` → "Some sensors still need calibration"
  - `A` → nothing
- **Fault labels** (top-right, small, stacked, one per non-`O` sensor that is otherwise expected to be healthy): `"Fore: NO MAGNET"`, `"Middle: I2C ERR"`, `"Ring: WEAK"`, `"Little: STRONG"`. Finger names come from `SENSOR_TO_FINGER`.
- **Connection state** (bottom-left, dim): `"BOARD: COM5 30 Hz"` when connected, `"BOARD: disconnected — keyboard control"` otherwise.

`pygame.font.SysFont(...)` is constructed once at startup.

### 4.7 Dependencies

Add `pyserial` to a `FinalCode/requirements.txt` alongside `pygame` and `PyOpenGL`.

## 5. Error Handling & Edge Cases

**Sensor (board):**
- Fault during a read → `status` set to `N`/`W`/`H`/`I`; `hasLastRaw` cleared. If the sensor was `ACTIVE`, calibration endpoints are preserved across the fault. Curl reported as 0 while unhealthy.
- Sensor recovers → next loop iteration re-anchors at the recovered raw; normal curl resumes from the next frame.
- Magnet rotates more than half a turn between two samples → integrator miscounts by one turn. Physically unreachable at 30 Hz with human-hand motion; documented but not coded around.

**Button (board):**
- Bounce → 25 ms debounce, press-edge only.
- Press during all-sensor fault → no per-sensor advance happens (each FSM only advances when healthy).
- Two presses with no movement between them → second press's equality check rejects the transition; sensor stays in `OPEN_CAPTURED` until the user moves the magnet and presses again.

**Calibration (board):**
- Past either endpoint → curl clamps at 0 or 1000.
- Direction reversal (magnet rotates one way during calibration, the other way during use) → impossible by construction: `(abs − open) / (closed − open)` is direction-agnostic.
- `span == 0` in `ACTIVE` → cannot happen; FSM refuses the transition.

**Serial link (host):**
- COM port missing at startup → `BoardLink.start()` logs, sets `connected = False`, reader thread retries open every ~1 s. Main loop continues with keyboard control.
- COM port disappears mid-session → reader catches `SerialException`, sets `connected = False`, retries open. Last-known curls are held for 500 ms then fall to 0.
- Garbled frame → discarded silently; previous snapshot kept.
- Frame backlog → reader drains all available, only the newest valid frame becomes the snapshot. No latency accumulation.
- Stale link (>500 ms with no valid frame) → `connected = False`; overlay says "disconnected".

**Process lifecycle:**
- `ask.py` exits cleanly: `BoardLink.stop()` signals the reader thread, joins with a 1 s timeout, closes the port.
- Board reset while host is running → `READY\n` banner is ignored by the parser; first valid `A,...` frame after re-establishes the snapshot. Calibration is lost (RAM-only); overlay returns to "Open your hand…".

## 6. Testing

**Board firmware:**
- Bring-up smoke test: flash, open serial monitor on the BT link at 9600, confirm `READY\n` then continuous `A,0,0,0,0,UUUU,U\n` frames at ~30 Hz.
- Per-sensor health: attach magnets one at a time, watch the status chars change from `U` to `O` in the right position.
- Multi-turn integrator: with one magnet, rotate slowly past several full turns; press the button twice at two different multi-turn positions; confirm curl sweeps 0→1000 across the full physical range and clamps at the ends.
- Independent calibration: with one magnet removed, press the button; healthy sensors advance, the unhealthy one stays at `U`; reattach magnet, press again, it catches up.
- Recovery: pull a magnet during `ACTIVE`; status flips to `N`, curl drops to 0; reattach; status returns to `O` and curl resumes without spurious wraps.
- Button bounce: manual press/release; no double-advances of the FSM.

**Host:**
- Unit tests (pytest):
  - `parse_frame` — valid frame, wrong prefix, wrong field count, non-numeric curl, unknown status char, out-of-range curl, partial line.
  - `hand_driver.apply_snapshot` — synthetic snapshots; assert `hand.root/first/second` at boundaries (0, 500, 1000); faulted sensors zero their finger.
- Integration without the board: `fake_board.py` writes synthetic frames to a virtual COM pair (`com0com` on Windows) or `pty` on Linux. Exercises calibration prompts, fault overlays, and reconnect.
- Manual end-to-end with board + BT + ask.py:
  - Cold start → "Open your hand…" appears.
  - Press once → "Now close…".
  - Press again → prompt disappears, fingers track magnets.
  - Pull a magnet → finger snaps open, fault label appears.
  - Reattach → label disappears, tracking resumes.
  - Power-cycle the board → prompt returns; host stays alive.

**Out of scope:** OpenGL rendering itself (visual/manual), BT module AT configuration (pre-paired), and the removed `?`/`STATUS`/`HELP` paths.
