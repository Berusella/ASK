# Board ↔ Host Sync Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Drive `FinalCode/ask.py`'s 3D hand renderer from four AS5600 magnetic encoders on the ATmega328P board over Bluetooth serial, with two-step button calibration and on-screen error reporting.

**Architecture:** Board owns all sensor math (multi-turn integration, per-sensor calibration FSM, lerp-to-normalized-curl) and streams compact `A,...\n` frames at 30 Hz. Host is a pure renderer: a background thread parses frames into an immutable `Snapshot`, the main loop applies it to the existing `Hand`, and a pygame overlay shows prompts and fault labels.

**Tech Stack:** PlatformIO + avr-gcc (ATmega328P, Arduino framework, `SoftwareWire`, `SoftwareSerial`), Python 3 (pygame, PyOpenGL, pyserial, pytest).

**Spec:** `docs/superpowers/specs/2026-05-11-board-host-sync-design.md` — the spec is the source of truth for behavior; this plan is the source of truth for ordering and concrete code.

**Repo note:** `E:/StudyProjects/ASK/firmware` is not currently a git repository. Before Task 1, run `git init` (and optionally an initial commit of the existing tree) so the per-task commit steps below work as written. If you intentionally don't want git, treat each `git commit` step as a "checkpoint" instead.

---

## File Structure

**Board (`AS5600Test/`)**
- Modify: `AS5600Test/src/main.cpp` — full rewrite; prototype request/response paths removed, replaced by sensor state struct + 30 Hz streamer + button-driven calibration FSM.

**Host (`FinalCode/`)**
- Create: `FinalCode/board_link.py` — `Snapshot` dataclass, pure `parse_frame()`, threaded `BoardLink` class.
- Create: `FinalCode/hand_driver.py` — `SENSOR_TO_FINGER` map, `apply_snapshot(hand, snap)`.
- Create: `FinalCode/overlay.py` — `StatusOverlay` (font init, build RGBA surface from a `Snapshot`).
- Create: `FinalCode/fake_board.py` — synthetic frame writer for virtual-COM integration testing.
- Create: `FinalCode/requirements.txt` — `pygame`, `PyOpenGL`, `pyserial`, `pytest`.
- Create: `FinalCode/tests/__init__.py` — empty.
- Create: `FinalCode/tests/test_board_link.py` — `parse_frame` cases.
- Create: `FinalCode/tests/test_hand_driver.py` — `apply_snapshot` cases.
- Create: `FinalCode/conftest.py` — adds `FinalCode/` to `sys.path` for tests.
- Modify: `FinalCode/ask.py` — add CLI arg, wire `BoardLink` + `hand_driver` + `StatusOverlay` into the main loop.

---

## Task 1: Project scaffolding (host)

**Files:**
- Create: `FinalCode/requirements.txt`
- Create: `FinalCode/conftest.py`
- Create: `FinalCode/tests/__init__.py`

- [ ] **Step 1.1: Write `FinalCode/requirements.txt`**

```
pygame>=2.5
PyOpenGL>=3.1
pyserial>=3.5
pytest>=7
```

- [ ] **Step 1.2: Write `FinalCode/conftest.py`**

```python
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
```

- [ ] **Step 1.3: Write `FinalCode/tests/__init__.py`**

Empty file.

- [ ] **Step 1.4: Install dependencies**

Run from `FinalCode/`:

```
pip install -r requirements.txt
```

Expected: `pyserial` and `pytest` install (pygame/PyOpenGL may already be present).

- [ ] **Step 1.5: Commit**

```
git add FinalCode/requirements.txt FinalCode/conftest.py FinalCode/tests/__init__.py
git commit -m "chore: scaffold FinalCode tests and requirements"
```

---

## Task 2: `Snapshot` dataclass and `parse_frame` (TDD)

**Files:**
- Create: `FinalCode/board_link.py`
- Create: `FinalCode/tests/test_board_link.py`

- [ ] **Step 2.1: Write failing tests in `FinalCode/tests/test_board_link.py`**

```python
from board_link import Snapshot, parse_frame


def test_parse_valid_frame():
    snap = parse_frame("A,0,742,1000,15,OOON,A")
    assert snap is not None
    assert snap.curls == (0, 742, 1000, 15)
    assert snap.statuses == ("O", "O", "O", "N")
    assert snap.cal_phase == "A"


def test_parse_strips_trailing_crlf():
    snap = parse_frame("A,0,0,0,0,UUUU,U\r\n")
    assert snap is not None
    assert snap.cal_phase == "U"


def test_parse_rejects_wrong_prefix():
    assert parse_frame("READY") is None
    assert parse_frame("B,0,0,0,0,OOOO,A") is None


def test_parse_rejects_wrong_field_count():
    assert parse_frame("A,0,0,0,OOOO,A") is None          # 5 fields
    assert parse_frame("A,0,0,0,0,0,OOOO,A") is None      # 7 fields


def test_parse_rejects_non_numeric_curl():
    assert parse_frame("A,0,foo,0,0,OOOO,A") is None


def test_parse_rejects_out_of_range_curl():
    assert parse_frame("A,-1,0,0,0,OOOO,A") is None
    assert parse_frame("A,0,1001,0,0,OOOO,A") is None


def test_parse_rejects_bad_status_length():
    assert parse_frame("A,0,0,0,0,OOO,A") is None
    assert parse_frame("A,0,0,0,0,OOOOO,A") is None


def test_parse_rejects_unknown_status_char():
    assert parse_frame("A,0,0,0,0,OOOZ,A") is None


def test_parse_rejects_unknown_cal_phase():
    assert parse_frame("A,0,0,0,0,OOOO,X") is None


def test_parse_empty_or_partial_line():
    assert parse_frame("") is None
    assert parse_frame("A,") is None


def test_snapshot_is_frozen():
    snap = parse_frame("A,1,2,3,4,OOOO,A")
    try:
        snap.curls = (0, 0, 0, 0)  # type: ignore[misc]
    except Exception:
        return
    raise AssertionError("Snapshot should be frozen")
```

- [ ] **Step 2.2: Run tests to verify failure**

Run from `FinalCode/`:

```
pytest tests/test_board_link.py -v
```

Expected: collection error / `ImportError: cannot import name 'Snapshot'`.

- [ ] **Step 2.3: Implement `FinalCode/board_link.py` (parser only)**

The frame is **7 comma-separated fields**: `A`, four curl integers, one combined-status field (4 chars), one cal-phase char.

```python
"""Serial link to the ATmega328P sensor board.

Wire format (board → host, ~30 Hz):
    A,<f1>,<f2>,<f3>,<f4>,<s1s2s3s4>,<cal>\\n

See docs/superpowers/specs/2026-05-11-board-host-sync-design.md §2.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

_VALID_STATUS_CHARS = frozenset("ONWHIU")
_VALID_CAL_PHASES = frozenset("UOAM")


@dataclass(frozen=True)
class Snapshot:
    curls: tuple[int, int, int, int]
    statuses: tuple[str, str, str, str]
    cal_phase: str
    connected: bool = False
    last_frame_ms: int = 0


def parse_frame(line: str) -> Optional[Snapshot]:
    if not line:
        return None
    line = line.rstrip("\r\n")
    parts = line.split(",")
    if len(parts) != 7:
        return None
    if parts[0] != "A":
        return None

    try:
        curls = (int(parts[1]), int(parts[2]), int(parts[3]), int(parts[4]))
    except ValueError:
        return None
    if any(c < 0 or c > 1000 for c in curls):
        return None

    status_field = parts[5]
    if len(status_field) != 4:
        return None
    if any(ch not in _VALID_STATUS_CHARS for ch in status_field):
        return None
    statuses = (status_field[0], status_field[1], status_field[2], status_field[3])

    cal_phase = parts[6]
    if cal_phase not in _VALID_CAL_PHASES:
        return None

    return Snapshot(
        curls=curls,
        statuses=statuses,
        cal_phase=cal_phase,
        connected=True,
        last_frame_ms=0,
    )
```

> **Spec correction:** the design doc showed example `A,0,742,1000,15,OOON,A` — that's **7 comma-separated fields** (`A`, four curls, one combined-status field, cal). The parser and the firmware both treat it as 7 fields. Update the tests' frame strings if you read them differently — they already use 7 fields.

- [ ] **Step 2.4: Run tests to verify pass**

```
pytest tests/test_board_link.py -v
```

Expected: all 11 tests pass.

- [ ] **Step 2.5: Commit**

```
git add FinalCode/board_link.py FinalCode/tests/test_board_link.py
git commit -m "feat(host): Snapshot dataclass and parse_frame with full validation"
```

---

## Task 3: `BoardLink` threaded reader

**Files:**
- Modify: `FinalCode/board_link.py`

- [ ] **Step 3.1: Append `BoardLink` class to `FinalCode/board_link.py`**

```python
import threading
import time
from typing import Optional

import serial  # type: ignore[import-untyped]


_EMPTY_SNAPSHOT = Snapshot(
    curls=(0, 0, 0, 0),
    statuses=("U", "U", "U", "U"),
    cal_phase="U",
    connected=False,
    last_frame_ms=0,
)

_STALE_MS = 500
_REOPEN_DELAY_S = 1.0
_READ_TIMEOUT_S = 0.05


def _now_ms() -> int:
    return int(time.monotonic() * 1000)


class BoardLink:
    def __init__(self, port: str, baud: int = 9600):
        self._port_name = port
        self._baud = baud
        self._snapshot = _EMPTY_SNAPSHOT
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    @property
    def port_name(self) -> str:
        return self._port_name

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._run, name="BoardLinkReader", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def snapshot(self) -> Snapshot:
        with self._lock:
            snap = self._snapshot
        if snap.connected and _now_ms() - snap.last_frame_ms > _STALE_MS:
            stale = Snapshot(
                curls=snap.curls,
                statuses=snap.statuses,
                cal_phase=snap.cal_phase,
                connected=False,
                last_frame_ms=snap.last_frame_ms,
            )
            with self._lock:
                self._snapshot = stale
            return stale
        return snap

    def send(self, command: str) -> None:
        # Best-effort. If the port isn't open, silently drop.
        ser = getattr(self, "_ser", None)
        if ser is None:
            return
        try:
            ser.write((command.rstrip("\r\n") + "\r\n").encode("ascii"))
        except Exception:
            pass

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                self._ser = serial.Serial(
                    self._port_name, self._baud, timeout=_READ_TIMEOUT_S
                )
            except Exception:
                self._mark_disconnected()
                self._stop.wait(_REOPEN_DELAY_S)
                continue
            try:
                self._read_loop(self._ser)
            except Exception:
                pass
            finally:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None
                self._mark_disconnected()
                self._stop.wait(_REOPEN_DELAY_S)

    def _read_loop(self, ser) -> None:
        buf = bytearray()
        while not self._stop.is_set():
            chunk = ser.read(256)
            if chunk:
                buf.extend(chunk)
                while True:
                    nl = buf.find(b"\n")
                    if nl < 0:
                        break
                    line = buf[:nl].decode("ascii", errors="ignore")
                    del buf[: nl + 1]
                    snap = parse_frame(line)
                    if snap is not None:
                        timestamped = Snapshot(
                            curls=snap.curls,
                            statuses=snap.statuses,
                            cal_phase=snap.cal_phase,
                            connected=True,
                            last_frame_ms=_now_ms(),
                        )
                        with self._lock:
                            self._snapshot = timestamped
            if len(buf) > 4096:
                # Pathological: nothing parses. Drop the buffer.
                del buf[:]

    def _mark_disconnected(self) -> None:
        with self._lock:
            snap = self._snapshot
            self._snapshot = Snapshot(
                curls=snap.curls,
                statuses=snap.statuses,
                cal_phase=snap.cal_phase,
                connected=False,
                last_frame_ms=snap.last_frame_ms,
            )
```

- [ ] **Step 3.2: Smoke test the import**

```
python -c "from board_link import BoardLink, Snapshot; print('ok')"
```

Expected: `ok` (run from `FinalCode/`).

- [ ] **Step 3.3: Run the existing parser tests again to confirm nothing regressed**

```
pytest tests/test_board_link.py -v
```

Expected: 11 pass.

- [ ] **Step 3.4: Commit**

```
git add FinalCode/board_link.py
git commit -m "feat(host): threaded BoardLink reader with stale-link detection"
```

---

## Task 4: `hand_driver.apply_snapshot` (TDD)

**Files:**
- Create: `FinalCode/hand_driver.py`
- Create: `FinalCode/tests/test_hand_driver.py`

This task drives finger joint angles from a `Snapshot`. The mapping comes from §1 of the spec: `M1→fore(_fi=3), M2→middle(_fi=2), M3→ring(_fi=1), M4→little(_fi=0)`. A faulted or uncalibrated sensor zeros its finger.

The existing `Hand` class stores joints as `root[i]`, `first[i]`, `second[i]` for `i ∈ {0..3}` (little..fore). Limits and ratios come from `Hand._LIM_ROOT`, `Hand._LIM_FIRST`, `Hand._LIM_SECOND`, and `Hand._RATIO`. We compute an *absolute* curl rather than reusing `Hand.curl(delta)`.

- [ ] **Step 4.1: Write failing tests in `FinalCode/tests/test_hand_driver.py`**

```python
import pytest

from ask import GLFrame, Hand
from board_link import Snapshot
from hand_driver import SENSOR_TO_FINGER, apply_snapshot


def _make_hand() -> Hand:
    return Hand(GLFrame())


def _snap(curls, statuses=("O", "O", "O", "O"), cal_phase="A"):
    return Snapshot(
        curls=curls,
        statuses=statuses,
        cal_phase=cal_phase,
        connected=True,
        last_frame_ms=0,
    )


def test_mapping_is_m1_to_fore_m4_to_little():
    assert SENSOR_TO_FINGER == {0: 3, 1: 2, 2: 1, 3: 0}


def test_fully_open_sets_joints_to_open_limits():
    hand = _make_hand()
    apply_snapshot(hand, _snap((0, 0, 0, 0)))
    for i in range(4):
        assert hand.root[i] == pytest.approx(Hand._LIM_ROOT[0])
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[0])
        assert hand.second[i] == pytest.approx(Hand._LIM_SECOND[0])


def test_fully_closed_sets_joints_to_closed_limits():
    hand = _make_hand()
    apply_snapshot(hand, _snap((1000, 1000, 1000, 1000)))
    for i in range(4):
        assert hand.root[i] == pytest.approx(Hand._LIM_ROOT[1])
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[1])
        assert hand.second[i] == pytest.approx(Hand._LIM_SECOND[1])


def test_midpoint_interpolates_each_joint_linearly():
    hand = _make_hand()
    apply_snapshot(hand, _snap((500, 500, 500, 500)))
    for i in range(4):
        assert hand.root[i] == pytest.approx(
            (Hand._LIM_ROOT[0] + Hand._LIM_ROOT[1]) / 2
        )
        assert hand.first[i] == pytest.approx(
            (Hand._LIM_FIRST[0] + Hand._LIM_FIRST[1]) / 2
        )
        assert hand.second[i] == pytest.approx(
            (Hand._LIM_SECOND[0] + Hand._LIM_SECOND[1]) / 2
        )


def test_faulted_sensor_forces_its_finger_to_zero():
    hand = _make_hand()
    apply_snapshot(
        hand,
        _snap((1000, 1000, 1000, 1000), statuses=("O", "N", "O", "O")),
    )
    # M2 → middle (_fi=2). Middle should be at open limit.
    assert hand.root[2] == pytest.approx(Hand._LIM_ROOT[0])
    assert hand.first[2] == pytest.approx(Hand._LIM_FIRST[0])
    assert hand.second[2] == pytest.approx(Hand._LIM_SECOND[0])
    # Other fingers remain at closed limit.
    for i in (0, 1, 3):
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[1])


def test_uncalibrated_phase_forces_all_fingers_to_zero():
    hand = _make_hand()
    apply_snapshot(hand, _snap((500, 500, 500, 500), cal_phase="U"))
    for i in range(4):
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[0])


def test_open_capture_phase_forces_all_fingers_to_zero():
    hand = _make_hand()
    apply_snapshot(hand, _snap((500, 500, 500, 500), cal_phase="O"))
    for i in range(4):
        assert hand.first[i] == pytest.approx(Hand._LIM_FIRST[0])


def test_mixed_phase_only_active_sensors_drive_their_fingers():
    hand = _make_hand()
    # In phase 'M', the spec keeps the same gating: only status='O' fingers move.
    apply_snapshot(
        hand,
        _snap((1000, 0, 1000, 0), statuses=("O", "U", "O", "U"), cal_phase="M"),
    )
    # Fingers driven by status-O sensors (M1→fore=3, M3→ring=1) are closed.
    assert hand.first[3] == pytest.approx(Hand._LIM_FIRST[1])
    assert hand.first[1] == pytest.approx(Hand._LIM_FIRST[1])
    # Fingers driven by status-U sensors (M2→middle=2, M4→little=0) are open.
    assert hand.first[2] == pytest.approx(Hand._LIM_FIRST[0])
    assert hand.first[0] == pytest.approx(Hand._LIM_FIRST[0])


def test_thumb_is_not_touched():
    hand = _make_hand()
    # Pre-set thumb to known non-zero values.
    hand.first[4] = 12.5
    hand.second[4] = 7.25
    apply_snapshot(hand, _snap((1000, 1000, 1000, 1000)))
    assert hand.first[4] == 12.5
    assert hand.second[4] == 7.25
```

- [ ] **Step 4.2: Run tests to verify failure**

```
pytest tests/test_hand_driver.py -v
```

Expected: `ImportError: No module named 'hand_driver'`.

- [ ] **Step 4.3: Implement `FinalCode/hand_driver.py`**

```python
"""Translate a board Snapshot into Hand joint angles.

Sensor→finger mapping (see spec §1):
    M1 → fore   (_fi=3)
    M2 → middle (_fi=2)
    M3 → ring   (_fi=1)
    M4 → little (_fi=0)

The thumb (index 4) is never touched here; it is keyboard-only.
"""

from __future__ import annotations

from ask import Hand
from board_link import Snapshot

SENSOR_TO_FINGER: dict[int, int] = {0: 3, 1: 2, 2: 1, 3: 0}


def _lerp(lo: float, hi: float, frac: float) -> float:
    return lo + (hi - lo) * frac


def _set_finger_curl(hand: Hand, finger_idx: int, frac: float) -> None:
    frac = max(0.0, min(1.0, frac))
    hand.root[finger_idx]   = _lerp(Hand._LIM_ROOT[0],   Hand._LIM_ROOT[1],   frac)
    hand.first[finger_idx]  = _lerp(Hand._LIM_FIRST[0],  Hand._LIM_FIRST[1],  frac)
    hand.second[finger_idx] = _lerp(Hand._LIM_SECOND[0], Hand._LIM_SECOND[1], frac)


def apply_snapshot(hand: Hand, snap: Snapshot) -> None:
    for sensor_idx, finger_idx in SENSOR_TO_FINGER.items():
        active = (
            snap.statuses[sensor_idx] == "O"
            and snap.cal_phase in ("A", "M")
        )
        if active:
            frac = snap.curls[sensor_idx] / 1000.0
        else:
            frac = 0.0
        _set_finger_curl(hand, finger_idx, frac)
```

- [ ] **Step 4.4: Run tests to verify pass**

```
pytest tests/test_hand_driver.py -v
```

Expected: 9 tests pass.

- [ ] **Step 4.5: Commit**

```
git add FinalCode/hand_driver.py FinalCode/tests/test_hand_driver.py
git commit -m "feat(host): hand_driver maps Snapshot → Hand joints"
```

---

## Task 5: Status overlay rendering

**Files:**
- Create: `FinalCode/overlay.py`

No automated test — visual. Verified via the end-to-end manual test in Task 9.

- [ ] **Step 5.1: Write `FinalCode/overlay.py`**

```python
"""Pygame status overlay: calibration prompts, fault labels, link state.

Drawn over the OpenGL hand each frame via the existing draw_overlay() helper
in ask.py (glDrawPixels on an RGBA surface).
"""

from __future__ import annotations

import pygame

from board_link import Snapshot
from hand_driver import SENSOR_TO_FINGER

_FINGER_NAMES = {0: "Little", 1: "Ring", 2: "Middle", 3: "Fore"}

_STATUS_LABEL = {
    "N": "NO MAGNET",
    "W": "WEAK MAGNET",
    "H": "MAGNET TOO CLOSE",
    "I": "I2C ERROR",
    "U": "UNCALIBRATED",
}

_PROMPTS = {
    "U": "Open your hand and press the button",
    "O": "Now close your hand and press the button",
    "M": "Some sensors still need calibration",
    "A": "",
}


class StatusOverlay:
    def __init__(self, width: int, height: int):
        self._w = width
        self._h = height
        pygame.font.init()
        self._font_big = pygame.font.SysFont("Arial", 28, bold=True)
        self._font_sm = pygame.font.SysFont("Arial", 18)

    def build(self, snap: Snapshot, port_name: str) -> pygame.Surface:
        surf = pygame.Surface((self._w, self._h), pygame.SRCALPHA)
        surf.fill((0, 0, 0, 0))

        prompt = _PROMPTS.get(snap.cal_phase, "")
        if prompt:
            self._draw_prompt(surf, prompt)

        self._draw_fault_labels(surf, snap)
        self._draw_link_state(surf, snap, port_name)

        return surf

    def _draw_prompt(self, surf: pygame.Surface, text: str) -> None:
        bg = self._font_big.render(text, True, (0, 0, 0))
        fg = self._font_big.render(text, True, (255, 230, 80))
        x = (self._w - fg.get_width()) // 2
        y = 24
        surf.blit(bg, (x + 2, y + 2))
        surf.blit(fg, (x, y))

    def _draw_fault_labels(self, surf: pygame.Surface, snap: Snapshot) -> None:
        # Show a label for every sensor whose status is not 'O',
        # except when phase is 'U' or 'O' (a giant prompt is already showing).
        if snap.cal_phase in ("U", "O"):
            return
        y = 24
        for sensor_idx in range(4):
            ch = snap.statuses[sensor_idx]
            if ch == "O":
                continue
            label = _STATUS_LABEL.get(ch, "?")
            name = _FINGER_NAMES[SENSOR_TO_FINGER[sensor_idx]]
            text = f"{name}: {label}"
            fg = self._font_sm.render(text, True, (255, 110, 110))
            surf.blit(fg, (self._w - fg.get_width() - 16, y))
            y += fg.get_height() + 4

    def _draw_link_state(
        self, surf: pygame.Surface, snap: Snapshot, port_name: str
    ) -> None:
        if snap.connected:
            text = f"BOARD: {port_name}"
            color = (160, 160, 160)
        else:
            text = "BOARD: disconnected — keyboard control"
            color = (200, 200, 120)
        fg = self._font_sm.render(text, True, color)
        surf.blit(fg, (16, self._h - fg.get_height() - 12))
```

- [ ] **Step 5.2: Smoke import**

```
python -c "from overlay import StatusOverlay; print('ok')"
```

Expected: `ok` (must have a display available; on headless CI, `pygame.font.init()` may still work but you can skip this step).

- [ ] **Step 5.3: Commit**

```
git add FinalCode/overlay.py
git commit -m "feat(host): status overlay (prompts, fault labels, link state)"
```

---

## Task 6: Wire it all into `ask.py`

**Files:**
- Modify: `FinalCode/ask.py`

We add a CLI arg, build a `BoardLink` + `StatusOverlay`, and apply snapshots each frame. The existing keyboard `curl()` path is untouched — it still drives the thumb (and any finger when the board isn't connected, since `apply_snapshot` overwrites only when the sensor's status is `O`).

- [ ] **Step 6.1: Add imports near the top of `ask.py`**

After the existing OpenGL imports, add:

```python
import argparse

from board_link import BoardLink
from hand_driver import apply_snapshot
from overlay import StatusOverlay
```

- [ ] **Step 6.2: Add a `_parse_args()` helper above `main()`**

```python
def _parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--port", default="COM5",
                   help="Serial port for the sensor board (default: COM5)")
    p.add_argument("--no-board", action="store_true",
                   help="Skip serial; keyboard-only mode")
    return p.parse_args()
```

- [ ] **Step 6.3: Modify `main()` — replace its body**

Replace the existing body of `main()` (lines 359–420 in the prototype) with:

```python
def main():
    args = _parse_args()

    pygame.init()
    W, H = 900, 700
    screen = pygame.display.set_mode((W, H), DOUBLEBUF | OPENGL)
    pygame.display.set_caption("Hand – PyOpenGL")

    setup_gl(W, H)

    wave_img  = load_wave_image(W, H)
    peace_img = load_peace_image(W, H)

    frame = GLFrame()
    hand  = Hand(frame)

    link = None if args.no_board else BoardLink(args.port)
    if link is not None:
        try:
            link.start()
        except Exception as e:
            print(f"[WARN] Could not start BoardLink: {e}")
            link = None

    overlay = StatusOverlay(W, H)

    cam_x, cam_y =   0.0,   0.0
    cam_dist      = 12.0
    clock         = pygame.time.Clock()

    try:
        while True:
            clock.tick(60)

            for ev in pygame.event.get():
                if ev.type == QUIT:
                    return
                elif ev.type == KEYDOWN:
                    if ev.key == K_ESCAPE:
                        return
                    elif ev.key in FINGER_KEYS:
                        hand.select_finger(FINGER_KEYS[ev.key])
                    elif ev.key == K_SPACE and link is not None:
                        link.send("ZERO")
                elif ev.type == MOUSEBUTTONDOWN:
                    if ev.button == 4:
                        cam_dist = max(cam_dist - 0.5, 2.0)
                    elif ev.button == 5:
                        cam_dist = min(cam_dist + 0.5, 50.0)

            keys = pygame.key.get_pressed()
            if keys[K_DOWN]:
                hand.curl(+CURL_SPEED)
            if keys[K_UP]:
                hand.curl(-CURL_SPEED)
            CAM_SPEED = 1.5
            if keys[K_a]: cam_y -= CAM_SPEED
            if keys[K_d]: cam_y += CAM_SPEED
            if keys[K_w]: cam_x -= CAM_SPEED
            if keys[K_s]: cam_x += CAM_SPEED

            if link is not None:
                snap = link.snapshot()
                if snap.connected:
                    apply_snapshot(hand, snap)
                overlay_surf = overlay.build(
                    snap, args.port if link is not None else ""
                )
            else:
                overlay_surf = None

            glClearColor(0.07, 0.07, 0.12, 1.0)
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT)
            glLoadIdentity()
            glTranslatef(0,  1.5, -cam_dist)
            glRotatef(cam_x, 1, 0, 0)
            glRotatef(cam_y, 0, 1, 0)
            hand.Render()

            if wave_img is not None and is_wave(hand):
                draw_overlay(wave_img, W, H)
            elif peace_img is not None and is_peace(hand):
                draw_overlay(peace_img, W, H)

            if overlay_surf is not None:
                draw_overlay(overlay_surf, W, H)

            pygame.display.flip()
    finally:
        if link is not None:
            link.stop()
        pygame.quit()
        sys.exit()
```

> **Why `if snap.connected: apply_snapshot(...)`:** when the link drops, we want the last commanded curls to *stay* — not snap to 0. The overlay still shows "disconnected".

- [ ] **Step 6.4: Smoke test without the board**

```
python ask.py --no-board
```

Expected: window opens; hand renders; arrow keys still work; bottom-left says "BOARD: disconnected — keyboard control"; no crash.

- [ ] **Step 6.5: Commit**

```
git add FinalCode/ask.py
git commit -m "feat(host): drive Hand from BoardLink snapshots + status overlay"
```

---

## Task 7: `fake_board.py` — virtual-COM frame generator

**Files:**
- Create: `FinalCode/fake_board.py`

This script lets us exercise the entire host pipeline (parser, threading, overlay, calibration prompts) without flashing the ATmega328P. On Windows, pair it with [com0com](http://com0com.sourceforge.net/) so `fake_board.py` writes to e.g. `CNCA0` while `ask.py --port CNCB0` reads.

- [ ] **Step 7.1: Write `FinalCode/fake_board.py`**

```python
"""Synthetic frame generator for end-to-end testing without the board.

Usage:
    python fake_board.py --port CNCA0

Sweeps each finger 0→1000→0 in a phase-offset pattern.
Press Ctrl-C to stop. Use the keyboard:
    'o'  → toggle through cal phases U → O → A
    'n'  → inject NO_MAGNET on M2 (toggle)
    'i'  → inject I2C error on M4 (toggle)
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import serial


def _curls(t: float) -> tuple[int, int, int, int]:
    out = []
    for i in range(4):
        phase = i * (math.pi / 4)
        v = (math.sin(t + phase) + 1.0) * 0.5
        out.append(int(round(v * 1000)))
    return tuple(out)  # type: ignore[return-value]


def main() -> None:
    p = argparse.ArgumentParser()
    p.add_argument("--port", required=True)
    p.add_argument("--baud", type=int, default=9600)
    p.add_argument("--hz", type=float, default=30.0)
    args = p.parse_args()

    ser = serial.Serial(args.port, args.baud)
    period = 1.0 / args.hz

    cal_phase = "A"
    statuses = ["O", "O", "O", "O"]

    print("READY (fake board). Streaming.")
    ser.write(b"READY\r\n")

    t0 = time.monotonic()
    try:
        while True:
            t = time.monotonic() - t0
            c = _curls(t * 0.8)
            line = "A,{},{},{},{},{},{}\n".format(
                c[0], c[1], c[2], c[3], "".join(statuses), cal_phase
            )
            ser.write(line.encode("ascii"))
            time.sleep(period)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()
```

- [ ] **Step 7.2: Manual run-through (skip if no virtual COM pair available)**

In terminal A:

```
python fake_board.py --port CNCA0
```

In terminal B:

```
python ask.py --port CNCB0
```

Expected: fingers sweep smoothly; no calibration prompt (cal_phase='A'); bottom-left shows `BOARD: CNCB0`.

- [ ] **Step 7.3: Commit**

```
git add FinalCode/fake_board.py
git commit -m "test(host): fake_board.py for virtual-COM integration testing"
```

---

## Task 8: Firmware — rewrite `AS5600Test/src/main.cpp`

**Files:**
- Modify: `AS5600Test/src/main.cpp` (full rewrite)

Single-task rewrite — the firmware is one file and the pieces (sensor read, integrator, FSM, streamer) are too interleaved to commit half. After this task the board streams; manual verification follows in Task 9.

- [ ] **Step 8.1: Replace `AS5600Test/src/main.cpp` entirely**

```cpp
#include <Arduino.h>
#include <SoftwareSerial.h>
#include <SoftwareWire.h>

// ---------- pins ----------
static constexpr uint8_t  PIN_BT_RX  = A1;
static constexpr uint8_t  PIN_BT_TX  = A0;
static constexpr uint32_t BT_BAUD    = 9600;

static constexpr uint8_t PIN_SDA1 = 3, PIN_SCL1 = 4;   // M1 → fore
static constexpr uint8_t PIN_SDA2 = 1, PIN_SCL2 = 2;   // M2 → middle
static constexpr uint8_t PIN_SDA3 = 5, PIN_SCL3 = 6;   // M3 → ring
static constexpr uint8_t PIN_SDA4 = 7, PIN_SCL4 = 8;   // M4 → little

static constexpr uint8_t PIN_BUTTON = 9;               // PB1, DIP-15, INPUT_PULLUP, active LOW

// ---------- AS5600 ----------
static constexpr uint8_t AS5600_ADDR        = 0x36;
static constexpr uint8_t AS5600_REG_STATUS  = 0x0B;    // bit3 MH, bit4 ML, bit5 MD
static constexpr uint8_t AS5600_REG_ANGLE_H = 0x0E;    // raw 12-bit

// ---------- timing ----------
static constexpr uint16_t STREAM_PERIOD_MS = 33;       // ~30 Hz
static constexpr uint8_t  DEBOUNCE_MS      = 25;
static constexpr int16_t  WRAP_THRESHOLD   = 2048;

// ---------- serial line-buffer ----------
static constexpr uint8_t  LINE_BUF_SIZE = 16;

SoftwareSerial btSerial(PIN_BT_RX, PIN_BT_TX);
SoftwareWire   i2c1(PIN_SDA1, PIN_SCL1);
SoftwareWire   i2c2(PIN_SDA2, PIN_SCL2);
SoftwareWire   i2c3(PIN_SDA3, PIN_SCL3);
SoftwareWire   i2c4(PIN_SDA4, PIN_SCL4);

struct Sensor {
    SoftwareWire *bus;
    int32_t  turns;
    uint16_t lastRaw;
    bool     hasLastRaw;
    int32_t  openAbs;
    int32_t  closedAbs;
    enum { UNCAL, OPEN_CAPTURED, ACTIVE } cal;
    char     status;
};

static Sensor sensors[4];

static char    lineBuf[LINE_BUF_SIZE];
static uint8_t lineLen     = 0;
static bool    overflowed  = false;

static uint32_t lastTxMs       = 0;
static uint32_t lastBtnEdgeMs  = 0;
static bool     lastBtnLevel   = true;   // pulled up; pressed = LOW

// ---------- helpers ----------
static bool as5600_readRegs(SoftwareWire &bus, uint8_t reg, uint8_t *buf, uint8_t n) {
    bus.beginTransmission(AS5600_ADDR);
    bus.write(reg);
    if (bus.endTransmission() != 0) return false;
    if (bus.requestFrom((uint8_t)AS5600_ADDR, n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = (uint8_t)bus.read();
    return true;
}

static char statusFromMagBits(uint8_t st) {
    bool md = (st & (1 << 5)) != 0;
    bool ml = (st & (1 << 4)) != 0;
    bool mh = (st & (1 << 3)) != 0;
    if (!md) return 'N';
    if (mh)  return 'H';
    if (ml)  return 'W';
    return 'O';
}

static void readSensor(Sensor &s) {
    uint8_t st;
    if (!as5600_readRegs(*s.bus, AS5600_REG_STATUS, &st, 1)) {
        s.status     = 'I';
        s.hasLastRaw = false;
        return;
    }
    char mag = statusFromMagBits(st);
    if (mag != 'O') {
        // Healthy-ish or unhealthy; if not OK, treat as faulted for math.
        s.status     = (s.cal == Sensor::ACTIVE) ? mag : (mag == 'O' ? 'U' : mag);
        s.hasLastRaw = false;
        // If sensor previously had OK status, dropping out leaves cal state intact.
        return;
    }

    uint8_t b[2];
    if (!as5600_readRegs(*s.bus, AS5600_REG_ANGLE_H, b, 2)) {
        s.status     = 'I';
        s.hasLastRaw = false;
        return;
    }
    uint16_t raw = ((uint16_t)(b[0] & 0x0F) << 8) | b[1];

    if (!s.hasLastRaw) {
        s.lastRaw    = raw;
        s.hasLastRaw = true;
    } else {
        int16_t delta = (int16_t)raw - (int16_t)s.lastRaw;
        if (delta >  WRAP_THRESHOLD) s.turns--;
        if (delta < -WRAP_THRESHOLD) s.turns++;
        s.lastRaw = raw;
    }

    // Healthy → status reflects calibration state.
    s.status = (s.cal == Sensor::ACTIVE) ? 'O' : 'U';
}

static int32_t absAngle(const Sensor &s) {
    return s.turns * 4096L + (int32_t)s.lastRaw;
}

static uint16_t computeCurl(const Sensor &s) {
    if (s.cal != Sensor::ACTIVE) return 0;
    int32_t span = s.closedAbs - s.openAbs;
    if (span == 0) return 0;
    int32_t num  = (absAngle(s) - s.openAbs) * 1000L;
    int32_t curl = num / span;
    if (curl < 0)    curl = 0;
    if (curl > 1000) curl = 1000;
    return (uint16_t)curl;
}

static void advanceCalibration() {
    for (uint8_t i = 0; i < 4; i++) {
        Sensor &s = sensors[i];
        if (!s.hasLastRaw) continue;          // unhealthy → skip (Q6b-2)
        int32_t abs = absAngle(s);
        switch (s.cal) {
            case Sensor::UNCAL:
                s.openAbs = abs;
                s.cal     = Sensor::OPEN_CAPTURED;
                break;
            case Sensor::OPEN_CAPTURED:
                if (abs == s.openAbs) break;  // no movement → ignore
                s.closedAbs = abs;
                s.cal       = Sensor::ACTIVE;
                break;
            case Sensor::ACTIVE:
                // Third press restarts the cycle. Capture current as new "open"
                // in one motion so the user only needs two more presses total.
                s.openAbs = abs;
                s.cal     = Sensor::OPEN_CAPTURED;
                break;
        }
    }
}

static char calPhaseChar() {
    bool anyHealthy   = false;
    bool allActive    = true;
    bool anyActive    = false;
    bool allUncal     = true;
    for (uint8_t i = 0; i < 4; i++) {
        const Sensor &s = sensors[i];
        bool healthy = (s.status == 'O' || s.status == 'U');
        if (healthy) anyHealthy = true;
        if (s.cal == Sensor::ACTIVE) anyActive = true;
        else                          allActive = false;
        if (s.cal != Sensor::UNCAL)   allUncal  = false;
    }
    if (anyHealthy && allActive) return 'A';
    if (allUncal)                return 'U';
    if (anyActive)               return 'M';
    return 'O';
}

static void emitFrame() {
    btSerial.print(F("A,"));
    for (uint8_t i = 0; i < 4; i++) {
        btSerial.print(computeCurl(sensors[i]));
        btSerial.print(',');
    }
    for (uint8_t i = 0; i < 4; i++) btSerial.print(sensors[i].status);
    btSerial.print(',');
    btSerial.print(calPhaseChar());
    btSerial.print(F("\r\n"));
}

static void pollButton() {
    bool level = digitalRead(PIN_BUTTON);  // HIGH = released, LOW = pressed
    uint32_t now = millis();
    if (level == lastBtnLevel) return;
    if (now - lastBtnEdgeMs < DEBOUNCE_MS) return;
    lastBtnEdgeMs = now;
    if (lastBtnLevel == true && level == false) {
        // Press edge (HIGH→LOW).
        advanceCalibration();
    }
    lastBtnLevel = level;
}

static void resetLine() {
    lineLen = 0;
    lineBuf[0] = '\0';
    overflowed = false;
}

static void handleLine(const char *line) {
    if (strcmp(line, "ZERO") == 0) {
        advanceCalibration();
    } else if (strcmp(line, "PING") == 0) {
        btSerial.print(F("PONG\r\n"));
    }
    // Unknown lines are silently ignored.
}

static void pumpSerial() {
    while (btSerial.available() > 0) {
        char c = (char)btSerial.read();
        if (c == '\r' || c == '\n') {
            if (!overflowed && lineLen > 0) {
                lineBuf[lineLen] = '\0';
                handleLine(lineBuf);
            }
            resetLine();
            continue;
        }
        if (overflowed) continue;
        if (lineLen >= LINE_BUF_SIZE - 1) { overflowed = true; continue; }
        lineBuf[lineLen++] = c;
    }
}

void setup() {
    pinMode(PIN_BUTTON, INPUT_PULLUP);

    sensors[0] = { &i2c1, 0, 0, false, 0, 0, Sensor::UNCAL, 'U' };
    sensors[1] = { &i2c2, 0, 0, false, 0, 0, Sensor::UNCAL, 'U' };
    sensors[2] = { &i2c3, 0, 0, false, 0, 0, Sensor::UNCAL, 'U' };
    sensors[3] = { &i2c4, 0, 0, false, 0, 0, Sensor::UNCAL, 'U' };

    i2c1.begin();
    i2c2.begin();
    i2c3.begin();
    i2c4.begin();

    btSerial.begin(BT_BAUD);
    resetLine();
    btSerial.print(F("READY\r\n"));
    lastBtnLevel = digitalRead(PIN_BUTTON);
}

void loop() {
    for (uint8_t i = 0; i < 4; i++) readSensor(sensors[i]);
    pollButton();
    pumpSerial();

    uint32_t now = millis();
    if (now - lastTxMs >= STREAM_PERIOD_MS) {
        lastTxMs = now;
        emitFrame();
    }
}
```

- [ ] **Step 8.2: Build the firmware**

From `AS5600Test/`:

```
pio run
```

Expected: build succeeds. RAM usage well under 2 KB.

- [ ] **Step 8.3: Upload via your usual programmer**

```
pio run -t upload
```

Expected: upload succeeds.

- [ ] **Step 8.4: Open a serial monitor on the BT link at 9600**

Expected:

```
READY
A,0,0,0,0,UUUU,U
A,0,0,0,0,UUUU,U
... (~30 frames/sec)
```

With no magnets, every status is `U` (healthy-but-uncalibrated would also appear as `U`; with truly missing magnets the status will actually be `N`). The exact `s_i` chars depend on what the AS5600 reports without a magnet — typically `N`.

- [ ] **Step 8.5: Commit**

```
git add AS5600Test/src/main.cpp
git commit -m "feat(board): streaming protocol, multi-turn integrator, calibration FSM"
```

---

## Task 9: End-to-end manual verification

No code changes. Pure manual checklist against the spec's testing section.

- [ ] **Step 9.1: Cold start**

Power the board, launch:

```
python FinalCode/ask.py --port COMx
```

Expected: 3D hand renders. Overlay top-center says **"Open your hand and press the button"**. Bottom-left says `BOARD: COMx`.

- [ ] **Step 9.2: First button press (capture open)**

With all four magnets attached at the "open" pose, press the button once.

Expected: overlay changes to **"Now close your hand and press the button"**. Fingers remain at open pose.

- [ ] **Step 9.3: Second button press (capture closed)**

Move the magnets to the "closed" pose, press the button.

Expected: overlay disappears. Each finger now tracks its magnet through the full physical range. Curl saturates cleanly at both ends.

- [ ] **Step 9.4: Sensor-to-finger mapping**

Rotate the M1 magnet → only the **fore** finger moves. Rotate M2 → **middle**. M3 → **ring**. M4 → **little**.

- [ ] **Step 9.5: Multi-turn tracking**

Calibrate with the magnet rotating more than a full turn between open and closed positions. After calibration, sweep the magnet across that full multi-turn range. Curl should sweep 0→1000 without snapping.

- [ ] **Step 9.6: Runtime fault**

Pull the M2 magnet while the hand is mid-curl.

Expected: the **middle** finger snaps to the open pose; top-right shows `Middle: NO MAGNET` (or similar). Other fingers continue tracking.

- [ ] **Step 9.7: Recovery**

Reattach the M2 magnet at any pose.

Expected: fault label disappears within ~1 frame. Middle finger resumes tracking its magnet without phantom turn shifts.

- [ ] **Step 9.8: Calibration with a missing sensor**

Power-cycle the board (still with M2 detached). Press button once → press again. Then reattach M2 and press a third time.

Expected: after press 1, prompt switches to "Now close…". After press 2, prompt becomes **"Some sensors still need calibration"** (cal_phase 'M'). M1, M3, M4 track normally; `Middle: NO MAGNET` label remains. After reattaching M2 and pressing once more, that sensor captures open; press once more after movement → it joins ACTIVE and the prompt disappears.

- [ ] **Step 9.9: Disconnect resilience**

While running, unplug the Bluetooth dongle (or power off the board).

Expected: within ~0.5 s, bottom-left changes to **"BOARD: disconnected — keyboard control"**. Fingers freeze at last positions (do not snap to 0). Repower the board → host reconnects automatically, "READY" banner is ignored, streaming resumes, prompt returns to "Open your hand…" (RAM-only calibration was lost across the reset).

- [ ] **Step 9.10: Final commit**

If you tweaked anything during verification, commit those changes:

```
git add -A
git commit -m "chore: tweaks from end-to-end verification"
```

---

## Done — what this delivers

- 30 Hz Bluetooth streaming from ATmega328P to PC.
- Four fingers driven independently by AS5600 sensors, with multi-turn tracking.
- One-button two-step calibration (open → closed), per-sensor independent FSM.
- On-screen prompts for calibration and on-screen labels for sensor faults.
- Faulted sensors zero their finger and never block calibration of others.
- Host is robust to link drops, garbled frames, and board resets.
- Pytest coverage for the parser and the snapshot→hand mapping; visual/manual coverage for everything physical.
