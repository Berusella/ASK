"""Serial link to the ATmega328P sensor board.

Wire format (board -> host, ~30 Hz):
    A,<f1>,<f2>,<f3>,<f4>,<s1s2s3s4>,<cal>\\n

See docs/superpowers/specs/2026-05-11-board-host-sync-design.md §2.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import Optional

import serial  # type: ignore[import-untyped]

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
