"""Serial link to the ATmega328P sensor board.

Wire format (board -> host, ~30 Hz):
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
