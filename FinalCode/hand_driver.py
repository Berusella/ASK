"""Translate a board Snapshot into Hand joint angles.

Sensor->finger mapping (see spec §1):
    M1 -> fore   (_fi=3)
    M2 -> middle (_fi=2)
    M3 -> ring   (_fi=1)
    M4 -> little (_fi=0)

The thumb (index 4) is never touched here; it is keyboard-only.
"""

from __future__ import annotations

from hand_model import Hand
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
