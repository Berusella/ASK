"""Synthetic frame generator for end-to-end testing without the board.

Usage:
    python fake_board.py --port CNCA0

Sweeps each finger 0->1000->0 in a phase-offset pattern.
Press Ctrl-C to stop.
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
