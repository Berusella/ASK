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
