"""Render the field console PWA icons.

Run from the repository root:

    python scripts/make_icons.py

Draws a quad-X airframe over a landing reticle with OpenCV, so the icons can
be regenerated without any design tool.
"""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

OUT = Path(__file__).resolve().parents[1] / "src" / "x500_companion" / "console" / "static" / "icons"
BACKGROUND = (11, 8, 5)  # BGR of #05080b
GREEN = (143, 255, 61)  # BGR of #3dff8f
CYAN = (255, 214, 53)  # BGR of #35d6ff
SUPERSAMPLE = 4


def render(size: int, safe_fraction: float) -> np.ndarray:
    """safe_fraction is the share of the icon the artwork may fill."""
    big = size * SUPERSAMPLE
    image = np.full((big, big, 3), BACKGROUND, dtype=np.uint8)
    centre = big // 2
    scale = big * safe_fraction / 2.0

    def pt(x: float, y: float) -> tuple[int, int]:
        return int(round(centre + x * scale)), int(round(centre + y * scale))

    def px(v: float) -> int:
        return max(1, int(round(v * scale)))

    # Landing reticle.
    cv2.circle(image, (centre, centre), px(0.92), CYAN, px(0.035), cv2.LINE_AA)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        cv2.line(image, pt(0.78 * dx, 0.78 * dy), pt(1.0 * dx, 1.0 * dy), CYAN, px(0.05), cv2.LINE_AA)
    # Quad-X arms, rotors and body.
    arm = 0.5
    for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
        cv2.line(image, pt(0.0, 0.0), pt(arm * sx, arm * sy), GREEN, px(0.09), cv2.LINE_AA)
        cv2.circle(image, pt(arm * sx, arm * sy), px(0.21), GREEN, px(0.06), cv2.LINE_AA)
    cv2.rectangle(image, pt(-0.15, -0.15), pt(0.15, 0.15), GREEN, -1, cv2.LINE_AA)
    return cv2.resize(image, (size, size), interpolation=cv2.INTER_AREA)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    targets = {
        "icon-180.png": (180, 0.80),
        "icon-192.png": (192, 0.80),
        "icon-512.png": (512, 0.80),
        # Maskable icons keep the artwork inside the central safe zone.
        "icon-512-maskable.png": (512, 0.58),
    }
    for name, (size, fraction) in targets.items():
        path = OUT / name
        cv2.imwrite(str(path), render(size, fraction), [cv2.IMWRITE_PNG_COMPRESSION, 9])
        print("wrote %s (%d x %d)" % (path.name, size, size))


if __name__ == "__main__":
    main()
