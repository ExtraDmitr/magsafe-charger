"""Translate decoded marker orientation into physical-item heading conventions."""

from __future__ import annotations

import math
from typing import Literal

import cv2
import numpy as np

from charger.perception.table import Marker

MarkerSide = Literal["top", "right", "bottom", "left"]

# Physical mounting conventions supplied for the charger and phone markers:
# - ID 0: the physical item's top points out of the canonical LEFT edge.
# - IDs 1 and 2: the initially supplied direction was physically reversed, so
#   the phone's top points out of the canonical BOTTOM edge.
ITEM_TOP_SIDE_BY_MARKER: dict[int, MarkerSide] = {
    0: "left",
    1: "bottom",
    2: "bottom",
}

_SIDE_CORNERS: dict[MarkerSide, tuple[int, int]] = {
    "top": (0, 1),
    "right": (1, 2),
    "bottom": (2, 3),
    "left": (3, 0),
}


def side_midpoint(marker: Marker, side: MarkerSide) -> np.ndarray:
    """Return the image-pixel midpoint of a decoded marker's canonical side."""
    first, second = _SIDE_CORNERS[side]
    return (marker.corners[first] + marker.corners[second]) / 2.0


def heading_deg(marker: Marker, side: MarkerSide) -> float:
    """Return side direction clockwise from image-up in the range [0, 360)."""
    centre = np.asarray(marker.center_px, dtype=float)
    dx, dy = side_midpoint(marker, side) - centre
    return math.degrees(math.atan2(float(dx), float(-dy))) % 360.0


def item_top_heading_deg(marker: Marker) -> float | None:
    """Return the configured physical-item top heading, if this ID has one."""
    side = ITEM_TOP_SIDE_BY_MARKER.get(marker.id)
    return heading_deg(marker, side) if side is not None else None


def draw_item_top(image: np.ndarray, marker: Marker) -> float | None:
    """Draw an arrow toward the configured physical top and return its heading."""
    side = ITEM_TOP_SIDE_BY_MARKER.get(marker.id)
    if side is None:
        return None

    centre = np.asarray(marker.center_px, dtype=float)
    target = side_midpoint(marker, side)
    # Extend beyond the black border so the arrow and label remain easy to see.
    arrow_end = centre + 1.35 * (target - centre)
    start_px = tuple(np.rint(centre).astype(int))
    end_px = tuple(np.rint(arrow_end).astype(int))
    heading = heading_deg(marker, side)

    cv2.arrowedLine(image, start_px, end_px, (255, 0, 255), 4, cv2.LINE_AA, 0, 0.25)
    cv2.putText(
        image,
        f"ITEM TOP {heading:.1f} deg",
        (max(5, end_px[0] - 70), max(20, end_px[1] - 8)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 0, 255),
        2,
        cv2.LINE_AA,
    )
    return heading

