"""Translate decoded marker orientation into physical-item heading conventions."""

from __future__ import annotations

import math

import cv2
import numpy as np

from charger.perception.orientation import (  # one source of truth used by CV and robot motion
    ITEM_TOP_SIDE_BY_MARKER,
    MarkerSide,
    side_midpoint,
)
from charger.perception.table import Marker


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

