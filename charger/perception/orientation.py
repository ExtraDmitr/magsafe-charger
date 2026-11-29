"""Physical-item heading conventions for the decoded ArUco markers."""
from __future__ import annotations

import math
from typing import Literal

import numpy as np

from .table import Marker

MarkerSide = Literal["top", "right", "bottom", "left"]

# Supplied physical mounting conventions.  These are directions out of the decoded
# marker's canonical sides, not merely the direction along its top black border.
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
    first, second = _SIDE_CORNERS[side]
    return (marker.corners[first] + marker.corners[second]) / 2.0


def item_top_yaw_table(marker: Marker, mapper, height: float) -> float:
    """Return physical item-top yaw in the robot table frame."""
    side = ITEM_TOP_SIDE_BY_MARKER.get(marker.id)
    if side is None:
        raise ValueError(f"no physical item-top convention configured for marker {marker.id}")
    x, y = mapper.to_table(*marker.center_px, height)
    tx, ty = mapper.to_table(*side_midpoint(marker, side), height)
    return math.atan2(ty - y, tx - x)
