"""Project a phone marker into a benchmark MagSafe-centre image target.

This is intentionally perception-only. The phone stickers are not fixed and the
camera is not calibrated to the robot base, so these targets must never be sent
to robot motion code. They are useful for checking the CV geometry and expected
offset before the real fixture and calibration exist.
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from charger import config as C
from charger.perception.table import Marker
from cv.orientation import ITEM_TOP_SIDE_BY_MARKER, MarkerSide

PHONE_MARKER_IDS = frozenset(phone.aruco_id for phone in C.PHONES.values())

_TOP_VECTOR: dict[MarkerSide, np.ndarray] = {
    "top": np.array([0.0, -1.0]),
    "right": np.array([1.0, 0.0]),
    "bottom": np.array([0.0, 1.0]),
    "left": np.array([-1.0, 0.0]),
}


@dataclass(frozen=True)
class BenchmarkTarget:
    """An estimated MagSafe centre in image pixels and marker-relative metres."""

    marker_id: int
    pixel: tuple[float, float]
    top_offset_m: float
    left_offset_m: float


def marker_to_magsafe_offset() -> tuple[float, float]:
    """Return marker-centre to MagSafe-centre offset in phone (top, left) axes."""
    return (
        C.MAGSAFE_OFFSET[0] - C.PHONE_MARKER_OFFSET[0],
        C.MAGSAFE_OFFSET[1] - C.PHONE_MARKER_OFFSET[1],
    )


def project_magsafe_benchmark(marker: Marker) -> BenchmarkTarget | None:
    """Project the measured phone-frame offset through the marker homography."""
    if marker.id not in PHONE_MARKER_IDS:
        return None
    top_side = ITEM_TOP_SIDE_BY_MARKER.get(marker.id)
    if top_side is None:
        return None

    marker_size = C.PHONE_MARKER_SIZE
    half = marker_size / 2.0
    canonical_corners = np.array(
        [[-half, -half], [half, -half], [half, half], [-half, half]],
        dtype=np.float32,
    )
    image_corners = np.asarray(marker.corners, dtype=np.float32)
    homography = cv2.getPerspectiveTransform(canonical_corners, image_corners)

    top_offset, left_offset = marker_to_magsafe_offset()
    top_vector = _TOP_VECTOR[top_side]
    # In image coordinates, the physical left vector is 90 degrees clockwise
    # from the top vector's coordinate components because +Y points downward.
    left_vector = np.array([top_vector[1], -top_vector[0]])
    target_marker_xy = top_offset * top_vector + left_offset * left_vector
    target_pixel = cv2.perspectiveTransform(
        target_marker_xy.reshape(1, 1, 2).astype(np.float32), homography
    ).reshape(2)

    return BenchmarkTarget(
        marker.id,
        (float(target_pixel[0]), float(target_pixel[1])),
        float(top_offset),
        float(left_offset),
    )

