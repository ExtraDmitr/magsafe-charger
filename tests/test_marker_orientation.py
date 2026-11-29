"""CPU-only checks for converting ArUco rotation into physical-item heading."""
from __future__ import annotations

import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from charger.perception.table import DICT, detect_markers  # noqa: E402
from cv.benchmark_target import marker_to_magsafe_offset, project_magsafe_benchmark  # noqa: E402
from cv.orientation import item_top_heading_deg  # noqa: E402


def marker_image(marker_id: int = 0) -> np.ndarray:
    marker = cv2.aruco.generateImageMarker(DICT, marker_id, 200)
    canvas = np.full((400, 400), 255, np.uint8)
    canvas[100:300, 100:300] = marker
    return canvas


ROTATIONS = [
    (None, 0),
    (cv2.ROTATE_90_CLOCKWISE, 1),
    (cv2.ROTATE_180, 2),
    (cv2.ROTATE_90_COUNTERCLOCKWISE, 3),
]


def _rotated_marker(marker_id: int, rotation):
    image = marker_image(marker_id)
    if rotation is not None:
        image = cv2.rotate(image, rotation)
    return detect_markers(image)[marker_id]


def test_item_top_conventions() -> None:
    expected_zero = [270.0, 0.0, 90.0, 180.0]
    expected_phone = [180.0, 270.0, 0.0, 90.0]
    for rotation, index in ROTATIONS:
        heading = item_top_heading_deg(_rotated_marker(0, rotation))
        assert abs(heading - expected_zero[index]) < 1e-6, (rotation, heading)
        for marker_id in (1, 2):
            heading = item_top_heading_deg(_rotated_marker(marker_id, rotation))
            assert abs(heading - expected_phone[index]) < 1e-6, (marker_id, rotation, heading)


def test_magsafe_benchmark_offset() -> None:
    top, left = marker_to_magsafe_offset()
    assert abs(top - 0.0528) < 1e-9
    assert abs(left) < 1e-9
    for marker_id in (1, 2):
        marker = _rotated_marker(marker_id, None)
        target = project_magsafe_benchmark(marker)
        assert target is not None
        assert abs(target.top_offset_m - 0.0528) < 1e-9
        assert abs(target.left_offset_m) < 1e-9
        assert abs(target.pixel[0] - marker.center_px[0]) < 0.01
        assert target.pixel[1] > marker.center_px[1]


if __name__ == "__main__":
    test_item_top_conventions()
    test_magsafe_benchmark_offset()
    print("PASS: marker orientation and MagSafe offset")
