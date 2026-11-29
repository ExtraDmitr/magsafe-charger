"""Tests for converting decoded ArUco rotation into physical-item heading."""

import cv2
import numpy as np
import pytest

from charger.perception.table import DICT, detect_markers
from cv.benchmark_target import marker_to_magsafe_offset, project_magsafe_benchmark
from cv.orientation import item_top_heading_deg


def marker_image(marker_id: int = 0) -> np.ndarray:
    """Return a canonical DICT_4X4_50 marker with a valid white quiet zone."""
    marker = cv2.aruco.generateImageMarker(DICT, marker_id, 200)
    canvas = np.full((400, 400), 255, np.uint8)
    canvas[100:300, 100:300] = marker
    return canvas


@pytest.mark.parametrize(
    ("rotation", "expected_heading"),
    [
        (None, 270.0),
        (cv2.ROTATE_90_CLOCKWISE, 0.0),
        (cv2.ROTATE_180, 90.0),
        (cv2.ROTATE_90_COUNTERCLOCKWISE, 180.0),
    ],
)
def test_id_zero_left_edge_defines_physical_top(rotation, expected_heading):
    """ID 0 physical top follows its canonical left edge at every rotation."""
    image = marker_image()
    if rotation is not None:
        image = cv2.rotate(image, rotation)
    marker = detect_markers(image)[0]
    assert item_top_heading_deg(marker) == pytest.approx(expected_heading)


@pytest.mark.parametrize("marker_id", [1, 2])
@pytest.mark.parametrize(
    ("rotation", "expected_heading"),
    [
        (None, 180.0),
        (cv2.ROTATE_90_CLOCKWISE, 270.0),
        (cv2.ROTATE_180, 0.0),
        (cv2.ROTATE_90_COUNTERCLOCKWISE, 90.0),
    ],
)
def test_phone_marker_bottom_edge_defines_phone_top(marker_id, rotation, expected_heading):
    """Phone IDs 1 and 2 use their canonical bottom edge as physical phone top."""
    image = marker_image(marker_id)
    if rotation is not None:
        image = cv2.rotate(image, rotation)
    marker = detect_markers(image)[marker_id]
    assert item_top_heading_deg(marker) == pytest.approx(expected_heading)


@pytest.mark.parametrize("marker_id", [1, 2])
def test_magsafe_benchmark_is_52_8_mm_toward_configured_item_top(marker_id):
    """The current phone dimensions put the coil 52.8 mm from marker centre."""
    image = marker_image(marker_id)
    marker = detect_markers(image)[marker_id]
    target = project_magsafe_benchmark(marker)
    assert target is not None
    assert marker_to_magsafe_offset() == pytest.approx((0.0528, 0.0))
    assert target.top_offset_m == pytest.approx(0.0528)
    assert target.left_offset_m == pytest.approx(0.0)
    assert target.pixel[0] == pytest.approx(marker.center_px[0], abs=0.01)
    assert target.pixel[1] > marker.center_px[1]

