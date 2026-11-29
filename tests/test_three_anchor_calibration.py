"""CPU-only tests for the real three-anchor D435i calibration path."""
from __future__ import annotations

import tempfile
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from charger import config as C
from charger.perception.pnp import TableCamera, marker_corners_3d
from charger.perception.table import Marker


def _synthetic_case():
    K = np.array([[910.0, 0.0, 640.0], [0.0, 905.0, 360.0], [0.0, 0.0, 1.0]])
    dist = np.zeros(5)
    rvec = np.array([1.82192445, -1.00180698, 0.44279302]).reshape(3, 1)
    tvec = np.array([0.00946668, 0.31359239, 0.63256163]).reshape(3, 1)
    ups = {12: (1, 0), 13: (0, 1), 11: (-1, 0)}
    found = {}
    for marker_id, xy in C.REAL_ANCHORS.items():
        world = marker_corners_3d(xy, C.ANCHOR_SIZE, ups[marker_id])
        corners, _ = cv2.projectPoints(world, rvec, tvec, K, dist)
        corners = corners.reshape(4, 2)
        top = corners[1] - corners[0]
        found[marker_id] = Marker(marker_id, tuple(corners.mean(axis=0)),
                                  float(np.arctan2(top[1], top[0])), corners)
    image = np.zeros((720, 1280, 3), np.uint8)
    return image, found, K, dist


def test_real_anchor_coordinates_are_direct_xy_centimetres():
    assert C.REAL_ANCHORS == {12: (0.10, 0.15), 13: (-0.10, 0.35), 11: (0.10, 0.35)}


def test_three_anchor_pnp_maps_pixels_back_to_robot_xy():
    image, found, K, dist = _synthetic_case()
    cam = TableCamera.fit(image, C.REAL_ANCHORS, C.ANCHOR_SIZE, found=found,
                          K=K, dist_coeffs=dist, camera_serial="synthetic")
    assert set(cam.anchors_used) == {11, 12, 13}
    assert cam.error_px < 1e-4
    for marker_id, expected in C.REAL_ANCHORS.items():
        actual = cam.to_table(*found[marker_id].center_px, height=0.0)
        # The arithmetic mean of four perspective-projected corners is not exactly the
        # projection of the square centre; sub-millimetre agreement is the correct bound.
        assert np.allclose(actual, expected, atol=5e-4), (marker_id, actual, expected)


def test_three_anchor_calibration_round_trip():
    image, found, K, dist = _synthetic_case()
    cam = TableCamera.fit(image, C.REAL_ANCHORS, C.ANCHOR_SIZE, found=found,
                          K=K, dist_coeffs=dist, camera_serial="synthetic")
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / "camera.json"
        cam.save(path)
        loaded = TableCamera.load(path)
    assert loaded.camera_serial == "synthetic"
    assert loaded.image_size == (1280, 720)
    assert loaded.anchors_xy == C.REAL_ANCHORS
    assert np.allclose(loaded.K, K)


if __name__ == "__main__":
    test_real_anchor_coordinates_are_direct_xy_centimetres()
    test_three_anchor_pnp_maps_pixels_back_to_robot_xy()
    test_three_anchor_calibration_round_trip()
    print("PASS: three-anchor calibration")
