"""Pixels <-> table millimetres for the overhead camera, and ArUco detection.

The table is a plane (z = 0), so one 3x3 homography H maps image pixels to table x, y.
H comes from 4 ArUco "anchor" markers taped at measured table points (config.ANCHORS);
the same code runs on a sim render and on the real webcam.
Objects above the table (phone back 7.8 mm, adapter top 37 mm) are off the plane: correct
with `height` (pinhole: scale toward the image centre by (cam_h - height)/cam_h).

This module has no RUA and no Gemini: it is unit-testable on saved JPEGs.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


@dataclass
class Marker:
    id: int
    center_px: tuple[float, float]
    yaw_px: float          # direction of the marker's top edge in the image, radians
    corners: np.ndarray    # 4x2, OpenCV order: TL, TR, BR, BL


def decode(jpeg: bytes) -> np.ndarray:
    return cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)


def _params() -> "cv2.aruco.DetectorParameters":
    p = cv2.aruco.DetectorParameters()
    # Close-up markers (the adapter seen by the wrist camera fills ~240 px) need a larger
    # adaptive-threshold window than the default 23 px, or their big cells never binarise.
    p.adaptiveThreshWinSizeMax = 53
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return p


DETECTOR_PARAMS = _params()


def detect_markers(image: np.ndarray) -> dict[int, Marker]:
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    corners, ids, _ = cv2.aruco.ArucoDetector(DICT, DETECTOR_PARAMS).detectMarkers(gray)
    found = {}
    for c, i in zip(corners if ids is not None else [], ids.ravel() if ids is not None else []):
        c = c.reshape(4, 2)
        top = c[1] - c[0]
        found[int(i)] = Marker(int(i), tuple(c.mean(axis=0)), math.atan2(top[1], top[0]), c)
    return found


@dataclass
class TableMap:
    H: np.ndarray                    # pixel -> table xy (metres)
    camera_xy: tuple[float, float]   # camera above this table point (for height correction)
    camera_height: float

    def to_table(self, px, py, height: float = 0.0) -> tuple[float, float]:
        v = self.H @ np.array([px, py, 1.0])
        x, y = v[0] / v[2], v[1] / v[2]
        # A point at `height` projects as if it were further from the camera axis.
        s = (self.camera_height - height) / self.camera_height
        cx, cy = self.camera_xy
        return cx + (x - cx) * s, cy + (y - cy) * s

    def yaw_to_table(self, px, py, yaw_px: float, height: float = 0.0) -> float:
        """Image direction -> table yaw, by mapping a short segment."""
        x0, y0 = self.to_table(px, py, height)
        x1, y1 = self.to_table(px + 20 * math.cos(yaw_px), py + 20 * math.sin(yaw_px), height)
        return math.atan2(y1 - y0, x1 - x0)

    def save(self, path: Path) -> None:
        path.write_text(json.dumps({"H": self.H.tolist(), "camera_xy": self.camera_xy,
                                    "camera_height": self.camera_height}, indent=1))

    @classmethod
    def load(cls, path: Path) -> "TableMap":
        d = json.loads(path.read_text())
        return cls(np.array(d["H"]), tuple(d["camera_xy"]), d["camera_height"])


def calibrate_from_anchors(image: np.ndarray, anchors: dict[int, tuple[float, float]],
                           camera_xy, camera_height) -> TableMap:
    """Homography from ArUco anchor markers taped flat at measured table points.

    Why anchors and not the checkerboard: a square checkerboard looks the same rotated by
    90 deg, so it cannot tell the table's +X from +Y; marker IDs can. Use the checkerboard
    for lens intrinsics (cv2.calibrateCamera) if the webcam distorts, then anchors here.
    Uses all 4 corners of every anchor (marker size does not matter: centres are used).
    """
    found = detect_markers(image)
    ids = [i for i in anchors if i in found]
    if len(ids) < 4:
        raise RuntimeError(f"need 4 anchors, saw {sorted(found)}; expected {sorted(anchors)}")
    px = np.array([found[i].center_px for i in ids], np.float64)
    xy = np.array([anchors[i] for i in ids], np.float64)
    H, _ = cv2.findHomography(px, xy)
    return TableMap(H, tuple(camera_xy), camera_height)
