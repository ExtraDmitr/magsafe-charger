"""Load the correct pixel-to-robot mapping for simulation or the real D435i.

Simulation keeps the original four-centre homography.  The real setup uses a calibrated
camera pose fitted from the three fixed ArUco anchors and the D435i's own intrinsics.
"""
from __future__ import annotations

from pathlib import Path

from .. import config as C
from .pnp import TableCamera
from .table import TableMap


def load_mapper(root: Path):
    if C.SIM:
        return TableMap.load(root / "calib" / C.TABLE_MAP_FILE)

    path = root / "calib" / C.TABLE_CAMERA_FILE
    if not path.exists():
        raise RuntimeError(
            f"missing {path}; stop RUA's ownership of the D435i and run "
            "`python scripts/calibrate_three_anchors.py`, then restart the station"
        )
    camera = TableCamera.load(path)
    expected_ids = set(C.REAL_ANCHORS)
    if set(camera.anchors_used) != expected_ids:
        raise RuntimeError(
            f"camera calibration used anchors {sorted(camera.anchors_used)}, "
            f"but config expects {sorted(expected_ids)}; recalibrate"
        )
    if camera.anchors_xy is not None:
        for marker_id, expected in C.REAL_ANCHORS.items():
            actual = camera.anchors_xy.get(marker_id)
            if actual is None or max(abs(a - b) for a, b in zip(actual, expected)) > 1e-6:
                raise RuntimeError(
                    f"anchor {marker_id} coordinates changed from {actual} to {expected}; recalibrate"
                )
    return camera
