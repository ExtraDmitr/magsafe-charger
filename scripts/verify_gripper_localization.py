"""Overlay RUA's measured tool point on the calibrated D435i image without moving the arm.

The arm may be disabled or holding.  This script takes no lease, enables nothing and sends
no motion command.  A visible marker on the gripper is drawn only as a visual reference;
its centre is not assumed to be the tool centre until a rigid marker-to-tool offset is
measured.
"""
from __future__ import annotations

import argparse
import asyncio
import os
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
os.environ.setdefault("CHARGER_SIM", "0")

from charger import config as C  # noqa: E402
from charger.perception.pnp import TableCamera  # noqa: E402
from charger.perception.table import detect_markers  # noqa: E402
from hebbian_rua.client.station_client import StationClient  # noqa: E402


async def run(output: Path, gripper_marker_id: int | None) -> int:
    calibration = ROOT / "calib" / C.TABLE_CAMERA_FILE
    if not calibration.exists():
        print(f"missing {calibration}; run scripts/calibrate_three_anchors.py first")
        return 1
    cam = TableCamera.load(calibration)

    async with StationClient() as station:
        arm_name = await station.resolve_arm_name(C.ARM)
        state = await station.arm(arm_name).state()
        if state.tool is None:
            print("RUA has no tool pose yet. Read/verify the arm calibration; no motion was sent.")
            return 1
        jpeg = (await station.camera_jpeg(C.OVERHEAD_CAMERA)).jpeg

    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    ids, anchor_error = cam.validate_anchors(image, C.REAL_ANCHORS, C.ANCHOR_SIZE)
    xyz = tuple(float(v) for v in state.tool.position)
    u, v = cam.project_world(xyz)
    predicted = (int(round(u)), int(round(v)))
    inside = 0 <= predicted[0] < image.shape[1] and 0 <= predicted[1] < image.shape[0]
    colour = (0, 255, 0) if inside else (0, 0, 255)
    cv2.drawMarker(image, predicted, colour, cv2.MARKER_CROSS, 36, 3, cv2.LINE_AA)
    cv2.putText(image, "RUA TOOL CENTRE", (max(5, predicted[0] + 12), max(25, predicted[1] - 12)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, colour, 2, cv2.LINE_AA)

    if gripper_marker_id is not None:
        marker = detect_markers(image).get(gripper_marker_id)
        if marker is not None:
            centre = tuple(np.rint(marker.center_px).astype(int))
            cv2.circle(image, centre, 12, (255, 0, 255), 2, cv2.LINE_AA)
            cv2.putText(image, f"ID {gripper_marker_id}: marker centre, not TCP",
                        (max(5, centre[0] + 12), min(image.shape[0] - 8, centre[1] + 28)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 255), 2, cv2.LINE_AA)
        else:
            print(f"gripper reference ID {gripper_marker_id} was not visible")

    output.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output), image)
    print(f"tool robot XYZ = ({xyz[0]:+.4f}, {xyz[1]:+.4f}, {xyz[2]:+.4f}) m")
    print(f"predicted image pixel = ({u:.1f}, {v:.1f}), inside_frame={inside}")
    print(f"calibration serial = {cam.camera_serial or 'not recorded'}; error={cam.error_px:.3f}px")
    print(f"live anchors = {ids}; live reprojection error={anchor_error:.3f}px")
    print(f"saved {output}")
    return 0 if inside else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output", type=Path, default=ROOT / "outputs" / "gripper_localization.jpg")
    ap.add_argument("--gripper-marker-id", type=int, default=10,
                    help="visual reference marker on the moving arm; use -1 to disable")
    a = ap.parse_args()
    marker_id = None if a.gripper_marker_id < 0 else a.gripper_marker_id
    return asyncio.run(run(a.output, marker_id))


if __name__ == "__main__":
    raise SystemExit(main())
