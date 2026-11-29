"""Calibrate the fixed D435i to the SO-101 base using the three measured anchors.

This is read-only with respect to the robot: it never connects to RUA and never moves or
enables the arm.  It opens the D435i directly so librealsense can provide the colour
intrinsics that belong to the captured frame.

Before running, stop any RUA/media process that owns the D435i.  Keep the tripod and the
three anchors fixed after calibration.
"""
from __future__ import annotations

import argparse
import collections
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
os.environ.setdefault("CHARGER_SIM", "0")

from charger import config as C  # noqa: E402
from charger.perception.pnp import TableCamera  # noqa: E402
from charger.perception.table import detect_markers  # noqa: E402


def _signature(cam: TableCamera) -> tuple:
    return tuple((marker_id, *cam.orientation[marker_id]) for marker_id in sorted(cam.orientation))


def _draw(image: np.ndarray, cam: TableCamera) -> np.ndarray:
    out = image.copy()
    for marker_id, xy in C.REAL_ANCHORS.items():
        u, v = cam.project_world((xy[0], xy[1], 0.0))
        p = (int(round(u)), int(round(v)))
        cv2.drawMarker(out, p, (255, 0, 255), cv2.MARKER_CROSS, 24, 2)
        cv2.putText(out, f"expected {marker_id}", (p[0] + 8, p[1] - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 0, 255), 2, cv2.LINE_AA)
    cv2.putText(out, f"3-anchor fit {cam.error_px:.2f}px", (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, cv2.LINE_AA)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--serial", help="D435i serial; default selects the only connected RealSense")
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--samples", type=int, default=20, help="successful three-anchor fits to collect")
    ap.add_argument("--timeout", type=float, default=30.0)
    ap.add_argument("--max-error-px", type=float, default=2.5)
    ap.add_argument("--max-camera-spread-mm", type=float, default=8.0,
                    help="reject unstable camera positions across accepted frames")
    ap.add_argument("--output", type=Path, default=ROOT / "calib" / C.TABLE_CAMERA_FILE)
    a = ap.parse_args()

    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        raise SystemExit(
            "pyrealsense2 is required on the D435i host; install cv/requirements-realsense.txt"
        ) from exc

    print("Robot frame anchor centres (input was centimetres, stored as metres):")
    for marker_id, (x, y) in C.REAL_ANCHORS.items():
        print(f"  ID {marker_id}: x={x * 100:+.1f} cm, y={y * 100:+.1f} cm")
    print("No robot command will be sent.")

    pipeline = rs.pipeline()
    cfg = rs.config()
    if a.serial:
        cfg.enable_device(a.serial)
    cfg.enable_stream(rs.stream.color, a.width, a.height, rs.format.bgr8, a.fps)
    try:
        profile = pipeline.start(cfg)
    except Exception as exc:
        raise SystemExit(
            "Could not open the D435i. Stop RUA/media/viewer processes that own it, then retry: "
            f"{type(exc).__name__}: {exc}"
        ) from exc

    try:
        device = profile.get_device()
        serial = device.get_info(rs.camera_info.serial_number)
        stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
        intr = stream.get_intrinsics()
        K = np.array([[intr.fx, 0.0, intr.ppx], [0.0, intr.fy, intr.ppy], [0.0, 0.0, 1.0]])
        dist = np.asarray(intr.coeffs, float)
        print(f"D435i serial={serial}, colour={a.width}x{a.height}@{a.fps}")
        print(f"intrinsics fx={intr.fx:.3f} fy={intr.fy:.3f} p=({intr.ppx:.3f},{intr.ppy:.3f})")

        for _ in range(30):
            pipeline.wait_for_frames()

        candidates: list[tuple[TableCamera, np.ndarray]] = []
        deadline = time.monotonic() + a.timeout
        last_seen: list[int] = []
        while len(candidates) < a.samples and time.monotonic() < deadline:
            frame = pipeline.wait_for_frames().get_color_frame()
            if not frame:
                continue
            image = np.asanyarray(frame.get_data())
            found = detect_markers(image)
            last_seen = sorted(found)
            if not set(C.REAL_ANCHORS).issubset(found):
                continue
            cam = TableCamera.fit(
                image, C.REAL_ANCHORS, C.ANCHOR_SIZE,
                min_anchors=len(C.REAL_ANCHORS), found=found,
                K=K, dist_coeffs=dist, camera_serial=serial,
            )
            candidates.append((cam, image.copy()))
            print(f"sample {len(candidates):02}/{a.samples}: error={cam.error_px:.3f}px, "
                  f"camera=({cam.position[0]:+.3f},{cam.position[1]:+.3f},{cam.position[2]:+.3f})m")

        if not candidates:
            raise SystemExit(
                f"No valid frame saw all anchors {sorted(C.REAL_ANCHORS)}; last frame saw {last_seen}. "
                "Move only the camera view—not the measured anchors—until all three are clear."
            )

        counts = collections.Counter(_signature(cam) for cam, _ in candidates)
        winning_signature, count = counts.most_common(1)[0]
        consistent = [(cam, image) for cam, image in candidates if _signature(cam) == winning_signature]
        best, reference = min(consistent, key=lambda item: item[0].error_px)
        if count < max(3, math.ceil(len(candidates) * 0.6)):
            raise SystemExit(
                "Anchor orientation solution was unstable across frames. Flatten the markers, improve "
                "lighting and ensure each complete black border is visible."
            )
        positions = np.array([cam.position for cam, _ in consistent])
        median_position = np.median(positions, axis=0)
        spread_mm = float(np.max(np.linalg.norm(positions - median_position, axis=1)) * 1000.0)
        print(f"consistent orientation frames={len(consistent)}; camera-position spread={spread_mm:.2f} mm")
        if spread_mm > a.max_camera_spread_mm:
            raise SystemExit(
                f"Camera fit spread {spread_mm:.1f}mm exceeds {a.max_camera_spread_mm:.1f}mm; "
                "improve lighting, flatten the anchors and secure the tripod."
            )
        if best.error_px > a.max_error_px:
            raise SystemExit(
                f"Best reprojection error {best.error_px:.2f}px exceeds {a.max_error_px:.2f}px; "
                "do not use this calibration. Recheck marker centres, print size and flatness."
            )

        a.output.parent.mkdir(parents=True, exist_ok=True)
        tmp = a.output.with_suffix(a.output.suffix + ".tmp")
        best.save(tmp)
        os.replace(tmp, a.output)
        preview = ROOT / "outputs" / "three_anchor_calibration.jpg"
        preview.parent.mkdir(exist_ok=True)
        cv2.imwrite(str(preview), _draw(reference, best))
        print(f"saved {a.output}")
        print(f"saved visual check {preview}")
        print("Do not move the D435i tripod or any anchor. Next run verify_gripper_localization.py.")
        return 0
    finally:
        pipeline.stop()


if __name__ == "__main__":
    raise SystemExit(main())
