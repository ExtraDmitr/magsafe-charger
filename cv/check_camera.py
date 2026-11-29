"""Capture one camera frame and annotate any project ArUco markers it contains.

This is deliberately separate from the robot control path. It lets the vision
owner validate a MacBook camera and marker visibility without starting RUA,
Gemini, the simulator, or the SO-101 arm.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np

from charger.perception.table import Marker, detect_markers


def parse_args() -> argparse.Namespace:
    """Return command-line options for the camera smoke test."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--camera",
        type=int,
        default=0,
        help="OpenCV camera index (default: 0, normally the MacBook camera)",
    )
    parser.add_argument(
        "--warmup-frames",
        type=int,
        default=30,
        help="Frames to discard while exposure settles (default: 30)",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("cv/output/camera_check.jpg"),
        help="Annotated JPEG output path",
    )
    return parser.parse_args()


def capture_frame(camera_index: int, warmup_frames: int) -> np.ndarray:
    """Open a camera, allow exposure to settle, and return its newest frame."""
    capture = cv2.VideoCapture(camera_index)
    if not capture.isOpened():
        raise RuntimeError(
            f"could not open camera {camera_index}; check macOS Camera permission "
            "for Terminal/GitHub Desktop and try another --camera index"
        )

    frame = None
    try:
        for _ in range(max(1, warmup_frames)):
            ok, candidate = capture.read()
            if ok:
                frame = candidate
    finally:
        capture.release()

    if frame is None:
        raise RuntimeError(f"camera {camera_index} opened but returned no frames")
    return frame


def annotate_markers(image: np.ndarray, markers: dict[int, Marker]) -> np.ndarray:
    """Draw detected marker borders, IDs, centres, and top-edge direction."""
    annotated = image.copy()
    for marker_id, marker in sorted(markers.items()):
        corners = np.rint(marker.corners).astype(np.int32)
        centre = tuple(np.rint(marker.center_px).astype(int))
        cv2.polylines(annotated, [corners], True, (0, 255, 0), 2)
        cv2.circle(annotated, centre, 4, (0, 0, 255), -1)
        cv2.putText(
            annotated,
            f"ID {marker_id}",
            (centre[0] + 8, centre[1] - 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )
    return annotated


def main() -> None:
    """Run the standalone camera and ArUco detection smoke test."""
    args = parse_args()
    frame = capture_frame(args.camera, args.warmup_frames)
    markers = detect_markers(frame)
    annotated = annotate_markers(frame, markers)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(args.output), annotated):
        raise RuntimeError(f"failed to write {args.output}")

    print(f"camera={args.camera} resolution={frame.shape[1]}x{frame.shape[0]}")
    print(f"markers={sorted(markers)}")
    print(f"saved={args.output.resolve()}")


if __name__ == "__main__":
    main()

