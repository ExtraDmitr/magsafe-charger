"""Show a live camera feed and label every detected ArUco marker ID.

The detector uses the same DICT_4X4_50 configuration as the charger runtime.
It is perception-only: it does not connect to RUA or command the robot arm.
"""

from __future__ import annotations

import argparse
import platform

import cv2

from charger.perception.table import detect_markers
from cv.check_camera import annotate_markers
from cv.orientation import draw_item_top


def parse_args() -> argparse.Namespace:
    """Return camera and display options."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--camera",
        type=int,
        default=0,
        help="OpenCV camera index; this Windows D435i currently appears as 2",
    )
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    return parser.parse_args()


def open_camera(index: int, width: int, height: int) -> cv2.VideoCapture:
    """Open a camera with the most reliable backend for the current OS."""
    backend = cv2.CAP_DSHOW if platform.system() == "Windows" else cv2.CAP_ANY
    capture = cv2.VideoCapture(index, backend)
    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError(f"could not open camera {index}")
    return capture


def main() -> None:
    """Read frames, annotate ArUco IDs, and display them until Q or Esc."""
    args = parse_args()
    capture = open_camera(args.camera, args.width, args.height)
    previous_ids: tuple[int, ...] | None = None

    print("Live ArUco detector started. Press Q or Esc in the video window to stop.")
    try:
        while True:
            ok, frame = capture.read()
            if not ok:
                raise RuntimeError(f"camera {args.camera} stopped returning frames")

            markers = detect_markers(frame)
            marker_ids = tuple(sorted(markers))
            if marker_ids != previous_ids:
                print(f"markers={list(marker_ids)}")
                previous_ids = marker_ids

            annotated = annotate_markers(frame, markers)
            for marker in markers.values():
                draw_item_top(annotated, marker)
            status = (
                f"camera {args.camera} | DICT_4X4_50 | "
                f"IDs: {', '.join(map(str, marker_ids)) if marker_ids else 'none'}"
            )
            cv2.putText(
                annotated,
                status,
                (12, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
            cv2.imshow("D435i ArUco identification", annotated)

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                break
    finally:
        capture.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

