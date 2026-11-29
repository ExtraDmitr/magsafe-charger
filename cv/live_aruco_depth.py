"""Identify ArUco markers and measure their 3D position with a RealSense D435i.

Coordinates use the RealSense optical frame and metres:
X points right in the image, Y points down, and Z points forward from the camera.
The reported range is the Euclidean distance from the camera to the marker centre.
This program is perception-only and never connects to the robot arm.
"""

from __future__ import annotations

import math
import statistics
import time
from dataclasses import dataclass

import cv2
import numpy as np
import pyrealsense2 as rs

from charger.perception.table import Marker, detect_markers
from cv.benchmark_target import BenchmarkTarget, project_magsafe_benchmark
from cv.check_camera import annotate_markers
from cv.orientation import draw_item_top, item_top_heading_deg


@dataclass(frozen=True)
class MarkerPosition:
    """A marker centre expressed in the camera optical coordinate frame."""

    marker_id: int
    x: float
    y: float
    z: float
    range_m: float


def median_depth(
    depth_frame: rs.depth_frame,
    centre_px: tuple[float, float],
    radius: int = 3,
) -> float | None:
    """Return median valid depth in a square around a marker centre, in metres."""
    cx, cy = (int(round(value)) for value in centre_px)
    width, height = depth_frame.get_width(), depth_frame.get_height()
    samples: list[float] = []
    for y in range(max(0, cy - radius), min(height, cy + radius + 1)):
        for x in range(max(0, cx - radius), min(width, cx + radius + 1)):
            distance = depth_frame.get_distance(x, y)
            if math.isfinite(distance) and distance > 0.0:
                samples.append(distance)
    return statistics.median(samples) if samples else None


def locate_marker(
    marker: Marker,
    depth_frame: rs.depth_frame,
    intrinsics: rs.intrinsics,
) -> MarkerPosition | None:
    """Deproject a marker centre and its aligned depth into camera-frame XYZ."""
    depth_m = median_depth(depth_frame, marker.center_px)
    if depth_m is None:
        return None
    pixel = [float(marker.center_px[0]), float(marker.center_px[1])]
    x, y, z = rs.rs2_deproject_pixel_to_point(intrinsics, pixel, depth_m)
    return MarkerPosition(marker.id, x, y, z, math.sqrt(x * x + y * y + z * z))


def locate_pixel(
    marker_id: int,
    pixel: tuple[float, float],
    depth_frame: rs.depth_frame,
    intrinsics: rs.intrinsics,
) -> MarkerPosition | None:
    """Deproject an arbitrary aligned colour pixel into camera-frame XYZ."""
    depth_m = median_depth(depth_frame, pixel)
    if depth_m is None:
        return None
    x, y, z = rs.rs2_deproject_pixel_to_point(
        intrinsics, [float(pixel[0]), float(pixel[1])], depth_m
    )
    return MarkerPosition(marker_id, x, y, z, math.sqrt(x * x + y * y + z * z))


def draw_position(image: np.ndarray, marker: Marker, position: MarkerPosition | None) -> None:
    """Draw XYZ and range beside a marker centre."""
    cx, cy = (int(round(value)) for value in marker.center_px)
    if position is None:
        text = f"ID {marker.id}: no depth"
    else:
        text = (
            f"ID {marker.id}: range {position.range_m:.3f} m | "
            f"XYZ {position.x:+.3f}, {position.y:+.3f}, {position.z:.3f} m"
        )
    cv2.putText(
        image,
        text,
        (max(5, cx - 100), min(image.shape[0] - 8, cy + 28)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )


def draw_benchmark_target(
    image: np.ndarray,
    marker: Marker,
    target: BenchmarkTarget,
    position: MarkerPosition | None,
) -> None:
    """Draw the estimated, non-actuating MagSafe centre benchmark."""
    centre = tuple(np.rint(marker.center_px).astype(int))
    target_px = tuple(np.rint(target.pixel).astype(int))
    cv2.line(image, centre, target_px, (255, 255, 0), 2, cv2.LINE_AA)
    cv2.drawMarker(
        image,
        target_px,
        (255, 255, 0),
        cv2.MARKER_CROSS,
        24,
        3,
        cv2.LINE_AA,
    )
    offset_mm = target.top_offset_m * 1000.0
    label = f"BENCHMARK MAGSAFE {offset_mm:.1f} mm"
    cv2.putText(
        image,
        label,
        (max(5, target_px[0] - 120), max(22, target_px[1] - 25)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.55,
        (255, 255, 0),
        2,
        cv2.LINE_AA,
    )
    if position is not None:
        xyz = f"XYZ {position.x:+.3f}, {position.y:+.3f}, {position.z:.3f} m"
        cv2.putText(
            image,
            xyz,
            (max(5, target_px[0] - 120), min(image.shape[0] - 8, target_px[1] + 25)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (255, 255, 0),
            2,
            cv2.LINE_AA,
        )


def main() -> None:
    """Run synchronized D435i color/depth marker localization until Q or Esc."""
    pipeline = rs.pipeline()
    config = rs.config()
    config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    align_to_color = rs.align(rs.stream.color)
    colorizer = rs.colorizer()

    profile = pipeline.start(config)
    device = profile.get_device()
    serial = device.get_info(rs.camera_info.serial_number)
    name = device.get_info(rs.camera_info.name)
    print(f"camera={name} serial={serial}")
    print("Coordinates: X right, Y down, Z forward. Units: metres.")
    print("Press Q or Esc in the viewer to stop.")

    last_report = 0.0
    try:
        while True:
            frames = align_to_color.process(pipeline.wait_for_frames())
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                continue

            color = np.asanyarray(color_frame.get_data())
            markers = detect_markers(color)
            annotated = annotate_markers(color, markers)
            intrinsics = depth_frame.profile.as_video_stream_profile().intrinsics
            positions = {
                marker_id: locate_marker(marker, depth_frame, intrinsics)
                for marker_id, marker in markers.items()
            }
            benchmark_targets = {
                marker_id: project_magsafe_benchmark(marker)
                for marker_id, marker in markers.items()
            }
            benchmark_positions = {
                marker_id: (
                    locate_pixel(marker_id, target.pixel, depth_frame, intrinsics)
                    if target is not None
                    else None
                )
                for marker_id, target in benchmark_targets.items()
            }
            for marker_id, marker in markers.items():
                draw_position(annotated, marker, positions[marker_id])
                draw_item_top(annotated, marker)
                target = benchmark_targets[marker_id]
                if target is not None:
                    draw_benchmark_target(
                        annotated, marker, target, benchmark_positions[marker_id]
                    )

            now = time.monotonic()
            if markers and now - last_report >= 0.5:
                for marker_id in sorted(markers):
                    position = positions[marker_id]
                    if position is None:
                        print(f"ID {marker_id}: no valid depth")
                    else:
                        heading = item_top_heading_deg(markers[marker_id])
                        heading_text = (
                            f" item_top={heading:.1f} deg" if heading is not None else ""
                        )
                        print(
                            f"ID {marker_id}: X={position.x:+.3f} m "
                            f"Y={position.y:+.3f} m Z={position.z:.3f} m "
                            f"range={position.range_m:.3f} m{heading_text}"
                        )
                    target = benchmark_targets[marker_id]
                    target_position = benchmark_positions[marker_id]
                    if target is not None and target_position is not None:
                        print(
                            f"ID {marker_id} benchmark MagSafe: "
                            f"X={target_position.x:+.3f} m "
                            f"Y={target_position.y:+.3f} m "
                            f"Z={target_position.z:.3f} m "
                            f"range={target_position.range_m:.3f} m"
                        )
                last_report = now

            depth_colour = np.asanyarray(colorizer.colorize(depth_frame).get_data())
            cv2.putText(
                annotated,
                "DICT_4X4_50 | X right, Y down, Z forward | Q/Esc: quit",
                (8, 24),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
            cv2.putText(
                annotated,
                "BENCHMARK ONLY - LOOSE MARKERS - DO NOT COMMAND ROBOT",
                (8, annotated.shape[0] - 12),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )
            viewer = np.hstack((annotated, depth_colour))
            cv2.imshow("D435i ArUco 3D localization (colour | aligned depth)", viewer)
            if cv2.waitKey(1) & 0xFF in (27, ord("q"), ord("Q")):
                break
    finally:
        pipeline.stop()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()

