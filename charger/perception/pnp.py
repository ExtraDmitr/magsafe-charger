"""Camera pose from table anchor markers (PnP), then pixels -> table points at any height.

Why not the flat homography (table.py) for the real side camera: the D435i looks across the
table at an angle, and the adapter's marker sits 37 mm above the table. A homography of the
table plane puts raised points centimetres off. Knowing the camera pose, we intersect each
pixel's ray with the plane z = h (h = height of the marker we look at).

    cam = TableCamera.fit(image, C.ANCHORS, C.ANCHOR_SIZE)      # real setup: 3 anchors
    x, y = cam.to_table(u, v, height=C.ADAPTER_HEIGHT)          # metres, RUA world frame
    x, y, yaw = cam.marker_on_plane(marker, z=...)              # centre + top-edge direction

How it fits: each anchor contributes its 4 corners (side ANCHOR_SIZE, centre measured). The
way each marker was taped (top edge toward +x, +y, -x or -y) is unknown, so all 4^n
orientation combinations are tried and the one with the smallest reprojection error wins.
For commissioning, pass the D435i colour intrinsics and distortion coefficients read from
librealsense.  The field-of-view approximation remains available only for legacy/dry-run use.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

import cv2
import numpy as np

from .table import Marker, detect_markers


def detect_markers_upscaled(image: np.ndarray, scale: int = 2) -> dict[int, Marker]:
    """detect_markers on an enlarged copy (finds ~15 px markers), coordinates mapped back."""
    big = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    out = {}
    for k, m in detect_markers(big).items():
        out[k] = Marker(m.id, (m.center_px[0] / scale, m.center_px[1] / scale), m.yaw_px, m.corners / scale)
    return out

D435_HFOV_DEG = 69.4                 # RGB sensor, Intel datasheet (guess for our unit)
WRIST_HFOV_DEG = 75.0                # wrist cam (HBVCAM): GUESS, not measured


def intrinsics(width: int, height: int, hfov_deg: float = D435_HFOV_DEG) -> np.ndarray:
    f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[f, 0, width / 2], [0, f, height / 2], [0, 0, 1]], float)


def marker_corners_3d(center_xy, size: float, up_xy) -> np.ndarray:
    """Table points of a flat marker's corners in OpenCV order TL, TR, BR, BL, seen from above.
    up_xy = unit direction of the marker's top edge on the table."""
    c, u = np.asarray(center_xy, float), np.asarray(up_xy, float)
    r = np.array([u[1], -u[0]])                      # 'right' = up turned clockwise (from above)
    h = size / 2
    pts = [c + h * u - h * r, c + h * u + h * r, c - h * u + h * r, c - h * u - h * r]
    return np.array([[p[0], p[1], 0.0] for p in pts])


UPS = [(1, 0), (0, 1), (-1, 0), (0, -1)]             # top edge toward +x, +y, -x, -y


@dataclass
class TableCamera:
    K: np.ndarray
    dist_coeffs: np.ndarray
    rvec: np.ndarray
    tvec: np.ndarray
    error_px: float                      # mean reprojection error of the anchor corners
    anchors_used: list[int]
    orientation: dict[int, tuple[int, int]]
    image_size: tuple[int, int] | None = None   # (width, height), because K is resolution-specific
    camera_serial: str | None = None
    anchors_xy: dict[int, tuple[float, float]] | None = None

    @classmethod
    def fit(cls, image: np.ndarray, anchors: dict[int, tuple[float, float]], size: float, *,
            min_anchors: int = 3, hfov_deg: float = D435_HFOV_DEG, found=None,
            K: np.ndarray | None = None, dist_coeffs: np.ndarray | None = None,
            camera_serial: str | None = None) -> "TableCamera":
        found = detect_markers(image) if found is None else found
        ids = [i for i in anchors if i in found]
        if len(ids) < min_anchors:
            raise RuntimeError(f"need >= {min_anchors} anchors in view, saw {sorted(found)}; anchors {sorted(anchors)}")
        K = intrinsics(image.shape[1], image.shape[0], hfov_deg) if K is None else np.asarray(K, float)
        dist = np.zeros((5, 1), float) if dist_coeffs is None else np.asarray(dist_coeffs, float).reshape(-1, 1)
        img_pts = np.concatenate([found[i].corners for i in ids]).astype(np.float64)
        best = None
        for ups in itertools.product(UPS, repeat=len(ids)):
            obj = np.concatenate([marker_corners_3d(anchors[i], size, u) for i, u in zip(ids, ups)])
            ok, rvec, tvec = cv2.solvePnP(obj, img_pts, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok:
                continue
            proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
            err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - img_pts, axis=1)))
            cam_z = float((-cv2.Rodrigues(rvec)[0].T @ tvec)[2, 0])
            if cam_z <= 0:                               # camera must be above the table
                continue
            if best is None or err < best[0]:
                best = (err, rvec, tvec, dict(zip(ids, ups)))
        if best is None:
            raise RuntimeError("PnP failed for every marker orientation")
        err, rvec, tvec, orient = best
        return cls(K, dist, rvec, tvec, err, ids, orient,
                   (image.shape[1], image.shape[0]), camera_serial,
                   {int(i): tuple(map(float, anchors[i])) for i in ids})

    def save(self, path) -> None:
        import json
        from pathlib import Path
        Path(path).write_text(json.dumps({
            "K": self.K.tolist(), "dist_coeffs": self.dist_coeffs.ravel().tolist(),
            "rvec": self.rvec.ravel().tolist(), "tvec": self.tvec.ravel().tolist(),
            "error_px": self.error_px, "anchors_used": self.anchors_used,
            "orientation": {str(k): v for k, v in self.orientation.items()},
            "image_size": self.image_size, "camera_serial": self.camera_serial,
            "anchors_xy": ({str(k): v for k, v in self.anchors_xy.items()}
                           if self.anchors_xy is not None else None)}, indent=1))

    @classmethod
    def load(cls, path) -> "TableCamera":
        import json
        from pathlib import Path
        d = json.loads(Path(path).read_text())
        anchors_xy = d.get("anchors_xy")
        return cls(np.array(d["K"], float),
                   np.array(d.get("dist_coeffs", [0, 0, 0, 0, 0]), float).reshape(-1, 1),
                   np.array(d["rvec"], float).reshape(3, 1),
                   np.array(d["tvec"], float).reshape(3, 1),
                   float(d["error_px"]), [int(i) for i in d["anchors_used"]],
                   {int(k): tuple(v) for k, v in d["orientation"].items()},
                   tuple(d["image_size"]) if d.get("image_size") else None,
                   d.get("camera_serial"),
                   ({int(k): tuple(map(float, v)) for k, v in anchors_xy.items()}
                    if anchors_xy else None))

    def validate_image(self, image: np.ndarray) -> None:
        """Refuse a frame whose resolution does not match the intrinsics used to calibrate."""
        if self.image_size is None:
            return
        actual = (int(image.shape[1]), int(image.shape[0]))
        if actual != self.image_size:
            raise RuntimeError(f"camera frame is {actual}, calibration expects {self.image_size}")

    def validate_anchors(self, image: np.ndarray, anchors: dict[int, tuple[float, float]],
                         size: float, *, min_visible: int = 2,
                         max_error_px: float = 4.0) -> tuple[list[int], float]:
        """Detect camera/anchor movement by comparing live and calibrated anchor corners.

        Calibration needs all three fixed markers.  Runtime validation accepts two so a
        single anchor may be briefly occluded by the arm, but otherwise fails closed.
        """
        self.validate_image(image)
        found = detect_markers(image)
        ids = [i for i in anchors if i in found and i in self.orientation]
        if len(ids) < min_visible:
            raise RuntimeError(
                f"camera calibration check needs >= {min_visible} fixed anchors; "
                f"saw {sorted(found)}, expected {sorted(anchors)}"
            )
        errors = []
        for marker_id in ids:
            world = marker_corners_3d(anchors[marker_id], size, self.orientation[marker_id])
            projected, _ = cv2.projectPoints(
                world, self.rvec, self.tvec, self.K, self.dist_coeffs
            )
            errors.extend(np.linalg.norm(
                projected.reshape(4, 2) - found[marker_id].corners, axis=1
            ))
        error = float(np.mean(errors))
        if error > max_error_px:
            raise RuntimeError(
                f"fixed-anchor check changed by {error:.1f}px (limit {max_error_px:.1f}px); "
                "camera or anchors moved, so recalibrate before motion"
            )
        return ids, error

    @property
    def position(self) -> np.ndarray:
        """Camera centre in the table/world frame (m)."""
        R = cv2.Rodrigues(self.rvec)[0]
        return (-R.T @ self.tvec).ravel()

    def to_table(self, u: float, v: float, height: float = 0.0) -> tuple[float, float]:
        """Pixel -> point on the horizontal plane at ``height`` (m)."""
        R = cv2.Rodrigues(self.rvec)[0]
        undistorted = cv2.undistortPoints(
            np.array([[[float(u), float(v)]]]), self.K, self.dist_coeffs, P=self.K
        )[0, 0]
        ray_cam = np.linalg.inv(self.K) @ np.array([undistorted[0], undistorted[1], 1.0])
        ray = R.T @ ray_cam
        o = self.position
        if abs(ray[2]) < 1e-9:
            raise RuntimeError("camera ray is parallel to the requested table plane")
        s = (height - o[2]) / ray[2]
        if s <= 0:
            raise RuntimeError("requested table plane lies behind the camera ray")
        p = o + s * ray
        return float(p[0]), float(p[1])

    def yaw_to_table(self, px: float, py: float, yaw_px: float, height: float = 0.0) -> float:
        """Image direction -> robot-table yaw on the horizontal plane at ``height``."""
        x0, y0 = self.to_table(px, py, height)
        x1, y1 = self.to_table(px + 20 * math.cos(yaw_px), py + 20 * math.sin(yaw_px), height)
        return math.atan2(y1 - y0, x1 - x0)

    def project_world(self, xyz) -> tuple[float, float]:
        """Project a robot-world point into the calibrated colour image."""
        p = np.asarray(xyz, float).reshape(1, 3)
        image, _ = cv2.projectPoints(p, self.rvec, self.tvec, self.K, self.dist_coeffs)
        u, v = image.reshape(2)
        return float(u), float(v)

    def marker_on_plane(self, m: Marker, z: float) -> tuple[float, float, float]:
        """(x, y, yaw) of a flat marker lying at height z. yaw = direction of its top edge."""
        c = m.corners
        x, y = self.to_table(*m.center_px, z)
        top_mid = (c[0] + c[1]) / 2
        tx, ty = self.to_table(*top_mid, z)
        return x, y, math.atan2(ty - y, tx - x)
