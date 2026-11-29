"""Did the adapter end up on the phone? L0 answers from the overhead ArUco; L3 swaps in
Gemini looking at the wrist camera (gemini.check_attached)."""
from __future__ import annotations

import math

from .. import config as C
from ..perception.table import TableMap, decode, detect_markers


async def adapter_on_phone_aruco(robot, table: TableMap, phone_pose, log) -> bool:
    jpeg = await robot.camera_jpeg(C.OVERHEAD_CAMERA)
    image = decode(jpeg)
    if hasattr(table, "validate_image"):
        table.validate_anchors(image, C.REAL_ANCHORS, C.ANCHOR_SIZE)
    m = detect_markers(image).get(C.ADAPTER_ARUCO_ID)
    if m is None:
        log("check: adapter marker not visible")
        return False
    h = C.PHONE_SIZE[2] + C.ADAPTER_HEIGHT
    ax, ay = table.to_table(*m.center_px, height=h)
    mx, my = phone_pose.magsafe_xy()
    err = math.hypot(ax - mx, ay - my)
    log(f"check: adapter {err*1000:.1f} mm from the MagSafe spot (limit {C.ATTACH_TOLERANCE*1000:.0f})")
    return err < C.ATTACH_TOLERANCE
