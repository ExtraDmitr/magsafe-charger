"""Where is phone N (and the adapter) on the table? The perception step of every level.

L0: ArUco sticker on each phone -> marker pose in the image -> table map -> phone centre
    (the sticker sits at a known spot on the phone back, config.PHONE_MARKER_OFFSET).
L1: gemini_vision.find_phone() returns the same PhonePose from the image alone; we keep
    this ArUco result next to it as ground truth for the run log.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .. import config as C
from .orientation import item_top_yaw_table
from .table import TableMap, decode, detect_markers


@dataclass
class PhonePose:
    name: str
    x: float
    y: float
    yaw: float           # phone top direction on the table, radians
    source: str          # "aruco" or "gemini"

    def magsafe_xy(self) -> tuple[float, float]:
        ox, oy = C.MAGSAFE_OFFSET
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * ox - s * oy, self.y + s * ox + c * oy


def locate_phones_aruco(jpeg: bytes, table: TableMap) -> dict[str, PhonePose]:
    image = decode(jpeg)
    if hasattr(table, "validate_image"):
        table.validate_anchors(image, C.REAL_ANCHORS, C.ANCHOR_SIZE)
    markers = detect_markers(image)
    out = {}
    h = C.PHONE_SIZE[2]
    for phone in C.PHONES.values():
        m = markers.get(phone.aruco_id)
        if m is None:
            continue
        mx, my = table.to_table(*m.center_px, height=h)
        yaw = item_top_yaw_table(m, table, h) + C.PHONE_MARKER_YAW
        ox, oy = C.PHONE_MARKER_OFFSET          # marker position in the phone frame
        c, s = math.cos(yaw), math.sin(yaw)
        x, y = mx - (c * ox - s * oy), my - (s * ox + c * oy)
        out[phone.name] = PhonePose(phone.name, x, y, math.atan2(math.sin(yaw), math.cos(yaw)), "aruco")
    return out
