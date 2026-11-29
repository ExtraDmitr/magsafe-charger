"""Every number the charger uses, in one place.

Tomorrow on the real table you tune numbers here, not code. Units: metres, radians,
world frame = RUA's: origin under the arm base on the table, +X forward, +Y left, +Z up.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass

# --- Station -------------------------------------------------------------------------
ARM = "arm"                         # RUA arm name (single-arm profiles call it "arm")
# RUA camera names. The station prefixes simulator cameras with "sim_"; on the real arm use
# the names you pass to `rua serve --camera overview=<dev> --camera wrist=<dev>`.
SIM = os.environ.get("CHARGER_SIM", "1") == "1"      # CHARGER_SIM=0 on the real arm
OVERHEAD_CAMERA = "sim_overview" if SIM else "overview"
WRIST_CAMERA = "sim_wrist" if SIM else "wrist"
LEASE_LABEL = "magsafe charger"
JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
REST_JOINTS = [0.0, -1.6, 1.5, 1.2, 0.0]   # sim start pose only (folded, like a parked arm)

# --- Motion --------------------------------------------------------------------------
SPEED_FAST = 0.8                    # rad/s, free moves in the air
SPEED_SLOW = 0.25                   # rad/s, the last few cm near the adapter/phone
# Hard cap on every joint speed we ever command (Robot wrapper + teleop). Real arm: keep it
# slow until the setup is trusted. Raise with CHARGER_MAX_SPEED=0.8 for fast sim runs.
MAX_SPEED = float(os.environ.get("CHARGER_MAX_SPEED", "0.3"))
HOVER_HEIGHT = 0.03                  # stop this far above a target before the slow descent
SAFE_HEIGHT = 0.07                   # travel height. Pointing straight down only reaches ~8 cm tool height (wrist_flex limit)

# Gripper opening as RUA sees it: 0 = closed, 1 = open (= 1.5 rad on the SO-101 profile).
# v5 needs ~0.9 rad to swing the long moving key clear: 0.9 / 1.5 = 0.6.
GRIPPER_RELEASE = 0.6
GRIPPER_HOLD = 0.0
PEEL_TILT = 0.35                    # rad of wrist_flex (~20 deg) that lifts one edge first
PEEL_LIFT = -0.12                   # rad of shoulder_lift (negative = up) after the tilt
SIDE_SLIDE = 0.014                  # park this far toward the fixed jaw, then slide on/off the key

# The adapter is held by its block, so RUA's "tool point" (stock fingers' midpoint) is NOT
# the block top. Block top of a held adapter, in RUA's tool frame (x = jaw closing axis,
# z = toward the jaw tips). Measured in sim by tests/test_02_tool_offset.py (spread 0.0 mm);
# re-measure on the real arm with calipers.
TOOL_IN_TOOLFRAME = (-0.0079, 0.0002, -0.0181)
JAW_YAW_OFFSET = math.pi    # RUA jaw yaw = adapter yaw + pi (gripper body x = -RUA tool x, checked in sim)
FIXED_JAW_SIGN = 1.0        # fixed jaw lies along +RUA tool x (= -gripper body x)
SEAT_CLEARANCE = 0.0005     # block-top target sits this far above the true seat
PLACE_PRESS = -0.002        # go this far below the seat when placing (magnet/table stops it)
PARK_TOOL = (0.20, 0.0, 0.07)     # tool point, out of the phones' way (pointing down, reachable)

# --- Places --------------------------------------------------------------------------
DOCK_CENTER = (0.200, 0.000)        # adapter centre in the dock (matches the v5 sim curbs)
ADAPTER_HEIGHT = 0.0373             # adapter base -> block top (site block_top)


@dataclass(frozen=True)
class Phone:
    name: str
    pose: tuple[float, float, float]    # x, y, yaw of the phone centre (yaw 0 = top of phone at +X)
    aruco_id: int
    rgba: tuple[float, float, float, float]
    description: str                    # what Gemini is told to look for


PHONE_SIZE = (0.1476, 0.0716, 0.0078)   # L x W x thickness, about an iPhone 15/16
PHONES = {
    "A": Phone("A", (0.170, 0.150, math.radians(10)), 1, (0.15, 0.30, 0.75, 1), "phone in a blue case"),
    "B": Phone("B", (0.170, -0.150, math.radians(-15)), 2, (0.85, 0.35, 0.25, 1), "phone in an orange case"),
}
PHONE_MARKER_SIZE = 0.030
# Sticker centre in the phone frame (x toward the phone top): near the bottom end.
PHONE_MARKER_OFFSET = (-(0.1476 / 2 - 0.030 / 2 - 0.006), 0.0)
PHONE_MARKER_YAW = 0.0      # fine adjustment after IDs 1/2 canonical-bottom -> phone-top convention
# Where the MagSafe ring sits on the phone back, in the phone frame (centre of the back).
MAGSAFE_OFFSET = (0.0, 0.0)

ADAPTER_ARUCO_ID = 0
ATTACH_TOLERANCE = 0.008    # adapter centre within 8 mm of the MagSafe spot = attached
ADAPTER_MARKER_SIZE = 0.025      # fills the 25 mm recess on the v5 block top

# --- Cameras / calibration -----------------------------------------------------------
OVERHEAD_CAMERA_POS = (0.17, 0.0, 0.70)
OVERHEAD_CAMERA_FOVY_DEG = 45
# ArUco 4x4 anchors taped flat at measured table points (id -> x, y).  The real setup has
# three fixed anchors.  Their coordinates were measured directly from the robot centre,
# which is (0, 0), so do not apply the older shoulder-pan-axis correction to them.
PAN_AXIS_X = 0.0388   # retained for legacy scripts that explicitly measure from the pan axis


def from_pan_axis(right_cm: float, forward_cm: float) -> tuple[float, float]:
    """Team measuring convention -> RUA world (x forward, y LEFT, metres, origin under base).
    Measure with a tape from the shoulder_pan axis: right = +, forward = +."""
    return (PAN_AXIS_X + forward_cm / 100.0, -right_cm / 100.0)


# Measured 2026-11-29 from the robot centre, in RUA world coordinates (x, y), centimetres
# converted to metres.  Three non-collinear markers are sufficient because the real-camera
# path fits all four corners of every marker with calibrated camera intrinsics (PnP); it does
# not use the old four-centre homography.
REAL_ANCHORS = {
    12: (0.10, 0.15),
    13: (-0.10, 0.35),
    11: (0.10, 0.35),
}
SIM_ANCHORS = {10: (0.32, 0.22), 11: (0.32, -0.22), 12: (0.05, 0.22), 13: (0.05, -0.22)}  # sim scene
ANCHORS = SIM_ANCHORS if SIM else REAL_ANCHORS
# Measured bias of the side camera's table positions, team convention (right +, forward +) in cm:
# what to ADD to the camera's estimate to get the true position. Fit from 2 anchors + a guessed
# lens, so it drifts away from markers 12/11. Update after each tape check.
OVERVIEW_CORRECTION_CM = (0.0, 0.0)
ANCHOR_SIZE = 0.030                 # black square side, measured on the real table markers (30 mm)
TABLE_MAP_FILE = "table_map_sim.json" if SIM else "table_map_real.json"   # sim/legacy homography only
TABLE_CAMERA_FILE = "table_camera_real.json"  # D435i intrinsics + camera-to-robot PnP
CHECKER_SQUARES = 8                 # inner corners = squares - 1
CHECKER_SQUARE_M = 0.025
CHECKER_CENTER = (0.17, 0.0)

# --- Physics (sim only) ----------------------------------------------------------------
MAGNET_FORCE_N = 10.0               # a real MagSafe holds roughly 1 kg straight off

# --- Gemini --------------------------------------------------------------------------
# Listed on 2026-11-29 with our key: gemini-4-argon, -carbon, -hydrogen, -neon. Both argon and
# neon do function calling; neon answered in 3.0 s vs argon 6.3 s, and the organisers list neon.
GEMINI_MODEL = os.environ.get("GEMINI_MODEL", "gemini-4-neon")

# --- Attach check source -------------------------------------------------------------------
# "camera": ArUco on the adapter (checks.py).  "phone": wait for the phone's own iPhone
# Shortcuts "charging" event (phone_status.py), which skips the visual check.
CHECK_SOURCE = os.environ.get("CHARGER_CHECK", "camera")
PHONE_EVENT_PORT = 8790             # http://<mac-ip>:8790/phone?token=...&phone=B&event=charging
PHONE_ACK_TIMEOUT = 20.0            # s to wait for "charging" after placing the charger
PHONE_ACK_GRACE = 20.0              # also accept a "charging" event this many s before the check
                                    # (place -> park -> check takes ~5 s; keep it short so an old
                                    # cable-charging event cannot count as "attached")
