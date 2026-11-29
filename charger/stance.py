"""Two fixed stances, valid in sim AND on the real arm: rest (folded, off the stops) and ready
(jaws open, pointing down above the dock, = the first point of skills.grab_adapter).

Why fixed joints for rest: the real arm folds further than the sim (shoulder_lift real
-1.940, sim -1.745), and on the real arm the folded pose is the elbow's hard stop, where
arming is unreliable. REST_JOINTS stays >= 2.5 deg inside both sets of limits.

    from charger import stance
    await stance.rest(robot)      # joint move, slow
    await stance.ready(robot)     # Cartesian move above the dock, gripper open

Layer: like skills.py (uses Robot + config only). Hugh's skills can start from `ready`.
"""
from __future__ import annotations

import math

from . import config as C, poses
from .station import MoveReport, Robot

#             shoulder_pan  shoulder_lift  elbow_flex  wrist_flex  wrist_roll
# Folded to the LEFT of the base: tool at ~(0.03, 0.16, 0.04) m in sim, 4 cm above the table,
# clear of the dock (0.20, 0) and phone A (0.17, 0.15). Margin: 5.1 deg real, 2.6 deg sim.
REST_JOINTS = [-1.60,       -1.70,         1.55,       0.95,       -1.55]
REST_SPEED = 0.3               # rad/s
READY_HEIGHT = C.SAFE_HEIGHT   # tool height above the table at "ready" (m)


async def rest(robot: Robot, *, speed: float = REST_SPEED) -> MoveReport:
    """Folded and compact, but a few degrees off every joint stop (sim and real)."""
    target, _ = poses.safe_joints(REST_JOINTS)          # no-op unless limits are tighter than expected
    return await robot.move_joints(target, speed=speed)


async def ready(robot: Robot, *, x: float | None = None, y: float | None = None,
                speed: float = C.SPEED_FAST) -> MoveReport:
    """Jaws open, pointing straight down, READY_HEIGHT above the dock (or x, y)."""
    dx, dy = C.DOCK_CENTER
    x, y = dx if x is None else x, dy if y is None else y
    await robot.gripper(C.GRIPPER_RELEASE)
    jaw_yaw = math.atan2(math.sin(C.JAW_YAW_OFFSET), math.cos(C.JAW_YAW_OFFSET))  # adapter yaw 0 in the dock
    return await robot.move_to((x, y, READY_HEIGHT), approach="down", jaw_yaw=jaw_yaw, speed=speed)
