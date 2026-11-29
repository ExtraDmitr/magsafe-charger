"""Motion skills: the physical verbs of the charger. Scripted, deterministic, no LLM.

Every brain level (L0 state machine, L2 Gemini agent) calls exactly these functions, so a
skill that passes its unit test in sim and on the arm stays trusted whoever calls it.

    grab_adapter(robot, at=DOCK)        open, park beside the block, slide onto the fixed key, close, lift
    place_adapter(robot, x, y, yaw)     carry, lower onto the phone/dock until it sits, release, lift
    detach_adapter(robot, x, y, yaw)    re-grab on the phone, peel (tilt), lift
    park(robot)                         go to a safe pose out of the camera view

Geometry: we command the *block top* of the held adapter; config.TOOL_IN_TOOLFRAME maps it
to RUA's tool point. Jaw yaw: the adapter's X axis (the line through both key sockets)
must line up with the jaw closing axis; config.JAW_YAW_OFFSET fixes which way round.
"""
from __future__ import annotations

import math

import numpy as np

from . import config as C
from .station import Robot


def _tool_axes(jaw_yaw: float) -> np.ndarray:
    """Columns = RUA tool x, y, z in world, for approach 'down' (verified in test_02)."""
    x = np.array([math.cos(jaw_yaw), math.sin(jaw_yaw), 0.0])
    z = np.array([0.0, 0.0, -1.0])
    return np.column_stack([x, np.cross(z, x), z])


def tool_target(block_top_xyz, jaw_yaw: float) -> np.ndarray:
    """Where RUA's tool point must go so the held block's top lands on block_top_xyz."""
    return np.asarray(block_top_xyz, float) - _tool_axes(jaw_yaw) @ np.asarray(C.TOOL_IN_TOOLFRAME)


def _jaw_yaw(adapter_yaw: float) -> float:
    y = adapter_yaw + C.JAW_YAW_OFFSET
    return math.atan2(math.sin(y), math.cos(y))


def _side(jaw_yaw: float) -> np.ndarray:
    """Offset that parks the gripper toward its fixed jaw (the fixed key clears the block)."""
    return C.FIXED_JAW_SIGN * C.SIDE_SLIDE * _tool_axes(jaw_yaw)[:, 0]


async def _go(robot: Robot, block_top, jaw_yaw, speed=C.SPEED_SLOW):
    return await robot.move_to(tool_target(block_top, jaw_yaw), approach="down",
                               jaw_yaw=jaw_yaw, speed=speed)


async def grab_adapter(robot: Robot, x: float, y: float, yaw: float, *, surface_z: float = 0.0,
                       lift: bool = True):
    """Adapter base sits on a surface at height surface_z (0 = table/dock, phone back on a phone)."""
    jy = _jaw_yaw(yaw)
    top = np.array([x, y, surface_z + C.ADAPTER_HEIGHT + C.SEAT_CLEARANCE])
    side = _side(jy)
    await robot.gripper(C.GRIPPER_RELEASE)
    await _go(robot, top + side + [0, 0, C.HOVER_HEIGHT], jy, C.SPEED_FAST)
    await _go(robot, top + side, jy)                     # down beside the block
    await _go(robot, top, jy)                            # slide: fixed key into its socket
    await robot.gripper(C.GRIPPER_HOLD)                  # moving key swings into the other
    if lift:
        await _go(robot, top + [0, 0, C.HOVER_HEIGHT], jy)   # lift


async def place_adapter(robot: Robot, x: float, y: float, yaw: float, *, surface_z: float = 0.0):
    """Lower the held adapter onto a surface (phone back or dock floor), let go, back off."""
    jy = _jaw_yaw(yaw)
    top = np.array([x, y, surface_z + C.ADAPTER_HEIGHT + C.SEAT_CLEARANCE])
    side = _side(jy)
    await _go(robot, top + [0, 0, C.HOVER_HEIGHT], jy, C.SPEED_FAST)
    await _go(robot, top + [0, 0, C.PLACE_PRESS], jy)    # magnet / table takes it here
    await robot.gripper(C.GRIPPER_RELEASE)               # wide: long key swings fully out
    await _go(robot, top + side, jy)                     # slide off the fixed key
    await _go(robot, top + side + [0, 0, C.HOVER_HEIGHT], jy)   # straight up


async def detach_adapter(robot: Robot, x: float, y: float, yaw: float, *, surface_z: float):
    """Grab the adapter on a phone and PEEL it off: tilt about one edge, then lift.

    A MagSafe ring resists a straight pull (all of the ring at once) but lets go when one
    edge lifts first. So after the grab we stay in joint space: bend the wrist by
    PEEL_TILT (the far edge lifts, the near edge stays as the hinge), raise the shoulder by
    PEEL_LIFT, then return to a straight-down pose above the phone.
    """
    jy = _jaw_yaw(yaw)
    await grab_adapter(robot, x, y, yaw, surface_z=surface_z, lift=False)
    q = list((await robot.state()).measured_joints)      # shoulder_pan .. wrist_roll
    q[3] += C.PEEL_TILT                                  # wrist_flex: tilt, one edge first
    await robot.move_joints(q, speed=C.SPEED_SLOW)
    q[1] += C.PEEL_LIFT                                  # shoulder_lift: up and away
    await robot.move_joints(q, speed=C.SPEED_SLOW)
    top = np.array([x, y, surface_z + C.ADAPTER_HEIGHT + C.SEAT_CLEARANCE])
    await _go(robot, top + [0, 0, C.HOVER_HEIGHT + 0.01], jy, C.SPEED_SLOW)   # level again


async def park(robot: Robot):
    await robot.move_to(C.PARK_TOOL, approach="down", jaw_yaw=math.pi / 2, speed=C.SPEED_FAST)
