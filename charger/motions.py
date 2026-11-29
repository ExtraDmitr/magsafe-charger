"""Taught motions: record keyframes from any demonstration, replay them as a skill.

The idea ("learn the peel by showing it"): a motion is a list of named poses (keyframes).
You get them by demonstrating once (scripted skill in sim, joystick or hands on the real
arm) while `record_keyframes` watches; every time the arm comes to rest a keyframe is
saved. `play` then replays the list: joint moves + gripper, kept inside the limits.

    async with record_keyframes(robot, "peel"):          # -> peel_1, peel_2, ... in poses file
        await skills.detach_adapter(robot, ...)          # or: drive it with the joystick
    await play(robot, motion_names("peel"))               # replay as a skill

Layer: like skills.py, it only uses the Robot wrapper (station.py) and poses.py.
"""
from __future__ import annotations

import asyncio
import contextlib
import math
import time

from . import config as C, poses
from .station import Robot

STILL_SPEED = 0.03        # rad/s: every joint slower than this = "at rest"
STILL_FOR_S = 0.25        # ... for this long -> one keyframe
MIN_STEP = 0.02           # rad: skip a keyframe that is within this of the previous one


def motion_names(prefix: str) -> list[str]:
    """['peel_1', 'peel_2', ...] in number order, from the poses file."""
    names = [k for k in poses.load() if k.startswith(prefix + "_") and k[len(prefix) + 1:].isdigit()]
    return sorted(names, key=lambda k: int(k[len(prefix) + 1:]))


async def record(robot: Robot, name: str, note: str = "") -> poses.Pose:
    """Save the arm's current pose (works with torque off too)."""
    s = await robot.state()
    p = poses.Pose(joints=[round(q, 5) for q in s.measured_joints],
                   gripper=None if s.gripper_opening is None else round(s.gripper_opening, 4),
                   tool_xyz=None if s.tool is None else [round(v, 4) for v in s.tool.position],
                   note=note)
    poses.save(name, p)
    return p


@contextlib.asynccontextmanager
async def record_keyframes(robot: Robot, prefix: str, *, log=print):
    """While the body runs, save a keyframe `prefix_N` each time the arm settles.
    Old `prefix_*` poses are deleted first, so a recording replaces the previous one."""
    for old in motion_names(prefix):
        poses.delete(old)
    frames: list[tuple[list[float], float | None]] = []      # (joints, gripper) per keyframe
    stop = asyncio.Event()

    async def watch():
        still_since = None
        while not stop.is_set():
            s = await robot.state()
            v = max(abs(x) for x in (s.measured_joint_velocities or [0.0]))
            now = time.monotonic()
            if v < STILL_SPEED:
                still_since = still_since or now
                q, g = list(s.measured_joints), s.gripper_opening
                moved = not frames or max(abs(a - b) for a, b in zip(q, frames[-1][0])) > MIN_STEP
                gripped = bool(frames) and g is not None and frames[-1][1] is not None \
                    and abs(g - frames[-1][1]) > 0.05          # gripper changed while the arm stood
                if now - still_since >= STILL_FOR_S and (moved or gripped):
                    frames.append((q, g))
                    await record(robot, f"{prefix}_{len(frames)}", note=f"recorded {prefix}")
                    log(f"keyframe {prefix}_{len(frames)}: {[round(x, 3) for x in q]} grip={s.gripper_opening}")
            else:
                still_since = None
            await asyncio.sleep(0.02)

    task = asyncio.create_task(watch())
    try:
        yield frames
    finally:
        await asyncio.sleep(STILL_FOR_S + 0.1)          # catch the final rest pose
        stop.set()
        await task
        log(f"recorded {len(frames)} keyframes as {prefix}_1..{len(frames)}")


async def play(robot: Robot, names: list[str], *, speed: float = C.SPEED_SLOW,
               use_gripper: bool = True, log=print) -> None:
    """Replay taught poses in order. Joints are clamped inside the limits; the gripper is
    set after each move when it differs by > 0.05 from the previous keyframe."""
    if not names:
        raise ValueError("no poses to play")
    last_grip = None
    for name in names:
        p = poses.get(name)
        if p is None:
            raise ValueError(f"no pose '{name}'")
        target, notes = poses.safe_joints(p.joints)
        for n in notes:
            log(f"  {name}: kept inside limits: {n}")
        await robot.move_joints(target, speed=speed)
        if use_gripper and p.gripper is not None and (last_grip is None or abs(p.gripper - last_grip) > 0.05):
            await robot.gripper(p.gripper)
            last_grip = p.gripper
        log(f"  {name} done")


def describe(names: list[str]) -> str:
    out = []
    for n in names:
        p = poses.get(n)
        out.append(f"{n}: {[round(q, 2) for q in p.joints]} grip={p.gripper}" if p else f"{n}: missing")
    return "\n".join(out)


def joint_distance(a: list[float], b: list[float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))
