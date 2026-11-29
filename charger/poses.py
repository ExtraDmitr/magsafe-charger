"""Named arm poses taught by hand (scripts/teach_poses.py), shared by every script.

A pose = the 5 arm joint angles (rad, RUA order: shoulder_pan, shoulder_lift, elbow_flex,
wrist_flex, wrist_roll) + gripper opening (0 closed .. 1 open) + the tool point at that
moment (m, world) for reference. Stored in calib/poses.json so the team shares them via git.

    from charger import poses
    p = poses.get("steady")            # Pose or None
    await robot.move_joints(p.joints, speed=C.SPEED_SLOW)

Naming idea: "steady" (start / park pose), "peel_1", "peel_2", ... (taught waypoints).
"""
from __future__ import annotations

import json
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

FILE = Path(__file__).resolve().parent.parent / "calib" / "poses.json"


@dataclass
class Pose:
    joints: list[float]
    gripper: float | None = None
    tool_xyz: list[float] | None = None
    note: str = ""
    saved_at: str = field(default_factory=lambda: time.strftime("%Y-%m-%d %H:%M:%S"))


def load() -> dict[str, Pose]:
    if not FILE.exists():
        return {}
    return {k: Pose(**v) for k, v in json.loads(FILE.read_text()).items()}


def get(name: str) -> Pose | None:
    return load().get(name)


def save(name: str, pose: Pose) -> None:
    all_ = load()
    all_[name] = pose
    FILE.parent.mkdir(parents=True, exist_ok=True)
    FILE.write_text(json.dumps({k: asdict(v) for k, v in sorted(all_.items())}, indent=2) + "\n")


def delete(name: str) -> bool:
    all_ = load()
    if name not in all_:
        return False
    del all_[name]
    FILE.write_text(json.dumps({k: asdict(v) for k, v in sorted(all_.items())}, indent=2) + "\n")
    return True
