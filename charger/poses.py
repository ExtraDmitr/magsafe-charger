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

import os

ROOT = Path(__file__).resolve().parent.parent
# Real-arm poses by default. Sim tools set CHARGER_POSES=calib/poses_sim.json so the two never mix.
FILE = ROOT / os.environ.get("CHARGER_POSES", "calib/poses.json")


@dataclass
class Pose:
    joints: list[float]
    gripper: float | None = None
    tool_xyz: list[float] | None = None
    note: str = ""
    saved_at: str = field(default_factory=lambda: time.strftime("%Y-%m-%d %H:%M:%S"))


# The station writes its limits into <--work-directory>/arm.json: /tmp/rua-real on the real arm,
# /tmp/rua-charger for scripts/sim_up.sh. Override with CHARGER_STATION_WORK.
LIMITS_FILE = Path(os.environ.get("CHARGER_STATION_WORK", "/tmp/rua-real")) / "arm.json"
LIMIT_MARGIN = 0.03                             # rad, ~1.7 deg


def safe_joints(joints: list[float], limits_file: Path = LIMITS_FILE,
                margin: float = LIMIT_MARGIN) -> tuple[list[float], list[str]]:
    """Clamp a target to `margin` inside the calibrated joint limits.

    Why: RUA never drives a joint past its limit, so a target on/over a limit (a pose taught
    with the arm lying on its stops) can't be reached: the move stops short or waits forever.
    Returns (safe joints, notes about what was moved). No limits file -> unchanged."""
    try:
        cfg = json.loads(limits_file.read_text())
        lo, hi = cfg["lower_limits"], cfg["upper_limits"]
    except (OSError, KeyError, ValueError):
        return list(joints), []
    names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
    out, notes = [], []
    for n, q, a, b in zip(names, joints, lo, hi):
        c = min(max(q, a + margin), b - margin)
        if abs(c - q) > 1e-4:
            notes.append(f"{n} {q:+.3f} -> {c:+.3f} (limit {a:+.3f}..{b:+.3f})")
        out.append(c)
    return out, notes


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
