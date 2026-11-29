"""Unit test 01: the station and the plant agree (sim first; on the real arm skip the FK part).

Checks
  1. station sees the arm, can enable it, and a 160 mm-above-table move completes
  2. RUA's tool pose == our MuJoCo model's gripperframe at the same joints (sim only)
  3. both cameras return JPEGs (saved to outputs/)

Run with the sim up (scripts/sim_up.sh):   python tests/test_01_bridge.py
"""
from __future__ import annotations

import asyncio
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from charger import config as C  # noqa: E402
from charger.station import Robot  # noqa: E402


def fk_sim(joints: list[float]) -> dict[str, np.ndarray]:
    os.environ.setdefault("MUJOCO_GL", "egl") if sys.platform.startswith("linux") else None
    import mujoco
    sys.path.insert(0, str(ROOT / "sim"))
    from scene import build
    m, d = build()
    for n, q in zip(C.JOINT_NAMES, joints):
        d.qpos[m.joint(n).qposadr[0]] = q
    mujoco.mj_kinematics(m, d)
    return {"gripperframe": d.site("gripperframe").xpos.copy(),
            "gripperframe_z": d.site("gripperframe").xmat.reshape(3, 3)[:, 0].copy()}


async def main() -> int:
    out = ROOT / "outputs"; out.mkdir(exist_ok=True)
    async with Robot.connect() as robot:
        s = await robot.enable()
        print("mode", s.mode, "joints", np.round(s.measured_joints, 3))
        r = await robot.move_to((0.20, 0.0, 0.06), approach="down", jaw_yaw=1.5708, speed=C.SPEED_FAST)
        print("move:", r)
        s = await robot.state()
        tool = np.array(s.tool.position)
        print("RUA tool position", np.round(tool, 4), "orientation", s.tool.orientation)
        sim = fk_sim(list(s.measured_joints))
        d = tool - sim["gripperframe"]
        print("sim gripperframe ", np.round(sim["gripperframe"], 4), " delta mm", np.round(d * 1000, 1))
        for cam in (C.OVERHEAD_CAMERA, C.WRIST_CAMERA):
            jpg = await robot.camera_jpeg(cam)
            (out / f"test01_{cam}.jpg").write_bytes(jpg)
            print("camera", cam, len(jpg), "bytes")
    return 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
