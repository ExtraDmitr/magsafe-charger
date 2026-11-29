"""Unit test 02: where is the MagSafe block relative to RUA's tool point?

RUA plans for the stock gripper's tool point. Our v5 jaws hold the adapter so that the
block top sits at the model's `gripperframe` site. This measures gripperframe in RUA's tool
frame (sim: from MuJoCo FK at the same joints), at several poses, and prints the constant
to paste into config.TOOL_IN_TOOLFRAME.

On the real arm: replace the FK step by a ruler measurement (tool pose from `rua state`,
block top measured with calipers), same frame.
"""
from __future__ import annotations

import asyncio
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from charger.station import Robot  # noqa: E402
from tests.test_01_bridge import fk_sim  # noqa: E402


def quat_to_mat(q):  # RUA quaternions are [x, y, z, w]
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


async def main() -> int:
    samples = []
    async with Robot.connect() as robot:
        await robot.enable()
        for xyz, yaw_deg in [((0.20, 0.0, 0.05), 90), ((0.20, 0.0, 0.05), 180),
                             ((0.17, 0.15, 0.05), 0), ((0.17, -0.15, 0.05), 90)]:
            await robot.move_to(xyz, approach="down", jaw_yaw=math.radians(yaw_deg))
            s = await robot.state()
            R = quat_to_mat(s.tool.quaternion)
            tool = np.array(s.tool.position)
            gf = fk_sim(list(s.measured_joints))["gripperframe"]
            local = R.T @ (gf - tool)
            samples.append(local)
            print(f"{xyz} yaw {yaw_deg:4d}: block-top in tool frame [mm] {np.round(local * 1000, 1)}")
    mean, spread = np.mean(samples, axis=0), np.ptp(samples, axis=0)
    print("TOOL_IN_TOOLFRAME =", tuple(np.round(mean, 4)), " spread mm", np.round(spread * 1000, 2))
    return 0 if spread.max() < 0.002 else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
