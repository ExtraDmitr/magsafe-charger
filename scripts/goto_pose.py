"""Move the arm to a taught pose (calib/poses.json), slowly, in joint space. Standalone.

    uv run python scripts/goto_pose.py                  # -> RestPos
    uv run python scripts/goto_pose.py SteadyPos
    uv run python scripts/goto_pose.py RestPos --disarm # torque off once there (it rests on the table)
    uv run python scripts/goto_pose.py --list

How it is composed:  poses.get(name) -> Robot.connect() (takes the lease) -> robot.enable()
-> robot.move_joints(pose.joints, speed) -> [robot.arm.disable()].  Ctrl-C stops the arm
(it holds where it is). Same Robot wrapper the bot and skills use (charger/station.py).
"""
from __future__ import annotations

import argparse
import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from charger import poses  # noqa: E402
from charger.station import MotionError, Robot  # noqa: E402


async def goto(name: str, speed: float, disarm: bool) -> int:
    p = poses.get(name)
    if p is None:
        print(f"no pose '{name}'. Saved: {', '.join(poses.load()) or 'none'} (teach: scripts/teach_poses.py)")
        return 1
    try:
        async with Robot.connect() as robot:
            try:
                s = await robot.state()
                if s.mode.value == "disabled":
                    print("arming (support the arm) ...")
                    await robot.enable()
                target, notes = poses.safe_joints(p.joints)
                for n in notes:
                    print(f"  kept inside limits: {n}")
                print(f"moving to '{name}' at {speed} rad/s ... (Ctrl-C stops)")
                r = await robot.move_joints(target, speed=speed)
                print(f"at '{name}': {r.detail}")
                if disarm:
                    d = await robot.arm.disable()
                    print("disarmed (torque off)." if d.completed else f"disarm failed: {d.outcome} {d.detail}")
                return 0
            except (asyncio.CancelledError, KeyboardInterrupt):
                await robot.stop()
                print("\nstopped: holding where it is.")
                raise
            except MotionError as e:
                await robot.stop()
                print(f"failed: {e}")
                return 1
    except ConnectionError:
        print("no RUA station answered: start `rua serve ...` first")
        return 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("pose", nargs="?", default="RestPos")
    ap.add_argument("--speed", type=float, default=0.3, help="peak joint speed, rad/s (default 0.3)")
    ap.add_argument("--disarm", action="store_true", help="turn torque off once there")
    ap.add_argument("--list", action="store_true", help="list saved poses and exit")
    a = ap.parse_args()
    if a.list:
        for k, v in poses.load().items():
            print(f"{k:12} {[round(q, 3) for q in v.joints]}  {v.note}")
        return
    try:
        raise SystemExit(asyncio.run(goto(a.pose, a.speed, a.disarm)))
    except KeyboardInterrupt:
        raise SystemExit(130)


if __name__ == "__main__":
    main()
