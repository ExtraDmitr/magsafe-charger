"""Full charge cycle on the REAL arm: vision grab + taught poses + improvised peel.

    uv run python scripts/real_cycle.py --wait 20          # whole cycle
    uv run python scripts/real_cycle.py --from-step place  # resume from a step

Teach these poses once by hand (torque off): uv run python scripts/teach_poses.py
    PhoneAbove   gripper ~5 cm above the phone's MagSafe spot, adapter in the jaws
    PhonePlace   adapter resting on the phone's MagSafe spot (jaws still closed on it)
    DockPlace    adapter standing in its dock / drop spot (jaws closed on it)

Steps (slow, capped at CHARGER_MAX_SPEED; Ctrl-C stops and holds):
  grab   teach_align: look -> overview + bias -> wrist servo -> down to the taught claw height -> close
  carry  lift to the alignment height, -> PhoneAbove
  place  -> PhonePlace, open the jaws, lift 4 cm         (the iPhone reports "charging" to Telegram)
  wait   --wait seconds
  peel   -> PhonePlace, close, tilt wrist + lift shoulder (one edge first), -> PhoneAbove
  dock   -> DockPlace, open, lift 4 cm, -> ready
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))
os.environ.setdefault("CHARGER_SIM", "0")
from charger import config as C, poses, stance  # noqa: E402
from charger.station import MotionError, Robot  # noqa: E402

STEPS = ["grab", "carry", "place", "wait", "peel", "dock"]
NEEDED = ["PhoneAbove", "PhonePlace", "DockPlace"]


async def goto(robot: Robot, name: str):
    target, notes = poses.safe_joints(poses.get(name).joints)
    for n in notes:
        print(f"   {name}: kept inside limits: {n}")
    print(f"-> {name}")
    await robot.move_joints(target, speed=C.SPEED_SLOW)


async def lift(robot: Robot, dz: float = 0.04):
    s = await robot.state(); t = s.tool.position
    q = list(s.measured_joints); q[1] -= 0.12        # shoulder up: works whatever the wrist angle
    await robot.move_joints(q, speed=C.SPEED_SLOW)


async def main(wait_s: float, start: str, tilt: float, peel_lift: float) -> int:
    missing = [n for n in NEEDED if poses.get(n) is None]
    if missing:
        print(f"teach these poses first (scripts/teach_poses.py): {', '.join(missing)}"); return 1
    todo = STEPS[STEPS.index(start):]
    if "grab" in todo:
        import teach_align as T
        print("== grab (vision)")
        if await T.align(25.0, True, grab=True) != 0:
            print("grab failed: stop. Fix the adapter position/light and resume with --from-step grab"); return 1
    async with Robot.connect() as robot:
        try:
            if (await robot.state()).mode.value == "disabled":
                print("arming (support the arm) ..."); await robot.enable()
            if "carry" in todo:
                print("== carry"); await lift(robot); await goto(robot, "PhoneAbove")
            if "place" in todo:
                print("== place"); await goto(robot, "PhonePlace")
                await robot.gripper(C.GRIPPER_RELEASE); await asyncio.sleep(0.5)
                await goto(robot, "PhoneAbove")
                print("   charger on the phone (watch Telegram for 'Phone A: charging')")
            if "wait" in todo:
                print(f"== wait {wait_s:.0f} s"); await asyncio.sleep(wait_s)
            if "peel" in todo:
                print("== peel"); await goto(robot, "PhonePlace")
                await robot.gripper(C.GRIPPER_HOLD); await asyncio.sleep(0.6)
                q = list((await robot.state()).measured_joints)
                q[3] += tilt; print(f"   tilt wrist {tilt:+.2f}"); await robot.move_joints(q, speed=C.SPEED_SLOW)
                q[1] += peel_lift; print(f"   lift shoulder {peel_lift:+.2f}"); await robot.move_joints(q, speed=C.SPEED_SLOW)
                await goto(robot, "PhoneAbove")
            if "dock" in todo:
                print("== dock"); await goto(robot, "DockPlace")
                await robot.gripper(C.GRIPPER_RELEASE); await asyncio.sleep(0.5)
                await lift(robot); await stance.ready(robot)
            print("CYCLE DONE: charger back, arm at ready.")
            return 0
        except (asyncio.CancelledError, KeyboardInterrupt):
            await robot.stop(); print("\nstopped: holding where it is."); raise
        except MotionError as e:
            await robot.stop(); print(f"stopped: {e}"); return 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--wait", type=float, default=20.0)
    ap.add_argument("--from-step", default="grab", choices=STEPS)
    ap.add_argument("--tilt", type=float, default=0.20, help="peel: wrist_flex change (flip sign if the wrong edge lifts)")
    ap.add_argument("--peel-lift", type=float, default=-0.15, help="peel: shoulder_lift change (negative = up)")
    a = ap.parse_args()
    try:
        raise SystemExit(asyncio.run(main(a.wait, a.from_step, a.tilt, a.peel_lift)))
    except KeyboardInterrupt:
        raise SystemExit(130)
