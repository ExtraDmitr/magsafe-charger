"""Improvised peel-off, relative to where the gripper is now. Records it as keyframes (peel_N).

    uv run python scripts/peel.py --down 0.03          # lower 3 cm, close the jaws, then peel
    uv run python scripts/peel.py                      # jaws already on the adapter: just peel
    uv run python scripts/peel.py --tilt -0.2          # tilt the other way if the wrong edge lifts
    /play peel  (Telegram) or motions.play(...)        # replay a peel that worked

Steps (joint-space, slow, Ctrl-C stops and holds):
  [--down D]  tool straight down by D m (orientation kept), then gripper -> GRIPPER_HOLD
  tilt        wrist_flex += --tilt   (one edge of the MagSafe ring lets go first)
  lift        shoulder_lift += --lift (negative = up)
  clear       shoulder_lift += --lift again
While it runs, motions.record_keyframes saves every settled pose as peel_1, peel_2, ...
(calib/poses.json, replaces the previous peel_*).
"""
from __future__ import annotations

import argparse
import asyncio
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
os.environ.setdefault("CHARGER_SIM", "0")
from charger import config as C, motions  # noqa: E402
from charger.station import MotionError, Robot  # noqa: E402


async def main(down: float, tilt: float, lift: float, prefix: str, grab_only: bool = False) -> int:
    async with Robot.connect() as robot:
        try:
            if (await robot.state()).mode.value == "disabled":
                print("arming (support the arm) ...")
                await robot.enable()
            async with motions.record_keyframes(robot, "grab" if grab_only else prefix):
                if down > 0:
                    s = await robot.state(); t = s.tool.position
                    print(f"down {down*100:.1f} cm onto the adapter ...")
                    await robot.move_to((t[0], t[1], t[2] - down), approach="down",
                                        jaw_yaw=s.tool.orientation.jaw_yaw_radians,
                                        speed=C.SPEED_SLOW, allow_limited=True)
                    print("closing the jaws ...")
                    await robot.gripper(C.GRIPPER_HOLD)
                    await asyncio.sleep(0.5)
                if grab_only:
                    s = await robot.state()
                    print(f"grabbed: holding at {tuple(round(v, 3) for v in s.tool.position)}, "
                          f"gripper {s.gripper_opening:.2f}. Peel next: uv run python scripts/peel.py")
                    return 0
                q = list((await robot.state()).measured_joints)
                q[3] += tilt
                print(f"tilt: wrist_flex {tilt:+.2f} rad (one edge first) ...")
                await robot.move_joints(q, speed=C.SPEED_SLOW)
                q[1] += lift
                print(f"lift: shoulder_lift {lift:+.2f} rad ...")
                await robot.move_joints(q, speed=C.SPEED_SLOW)
                q[1] += lift
                print("clear: up again ...")
                await robot.move_joints(q, speed=C.SPEED_SLOW)
            t = await robot.tool_position()
            print(f"done, holding at {tuple(round(v, 3) for v in t)}. Saved as {prefix}_1..N; "
                  f"replay with /play {prefix}. Check: is the adapter in the jaws, off the phone?")
            return 0
        except (asyncio.CancelledError, KeyboardInterrupt):
            await robot.stop(); print("\nstopped: holding where it is."); raise
        except MotionError as e:
            await robot.stop(); print(f"stopped: {e}"); return 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--down", type=float, default=0.0, help="lower this far (m) and close the jaws first")
    ap.add_argument("--tilt", type=float, default=0.20, help="wrist_flex change (rad); flip the sign to tilt the other way")
    ap.add_argument("--lift", type=float, default=-0.10, help="shoulder_lift change per lift step (rad, negative = up)")
    ap.add_argument("--prefix", default="peel")
    ap.add_argument("--grab-only", action="store_true", help="just lower (--down) and close the jaws, then hold")
    a = ap.parse_args()
    try:
        raise SystemExit(asyncio.run(main(a.down, a.tilt, a.lift, a.prefix, a.grab_only)))
    except KeyboardInterrupt:
        raise SystemExit(130)
