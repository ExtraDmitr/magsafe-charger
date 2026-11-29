"""One supervised step at a time on the real arm (each call does ONE thing, then holds).

    uv run python scripts/step.py look                 # state + save a wrist frame (no motion)
    uv run python scripts/step.py carry                # arm if needed, lift, -> PhoneAbove
    uv run python scripts/step.py hover R F [--h 3]    # adapter over the camera MagSafe target + nudge (R,F cm), h cm up
    uv run python scripts/step.py down                 # straight down to the PhonePlace height (keeps xy)
    uv run python scripts/step.py release              # open the jaws, report the reading
    uv run python scripts/step.py up                   # shoulder up (lift off), then PhoneAbove
"""
from __future__ import annotations

import asyncio
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))
os.environ.setdefault("CHARGER_SIM", "0")
from charger import config as C, poses  # noqa: E402
from charger.station import Robot  # noqa: E402
import real_cycle as R  # noqa: E402

SHOT = Path(os.environ.get("STEP_SHOT", "/tmp/step_wrist.jpg"))


async def report(robot, label):
    s = await robot.state(); t = s.tool.position
    j = await robot.camera_jpeg(C.WRIST_CAMERA) if hasattr(robot, "camera_jpeg") else None
    print(f"[{label}] mode {s.mode.value}  gripper {s.gripper_opening:.2f}  tool "
          f"right {-t[1]*100:+.1f} forward {(t[0]-C.PAN_AXIS_X)*100:.1f} z {t[2]*100:.1f} cm")


async def shot():
    from hebbian_rua.client.station_client import StationClient
    async with StationClient() as st:
        SHOT.write_bytes((await st.camera_jpeg(C.WRIST_CAMERA)).jpeg)
    print(f"wrist frame -> {SHOT}")


async def main(cmd, args):
    async with Robot.connect() as robot:
        try:
            if cmd != "look" and (await robot.state()).mode.value == "disabled":
                print("arming (support the arm) ..."); await robot.enable()
            if cmd == "carry":
                await R.lift(robot); await R.goto(robot, "PhoneAbove")
            elif cmd == "hover":
                cache = Path("/tmp/step_phone_target.json")
                tgt = await R.phone_target()
                if tgt is None and cache.exists():
                    tgt = tuple(json.loads(cache.read_text())); print("phone marker hidden by the arm: using the last target")
                if tgt is None:
                    print("no phone marker seen"); return 1
                cache.write_text(json.dumps(list(tgt)))
                r_cm, f_cm = float(args[0]), float(args[1])
                h = float(args[args.index("--h") + 1]) / 100 if "--h" in args else 0.03
                tgt = (tgt[0] + f_cm / 100, tgt[1] - r_cm / 100)
                br, bf = json.loads((ROOT / "calib" / "align_ref.json").read_text()).get("overview_bias_cm", [0, 0])
                tx, ty = tgt[0] + bf / 100, tgt[1] - br / 100          # tool = adapter target + (tool - adapter)
                z = poses.get("PhonePlace").tool_xyz[2] + h
                print(f"target (adapter) right {-tgt[1]*100:+.1f} forward {(tgt[0]-C.PAN_AXIS_X)*100:.1f}; tool -> z {z*100:.1f} cm")
                s = await robot.state(); t = s.tool.position
                for zz in (max(t[2], z), z):
                    rep = await robot.moving.move_to_pose([tx, ty, zz], None, max_joint_speed=C.MAX_SPEED)
                    print("  ", rep.outcome, rep.detail)
            elif cmd == "down":
                t = (await robot.state()).tool.position
                rep = await robot.moving.move_to_pose([t[0], t[1], poses.get("PhonePlace").tool_xyz[2]], None,
                                                      max_joint_speed=C.MAX_SPEED)
                print("  ", rep.outcome, rep.detail)
            elif cmd == "release":
                rep = await robot.gripper(C.GRIPPER_RELEASE); await asyncio.sleep(0.8)
                print("  ", rep.outcome, rep.detail)
            elif cmd == "up":
                await R.lift(robot); await R.goto(robot, "PhoneAbove")
            await report(robot, cmd)
        except Exception as e:
            await robot.stop(); print("stopped:", type(e).__name__, e); await report(robot, "after stop")
    await shot()
    return 0


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main(sys.argv[1], sys.argv[2:])))
