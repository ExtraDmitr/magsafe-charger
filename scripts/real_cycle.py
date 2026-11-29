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

HOVER = 0.0          # --hover: stop this far above the place height (aim check, no release)
STEPS = ["grab", "carry", "place", "wait", "peel", "dock"]
NEEDED = ["PhoneAbove", "PhonePlace", "DockPlace"]


async def goto(robot: Robot, name: str):
    target, notes = poses.safe_joints(poses.get(name).joints)
    for n in notes:
        print(f"   {name}: kept inside limits: {n}")
    print(f"-> {name}")
    await robot.move_joints(target, speed=C.SPEED_SLOW)


async def phone_target(phone_id: int = 1, frames: int = 10):
    """MagSafe centre from the side camera: phone marker + PHONE_MARKER_OFFSET toward the phone top.
    Yt's convention (cv/orientation.py): the phone marker's canonical BOTTOM edge = the phone's TOP."""
    import math, statistics
    import cv2, numpy as np
    from hebbian_rua.client.station_client import StationClient
    from charger.perception.pnp import TableCamera, detect_markers_upscaled
    cam = TableCamera.load(ROOT / "calib" / "overview_pose.json")
    hits = []
    async with StationClient() as st:
        for _ in range(frames):
            img = cv2.imdecode(np.frombuffer((await st.camera_jpeg(C.OVERHEAD_CAMERA)).jpeg, np.uint8), cv2.IMREAD_COLOR)
            m = detect_markers_upscaled(img).get(phone_id)
            if m is not None:
                hits.append(cam.marker_on_plane(m, C.PHONE_SIZE[2]))
            await asyncio.sleep(0.15)
    if not hits:
        return None
    x = statistics.median(h[0] for h in hits); y = statistics.median(h[1] for h in hits)
    yaw = math.atan2(statistics.median(math.sin(h[2]) for h in hits), statistics.median(math.cos(h[2]) for h in hits))
    top = yaw + math.pi                                   # phone top = opposite of the marker's top edge
    d = -C.PHONE_MARKER_OFFSET[0]                         # 0.0528 m from marker centre to phone centre
    return x + d * math.cos(top), y + d * math.sin(top)


async def place_on_target(robot: Robot, target_xy, adapter_minus_tool):
    """From PhoneAbove: straight line (orientation kept) so the ADAPTER lands on target_xy, then down
    to the taught PhonePlace height."""
    s = await robot.state(); t = s.tool.position
    tx, ty = target_xy[0] - adapter_minus_tool[0], target_xy[1] - adapter_minus_tool[1]
    z_place = poses.get("PhonePlace").tool_xyz[2] + HOVER
    print(f"   tool -> ({tx:.3f}, {ty:+.3f}) at z {t[2]:.3f}, then down to {z_place:.3f}")
    for z in (t[2], z_place):
        r = await robot.moving.move_to_pose([tx, ty, z], None, max_joint_speed=C.MAX_SPEED)
        if not r.completed:
            raise MotionError(f"place move: {r.outcome} {r.detail}")


async def lift(robot: Robot, dz: float = 0.04):
    s = await robot.state(); t = s.tool.position
    q = list(s.measured_joints); q[1] -= 0.12        # shoulder up: works whatever the wrist angle
    await robot.move_joints(q, speed=C.SPEED_SLOW)


async def main(wait_s: float, start: str, tilt: float, peel_lift: float, use_camera: bool = True,
               nudge=(0.0, 0.0), until: str = "dock") -> int:
    missing = [n for n in NEEDED if poses.get(n) is None]
    if missing:
        print(f"teach these poses first (scripts/teach_poses.py): {', '.join(missing)}"); return 1
    todo = STEPS[STEPS.index(start):STEPS.index(until) + 1]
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
                print("== place")
                tgt = await phone_target() if use_camera else None
                if tgt is not None:
                    ref = json.loads((ROOT / "calib" / "align_ref.json").read_text())
                    br, bf = ref.get("overview_bias_cm", [0.0, 0.0])      # tool - adapter, team cm
                    adapter_minus_tool = (-bf / 100.0, br / 100.0)        # -> RUA (x fwd, y left)
                    tgt = (tgt[0] + nudge[1] / 100.0, tgt[1] - nudge[0] / 100.0)   # nudge (right, forward) cm
                    print(f"   camera: MagSafe centre at right {-tgt[1]*100:+.1f}, forward {(tgt[0]-C.PAN_AXIS_X)*100:.1f} cm (nudge {nudge})")
                    await place_on_target(robot, tgt, adapter_minus_tool)
                    if HOVER:
                        print("   HOVER: holding above the target. Look: how many cm (right, forward) is the adapter off "
                              "the phone centre? Then rerun with --place-nudge adjusted."); return 0
                else:
                    print("   (no phone marker / --taught-place: using the taught PhonePlace)")
                    await goto(robot, "PhonePlace")
                for attempt in range(2):
                    rep = await robot.gripper(C.GRIPPER_RELEASE); await asyncio.sleep(0.8)
                    g = (await robot.state()).gripper_opening
                    print(f"   release: {rep.outcome} {rep.detail or ''} -> gripper reads {g:.2f}")
                    if g > 0.3:
                        break
                await lift(robot)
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
    ap.add_argument("--until", default="dock", choices=STEPS, help="last step to run")
    ap.add_argument("--tilt", type=float, default=0.20, help="peel: wrist_flex change (flip sign if the wrong edge lifts)")
    ap.add_argument("--peel-lift", type=float, default=-0.15, help="peel: shoulder_lift change (negative = up)")
    ap.add_argument("--taught-place", action="store_true", help="place at the taught PhonePlace (no camera)")
    ap.add_argument("--place-nudge", type=float, nargs=2, default=(0.0, 0.0), metavar=("RIGHT_CM", "FORWARD_CM"),
                    help="shift the camera place target (team convention, cm)")
    ap.add_argument("--show-target", action="store_true", help="only print the camera's MagSafe target, no motion")
    ap.add_argument("--hover", type=float, default=0.0, help="aim check: stop this many cm above, no release")
    a = ap.parse_args()
    HOVER = a.hover / 100.0
    if a.show_target:
        t = asyncio.run(phone_target())
        if t is not None:
            t = (t[0] + a.place_nudge[1] / 100.0, t[1] - a.place_nudge[0] / 100.0)
        print("no phone marker seen" if t is None else
              f"MagSafe centre: right {-t[1]*100:+.1f} cm, forward {(t[0]-C.PAN_AXIS_X)*100:.1f} cm (RUA x={t[0]:.3f} y={t[1]:+.3f})")
        raise SystemExit(0)
    try:
        raise SystemExit(asyncio.run(main(a.wait, a.from_step, a.tilt, a.peel_lift, not a.taught_place,
                                          tuple(a.place_nudge), a.until)))
    except KeyboardInterrupt:
        raise SystemExit(130)
