"""Teach the pre-grip alignment once, then repeat it with the wrist camera (visual servo).

    uv run python scripts/teach_align.py record     # arm -> ready; you put the adapter under the jaws
    uv run python scripts/teach_align.py align      # coarse move (overview) + wrist servo -> holds

RECORD (once, arm moves to 'ready' then holds still):
  1. arms (if needed) and moves to stance 'ready' (jaws open, pointing down, 7 cm up)
  2. you place the adapter exactly under the jaws, press Enter
  3. saves calib/align_ref.json:
       wrist reference   = where marker 0 appears in the WRIST image (centre px, size px, angle)
       aligned tool pose = tool xyz + jaw yaw at that moment
       overview bias     = arm's true xy - overview camera's estimate (fixes the ~4 cm offset)

ALIGN (every time; arm moves, small slow steps, Ctrl-C stops):
  1. coarse: overview estimate + bias -> tool to (x, y, reference height), reference jaw yaw
  2. probe: two 8 mm test moves (x, y) to measure how the marker moves in the wrist image
     (so no lens or camera-mount numbers are needed)
  3. servo: step (<= 10 mm) until the marker is within --tol px of the reference, max 8 steps
  4. holds there (pre-grip). Then grab, or disarm (scripts/disarm.py).
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import statistics
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))
os.environ.setdefault("CHARGER_SIM", "0")
from charger import config as C, stance  # noqa: E402
from charger.perception.table import detect_markers  # noqa: E402
from charger.station import MotionError, Robot  # noqa: E402

REF = ROOT / "calib" / ("align_ref_sim.json" if C.SIM else "align_ref.json")   # sim never overwrites real
STEP_MAX = 0.010          # m per servo step
PROBE = 0.005             # m test move for the image Jacobian (small: keep the marker in view)


async def wrist_marker(robot: Robot, frames: int = 5):
    """Median (cx, cy, side_px, angle_rad) of marker 0 in the wrist image, or None."""
    hits = []
    for _ in range(frames):
        img = cv2.imdecode(np.frombuffer(await robot.camera_jpeg(C.WRIST_CAMERA, tries=2), np.uint8), cv2.IMREAD_COLOR)
        m = detect_markers(img).get(C.ADAPTER_ARUCO_ID)
        if m is not None:
            c = m.corners
            side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
            top = (c[0] + c[1]) / 2
            ang = math.atan2(top[1] - m.center_px[1], top[0] - m.center_px[0])
            hits.append((m.center_px[0], m.center_px[1], side, ang))
        await asyncio.sleep(0.1)
    if not hits:
        return None
    return (float(statistics.median(h[0] for h in hits)), float(statistics.median(h[1] for h in hits)),
            float(statistics.median(h[2] for h in hits)),
            float(math.atan2(statistics.median(math.sin(h[3]) for h in hits), statistics.median(math.cos(h[3]) for h in hits))))


async def armed(robot: Robot):
    if (await robot.state()).mode.value == "disabled":
        print("arming (support the arm) ...")
        await robot.enable()


async def move_xy(robot: Robot, x: float, y: float, z: float, yaw: float):
    await robot.move_to((x, y, z), approach="down", jaw_yaw=yaw, speed=C.SPEED_SLOW, allow_limited=True)


PAN_SEARCH = (0.0, -0.2, 0.2, -0.35, 0.35)    # rad around the current pan (+-0.5 hit the wires)
SURVEY_LIFT = -0.25                          # shoulder_lift change for the higher survey view (negative = up)


PAN_LIMIT = 0.40                             # |pan| rad: the wires sit beyond ~+0.5
LOOK_PAN = -0.9                              # turned left: the side camera then sees anchors + adapter


async def look_pose(robot: Robot):
    """Turn the arm left (out of the side camera's view of the work area) before locating."""
    q = list((await robot.state()).measured_joints)
    if abs(q[0] - LOOK_PAN) > 0.05:
        print(f"look: turning the arm left (pan {LOOK_PAN}) so the side camera sees the table ...")
        q[0] = LOOK_PAN
        await robot.move_joints(q, speed=C.SPEED_SLOW)


async def search(robot: Robot, target_px=None) -> bool:
    """Neither camera sees the adapter: sweep the pan at this height, then from a higher
    'survey' pose. On a hit, return to this height at that pan (so the servo can take over)."""
    base = list((await robot.state()).measured_joints)
    for lift in (0.0, SURVEY_LIFT):
        for dp in PAN_SEARCH:
            q = list(base); q[0] = max(-PAN_LIMIT, min(PAN_LIMIT, base[0] + dp)); q[1] += lift
            print(f"search: pan {q[0]:+.2f}{' (survey, higher)' if lift else ''} ...")
            await robot.move_joints(q, speed=C.SPEED_SLOW)
            if await wrist_marker(robot, frames=3) is not None:
                print("search: wrist sees the adapter")
                if lift:                               # centre it from up here first, then go down
                    if target_px is not None:
                        await pan_centre(robot, target_px)
                    q = list((await robot.state()).measured_joints); q[1] = base[1]
                    await robot.move_joints(q, speed=C.SPEED_SLOW)
                return True
    print("search: adapter not found; back to the start pose")
    await robot.move_joints(base, speed=C.SPEED_SLOW)
    return False


async def pan_centre(robot: Robot, target_px: np.ndarray, step: float = 0.04, near_px: float = 160) -> bool:
    """After a search hit the marker sits at the image edge: turn the pan in small steps (direction
    learned from the first step) until the marker is within near_px of the reference spot."""
    w = await wrist_marker(robot)
    if w is None:
        return False
    e = float(np.linalg.norm(np.array(w[:2]) - target_px))
    direction = 1.0
    for _ in range(10):
        if e <= near_px:
            return True
        q = list((await robot.state()).measured_joints); q[0] += direction * step
        await robot.move_joints(q, speed=C.SPEED_SLOW)
        w2 = await wrist_marker(robot)
        e2 = float(np.linalg.norm(np.array(w2[:2]) - target_px)) if w2 else float("inf")
        if e2 > e:                        # wrong way (or lost): undo and turn the other way
            q[0] -= direction * step
            await robot.move_joints(q, speed=C.SPEED_SLOW)
            direction = -direction
        else:
            e = e2
        print(f"pan-centre: marker {e:.0f} px from the reference spot")
    return e <= near_px


async def record() -> int:
    async with Robot.connect() as robot:
        await armed(robot)
        print("-> ready (jaws open, pointing down)")
        await stance.ready(robot)
        input("Place the adapter EXACTLY under the jaws (marker 0 up), hands away, then press Enter ... ")
        s = await robot.state()
        tool, yaw = [float(v) for v in s.tool.position], float(s.tool.orientation.jaw_yaw_radians)
        w = await wrist_marker(robot, frames=9)
        if w is None:
            print("wrist camera does not see marker 0: is it under the jaws and facing up? Nothing saved.")
            return 1
        ref = {"saved_at": time.strftime("%Y-%m-%d %H:%M:%S"), "tool_xyz": tool, "jaw_yaw": yaw,
               "wrist": {"cx": w[0], "cy": w[1], "side_px": w[2], "angle": w[3]}}
        # The gripper hides the adapter from the side camera at 'ready': turn left, look, come back.
        q_ready = list(s.measured_joints)
        await look_pose(robot)
        try:
            import align_adapter as A
            cam, (ox, oy, _), n, _ = await A.locate_adapter()
            true_r, true_f = -tool[1] * 100, (tool[0] - C.PAN_AXIS_X) * 100
            est_r, est_f = -oy * 100, (ox - C.PAN_AXIS_X) * 100
            ref["overview_bias_cm"] = [round(true_r - est_r, 2), round(true_f - est_f, 2)]
            print(f"overview sees the adapter at right {est_r:+.1f} forward {est_f:.1f} cm; aligned tool is at "
                  f"right {true_r:+.1f} forward {true_f:.1f} cm -> offset (right, forward) = {ref['overview_bias_cm']} cm")
        except Exception as e:
            print(f"(overview offset not measured: {e})")
        print("back to ready ...")
        await robot.move_joints(q_ready, speed=C.SPEED_SLOW)
    REF.write_text(json.dumps(ref, indent=1))
    print(f"saved {REF.relative_to(ROOT)}: wrist ref centre ({w[0]:.0f},{w[1]:.0f}) px, size {w[2]:.0f} px, "
          f"angle {math.degrees(w[3]):+.0f} deg. Arm holds at ready.")
    return 0


async def grab_from_aligned(robot: Robot, ref: dict) -> int:
    """Apply the hand-taught grip offset (align_ref.json 'grip_offset'): sideways first at
    this height, then straight down, then close the jaws to the taught opening."""
    if "grip_offset" not in ref:
        print("no taught grip offset in align_ref.json (teach GripPos first): holding."); return 1
    t = list((await robot.state()).tool.position)
    off, yaw = ref["grip_offset"], ref["jaw_yaw"]          # keep the aligned jaw angle
    z = ref.get("grip_height", t[2] + off[2])               # absolute claw height taught by hand
    print(f"grab: straight down from z={t[2]*1000:.0f} to the taught claw height z={z*1000:.0f} mm ...")
    if abs(off[0]) + abs(off[1]) > 1e-4:
        await move_xy(robot, t[0] + off[0], t[1] + off[1], t[2], yaw)
    await move_xy(robot, t[0] + off[0], t[1] + off[1], z, yaw)
    g = ref.get("grip_gripper")
    await robot.gripper(C.GRIPPER_HOLD if g is None else max(0.0, g - 0.03))
    tt = await robot.tool_position()
    print(f"GRABBED (check it): tool {tuple(round(v, 3) for v in tt)}. Holding.")
    return 0


async def release() -> int:
    """Open the jaws, lift 4 cm straight up (clear of the adapter), then go to 'ready'."""
    async with Robot.connect() as robot:
        try:
            await armed(robot)
            print("opening the jaws ...")
            await robot.gripper(C.GRIPPER_RELEASE)
            await asyncio.sleep(0.5)
            s = await robot.state(); t = s.tool.position
            print("lifting 4 cm ...")
            await move_xy(robot, t[0], t[1], t[2] + 0.04, s.tool.orientation.jaw_yaw_radians)
            print("-> ready")
            await stance.ready(robot)
            print("at ready, holding. Next: uv run python scripts/teach_align.py align --grab")
            return 0
        except (asyncio.CancelledError, KeyboardInterrupt):
            await robot.stop(); print("\nstopped: holding where it is."); raise
        except MotionError as e:
            await robot.stop(); print(f"failed: {e}"); return 1


async def align(tol_px: float, coarse: bool, grab: bool = False) -> int:
    if not REF.exists():
        print("no calib/align_ref.json yet: run `record` first"); return 1
    ref = json.loads(REF.read_text())
    rw, z, yaw = ref["wrist"], ref["tool_xyz"][2], ref["jaw_yaw"]
    target_px = np.array([rw["cx"], rw["cy"]])
    if coarse:
        import align_adapter as A
        async with Robot.connect() as robot:
            await armed(robot)
            await look_pose(robot)
        try:
            cam, (ox, oy, _), n, _ = await A.locate_adapter()
            br, bf = ref.get("overview_bias_cm", [0.0, 0.0])
            cx, cy = ox + bf / 100, oy - br / 100
            print(f"coarse: overview + bias -> tool to x={cx:.3f} y={cy:+.3f} z={z:.3f}")
        except RuntimeError as e:
            # Typical: the gripper hangs over the adapter and hides it from the side camera.
            print(f"overview can't locate the adapter ({str(e)[:70]}...): trying the wrist camera directly")
            coarse = False
    async with Robot.connect() as robot:
        try:
            await armed(robot)
            await robot.gripper(C.GRIPPER_RELEASE)
            if coarse:
                await move_xy(robot, cx, cy, z, yaw)
            t = list((await robot.state()).tool.position)
            w0 = await wrist_marker(robot)
            if w0 is None:
                print("wrist camera does not see marker 0: searching (pan sweep, then a higher survey view)")
                if not await search(robot, target_px):
                    print("not found: place the adapter in front of the arm and retry. Holding."); return 1
                if not await pan_centre(robot, target_px):
                    print("found, but couldn't bring it near the reference spot: holding."); return 1
                t = list((await robot.state()).tool.position)
                w0 = await wrist_marker(robot)
                if w0 is None:
                    print("seen during the search but not from the alignment height: holding."); return 1
            # probe: image Jacobian J (px per m) for two test moves along the ARM's own directions:
            # radial (out from the base) and tangential (around it). World x/y probes get limited
            # by the down-pointing reach when the arm is turned, and come out nearly parallel.
            e0 = float(np.linalg.norm(np.array(w0[:2]) - target_px))
            if e0 <= tol_px:
                print(f"already aligned (marker {e0:.0f} px from the reference).")
                return await grab_from_aligned(robot, ref) if grab else 0
            phi = math.atan2(t[1], t[0])
            U = np.array([[math.cos(phi), -math.sin(phi)], [math.sin(phi), math.cos(phi)]])   # cols: radial, tangential
            J = np.zeros((2, 2))
            for k in range(2):
                step = -PROBE if k == 0 else PROBE           # radial probe INWARD: never reach-limited
                d = U[:, k] * step
                await move_xy(robot, t[0] + d[0], t[1] + d[1], z, yaw)
                w1 = await wrist_marker(robot)
                if w1 is None:
                    print("marker lost during the probe: stop (holding)."); return 1
                J[:, k] = (np.array(w1[:2]) - np.array(w0[:2])) / step
                await move_xy(robot, t[0], t[1], z, yaw)
            print(f"image Jacobian (px/mm, radial, tangential): {np.round(J / 1000, 2).tolist()}")
            if np.linalg.cond(J) > 8:
                if e0 <= 40:
                    print(f"probe moves too similar, but the marker is only {e0:.0f} px off: close enough.")
                    return await grab_from_aligned(robot, ref) if grab else 0
                print(f"probe moves too similar (condition {np.linalg.cond(J):.0f}): the arm can't move freely "
                      "here; holding."); return 1
            prev = None
            best = (e0, list((await robot.state()).tool.position))     # best (error, tool xyz) so far
            half = False
            for i in range(10):
                w = await wrist_marker(robot)
                if w is None:
                    # a step pushed the marker out of the picture: go back to the best spot seen
                    print(f"marker out of view: back to the best spot ({best[0]:.0f} px)")
                    await move_xy(robot, best[1][0], best[1][1], z, yaw)
                    if best[0] <= 40:
                        print("close enough there: gripping.")
                        return await grab_from_aligned(robot, ref) if grab else 0
                    if half:
                        print("lost it twice: stop (holding)."); return 1
                    half = True
                    continue
                err = np.array(w[:2]) - target_px
                e = float(np.linalg.norm(err))
                print(f"step {i}: marker off by ({err[0]:+.0f}, {err[1]:+.0f}) px")
                if e <= tol_px:
                    tt = await robot.tool_position()
                    print(f"ALIGNED: tool {tuple(round(v, 3) for v in tt)}. Holding at pre-grip.")
                    return await grab_from_aligned(robot, ref) if grab else 0
                cur_t = list((await robot.state()).tool.position)
                if e < best[0]:
                    best = (e, cur_t)
                if prev is not None and e > prev * 1.1:
                    if best[0] <= 40:
                        print(f"error growing: going back to the best spot ({best[0]:.0f} px) and gripping there.")
                        await move_xy(robot, best[1][0], best[1][1], z, yaw)
                        return await grab_from_aligned(robot, ref) if grab else 0
                    print("error growing: stop (holding) rather than chase."); return 1
                prev = e
                dxy = U @ (-np.linalg.solve(J, err))
                n = np.linalg.norm(dxy)
                cap = STEP_MAX if e < 200 else STEP_MAX * 0.6     # far off: smaller steps, keep it in view
                if half:
                    cap *= 0.5                                     # after losing it once: half steps
                if n > cap:
                    dxy *= cap / n
                cur = (await robot.state()).tool.position
                await move_xy(robot, cur[0] + dxy[0], cur[1] + dxy[1], z, yaw)
            print("not within tolerance after 8 steps: holding where it is.")
            return 1
        except (asyncio.CancelledError, KeyboardInterrupt):
            await robot.stop(); print("\nstopped: holding where it is."); raise
        except MotionError as e:
            await robot.stop(); print(f"failed: {e}"); return 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("mode", choices=["record", "align", "release"])
    ap.add_argument("--grab", action="store_true", help="after ALIGNED, move by the taught grip offset and close the jaws")
    ap.add_argument("--tol", type=float, default=25.0, help="align tolerance in wrist-image px (~2 mm)")
    ap.add_argument("--no-coarse", action="store_true", help="skip the overview move (marker already in wrist view)")
    a = ap.parse_args()
    try:
        coro = (record() if a.mode == "record" else release() if a.mode == "release"
                else align(a.tol, not a.no_coarse, a.grab))
        raise SystemExit(asyncio.run(coro))
    except KeyboardInterrupt:
        raise SystemExit(130)
