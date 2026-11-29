"""Find the adapter (ArUco 0) with the overview camera and put the gripper in its pre-grip pose.

    uv run python scripts/align_adapter.py              # DRY RUN: print where it is + the target
    uv run python scripts/align_adapter.py --move       # go there slowly and hold (arm moves!)

Pipeline (read-only until --move):
  overview frames -> saved three-anchor D435i camera pose (real) or TableCamera.fit (sim)
  -> adapter marker at z = ADAPTER_HEIGHT -> (x, y, yaw)
  -> pre-grip = the first point of skills.grab_adapter: jaws open, pointing down,
     HOVER_HEIGHT above the block top, shifted toward the fixed jaw, jaw yaw from the marker.
--move: arm if needed, open the gripper, move_to(pre-grip) at SPEED_SLOW (cap 0.3 rad/s), hold.
Then inspect; nudge the adapter; run again.
"""
from __future__ import annotations

import argparse
import asyncio
import math
import os
import statistics
import sys
from pathlib import Path

import cv2
import numpy as np

REACH = 0.45            # m from the base origin: farther "adapter" detections are other markers
POSE_FILE = Path(__file__).resolve().parent.parent / "calib" / (
    "overview_pose_sim.json" if os.environ.get("CHARGER_SIM", "0") == "1" else "table_camera_real.json")

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
os.environ.setdefault("CHARGER_SIM", "0")
from hebbian_rua.client.station_client import StationClient  # noqa: E402

from charger import config as C, skills  # noqa: E402
from charger.perception.orientation import item_top_yaw_table  # noqa: E402
from charger.perception.pnp import WRIST_HFOV_DEG, TableCamera, detect_markers_upscaled  # noqa: E402
from charger.perception.table import detect_markers  # noqa: E402
from charger.station import MotionError, Robot  # noqa: E402


def team(x: float, y: float) -> str:
    return f"right {-y * 100:+.1f} cm, forward {(x - C.PAN_AXIS_X) * 100:.1f} cm from the pan axis"


async def locate_adapter(frames: int = 15):
    """Median over frames: (x, y, yaw) of the adapter marker, plus the camera fit."""
    cam = TableCamera.load(POSE_FILE) if (not C.SIM and POSE_FILE.exists()) else None
    if not C.SIM and cam is None:
        raise RuntimeError(
            f"missing {POSE_FILE.name}; run scripts/calibrate_three_anchors.py before alignment"
        )
    last_validation_error = None
    async with StationClient() as st:
        hits = []
        for _ in range(frames):
            img = cv2.imdecode(np.frombuffer((await st.camera_jpeg(C.OVERHEAD_CAMERA)).jpeg, np.uint8),
                               cv2.IMREAD_COLOR)
            if C.SIM:
                try:
                    c = TableCamera.fit(img, C.ANCHORS, C.ANCHOR_SIZE)
                    if cam is None or len(c.anchors_used) > len(cam.anchors_used) or c.error_px < cam.error_px:
                        cam = c
                except RuntimeError:
                    pass
            else:
                try:
                    cam.validate_anchors(img, C.REAL_ANCHORS, C.ANCHOR_SIZE)
                except RuntimeError as exc:
                    last_validation_error = str(exc)
                    await asyncio.sleep(0.2)
                    continue
            m = detect_markers_upscaled(img).get(C.ADAPTER_ARUCO_ID)
            if m is not None and cam is not None:
                x, y = cam.to_table(*m.center_px, height=C.ADAPTER_HEIGHT)
                h = (x, y, item_top_yaw_table(m, cam, C.ADAPTER_HEIGHT))
                if math.hypot(h[0], h[1]) <= REACH:          # ignore far-away marker 0s
                    hits.append(h)
            await asyncio.sleep(0.2)
    if C.SIM:
        if cam is not None:
            cam.save(POSE_FILE)              # simulator camera doesn't move; reuse if anchors are hidden
        elif POSE_FILE.exists():
            cam = TableCamera.load(POSE_FILE)
            print(f"anchors hidden: using the saved simulator camera pose {POSE_FILE.name}")
            async with StationClient() as st:
                for _ in range(frames):
                    img = cv2.imdecode(
                        np.frombuffer((await st.camera_jpeg(C.OVERHEAD_CAMERA)).jpeg, np.uint8),
                        cv2.IMREAD_COLOR,
                    )
                    m = detect_markers_upscaled(img).get(C.ADAPTER_ARUCO_ID)
                    if m is not None:
                        x, y = cam.to_table(*m.center_px, height=C.ADAPTER_HEIGHT)
                        h = (x, y, item_top_yaw_table(m, cam, C.ADAPTER_HEIGHT))
                        if math.hypot(h[0], h[1]) <= REACH:
                            hits.append(h)
                    await asyncio.sleep(0.2)
        else:
            raise RuntimeError("no simulator camera fit: anchors not in view and no saved pose")
    if not hits:
        raise RuntimeError(f"adapter marker {C.ADAPTER_ARUCO_ID} not seen within {REACH} m in {frames} frames "
                           f"(it is small from the side camera: turn it to face the camera, or move it closer)"
                           + (f"; last calibration check: {last_validation_error}"
                              if last_validation_error else ""))
    x = statistics.median(h[0] for h in hits)
    y = statistics.median(h[1] for h in hits)
    yaw = math.atan2(statistics.median(math.sin(h[2]) for h in hits), statistics.median(math.cos(h[2]) for h in hits))
    spread = max(math.hypot(h[0] - x, h[1] - y) for h in hits)
    return cam, (x, y, yaw), len(hits), spread


def corrected(x: float, y: float, right_cm: float = 0.0, forward_cm: float = 0.0) -> tuple[float, float]:
    """Apply the overview bias (config) + a one-off nudge, both in team convention (cm)."""
    r = C.OVERVIEW_CORRECTION_CM[0] + right_cm
    f = C.OVERVIEW_CORRECTION_CM[1] + forward_cm
    return x + f / 100.0, y - r / 100.0


def pre_grip(x: float, y: float, yaw: float):
    """Same first waypoint as skills.grab_adapter (surface = table)."""
    jy = skills._jaw_yaw(yaw)
    top = np.array([x, y, C.ADAPTER_HEIGHT + C.SEAT_CLEARANCE])
    hover = top + skills._side(jy) + [0, 0, C.HOVER_HEIGHT]
    return skills.tool_target(hover, jy), jy


async def scan_with_wrist(span: float = 0.4, speed: float = 0.15):
    """Sweep the pan from 'ready'; when the WRIST sees the adapter + >= 1 anchor in one frame,
    locate the adapter from that frame (camera pose from the anchor). Returns hits list."""
    from charger import stance
    hits = []
    async with Robot.connect() as robot:
        if (await robot.state()).mode.value == "disabled":
            print("arming (support the arm) ...")
            await robot.enable()
        print("-> ready"); await stance.ready(robot)
        base = list((await robot.state()).measured_joints)
        for target in (base[0] - span, base[0] + span, base[0]):
            q = list(base); q[0] = target
            print(f"-> pan {target:+.2f} rad (scanning with the wrist camera)")
            move = asyncio.create_task(robot.move_joints(q, speed=speed))
            while not move.done():
                img = cv2.imdecode(np.frombuffer(await robot.camera_jpeg(C.WRIST_CAMERA, tries=1), np.uint8),
                                   cv2.IMREAD_COLOR)
                found = detect_markers(img)
                ids = sorted(found)
                if C.ADAPTER_ARUCO_ID in found and any(i in C.ANCHORS for i in found):
                    try:
                        cam = TableCamera.fit(img, C.ANCHORS, C.ANCHOR_SIZE, min_anchors=1,
                                              hfov_deg=WRIST_HFOV_DEG, found=found)
                        marker = found[C.ADAPTER_ARUCO_ID]
                        x, y = cam.to_table(*marker.center_px, height=C.ADAPTER_HEIGHT)
                        h = (x, y, item_top_yaw_table(marker, cam, C.ADAPTER_HEIGHT))
                        hits.append(h)
                        print(f"   wrist sees {ids}: adapter at {team(h[0], h[1])} (fit err {cam.error_px:.1f}px)")
                    except RuntimeError as e:
                        print(f"   wrist sees {ids}: fit failed ({e})")
                else:
                    print(f"   wrist sees {ids or '-'}")
                await asyncio.sleep(0.3)
            await move
    return hits


async def main(move: bool, scan: bool = False, nudge=(0.0, 0.0)) -> int:
    if scan:
        hits = await scan_with_wrist()
        if not hits:
            print("wrist never saw the adapter together with a table marker. Place the adapter near "
                  "marker 12/11 so both fit in the wrist view at 'ready' height.")
            return 1
        xs, ys = [h[0] for h in hits], [h[1] for h in hits]
        x, y = statistics.median(xs), statistics.median(ys)
        print(f"WRIST estimate from {len(hits)} frames: {team(x, y)} "
              f"(spread {max(math.hypot(a - x, b - y) for a, b in zip(xs, ys)) * 1000:.0f} mm)")
    cam, (x, y, yaw), n, spread = await locate_adapter()
    raw = (x, y)
    x, y = corrected(x, y, *nudge)
    p = cam.position
    print(f"camera fit: anchors {cam.anchors_used}, error {cam.error_px:.2f} px, camera at "
          f"({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) m")
    print(f"adapter: RUA x={x:.3f} y={y:+.3f} yaw={math.degrees(yaw):+.0f} deg   ({team(x, y)})")
    print(f"         seen in {n} frames, spread {spread * 1000:.1f} mm; camera said {team(*raw)}, "
          f"correction {C.OVERVIEW_CORRECTION_CM} + nudge {nudge} cm (right, forward)")
    target, jy = pre_grip(x, y, yaw)
    print(f"pre-grip tool target: x={target[0]:.3f} y={target[1]:+.3f} z={target[2]:.3f}  jaw yaw {math.degrees(jy):+.0f} deg")
    if not move:
        print("DRY RUN: nothing moved. Check the adapter position with a tape, then add --move.")
        return 0
    async with Robot.connect() as robot:
        try:
            if (await robot.state()).mode.value == "disabled":
                print("arming (support the arm) ...")
                await robot.enable()
            await robot.gripper(C.GRIPPER_RELEASE)
            print("moving to pre-grip (slow) ... Ctrl-C stops")
            r = await robot.move_to(tuple(target), approach="down", jaw_yaw=jy, speed=C.SPEED_SLOW)
            t = await robot.tool_position()
            print(f"at pre-grip: tool {tuple(round(v, 3) for v in t)} ({r.detail}). Holding: inspect now.")
            return 0
        except (asyncio.CancelledError, KeyboardInterrupt):
            await robot.stop(); print("\nstopped: holding where it is."); raise
        except MotionError as e:
            await robot.stop(); print(f"failed: {e}"); return 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--move", action="store_true", help="actually move the arm (default: dry run)")
    ap.add_argument("--scan", action="store_true", help="sweep the arm and locate with the wrist camera (arm moves!)")
    ap.add_argument("--nudge-right", type=float, default=0.0, help="cm to add to the estimate (right +)")
    ap.add_argument("--nudge-forward", type=float, default=0.0, help="cm to add to the estimate (forward +)")
    a = ap.parse_args()
    try:
        raise SystemExit(asyncio.run(main(a.move, a.scan, (a.nudge_right, a.nudge_forward))))
    except RuntimeError as e:
        raise SystemExit(f"cannot align: {e}")
    except KeyboardInterrupt:
        raise SystemExit(130)
