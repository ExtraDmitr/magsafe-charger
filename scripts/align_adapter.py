"""Find the adapter (ArUco 0) with the overview camera and put the gripper in its pre-grip pose.

    uv run python scripts/align_adapter.py              # DRY RUN: print where it is + the target
    uv run python scripts/align_adapter.py --move       # go there slowly and hold (arm moves!)

Pipeline (read-only until --move):
  overview frames -> TableCamera.fit (camera pose from table anchors, perception/pnp.py)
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

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
os.environ.setdefault("CHARGER_SIM", "0")
from hebbian_rua.client.station_client import StationClient  # noqa: E402

from charger import config as C, skills  # noqa: E402
from charger.perception.pnp import TableCamera  # noqa: E402
from charger.perception.table import detect_markers  # noqa: E402
from charger.station import MotionError, Robot  # noqa: E402


def team(x: float, y: float) -> str:
    return f"right {-y * 100:+.1f} cm, forward {(x - C.PAN_AXIS_X) * 100:.1f} cm from the pan axis"


async def locate_adapter(frames: int = 15):
    """Median over frames: (x, y, yaw) of the adapter marker, plus the camera fit."""
    async with StationClient() as st:
        cam, hits = None, []
        for _ in range(frames):
            img = cv2.imdecode(np.frombuffer((await st.camera_jpeg(C.OVERHEAD_CAMERA)).jpeg, np.uint8),
                               cv2.IMREAD_COLOR)
            try:
                c = TableCamera.fit(img, C.ANCHORS, C.ANCHOR_SIZE)
                if cam is None or len(c.anchors_used) > len(cam.anchors_used) or c.error_px < cam.error_px:
                    cam = c
            except RuntimeError:
                pass
            m = detect_markers(img).get(C.ADAPTER_ARUCO_ID)
            if m is not None and cam is not None:
                hits.append(cam.marker_on_plane(m, C.ADAPTER_HEIGHT))
            await asyncio.sleep(0.2)
    if cam is None:
        raise RuntimeError("no camera fit: anchors not in view")
    if not hits:
        raise RuntimeError(f"adapter marker {C.ADAPTER_ARUCO_ID} not seen in {frames} frames "
                           f"(it is small from the side camera: turn it to face the camera, or move it closer)")
    x = statistics.median(h[0] for h in hits)
    y = statistics.median(h[1] for h in hits)
    yaw = math.atan2(statistics.median(math.sin(h[2]) for h in hits), statistics.median(math.cos(h[2]) for h in hits))
    spread = max(math.hypot(h[0] - x, h[1] - y) for h in hits)
    return cam, (x, y, yaw), len(hits), spread


def pre_grip(x: float, y: float, yaw: float):
    """Same first waypoint as skills.grab_adapter (surface = table)."""
    jy = skills._jaw_yaw(yaw)
    top = np.array([x, y, C.ADAPTER_HEIGHT + C.SEAT_CLEARANCE])
    hover = top + skills._side(jy) + [0, 0, C.HOVER_HEIGHT]
    return skills.tool_target(hover, jy), jy


async def main(move: bool) -> int:
    cam, (x, y, yaw), n, spread = await locate_adapter()
    p = cam.position
    print(f"camera fit: anchors {cam.anchors_used}, error {cam.error_px:.2f} px, camera at "
          f"({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) m")
    print(f"adapter: RUA x={x:.3f} y={y:+.3f} yaw={math.degrees(yaw):+.0f} deg   ({team(x, y)})")
    print(f"         seen in {n} frames, spread {spread * 1000:.1f} mm")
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
    try:
        raise SystemExit(asyncio.run(main(ap.parse_args().move)))
    except RuntimeError as e:
        raise SystemExit(f"cannot align: {e}")
    except KeyboardInterrupt:
        raise SystemExit(130)
