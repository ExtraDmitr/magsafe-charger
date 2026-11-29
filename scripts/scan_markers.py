"""Slow pan sweep above the table, logging which ArUco markers the wrist and overview see.

    uv run python scripts/scan_markers.py               # sweep +-0.5 rad around 'ready'
    uv run python scripts/scan_markers.py --span 0.3 --no-frames

What moves: arm -> stance.ready (above the dock, pointing down) -> shoulder_pan to -span,
+span, back to ready, all at --speed (default 0.15 rad/s, below the 0.3 cap). Nothing
else changes joints. Ends at ready, ARMED and holding: support the arm, then disarm.
Ctrl-C stops the arm where it is.

Output: data/magsafe_charger/scan/<time>/log.jsonl (per sample: t, joints, tool xyz,
markers per camera with centre px + side px) and wrist_###.jpg (wrist frames only; the
overview shows people, so its frames are not saved).
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
os.environ.setdefault("CHARGER_SIM", "0")      # real camera names (overview, wrist); before config import
from charger import config as C, stance  # noqa: E402
from charger.perception.table import detect_markers  # noqa: E402
from charger.station import MotionError, Robot  # noqa: E402

OUT = ROOT.parent.parent / "data" / "magsafe_charger" / "scan"


async def sample(robot: Robot, cams: list[str]) -> dict:
    s = await robot.state()
    row = {"t": round(time.time(), 3), "joints": [round(q, 4) for q in s.measured_joints],
           "tool": [round(v, 4) for v in s.tool.position] if s.tool else None, "cams": {}}
    frames = {}
    for cam in cams:
        try:
            j = await robot.camera_jpeg(cam, tries=1)
        except Exception as e:
            row["cams"][cam] = {"error": type(e).__name__}
            continue
        img = cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR)
        frames[cam] = j
        row["cams"][cam] = {str(k): {"px": [round(float(m.center_px[0])), round(float(m.center_px[1]))],
                                     "side_px": round(float(np.mean([np.linalg.norm(m.corners[i] - m.corners[(i + 1) % 4])
                                                                     for i in range(4)])), 1)}
                            for k, m in detect_markers(img).items()}
    return row, frames


async def main(span: float, speed: float, save_frames: bool) -> int:
    run = OUT / time.strftime("%Y%m%d_%H%M%S")
    run.mkdir(parents=True, exist_ok=True)
    log = (run / "log.jsonl").open("w")
    cams = [C.WRIST_CAMERA, C.OVERHEAD_CAMERA]
    seen: dict[str, set] = {c: set() for c in cams}
    n = 0
    async with Robot.connect() as robot:
        try:
            if (await robot.state()).mode.value == "disabled":
                print("arming (support the arm) ...")
                await robot.enable()
            print("-> ready"); await stance.ready(robot)
            base = list((await robot.state()).measured_joints)
            for target in (base[0] - span, base[0] + span, base[0]):
                q = list(base); q[0] = target
                print(f"-> pan {target:+.2f} rad at {speed} rad/s (sampling)")
                move = asyncio.create_task(robot.move_joints(q, speed=speed))
                while not move.done():
                    row, frames = await sample(robot, cams)
                    log.write(json.dumps(row) + "\n"); n += 1
                    for cam in cams:
                        seen[cam] |= set(row["cams"].get(cam, {}).keys()) - {"error"}
                    if save_frames and C.WRIST_CAMERA in frames:
                        (run / f"wrist_{n:03d}.jpg").write_bytes(frames[C.WRIST_CAMERA])
                    wr = ",".join(row["cams"].get(C.WRIST_CAMERA, {}).keys()) or "-"
                    ov = ",".join(row["cams"].get(C.OVERHEAD_CAMERA, {}).keys()) or "-"
                    print(f"   pan {row['joints'][0]:+.2f}  wrist sees [{wr}]  overview sees [{ov}]")
                    await asyncio.sleep(0.3)
                await move
            print(f"done: {n} samples -> {run}")
            for cam in cams:
                print(f"   {cam} saw markers: {sorted(seen[cam], key=int) or 'none'}")
            print("arm is ARMED at ready. Support it, then disarm (D-pad down in teleop, or /enable off).")
            return 0
        except (asyncio.CancelledError, KeyboardInterrupt):
            await robot.stop(); print("\nstopped: holding where it is."); raise
        except MotionError as e:
            await robot.stop(); print(f"failed: {e}"); return 1
        finally:
            log.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--span", type=float, default=0.5, help="pan +- this many rad around ready")
    ap.add_argument("--speed", type=float, default=0.15, help="rad/s (capped by CHARGER_MAX_SPEED)")
    ap.add_argument("--no-frames", action="store_true", help="don't save wrist frames")
    a = ap.parse_args()
    try:
        raise SystemExit(asyncio.run(main(a.span, a.speed, not a.no_frames)))
    except KeyboardInterrupt:
        raise SystemExit(130)
