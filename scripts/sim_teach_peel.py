"""Sim: learn the peel by demonstration, then replay it as a taught motion, and check it.

    bash scripts/sim_up.sh                      # terminal 1
    CHARGER_POSES=calib/poses_sim.json CHARGER_STATION_WORK=/tmp/rua-charger \\
        uv run python scripts/sim_teach_peel.py --phone A

Steps (each one PASS/FAIL against the sim's ground truth, sim_truth.json):
  1. grab the adapter from the dock, place it on the phone          (skills.py)
  2. DEMO: run skills.detach_adapter while recording keyframes       -> sim_peel_1..N
  3. put the adapter back on the phone                               (skills.py)
  4. REPLAY: motions.play(sim_peel_*) - the taught motion alone must peel it off
  5. return the adapter to the dock, park

On the real arm the same loop works with a human demo: record_keyframes while you drive the
peel with the joystick, then `/play peel_1 ... peel_N` (or motions.play) replays it.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import os
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
os.environ.setdefault("CHARGER_POSES", "calib/poses_sim.json")       # never touch real poses
os.environ.setdefault("CHARGER_STATION_WORK", "/tmp/rua-charger")
from charger import config as C, motions, skills  # noqa: E402
from charger.station import Robot  # noqa: E402

WORK = Path(os.environ.get("WORK", "/tmp/rua-charger"))


def adapter_xyz() -> np.ndarray:
    time.sleep(0.5)
    return np.array(json.loads((WORK / "sim_truth.json").read_text())["bodies"]["adapter"]["pos"])


def report(step, ok, detail):
    print(f"{'PASS' if ok else 'FAIL'}  {step:34s} {detail}", flush=True)
    return ok


async def main(phone: str, prefix: str) -> int:
    ph = C.PHONES[phone]
    x, y, yaw = ph.pose                                   # sim phone pose from config (sim truth layout)
    top = C.PHONE_SIZE[2]
    dx, dy = C.DOCK_CENTER
    ok = True
    async with Robot.connect() as robot:
        await robot.enable()
        await skills.park(robot)
        # 1. onto the phone
        await skills.grab_adapter(robot, dx, dy, 0.0)
        await skills.place_adapter(robot, x, y, yaw, surface_z=top)
        await skills.park(robot)
        a = adapter_xyz()
        ok &= report("1 adapter on phone", abs(a[2] - top) < 0.01, f"adapter z={a[2]*1000:.1f} mm (phone top {top*1000:.1f})")

        # 2. demonstrate the peel, recording keyframes
        async with record_keyframes_ctx(robot, prefix) as frames:
            await skills.detach_adapter(robot, x, y, yaw, surface_z=top)
        a = adapter_xyz()
        ok &= report("2 demo peel lifts adapter", a[2] > top + 0.02, f"z={a[2]*1000:.1f} mm, {len(frames)} keyframes")

        # 3. back on the phone
        await skills.place_adapter(robot, x, y, yaw, surface_z=top)
        await skills.park(robot)
        a = adapter_xyz()
        ok &= report("3 adapter back on phone", abs(a[2] - top) < 0.01, f"z={a[2]*1000:.1f} mm")

        # 4. replay the taught motion only
        names = motions.motion_names(prefix)
        await motions.play(robot, names)
        a = adapter_xyz()
        ok &= report("4 REPLAY peel lifts adapter", a[2] > top + 0.02, f"z={a[2]*1000:.1f} mm via {', '.join(names)}")

        # 5. tidy up
        await skills.place_adapter(robot, dx, dy, 0.0)
        await skills.park(robot)
        a = adapter_xyz()
        ok &= report("5 adapter back in dock", np.hypot(a[0] - dx, a[1] - dy) < 0.01,
                     f"{np.hypot(a[0] - dx, a[1] - dy)*1000:.1f} mm from dock centre")
    print("ALL PASS" if ok else "SOME FAIL")
    return 0 if ok else 1


def record_keyframes_ctx(robot, prefix):
    return motions.record_keyframes(robot, prefix)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--phone", default="A", choices=sorted(C.PHONES))
    ap.add_argument("--prefix", default="sim_peel")
    a = ap.parse_args()
    raise SystemExit(asyncio.run(main(a.phone, a.prefix)))
