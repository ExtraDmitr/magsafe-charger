"""Unit test 03: grab the adapter from the dock, carry it to phone A, place it (magnet),
come back, detach it, return it to the dock. Sim checks positions from sim_truth.json;
on the real arm run the same script and watch (and log success by eye).

    python tests/test_03_grab_place.py            # full cycle
    python tests/test_03_grab_place.py --only grab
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
from charger import config as C, skills  # noqa: E402
from charger.station import Robot  # noqa: E402

WORK = Path(os.environ.get("WORK", "/tmp/rua-charger"))


def truth() -> dict:
    time.sleep(0.5)
    return json.loads((WORK / "sim_truth.json").read_text())


def adapter_xyz() -> np.ndarray:
    return np.array(truth()["bodies"]["adapter"]["pos"])


def report(step: str, ok: bool, detail: str) -> bool:
    print(f"{'PASS' if ok else 'FAIL'}  {step:28s} {detail}", flush=True)
    return ok


async def main(only: str | None) -> int:
    (WORK / "reset_adapter").touch()
    time.sleep(1.0)
    ok = True
    dx, dy = C.DOCK_CENTER
    phone = C.PHONES["A"]
    px, py, pyaw = phone.pose
    phone_top = C.PHONE_SIZE[2]
    async with Robot.connect() as robot:
        await robot.enable()
        a0 = adapter_xyz()
        await skills.grab_adapter(robot, dx, dy, 0.0)
        a1 = adapter_xyz()
        ok &= report("grab + lift", a1[2] - a0[2] > 0.02, f"adapter z {a0[2]*1000:.1f} -> {a1[2]*1000:.1f} mm")
        if only == "grab" or not ok:
            return 0 if ok else 1
        await skills.place_adapter(robot, px, py, pyaw, surface_z=phone_top)
        a2 = adapter_xyz()
        err = np.hypot(a2[0] - px, a2[1] - py)
        ok &= report("place on phone A", err < 0.005 and abs(a2[2] - phone_top) < 0.003,
                     f"xy error {err*1000:.1f} mm, base z {a2[2]*1000:.1f} mm (phone top {phone_top*1000:.1f})")
        await skills.park(robot)
        a3 = adapter_xyz()
        ok &= report("stays on phone (magnet)", np.linalg.norm(a3 - a2) < 0.002, f"moved {np.linalg.norm(a3-a2)*1000:.1f} mm")
        if only == "place" or not ok:
            return 0 if ok else 1
        await skills.detach_adapter(robot, px, py, pyaw, surface_z=phone_top)
        a4 = adapter_xyz()
        ok &= report("detach (lifted off phone)", a4[2] - phone_top > 0.02, f"adapter z {a4[2]*1000:.1f} mm")
        await skills.place_adapter(robot, dx, dy, 0.0)
        a5 = adapter_xyz()
        err = np.hypot(a5[0] - dx, a5[1] - dy)
        ok &= report("back in dock", err < 0.004, f"xy error {err*1000:.1f} mm")
        await skills.park(robot)
    return 0 if ok else 1


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--only", choices=["grab", "place"])
    sys.exit(asyncio.run(main(p.parse_args().only)))
