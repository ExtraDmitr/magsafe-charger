"""Unit test 04: calibrate the overhead camera from the anchors, then find both phones
with ArUco. Sim compares against ground truth; on the real table compare with a tape measure.

    python tests/test_04_perception.py          # needs the sim (or real station) running
Writes calib/table_map.json, used by the charger at run time.
"""
from __future__ import annotations

import asyncio
import json
import math
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from charger import config as C  # noqa: E402
from charger.perception.locate import locate_phones_aruco  # noqa: E402
from charger.perception.table import calibrate_from_anchors, decode  # noqa: E402
from charger.station import Robot  # noqa: E402

WORK = Path(os.environ.get("WORK", "/tmp/rua-charger"))


async def main() -> int:
    async with Robot.connect() as robot:
        await robot.enable()
        from charger import skills
        await skills.park(robot)
        jpeg = await robot.camera_jpeg(C.OVERHEAD_CAMERA)
    (ROOT / "outputs").mkdir(exist_ok=True)
    (ROOT / "outputs" / "test04_overhead.jpg").write_bytes(jpeg)
    table = calibrate_from_anchors(decode(jpeg), C.ANCHORS, C.OVERHEAD_CAMERA_POS[:2], C.OVERHEAD_CAMERA_POS[2])
    (ROOT / "calib").mkdir(exist_ok=True)
    table.save(ROOT / "calib" / C.TABLE_MAP_FILE)
    phones = locate_phones_aruco(jpeg, table)
    ok = True
    truth = json.loads((WORK / "sim_truth.json").read_text()) if C.SIM else None
    for name, p in phones.items():
        line = f"phone {name}: x {p.x*1000:6.1f}  y {p.y*1000:6.1f} mm  yaw {math.degrees(p.yaw):6.1f} deg"
        if truth:
            b = truth["bodies"][f"phone_{name}"]
            tx, ty = b["pos"][:2]
            w, x, y, z = b["quat"]
            tyaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            e = math.hypot(p.x - tx, p.y - ty)
            dyaw = math.degrees(math.atan2(math.sin(p.yaw - tyaw), math.cos(p.yaw - tyaw)))
            line += f"   | truth error {e*1000:.1f} mm, yaw {dyaw:+.1f} deg"
            ok &= e < 0.005 and abs(dyaw) < 3
        print(line)
    ok &= len(phones) == len(C.PHONES)
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
