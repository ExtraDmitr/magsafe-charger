"""Read-only run recorder: arm state + where the cameras see the adapter (0) and phone (1/2).

    uv run python scripts/record_run.py            # until Ctrl-C; never moves anything

Writes data/magsafe_charger/runs/<time>/log.jsonl (~3 Hz) and wrist_####.jpg (wrist only:
the side camera shows people). Positions use the saved 3-anchor camera pose
(calib/overview_pose.json): adapter at z = ADAPTER_HEIGHT, phones at z = phone thickness.
"""
from __future__ import annotations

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
os.environ.setdefault("CHARGER_SIM", "0")
from hebbian_rua.client.station_client import StationClient  # noqa: E402

from charger import config as C  # noqa: E402
from charger.perception.pnp import TableCamera, detect_markers_upscaled  # noqa: E402
from charger.perception.table import detect_markers  # noqa: E402

OUT = ROOT.parent.parent / "data" / "magsafe_charger" / "runs" / time.strftime("%Y%m%d_%H%M%S")
SAVE_OVERVIEW = "--overview" in sys.argv


async def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cam = TableCamera.load(ROOT / "calib" / "overview_pose.json")
    log = (OUT / "log.jsonl").open("w")
    n = 0
    print(f"recording to {OUT} (Ctrl-C to stop)")
    async with StationClient() as st:
        while True:
            a = (await st.state()).arms[0]
            row = {"t": round(time.time(), 2), "mode": a.mode.value, "grip": a.gripper_opening,
                   "tool": [round(v, 4) for v in a.tool.position] if a.tool else None, "ov": {}, "wr": []}
            try:
                oj = (await st.camera_jpeg(C.OVERHEAD_CAMERA)).jpeg
                img = cv2.imdecode(np.frombuffer(oj, np.uint8), cv2.IMREAD_COLOR)
                if SAVE_OVERVIEW and n % 2 == 0:
                    (OUT / f"overview_{n:04d}.jpg").write_bytes(oj)     # local only; contains people
                for k, m in detect_markers_upscaled(img).items():
                    if k in (0, 1, 2):
                        z = C.ADAPTER_HEIGHT if k == 0 else C.PHONE_SIZE[2]
                        x, y, yaw = cam.marker_on_plane(m, z)
                        row["ov"][str(k)] = [round(x, 4), round(y, 4), round(yaw, 3)]
            except Exception as e:
                row["ov_err"] = type(e).__name__
            try:
                j = (await st.camera_jpeg(C.WRIST_CAMERA)).jpeg
                wimg = cv2.imdecode(np.frombuffer(j, np.uint8), cv2.IMREAD_COLOR)
                row["wr"] = sorted(detect_markers(wimg))
                if n % 2 == 0:
                    (OUT / f"wrist_{n:04d}.jpg").write_bytes(j)
            except Exception as e:
                row["wr_err"] = type(e).__name__
            log.write(json.dumps(row) + "\n"); log.flush(); n += 1
            await asyncio.sleep(0.3)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
