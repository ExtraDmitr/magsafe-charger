"""One-command demo of the whole MagSafe charger story, in simulation, with captions.

    terminal 1:  bash scripts/sim_up.sh --record
    terminal 2:  uv run python scripts/demo_sim.py --phone B --gif outputs/demo.gif

What it shows, step by step (each step writes <work>/caption.json, which plant.py --record
draws onto the GIF frames next to the overhead camera and a mock Telegram chat):

    1 request   "/charge B" arrives (same parser as the real Telegram bot)
    2 locate    overhead camera -> ArUco -> which phone is which, and where (x, y, yaw)
    3 grab      charger out of its dock (curbs hold it still)
    4 attach    carry, turn the cable to the phone's bottom, lower until the magnet takes it
    5 check     is the charger on the MagSafe spot? (overhead ArUco, 8 mm limit)
    6 charge    wait (shortened for the demo)
    7 peel      re-grab, tilt one edge up first, lift: how a MagSafe really lets go
    8 return    back into the dock, arm parks
    9 reply     owner gets "done" in the chat

The brain here is the L0 script. Owner: Nigel (demo runner); the steps call the same
skills.py / perception / checks as charger.run, so a fix there shows up here for free.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from charger import config as C, skills  # noqa: E402
from charger.brain import checks  # noqa: E402
from charger.brain.l0_state_machine import RunLog  # noqa: E402
from charger.perception.locate import locate_phones_aruco  # noqa: E402
from charger.perception.table import TableMap  # noqa: E402
from charger.requests import parse_command  # noqa: E402
from charger.station import Robot  # noqa: E402

WORK = Path(os.environ.get("WORK", "/tmp/rua-charger"))
TOTAL = 9


class Captions:
    """Writes caption.json for the recorder; also prints, so the terminal tells the story."""

    def __init__(self, brain: str):
        self.state = {"step": "", "title": "", "detail": "", "brain": brain, "chat": []}

    def _write(self):
        tmp = WORK / "caption.tmp"
        tmp.write_text(json.dumps(self.state))
        tmp.replace(WORK / "caption.json")

    def step(self, n: int, title: str, detail: str = ""):
        self.state.update(step=f"{n}/{TOTAL}", title=title, detail=detail)
        print(f"\n== {n}/{TOTAL} {title}  {detail}", flush=True)
        self._write()

    def detail(self, text: str):
        self.state["detail"] = text
        self._write()

    def chat(self, who: str, text: str):
        self.state["chat"].append({"from": who, "text": text})
        print(f"   [{who}] {text}", flush=True)
        self._write()


async def hold(seconds: float):
    """Let the recorder catch a still moment (sim keeps stepping while the station holds)."""
    await asyncio.sleep(seconds)


async def demo(phone_req: str, charge_seconds: float, gif: Path | None, frame_step: int) -> int:
    table = TableMap.load(ROOT / "calib" / C.TABLE_MAP_FILE)
    cap = Captions("L0 script  ·  ArUco vision")
    log = RunLog()
    (WORK / "reset_adapter").touch()
    (WORK / "rec_start").touch()
    cap.step(0, "Idle: charger in its dock", "waiting for a charge request")
    dx, dy = C.DOCK_CENTER
    top = C.PHONE_SIZE[2]
    async with Robot.connect() as robot:
        await robot.enable()
        await skills.park(robot)
        await hold(1.5)

        # 1 request
        text = f"/charge {phone_req}"
        cap.chat("user", text)
        phone = parse_command(text)
        cap.step(1, "Charge request", f"Telegram: \"{text}\" -> phone {phone}")
        cap.chat("bot", f"Got it: phone {phone} is next. On my way.")
        await hold(1.5)

        # 2 locate + classify
        cap.step(2, "Locate the phones", "overhead camera -> ArUco markers -> table mm")
        poses = locate_phones_aruco(await robot.camera_jpeg(C.OVERHEAD_CAMERA), table)
        seen = ", ".join(f"{k} ({C.PHONES[k].description.split(',')[0]})" for k in sorted(poses))
        p = poses[phone]
        cap.detail(f"found {seen}; {phone} at x {p.x*1000:.0f}, y {p.y*1000:.0f} mm, "
                   f"{math.degrees(p.yaw):+.0f} deg")
        log(f"located {phone}: {p}")
        await hold(2.0)
        mx, my = p.magsafe_xy()

        # 3 grab
        cap.step(3, "Grab the charger from its dock", "open, slide the fixed key in, close, lift")
        await skills.grab_adapter(robot, dx, dy, 0.0)

        # 4 attach
        cap.step(4, f"Attach to phone {phone}", "cable toward the phone's bottom; the magnet takes it")
        await skills.place_adapter(robot, mx, my, p.yaw, surface_z=top)
        await skills.park(robot)

        # 5 check
        cap.step(5, "Check the attach", "overhead ArUco: charger within 8 mm of the MagSafe spot")
        ok = await checks.adapter_on_phone_aruco(robot, table, p, lambda m: (log(m), cap.detail(m)))
        if not ok:
            cap.chat("bot", f"Phone {phone}: attach check failed, please look.")
            return 1
        cap.chat("bot", f"Phone {phone} is charging.")
        await hold(1.0)

        # 6 charge
        cap.step(6, "Charging", f"demo wait {charge_seconds:.0f} s (real: until full or a timer)")
        t_end = time.monotonic() + charge_seconds
        while (left := t_end - time.monotonic()) > 0:
            cap.detail(f"charging... {left:.0f} s left")
            await asyncio.sleep(1.0)

        # 7 peel
        cap.step(7, "Peel it off", "re-grab, tilt one edge up first, then lift")
        await skills.detach_adapter(robot, mx, my, p.yaw, surface_z=top)

        # 8 return
        cap.step(8, "Back to the dock", "place between the curbs, release, park")
        await skills.place_adapter(robot, dx, dy, 0.0)
        await skills.park(robot)

        # 9 reply
        cap.step(9, "Done", f"cycle time {time.monotonic() - log.t0:.0f} s")
        cap.chat("bot", f"Phone {phone} charged. Charger is back in the dock.")
        await hold(3.0)

    if gif:
        gif = gif.resolve()
        (WORK / "save_gif").write_text(f"{gif} {frame_step}")
        for _ in range(240):
            if gif.exists() and time.time() - gif.stat().st_mtime > 2:
                print(f"\nGIF: {gif} ({gif.stat().st_size / 1e6:.1f} MB)")
                break
            await asyncio.sleep(0.5)
    return 0


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--phone", default="B", choices=sorted(C.PHONES))
    p.add_argument("--charge-seconds", type=float, default=5.0)
    p.add_argument("--gif", type=Path, help="write the recording here (plant must run with --record)")
    p.add_argument("--frame-step", type=int, default=3,
                   help="keep every Nth 10 fps frame; 3 = about 1.5x speed at 200 ms per frame")
    a = p.parse_args()
    raise SystemExit(asyncio.run(demo(a.phone, a.charge_seconds, a.gif, a.frame_step)))


if __name__ == "__main__":
    main()
