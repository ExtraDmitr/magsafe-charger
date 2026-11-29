"""L0 brain: a fixed script. One charge request -> one full cycle. No LLM anywhere.

    request(phone) -> locate -> grab from dock -> place on phone -> verify -> wait
                   -> detach -> back to dock -> verify -> reply

Each step is a function call into perception/ or skills.py; this file only decides the
order and what to say. L2 replaces exactly this file with a Gemini agent that calls the
same functions as tools.
"""
from __future__ import annotations

import asyncio
import time
from dataclasses import dataclass, field

from .. import config as C, skills
from ..perception.locate import PhonePose, locate_phones_aruco
from ..perception.table import TableMap
from ..station import Robot
from . import checks


@dataclass
class RunLog:
    """One line per step: what the judges' 'reliability' question gets answered from."""
    lines: list[str] = field(default_factory=list)
    t0: float = field(default_factory=time.monotonic)
    latest = ""          # class-wide: the last step of any run, for Telegram /status

    def __call__(self, msg: str) -> None:
        line = f"[{time.monotonic() - self.t0:6.1f}s] {msg}"
        self.lines.append(line)
        RunLog.latest = msg
        print(line, flush=True)


async def locate(robot: Robot, table: TableMap, phone: str, log: RunLog) -> PhonePose:
    jpeg = await robot.camera_jpeg(C.OVERHEAD_CAMERA)
    poses = locate_phones_aruco(jpeg, table)
    if phone not in poses:
        raise RuntimeError(f"phone {phone} not visible (saw {sorted(poses)})")
    p = poses[phone]
    log(f"phone {phone} at x={p.x*1000:.0f} y={p.y*1000:.0f} mm yaw={p.yaw*57.3:.0f} deg ({p.source})")
    return p


async def charge_cycle(robot: Robot, table: TableMap, phone: str, *, charge_seconds: float,
                       reply=print, locate_fn=None, check_fn=None) -> bool:
    """locate_fn / check_fn are the L1 / L3 swap points (default: ArUco)."""
    log = RunLog()
    locate_fn = locate_fn or locate
    check_fn = check_fn or checks.adapter_on_phone_aruco
    dx, dy = C.DOCK_CENTER
    top = C.PHONE_SIZE[2]
    try:
        await robot.enable()
        await skills.park(robot)
        p = await locate_fn(robot, table, phone, log)
        mx, my = p.magsafe_xy()
        reply(f"Charging phone {phone}: on my way.")
        await skills.grab_adapter(robot, dx, dy, 0.0);              log("grabbed adapter from dock")
        await skills.place_adapter(robot, mx, my, p.yaw, surface_z=top); log("placed on phone")
        await skills.park(robot)
        ok = await check_fn(robot, table, p, log)
        reply(f"Phone {phone}: {'charging' if ok else 'attach check FAILED, please look'}.")
        if not ok:
            return False
        await asyncio.sleep(charge_seconds);                         log(f"waited {charge_seconds:.0f} s")
        await skills.detach_adapter(robot, mx, my, p.yaw, surface_z=top); log("detached")
        await skills.place_adapter(robot, dx, dy, 0.0);              log("adapter back in dock")
        await skills.park(robot)
        reply(f"Phone {phone}: done, adapter is back in the dock.")
        return True
    except Exception as e:  # stop safely, tell the owner, keep the log
        log(f"ERROR {type(e).__name__}: {e}")
        await robot.stop()
        reply(f"Phone {phone}: stopped, {e}")
        return False
