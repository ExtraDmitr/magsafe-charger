"""Entry point: take requests, run one charge cycle per request, at the chosen ladder level.

    python -m charger.run --level 0 --once A --charge-seconds 5     # one cycle, no inputs
    python -m charger.run --level 0                                 # keyboard requests
    python -m charger.run --level 1 --telegram                      # Telegram + Gemini sees

Levels (each swaps one block for Gemini, everything else unchanged):
    0  ArUco locate, fixed script, ArUco check
    1  Gemini locates the phone from the overhead image (ArUco logged alongside)
    2  Gemini agent decides the steps, calling our skills as tools
    3  + Gemini checks the attach from the wrist camera
Sim vs real: same command. The station decides (simulator profile or the real arm);
set CHARGER_SIM=0 on the real arm so camera names switch.
"""
from __future__ import annotations

import argparse
import asyncio
from pathlib import Path

from . import config as C
from .brain import l0_state_machine as l0
from .perception.table import TableMap
from .requests import Request, Telegram, keyboard_source
from .station import Robot

ROOT = Path(__file__).resolve().parent.parent


async def serve(level: int, once: str | None, charge_seconds: float, telegram: bool) -> int:
    table = TableMap.load(ROOT / "calib" / C.TABLE_MAP_FILE)   # from tests/test_04_perception.py
    queue: asyncio.Queue[Request] = asyncio.Queue()
    if once:
        await queue.put(Request(once, print))
    elif telegram:
        asyncio.create_task(Telegram().source(queue))
    else:
        asyncio.create_task(keyboard_source(queue))

    locate_fn = check_fn = None
    if level >= 1:
        from .brain import gemini
        locate_fn = gemini.locate_with_gemini
    if level >= 3:
        from .brain import gemini
        check_fn = gemini.check_attached
    async with Robot.connect() as robot:
        while True:
            req = await queue.get()
            if level >= 2:
                from .brain import gemini
                ok = await gemini.agent_cycle(robot, table, req.phone, charge_seconds=charge_seconds,
                                              reply=req.reply, check_fn=check_fn)
            else:
                ok = await l0.charge_cycle(robot, table, req.phone, charge_seconds=charge_seconds,
                                           reply=req.reply, locate_fn=locate_fn, check_fn=check_fn)
            if once:
                return 0 if ok else 1


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--level", type=int, default=0, choices=[0, 1, 2, 3])
    p.add_argument("--once", help="run one cycle for this phone and exit")
    p.add_argument("--charge-seconds", type=float, default=20.0)
    p.add_argument("--telegram", action="store_true")
    a = p.parse_args()
    raise SystemExit(asyncio.run(serve(a.level, a.once, a.charge_seconds, a.telegram)))


if __name__ == "__main__":
    main()
