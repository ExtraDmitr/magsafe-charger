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

from dotenv import load_dotenv

load_dotenv(Path(__file__).resolve().parent.parent / ".env")  # keys live in .env (git-ignored)

from . import config as C  # noqa: E402  (config reads env vars, so load .env first)
from . import phone_status  # noqa: E402
from .brain import l0_state_machine as l0  # noqa: E402
from .perception.table import TableMap
from .requests import Request, Telegram, keyboard_source
from .station import LeaseHeldElsewhere, Robot

ROOT = Path(__file__).resolve().parent.parent


async def serve(level: int, once: str | None, charge_seconds: float, telegram: bool) -> int:
    table = TableMap.load(ROOT / "calib" / C.TABLE_MAP_FILE)   # from tests/test_04_perception.py
    queue: asyncio.Queue[Request] = asyncio.Queue()
    now = {"robot": None, "task": None, "phone": None, "action": None}   # what /status and /stop see

    async def stop_now():
        """Telegram /stop: cancel our running job (so no next move is sent), then stop the arm
        without needing the lease, so it also stops teleop or the viewer."""
        if now["task"] and not now["task"].done():
            now["task"].cancel()
        try:
            await Robot.stop_without_lease()
        except Exception as e:
            print(f"[stop] {type(e).__name__}: {e}")

    def status() -> str:
        doing = (f"/{now['action']}{' ' + now['phone'] if now['phone'] else ''}: {l0.RunLog.latest}"
                 if now["task"] else "idle")
        return f"{doing}\nqueue: {queue.qsize()} waiting\nphones: {phone_status.summary()}"

    bot = None
    if once:
        await queue.put(Request(once, print))
    elif telegram:
        bot = Telegram(on_stop=stop_now, status=status)
        asyncio.create_task(bot.source(queue))
    else:
        asyncio.create_task(keyboard_source(queue))

    def on_phone_event(phone, event, s):
        if bot and event != "battery":
            bot.notify(f"Phone {phone}: {event.replace('_', ' ')}"
                       f"{f' ({s.battery}%)' if s.battery is not None else ''}")
    asyncio.create_task(phone_status.serve(on_phone_event))

    locate_fn = check_fn = None
    if level >= 1:
        from .brain import gemini
        locate_fn = gemini.locate_with_gemini
    if level >= 3:
        from .brain import gemini
        check_fn = gemini.check_attached
    if C.CHECK_SOURCE == "phone":       # the phone's own "charging" event replaces the camera
        check_fn = phone_status.check_phone_ack
    print(f"level {level}, check={C.CHECK_SOURCE}, model={C.GEMINI_MODEL if level else '-'}")
    async def job(req: Request) -> bool:
        """One request = connect + take the lease, run it, give the lease back. Holding the
        lease only per job lets teleop / the RUA viewer drive the arm between jobs."""
        try:
            async with Robot.connect() as robot:
                if req.action != "charge":     # a manual command: one skill, see brain/manual.py
                    from .brain import manual
                    return await manual.run(robot, table, req.action, req.phone, reply=req.reply,
                                            photo=req.photo, log=l0.RunLog(), arg=req.arg)
                if level >= 2:
                    from .brain import gemini
                    return await gemini.agent_cycle(robot, table, req.phone, charge_seconds=charge_seconds,
                                                    reply=req.reply, check_fn=check_fn)
                return await l0.charge_cycle(robot, table, req.phone, charge_seconds=charge_seconds,
                                             reply=req.reply, locate_fn=locate_fn, check_fn=check_fn)
        except ConnectionError:
            req.reply("The RUA station is not running, so I can't reach the arm. Start `rua serve` and retry.")
        except LeaseHeldElsewhere as e:
            req.reply(f"The arm is busy: someone else holds it ({e}). Retry when they're done.")
        return False

    while True:
        req = await queue.get()
        now["task"], now["phone"], now["action"] = asyncio.create_task(job(req)), req.phone, req.action
        try:
            ok = await now["task"]
        except asyncio.CancelledError:
            if not now["task"].cancelled():
                raise                  # we ourselves are being cancelled (Ctrl-C)
            ok = False
            req.reply(f"/{req.action}{' ' + req.phone if req.phone else ''} stopped by /stop. "
                      "The arm is holding where it is.")
        finally:
            now["task"] = now["phone"] = now["action"] = None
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
