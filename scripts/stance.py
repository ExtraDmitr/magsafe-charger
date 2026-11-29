"""Move to a fixed stance: rest (folded, off the stops) or ready (above the dock, jaws open).

    uv run python scripts/stance.py rest
    uv run python scripts/stance.py ready
    uv run python scripts/stance.py rest ready rest      # a sequence
    uv run python scripts/stance.py rest --disarm        # torque off at the end

Arms the arm if it is disabled (support it). Ctrl-C stops the arm where it is.
Works on the sim and the real station alike (charger/stance.py).
"""
from __future__ import annotations

import argparse
import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from charger import stance  # noqa: E402
from charger.station import MotionError, Robot  # noqa: E402

MOVES = {"rest": stance.rest, "ready": stance.ready}


async def main(seq: list[str], disarm: bool) -> int:
    try:
        async with Robot.connect() as robot:
            try:
                if (await robot.state()).mode.value == "disabled":
                    print("arming (support the arm) ...")
                    await robot.enable()
                for name in seq:
                    print(f"-> {name} ...")
                    r = await MOVES[name](robot)
                    tool = await robot.tool_position()
                    print(f"   at {name}: tool xyz = {tuple(round(v, 3) for v in tool)} m  ({r.detail})")
                if disarm:
                    d = await robot.arm.disable()
                    print("disarmed (torque off)." if d.completed else f"disarm failed: {d.detail}")
                return 0
            except (asyncio.CancelledError, KeyboardInterrupt):
                await robot.stop()
                print("\nstopped: holding where it is.")
                raise
            except MotionError as e:
                await robot.stop()
                print(f"failed: {e}")
                return 1
    except ConnectionError:
        print("no RUA station answered: start `rua serve ...` first")
        return 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("stances", nargs="+", choices=sorted(MOVES))
    ap.add_argument("--disarm", action="store_true")
    a = ap.parse_args()
    try:
        raise SystemExit(asyncio.run(main(a.stances, a.disarm)))
    except KeyboardInterrupt:
        raise SystemExit(130)
