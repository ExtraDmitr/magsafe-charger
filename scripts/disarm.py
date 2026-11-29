"""Disarm the arm (torque off) through the station. THE ARM DROPS: support it first.

    uv run python scripts/disarm.py          # asks you to press Enter first
    uv run python scripts/disarm.py --yes    # no prompt

Uses the station's own disable (no lease needed), so it works whoever is driving.
"""
from __future__ import annotations

import argparse
import asyncio
import sys

from hebbian_rua.client.station_client import StationClient


async def main(yes: bool) -> int:
    try:
        async with StationClient() as st:
            arm = st.arm(await st.resolve_arm_name(None))
            s = await arm.state()
            if s.mode.value == "disabled":
                print("already disarmed (torque off).")
                return 0
            if not yes:
                input("Support the arm with your hand, then press Enter to disarm (Ctrl-C to cancel) ... ")
            await arm.stop()
            r = await arm.disable(expected_revision=(await arm.state()).revision)
            print("DISARMED: torque off." if r.completed else f"disarm failed: {r.outcome} {r.detail}")
            return 0 if r.completed else 1
    except ConnectionError:
        print("no RUA station answered")
        return 1


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--yes", action="store_true")
    try:
        sys.exit(asyncio.run(main(ap.parse_args().yes)))
    except KeyboardInterrupt:
        sys.exit("\ncancelled: nothing changed")
