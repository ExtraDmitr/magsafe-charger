"""Teach poses by hand: torque OFF, read-only. Shows live joint angles; you type `save NAME`.

How it is composed:
    rua serve (station, arm disabled)  --StationClient.arm().state()-->  this loop (10 Hz)
        -> curses screen: one bar per joint inside its calibrated limits + gripper + tool xyz
        -> your command line: save NAME [note] | list | delete NAME | quit
        -> charger/poses.py -> calib/poses.json  (shared, used by teleop "steady" and later
           by skills, e.g. taught peel-off waypoints peel_1, peel_2, ...)

It never enables torque and never takes the lease, so it can run next to the RUA viewer
(3D model at http://127.0.0.1:8793/viewer/). Move the arm by hand while it runs.

Run with the station up:  uv run python scripts/teach_poses.py
"""
from __future__ import annotations

import argparse
import asyncio
import curses
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from hebbian_rua.client.station_client import StationClient  # noqa: E402

from charger import poses  # noqa: E402

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
HELP = "commands: save NAME [note] | list | delete NAME | quit"
LIMIT_MARGIN = 0.03          # rad: a saved pose this close to a limit gets a warning


def load_limits(work_dir: Path) -> tuple[list[float], list[float]]:
    """Calibrated joint limits from the station's own arm.json (falls back to +-pi)."""
    try:
        cfg = json.loads((work_dir / "arm.json").read_text())
        return cfg["lower_limits"], cfg["upper_limits"]
    except (OSError, KeyError, ValueError):
        return [-math.pi] * 5, [math.pi] * 5


def bar(q: float, lo: float, hi: float, width: int) -> str:
    """[-----|-----]: | = current angle inside [lo, hi]; '!' at the ends when near a limit."""
    f = (q - lo) / (hi - lo) if hi > lo else 0.5
    i = max(0, min(width - 1, int(f * width)))
    cells = ["-"] * width
    cells[i] = "|"
    edge = "!" if f < 0.05 or f > 0.95 else " "
    return f"{edge}[{''.join(cells)}]{edge}"


async def ui(stdscr, server: str | None, work_dir: Path):
    curses.curs_set(1)
    stdscr.nodelay(True)
    lo, hi = load_limits(work_dir)
    typed, msg = "", HELP
    async with StationClient(server) as station:
        name = await station.resolve_arm_name(None)
        arm = station.arm(name)
        while True:
            s = await arm.state()
            h, w = stdscr.getmaxyx()
            bw = max(10, min(50, w - 48))
            stdscr.erase()
            stdscr.addstr(0, 0, f"TEACH POSES  arm '{name}'  mode={s.mode.value}  (torque must be OFF: "
                                f"move the arm by hand)"[: w - 1], curses.A_BOLD)
            for i, (n, q) in enumerate(zip(NAMES, s.measured_joints)):
                line = f"{n:14} {q:+7.3f} rad {math.degrees(q):+7.1f} deg  {bar(q, lo[i], hi[i], bw)}"
                stdscr.addstr(2 + i, 0, line[: w - 1])
            g = s.gripper_opening
            stdscr.addstr(7, 0, f"{'gripper':14} {('%.2f' % g) if g is not None else '-':>7} (0 closed .. 1 open)")
            t = s.tool.position if s.tool else None
            stdscr.addstr(8, 0, f"{'tool xyz (m)':14} " + (" ".join(f"{v:+.3f}" for v in t) if t else "-"))
            saved = poses.load()
            stdscr.addstr(10, 0, f"saved ({len(saved)}): {', '.join(saved) or '-'}"[: w - 1])
            stdscr.addstr(h - 3, 0, msg[: w - 1])
            stdscr.addstr(h - 1, 0, ("> " + typed)[: w - 1])
            stdscr.refresh()

            # read keys without blocking the 10 Hz refresh
            while (ch := stdscr.getch()) != -1:
                if ch in (curses.KEY_ENTER, 10, 13):
                    cmd, typed = typed.strip(), ""
                    parts = cmd.split(maxsplit=2)
                    if not parts:
                        continue
                    if parts[0] in ("quit", "q", "exit"):
                        return
                    if parts[0] == "save" and len(parts) >= 2:
                        p = poses.Pose(joints=[round(q, 5) for q in s.measured_joints],
                                       gripper=None if g is None else round(g, 4),
                                       tool_xyz=None if t is None else [round(v, 4) for v in t],
                                       note=parts[2] if len(parts) > 2 else "")
                        poses.save(parts[1], p)
                        tight = [NAMES[i] for i, q in enumerate(p.joints)
                                 if q > hi[i] - LIMIT_MARGIN or q < lo[i] + LIMIT_MARGIN]
                        msg = f"saved '{parts[1]}' -> {poses.FILE.relative_to(ROOT)}" + (
                            f"  WARNING at a limit: {', '.join(tight)} (re-teach a few deg inside, "
                            "or moves/arming there will fail)" if tight else "")
                    elif parts[0] == "delete" and len(parts) >= 2:
                        msg = f"deleted '{parts[1]}'" if poses.delete(parts[1]) else f"no pose '{parts[1]}'"
                    elif parts[0] == "list":
                        msg = " | ".join(f"{k}: {[round(q, 2) for q in v.joints]}" for k, v in saved.items()) or "none"
                    else:
                        msg = HELP
                elif ch in (curses.KEY_BACKSPACE, 127, 8):
                    typed = typed[:-1]
                elif 32 <= ch < 127:
                    typed += chr(ch)
            await asyncio.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--server", default=None, help="station URL (default HEBBIAN_STATION_URL or :8792)")
    ap.add_argument("--work-directory", type=Path, default=Path("/tmp/rua-real"),
                    help="the station's --work-directory (for the joint limits in arm.json)")
    a = ap.parse_args()
    try:
        curses.wrapper(lambda scr: asyncio.run(ui(scr, a.server, a.work_directory)))
    except KeyboardInterrupt:
        pass
    except ConnectionError:
        raise SystemExit("no RUA station answered: start `rua serve ...` first (it reads the arm "
                         "through the station), then run this again")
    print(f"poses in {poses.FILE}: {', '.join(poses.load()) or 'none'}")


if __name__ == "__main__":
    main()
