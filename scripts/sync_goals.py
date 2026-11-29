"""Fix "Moved during enable": set every servo's Goal_Position = Present_Position (torque off).

Why: a Feetech STS3215 keeps its last Goal_Position while torque is off. Move the arm by hand
afterwards and the goal is stale; at torque-on the servo jumps to it. On our arm the shoulder
goal was 69 steps (6.1 deg) off, exactly the kick RUA saw, so the enable was refused.

Run with the STATION STOPPED (it needs the serial port), arm resting, then start the station
and arm WITHOUT moving the arm in between (moving it by hand makes the goal stale again).

    uv run python scripts/sync_goals.py            # show, then write goal = present
    uv run python scripts/sync_goals.py --dry-run  # show only

Writes RAM only (address 42), never EEPROM; refuses if any servo has torque on.
"""
from __future__ import annotations

import argparse
import glob
import sys
import time

import serial  # pyserial: run with `uv run --with pyserial ...` if it is missing

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
GOAL, PRESENT, TORQUE = 42, 56, 40


def packet(mid, inst, params):
    body = [mid, len(params) + 2, inst, *params]
    return bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF])


def main():
    sys.exit("DISABLED 2026-11-29 14:0x: writing Goal_Position turns torque ON on these servos, and on our "
             "arm (joints at the edge of their range) shoulder + elbow then drove the arm into the table. "
             "Do not use. To clear stale goals, power-cycle the arm's 12 V supply with the arm resting.")
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default=None, help="default: the first /dev/cu.usbmodem*")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    port = a.port or next(iter(sorted(glob.glob("/dev/cu.usbmodem*"))), None)
    if not port:
        sys.exit("no /dev/cu.usbmodem* port: is the arm's USB plugged in?")
    try:
        s = serial.Serial(port, 1_000_000, timeout=0.05)
    except serial.SerialException as e:
        sys.exit(f"can't open {port} ({e}). Stop the station first (it holds the port).")

    def read(mid, addr, n):
        s.reset_input_buffer(); s.write(packet(mid, 0x02, [addr, n])); time.sleep(0.01)
        r = s.read(6 + n)
        if len(r) != 6 + n:
            sys.exit(f"servo {mid} did not answer")
        return r[5:5 + n]

    def write_u16(mid, addr, value):
        s.reset_input_buffer(); s.write(packet(mid, 0x03, [addr, value & 0xFF, value >> 8])); time.sleep(0.01)
        s.read(6)

    rows = []
    for mid, name in enumerate(NAMES, 1):
        if read(mid, TORQUE, 1)[0]:
            sys.exit(f"{name} has torque ON: disarm first (this tool only runs with torque off)")
        pres, goal = (lambda b: b[0] | b[1] << 8)(read(mid, PRESENT, 2)), (lambda b: b[0] | b[1] << 8)(read(mid, GOAL, 2))
        rows.append((mid, name, pres, goal))
        print(f"{name:14} present {pres:4}  goal {goal:4}  off by {goal - pres:+4} steps ({(goal - pres) * 360 / 4096:+.1f} deg)")
    if a.dry_run:
        return
    for mid, name, pres, goal in rows:
        write_u16(mid, GOAL, pres)
    bad = [name for mid, name, pres, _ in rows
           if abs(((b := read(mid, GOAL, 2))[0] | b[1] << 8) - pres) > 1]
    s.close()
    if bad:
        sys.exit(f"goal write did not stick on: {', '.join(bad)}")
    print("goal = present on all 6 servos. Now start the station and arm WITHOUT moving the arm.")


if __name__ == "__main__":
    main()
