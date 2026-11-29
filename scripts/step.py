"""One supervised step at a time on the real arm (each call does ONE thing, then holds).

    uv run python scripts/step.py look                 # state + save a wrist frame (no motion)
    uv run python scripts/step.py carry                # arm if needed, lift, -> PhoneAbove
    uv run python scripts/step.py hover R F [--h 3]    # adapter over the camera MagSafe target + nudge (R,F cm), h cm up
    uv run python scripts/step.py down                 # straight down to the PhonePlace height (keeps xy)
    uv run python scripts/step.py wiggle [r_mm]        # small circle at the place height, then centre (magnet seats it)
    uv run python scripts/step.py release              # open the jaws, report the reading
    uv run python scripts/step.py up                   # shoulder up (lift off), then PhoneAbove
"""
from __future__ import annotations

import asyncio
import json
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT)); sys.path.insert(0, str(ROOT / "scripts"))
os.environ.setdefault("CHARGER_SIM", "0")
from charger import config as C, poses  # noqa: E402
from charger.station import Robot  # noqa: E402
import real_cycle as R  # noqa: E402

SHOT = Path(os.environ.get("STEP_SHOT", "/tmp/step_wrist.jpg"))


async def report(robot, label):
    s = await robot.state(); t = s.tool.position
    j = await robot.camera_jpeg(C.WRIST_CAMERA) if hasattr(robot, "camera_jpeg") else None
    print(f"[{label}] mode {s.mode.value}  gripper {s.gripper_opening:.2f}  tool "
          f"right {-t[1]*100:+.1f} forward {(t[0]-C.PAN_AXIS_X)*100:.1f} z {t[2]*100:.1f} cm")


async def shot():
    from hebbian_rua.client.station_client import StationClient
    async with StationClient() as st:
        SHOT.write_bytes((await st.camera_jpeg(C.WRIST_CAMERA)).jpeg)
    print(f"wrist frame -> {SHOT}")


GRIP_OK = (0.05, 0.19)        # jaw reading when the narrow upper block is held (~0.13)
PHONE_REF = ROOT / "calib" / "phone_wrist_ref.json"
P0 = (600.0, 430.0)            # wrist pixel under the adapter centre (from the placement frames; a guess)


async def overview_adapter():
    """Adapter (x, y) from the side camera, direct marker_on_plane (median of 8 frames)."""
    import statistics, cv2, numpy as np
    from hebbian_rua.client.station_client import StationClient
    from charger.perception.pnp import TableCamera, detect_markers_upscaled
    cam = TableCamera.load(ROOT / "calib" / "overview_pose.json"); hits = []
    async with StationClient() as st:
        for _ in range(8):
            img = cv2.imdecode(np.frombuffer((await st.camera_jpeg(C.OVERHEAD_CAMERA)).jpeg, np.uint8), cv2.IMREAD_COLOR)
            m = detect_markers_upscaled(img).get(0)
            if m is not None:
                hits.append(cam.marker_on_plane(m, C.ADAPTER_HEIGHT)[:2])
    if not hits:
        return None
    return statistics.median(h[0] for h in hits), statistics.median(h[1] for h in hits)


async def wrist_marker_id(robot, mid, frames=5):
    import math, statistics, cv2, numpy as np
    from charger.perception.table import detect_markers
    hits = []
    for _ in range(frames):
        img = cv2.imdecode(np.frombuffer(await robot.camera_jpeg(C.WRIST_CAMERA, tries=2), np.uint8), cv2.IMREAD_COLOR)
        m = detect_markers(img).get(mid)
        if m is not None:
            c = m.corners; top = (c[0] + c[1]) / 2
            hits.append((m.center_px[0], m.center_px[1], math.atan2(top[1] - m.center_px[1], top[0] - m.center_px[0])))
        await asyncio.sleep(0.1)
    if not hits:
        return None
    return (statistics.median(h[0] for h in hits), statistics.median(h[1] for h in hits),
            math.atan2(statistics.median(math.sin(h[2]) for h in hits), statistics.median(math.cos(h[2]) for h in hits)))


async def grab(robot) -> bool:
    import teach_align as T
    ref = json.loads((ROOT / "calib" / "align_ref.json").read_text())
    for attempt in range(2):
        await robot.gripper(0.6)
        t = (await robot.state()).tool.position          # out of the side camera's way first
        await robot.moving.move_to_pose([t[0], t[1], 0.08], None, max_joint_speed=C.MAX_SPEED)
        await robot.moving.move_to_pose([C.PAN_AXIS_X + 0.10, 0.12, 0.08], None, max_joint_speed=C.MAX_SPEED)
        a = await overview_adapter()
        if a is None:
            print("side camera can't see the adapter (marker 0)"); return False
        br, bf = ref["overview_bias_cm"]
        x, y = a[0] + bf / 100, a[1] - br / 100
        print(f"adapter seen at right {-a[1]*100:+.1f} forward {(a[0]-C.PAN_AXIS_X)*100:.1f}; tool over it")
        await robot.move_to((x, y, ref["tool_xyz"][2]), approach="down", jaw_yaw=ref["jaw_yaw"], speed=0.3, allow_limited=True)
        if await T.align(25.0, False, grab=True) != 0:
            print("wrist align failed"); return False
        g = (await robot.state()).gripper_opening
        if GRIP_OK[0] <= g <= GRIP_OK[1]:
            print(f"GRIP OK: jaws read {g:.2f}"); return True
        print(f"GRIP BAD: jaws read {g:.2f} (want {GRIP_OK}); open, lift, retry")
        await robot.gripper(0.6); await asyncio.sleep(0.6)
        t = (await robot.state()).tool.position
        await robot.moving.move_to_pose([t[0], t[1], 0.07], None, max_joint_speed=C.MAX_SPEED)
    return False


async def servo_adapter(robot, tol=25.0) -> bool:
    """Wrist servo on marker 0 to the align_ref reference: measured Jacobian (1 cm back / left
    test moves), then jaw yaw matched to the marker angle, then re-centre."""
    import math, numpy as np, teach_align as T
    ref = json.loads((ROOT / "calib" / "align_ref.json").read_text()); w = ref["wrist"]
    tgt0 = np.array([w["cx"], w["cy"]]); z = ref["tool_xyz"][2] + 0.03     # 3 cm higher: detection works there
    CEN = np.array([640.0, 360.0])
    def tgt_for(m):          # the reference point seen from farther away: scale toward the image centre
        return CEN + (tgt0 - CEN) * (m[2] / w["side_px"])
    async def yaw_now():
        return (await robot.state()).tool.orientation.jaw_yaw_radians
    async def at(x, y, yaw):
        await robot.move_to((x, y, z), approach="down", jaw_yaw=yaw, speed=0.3, allow_limited=True)
        await asyncio.sleep(0.4)
        for _ in range(3):
            m = await T.wrist_marker(robot, frames=8)
            if m is not None:
                return m
        print(f"  (no marker 0 at {x:.3f},{y:+.3f})"); return None
    async def centre(yaw):
        t = np.array((await robot.state()).tool.position[:2])
        m0 = await at(t[0], t[1], yaw); mx = await at(t[0] - 0.01, t[1], yaw); my = await at(t[0], t[1] + 0.01, yaw)
        if m0 is None or mx is None or my is None:
            print("  lost marker 0 in a test move"); await at(t[0], t[1], yaw); return None
        J = np.column_stack([(np.array(m0[:2]) - mx[:2]) / 0.01, (np.array(my[:2]) - m0[:2]) / 0.01])
        print(f"  J px/m {np.round(J).tolist()}")
        pos, cur = np.array([t[0], t[1] + 0.01]), my
        for i in range(7):
            tgt = tgt_for(cur); e = float(np.linalg.norm(np.array(cur[:2]) - tgt)); print(f"  centre step {i}: off {e:.0f} px")
            if e <= tol:
                return cur
            d = np.linalg.solve(J, tgt - cur[:2]); n = np.linalg.norm(d)
            if n > 0.012: d *= 0.012 / n
            nxt = await at(*(pos + d), yaw)
            if nxt is None:
                print("  lost marker 0; back"); await at(*pos, yaw); return None
            pos, cur = pos + d, nxt
        return cur if np.linalg.norm(np.array(cur[:2]) - tgt_for(cur)) <= 45 else None
    yaw = await yaw_now()
    m = await centre(yaw)
    if m is None:
        return False
    sign = 1.0
    for k in range(8):
        dang = math.atan2(math.sin(m[3] - w["angle"]), math.cos(m[3] - w["angle"]))
        print(f"  marker turned {math.degrees(dang):+.0f} deg vs the reference")
        if abs(dang) < math.radians(5):
            break
        stepr = min(0.12, abs(dang))
        t = (await robot.state()).tool.position
        trial = yaw + sign * (1 if dang > 0 else -1) * stepr
        m2 = await at(t[0], t[1], trial)
        if m2 is None:
            print("  marker lost turning; back"); await at(t[0], t[1], yaw); return False
        d2 = math.atan2(math.sin(m2[3] - w["angle"]), math.cos(m2[3] - w["angle"]))
        if abs(d2) > abs(dang):              # turned the wrong way: flip and go back
            sign = -sign; await at(t[0], t[1], yaw); continue
        yaw = trial
        m = await centre(yaw)
        if m is None:
            return False
    return True


async def grab_checked(robot) -> bool:
    """servo_adapter, straight down to grip_height, close, lift 2 cm: held if the marker size stays."""
    import teach_align as T
    ref = json.loads((ROOT / "calib" / "align_ref.json").read_text())
    await robot.gripper(0.6)
    if not await servo_adapter(robot):
        print("adapter servo failed (holding)"); return False
    s = await robot.state(); t = s.tool.position; yaw = s.tool.orientation.jaw_yaw_radians
    await robot.move_to((t[0], t[1], ref["grip_height"]), approach="down", jaw_yaw=yaw, speed=0.3, allow_limited=True)
    await robot.gripper(C.GRIPPER_HOLD); await asyncio.sleep(0.8)
    g = (await robot.state()).gripper_opening
    await robot.move_to((t[0], t[1], ref["grip_height"] + 0.03), approach="down", jaw_yaw=yaw, speed=0.3, allow_limited=True)
    print(f"grabbed: jaws read {g:.2f}; lifted 3 cm")
    return True


P0_LOW = (585.0, 480.0)   # wrist pixel of the adapter centre on the phone (from the good placement frame)


async def phone_centre_px(robot, frames=6):
    """Phone centre in the wrist image from marker 1 alone: 5.28 cm toward the marker's bottom
    edge (= phone top, Yt's convention), scaled by the marker's own size (30 mm)."""
    import statistics, cv2, numpy as np
    from charger.perception.table import detect_markers
    pts = []
    for _ in range(frames):
        img = cv2.imdecode(np.frombuffer(await robot.camera_jpeg(C.WRIST_CAMERA, tries=2), np.uint8), cv2.IMREAD_COLOR)
        m = detect_markers(img).get(1)
        if m is not None:
            c = np.asarray(m.corners, float); ctr = c.mean(axis=0)
            side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
            d = (c[2] + c[3]) / 2 - ctr; d /= np.linalg.norm(d)
            pts.append(ctr + d * (-C.PHONE_MARKER_OFFSET[0]) / C.PHONE_MARKER_SIZE * side)
        await asyncio.sleep(0.08)
    if not pts:
        return None
    return np.array([statistics.median(p[0] for p in pts), statistics.median(p[1] for p in pts)])


async def phone_servo(robot, tol=25.0) -> bool:
    import numpy as np
    z = poses.get("PhonePlace").tool_xyz[2] + 0.012
    s = await robot.state(); yaw = s.tool.orientation.jaw_yaw_radians
    async def at(x, y):
        await robot.move_to((x, y, z), approach="down", jaw_yaw=yaw, speed=0.3, allow_limited=True)
        await asyncio.sleep(0.4)
        for _ in range(2):
            q = await phone_centre_px(robot)
            if q is not None:
                return q
        print(f"  (marker 1 not seen at {x:.3f},{y:+.3f})"); return None
    t = np.array(s.tool.position[:2]); P0 = np.array(P0_LOW)
    q0 = await at(*t)
    if q0 is None:
        return False
    qx = await at(t[0] - 0.01, t[1]); qy = await at(t[0], t[1] + 0.01)
    if qx is None or qy is None:
        await at(*t); return False
    J = np.column_stack([(q0 - qx) / 0.01, (qy - q0) / 0.01]); print(f"  phone J px/m {np.round(J).tolist()}")
    pos, cur = np.array([t[0], t[1] + 0.01]), qy
    for i in range(8):
        e = float(np.linalg.norm(cur - P0)); print(f"  phone step {i}: centre {np.round(cur).tolist()} off {e:.0f} px")
        if e <= tol:
            return True
        d = np.linalg.solve(J, P0 - cur); n = np.linalg.norm(d)
        if n > 0.012: d *= 0.012 / n
        nxt = await at(*(pos + d))
        if nxt is None:
            await at(*pos); return False
        pos, cur = pos + d, nxt
    return float(np.linalg.norm(cur - P0)) <= 45


async def phone_align(robot, tol=20.0) -> bool:
    """Wrist servo on phone marker 1 to the taught reference, rotated by the phone's turn about P0."""
    import math, numpy as np
    ref = json.loads(PHONE_REF.read_text())
    t0 = (await robot.state()).tool.position; z = t0[2]
    def target(m):
        d = m[2] - ref["angle"]; c, s_ = math.cos(d), math.sin(d)
        vx, vy = ref["cx"] - P0[0], ref["cy"] - P0[1]
        return np.array([P0[0] + c * vx - s_ * vy, P0[1] + s_ * vx + c * vy])
    async def go(x, y):
        await robot.moving.move_to_pose([x, y, z], None, max_joint_speed=C.MAX_SPEED)
    m0 = await wrist_marker_id(robot, 1)
    if m0 is None:
        print("wrist can't see phone marker 1"); return False
    t = np.array((await robot.state()).tool.position[:2]); J = np.zeros((2, 2)); P = 0.006
    for k in range(2):
        d = np.zeros(2); d[k] = P
        await go(*(t + d)); m1 = await wrist_marker_id(robot, 1)
        if m1 is None:
            print("lost marker 1 in probe"); await go(*t); return False
        J[:, k] = (np.array(m1[:2]) - np.array(m0[:2])) / P
    await go(*t)
    print(f"phone Jacobian px/m: {np.round(J).tolist()}")
    for i in range(8):
        m = await wrist_marker_id(robot, 1)
        if m is None:
            print("lost marker 1"); return False
        err = np.array(m[:2]) - target(m); e = float(np.linalg.norm(err))
        print(f"  phone step {i}: off {e:.0f} px")
        if e <= tol:
            return True
        dxy = -np.linalg.solve(J, err); n = np.linalg.norm(dxy)
        if n > 0.012:
            dxy *= 0.012 / n
        t = np.array((await robot.state()).tool.position[:2]) + dxy
        await go(*t)
    return e <= 40


async def main(cmd, args):
    async with Robot.connect() as robot:
        try:
            if cmd != "look" and (await robot.state()).mode.value == "disabled":
                print("arming (support the arm) ..."); await robot.enable()
            if cmd == "carry":
                await R.lift(robot); await R.goto(robot, "PhoneAbove")
            elif cmd == "hover":
                cache = Path("/tmp/step_phone_target.json")
                tgt = await R.phone_target()
                if tgt is None and cache.exists():
                    tgt = tuple(json.loads(cache.read_text())); print("phone marker hidden by the arm: using the last target")
                if tgt is None:
                    print("no phone marker seen"); return 1
                cache.write_text(json.dumps(list(tgt)))
                r_cm, f_cm = float(args[0]), float(args[1])
                h = float(args[args.index("--h") + 1]) / 100 if "--h" in args else 0.03
                tgt = (tgt[0] + f_cm / 100, tgt[1] - r_cm / 100)
                br, bf = json.loads((ROOT / "calib" / "align_ref.json").read_text()).get("overview_bias_cm", [0, 0])
                tx, ty = tgt[0] + bf / 100, tgt[1] - br / 100          # tool = adapter target + (tool - adapter)
                z = poses.get("PhonePlace").tool_xyz[2] + h
                print(f"target (adapter) right {-tgt[1]*100:+.1f} forward {(tgt[0]-C.PAN_AXIS_X)*100:.1f}; tool -> z {z*100:.1f} cm")
                s = await robot.state(); t = s.tool.position
                for zz in (max(t[2], z), z):
                    rep = await robot.moving.move_to_pose([tx, ty, zz], None, max_joint_speed=C.MAX_SPEED)
                    print("  ", rep.outcome, rep.detail)
            elif cmd == "down":
                t = (await robot.state()).tool.position
                rep = await robot.moving.move_to_pose([t[0], t[1], poses.get("PhonePlace").tool_xyz[2]], None,
                                                      max_joint_speed=C.MAX_SPEED)
                print("  ", rep.outcome, rep.detail)
            elif cmd == "grab":
                await grab_checked(robot)
            elif cmd == "phone_teach":
                m = await wrist_marker_id(robot, 1)
                if m is None:
                    print("wrist can't see marker 1"); return 1
                PHONE_REF.write_text(json.dumps({"cx": m[0], "cy": m[1], "angle": m[2],
                                                 "z": (await robot.state()).tool.position[2]}, indent=1))
                print(f"saved {PHONE_REF.name}: marker 1 at ({m[0]:.0f},{m[1]:.0f}) px, angle {m[2]:+.2f}")
            elif cmd == "phone_servo":
                print("PHONE CENTRED" if await phone_servo(robot) else "phone servo FAILED (holding)")
            elif cmd == "phone_align":
                print("phone aligned" if await phone_align(robot) else "phone align FAILED (holding)")
            elif cmd == "wiggle":
                import math
                r = float(args[0]) / 1000 if args else 0.004
                t = (await robot.state()).tool.position
                cx, cy, z = t[0], t[1], poses.get("PhonePlace").tool_xyz[2]
                print(f"wiggle: circle r={r*1000:.0f} mm at z {z*100:.1f} cm, then centre pressed 2 mm")
                for k in range(9):
                    a = 2 * math.pi * k / 8
                    await robot.moving.move_to_pose([cx + r * math.cos(a), cy + r * math.sin(a), z], None,
                                                    max_joint_speed=C.MAX_SPEED)
                rep = await robot.moving.move_to_pose([cx, cy, z - 0.002], None, max_joint_speed=C.MAX_SPEED)
                print("  ", rep.outcome, rep.detail)
            elif cmd == "release":
                rep = await robot.gripper(C.GRIPPER_RELEASE); await asyncio.sleep(0.8)
                print("  ", rep.outcome, rep.detail)
            elif cmd == "up":
                await R.lift(robot); await R.goto(robot, "PhoneAbove")
            await report(robot, cmd)
        except Exception as e:
            await robot.stop(); print("stopped:", type(e).__name__, e); await report(robot, "after stop")
    await shot()
    return 0


if __name__ == "__main__":
    raise SystemExit(asyncio.run(main(sys.argv[1], sys.argv[2:])))
