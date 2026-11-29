"""Dead-man gamepad teleop for the SO-101 through RUA (macOS/Linux, any SDL gamepad).

Control loop ported from ChargeShift's Orin script (~/charge_shift_teleop/xbox_teleop.py,
RUA 0.1.7, Linux evdev + Xbox pad). Here the pad is read with pygame's SDL layout, so an
8BitDo Pro 3 on a Mac works. Same RUA calls, checked against RUA 0.1.11.

How it is composed:
    gamepad --pygame--> Pad (axes/buttons, pumped each tick)
        -> teleop_session: integrate sticks into a target (x, y, z, jaw yaw, gripper)
        -> arm.preview_pose(target)       RUA IK + limits; unreachable -> skip this tick
        -> lease.send(StreamJoints) once, then lease.update_stream_goal(...) at ~12 Hz
        -> rua serve -> arm.  If goals stop arriving, RUA's stream watchdog stops the arm.

Start / quit (automatic)
  start                3 s countdown (support the arm; B aborts) -> ARM -> RestPos -> 2 s -> SteadyPos
  Ctrl-C or Home       go to RestPos (B cancels) -> DISARM there -> quit.  Ctrl-C twice = quit now.

Controls
  D-pad DOWN, hold 2 s ARM / DISARM: torque on if disabled, torque off if enabled.
                       Only while LB is released. DISARM DROPS THE ARM: support it first.
  LB (hold)            dead-man. Release = stop the stream and hold.
  B                    stop now (any time)
  left stick           tool x (up = forward) / y (left = +y)
  right stick          up/down = tool z, left/right = jaw yaw
  RT / LT              open / close gripper
  D-pad up             go slowly to the taught 'steady' pose (also automatic right after ARM)
  D-pad left/right     speed down / up: 25% / 50% / 100%
  Y                    print + log the tool pose and joints (for measuring DOCK_CENTER etc.)

Arm it resting folded on the table, hands off (RUA aborts the enable if a joint moves >0.05
rad while torque comes on). Teach 'SteadyPos' first: scripts/teach_poses.py, `save SteadyPos`.

Run with the station up:  uv run --with pygame python -u scripts/teleop_gamepad.py
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import signal
import time
import uuid
from pathlib import Path

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")  # read pad while the terminal has focus
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
os.environ.setdefault("SDL_NO_SIGNAL_HANDLERS", "1")  # else SDL swallows Ctrl-C / SIGTERM
import pygame  # noqa: E402
from pygame._sdl2 import controller as sdl  # noqa: E402

from hebbian_rua.client.contract.station_api import (  # noqa: E402
    ApproachDirection, ArmMode, CommandAccepted, GraspOrientation, LeaseHolder,
    OnInterruption, PoseProjection, ProjectedPoseOutcome, StationStreamJointsCommand,
)
from hebbian_rua.client.station_client import StationClient  # noqa: E402

import sys  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from charger import config as C, poses  # noqa: E402  (taught poses: scripts/teach_poses.py)

STEADY = "SteadyPos"         # pose to go to right after arming (teach_poses.py: save SteadyPos)
REST = "RestPos"             # folded on the table: start here, and come back here on quit
START_COUNTDOWN_S = 3.0      # "support the arm" warning before the automatic ARM at start
REST_PAUSE_S = 2.0           # pause at rest before going to steady
WORK_DIR = Path("/tmp/rua-real")   # the station's --work-directory (arm.json has the limits)
STEADY_SPEED = min(0.3, C.MAX_SPEED)   # rad/s, slow on purpose: someone is holding the arm

TRANSLATION_MPS = 0.035      # tool speed at 100% (m/s)   - ChargeShift's values
YAW_RADPS = 0.7
GRIPPER_PER_S = 0.65
JOINT_SPEED_RADPS = min(0.45, C.MAX_SPEED)   # capped by CHARGER_MAX_SPEED (default 0.3)
LOOP_HZ = 12.0
SPEED_LEVELS = (0.25, 0.5, 1.0)
DEADZONE = 0.12
STALE_S = 0.35               # refuse to move on older arm feedback
POSE_LOG = Path(__file__).resolve().parents[3] / "data" / "magsafe_charger" / "teleop_poses.log"

P = pygame
B = dict(deadman=P.CONTROLLER_BUTTON_LEFTSHOULDER, start=P.CONTROLLER_BUTTON_START,
         a=P.CONTROLLER_BUTTON_A, stop=P.CONTROLLER_BUTTON_B, pose=P.CONTROLLER_BUTTON_Y,
         quit=P.CONTROLLER_BUTTON_GUIDE, down=P.CONTROLLER_BUTTON_DPAD_DOWN,
         left=P.CONTROLLER_BUTTON_DPAD_LEFT, right=P.CONTROLLER_BUTTON_DPAD_RIGHT,
         up=P.CONTROLLER_BUTTON_DPAD_UP)
ARM_HOLD_S = 2.0             # hold D-pad down this long to arm / disarm


class Pad:
    """The gamepad, read by polling. Edge detection turns presses into one-shot events."""

    def __init__(self):
        pygame.display.init()
        sdl.init()
        t = time.time()
        while time.time() - t < 1.5 and pygame.joystick.get_count() == 0:
            pygame.event.pump()
            time.sleep(0.05)
        idx = [i for i in range(pygame.joystick.get_count()) if sdl.is_controller(i)]
        if not idx:
            raise SystemExit("no gamepad found (plug it in by USB and retry)")
        self.c = sdl.Controller(idx[0])
        self.name = self.c.name
        self.prev: dict[str, bool] = {}
        self.speed_index = 0
        self.stop_requested = self.quit_requested = self.pose_requested = False
        self.toggle_requested = False          # D-pad down held ARM_HOLD_S: arm / disarm
        self.steady_requested = False          # D-pad up: go to the taught "steady" pose
        self._down_since: float | None = None
        self._down_fired = False

    def poll(self):
        """Pump SDL and latch one-shot buttons. Call often (every tick)."""
        for e in pygame.event.get():
            if e.type == pygame.QUIT:                     # SDL's version of Ctrl-C
                self.quit_requested = True
            elif e.type == pygame.CONTROLLERDEVICEREMOVED:  # pad unplugged: stop, like ChargeShift
                print("gamepad disconnected")
                self.quit_requested = True
        for name in ("stop", "pose", "quit", "left", "right", "up"):
            if self._pressed(name):
                if name == "up":
                    self.steady_requested = not self.deadman
                elif name == "stop":
                    self.stop_requested = True
                elif name == "pose":
                    self.pose_requested = True
                elif name == "quit":
                    self.quit_requested = True
                else:
                    step = 1 if name == "right" else -1
                    self.speed_index = max(0, min(2, self.speed_index + step))
                    print(f"speed {SPEED_LEVELS[self.speed_index]:.0%}")
        # Arm / disarm: D-pad down held for ARM_HOLD_S, only while not driving (LB released).
        if self.button("down") and not self.deadman:
            if self._down_since is None:
                self._down_since, self._down_fired = time.monotonic(), False
                print(f"keep holding D-pad down {ARM_HOLD_S:.0f} s to arm / disarm "
                      "(disarm drops the arm: support it)")
            elif not self._down_fired and time.monotonic() - self._down_since >= ARM_HOLD_S:
                self._down_fired, self.toggle_requested = True, True   # once per hold
        else:
            self._down_since = None

    def _pressed(self, name) -> bool:
        now = self.button(name)
        was, self.prev[name] = self.prev.get(name, False), now
        return now and not was

    def button(self, name) -> bool:
        return bool(self.c.get_button(B[name]))

    def stick(self, axis) -> float:
        v = max(-1.0, min(1.0, self.c.get_axis(axis) / 32767.0))
        return 0.0 if abs(v) < DEADZONE else v

    def trigger(self, axis) -> float:
        return max(0.0, min(1.0, self.c.get_axis(axis) / 32767.0))

    @property
    def deadman(self) -> bool:
        return self.button("deadman")


def reachable_approach(target, state) -> list[float]:
    """Keep the tool's tilt but turn it to follow the arm's vertical plane (SO-101 has no
    sideways DOF: the approach heading must point along the base -> target direction)."""
    cur = list(state.tool.orientation.approach)
    base = state.base_pose.position_meters if state.base_pose is not None else [0.0, 0.0, 0.0]
    cdx, cdy = state.tool.position[0] - base[0], state.tool.position[1] - base[1]
    tdx, tdy = target[0] - base[0], target[1] - base[1]
    r = math.hypot(tdx, tdy)
    if r < 1e-6:
        return cur
    horizontal = math.hypot(cur[0], cur[1])
    sign = 1.0 if cur[0] * cdx + cur[1] * cdy >= 0.0 else -1.0
    return [sign * horizontal * tdx / r, sign * horizontal * tdy / r, cur[2]]


async def log_pose(arm):
    s = await arm.state()
    tool = [round(v, 4) for v in s.tool.position] if s.tool else None
    yaw = round(s.tool.orientation.jaw_yaw_radians, 3) if s.tool else None
    line = (f"{time.strftime('%H:%M:%S')} tool_xyz_m={tool} jaw_yaw={yaw} "
            f"gripper={s.gripper_opening} joints_rad={[round(q, 4) for q in s.measured_joints]}")
    print("POSE", line)
    POSE_LOG.parent.mkdir(parents=True, exist_ok=True)
    with POSE_LOG.open("a") as f:
        f.write(line + "\n")


async def idle_tick(pad: Pad, station: StationClient, arm_name: str):
    arm = station.arm(arm_name)
    pad.poll()
    if pad.stop_requested:
        pad.stop_requested = False
        await arm.stop()
        print("stopped (B)")
    if pad.pose_requested:
        pad.pose_requested = False
        await log_pose(arm)
    if pad.toggle_requested:
        pad.toggle_requested = False
        if await toggle_torque(arm):           # just armed -> go to the steady pose
            await goto_pose(pad, station, arm_name, STEADY)
    if pad.steady_requested:
        pad.steady_requested = False
        await goto_pose(pad, station, arm_name, STEADY)
    await asyncio.sleep(0.03)


async def goto_pose(pad: Pad, station: StationClient, arm_name: str, pose_name: str,
                    *, cancel_on_quit: bool = True) -> bool:
    """Move slowly (joint space) to a taught pose. B cancels. Needs torque on.
    cancel_on_quit=False is for the shutdown move to rest (quit is already requested then).
    Returns True when the pose was reached."""
    p = poses.get(pose_name)
    if p is None:
        print(f"no '{pose_name}' pose yet: teach it with scripts/teach_poses.py (save {pose_name})")
        return False
    arm = station.arm(arm_name)
    if not await is_armed(arm):
        print(f"arm is disarmed: arm it first (D-pad down {ARM_HOLD_S:.0f} s)")
        return False
    print(f"moving to '{pose_name}' at {STEADY_SPEED} rad/s ... (B cancels)")
    async with station.holding_lease("gamepad: go to pose", holder=LeaseHolder.manual,
                                     on_interruption=OnInterruption.return_lease) as lease:
        target, notes = poses.safe_joints(p.joints, WORK_DIR / "arm.json")
        for n in notes:
            print(f"  kept inside limits: {n}")
        move = asyncio.create_task(lease.arm(arm_name).move_to_joints(target, max_joint_speed=STEADY_SPEED))
        while not move.done():
            pad.poll()
            if pad.stop_requested or (cancel_on_quit and pad.quit_requested):
                pad.stop_requested = False
                await arm.stop()
                print("cancelled: holding where it is")
                break
            await asyncio.sleep(0.03)
        r = await move
        if r.completed:
            print(f"at '{pose_name}'.")
            return True
        if "cancelled" not in str(r.outcome):
            print(f"move to '{pose_name}': {r.outcome} {r.detail}")
        return False


async def is_armed(arm) -> bool:
    return (await arm.state()).mode in {ArmMode.holding, ArmMode.moving}


async def wait_or_abort(pad: Pad, seconds: float, *, quit_aborts: bool = True) -> bool:
    """Wait while polling the pad. False if B (or Ctrl-C/Home) aborted the wait."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        pad.poll()
        if pad.stop_requested or (quit_aborts and pad.quit_requested):
            pad.stop_requested = False
            return False
        await asyncio.sleep(0.03)
    return True


JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
LIMIT_MARGIN = 0.03          # rad (~1.7 deg): arm only with every joint at least this far inside


def joint_limits() -> tuple[list[float], list[float]] | None:
    """Calibrated limits from the station's arm.json (the same values the servos enforce)."""
    try:
        cfg = json.loads((WORK_DIR / "arm.json").read_text())
        return cfg["lower_limits"], cfg["upper_limits"]
    except (OSError, KeyError, ValueError):
        return None


def limit_problems(joints) -> list[str]:
    """Joints at/past a calibrated limit. Arming there fails: the servo's own firmware pushes
    the joint back inside its limit as torque comes on, RUA sees it move and aborts."""
    lim = joint_limits()
    if lim is None:
        return []
    out = []
    for n, q, lo, hi in zip(JOINT_NAMES, joints, *lim):
        if q > hi - LIMIT_MARGIN:
            out.append(f"{n} {q:+.3f} rad is at its upper limit {hi:+.3f}: move it "
                       f"~{math.degrees(q - hi + 2 * LIMIT_MARGIN):.0f} deg toward smaller angles")
        elif q < lo + LIMIT_MARGIN:
            out.append(f"{n} {q:+.3f} rad is at its lower limit {lo:+.3f}: move it "
                       f"~{math.degrees(lo + 2 * LIMIT_MARGIN - q):.0f} deg toward larger angles")
    return out


def warn_limits(state) -> None:
    """Print joints (and the gripper) at a limit. Warning only: arming is still attempted.
    At a limit the servo pushes the joint inside as torque comes on; RUA may then abort
    with 'Moved during enable' (it watches all driven joints, gripper included, for 0.25 s)."""
    problems = limit_problems(state.measured_joints)
    g = state.gripper_opening
    if g is not None and (g < 0.05 or g > 0.95):
        problems.append(f"gripper opening {g:.2f} is at a stop: open/close it a little by hand")
    if problems:
        print("warning, at a limit (arming may fail 'Moved during enable'):")
        for line in problems:
            print("   " + line)


async def startup(pad: Pad, station: StationClient, arm_name: str) -> None:
    """Start: limits check -> countdown -> ARM -> RestPos -> wait 2 s -> SteadyPos. B aborts
    any step; on abort or failure we fall through to the normal loop (arm by hand: D-pad down)."""
    arm = station.arm(arm_name)
    if not await is_armed(arm):
        warn_limits(await arm.state())
        if START_COUNTDOWN_S > 0:
            print(f"ARMING in {START_COUNTDOWN_S:.0f} s: support the arm, hands steady (B aborts) ...")
        if not await wait_or_abort(pad, START_COUNTDOWN_S):
            print("start aborted: arm by hand with D-pad down when ready")
            return
        if not await toggle_torque(arm):
            return
    if not await goto_pose(pad, station, arm_name, REST):
        return
    print(f"at rest; going to '{STEADY}' in {REST_PAUSE_S:.0f} s (B stays at rest)")
    if await wait_or_abort(pad, REST_PAUSE_S):
        if await goto_pose(pad, station, arm_name, STEADY):
            print("ready: hold LB to drive.")


async def shutdown(pad: Pad, station: StationClient, arm_name: str, keep_armed: bool) -> None:
    """Quit: if armed, go to RestPos (B cancels), then DISARM there (it lies on the table)."""
    arm = station.arm(arm_name)
    if not await is_armed(arm):
        print("quit: arm is disarmed (limp).")
        return
    print(f"quit: going to '{REST}' (B cancels; Ctrl-C again forces quit) ...")
    at_rest = await goto_pose(pad, station, arm_name, REST, cancel_on_quit=False)
    if at_rest and not keep_armed:
        state = await arm.state()
        r = await arm.disable(expected_revision=state.revision)
        print("at rest, DISARMED (torque off)." if r.completed else f"disarm failed: {r.outcome} {r.detail}")
    elif not at_rest:
        print("quit: not at rest, arm is still ARMED and holding. Support it, then disarm "
              "(run this script again and hold D-pad down 2 s).")
    else:
        print("quit: at rest, still ARMED (--keep-armed).")


async def toggle_torque(arm) -> bool:
    """ARM (torque on, holds where it is) if disabled, else DISARM (torque off: it drops).
    Returns True when it just armed successfully."""
    state = await arm.state()
    if state.mode == ArmMode.disabled:
        warn_limits(state)
        r = await arm.enable(expected_revision=state.revision)
        if r.completed:
            print("ARMED: torque on, holding.")
            return True
        print(f"arm failed: {r.outcome} {r.detail}")
        if "Moved" in str(r.detail):
            print("  a joint (or the gripper) moved > 0.05 rad in the 0.25 s after torque-on. "
                  "Rest the arm on something, hands off, gripper a little open, then retry.")
    elif state.mode in {ArmMode.holding, ArmMode.moving}:
        r = await arm.disable(expected_revision=state.revision)
        print("DISARMED: torque off." if r.completed else f"disarm failed: {r.outcome} {r.detail}")
    else:
        print(f"can't arm/disarm in mode {state.mode.value} (check the station / viewer)")
    return False


async def ensure_enabled(pad: Pad, arm) -> bool:
    """Driving needs torque on; arming is a separate, deliberate D-pad-down hold."""
    if (await arm.state()).mode != ArmMode.disabled:
        return True
    print(f"arm is disarmed: release LB, then hold D-pad down {ARM_HOLD_S:.0f} s to arm")
    return False


async def teleop_session(pad: Pad, station: StationClient, arm_name: str, take: bool = False):
    arm = station.arm(arm_name)
    # Lease first (take=True grabs it from a crashed script's stale lease), then enable.
    async with station.holding_lease("gamepad teleop", take=take, holder=LeaseHolder.manual,
                                     on_interruption=OnInterruption.return_lease) as lease:
        if not await ensure_enabled(pad, arm):
            return
        state = await arm.state()
        if state.mode not in {ArmMode.holding, ArmMode.moving}:
            print(f"arm not ready for teleop: {state.mode.value}")
            return
        op_id, seq, last = None, 1, time.monotonic()
        target = list(state.tool.position) if state.tool else None
        yaw = state.tool.orientation.jaw_yaw_radians if state.tool else 0.0
        grip = state.gripper_opening if state.gripper_opening is not None else 0.5
        print("teleop active (release LB to stop)")
        try:
            while pad.deadman and not pad.quit_requested:
                pad.poll()
                if pad.stop_requested:
                    pad.stop_requested = False
                    print("stopped (B)")
                    break
                if pad.pose_requested:
                    pad.pose_requested = False
                    await log_pose(arm)
                now = time.monotonic()
                dt, last = min(0.12, max(0.0, now - last)), now
                state = await arm.state()
                if state.tool is None or state.sampled_unix_nano is None:
                    raise RuntimeError("RUA has no fresh tool pose")
                age = time.time() - int(state.sampled_unix_nano.root) / 1e9
                if age > STALE_S:
                    raise RuntimeError(f"arm feedback is stale ({age:.2f} s)")
                if target is None:
                    target = list(state.tool.position)

                lvl = SPEED_LEVELS[pad.speed_index]
                v = TRANSLATION_MPS * lvl * dt
                target[0] += -pad.stick(P.CONTROLLER_AXIS_LEFTY) * v      # stick up = forward
                target[1] += -pad.stick(P.CONTROLLER_AXIS_LEFTX) * v      # stick left = +y (left)
                target[2] += -pad.stick(P.CONTROLLER_AXIS_RIGHTY) * v     # stick up = up
                yaw = (yaw + pad.stick(P.CONTROLLER_AXIS_RIGHTX) * YAW_RADPS * lvl * dt) % (2 * math.pi)
                grip += (pad.trigger(P.CONTROLLER_AXIS_TRIGGERRIGHT)
                         - pad.trigger(P.CONTROLLER_AXIS_TRIGGERLEFT)) * GRIPPER_PER_S * dt
                grip = max(0.0, min(1.0, grip))

                orientation = GraspOrientation(approach=ApproachDirection(root=reachable_approach(target, state)),
                                               jaw_yaw_radians=yaw)
                preview = await arm.preview_pose(target, orientation, max_joint_speed=JOINT_SPEED_RADPS * lvl)
                proj = preview.outcome if isinstance(preview, PoseProjection) else None
                if not isinstance(proj, ProjectedPoseOutcome) or not proj.within_tolerance:
                    # unreachable: snap the target back to where the tool really is
                    target = list(state.tool.position)
                    yaw = state.tool.orientation.jaw_yaw_radians
                    await asyncio.sleep(1 / LOOP_HZ)
                    continue

                if op_id is None:
                    op_id = uuid.uuid4()
                    answer = await lease.send(
                        arm_name,
                        StationStreamJointsCommand(joints=proj.pose.joints, gripper_opening=grip,
                                                   max_joint_speed=JOINT_SPEED_RADPS * lvl),
                        expected_revision=state.revision, operation_id=op_id)
                else:
                    answer = await lease.update_stream_goal(op_id, seq, proj.pose.joints,
                                                            gripper_opening=grip,
                                                            expected_revision=state.revision)
                    seq += 1
                if not isinstance(answer, CommandAccepted):
                    raise RuntimeError(f"RUA refused teleop: {answer.detail}")
                await asyncio.sleep(1 / LOOP_HZ)
        finally:
            if op_id is not None:
                try:
                    await lease.cancel_operation(op_id)
                except Exception:
                    pass
            await arm.stop()
            print("holding")


async def run(server: str | None, arm_name: str | None, take: bool = False,
              keep_armed: bool = False):
    pad = Pad()
    # Ctrl-C / TERM: first one = graceful quit (go to rest, disarm), second one = quit now.
    # The event loop owns the signals, so the shutdown runs as normal code, not mid-await.
    loop = asyncio.get_running_loop()

    def on_signal():
        if pad.quit_requested:
            print("\nforced quit: the arm keeps doing its last command; press B in a new run "
                  "or use the viewer to stop it.")
            os._exit(130)
        pad.quit_requested = True
        print("\nCtrl-C: going to rest and disarming ... (Ctrl-C again to force quit)")
    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, on_signal)
    print(f"gamepad: {pad.name}")
    async with StationClient(server) as station:
        name = await station.resolve_arm_name(arm_name)
        arm = station.arm(name)
        print(f"arm '{name}' mode={(await arm.state()).mode.value}. "
              f"D-pad down {ARM_HOLD_S:.0f} s = arm/disarm, D-pad up = '{STEADY}', hold LB to drive, "
              "B stops, Home / Ctrl-C = rest + disarm + quit.")
        await startup(pad, station, name)
        while not pad.quit_requested:
            while not pad.deadman and not pad.quit_requested:
                await idle_tick(pad, station, name)
            if pad.quit_requested:
                break
            try:
                await teleop_session(pad, station, name, take=take)
            except Exception as exc:
                try:
                    await arm.stop()
                except Exception:
                    pass
                print(f"fault: {type(exc).__name__}: {exc}")
            while pad.deadman and not pad.quit_requested:   # wait for LB release before re-arming
                await idle_tick(pad, station, name)
        await shutdown(pad, station, name, keep_armed)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--server", default=os.getenv("HEBBIAN_STATION_URL"))
    ap.add_argument("--arm", default=None)
    ap.add_argument("--take", action="store_true",
                    help="take the lease from its current holder (stale lease after a crash)")
    ap.add_argument("--rest", default=REST, help="rest pose name (calib/poses.json)")
    ap.add_argument("--steady", default=STEADY, help="steady pose name (calib/poses.json)")
    ap.add_argument("--work-directory", type=Path, default=WORK_DIR,
                    help="the station's --work-directory (for joint limits)")
    ap.add_argument("--countdown", type=float, default=START_COUNTDOWN_S,
                    help="seconds of 'support the arm' warning before the automatic arm (0 = none)")
    ap.add_argument("--keep-armed", action="store_true",
                    help="on quit, stay armed at rest instead of disarming")
    a = ap.parse_args()
    REST, STEADY, WORK_DIR, START_COUNTDOWN_S = a.rest, a.steady, a.work_directory, a.countdown
    asyncio.run(run(a.server, a.arm, a.take, a.keep_armed))
