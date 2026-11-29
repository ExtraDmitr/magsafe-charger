"""Manual brain: one Telegram/keyboard command -> one skill call. No LLM, no fixed order.

It sits at the same layer as l0_state_machine (it calls perception + skills, never RUA
directly). To add a skill as a command, register one function:

    @command("peel", "peel the charger off a phone", needs_phone=True)
    async def _peel(ctx: Ctx):
        await skills.detach_adapter(ctx.robot, *ctx.target_xy(), ctx.pose.yaw, surface_z=TOP)

needs_phone=True: the runner locates the phones first. If the user named a phone it uses
that one; if not and there is exactly one, it uses it; if there are two it replies with
buttons ("which phone?") and stops; the button sends the command again with the phone.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Awaitable, Callable

from .. import config as C, skills
from ..perception.locate import PhonePose, locate_phones_aruco
from ..perception.table import TableMap
from ..station import Robot

TOP = C.PHONE_SIZE[2]              # phone back height above the table


@dataclass
class Ctx:
    """Everything a command needs. reply(text, buttons=None); photo(jpeg, caption)."""
    robot: Robot
    table: TableMap
    reply: Callable
    photo: Callable | None
    phone: str | None = None
    pose: PhonePose | None = None
    log: Callable[[str], None] = print
    arg: str | None = None         # free argument (e.g. pose name for /goto)

    def target_xy(self) -> tuple[float, float]:
        return self.pose.magsafe_xy()


@dataclass
class Command:
    name: str
    help: str
    fn: Callable[[Ctx], Awaitable[None]]
    needs_phone: bool = False
    moves: bool = True             # moves the arm -> enable first


COMMANDS: dict[str, Command] = {}


def command(name: str, help: str, *, needs_phone: bool = False, moves: bool = True):
    def register(fn):
        COMMANDS[name] = Command(name, help, fn, needs_phone, moves)
        return fn
    return register


async def locate_all(ctx: Ctx) -> dict[str, PhonePose]:
    jpeg = await ctx.robot.camera_jpeg(C.OVERHEAD_CAMERA)
    return locate_phones_aruco(jpeg, ctx.table)


def describe(p: PhonePose) -> str:
    mx, my = p.magsafe_xy()
    return (f"phone {p.name} ({C.PHONES[p.name].description}): x={mx*1000:.0f} y={my*1000:.0f} mm, "
            f"yaw {math.degrees(p.yaw):.0f} deg")


# --- commands -----------------------------------------------------------------------------
@command("locate", "find the phones with the overhead camera", moves=False)
async def _locate(ctx: Ctx):
    poses = await locate_all(ctx)
    if ctx.phone:
        poses = {k: v for k, v in poses.items() if k == ctx.phone}
    if not poses:
        ctx.reply(f"No phone{' ' + ctx.phone if ctx.phone else ''} found on the table.")
        return
    ctx.reply("Found:\n" + "\n".join(describe(p) for p in poses.values()),
              buttons=[f"/hover {k}" for k in sorted(poses)])


@command("hover", "move the gripper above a phone's MagSafe spot", needs_phone=True)
async def _hover(ctx: Ctx):
    x, y = ctx.target_xy()
    await ctx.robot.move_to((x, y, C.SAFE_HEIGHT), approach="down", jaw_yaw=0.0)
    ctx.reply(f"Above phone {ctx.phone} at {C.SAFE_HEIGHT*100:.0f} cm.")


@command("rest", "go slowly to the taught RestPos (folded on the table)")
async def _rest(ctx: Ctx):
    await _goto_named(ctx, "RestPos")


@command("goto", "go slowly to a taught pose: /goto NAME (see /poses)")
async def _goto(ctx: Ctx):
    await _goto_named(ctx, ctx.arg or "SteadyPos")


@command("poses", "list the taught poses", moves=False)
async def _poses(ctx: Ctx):
    from .. import poses
    saved = poses.load()
    ctx.reply("Taught poses:\n" + "\n".join(f"{k} {v.note}".strip() for k, v in saved.items())
              if saved else "No taught poses yet (scripts/teach_poses.py).",
              buttons=[f"/goto {k}" for k in list(saved)[:4]])


async def _goto_named(ctx: Ctx, name: str):
    from .. import poses
    p = poses.get(name)
    if p is None:
        ctx.reply(f"No pose '{name}'. Taught: {', '.join(poses.load()) or 'none'}.")
        return
    target, notes = poses.safe_joints(p.joints)
    await ctx.robot.move_joints(target, speed=0.3)
    ctx.reply(f"At {name}." + (" (kept inside limits: " + "; ".join(notes) + ")" if notes else ""))


@command("record", "save the arm's current pose: /record NAME (torque may be off)", moves=False)
async def _record(ctx: Ctx):
    from .. import motions
    if not ctx.arg:
        ctx.reply("Usage: /record NAME  (e.g. /record peel_3)")
        return
    p = await motions.record(ctx.robot, ctx.arg, note="recorded from Telegram")
    ctx.reply(f"Saved {ctx.arg}: {[round(q, 2) for q in p.joints]} grip={p.gripper}")


@command("play", "replay a taught motion: /play peel (= peel_1..N) or /play NAME")
async def _play(ctx: Ctx):
    from .. import motions, poses
    if not ctx.arg:
        ctx.reply("Usage: /play peel  (plays peel_1, peel_2, ...)")
        return
    names = motions.motion_names(ctx.arg) or ([ctx.arg] if poses.get(ctx.arg) else [])
    if not names:
        ctx.reply(f"No motion '{ctx.arg}' (no {ctx.arg}_1.. or pose {ctx.arg}).")
        return
    ctx.reply(f"Playing {len(names)} keyframes: {names[0]} .. {names[-1]}")
    await motions.play(ctx.robot, names, log=ctx.log)
    ctx.reply(f"Done: {ctx.arg}.")


@command("home", "fixed rest stance: folded to the left of the base, off the stops")
async def _home(ctx: Ctx):
    from .. import stance
    await stance.rest(ctx.robot)
    ctx.reply("At rest (home).")


@command("ready", "ready stance: jaws open, pointing down above the dock")
async def _ready(ctx: Ctx):
    from .. import stance
    await stance.ready(ctx.robot)
    ctx.reply("Ready above the dock.")


@command("park", "move to the park pose, out of the way")
async def _park(ctx: Ctx):
    await skills.park(ctx.robot)
    ctx.reply("Parked.")


@command("grab", "take the charger out of its dock")
async def _grab(ctx: Ctx):
    dx, dy = C.DOCK_CENTER
    await skills.grab_adapter(ctx.robot, dx, dy, 0.0)
    ctx.reply("Holding the charger.")


@command("place", "put the held charger on a phone", needs_phone=True)
async def _place(ctx: Ctx):
    x, y = ctx.target_xy()
    await skills.place_adapter(ctx.robot, x, y, ctx.pose.yaw, surface_z=TOP)
    ctx.reply(f"Charger placed on phone {ctx.phone}.")


@command("detach", "peel the charger off a phone", needs_phone=True)
async def _detach(ctx: Ctx):
    x, y = ctx.target_xy()
    await skills.detach_adapter(ctx.robot, x, y, ctx.pose.yaw, surface_z=TOP)
    ctx.reply(f"Charger off phone {ctx.phone}, holding it.")


@command("dock", "put the held charger back in its dock")
async def _dock(ctx: Ctx):
    dx, dy = C.DOCK_CENTER
    await skills.place_adapter(ctx.robot, dx, dy, 0.0)
    ctx.reply("Charger back in the dock.")


@command("open", "open the gripper")
async def _open(ctx: Ctx):
    await ctx.robot.gripper(1.0)
    ctx.reply("Gripper open.")


@command("close", "close the gripper")
async def _close(ctx: Ctx):
    await ctx.robot.gripper(0.0)
    ctx.reply("Gripper closed.")


@command("enable", "turn the arm's torque on (it holds its pose)")
async def _enable(ctx: Ctx):
    s = await ctx.robot.state()
    ctx.reply(f"Arm enabled ({s.mode}).")


@command("photo", "overhead camera snapshot", moves=False)
async def _photo(ctx: Ctx):
    await _send_cam(ctx, C.OVERHEAD_CAMERA)


@command("wrist", "wrist camera snapshot", moves=False)
async def _wrist(ctx: Ctx):
    await _send_cam(ctx, C.WRIST_CAMERA)


async def _send_cam(ctx: Ctx, cam: str):
    jpeg = await ctx.robot.camera_jpeg(cam)
    if ctx.photo:
        ctx.photo(jpeg, cam)
    else:
        ctx.reply(f"{cam}: {len(jpeg)} bytes (no photo channel here)")


# --- runner -------------------------------------------------------------------------------
async def run(robot: Robot, table: TableMap, action: str, phone: str | None, *, reply,
              photo=None, log=print, arg: str | None = None) -> bool:
    """Run one manual command. Errors stop the arm and are reported, never raised."""
    cmd = COMMANDS[action]
    ctx = Ctx(robot, table, reply, photo, phone, log=log, arg=arg)
    try:
        if cmd.needs_phone:
            poses = await locate_all(ctx)
            if phone:
                if phone not in poses:
                    reply(f"Phone {phone} is not visible (I see: {', '.join(sorted(poses)) or 'none'}).")
                    return False
            elif len(poses) == 1:
                phone = next(iter(poses))
            elif len(poses) > 1:
                reply(f"I see {len(poses)} phones. Which one?",
                      buttons=[f"/{action} {k}" for k in sorted(poses)])
                return False
            else:
                reply("No phone found on the table.")
                return False
            ctx.phone, ctx.pose = phone, poses[phone]
        if cmd.moves:
            await robot.enable()
        log(f"manual: {action}{' ' + phone if phone else ''}")
        await cmd.fn(ctx)
        return True
    except Exception as e:
        log(f"manual ERROR {type(e).__name__}: {e}")
        try:
            await robot.stop()
        finally:
            reply(f"/{action} failed and the arm stopped: {e}")
        return False
