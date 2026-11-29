"""Gemini swaps for the ladder. Same inputs/outputs as the L0 blocks they replace.

    L1 locate_with_gemini()  replaces ArUco locate   (overhead JPEG -> PhonePose)
    L2 agent_cycle()         replaces the L0 script  (Gemini calls our skills as tools)
    L3 check_attached()      replaces the ArUco check (wrist JPEG -> attached yes/no)

Status: L2 run live against gemini-4-neon in sim on 2026-11-29 (see docs/status notes). Run with CHARGER_FAKE_GEMINI=1 to
exercise all the plumbing in sim: the fake answers from ArUco / replays the L0 order
through the same tool dispatcher, so only the model call itself is untested.

Why our own tools and not RUA's default ones (action_sequence, preview_pose, ...): the
magnetic attach needs mm-precise, rehearsed motions; letting the model compose raw poses
would make the demo unreliable. Gemini decides WHAT and WHEN; skills.py does HOW.
RUA's RobotTools stay available if we later want Gemini to improvise a motion.
"""
from __future__ import annotations

import asyncio
import json
import math
import os
import re

from .. import config as C, skills
from ..perception.locate import PhonePose, locate_phones_aruco
from ..perception.table import decode

FAKE = os.environ.get("CHARGER_FAKE_GEMINI") == "1" or not os.environ.get("GEMINI_API_KEY")


def _client():
    from google import genai
    return genai.Client()   # reads GEMINI_API_KEY


def _image_part(jpeg: bytes):
    from google.genai import types
    return types.Part.from_bytes(data=jpeg, mime_type="image/jpeg")


def _json(text: str) -> dict:
    m = re.search(r"\{.*\}", text, re.S)
    return json.loads(m.group(0)) if m else {}


async def _ask(prompt: str, jpeg: bytes) -> dict:
    def call():
        r = _client().models.generate_content(model=C.GEMINI_MODEL, contents=[_image_part(jpeg), prompt])
        return r.text or ""
    return _json(await asyncio.get_running_loop().run_in_executor(None, call))


# --- L1: Gemini sees ---------------------------------------------------------------------
LOCATE_PROMPT = """You see a table from straight above. Find the {desc} (a phone lying screen-down).
Return JSON only: {{"found": true|false, "center": [y, x], "top": [y, x]}}
"center" = the middle of the phone's back, "top" = the middle of the phone's top short edge
(the end with the camera bump). Coordinates normalised 0-1000, [y, x] like your boxes."""


async def locate_with_gemini(robot, table, phone: str, log) -> PhonePose:
    jpeg = await robot.camera_jpeg(C.OVERHEAD_CAMERA)
    img = decode(jpeg)
    h, w = img.shape[:2]
    aruco = locate_phones_aruco(jpeg, table).get(phone)
    if FAKE:
        if aruco is None:
            raise RuntimeError("fake Gemini needs the ArUco sticker")
        log(f"[fake gemini] phone {phone} from ArUco")
        return PhonePose(phone, aruco.x, aruco.y, aruco.yaw, "gemini(fake)")
    ans = await _ask(LOCATE_PROMPT.format(desc=C.PHONES[phone].description), jpeg)
    if not ans.get("found"):
        raise RuntimeError(f"Gemini did not find phone {phone}: {ans}")
    (cy, cx), (ty, tx) = ans["center"], ans["top"]
    to_px = lambda y, x: (x / 1000 * w, y / 1000 * h)
    hgt = C.PHONE_SIZE[2]
    x, y = table.to_table(*to_px(cy, cx), height=hgt)
    xt, yt = table.to_table(*to_px(ty, tx), height=hgt)
    pose = PhonePose(phone, x, y, math.atan2(yt - y, xt - x), "gemini")
    if aruco:   # the run log compares; the judges' reliability answer
        log(f"L1 vs ArUco: {math.hypot(x - aruco.x, y - aruco.y)*1000:.1f} mm, "
            f"{math.degrees(pose.yaw - aruco.yaw):+.0f} deg")
    return pose


# --- L3: Gemini checks -------------------------------------------------------------------
CHECK_PROMPT = """This is the wrist camera of a robot arm right after it put a round white MagSafe
charger (in a printed holder with a black-and-white marker on top) onto the back of a phone.
Is the charger sitting flat and centred on the phone back? Return JSON only:
{"attached": true|false, "reason": "<one short sentence>"}"""


async def check_attached(robot, table, phone_pose, log) -> bool:
    if FAKE:
        from . import checks
        log("[fake gemini] attach check via ArUco")
        return await checks.adapter_on_phone_aruco(robot, table, phone_pose, log)
    jpeg = await robot.camera_jpeg(C.WRIST_CAMERA)
    ans = await _ask(CHECK_PROMPT, jpeg)
    log(f"L3 check: {ans}")
    return bool(ans.get("attached"))


# --- L2: Gemini drives -------------------------------------------------------------------
SYSTEM = """You run a robot arm that charges phones with a MagSafe charger. Phones: {phones}.
The charger starts in its dock. To charge a phone: locate it, grab the charger from the dock,
place it on the phone, check it attached, wait for the charge, detach it, return it to the
dock, and tell the owner. Call one tool at a time and read each result before the next.
If a tool fails, tell the owner and call finish(success=false). Never call a motion tool
twice in a row without a reason."""

TOOLS = {
    "locate_phone": ("Find a phone on the table; returns x, y (mm) and yaw (deg).", {"phone": "string"}),
    "grab_charger_from_dock": ("Pick the charger up from its dock.", {}),
    "place_charger_on_phone": ("Put the held charger on the phone's MagSafe spot.", {"phone": "string"}),
    "check_attached": ("Look whether the charger sits on the phone.", {"phone": "string"}),
    "wait_charging": ("Wait while the phone charges.", {"seconds": "number"}),
    "detach_charger_from_phone": ("Take the charger off the phone (ends holding it).", {"phone": "string"}),
    "return_charger_to_dock": ("Put the held charger back in the dock.", {}),
    "reply_to_owner": ("Send a short message to the phone's owner.", {"text": "string"}),
    "finish": ("End the task.", {"success": "boolean"}),
}


def _declarations():
    from google.genai import types
    t = {"string": "STRING", "number": "NUMBER", "boolean": "BOOLEAN"}
    return [types.Tool(function_declarations=[
        types.FunctionDeclaration(
            name=n, description=d,
            parameters=types.Schema(type="OBJECT", properties={k: types.Schema(type=t[v]) for k, v in p.items()},
                                    required=list(p)) if p else None)
        for n, (d, p) in TOOLS.items()])]


class ToolRunner:
    """Executes Gemini's tool calls with our skills. Same object in fake and real mode."""

    def __init__(self, robot, table, phone, charge_seconds, reply, check_fn, log, locate_fn):
        self.r, self.table, self.phone, self.reply, self.log = robot, table, phone, reply, log
        self.charge_seconds, self.check_fn, self.locate_fn = charge_seconds, check_fn, locate_fn
        self.poses: dict[str, PhonePose] = {}
        self.done: bool | None = None
        # Guardrails: a tiny world state so a confused model can't ask for impossible motions.
        self.holding = False               # charger in the gripper
        self.on_phone: str | None = None   # phone the charger sits on
        self.motions = 0                   # motion tool calls this cycle

    MOTION = {"grab_charger_from_dock", "place_charger_on_phone", "detach_charger_from_phone",
              "return_charger_to_dock"}
    MAX_MOTIONS = 10

    def refuse(self, name: str, args: dict) -> str | None:
        """Why this call is not allowed right now (None = allowed). Returned to the model."""
        if name in self.MOTION and self.motions >= self.MAX_MOTIONS:
            return f"motion budget used up ({self.MAX_MOTIONS}); call finish"
        if name == "grab_charger_from_dock" and (self.holding or self.on_phone):
            return "the charger is not in the dock" + (" (you are holding it)" if self.holding else f" (it is on phone {self.on_phone})")
        if name == "place_charger_on_phone" and not self.holding:
            return "you are not holding the charger; grab it from the dock first"
        if name == "detach_charger_from_phone" and self.on_phone != args.get("phone"):
            return f"the charger is not on phone {args.get('phone')}" + (f" (it is on {self.on_phone})" if self.on_phone else "")
        if name == "return_charger_to_dock" and not self.holding:
            return "you are not holding the charger"
        if "phone" in args and args["phone"] not in C.PHONES:
            return f"unknown phone {args['phone']!r}; phones are {', '.join(C.PHONES)}"
        return None

    async def __call__(self, name: str, args: dict) -> dict:
        if "phone" in args:  # models say "Phone B" or "b"; our ids are "B"
            args = {**args, "phone": str(args["phone"]).strip().upper().removeprefix("PHONE").strip()}
        self.log(f"tool {name}({args})")
        why = self.refuse(name, args)
        if why:
            self.log(f"  refused: {why}")
            return {"error": why}
        if name in self.MOTION:
            self.motions += 1
        dx, dy = C.DOCK_CENTER
        top = C.PHONE_SIZE[2]
        try:
            if name == "locate_phone":
                p = await self.locate_fn(self.r, self.table, args["phone"], self.log)
                self.poses[p.name] = p
                return {"x_mm": round(p.x * 1000), "y_mm": round(p.y * 1000), "yaw_deg": round(math.degrees(p.yaw))}
            if name == "grab_charger_from_dock":
                await skills.grab_adapter(self.r, dx, dy, 0.0); self.holding = True; return {"ok": True}
            if name in ("place_charger_on_phone", "detach_charger_from_phone", "check_attached"):
                p = self.poses.get(args["phone"])
                if p is None:
                    return {"error": "locate the phone first"}
                mx, my = p.magsafe_xy()
                if name == "place_charger_on_phone":
                    await skills.place_adapter(self.r, mx, my, p.yaw, surface_z=top)
                    self.holding, self.on_phone = False, p.name
                    await skills.park(self.r)
                elif name == "detach_charger_from_phone":
                    await skills.detach_adapter(self.r, mx, my, p.yaw, surface_z=top)
                    self.holding, self.on_phone = True, None
                else:
                    return {"attached": await self.check_fn(self.r, self.table, p, self.log)}
                return {"ok": True}
            if name == "return_charger_to_dock":
                await skills.place_adapter(self.r, dx, dy, 0.0); self.holding = False
                await skills.park(self.r); return {"ok": True}
            if name == "wait_charging":
                await asyncio.sleep(min(float(args.get("seconds", self.charge_seconds)), self.charge_seconds))
                return {"ok": True}
            if name == "reply_to_owner":
                self.reply(args["text"]); return {"ok": True}
            if name == "finish":
                self.done = bool(args.get("success")); return {"ok": True}
            return {"error": f"unknown tool {name}"}
        except Exception as e:
            await self.r.stop()
            return {"error": f"{type(e).__name__}: {e}"}


FAKE_PLAN = ["locate_phone", "grab_charger_from_dock", "place_charger_on_phone", "check_attached",
             "wait_charging", "detach_charger_from_phone", "return_charger_to_dock", "reply_to_owner", "finish"]


async def agent_cycle(robot, table, phone: str, *, charge_seconds: float, reply, check_fn=None,
                      max_turns: int = 20) -> bool:
    from . import checks
    from .l0_state_machine import RunLog, locate
    log = RunLog()
    run = ToolRunner(robot, table, phone, charge_seconds, reply, check_fn or checks.adapter_on_phone_aruco,
                     log, locate_with_gemini if os.environ.get("CHARGER_L1", "1") == "1" else locate)
    await robot.enable()
    await skills.park(robot)
    if FAKE:   # replay the L0 order through the same dispatcher
        for name in FAKE_PLAN:
            args = {"phone": phone} if "phone" in TOOLS[name][1] else {}
            if name == "wait_charging": args = {"seconds": charge_seconds}
            if name == "reply_to_owner": args = {"text": f"Phone {phone} charged, charger is back in the dock."}
            if name == "finish": args = {"success": True}
            res = await run(name, args)
            log(f"  -> {res}")
            if "error" in res or res.get("attached") is False:
                reply(f"Phone {phone}: stopped at {name}: {res}")
                return False
        return bool(run.done)

    from google.genai import types
    client = _client()
    config = types.GenerateContentConfig(
        system_instruction=SYSTEM.format(phones=", ".join(f"{k} ({p.description})" for k, p in C.PHONES.items())),
        tools=_declarations(),
        automatic_function_calling=types.AutomaticFunctionCallingConfig(disable=True))
    history = [types.Content(role="user", parts=[types.Part.from_text(text=f"Owner of phone {phone} asks for a charge.")])]
    loop = asyncio.get_running_loop()
    for _ in range(max_turns):
        resp = await loop.run_in_executor(None, lambda: client.models.generate_content(
            model=C.GEMINI_MODEL, contents=history, config=config))
        content = resp.candidates[0].content
        history.append(content)
        thoughts = " ".join(p.text.strip() for p in content.parts if getattr(p, "text", None) and p.text.strip())
        if thoughts:   # Gemini's own words between tool calls: log + owner (shortened) = visible reasoning
            log(f"gemini: {thoughts}")
            reply(f"🤖 {thoughts[:300]}")
        calls = [p.function_call for p in content.parts if p.function_call]
        if not calls:
            log(f"gemini says: {resp.text}")
            break
        parts = []
        for call in calls:
            res = await run(call.name, dict(call.args or {}))
            log(f"  -> {res}")
            parts.append(types.Part.from_function_response(name=call.name, response=res))
        history.append(types.Content(role="user", parts=parts))
        if run.done is not None:
            return run.done
    return bool(run.done)
