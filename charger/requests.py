"""Where requests come from: Telegram, or the keyboard for testing.

Both produce the same thing, a Request(action, phone, reply, photo), into one asyncio.Queue.
`reply(text, buttons=None)` and `photo(jpeg, caption)` are callbacks, so the brain never
knows which source it was. Actions: "charge" (full cycle, L0/L2 brain) or any manual
command registered in brain/manual.py (locate, hover, park, grab, place, ...).

Telegram: token in TELEGRAM_BOT_TOKEN (env or .env). Only chats in TELEGRAM_ALLOWED_CHATS
are served; everyone else is ignored and their chat id printed so you can add them.
/stop, /status and /help are answered at once (never queued behind a motion).
Plain HTTPS long-polling, no extra library.
"""
from __future__ import annotations

import asyncio
import json
import os
import re
import urllib.parse
import urllib.request
import uuid
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from typing import Callable

from . import config as C
from .brain import manual

# Real-arm vision skills run as their own process (they take the lease themselves), answered here.
SCRIPTED = {"align": ("scripts/teach_align.py", ["align", "--grab"], "find the charger with the cameras and grab it"),
            "release": ("scripts/teach_align.py", ["release"], "open the jaws, lift, go to ready"),
            "cycle": ("scripts/real_cycle.py", ["--wait", "20"], "full charge cycle on the real arm")}
IMMEDIATE = {"stop": "stop the arm now (cancels the current job)",
             "status": "current job, queue, phone batteries",
             "help": "this list"}


@dataclass
class Request:
    phone: str | None
    reply: Callable
    text: str = ""
    action: str = "charge"
    photo: Callable | None = None
    arg: str | None = None            # free argument, e.g. a pose name for /goto


ARG_COMMANDS = {"goto", "record", "play"}               # commands whose argument is a name, not a phone letter


def parse(text: str) -> tuple[str, str | None] | None:
    """'/hover b', 'hover B', '/charge@magsafebot_bot A' -> ('hover', 'B'). None if unknown.
    For ARG_COMMANDS the argument is kept as-is: parse_full('/goto RestPos') -> arg 'RestPos'."""
    p = parse_full(text)
    return None if p is None else p[:2]


def parse_full(text: str) -> tuple[str, str | None, str | None] | None:
    m = re.match(r"^/?([a-z_]+)(?:@\w+)?(?:\s+(\S+))?", text.strip(), re.I)
    if not m:
        return None
    action, word = m.group(1).lower(), m.group(2)
    if action not in {"charge", *manual.COMMANDS, *IMMEDIATE, *SCRIPTED, "start"}:
        return None
    if action in ARG_COMMANDS:
        return action, None, word
    phone = word.upper() if word else None
    if phone and phone not in C.PHONES:
        return None
    return action, phone, None


def parse_command(text: str) -> str | None:
    """Old L0 parser kept for callers: '/charge A' -> 'A'."""
    p = parse(text)
    return p[1] if p and p[0] == "charge" else None


def help_text() -> str:
    phones = ", ".join(f"{k} = {v.description}" for k, v in C.PHONES.items())
    lines = ["Hi! I'm the MagSafe charger arm. I put a MagSafe charger on your phone.",
             f"Phones: {phones}.", "",
             "/charge A|B - full cycle: find the phone, attach, wait, peel off, back to dock"]
    for c in manual.COMMANDS.values():
        extra = " [A|B]" if c.needs_phone or c.name == "locate" else (" NAME" if c.name in ARG_COMMANDS else "")
        lines.append(f"/{c.name}{extra} - {c.help}")
    lines += [f"/{k} - {v[2]}" for k, v in SCRIPTED.items()]
    lines += [f"/{k} - {v}" for k, v in IMMEDIATE.items()]
    lines += ["", "Without a phone letter I pick the only phone I see, or ask you which one."]
    return "\n".join(lines)


async def keyboard_source(queue: asyncio.Queue) -> None:
    loop = asyncio.get_running_loop()

    def reply(t, buttons=None):
        print("[reply]", t, f"  options: {' | '.join(buttons)}" if buttons else "")
    while True:
        line = await loop.run_in_executor(None, input, "request> ")
        p = parse_full(line)
        if p and p[0] not in IMMEDIATE and p[0] != "start":
            await queue.put(Request(p[1], reply, line, action=p[0], arg=p[2]))
        else:
            print(help_text())


def allowed_chats() -> set[int]:
    """TELEGRAM_ALLOWED_CHATS=123,456. Empty = nobody (default-deny; the venue is crowded)."""
    raw = os.environ.get("TELEGRAM_ALLOWED_CHATS", "")
    return {int(x) for x in raw.replace(" ", "").split(",") if x.lstrip("-").isdigit()}


class Telegram:
    """Long-polls the Bot API. Everything sent goes through ONE background thread, so
    `reply()` never blocks the event loop mid-motion and messages keep their order.

    on_stop: async callable for /stop.  status: callable -> str for /status.
    """

    def __init__(self, token: str | None = None, *, on_stop=None, status=None):
        self.token = token or os.environ["TELEGRAM_BOT_TOKEN"]
        self.offset = 0
        self.allowed = allowed_chats()
        self.on_stop, self.status = on_stop, status
        self._sender = ThreadPoolExecutor(max_workers=1, thread_name_prefix="tg-send")

    # --- low level ----------------------------------------------------------------------
    def _call(self, method: str, **params) -> dict:
        url = f"https://api.telegram.org/bot{self.token}/{method}"
        data = urllib.parse.urlencode(params).encode()
        with urllib.request.urlopen(url, data=data, timeout=40) as r:
            return json.loads(r.read())

    def _safe(self, fn, *a):
        try:
            fn(*a)
        except Exception as e:  # never let a failed reply kill anything
            print(f"[telegram] send failed: {type(e).__name__}: {e}")

    def _send_now(self, chat_id: int, text: str, buttons: list[str] | None = None) -> None:
        params = dict(chat_id=chat_id, text=text[:4000])
        if buttons:  # one row of tap-able buttons; a tap sends the button text back as a command
            params["reply_markup"] = json.dumps({"inline_keyboard": [
                [{"text": b, "callback_data": b[:64]} for b in buttons]]})
        self._call("sendMessage", **params)

    def _photo_now(self, chat_id: int, jpeg: bytes, caption: str) -> None:
        boundary = uuid.uuid4().hex
        parts = []
        for k, v in (("chat_id", str(chat_id)), ("caption", caption[:1000])):
            parts.append(f'--{boundary}\r\nContent-Disposition: form-data; name="{k}"\r\n\r\n{v}\r\n'.encode())
        parts.append(f'--{boundary}\r\nContent-Disposition: form-data; name="photo"; filename="cam.jpg"\r\n'
                     f"Content-Type: image/jpeg\r\n\r\n".encode() + jpeg + b"\r\n")
        body = b"".join(parts) + f"--{boundary}--\r\n".encode()
        req = urllib.request.Request(f"https://api.telegram.org/bot{self.token}/sendPhoto", data=body,
                                     headers={"Content-Type": f"multipart/form-data; boundary={boundary}"})
        with urllib.request.urlopen(req, timeout=40) as r:
            r.read()

    # --- what the brain uses (all non-blocking) -------------------------------------------
    def send(self, chat_id: int, text: str, buttons: list[str] | None = None) -> None:
        self._sender.submit(self._safe, self._send_now, chat_id, text, buttons)

    def send_photo(self, chat_id: int, jpeg: bytes, caption: str = "") -> None:
        self._sender.submit(self._safe, self._photo_now, chat_id, jpeg, caption)

    def notify(self, text: str) -> None:
        """Message every allowed chat (used for phone events)."""
        for chat in self.allowed:
            self.send(chat, text)

    def _publish_menu(self) -> None:
        """The '/' menu in Telegram's input box."""
        cmds = [{"command": "charge", "description": "full charge cycle for a phone"}]
        cmds += [{"command": c.name, "description": c.help[:250]} for c in manual.COMMANDS.values()]
        cmds += [{"command": k, "description": v[2]} for k, v in SCRIPTED.items()]
        cmds += [{"command": k, "description": v} for k, v in IMMEDIATE.items()]
        self._safe(lambda: self._call("setMyCommands", commands=json.dumps(cmds)))

    # --- polling ----------------------------------------------------------------------
    async def source(self, queue: asyncio.Queue) -> None:
        loop = asyncio.get_running_loop()
        await loop.run_in_executor(None, self._publish_menu)
        if not self.allowed:
            print("[telegram] TELEGRAM_ALLOWED_CHATS is empty: ignoring everyone. "
                  "Message the bot, then copy your chat id from the line printed below.")
        print(f"[telegram] polling, {len(self.allowed)} allowed chat(s)")
        while True:
            try:
                res = await loop.run_in_executor(None, lambda: self._call(
                    "getUpdates", offset=self.offset, timeout=30,
                    allowed_updates=json.dumps(["message", "callback_query"])))
            except Exception as e:  # Wi-Fi blip, Telegram 5xx: wait and retry
                print(f"[telegram] poll failed ({type(e).__name__}: {e}); retrying in 3 s")
                await asyncio.sleep(3)
                continue
            for upd in res.get("result", []):
                self.offset = upd["update_id"] + 1
                if "callback_query" in upd:             # a button tap
                    cq = upd["callback_query"]
                    chat = (cq.get("message") or {}).get("chat", {}).get("id")
                    who, text = cq.get("from", {}), cq.get("data") or ""
                    self._sender.submit(self._safe, lambda i=cq["id"]: self._call(
                        "answerCallbackQuery", callback_query_id=i))
                else:
                    msg = upd.get("message") or {}
                    chat, who, text = msg.get("chat", {}).get("id"), msg.get("from", {}), msg.get("text") or ""
                if chat is None:
                    continue
                if chat not in self.allowed:
                    print(f"[telegram] ignored chat {chat} (@{who.get('username')}, "
                          f"{who.get('first_name')}): {text[:40]!r}  -> add to TELEGRAM_ALLOWED_CHATS")
                    continue
                await self._handle(queue, chat, text.strip())

    async def _scripted(self, action: str, reply) -> None:
        """Run a real-arm script as a child process and send its key lines back."""
        import sys
        from pathlib import Path
        script, args, what = SCRIPTED[action]
        root = Path(__file__).resolve().parent.parent
        reply(f"On it: {what} ...")
        proc = await asyncio.create_subprocess_exec(
            sys.executable, "-u", str(root / script), *args, cwd=str(root),
            env={**os.environ, "CHARGER_SIM": "0"},
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT, stdin=asyncio.subprocess.DEVNULL)
        keep = ("ALIGNED", "GRABBED", "search: wrist sees", "at ready", "failed", "stopped", "not found", "==",
                "CYCLE DONE", "charger on the phone", "teach these",
                "couldn't", "holding", "lost", "coarse")
        async for raw in proc.stdout:
            line = raw.decode(errors="replace").strip()
            print(f"[{action}] {line}")
            if any(k in line for k in keep):
                reply(f"🦾 {line[:300]}")
        code = await proc.wait()
        reply(f"/{action} {'done' if code == 0 else 'stopped (code %d)' % code}.")

    async def _handle(self, queue: asyncio.Queue, chat: int, text: str) -> None:
        def reply(t, buttons=None, c=chat):
            self.send(c, t, buttons)

        def photo(jpeg, caption="", c=chat):
            self.send_photo(c, jpeg, caption)

        p = parse_full(text)
        if p is None:
            reply("I didn't get that.\n\n" + help_text())
            return
        action, phone, arg = p
        if action == "stop":
            reply("Stopping the arm.")
            if self.on_stop:
                await self.on_stop()
        elif action == "status":
            reply(self.status() if self.status else f"{queue.qsize()} request(s) waiting")
        elif action in ("help", "start"):
            reply(help_text())
        elif action in SCRIPTED:
            asyncio.create_task(self._scripted(action, reply))
        else:
            ahead = queue.qsize()
            reply(f"OK: /{action}{' ' + (phone or arg) if (phone or arg) else ''}"
                  + (f" (after {ahead} queued job{'s' if ahead != 1 else ''})" if ahead else ""))
            await queue.put(Request(phone, reply, text, action=action, photo=photo, arg=arg))
