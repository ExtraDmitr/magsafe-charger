"""Phones report their own charging state (iPhone Shortcuts automation -> HTTP -> here).

Why: a phone knows for sure when MagSafe power arrives. Its "Charger connected" automation
is a better attach check than the camera, so the brain can skip the visual check.

Why HTTP and not Telegram: a Shortcut can only post AS the bot (Bot API sendMessage), and a
bot never receives its own messages. So the Shortcut calls this tiny server directly:

    GET http://<mac-ip>:8790/phone?token=<PHONE_EVENT_TOKEN>&phone=B&event=charging&battery=57
    event = charging | not_charging | battery        (battery is optional, 0-100)

Data flow:  Shortcut -> serve() -> STATUS[phone] (latest event) -> check_phone_ack() waits
on it after the arm places the charger; on_event also forwards a notice to Telegram.
"""
from __future__ import annotations

import asyncio
import os
import time
import urllib.parse
from dataclasses import dataclass
from typing import Callable

from . import config as C

EVENTS = {"charging", "not_charging", "battery"}


@dataclass
class PhoneStatus:
    charging: bool | None = None   # None = never heard from this phone
    battery: int | None = None
    t: float = 0.0                 # time.time() of the last charging/not_charging event


STATUS: dict[str, PhoneStatus] = {}
_changed = asyncio.Event()


def record(phone: str, event: str, battery: int | None) -> PhoneStatus:
    s = STATUS.setdefault(phone, PhoneStatus())
    if battery is not None:
        s.battery = battery
    if event in ("charging", "not_charging"):
        s.charging, s.t = event == "charging", time.time()
    _changed.set()
    return s


def summary() -> str:
    if not STATUS:
        return "no phone has reported yet"
    return ", ".join(f"{p}: {'charging' if s.charging else 'not charging' if s.charging is False else '?'}"
                     f"{f' {s.battery}%' if s.battery is not None else ''}" for p, s in sorted(STATUS.items()))


async def check_phone_ack(robot, table, phone_pose, log) -> bool:
    """Drop-in for checks.adapter_on_phone_aruco: wait until the phone itself says
    'charging' (an event newer than the start of this check), or time out."""
    phone, since = phone_pose.name, time.time() - C.PHONE_ACK_GRACE
    deadline = time.monotonic() + C.PHONE_ACK_TIMEOUT
    while time.monotonic() < deadline:
        s = STATUS.get(phone)
        if s and s.charging and s.t >= since:
            log(f"check: phone {phone} reports charging ({s.battery}%)")
            return True
        _changed.clear()
        try:
            await asyncio.wait_for(_changed.wait(), timeout=max(0.1, deadline - time.monotonic()))
        except asyncio.TimeoutError:
            break
    log(f"check: no 'charging' from phone {phone} within {C.PHONE_ACK_TIMEOUT:.0f} s")
    return False


def _response(code: int, text: str) -> bytes:
    body = text.encode()
    return (f"HTTP/1.1 {code} {'OK' if code == 200 else 'Error'}\r\nContent-Type: text/plain\r\n"
            f"Content-Length: {len(body)}\r\nConnection: close\r\n\r\n").encode() + body


async def serve(on_event: Callable[[str, str, PhoneStatus], None] | None = None,
                port: int = C.PHONE_EVENT_PORT) -> None:
    """Run the event server forever. Needs PHONE_EVENT_TOKEN; without it, refuse to start."""
    token = os.environ.get("PHONE_EVENT_TOKEN")
    if not token:
        print("[phone] PHONE_EVENT_TOKEN not set: phone events disabled")
        return

    async def handle(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        try:
            line = (await asyncio.wait_for(reader.readline(), 5)).decode(errors="replace")
            while (await asyncio.wait_for(reader.readline(), 5)) not in (b"\r\n", b"\n", b""):
                pass                                    # skip headers
            parts = line.split()
            url = urllib.parse.urlparse(parts[1] if len(parts) > 1 else "/")
            q = {k: v[0] for k, v in urllib.parse.parse_qs(url.query).items()}
            phone, event = q.get("phone", "").strip().upper(), q.get("event", "").strip().lower()
            if url.path != "/phone" or q.get("token") != token:
                writer.write(_response(403, "forbidden"))
            elif phone not in C.PHONES or event not in EVENTS:
                writer.write(_response(400, f"phone must be one of {sorted(C.PHONES)}, event one of {sorted(EVENTS)}"))
            else:
                b = q.get("battery", "").strip().rstrip("%")
                battery = int(float(b)) if b.replace(".", "", 1).isdigit() else None
                s = record(phone, event, battery)
                print(f"[phone] {phone} {event} battery={battery}")
                if on_event:
                    on_event(phone, event, s)
                writer.write(_response(200, "ok"))
            await writer.drain()
        except Exception as e:  # a bad request must never take the server down
            print(f"[phone] bad request: {type(e).__name__}: {e}")
        finally:
            writer.close()

    server = await asyncio.start_server(handle, "0.0.0.0", port)
    print(f"[phone] listening on :{port} (GET /phone?token=...&phone=X&event=charging)")
    async with server:
        await server.serve_forever()
