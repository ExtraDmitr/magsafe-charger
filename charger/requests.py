"""Where charge requests come from: Telegram, or the keyboard for testing.

Both produce the same thing, a Request(phone, chat), into one asyncio.Queue, and get a
`reply(text)` callback. The brain never knows which one it was.

Telegram: create a bot with @BotFather, put the token in TELEGRAM_BOT_TOKEN. Each phone
owner sends `/charge A` (L0: fixed command). Plain HTTPS long-polling, no extra library.
Untested against the real Telegram API from here (no token in the cloud); the keyboard
source is what the sim tests use.
"""
from __future__ import annotations

import asyncio
import json
import os
import re
import urllib.parse
import urllib.request
from dataclasses import dataclass
from typing import Callable

from . import config as C


@dataclass
class Request:
    phone: str
    reply: Callable[[str], None]
    text: str = ""


def parse_command(text: str) -> str | None:
    """L0 parser: '/charge A' or 'charge b' -> 'A'. L-later swaps in Gemini free text."""
    m = re.match(r"^/?charge\s+([A-Za-z])\b", text.strip(), re.I)
    if m and m.group(1).upper() in C.PHONES:
        return m.group(1).upper()
    return None


async def keyboard_source(queue: asyncio.Queue) -> None:
    loop = asyncio.get_running_loop()
    while True:
        line = await loop.run_in_executor(None, input, "request> ")
        phone = parse_command(line)
        if phone:
            await queue.put(Request(phone, lambda t: print("[reply]", t), line))
        else:
            print(f"say e.g. 'charge A' (phones: {', '.join(C.PHONES)})")


class Telegram:
    def __init__(self, token: str | None = None):
        self.token = token or os.environ["TELEGRAM_BOT_TOKEN"]
        self.offset = 0

    def _call(self, method: str, **params) -> dict:
        url = f"https://api.telegram.org/bot{self.token}/{method}"
        data = urllib.parse.urlencode(params).encode()
        with urllib.request.urlopen(url, data=data, timeout=40) as r:
            return json.loads(r.read())

    def send(self, chat_id: int, text: str) -> None:
        self._call("sendMessage", chat_id=chat_id, text=text)

    async def source(self, queue: asyncio.Queue) -> None:
        loop = asyncio.get_running_loop()
        while True:
            res = await loop.run_in_executor(
                None, lambda: self._call("getUpdates", offset=self.offset, timeout=30))
            for upd in res.get("result", []):
                self.offset = upd["update_id"] + 1
                msg = upd.get("message") or {}
                chat, text = msg.get("chat", {}).get("id"), msg.get("text", "")
                if chat is None:
                    continue
                phone = parse_command(text)
                reply = (lambda c: (lambda t: self.send(c, t)))(chat)
                if phone:
                    reply(f"Got it: phone {phone} is in the queue ({queue.qsize()} ahead).")
                    await queue.put(Request(phone, reply, text))
                else:
                    reply(f"Send '/charge A' (phones: {', '.join(C.PHONES)}).")
