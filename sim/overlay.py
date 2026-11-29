"""Demo frame layout for recordings: 3/4 scene view + overhead camera + chat + caption.

The demo script (scripts/demo_sim.py) writes <work_dir>/caption.json whenever its step
changes; plant.py --record reads it and calls compose() for every recorded frame. Pure
PIL, no GL here, so it is easy to restyle without touching the physics.

caption.json:
    {"step": "3/9", "title": "Grab the charger from the dock", "detail": "...",
     "brain": "L0 script", "chat": [{"from": "user"|"bot", "text": "..."}]}
"""
from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

W, H = 800, 450          # whole frame
SCENE_W = 600            # left: 3/4 view, 600 x 450
SIDE_W = W - SCENE_W     # right: overhead inset + chat
INSET_H = 150

INK = (26, 26, 26)
MUTED = (110, 110, 110)
PANEL = (246, 246, 244)
USER_BUBBLE = (198, 220, 255)
BOT_BUBBLE = (255, 255, 255)
ACCENT = (102, 49, 215)

_FONT_CANDIDATES = [
    "/usr/share/fonts/opentype/inter/Inter-{w}.otf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans{d}.ttf",
    "/System/Library/Fonts/Supplemental/Arial{a}.ttf",
    "/Library/Fonts/Arial{a}.ttf",
]


@lru_cache(maxsize=None)
def font(size: int, bold: bool = False):
    for pattern in _FONT_CANDIDATES:
        path = pattern.format(w="Bold" if bold else "Regular", d="-Bold" if bold else "",
                              a=" Bold" if bold else "")
        if Path(path).exists():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size=size)


def read_caption(path: Path) -> dict:
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {}


def _wrap(draw: ImageDraw.ImageDraw, text: str, f, width: int) -> list[str]:
    lines, line = [], ""
    for word in text.split():
        trial = f"{line} {word}".strip()
        if draw.textlength(trial, font=f) <= width:
            line = trial
        else:
            if line:
                lines.append(line)
            line = word
    if line:
        lines.append(line)
    return lines


def compose(scene: Image.Image, overhead: Image.Image | None, cap: dict) -> Image.Image:
    frame = Image.new("RGB", (W, H), PANEL)
    frame.paste(scene.resize((SCENE_W, H)), (0, 0))
    d = ImageDraw.Draw(frame, "RGBA")

    # Caption strip over the bottom of the scene view.
    if cap.get("title"):
        d.rectangle([0, H - 62, SCENE_W, H], fill=(20, 20, 20, 200))
        d.text((16, H - 54), f"{cap.get('step', '')}  {cap['title']}", font=font(19, True), fill="white")
        if cap.get("detail"):
            d.text((16, H - 27), cap["detail"], font=font(14), fill=(220, 220, 220))
    if cap.get("brain"):
        tag = cap["brain"]
        tw = d.textlength(tag, font=font(13, True))
        d.rounded_rectangle([12, 12, 12 + tw + 18, 38], 8, fill=(255, 255, 255, 230))
        d.text((21, 17), tag, font=font(13, True), fill=ACCENT)

    # Overhead camera inset.
    x0 = SCENE_W
    if overhead is not None:
        frame.paste(overhead.resize((SIDE_W, INSET_H)), (x0, 0))
        d.rectangle([x0 + 6, 6, x0 + 116, 24], fill=(255, 255, 255, 220))
        d.text((x0 + 11, 8), "overhead camera", font=font(11), fill=INK)

    # Chat panel: newest messages at the bottom, like a phone.
    d.rectangle([x0, INSET_H, W, H], fill=(233, 238, 244))
    d.text((x0 + 10, INSET_H + 8), "Telegram  ·  charger bot", font=font(12, True), fill=INK)
    y = H - 10
    for msg in reversed(cap.get("chat", [])[-6:]):
        user = msg.get("from") == "user"
        f = font(12)
        lines = _wrap(d, msg.get("text", ""), f, SIDE_W - 50)
        h = 8 + 15 * len(lines)
        y0 = y - h
        if y0 < INSET_H + 30:
            break
        bx0, bx1 = (x0 + 36, W - 8) if user else (x0 + 8, W - 36)
        d.rounded_rectangle([bx0, y0, bx1, y], 8, fill=USER_BUBBLE if user else BOT_BUBBLE)
        for i, line in enumerate(lines):
            d.text((bx0 + 8, y0 + 4 + 15 * i), line, font=f, fill=INK)
        y = y0 - 6
    return frame
