"""Live camera page with ArUco overlay: http://127.0.0.1:8095  (read-only, nothing moves).

    uv run python scripts/live_view.py            # overview + wrist, ~4 fps each

Pulls JPEGs from the RUA station (camera names from charger/config.py, real arm by default),
draws detected markers (green box + id + side in px), and serves them as MJPEG streams.
Local only (127.0.0.1). Ctrl-C to stop.
"""
from __future__ import annotations

import asyncio
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
os.environ.setdefault("CHARGER_SIM", "0")
from hebbian_rua.client.station_client import StationClient  # noqa: E402

from charger import config as C  # noqa: E402
from charger.perception.table import detect_markers  # noqa: E402

PORT = int(os.environ.get("LIVE_VIEW_PORT", "8095"))
CAMS = [C.OVERHEAD_CAMERA, C.WRIST_CAMERA]
latest: dict[str, bytes] = {}


def annotate(jpeg: bytes, cam: str) -> bytes:
    img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    markers = detect_markers(img)
    for k, m in markers.items():
        c = m.corners.astype(int)
        cv2.polylines(img, [c], True, (0, 255, 0), 3)
        side = np.mean([np.linalg.norm(m.corners[i] - m.corners[(i + 1) % 4]) for i in range(4)])
        x, y = int(m.center_px[0]), int(m.center_px[1])
        cv2.putText(img, f"{k} ({side:.0f}px)", (x + 12, y - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5)
        cv2.putText(img, f"{k} ({side:.0f}px)", (x + 12, y - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
    label = f"{cam}  {time.strftime('%H:%M:%S')}  markers: {sorted(markers) or 'none'}"
    cv2.putText(img, label, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 0), 5)
    cv2.putText(img, label, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()


async def grab_loop():
    async with StationClient() as st:
        while True:
            for cam in CAMS:
                try:
                    latest[cam] = annotate((await st.camera_jpeg(cam)).jpeg, cam)
                except Exception as e:
                    print(f"{cam}: {type(e).__name__}: {str(e)[:120]}")
            await asyncio.sleep(0.25)


PAGE = ("<html><head><title>Cameras</title></head><body style='background:#111;color:#eee;font-family:sans-serif'>"
        "<h3>Live cameras + ArUco (read-only)</h3>"
        + "".join(f"<div><b>{c}</b><br><img src='/{c}.mjpg' style='max-width:100%'></div>" for c in CAMS)
        + "</body></html>").encode()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self.send_response(200); self.send_header("Content-Type", "text/html"); self.end_headers()
            self.wfile.write(PAGE); return
        cam = self.path.strip("/").removesuffix(".mjpg")
        if cam not in CAMS:
            self.send_error(404); return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                f = latest.get(cam)
                if f:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(f)).encode() + b"\r\n\r\n" + f + b"\r\n")
                time.sleep(0.25)
        except (BrokenPipeError, ConnectionResetError):
            pass


if __name__ == "__main__":
    threading.Thread(target=lambda: asyncio.run(grab_loop()), daemon=True).start()
    print(f"open http://127.0.0.1:{PORT}  (Ctrl-C to stop)")
    try:
        ThreadingHTTPServer(("127.0.0.1", PORT), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
