"""Bridge: our MuJoCo charging table <-> the RUA station.

How it is composed
------------------
RUA's station does the robotics (IK, trajectory, limits, leases); it does NOT simulate.
For a simulator profile it opens a Unix socket per arm (<work-dir>/arm.plant.sock) and,
every control cycle (50 Hz), sends a *step*: joint position targets + gripper angle + how
many seconds to advance. We are the "plant" on the other end:

    station --step(targets, dt)--> plant.py: set actuator ctrl, mj_step N times
    station <--state(q, qd, effort)-- plant.py

Cameras use a second socket (<work-dir>/scene.camera.sock): the station asks for a camera
name, we render that MuJoCo camera to JPEG between physics steps (camera_server.py is
RUA's example server, Apache-2.0).

On the real arm the same station talks to the Feetech servos instead, and the cameras are
USB. Our charger code only ever talks to the station, so it cannot tell the difference.

Run (after `rua serve ... --work-directory /tmp/rua-charger`):
    python sim/plant.py /tmp/rua-charger
"""
from __future__ import annotations

import argparse
import io
import os
import sys
import json
import threading
import time
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl") if sys.platform.startswith("linux") else None

import mujoco  # noqa: E402
from PIL import Image  # noqa: E402

from hebbian_rua.simulator import PlantConnection, PlantDisconnected, SimState  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
from camera_server import CAMERA_SOCKET_NAME, CameraServer  # noqa: E402
from scene import OVERVIEW_CAMERA, SCENE_WRIST_CAMERA, WRIST_CAMERA, build  # noqa: E402

ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
GRIPPER = "gripper"
FRAME_W, FRAME_H = 1280, 960   # like a 720p+ webcam; ArUco needs the pixels


class Plant:
    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.m, self.d = model, data
        self.qadr = [int(model.joint(j).qposadr[0]) for j in ARM_JOINTS]
        self.vadr = [int(model.joint(j).dofadr[0]) for j in ARM_JOINTS]
        self.act = [int(model.actuator(j).id) for j in ARM_JOINTS]
        self.g_qadr = int(model.joint(GRIPPER).qposadr[0])
        self.g_act = int(model.actuator(GRIPPER).id)
        all_act = [*self.act, self.g_act]
        self.saved_gains = {a: (model.actuator_gainprm[a].copy(), model.actuator_biasprm[a].copy())
                            for a in all_act}
        self.powered = True
        self.sim_time = 0.0

    def state(self) -> SimState:
        d = self.d
        return SimState(
            positions=[float(d.qpos[a]) for a in self.qadr],
            velocities=[float(d.qvel[a]) for a in self.vadr],
            efforts=[abs(float(d.actuator_force[a])) for a in self.act],
            gripper_angle=float(d.qpos[self.g_qadr]),
        )

    def set_power(self, on: bool) -> None:
        if on == self.powered:
            return
        for a, (gain, bias) in self.saved_gains.items():
            self.m.actuator_gainprm[a] = gain if on else 0
            self.m.actuator_biasprm[a] = bias if on else 0
        self.powered = on

    def step(self, positions, gripper_angle, seconds, powered) -> None:
        self.set_power(powered)
        if powered:
            for a, q in zip(self.act, positions, strict=True):
                self.d.ctrl[a] = q
            if gripper_angle is not None:
                self.d.ctrl[self.g_act] = gripper_angle
        n = max(1, round(seconds / self.m.opt.timestep))
        for _ in range(n):
            mujoco.mj_step(self.m, self.d)
        self.sim_time += n * self.m.opt.timestep


def serve(work_dir: Path, *, checkerboard: bool = False, on_step=None) -> None:
    model, data = build(checkerboard=checkerboard)
    plant = Plant(model, data)
    renderer: dict[str, mujoco.Renderer] = {}
    views = {OVERVIEW_CAMERA: OVERVIEW_CAMERA, WRIST_CAMERA: SCENE_WRIST_CAMERA}

    def render(camera: str) -> bytes:
        # Runs on the physics thread (GL context lives there).
        if "r" not in renderer:
            renderer["r"] = mujoco.Renderer(model, FRAME_H, FRAME_W)
        r = renderer["r"]
        r.update_scene(data, camera=views[camera])
        buf = io.BytesIO()
        Image.fromarray(r.render()).save(buf, format="JPEG", quality=85)
        return buf.getvalue()

    render(OVERVIEW_CAMERA)      # warm up GL before the station starts asking
    cameras = CameraServer(work_dir / CAMERA_SOCKET_NAME, sorted(views), render)
    plant.camera_busy = cameras.busy   # lets the recorder step aside while a frame is owed
    print(f"[plant] cameras {sorted(views)} on {work_dir / CAMERA_SOCKET_NAME}", flush=True)
    try:
        with PlantConnection.connect(work_dir, "arm", timeout_seconds=60) as link:
            link.send_hello([*ARM_JOINTS, GRIPPER], plant.state())
            print("[plant] connected to station", flush=True)
            while True:
                step = link.read_step()
                plant.step(step.positions, step.gripper_angle, step.seconds, step.powered)
                cameras.serve_pending()
                if on_step is not None:
                    on_step(plant)
                link.send_state(plant.state())
    except (PlantDisconnected, BrokenPipeError, ConnectionResetError):
        print("[plant] station disconnected", flush=True)
    finally:
        cameras.close()
        if "r" in renderer:
            renderer["r"].close()


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("work_dir", type=Path)
    p.add_argument("--checkerboard", action="store_true", help="add a calibration mat")
    p.add_argument("--record", action="store_true", help="keep frames for a demo GIF (see save_gif)")
    a = p.parse_args()

    # Ground truth for tests (never used by the charger itself): body poses -> JSON, 5 Hz.
    truth_path = a.work_dir / "sim_truth.json"
    last = [0.0]

    reset_flag = a.work_dir / "reset_adapter"
    home = {}

    def write_truth(plant: Plant) -> None:
        m, d = plant.m, plant.d
        adr = int(m.joint("adapter_free").qposadr[0]); vadr = int(m.joint("adapter_free").dofadr[0])
        if not home:
            home["q"] = d.qpos[adr:adr + 7].copy()
        if reset_flag.exists():              # tests: put the adapter back in the dock
            reset_flag.unlink()
            d.qpos[adr:adr + 7] = home["q"]; d.qvel[vadr:vadr + 6] = 0
            mujoco.mj_forward(m, d)
        now = time.monotonic()
        if now - last[0] < 0.2:
            return
        last[0] = now
        bodies = ["adapter", *[m.body(i).name for i in range(m.nbody) if m.body(i).name.startswith("phone_")]]
        truth = {"t": plant.sim_time,
                 "bodies": {b: {"pos": d.body(b).xpos.tolist(), "quat": d.body(b).xquat.tolist()} for b in bodies},
                 "block_top": d.site("block_top").xpos.tolist(),
                 "gripperframe": d.site("gripperframe").xpos.tolist()}
        tmp = truth_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(truth))
        tmp.replace(truth_path)

    # Optional recording for demos: a 3/4 view + the overhead camera + the demo's caption and
    # chat (sim/overlay.py) at 10 fps of sim time. Written as a GIF when <work_dir>/save_gif
    # appears; its text = output path, optionally followed by a frame step ("out.gif 3").
    from overlay import compose, read_caption  # noqa: E402

    rec = {"frames": [], "next": 0.0, "r": None, "cap": {}, "cap_t": 0.0}
    gif_flag = a.work_dir / "save_gif"
    cap_path = a.work_dir / "caption.json"

    def record(plant: Plant) -> None:
        if not a.record:
            return
        if (a.work_dir / "rec_start").exists():     # demo start: drop the idle frames
            (a.work_dir / "rec_start").unlink()
            rec["frames"] = []
        if getattr(plant, "camera_busy", lambda: False)():
            return   # a camera request is waiting: serve it first, skip this recording frame
        if plant.sim_time >= rec["next"]:
            rec["next"] = plant.sim_time + 0.1
            if rec["r"] is None:
                rec["r"] = mujoco.Renderer(plant.m, 450, 600)
                rec["ro"] = mujoco.Renderer(plant.m, 150, 200)
                rec["cam"] = mujoco.MjvCamera()
                rec["cam"].lookat[:] = [0.17, 0.0, 0.03]; rec["cam"].distance = 0.62
                rec["cam"].azimuth = 205; rec["cam"].elevation = -38
            now = time.monotonic()
            if now - rec["cap_t"] > 0.3:
                rec["cap"], rec["cap_t"] = read_caption(cap_path), now
            rec["r"].update_scene(plant.d, camera=rec["cam"])
            scene = Image.fromarray(rec["r"].render())
            rec["ro"].update_scene(plant.d, camera=OVERVIEW_CAMERA)
            over = Image.fromarray(rec["ro"].render())
            rec["frames"].append((scene, over, rec["cap"]))   # composed at save time (cheap here)
        if gif_flag.exists():
            words = gif_flag.read_text().split()
            gif_flag.unlink()
            out = Path(words[0] if words else "outputs/sim_run.gif")
            step = int(words[1]) if len(words) > 1 else 2
            frames = rec["frames"][::step]
            rec["frames"] = []

            def write() -> None:   # off the physics thread: the station times out after 5 s
                out.parent.mkdir(parents=True, exist_ok=True)
                pal = [compose(*f).convert("P", palette=Image.Palette.ADAPTIVE, colors=128) for f in frames]
                pal[0].save(out, save_all=True, append_images=pal[1:], duration=200, loop=0,
                            optimize=True)
                print(f"[plant] wrote {out} ({len(frames)} frames)", flush=True)
            if frames:
                threading.Thread(target=write, daemon=True).start()

    def on_step(plant: Plant) -> None:
        write_truth(plant)
        record(plant)

    serve(a.work_dir, checkerboard=a.checkerboard, on_step=on_step)
