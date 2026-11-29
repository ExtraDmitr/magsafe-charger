"""The charging table in MuJoCo: the v5 MagSafe arm, the adapter in its dock, two phones
and an overhead camera.

How it is composed
------------------
models/so101_magsafe/scene_magsafe.xml is the arm with the printed v5 jaws, the adapter
(free body) and the dock curbs, exactly as in the CAD sandbox. build_spec() loads it with
MjSpec and adds what the charging task needs on top:

  * two phones lying back-up, fixed to the table, each with an ArUco sticker
  * a magnet on each phone: an *adhesion actuator* on the phone body, always on, so the
    adapter's base sticks when it touches the phone back (about 10 N, like a real MagSafe)
  * an ArUco sticker on the adapter's top recess
  * an overhead camera ("overview") looking straight down, image up = world +X
  * optional checkerboard mat to test the camera calibration code

All task numbers (phone poses, dock, sizes) live in charger/config.py, so the sim and the
real table share one source of truth.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from charger import config as C  # noqa: E402

ARM_XML = ROOT / "sim" / "models" / "so101_magsafe" / "scene_magsafe.xml"
GEN = ROOT / "sim" / "models" / "generated"

OVERVIEW_CAMERA = "overview"   # names the station sees (camera socket)
WRIST_CAMERA = "wrist"
SCENE_WRIST_CAMERA = "wrist_cam"  # name inside the MJCF


def _quat_z(yaw: float) -> list[float]:
    return [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]


def _marker_png(marker_id: int, pixels: int = 200) -> Path:
    """ArUco 4x4_50 marker with a white border, saved once as PNG for a MuJoCo texture."""
    import cv2

    GEN.mkdir(parents=True, exist_ok=True)
    path = GEN / f"aruco_4x4_{marker_id}.png"
    if not path.exists():
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        inner = cv2.aruco.generateImageMarker(dictionary, marker_id, pixels)
        border = pixels // 6
        img = cv2.copyMakeBorder(inner, border, border, border, border,
                                 cv2.BORDER_CONSTANT, value=255)
        cv2.imwrite(str(path), cv2.cvtColor(img, cv2.COLOR_GRAY2RGB))
    return path


def _checker_png(squares: int = 8, pixels: int = 64) -> Path:
    GEN.mkdir(parents=True, exist_ok=True)
    path = GEN / f"checker_{squares}.png"
    if not path.exists():
        import cv2
        tile = np.indices((squares, squares)).sum(axis=0) % 2
        img = np.kron(tile, np.ones((pixels, pixels))).astype(np.uint8) * 255
        cv2.imwrite(str(path), cv2.cvtColor(img, cv2.COLOR_GRAY2RGB))
    return path


def _sticker(spec: mujoco.MjSpec, body, name: str, marker_id: int, size: float,
             pos: list[float]) -> None:
    tex = spec.add_texture(name=f"tex_{name}", type=mujoco.mjtTexture.mjTEXTURE_2D,
                           file=str(_marker_png(marker_id)))
    mat = spec.add_material(name=f"mat_{name}")
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex.name
    body.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX,
                  size=[size / 2, size / 2, 0.0002], pos=pos, material=mat.name,
                  contype=0, conaffinity=0, group=1, mass=0)


def build_spec(*, checkerboard: bool = False) -> mujoco.MjSpec:
    spec = mujoco.MjSpec.from_file(str(ARM_XML))
    world = spec.worldbody

    # Overhead camera: looks down (-Z), image x = world -Y, image up = world +X.
    cx, cy, cz = C.OVERHEAD_CAMERA_POS
    world.add_camera(name=OVERVIEW_CAMERA, pos=[cx, cy, cz],
                     xyaxes=[0, -1, 0, 1, 0, 0], fovy=C.OVERHEAD_CAMERA_FOVY_DEG)
    world.add_light(pos=[0.2, 0.0, 1.5], dir=[0, 0, -1],
                    diffuse=[0.6, 0.6, 0.6])

    # Phones: back up, magnet = adhesion actuator on the phone body.
    L, W, T = C.PHONE_SIZE
    for phone in C.PHONES.values():
        x, y, yaw = phone.pose
        body = world.add_body(name=f"phone_{phone.name}", pos=[x, y, 0], quat=_quat_z(yaw))
        body.add_geom(name=f"phone_{phone.name}_case", type=mujoco.mjtGeom.mjGEOM_BOX,
                      size=[L / 2, W / 2, T / 2], pos=[0, 0, T / 2], rgba=phone.rgba,
                      friction=[0.8, 0.005, 0.0005], condim=4)
        # Sticker near the phone's bottom end (-X in the phone frame, where the cable goes).
        _sticker(spec, body, f"phone_{phone.name}_aruco", phone.aruco_id,
                 C.PHONE_MARKER_SIZE, [C.PHONE_MARKER_OFFSET[0], C.PHONE_MARKER_OFFSET[1], T + 0.0002])
        magnet = spec.add_actuator(name=f"magnet_{phone.name}", target=body.name,
                                   trntype=mujoco.mjtTrn.mjTRN_BODY)
        magnet.set_to_adhesion(gain=C.MAGNET_FORCE_N)
        magnet.ctrlrange = [0, 1]

    # ArUco on the adapter's top recess (block_top site).
    adapter = spec.body("adapter")
    top_z = spec.site("block_top").pos[2]
    _sticker(spec, adapter, "adapter_aruco", C.ADAPTER_ARUCO_ID, C.ADAPTER_MARKER_SIZE,
             [0, 0, top_z + 0.001])

    # Calibration anchors: ArUco markers flat on the table at known points.
    for marker_id, (ax, ay) in C.ANCHORS.items():
        _sticker(spec, world, f"anchor_{marker_id}", marker_id, C.ANCHOR_SIZE, [ax, ay, 0.0003])

    if checkerboard:
        tex = spec.add_texture(name="tex_checker", type=mujoco.mjtTexture.mjTEXTURE_2D,
                               file=str(_checker_png(C.CHECKER_SQUARES)))
        mat = spec.add_material(name="mat_checker")
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex.name
        s = C.CHECKER_SQUARES * C.CHECKER_SQUARE_M
        mx, my = C.CHECKER_CENTER
        world.add_geom(name="checker_mat", type=mujoco.mjtGeom.mjGEOM_BOX,
                       size=[s / 2, s / 2, 0.0002], pos=[mx, my, 0.0002],
                       material=mat.name, contype=0, conaffinity=0, group=1)
    return spec


def build(*, checkerboard: bool = False) -> tuple[mujoco.MjModel, mujoco.MjData]:
    model = build_spec(checkerboard=checkerboard).compile()
    model.vis.global_.offwidth, model.vis.global_.offheight = 1280, 960
    data = mujoco.MjData(model)
    for phone in C.PHONES.values():
        data.ctrl[model.actuator(f"magnet_{phone.name}").id] = 1.0   # magnets always on
    # Start from the arm's rest pose so the first frame matches a real arm on the table.
    for name, q in zip(C.JOINT_NAMES, C.REST_JOINTS):
        data.qpos[model.joint(name).qposadr[0]] = q
        data.ctrl[model.actuator(name).id] = q
    mujoco.mj_forward(model, data)
    return model, data


if __name__ == "__main__":
    import argparse
    import os

    os.environ.setdefault("MUJOCO_GL", "egl") if sys.platform.startswith("linux") else None
    from PIL import Image

    p = argparse.ArgumentParser(description="Render the charging table once.")
    p.add_argument("--checkerboard", action="store_true")
    p.add_argument("--out", default=str(ROOT / "outputs" / "scene_overview.png"))
    a = p.parse_args()
    m, d = build(checkerboard=a.checkerboard)
    Path(a.out).parent.mkdir(exist_ok=True)
    with mujoco.Renderer(m, 480, 640) as r:
        for cam in (OVERVIEW_CAMERA, SCENE_WRIST_CAMERA):
            r.update_scene(d, camera=cam)
            out = Path(a.out).with_name(Path(a.out).stem.replace("overview", cam) + ".png")
            Image.fromarray(r.render()).save(out)
            print("wrote", out)
