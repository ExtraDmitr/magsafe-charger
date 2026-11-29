# Orin survey ("yellow"), 2026-11-29 ~09:10

Read-only survey from the Mac via `ssh yellow` (= `jetson@100.104.243.102`, key login works).
Nothing on the Orin was changed. The arm was not touched.

## 1. System

| | |
|---|---|
| Hostname | `jetsonnano1`; guess: Orin Nano 8 GB (from the hostname, 7.4 GiB RAM, 6 cores, "Orin (nvgpu)") |
| OS | L4T R36.4.7 (JetPack 6.x), kernel 5.15.148-tegra, aarch64 |
| RAM | 7.4 GiB total, ~5.2 GiB free; swap 3.7 GiB |
| Disk | 227 GB NVMe, 151 GB free |
| GPU | CUDA 12.6, driver 540.4.0, idle (GR3D 11%) |
| Temp / power | ~49 C, 5.6 W at idle |
| Python | system `python3` 3.10.12 (too old for RUA, needs >=3.12); `uv` 0.13.9 in `~/.local/bin` |
| User groups | `jetson` is in `dialout` and `video` (serial + camera access OK without sudo) |

## 2. Devices: **nothing plugged in right now**

- No `/dev/ttyACM*`, `/dev/ttyUSB*`, `/dev/video*`, no `/dev/serial/by-id/`.
- `lsusb`: only the two internal USB hubs + Bluetooth. **No servo bus board, no cameras.**
- `v4l2-ctl` is not installed (it's apt package `v4l-utils`; needs Dmitrii's OK). Use
  `rua camera-devices` instead once cameras are plugged in.
- No udev rule for `/dev/so101-arm` (the stock profile expects that name, see 4).
- So: which port is the servo bus and which are cameras is **unknown until they're plugged in**.

## 3. Home, processes, ports

`~` is a shared, busy home dir (drone, UWB, ZED, ROS projects from other teams). Relevant bits:

| Path | What |
|---|---|
| `~/rua-v0.1.7` | RUA SDK at tag `v0.1.7` (detached HEAD, clean). Built: `target/release/hebbian-rua-server`. Its own `.venv` is Python 3.14. **Read-only for us.** |
| `~/so101-v0.1.7` | Hebbian's SO-101 setup/calibration tool (`setup/src/so101_setup/calibration.py`) |
| `~/rua-benchmark-20261124` | older RUA checkout (someone's benchmark) |
| `~/magsafe_charger_v0.1_rua017/` | **our project v0.1, copied 08:42 today.** `code/.venv` has Python 3.12, hebbian_rua, MuJoCo 4.0.1, OpenCV 5.1.0. `scripts/verify_rua017_sim.sh` already ran `tests/test_01_bridge.py` against a private station on port 8793 (outputs at 08:53). |
| `~/charge_shift_*` | another team's "ChargeShift" project (HUD, phone demo, simulator, teleop) |
| `~/.config/rua/so101-arm-configs/arms/` | **empty**: no registered arm |
| `~/.config/rua/gemini.env` | someone's Gemini key file (not opened) |
| `~/wt` | **does not exist**: no worktrees yet |

**Running right now (systemd services, start at boot, owned by ChargeShift):**

| Service | Process | Port |
|---|---|---|
| `chargeshift-rua` | `hebbian-rua-server serve` with the **MuJoCo sim** profile `examples/mujoco_sim/profiles/single.toml`, work dir `/run/chargeshift-mujoco` | **127.0.0.1:8792** (RUA default!) |
| `chargeshift-mujoco` | their sim plant `charge_shift_phone_demo/run_phone_sim.py` | Unix sockets |
| `chargeshift-sim-preview` | sim camera preview | 0.0.0.0:8091 |
| `chargeshift-hud` | uvicorn HUD | 0.0.0.0:8080 |
| `python-runner` | `~/python_runner/server.py` | 100.104.243.102:8765 |

The station on 8792 reports `robot: so101-mujoco`, arm `arm`, mode `holding`, `lease: None`.
Also listening: rustdesk (21118), ssh (22). Three other ssh sessions were logged in
(100.75.25.119, hughlaptop 100.103.1.122, and us).

## 4. The RUA SDK, how it is composed

Think of RUA as **one server process that owns the arm, plus thin clients that ask it to move**.

```
your agent (Python)                     hebbian_rua.StationClient  (HTTP to 127.0.0.1:8792)
        |                                         |
        v                                         v
hebbian-rua-server  "the station"  (Rust, target/release/)
  - reads a profile TOML (profiles/*.toml) = which robot, driver, limits, gains
  - Robot Use Compiler/Runtime: checks IK, joint limits, self-collision, table guard
  - lease: only one client at a time may move the arm (holding_lease)
  - spawns a "controller" subprocess per arm (50 Hz loop)
  - cameras: USB capture + optional LiveKit forwarding; JPEG snapshots by name
        |
        v  driver = "feetech" (real servo bus)   or   driver = "simulator" (Unix socket)
real SO-101 on /dev/so101-arm                      sim plant (MuJoCo Python) on arm.plant.sock
```

Folder map (top level, 2 levels):

- `server-core/`, `station/`, `station-access/`, `contracts/`: the Rust station; `contracts/` is the API types.
- `robot-geometry/`: FK/IK, joint limits, self-collision (Rust).
- `hebbian_rua/`: **Python package** (v0.1.7). `client/station_client.py` = `StationClient`,
  `client/llm/` = tool adapters for OpenAI / Claude / Gemini, `simulator/` = plant socket protocol.
  The heavy lifting is in a compiled native module `bindings/_native.abi3.so`.
- `profiles/`: station profiles (TOML, they `extends` each other):
  - `so101-description` → `so101-common` (control: 50 Hz, max joint speed 2.5 rad/s, accel 5, jerk 80,
    table guard z=0 ± 1 cm, hold limit 30 s, rest pose) → `so101` (real: `driver="feetech"`,
    `ports={arm="/dev/so101-arm"}`, `calibration_ids={arm="arm"}`, motors 1-5 + gripper 6,
    trip at 65 C, 10-13 V) or `so101-sim-only-no-real-arm` (`driver="simulator"`).
  - `so101-soft-gripper-camera-assembly`: TPU fingers + wrist camera geometry.
- `examples/mujoco_sim/`: Hebbian's sim plant (our `sim/plant.py` is based on it).
  `examples/python/`: `hello_robot.py`, `agent_quickstart.py`.
- `robots/so101/`: URDFs + STLs. `docs/`: getting-started, hardware, cameras, calibration, simulation.
- `livekit-cameras/`, `recordings/`, `typescript-client/`, `cli/`: media, recording, TS SDK, `rua` CLI.

**How the station is started** (from `docs/` + the running unit):
`rua serve --profile <name-or-path> [--profile-directory profiles] --work-directory DIR
[--http-address 127.0.0.1:PORT --media-address ...] [--camera NAME=DEVICE ...]
[--local-only-no-remote-cameras] [--no-recording]`.
For the real arm the docs say: write a local profile with
`extends = ["so101", "so101-soft-gripper-camera-assembly"]`, set
`ports = { arm = "/dev/serial/by-id/<your-arm>" }` and `calibration_ids = { arm = "<id>" }`,
with calibration at `~/.cache/huggingface/lerobot/calibration/robots/so_follower/<id>.json`
(LeRobot format), or register the arm with the `so101-v0.1.7` setup tool which writes
`~/.config/rua/so101-arm-configs/arms/<USB-serial>/{setup.toml,calibration.json,cameras.toml}`.
Cameras: `rua camera-devices` to list, then `rua serve --camera overhead=<dev> --camera wrist=<dev>`.

### API check against our `charger/station.py`

Checked by reading `hebbian_rua/client/station_client.py` and `contract/*.py` (v0.1.7):

| We call | In RUA 0.1.7 | Match |
|---|---|---|
| `from hebbian_rua import StationClient` | exported in `__init__.py` | yes |
| `ArmMode, GraspOrientation, NamedApproach` from `client.contract.station_api` | present; `ArmMode.holding`, `NamedApproach.down/forward` | yes |
| `StationClient()` (URL from env) | uses `HEBBIAN_STATION_URL`, default `http://127.0.0.1:8792` | yes, **but see port clash** |
| `station.resolve_arm_name(name)` | `async def resolve_arm_name(name=None)` | yes |
| `station.holding_lease(label)` | async ctx manager, kwargs `take`, `required_cameras`, `on_interruption` | yes |
| `station.camera_jpeg(name)` → `.jpeg` | returns `CameraJpeg(jpeg, times, captured)`; raises `CameraUnavailable` | yes |
| `station.arm(n).state()/enable()/stop()/preview_pose()` | `Arm` class | yes |
| `lease.arm(n).move_to_pose(pos, orient, max_joint_speed=)` | `LeasedArm.move_to_pose` | yes |
| `.move_to_joints(q, max_joint_speed=)`, `.set_gripper(opening)`, `.rehome()` | in `contract/arm_commands.py` | yes |
| `r.completed`, `r.was_limited`, `r.outcome`, `r.detail` | `CommandResult` properties | yes |

**No API differences found.** This is consistent with our v0.1 already passing `test_01_bridge.py`
on the Orin this morning (guess, based on the output JPEGs at 08:53; I didn't see a pass/fail log).

## 5. Arm calibration

**None found.** `~/.config/rua/so101-arm-configs/arms/` is empty,
`~/.cache/huggingface/lerobot/calibration/` does not exist, and the arm isn't connected.
The only `calib` thing is our `code/calib/table_map_sim.json` (sim table map, not an arm calibration).
The profile name expected by default is arm `arm` (`calibration_ids = { arm = "arm" }`).

## Summary

**Ready**
- Key ssh as `yellow`; plenty of disk/RAM; `uv` installed; user can access serial and video.
- RUA 0.1.7 built and documented on the Orin; our wrapper's API matches it 1:1.
- Our project v0.1 is already on the Orin with a working Python 3.12 venv (rua, MuJoCo, OpenCV)
  and a sim verify script that runs its own station on **port 8793**.

**Missing / blockers**
1. **Hardware not connected**: no servo bus, no overhead or wrist camera on USB.
2. **No arm calibration / registration** and no `/dev/so101-arm` udev symlink.
3. **Port 8792 is taken** by ChargeShift's always-on sim station (systemd, not ours; don't stop it).
   Our `scripts/sim_up.sh` uses the default 8792 → would clash. Our code must run with
   `HEBBIAN_STATION_URL=http://127.0.0.1:8793` (or another free port) and `--http-address/--media-address`.
   Also: only one station can own the real arm, so we must agree with ChargeShift / the team
   who runs the **real-arm** station on the day.
4. **No `~/wt/` worktrees and no git repo for our project** (our Mac folder isn't git; the Orin
   copy isn't either). The branch plan (`dm3/bot` etc.) has nothing to branch from yet.
5. No real-arm profile for us (ports, calibration id, `--camera overhead=... wrist=...`).
6. Gemini key: we need our own env var on the Orin; don't reuse `~/.config/rua/gemini.env` without asking.

**Next 3 steps**
1. **Plug in the arm + cameras** (you, physically), then I re-run read-only:
   `ls -l /dev/serial/by-id/ /dev/video*`, `lsusb`, and `rua camera-devices` to identify the servo
   bus and which camera is overhead vs wrist.
2. **Decide the station plan with the team**: who runs the real-arm station and on which port;
   whether ChargeShift's sim station on 8792 stays. Meanwhile, fix our `sim_up.sh` to take
   `PORT`/`HEBBIAN_STATION_URL` (default 8793) and set up `~/wt/dm3-bot` (needs a git repo:
   your call on where).
3. **Calibrate the arm** (with you watching, arm moves by hand / torque off) using the
   `so101-v0.1.7` setup tool or LeRobot, then write `profiles/magsafe-real.toml` in our worktree
   (`extends = ["so101", "so101-soft-gripper-camera-assembly"]`, by-id port, calibration id) and
   do a read-only `rua status` before any enable.
