# MagSafe charger (Hebbian x Gemini hackathon, 2026-11-29)

An SO-101 picks a MagSafe charger out of its dock, puts it on the phone that asked for a
charge (Telegram), checks it, waits, peels it off and puts it back. Built so the same
code runs on the MuJoCo sim today and on the real arm tomorrow, and so each "brain"
block can be swapped for Gemini one at a time (ladder L0 -> L3).

Architecture doc: see the project thread (Claude Doc "MagSafe charger architecture").
Diagrams: Miro board, frames "A1..." next to the ladder.

Current three-anchor D435i commissioning order: see
[`docs/yt_integrated_sequence.md`](docs/yt_integrated_sequence.md) on branch `yt_integrated`.

## Status at submission (2026-11-29, 16:00 SGT)

| Part | Where it runs | State |
|---|---|---|
| Telegram bot (`@magsafebot_bot`): allow-list, `/charge`, manual skills, `/align`, `/release`, `/status`, `/stop` | Mac | working |
| iPhone Shortcuts: "charger connected" -> Telegram + attach check (`CHARGER_CHECK=phone`) | iPhone -> Mac | working |
| **Gemini L2** (`gemini-4-neon`) decides the whole charge cycle, with guardrails + reasoning to Telegram | sim | **working live** (9 tool calls, 65 s) |
| RUA + Gemini visual alignment (`rua-examples/.../agent_quickstart.py --provider gemini`) | sim | 6.5 mm from the adapter, slow (~12 min) |
| Vision-guided grab: side camera (PnP from table markers) + wrist-camera servo to a taught view, grab at a taught claw height | **real SO-101** | works when the marker is in view; shadows can lose it |
| Taught motions: `record_keyframes` / `play` (peel by demonstration) | sim (5/5), real: improvised `scripts/peel.py` | sim proven |
| Place on phone + peel on the real arm | real | not yet |

## Run on the real arm (what we demoed)

```bash
uv sync
uv run rua serve --so101-config-directory ../so101-arm-configs --work-directory /tmp/rua-real \
  --recordings-directory ../../data/magsafe_charger/recordings          # terminal 1 (cameras by USB id)
CHARGER_SIM=0 uv run python -u -m charger.run --level 0 --telegram      # terminal 2: the bot
uv run python scripts/teach_align.py record      # once: arm at ready, adapter under the jaws, Enter
uv run python scripts/teach_align.py align --grab    # or Telegram /align ; /release to let go
uv run python scripts/disarm.py                   # torque off (support the arm)
```
Tools: `scripts/live_view.py` (cameras + ArUco overlay, http://127.0.0.1:8095),
`scripts/diagnose_enable.py` (which joint moves at torque-on), `scripts/stance.py rest|ready`,
`scripts/teleop_gamepad.py` (8BitDo/any SDL pad), `scripts/teach_poses.py` (poses by hand).
Every joint speed is capped at `CHARGER_MAX_SPEED` (default 0.3 rad/s).

## Lessons from the real arm (read before touching it)
- Arming fails ("Moved during enable") with a joint on its hard stop: rest the arm on a block.
- Never write servo registers by hand: a Goal_Position write turns torque on, and joints at the
  edge of their range can run the long way round (that is how our arm hit the table).
- macOS renumbers cameras: select them by USB vendor:product:serial (`cameras.toml`).
- ArUco close-ups need `adaptiveThreshWinSizeMax = 53`; shadows on the marker still lose it.

## Layers (who talks to whom)

```
requests.py  (Telegram / keyboard)  -> Request(phone, reply)
brain/        L0 l0_state_machine.py | L2 gemini.agent_cycle      decides WHAT and WHEN
perception/   table.py (pixels<->table, ArUco) + locate.py | L1 gemini.locate_with_gemini
skills.py     grab / place / detach / park                        HOW (scripted, mm-precise)
station.py    thin wrapper over RUA StationClient                 the only RUA import for motion
-------------------------------- RUA station (rua serve) ---------------------------------
IK, trajectory, limits, leases, cameras  ->  real arm (Feetech bus)  OR  sim/plant.py (MuJoCo)
```

`charger/config.py` holds every number (places, heights, speeds, camera names, offsets).

## Run in sim

Needs [uv](https://docs.astral.sh/uv/) and Python 3.12 or 3.13. Linux and macOS.

```bash
uv sync                                   # once; creates .venv and uv.lock
# in Dmitrii's Robot_Learning tree, envs live outside the project:
#   export UV_PROJECT_ENVIRONMENT=../../envs/magsafe_charger
bash scripts/sim_up.sh                    # terminal 1: RUA station + MuJoCo plant
uv run python tests/test_01_bridge.py     # terminal 2: unit tests, in order
uv run python tests/test_02_tool_offset.py
uv run python tests/test_03_grab_place.py
uv run python tests/test_04_perception.py # also writes calib/table_map_sim.json
uv run python -m charger.run --level 0 --once A --charge-seconds 5
CHARGER_FAKE_GEMINI=1 uv run python -m charger.run --level 3 --once B   # L1-L3 plumbing, no key
GEMINI_API_KEY=... uv run python -m charger.run --level 1 --once A        # real Gemini (untested yet)
```
Reset the adapter into the dock between sim runs: `touch /tmp/rua-charger/reset_adapter`.

### The demo, with captions and a GIF (owner: Nigel)

```bash
bash scripts/sim_up.sh --record                                           # terminal 1
uv run python scripts/demo_sim.py --phone B --gif outputs/demo_phoneB.gif # terminal 2
```
Nine captioned steps: Telegram request, ArUco locate, grab from dock, attach, attach check,
charge, peel (tilt then lift), back to dock, "done" reply. The GIF shows the 3/4 view, the
overhead camera and a mock chat. About 6 minutes in the cloud sim, faster on a laptop.

## Run on the real arm (tomorrow)

1. Swap the jaws to v5, calibrate the arm (RUA `so101` setup / LeRobot calibration).
2. `uv run rua serve --profile auto --camera overview=<dev> --camera wrist=<dev>`
3. `export CHARGER_SIM=0`, tape the 4 anchor markers (ids 10-13) at the points in
   `config.ANCHORS` (measure!), put the dock at `config.DOCK_CENTER`.
4. Same tests, same order. test_01: skip the FK delta. test_02: re-measure
   `TOOL_IN_TOOLFRAME` with calipers. test_03: watch it; log pass/fail by eye.

## Status (2026-11-28, cloud sim)

| Test | Result |
| --- | --- |
| 01 bridge: station <-> plant, cameras | pass |
| 02 tool offset: block top in RUA tool frame | (-7.9, 0.2, -18.1) mm, spread 0.0 mm |
| 03 dock -> phone A -> dock | pass (place error 2.6 mm) |
| 04 anchors + ArUco phone pose | pass (0.6 mm, 0.6 deg) |
| run L0, phones A and B | pass |
| run L1-L3 with fake Gemini | pass (plumbing only) |
| real Gemini calls | not run (no key here) |
| Telegram | not run (no token here) |

Known gaps: the sim magnet (10 N adhesion) lets a straight lift pull the charger off; a
real MagSafe needs a peel (tilt) in `skills.detach_adapter`. Pointing straight down only
reaches ~8 cm tool height, so all moves stay low (`SAFE_HEIGHT`).

## Credits
`sim/camera_server.py` is RUA's MuJoCo example camera server (Apache-2.0, see
`sim/LICENSE-APACHE-rua-example`). The arm model is MuJoCo Menagerie's SO-101 (Apache-2.0)
with our printed v5 jaws.
