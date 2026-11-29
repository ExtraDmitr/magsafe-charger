# CLAUDE.md: magsafe_charger (hackathon day, 2026-11-29)

Also read `../../CLAUDE.md` (who Dmitrii is, folder rules). This file adds the event-day setup.

## What this is
An SO-101 arm that charges MagSafe phones: Telegram "/charge B" -> find the phone (overhead
camera + ArUco) -> grab the charger from its dock -> attach -> wait -> peel off -> back to dock.
Stack required by the event: Hebbian RUA SDK (the `rua` station) + Gemini.
Layers: `charger/requests.py` -> `charger/brain/` (L0 script, L2 Gemini) -> `charger/perception/`
+ `checks` -> `charger/skills.py` -> `charger/station.py` (RUA StationClient) -> `rua serve`
-> `sim/plant.py` (MuJoCo) or the real arm. All numbers live in `charger/config.py`.
The sim demo: `bash scripts/sim_up.sh --record` then `uv run python scripts/demo_sim.py --phone B`.
Event plan (roles, gates, Orin rules): https://claude.ai/artifact/3rXr9GXnJeScu1YUGqAAoX

## The Orin (the arm's computer)
- Reach it from this Mac with `ssh jetson@100.104.243.102` (Tailscale address).
  Use `ssh orin '<cmd>'` if Dmitrii set up the Host alias in `~/.ssh/config`.
- Run one command per ssh call, non-interactive (`ssh -o BatchMode=yes ...`). Never type a
  password; if ssh asks for one, stop and ask Dmitrii to set up a key (`ssh-copy-id`).
- The RUA SDK on the Orin is in `/home/jetson/rua-v0.1.7`. **Read only**: never edit, move,
  rebuild or `git` anything inside it. It is shared by the whole team.
- Several people's agents use the same Orin. Work only in your own worktree
  `~/wt/<name>` (branches `yt/vision`, `hugh/motion`, `dm3/bot`, `nigel/demo`).
  Do not touch another person's worktree, and do not kill processes you did not start.
- **Never move the arm** (enable, move, home, calibrate, gripper) without Dmitrii saying so
  in this session, and a human watching it. Reading state and camera frames is fine.
- Don't install system packages (apt), change services, network, users or JetPack. Ask first.
- No secrets in files or in commands that show up in logs; use env vars on the Orin.

## First task: survey the Orin (read only), then report
Gather and summarise, as a short report in `docs/orin_survey.md` in this project:
1. System: `uname -a`, `cat /etc/nv_tegra_release`, `free -h`, `df -h ~`, `nproc`, `nvidia-smi` or `tegrastats` (one sample), Python versions (`python3 --version`, `uv --version`).
2. Devices: `ls -l /dev/ttyACM* /dev/ttyUSB* /dev/video*`, `v4l2-ctl --list-devices`; which one is the SO-101 servo bus, which are cameras.
3. Home: `ls -la ~`, any existing worktrees in `~/wt`, running processes (`ps aux | grep -i -E 'rua|python|station'`), listening ports (`ss -ltnp`).
4. `/home/jetson/rua-v0.1.7`: tree (2-3 levels), README / docs, version, how the station is started (`rua serve ...` profiles), config files for the arm (ports, calibration, joint limits), the camera setup, the Python client package and its version, examples. Compare with what our `charger/station.py` expects (StationClient, `holding_lease`, `camera_jpeg`, `move_joints`, `resolve_arm_name`) and list any API differences.
5. Is there an arm calibration already? Where, and for which arm name?
End the report with: what is ready, what is missing for our code to run on the Orin, and the next 3 steps.
Explain the structure you find in plain words (Dmitrii wants to understand how it is composed).
