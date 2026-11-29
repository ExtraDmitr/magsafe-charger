# MagSafe charger: development plan for the event (code only)

Version 2026-11-29, 09:15 SGT. Hacking runs 10:30 to 17:00. Gates are at 11:30, 13:00, 14:30, 15:30 and 16:45.
Repo: `projects/magsafe_charger`. The sim demo already runs the whole cycle end to end (`scripts/demo_sim.py`).
Today's job is to make the same code run on the real SO-101, then put Gemini in charge.

Contents
1. The goal, in one paragraph
2. How the system is composed
3. What exists and what is still needed
4. Development flow (the whole team)
5. Per person: Yt, Hugh
6. Dmitrii, in detail
7. Risks and fallbacks
8. Contingency: move to the Mac

---

## 1. The goal

A phone owner sends `/charge B` in Telegram. The arm then does six things:
1. Finds phone B on the table with the overhead camera.
2. Takes the MagSafe charger out of its dock.
3. Puts the charger on the phone's MagSafe spot.
4. Checks that it sits right.
5. Waits, then peels it off.
6. Returns it to the dock, and the bot answers "done".

The event requires the Hebbian RUA station and Gemini. Gemini is the decision layer: it decides **what** happens and **when**. The motion skills decide **how**, and they are scripted, rehearsed and precise to the millimetre.

What we submit: a one-minute video, a GitHub repo, and a one-liner and a paragraph.

The minimum winning demo is level L2 on the real arm, run once cleanly. The safe fallback is L0 on the real arm. The last resort is the sim GIF.

## 2. How the system is composed

```
 Telegram / keyboard                     charger/requests.py     Request(phone, reply)
          │  asyncio.Queue
          ▼
 Brain (one of)                          charger/brain/
   L0 l0_state_machine.charge_cycle      fixed order, no LLM
   L2 gemini.agent_cycle                 Gemini picks the next tool call
          │  calls the same functions
          ▼
 Perception + checks                     charger/perception/, charger/brain/checks.py
   locate: overhead JPEG -> ArUco -> TableMap (homography) -> PhonePose(x, y, yaw)
   check:  overhead JPEG -> adapter marker -> distance to the MagSafe spot < 8 mm
   (L1 swaps locate for Gemini vision, L3 swaps check for Gemini on the wrist camera)
          │
          ▼
 Skills                                  charger/skills.py
   grab_adapter, place_adapter, detach_adapter (peel), park
   uses config.TOOL_IN_TOOLFRAME so we command the adapter top, not RUA's tool point
          │
          ▼
 Robot wrapper                           charger/station.py   (RUA StationClient + lease)
   enable, move_to(xyz, approach="down", jaw_yaw), move_joints, gripper, camera_jpeg, stop
          │  HTTP / socket
          ▼
 rua serve (the RUA station, Rust)       IK, trajectories, limits, cameras
          │
          ▼
 sim/plant.py (MuJoCo)  OR  the real SO-101 servos and USB cameras
```

Rules that keep this working with four people:
- **Each layer only calls the one below it.** The brain never moves joints, and the skills never read Telegram.
- **All the numbers live in `charger/config.py`.** Tuning on the real table means editing config, not code.
- **Sim and real use the same commands.** The station decides what it talks to. `CHARGER_SIM=0` only switches the camera names (`sim_overview` becomes `overview`) and the table map file (`table_map_real.json`).
- **Frame:** RUA's world frame. The origin is under the arm base on the table, +X is forward, +Y is left, +Z is up. Units are metres and radians.

One charge cycle, as calls (see `l0_state_machine.charge_cycle`):
`enable -> park -> locate -> reply("on my way") -> grab_adapter(dock) -> place_adapter(phone) -> park -> check -> wait -> detach_adapter(phone) -> place_adapter(dock) -> park -> reply("done")`.
Any exception calls `robot.stop()`, replies with the error, and keeps the run log.

## 3. What exists and what is still needed

| Block | In sim | Needed on the real arm today | Owner |
|---|---|---|---|
| Station on the Orin | `rua serve --profile so101-sim-only-no-real-arm` | The real SO-101 profile, the serial port, the arm calibration, and the cameras passed as `--camera overview=<dev> --camera wrist=<dev>`. The Orin survey (`docs/orin_survey.md`) tells us what is already there. | Yt + Dmitrii |
| Bridge (test_01) | passes | Enable, one safe move, and both cameras return JPEGs. Skip the FK comparison. | Hugh |
| Tool offset (test_02) | `(-7.9, 0.2, -18.1) mm` | Re-measure with calipers on the real gripper and paste the result into `TOOL_IN_TOOLFRAME`. | Hugh |
| Dock | sim curbs at (200, 0) mm | Print or tape the dock (two 6 mm curbs), measure its centre, and set `DOCK_CENTER`. | Hugh |
| Grab, place and peel (test_03) | passes, adapter lifted 48 mm | Tune `GRIPPER_RELEASE`, `SIDE_SLIDE`, `PEEL_TILT`, `PEEL_LIFT` and `PLACE_PRESS` until three runs in a row succeed. | Hugh |
| Overhead camera + anchors (test_04) | `table_map_sim.json` | Mount the camera at about 70 cm. Tape ArUco 10 to 13 at measured points and set `ANCHORS`. Run test_04, which writes `table_map_real.json`. Check it against a tape measure. | Yt |
| Phone markers | ids 1, 2 near the phone bottom | Stick the markers and set `PHONE_MARKER_OFFSET`. Find `PHONE_MARKER_YAW` with test_04. | Yt |
| Adapter marker | id 0 in the 25 mm recess | Stick it. The check needs it visible from above. | Yt |
| Telegram | parser + long-poll, never run | Get a token, run it on the Orin, restrict it to our chats, and stop `send` from blocking. See section 6. | Dmitrii |
| L1 Gemini locate | fake mode only | Make a real call on a real overhead JPEG and compare the result with ArUco. | Yt |
| L2 Gemini agent | fake mode only | Get the real function-calling loop working, add guardrails, and confirm the model id. | Dmitrii |
| L3 Gemini check | fake mode only | Ask Gemini, using the wrist camera, "is the charger on the phone?" | Yt |
| Demo + video | GIF | Record on the real arm with the same captions. | (Nigel) |

## 4. Development flow (the whole team)

**Where code runs.** Everything that talks to the arm runs on the Orin: `rua serve`, `python -m charger.run`, the Telegram bot and the Gemini calls, because the Orin has internet.
- Laptops are for editing, the sim, and agents that ssh in.
- The repo on the Orin is the source of truth. Each person has a worktree `~/wt/<name>` on their own branch (`yt/vision`, `hugh/motion`, `dm3/bot`).
- Dmitrii merges into `main` at each gate.

**Who owns which files.** Agents edit only their owner's files:
- **Yt:** `charger/perception/`, `charger/brain/checks.py`, `calib/`, `tests/test_04_perception.py`, the L1 and L3 functions in `gemini.py`
- **Hugh:** `charger/skills.py`, `tests/test_01..03`, the motion and places sections of `config.py`
- **Dmitrii:** `charger/requests.py`, `charger/run.py`, `charger/brain/l0_state_machine.py`, the L2 part of `gemini.py`, the README
- **Shared, merged by Dmitrii only:** `config.py` (each person edits only their own section) and `station.py`

**The arm is one resource.** Only one process holds the RUA lease at a time.
- Book the arm in slots. Say "arm is mine" in the team chat, and release it when done.
- Camera reads do not need the arm, but they do need the station running.
- A human watches every motion. Keep the stop ready: Ctrl-C, or `robot.stop()` through the station.

**The loop for every change:**
1. Change it in sim first (`bash scripts/sim_up.sh` on a laptop) and run the matching test.
2. Commit to your branch.
3. Book the arm, run the same test with `CHARGER_SIM=0`, write down the numbers you changed, and release the arm.
4. At a gate, Dmitrii merges and runs `python -m charger.run --level 0 --once A` end to end.

**Gates:**

| Time (SGT) | Gate: what must work | If it does not |
|---|---|---|
| 11:30 | Station up on the real arm, test_01 passes, cameras stream, Telegram echo bot answers | Fix the station before anything else. Everyone helps. |
| 13:00 | test_04 on the real table (phones within 10 mm). test_03 grab and place in the dock. L2 runs in fake mode on the Orin. | Use a fixed phone pose from config and skip the locate |
| 14:30 | The full L0 cycle on the real arm, triggered from Telegram | Shorten it: attach and check only, then detach by hand |
| 15:30 | L2 with real Gemini drives the cycle. L1 or L3 if there is time. | The demo is L0, with Gemini only for the chat reply |
| 16:45 | Video recorded, repo pushed, text written | Submit what we have |

**Logging.** `RunLog` prints one timestamped line per step. Save each real run with `python -m charger.run ... | tee data/runs/<time>.log`. These logs are our evidence for "reliability" in front of the judges.

## 5. Per person

### Yt: vision (and architecture lead)
Goal: the brain gets the true phone pose in table millimetres, and a trustworthy "attached" answer.
1. **Survey.** Read `docs/orin_survey.md` and find which `/dev/video*` is the overhead camera and which is the wrist camera. Start the station with both, named `overview` and `wrist`.
2. **Overhead camera.** Mount it rigidly at about 70 cm, looking down, with all four anchors in view. Put `OVERHEAD_CAMERA_POS` in config. It is used for the height correction: the phone back is 7.8 mm up and the adapter top is 45 mm up.
3. **Anchors.** Tape ArUco 4x4 ids 10 to 13 flat. Measure each centre from the arm base centre (x forward, y left) and set `ANCHORS`.
4. **test_04 on real.** It writes `calib/table_map_real.json`. Lay each phone at a taped mark, compare with a tape measure, and aim for 10 mm or better. If yaw is off by a constant, fix it with `PHONE_MARKER_YAW`. If yaw is off by 180°, the marker is on upside down.
5. **Check.** Put the adapter on a phone by hand and run the check. Confirm that `ATTACH_TOLERANCE` (8 mm) separates "on" from "off".
6. **L1** (`gemini.locate_with_gemini`): send the overhead JPEG plus the phone description, get back the pixel centre and the top direction, and map them through the same `TableMap`. Log the ArUco result next to it and report the error in mm. Keep ArUco as the ground truth.
7. **L3** (`gemini.check_attached`): send the wrist JPEG and ask a yes/no question with a reason. Compare it with the ArUco check over 10 tries.

Useful facts:
- `TableMap.to_table(u, v, height)` does pixels to metres on the plane z = height.
- `yaw_to_table` maps a direction.
- All perception code runs on saved JPEGs, so you can work on it without the arm.

### Hugh: motion (and architecture)
Goal: grab, place and peel work three times in a row on the real arm.
1. **test_01** with `CHARGER_SIM=0`: enable, one safe move, then park. Learn what `robot.state()` returns on the real arm.
2. **Tool offset.** Hold the adapter in the gripper, read the tool pose from the station, and measure the block top with calipers. Express it in the tool frame (x is the jaw closing axis, z points toward the jaw tips) and set `TOOL_IN_TOOLFRAME`. Then confirm `JAW_YAW_OFFSET` (π) and `FIXED_JAW_SIGN` by looking at which side the fixed jaw is on.
3. **Dock.** Fix it to the table, measure its centre, and set `DOCK_CENTER`. Run `test_03 --only grab` with nothing nearby, at `SPEED_SLOW`.
4. **Place on a phone.** Use a phone at a known pose, taken from config. Tune `PLACE_PRESS` until the magnet takes the charger without pushing the phone.
5. **Peel.** Start small: `PEEL_TILT` 0.2, then raise it. Check which way the tilt goes: the far edge must come up first. A real MagSafe holds about 1 kg straight off, so the peel matters.
6. **Watch the limits.** Pointing straight down only reaches about 8 cm of tool height (`SAFE_HEIGHT`). If the station reports a "tracking error" trip, slow down (`SPEED_SLOW`) and avoid fast moves near the joint limits.

## 6. Dmitrii, in detail

You own three things:
- **Requests**: the Telegram bot.
- **The L2 brain**: Gemini driving the cycle.
- **Integration**: `run.py`, the merges, the gates.

### 6.1 How a request flows through the code
`requests.py` turns any input into a `Request(phone, reply, text)` and puts it on one `asyncio.Queue`.
- `reply` is a callback. The brain calls `reply("...")` and never knows whether that goes to Telegram or to the terminal.
- `run.py serve()` takes one request at a time from the queue and runs one cycle. The queue is the natural place for "phone A is waiting while B charges".
- The keyboard source and the Telegram source produce identical requests. So you can test the brain with the keyboard and the bot with no arm.

### 6.2 Telegram bot: steps
1. **Token.** In Telegram, talk to @BotFather, `/newbot`, and copy the token. On the Orin, put it only in the shell: `export TELEGRAM_BOT_TOKEN=...`. Never put it in a file in the repo.
2. **Echo test first, with no arm.** Run `python -m charger.run --level 0 --telegram` with the sim up on a laptop, or write a 10-line script that calls `Telegram().source(q)` and prints the requests. Check `/charge A`, `charge b` and garbage input.
3. **Fix the blocking send.** `reply` calls `self.send()`, which calls `urllib`, synchronously inside the event loop. Each reply then freezes the loop for a few hundred milliseconds, in the middle of a motion. Wrap the send in `loop.run_in_executor`, or push replies into a second queue that a small task sends.
4. **Allow-list.** Read the allowed chat ids from an env var (`TELEGRAM_ALLOWED_CHATS=123,456`) and ignore everyone else, because the venue is full of people. Print the chat id of each unknown sender, so you can add your teammates.
5. **Owner mapping**, optional. Map chat id to phone (`A` for Yt, `B` for you) so that a plain `/charge` works.
6. **Commands worth having for the demo:**
   - `/charge X`
   - `/status`: queue length and the current step
   - `/stop`: calls `robot.stop()`; that's the safety story for the judges
7. **Free text**, later: "please charge the orange one". Before `parse_command`, send the text to Gemini with the phone descriptions from `config.PHONES` and ask for one letter, or none. This is the cheapest visible "LLM controls the robot" moment.

### 6.3 L2: Gemini drives the cycle (`charger/brain/gemini.py`)
How it is built:
- **`TOOLS`** is a dict: name -> (description, parameters). `_declarations()` turns it into Gemini function declarations.
- **`ToolRunner.__call__(name, args)`** is the only place a tool call becomes real code. It calls the same skills as L0. It also remembers located poses in `self.poses`, so `place_charger_on_phone` needs `locate_phone` first.
- **`agent_cycle`** is the loop:
  1. Send the history.
  2. Read the function calls.
  3. Run each one.
  4. Append the function responses.
  5. Repeat until `finish` is called, or `max_turns` (20) is reached.
- **`FAKE` mode** (`CHARGER_FAKE_GEMINI=1`, or no `GEMINI_API_KEY` set) replays the L0 order through the same `ToolRunner`. So everything except the model call itself is already tested in sim.

Steps today:
1. **Key and model.** `export GEMINI_API_KEY=...` on the Orin. List the models and put the right id in `config.GEMINI_MODEL`. `gemini-4-argon` is a guess: the Carbon id is unconfirmed.
2. **A first real call with no arm.** Run L2 against the sim on a laptop: `GEMINI_API_KEY=... python -m charger.run --level 2 --once B --charge-seconds 5`. Read the run log and check that the model calls the tools in a sensible order.
3. **Guardrails in `ToolRunner`.** These are worth doing before it touches the real arm:
   - Track a tiny state: `holding` (True/False) and `on_phone` (which phone).
   - Refuse `place_*` unless the arm is holding the charger. Refuse `grab_charger_from_dock` while it is already holding. Refuse `detach` unless the charger is on a phone.
   - Return the refusal as `{"error": "..."}` so the model can correct itself.
   - Cap the total motion calls at about 10 per cycle.
   - These rules make a confused model harmless, and they're a good story for "reliability".
4. **Visible reasoning.** Log Gemini's text parts (its "thoughts" between calls) to the run log and to Telegram, shortened. This is what makes the video show that Gemini is deciding.
5. **Recovery behaviour,** a nice demo moment. If `check_attached` returns false, the prompt already says to stop and tell the owner. Optionally allow exactly one retry: detach, then place again.
6. **Latency.** Each turn is one model call. Nine tools means about 9 calls, each a few seconds. That's fine, but tell the owner "thinking..." in Telegram.

### 6.4 Integration (your lead role)
- **At each gate:** merge the branches, run `python -m charger.run --level 0 --once A --charge-seconds 5` on the real arm, and keep the log.
- **`run.py` is the single entry point.** The flags are `--level`, `--once`, `--telegram` and `--charge-seconds`. The video run is `CHARGER_SIM=0 python -m charger.run --level 2 --telegram --charge-seconds 20`.
- **Config conflicts:** each person edits only their own section of `config.py`. If two branches touch the same lines, keep the newer real-arm measurement.
- **Before 16:45:** push to GitHub (you create the repo), and make sure the README says how to run it in sim and on the real arm.

## 7. Risks and fallbacks

| Risk | Sign | Fallback |
|---|---|---|
| Station or profile trouble on the Orin | test_01 fails at 11:30 | Use the profile and commands from `rua-v0.1.7`'s own examples. Ask the Hebbian mentors. |
| Camera too low or anchors not all visible | test_04 cannot fit the homography | Raise the camera, or put the phones at fixed taped poses in config |
| Magnet too strong to peel | the arm stalls or trips | More tilt and slower. Last resort: a thinner spacer under the adapter. |
| Gemini slow, wrong or blocked | L2 loops or errors | L0 drives the arm, and Gemini only parses the request and writes the replies |
| Venue Wi-Fi drops | no Telegram or Gemini | Keyboard source plus fake Gemini. Record the video when the network is back. |

## 8. Contingency: the arm will not run from the Orin, so we move to Dmitrii's Mac

**Trigger.** Give the Orin until about **11:15**. Switch if, by then, `rua serve` cannot start the real profile on the Orin, or test_01 cannot enable the arm. Possible causes: the wrong architecture build, a missing serial driver, the camera stack, or JetPack trouble. Decide at the 11:30 gate at the latest. Don't let the Orin eat the day.

**Check now, before 10:30, on the Mac.** It takes 10 minutes, and it tells us whether Plan B exists at all.
1. Run these in `projects/magsafe_charger`:
   - `uv sync`
   - `uv run rua --help`
   - `bash scripts/sim_up.sh` with `uv run python tests/test_01_bridge.py`

   If the RUA wheel installs and the sim test passes on macOS (Apple Silicon), the station runs on the Mac. This is a **guess** until it is run: we only ever ran RUA on Linux x86 in the cloud.
2. Plug in the arm's USB servo board. `ls /dev/tty.usbmodem* /dev/cu.usbmodem*` should show a new port. macOS has the CH34x/CDC driver built in for most boards. Note the port name.
3. Plug in the USB cameras and list them. In Python, try `cv2.VideoCapture(i)` for i = 0, 1, 2. The Mac's own FaceTime camera is usually index 0. Check how RUA's `--camera` flag names devices on macOS: compare `rua serve --help` with the survey of `rua-v0.1.7`.

**What moves to the Mac.**
- **The arm calibration.** Copy it from the Orin with `scp` from the path the survey finds, so we don't recalibrate. If there is none, run RUA's calibration on the Mac.
- **The station:** `uv run rua serve --profile <real SO-101 profile> --camera overview=<dev> --camera wrist=<dev>`. Use the same profile name as on the Orin.
- **Our code** needs no changes: `CHARGER_SIM=0 python -m charger.run ...`. Only the station's start command differs.
- **Telegram and Gemini** run on the Mac with the venue Wi-Fi. The keys stay in env vars.

**How the team keeps working.**
- The Mac becomes "the arm machine". Others keep developing in sim on their own laptops. That's unchanged, because the sim was always the main development loop.
- **Getting code onto the Mac.** The cleanest way is a private GitHub repo: push your branch, and Dmitrii pulls and merges on the Mac. Without GitHub, use `git bundle`, or AirDrop a patch.
- **Remote agents.** Only allow them if needed. Turn on Remote Login on the Mac (System Settings → General → Sharing) and give teammates' agents worktrees under `~/wt/<name>`, the same rules as on the Orin. Prefer branches plus merges over shared logins.
- **Arm slots.** Same as before. Whoever runs the arm sits at the Mac or uses their worktree on it, with a human watching.

**If RUA does not run on macOS either.** These are ordered by preference.
1. **A Linux VM on the Mac with USB passthrough.** UTM or Parallels can pass a USB serial device through. Docker Desktop on macOS cannot. This costs about 30 to 45 minutes. Try it only if it's before 12:00.
2. **Borrow a teammate's Linux or Intel laptop.** RUA ran on Linux x86 for us in the cloud, so this is the most likely to just work.
3. **Ask the Hebbian mentors.** They support the required stack and may have a known-good machine or build.
4. **Last resort, outside the rules.** Drive the servos directly with LeRobot's Feetech code, and keep RUA only in the sim. This probably breaks the event's "must use RUA" rule, so treat it as a demo-only fallback, and say so to the organisers.
