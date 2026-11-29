---
name: rua-hackathon-setup
description: Guide hackathon participants through setting up a physical RUA robot, LiveKit cameras, and the TypeScript viewer or a coding-agent workflow with a matching RUA release.
---

# RUA hackathon setup

First identify the OS on the machine that will host the station. Use the shell
environment (on Unix, run `uname -s` and read `/etc/os-release` on Linux).
Proceed on macOS or Ubuntu. On native Windows, pause setup and offer Ubuntu
under WSL2 or a teammate’s Mac or Ubuntu machine. For WSL2, follow
[the USB setup guide](https://github.com/Hebbian-Robotics/rua/blob/main/docs/windows-wsl.md)
and check that Ubuntu sees the arm and camera before starting services.
On another OS, direct the participant to a supported station host.

Default to the TypeScript browser viewer unless the participant asks for the
coding-agent path. If they explicitly want the Python example, point them to
`examples/python/README.md` in the matching checkout. Handle checkout,
installation, builds, and read-only checks for their path. Ask the participant to connect the hardware and enter
credentials locally. Leave powered operation to the participant.

Once the chosen path is prepared and the station checks pass, give the participant a single handoff before their
first run. Include how to launch their chosen example, a stationary first prompt
to check the camera and model, where to inspect traces, how to record and replay
a run, how to try a phone camera, and how to extend an example or build their own
agent. They can follow these instructions at their own pace.

## Choose a path

1. **Browser viewer** (recommended). Run an agent with camera previews,
   manual pose controls, run activity, and recordings in one interface.
2. **RUA CLI with a coding agent.** Use Codex, Claude Code, or Antigravity to
   operate the arm through the CLI and see activity in the coding agent.

All paths require a physical SO-101, LiveKit, and an agent-capable workflow.
Avoid simulation, local-camera-only setup, and viewer manual-only mode.
Bypass LiveKit only during an organizer-confirmed outage. Explain which
camera and recording features are unavailable during the outage.

## Prepare the checkout and arm

Use a complete checkout so the viewer can use the workspace SDK. If
`rua-examples` already exists, verify it is a RUA checkout from the expected
remote and reuse it. Preserve local changes and `.env`; never reset or clean
them to repair setup. Fetch tags and switch to the matching release only when
the checkout is clean. If changes prevent checkout, explain the conflict and
use a separate checkout instead. Resume the remaining setup and checks on
repeated runs. Diagnose failed steps and rerun the affected installation, build,
and preflight checks. If an existing checkout is invalid or has the wrong remote,
leave it intact and use a separate checkout. Check that `uv --version` and
`uvx --version` work on the station host. If either is missing, install uv
using the [official instructions](https://docs.astral.sh/uv/getting-started/installation/).

```sh
git clone https://github.com/Hebbian-Robotics/rua.git rua-examples  # if not already present
cd rua-examples
rua_version="$(uv run --no-project --python 3.12 python -c 'import tomllib; print(tomllib.load(open("pyproject.toml", "rb"))["project"]["version"])')"
git checkout --detach "v$rua_version"
uvx --from "hebbian-rua==$rua_version" rua serve --help
```

Read the version from the root release manifest. If the matching tag or wheel
is unavailable, stop and use a published release tag instead of mixing
versions. Use the same version for the station and bundled CLI. The viewer and
examples in the matching checkout use the SDK for that release.

Connect the physical arm and wrist camera, then remove the camera’s lens cap.
From the RUA checkout root, clone the shared arm configs into a sibling
directory and discover the connected USB controllers using that registry:

```sh
arm_config_directory="$(pwd)/../so101-arm-configs"
git clone https://github.com/Hebbian-Robotics/so101-arm-configs.git "$arm_config_directory"
uvx --from "hebbian-rua==$rua_version" rua so101-discover --so101-config-directory "$arm_config_directory"
```

Run these steps yourself. Reuse an existing checkout of the shared registry
and update it with `git pull --ff-only` if clean. Preserve local changes.
Use the connected arm's USB controller serial to identify its registry entry.
If discovery finds a matching setup and calibration, use them automatically.
If the connected arm's serial has no entry, explain that it is outside the
shared registry and offer calibration. Wait for the participant to explicitly
ask before opening the calibration tool. If they opt in, start the bundled
SO-101 tool using the same config directory:

```sh
uvx --from "hebbian-rua==$rua_version" rua so101 setup --setup-directory "$arm_config_directory"
```

Follow `docs/so101-calibration.md` and have the participant perform the
physical calibration. Rerun discovery after it is saved. A failed download, an undetected arm, or
an invalid existing entry needs troubleshooting before proceeding.

## Credentials and cameras

For normal setup, require the LiveKit CLI. Check `lk --version` on the station
host and install it if missing using the
[official CLI instructions](https://docs.livekit.io/reference/developer-tools/livekit-cli/).
As the same OS user who will run the station, run `lk cloud auth`. Have the
participant sign in and authorize their LiveKit Cloud project in the browser.
If they have several projects, use `lk project set-default PROJECT` to select
the hackathon project. The station automatically reads the default project’s
credentials. Restart an already-running station after changing projects and
verify video publication with the checks below. Keep credentials out of chat.
During an organizer-confirmed outage, skip CLI installation and authentication.

One model provider is enough. Use a supported frontier model from the viewer
catalog (`gpt-6.2-astra`, `claude-fable-5-2`, or `gemini-4-neon`). Ask the
organizers about sponsorship. Agent runs can use many tokens, especially with
a coding-agent harness.

- **Viewer.** Have the participant enter their chosen provider’s API key directly
  in the viewer before their first agent task.
- **Coding agent.** Use the coding agent’s own authentication. Skip RUA
  model-provider key setup.

## Prepare the chosen path

- **Viewer.** Check `node --version` and `pnpm --version` against `.nvmrc`
  and the `packageManager` field in `package.json`. Install or activate the
  pinned versions if the tools are missing or the versions differ. Then run
  `pnpm install --frozen-lockfile` and `pnpm build` from the RUA checkout root.
- **Coding agent.** Check `hebbian-rua --help` through the same wheel used for
  the station. Include the checkout’s `cli/skills/rua-cli/SKILL.md` in the handoff.

## Start the station

Support the arm, check clearance, supervise motion, and keep the physical
cutoff accessible. Install and verify FFmpeg on the station host using
`docs/recording.md`. Start the station from the RUA checkout root with recording
support enabled by default. If the FFmpeg check fails, install FFmpeg and retry.
During an organizer-confirmed LiveKit outage, add `--local-only-no-remote-cameras`.

```sh
uvx --from "hebbian-rua==$rua_version" rua serve --so101-config-directory "$arm_config_directory"
```

RUA automatically detects a registered wrist camera when its configuration
includes a camera selector. To set an explicit camera, run
`uvx --from "hebbian-rua==$rua_version" rua camera-devices` and add
`--camera wrist=DEVICE` to `rua serve` using the reported device value.
Normal viewer startup exposes both **Manual** and **Agent**.

For station source development, preserve local changes and `.env`, then follow
`docs/install-from-source.md` in the checkout.

## Verify setup automatically

For every path, run this read-only check yourself after starting the station.
Use the same wheel version, working directory, and station address as
`rua serve`. Substitute the configured wrist-camera name if it differs.

```sh
uvx --from "hebbian-rua==$rua_version" rua status --camera wrist
```

Continue when the station responds, arm feedback is fresh, the camera returns
a frame, and LiveKit reports **connected, video published**. LiveKit can
report that it is off or waiting for video even if the command exits
successfully. During an organizer-confirmed outage, verify arm feedback and
the camera snapshot and report the LiveKit limitation separately.

Allow a short retry window for startup. If a check still fails, inspect the
station output without exposing secrets. Use `rua camera-devices` from the
same wheel when diagnosing a missing camera. Report the specific failing
check and ask the participant only for the action that needs them, such as
reconnecting USB or correcting LiveKit credentials.
Rerun the checks after the fix. Leave motion and torque changes out of the
preflight. Fresh feedback confirms communication. The participant still
needs to verify physical calibration and clearance before powered motion.

## Optional recording from any path

During a LiveKit outage, report that recording is unavailable and skip the
recording and phone-camera steps.

The station captures arm telemetry and LiveKit video when a recording starts.
Default to manual recording. The participant can opt into auto-recording
in the viewer.

With the viewer connected to the same station, use **Record now** before a
CLI run and **Stop recording** afterward. Open **Recordings** to play
it back. **Auto-record when control starts** applies to tasks and manual
control started in the viewer. CLI participants can use the viewer as a recorder or
use the bundled CLI’s `record start`, `record stop`, and `record status`
commands without a RUA provider key.

## Enable and disable the arm

- **Enable** turns motor torque on so the arm can hold its pose and respond
  to motion commands. Check clearance before enabling.
- **Disable** turns motor torque off. The arm can drop or move under gravity,
  so support it before disabling.

## Handoff for the chosen path

Give runnable commands with the selected provider, model, and verified camera
filled in. Use the same checkout and station that passed setup. Include the
relevant recording, phone-camera, and agent-building instructions below.

Briefly mention the other path and point to `examples/python/README.md` for
participants interested in the Python example. To switch between the viewer and
coding agent, reuse the same checkout and station and prepare the new path.

### Viewer

Run `pnpm start:viewer` from the prepared checkout root. Open
http://127.0.0.1:8793/viewer/. In **Run a task**, use the provider and model
selected during setup. Follow `docs/getting-started.md#enable-the-arm-in-agent-mode`
to enable the arm in Agent mode, select camera views under **Run options**, then start with “Describe
what you can observe. Keep the arm and gripper still.” Under **Manual**, preview
a goal pose and optionally enable **Follow goal while dragging** so the arm
follows the 3D goal. The agent can command goal poses through the same station
controls. Scroll to **Run activity** for agent activity and reasoning visible in
the UI. If recording, enable **Auto-record when control starts** before
prompting the agent, or use the manual recording controls.

### Coding agent

From the station’s working directory, use the bundled CLI from the same
published wheel. Start with its help:

```sh
uvx --from "hebbian-rua==$rua_version" hebbian-rua --help
```

Read `cli/skills/rua-cli/SKILL.md` from the checkout for CLI operations. Use
the installed CLI’s per-command `--help` for flags, units, and JSON shapes.
Start with “Describe what you can observe. Keep the arm and gripper still.”
Inspect the activity in the coding agent’s interface.

## Watch live video and try a phone camera

For CLI live video, request a viewer token from
`http://127.0.0.1:8792/media/access-token`. Enter the server URL and token in
**Room viewer** at https://hebbian-robotics.github.io/livekit-cameras/ or the
**Custom** tab at https://meet.livekit.io/?tab=custom. Keep tokens private.

In the setup handoff, suggest trying a phone as a second camera for a wider
view of the workspace. With LiveKit connected:

1. **Viewer.** Open **Workspace → Camera setup → Remote camera**. Enter a
   label such as `overhead` and select **Create invite**, then scan the QR code
   with the phone.
   **Coding agent.** Create the invite from the station host with
   `uvx --from "hebbian-rua==$rua_version" hebbian-rua phone-invite overhead`
   and open the printed link on the phone.
2. On the phone, allow camera access and tap **Start streaming**. Check the
   framing in the viewer or **Room viewer**. To share it with the agent,
   select the feed under the viewer's **Run options** or use
   `phone_overhead` with the CLI.

Keep the invite private. See `docs/cameras.md` in the RUA checkout for details.

## Build your own agent

In the setup handoff, explain that the viewer example uses a simple
agent loop to show how a model can observe and control the arm. The RUA SDK
provides the robot-facing tools for reading arm state, getting camera frames,
and commanding motion. The application owns the agent loop and any other
features, such as a custom interface or tools for another service.

Help participants pick one feature and choose a starting point:

- **Extend an example.** Use the working example as a base and add the feature
  in its agent loop, tool definitions, or viewer UI.
- **Build from scratch.** Use the RUA SDK for robot interaction and write an
  agent loop tailored to the project. Start with the steps below.

1. Create a project in the language they want to use and add the published
   Python, TypeScript, or Rust SDK at the same version as the running station.
   Open `docs/README.md` in the matching RUA checkout for the SDK links.
2. Connect to the running station. Read the physical arm’s state and fetch a
   frame from the configured camera before adding any motion.
3. Add the application logic for the task. If it uses an LLM, feed it arm
   state and camera frames, dispatch its tool calls through the SDK, and
   report the outcomes back to the model. The application chooses the
   model, what tools to expose, and when to stop. For motion, use the SDK’s
   control lease, preview targets, and check each move’s outcome.
   Use `docs/write-your-own-loop.md` in the checkout for a worked example.
