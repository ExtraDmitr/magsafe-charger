# YT integrated sequence: one D435i, three fixed anchors, SO-101

This is the safe commissioning order for branch `yt_integrated`.  The printed markers are
ArUco `DICT_4X4_50` markers, even if the team informally calls them AprilTags.

## Fixed measurements

The robot-base centre is `(x, y) = (0, 0)`.  Measurements supplied in centimetres are
stored in metres because RUA uses SI units.

| Marker | Measured `(x, y)` cm | Stored `(x, y)` m |
| --- | ---: | ---: |
| ID 12 | `(10, 15)` | `(0.10, 0.15)` |
| ID 13 | `(-10, 35)` | `(-0.10, 0.35)` |
| ID 11 | `(10, 35)` | `(0.10, 0.35)` |

These three markers must remain flat, fixed and non-collinear.  ID 10 on the moving arm is
not a table anchor; it is only a visual gripper reference.

## 1. Make the scene safe

1. Fix the D435i tripod and mark the leg positions.
2. Flatten and secure IDs 11, 12 and 13.
3. Remove bottles, cups, loose cables and hands from the arm workspace.
4. Keep a physical power cutoff reachable.
5. Do not move the camera, robot base or anchors after calibration.

## 2. Install the integrated branch

```bash
git switch yt_integrated
uv sync
uv pip install -r cv/requirements-realsense.txt
```

Use the last command only on the Windows/Linux machine that directly owns the D435i.

## 3. Calibrate D435i to the robot base (read-only)

Stop only the RUA/media process that your team started and that currently owns the D435i.
The calibration tool needs direct librealsense access so it can read the exact colour
intrinsics and distortion coefficients.

```bash
CHARGER_SIM=0 uv run python scripts/calibrate_three_anchors.py
```

The script:

- never connects to or moves the arm;
- requires IDs 11, 12 and 13 in the same frame;
- collects 20 valid fits;
- rejects unstable marker orientations;
- refuses reprojection error above 2.5 pixels;
- saves `calib/table_camera_real.json` atomically;
- saves `outputs/three_anchor_calibration.jpg` for visual checking.

Do not continue if the expected crosses are not centred on all three anchors.

## 4. Restart RUA with the same D435i colour mode

Start the calibrated SO-101 station using the team's existing arm configuration and expose
the D435i colour stream as camera `overview`.  It must use the same `1280x720` colour frame
as the calibration.  Keep the existing wrist camera as `wrist` if present.

The application refuses a frame whose resolution differs from the saved intrinsics.

## 5. Verify the live gripper projection (read-only)

With the arm stationary:

```bash
CHARGER_SIM=0 uv run python scripts/verify_gripper_localization.py
```

Open `outputs/gripper_localization.jpg`.  The green cross is RUA's calculated tool centre
projected into the D435i image.  ID 10 is drawn separately because its centre is not the
tool centre until its physical offset has been measured.

Repeat at several manually positioned arm poses with torque off and the arm supported.  Do
not accept the calibration based on one pose.  If the cross drifts differently around the
workspace, recheck anchor coordinates, marker flatness, arm calibration and the camera
resolution.

## 6. Teach safe waypoints by hand

Keep torque off and support the arm:

```bash
CHARGER_SIM=0 uv run python scripts/teach_poses.py
```

Save at least:

```text
save SafeWaypoint clear of the table and camera
save CameraClear leaves all three anchors visible
```

Reject and re-teach any pose reported near a joint limit.

## 7. Test perception without motion

Place phone markers ID 1 and/or ID 2 in view, then run:

```bash
CHARGER_SIM=0 uv run python tests/test_04_perception.py
```

On the real path this reads the camera and saved PnP calibration only.  It does not enable
or move the arm.  Compare the reported phone coordinates with a ruler before authorising
any target.

## 8. Dry-run the charger target

With ID 0 visible on the charger holder:

```bash
CHARGER_SIM=0 uv run python scripts/align_adapter.py
```

The default is read-only.  Compare its printed robot `(x, y)` with the measured position.
Do not use `--move` until the error is acceptable and the workspace is clear.

## 9. First supervised motion

1. One person watches the arm and holds the cutoff.
2. Use the lowest practical speed.
3. Move only to a high, clear waypoint first.
4. Stop after a few centimetres and verify direction.
5. Commission charger grab, phone placement and peel separately.
6. Require three repeatable successes before combining the cycle.

## 10. Add Gemini last

Gemini may choose among tested high-level skills only.  It must not generate raw joint
targets or resume after an intrusion.  The repository still needs a deterministic D435i
workspace-intrusion guard before autonomous operation around people.

## Recalibration triggers

Repeat steps 3–8 whenever any of these changes:

- D435i tripod position or angle;
- D435i serial, colour resolution or intrinsics;
- robot-base position;
- anchor location or flatness;
- SO-101 joint calibration;
- gripper/tool geometry.
