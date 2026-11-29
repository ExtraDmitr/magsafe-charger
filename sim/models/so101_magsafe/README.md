# so101_magsafe: forked SO-101 with the MagSafe charging tool

A copy of `models/so101` (the original is untouched) with:
- **v5 jaws**: both fingers are thin (6 mm), wide (28 mm) plates with an inward **composite key**: a straight 20x8 mm bar
  (flat faces, so it cannot push the block out) ending in a short pyramid tip for alignment.
  The moving key reaches 20 mm into the block (fixed: 10 mm, 3 mm wall between the sockets) and is curved along the jaw's swing arc so it enters without binding.
  The fixed jaw is the stock `Wrist_Roll_Follower` part (it holds the gripper servo) with its finger replaced.
- the **puck adapter (v5)**: front cap + puck + back block with a matching socket (+funnel) on each side.
  The cable leaves toward gripper -Y, the side away from the wrist camera. An ArUco recess on top gives the
  camera the adapter's yaw. One M3x8 screw next to the cable (rest of the rim glued), key screws M3x12.
- the tool site `gripperframe` moved to the block-top centre when held, so `solve_ik` places the grip.
- two small **dock curbs** at the pickup spot (`dock_curb_m`, `dock_curb_p`): the fixed key slides in and out
  sideways, so something has to hold the adapter still. On a phone, the magnet does this job.

Grab: park beside the block, slide in sideways onto the fixed key, close (moving key swings into its socket).
Release: open wide (0.9 rad), slide sideways off the fixed key, lift straight up.
`assets_v1_unused/` .. `assets_v4_unused/` hold earlier versions, no longer used.

How to look at it:
```
python -m mujoco.viewer --mjcf=models/so101_magsafe/scene_magsafe.xml
```
Viewer tips: Rendering > Model Elements > group 3 shows collision shapes (red), Watch > Contacts shows touch points.
In the Control panel, drag `gripper` to see the moving key swing.

Grab test: `python examples/08_magsafe_tool.py` -> outputs/08_magsafe_grab.gif (grab, lift, tilt, twist, put back, release;
prints how far the adapter slips in the grip).

Rebuild after CAD changes: copy new STLs from `cad/magsafe_tool/` into `assets/`, then `python tools/build_magsafe_model.py`.
CAD source (CadQuery): `cad/magsafe_tool/` (params.py, keys.py, adapter.py, jaw.py). Print set: `cad/magsafe_tool/print_v5/`.
