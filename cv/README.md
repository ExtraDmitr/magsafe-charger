# CV workspace

This folder is for standalone camera, ArUco, phone and charger perception work.
Code here must not command the SO-101 arm. Once a detector is stable, move its
reusable logic into `charger/perception/` and cover it with tests in `tests/`.

## MacBook camera check

From the repository root:

```bash
uv sync
uv run python -m cv.check_camera --camera 0
```

The command warms up the camera, detects `DICT_4X4_50` ArUco markers using the
same function as the charger application, and writes an annotated image to:

```text
cv/output/camera_check.jpg
```

If macOS blocks the camera, enable access for the terminal running the command
under **System Settings > Privacy & Security > Camera**. Try `--camera 1` if an
external camera is connected and index `0` selects the built-in camera.

## Live ArUco identification

The current Windows computer exposes the connected D435i stream as camera `2`:

```powershell
python -m cv.live_aruco --camera 2
```

On a MacBook, start with camera `0` and try the next index if needed:

```bash
uv run python -m cv.live_aruco --camera 0
```

The viewer labels every detected `DICT_4X4_50` marker with its numeric ID.
Press **Q** or **Esc** in the video window to stop it.

## D435i marker distance and 3D position

On Windows or Linux, install the optional RealSense Python binding and run the
synchronized colour/depth detector:

```powershell
python -m pip install -r cv/requirements-realsense.txt
python -m cv.live_aruco_depth
```

For every visible marker it reports metres in the RealSense optical frame:

- `X`: right from the camera
- `Y`: down from the camera
- `Z`: forward from the camera
- `range`: straight-line distance from camera to marker centre

The depth image is aligned to the RGB image before sampling. The program uses
the median of a 7 by 7 pixel area around the marker centre to reject isolated
invalid or noisy depth pixels. Official `pyrealsense2` wheels are generally not
available on macOS, so use this D435i depth tool on the Windows/Orin machine and
use `cv.live_aruco` for colour-only work on the MacBook.

## Physical-item heading convention

The supplied black-and-white image is ArUco `DICT_4X4_50` marker ID `0`.
For this project, ID `0` is mounted so its canonical **left edge** points toward
the physical item's **TOP**. Phone marker IDs `1` and `2` use the canonical
**bottom edge** as the physical phone's **TOP**, because their initially shown
direction was physically reversed. The viewers draw a magenta `ITEM TOP` arrow
and use these image-relative headings:

- `0 degrees`: up
- `90 degrees`: right
- `180 degrees`: down
- `270 degrees`: left

The mapping is centralized in `cv/orientation.py` so other marker-to-item
mounting conventions can be added without changing the detector.

## MagSafe centre benchmark

For phone marker IDs `1` and `2`, the depth viewer also projects a cyan
`BENCHMARK MAGSAFE` cross. The current configuration places the 30 mm marker
near the phone end with a 6 mm edge gap, so the marker-centre to phone-centre
offset is:

```text
147.6 / 2 - 30 / 2 - 6 = 52.8 mm toward ITEM TOP
```

The target pixel is calculated with the detected marker homography, then aligned
depth gives a camera-frame XYZ estimate at that pixel. This is a CV benchmark,
not a robot target: the stickers are loose and no camera-to-robot extrinsic
calibration has been applied. The viewer labels this limitation in red and never
sends the point to RUA or any motion function.

