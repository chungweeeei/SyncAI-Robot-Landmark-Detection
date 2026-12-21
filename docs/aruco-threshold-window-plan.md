# Plan: the ArUco adaptive threshold window

Branch `fix/aruco-threshold-window`. Delete this file when every unit is done.

## Diagnosis

On g23_119 (2026-12-21) four charge approaches lost the dock's marker with the camera about
0.30 m from it, while the approach's target needs the camera at about 0.235 m (base_link 0.50 m
from the tag, the camera 0.265 m ahead of base_link in `G23.urdf`). `track_pose` then holds after
its `pose_timeout` and ends `LOST`, unless the robot happened to be inside the goal checker's
tolerances already when the last sighting aged out.

Cause: `ArucoDetector::addLandmark()` builds the group's `cv::aruco::DetectorParameters` without
setting the adaptive threshold windows, so OpenCV's 3-23 px (step 10) apply. Above a marker side of
about 205 px the black border (side / 8) is wider than 23 px: a window inside it sees only black,
the border's middle thresholds as background, the outline breaks and no candidate is left — the
node's "marker id 42 not found in the frame (0 other marker(s) of its dictionary were)".

Evidence: the Workspace bag `record/charge_20261221_163318` (gitignored, 315 MB), its 414 frames at
the locked exposure re-detected offline with the plugin's parameters (Python, the same OpenCV
4.5.4):

| Windows (min-max / step) | Frames found | Per whole 1280x720 frame |
|---|---|---|
| 3-23 / 10 (today) | 324 / 414, every miss above ~205 px | 6.9 ms |
| 3-53 / 10 (chosen) | 413 / 414 | 9.8 ms |
| 3-63 / 30 | 413 / 414 | 7.1 ms |

Ruled out: darkness (3-53 reads frames of mean 11 / 255), motion blur (it reads frames taken
walking), focus, the field of view (the marker is whole in the frame). The frames that go black
after a loss are the exposure search stepping 16600 -> 1000 us: a consequence, not the cause.

- Same kind elsewhere: one `DetectorParameters` construction in this repo, shared by the ROI search
  and the whole-frame search; one detector plugin; no params file in the Workspace overrides the
  ArUco parameters. SyncAI-Robot-Charger's detector probably has the same defaults; not changed here.
- Up: the server's `detect_landmark` -> the Workspace charge tree (`DetectLandmark`,
  `PublishLandmark`) -> `track_pose`. The interface does not change; three parameters are added,
  with defaults.
- Down: `cv::aruco::detectMarkers` (OpenCV 4.5.4).
- Side: the exposure policy meters only markers that were found, so more frames found means fewer
  exposure searches and fewer black frames.

Unverified, and where each is checked:

1. Settled (a Python prototype on robot01's OpenCV 4.5.4, 2026-12-21): an even window works
   (4-54 px found the print), so the validation does not refuse one; `TakesAnEvenWindow` holds it.
2. Settled (same prototype): an evenly lit synthetic print is found with 3-23 px at every size
   up to 300 px, so U1 has no regression case for the old value. The real frames are not evenly
   lit (the marker's white cells near 50 / 255, its rim near 100); the bag reproduces the miss.
3. Detection at the final pose (~265 px side) on the real camera: the bag never got there. The
   robot run.
4. The cost on the Orin: up to ~3 ms more per whole frame, less with the ROI (~9 % of a core at
   30 Hz at worst). The robot run, `top`.
5. Whether continuous detection corrects the 3-5 cm the robot slid back after stopping in two of
   the runs. The robot run.

## Design

A local change. Building the detector parameters moves out of the plugin into aruco_core as two
pure functions, so they are tested without a node:

- `detectorParameters(corner_refine_win_px, window min / max / step, inverted)` — the whole
  `DetectorParameters` the plugin uses today, plus the window;
- `validateThresholdWindow(min, max, step)` — the reason a window cannot be used, empty when it
  can (as `validateCameraModel` does).

New files `include/.../plugins/aruco_detector/detector_parameters.hpp` and
`plugins/aruco_detector/detector_parameters.cpp`, in the `aruco_core` library. They replace the
inline block in `addLandmark()`: still one construction, no new type.

The plugin declares `adaptive_thresh_win_min_px`, `adaptive_thresh_win_max_px` and
`adaptive_thresh_win_step_px` (defaults 3 / 53 / 10), validates them in `initialize()` (throwing,
as `corner_refine_win_px` does, so a bad value stops the node at start and not at the dock) and
logs them in its INFO line. The params file sets them explicitly, with the bag behind the values;
README "The ArUco plugin" names them. Comments are in English (this repo's convention).

## Units

| Unit | Content | Verification |
|---|---|---|
| Build | Build and every test (after the user asks) | `colcon build` / `colcon test` in robot01 with `--build-base /tmp/lm_build --install-base /tmp/lm_install`, leaving the robot's `install/` alone; the bag re-detected at 3-53 / 10 |
| Robot | Deploy to g23_119, one charge with a bag recorded | Detection to the final pose, the freeze and settling, CPU |

## Progress

- Done: the branch, from `origin/dev` (no upstream set); U0 (this plan); U1 (aruco_core's
  `detectorParameters()` / `validateThresholdWindow()`, `test/test_detector_parameters.cpp`; the
  plugin does not call them yet); U2 (the plugin searches with `detectorParameters()` and 3-53 px
  by 10, `adaptive_thresh_win_*_px`).
- Next: the build and tests, then the robot run.
- Build and tests: not run, on request (2026-12-21).
