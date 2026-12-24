# SyncAI-Robot-Landmark-Detection

`syncai_landmark_detection`, a ROS 2 Humble package (C++17, `rclcpp`): where a known landmark is
right now, as seen by the robot's own sensors. It is for the last metre of a charge, where a dock
pose from the map is not precise enough.

`landmark_detector` serves `syncai_common/srv/DetectLandmark` on `<robot_id>/detect_landmark`. It
**only detects**: it returns the landmark's pose and facts about the sighting, never commands motion
and never decides whether a sighting is good enough. Its caller is SyncAI-Robot-Workspace's G23
`charge.xml`, whose `DetectLandmark` / `PublishLandmark` nodes hand the tag's pose to `track_pose`.
The nav session starts it on the G23 only; the M20 docks itself.

Detection methods are pluginlib plugins, one per method. ArUco is the first, ported from
SyncAI-Robot-Charger's `detector_node`.

| Path | What is there |
|---|---|
| `src/` | The server: registry, service, standby, `max_age`, the transform |
| `include/.../landmark_detector.hpp` | The plugin interface (exported, header-only) |
| `plugins/aruco_detector/` | The ArUco plugin; its geometry and solution choice are ROS-free |
| `camera_exposure/` | The exposure policy (ROS-free) and the client that writes it to the feeder |
| `params/landmark_detector_params.yaml` | The plugins, their tuning and the landmark registry |

## Running it

```bash
ros2 launch syncai_landmark_detection landmark_detector.launch.py
ros2 service call /<robot_id>/detect_landmark syncai_common/srv/DetectLandmark "{landmark_id: charger_a}"
```

The namespace is `[system] robot_id` from `~/robot_ws/config/system.ini` (`system_config:=` for
another file, `params_file:=` for other parameters). The ArUco plugin needs
`syncai_camera_feeder`'s front camera: `front/image_raw/compressed` and `front/camera_info`, which
the feeder publishes only when it has a calibration file.

The first call wakes the detector and answers `SENSOR_STARTING`; ask again. A detector nobody calls
for `idle_timeout` (5 s) stops reading its sensor.

**Adding a landmark** is a registry entry in the params file:

```yaml
landmarks: ["charger_a", "charger_b"]
charger_b:
  detector: "ArUco"
  dictionary: "DICT_6X6_250"
  marker_id: 43
  marker_size: 0.088      # the print's measured side [m]; a wrong size is a wrong distance, no error
  marker_inverted: false
```

Two entries with the same dictionary and `marker_id` stop the node at startup, whatever their
`marker_inverted`: an inverted search decodes normal prints too.

### What it answers

| `error_code` | When |
|---|---|
| `NONE` (0) | The pose, stamped with the image's capture time |
| `UNKNOWN_LANDMARK` (2) | Not in the registry |
| `SENSOR_STARTING` (3) | Just woken, or no frame / `camera_info` yet |
| `SENSOR_UNAVAILABLE` (4) | No frame for `frame_timeout`, no `camera_info` or one for another resolution, a frame that does not decode or that OpenCV threw on; the next good frame clears it |
| `NOT_DETECTED` (5) | No sighting newer than `max_age`, or one stamped more than `max_age` ahead of the node's clock (the clocks disagree) |
| `TRANSFORM_FAILED` (6) | No transform to `target_frame` at the image stamp |

- **`target_frame`**: empty (what the charge tree sends) is the camera's own frame,
  `<robot_id>/front_camera_optical_frame` (z ahead, x right, y down), and needs no TF. Any other
  frame is transformed at the image stamp: `<robot_id>/base_link` is relative to the robot,
  `<robot_id>/odom` is fixed and exists in AUTO only.
- **`error_msg`** of a `NOT_DETECTED` carries the newest frame's reason: `marker id 42 not found in
  the frame (0 other marker(s) of its dictionary were); exposure searching at 4200 us`.
- **The log**: a returned sighting at INFO (at most one per second); every other answer but
  `SENSOR_STARTING` as a warning (at most one per 5 s); and, at INFO, a change in how the ArUco
  plugin picks between a marker's two PnP solutions (`single`, `decisive`, `merged`, or `hint`, the
  `ambiguous` case).

## The ArUco plugin

Every frame while awake: decoded to grey, searched around where the markers were last seen (the
whole frame when that misses), the outline picked, its corners undistorted with `camera_info`
(`equidistant` as fisheye, else `plumb_bob` / `rational_polynomial`), both PnP solutions, the
choice between them, the gate against mirror jumps. Only the newest frame is kept, so a slow search
drops frames rather than queueing them.

The detection logic and its thresholds are the charger's; the source comments and the params file
have the reason for each. What differs:

- **The adaptive threshold windows** are 3-53 px by 10 (`adaptive_thresh_win_*_px`), not OpenCV's
  3-23. A window that fits inside the marker's black border (a side / 8) breaks its outline, and 23
  px lost the dock's marker from a ~205 px side, short of the final pose (~265 px). On g23_119's bag
  of 2026-12-21, 3-23 found it in 324 of 414 frames and 3-53 in 413. The synthetic prints in
  `test/test_detector_parameters.cpp` do not reproduce that miss; only the bag does.
- **The LM refinement** is skipped while the IPPE pose is past 0.70 m, where it would be discarded.
- **A pose the gate drops** never becomes the hint; it used to re-lock the gate onto the mirror.
- **The output** is the marker's 6-DOF pose in the camera frame at the capture stamp, not the
  camera's smoothed (X, Y, Rz) in the marker frame.

Not ported, on purpose:

- **The motion-based choice** (`BranchTracker`). Two solutions the image cannot tell apart are
  reported `ambiguous: true`, picked by the previous normal. Expect every sighting beyond ~0.6 m to
  be (robot01, 2026-11-18): the position is usable, the orientation is one of two. `charge.xml`
  handles it with `ambiguous="ignore_orientation"`.
- **The smoothing**, which lags in a moving camera's frame: it belongs to whoever holds the pose in a
  fixed frame.
- **The stream handling** and the calibration scaling: the feeder and `camera_info` replace them.

### The camera's exposure

While it is awake the plugin sets the camera's exposure (`ArUco.exposure.*`). Auto exposure meters
the whole frame and goes no shorter than 8333 µs; the dock's marker is 0.4 % of the frame and burns
out where it is brighter than the room (robot01, 2026-11-11: 51 % of its pixels at 250 or above, its
black border gone, nothing detected). The detector knows where the marker is, so it decides;
**`syncai_camera_feeder` does every write**, through its `exposure_override_us` parameter (µs, 0 =
its own setting). `exposure.enabled: false` leaves the camera alone.

```
activate()  -> exposure_override_us = 8333                        SEARCHING
  no marker for miss_frames  -> next of 8333, 4166, 2083, 1000, 16600 (and round again)
  marker, region burnt out   -> exposure x 0.5
  marker, p95 outside band   -> exposure x target_p95 / p95   (at most 2x either way)
  marker, inside the band    ->                                    LOCKED: hold
      burnt out or dark past the wider unlock margins, 3 frames in a row -> adjust, SEARCHING
      no marker for lost_frames -> the ladder, from the rung nearest the held exposure
deactivate() -> exposure_override_us = 0
```

- **It holds the exposure once the marker reads well**: a change moves the corners the caller is
  steering on. The band it locks in (p95 160-220, <= 2 % saturated) is narrower than the margins it
  leaves on (p95 < 100, > 10 % saturated).
- **The region metered** is the marker's quad grown by 1.25, to take in the print's white rim, which
  burns out first. Its 95th percentile is the white cells' level.
- **Frames just after a change** (`settle_frames`) decide nothing about the exposure, but a sighting
  in one is still answered.
- **A failed write never fails a detection.** No feeder (a bag replay) or no answer within
  `set_timeout`: one warning, and the exposure is left alone until the next wake-up. A failed
  hand-back at standby is an error that names the command that undoes it.
- **Every other viewer of the camera** (the console, a bag) gets the detector's picture meanwhile.

Limits:

- **The frame counts were chosen at 30 Hz and the feeder publishes 10 Hz since 2026-12-21**; they
  are not retuned. A rung now takes 0.8 s and a sweep of the ladder 4 s, close to the 5 s
  `charge.xml` gives `DetectLandmark`.
- **No exposure value is measured on the camera yet**: how many frames a change takes to show, the
  marker's brightness against the exposure, the frame rate over minutes of manual exposure.
- **Nothing gives the camera back if this node dies while awake** (its launch does not respawn it):
  the feeder keeps the last exposure until it restarts or `exposure_override_us` is set to 0.
- A marker that does not read at the ladder's shortest rung is never found.
- Another writer of the camera's controls (SyncAI-Robot-Charger's `camera_control.py`) is not seen:
  stop it.

## Build and test

In the Dev Container (VS Code *Reopen in Container*, or `devcontainer up --workspace-folder .`),
which imports `dependencies.repos` (`syncai_common`) next to the package and builds once:

```bash
docker exec syncai-robot-landmark-detection bash -lc 'cd /workspace && colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON'
docker exec syncai-robot-landmark-detection bash -lc 'cd /workspace && colcon test --packages-select syncai_landmark_detection && colcon test-result --test-result-base build/syncai_landmark_detection --verbose'
```

The gtests cover the ROS-free parts and the exposure parameters; the server and the plugin's frame
handling have none. On the robot the package is vcs-imported into SyncAI-Robot-Workspace as
`src/syncai_landmark_detection` and built with the workspace.

## Licence

MIT, see `LICENSE`.
