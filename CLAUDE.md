# CLAUDE.md

The ROS 2 package `syncai_landmark_detection` (C++17, `rclcpp`): one node, `landmark_detector`,
serving `syncai_common/srv/DetectLandmark` for the last metre of a charge. `README.md` has what it
answers, the ArUco plugin, the exposure control and their limits: read it first, and update it in
the same change. This file has the rules for editing.

## Rules

- **The detector only detects.** It never commands motion, never judges a sighting beyond
  `max_age`, and returns the landmark, not the dock: the tag -> dock offset and every threshold are
  the caller's (SyncAI-Robot-Workspace's `charge.xml`). `srv/DetectLandmark.srv` in
  SyncAI-Robot-Interface is the design record; read it before changing behaviour.
- **The external interface is a cross-repo contract**: the package, executable and node names, the
  `detect_landmark` service and the parameters are used by SyncAI-Robot-Workspace's session specs
  and BT nodes. Do not rename any of them casually.
- **The camera has one opener and one writer**, `syncai_camera_feeder`. Never open the V4L2 device
  or write its controls here.
- **The caller names a landmark, never a method.** The registry (the params file) maps each
  `landmark_id` to a plugin and the landmark's own parameters; the printed size is per landmark.

## Plugins

They are made the way SyncAI-Robot-Workspace's planner and controller plugins are
(`syncai_nav_core`): the abstract `LandmarkDetector` (`landmark_detector.hpp`), loaded from
`detector_plugins` + `<id>.plugin`, `initialize(node, name, tf)` on a plain `rclcpp::Node`,
`landmark_detector_plugin.xml` and `PLUGINLIB_EXPORT_CLASS`. Two additions, documented in the
header: `addLandmark()`, and `activate()` / `deactivate()` (the sensor is read only while polled;
not lifecycle).

- **Split of work**: a plugin owns its sensor subscriptions and keeps the newest sighting per
  landmark in the sensor frame; the server answers the service, judges `max_age` and transforms.
- **Parameters** go through `declare_and_get_parameter()` (`node_utils.hpp`), so each is named once
  with its default. It returns by value on purpose: `as_integer_array()` refers into a temporary
  `rclcpp::Parameter`, and a range-for over it read freed memory. The file's other two parameter
  helpers copy `syncai_util`'s rather than depend on that workspace package.
- **A sensor callback never throws.** An exception ends the node mid-dock (the launch does not
  respawn it): `ArucoDetector::onImage` turns what `processImage()` throws into a
  `SENSOR_UNAVAILABLE` reason.
- **A sensor callback never computes under its lock**, because `latest()` / `sensorStatus()` must
  not wait behind a frame: `processImage()` copies the `Landmark`s under the mutex, works on the
  copies unlocked and commits them under it again, dropping the frame if `activate()` /
  `deactivate()` ran meanwhile (`generation_`).
- **A miss has a reason**: set `missReason()` per landmark per frame.
- **The exposure is held once locked** (`camera_exposure/`): a change moves the corners the caller
  is steering on, so do not make it track every frame. The plugin calls `FeederExposureClient` under
  its own mutex on purpose, so a frame's write cannot overtake `deactivate()`'s hand-back; that
  client must never block, throw or fail a detection.

## Build and test

The repo root is the package itself. `.devcontainer/` and `dependencies.repos` are only for
developing it on its own; the Dev Container mounts it at `/workspace/src/syncai_landmark_detection`.
The host has no ROS or OpenCV contrib: nothing compiles there. README, "Build and test", has the two
commands.

- If `syncai_common` is missing (a fresh volume):
  `cd /workspace && vcs import --skip-existing < src/syncai_landmark_detection/dependencies.repos`.
- **When the exposure parameters' path changes, run `test_exposure_parameters` under
  AddressSanitizer too** (CI does not), in its own build base:
  `colcon build --packages-select syncai_landmark_detection --build-base build_asan --install-base install_asan --cmake-args -DCMAKE_BUILD_TYPE=Debug "-DCMAKE_CXX_FLAGS=-fsanitize=address -fno-omit-frame-pointer" -DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address -DCMAKE_SHARED_LINKER_FLAGS=-fsanitize=address`,
  then `build_asan/syncai_landmark_detection/test_exposure_parameters`.
- An OpenCV 4.5.4 trap: with a marker centre exactly on the camera's horizontal axis and noise-free
  corners, `SOLVEPNP_IPPE_SQUARE` returns two wrong solutions. Synthetic markers in tests sit off
  that axis (`test_marker_geometry.cpp`, `markerAt`).
- CI (`.github/workflows/ci.yml`) checks every C++ file with clang-format 14 and runs
  `.github/scripts/ci.sh` (import, build, test) in the Dev Container's image.
- **Real-robot safety**: the Dev Container uses the host network and `ROS_DOMAIN_ID=2`. For a test
  against a bag or a camera, `export ROS_DOMAIN_ID=77`: awake, the detector writes the camera's
  exposure on whatever feeder it finds.

## Dependencies

- OpenCV from apt: `libopencv-dev` + `libopencv-contrib-dev`. Ubuntu 22.04's 4.5.4 has the pre-4.7
  aruco API (`cv::aruco::detectMarkers`, not `cv::aruco::ArucoDetector`).
- Keep SyncAI-Robot-Workspace in step: its `Dockerfile` when a dependency is added here, its
  `dependencies.repos` when the `syncai_common` pin moves.

## Conventions

- Everything is in English (code, comments, logs, docs). Log messages carry a `[Module]` prefix.
- Comments explain **why**, briefly, as SyncAI-Robot-Workspace's CLAUDE.md asks; dated history goes
  in the commit message. Many comments here predate that and are denser: trim what you touch.
- Formatting follows `.clang-format`. Commits use Conventional Commits, in English
  (`.github/prompt/copilot-commit-message-instructions.md`).
