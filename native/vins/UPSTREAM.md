# VINS-Mono (vendored, modified)

`upstream/` holds a subset of
[HKUST-Aerial-Robotics/VINS-Mono](https://github.com/HKUST-Aerial-Robotics/VINS-Mono),
licensed under the GNU GPL v3 (`upstream/LICENCE`).

- Commit: `90dabb5ec79946ae42fd2e1e91d4e69aabe1e25d` (2024-05-23), fetched
  2026-12-13.
- Files kept: `camera_model` library sources (`Camera`, `CameraFactory`,
  `PinholeCamera`, `CataCamera` (MEI), `EquidistantCamera`
  (KANNALA_BRANDT), `ScaramuzzaCamera` (referenced by the factory), `gpl/`);
  `feature_tracker/src` without the node; `vins_estimator/src` without the
  node and the visualization; `pose_graph/src` without the node and the
  visualization, with `ThirdParty/`; `support_files/brief_k10L6.bin`,
  `support_files/brief_pattern.yml`; `config/euroc/euroc_config.yaml`.

The ROS nodes are replaced by `src/tracker_runner.cpp`,
`src/estimator_runner.cpp` and `src/pose_graph_runner.cpp` (same logic,
direct calls and queues instead of topics) behind the C API in
`include/vins_capi.h`. `src/ros_shim/` provides `ros/ros.h`,
`ros/console.h` and `ros/assert.h` (logging to logcat or stderr; `ROS_DEBUG`
and `ROS_ASSERT` compiled out as in upstream's release builds).

## Modifications to the upstream files

Modified by the toy_slam authors, 2026-12-13:

- All files of `feature_tracker`, `vins_estimator` and `pose_graph` (not
  `ThirdParty`) are wrapped in the namespaces `feature_tracker`,
  `vins_estimator` and `pose_graph`: the three nodes now share one library,
  and their globals (`ROW`, `COL`, `WINDOW_SIZE`, …) and classes (`Utility`,
  `TicToc`) clash.
- `*/parameters.{h,cpp}`: `readParameters(const std::string &config_file)`
  instead of a ROS node handle; topic names, output paths and result files
  removed; `RIC`/`TIC`/`CAM_NAMES` cleared before reading, so a restart reads
  them afresh. `pose_graph/src/parameters.h`: ROS publishers and the
  visualization shift removed.
- `vins_estimator/src/estimator.{h,cpp}`: `std_msgs::Header` replaced by a
  `double` timestamp; `last_solver_ms` and `last_marginalization_ms` record
  the timings that were only logged.
- `vins_estimator/src/initial/solve_5pts.cpp`: the copies of
  `cv::decomposeEssentialMat` and `cv::recoverPose` moved from namespace `cv`
  to `vins_cv` (they clash with the statically linked OpenCV 4); OpenCV's
  copyright and licence notice for them, dropped upstream, restored.
- `vins_estimator/src/utility/utility.h`, `pose_graph/src/utility/utility.h`:
  `FileSystemHelper` removed (uses glibc's `strdupa`; only used for the
  removed output folders).
- `feature_tracker/src/feature_tracker.{h,cpp}`: `showUndistortion` removed
  (OpenCV highgui).
- `pose_graph/src/keyframe.cpp`: the debug image block that published a ROS
  image is disabled (`#if 0`); fast-relocalization match points (a ROS
  publisher) removed — `fast_relocalization` is always 0 here.
- `pose_graph/src/pose_graph.{h,cpp}`: paths, the `CameraPoseVisualization`
  and the publishers removed; `on_optimized` callback, `getPoses()`,
  `isOptimizationIdle()` and `last_optimization_ms` added; the optimization
  thread stops on destruction (it looped forever) and keyframes and the
  vocabulary are freed; the 4-DoF optimization's variable-length arrays
  moved to the heap (they overflow the thread stack on long runs);
  `SAVE_LOOP_PATH` set to false.
