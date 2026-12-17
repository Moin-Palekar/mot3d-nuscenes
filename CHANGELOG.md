# Changelog

All notable changes to this project are listed here, one section per version tag.
The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions
follow [Semantic Versioning](https://semver.org/).

## [0.6.0] - 2026-12-17

M6: ROS 2. The tracker runs as a ROS 2 (Jazzy) node in Docker on replayed nuScenes drive logs,
with live 3D visualisation in Foxglove and MCAP recording. Tracking results unchanged (0.667 AMOTA).

### Added

- `ros2/Dockerfile`: ROS 2 Jazzy image with colcon, vision_msgs and foxglove_bridge.
- `mot3d_msgs`: `DetectionWithVelocity` and `DetectionWithVelocityArray`, which add velocity to
  `vision_msgs/Detection3D`.
- `tracker_node`: runs the tracker from a config file, takes the time step from message
  timestamps (and resets when time goes backwards), and publishes tracked objects plus coloured
  box markers with ID labels.
- `detection_player`: replays one scene's detections at the recorded rate, with the ego pose as a
  `map -> ego` transform and an ego box marker; stops after the scene or loops.
- `scripts/export_ego_poses.py`: exports a scene's ego poses with the nuScenes devkit.
- `demo.launch.py`: one command for replay, tracking, the Foxglove bridge and optional MCAP
  recording, with a clean shutdown when the scene ends.
- README: ROS 2 section with a Foxglove demo GIF.

### Changed

- Eigen is fetched headers-only, so the library builds inside a ROS 2 workspace.
- `src/CMakeLists.txt` finds headers relative to itself, so another project can add the library.

## [0.5.0] - 2026-12-03

M5: speed and static analysis. The tracking step takes 0.27 ms per frame on average (p99 1.2 ms)
on a laptop, one thread, down from 2.62 ms (p99 11.3 ms). AMOTA unchanged at 0.667.

### Added

- `run_tracker` prints per-frame tracking time: mean, median, p99 and max.
- clang-tidy (`.clang-tidy`: bugprone, performance and clang-analyzer checks, with the three
  turned-off checks explained) and a CI job that fails on any warning.

### Changed

- Matching solves one assignment table per class instead of one table for all classes: about
  10 times faster, identical results. Pairs over a class gate are ruled out before solving.
- `run_tracker` catches unexpected errors and reports them instead of crashing.
- README: speed section and the full list of CI checks.

## [0.4.0] - 2026-12-03

M4: per-class settings and velocity motion. 0.667 AMOTA on the validation set
(`configs/best.json`), up from 0.598, level with CenterPoint's tracker (0.667) on the same
detections, with higher recall (0.721 vs 0.705) and lower position error (0.53 m vs 0.57 m).

### Added

- Per-class settings (`per_class` in the run config): each class can have its own gate,
  noise, motion and coasting; anything not listed uses the global value.
- Velocity motion (`velocity_motion`): predicts position with the detector's velocity vector
  instead of moving along the box heading, which is unreliable for pedestrians.
- Per-class coasting (`coast_score_decay` inside `per_class`).
- Experiment configs for every M4 run, logged in `docs/tuning.md`.

### Changed

- `configs/best.json` is now the M4 config: centre-distance matching, per-class gates, velocity
  motion, and coasting off for cars and pedestrians.
- README: M4 results, the three changes that closed the gap, trade-offs and next ideas.

## [0.3.0] - 2026-12-02

M3: real data, official scores, tuning. Best: 0.598 AMOTA on the validation set
(`configs/best.json`), up from 0.588 with defaults, with ID switches down from 1367 to 602.
Ground-truth boxes as input score 0.917. CenterPoint's tracker on the same detections: 0.667.

### Added

- `run_tracker` app: tracks every validation scene and writes a nuScenes submission.
- JSON run configs: unknown keys are rejected, missing keys keep their defaults.
- Detector speed as a measurement (`use_velocity`): a scalar Kalman update of speed, with the
  detector velocity projected onto the track's heading.
- Optional coasting (`coast_score_decay`): missed tracks are still reported at their predicted
  position, with the score multiplied by the decay once per missed frame.
- Scripts: `evaluate.sh` (official devkit scoring), `make_gt_detections.py` (ground-truth sanity
  check), `run_experiment.sh`, `results_table.py`, and `plot_bev.py` (bird's-eye-view frames and
  GIF).
- `docs/tuning.md`: every tuning experiment, plus a like-for-like comparison with CenterPoint's
  tracker showing the gap is in small classes.
- README v1 with results and a bird's-eye-view GIF.

## [0.2.0] - 2026-11-20

M2: the tracker itself, tested on synthetic data.

### Added

- CTRV motion model with an analytic Jacobian, plus a constant-velocity (CV) model, selected
  through a `MotionModel` switch in the filter.
- Extended Kalman filter over `[x, y, z, yaw, speed, yaw_rate]`: predict, update with the
  Joseph-form covariance, and yaw wrapping.
- Association costs: Mahalanobis, Euclidean, and 3D IoU (`1 - BoxIou`), with rotated-box overlap
  computed by polygon clipping.
- Hand-written Hungarian assignment with gating by `max_cost`.
- Track lifecycle: birth from unmatched detections, reporting after `min_hits`, deletion after
  `max_misses`.
- `Tracker`: per-frame predict, cost, match, update, birth, deletion and reporting, with
  class-aware matching.
- Pre-commit hook running the pinned clang-format; CI builds with `-Werror`.
- CI job running every test under AddressSanitizer and UndefinedBehaviorSanitizer.

### Changed

- The state Jacobian is named `jac` everywhere; the CV tests reuse the numeric Jacobian helper.

## [0.1.0] - 2026-10-26

M1: data in, results out.

### Added

- Detection loader for the CenterPoint nuScenes result file (drops the 3 non-tracking classes,
  takes yaw from the quaternion).
- Scene loader that orders frames by walking each scene's sample chain.
- Submission writer for the official nuScenes tracking format.
- Geometry module: poses, and yaw and quaternion conversion.
- Check that the official nuScenes scorer accepts a valid submission.
- CI on Ubuntu 22.04 (build, tests, clang-format) with pinned Eigen 3.4.0, nlohmann/json,
  GoogleTest and clang-format.

[0.2.0]: https://github.com/Moin-Palekar/mot3d-nuscenes/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/Moin-Palekar/mot3d-nuscenes/releases/tag/v0.1.0