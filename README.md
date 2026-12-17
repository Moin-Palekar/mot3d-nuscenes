# mot3d_nuscenes

[![CI](https://github.com/Moin-Palekar/mot3d-nuscenes/actions/workflows/ci.yml/badge.svg)](https://github.com/Moin-Palekar/mot3d-nuscenes/actions/workflows/ci.yml)

A self-driving car's detector tells it where things are in one frame. It does not tell it
that the pedestrian it sees now is the same one it saw half a second ago. That is the
tracker's job, and I wanted to understand it properly, so I built one from scratch in C++17
and scored it on the official nuScenes tracking benchmark.

Each frame, it takes the 3D boxes a lidar detector found, links them to the objects it is
already following, and keeps a stable ID for every car, pedestrian and cyclist over time.

**Result: 66.7 AMOTA** on the nuScenes validation set (150 scenes, 6019 frames), level with
CenterPoint's own tracker on the same detections, at **0.27 ms per frame** on a laptop.

![Bird's-eye view of scene-0103](docs/media/bev_scene-0103_best.gif)

*scene-0103 from above. The ego car (black) is at the centre, pointing up. Green: a tracked
object and its ID. Red: a real object I missed. Orange: a box I reported where nothing was
within 2 m. Made with `scripts/plot_bev.py`.*

## How it works

For every frame:

1. **Predict.** An extended Kalman filter moves each track forward to the current time
   (state: x, y, z, heading, speed, turn rate). The position is moved by the detector's
   velocity vector, because a box heading is a guess for objects like pedestrians.
2. **Score every track-detection pair.** Distance between the predicted centre and each
   detection of the same class. Mahalanobis distance and 3D IoU are also implemented.
3. **Assign.** The Hungarian algorithm picks the pairing with the lowest total cost. Each class
   has its own gate: 1 m for pedestrians, 2 m for cars, 5.5 m for buses.
4. **Update.** Matched tracks correct their state with the detected position and heading,
   plus the detector's own speed estimate, and take the detection's size.
5. **Manage tracks.** Unmatched detections start new tracks. For classes that flicker in and
   out of detection (bicycles, motorcycles, large vehicles), a missed track keeps being
   reported at its prediction with a lower score; for cars and pedestrians it is not.
   Tracks are deleted after too many misses.

Every setting can differ per class and lives in a JSON config (`configs/best.json`).

I wrote the filter, the analytic Jacobians, the Hungarian solver, the track lifecycle and
the JSON run configs myself. The only libraries are Eigen for the maths and nlohmann/json
for reading files. CI runs 120 unit tests, the same tests again under AddressSanitizer and
UndefinedBehaviorSanitizer, clang-tidy static analysis, and a formatting check on every push.

## Results

All numbers: nuScenes validation split, official devkit metrics, detections from
CenterPoint's released validation file.

| Run | AMOTA | AMOTP (m) | Recall | ID switches |
|---|---|---|---|---|
| Ground-truth boxes as input (sanity check) | 0.917 | | | 91 |
| My tracker, default settings | 0.588 | 0.718 | 0.657 | 1367 |
| Tuned lifecycle and detector speed (v0.3.0) | 0.598 | 0.579 | 0.677 | 602 |
| + centre-distance gate, per-class gates | 0.646 | 0.553 | 0.706 | 703 |
| + velocity motion | 0.661 | **0.523** | **0.724** | **540** |
| + per-class coasting (`configs/best.json`) | **0.667** | 0.533 | 0.721 | 981 |
| CenterPoint's tracker, same detections | 0.667 | 0.573 | 0.705 | 616 |

**I checked the tracker before trusting any number.** A low score can mean the tracking
logic is wrong, or that the detections are noisy. To tell them apart, I fed in the real
annotated boxes as if they were detections. The tracker scored 0.917, so the logic works,
and the rest of the table is about noise and modelling choices.

**Then I compared like for like.** I ran CenterPoint's tracker on the same detection file and
scored it the same way: 0.667 against my 0.598. The gap was mostly small objects (pedestrians
0.560 vs 0.770), and my pedestrian boxes sat 0.53 m from the truth against 0.39 m.

**Three changes closed it, each with a measured reason** (every run is in
[docs/tuning.md](docs/tuning.md)):

1. **Separate matching from position trust.** Trusting detections more helped pedestrians but
   hurt buses, because in my Mahalanobis cost the same setting also tightened the matching
   gate. Matching on plain centre distance removed that link: 0.598 to 0.639.
2. **Predict with the detector's velocity.** My motion model moved objects along their box
   heading, which for a person is close to a guess. The detector measures velocity over 10 lidar
   sweeps, so its direction is reliable. Every class improved: 0.646 to 0.661.
3. **Set gates and coasting per class.** Classes never match each other, so one run can try a
   different setting for every class. Coasting through missed frames helps bicycles and buses,
   which flicker in and out of detection, and hurts pedestrians and cars, which do not.

| Class | My tracker | CenterPoint |
|---|---|---|
| bus | **0.863** | 0.848 |
| car | **0.840** | 0.838 |
| truck | **0.687** | 0.680 |
| motorcycle | **0.645** | 0.602 |
| bicycle | **0.482** | 0.476 |
| trailer | 0.454 | **0.457** |
| pedestrian | 0.695 | **0.770** |

**What I would tell you before you trust 0.667:**

- **It trades identity for score.** Turning coasting off for cars and pedestrians raises ID
  switches (540 to 981). When stable identities matter more, for example as input to motion
  prediction, the velocity-motion config (0.661, 540 ID switches) is the better choice.
- **The settings were chosen on the validation set,** which is also where they are scored, so
  the number is slightly optimistic. CenterPoint's tracker was tuned the same way.
- **Pedestrians are still behind.** Next ideas: score-ordered greedy matching (CenterPoint's
  choice, which favours the confident detections AMOTA weighs most), two-stage matching of high-
  then low-confidence detections, and removing duplicate detections before tracking.

## Speed

One thread, Release build, on a MacBook Air, timing only the tracking step of each frame
(84 detections per frame on average). nuScenes delivers a frame every 500 ms.

| Matching | Mean | Median | p99 | Max |
|---|---|---|---|---|
| One assignment table for all classes | 2.62 ms | 1.84 ms | 11.3 ms | 27.4 ms |
| One table per class | **0.27 ms** | **0.18 ms** | **1.2 ms** | **1.9 ms** |

The Hungarian solver's work grows with the cube of the table size, and I was building one table
with every track against every detection. Classes never match each other, so most of that table
was ruled out anyway. Solving one small table per class is about 10 times faster, and AMOTA is
unchanged at 0.667 (every class identical to three decimals). `run_tracker` prints these numbers
on every run.

## Reproduce

Needs CMake, Ninja, a C++17 compiler and Eigen. Scoring and plots need Python 3 with
`nuscenes-devkit` and `matplotlib`.

One command checks the headline result: `scripts/reproduce.sh` builds, runs the tests, tracks
the validation set with `configs/best.json`, scores it with the official devkit and prints PASS if
AMOTA is 0.667 (about 15 minutes, most of it the scorer). The steps it runs are below.

```bash
# Build and test
cmake -B build -G Ninja
cmake --build build
ctest --test-dir build --output-on-failure

# Track the validation set (data/ holds the nuScenes v1.0-trainval tables
# and the detection file)
./build/apps/run_tracker data/detections/infos_val_10sweeps_withvelo_filter_True.json \
  data/v1.0-trainval results/submission.json configs/best.json

# Score with the official devkit
scripts/evaluate.sh results/submission.json results/eval

# One experiment = one JSON config: track, score, print a summary line
scripts/run_experiment.sh configs/experiments/velocity.json

# Bird's-eye-view frames and GIF for one scene
scripts/plot_bev.py results/submission.json results/bev --scene scene-0103
```

## ROS 2

![Tracked objects around the ego car in Foxglove, replayed from scene-0103](docs/media/mot3d_demo.gif)

The tracker also runs as a ROS 2 (Jazzy) node on replayed nuScenes drive logs, with live 3D
visualisation in Foxglove. The core library has no ROS dependency; the ROS packages wrap it.

- `detection_player` reads one scene's detections and publishes them frame by frame at the
  recorded 2 Hz, along with the ego pose as a `map -> ego` transform.
- `tracker_node` runs the same tracker and config as the benchmark (`configs/best.json`) and
  publishes tracked objects (`vision_msgs/Detection3DArray`) plus coloured boxes with ID labels
  (`visualization_msgs/MarkerArray`).
- `mot3d_msgs` adds velocity to `vision_msgs/Detection3D`, because the tracker uses it.
- `demo.launch.py` starts replay, tracking, the Foxglove bridge and optional MCAP recording, and
  stops everything cleanly when the scene ends.

```bash
# Build the image (ROS 2 Jazzy + colcon + vision_msgs + foxglove_bridge)
docker build -t mot3d-ros ros2

# Export the scene's ego poses (in the .venv with nuscenes-devkit)
python scripts/export_ego_poses.py --scene scene-0103 --out data/ego_poses/scene-0103.json

# Replay, track and record one pass to data/recordings/scene-0103/
docker run --rm --init -v "$PWD":/ws/src/mot3d_nuscenes mot3d-ros bash -c '
  source /opt/ros/jazzy/setup.bash &&
  colcon build --base-paths /ws/src/mot3d_nuscenes/ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release &&
  source install/setup.bash &&
  ros2 launch mot3d_ros demo.launch.py bridge:=false record:=true'
```

Open the `.mcap` file in [Foxglove](https://app.foxglove.dev), set the 3D panel's display frame to
`ego`, and turn on `/tracks/markers` and `/ego/marker`. For a live view instead, run the launch
file with `-p 8765:8765` and the default `bridge:=true`, and connect Foxglove to
`ws://localhost:8765`.

## Layout

```
include/mot3d/   headers: geometry, io, tracking
src/             implementation
apps/            run_tracker command-line tool
tests/           GoogleTest unit tests
configs/         best.json and one JSON file per tuning experiment
scripts/         scoring, experiments, results tables, plots
ros2/            Dockerfile, mot3d_msgs, mot3d_ros (tracker node, replay node, launch file)
docs/            tuning.md (every experiment), media/
```

## Roadmap

- [x] Filter, motion models, costs, Hungarian assignment, track lifecycle
- [x] End-to-end runner, official scoring, ground-truth sanity check
- [x] Tuning log and like-for-like comparison with CenterPoint's tracker
- [x] Per-class gates and coasting, velocity motion: level with CenterPoint's tracker
- [x] Timing, a 10x faster per-class solver, and clang-tidy in CI
- [x] ROS 2 node with live visualisation
- [ ] Interactive browser demo: the tracker compiled to WebAssembly, camera and bird's-eye views

## License

MIT
