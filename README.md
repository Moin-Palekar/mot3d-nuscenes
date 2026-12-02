# mot3d_nuscenes

[![CI](https://github.com/Moin-Palekar/mot3d-nuscenes/actions/workflows/ci.yml/badge.svg)](https://github.com/Moin-Palekar/mot3d-nuscenes/actions/workflows/ci.yml)

A self-driving car's detector tells it where things are in one frame. It does not tell it
that the pedestrian it sees now is the same one it saw half a second ago. That is the
tracker's job, and I wanted to understand it properly, so I built one from scratch in C++17
and scored it on the official nuScenes tracking benchmark.

Each frame, it takes the 3D boxes a lidar detector found, links them to the objects it is
already following, and keeps a stable ID for every car, pedestrian and cyclist over time.

**Result: 59.8 AMOTA** on the nuScenes validation set (150 scenes, 6019 frames).

![Bird's-eye view of scene-0103](docs/media/bev_scene-0103_best.gif)

*scene-0103 from above. The ego car (black) is at the centre, pointing up. Green: a tracked
object and its ID. Red: a real object I missed. Orange: a box I reported where nothing was
within 2 m. Made with `scripts/plot_bev.py`.*

## How it works

For every frame:

1. **Predict.** An extended Kalman filter moves each track forward to the current time
   with a constant turn rate and velocity (CTRV) motion model. State: x, y, z, heading,
   speed, turn rate.
2. **Score every track-detection pair.** Mahalanobis distance between the predicted box and
   each detection of the same class, so a track that is uncertain accepts a larger error.
3. **Assign.** The Hungarian algorithm picks the pairing with the lowest total cost; pairs
   above the gate stay unmatched.
4. **Update.** Matched tracks correct their state with the detected position and heading,
   plus the detector's own speed estimate, and take the detection's size.
5. **Manage tracks.** Unmatched detections start new tracks. Tracks that miss a frame keep
   being reported at their predicted position with a lower score, and are deleted after
   too many misses.

I wrote the filter, the analytic Jacobians, the Hungarian solver, the track lifecycle and
the JSON run configs myself. The only libraries are Eigen for the maths and nlohmann/json
for reading files. 106 unit tests run in CI, plus a second CI job under AddressSanitizer
and UndefinedBehaviorSanitizer.

## Results

All numbers: nuScenes validation split, official devkit metrics, detections from
CenterPoint's released validation file.

| Run | AMOTA | AMOTP (m) | Recall | ID switches |
|---|---|---|---|---|
| Ground-truth boxes as input (sanity check) | 0.917 | | | 91 |
| My tracker, default settings | 0.588 | 0.718 | 0.657 | 1367 |
| My tracker, tuned (`configs/best.json`) | **0.598** | 0.579 | 0.677 | 602 |
| CenterPoint's tracker, same detections | 0.667 | 0.573 | 0.705 | 616 |

**I checked the tracker before trusting any number.** A low score can mean the tracking
logic is wrong, or that the detections are noisy. To tell them apart, I fed in the real
annotated boxes as if they were detections. The tracker scored 0.917, so the logic works,
and the rest of the table is about noise and modelling choices.

**Tuning** (every experiment is in [docs/tuning.md](docs/tuning.md)): using the detector's
speed in every update, showing new tracks right away, and coasting through short gaps cut
ID switches by 56% (1367 to 602) and position error from 0.72 m to 0.58 m.

**I am 6.9 points behind CenterPoint's tracker, and I wanted to know exactly why.** I ran
their tracker on the same detection file and scored it the same way. ID switches are about
equal, and on buses and trucks we are within 0.01. The whole gap is small objects:

| Class | My tracker | CenterPoint |
|---|---|---|
| pedestrian | 0.560 | 0.770 |
| bicycle | 0.349 | 0.476 |
| car | 0.779 | 0.838 |

My pedestrian boxes sit 0.53 m from the truth on average, against 0.39 m for CenterPoint,
which reports the detection position directly. My filter blends the detection with its own
prediction, and that prediction moves an object along its heading, which is reliable for a
car and noisy for a person.

So I told the filter to trust detections more (`pos_std` 0.5 to 0.1). Pedestrians improved
to 0.586, but buses and cars got worse, because the same setting also tightens the matching
gate. One knob was doing two jobs, and no single value suits every class. That is what I am
working on next: per-class parameters, and separating the matching gate from the position
update.

## Reproduce

Needs CMake, Ninja, a C++17 compiler and Eigen. Scoring and plots need Python 3 with
`nuscenes-devkit` and `matplotlib`.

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

## Layout

```
include/mot3d/   headers: geometry, io, tracking
src/             implementation
apps/            run_tracker command-line tool
tests/           GoogleTest unit tests
configs/         best.json and one JSON file per tuning experiment
scripts/         scoring, experiments, results tables, plots
docs/            SPEC.md, tuning.md
```

## Roadmap

- [x] Filter, motion models, costs, Hungarian assignment, track lifecycle
- [x] End-to-end runner, official scoring, ground-truth sanity check
- [x] Tuning log and like-for-like comparison with CenterPoint's tracker
- [ ] Per-class parameters; separate matching gate from position update; ablations
      (CTRV vs constant velocity, cost functions)
- [ ] Timing benchmarks and clang-tidy
- [ ] Failure gallery and camera view next to the bird's-eye view

See [docs/SPEC.md](docs/SPEC.md) for the full system specification.

## License

MIT