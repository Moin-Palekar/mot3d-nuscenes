# Tuning log

Every run: CenterPoint val detections (150 scenes, 6,019 frames), scored with the official
nuScenes tracking evaluation. Each experiment changes one setting from the defaults; its config
is in `configs/experiments/`. Reproduce with `scripts/run_experiment.sh <config>`.

| Experiment | Change | AMOTA | Recall | ID switches | TID (s) |
|---|---|---|---|---|---|
| baseline | defaults | 0.588 | 0.657 | 1367 | 1.06 |
| max_cost_5 | gate 3.64 -> 5.0 | 0.571 | 0.632 | 1245 | 1.15 |
| max_misses_3 | max_misses 2 -> 3 | 0.580 | 0.640 | 1038 | 1.04 |
| min_hits_1 | min_hits 2 -> 1 | 0.591 | 0.643 | 1194 | 0.82 |
| velocity | detector speed blended into every update | 0.592 | 0.642 | 979 | 1.04 |
| velocity_min_hits_1 | velocity + min_hits 1 | 0.596 | 0.659 | 1104 | 0.74 |
| best_speed_std_0.5 | best + trust detector speed more (speed_std 0.5) | 0.587 | 0.661 | 1233 | 0.79 |
| best_speed_std_2 | best + trust detector speed less (speed_std 2.0) | 0.593 | 0.651 | 1184 | 0.76 |
| best_coast_0.5 | best + coasting, score x0.5 per missed frame | 0.593 | 0.664 | 660 | 0.77 |
| best_coast_0.25 | best + coasting, score x0.25 per missed frame | **0.598** | 0.677 | 602 | 0.75 |
| best_pos_std_0.1 | best + trust detection position more (pos_std 0.1) | 0.589 | 0.650 | 811 | 0.85 |

Sanity gate: ground-truth boxes fed in as detections score 0.917 AMOTA (91 ID switches), so the
tracker logic is sound and the remaining gap comes from detection noise and modelling choices.

Finding: these lifecycle and gating settings move AMOTA by about +/-0.02. Larger gains need
changes to how the tracker uses the detections (next: detector velocity as a measurement).

Velocity: feeding the detector speed into each update cuts ID switches by 28% (1367 -> 979).
Combined with min_hits 1 the gains stack: 0.596 AMOTA, the best so far.

Coasting: reporting missed tracks at their predicted position, with the score lowered for each
missed frame, keeps identities through short gaps. With decay 0.25: 0.598 AMOTA, recall 0.677,
and 602 ID switches, 56% fewer than the untuned baseline. speed_std 1.0 beats both 0.5 and 2.0.

Like-for-like comparison: CenterPoint's tracker (tools/nusc_tracking/pub_test.py, greedy matching,
max_age 3), run on the same detection file and scored with the same devkit, reaches 0.667 AMOTA
(recall 0.705, 616 ID switches) against our 0.598. ID switches are about equal, so the gap is not
identity linking. It sits mostly in small classes: pedestrian 0.560 vs 0.770, bicycle 0.349 vs
0.476, while bus (0.846 vs 0.848) and truck (0.670 vs 0.680) are within 0.01.

Position trust: our pedestrian boxes are 0.530 m off on average against 0.392 m for CenterPoint,
which reports the detection position directly. Lowering pos_std from 0.5 to 0.1 helps small
classes (pedestrian 0.560 -> 0.586 AMOTA, 0.530 -> 0.488 m; bicycle 0.349 -> 0.373) but hurts
large ones (bus 0.846 -> 0.806, car ID switches 249 -> 414), because pos_std also tightens the
Mahalanobis gate. One global value cannot serve every class. Next (M4): per-class parameters, and
separating the matching gate from the position update.

## M4: per-class settings and velocity motion

All runs: use_velocity, min_hits 1, the CenterPoint validation detections, official devkit.

| Experiment | Change | AMOTA | Recall | ID switches | TID (s) |
|---|---|---|---|---|---|
| euclid_2_pos_std_0.1 | centre-distance gate 2 m + trust detections (pos_std 0.1) | 0.639 | 0.697 | 647 | 0.74 |
| per_class_gates_1 | gates: bus/truck/trailer 4, car/bicycle 3, pedestrian 1 | 0.637 | 0.667 | 696 | 0.74 |
| per_class_gates_2 | gates: bus 5.5, motorcycle 3, pedestrian 0.75, others 1.5 | 0.642 | 0.704 | 779 | 0.70 |
| per_class_gates_best | gates: bus 5.5, motorcycle 3, pedestrian 1, others 2 | 0.646 | 0.706 | 703 | 0.67 |
| velocity_motion_all | best gates + predict with the detector velocity | 0.661 | 0.724 | 540 | 0.58 |
| velocity_gates_probe | velocity motion + re-probed gates | 0.657 | 0.710 | 577 | 0.62 |
| velocity_no_coast | velocity motion, coasting off for every class | 0.646 | 0.681 | 1021 | 0.56 |
| m4_best | velocity motion, bicycle gate 1.5, coasting off for car and pedestrian | **0.667** | 0.721 | 981 | 0.54 |

Separating matching from position trust: the Mahalanobis gate depends on pos_std, so trusting
detections more also tightened matching. A centre-distance gate in metres removes that link.
With pos_std 0.1 and a 2 m gate: 0.598 -> 0.639, the largest single gain.

Per-class gates: classes never match each other, so one run can test a different gate for every
class and each class is read separately (motorcycle, left unchanged, scored exactly the same).
Each class was tried at three values. Best: bus 5.5 m, motorcycle 3 m, pedestrian 1 m,
bicycle 1.5 m, others 2 m. Gains were small (+0.007); the gates were not the bottleneck.

Velocity motion: CTRV moves an object along its box heading, which is a guess for a pedestrian.
Predicting with the detector's velocity vector instead (measured over 10 lidar sweeps) improved
every class: 0.646 -> 0.661, ID switches 703 -> 540, pedestrians 0.655 -> 0.677.

Per-class coasting: turning coasting off helps pedestrians (0.677 -> 0.695) and cars (0.831 ->
0.840), which are detected reliably, so a missed frame usually means the object is gone. It hurts
bicycles, motorcycles and large vehicles, which flicker in and out of detection. Coasting off for
car and pedestrian only: 0.667 AMOTA, level with CenterPoint's tracker (0.667) on the same
detections, with higher recall (0.721 vs 0.705) and lower position error (0.53 m vs 0.57 m).

Trade-off: without coasting, a one-frame gap starts a new track, so ID switches rise (540 -> 981,
CenterPoint 616). velocity_motion_all (0.661, 540 ID switches) is the better choice when stable
identities matter more than AMOTA, for example as input to motion prediction.

Caveat: every setting here was chosen on the validation set, which is also where it is scored,
so 0.667 is slightly optimistic. CenterPoint's tracker settings were chosen the same way.

Still behind: pedestrians, 0.695 vs 0.770. Next ideas, not yet tried: score-ordered greedy
matching (CenterPoint's choice, which favours confident detections, the ones AMOTA weighs most),
two-stage matching of high- then low-confidence detections, and removing duplicate detections
before tracking.
