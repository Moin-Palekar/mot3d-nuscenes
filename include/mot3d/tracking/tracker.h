#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "mot3d/io/detection.h"
#include "mot3d/io/submission_writer.h"
#include "mot3d/tracking/kalman_filter.h"
#include "mot3d/tracking/motion_model.h"
#include "mot3d/tracking/track.h"

namespace mot3d {

// Which cost scores a (track, detection) pair.
enum class CostType { kMahalanobis, kEuclidean, kIou };

// The settings one class can have of its own.
struct ClassParams {
  double max_cost = 3.64;
  bool velocity_motion = false;
  double coast_score_decay = 0.0;  // see TrackParams; 0 turns coasting off
  NoiseParams noise;
};

// Every setting of the tracker in one place.
struct TrackerParams {
  MotionModel motion_model = MotionModel::kCtrv;
  CostType cost_type = CostType::kMahalanobis;

  // Pairs costing more than this are never matched. 3.64 lets about 99% of true
  // matches through for Mahalanobis with 4 measured numbers. Euclidean and IoU
  // need their own values.
  double max_cost = 3.64;

  // Also blend the detector speed into every update (see UpdateSpeed).
  bool use_velocity = false;

  // Predict position with the detector's velocity vector instead of moving along
  // the heading (see PredictTrack).
  bool velocity_motion = false;

  NoiseParams noise;
  TrackParams track;

  // Optional settings per class, indexed by ClassId. A class left empty uses
  // max_cost and noise above. Small objects such as pedestrians need a tighter
  // gate and more trust in the detected position than cars and buses do.
  std::array<std::optional<ClassParams>, kNumClasses> per_class;
};

// The settings that apply to one class: its own if set, otherwise the global ones.
ClassParams ParamsFor(const TrackerParams& params, ClassId cls);

// Follows objects across the frames of one scene.
class Tracker {
 public:
  explicit Tracker(const TrackerParams& params);

  // Processes one frame and returns the boxes to report for it.
  // dt is the time in seconds since the previous frame of the same scene.
  std::vector<TrackedBox> Step(const std::vector<Detection>& detections, double dt,
                               const std::string& sample_token);

  // Forgets every track. Call at the start of each scene.
  // Ids keep counting up, so no id is ever reused.
  void Reset();

  const std::vector<Track>& tracks() const {
    return tracks_;
  }

 private:
  const ClassParams& ForClass(ClassId cls) const {
    return class_params_[static_cast<std::size_t>(cls)];
  }

  TrackerParams params_;
  std::array<ClassParams, kNumClasses> class_params_;  // resolved once, in the constructor
  double largest_max_cost_ = 0.0;                      // the loosest gate of any class
  std::vector<Track> tracks_;
  int next_id_ = 0;
};

}  // namespace mot3d
