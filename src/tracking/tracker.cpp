#include "mot3d/tracking/tracker.h"

#include <algorithm>
#include <limits>

#include "mot3d/tracking/cost.h"
#include "mot3d/tracking/hungarian.h"

namespace mot3d {
namespace {

// How badly a track fits a detection. Lower is better.
// Different classes never match: a car track must not take a pedestrian box.
double PairCost(const Track& track, const Detection& det, CostType cost_type,
                const NoiseParams& noise) {
  if (track.cls != det.cls) {
    return std::numeric_limits<double>::infinity();
  }
  switch (cost_type) {
    case CostType::kEuclidean:
      return EuclideanCost(track.filter, det);
    case CostType::kIou:
      return IouCost(track, det);
    case CostType::kMahalanobis:
      break;
  }
  return MahalanobisCost(track.filter, det, noise);
}

}  // namespace

ClassParams ParamsFor(const TrackerParams& params, ClassId cls) {
  const std::optional<ClassParams>& own = params.per_class[static_cast<std::size_t>(cls)];
  if (own) {
    return *own;
  }
  ClassParams global;
  global.max_cost = params.max_cost;
  global.noise = params.noise;
  global.velocity_motion = params.velocity_motion;
  global.coast_score_decay = params.track.coast_score_decay;
  return global;
}

Tracker::Tracker(const TrackerParams& params) : params_(params) {
  for (std::size_t c = 0; c < kNumClasses; ++c) {
    class_params_[c] = ParamsFor(params_, static_cast<ClassId>(c));
    largest_max_cost_ = std::max(largest_max_cost_, class_params_[c].max_cost);
  }
}

std::vector<TrackedBox> Tracker::Step(const std::vector<Detection>& detections, double dt,
                                      const std::string& sample_token) {
  // 1. Predict: move every track to where it should be now.
  for (Track& track : tracks_) {
    const ClassParams& own = ForClass(track.cls);
    PredictTrack(dt, own.noise, params_.motion_model, &track, own.velocity_motion);
  }

  // 2 and 3. Score every pair, then match.
  std::vector<int> new_detections;
  if (tracks_.empty()) {
    // With no tracks the table has no rows, so the solver cannot see the
    // detections. Every detection starts a new track.
    for (std::size_t d = 0; d < detections.size(); ++d) {
      new_detections.push_back(static_cast<int>(d));
    }
  } else {
    CostMatrix costs(tracks_.size(), std::vector<double>(detections.size()));
    for (std::size_t t = 0; t < tracks_.size(); ++t) {
      const ClassParams& own = ForClass(tracks_[t].cls);
      for (std::size_t d = 0; d < detections.size(); ++d) {
        double cost = PairCost(tracks_[t], detections[d], params_.cost_type, own.noise);
        // The solver gates every pair at the loosest gate of any class. A class
        // with a tighter gate rules out its own pairs here, the same way a class
        // mismatch does. With no per-class settings every gate equals the loosest
        // one, so nothing changes.
        if (own.max_cost < largest_max_cost_ && cost > own.max_cost) {
          cost = std::numeric_limits<double>::infinity();
        }
        costs[t][d] = cost;
      }
    }
    const Assignment assignment = SolveAssignment(costs, largest_max_cost_);

    // 4. Apply the result.
    for (const auto& [t, d] : assignment.matches) {
      UpdateTrack(detections[d], ForClass(tracks_[t].cls).noise, &tracks_[t], params_.use_velocity);
    }
    for (int t : assignment.unmatched_tracks) {
      MarkMissed(&tracks_[t]);
    }
    new_detections = assignment.unmatched_detections;
  }
  for (int d : new_detections) {
    tracks_.push_back(StartTrack(detections[d], next_id_++, ForClass(detections[d].cls).noise));
  }

  // 5. Delete tracks that have been missing too long.
  tracks_.erase(
      std::remove_if(tracks_.begin(), tracks_.end(),
                     [this](const Track& track) { return ShouldDelete(track, params_.track); }),
      tracks_.end());

  // 6. Report the tracks that are confirmed and were seen this frame.
  std::vector<TrackedBox> reported;
  for (const Track& track : tracks_) {
    // Coasting is per class: a missed pedestrian or car is usually really gone,
    // while bicycles and large vehicles flicker in and out of detection.
    TrackParams report = params_.track;
    report.coast_score_decay = ForClass(track.cls).coast_score_decay;
    if (ShouldReport(track, report)) {
      TrackedBox box = ToTrackedBox(track, sample_token);
      box.box.score = ReportedScore(track, report);
      reported.push_back(box);
    }
  }
  return reported;
}

void Tracker::Reset() {
  tracks_.clear();
}

}  // namespace mot3d
