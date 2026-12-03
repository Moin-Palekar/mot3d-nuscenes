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
  }
}

std::vector<TrackedBox> Tracker::Step(const std::vector<Detection>& detections, double dt,
                                      const std::string& sample_token) {
  // 1. Predict: move every track to where it should be now.
  for (Track& track : tracks_) {
    const ClassParams& own = ForClass(track.cls);
    PredictTrack(dt, own.noise, params_.motion_model, &track, own.velocity_motion);
  }

  // 2 and 3. Score and match one class at a time. Classes never match each other, so
  // one small table per class gives the same matches as one big table with every
  // cross-class pair ruled out, and the solver's work grows with the cube of the table size.
  std::vector<int> new_detections;
  std::array<std::vector<int>, kNumClasses> class_tracks;
  std::array<std::vector<int>, kNumClasses> class_detections;
  for (std::size_t t = 0; t < tracks_.size(); ++t) {
    class_tracks[static_cast<std::size_t>(tracks_[t].cls)].push_back(static_cast<int>(t));
  }
  for (std::size_t d = 0; d < detections.size(); ++d) {
    class_detections[static_cast<std::size_t>(detections[d].cls)].push_back(static_cast<int>(d));
  }
  for (std::size_t c = 0; c < kNumClasses; ++c) {
    const std::vector<int>& rows = class_tracks[c];      // tracks of this class
    const std::vector<int>& cols = class_detections[c];  // detections of this class
    if (rows.empty()) {
      // No tracks of this class: the solver cannot take a table with no rows, and every
      // detection starts a new track anyway.
      new_detections.insert(new_detections.end(), cols.begin(), cols.end());
      continue;
    }
    if (cols.empty()) {
      for (int t : rows) {
        MarkMissed(&tracks_[t]);
      }
      continue;
    }

    const ClassParams& own = class_params_[c];
    CostMatrix costs(rows.size(), std::vector<double>(cols.size()));
    for (std::size_t r = 0; r < rows.size(); ++r) {
      for (std::size_t k = 0; k < cols.size(); ++k) {
        double cost = PairCost(tracks_[rows[r]], detections[cols[k]], params_.cost_type, own.noise);
        // A pair over the class gate is ruled out before solving, so it cannot change
        // which other pairs get matched.
        if (cost > own.max_cost) {
          cost = std::numeric_limits<double>::infinity();
        }
        costs[r][k] = cost;
      }
    }
    const Assignment assignment = SolveAssignment(costs, own.max_cost);

    // 4. Apply the result, mapping table rows and columns back to tracks and detections.
    for (const auto& [r, k] : assignment.matches) {
      UpdateTrack(detections[cols[k]], own.noise, &tracks_[rows[r]], params_.use_velocity);
    }
    for (int r : assignment.unmatched_tracks) {
      MarkMissed(&tracks_[rows[r]]);
    }
    for (int k : assignment.unmatched_detections) {
      new_detections.push_back(cols[k]);
    }
  }
  // Births in detection order, so track ids do not depend on the order of the class loop.
  std::sort(new_detections.begin(), new_detections.end());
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
