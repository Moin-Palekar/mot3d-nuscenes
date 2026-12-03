#include "mot3d/tracking/track.h"

#include <cmath>

#include "mot3d/tracking/cost.h"

namespace mot3d {

Track StartTrack(const Detection& det, int id, const NoiseParams& noise) {
  // Keep only the part of the detector's velocity that points along the heading.
  double speed = 0.0;
  if (det.velocity_valid) {
    speed = det.velocity.x() * std::cos(det.yaw) + det.velocity.y() * std::sin(det.yaw);
  }

  Track track;
  track.id = id;
  track.cls = det.cls;
  track.filter = InitFilter(ToMeasurement(det), speed, noise);
  track.size = det.size;
  track.score = det.score;
  track.det_velocity = det.velocity;
  track.det_velocity_valid = det.velocity_valid;
  track.hits = 1;
  track.misses = 0;
  return track;
}

void PredictTrack(double dt, const NoiseParams& noise, MotionModel model, Track* track,
                  bool velocity_motion) {
  const double x = track->filter.mean[kX];
  const double y = track->filter.mean[kY];
  PredictFilter(dt, noise, &track->filter, model);
  if (velocity_motion && track->det_velocity_valid) {
    // The heading of a small object (a pedestrian is roughly round) is a guess, so
    // moving along it can send the prediction the wrong way. The detector measures
    // velocity over 10 lidar sweeps, so its direction is reliable.
    track->filter.mean[kX] = x + track->det_velocity.x() * dt;
    track->filter.mean[kY] = y + track->det_velocity.y() * dt;
  }
}

void UpdateTrack(const Detection& det, const NoiseParams& noise, Track* track, bool use_velocity) {
  UpdateFilter(ToMeasurement(det), noise, &track->filter);
  if (use_velocity && det.velocity_valid) {
    // Project onto the track heading, which is steadier than the detection heading
    // (the detector sometimes flips a box by 180 degrees).
    const double yaw = track->filter.mean[kYaw];
    UpdateSpeed(det.velocity.x() * std::cos(yaw) + det.velocity.y() * std::sin(yaw), noise,
                &track->filter);
  }
  track->size = det.size;
  track->score = det.score;
  if (det.velocity_valid) {
    track->det_velocity = det.velocity;
    track->det_velocity_valid = true;
  }
  ++track->hits;
  track->misses = 0;  // a match ends the missed-in-a-row streak
}

void MarkMissed(Track* track) {
  ++track->misses;
}

bool ShouldReport(const Track& track, const TrackParams& params) {
  return track.hits >= params.min_hits && (track.misses == 0 || params.coast_score_decay > 0.0);
}

double ReportedScore(const Track& track, const TrackParams& params) {
  return track.score * std::pow(params.coast_score_decay, track.misses);
}

bool ShouldDelete(const Track& track, const TrackParams& params) {
  return track.misses > params.max_misses;
}

TrackedBox ToTrackedBox(const Track& track, const std::string& sample_token) {
  const State& mean = track.filter.mean;
  const double yaw = mean[kYaw];

  TrackedBox out;
  out.track_id = track.id;
  out.box.sample_token = sample_token;
  out.box.center = Eigen::Vector3d(mean[kX], mean[kY], mean[kZ]);
  out.box.size = track.size;
  out.box.yaw = yaw;
  out.box.velocity = mean[kSpeed] * Eigen::Vector2d(std::cos(yaw), std::sin(yaw));
  out.box.velocity_valid = true;
  out.box.score = track.score;
  out.box.cls = track.cls;
  return out;
}

}  // namespace mot3d