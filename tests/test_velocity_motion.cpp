#include <cmath>
#include <fstream>
#include <string>

#include <gtest/gtest.h>

#include "mot3d/io/run_config.h"
#include "mot3d/tracking/track.h"
#include "mot3d/tracking/tracker.h"

namespace mot3d {
namespace {

// A pedestrian whose box faces north (yaw 90 degrees) but who walks east at 1.4 m/s.
Detection SidewaysWalker() {
  Detection det;
  det.sample_token = "frame";
  det.center = Eigen::Vector3d(0.0, 0.0, 0.0);
  det.size = Eigen::Vector3d(0.6, 0.6, 1.7);
  det.yaw = M_PI / 2.0;
  det.velocity = Eigen::Vector2d(1.4, 0.0);
  det.velocity_valid = true;
  det.score = 0.9;
  det.cls = ClassId::kPedestrian;
  return det;
}

TEST(VelocityMotionTest, MovesAlongDetectorVelocityNotHeading) {
  NoiseParams noise;
  Track track = StartTrack(SidewaysWalker(), 0, noise);
  PredictTrack(0.5, noise, MotionModel::kCtrv, &track, /*velocity_motion=*/true);
  EXPECT_NEAR(track.filter.mean[kX], 0.7, 1e-9);  // 1.4 m/s east for 0.5 s
  EXPECT_NEAR(track.filter.mean[kY], 0.0, 1e-9);
}

TEST(VelocityMotionTest, HeadingMotionIgnoresSidewaysVelocity) {
  // Without velocity motion, the speed along the heading (north) is 0, so the
  // prediction stays put: the failure velocity motion fixes.
  NoiseParams noise;
  Track track = StartTrack(SidewaysWalker(), 0, noise);
  PredictTrack(0.5, noise, MotionModel::kCtrv, &track, /*velocity_motion=*/false);
  EXPECT_NEAR(track.filter.mean[kX], 0.0, 1e-6);
}

TEST(VelocityMotionTest, WithoutDetectorVelocityFallsBackToTheFilter) {
  NoiseParams noise;
  Detection det = SidewaysWalker();
  det.velocity_valid = false;
  Track track = StartTrack(det, 0, noise);
  PredictTrack(0.5, noise, MotionModel::kCtrv, &track, /*velocity_motion=*/true);
  EXPECT_NEAR(track.filter.mean[kX], 0.0, 1e-6);
}

TEST(VelocityMotionTest, ConfigSetsItGloballyAndPerClass) {
  const std::string path = ::testing::TempDir() + "velocity_motion.json";
  {
    std::ofstream file(path);
    file << R"({"velocity_motion": true,
                "per_class": {"pedestrian": {"velocity_motion": false}}})";
  }
  RunConfig config;
  std::string error;
  ASSERT_TRUE(LoadRunConfig(path, &config, &error)) << error;
  EXPECT_TRUE(ParamsFor(config.tracker, ClassId::kCar).velocity_motion);
  EXPECT_FALSE(ParamsFor(config.tracker, ClassId::kPedestrian).velocity_motion);
}

}  // namespace
}  // namespace mot3d
