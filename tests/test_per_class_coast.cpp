#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "mot3d/io/run_config.h"
#include "mot3d/tracking/tracker.h"

namespace mot3d {
namespace {

std::size_t Index(ClassId cls) {
  return static_cast<std::size_t>(cls);
}

Detection MakeDetection(ClassId cls, double x) {
  Detection det;
  det.sample_token = "frame";
  det.center = Eigen::Vector3d(x, 0.0, 0.0);
  det.size = Eigen::Vector3d(1.0, 1.0, 1.0);
  det.score = 0.9;
  det.cls = cls;
  return det;
}

TEST(PerClassCoastTest, OnlyClassesWithCoastingReportMissedTracks) {
  TrackerParams params;
  params.cost_type = CostType::kEuclidean;
  params.max_cost = 2.0;
  params.track.min_hits = 1;
  params.track.coast_score_decay = 0.0;  // coasting off by default
  ClassParams pedestrian = ParamsFor(params, ClassId::kPedestrian);
  pedestrian.coast_score_decay = 0.5;  // on for pedestrians only
  params.per_class[Index(ClassId::kPedestrian)] = pedestrian;
  Tracker tracker(params);

  tracker.Step({MakeDetection(ClassId::kPedestrian, 0.0), MakeDetection(ClassId::kCar, 100.0)}, 0.5,
               "frame_1");
  // Frame 2: neither is detected, only an unrelated truck far away.
  const std::vector<TrackedBox> reported =
      tracker.Step({MakeDetection(ClassId::kTruck, 1000.0)}, 0.5, "frame_2");

  int cars = 0;
  int pedestrians = 0;
  double pedestrian_score = 0.0;
  for (const TrackedBox& box : reported) {
    if (box.box.cls == ClassId::kCar) {
      ++cars;
    } else if (box.box.cls == ClassId::kPedestrian) {
      ++pedestrians;
      pedestrian_score = box.box.score;
    }
  }
  EXPECT_EQ(cars, 0);         // car coasting is off: the missed car is not reported
  EXPECT_EQ(pedestrians, 1);  // pedestrian coasting is on: reported at its prediction
  EXPECT_DOUBLE_EQ(pedestrian_score, 0.45);  // 0.9 lowered once by 0.5
}

TEST(PerClassCoastTest, ConfigSetsItGloballyAndPerClass) {
  const std::string path = ::testing::TempDir() + "per_class_coast.json";
  {
    std::ofstream file(path);
    file << R"({"coast_score_decay": 0.25,
                "per_class": {"pedestrian": {"coast_score_decay": 0.0}}})";
  }
  RunConfig config;
  std::string error;
  ASSERT_TRUE(LoadRunConfig(path, &config, &error)) << error;
  EXPECT_DOUBLE_EQ(ParamsFor(config.tracker, ClassId::kCar).coast_score_decay, 0.25);
  EXPECT_DOUBLE_EQ(ParamsFor(config.tracker, ClassId::kPedestrian).coast_score_decay, 0.0);
}

}  // namespace
}  // namespace mot3d
