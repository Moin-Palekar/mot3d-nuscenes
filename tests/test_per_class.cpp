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

// Writes `text` to a file in the test temp folder and returns its path.
std::string WriteConfig(const std::string& name, const std::string& text) {
  const std::string path = ::testing::TempDir() + name;
  std::ofstream file(path);
  file << text;
  return path;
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

TEST(PerClassConfigTest, ClassStartsFromGlobalsAndOverridesWhatItLists) {
  const std::string path = WriteConfig("per_class_ok.json",
                                       R"({"max_cost": 3.0, "noise": {"accel_std": 2.0},
          "per_class": {"pedestrian": {"max_cost": 1.0, "noise": {"pos_std": 0.1}}}})");
  RunConfig config;
  std::string error;
  ASSERT_TRUE(LoadRunConfig(path, &config, &error)) << error;

  const auto& pedestrian = config.tracker.per_class[Index(ClassId::kPedestrian)];
  ASSERT_TRUE(pedestrian.has_value());
  EXPECT_DOUBLE_EQ(pedestrian->max_cost, 1.0);
  EXPECT_DOUBLE_EQ(pedestrian->noise.pos_std, 0.1);
  EXPECT_DOUBLE_EQ(pedestrian->noise.accel_std, 2.0);  // inherited from the global noise
  EXPECT_FALSE(config.tracker.per_class[Index(ClassId::kCar)].has_value());
}

TEST(PerClassConfigTest, RejectsUnknownClass) {
  const std::string path = WriteConfig("per_class_dog.json", R"({"per_class": {"dog": {}}})");
  RunConfig config;
  std::string error;
  EXPECT_FALSE(LoadRunConfig(path, &config, &error));
  EXPECT_NE(error.find("dog"), std::string::npos);
}

TEST(PerClassConfigTest, RejectsUnknownKeyInsideAClass) {
  const std::string path =
      WriteConfig("per_class_gate.json", R"({"per_class": {"pedestrian": {"gate": 1.0}}})");
  RunConfig config;
  std::string error;
  EXPECT_FALSE(LoadRunConfig(path, &config, &error));
  EXPECT_NE(error.find("gate"), std::string::npos);
}

TEST(PerClassParamsTest, UsesOwnSettingsWhenSetAndGlobalsOtherwise) {
  TrackerParams params;
  params.max_cost = 3.0;
  ClassParams pedestrian;
  pedestrian.max_cost = 1.0;
  params.per_class[Index(ClassId::kPedestrian)] = pedestrian;

  EXPECT_DOUBLE_EQ(ParamsFor(params, ClassId::kPedestrian).max_cost, 1.0);
  EXPECT_DOUBLE_EQ(ParamsFor(params, ClassId::kCar).max_cost, 3.0);
}

TEST(PerClassTrackerTest, EachClassUsesItsOwnGate) {
  TrackerParams params;
  params.cost_type = CostType::kEuclidean;
  params.max_cost = 2.0;
  ClassParams pedestrian;
  pedestrian.max_cost = 0.5;
  pedestrian.noise = params.noise;
  params.per_class[Index(ClassId::kPedestrian)] = pedestrian;
  Tracker tracker(params);

  tracker.Step({MakeDetection(ClassId::kPedestrian, 0.0), MakeDetection(ClassId::kCar, 100.0)}, 0.5,
               "frame_1");
  // Both objects moved 1 m: inside the car gate (2 m), outside the pedestrian gate (0.5 m).
  tracker.Step({MakeDetection(ClassId::kPedestrian, 1.0), MakeDetection(ClassId::kCar, 101.0)}, 0.5,
               "frame_2");

  int car_tracks = 0;
  int pedestrian_tracks = 0;
  for (const Track& track : tracker.tracks()) {
    if (track.cls == ClassId::kCar) {
      ++car_tracks;
      EXPECT_EQ(track.hits, 2);  // matched: the same track continued
    } else if (track.cls == ClassId::kPedestrian) {
      ++pedestrian_tracks;
    }
  }
  EXPECT_EQ(car_tracks, 1);
  EXPECT_EQ(pedestrian_tracks, 2);  // not matched: the old track missed and a new one started
}

}  // namespace
}  // namespace mot3d
