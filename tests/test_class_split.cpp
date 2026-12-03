#include <vector>

#include <gtest/gtest.h>

#include "mot3d/tracking/tracker.h"

namespace mot3d {
namespace {

Detection MakeDetection(ClassId cls, double x) {
  Detection det;
  det.sample_token = "frame";
  det.center = Eigen::Vector3d(x, 0.0, 0.0);
  det.size = Eigen::Vector3d(1.0, 1.0, 1.0);
  det.score = 0.9;
  det.cls = cls;
  return det;
}

TrackerParams EuclideanParams() {
  TrackerParams params;
  params.cost_type = CostType::kEuclidean;
  params.max_cost = 2.0;
  return params;
}

TEST(ClassSplitTest, OverlappingClassesKeepTheirOwnTracks) {
  // A car and a pedestrian 0.2 m apart: each must stay matched to its own class.
  Tracker tracker(EuclideanParams());
  tracker.Step({MakeDetection(ClassId::kCar, 0.0), MakeDetection(ClassId::kPedestrian, 0.2),
                MakeDetection(ClassId::kCar, 10.0)},
               0.5, "frame_1");
  tracker.Step({MakeDetection(ClassId::kPedestrian, 0.3), MakeDetection(ClassId::kCar, 0.1),
                MakeDetection(ClassId::kCar, 10.2)},
               0.5, "frame_2");
  ASSERT_EQ(tracker.tracks().size(), 3u);
  for (const Track& track : tracker.tracks()) {
    EXPECT_EQ(track.hits, 2) << "track " << track.id << " lost its match";
  }
}

TEST(ClassSplitTest, FrameWithNoDetectionsMarksEveryTrackMissed) {
  Tracker tracker(EuclideanParams());
  tracker.Step({MakeDetection(ClassId::kCar, 0.0)}, 0.5, "frame_1");
  tracker.Step({}, 0.5, "frame_2");
  ASSERT_EQ(tracker.tracks().size(), 1u);
  EXPECT_EQ(tracker.tracks()[0].misses, 1);
}

TEST(ClassSplitTest, NewTracksAreNumberedInDetectionOrder) {
  // A car track exists; a truck and a bus appear. Births follow detection order,
  // not the order the classes are processed in.
  Tracker tracker(EuclideanParams());
  tracker.Step({MakeDetection(ClassId::kCar, 0.0)}, 0.5, "frame_1");
  tracker.Step({MakeDetection(ClassId::kTruck, 50.0), MakeDetection(ClassId::kBus, 60.0)}, 0.5,
               "frame_2");
  ASSERT_EQ(tracker.tracks().size(), 3u);
  EXPECT_EQ(tracker.tracks()[1].cls, ClassId::kTruck);
  EXPECT_EQ(tracker.tracks()[1].id, 1);
  EXPECT_EQ(tracker.tracks()[2].cls, ClassId::kBus);
  EXPECT_EQ(tracker.tracks()[2].id, 2);
}

}  // namespace
}  // namespace mot3d
