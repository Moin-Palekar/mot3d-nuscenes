// ROS 2 node that wraps the mot3d tracker. For now it only creates the
// tracker, to show the core library builds and links inside a ROS package.

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "mot3d/io/detection.h"
#include "mot3d/tracking/tracker.h"

namespace {

class TrackerNode : public rclcpp::Node {
 public:
  TrackerNode() : Node("mot3d_tracker"), tracker_(mot3d::TrackerParams{}) {
    RCLCPP_INFO(get_logger(), "mot3d tracker ready (first class: %s)",
                mot3d::ToString(mot3d::ClassId::kCar));
  }

 private:
  mot3d::Tracker tracker_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackerNode>());
  rclcpp::shutdown();
  return 0;
}
