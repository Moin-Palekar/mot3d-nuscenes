// ROS 2 node that runs the mot3d tracker.
//
// Subscribes to "detections" (mot3d_msgs/DetectionWithVelocityArray), one
// message per frame, and publishes the boxes to report for that frame on
// "tracks" (vision_msgs/Detection3DArray), with each box's id set to its track id.
//
// Box size: ROS puts length along the box's own x axis, so size.x = length,
// size.y = width, size.z = height. mot3d stores [width, length, height], so the
// first two are swapped on the way in and on the way out.

#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "mot3d/io/detection.h"
#include "mot3d/io/run_config.h"
#include "mot3d/io/submission_writer.h"
#include "mot3d/tracking/tracker.h"

#include "mot3d_msgs/msg/detection_with_velocity_array.hpp"

namespace {

using mot3d_msgs::msg::DetectionWithVelocity;
using mot3d_msgs::msg::DetectionWithVelocityArray;
using vision_msgs::msg::Detection3D;
using vision_msgs::msg::Detection3DArray;

double YawFromQuaternion(const geometry_msgs::msg::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

// Converts one ROS detection. Returns false when its label is not a tracking class.
bool ToDetection(const DetectionWithVelocity& in, mot3d::Detection* out) {
  const Detection3D& det = in.detection;
  if (det.results.empty()) {
    return false;
  }
  const auto& hypothesis = det.results.front().hypothesis;
  if (!mot3d::ClassFromString(hypothesis.class_id, &out->cls)) {
    return false;
  }
  out->score = hypothesis.score;
  const auto& p = det.bbox.center.position;
  out->center = Eigen::Vector3d(p.x, p.y, p.z);
  const auto& s = det.bbox.size;
  out->size = Eigen::Vector3d(s.y, s.x, s.z);  // [width, length, height]
  out->yaw = YawFromQuaternion(det.bbox.center.orientation);
  out->velocity = Eigen::Vector2d(in.velocity.x, in.velocity.y);
  out->velocity_valid = in.velocity_valid;
  return true;
}

Detection3D ToMsg(const mot3d::TrackedBox& tracked, const std_msgs::msg::Header& header) {
  const mot3d::Detection& box = tracked.box;
  Detection3D out;
  out.header = header;
  out.id = std::to_string(tracked.track_id);
  out.bbox.center.position.x = box.center.x();
  out.bbox.center.position.y = box.center.y();
  out.bbox.center.position.z = box.center.z();
  out.bbox.center.orientation.z = std::sin(box.yaw / 2.0);
  out.bbox.center.orientation.w = std::cos(box.yaw / 2.0);
  out.bbox.size.x = box.size.y();  // length
  out.bbox.size.y = box.size.x();  // width
  out.bbox.size.z = box.size.z();
  vision_msgs::msg::ObjectHypothesisWithPose result;
  result.hypothesis.class_id = mot3d::ToString(box.cls);
  result.hypothesis.score = box.score;
  result.pose.pose = out.bbox.center;
  out.results.push_back(result);
  return out;
}

class TrackerNode : public rclcpp::Node {
 public:
  TrackerNode() : Node("mot3d_tracker"), tracker_(LoadTrackerParams()) {
    publisher_ = create_publisher<Detection3DArray>("tracks", 10);
    subscription_ = create_subscription<DetectionWithVelocityArray>(
        "detections", 10, [this](const DetectionWithVelocityArray& msg) { OnDetections(msg); });
    RCLCPP_INFO(get_logger(), "listening on 'detections', publishing on 'tracks'");
  }

 private:
  // Reads tracker settings from the JSON file named by the "config" parameter
  // (for example configs/best.json). With no file given, the defaults are used.
  mot3d::TrackerParams LoadTrackerParams() {
    const std::string path = declare_parameter<std::string>("config", "");
    if (path.empty()) {
      RCLCPP_WARN(get_logger(), "no 'config' parameter given, using default tracker settings");
      return mot3d::TrackerParams{};
    }
    mot3d::RunConfig config;
    std::string error;
    if (!mot3d::LoadRunConfig(path, &config, &error)) {
      throw std::runtime_error("could not load config " + path + ": " + error);
    }
    RCLCPP_INFO(get_logger(), "tracker settings loaded from %s", path.c_str());
    return config.tracker;
  }

  void OnDetections(const DetectionWithVelocityArray& msg) {
    const rclcpp::Time stamp(msg.header.stamp);
    double dt = 0.0;
    if (last_stamp_) {
      dt = (stamp - *last_stamp_).seconds();
      if (dt < 0.0) {  // time went backwards: a new scene or a restarted recording
        tracker_.Reset();
        dt = 0.0;
      }
    }
    last_stamp_ = stamp;

    std::vector<mot3d::Detection> detections;
    detections.reserve(msg.detections.size());
    for (const DetectionWithVelocity& in : msg.detections) {
      mot3d::Detection det;
      if (ToDetection(in, &det)) {
        detections.push_back(det);
      }
    }

    const std::vector<mot3d::TrackedBox> boxes = tracker_.Step(detections, dt, "");

    Detection3DArray out;
    out.header = msg.header;
    out.detections.reserve(boxes.size());
    for (const mot3d::TrackedBox& box : boxes) {
      out.detections.push_back(ToMsg(box, msg.header));
    }
    publisher_->publish(out);
    RCLCPP_INFO(get_logger(), "%zu detections -> %zu tracked boxes", detections.size(),
                boxes.size());
  }

  mot3d::Tracker tracker_;
  std::optional<rclcpp::Time> last_stamp_;
  rclcpp::Publisher<Detection3DArray>::SharedPtr publisher_;
  rclcpp::Subscription<DetectionWithVelocityArray>::SharedPtr subscription_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrackerNode>());
  rclcpp::shutdown();
  return 0;
}
