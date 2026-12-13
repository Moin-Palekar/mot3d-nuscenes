// Replays one nuScenes scene's detections as ROS messages, one frame per tick.
//
// It reads the same detection file and scene tables as run_tracker, through the
// same loaders and the same config "load" options, so the tracker node receives
// exactly the input the offline evaluation used. Each message is stamped with
// the recorded nuScenes timestamp, so the tracker's dt matches the recording
// whatever the replay rate.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>

#include "mot3d/io/detection.h"
#include "mot3d/io/detection_loader.h"
#include "mot3d/io/run_config.h"
#include "mot3d/io/scene_loader.h"

#include "mot3d_msgs/msg/detection_with_velocity_array.hpp"

namespace {

using mot3d_msgs::msg::DetectionWithVelocity;
using mot3d_msgs::msg::DetectionWithVelocityArray;

// The inverse of the tracker node's conversion. ROS size is (length, width,
// height); mot3d stores [width, length, height].
DetectionWithVelocity ToMsg(const mot3d::Detection& det, const std_msgs::msg::Header& header) {
  DetectionWithVelocity out;
  out.detection.header = header;
  out.detection.bbox.center.position.x = det.center.x();
  out.detection.bbox.center.position.y = det.center.y();
  out.detection.bbox.center.position.z = det.center.z();
  out.detection.bbox.center.orientation.z = std::sin(det.yaw / 2.0);
  out.detection.bbox.center.orientation.w = std::cos(det.yaw / 2.0);
  out.detection.bbox.size.x = det.size.y();  // length
  out.detection.bbox.size.y = det.size.x();  // width
  out.detection.bbox.size.z = det.size.z();
  vision_msgs::msg::ObjectHypothesisWithPose result;
  result.hypothesis.class_id = mot3d::ToString(det.cls);
  result.hypothesis.score = det.score;
  result.pose.pose = out.detection.bbox.center;
  out.detection.results.push_back(result);
  out.velocity.x = det.velocity.x();
  out.velocity.y = det.velocity.y();
  out.velocity_valid = det.velocity_valid;
  return out;
}

class DetectionPlayer : public rclcpp::Node {
 public:
  DetectionPlayer() : Node("mot3d_player") {
    const std::string detections_path = declare_parameter<std::string>("detections", "");
    const std::string table_dir = declare_parameter<std::string>("tables", "");
    const std::string config_path = declare_parameter<std::string>("config", "");
    const std::string scene_name = declare_parameter<std::string>("scene", "scene-0103");
    const double rate = declare_parameter<double>("rate", 2.0);
    loop_ = declare_parameter<bool>("loop", true);
    if (detections_path.empty() || table_dir.empty()) {
      throw std::runtime_error("set the 'detections' and 'tables' parameters");
    }
    if (rate <= 0.0) {
      throw std::runtime_error("'rate' must be positive");
    }

    // Same filtering as the offline run: the config's "load" section.
    mot3d::LoadOptions load;
    std::string error;
    if (!config_path.empty()) {
      mot3d::RunConfig config;
      if (!mot3d::LoadRunConfig(config_path, &config, &error)) {
        throw std::runtime_error("could not load config " + config_path + ": " + error);
      }
      load = config.load;
    }
    RCLCPP_INFO(get_logger(), "loading %s (this takes a while)", detections_path.c_str());
    if (!mot3d::LoadDetections(detections_path, load, &frames_, &error)) {
      throw std::runtime_error("could not load detections: " + error);
    }
    std::vector<mot3d::Scene> scenes;
    if (!mot3d::LoadScenes(table_dir, &scenes, &error)) {
      throw std::runtime_error("could not load scenes: " + error);
    }
    bool found = false;
    for (mot3d::Scene& scene : scenes) {
      if (scene.name == scene_name) {
        scene_ = std::move(scene);
        found = true;
        break;
      }
    }
    if (!found) {
      throw std::runtime_error("scene " + scene_name + " not found in " + table_dir);
    }
    RCLCPP_INFO(get_logger(), "%s: %zu frames, publishing on 'detections' at %.1f Hz",
                scene_.name.c_str(), scene_.frames.size(), rate);

    publisher_ = create_publisher<DetectionWithVelocityArray>("detections", 10);
    timer_ = create_wall_timer(std::chrono::nanoseconds(static_cast<std::int64_t>(1e9 / rate)),
                               [this] { PublishNext(); });
  }

 private:
  void PublishNext() {
    // Frames sent before the tracker is listening would be lost.
    if (publisher_->get_subscription_count() == 0) {
      RCLCPP_INFO_ONCE(get_logger(), "waiting for a subscriber on 'detections'");
      return;
    }
    if (next_ == scene_.frames.size()) {
      if (!loop_) {
        RCLCPP_INFO(get_logger(), "finished %s", scene_.name.c_str());
        timer_->cancel();
        rclcpp::shutdown();  // ends spin() in main, so the program exits
        return;
      }
      next_ = 0;  // stamps jump back in time, which tells the tracker to reset
    }
    const mot3d::SceneFrame& frame = scene_.frames[next_];
    DetectionWithVelocityArray msg;
    msg.header.stamp = rclcpp::Time(static_cast<std::int64_t>(std::llround(frame.timestamp * 1e9)));
    msg.header.frame_id = "map";  // nuScenes global coordinates
    const auto it = frames_.find(frame.sample_token);
    if (it != frames_.end()) {
      msg.detections.reserve(it->second.detections.size());
      for (const mot3d::Detection& det : it->second.detections) {
        msg.detections.push_back(ToMsg(det, msg.header));
      }
    }
    publisher_->publish(msg);
    RCLCPP_INFO(get_logger(), "%s frame %zu/%zu: %zu detections", scene_.name.c_str(), next_ + 1,
                scene_.frames.size(), msg.detections.size());
    ++next_;
  }

  std::unordered_map<std::string, mot3d::Frame> frames_;
  mot3d::Scene scene_;
  bool loop_ = true;
  std::size_t next_ = 0;
  rclcpp::Publisher<DetectionWithVelocityArray>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectionPlayer>());
  rclcpp::shutdown();
  return 0;
}
