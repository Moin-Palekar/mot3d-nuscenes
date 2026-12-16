cmake_minimum_required(VERSION 3.22)
project(mot3d_ros LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(mot3d_msgs REQUIRED)

# Build the tracker library from the repo root. Tests and the command-line
# runner are not needed here, so only mot3d_core gets built.
set(MOT3D_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../.. ${CMAKE_BINARY_DIR}/mot3d_core
                 EXCLUDE_FROM_ALL)

add_executable(tracker_node src/tracker_node.cpp)
target_link_libraries(tracker_node
  mot3d_core
  rclcpp::rclcpp
  ${vision_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  ${mot3d_msgs_TARGETS}
)

add_executable(detection_player src/detection_player.cpp)
target_link_libraries(detection_player
  mot3d_core
  rclcpp::rclcpp
  ${vision_msgs_TARGETS}
  ${visualization_msgs_TARGETS}
  tf2_ros::tf2_ros
  ${mot3d_msgs_TARGETS}
)

install(TARGETS tracker_node detection_player DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
