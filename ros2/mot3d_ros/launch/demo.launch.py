"""Replay a nuScenes scene through the tracker, with optional Foxglove bridge and recording."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    repo = LaunchConfiguration("repo")
    scene = LaunchConfiguration("scene")
    config = PathJoinSubstitution([repo, "configs", "best.json"])

    args = [
        DeclareLaunchArgument("repo", default_value="/ws/src/mot3d_nuscenes"),
        DeclareLaunchArgument("scene", default_value="scene-0103"),
        DeclareLaunchArgument("loop", default_value="false"),
        DeclareLaunchArgument("bridge", default_value="true"),
        DeclareLaunchArgument("record", default_value="false"),
    ]

    bridge = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        parameters=[{"port": 8765}],
        condition=IfCondition(LaunchConfiguration("bridge")),
    )

    tracker = Node(
        package="mot3d_ros",
        executable="tracker_node",
        parameters=[{"config": config}],
        output="screen",
    )

    player = Node(
        package="mot3d_ros",
        executable="detection_player",
        parameters=[{
            "detections": PathJoinSubstitution(
                [repo, "data", "detections", "infos_val_10sweeps_withvelo_filter_True.json"]),
            "tables": PathJoinSubstitution([repo, "data", "v1.0-trainval"]),
            "config": config,
            "scene": scene,
            "ego_poses": PathJoinSubstitution([repo, "data", "ego_poses", [scene, ".json"]]),
            "loop": LaunchConfiguration("loop"),
        }],
        output="screen",
        on_exit=Shutdown(),
    )

    recorder = ExecuteProcess(
        cmd=["ros2", "bag", "record", "-s", "mcap",
             "-o", PathJoinSubstitution([repo, "data", "recordings", scene]),
             "/detections", "/tracks", "/tracks/markers", "/ego/marker", "/tf"],
        condition=IfCondition(LaunchConfiguration("record")),
    )

    return LaunchDescription(args + [bridge, recorder, tracker, player])
