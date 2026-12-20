"""
ROS 2 Humble Launch File — SmartCar Full-Stack Bringup.

Launches all 3 host nodes together with config/robot_params.yaml:
  1. serial_bridge_node   (MCU UART $SENS <-> ROS 2 topics)
  2. vision_lane_detector (USB Camera OpenCV ROI lane + red target marker)
  3. pid_track_avoid_node (Multimodal vision+IR PID & 3-stage obstacle avoidance)

Usage:
  source /opt/ros/humble/setup.bash
  ros2 launch launch/smartcar_full_stack.launch.py
"""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess


def generate_launch_description() -> LaunchDescription:
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    params_file = os.path.join(repo_root, "config", "robot_params.yaml")
    src_dir = os.path.join(repo_root, "src")

    return LaunchDescription([
        ExecuteProcess(
            cmd=[
                "python3",
                os.path.join(src_dir, "serial_bridge_node.py"),
                "--ros-args",
                "--params-file",
                params_file,
            ],
            name="serial_bridge_node",
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "python3",
                os.path.join(src_dir, "vision_lane_detector.py"),
                "--ros-args",
                "--params-file",
                params_file,
            ],
            name="vision_lane_detector",
            output="screen",
        ),
        ExecuteProcess(
            cmd=[
                "python3",
                os.path.join(src_dir, "pid_track_avoid_node.py"),
                "--ros-args",
                "--params-file",
                params_file,
            ],
            name="pid_track_avoid_node",
            output="screen",
        ),
    ])
