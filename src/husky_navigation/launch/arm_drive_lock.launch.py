"""Autonomous driving locked while the arm is out of a drive pose (husky_navigation.arm_drive_lock) -- started from
robot.yaml's platform.extras.launch, on the robot."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from husky_launch import respawn, use_respawn_argument


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                description="the robot's namespace, robot.yaml's system.ros2.namespace",
            ),
            use_respawn_argument(),
            Node(
                package="husky_navigation",
                executable="arm_drive_lock",
                name="arm_drive_lock",
                namespace=LaunchConfiguration("namespace"),
                **respawn(),
                output="screen",
            ),
        ]
    )
