"""The UM7's gyro bias off before the EKF (husky_navigation.gyro_bias) -- started from robot.yaml's
platform.extras.launch, on the robot."""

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
                executable="gyro_bias",
                name="gyro_bias",
                namespace=LaunchConfiguration("namespace"),
                **respawn(),
                output="screen",
            ),
        ]
    )
