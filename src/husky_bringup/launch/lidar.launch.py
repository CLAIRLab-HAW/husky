"""The a200's lidar and its scan, as robot.yaml starts them.

robot.yaml's ``platform.extras.launch`` names this file with ``lidar_model`` and ``namespace``; Clearpath's
clearpath-platform-extras service runs it.  It includes husky_navigation's ``scan.launch.py``, which includes
husky_lidar's sensor path -- READ-ONLY all of it: nothing commands the base or the arm.  ``lidar_model`` has no default
here, so robot.yaml has to name the model and is the only place that does.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from husky_navigation import SCAN_LAUNCH_PATH


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                description="the robot's namespace, robot.yaml's system.ros2.namespace",
            ),
            DeclareLaunchArgument(
                "lidar_model",
                description="the lidar model (husky_lidar.models), robot.yaml's",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(SCAN_LAUNCH_PATH)),
                launch_arguments={
                    "namespace": LaunchConfiguration("namespace"),
                    "lidar_model": LaunchConfiguration("lidar_model"),
                }.items(),
            ),
        ]
    )
