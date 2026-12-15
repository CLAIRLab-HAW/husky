"""The octomap feed, as robot.yaml starts it: the wrist D435's depth as a throttled PointCloud2 for move_group.

robot.yaml's ``platform.extras.launch`` names this file with ``namespace``; Clearpath's clearpath-platform-extras
service runs it.  The node keeps its own name, ``/octomap_feed``, outside the robot's namespace -- ``robot:octomap``
sets its ``enabled`` under that name -- so its camera is named absolute, under the robot's namespace.

No restart along with the camera: after ``systemctl restart clearpath-sensors`` the feed resubscribed on its own and
was back at 5 Hz within 12 s (2026-11-11, R89).  It respawns because that service's unit carries no Restart=.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

#: How long a crashed feed waits before it comes back [s] -- the 5 s its former systemd unit gave it.
RESPAWN_DELAY_S = 5.0
#: The wrist D435, under the robot's namespace (robot.yaml's camera_0).
CAMERA = "/sensors/camera_0"


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                description="the robot's namespace, robot.yaml's system.ros2.namespace",
            ),
            Node(
                package="husky_octomap_feed",
                executable="octomap_feed",
                parameters=[
                    {"camera_ns": ParameterValue(["/", LaunchConfiguration("namespace"), CAMERA], value_type=str)}
                ],
                respawn=True,
                respawn_delay=RESPAWN_DELAY_S,
                output="screen",
            ),
        ]
    )
