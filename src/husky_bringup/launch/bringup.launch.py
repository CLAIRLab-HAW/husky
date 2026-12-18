"""Everything husky starts beside Clearpath's own services, as robot.yaml's one ``platform.extras.launch`` entry.

Clearpath's clearpath-platform-extras service runs it with robot.yaml's ``namespace``, ``lidar_model`` and the
switches, one per part, each ``"true"`` unless robot.yaml says otherwise; a switched-off part comes back only with a
restart of that service. Each part's own launch file can also be started alone, with the same ``namespace``.

    ros2 launch husky_bringup bringup.launch.py namespace:=$CLEARPATH_NS lidar_model:=rs16 octomap_feed:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from husky_launch import USE_RESPAWN, use_respawn_argument

#: The parts, by the switch that starts each: what it is (the switch's description), the package and launch file that
#: start it, and the arguments it takes beyond COMMON.  A literal, so the launch tests read it without ROS.
PARTS = {
    "lidar": (
        "the lidar's driver, its self filter and the 2D scan on them (husky_navigation's scan.launch.py)",
        "husky_navigation",
        "scan.launch.py",
        ("lidar_model",),
    ),
    "gyro_bias": (
        "the UM7's gyro bias, learned at standstill and taken off before the EKF",
        "husky_navigation",
        "gyro_bias.launch.py",
        (),
    ),
    "arm_drive_lock": (
        "the lock that stops the base while the arm is outside its drive poses",
        "husky_navigation",
        "arm_drive_lock.launch.py",
        (),
    ),
    "bt_joy": (
        "the Bluetooth joystick pairing; starts nothing where the installer wrote no D-Bus policy",
        "husky_bt_joy",
        "bt_joy.launch.py",
        (),
    ),
    "octomap_feed": (
        "the wrist D435's depth as move_group's octomap cloud",
        "husky_octomap_feed",
        "octomap_feed.launch.py",
        (),
    ),
}
#: What every part is handed: an include checks its required arguments against these, not what this launch was given.
COMMON = [
    ("namespace", LaunchConfiguration("namespace")),
    (USE_RESPAWN, LaunchConfiguration(USE_RESPAWN)),
]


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
            use_respawn_argument(),
            *(
                DeclareLaunchArgument(
                    part,
                    default_value="true",
                    description=f"start {what}",
                )
                for part, (what, _package, _launch_file, _extra) in PARTS.items()
            ),
            *(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])
                    ),
                    launch_arguments=[
                        *COMMON,
                        *((name, LaunchConfiguration(name)) for name in extra),
                    ],
                    condition=IfCondition(LaunchConfiguration(part)),
                )
                for part, (_what, package, launch_file, extra) in PARTS.items()
            ),
        ]
    )
