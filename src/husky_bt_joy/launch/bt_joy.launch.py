"""The Bluetooth joystick pairing, as the robot starts it: the BlueZ agent and ``bt_joy/open_pairing``.

husky_bringup's ``bringup.launch.py`` includes this file with the robot's ``namespace``; Clearpath's
clearpath-platform-extras service runs that.  The node respawns: that service's unit carries no Restart=, and an agent
started before bluetoothd is up exits and comes back.

The installer's D-Bus policy is the opt-in: without it the robot user may not talk to ``org.bluez``, the agent would
die at registration and respawn every few seconds, so where the installer's pairing step was skipped this launch
starts nothing and says so.
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from husky_launch import respawn, use_respawn_argument

#: The policy the installer writes (husky/setup/install-clearpath-custom-setup.sh, BT_JOY_DBUS_POLICY).
DBUS_POLICY = Path("/etc/dbus-1/system.d/clearpath-custom-bt-joy.conf")


def generate_launch_description():
    namespace = DeclareLaunchArgument(
        "namespace",
        description="the robot's namespace, robot.yaml's system.ros2.namespace",
    )
    if not DBUS_POLICY.is_file():
        return LaunchDescription(
            [
                namespace,
                use_respawn_argument(),
                LogInfo(msg=f"{DBUS_POLICY} is missing (the installer's pairing step was skipped) -- not started"),
            ]
        )
    return LaunchDescription(
        [
            namespace,
            use_respawn_argument(),
            Node(
                package="husky_bt_joy",
                executable="bt_joy_pairing",
                namespace=LaunchConfiguration("namespace"),
                **respawn(),
                output="screen",
            ),
        ]
    )
