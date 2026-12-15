"""The Bluetooth joystick pairing, as robot.yaml starts it: the BlueZ agent and ``bt_joy/open_pairing``.

robot.yaml's ``platform.extras.launch`` names this file with the robot's ``namespace``; Clearpath's
clearpath-platform-extras service runs it.  The node respawns: that service's unit carries no Restart=, and an agent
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

#: The policy the installer writes (husky/setup/install-clearpath-custom-setup.sh, BT_JOY_DBUS_POLICY).
DBUS_POLICY = Path("/etc/dbus-1/system.d/clearpath-custom-bt-joy.conf")
#: How long a crashed agent waits before it comes back [s] -- the 5 s its former systemd unit gave it.
RESPAWN_DELAY_S = 5.0


def generate_launch_description():
    namespace = DeclareLaunchArgument(
        "namespace",
        description="the robot's namespace, robot.yaml's system.ros2.namespace",
    )
    if not DBUS_POLICY.is_file():
        return LaunchDescription(
            [
                namespace,
                LogInfo(msg=f"{DBUS_POLICY} is missing (the installer's pairing step was skipped) -- not started"),
            ]
        )
    return LaunchDescription(
        [
            namespace,
            Node(
                package="husky_bt_joy",
                executable="bt_joy_pairing",
                namespace=LaunchConfiguration("namespace"),
                respawn=True,
                respawn_delay=RESPAWN_DELAY_S,
                output="screen",
            ),
        ]
    )
