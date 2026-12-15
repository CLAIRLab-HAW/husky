"""What the husky launch files declare alike: whether their nodes respawn, and after how long.

A node takes :func:`respawn` as its keywords, its launch file declares :func:`use_respawn_argument`::

    Node(package="husky_lidar", executable="self_filter", **respawn(), output="screen")

``use_respawn`` is ``true`` by default: robot.yaml's extras run under Clearpath's clearpath-platform-extras service,
whose unit restarts nothing.  A test or a replay passes ``use_respawn:=false``, so a crash fails it instead of healing.
"""

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

#: How long a crashed node waits before it comes back [s]: the delay the custom systemd units gave the same nodes.
RESPAWN_DELAY_S = 5.0
#: The launch argument that turns respawning on or off.
USE_RESPAWN = "use_respawn"


def use_respawn_argument() -> DeclareLaunchArgument:
    """The ``use_respawn`` argument, ``true`` unless the caller says otherwise; an included launch inherits it."""
    return DeclareLaunchArgument(
        USE_RESPAWN,
        default_value="true",
        description="whether a crashed node comes back; false where a crash should fail (a test, a replay)",
    )


def respawn(delay_s: float = RESPAWN_DELAY_S) -> dict:
    """A ``Node``'s respawn keywords: on as ``use_respawn`` says, after ``delay_s`` (a number: launch takes no
    substitution there)."""
    return {"respawn": LaunchConfiguration(USE_RESPAWN), "respawn_delay": delay_s}
