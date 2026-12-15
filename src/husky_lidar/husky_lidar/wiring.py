"""Topic and frame names of the lidar -- the single source.

They name the slot, ``lidar3d_0`` after Clearpath's convention, not the model: another lidar in the same place
publishes under the same names.  ROS-free.  ``launch/lidar.launch.py`` and ``config/rslidar.yaml`` take them from here,
a test holds both to not stating them a second time, and ``husky_navigation.wiring`` builds its scan on them.

Every topic is relative to the robot's namespace, robot.yaml's ``system.ros2.namespace``: a launch file takes it as
its ``namespace`` argument and starts its nodes in it, and :func:`in_namespace` spells a name absolute where a node
outside the namespace, or a driver that publishes absolute names, needs it.
"""

from __future__ import annotations

#: The frame the model's macro puts at the optical center (``rs16_description``: ``lidar3d_0_laser`` on the
#: a200-0553) and that the driver writes into every PointCloud2.  If the two diverge, tf2 does not find the cloud and
#: does not report it.
LIDAR_FRAME = "lidar3d_0_laser"

#: tf2 broadcasts on the ABSOLUTE names; the node namespace does not take effect there.  Without these remaps a node
#: publishes globally while the rest of the graph listens on the namespace's tf -- an empty TF chain without an error.
TF_REMAPS = [("/tf", "tf"), ("/tf_static", "tf_static")]


def in_namespace(namespace: str, name: str) -> str:
    """``name``, relative to the robot's namespace, spelled absolute under ``namespace`` (with or without slashes)."""
    return f"/{namespace.strip('/')}/{name}"


def points_topic() -> str:
    """The lidar's raw point cloud (sensor_msgs/PointCloud2)."""
    return "sensors/lidar3d_0/points"


def filtered_points_topic() -> str:
    """The lidar's points without the robot's own body (the self filter, ``launch/self_filter.launch.py``): what the
    costmaps and the scan read, so neither takes the sensor arch or an arm reaching out for an obstacle."""
    return "sensors/lidar3d_0/points_filtered"


def description_topic() -> str:
    """The robot's whole description (std_msgs/String, transient local), as robot_state_publisher publishes it."""
    return "robot_description"
