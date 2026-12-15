"""Topic and frame names are contracts, not spellings.

The graph of this robot is namespaced throughout; tf2 however broadcasts on the ABSOLUTE names /tf and /tf_static,
where the node namespace does not take effect.  If the remap is missing, a node publishes globally while all the others
listen on the namespace's tf -- and there is no error message, only an empty TF chain.  Exactly that has happened in the
mock once already (scripts/mock, comment at the robot_state_publisher).

Needs neither ROS nor Docker.
"""

from husky_navigation import wiring


def test_the_scan_topic_sits_beside_the_points_topic():
    assert wiring.scan_topic() == "sensors/lidar3d_0/scan"


def test_the_scan_reads_the_points_without_the_robot():
    """The re-export is husky_lidar's own function, not a second spelling of the topic."""
    from husky_lidar import wiring as lidar_wiring

    assert wiring.filtered_points_topic is lidar_wiring.filtered_points_topic


def test_tf_is_remapped_into_the_namespace():
    assert ("/tf", "tf") in wiring.TF_REMAPS
    assert ("/tf_static", "tf_static") in wiring.TF_REMAPS


def test_the_scan_is_projected_into_the_base_frame():
    params = wiring.pointcloud_to_laserscan_params()
    assert params["target_frame"] == wiring.BASE_FRAME


def test_the_scan_band_brackets_the_driving_plane():
    """A band that does not contain the driving plane delivers nothing but
    inf -- and that looks like a broken driver."""
    params = wiring.pointcloud_to_laserscan_params()
    assert params["min_height"] < 0.0 < params["max_height"]


def test_the_scan_range_starts_beyond_the_robot_itself():
    params = wiring.pointcloud_to_laserscan_params()
    assert params["range_min"] >= 0.2, (
        "Below 20 cm the RS16 sees itself -- those points would become a "
        "ring of obstacles around the robot in the costmap."
    )


def test_cmd_vel_goes_to_the_twist_mux_external_input():
    assert wiring.cmd_vel_topic() == "cmd_vel"


def test_every_topic_is_relative_to_the_namespace():
    """The namespace is the launch's argument, robot.yaml's -- a leading slash would put a topic outside it."""
    topics = [getattr(wiring, name)() for name in wiring.__all__ if name.endswith("_topic")]
    assert topics and not [topic for topic in topics if topic.startswith("/")]
