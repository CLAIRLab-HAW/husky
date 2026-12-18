"""Nav2 parameters that go silently wrong when they are set wrong.

The cmd_vel type is the classic case: twist_mux (use_stamped: True), the DiffDriveController (use_stamped_vel: True)
and the robot-contract profile (cmd_vel_stamped: true) are all on TwistStamped; Nav2's Jazzy default is Twist.  With
the wrong type the subscription does NOT bind -- and nobody reports an error, the robot simply stands still.

Needs neither ROS nor Docker.
"""

import math
from pathlib import Path

import pytest
import yaml

from husky_lidar import models
from husky_navigation import costmaps, wiring

PARAMS_PATH = Path(__file__).resolve().parents[2] / "src" / "husky_navigation" / "config" / "nav2_params.yaml"
ROBOT_YAML = Path(__file__).resolve().parents[2] / "setup" / "config" / "robot.yaml"


@pytest.fixture(scope="module")
def params() -> dict:
    return yaml.safe_load(PARAMS_PATH.read_text(encoding="utf-8"))


#: What navigation.launch.py spells the robot's namespace in for (ReplaceString), before it puts the file under it.
NAMESPACE_PLACEHOLDER = "<robot_namespace>"


def _node(params: dict, name: str) -> dict:
    return params[name]["ros__parameters"]


def test_the_file_names_no_namespace_and_takes_it_from_the_launch(params):
    """navigation.launch.py puts the file under the robot's namespace (RewrittenYaml, root_key): a namespace stated here
    would nest a second one, and the nodes would start with their defaults without a word."""
    assert {"bt_navigator", "controller_server", "planner_server"} <= set(params), "the top level is not the nodes"
    launch = (PARAMS_PATH.parents[1] / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
    assert f'"{NAMESPACE_PLACEHOLDER}"' in launch and "root_key=namespace" in launch


def _absolute(topic: str) -> str:
    return f"{NAMESPACE_PLACEHOLDER}/{topic}"


# Every Nav2 node that writes to cmd_vel itself.  The parameter applies PER NODE -- setting it only on the
# controller_server looks right and still lets the recovery behaviours write into the void.  If a velocity_smoother or
# docking_server is added later, it belongs in this list.
CMD_VEL_PUBLISHERS = ("controller_server", "behavior_server")

# The same trap a second time: ``odom_topic`` likewise applies per node, and a node left out reads the Nav2 default
# "odom" -- a topic nobody publishes to.
ODOM_CONSUMERS = ("controller_server", "bt_navigator")

# The EKF source, not the raw one from the wheel controller: the EKF also supplies the TF odom ─▶ base_link, so pose
# and velocity come from the same place.
EXPECTED_ODOM_TOPIC = "platform/odom/filtered"


@pytest.mark.parametrize("node", ODOM_CONSUMERS)
def test_every_odom_consumer_reads_the_ekf(params, node):
    """The default "odom" points at a topic without a publisher.

    That fails silently: ``speed`` stays 0, and every controller that needs the actual velocity controls blind.  In
    the measurement it showed up as a RotationShim that commanded only 0,05 rad/s instead of 0,8 -- a single
    acceleration step, over and over from zero.
    """
    assert _node(params, node)["odom_topic"] == EXPECTED_ODOM_TOPIC, (
        f"{node} reads a different odometry topic. The Nav2 default 'odom' "
        f"resolves to /a200_0553/odom inside the namespace -- nobody "
        f"publishes there, and there is no error message for it."
    )


@pytest.mark.parametrize("node", CMD_VEL_PUBLISHERS)
def test_every_cmd_vel_publisher_is_stamped(params, node):
    """A node left on Twist breaks the drive, and nothing reports it.

    /a200_0553/cmd_vel then carries both types, one Twist per behavior of the behavior_server.  No other test here
    would notice: without a lidar the costmap has no obstacles, so in the mock a recovery never triggers.
    """
    assert _node(params, node)["enable_stamped_cmd_vel"] is True, (
        f"{node} publishes geometry_msgs/Twist, but twist_mux subscribes only "
        "to TwistStamped -- the subscription does not bind, and the robot "
        "stands still, without an error message."
    )


def test_both_costmaps_mark_and_clear_from_the_lidars_points(params):
    """The RS16's points, not the scan derived from them -- a voxel layer sees the heights the scan's band drops --
    and without the robot's own body, which the arm reaching out would otherwise put ahead of it."""
    for name in ("local_costmap", "global_costmap"):
        layer = params[name][name]["ros__parameters"]["obstacle_layer"]
        sources = layer["observation_sources"].split()
        # Absolute: Jazzy's costmap resolves a relative topic in its own sub-namespace, not the robot's.
        assert {layer[s]["topic"] for s in sources} == {_absolute(wiring.filtered_points_topic())}
        assert any(layer[s]["marking"] for s in sources) and any(layer[s]["clearing"] for s in sources)


def test_the_footprint_covers_the_husky(params):
    """The Husky is 0,99 m long and 0,67 m wide -- too small a footprint lets
    Nav2 plan paths the robot does not fit through."""
    import ast

    for name in ("local_costmap", "global_costmap"):
        costmap = params[name][name]["ros__parameters"]
        corners = ast.literal_eval(costmap["footprint"])
        xs, ys = [c[0] for c in corners], [c[1] for c in corners]
        assert min(xs) <= -0.495 and max(xs) >= 0.495 and min(ys) <= -0.335 and max(ys) >= 0.335
        assert "robot_radius" not in costmap, "a radius beside a footprint -- which one counts?"


def test_the_costmaps_are_anchored_in_the_documented_frames(params):
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert local["global_frame"] == "odom"
    assert glob["global_frame"] == "map"
    assert local["robot_base_frame"] == wiring.BASE_FRAME
    assert glob["robot_base_frame"] == wiring.BASE_FRAME


def test_the_velocity_limits_do_not_exceed_the_controller(params):
    """platform_velocity_controller clamps at 1,0 m/s and 1,0 rad/s -- Nav2
    must not command more, otherwise it plans trajectories the wheel
    controller silently trims."""
    ctrl = _node(params, "controller_server")["FollowPath"]
    assert ctrl["max_vel_x"] <= 1.0
    assert ctrl["max_vel_theta"] <= 1.0


def test_both_costmaps_see_the_lidars_points_up_to_above_the_arm(params):
    """A tabletop stands above the scan's height band; only the points in a voxel layer keep it marked."""
    for name in ("local_costmap", "global_costmap"):
        layer = params[name][name]["ros__parameters"]["obstacle_layer"]
        assert layer["plugin"] == "spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer"
        assert layer["points_mark"]["min_obstacle_height"] > 0.0, "the floor is no obstacle"
        assert layer["points_mark"]["max_obstacle_height"] >= 1.2, "a tabletop meets the arm at ~0.75 m"


def test_a_mark_the_lidar_no_longer_sees_decays(params):
    """The RS16's 16 rings seldom pass through an old mark, so only decay clears most of them: 0.8 % of the global
    costmap was free after some driving with a voxel layer that kept its marks."""
    for name in ("local_costmap", "global_costmap"):
        layer = params[name][name]["ros__parameters"]["obstacle_layer"]
        assert layer["decay_model"] == 0 and 0.0 < layer["voxel_decay"] <= 30.0
        clear = layer["points_clear"]
        assert clear["model_type"] == 1, "the frustum of a 3D lidar, not of a depth camera"
        assert clear["horizontal_fov_angle"] >= 6.28, "all the way around"


@pytest.mark.parametrize("model", models.MODELS.values(), ids=lambda m: m.name)
def test_both_costmaps_clear_with_the_rs16s_frustum_alone(params, model):
    """The frustum is the RS16's (the full turn, its blind zone); a Qb2 sweeps 90 degrees and would clear what it never
    saw.  Until a Qb2 frustum is measured (R88), the file fits the RS16 and no other model."""
    span_rad = math.radians(model.azimuth_deg[1] - model.azimuth_deg[0])
    for name in ("local_costmap", "global_costmap"):
        clear = params[name][name]["ros__parameters"]["obstacle_layer"]["points_clear"]
        fits = clear["horizontal_fov_angle"] == pytest.approx(span_rad, abs=0.01) and clear["min_z"] == (
            model.range_min_m
        )
        assert fits is (model is models.RS16), f"{name} against {model.name}"


def test_the_robot_carries_the_lidar_the_costmaps_are_set_for():
    assert models.robot_model(ROBOT_YAML).name == costmaps.CLEARING_LIDAR == models.RS16.name, "R88"


def test_the_launch_refuses_a_lidar_the_costmaps_are_not_set_for():
    costmaps.check_lidar(models.RS16.name)
    with pytest.raises(ValueError, match="R88"):
        costmaps.check_lidar(models.QB2.name)
    launch = (PARAMS_PATH.parents[1] / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
    assert "costmaps.check_lidar(" in launch


def test_the_launch_reads_the_lidar_from_the_first_robot_yaml(tmp_path):
    assert costmaps.robot_lidar((str(tmp_path / "missing.yaml"), str(ROBOT_YAML))) == "rs16"
    assert costmaps.robot_lidar((str(tmp_path / "missing.yaml"),)) is None


def test_the_base_turns_on_the_spot_and_counts_it_as_progress(params):
    """The a200 turns in place before it follows a path: the planner's primitives are differential-drive ones, the
    shim turns the base, the progress checker counts the turn, and a recovery spins."""
    import xml.etree.ElementTree as ET

    ns = params
    planner = ns["planner_server"]["ros__parameters"]["GridBased"]
    assert planner["plugin"] == "nav2_smac_planner::SmacPlannerLattice"
    assert "/diff/" in planner["lattice_filepath"]
    ctrl = ns["controller_server"]["ros__parameters"]
    follow = ctrl["FollowPath"]
    assert follow["plugin"] == "nav2_rotation_shim_controller::RotationShimController"
    # The Jazzy shim does not follow a reversing path, so the planner must not plan one.
    assert follow["allow_reversing"] is False and planner["allow_reverse_expansion"] is False
    assert ctrl["progress_checker"]["plugin"] == "nav2_controller::PoseProgressChecker"
    trees = sorted((PARAMS_PATH.parent / "behavior_trees").glob("*.xml"))
    assert len(trees) == 2
    for tree in trees:
        assert [e for e in ET.parse(tree).getroot().iter() if e.tag == "Spin"], tree.name
        # A start in inflated cost (START_OCCUPIED, 205) runs the recoveries too: the BackUp frees it.
        gates = [e for e in ET.parse(tree).getroot().iter() if e.get("error_codes_to_check")]
        assert gates and all("205" in e.get("error_codes_to_check").split(";") for e in gates), tree.name
