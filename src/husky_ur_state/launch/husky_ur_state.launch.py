#!/usr/bin/env python3
"""Starts the arm state management for the a200: dashboard_client, robot_state_helper and ur_state_manager.

Clearpath's headless setup brings no dashboard_client, so this launch starts one unless told otherwise.
robot_state_helper changes the robot mode and recovers the safety mode; it runs in the manipulators namespace, so its
relative clients and the *_mode topics resolve.  ur_state_manager serves the Trigger services and switches the
controller modes.  What each node needs is in the package README, section "Prerequisites".  The defaults fit the UR5
(CB3) on the a200 (headless_mode, manipulators namespace); every one is a launch argument, and ``robot_ip`` is required.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from husky_launch import respawn, use_respawn_argument

#: Clearpath's namespace for the arms, under the robot's: every node here runs in it, so the helper's relative clients
#: (dashboard_client/*, io_and_status_controller/*) resolve.
MANIPULATORS = "manipulators"


def generate_launch_description():
    dashboard_ns = LaunchConfiguration("dashboard_ns")
    headless_mode = LaunchConfiguration("headless_mode")
    start_dashboard_client = LaunchConfiguration("start_dashboard_client")
    robot_ip = LaunchConfiguration("robot_ip")
    load_arm_controllers = LaunchConfiguration("load_arm_controllers")
    auto_recover = LaunchConfiguration("auto_recover")
    auto_recover_period = LaunchConfiguration("auto_recover_period")
    auto_recover_settle = LaunchConfiguration("auto_recover_settle")
    manipulators = [LaunchConfiguration("namespace"), f"/{MANIPULATORS}"]

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                description="the robot's namespace, robot.yaml's system.ros2.namespace",
            ),
            use_respawn_argument(),
            DeclareLaunchArgument(
                "dashboard_ns",
                default_value="dashboard_client",
                description="Namespace of the ur_robot_driver dashboard client, relative to the manipulators' (for "
                "get_safety_mode in ur_state_manager).",
            ),
            DeclareLaunchArgument(
                "headless_mode",
                default_value="true",
                description="true -> ExternalControl via resend_robot_program (the Clearpath default on the a200).",
            ),
            DeclareLaunchArgument(
                "start_dashboard_client",
                default_value="true",
                description="Start the ur_robot_driver dashboard_client along with it "
                "(necessary, because Clearpath does not bring it along).",
            ),
            DeclareLaunchArgument(
                "robot_ip",
                description="IP of the UR control box, robot.yaml's manipulators.arms[0].robot_ip.",
            ),
            DeclareLaunchArgument(
                "load_arm_controllers",
                default_value="true",
                description="arm_controllers.launch.py (the extra controllers). Deliberately here and not in "
                "its own systemd unit: same workspace, same user, same dependencies and identical lifecycle.",
            ),
            DeclareLaunchArgument(
                "auto_recover",
                default_value="false",
                description="Watcher that runs 'recover' by itself after a late power-on. false -> the arm stays "
                "where the operator put it (no brake release, no ExternalControl).",
            ),
            DeclareLaunchArgument(
                "auto_recover_period",
                default_value="5.0",
                description="Check interval of the auto-recovery watcher (s).",
            ),
            DeclareLaunchArgument(
                "auto_recover_settle",
                default_value="2",
                description="This many consistent 'must recover' observations before the watcher acts.",
            ),
            # Extra controllers, NOT via robot.yaml: Clearpath's spawn loop (clearpath_manipulators'
            # control.launch.py) spawns every control.yaml node whose NAME contains 'controller', always ACTIVE, so the
            # broadcasters would never load and the command controllers would collide with the trajectory controller.
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare("husky_ur_state"), "launch", "arm_controllers.launch.py"])
                ),
                launch_arguments={"namespace": LaunchConfiguration("namespace")}.items(),
                condition=IfCondition(load_arm_controllers),
            ),
            # Dashboard client from ur_robot_driver. Node name 'dashboard_client' in the manipulators namespace ─▶
            # the services land under <namespace>/manipulators/dashboard_client/* (= the default dashboard_ns).
            Node(
                package="ur_robot_driver",
                executable="dashboard_client",
                name="dashboard_client",
                namespace=manipulators,
                output="screen",
                emulate_tty=True,
                condition=IfCondition(start_dashboard_client),
                parameters=[{"robot_ip": robot_ip}],
            ),
            # The official robot mode and safety mode recovery, in the manipulators namespace so its relative clients
            # and the *_mode topics resolve.  Respawns after 2 s, sooner than the rest: the RobotStateHelper aborts
            # (SIGABRT) when two SetMode goals overlap, and without it the set_mode action is gone for good.
            Node(
                package="ur_robot_driver",
                executable="robot_state_helper",
                name="ur_robot_state_helper",
                namespace=manipulators,
                output="screen",
                emulate_tty=True,
                **respawn(delay_s=2.0),
                parameters=[{"robot_ip": robot_ip, "headless_mode": headless_mode}],
            ),
            # ur_state_manager: the Trigger services ─▶ the helper's SetMode action, and the controller modes.
            Node(
                package="husky_ur_state",
                executable="state_manager",
                name="ur_state_manager",
                namespace=manipulators,
                output="screen",
                # ParameterValue with an explicit value_type: a LaunchConfiguration yields a STRING, and
                # `bool("false")` is True in Python -- passing it raw would leave the switch just as dead as not
                # passing it at all, only harder to see.
                parameters=[
                    {
                        "set_mode_action": "ur_robot_state_helper/set_mode",
                        "dashboard_ns": dashboard_ns,
                        "auto_recover": ParameterValue(auto_recover, value_type=bool),
                        "auto_recover_period": ParameterValue(auto_recover_period, value_type=float),
                        "auto_recover_settle": ParameterValue(auto_recover_settle, value_type=int),
                    }
                ],
            ),
        ]
    )
