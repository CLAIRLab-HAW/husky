#!/usr/bin/env python3
"""Loads the extra arm controllers into the manipulators controller_manager and starts the controller mode manager.

``controller_loader`` loads the broadcasters ACTIVE and the command controllers --inactive from
config/extra_controllers.yaml, skipping every one already loaded (its header says why); ur_controller_mode_manager
switches between them at runtime.  Clearpath's base set from robot.yaml is NOT touched.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

#: Clearpath's namespace for the arms, under the robot's.
MANIPULATORS = "manipulators"

# Broadcasters loaded active (they do not collide with the jtc).
BROADCASTERS = ["force_torque_sensor_broadcaster", "tcp_pose_broadcaster", "speed_scaling_state_broadcaster"]

# Command controllers that are loaded --inactive (order does not matter). Has to match the type entries in
# config/extra_controllers.yaml.
COMMAND_CONTROLLERS = [
    "forward_position_controller",
    "forward_velocity_controller",
    "freedrive_mode_controller",
    "passthrough_trajectory_controller",
]


def _setup(context, *args, **kwargs):
    manipulators = f"/{LaunchConfiguration('namespace').perform(context).strip('/')}/{MANIPULATORS}"
    extra_params = PathJoinSubstitution([FindPackageShare("husky_ur_state"), "config", "extra_controllers.yaml"])

    load_controllers = Node(
        package="husky_ur_state",
        executable="controller_loader",
        name="arm_controllers_loader",
        namespace=manipulators,
        arguments=[
            "--controller-manager",
            f"{manipulators}/controller_manager",
            "--param-file",
            extra_params,
            "--active",
            *BROADCASTERS,
            "--inactive",
            *COMMAND_CONTROLLERS,
        ],  # fmt: skip
        output="screen",
    )

    mode_manager = Node(
        package="husky_ur_state",
        executable="controller_mode_manager",
        name="ur_controller_mode_manager",
        namespace=manipulators,
        output="screen",
    )

    return [mode_manager, load_controllers]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                description="the robot's namespace, robot.yaml's system.ros2.namespace",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
