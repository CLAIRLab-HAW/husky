#!/usr/bin/env python3
"""Loads the extra arm controllers into the manipulators controller_manager.

``controller_loader`` loads the broadcasters ACTIVE and the command controllers --inactive from
config/extra_controllers.yaml, skipping every one already loaded (its header says why); ur_state_manager switches
between them at runtime (husky_ur_state.launch.py).  Clearpath's base set from robot.yaml is NOT touched.
"""

from husky_ur_state.controller_loader import EXTRA_BROADCASTERS, EXTRA_COMMAND_CONTROLLERS
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

#: Clearpath's namespace for the arms, under the robot's.
MANIPULATORS = "manipulators"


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
            *EXTRA_BROADCASTERS,
            "--inactive",
            *EXTRA_COMMAND_CONTROLLERS,
        ],  # fmt: skip
        output="screen",
    )

    return [load_controllers]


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
