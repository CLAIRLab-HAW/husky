#!/usr/bin/env python3
"""Loads the additional arm controllers into the manipulators controller_manager
and starts the controller mode manager (a200-0553).

  1. A wrapper loads the broadcasters (ft/tcp_pose/speed_scaling) ACTIVE and the
     command controllers (freedrive/forward/passthrough) --inactive, both from
     config/extra_controllers.yaml (type + params via --param-file) -- but ONLY
     those that are not loaded yet (see below).
  2. ur_controller_mode_manager: switches between the modes at runtime via a
     Trigger service (trajectory/freedrive/forward_*/passthrough).

The base set (joint_state_broadcaster, arm_0_joint_trajectory_controller, io_and_status_controller) is spawned by
Clearpath from robot.yaml and is NOT touched here.

One wrapper, not a spawner node per controller: re-spawning an **already loaded** ur_controllers controller kills the
arm CM (SIGSEGV in libur_controllers.so), whatever the power state; gating on the hardware state does not help, it
reports 'active' even at POWER_OFF.  So the wrapper asks the CM's list_controllers first and spawns only the missing
ones, one after the other so the query does not collide with its own spawns; a restart then becomes a no-op.
The query is a plain 'ros2 service call', not 'ros2 control': ros2controlcli is absent on the robot and stays out (R68).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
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

# $1 = path to extra_controllers.yaml (handed over by the launch file as a substitution).
_LOAD_SCRIPT = r"""
set -u
CM="__CM__"
PARAMS="$1"
ACTIVE="__ACTIVE__"
INACTIVE="__INACTIVE__"
TAG="arm_controllers"

# The loaded controller names, one per line; fails while the CM does not answer. 'ros2 service call' waits for the
# service forever, hence the timeout (an answer took 1.2 s on 2026-10-05).
list_loaded() {
    out="$(timeout 10 ros2 service call "$CM/list_controllers" \
        controller_manager_msgs/srv/ListControllers 2>/dev/null)" || return 1
    printf '%s\n' "$out" | grep -oE "ControllerState\(name='[A-Za-z0-9_]+'" | cut -d"'" -f2
}

# 1) Wait for the controller_manager (boot: the CM only comes up).
LOADED=""
for i in $(seq 1 60); do
    if LOADED="$(list_loaded)"; then
        break
    fi
    sleep 2
done
if [ -z "$LOADED" ] && ! list_loaded >/dev/null; then
    echo "$TAG: controller_manager $CM not reachable - no extra controllers loaded." >&2
    exit 1
fi

already() { printf '%s\n' "$LOADED" | grep -qx "$1"; }

# 2) Spawn only the missing controllers. Reloading an already loaded
#    ur_controllers controller crashes the CM (see the docstring).
rc=0
spawn() {
    name="$1"; shift
    if already "$name"; then
        echo "$TAG: $name already loaded -> skipped"
        return 0
    fi
    echo "$TAG: spawning $name $*"
    ros2 run controller_manager spawner "$name" "$@" \
        --param-file "$PARAMS" -c "$CM" --controller-manager-timeout 60 || rc=1
}

for c in $ACTIVE;   do spawn "$c"; done
for c in $INACTIVE; do spawn "$c" --inactive; done
exit $rc
"""


def _setup(context, *args, **kwargs):
    manipulators = f"/{LaunchConfiguration('namespace').perform(context).strip('/')}/{MANIPULATORS}"
    extra_params = PathJoinSubstitution([FindPackageShare("husky_ur_state"), "config", "extra_controllers.yaml"])

    load_controllers = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            (
                _LOAD_SCRIPT.replace("__CM__", f"{manipulators}/controller_manager")
                .replace("__ACTIVE__", " ".join(BROADCASTERS))
                .replace("__INACTIVE__", " ".join(COMMAND_CONTROLLERS))
            ),
            "arm_controllers",
            extra_params,
        ],
        name="arm_controllers_loader",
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
