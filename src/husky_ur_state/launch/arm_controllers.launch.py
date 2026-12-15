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

WHY ONE WRAPPER INSTEAD OF SEVEN PARALLEL spawner NODES
-------------------------------------------------------
Reproduced three times on 2026-07-29: a 'systemctl restart
clearpath-custom-ur-state-manager' against an **already populated** arm CM made
the spawners load the ur_controllers controllers AGAIN -- the ros2_control_node
died with SIGSEGV in libur_controllers.so during the lifecycle transition, and
the arm CM was dead afterwards (list_controllers without an answer).  On a
restart of clearpath-manipulators this does NOT happen: there the CM is fresh
and empty, the spawners load for the first time -- and that works even with an
unpowered arm.

So the difference is the **re-spawning of already loaded** controllers, not the power state. (Gating on the hardware
state does not help: the component reports 'label=active' even at POWER_OFF -- 'active' only means "the driver reads
via RTDE".)

Hence: first ask the CM's list_controllers service, then spawn only the missing ones. If everything is already there,
nothing happens -- the restart becomes a no-op instead of a crash. Sequential rather than parallel, so that the query
does not collide with our own spawns.

The query is a plain 'ros2 service call', NOT 'ros2 control list_controllers': ros2controlcli is deliberately absent
on the robot and stays out (owner decision 2026-10-05: installing it once broke the stack; apt-history shows it
removed together with ros2-control). With the CLI the wait loop ran its 60 x 2 s against "invalid choice:
'control'" and the loader died with exit 1 on every boot -- measured on 2026-10-05, start 10:45:56, death 10:47:56
(R68). The spawner is part of controller_manager and needs no CLI.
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
