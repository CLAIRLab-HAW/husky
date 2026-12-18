"""Loads the extra arm controllers the controller_manager does not hold yet; ``arm_controllers.launch.py`` starts it.

Spawning a ur_controllers controller that is already loaded kills the arm's controller_manager (SIGSEGV in
libur_controllers.so), whatever the power state.  So the loader reads ``list_controllers`` by its typed service first
and spawns only the missing controllers, one after the other; a list it cannot read spawns nothing.
:func:`spawn_plan` is the ROS-free decision, :func:`main` the process.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from collections.abc import Iterable, Set

from .switching import DEFAULT_CONTROLLER_MODES

#: The command controller robot.yaml's own spawn loop already loads active; every other controller mode's
#: controller is extra.
CLEARPATH_COMMAND_CONTROLLER = "arm_0_joint_trajectory_controller"
#: The extra broadcasters, loaded active: they claim no command interface.
EXTRA_BROADCASTERS = ("force_torque_sensor_broadcaster", "tcp_pose_broadcaster", "speed_scaling_state_broadcaster")
#: The extra command controllers, loaded inactive: the other controller modes' controllers
#: (config/extra_controllers.yaml).
EXTRA_COMMAND_CONTROLLERS = tuple(c for c in DEFAULT_CONTROLLER_MODES.values() if c != CLEARPATH_COMMAND_CONTROLLER)
#: How often and how long the loader waits for the controller_manager at boot [s].
LIST_ATTEMPTS = 60
LIST_TIMEOUT_S = 10.0


def spawn_plan(
    loaded: Set[str] | None, active: Iterable[str], inactive: Iterable[str]
) -> list[tuple[str, bool]] | None:
    """``[(controller, inactive)]`` for each one not in ``loaded``; ``None`` when ``loaded`` is unknown.

    An empty ``loaded`` is a controller_manager that holds nothing yet, and every controller is spawned.
    """
    if loaded is None:
        return None
    return [(n, False) for n in active if n not in loaded] + [(n, True) for n in inactive if n not in loaded]


def _list_loaded(node, controller_manager: str) -> frozenset[str] | None:
    import rclpy
    from controller_manager_msgs.srv import ListControllers

    client = node.create_client(ListControllers, f"{controller_manager}/list_controllers")
    for _ in range(LIST_ATTEMPTS):
        if not client.wait_for_service(timeout_sec=2.0):
            continue
        future = client.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=LIST_TIMEOUT_S)
        if future.done() and future.exception() is None and future.result() is not None:
            return frozenset(c.name for c in future.result().controller)
        client.remove_pending_request(future)
    return None


def main(argv: list[str] | None = None) -> int:
    import rclpy
    from rclpy.utilities import remove_ros_args

    argv = sys.argv if argv is None else argv
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--controller-manager", required=True, help="the controller_manager's absolute name")
    parser.add_argument("--param-file", required=True)
    parser.add_argument("--active", nargs="*", default=[], help="controllers to load active")
    parser.add_argument("--inactive", nargs="*", default=[], help="controllers to load inactive")
    args = parser.parse_args(remove_ros_args(argv)[1:])

    rclpy.init(args=argv)
    node = rclpy.create_node("arm_controllers_loader")
    log = node.get_logger()
    try:
        plan = spawn_plan(_list_loaded(node, args.controller_manager), args.active, args.inactive)
        if plan is None:
            log.error(f"list_controllers of {args.controller_manager} unreadable - no extra controllers loaded")
            return 1
        failed = []
        for name, inactive in plan:
            log.info(f"spawning {name}{' --inactive' if inactive else ''}")
            command = ["ros2", "run", "controller_manager", "spawner", name, *(["--inactive"] if inactive else [])]
            command += ["--param-file", args.param_file, "-c", args.controller_manager]
            if subprocess.run([*command, "--controller-manager-timeout", "60"], check=False).returncode != 0:
                failed.append(name)
        skipped = sorted({*args.active, *args.inactive} - {name for name, _ in plan})
        log.info(f"already loaded, skipped: {', '.join(skipped) or '-'}")
        if failed:
            log.error(f"spawner failed for {', '.join(failed)}")
        return 1 if failed else 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
