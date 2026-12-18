#!/usr/bin/env python3
"""Switches the arm controllers per use case (UR5 on the a200).

ONE controller_manager hosts all controllers.  The command controllers claim the same command interfaces and exclude
one another, so they mostly lie INACTIVE; a std_srvs/Trigger service per "mode" activates the target controller and
deactivates the other active ones.  Broadcasters are NOT in that exclusive group and stay active untouched.  The modes
and services are listed in the package README, section "Switching controllers per use case".

Precondition: the named controllers are loaded in the controller_manager (active OR inactive) - see
arm_controllers.launch.py / config/extra_controllers.yaml.
"""

import threading
from typing import NamedTuple

import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from .switching import DEFAULT_MODE_CONTROLLERS, DEFAULT_MODE_NAMES, build_mode_map, plan_switch


class ControllerSnapshot(NamedTuple):
    active: tuple[str, ...]
    loaded: frozenset[str]


class ControllerModeManager(Node):
    def __init__(self):
        super().__init__("ur_controller_mode_manager")

        # controller_manager relative ─▶ resolves inside the node namespace
        cm = self.declare_parameter("controller_manager", "controller_manager").value
        cm = cm.rstrip("/")

        # Parallel arrays: mode name ─▶ controller name. Same length (ROS 2 parameters have no dict type).
        self.mode_names = list(self.declare_parameter("mode_names", list(DEFAULT_MODE_NAMES)).value)
        self.mode_controllers = list(self.declare_parameter("mode_controllers", list(DEFAULT_MODE_CONTROLLERS)).value)

        self.service_timeout = float(self.declare_parameter("service_timeout", 10.0).value)

        # Raises on a length mismatch: silently zipping would drop the trailing modes, and the node would answer
        # 'Unknown mode' for them from then on.  The exclusive group = all mapped command controllers.
        self.mode_to_controller, self.exclusive = build_mode_map(self.mode_names, self.mode_controllers)

        self.cbg = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._pending_switch = None
        # Set by ~/hold for a power transition: every switch is refused until ~/unhold.
        self._held = False

        self.cli_switch = self.create_client(SwitchController, f"{cm}/switch_controller", callback_group=self.cbg)
        self.cli_list = self.create_client(ListControllers, f"{cm}/list_controllers", callback_group=self.cbg)

        # One Trigger service per mode.
        for name in self.mode_names:
            self.create_service(
                Trigger,
                f"~/mode/{name}",
                lambda req, resp, n=name: self._srv_set_mode(n, resp),
                callback_group=self.cbg,
            )
        self.create_service(Trigger, "~/release", self._srv_release, callback_group=self.cbg)
        self.create_service(Trigger, "~/active", self._srv_active, callback_group=self.cbg)
        self.create_service(Trigger, "~/hold", self._srv_hold, callback_group=self.cbg)
        self.create_service(Trigger, "~/unhold", self._srv_unhold, callback_group=self.cbg)
        self.create_service(Trigger, "~/released", self._srv_released, callback_group=self.cbg)

        self.get_logger().info(f"ur_controller_mode_manager ready. cm={cm} modes={', '.join(self.mode_names)}")

    # ---- low level ----------------------------------------------------------
    def _spin_future(self, future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        return done.wait(timeout) and future.done()

    def _snapshot(self):
        """One coherent view of active commands and all loaded controllers. ``None`` on error."""
        if not self.cli_list.wait_for_service(timeout_sec=self.service_timeout):
            return None
        fut = self.cli_list.call_async(ListControllers.Request())
        if not self._spin_future(fut, self.service_timeout):
            return None
        res = fut.result()
        active = {c.name for c in res.controller if c.state == "active"}
        return ControllerSnapshot(
            tuple(c for c in self.exclusive if c in active), frozenset(c.name for c in res.controller)
        )

    def _switch(self, activate, deactivate, expected):
        if not self.cli_switch.wait_for_service(timeout_sec=self.service_timeout):
            return False, "switch_controller not available"
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.STRICT
        req.activate_asap = True
        fut = self._pending_switch = self.cli_switch.call_async(req)
        if not self._spin_future(fut, self.service_timeout):
            return False, "switch_controller timed out"
        ok = fut.result().ok
        self._pending_switch = None
        if not ok:
            return False, "switch_controller reported error"
        observed = self._snapshot()
        if observed is None or set(observed.active) != set(expected):
            return False, "could not confirm exclusive controller state"
        return True, "ok"

    # ---- sequence -----------------------------------------------------------
    def set_mode(self, mode):
        # Cheap guard first: an unknown mode is a caller error and needs no round trip to the controller_manager --
        # if that one is down as well, 'list_controllers failed' would hide the actual cause.  The message still
        # comes from plan_switch, so there is only one wording of it.
        if mode not in self.mode_to_controller:
            return False, plan_switch(mode, self.mode_to_controller, self.exclusive, (), ()).refusal
        snapshot = self._snapshot()
        if snapshot is None:
            return False, "list_controllers failed (controller_manager reachable?)"
        plan = plan_switch(mode, self.mode_to_controller, self.exclusive, snapshot.active, snapshot.loaded)
        if plan.refusal is not None:
            return False, plan.refusal
        controller = self.mode_to_controller[mode]
        if plan.is_noop:
            return True, f"Mode '{mode}' ({controller}) already active"
        self.get_logger().info(f"Mode '{mode}': activate={list(plan.activate)} deactivate={list(plan.deactivate)}")
        ok, msg = self._switch(list(plan.activate), list(plan.deactivate), [controller])
        if not ok:
            return False, f"Switching to '{mode}' failed: {msg}"
        return True, f"Mode '{mode}' active ({controller})"

    def release(self):
        snapshot = self._snapshot()
        if snapshot is None:
            return False, "list_controllers failed"
        active = snapshot.active
        if not active:
            return True, "No command controller active"
        ok, msg = self._switch([], list(active), [])
        if not ok:
            return False, f"Disable failed: {msg}"
        return True, f"Disabled: {', '.join(active)}"

    def hold(self):
        """Refuse every later controller change of any caller, and release the command controllers, in one locked step.

        ``success`` unless the release is left unresolved: a definitive release failure still holds, and ~/released
        tells it from a confirmed one.
        """
        self._held = True
        ok, msg = self.release()
        if ok:
            return True, f"held; {msg}"
        if self._pending_switch is not None and not self._pending_switch.done():
            return False, f"held, release unresolved: {msg}"
        return True, f"held; release failed: {msg}"

    def unhold(self):
        self._held = False
        return True, "switches allowed"

    # ---- service callbacks --------------------------------------------------
    def _run_locked(self, fn, response, *, holding=False):
        if not self._lock.acquire(blocking=False):
            response.success = False
            response.message = "A switchover process is already underway"
            return response
        try:
            if self._pending_switch is not None:
                if not self._pending_switch.done():
                    response.success, response.message = False, "previous controller switch unresolved"
                    return response
                pending, self._pending_switch = self._pending_switch, None
                pending.result()
            if self._held and not holding:
                response.success, response.message = False, "controllers held for an arm transition"
                return response
            ok, msg = fn()
            response.success, response.message = ok, msg
        except Exception as exc:
            self.get_logger().error(f"Exception: {exc}")
            response.success, response.message = False, f"Exception: {exc}"
        finally:
            self._lock.release()
        return response

    def _srv_set_mode(self, mode, response):
        return self._run_locked(lambda: self.set_mode(mode), response)

    def _srv_release(self, _request, response):
        return self._run_locked(self.release, response)

    def _srv_hold(self, _request, response):
        return self._run_locked(self.hold, response, holding=True)

    def _srv_unhold(self, _request, response):
        return self._run_locked(self.unhold, response, holding=True)

    def _srv_released(self, _request, response):
        """``success`` is the typed answer: list_controllers reads no command controller active."""
        snapshot = self._snapshot()
        if snapshot is None:
            response.success, response.message = False, "list_controllers failed"
        else:
            response.success = not snapshot.active
            response.message = f"active: {', '.join(snapshot.active)}" if snapshot.active else "none active"
        return response

    def _srv_active(self, _request, response):
        snapshot = self._snapshot()
        if snapshot is None:
            response.success, response.message = (False, "list_controllers failed")
        else:
            active = snapshot.active
            response.success = True
            response.message = ", ".join(active) if active else "(none active)"
        return response


def main() -> None:
    rclpy.init()
    node = ControllerModeManager()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
