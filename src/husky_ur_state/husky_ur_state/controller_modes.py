"""The arm's command controllers, one mode at a time: what ``ur_state_manager`` switches with (UR5 on the a200).

ONE controller_manager hosts all controllers.  The command controllers claim the same command interfaces and exclude
one another, so they mostly lie INACTIVE; a mode activates its controller and deactivates the other active ones.
Broadcasters are NOT in that exclusive group and stay active untouched.  The modes and their services are listed in
the package README, section "Switching controllers per use case".

No node and no lock of its own: the node that owns it serializes every call, and the switch it leaves unresolved
(``unresolved``) is that node's to refuse further calls on.  Precondition: the named controllers are loaded (active OR
inactive) -- ``controller_loader`` loads them.
"""

import threading
from typing import NamedTuple

from controller_manager_msgs.srv import ListControllers, SwitchController

from .switching import build_mode_map, plan_switch


class ControllerSnapshot(NamedTuple):
    active: tuple[str, ...]
    loaded: frozenset[str]


class ControllerModes:
    def __init__(self, node, controller_manager, mode_names, mode_controllers, service_timeout, callback_group):
        self.log = node.get_logger()
        self.service_timeout = service_timeout
        # Raises on a length mismatch or a repeated name: the exclusive group = all mapped command controllers.
        self.mode_to_controller, self.exclusive = build_mode_map(mode_names, mode_controllers)
        self.cli_switch = node.create_client(
            SwitchController, f"{controller_manager}/switch_controller", callback_group=callback_group
        )
        self.cli_list = node.create_client(
            ListControllers, f"{controller_manager}/list_controllers", callback_group=callback_group
        )
        self._pending_switch = None

    # ---- the switch left open ------------------------------------------------
    def unresolved(self):
        """Why no further call may run, or ``None``: a switch without an answer from the controller_manager.

        A late answer, ok or refused, confirms the switch ended and is consumed here, so it unblocks the next call.  A
        future that ended in an exception is no answer: the switch may still have run, so it keeps blocking until an
        operator has checked the controllers and restarted the node (README, "Completion guarantees").
        """
        pending = self._pending_switch
        if pending is None:
            return None
        if not pending.done():
            return "previous controller switch unresolved"
        if pending.exception() is not None:
            return f"previous controller switch ended without an answer ({pending.exception()}): outcome unknown"
        self._pending_switch = None
        return None

    # ---- low level ----------------------------------------------------------
    def _spin_future(self, future, timeout):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        return done.wait(timeout) and future.done()

    def snapshot(self):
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
        # One judgment for an answer whenever it comes: an exception keeps the switch open, an answer ends it.
        unknown = self.unresolved()
        if unknown:
            return False, unknown
        if not fut.result().ok:
            return False, "switch_controller reported error"
        observed = self.snapshot()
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
        snapshot = self.snapshot()
        if snapshot is None:
            return False, "list_controllers failed (controller_manager reachable?)"
        plan = plan_switch(mode, self.mode_to_controller, self.exclusive, snapshot.active, snapshot.loaded)
        if plan.refusal is not None:
            return False, plan.refusal
        controller = self.mode_to_controller[mode]
        if plan.is_noop:
            return True, f"Mode '{mode}' ({controller}) already active"
        self.log.info(f"Mode '{mode}': activate={list(plan.activate)} deactivate={list(plan.deactivate)}")
        ok, msg = self._switch(list(plan.activate), list(plan.deactivate), [controller])
        if not ok:
            return False, f"Switching to '{mode}' failed: {msg}"
        return True, f"Mode '{mode}' active ({controller})"

    def release(self):
        snapshot = self.snapshot()
        if snapshot is None:
            return False, "list_controllers failed"
        active = snapshot.active
        if not active:
            return True, "No command controller active"
        ok, msg = self._switch([], list(active), [])
        if not ok:
            return False, f"Disable failed: {msg}"
        return True, f"Disabled: {', '.join(active)}"

    def active(self):
        snapshot = self.snapshot()
        if snapshot is None:
            return False, "list_controllers failed"
        return True, ", ".join(snapshot.active) if snapshot.active else "(none active)"
