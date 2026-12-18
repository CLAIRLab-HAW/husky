"""The arm's command controllers, one mode at a time: what ``ur_state_manager`` switches with (UR5 on the a200).

ONE controller_manager hosts all controllers.  The command controllers claim the same command interfaces and exclude
one another, so they mostly lie INACTIVE; a mode activates its controller and deactivates the other active ones.
Broadcasters are NOT in that exclusive group and stay active untouched.  The modes and their services are listed in
the package README, section "Switching controllers per use case".

No node and no lock of its own: the node that owns it serializes every call, and the switch it leaves unresolved
(``unresolved``) is that node's to refuse further calls on.  Precondition: the named controllers are loaded (active OR
inactive) -- ``controller_loader`` loads them.
"""

from typing import NamedTuple

from controller_manager_msgs.srv import ListControllers, SwitchController

from .futures import wait_for_future
from .switching import build_controller_mode_map, plan_switch
from .transitions import Outcome, Result


class ControllerSnapshot(NamedTuple):
    active: tuple[str, ...]
    loaded: frozenset[str]


class ControllerModes:
    def __init__(
        self,
        node,
        controller_manager,
        controller_mode_names,
        controller_mode_controllers,
        service_timeout,
        callback_group,
    ):
        self.log = node.get_logger()
        self.service_timeout = service_timeout
        # Raises on a length mismatch or a repeated name: the exclusive group = all mapped command controllers.
        self.mode_to_controller, self.exclusive = build_controller_mode_map(
            controller_mode_names, controller_mode_controllers
        )
        self.cli_switch = node.create_client(
            SwitchController, f"{controller_manager}/switch_controller", callback_group=callback_group
        )
        self.cli_list = node.create_client(
            ListControllers, f"{controller_manager}/list_controllers", callback_group=callback_group
        )
        self._pending_switch = None

    # ---- the switch left open ------------------------------------------------
    def unresolved(self):
        """The switch that blocks every further call, as a ``Result``, or ``None``.

        UNKNOWN while the controller_manager has not answered; a late answer, ok or refused, ends the switch and is
        consumed here, so it unblocks the next call.  LOST when the call ended in an exception instead: the switch may
        still have run, so it keeps blocking until an operator has checked the controllers and restarted the node
        (README, "Completion guarantees").
        """
        pending = self._pending_switch
        if pending is None:
            return None
        if not pending.done():
            return Result(Outcome.UNKNOWN, "previous controller switch still unanswered")
        if pending.exception() is not None:
            return Result(Outcome.LOST, f"previous controller switch ended without an answer ({pending.exception()})")
        self._pending_switch = None
        return None

    # ---- low level ----------------------------------------------------------
    def snapshot(self):
        """One coherent view of active commands and all loaded controllers. ``None`` on error."""
        if not self.cli_list.wait_for_service(timeout_sec=self.service_timeout):
            return None
        fut = self.cli_list.call_async(ListControllers.Request())
        if not wait_for_future(fut, self.service_timeout):
            return None
        res = fut.result()
        active = {c.name for c in res.controller if c.state == "active"}
        return ControllerSnapshot(
            tuple(c for c in self.exclusive if c in active), frozenset(c.name for c in res.controller)
        )

    def _switch(self, activate, deactivate, expected):
        if not self.cli_switch.wait_for_service(timeout_sec=self.service_timeout):
            return Result(Outcome.FAILED, "switch_controller not available")
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.STRICT
        req.activate_asap = True
        fut = self._pending_switch = self.cli_switch.call_async(req)
        # One judgment for an answer whenever it comes: unresolved() keeps a switch open until the answer is in.
        wait_for_future(fut, self.service_timeout)
        still_open = self.unresolved()
        if still_open:
            return still_open
        if not fut.result().ok:
            return Result(Outcome.FAILED, "switch_controller reported error")
        observed = self.snapshot()
        if observed is None or set(observed.active) != set(expected):
            return Result(Outcome.FAILED, "could not confirm exclusive controller state")
        return Result(Outcome.SUCCESS, "ok")

    # ---- sequence -----------------------------------------------------------
    def set_controller_mode(self, mode):
        # Cheap guard first: an unknown mode is a caller error and needs no round trip to the controller_manager --
        # if that one is down as well, 'list_controllers failed' would hide the actual cause.  The message still
        # comes from plan_switch, so there is only one wording of it.
        if mode not in self.mode_to_controller:
            return Result(Outcome.FAILED, plan_switch(mode, self.mode_to_controller, self.exclusive, (), ()).refusal)
        snapshot = self.snapshot()
        if snapshot is None:
            return Result(Outcome.FAILED, "list_controllers failed (controller_manager reachable?)")
        plan = plan_switch(mode, self.mode_to_controller, self.exclusive, snapshot.active, snapshot.loaded)
        if plan.refusal is not None:
            return Result(Outcome.FAILED, plan.refusal)
        controller = self.mode_to_controller[mode]
        if plan.is_noop:
            return Result(Outcome.SUCCESS, f"Controller mode '{mode}' ({controller}) already active")
        self.log.info(f"Controller mode '{mode}': activate={list(plan.activate)} deactivate={list(plan.deactivate)}")
        switched = self._switch(list(plan.activate), list(plan.deactivate), [controller])
        if switched.outcome is not Outcome.SUCCESS:
            return Result(switched.outcome, f"Switching to controller mode '{mode}' failed: {switched.detail}")
        return Result(Outcome.SUCCESS, f"Controller mode '{mode}' active ({controller})")

    def release(self):
        snapshot = self.snapshot()
        if snapshot is None:
            return Result(Outcome.FAILED, "list_controllers failed")
        active = snapshot.active
        if not active:
            return Result(Outcome.SUCCESS, "No command controller active")
        switched = self._switch([], list(active), [])
        if switched.outcome is not Outcome.SUCCESS:
            return Result(switched.outcome, f"Release failed: {switched.detail}")
        return Result(Outcome.SUCCESS, f"Released: {', '.join(active)}")

    def active(self):
        snapshot = self.snapshot()
        if snapshot is None:
            return Result(Outcome.FAILED, "list_controllers failed")
        return Result(Outcome.SUCCESS, ", ".join(snapshot.active) if snapshot.active else "(none active)")
