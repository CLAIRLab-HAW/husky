"""Drive the real service callbacks of ur_state_manager with stand-in ROS message types and clients.

The node owns the arm's transitions and its controller modes under one lock (README, "Completion guarantees"); the
cases below hold its three invariants: one at a time, nothing after an unresolved one, a release before every SetMode.
"""

import importlib.util
import sys
import threading
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest
from husky_ur_state.transitions import Outcome, PendingGoal, Result

PACKAGE = Path(__file__).resolve().parents[2] / "src" / "husky_ur_state" / "husky_ur_state"


class MutuallyExclusiveGroup:
    """Stands in for rclpy's MutuallyExclusiveCallbackGroup: its callbacks never overlap one another."""


class ReentrantGroup:
    """Stands in for rclpy's ReentrantCallbackGroup: its callbacks may overlap, a timer's with itself too."""


class StandInNode:
    """The rclpy.Node calls StateManager makes while it starts, with every parameter at its default but auto_recover."""

    def __init__(self, _name):
        self.timers = []

    def declare_parameter(self, name, default):
        return SimpleNamespace(value=True if name == "auto_recover" else default)

    def create_timer(self, period_s, callback, callback_group=None):
        self.timers.append(SimpleNamespace(period_s=period_s, callback=callback, group=callback_group))

    def create_client(self, *_args, **_kwargs):
        return Mock()

    create_service = create_publisher = create_subscription = create_client

    def get_logger(self):
        return Mock()


@pytest.fixture
def module(monkeypatch):
    for name in (
        "rclpy",
        "rclpy.node",
        "rclpy.action",
        "rclpy.callback_groups",
        "rclpy.executors",
        "rclpy.qos",
        "std_msgs.msg",
        "std_srvs.srv",
        "ur_dashboard_msgs.msg",
        "ur_dashboard_msgs.srv",
        "ur_dashboard_msgs.action",
        "controller_manager_msgs.srv",
        "action_msgs.msg",
    ):
        monkeypatch.setitem(sys.modules, name, MagicMock())
    sys.modules["rclpy.node"].Node = StandInNode
    groups = sys.modules["rclpy.callback_groups"]
    groups.MutuallyExclusiveCallbackGroup, groups.ReentrantCallbackGroup = MutuallyExclusiveGroup, ReentrantGroup

    def load(name):
        spec = importlib.util.spec_from_file_location(f"husky_ur_state.{name}", PACKAGE / f"{name}.py")
        loaded = importlib.util.module_from_spec(spec)
        monkeypatch.setitem(sys.modules, spec.name, loaded)
        spec.loader.exec_module(loaded)
        return loaded

    load("arm_state")
    load("controller_modes")
    return load("state_manager")


def _done(value):
    future = Future()
    future.set_result(value)
    return future


class Controllers:
    """A controller_manager stand-in: ``active`` changes when a switch is answered."""

    def __init__(self):
        self.active = {"traj"}
        self.reachable = True
        self.reply = None  # a Future to hand back instead of answering at once

    def list_controllers(self, _request):
        rows = [SimpleNamespace(name=n, state="active" if n in self.active else "inactive") for n in ("traj", "free")]
        return _done(SimpleNamespace(controller=rows))

    def switch(self, request):
        if self.reply is not None:
            return self.reply
        self.active.difference_update(request.deactivate_controllers)
        self.active.update(request.activate_controllers)
        return _done(SimpleNamespace(ok=True))


@pytest.fixture
def world():
    return Controllers()


@pytest.fixture
def arm(module, world):
    node = object.__new__(module.StateManager)
    node._lock = threading.Lock()
    node._goal = PendingGoal({4: True})
    node.service_timeout = 0
    node.release_before_power_cycle = True
    node.ensure_trajectory_controller_mode = True
    node.trajectory_controller_mode = "trajectory"
    node.get_logger = Mock()
    node.bringup_attempts = 1
    node.verify_ready_timeout = 0
    node._wait_if_protective_stop = Mock()
    node._verify_ready = Mock(return_value=SimpleNamespace(ok=True, detail="ready", retryable=False))
    node._set_robot_mode = Mock(return_value=Result(Outcome.SUCCESS, "done"))
    node.arm_state = Mock()

    modes = object.__new__(sys.modules["husky_ur_state.controller_modes"].ControllerModes)
    modes.log = Mock()
    modes.service_timeout = 0
    modes.mode_to_controller, modes.exclusive = {"trajectory": "traj", "freedrive": "free"}, ("traj", "free")
    modes._pending_switch = None
    modes.cli_list = Mock()
    modes.cli_list.wait_for_service.side_effect = lambda **_: world.reachable
    modes.cli_list.call_async.side_effect = world.list_controllers
    modes.cli_switch = Mock()
    modes.cli_switch.wait_for_service.side_effect = lambda **_: world.reachable
    modes.cli_switch.call_async.side_effect = lambda request: world.switch(request)
    node.modes = modes
    return node


def _call(arm, name, *args):
    """A service call as a client makes it: through the node's own callback."""
    if args:
        return getattr(arm, name)(*args, SimpleNamespace())
    return getattr(arm, name)(None, SimpleNamespace())


def _others(arm):
    """What other clients may ask for: a mode switch and a release."""
    return [_call(arm, "_srv_controller_mode", "freedrive"), _call(arm, "_srv_release")]


# ---- the arm's own checks --------------------------------------------------------------------------------------
def test_idempotent_prepare_requires_trajectory(arm, world):
    arm.arm_state.read.return_value = ("RUNNING", "NORMAL", True)
    world.active = set()
    assert arm.prepare().outcome is Outcome.SUCCESS and world.active == {"traj"}
    world.reachable = False
    assert arm.prepare() == Result(Outcome.FAILED, "list_controllers failed (controller_manager reachable?)")
    arm.ensure_trajectory_controller_mode = False
    assert arm.prepare().outcome is Outcome.SUCCESS


def test_unknown_prepare_does_not_change_mode(arm):
    arm.arm_state.read.return_value = ("RUNNING", "NORMAL", None)
    arm._bringup = Mock()
    assert arm.prepare().outcome is Outcome.FAILED
    arm._bringup.assert_not_called()


def test_expired_program_sample_requires_dashboard(module):
    reader = sys.modules["husky_ur_state.arm_state"].ArmStateReader(Mock(), "dashboard", "io", 0, None)
    reader._program_sample = (-100, True)
    reader._query = Mock(return_value=None)
    assert reader.program_running() is None
    reader._query.return_value = SimpleNamespace(program_running=False)
    assert reader.program_running() is False
    reader._on_program_running(SimpleNamespace(data=True))
    assert reader.program_running() is True
    reader.forget_program_sample()
    assert reader.program_running() is False, "after a SetMode the dashboard answers again"


def test_unknown_at_verification_deadline_prevents_retry(arm):
    arm.arm_state.read.return_value = ("RUNNING", "NORMAL", None)
    assert not arm._verify_ready(0).retryable


def test_switch_requires_confirmed_exclusive_state(arm, world):
    world.switch = lambda _request: _done(SimpleNamespace(ok=True))  # answers ok, changes nothing
    assert _call(arm, "_srv_controller_mode", "freedrive").message.endswith(
        "could not confirm exclusive controller state"
    )


# ---- 1: one at a time ------------------------------------------------------------------------------------------
@pytest.mark.parametrize("transition", ["_srv_power_off", "_srv_recover", "_srv_prepare"])
def test_no_controller_change_runs_beside_a_set_mode(arm, transition):
    arm._already_ready = Mock(return_value=False)
    raced = []

    def set_mode(*_args, **_kwargs):
        raced.extend(_others(arm))
        return Result(Outcome.SUCCESS, "done")

    arm._set_robot_mode.side_effect = set_mode
    assert _call(arm, transition).success
    assert [r.success for r in raced] == [False, False]
    assert all("already underway" in r.message for r in raced)


def test_the_active_report_answers_during_a_transition(arm):
    reports = []

    def set_mode(*_args, **_kwargs):
        reports.append(_call(arm, "_srv_active"))
        return Result(Outcome.SUCCESS, "powered off")

    arm._set_robot_mode.side_effect = set_mode
    assert _call(arm, "_srv_power_off").success
    assert reports[0].success and reports[0].message == "(none active)"


# ---- 2: nothing after an unresolved one ------------------------------------------------------------------------
def test_power_off_waits_for_a_switch_that_has_not_answered(arm, world):
    world.reply = Future()  # the release's switch times out
    assert not _call(arm, "_srv_power_off").success
    assert not _call(arm, "_srv_power_off").success, "the same switch, still unresolved"
    assert [r.success for r in _others(arm)] == [False, False]
    arm._set_robot_mode.assert_not_called()

    world.reply.set_result(SimpleNamespace(ok=True))  # the late reply
    world.reply, world.active = None, set()
    assert _call(arm, "_srv_power_off").success
    arm._set_robot_mode.assert_called_once()


def test_an_unreachable_controller_manager_does_not_hide_an_unresolved_switch(arm, world):
    world.reply = Future()
    assert not _call(arm, "_srv_power_off").success
    world.reachable = False
    response = _call(arm, "_srv_power_off")
    assert not response.success and response.message == "previous controller switch still unanswered"
    arm._set_robot_mode.assert_not_called()


def test_an_unresolved_set_mode_refuses_every_controller_change(arm):
    def unresolved(*_args, **_kwargs):
        arm._goal.acceptance = Future()
        return Result(Outcome.UNKNOWN, "SetMode acceptance unresolved")

    arm._set_robot_mode.side_effect = unresolved
    assert not _call(arm, "_srv_power_off").success
    assert [r.success for r in _others(arm)] == [False, False]
    arm._goal.acceptance.set_result(SimpleNamespace(accepted=False))  # SetMode rejected after all
    assert _call(arm, "_srv_controller_mode", "freedrive").success


@pytest.mark.parametrize("reply", [SimpleNamespace(ok=True), SimpleNamespace(ok=False)], ids=["ok", "refused"])
def test_a_late_answer_unblocks_the_next_call(arm, world, reply):
    world.reply = Future()
    assert not _call(arm, "_srv_power_off").success
    world.reply.set_result(reply)
    world.reply = None
    assert _call(arm, "_srv_release").success


@pytest.mark.parametrize("when", ["after the timeout", "before the timeout"])
def test_a_switch_that_ended_in_an_exception_keeps_blocking(arm, world, when):
    """No answer from the controller_manager: the switch may have run, whether or not it can be reached now."""
    world.reply = Future()
    if when == "before the timeout":
        world.reply.set_exception(RuntimeError("service died"))
    assert not _call(arm, "_srv_power_off").success
    if when == "after the timeout":
        world.reply.set_exception(RuntimeError("service died"))
    world.reachable = False
    response = _call(arm, "_srv_power_off")
    assert not response.success and "ended without an answer" in response.message
    assert [r.success for r in _others(arm)] == [False, False]
    arm._set_robot_mode.assert_not_called()


# ---- 3: a release before every SetMode -------------------------------------------------------------------------
def test_power_off_proceeds_after_a_definitive_release_failure(arm, world):
    world.reply = _done(SimpleNamespace(ok=False))  # switch_controller refused
    assert _call(arm, "_srv_power_off").success
    arm._set_robot_mode.assert_called_once()


def test_power_off_proceeds_when_the_release_never_reached_the_controller_manager(arm, world):
    world.reachable = False  # nothing was sent, and nothing is pending
    assert _call(arm, "_srv_power_off").success
    arm._set_robot_mode.assert_called_once()


def test_power_off_after_a_confirmed_release(arm, world):
    assert _call(arm, "_srv_power_off").success
    assert world.active == set()
    arm._set_robot_mode.assert_called_once()


def test_a_bring_up_needs_the_release_confirmed(arm, world):
    world.reply = _done(SimpleNamespace(ok=False))
    response = _call(arm, "_srv_recover")
    assert not response.success and response.message.startswith("controller release failed")
    arm._set_robot_mode.assert_not_called()


@pytest.mark.parametrize("transition", ["_srv_recover", "_srv_prepare"])
def test_a_bring_up_releases_then_activates_the_trajectory_controller(arm, world, transition):
    arm._already_ready = Mock(return_value=False)
    switches = []
    record = lambda r: switches.append((list(r.activate_controllers), list(r.deactivate_controllers)))  # noqa: E731
    arm.modes.cli_switch.call_async.side_effect = lambda request: record(request) or world.switch(request)
    assert _call(arm, transition).success
    assert switches == [([], ["traj"]), (["traj"], [])]
    assert world.active == {"traj"}
    assert _call(arm, "_srv_controller_mode", "freedrive").success, "nothing stays held once the transition is over"


def test_the_mode_services_keep_the_path_every_client_calls():
    source = (PACKAGE / "state_manager.py").read_text(encoding="utf-8")
    assert '"controller_modes_ns", "ur_controller_mode_manager"' in source
    assert 'f"{controller_modes_ns}/mode/{name}"' in source and 'f"{controller_modes_ns}/release"' in source


def test_auto_recover_decides_and_acts_under_the_lock(arm):
    """The reviewed order: a power_off finishing while the watcher reads the arm must not be undone by a recover."""
    robot_mode = sys.modules["husky_ur_state.arm_state"].RobotMode
    state = {"robot_mode": robot_mode.IDLE}
    targets, raced = [], []

    def set_robot_mode(target, **_kwargs):
        targets.append(target)
        state["robot_mode"] = target
        return Result(Outcome.SUCCESS, "done")

    def program_running():
        raced.append(_call(arm, "_srv_power_off"))  # another caller, while the watcher observes
        return False

    arm._set_robot_mode.side_effect = set_robot_mode
    arm.arm_state.program_running.side_effect = program_running
    arm.arm_state.robot_mode.side_effect = lambda: state["robot_mode"]
    arm.auto_recover_settle, arm._needs_recover_count = 1, 0
    arm._already_ready = Mock(return_value=False)
    arm._auto_recover_tick()
    assert not raced[0].success, "the power_off waits for the watcher's decision, not the other way round"
    assert targets == [robot_mode.RUNNING], "and the recover the watcher decided on runs"


def test_auto_recover_acts_on_the_settle_th_consistent_observation(arm):
    robot_mode = sys.modules["husky_ur_state.arm_state"].RobotMode
    arm.arm_state.program_running.return_value = False
    arm.arm_state.robot_mode.return_value = robot_mode.IDLE
    arm._already_ready = Mock(return_value=False)
    arm.auto_recover_settle, arm._needs_recover_count = 2, 0
    arm._auto_recover_tick()
    arm._set_robot_mode.assert_not_called()
    arm._auto_recover_tick()
    arm._set_robot_mode.assert_called_once()
    assert arm._needs_recover_count == 0, "and the debounce starts over"


def test_auto_recover_starts_its_count_over_when_the_arm_needs_nothing(arm):
    robot_mode = sys.modules["husky_ur_state.arm_state"].RobotMode
    arm.arm_state.program_running.side_effect = [False, True, False]
    arm.arm_state.robot_mode.return_value = robot_mode.IDLE
    arm.auto_recover_settle, arm._needs_recover_count = 2, 0
    for _ in range(3):
        arm._auto_recover_tick()
    arm._set_robot_mode.assert_not_called()
    assert arm._needs_recover_count == 1


def test_the_watcher_timer_cannot_overtake_itself(module):
    """A tick slower than the period must not overlap the next, or the next finds the lock held and resets the count."""
    node = module.StateManager()
    (timer,) = node.timers
    assert timer.callback == node._auto_recover_tick
    assert isinstance(timer.group, MutuallyExclusiveGroup), "ticks in a reentrant group could overlap"
    assert timer.group is not node.cbg, "and its own group: the services stay reentrant"
