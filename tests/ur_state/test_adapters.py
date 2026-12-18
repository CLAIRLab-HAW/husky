"""Drive the real service callbacks with stand-in ROS message types and clients."""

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


@pytest.fixture
def adapters(monkeypatch):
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
    sys.modules["rclpy.node"].Node = object

    def load(name):
        spec = importlib.util.spec_from_file_location(f"husky_ur_state.{name}", PACKAGE / f"{name}.py")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    return load("state_manager"), load("controller_mode_manager")


@pytest.fixture
def arm(adapters):
    module, _ = adapters
    node = object.__new__(module.StateManager)
    node._lock = threading.Lock()
    node._goal = PendingGoal({4: True})
    node._controller_request = None
    node.service_timeout = 0
    node.release_before_power_cycle = False
    node.get_logger = Mock()
    return node


def test_idempotent_prepare_requires_trajectory(arm):
    arm._read_state = lambda: ("RUNNING", "NORMAL", True)
    arm.ensure_trajectory_mode = True
    arm.cli_trajectory_mode = Mock(srv_name="trajectory")
    arm.cli_trajectory_mode.wait_for_service.return_value = False
    assert arm.prepare() == (False, "trajectory unavailable")
    arm.ensure_trajectory_mode = False
    assert arm.prepare()[0]


def test_unknown_prepare_does_not_change_mode(arm):
    arm._read_state = lambda: ("RUNNING", "NORMAL", None)
    arm._bringup = Mock()
    assert not arm.prepare()[0]
    arm._bringup.assert_not_called()


def test_expired_program_sample_requires_dashboard(arm):
    arm.cli_program_running = Mock()
    arm._program_sample = (-100, True)
    arm._query = Mock(return_value=None)
    assert arm._effective_program_running() is None
    arm._query.return_value = SimpleNamespace(program_running=False)
    assert arm._effective_program_running() is False
    arm._on_program_running(SimpleNamespace(data=True))
    assert arm._effective_program_running() is True


def test_unresolved_controller_request_blocks_next_call(arm):
    arm._controller_request = Future()
    action = Mock(return_value=(True, "ready"))
    assert not arm._run_locked(action, SimpleNamespace()).success
    action.assert_not_called()
    arm._controller_request.set_result(SimpleNamespace(success=True))
    assert arm._run_locked(action, SimpleNamespace()).success
    action.assert_called_once()


def test_nested_status_query_cannot_replace_snapshot(adapters):
    _, module = adapters
    node = object.__new__(module.ControllerModeManager)
    node.exclusive = ("a", "b")
    node.mode_to_controller = {"first": "a"}
    node.service_timeout = 1
    node.cli_list = Mock()
    node._spin_future = Mock(return_value=True)
    node.cli_list.call_async.return_value.result.side_effect = [
        SimpleNamespace(controller=[SimpleNamespace(name=name, state="active")]) for name in ("a", "b")
    ]
    read = node._snapshot

    def interleaved():
        first = read()
        node._snapshot = read
        assert node._srv_active(None, SimpleNamespace()).message == "b"
        return first

    node._snapshot = interleaved
    assert node.set_mode("first")[0]


def test_switch_requires_confirmed_exclusive_state(adapters):
    _, module = adapters
    node = object.__new__(module.ControllerModeManager)
    node.service_timeout = 1
    node.cli_switch = Mock()
    node._spin_future = Mock(return_value=True)
    node.cli_switch.call_async.return_value.result.return_value.ok = True
    node._snapshot = Mock(return_value=module.ControllerSnapshot(("a", "b"), frozenset({"a", "b"})))
    assert not node._switch(["a"], ["b"], ["a"])[0]


def test_unknown_at_verification_deadline_prevents_retry(arm):
    arm._read_state = lambda: ("RUNNING", "NORMAL", None)
    assert not arm._verify_ready(0).retryable


class LocalTrigger:
    """A Trigger client that calls the service callback in-process and hands back its completed future."""

    def __init__(self, callback):
        self.callback = callback
        self.srv_name = callback.__name__

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        future = Future()
        future.set_result(self.callback(request, SimpleNamespace()))
        return future


@pytest.fixture
def managers(adapters, arm):
    """``arm`` (StateManager) wired to a real ControllerModeManager; one command controller ``a`` is active."""
    _, module = adapters
    modes = object.__new__(module.ControllerModeManager)
    modes._lock = threading.Lock()
    modes._pending_switch = None
    modes.service_timeout = 0
    modes.get_logger = Mock()
    modes._held = False
    modes.cli_switch = Mock()
    modes.mode_to_controller, modes.exclusive = {"trajectory": "a"}, ("a",)
    modes._snapshot = Mock(return_value=module.ControllerSnapshot(("a",), frozenset({"a"})))
    arm.release_before_power_cycle = True
    arm.cli_release = LocalTrigger(modes._srv_release)
    arm.cli_hold = LocalTrigger(modes._srv_hold)
    arm.cli_unhold = LocalTrigger(modes._srv_unhold)
    arm._set_mode = Mock(return_value=Result(Outcome.SUCCESS, "powered off"))
    return arm, modes, module


def _switch_replies(modes, module, future, *, released):
    modes.cli_switch.call_async.return_value = future
    after = () if released else ("a",)
    modes._snapshot.side_effect = [
        module.ControllerSnapshot(("a",), frozenset({"a"})),
        module.ControllerSnapshot(after, frozenset({"a"})),
    ]


def test_power_off_waits_for_a_switch_that_has_not_answered(managers):
    arm, modes, module = managers
    pending = Future()
    _switch_replies(modes, module, pending, released=True)
    assert not arm.power_off()[0], "the switch timed out: its outcome is unknown"
    modes._snapshot.side_effect = None
    assert not arm.power_off()[0], "the same switch, still unresolved"
    arm._set_mode.assert_not_called()

    pending.set_result(SimpleNamespace(ok=True))  # the late reply
    modes._snapshot.return_value = module.ControllerSnapshot((), frozenset({"a"}))
    assert arm.power_off()[0]
    arm._set_mode.assert_called_once()


def test_power_off_proceeds_after_a_definitive_release_failure(managers):
    arm, modes, module = managers
    refused = Future()
    refused.set_result(SimpleNamespace(ok=False))
    _switch_replies(modes, module, refused, released=False)
    assert arm.power_off()[0]
    arm._set_mode.assert_called_once()


def test_power_off_after_a_confirmed_release(managers):
    arm, modes, module = managers
    done = Future()
    done.set_result(SimpleNamespace(ok=True))
    _switch_replies(modes, module, done, released=True)
    assert arm.power_off()[0]
    arm._set_mode.assert_called_once()


def test_power_off_waits_while_the_mode_manager_is_switching(managers):
    arm, modes, _ = managers
    with modes._lock:  # another caller's switch holds the lock
        assert not arm.power_off()[0]
    arm._set_mode.assert_not_called()


def test_a_switch_that_failed_late_does_not_block_the_next_one(managers):
    _, modes, module = managers
    failed = Future()
    failed.set_exception(RuntimeError("service died"))
    modes._pending_switch = failed
    assert not modes._srv_release(None, SimpleNamespace()).success
    modes._snapshot.return_value = module.ControllerSnapshot((), frozenset({"a"}))
    assert modes._srv_release(None, SimpleNamespace()).success


def test_no_switch_starts_between_the_release_and_power_off(managers):
    """The sequence that a status query could not stop: the release succeeds, another caller asks for a switch."""
    arm, modes, module = managers
    done = Future()
    done.set_result(SimpleNamespace(ok=True))
    _switch_replies(modes, module, done, released=True)
    raced = []

    def set_mode(*_args, **_kwargs):
        raced.append(modes._srv_set_mode("trajectory", SimpleNamespace()))
        return Result(Outcome.SUCCESS, "powered off")

    arm._set_mode.side_effect = set_mode
    assert arm.power_off()[0]
    assert not raced[0].success and "held" in raced[0].message
    modes.cli_switch.call_async.assert_called_once()  # the release, and no switch after it


@pytest.fixture
def bringing_up(managers):
    """``managers`` with a bring-up that runs for real: every switch succeeds, the arm verifies ready."""
    arm, modes, module = managers
    modes._switch = Mock(return_value=(True, "ok"))
    arm.bringup_attempts = 1
    arm.verify_ready_timeout = 0
    arm.ensure_trajectory_mode = True
    arm.cli_trajectory_mode = LocalTrigger(lambda request, response: modes._srv_set_mode("trajectory", response))
    arm._wait_if_protective_stop = Mock()
    arm._verify_ready = Mock(return_value=SimpleNamespace(ok=True, detail="ready", retryable=False))
    raced = []

    def set_mode(*_args, **_kwargs):
        raced.append(modes._srv_set_mode("trajectory", SimpleNamespace()))  # another caller, during SetMode
        return Result(Outcome.SUCCESS, "running")

    arm._set_mode.side_effect = set_mode
    return arm, modes, raced


@pytest.mark.parametrize("transition", ["recover", "prepare"])
def test_no_switch_runs_while_prepare_or_recover_brings_the_arm_up(bringing_up, transition):
    arm, modes, raced = bringing_up
    arm._already_ready = Mock(return_value=False)
    assert getattr(arm, transition)()[0]
    assert not raced[0].success and "held" in raced[0].message
    assert modes._srv_set_mode("trajectory", SimpleNamespace()).success, "the hold is lifted once the arm is ready"


def test_prepare_on_a_ready_arm_lifts_the_hold_power_off_left(bringing_up):
    arm, modes, _ = bringing_up
    arm._set_mode.side_effect = None
    assert arm.power_off()[0]
    assert not modes._srv_set_mode("trajectory", SimpleNamespace()).success, "held after power off"
    arm._already_ready = Mock(return_value=True)
    assert arm.prepare()[0]
    assert modes._srv_set_mode("trajectory", SimpleNamespace()).success


def test_an_unresolved_set_mode_keeps_the_hold(bringing_up):
    arm, modes, _ = bringing_up

    def unresolved(*_args, **_kwargs):
        arm._goal.acceptance = Future()
        return Result(Outcome.UNKNOWN, "SetMode acceptance unresolved")

    arm._set_mode.side_effect = unresolved
    assert not arm.recover()[0]
    assert not modes._srv_set_mode("trajectory", SimpleNamespace()).success


def test_a_release_stays_allowed_while_held(bringing_up):
    _, modes, _ = bringing_up
    assert modes._srv_hold(None, SimpleNamespace()).success
    assert modes._srv_release(None, SimpleNamespace()).success
