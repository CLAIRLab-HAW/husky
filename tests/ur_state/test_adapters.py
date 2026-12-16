"""Drive the real service callbacks with stand-in ROS message types and clients."""

import importlib.util
import sys
import threading
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest
from husky_ur_state.transitions import PendingGoal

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
