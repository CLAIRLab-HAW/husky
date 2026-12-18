"""What the diagnostics may call OK: missing, unsupported or expired evidence is never a confirmed good state."""

import importlib.util
import sys
import time
from collections import deque
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import pytest
from husky_manipulator_diagnostics.arm import (
    arm_controllers_level,
    arm_joints_level,
    arm_joints_status,
    arm_mode_level,
    command_controllers,
)
from husky_manipulator_diagnostics.gripper import WIDTH_RANGE_M, bridge_measured, gripper_status, parse_bridge_state
from husky_manipulator_diagnostics.verdict import ERROR, OK, STALE, WARN

REPO = Path(__file__).resolve().parents[2]
PACKAGE = REPO / "src" / "husky_manipulator_diagnostics" / "husky_manipulator_diagnostics"
BRIDGE = REPO.parent / "tools" / "src" / "rg6_control" / "scripts" / "rg6_grip_bridge.py"
SWITCHING = REPO / "src" / "husky_ur_state" / "husky_ur_state" / "switching.py"

STROKE_M, DEAD_V, TIMEOUT_S = 0.160, 0.2, 2.0
POWERED_AI2_V, POWERED_AI3_V = 10.0, 1.334
REQUIRED = ["joint_state_broadcaster", "io_and_status_controller"]
COMMAND = command_controllers("arm_0_")


def _bridge(**fields):
    good = {"width_m": 0.045, "busy": False, "grip_detected": True, "status": 0, "safety_failed": False}
    return parse_bridge_state(__import__("json").dumps({**good, **fields}))


def _gripper(state, tool_age=0.05, robot_mode=7):
    return gripper_status(
        state, 0.05, TIMEOUT_S, POWERED_AI2_V, POWERED_AI3_V, 24.0, robot_mode, STROKE_M, DEAD_V, tool_age=tool_age
    )


def test_running_without_a_safety_mode_is_stale_not_ok():
    verdict = arm_mode_level(7, None)
    assert verdict.level == STALE and "no safety_mode" in verdict.message


def test_an_unsupported_safety_mode_is_reported_not_taken_for_normal():
    verdict = arm_mode_level(7, 99)
    assert verdict.level == WARN and "UNKNOWN(99)" in verdict.message


def test_a_stop_still_beats_an_unsupported_robot_mode():
    assert arm_mode_level(42, 3).level == ERROR


@pytest.mark.parametrize(
    ("fields", "level"),
    [
        ({"status": -1, "width_m": -0.999, "busy": True, "safety_failed": True}, ERROR),  # the URCap's sentinels
        ({"status": -1, "width_m": -0.999, "busy": True, "safety_failed": False}, WARN),
        ({"status": 0, "safety_failed": True}, ERROR),  # a fault while the width reads fine
        ({"status": 0, "width_m": 0.4}, WARN),  # beyond the stroke
    ],
)
def test_a_reply_is_not_a_measurement(fields, level):
    verdict, values = _gripper(_bridge(**fields))
    assert verdict.level == level, verdict.message
    if not bridge_measured(_bridge(**fields)):
        assert values["width_m"] == values["grip_detected"] == values["busy"] == "unknown"
    assert values["device_status"] == str(fields["status"]), "the raw status stays visible"


def test_a_measurement_without_a_safety_state_is_not_ok():
    state = parse_bridge_state('{"width_m": 0.045, "busy": false, "grip_detected": false, "status": 0}')
    verdict, _ = _gripper(state)
    assert verdict.level == WARN and "safety" in verdict.message


def test_an_empty_bridge_state_is_valid_json_but_no_state():
    verdict, values = _gripper(parse_bridge_state("{}"))
    assert verdict.level == WARN and values["width_m"] == "unknown"


def test_a_switched_off_arm_keeps_the_sentinels_grey():
    verdict, _ = gripper_status(
        _bridge(status=-1, width_m=-0.999, busy=True, safety_failed=True),
        0.05, TIMEOUT_S, 0.0, 0.0, 0.0, 3, STROKE_M, DEAD_V, tool_age=0.05,
    )  # fmt: skip
    assert verdict.inactive


@pytest.mark.parametrize(("tool_age", "valid"), [(0.05, "true"), (TIMEOUT_S + 0.1, "false"), (None, "false")])
def test_an_expired_voltage_sample_is_no_tool_signal(tool_age, valid):
    verdict, values = _gripper(_bridge(), tool_age=tool_age)
    assert values["signal_valid"] == valid
    assert (verdict.level == OK) is (valid == "true")


@pytest.mark.parametrize(
    ("width_m", "status"), [(0.06, 0), (-0.999, -1), (0.06, -1), (0.4, 0), (0.16, 0), (0.0, 0), (0.1601, 0)]
)
def test_measured_agrees_with_the_bridge(width_m, status, monkeypatch):
    if not BRIDGE.is_file():
        pytest.skip("tools is not checked out beside husky/")
    spec = importlib.util.spec_from_file_location("rg6_grip_bridge", BRIDGE)
    bridge = importlib.util.module_from_spec(spec)
    monkeypatch.setitem(sys.modules, spec.name, bridge)  # dataclasses look their module up there
    spec.loader.exec_module(bridge)
    assert WIDTH_RANGE_M == tuple(mm / 1000.0 for mm in bridge.WIDTH_RANGE_MM)
    readable = bridge.Rg6State(width_m, False, False, status, False).readable
    assert bridge_measured({"width_m": width_m, "status": status}) is readable


def _controllers(selected=(), missing=()):
    states = dict.fromkeys(REQUIRED, "active") | dict.fromkeys(COMMAND, "inactive")
    states |= dict.fromkeys(selected, "active")
    return {name: state for name, state in states.items() if name not in missing}


@pytest.mark.parametrize("selected", COMMAND)
def test_every_command_controller_may_be_the_selected_one(selected):
    verdict = arm_controllers_level(_controllers((selected,)), REQUIRED, COMMAND)
    assert verdict.level == OK and f"command: {selected}" in verdict.message


def test_a_deliberate_release_is_no_fault():
    verdict = arm_controllers_level(_controllers(), REQUIRED, COMMAND)
    assert verdict.level == OK and "none (released)" in verdict.message


def test_two_exclusive_command_controllers_active_are_an_error():
    assert arm_controllers_level(_controllers(COMMAND[:2]), REQUIRED, COMMAND).level == ERROR


@pytest.mark.parametrize("missing", [*REQUIRED, *COMMAND])
def test_a_missing_controller_is_an_error(missing):
    verdict = arm_controllers_level(_controllers(missing=(missing,)), REQUIRED, COMMAND)
    assert verdict.level == ERROR and missing in verdict.message


def test_the_command_group_is_the_mode_managers():
    spec = importlib.util.spec_from_file_location("switching", SWITCHING)
    switching = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(switching)
    assert command_controllers("arm_0_") == tuple(switching.DEFAULT_CONTROLLER_MODES.values())


def test_a_partial_joint_stream_is_no_full_arm():
    assert arm_joints_level(1, 0.01, TIMEOUT_S).level == WARN
    assert arm_joints_level(6, 0.01, TIMEOUT_S).level == OK


@pytest.fixture
def node(monkeypatch):
    for name in (
        "rclpy", "rclpy.executors", "rclpy.node", "rclpy.qos", "diagnostic_msgs.msg", "sensor_msgs.msg",
        "std_msgs.msg", "ur_dashboard_msgs.msg", "ur_msgs.msg", "controller_manager_msgs.srv",
    ):  # fmt: skip
        monkeypatch.setitem(sys.modules, name, MagicMock())
    sys.modules["rclpy.node"].Node = object
    spec = importlib.util.spec_from_file_location("husky_manipulator_diagnostics.node", PACKAGE / "node.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    node = object.__new__(module.ManipulatorDiagnostics)
    node.get_logger = Mock()
    node.arm_hardware_id = "UR5"
    node.arm_prefix = "arm_0_"
    node._joints, node._js_stamps = {}, deque(maxlen=64)
    node._cm_client, node._cm_future = Mock(), None
    node._controllers = node._controllers_time = None
    node._robot_mode = 7
    node.controller_poll_s = 5.0
    node.required_controllers, node.command_controllers = REQUIRED, list(COMMAND)
    node._status = lambda name, verdict, hardware_id, values: verdict
    return node


def _reply(selected):
    return SimpleNamespace(controller=[SimpleNamespace(name=n, state=s) for n, s in _controllers((selected,)).items()])


def test_a_hung_poll_is_dropped_and_its_late_reply_ignored(node):
    hung, fresh = Future(), Future()
    node._cm_client.call_async.side_effect = [hung, fresh]
    node._poll_controllers()
    node._poll_controllers()
    node._cm_client.remove_pending_request.assert_called_once_with(hung)
    fresh.set_result(_reply("freedrive_mode_controller"))
    hung.set_result(_reply("arm_0_joint_trajectory_controller"))
    assert node._controllers["freedrive_mode_controller"] == "active"
    assert node._arm_controllers_status().level == OK


def test_an_old_controller_list_expires(node, monkeypatch):
    done = Future()
    node._cm_client.call_async.return_value = done
    node._poll_controllers()
    done.set_result(_reply("arm_0_joint_trajectory_controller"))
    assert node._arm_controllers_status().level == OK
    later = node._controllers_time + 2.0 * node.controller_poll_s + 0.1
    monkeypatch.setattr(time, "monotonic", lambda: later)
    assert node._arm_controllers_status().level == STALE


def test_a_joint_the_stream_stops_carrying_drops_out(node):
    names = [f"arm_0_{j}" for j in ("a", "b")]
    node._on_joint_states(SimpleNamespace(name=names, position=[0.1, 0.2], velocity=[], effort=[]))
    node._on_joint_states(SimpleNamespace(name=names[:1], position=[0.3], velocity=[], effort=[]))
    assert list(node._joints) == ["a"] and node._joints["a"][0] == 0.3


def test_joints_without_a_finite_position_are_no_measurement():
    nan = float("nan")
    verdict, _ = arm_joints_status({f"j{i}": (nan, nan, nan) for i in range(6)}, 0.01, TIMEOUT_S, 125.0, 0.02)
    assert verdict.level == STALE
    verdict, _ = arm_joints_status({f"j{i}": (nan if i else 0.1, 0.0, 0.0) for i in range(6)}, 0.01, TIMEOUT_S, 1, 0.02)
    assert verdict.level == WARN and verdict.message.startswith("1 of 6")


def test_unknown_velocities_are_no_rest():
    nan = float("nan")
    verdict, values = arm_joints_status({f"j{i}": (0.1, nan, 0.0) for i in range(6)}, 0.01, TIMEOUT_S, 125.0, 0.02)
    assert (verdict.level, values["moving"]) == (WARN, "unknown") and verdict.message.endswith("motion unknown")
    fast = {f"j{i}": (0.1, nan if i else 0.5, 0.0) for i in range(6)}
    assert arm_joints_status(fast, 0.01, TIMEOUT_S, 125.0, 0.02)[1]["moving"] == "true", "one fast joint is motion"


def test_a_joint_missing_from_the_stream_is_no_rest():
    verdict, values = arm_joints_status({f"j{i}": (0.1, 0.0, 0.0) for i in range(5)}, 0.01, TIMEOUT_S, 125.0, 0.02)
    assert values["moving"] == "unknown" and verdict.message == "5 of 6 joints, motion unknown"
