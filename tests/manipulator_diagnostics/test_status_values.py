"""The values each status carries next to its verdict: the strings Cockpit and the aggregator read."""

import math

import pytest
from husky_manipulator_diagnostics.arm import (
    RobotMode,
    SafetyMode,
    arm_control_status,
    arm_controllers_status,
    arm_joints_status,
    arm_mode_level,
    arm_mode_status,
)
from husky_manipulator_diagnostics.gripper import gripper_status, parse_bridge_state
from husky_manipulator_diagnostics.verdict import ERROR, OK, STALE, WARN

#: The node's defaults: RG6 stroke [m], dead input threshold [V], motion threshold [rad/s], joint_state timeout [s].
STROKE_M = 0.160
DEAD_V = 0.2
MOTION_EPS = 0.02
TIMEOUT_S = 2.0

#: A bridge state of a gripper holding a part at 103.2 mm.
HOLDING = parse_bridge_state(
    '{"width_m": 0.1032, "busy": false, "grip_detected": true, "status": 0, "safety_failed": false,'
    ' "last_command": "GRIP"}'
)


def test_the_modes_are_the_ur_dashboard_msgs_values():
    assert (RobotMode.NO_CONTROLLER, RobotMode.POWER_OFF, RobotMode.RUNNING) == (-1, 3, 7)
    assert (SafetyMode.NORMAL, SafetyMode.ROBOT_EMERGENCY_STOP, SafetyMode.UNDEFINED_SAFETY_MODE) == (1, 7, 11)


def test_booting_counts_as_unreachable():
    verdict = arm_mode_level(RobotMode.BOOTING, SafetyMode.NORMAL)
    assert verdict.level == ERROR and "not reachable: BOOTING" in verdict.message


def test_the_arm_mode_values_name_the_modes_and_whether_the_arm_is_powered():
    verdict, values = arm_mode_status(7, 1, "192.0.2.1")
    assert verdict.level == OK
    assert values == {
        "robot_mode": "RUNNING",
        "robot_mode_id": 7,
        "safety_mode": "NORMAL",
        "safety_mode_id": 1,
        "tool_supply_possible": "true",
        "robot_ip": "192.0.2.1",
    }
    assert arm_mode_status(None, None, "192.0.2.1")[1]["tool_supply_possible"] == "unknown"


@pytest.mark.parametrize(
    ("running", "age_s", "external_control", "age_text", "motion_interface"),
    [
        (True, 0.01, "running", "0.01", "live"),
        (False, TIMEOUT_S, "stopped", "2.00", "live"),  # exactly at the timeout still counts
        (None, None, "unknown", "never", "dead"),
        (True, 5.0, "running", "5.00", "dead"),
    ],
)
def test_the_arm_control_values_say_whether_the_motion_link_lives(
    running, age_s, external_control, age_text, motion_interface
):
    _, values = arm_control_status(running, age_s, TIMEOUT_S, 125.0)
    assert values == {
        "external_control": external_control,
        "joint_state_rate_hz": "125.0",
        "joint_state_age_s": age_text,
        "joint_state_timeout_s": "2.0",
        "motion_interface": motion_interface,
    }


def test_a_joint_faster_than_the_threshold_makes_the_arm_move():
    joints = {"shoulder_pan_joint": (math.pi / 2, 0.0, 1.5), "elbow_joint": (0.0, -0.05, float("nan"))}
    verdict, values = arm_joints_status(joints, 0.01, TIMEOUT_S, 125.0, MOTION_EPS)
    assert (verdict.level, verdict.message) == (WARN, "2 of 6 joints, moving")
    assert values["joints"] == "shoulder_pan_joint, elbow_joint"
    assert values["shoulder_pan_joint_deg"] == "90.0"
    assert values["shoulder_pan_joint_effort"] == "1.50"
    assert "elbow_joint_effort" not in values, "a NaN effort is left out, not shown"
    assert (values["moving"], values["rate_hz"]) == ("true", "125.0")


def test_a_joint_at_the_threshold_is_at_rest():
    joints = {f"joint_{i}": (0.0, 0.0, 0.0) for i in range(5)} | {"wrist_3_joint": (0.0, MOTION_EPS, 0.0)}
    verdict, values = arm_joints_status(joints, 0.01, TIMEOUT_S, 125.0, MOTION_EPS)
    assert verdict.message == "6 joints, at rest" and values["moving"] == "false"


def test_on_a_switched_off_arm_motion_is_unknown_and_the_message_stays():
    verdict, values = arm_joints_status({"elbow_joint": (0.0, 0.05, 0.0)}, 0.01, TIMEOUT_S, 125.0, MOTION_EPS, True)
    assert verdict.inactive and "moving" not in verdict.message and "at rest" not in verdict.message
    assert values["moving"] == "unknown"


def test_stale_joints_carry_only_their_age():
    verdict, values = arm_joints_status({}, None, TIMEOUT_S, 0.0, MOTION_EPS)
    assert verdict.level == STALE
    assert values == {"joints": "", "joint_state_age_s": "never"}


def test_the_controller_values_list_every_state_and_the_optional_active_ones():
    required = ["joint_state_broadcaster", "arm_0_joint_trajectory_controller"]
    controllers = {
        "joint_state_broadcaster": "active",
        "arm_0_joint_trajectory_controller": "active",
        "zeta_controller": "active",
        "freedrive_mode_controller": "inactive",
    }
    verdict, values = arm_controllers_status(controllers, required)
    assert verdict.level == OK
    assert values["required"] == "joint_state_broadcaster, arm_0_joint_trajectory_controller"
    assert values["freedrive_mode_controller"] == "inactive"
    assert values["active_optional"] == "zeta_controller"
    assert arm_controllers_status(None, required)[1] == {"required": ", ".join(required)}


def test_a_powered_gripper_shows_the_bridge_state_and_the_summary():
    verdict, values = gripper_status(HOLDING, 0.05, TIMEOUT_S, 10.0, 1.334, 24.0, 7, STROKE_M, DEAD_V, tool_age=0.05)
    assert (verdict.level, verdict.message) == (OK, "holding, 103mm (64%)")
    assert values == {
        "width_m": "0.1032",
        "width_mm": "103.2",
        "width_percent": "64",
        "stroke_mm": "160",
        "ai2_v": "10.000",
        "ai3_v": "1.334",
        "signal_valid": "true",
        "dead_input_threshold_v": "0.20",
        "grip_detected": "true",
        "busy": "false",
        "device_status": "0",
        "safety_failed": "false",
        "last_command": "GRIP",
        "tool_output_voltage_v": "24",
        "state_age_s": "0.05",
    }


def test_without_a_tool_signal_the_bridge_state_is_not_trusted():
    verdict, values = gripper_status(HOLDING, 0.05, TIMEOUT_S, 0.056, 0.053, 0.0, 7, STROKE_M, DEAD_V, tool_age=0.05)
    assert verdict.level == WARN and "URCap" in verdict.message
    assert values["width_m"] == values["width_percent"] == "unknown"
    assert values["grip_detected"] == values["busy"] == "unknown"
    assert (values["safety_failed"], values["last_command"]) == ("false", "GRIP"), "device answers still show"


def test_before_the_first_bridge_state_only_the_age_and_ai2_show():
    verdict, values = gripper_status(None, None, TIMEOUT_S, None, None, None, None, STROKE_M, DEAD_V, tool_age=None)
    assert verdict.level == ERROR
    assert values == {"state_age_s": "never", "ai2_v": "unknown"}


def test_a_switched_off_arm_leaves_the_gripper_grey_with_its_values():
    verdict, values = gripper_status(HOLDING, 0.05, TIMEOUT_S, 0.0, 0.0, 0.0, 3, STROKE_M, DEAD_V, tool_age=0.05)
    assert verdict.inactive and verdict.message.startswith("arm switched off")
    assert values["signal_valid"] == "false"
