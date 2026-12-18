"""The UR5 side: robot_mode/safety_mode in plain text, whether the arm is powered or off on purpose, and the
verdicts for its mode, its motion link, its joints and its controllers.  ROS-free."""

import math
from enum import IntEnum  # noqa: TID251 -- ur_dashboard_msgs ints, never serialized; no clair on the robot

from .values import UNKNOWN, age_text, flag
from .verdict import ERROR, OK, STALE, WARN, Verdict, inactive


# The ur_dashboard_msgs/RobotMode and SafetyMode values, duplicated here so the evaluation and its tests run without
# ROS; the node receives only the integers.
class RobotMode(IntEnum):
    NO_CONTROLLER = -1
    DISCONNECTED = 0
    CONFIRM_SAFETY = 1
    BOOTING = 2
    POWER_OFF = 3
    POWER_ON = 4
    IDLE = 5
    BACKDRIVE = 6
    RUNNING = 7
    UPDATING_FIRMWARE = 8


class SafetyMode(IntEnum):
    NORMAL = 1
    REDUCED = 2
    PROTECTIVE_STOP = 3
    RECOVERY = 4
    SAFEGUARD_STOP = 5
    SYSTEM_EMERGENCY_STOP = 6
    ROBOT_EMERGENCY_STOP = 7
    VIOLATION = 8
    FAULT = 9
    VALIDATE_JOINT_ID = 10
    UNDEFINED_SAFETY_MODE = 11


#: Safety states that require intervention ─▶ ERROR.
SAFETY_ERROR = {
    SafetyMode.PROTECTIVE_STOP,
    SafetyMode.SAFEGUARD_STOP,
    SafetyMode.SYSTEM_EMERGENCY_STOP,
    SafetyMode.ROBOT_EMERGENCY_STOP,
    SafetyMode.VIOLATION,
    SafetyMode.FAULT,
}
#: Safety states that restrict operation ─▶ WARN.
SAFETY_WARN = {
    SafetyMode.REDUCED,
    SafetyMode.RECOVERY,
    SafetyMode.VALIDATE_JOINT_ID,
    SafetyMode.UNDEFINED_SAFETY_MODE,
}

#: Every safety_mode value this module can judge; another one is reported, never taken for NORMAL.
SAFETY_KNOWN = frozenset(SafetyMode)

#: An e-stop can NOT be released by software ─▶ its own plain-text message.
SAFETY_ESTOP = {SafetyMode.SYSTEM_EMERGENCY_STOP, SafetyMode.ROBOT_EMERGENCY_STOP}

#: No connection to the control box, confirmation at the teach pendant required, or still booting ─▶ ERROR.
ARM_UNREACHABLE_MODES = {
    RobotMode.NO_CONTROLLER,
    RobotMode.DISCONNECTED,
    RobotMode.CONFIRM_SAFETY,
    RobotMode.BOOTING,
}

#: The UR5's joints: a joint_state stream that carries fewer says nothing about the others.
UR_JOINT_COUNT = 6

#: robot_mode values in which the arm is powered -- and in which the 24 V tool supply of the RG6 CAN therefore be
#: present at all (the gripper hangs off the UR tool connector).  BACKDRIVE (freedrive) counts: motors unpowered, but
#: controller and tool connector supplied.
TOOL_SUPPLY_MODES = {RobotMode.POWER_ON, RobotMode.IDLE, RobotMode.BACKDRIVE, RobotMode.RUNNING}


def tool_supply_possible(robot_mode):
    """Can there be any voltage at the tool connector? ─▶ True/False/None."""
    if robot_mode is None:
        return None
    return robot_mode in TOOL_SUPPLY_MODES


def arm_is_off(robot_mode):
    """Switched off on purpose (POWER_OFF)? ─▶ bool.

    POWER_OFF is an OPERATOR DECISION, not an error.  What follows from it -- no external control, no trustworthy joint
    values, an unpowered gripper -- is reported as "out of service" (grey), not as a warning, just as the manipulators
    watchdog runs no recovery at POWER_OFF.
    """
    return robot_mode == RobotMode.POWER_OFF


def _mode_name(modes, mode):
    """Int ─▶ plain text, unknown values stay readable."""
    if mode is None:
        return "UNKNOWN"
    try:
        return modes(mode).name
    except ValueError:
        return f"UNKNOWN({mode})"


def robot_mode_name(mode):
    return _mode_name(RobotMode, mode)


def safety_mode_name(mode):
    return _mode_name(SafetyMode, mode)


def arm_mode_level(robot_mode, safety_mode):
    """Evaluation of robot_mode/safety_mode ─▶ Verdict.

    Both topics are latched and only published on change -- a ``None`` therefore means "never received"
    (driver/controller absent), not "stale". Hence STALE instead of ERROR: the information is missing, which does not
    necessarily mean the arm is broken.
    """
    if robot_mode is None and safety_mode is None:
        return Verdict(STALE, "no robot_mode/safety_mode received - is the io_and_status_controller running?")

    rm, sm = robot_mode_name(robot_mode), safety_mode_name(safety_mode)

    if safety_mode in SAFETY_ESTOP:
        return Verdict(ERROR, f"emergency stop active ({sm}) - releasable only physically")
    if safety_mode in SAFETY_ERROR:
        return Verdict(ERROR, f"safety stop: {sm} (robot_mode {rm})")
    if robot_mode in ARM_UNREACHABLE_MODES:
        return Verdict(ERROR, f"arm not reachable: {rm}")
    if safety_mode is not None and safety_mode not in SAFETY_KNOWN:
        return Verdict(WARN, f"unsupported safety_mode {sm} (robot_mode {rm})")
    if safety_mode in SAFETY_WARN:
        return Verdict(WARN, f"safety restricted: {sm} (robot_mode {rm})")
    if robot_mode == RobotMode.RUNNING:
        if safety_mode is None:
            return Verdict(STALE, f"{rm}, no safety_mode received")
        return Verdict(OK, f"{rm}, safety {sm}")
    if arm_is_off(robot_mode):
        # Switched off on purpose ─▶ grey, no warning (see arm_is_off).
        return inactive(f"arm switched off ({rm})")
    # POWER_ON / IDLE / BACKDRIVE / UPDATING_FIRMWARE: a transitional or special state in which the arm is not
    # ready to be driven from ROS.
    return Verdict(WARN, f"not ready to drive: {rm} (safety {sm})")


def arm_control_level(program_running, joint_state_age, timeout, arm_off=False):
    """Evaluation of the motion link ─▶ Verdict.

    ``joint_state_age`` is the age of the last joint_states message carrying arm joints (``None`` = never received one).
    That stream is the trustworthy signal: it only flows with an active ros2_control hardware interface, whereas
    ``program_running`` can wrongly stay true.

    With the arm switched off, BOTH are as expected -- turning that into a warning or even an error paints the panel red
    on a deliberately powered down arm.  The watchdog deliberately keeps its hands off at POWER_OFF too.
    """
    if arm_off:
        return inactive("arm switched off - external control stopped as expected")
    if joint_state_age is None:
        return Verdict(
            ERROR,
            "no joint_state stream from the arm - hardware interface "
            "not activated (arm powered up late? "
            "restart clearpath-manipulators)",
        )
    if joint_state_age > timeout:
        return Verdict(ERROR, f"joint_state stream silent for {joint_state_age:.1f}s - motion link dead")
    if program_running is False:
        return Verdict(WARN, "external control not running (arm not commandable from ROS)")
    if program_running is None:
        return Verdict(WARN, "external control status unknown (robot_program_running missing)")
    return Verdict(OK, "external control active, joint_state stream running")


def arm_joints_level(joint_count, joint_state_age, timeout, arm_off=False):
    """Evaluation of the joint values ─▶ Verdict.

    With the arm switched off the POSITIONS stay valid (absolute encoders), but velocity and effort are only noise --
    measured up to 0.05 rad/s with the arm completely at rest.  Hence grey instead of green: the numbers are there, but
    "moving"/"at rest" says nothing.
    """
    if not joint_count or joint_state_age is None or joint_state_age > timeout:
        return Verdict(STALE, "no current joint values")
    if arm_off:
        return inactive(f"arm switched off - {joint_count} joints, values are the last encoder positions")
    if joint_count < UR_JOINT_COUNT:
        return Verdict(WARN, f"{joint_count} of {UR_JOINT_COUNT} joints")
    return Verdict(OK, f"{joint_count} joints")


def command_controllers(arm_prefix):
    """The controller_mode_manager's default exclusive group (husky_ur_state.switching), under ``arm_prefix``."""
    return (
        f"{arm_prefix}joint_trajectory_controller",
        "freedrive_mode_controller",
        "forward_position_controller",
        "forward_velocity_controller",
        "passthrough_trajectory_controller",
    )


def arm_controllers_level(controllers, required, command=(), arm_off=False):
    """Evaluation of list_controllers ─▶ Verdict: controller health, not readiness for a trajectory.

    ``controllers``: ``{name: state}`` or ``None`` (service unreachable). ``required``: the broadcasters, which MUST be
    active.  ``command``: the mutually exclusive command controllers the controller_mode_manager switches; each must be
    loaded, at most one active, and none active is a deliberate release, not a fault.

    Real controller problems stay WARN/ERROR even with the arm switched off (they concern the ROS side, not the power);
    only the good case turns grey, so that the arm tile shows "out of service" as a whole.
    """
    if controllers is None:
        return Verdict(STALE, "controller_manager/list_controllers unreachable")
    if not controllers:
        return Verdict(ERROR, "controller_manager knows no controllers")

    missing = [c for c in (*required, *command) if c not in controllers]
    stopped = [c for c in required if controllers.get(c) not in (None, "active")]
    selected = sorted(c for c in command if controllers.get(c) == "active")
    if missing:
        return Verdict(ERROR, "controllers missing: " + ", ".join(sorted(missing)))
    if stopped:
        return Verdict(ERROR, "controllers not active: " + ", ".join(sorted(stopped)))
    if len(selected) > 1:
        return Verdict(ERROR, "exclusive command controllers active together: " + ", ".join(selected))

    unconfigured = sorted(n for n, s in controllers.items() if s not in ("active", "inactive"))
    if unconfigured:
        return Verdict(WARN, "controllers in unexpected state: " + ", ".join(unconfigured))

    active = sorted(n for n, s in controllers.items() if s == "active")
    summary = f"{len(active)}/{len(controllers)} controllers active"
    if command:
        summary += f", command: {selected[0] if selected else 'none (released)'}"
    if arm_off:
        return inactive(f"{summary} (arm switched off)")
    return Verdict(OK, summary)


def arm_mode_status(robot_mode, safety_mode, robot_ip):
    """The Arm Mode status ─▶ (Verdict, values)."""
    supply = tool_supply_possible(robot_mode)
    return arm_mode_level(robot_mode, safety_mode), {
        "robot_mode": robot_mode_name(robot_mode),
        "robot_mode_id": robot_mode,
        "safety_mode": safety_mode_name(safety_mode),
        "safety_mode_id": safety_mode,
        # Derived for the UI: co-decides the gripper display.
        "tool_supply_possible": flag(supply),
        "robot_ip": robot_ip,
    }


def arm_control_status(program_running, joint_state_age, timeout, rate_hz, arm_off=False):
    """The Arm Control status ─▶ (Verdict, values)."""
    live = joint_state_age is not None and joint_state_age <= timeout
    return arm_control_level(program_running, joint_state_age, timeout, arm_off=arm_off), {
        "external_control": {True: "running", False: "stopped", None: UNKNOWN}[program_running],
        "joint_state_rate_hz": f"{rate_hz:.1f}",
        "joint_state_age_s": age_text(joint_state_age),
        "joint_state_timeout_s": f"{timeout:.1f}",
        "motion_interface": "live" if live else "dead",
    }


def arm_joints_status(joints, joint_state_age, timeout, rate_hz, motion_eps, arm_off=False):
    """The Arm Joints status ─▶ (Verdict, values).

    :param joints: short joint name ─▶ (position, velocity, effort), NaN where the message had none.
    :param motion_eps: the velocity [rad/s] above which a joint counts as moving.
    """
    # A joint without a finite position says nothing about where the arm stands.
    measured = sum(math.isfinite(pos) for pos, _vel, _eff in joints.values())
    verdict = arm_joints_level(measured, joint_state_age, timeout, arm_off=arm_off)
    if verdict.level == STALE:
        return verdict, {"joints": "", "joint_state_age_s": age_text(joint_state_age)}

    values = {"joints": ", ".join(joints)}
    moving = False
    for short, (pos, vel, eff) in joints.items():
        values[f"{short}_rad"] = f"{pos:.4f}"
        values[f"{short}_deg"] = f"{math.degrees(pos):.1f}"
        values[f"{short}_vel_rad_s"] = f"{vel:.4f}"
        if math.isfinite(eff):
            values[f"{short}_effort"] = f"{eff:.2f}"
        if math.isfinite(vel) and abs(vel) > motion_eps:
            moving = True
    # A joint without a velocity, or missing from the stream, could be the one that moves: "at rest" needs all six.
    velocities = [vel for _pos, vel, _eff in joints.values() if math.isfinite(vel)]
    if not moving and len(velocities) < UR_JOINT_COUNT:
        moving = None
    # On an unpowered arm the velocity is pure noise -- the statement about motion would be made up.
    values["moving"] = UNKNOWN if arm_off else flag(moving)
    values["rate_hz"] = f"{rate_hz:.1f}"
    if not arm_off:
        motion = {True: "moving", False: "at rest", None: "motion unknown"}[moving]
        verdict = verdict._replace(message=f"{verdict.message}, {motion}")
        if moving is None and verdict.level == OK:
            verdict = verdict._replace(level=WARN)
    return verdict, values


def arm_controllers_status(controllers, required, command=(), arm_off=False):
    """The Arm Controllers status ─▶ (Verdict, values)."""
    values = {"required": ", ".join(required)}
    if controllers:
        values.update(controllers)
        active = [n for n, s in controllers.items() if s == "active" and n not in required]
        values["active_optional"] = ", ".join(sorted(active)) or "-"
    return arm_controllers_level(controllers, required, command, arm_off=arm_off), values
