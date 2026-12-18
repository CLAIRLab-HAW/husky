"""The arm's state as every decision reads it: robot mode, safety mode, ExternalControl, and how fresh each is.

The dashboard answers the robot mode and the safety mode on request; the ExternalControl status arrives latched and
only on change on ``robot_program_running``, so a sample older than ``PROGRAM_SAMPLE_MAX_S`` is refreshed through the
dashboard.  Every value is ``None`` when it could not be read: ``readiness`` takes that as "not known", never as a
further robot or safety mode.
"""

import time

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from ur_dashboard_msgs.msg import RobotMode, SafetyMode
from ur_dashboard_msgs.srv import GetRobotMode, GetSafetyMode, IsProgramRunning

from .futures import wait_for_future

#: How long a robot_program_running sample stands for the present [s]: it is published only on change.
PROGRAM_SAMPLE_MAX_S = 1.0

#: Robot mode number ─▶ name, from the .msg constants: the names readiness decides on and the logs show.
ROBOT_MODE_NAMES = {
    RobotMode.NO_CONTROLLER: "NO_CONTROLLER",
    RobotMode.DISCONNECTED: "DISCONNECTED",
    RobotMode.CONFIRM_SAFETY: "CONFIRM_SAFETY",
    RobotMode.BOOTING: "BOOTING",
    RobotMode.POWER_OFF: "POWER_OFF",
    RobotMode.POWER_ON: "POWER_ON",
    RobotMode.IDLE: "IDLE",
    RobotMode.BACKDRIVE: "BACKDRIVE",
    RobotMode.RUNNING: "RUNNING",
    RobotMode.UPDATING_FIRMWARE: "UPDATING_FIRMWARE",
}

#: Safety mode number ─▶ name, likewise.
SAFETY_MODE_NAMES = {
    SafetyMode.NORMAL: "NORMAL",
    SafetyMode.REDUCED: "REDUCED",
    SafetyMode.PROTECTIVE_STOP: "PROTECTIVE_STOP",
    SafetyMode.RECOVERY: "RECOVERY",
    SafetyMode.SAFEGUARD_STOP: "SAFEGUARD_STOP",
    SafetyMode.SYSTEM_EMERGENCY_STOP: "SYSTEM_EMERGENCY_STOP",
    SafetyMode.ROBOT_EMERGENCY_STOP: "ROBOT_EMERGENCY_STOP",
    SafetyMode.VIOLATION: "VIOLATION",
    SafetyMode.FAULT: "FAULT",
    SafetyMode.VALIDATE_JOINT_ID: "VALIDATE_JOINT_ID",
    SafetyMode.UNDEFINED_SAFETY_MODE: "UNDEFINED_SAFETY_MODE",
}


def robot_mode_name(mode):
    """Robot mode number -> name.  ``None`` (nothing readable) passes through as ``None``, not as ``UNKNOWN(None)``.

    These two tables are the only bridge between the ``ur_dashboard_msgs`` integers and the robot and safety mode
    names that ``readiness`` decides on -- which is why they pass a missing reading through untouched instead of
    coining a name for it: "not readable" is a different answer from "a robot mode I do not know", and only the
    second one is a ``UNKNOWN(n)``."""
    return None if mode is None else ROBOT_MODE_NAMES.get(mode, f"UNKNOWN({mode})")


def safety_mode_name(mode):
    """Safety mode number -> name; ``None`` passes through.  See ``robot_mode_name``."""
    return None if mode is None else SAFETY_MODE_NAMES.get(mode, f"UNKNOWN({mode})")


class ArmStateReader:
    """Reads the arm's state for one node: its dashboard clients and its robot_program_running subscription."""

    def __init__(self, node, dashboard_ns, io_status_ns, service_timeout, callback_group):
        self.service_timeout = service_timeout
        self.cli_get_safety_mode = node.create_client(
            GetSafetyMode, f"{dashboard_ns}/get_safety_mode", callback_group=callback_group
        )
        self.cli_get_robot_mode = node.create_client(
            GetRobotMode, f"{dashboard_ns}/get_robot_mode", callback_group=callback_group
        )
        self.cli_program_running = node.create_client(
            IsProgramRunning, f"{dashboard_ns}/program_running", callback_group=callback_group
        )
        # TRANSIENT_LOCAL like the GPIOController's publisher: a VOLATILE late joiner would see nothing until the
        # program changes.
        self._program_sample = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(
            Bool,
            f"{io_status_ns}/robot_program_running",
            self._on_program_running,
            latched,
            callback_group=callback_group,
        )

    def _on_program_running(self, msg):
        self._program_sample = (time.monotonic(), bool(msg.data))

    def forget_program_sample(self):
        """Drop the last sample: a SetMode is about to change the program."""
        self._program_sample = None

    def _query(self, client, request):
        if not client.wait_for_service(timeout_sec=self.service_timeout):
            return None
        future = client.call_async(request)
        if not wait_for_future(future, self.service_timeout):
            return None
        response = future.result()
        return response if response.success else None

    def robot_mode(self):
        """The robot mode number, or ``None``."""
        response = self._query(self.cli_get_robot_mode, GetRobotMode.Request())
        return response.robot_mode.mode if response is not None else None

    def safety_mode(self):
        """The safety mode number, or ``None``."""
        response = self._query(self.cli_get_safety_mode, GetSafetyMode.Request())
        return response.safety_mode.mode if response is not None else None

    def program_running(self):
        """Whether ExternalControl runs: the fresh sample, else the dashboard; ``None`` when neither says."""
        sample = self._program_sample
        if sample is not None and 0 <= time.monotonic() - sample[0] <= PROGRAM_SAMPLE_MAX_S:
            return sample[1]
        response = self._query(self.cli_program_running, IsProgramRunning.Request())
        return bool(response.program_running) if response is not None else None

    def read(self):
        """The triple every decision runs on: robot mode NAME, safety mode NAME, ExternalControl status."""
        return robot_mode_name(self.robot_mode()), safety_mode_name(self.safety_mode()), self.program_running()
