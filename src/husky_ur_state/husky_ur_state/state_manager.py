#!/usr/bin/env python3
"""Thin adapter onto the official 'robot_state_helper' (ur_robot_driver).

It keeps the std_srvs/Trigger API (prepare / recover / power_off) and the node name 'ur_state_manager'
for its callers and delegates to the helper's SetMode action, which powers on, releases the brakes, unlocks a protective
stop, restarts safety and (re)starts ExternalControl itself.  An E-stop is only reported, never released by software.

The adapter adds the CB3's wait of >=5 s after a protective stop, verification + retry after every SetMode against the
CB3's brake-release p-stop (``_bringup``), priming the helper's mode topics (``_prime_state_helper``), a controller
release and hold of the controllers around every mode cycle (``_hold``) and a dashboard fallback for the program status.
All names are parameters; the services' SetMode goals are in the package README, section "Provided Services".
"""

import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from ur_dashboard_msgs.action import SetMode
from ur_dashboard_msgs.msg import RobotMode, SafetyMode
from ur_dashboard_msgs.srv import GetRobotMode, GetSafetyMode, IsProgramRunning

from .readiness import classify_ready, describe_state, is_ready, needs_recover
from .transitions import Outcome, PendingGoal, Result, bringup

# Human-readable names for log output (the constants come from the .msg files).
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


def _robot_mode_name(mode):
    """Mode number -> name.  ``None`` (nothing readable) passes through as ``None``, not as ``UNKNOWN(None)``.

    These two tables are the only bridge between the ``ur_dashboard_msgs`` integers and the mode names that
    ``readiness`` decides on -- which is why they pass a missing reading through untouched instead of coining a name
    for it: "not readable" is a different answer from "a mode I do not know", and only the second one is a
    ``UNKNOWN(n)``."""
    return None if mode is None else ROBOT_MODE_NAMES.get(mode, f"UNKNOWN({mode})")


def _safety_mode_name(mode):
    """Safety mode number -> name; ``None`` passes through.  See ``_robot_mode_name``."""
    return None if mode is None else SAFETY_MODE_NAMES.get(mode, f"UNKNOWN({mode})")


class StateManager(Node):
    def __init__(self):
        super().__init__("ur_state_manager")

        # ---- parameters ---------------------------------------------------
        # Every default is relative: this node runs in the manipulators namespace beside the helper, the dashboard
        # client, the io_and_status_controller and the mode manager (husky_ur_state.launch.py).
        self.set_mode_action = self.declare_parameter("set_mode_action", "ur_robot_state_helper/set_mode").value
        # Only needed for the CB3 wait before the (internally immediate) unlock; additionally for the idempotent
        # prepare pre-check (get_robot_mode).
        dashboard_ns = self.declare_parameter("dashboard_ns", "dashboard_client").value.rstrip("/")
        # io_and_status_controller: supplies robot_program_running (is ExternalControl active?) for the idempotent
        # prepare pre-check.
        io_status_ns = self.declare_parameter("io_status_ns", "io_and_status_controller").value.rstrip("/")
        # controller_mode_manager: a successful prepare/recover activates the trajectory mode too.  A power_off makes
        # ros2_control deactivate the controller, and nothing reactivates it: every MoveIt execution would fail
        # without the error pointing at the inactive controller.
        mode_manager_ns = self.declare_parameter("mode_manager_ns", "ur_controller_mode_manager").value.rstrip("/")
        self.trajectory_mode = self.declare_parameter("trajectory_mode", "trajectory").value
        self.ensure_trajectory_mode = bool(self.declare_parameter("ensure_trajectory_mode", True).value)

        self.service_timeout = float(self.declare_parameter("service_timeout", 10.0).value)
        # How long a mode transition (e.g. POWER_OFF ─▶ RUNNING) may take.
        self.action_timeout = float(self.declare_parameter("action_timeout", 120.0).value)
        # The CB3 refuses to release a protective stop < 5 s after it triggered.
        self.protective_stop_wait = float(self.declare_parameter("protective_stop_wait", 6.0).value)
        # After a "successful" SetMode: this is how long it may take until the arm is REALLY ready (RUNNING + safety
        # NORMAL/REDUCED + ExternalControl running). A protective stop/FAULT aborts the wait immediately.
        self.verify_ready_timeout = float(self.declare_parameter("verify_ready_timeout", 20.0).value)
        # Bring-up attempts in total. The CB3 brake-release p-stop (``_bringup``) empirically always heals on the
        # second attempt; 3 leaves room for a FAULT (restart_safety) in between.
        self.bringup_attempts = int(self.declare_parameter("bringup_attempts", 3).value)
        # Deactivate the command controllers (JTC & co.) before every mode cycle.
        self.release_before_power_cycle = bool(self.declare_parameter("release_before_power_cycle", True).value)

        # Clients + servers in one ReentrantCallbackGroup, so that we can await the action synchronously from inside a
        # service callback (the response is processed by another thread of the MultiThreadedExecutor).
        self.cbg = ReentrantCallbackGroup()

        self.cli_set_mode = ActionClient(self, SetMode, self.set_mode_action, callback_group=self.cbg)
        self.cli_get_safety_mode = self.create_client(
            GetSafetyMode, f"{dashboard_ns}/get_safety_mode", callback_group=self.cbg
        )
        self.cli_get_robot_mode = self.create_client(
            GetRobotMode, f"{dashboard_ns}/get_robot_mode", callback_group=self.cbg
        )
        self.cli_program_running = self.create_client(
            IsProgramRunning, f"{dashboard_ns}/program_running", callback_group=self.cbg
        )
        self.cli_trajectory_mode = self.create_client(
            Trigger, f"{mode_manager_ns}/mode/{self.trajectory_mode}", callback_group=self.cbg
        )
        self.cli_hold = self.create_client(Trigger, f"{mode_manager_ns}/hold", callback_group=self.cbg)
        self.cli_unhold = self.create_client(Trigger, f"{mode_manager_ns}/unhold", callback_group=self.cbg)
        self.cli_released = self.create_client(Trigger, f"{mode_manager_ns}/released", callback_group=self.cbg)

        # Priming publishers (``_prime_state_helper``).  Deliberately VOLATILE: nothing may latch that later lands as a
        # stale sample with a late joiner - the GPIOController remains the owner of the topics.
        self.pub_robot_mode = self.create_publisher(RobotMode, f"{io_status_ns}/robot_mode", 1)
        self.pub_safety_mode = self.create_publisher(SafetyMode, f"{io_status_ns}/safety_mode", 1)

        # ExternalControl status for the prepare pre-check and the bring-up verification.  The GPIOController publishes
        # TRANSIENT_LOCAL and only on change, so the subscription is TRANSIENT_LOCAL too; otherwise the value stays None
        # after an adapter restart until the program changes (pre-check and watcher blind).
        self._program_sample = None
        self._goal = PendingGoal(
            {
                GoalStatus.STATUS_SUCCEEDED: True,
                GoalStatus.STATUS_ABORTED: False,
                GoalStatus.STATUS_CANCELED: False,
            },
            canceled_status=GoalStatus.STATUS_CANCELED,
        )
        self._controller_request = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            Bool, f"{io_status_ns}/robot_program_running", self._on_program_running, latched, callback_group=self.cbg
        )

        # ---- Own services -------------------------------------------------
        self._lock = threading.Lock()  # never two processes at the same time
        self.create_service(Trigger, "~/prepare", self._srv_prepare, callback_group=self.cbg)
        self.create_service(Trigger, "~/recover", self._srv_recover, callback_group=self.cbg)
        self.create_service(Trigger, "~/power_off", self._srv_power_off, callback_group=self.cbg)

        # ---- auto-recovery watcher (arm powered up late) -------------------
        # A UR powered after the boot leaves ExternalControl "Paused"; the watcher calls recover, whose stop_program
        # syncs command=actual where a bare play resumes with a stale command and jumps (gripper: URCap, unaffected).
        self.auto_recover = bool(self.declare_parameter("auto_recover", False).value)
        self.auto_recover_period = float(self.declare_parameter("auto_recover_period", 5.0).value)
        # this many consecutive "needs recovery" observations before acting (debounces boot/prepare transitions in
        # which the state matches briefly).
        self.auto_recover_settle = int(self.declare_parameter("auto_recover_settle", 2).value)
        self._needs_recover_count = 0
        if self.auto_recover:
            self.create_timer(self.auto_recover_period, self._auto_recover_tick, callback_group=self.cbg)

        self.get_logger().info(
            f"ur_state_manager (adapter) ready. set_mode_action={self.set_mode_action} "
            f"dashboard_ns={dashboard_ns} auto_recover={self.auto_recover}"
        )

    # ======================================================================
    # low-level helpers
    # ======================================================================
    def _spin_future(self, future, timeout):
        """Wait for a ``*_async`` future on one executor worker."""
        if future.done() or timeout <= 0:
            return future.done()
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        return done.wait(timeout) and future.done()

    def _sleep(self, seconds):
        """Wait on this executor worker."""
        threading.Event().wait(seconds)

    def _on_feedback(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(
            f"SetMode feedback: robot_mode={_robot_mode_name(fb.current_robot_mode)} "
            f"safety_mode={_safety_mode_name(fb.current_safety_mode)}"
        )

    def _on_program_running(self, msg: Bool):
        self._program_sample = (time.monotonic(), bool(msg.data))

    def _get_safety_mode(self):
        response = self._query(self.cli_get_safety_mode, GetSafetyMode.Request())
        return response.safety_mode.mode if response is not None else None

    def _get_robot_mode(self):
        response = self._query(self.cli_get_robot_mode, GetRobotMode.Request())
        return response.robot_mode.mode if response is not None else None

    def _query(self, client, request):
        if not client.wait_for_service(timeout_sec=self.service_timeout):
            return None
        future = client.call_async(request)
        if not self._spin_future(future, self.service_timeout):
            return None
        response = future.result()
        return response if response.success else None

    def _effective_program_running(self):
        """Refresh change-only topic data through the dashboard after a short observation window."""
        sample = self._program_sample
        if sample is not None and 0 <= time.monotonic() - sample[0] <= 1.0:
            return sample[1]
        response = self._query(self.cli_program_running, IsProgramRunning.Request())
        return bool(response.program_running) if response is not None else None

    def _read_state(self):
        """The triple every decision runs on: robot mode NAME, safety mode NAME, ExternalControl status.

        Each element is ``None`` when it could not be read -- the dashboard did not answer, or the latched topic
        never reached this late joiner.  ``readiness`` treats that as "not known", never as a fourth mode."""
        return (
            _robot_mode_name(self._get_robot_mode()),
            _safety_mode_name(self._get_safety_mode()),
            self._effective_program_running(),
        )

    def _already_ready(self):
        """Idempotence check for prepare: is the arm already in service
        (RUNNING + safety NORMAL/REDUCED + ExternalControl active), so that NO
        mode change and hence no robot_state_helper is needed? ─▶ bool."""
        robot_mode, safety, prog = self._read_state()
        if None in (robot_mode, safety, prog):
            return None
        if is_ready(robot_mode, safety, prog):
            self.get_logger().info(
                "prepare: arm already RUNNING + ExternalControl active "
                "─▶ no mode change needed (robot_state_helper not required)."
            )
            return True
        self.get_logger().info(
            f"prepare: not ready straight away ({describe_state(robot_mode, safety, prog)}) "
            "─▶ delegating to robot_state_helper."
        )
        return False

    def _wait_if_protective_stop(self):
        """CB3: wait >=5 s after a protective stop before the robot_state_helper unlocks."""
        safety = self._get_safety_mode()
        if safety == SafetyMode.PROTECTIVE_STOP:
            self.get_logger().info(
                f"protective stop detected ─▶ waiting {self.protective_stop_wait}s "
                "(CB3 requirement) before the unlock ..."
            )
            self._sleep(self.protective_stop_wait)
        elif safety is None:
            self.get_logger().warn(
                "safety_mode not readable (is the dashboard client there?) - continuing "
                "without the CB3 waiting time; call recover again if needed."
            )

    def _prime_state_helper(self):
        """Make the robot_state_helper 'seeing' before every goal.

        The helper subscribes to robot_mode/safety_mode BEST_EFFORT+VOLATILE, while the GPIOController publishes
        TRANSIENT_LOCAL and only on change. So read the current state via the dashboard and publish it ONCE onto those
        topics. Without that, after a restart of this service (without a driver restart) the helper stays blind
        ("Robot mode is unknown") and rejects every goal, because it has missed the latched values and nobody
        republishes."""
        robot_mode = self._get_robot_mode()
        safety = self._get_safety_mode()
        if robot_mode is None and safety is None:
            self.get_logger().warn(
                "priming skipped: the dashboard supplies neither robot_mode nor "
                "safety_mode - the goal may fail on the helper's 'unknown mode' "
                "check."
            )
            return
        if robot_mode is not None:
            self.pub_robot_mode.publish(RobotMode(mode=int(robot_mode)))
        if safety is not None:
            self.pub_safety_mode.publish(SafetyMode(mode=int(safety)))
        # give the helper a moment to process the samples before the goal
        self._sleep(0.3)

    def _set_mode(self, target, stop_program, play_program):
        if not self.cli_set_mode.wait_for_server(timeout_sec=self.service_timeout):
            return Result(Outcome.FAILED, "SetMode server unavailable")
        self._prime_state_helper()

        goal = SetMode.Goal()
        goal.target_robot_mode = target
        goal.stop_program = stop_program
        goal.play_program = play_program
        self.get_logger().info(
            f"SetMode ─▶ target={_robot_mode_name(target)} stop_program={stop_program} play_program={play_program}"
        )

        self._program_sample = None
        return self._goal.send(
            lambda: self.cli_set_mode.send_goal_async(goal, feedback_callback=self._on_feedback),
            self._spin_future,
            self.service_timeout,
            self.action_timeout,
        )

    def _controller_call(self, client):
        if not client.wait_for_service(timeout_sec=self.service_timeout):
            return Result(Outcome.FAILED, f"{client.srv_name} unavailable")
        self._controller_request = client.call_async(Trigger.Request())
        if not self._spin_future(self._controller_request, self.service_timeout):
            return Result(Outcome.UNKNOWN, f"{client.srv_name} unresolved")
        response = self._controller_request.result()
        self._controller_request = None
        return Result(Outcome.SUCCESS if response.success else Outcome.FAILED, response.message)

    def _ensure_trajectory_mode(self):
        if not self.ensure_trajectory_mode:
            return True, "arm ready, trajectory check disabled"
        return self._controller_call(self.cli_trajectory_mode).trigger()

    def _verify_ready(self, timeout):
        """Poll until settled or the verification budget expires."""
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            state = self._read_state()
            verdict = classify_ready(*state)
            if verdict.settled or time.monotonic() >= deadline:
                if None in state:
                    return verdict._replace(retryable=False)
                return verdict
            self._sleep(0.5)

    def _transition(self, stop_program):
        self._wait_if_protective_stop()
        return self._set_mode(RobotMode.RUNNING, stop_program=stop_program, play_program=True)

    def _hold(self):
        """Hold the mode manager's controllers, released, against every other caller; ``None`` when held or not set up.

        The mode manager releases and holds in one locked step, so no controller change can start before the hold.
        """
        if not self.release_before_power_cycle:
            return None
        held = self._controller_call(self.cli_hold)
        return None if held.outcome is Outcome.SUCCESS else (False, f"controllers not held: {held.detail}")

    def _released(self):
        """``None`` when no command controller is active under the hold; a bring-up needs the release confirmed."""
        if not self.release_before_power_cycle:
            return None
        released = self._controller_call(self.cli_released)
        return None if released.outcome is Outcome.SUCCESS else (False, f"controller release failed: {released.detail}")

    def _unhold(self):
        """Lift the hold; ``None`` when lifted or not set up."""
        if not self.release_before_power_cycle:
            return None
        lifted = self._controller_call(self.cli_unhold)
        return None if lifted.outcome is Outcome.SUCCESS else (False, f"controllers not released: {lifted.detail}")

    def _activate(self):
        """The trajectory controller once the arm is ready: the hold comes off just before this switch."""
        return self._unhold() or self._ensure_trajectory_mode()

    def _bringup(self, stop_program_first):
        """Release, SetMode and verification under the hold, so no other caller changes a controller meanwhile.

        A success has lifted the hold in ``_activate``.  A failure lifts it here, unless a SetMode or controller call
        is unresolved: such an outcome blocks every transition, and the hold stays with it.
        """
        refused = self._hold()
        if refused:
            return refused
        ok, detail = self._released() or bringup(
            self.bringup_attempts,
            stop_program_first,
            self._transition,
            lambda: self._verify_ready(self.verify_ready_timeout),
            self._activate,
        )
        if not ok and self._goal.acceptance is None and self._controller_request is None:
            lifted = self._unhold()
            if lifted:
                self.get_logger().warn(lifted[1])
        return ok, detail

    def prepare(self):
        """Confirm the requested controller even when the arm was already running."""
        ready = self._already_ready()
        if ready is None:
            return False, "arm state unknown"
        if ready:
            return self._activate()
        return self._bringup(stop_program_first=False)

    def recover(self):
        """Ready again after a safety violation: stop the program, RUNNING, restart it.

        robot_state_helper handles PROTECTIVE_STOP / VIOLATION / FAULT / E-stop itself; beforehand we only sit out the
        mandatory CB3 waiting time. stop_program=true matches UR's recommendation to start the program ANEW after a
        stop (instead of simply resuming it).
        """
        return self._bringup(stop_program_first=True)

    def power_off(self):
        """Power the arm down safely: the controllers released and held, then SetMode.

        A definitive release failure still powers off; an unresolved one does not.  The hold stays after it (an arm
        switched off takes no controller); the next prepare or recover lifts it.  On a program stop the driver reports
        its command interfaces as unavailable anyway; the release makes that orderly.
        """
        if self.release_before_power_cycle and not self.cli_hold.wait_for_service(timeout_sec=self.service_timeout):
            # No mode manager to ask: as definitive as a failed release, and powering off is the safe direction.
            self.get_logger().warn("mode manager unavailable: powering off without a controller release")
        else:
            refused = self._hold()
            if refused:
                return refused
        return self._set_mode(RobotMode.POWER_OFF, stop_program=True, play_program=False).trigger()

    # ======================================================================
    # auto recovery: brings the arm up after a late power-up with no manual step
    # ======================================================================
    def _needs_recover(self):
        """True when the arm is powered but ExternalControl is NOT running.

        Exactly the state after a late power-up / 'Paused': robot_mode in {POWER_ON, IDLE, RUNNING}, but
        robot_program_running=False. POWER_OFF / DISCONNECTED / BOOTING (arm deliberately off, or still booting) and
        BACKDRIVE (freedrive) are NOT touched. An unknown program status (None, even after the dashboard fallback) ─▶
        do not act (the safe default)."""
        # Read the program status first and short-circuit on it: it is the cheaper of the two, and when it already
        # rules recovery out there is no reason to spend a second dashboard round trip on the robot mode.
        prog = self._effective_program_running()
        if prog is not False:
            return False  # already running, or the status is still unknown
        return needs_recover(_robot_mode_name(self._get_robot_mode()), prog)

    def _auto_recover_tick(self):
        # Is a prepare/recover already running (manual OR automatic)? ─▶ do not butt in.
        if self._lock.locked():
            self._needs_recover_count = 0
            return
        if not self._needs_recover():
            self._needs_recover_count = 0
            return
        self._needs_recover_count += 1
        if self._needs_recover_count < max(1, self.auto_recover_settle):
            return  # debounce: only act after several consistent observations
        self._needs_recover_count = 0
        self.get_logger().warn(
            "auto recovery: arm powered, but ExternalControl is not running "
            "(late power-up / Paused) ─▶ running recover ..."
        )
        resp = Trigger.Response()
        self._run_locked(self.recover, resp)
        self.get_logger().info(f"auto recovery: recover ─▶ success={resp.success} ({resp.message})")

    # ======================================================================
    # service callbacks
    # ======================================================================
    def _run_locked(self, fn, response):
        if not self._lock.acquire(blocking=False):
            response.success = False
            response.message = "a prepare/recover process is already underway"
            return response
        try:
            previous = self._goal.poll(self._spin_future, 0, 0)
            if previous.outcome is Outcome.UNKNOWN:
                response.success, response.message = previous.trigger()
                return response
            if self._controller_request is not None:
                if not self._controller_request.done():
                    response.success, response.message = False, "previous controller request unresolved"
                    return response
                self._controller_request.result()
                self._controller_request = None
            ok, msg = fn()
            response.success = ok
            response.message = msg
        except Exception as exc:  # defensive: never let the service thread die
            self.get_logger().error(f"Exception: {exc}")
            response.success = False
            response.message = f"Exception: {exc}"
        finally:
            self._lock.release()
        return response

    def _srv_prepare(self, _request, response):
        return self._run_locked(self.prepare, response)

    def _srv_recover(self, _request, response):
        return self._run_locked(self.recover, response)

    def _srv_power_off(self, _request, response):
        return self._run_locked(self.power_off, response)


def main() -> None:
    rclpy.init()
    node = StateManager()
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
