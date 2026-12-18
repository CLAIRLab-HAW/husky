# husky_manipulator_diagnostics

The a200's UR5 (CB3) and OnRobot RG6 as `diagnostic_msgs` on `/a200_0553/diagnostics`, the topic Clearpath's
`diagnostic_aggregator` reads. Without it the manipulator is missing from `diagnostics_agg` and so from Cockpit: the
generator writes no analyzers for it, the arm's `controller_manager` publishes into the manipulators namespace, and
the driver and the gripper bridge report in their own message types. Why each status is judged the way it is stands
in the module docstrings.

| Module | What it holds |
|---|---|
| `verdict.py` | the levels, `Verdict`, and the `display=inactive` convention for "out of service, not broken" |
| `values.py` | how a value reads: a string, `unknown` where there is nothing to say |
| `arm.py` | `RobotMode`/`SafetyMode`, powered or off, verdict and values of mode, link, joints, controllers |
| `gripper.py` | the bridge's JSON state, the tool-signal check, the gripper's verdict, values and summary |
| `node.py` | the ROS node: subscriptions, `list_controllers` polling, one `DiagnosticArray` at `rate_hz` |

Every status is one ROS-free function returning its verdict and its values; `node.py` only gathers the inputs and
wraps the result in a `DiagnosticStatus`. So the tests cover everything but the subscriptions, on the workstation.

The status names (`manipulator_diagnostics: Arm Mode` and the four others) are what `setup/config/robot.yaml`'s
analyzers and the Cockpit panel match on; the node name `manipulator_diagnostics` is their prefix.

## Build and run

```bash
cd ~/husky && colcon build --packages-select husky_manipulator_diagnostics
python3 -m husky_manipulator_diagnostics.node --ros-args \
    -p manipulator_ns:=/a200_0553/manipulators -p diagnostics_topic:=/a200_0553/diagnostics \
    -p robot_ip:=192.168.131.40
```

`manipulator_ns`, `diagnostics_topic` and `robot_ip` (the UR control box) are required; the node refuses to start
without them. `required_controllers` defaults to the broadcasters, which must be active; `command_controllers` to
`ur_state_manager`'s exclusive group of controller modes, of which at most one is active and none is a deliberate release.

On the robot `clearpath-custom-manipulator-diagnostics.service` starts it (husky/setup's installer, optional step),
hung off `clearpath-manipulators` so it restarts with the arm driver. Operation and checks:
[setup/README.md](../../setup/README.md).

## Statuses

Each status name carries the node name as its prefix, as the analyzer expects it:

| Status | What it judges |
|---|---|
| `manipulator_diagnostics: Arm Mode` | `robot_mode` and `safety_mode`, the latched topics of the `io_and_status_controller` |
| `manipulator_diagnostics: Arm Control` | the health of the motion link: whether the `joint_state_broadcaster`'s stream flows, which it does only with an active ros2_control hardware interface; `robot_program_running` alone stays true while the link is dead |
| `manipulator_diagnostics: Arm Joints` | joint angles and velocities, the rate, moving or not |
| `manipulator_diagnostics: Arm Controllers` | `controller_manager/list_controllers`: which command controller is active, whether one is missing |
| `manipulator_diagnostics: Gripper` | the RG6: width, the AI2/AI3 channels (`ai2_v`, `ai3_v`: width and force), `grip_detected`, busy, tool power, last command |

Missing or expired evidence is never OK: `RUNNING` without a `safety_mode` is STALE and an unsupported one WARN; a
`list_controllers` reply older than two poll periods or a `tool_data` sample older than `gripper_timeout` counts as
absent; an RG6 reply without a measurement (the URCap's sentinels, `Rg6State.readable` in `rg6_grip_bridge`) is WARN
and a `safety_failed` ERROR, while the arm at `POWER_OFF` keeps the gripper grey.

## Running Tests

`tests/manipulator_diagnostics/` at the repository root, ROS-free: every verdict, including the cases measured on
the a200.
