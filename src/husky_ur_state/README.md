# husky_ur_state

Brings an **already connected** UR5 (CB3) on the `a200` to **ready**, restores ready after a safety violation, powers
it off, and switches its command controllers per use case.

**Ready** is the one condition every decision here checks (`readiness.is_ready`): robot mode `RUNNING`, safety mode
`NORMAL` or `REDUCED`, ExternalControl running. The node **does not move the arm** and sends no trajectories.

| Name | What it is |
|---|---|
| `husky_ur_state` | this ROS package |
| `state_manager` | its executable and Python module, class `StateManager` |
| `ur_state_manager` | the ROS node, in the manipulators namespace |
| `ur_controller_mode_manager/` | the namespace of the controller mode services, served by `ur_state_manager` |
| `controller_modes` | the module that switches the command controllers (`ControllerModes`) |
| `arm_state` | the module that reads robot mode, safety mode and ExternalControl (`ArmStateReader`) |
| `ur_robot_state_helper` | the `ur_robot_driver` node whose `SetMode` action changes the robot mode |
| `controller_manager` | the arm's ros2_control node, which runs every controller |

The words for the arm's states, each with one meaning:

| Word | Meaning |
|---|---|
| robot mode | the UR's `RobotMode` (`POWER_OFF`, `IDLE`, `RUNNING`, …), changed through `SetMode` |
| safety mode | the UR's `SafetyMode` (`NORMAL`, `PROTECTIVE_STOP`, `FAULT`, …) |
| controller mode | the one command controller selected for a use case (`trajectory`, `freedrive`, …) |
| ready | see above |
| prepare | make the arm ready; on a ready arm only confirm the trajectory controller mode |
| recover | make the arm ready again with a fresh program start, after a safety violation |
| bring-up | the sequence prepare and recover share: release, `SetMode` to `RUNNING`, verify ready |
| power off | `SetMode` to `POWER_OFF`, after a release |
| release | deactivate every active command controller |
| unresolved | a `SetMode` or controller switch without an answer yet (`UNKNOWN`) or for good (`LOST`) |

## Features

- **One node for the arm's transitions and its controller modes**, under one lock: no controller switch runs beside a
  `SetMode` (see "Completion guarantees").
- **`SetMode` by the official `robot_state_helper`**: it handles `power_on` → `brake_release` → `RUNNING`,
  `unlock_protective_stop`, `restart_safety` on `VIOLATION`/`FAULT`, and ExternalControl (headless:
  `resend_robot_program`, otherwise `play`). This package's launch starts it with the node.
- **Verification after every `SetMode`**: the helper reports success at `RUNNING`, before a protective stop of the
  CB3's brake release can fall; the bring-up checks ready itself and retries what a retry can heal.
- **Late power-on needs no operator** (`auto_recover`, off by default): a watcher detects "powered, but
  ExternalControl off" and calls `recover`, which forces a *fresh* ExternalControl start so the driver syncs
  `Command=actual` — no position jump, no protective stop.
- **CB3-aware**: a protective stop is only cleared after the 5 s the CB3 insists on.
- **Powering stays an operator decision**: `POWER_OFF`, `BOOTING` and `BACKDRIVE` are left untouched.

## Tech Stack

ROS 2 Jazzy, `rclpy`, `ur_dashboard_msgs`, `ur_robot_driver`
(`robot_state_helper`), `controller_manager_msgs`. UR5 CB3, PolyScope 3.15.8.

### Provided Services (all `std_srvs/Trigger`)

Each service translates into a `SetMode` goal to the `robot_state_helper`:

| Service | Delegates to `SetMode` | Effect |
|---|---|---|
| `~/prepare` | `{RUNNING, play_program}` | Make the arm ready. **Idempotent:** on a ready arm it only confirms the trajectory controller mode, **without** `robot_state_helper`. Otherwise a bring-up; `robot_state_helper` skips completed steps on its own. A retry runs with `stop_program`, a clean restart. |
| `~/recover` | `[pstop-wait] {RUNNING, stop_program, play_program}` | Make the arm ready again after a safety violation: stop the program, restore `RUNNING`, restart (UR recommendation after a stop). |
| `~/power_off` | `{POWER_OFF, stop_program}` | Power the arm off, after a release. |

Full service name = node name prefixed, e.g. `/a200_0553/manipulators/ur_state_manager/prepare`.

### Completion guarantees

By default, prepare and recover require the trajectory controller mode confirmed. A failed controller
check returns a failed Trigger without repeating the bring-up. `ur_state_manager` holds the arm transitions and the
controller modes in one node, under one lock and with one record of what is left unresolved; three invariants follow:

1. **One at a time.** Every arm transition and every controller switch runs alone: a mode switch or release asked for
   during a prepare, recover or power-off is refused, as is a second transition.
2. **Nothing after an unresolved one.** A `SetMode` or controller switch that timed out (`UNKNOWN`) refuses every later
   call, of either kind, until a later call sees its answer. A `SetMode` stage or switch whose call ended in an
   exception (`LOST`) has no answer, and keeps refusing.
3. **A release before every SetMode.** A bring-up needs it confirmed. A power-off goes ahead after a definitive release
   failure (`switch_controller` refused, or never reached, with nothing left pending), never after an unresolved one.

Outside the model are clients that call the `controller_manager` directly (a spawner, rqt).
Program observations expire after one second of local receipt time. Older samples need
a dashboard refresh, which assumes the headless ExternalControl deployment.

A timeout leaves the remote outcome unknown. The node retains the pending request in memory
and rejects further transitions and switches (including power-off) until a subsequent call can confirm
completion. If no terminal reply arrives, or the call ends in an exception instead, operator reconciliation is
required: check the controllers and the arm, then restart the node. Restarting a node loses
this local tracking. A Trigger timeout does not cancel a remote action.

### Auto-recovery on late arm power-on (`auto_recover`, default off)

If the UR is powered **only after boot**, ExternalControl does not start up: teach pendant
shows "Paused", arm without feedback ("lying down" in RViz), gripper unpowered. A watcher
timer detects the state **"powered, but ExternalControl off"** (`robot_mode` ∈
{`POWER_ON`,`IDLE`,`RUNNING`} and `robot_program_running=False`) and automatically calls
`recover`. Deliberately `recover` (not `prepare`): `stop_program=True` forces a **fresh**
ExternalControl start → the driver syncs `Command=actual` → **no position jump/protective
stop**, unlike a mere `prepare`/`play` that resumes the paused state with a stale command.
That restores the arm's motion link; the **gripper** is not part of it — the RG6 hangs off
the OnRobot URCap, and no ROS service can power its tool connector (see
[`tools`](../../../tools/README.md)). Only powered states are touched;
`POWER_OFF`/`BOOTING`/`BACKDRIVE` are left untouched. The watcher requires explicit opt-in. It observes and recovers
under the node's one lock, so a power-off cannot end between its observation and its recover.

> **CB3 special case:** `robot_state_helper` clears a protective stop *immediately*, but the
> CB3 refuses this < 5 s after it was triggered. Therefore every bring-up reads
> `dashboard_client/get_safety_mode` first and, on `PROTECTIVE_STOP`, waits
> (`protective_stop_wait`, default 6 s) **before** sending the goal.

### Controller modes (`controller_modes`)

`ur_state_manager` also **switches the arm controllers at runtime**. Idea: ONE
`controller_manager` hosts all controllers; the mutually exclusive **command controllers**
are usually **inactive** and get activated via `switch_controller`. The base set (spawned by
Clearpath: `joint_state_broadcaster`, `arm_0_joint_trajectory_controller`,
`io_and_status_controller`) stays untouched.

`arm_controllers.launch.py` loads the extra controllers `--inactive` (from
`config/extra_controllers.yaml`); `husky_ur_state.launch.py` includes it:

```bash
ros2 launch husky_ur_state arm_controllers.launch.py namespace:=a200_0553
```

Controller modes (default; the `controller_mode_names`/`controller_mode_controllers` parameters override them, one
controller per controller mode) — one `std_srvs/Trigger` service each, under `ur_controller_mode_manager/` (the
`controller_modes_ns` parameter) in the manipulators namespace, the path every client calls:

| Service | activates | Purpose |
|---|---|---|
| `mode/trajectory` | `arm_0_joint_trajectory_controller` | MoveIt/trajectories (default) |
| `mode/freedrive` | `freedrive_mode_controller` | hand-guiding / trajectory recording |
| `mode/forward_position` | `forward_position_controller` | direct position streams |
| `mode/forward_velocity` | `forward_velocity_controller` | direct velocity streams |
| `mode/passthrough` | `passthrough_trajectory_controller` | trajectory streaming |
| `release` | – | deactivate all command controllers (arm free) |
| `active` | – | report the active command controller (answers during a transition too) |

A switch activates the target controller and **deactivates** the other command controllers
that are currently active (via `switch_controller`, `STRICT`).
Additionally the launch loads the broadcasters `force_torque_sensor_broadcaster`,
`tcp_pose_broadcaster`, `speed_scaling_state_broadcaster` **active** (they do not collide).
The controller parameters in `config/extra_controllers.yaml` are taken 1:1 from
`ur_robot_driver/config/ur_controllers.yaml` (tf_prefix `arm_0_`).

```bash
# e.g. to record a trajectory in FreeDrive
ros2 service call /a200_0553/manipulators/ur_controller_mode_manager/mode/freedrive std_srvs/srv/Trigger
# ... record ... then back:
ros2 service call /a200_0553/manipulators/ur_controller_mode_manager/mode/trajectory std_srvs/srv/Trigger
```

### Recovery logic (`~/recover`)

The complete safety handling now lives in `robot_state_helper` (called from
`recover` via a `SetMode{RUNNING, stop_program, play_program}` goal):

| `safety_mode` | Handling by `robot_state_helper` |
|---|---|
| `NORMAL` / `REDUCED` | No violation → straight to robot mode `RUNNING`. |
| `PROTECTIVE_STOP` | `unlock_protective_stop` (`ur_state_manager` waits ≥ 6 s beforehand, see above). |
| `SAFEGUARD_STOP` | Cleared by a physical reset; the transition waits for that. |
| `VIOLATION` / `FAULT` | `restart_safety` (arm powers off), then boot up to `RUNNING`. |
| `*_EMERGENCY_STOP` | Not clearable via software → error in the result, physically unlock the E-stop. |

### Prerequisites

- The `ur_robot_driver` is running and connected to the UR5.
- The `io_and_status_controller` is loaded/active — needed by the `robot_state_helper`, not by the gripper: the RG6 is
  commanded over XML-RPC, not over a tool digital output (see [`tools`](../../../tools/README.md)).
  The `robot_state_helper` subscribes to `robot_mode`/`safety_mode`/`robot_program_running`
  from it and calls `resend_robot_program`.
- **The `robot_state_helper` node is running.** Clearpath does **not** start it; this launch
  therefore starts it itself (node name `ur_robot_state_helper` in the manipulators namespace).
  It opens its **own** primary-interface connection to `robot_ip:30001` for
  `power_on`/`brake_release`/`unlock_protective_stop`. Check with
  `ros2 action list | grep set_mode` or `ros2 pkg executables ur_robot_driver | grep robot_state_helper`.
- **The `dashboard_client` node is running.** Clearpath does **not** start it in the headless
  setup – `robot_state_helper` needs `restart_safety`/`play` (CB3) from it, `ur_state_manager`
  `get_robot_mode`, `get_safety_mode` and `program_running`. This launch therefore starts it by default
  (`start_dashboard_client:=true`). Alternatively manually:

  ```bash
  ros2 run ur_robot_driver dashboard_client --ros-args \
    -r __ns:=/a200_0553/manipulators \
    -p robot_ip:=192.168.131.40
  ```

  Check with `ros2 service list | grep dashboard`.

  > On the a200 the `husky/setup` installer optionally starts the `dashboard_client`
  > as its own boot service (`clearpath-custom-ur-dashboard.service`). If it is already running through that,
  > start this launch with `start_dashboard_client:=false` so that two dashboard clients do
  > not connect to port 29999 at the same time.
- `headless_mode: true` (Clearpath default on the a200) → `robot_state_helper` sends
  ExternalControl via `io_and_status_controller/resend_robot_program`. With
  `headless_mode: false` it uses the dashboard `play` instead.

### Parameters

### `ur_state_manager`

Every name is relative: the node runs in the manipulators namespace.

| Parameter | Default | Meaning |
|---|---|---|
| `set_mode_action` | `ur_robot_state_helper/set_mode` | The `robot_state_helper`'s `SetMode` action. |
| `dashboard_ns` | `dashboard_client` | For robot mode, safety mode and `program_running` (`ArmStateReader`). |
| `io_status_ns` | `io_and_status_controller` | For `robot_program_running` and the topics `SetMode` is primed on. |
| `controller_manager` | `controller_manager` | The arm's controller_manager. |
| `controller_mode_names` / `controller_mode_controllers` | `trajectory`, `freedrive`, … | The controller modes and their controllers, as parallel arrays, each name and controller once. |
| `controller_modes_ns` | `ur_controller_mode_manager` | Where the controller mode services live. |
| `trajectory_controller_mode` | `trajectory` | The controller mode prepare and recover confirm at the end. |
| `ensure_trajectory_controller_mode` | `true` | `false` → prepare and recover do not activate `trajectory_controller_mode` at the end. With `release_before_power_cycle` a bring-up still releases first, so no command controller is active after it; without, the one active before stays. |
| `release_before_power_cycle` | `true` | Release the command controllers before every `SetMode`; `false` → no release. |
| `service_timeout` | `10.0` | Wait for a service or an action server, and for a service answer (s). |
| `action_timeout` | `120.0` | Wait for the `SetMode` result (s). |
| `protective_stop_wait` | `6.0` | Wait before the `SetMode` goal on `PROTECTIVE_STOP` (CB3 ≥ 5 s). |
| `verify_ready_timeout` | `20.0` | How long a bring-up polls for ready after `SetMode` (s). |
| `bringup_attempts` | `3` | Bring-up attempts in all; only a retryable verdict repeats one. |
| `auto_recover` | `false` | Watcher that runs `recover` after a late power-on (see above). |
| `auto_recover_period` | `5.0` | Check interval of the watcher (s). |
| `auto_recover_settle` | `2` | This many consistent "must recover" observations before acting (debounces boot/`prepare` transitions). |

### `ur_robot_state_helper` (from `ur_robot_driver`, started by the launch)

| Parameter | Default (launch) | Meaning |
|---|---|---|
| `robot_ip` | required | UR control box (primary interface port 30001), `robot.yaml`'s `manipulators.arms[0].robot_ip`. |
| `headless_mode` | `true` | `true` → ExternalControl via `resend_robot_program`, otherwise `play`. |

## Installation

On the robot the [installer](../../setup/README.md) builds it in the husky clone and installs the boot service. By
hand:

```bash
cd ~/husky
colcon build --packages-select husky_ur_state
source install/setup.bash
```

`ur_dashboard_msgs` comes with the `ur_robot_driver` stack (present on the a200-0553).

> On the a200 the `husky/setup` installer optionally does this automatically:
> it builds this package and installs `clearpath-custom-ur-state-manager.service` (starts the
> manager at boot with `robot.yaml`'s `robot_ip`, `start_dashboard_client:=false`, since the `dashboard_client`
> runs via `clearpath-custom-ur-dashboard.service`).

## Usage

```bash
# starts dashboard_client + robot_state_helper + ur_state_manager
# headless_mode:=true; robot_ip is robot.yaml's
ros2 launch husky_ur_state husky_ur_state.launch.py namespace:=a200_0553 robot_ip:=192.168.131.40

# if the dashboard_client is already running elsewhere:
ros2 launch husky_ur_state husky_ur_state.launch.py namespace:=a200_0553 robot_ip:=192.168.131.40 \
    start_dashboard_client:=false

# or just the node (requires robot_state_helper to be running already):
ros2 run husky_ur_state state_manager --ros-args -r __ns:=/a200_0553/manipulators
```

### Using

```bash
# make the arm ready (power on + release brakes + ExternalControl)
ros2 service call /a200_0553/manipulators/ur_state_manager/prepare std_srvs/srv/Trigger

# make it ready again after a collision / protective stop, or regardless of state
ros2 service call /a200_0553/manipulators/ur_state_manager/recover std_srvs/srv/Trigger

# power it off
ros2 service call /a200_0553/manipulators/ur_state_manager/power_off std_srvs/srv/Trigger
```

Each response returns `success` (bool) and `message` (string) with a plain-text status.
Only **one** operation runs at a time (parallel calls are rejected with
`success=false`).

### Note on integration via `robot.yaml`

For the workspace to be found, it must be listed under
`system.ros2.workspaces` in the `robot.yaml`. The node can then be started via `platform.extras.launch`.

## Running Tests

The suite covers the decisions that would otherwise only be reachable on the real arm — emergency stop, protective
stop, safety violation, an arm powered on with ExternalControl paused, which controller has to go off before the next
one comes on — and drives the node's real service callbacks with stand-in ROS clients through every order its three
invariants guard. `readiness.py`, `switching.py` and `transitions.py` import no ROS at all; the rest loads with
stand-in modules, so the tests run on any machine:

```bash
uv run pytest tests/ur_state          # from the husky root
```

The package is no `uv` member and has no `pyproject.toml`; `tests/ur_state/conftest.py` puts its source on the path.
`colcon test --packages-select husky_ur_state` runs nothing: the package declares no ament linters, as the workspace
lints with ruff.

## Related

- [husky/setup](../../setup/README.md) — the installer that
  ships this as `clearpath-custom-ur-state-manager`
- [clair-motion-server](../../../robot/motion-server/README.md) — translates `/motion/arm_cmd`
  into these services

## Versioning

[Semantic Versioning](https://semver.org/); see [CHANGELOG.md](CHANGELOG.md).

## License

See workspace root.
