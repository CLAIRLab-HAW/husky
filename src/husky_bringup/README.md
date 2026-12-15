# husky_bringup

Everything husky starts on the robot beside Clearpath's own services, from one launch file: `robot.yaml`'s only
`platform.extras.launch` entry names `launch/bringup.launch.py`, and Clearpath's `clearpath-platform-extras` service
runs it. One entry keeps the generator's quirks in one place: `clearpath_generator_robot` 2.9.3 wants a package per
entry and hands each its arguments as written.

| Switch | Starts |
|---|---|
| `lidar` | `husky_navigation`'s `scan.launch.py`: the lidar's driver and self filter (`husky_lidar`) and the 2D scan |
| `gyro_bias` | `husky_navigation`'s `gyro_bias.launch.py`: the UM7's gyro bias, taken off before the EKF |
| `arm_drive_lock` | `husky_navigation`'s `arm_drive_lock.launch.py`: the base locked while the arm is out of its drive poses |
| `bt_joy` | `husky_bt_joy`'s `bt_joy.launch.py`: the Bluetooth pairing, where the installer wrote its D-Bus policy |
| `octomap_feed` | `husky_octomap_feed`'s `octomap_feed.launch.py`: the wrist D435's depth for move_group's octomap |

Besides the switches it takes `namespace` and `lidar_model` (both required) and `use_respawn` (`true`). It hands
`namespace` and `use_respawn` to every include itself: an included file checks its required arguments against what its
include passes, not against what this launch was given.

## Usage

In `robot.yaml` every value is a quoted string. Clearpath's generator writes a YAML boolean into the launch as a Python
bool, and the whole extras launch stops on it:

```yaml
platform:
  extras:
    launch:
      - package: husky_bringup
        path: launch/bringup.launch.py
        args:
          namespace: a200_0553
          lidar_model: rs16
          octomap_feed: "false"
```

A switch takes effect with the next start of `clearpath-platform-extras`. At runtime the octomap feed has its own
`enabled` parameter (`task robot:octomap:on|off`). By hand, inside a container or on the robot:

```bash
ros2 launch husky_bringup bringup.launch.py namespace:=$CLEARPATH_NS lidar_model:=rs16 bt_joy:=false
```

## Running Tests

At the repository root, ROS-free: `tests/extras/test_extras_urdf.py` holds `robot.yaml` to this one entry, every
switch and string values; `tests/test_launch_includes_pass_required_arguments.py` holds every include to the
arguments its file requires.
