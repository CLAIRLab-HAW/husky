# husky_launch

What the husky launch files declare alike, so each states it once: whether their nodes respawn, and after how long.

| What | Is |
|---|---|
| `use_respawn_argument()` | the launch argument `use_respawn`, `true` by default |
| `respawn(delay_s=RESPAWN_DELAY_S)` | a `Node`'s `respawn` and `respawn_delay` keywords |
| `RESPAWN_DELAY_S` | 5 s, the delay the custom systemd units gave the same nodes |

```python
from husky_launch import respawn, use_respawn_argument

LaunchDescription(
    [
        use_respawn_argument(),
        Node(package="husky_lidar", executable="self_filter", **respawn(), output="screen"),
    ]
)
```

On the robot the nodes respawn because Clearpath's clearpath-platform-extras unit restarts nothing. A test or a replay
passes `use_respawn:=false`, so a crash fails it instead of healing.

## Running Tests

`tests/test_launch_respawn.py` at the repository root: every launch file whose nodes respawn does it through this
package and declares `use_respawn`. ROS-free.
