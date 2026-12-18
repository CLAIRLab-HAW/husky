"""What config/nav2_params.yaml's costmaps are set for: the lidar whose frustum clears them.  ROS-free.

navigation.launch.py refuses any other lidar before Nav2 starts: shared topics and frames would connect it, but the
costmaps would clear with a frustum it does not have.
"""

from __future__ import annotations

import os
from pathlib import Path

#: The lidar model whose frustum (the full turn, its blind zone) nav2_params.yaml clears with; another needs its own
#: first (R88).
CLEARING_LIDAR = "rs16"
#: Where robot.yaml lies: the env the container sets, the robot's own path, the container's default.
ROBOT_YAML_PATHS = (os.environ.get("CLEARPATH_ROBOT_YAML", ""), "/etc/clearpath/robot.yaml", "/clearpath/robot.yaml")


def robot_lidar(paths=ROBOT_YAML_PATHS) -> str | None:
    """The lidar model the first robot.yaml found among ``paths`` names; ``None`` when there is none."""
    from husky_lidar import models

    for path in paths:
        if path and Path(path).is_file():
            return models.robot_model(path).name
    return None


def check_lidar(name: str) -> None:
    """:raises ValueError: when the costmaps are not set for the lidar ``name``."""
    if name != CLEARING_LIDAR:
        raise ValueError(
            f"nav2_params.yaml clears with the {CLEARING_LIDAR}'s frustum, not the {name}'s; give it one first (R88)"
        )
