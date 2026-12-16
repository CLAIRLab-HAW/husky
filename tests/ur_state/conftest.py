"""Put ``src/husky_ur_state/`` on ``sys.path`` so the tests can import the package without installing it.

This package is built by colcon (``ament_python``), not by ``uv``: a ``pyproject.toml`` here would make ``uv`` take
the sub-repo for the project root.  So nothing installs ``husky_ur_state`` into the workspace venv, while the root run
collects these files by path (as it does ``deploy/offboard/tests``, likewise not a member).

Only the ROS-free modules import this way: ``state_manager`` and ``controller_mode_manager`` need ``rclpy`` and
``ur_dashboard_msgs``, which neither the workstation venv nor the offboard images carry.  That is why the decisions
worth testing live in ``readiness`` and ``switching``.
"""

from __future__ import annotations

import sys
from pathlib import Path

_SRC = str(Path(__file__).resolve().parents[2] / "src" / "husky_ur_state")
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)
