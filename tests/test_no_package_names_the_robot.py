"""No package under ``src/`` names the robot's namespace: robot.yaml's ``system.ros2.namespace`` is its one place.

Every launch file takes it as its required ``namespace`` argument and every node's names are relative to it, so a
second robot, or a renamed one, changes robot.yaml and the installer's ``ROBOT_NS``, not the packages.
"""

from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]
ROBOT_YAML = REPO / "setup" / "config" / "robot.yaml"
#: Prose may show a command with the robot's namespace spelled out; RViz configs cannot take an argument.
EXEMPT_SUFFIXES = (".md", ".rviz", ".pyc")


def test_no_package_states_the_robots_namespace():
    namespace = yaml.safe_load(ROBOT_YAML.read_text(encoding="utf-8"))["system"]["ros2"]["namespace"]
    naming = [
        path.relative_to(REPO)
        for path in sorted((REPO / "src").rglob("*"))
        if path.is_file()
        and "__pycache__" not in path.parts
        and path.suffix not in EXEMPT_SUFFIXES
        and namespace in path.read_text(errors="ignore")
    ]
    assert not naming, f"name the robot's namespace by the launch argument, not as {namespace!r}: {naming}"
