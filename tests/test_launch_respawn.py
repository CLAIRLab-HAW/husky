"""Every node that respawns does it through husky_launch, and its launch file declares ``use_respawn``.

A ``respawn=True`` written into a launch file cannot be turned off, so a test or a replay that wants a crash to fail
would watch it heal instead; a delay written there drifts from the one the rest keeps.
"""

import re
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
LAUNCH_FILES = sorted(SRC.glob("*/launch/*.launch.py"))


def _respawning(path: Path) -> bool:
    return "respawn(" in path.read_text(encoding="utf-8")


@pytest.mark.parametrize("path", LAUNCH_FILES, ids=lambda p: f"{p.parents[1].name}/{p.name}")
def test_no_launch_file_spells_respawn_itself(path):
    text = path.read_text(encoding="utf-8")
    assert not re.search(r"\brespawn(_delay)?\s*=", text), "take **respawn() from husky_launch"


@pytest.mark.parametrize(
    "path", [p for p in LAUNCH_FILES if _respawning(p)], ids=lambda p: f"{p.parents[1].name}/{p.name}"
)
def test_a_respawning_launch_declares_use_respawn_and_depends_on_husky_launch(path):
    assert "use_respawn_argument()" in path.read_text(encoding="utf-8")
    package = path.parents[1] / "package.xml"
    assert "<exec_depend>husky_launch</exec_depend>" in package.read_text(encoding="utf-8"), package


def test_the_robot_respawns_by_default():
    """On the robot clearpath-platform-extras restarts nothing: the nodes have to come back by themselves."""
    text = (SRC / "husky_launch" / "husky_launch" / "__init__.py").read_text(encoding="utf-8")
    assert re.search(r'USE_RESPAWN,\s*default_value="true"', text)
