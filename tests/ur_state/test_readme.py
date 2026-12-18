"""The README's parameter table names every parameter ur_state_manager declares."""

import re
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[2] / "src" / "husky_ur_state"


def test_the_readme_lists_every_parameter_the_node_declares():
    source = (PACKAGE / "husky_ur_state" / "state_manager.py").read_text(encoding="utf-8")
    declared = set(re.findall(r'declare_parameter\(\s*"(\w+)"', source))
    readme = (PACKAGE / "README.md").read_text(encoding="utf-8")
    assert "auto_recover" in declared, "the search finds the declarations"
    assert not sorted(name for name in declared if f"`{name}`" not in readme)
