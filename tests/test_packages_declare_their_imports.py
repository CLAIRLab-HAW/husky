"""Every module a package's Python imports is declared in its package.xml, so a minimal install of it runs.

Read from the source, not an install: an undeclared import only fails on a machine whose other packages happen not to
pull it in.
"""

import ast
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
#: Imports whose rosdep key differs from the module name.
ROSDEP = {"numpy": "python3-numpy", "yaml": "python3-yaml", "tf2_ros": "tf2_ros_py", "dbus": "python3-dbus",
          "gi": "python3-gi"}  # fmt: skip
#: Optional at runtime: the module catches the ImportError and reports the affected status instead.
OPTIONAL = {"husky_manipulator_diagnostics": {"ur_dashboard_msgs", "ur_msgs", "controller_manager_msgs"}}
PACKAGES = sorted(p.parent for p in SRC.glob("*/package.xml"))


def _imports(package: Path) -> set[str]:
    found = set()
    for path in [*package.glob(f"{package.name}/*.py"), *package.glob("launch/*.py")]:
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if isinstance(node, ast.Import):
                found |= {alias.name.split(".")[0] for alias in node.names}
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                found.add(node.module.split(".")[0])
    return found - set(sys.stdlib_module_names) - {package.name, "__future__"}


@pytest.mark.parametrize("package", PACKAGES, ids=lambda p: p.name)
def test_every_import_is_declared(package):
    manifest = ET.parse(package / "package.xml").getroot()
    declared = {e.text for e in manifest if e.tag in ("depend", "exec_depend")}
    needed = {ROSDEP.get(name, name) for name in _imports(package) - OPTIONAL.get(package.name, set())}
    assert not needed - declared, f"{package.name}/package.xml lacks {sorted(needed - declared)}"
