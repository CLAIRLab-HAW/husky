"""Every include of a husky launch file hands it each argument the included file declares without a default.

``IncludeLaunchDescription`` checks an included file's required arguments against its own ``launch_arguments`` only,
not against what the including launch was given: a required ``namespace`` that an include leaves out stops the whole
launch, and with it everything else Clearpath's extras service starts.
"""

import ast
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
LAUNCH_FILES = sorted(SRC.glob("*/launch/*.launch.py"))


def _call_name(node: ast.AST) -> str:
    func = node.func if isinstance(node, ast.Call) else None
    return func.id if isinstance(func, ast.Name) else func.attr if isinstance(func, ast.Attribute) else ""


def _calls(tree: ast.AST, name: str) -> list[ast.Call]:
    return [node for node in ast.walk(tree) if isinstance(node, ast.Call) and _call_name(node) == name]


def required_arguments(path: Path) -> set[str]:
    """The names of the arguments ``path`` declares without a ``default_value``."""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    return {
        call.args[0].value
        for call in _calls(tree, "DeclareLaunchArgument")
        if call.args
        and isinstance(call.args[0], ast.Constant)
        and not any(keyword.arg == "default_value" for keyword in call.keywords)
    }


def _path_constant(name: str, imported_from: str) -> Path:
    """The launch file a ``*_PATH`` constant of a husky package's ``__init__`` names."""
    init = SRC / imported_from / imported_from / "__init__.py"
    for node in ast.parse(init.read_text(encoding="utf-8")).body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
            files = [
                n.value for n in ast.walk(node.value) if isinstance(n, ast.Constant) and str(n.value).endswith(".py")
            ]
            return SRC / imported_from / "launch" / files[0]
    raise AssertionError(f"{name} not found in {init}")


def included(path: Path) -> list[tuple[Path, set[str]]]:
    """Each husky launch file ``path`` includes, with the argument names the include passes."""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    imports = {
        alias.asname or alias.name: node.module
        for node in ast.walk(tree)
        if isinstance(node, ast.ImportFrom) and node.module
        for alias in node.names
    }
    #: Module-level lists of arguments that several includes share.
    constants = {
        target.id: node.value
        for node in tree.body
        if isinstance(node, ast.Assign)
        for target in node.targets
        if isinstance(target, ast.Name)
    }
    found = []
    for call in _calls(tree, "IncludeLaunchDescription"):
        source = call.args[0]
        names = [n.id for n in ast.walk(source) if isinstance(n, ast.Name) and n.id.endswith("_PATH")]
        packages = [c.args[0].value for c in _calls(source, "FindPackageShare") if isinstance(c.args[0], ast.Constant)]
        files = [n.value for n in ast.walk(source) if isinstance(n, ast.Constant) and str(n.value).endswith(".py")]
        if names and imports.get(names[0], "").startswith("husky_"):
            target = _path_constant(names[0], imports[names[0]])
        elif packages and files and packages[0].startswith("husky_"):
            target = SRC / packages[0] / "launch" / files[0]
        else:
            continue
        given: set[str] = set()
        for keyword in call.keywords:
            if keyword.arg == "launch_arguments":
                for name in (n.id for n in ast.walk(keyword.value) if isinstance(n, ast.Name) and n.id in constants):
                    given |= {n.value for n in ast.walk(constants[name]) if isinstance(n, ast.Constant)}
                strings = (n for n in ast.walk(keyword.value) if isinstance(n, ast.Constant))
                given |= {n.value for n in strings if isinstance(n.value, str)}
        found.append((target, given))
    # bringup.launch.py builds its includes from PARTS: switch -> (description, package, launch file, extra arguments).
    if isinstance(constants.get("PARTS"), ast.Dict):
        common = {n.value for n in ast.walk(constants["COMMON"]) if isinstance(n, ast.Constant)}
        for _what, package, launch_file, extra in ast.literal_eval(constants["PARTS"]).values():
            found.append((SRC / package / "launch" / launch_file, common | set(extra)))
    return found


INCLUDES = [(path, target, given) for path in LAUNCH_FILES for target, given in included(path)]


def test_the_includes_are_found():
    """The search has to see the includes it guards, or every case below passes for want of one."""
    assert {target.name for _, target, _ in INCLUDES} >= {"scan.launch.py", "self_filter.launch.py"}


@pytest.mark.parametrize(
    ("path", "target", "given"),
    INCLUDES,
    ids=[f"{p.parents[1].name}/{p.name}->{t.parents[1].name}/{t.name}" for p, t, _ in INCLUDES],
)
def test_an_include_passes_every_required_argument(path, target, given):
    assert target.is_file(), target
    missing = required_arguments(target) - given
    assert not missing, f"{path.name} includes {target.name} without {sorted(missing)}"
