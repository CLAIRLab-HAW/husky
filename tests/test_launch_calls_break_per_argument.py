"""A launch file's actions take one argument per line.

``ruff format`` puts a call on one line whenever it fits in 120 characters, and only a trailing comma (the magic
trailing comma) keeps it split; ruff has no rule that asks for that comma by name.  This test does: every call of a
launch action (``LaunchDescription``, ``DeclareLaunchArgument``, ``Node``, ...) with more than one argument, and every
list of more than one element handed to one, ends in a comma.
"""

import ast
from pathlib import Path

import pytest

LAUNCH_FILES = sorted((Path(__file__).resolve().parents[1] / "src").glob("*/launch/*.launch.py"))
#: The modules whose names build a launch description; substitutions, conditions and parameter values are expressions
#: inside an argument and may stay on one line.
ACTION_MODULES = ("launch", "launch.actions", "launch_ros.actions", "launch_ros.descriptions")


def _actions(tree: ast.Module) -> set[str]:
    return {
        alias.asname or alias.name
        for node in ast.walk(tree)
        if isinstance(node, ast.ImportFrom) and node.module in ACTION_MODULES
        for alias in node.names
    }


def _offset(lines: list[str], lineno: int, col: int) -> int:
    """The character offset of ast's (line, UTF-8 byte column) in the joined source."""
    before = sum(len(line) for line in lines[: lineno - 1])
    return before + len(lines[lineno - 1].encode()[:col].decode())


def _has_trailing_comma(source: str, lines: list[str], last: ast.AST, end: ast.AST) -> bool:
    start = _offset(lines, last.end_lineno, last.end_col_offset)
    tail = source[start : _offset(lines, end.end_lineno, end.end_col_offset)]
    return "".join(line.split("#", 1)[0] for line in tail.splitlines()).strip().startswith(",")


def unsplit(source: str) -> list[tuple[ast.AST, ast.AST]]:
    """Each (last argument or element, its call or list) that lacks the trailing comma, in source order."""
    tree = ast.parse(source)
    lines = source.splitlines(keepends=True)
    actions = _actions(tree)
    found = []
    for call in ast.walk(tree):
        if not (isinstance(call, ast.Call) and isinstance(call.func, ast.Name) and call.func.id in actions):
            continue
        arguments = sorted([*call.args, *call.keywords], key=lambda a: (a.lineno, a.col_offset))
        if len(arguments) > 1 and not _has_trailing_comma(source, lines, arguments[-1], call):
            found.append((arguments[-1], call))
        for value in (a.value if isinstance(a, ast.keyword) else a for a in arguments):
            if isinstance(value, ast.List) and len(value.elts) > 1:
                if not _has_trailing_comma(source, lines, value.elts[-1], value):
                    found.append((value.elts[-1], value))
    return sorted(found, key=lambda pair: (pair[0].end_lineno, pair[0].end_col_offset))


@pytest.mark.parametrize("path", LAUNCH_FILES, ids=lambda p: f"{p.parents[1].name}/{p.name}")
def test_every_launch_action_breaks_per_argument(path):
    lines = [f"line {last.end_lineno}" for last, _ in unsplit(path.read_text(encoding="utf-8"))]
    assert not lines, f"end these with a comma, so ruff keeps one argument per line: {', '.join(lines)}"


def test_the_check_tells_a_split_call_from_a_packed_one():
    head = "from launch_ros.actions import Node\n"
    assert unsplit(head + 'Node(package="a", executable="b")\n')
    assert not unsplit(head + 'Node(\n    package="a",\n    executable="b",\n)\n')
    assert not unsplit(head + 'Node(package="a")\n')
    assert unsplit(head + 'Node(\n    package="a",\n    remappings=[("x", "y"), ("u", "v")],\n)\n')
