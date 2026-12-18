"""bringup.launch.py's switches and its includes name the same parts, each once.

The includes stay literal calls, one per part, so tests/test_launch_includes_pass_required_arguments.py can read
what each passes; this test keeps ``PARTS`` and their conditions from drifting apart instead.
"""

import ast
from pathlib import Path

BRINGUP = Path(__file__).resolve().parents[1] / "src" / "husky_bringup" / "launch" / "bringup.launch.py"


def test_every_part_switches_exactly_one_include():
    tree = ast.parse(BRINGUP.read_text(encoding="utf-8"))
    parts = next(
        ast.literal_eval(node.value)
        for node in tree.body
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "PARTS" for t in node.targets)
    )
    switches = [
        keyword.value.args[0].args[0].value
        for call in ast.walk(tree)
        if isinstance(call, ast.Call) and getattr(call.func, "id", "") == "IncludeLaunchDescription"
        for keyword in call.keywords
        if keyword.arg == "condition"
    ]
    assert sorted(switches) == sorted(parts), "a part without its include, or an include without its switch"
