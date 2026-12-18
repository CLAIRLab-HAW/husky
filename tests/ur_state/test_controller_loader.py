"""controller_loader spawns only what the controller_manager does not hold, and nothing on an unreadable list."""

from pathlib import Path

from husky_ur_state.controller_loader import spawn_plan

LAUNCH = Path(__file__).resolve().parents[2] / "src" / "husky_ur_state" / "launch" / "arm_controllers.launch.py"
ACTIVE = ["force_torque_sensor_broadcaster", "tcp_pose_broadcaster"]
INACTIVE = ["freedrive_mode_controller", "forward_position_controller"]


def test_an_unknown_list_spawns_nothing():
    assert spawn_plan(None, ACTIVE, INACTIVE) is None


def test_an_empty_controller_manager_gets_every_controller():
    plan = spawn_plan(frozenset(), ACTIVE, INACTIVE)
    assert plan == [(n, False) for n in ACTIVE] + [(n, True) for n in INACTIVE]


def test_a_second_run_skips_every_loaded_controller():
    loaded = frozenset({"joint_state_broadcaster", *ACTIVE, *INACTIVE})
    assert spawn_plan(loaded, ACTIVE, INACTIVE) == []


def test_only_the_missing_ones_are_spawned():
    assert spawn_plan(frozenset({ACTIVE[0], INACTIVE[1]}), ACTIVE, INACTIVE) == [
        (ACTIVE[1], False),
        (INACTIVE[0], True),
    ]


def test_the_launch_starts_the_typed_loader():
    launch = LAUNCH.read_text(encoding="utf-8")
    assert 'executable="controller_loader"' in launch and "bash" not in launch
