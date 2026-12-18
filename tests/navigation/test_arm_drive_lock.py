"""arm_drive_lock's core: free only with the arm in a drive pose and its joint states fresh; locked otherwise."""

from __future__ import annotations

from pathlib import Path

import pytest

from husky_navigation import arm_drive_lock as adl

ROBOT_YAML = Path(__file__).resolve().parents[2] / "setup" / "config" / "robot.yaml"
POSES = adl.drive_poses_from_robot_yaml(ROBOT_YAML.read_text(encoding="utf-8"))


def _lock_at(pose: dict[str, float], now: float = 10.0, stamp: float = 10.0) -> adl.ArmDriveLock:
    lock = adl.ArmDriveLock(POSES)
    lock.joints(stamp, list(pose), list(pose.values()), now=stamp)
    return lock


def test_both_drive_poses_come_from_robot_yaml_with_the_arms_joint_names():
    assert set(POSES) == set(adl.DRIVE_POSES)
    for pose in POSES.values():
        assert sorted(pose) == sorted(f"arm_0_{j}" for j in adl.UR_JOINTS)


@pytest.mark.parametrize("name", adl.DRIVE_POSES)
def test_in_a_drive_pose_the_base_may_drive(name):
    locked, why = _lock_at(POSES[name]).verdict(10.0)
    assert not locked and name in why


def test_within_the_tolerance_counts_as_in_the_pose():
    pose = dict(POSES["forward"])
    pose["arm_0_wrist_3_joint"] += 0.8 * adl.JOINT_TOLERANCE_RAD
    assert not _lock_at(pose).verdict(10.0)[0]


def test_out_of_the_drive_poses_locks_and_names_the_nearest():
    pose = dict(POSES["forward"])
    pose["arm_0_elbow_joint"] -= 0.4  # the forearm swung out
    locked, why = _lock_at(pose).verdict(10.0)
    assert locked and "forward" in why and "arm_0_elbow_joint" in why


def test_silent_joint_states_lock():
    assert _lock_at(POSES["forward"], stamp=10.0).verdict(10.0 + 2 * adl.JOINT_STALE_S)[0]
    assert adl.ArmDriveLock(POSES).verdict(0.0) == (True, "no fresh joint states of the arm")


def test_joint_states_without_the_arm_lock():
    lock = adl.ArmDriveLock(POSES)
    lock.joints(10.0, ["front_left_wheel_joint"], [1.0], now=10.0)
    assert lock.verdict(10.0)[0]


@pytest.mark.parametrize("pose_name", adl.DRIVE_POSES)
@pytest.mark.parametrize("index", range(len(adl.UR_JOINTS)))
@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf"), None])
def test_invalid_feedback_for_any_arm_joint_locks_even_after_a_valid_pose(pose_name, index, value):
    pose = POSES[pose_name]
    lock = _lock_at(pose)
    names = list(pose)
    lock.joints(10.1, [names[index]], [value], now=10.1)
    assert lock.verdict(10.1)[0]
    lock.joints(10.2, [names[index]], [pose[names[index]]], now=10.2)
    assert not lock.verdict(10.2)[0]


def test_one_fresh_joint_does_not_refresh_the_other_joints():
    pose = POSES["forward"]
    lock = _lock_at(pose)
    joint = next(iter(pose))
    lock.joints(11.0, [joint], [pose[joint]], now=11.0)
    locked, why = lock.verdict(11.0)
    assert locked and "fresh" in why


def test_partial_messages_unlock_only_when_every_joint_is_fresh():
    pose = POSES["packed"]
    lock = adl.ArmDriveLock(POSES)
    for index, (joint, value) in enumerate(pose.items()):
        lock.joints(10.0 + index * 0.01, [joint], [value], now=10.0 + index * 0.01)
        assert lock.verdict(10.05)[0] is (index < len(pose) - 1)


@pytest.mark.parametrize("count", range(len(adl.UR_JOINTS)))
def test_shortened_position_arrays_invalidate_the_named_joints_without_values(count):
    pose = POSES["forward"]
    lock = _lock_at(pose)
    lock.joints(10.1, list(pose), list(pose.values())[:count], now=10.1)
    assert lock.verdict(10.1)[0]


@pytest.mark.parametrize("stamp", [float("nan"), float("inf"), float("-inf")])
def test_nonfinite_feedback_timestamps_cannot_keep_cached_values_valid(stamp):
    pose = POSES["forward"]
    lock = _lock_at(pose)
    lock.joints(stamp, list(pose), list(pose.values()), now=stamp)
    assert lock.verdict(10.1)[0]


def test_a_clock_reset_does_not_make_future_feedback_fresh():
    assert _lock_at(POSES["forward"]).verdict(9.0)[0]


def test_a_missing_drive_pose_refuses_to_start():
    with pytest.raises(KeyError):
        adl.drive_poses_from_robot_yaml(ROBOT_YAML.read_text(encoding="utf-8"), names=("forward", "nowhere"))


def _robot_yaml_with(edit) -> str:
    import yaml

    config = yaml.safe_load(ROBOT_YAML.read_text(encoding="utf-8"))
    edit(config["manipulators"]["arms"][0]["poses"])
    return yaml.safe_dump(config)


@pytest.mark.parametrize("pose_name", adl.DRIVE_POSES)
@pytest.mark.parametrize("index", range(len(adl.UR_JOINTS)))
def test_a_nonfinite_reference_angle_refuses_to_start(pose_name, index):
    def edit(poses):
        next(p for p in poses if p["name"] == pose_name)["joints"][index] = float("nan")

    with pytest.raises(ValueError, match="nonfinite"):
        adl.ArmDriveLock(adl.drive_poses_from_robot_yaml(_robot_yaml_with(edit)))


def test_a_repeated_pose_name_refuses_to_start():
    def edit(poses):
        poses.append(dict(poses[0]))

    with pytest.raises(ValueError, match="more than once"):
        adl.drive_poses_from_robot_yaml(_robot_yaml_with(edit))


def test_a_measurement_delivered_late_locks():
    lock = adl.ArmDriveLock(POSES)
    forward = POSES["forward"]
    lock.joints(10.0, list(forward), list(forward.values()), now=10.0)
    assert lock.verdict(10.0 + adl.JOINT_STALE_S + 0.1)[0]


def test_a_late_measurement_does_not_overwrite_a_newer_one():
    forward = POSES["forward"]
    out = {j: v + 1.0 for j, v in forward.items()}
    lock = adl.ArmDriveLock(POSES)
    lock.joints(5.2, list(out), list(out.values()), now=5.2)
    lock.joints(5.0, list(forward), list(forward.values()), now=5.0)  # measured earlier, delivered later
    assert lock.verdict(5.3)[0]


def test_a_clock_reset_starts_every_joint_over():
    forward = POSES["forward"]
    out = {j: v + 1.0 for j, v in forward.items()}
    lock = adl.ArmDriveLock(POSES)
    lock.joints(100.0, list(out), list(out.values()), now=100.0)
    assert lock.verdict(100.05)[0]  # the node's timer reads the clock every 50 ms
    assert lock.verdict(1.0) == (True, "the clock went back: the joint states start over")
    lock.joints(1.0, list(forward), list(forward.values()), now=1.0)
    assert lock.verdict(1.1) == (False, "arm in forward")


def test_an_invalid_value_keeps_its_stamp_against_a_late_valid_one():
    forward = POSES["forward"]
    out = {j: v + 1.0 for j, v in forward.items()}
    lock = adl.ArmDriveLock(POSES)
    lock.joints(5.2, list(out), list(out.values()), now=5.2)
    lock.joints(5.25, list(forward), [float("nan")] * len(forward), now=5.25)
    lock.joints(5.0, list(forward), list(forward.values()), now=5.0)  # measured before both, delivered last
    assert lock.verdict(5.3)[0]


def test_an_old_message_of_other_joints_does_not_reset_the_arm():
    """platform/joint_states carries the wheels too: an old wheel report is no clock reset."""
    forward = POSES["forward"]
    out = {j: v + 1.0 for j, v in forward.items()}
    lock = adl.ArmDriveLock(POSES)
    lock.joints(5.2, list(out), list(out.values()), now=5.2)
    lock.joints(4.6, ["front_left_wheel_joint"], [0.0], now=4.6)
    lock.joints(5.0, list(forward), list(forward.values()), now=5.0)
    assert lock.verdict(5.3)[0]


def test_an_old_arm_message_does_not_reset_the_arm_either():
    forward = POSES["forward"]
    out = {j: v + 1.0 for j, v in forward.items()}
    lock = adl.ArmDriveLock(POSES)
    lock.joints(5.2, list(out), list(out.values()), now=5.2)
    lock.joints(4.0, list(forward), list(forward.values()), now=4.0)
    lock.joints(5.0, list(forward), list(forward.values()), now=5.0)
    assert lock.verdict(5.3)[0]


def test_a_partial_late_message_keeps_the_newer_joints():
    forward = POSES["forward"]
    names = list(forward)
    lock = adl.ArmDriveLock(POSES)
    lock.joints(5.2, names, [v + 1.0 for v in forward.values()], now=5.2)
    lock.joints(5.3, names[1:], list(forward.values())[1:], now=5.3)
    lock.joints(5.1, names[:1], [forward[names[0]]], now=5.1)  # late: must not put the first joint back in the pose
    assert lock.verdict(5.35)[0]


def test_a_stamp_ahead_of_the_clock_changes_nothing():
    """The reviewed sequence: a drive pose stamped 6.00 s received at 5.23 s, then the arm out of the poses again."""
    forward = POSES["forward"]
    out = {j: v + 1.0 for j, v in forward.items()}
    lock = adl.ArmDriveLock(POSES)
    lock.joints(5.2, list(out), list(out.values()), now=5.21)
    assert lock.verdict(5.21)[0]
    lock.joints(6.0, list(forward), list(forward.values()), now=5.23)  # ahead of the clock: no measurement
    assert lock.verdict(5.23)[0]
    lock.joints(5.95, list(out), list(out.values()), now=5.97)
    assert lock.verdict(5.97)[0]
    assert lock.verdict(6.01)[0], "the odd stamp was never kept, so nothing unlocks once the clock passes it"


@pytest.mark.parametrize("ahead_s", [0.001, 0.04, 0.77])
def test_no_stamp_ahead_of_the_clock_displaces_a_real_measurement(ahead_s):
    """A drive pose stamped ahead of its receipt, then the arm out of the poses: locked before and after that stamp."""
    forward = POSES["forward"]
    out = {j: v + 1.0 for j, v in forward.items()}
    lock = adl.ArmDriveLock(POSES)
    lock.joints(5.2, list(out), list(out.values()), now=5.21)
    lock.joints(5.96 + ahead_s, list(forward), list(forward.values()), now=5.96)
    lock.joints(5.97, list(out), list(out.values()), now=5.98)
    assert lock.verdict(5.98)[1].startswith("arm out of the drive poses")
    # The clock runs on, past the odd stamp, with no new state: still locked, and not by a clock reset.
    later = lock.verdict(max(5.99, 5.96 + ahead_s + 0.01))
    assert later[0] and later[1] != "the clock went back: the joint states start over"


def test_a_stamp_at_its_receipt_is_a_measurement():
    forward = POSES["forward"]
    lock = adl.ArmDriveLock(POSES)
    lock.joints(5.0, list(forward), list(forward.values()), now=5.0)
    assert lock.verdict(5.01) == (False, "arm in forward")
