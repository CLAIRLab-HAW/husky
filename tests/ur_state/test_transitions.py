"""Remote replies can outlive a Trigger call. Exercise both timeout windows without ROS."""

from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from husky_ur_state.futures import wait_for_future
from husky_ur_state.readiness import classify_ready
from husky_ur_state.transitions import Outcome, PendingGoal, Result, bringup


def wait(future, timeout):
    return future.done()


@pytest.mark.parametrize("late_acceptance", [False, True])
def test_timeout_blocks_retries_until_terminal_result(late_acceptance):
    goal = PendingGoal({4: True, 6: False})
    acceptance, completion = Future(), Future()
    handle = SimpleNamespace(accepted=True, get_result_async=Mock(return_value=completion))
    if not late_acceptance:
        acceptance.set_result(handle)
    submit = Mock(return_value=acceptance)
    transition = Mock(side_effect=lambda stop: goal.send(submit, wait, 1, 2))
    assert bringup(3, False, transition, Mock(), Mock()).outcome is not Outcome.SUCCESS
    transition.assert_called_once_with(False)
    if late_acceptance:
        acceptance.set_result(handle)
    assert goal.poll(wait, 0, 0).outcome is Outcome.UNKNOWN
    assert goal.send(submit, wait, 1, 2).outcome is Outcome.UNKNOWN
    submit.assert_called_once()
    completion.set_result(SimpleNamespace(status=4, result=SimpleNamespace(success=True, message="done")))
    assert goal.poll(wait, 0, 0).trigger() == (True, "done")
    handle.get_result_async.assert_called_once()
    assert goal.acceptance is None


@pytest.mark.parametrize("status,expected", [(4, Outcome.SUCCESS), (6, Outcome.FAILED), (0, Outcome.UNKNOWN)])
def test_result_requires_terminal_status(status, expected):
    goal = PendingGoal({4: True, 6: False})
    acceptance, completion = Future(), Future()
    acceptance.set_result(SimpleNamespace(accepted=True, get_result_async=lambda: completion))
    completion.set_result(SimpleNamespace(status=status, result=SimpleNamespace(success=True, message="reply")))
    assert goal.send(lambda: acceptance, wait, 1, 1).outcome is expected
    assert (goal.acceptance is not None) == (expected is Outcome.UNKNOWN)


def test_late_rejection_clears_pending_goal():
    goal = PendingGoal({4: True})
    acceptance = Future()
    assert goal.send(lambda: acceptance, wait, 1, 1).outcome is Outcome.UNKNOWN
    acceptance.set_result(SimpleNamespace(accepted=False))
    assert goal.poll(wait, 0, 0).outcome is Outcome.FAILED
    assert goal.acceptance is None


def test_controller_failure_is_returned_without_another_cycle():
    transition = Mock(return_value=Result(Outcome.SUCCESS, "running"))
    verify = Mock(return_value=classify_ready("RUNNING", "NORMAL", True))
    activate = Mock(return_value=Result(Outcome.FAILED, "inactive"))
    assert bringup(3, False, transition, verify, activate) == Result(Outcome.FAILED, "inactive")
    transition.assert_called_once_with(False)


def test_completed_failure_can_retry():
    transition = Mock(side_effect=[Result(Outcome.FAILED, "rejected"), Result(Outcome.SUCCESS, "ok")])
    verify = Mock(return_value=classify_ready("RUNNING", "NORMAL", True))
    assert bringup(3, False, transition, verify, lambda: Result(Outcome.SUCCESS, "active")).outcome is Outcome.SUCCESS
    assert [call.args for call in transition.call_args_list] == [(False,), (True,)]


def test_terminal_verdict_stops_retries():
    transition = Mock(return_value=Result(Outcome.SUCCESS, "running"))
    verify = Mock(return_value=classify_ready("RUNNING", "ROBOT_EMERGENCY_STOP", False))
    activate = Mock()
    assert bringup(3, True, transition, verify, activate).outcome is Outcome.FAILED
    transition.assert_called_once_with(True)
    activate.assert_not_called()


def test_canceled_goal_is_never_retried():
    goal = PendingGoal({5: False}, canceled_status=5)
    acceptance, completion = Future(), Future()
    acceptance.set_result(SimpleNamespace(accepted=True, get_result_async=lambda: completion))
    completion.set_result(SimpleNamespace(status=5))
    transition = Mock(side_effect=lambda stop: goal.send(lambda: acceptance, wait, 1, 1))
    assert bringup(3, True, transition, Mock(), Mock()) == Result(Outcome.STOPPED, "SetMode canceled")
    transition.assert_called_once_with(True)


def test_waiting_for_a_future_looks_once_at_a_zero_timeout_and_never_longer():
    pending, done = Future(), Future()
    done.set_result(None)
    assert wait_for_future(done, 0) and wait_for_future(done, 5)
    assert not wait_for_future(pending, 0) and not wait_for_future(pending, 0.01)


@pytest.mark.parametrize("outcome", [Outcome.UNKNOWN, Outcome.LOST])
def test_an_open_or_lost_outcome_ends_the_bring_up_at_once(outcome):
    transition = Mock(return_value=Result(outcome, "open"))
    assert bringup(3, False, transition, Mock(), Mock()) == Result(outcome, "open")
    transition.assert_called_once()


@pytest.mark.parametrize("stage", ["acceptance", "result"])
def test_a_set_mode_stage_that_raises_is_lost_and_keeps_blocking(stage):
    goal = PendingGoal({4: True})
    acceptance = Future()
    if stage == "acceptance":
        acceptance.set_exception(RuntimeError("action server died"))
    else:
        completion = Future()
        completion.set_exception(RuntimeError("action server died"))
        acceptance.set_result(SimpleNamespace(accepted=True, get_result_async=lambda: completion))
    assert goal.send(lambda: acceptance, wait, 0, 0).outcome is Outcome.LOST
    assert goal.poll(wait, 0, 0).outcome is Outcome.LOST, "no answer can come any more"
    assert goal.send(Mock(), wait, 0, 0).outcome is Outcome.UNKNOWN, "and no further goal goes out"
