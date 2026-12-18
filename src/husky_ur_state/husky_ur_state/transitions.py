"""Serialized arm transitions. The caller holds the service lock throughout each operation."""

from dataclasses import dataclass
from enum import Enum, auto


class Outcome(Enum):
    """How an operation ended, as far as this node can tell."""

    #: Done as asked.
    SUCCESS = auto()
    #: Answered with a refusal, or never sent: nothing is left open.
    FAILED = auto()
    #: Not answered yet: a later call may still see the answer.
    UNKNOWN = auto()
    #: Ended without an answer (the call raised): the remote outcome can no longer be learned here.
    LOST = auto()
    #: Not attempted, as a step before it did not succeed.
    STOPPED = auto()


@dataclass(frozen=True)
class Result:
    outcome: Outcome
    detail: str

    def trigger(self) -> tuple[bool, str]:
        return self.outcome is Outcome.SUCCESS, self.detail


class PendingGoal:
    """Retain both stages of an action across local timeouts, including late acceptance."""

    def __init__(self, terminal_statuses, *, canceled_status=None):
        self.canceled_status = canceled_status
        self.terminal_statuses = terminal_statuses
        self.acceptance = None
        self.handle = None
        self.completion = None

    def poll(self, wait, accept_timeout, result_timeout) -> Result:
        if self.acceptance is None:
            return Result(Outcome.SUCCESS, "idle")
        if self.completion is None:
            if not wait(self.acceptance, accept_timeout):
                return Result(Outcome.UNKNOWN, "SetMode acceptance unresolved")
            self.handle = self.acceptance.result()
            if not self.handle.accepted:
                self.acceptance = self.handle = None
                return Result(Outcome.FAILED, "SetMode rejected")
            self.completion = self.handle.get_result_async()
        if not wait(self.completion, result_timeout):
            return Result(Outcome.UNKNOWN, "SetMode result unresolved")
        response = self.completion.result()
        if response.status not in self.terminal_statuses:
            return Result(Outcome.UNKNOWN, f"SetMode status unresolved ({response.status})")
        self.acceptance = self.handle = self.completion = None
        if response.status == self.canceled_status:
            return Result(Outcome.STOPPED, "SetMode canceled")
        ok = self.terminal_statuses[response.status] and response.result.success
        return Result(Outcome.SUCCESS if ok else Outcome.FAILED, response.result.message)

    def send(self, submit, wait, accept_timeout, result_timeout) -> Result:
        if self.acceptance is not None:
            return Result(Outcome.UNKNOWN, "previous SetMode unresolved")
        self.acceptance = submit()
        return self.poll(wait, accept_timeout, result_timeout)


def bringup(attempts, stop_first, transition, verify, activate) -> tuple[bool, str]:
    """Retry completed failures only. A controller failure never restarts the arm."""
    for attempt in range(1, max(1, attempts) + 1):
        result = transition(stop_first or attempt > 1)
        if result.outcome in (Outcome.UNKNOWN, Outcome.LOST, Outcome.STOPPED):
            return result.trigger()
        if result.outcome is Outcome.FAILED:
            detail = result.detail
            continue
        verdict = verify()
        if verdict.ok:
            return activate()
        detail = verdict.detail
        if not verdict.retryable:
            break
    return False, f"arm not ready after {attempt} attempt(s): {detail}"
