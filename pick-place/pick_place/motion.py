"""Joint motion supervision, independent of ROS2 and hardware command semantics."""

from dataclasses import dataclass
import math
from typing import Mapping, Protocol


@dataclass(frozen=True)
class Feedback:
    names: tuple[str, ...]
    positions: tuple[float, ...]
    received_at: float  # Same monotonic clock as start/poll, not a ROS timestamp.

    def positions_by_name(self) -> dict[str, float]:
        if len(self.names) != len(self.positions) or len(set(self.names)) != len(self.names):
            raise ValueError("Mismatched or duplicate joint names")
        if not all(math.isfinite(value) for value in self.positions):
            raise ValueError("Non-finite joint position")
        return dict(zip(self.names, self.positions))


class JointBackend(Protocol):
    def read_feedback(self) -> Feedback: ...

    def command_joints(self, target: Mapping[str, float]) -> None: ...

    def stop_motion(self) -> bool:
        """True only when stopped is confirmed; accepting a stop is insufficient."""
        ...


@dataclass(frozen=True)
class Outcome:
    state: str
    reason: str = ""
    stop_confirmed: bool | None = None


class JointMotion:
    """Single-threaded start/poll API. Completion means joints reached a target only."""

    def __init__(self, backend: JointBackend, *, limits: Mapping[str, tuple[float, float]],
                 tolerance: float, feedback_timeout: float, settle_time: float):
        if not limits or any(not name or len(bounds) != 2 or
                             not all(math.isfinite(v) for v in bounds) or bounds[0] >= bounds[1]
                             for name, bounds in limits.items()):
            raise ValueError("Explicit finite joint limits are required")
        if any(not math.isfinite(v) or v <= 0
               for v in (tolerance, feedback_timeout, settle_time)):
            raise ValueError("Tolerances and timing must be finite and positive")
        self.backend = backend
        self.limits = dict(limits)
        self.tolerance = tolerance
        self.feedback_timeout = feedback_timeout
        self.settle_time = settle_time
        self.outcome = Outcome("IDLE")
        self.target: dict[str, float] = {}
        self.started_at = self.deadline = self.last_poll = 0.0
        self.last_sample = float("-inf")
        self.settled_since: float | None = None
        self.blocked = False

    def _feedback(self, now: float) -> tuple[Feedback, dict[str, float]]:
        feedback = self.backend.read_feedback()
        if not math.isfinite(feedback.received_at) or not 0 <= now - feedback.received_at <= self.feedback_timeout:
            raise ValueError("STALE_OR_FUTURE_FEEDBACK")
        positions = feedback.positions_by_name()
        if not self.limits.keys() <= positions.keys():
            raise ValueError("MISSING_JOINT_FEEDBACK")
        if any(not low <= positions[name] <= high for name, (low, high) in self.limits.items()):
            raise ValueError("FEEDBACK_OUT_OF_LIMITS")
        return feedback, positions

    def start(self, target: Mapping[str, float], *, now: float, timeout: float) -> Outcome:
        if self.outcome.state == "RUNNING":
            raise RuntimeError("BUSY")
        if self.blocked:
            raise RuntimeError("STOP_UNCONFIRMED: backend recovery is required")
        if not math.isfinite(now) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Invalid time or timeout")
        target = dict(target)
        if target.keys() != self.limits.keys() or any(
            not math.isfinite(value) or not self.limits[name][0] <= value <= self.limits[name][1]
            for name, value in target.items()
        ):
            raise ValueError("INVALID_TARGET")
        # Validate before any command can be issued.
        feedback, _ = self._feedback(now)
        self.target = target
        self.started_at = self.last_poll = now
        self.deadline = now + timeout
        self.last_sample = feedback.received_at
        self.settled_since = None
        self.outcome = Outcome("RUNNING")
        try:
            self.backend.command_joints(dict(target))
        except Exception as exc:
            return self._stop("FAILED", f"DRIVER_ERROR: {exc}")
        return self.outcome

    def _stop(self, state: str, reason: str) -> Outcome:
        try:
            confirmed = self.backend.stop_motion() is True
        except Exception:
            confirmed = False
        self.blocked = self.blocked or not confirmed
        self.outcome = Outcome(state if confirmed else "FAILED",
                               reason if confirmed else f"STOP_UNCONFIRMED; {reason}", confirmed)
        return self.outcome

    def halt(self, reason: str, *, canceled: bool = False) -> Outcome:
        """Request and confirm a stop without returning home or releasing a payload."""
        return self._stop("CANCELED" if canceled else "FAILED", reason)

    def poll(self, *, now: float, cancel: bool = False) -> Outcome:
        if self.outcome.state != "RUNNING":
            return self.outcome
        if not math.isfinite(now) or now < self.last_poll:
            return self._stop("FAILED", "INVALID_CLOCK")
        self.last_poll = now
        if cancel:
            return self._stop("CANCELED", "USER_CANCELED")
        if now >= self.deadline:
            return self._stop("FAILED", "MOTION_TIMEOUT")
        try:
            feedback, positions = self._feedback(now)
        except Exception as exc:
            return self._stop("FAILED", f"FEEDBACK_ERROR: {exc}")
        if feedback.received_at < self.last_sample:
            return self._stop("FAILED", "OUT_OF_ORDER_FEEDBACK")
        # An old sample at the target must never complete a newly issued command.
        if feedback.received_at <= self.started_at or feedback.received_at == self.last_sample:
            return self.outcome
        if feedback.received_at - self.last_sample > self.feedback_timeout:
            self.settled_since = None
        self.last_sample = feedback.received_at
        if all(abs(positions[name] - goal) <= self.tolerance for name, goal in self.target.items()):
            if self.settled_since is None:
                self.settled_since = feedback.received_at
            if feedback.received_at - self.settled_since >= self.settle_time:
                self.outcome = Outcome("SUCCEEDED")
        else:
            self.settled_since = None
        return self.outcome
