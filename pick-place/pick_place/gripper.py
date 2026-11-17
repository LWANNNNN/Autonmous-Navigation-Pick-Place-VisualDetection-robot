"""Semantic gripper interface. Aperture units and motor modes belong to a future driver."""

from dataclasses import dataclass
import math
from typing import Protocol

from .motion import Outcome


@dataclass(frozen=True)
class GripperFeedback:
    received_at: float
    command_id: str | None
    motion_done: bool


class GripperBackend(Protocol):
    def read_gripper(self) -> GripperFeedback: ...

    def command_gripper(self, action: str, command_id: str) -> None: ...

    def stop_gripper(self) -> bool:
        """Confirm motion stopped while preserving hold; never imply opening/torque-off."""
        ...


class GripperAction:
    """Completion acknowledges a command; it does not establish that an object is held."""

    def __init__(self, backend: GripperBackend, *, feedback_timeout: float):
        if not math.isfinite(feedback_timeout) or feedback_timeout <= 0:
            raise ValueError("Positive finite feedback timeout required")
        self.backend = backend
        self.feedback_timeout = feedback_timeout
        self.outcome = Outcome("IDLE")
        self.blocked = False
        self.used_ids: set[str] = set()
        self.command_id = ""
        self.started_at = self.deadline = self.last_poll = self.last_sample = 0.0

    def _feedback(self, now: float) -> GripperFeedback:
        sample = self.backend.read_gripper()
        if not math.isfinite(sample.received_at) or not 0 <= now - sample.received_at <= self.feedback_timeout:
            raise ValueError("STALE_OR_FUTURE_FEEDBACK")
        if type(sample.motion_done) is not bool:
            raise ValueError("INVALID_COMPLETION_FEEDBACK")
        return sample

    def start(self, action: str, command_id: str, *, now: float, timeout: float) -> Outcome:
        if self.outcome.state == "RUNNING":
            raise RuntimeError("BUSY")
        if self.blocked:
            raise RuntimeError("STOP_UNCONFIRMED")
        if action not in ("OPEN", "CLOSE") or not isinstance(command_id, str) or not command_id.strip():
            raise ValueError("INVALID_GRIPPER_COMMAND")
        if command_id in self.used_ids:
            raise ValueError("DUPLICATE_GRIPPER_COMMAND")
        if not math.isfinite(now) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Invalid time or timeout")
        sample = self._feedback(now)
        self.command_id = command_id
        self.started_at = self.last_poll = now
        self.last_sample = sample.received_at
        self.deadline = now + timeout
        self.used_ids.add(command_id)
        self.outcome = Outcome("RUNNING")
        try:
            self.backend.command_gripper(action, command_id)
        except Exception as exc:
            return self.halt(f"DRIVER_ERROR: {exc}")
        return self.outcome

    def halt(self, reason: str, *, canceled: bool = False) -> Outcome:
        try:
            confirmed = self.backend.stop_gripper() is True
        except Exception:
            confirmed = False
        self.blocked = self.blocked or not confirmed
        self.outcome = Outcome("CANCELED" if canceled and confirmed else "FAILED",
                               reason if confirmed else f"STOP_UNCONFIRMED; {reason}", confirmed)
        return self.outcome

    def poll(self, *, now: float, cancel: bool = False) -> Outcome:
        if self.outcome.state != "RUNNING":
            return self.outcome
        if not math.isfinite(now) or now < self.last_poll:
            return self.halt("INVALID_CLOCK")
        self.last_poll = now
        if cancel:
            return self.halt("USER_CANCELED", canceled=True)
        if now >= self.deadline:
            return self.halt("GRIPPER_TIMEOUT")
        try:
            sample = self._feedback(now)
        except Exception as exc:
            return self.halt(f"FEEDBACK_ERROR: {exc}")
        if sample.received_at < self.last_sample:
            return self.halt("OUT_OF_ORDER_FEEDBACK")
        self.last_sample = sample.received_at
        if sample.command_id == self.command_id and sample.motion_done and sample.received_at > self.started_at:
            self.outcome = Outcome("SUCCEEDED")
        return self.outcome
