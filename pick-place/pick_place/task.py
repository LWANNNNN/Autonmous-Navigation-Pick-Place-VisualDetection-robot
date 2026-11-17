"""Single-threaded pick/carry/place orchestration; no ROS2 or physical parameters."""

from dataclasses import dataclass
import math
from typing import Mapping, Protocol

from .gripper import GripperAction
from .motion import JointMotion


@dataclass(frozen=True)
class Observation:
    received_at: float
    base_stationary: bool | None
    holding: str  # EMPTY, HOLDING, UNKNOWN: independent evidence, not a gripper command result.
    placed: bool | None  # Whether the released object is inside the target area.


class Observer(Protocol):
    def observe(self) -> Observation: ...


@dataclass(frozen=True)
class TaskResult:
    request_id: str
    operation: str
    state: str
    stage: str
    reason: str
    holding: str
    started_at: float
    finished_at: float | None
    stop_confirmed: bool | None = None


SEQUENCES = {
    "pick": (("OPEN", "gripper", "OPEN"), ("PREGRASP", "arm", "pregrasp"),
             ("APPROACH", "arm", "grasp"), ("CLOSE", "gripper", "CLOSE"),
             ("LIFT", "arm", "lift"), ("VERIFY_GRASP", "verify", "grasp")),
    "prepare_transport": (("CARRY", "arm", "carry"), ("VERIFY_HOLD", "verify", "grasp")),
    "place": (("PREPLACE", "arm", "preplace"), ("LOWER", "arm", "place"),
              ("RELEASE", "gripper", "OPEN"), ("RETREAT", "arm", "retreat"),
              ("VERIFY_PLACE", "verify", "place")),
}


class PickPlaceTask:
    """Owns both actuators. Call poll regularly; this is not a hardware watchdog.

    On a running-task failure the instance latches FAULT. There is deliberately no
    automatic home/retry/recovery path without a validated hardware recovery plan.
    """

    def __init__(self, arm: JointMotion, gripper: GripperAction, observer: Observer, *,
                 poses: Mapping[str, Mapping[str, float]], action_timeout: float,
                 verification_timeout: float, observation_timeout: float):
        required = {value for sequence in SEQUENCES.values() for _, kind, value in sequence if kind == "arm"}
        if set(poses) != required:
            raise ValueError("All seven named waypoints must be provided")
        self.poses = {name: dict(pose) for name, pose in poses.items()}
        for pose in self.poses.values():
            if pose.keys() != arm.limits.keys() or any(
                not math.isfinite(v) or not arm.limits[name][0] <= v <= arm.limits[name][1]
                for name, v in pose.items()
            ):
                raise ValueError("INVALID_WAYPOINT")
        if any(not math.isfinite(t) or t <= 0 for t in (action_timeout, verification_timeout, observation_timeout)):
            raise ValueError("Positive finite timeouts required")
        self.arm, self.gripper, self.observer = arm, gripper, observer
        self.action_timeout = action_timeout
        self.verification_timeout = verification_timeout
        self.observation_timeout = observation_timeout
        self.mode = "READY"
        self.active: TaskResult | None = None
        self.records: dict[str, TaskResult] = {}
        self.events: list[dict] = []
        self.index = 0
        self.stage_started = self.last_time = self.last_observed = float("-inf")
        self.released = False

    def _observe(self, now: float) -> Observation:
        observation = self.observer.observe()
        if not math.isfinite(observation.received_at) or not 0 <= now - observation.received_at <= self.observation_timeout:
            raise ValueError("STALE_OR_FUTURE_OBSERVATION")
        if observation.received_at < self.last_observed:
            raise ValueError("OUT_OF_ORDER_OBSERVATION")
        if observation.holding not in ("EMPTY", "HOLDING", "UNKNOWN"):
            raise ValueError("INVALID_HOLDING_OBSERVATION")
        if observation.base_stationary is not None and type(observation.base_stationary) is not bool:
            raise ValueError("INVALID_BASE_OBSERVATION")
        if observation.placed is not None and type(observation.placed) is not bool:
            raise ValueError("INVALID_PLACEMENT_OBSERVATION")
        self.last_observed = observation.received_at
        return observation

    def replace_poses(self, poses):
        """Replan between complete cycles only. Preserve request deduplication and faults."""
        if self.active is not None or self.mode != "READY":
            raise RuntimeError("REPLAN_REQUIRES_READY_IDLE_STATE")
        if set(poses) != set(self.poses):
            raise ValueError("INVALID_WAYPOINT_SET")
        candidate = {name: dict(pose) for name, pose in poses.items()}
        for pose in candidate.values():
            if pose.keys() != self.arm.limits.keys() or any(
                    not math.isfinite(v) or not self.arm.limits[name][0] <= v <= self.arm.limits[name][1]
                    for name, v in pose.items()):
                raise ValueError("INVALID_WAYPOINT")
        self.poses = candidate

    def _record(self, result: TaskResult) -> TaskResult:
        self.records[result.request_id] = result
        self.events.append({"request_id": result.request_id, "operation": result.operation,
                            "state": result.state, "stage": result.stage, "reason": result.reason,
                            "time": result.finished_at if result.finished_at is not None else self.last_time})
        return result

    def submit(self, operation: str, request_id: str, *, now: float) -> TaskResult:
        if operation not in SEQUENCES or not isinstance(request_id, str) or not request_id.strip():
            raise ValueError("INVALID_REQUEST")
        if request_id in self.records:
            previous = self.records[request_id]
            if previous.operation != operation:
                raise ValueError("REQUEST_ID_CONFLICT")
            return self.active if self.active and self.active.request_id == request_id else previous
        if self.active is not None:
            raise RuntimeError("BUSY")
        if not math.isfinite(now) or now < self.last_time:
            raise ValueError("INVALID_CLOCK")
        self.last_time = now
        holding = "UNKNOWN"
        try:
            if self.mode == "FAULT" or self.arm.blocked or self.gripper.blocked:
                raise ValueError("RECOVERY_REQUIRED")
            if self.arm.outcome.state == "RUNNING" or self.gripper.outcome.state == "RUNNING":
                raise ValueError("ACTUATOR_BUSY")
            observation = self._observe(now)
            holding = observation.holding
            if observation.base_stationary is not True:
                raise ValueError("BASE_NOT_STATIONARY")
            if operation == "pick":
                if self.mode != "READY" or holding != "EMPTY":
                    raise ValueError("PICK_REQUIRES_EMPTY_READY_STATE")
            elif self.mode not in ("HOLDING", "TRANSPORT_READY") or holding != "HOLDING":
                raise ValueError("OPERATION_REQUIRES_VERIFIED_PAYLOAD")
        except Exception as exc:
            return self._record(TaskResult(request_id, operation, "FAILED", "VALIDATE", str(exc),
                                           holding, now, now))
        self.index = 0
        self.released = False
        self.active = TaskResult(request_id, operation, "RUNNING", "VALIDATE", "", holding, now, None)
        return self._enter_stage(now)

    def _enter_stage(self, now: float) -> TaskResult:
        current = self.active
        assert current is not None
        stage, kind, value = SEQUENCES[current.operation][self.index]
        self.stage_started = now
        holding = "UNKNOWN" if kind == "gripper" else current.holding
        self.active = TaskResult(current.request_id, current.operation, "RUNNING", stage, "", holding,
                                 current.started_at, None)
        self._record(self.active)
        try:
            if kind == "arm":
                result = self.arm.start(self.poses[value], now=now, timeout=self.action_timeout)
            elif kind == "gripper":
                if stage == "RELEASE":
                    self.released = True
                result = self.gripper.start(value, f"{current.request_id}:{self.index}", now=now,
                                            timeout=self.action_timeout)
            else:
                return self.active
            if result.state != "RUNNING":
                return self._abort("FAILED", result.reason, now)
        except Exception as exc:
            return self._abort("FAILED", f"START_ERROR: {exc}", now)
        return self.active

    def _abort(self, state: str, reason: str, now: float) -> TaskResult:
        current = self.active
        assert current is not None
        # Do not retry a failed low-level stop and accidentally declare recovery.
        arm_stop = self.arm.outcome if self.arm.outcome.stop_confirmed is not None else self.arm.halt(reason, canceled=state == "CANCELED")
        gripper_stop = self.gripper.outcome if self.gripper.outcome.stop_confirmed is not None else self.gripper.halt(reason, canceled=state == "CANCELED")
        stopped = (arm_stop.stop_confirmed is True and gripper_stop.stop_confirmed is True
                   and not self.arm.blocked and not self.gripper.blocked)
        if not stopped:
            state, reason = "FAILED", f"STOP_UNCONFIRMED; {reason}"
        result = TaskResult(current.request_id, current.operation, state, current.stage, reason,
                            "UNKNOWN", current.started_at, now, stopped)
        self.mode = "FAULT"
        self.active = None
        return self._record(result)

    def poll(self, *, now: float, cancel: bool = False) -> TaskResult | None:
        if self.active is None:
            return None
        if not math.isfinite(now) or now < self.last_time:
            return self._abort("FAILED", "INVALID_CLOCK", self.last_time)
        self.last_time = now
        if cancel:
            return self._abort("CANCELED", "USER_CANCELED", now)
        try:
            observation = self._observe(now)
        except Exception as exc:
            return self._abort("UNVERIFIED", f"OBSERVATION_ERROR: {exc}", now)
        current = self.active
        self.active = TaskResult(current.request_id, current.operation, "RUNNING", current.stage, "",
                                 observation.holding, current.started_at, None)
        if observation.base_stationary is not True:
            return self._abort("FAILED", "BASE_NOT_STATIONARY", now)
        if current.operation in ("prepare_transport", "place") and not self.released and observation.holding != "HOLDING":
            state = "FAILED" if observation.holding == "EMPTY" else "UNVERIFIED"
            return self._abort(state, "PAYLOAD_LOST_OR_UNVERIFIED", now)
        _, kind, value = SEQUENCES[current.operation][self.index]
        if kind == "verify":
            # Require new evidence after entering verification, not cached pre-release data.
            if observation.received_at <= self.stage_started:
                verdict = None
            elif value == "grasp":
                verdict = True if observation.holding == "HOLDING" else False if observation.holding == "EMPTY" else None
            else:
                verdict = observation.placed if observation.holding == "EMPTY" else False if observation.holding == "HOLDING" else None
            if verdict is False:
                return self._abort("FAILED", "GRASP_FAILED" if value == "grasp" else "PLACE_FAILED", now)
            if verdict is not True:
                if now - self.stage_started >= self.verification_timeout:
                    return self._abort("UNVERIFIED", "RESULT_UNVERIFIED", now)
                return self.active
        else:
            actuator = self.arm if kind == "arm" else self.gripper
            result = actuator.poll(now=now)
            if result.state == "RUNNING":
                return self.active
            if result.state != "SUCCEEDED":
                return self._abort("FAILED", result.reason, now)
        self.index += 1
        if self.index < len(SEQUENCES[current.operation]):
            return self._enter_stage(now)
        self.mode = {"pick": "HOLDING", "prepare_transport": "TRANSPORT_READY", "place": "READY"}[current.operation]
        result = TaskResult(current.request_id, current.operation, "SUCCEEDED", current.stage, "",
                            observation.holding, current.started_at, now)
        self.active = None
        return self._record(result)
