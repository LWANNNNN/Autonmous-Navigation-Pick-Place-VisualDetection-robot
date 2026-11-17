"""Transport-independent Interbotix adapter. Publishes only when explicitly commissioned.

The ROS node supplies publishers and a monotonic clock. Tests use captured calls.
Stop requests wait for fresh stationary feedback on a separate callback thread.
"""

from dataclasses import dataclass
import math
import threading
import time

from .motion import Feedback
from .gripper import GripperFeedback


@dataclass
class DriverSettings:
    joint_order: tuple[str, ...]
    arm_group: str
    gripper_joint: str
    finger_names: tuple[str, str]
    arm_mode: str
    gripper_mode: str
    open_command: float
    close_command: float
    open_finish_command: float
    close_hold_command: float
    stop_hold_command: float
    open_gap_min: float
    close_gap_max: float
    feedback_max_age: float
    settle_time: float
    arm_still_tolerance: float
    finger_still_tolerance: float
    stop_timeout: float
    commissioned: bool = False

    def __post_init__(self):
        if not self.joint_order or len(set(self.joint_order)) != len(self.joint_order) or len(set(self.finger_names)) != 2:
            raise ValueError("INVALID_DRIVER_JOINTS")
        if self.arm_mode != "position" or self.gripper_mode != "pwm":
            raise ValueError("Only verified position-arm/PWM-gripper configurations are supported")
        for value in (self.open_command, self.close_command, self.open_finish_command, self.close_hold_command, self.stop_hold_command):
            if not math.isfinite(value) or abs(value) > 885:
                raise ValueError("INVALID_PWM_COMMAND")
        for value in (self.open_gap_min, self.close_gap_max, self.feedback_max_age, self.settle_time,
                      self.arm_still_tolerance, self.finger_still_tolerance, self.stop_timeout):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("INVALID_DRIVER_THRESHOLD")
        if self.close_gap_max >= self.open_gap_min or self.stop_timeout <= self.settle_time:
            raise ValueError("INCONSISTENT_DRIVER_THRESHOLDS")


class InterbotixBackend:
    def __init__(self, settings: DriverSettings, *, publish_group, publish_single, clock=time.monotonic):
        self.settings = settings
        self.publish_group, self.publish_single, self.clock = publish_group, publish_single, clock
        self.condition = threading.Condition(threading.RLock())
        self.sample: Feedback | None = None
        self.arm_stationary_since = self.finger_stationary_since = None
        self.still_anchors = {}
        self.gripper_id = None
        self.gripper_action = None
        self.gripper_started = 0.0
        self.gripper_finished = False
        self.arm_stop_target = None

    def _enabled(self):
        if not self.settings.commissioned:
            raise RuntimeError("HARDWARE_NOT_COMMISSIONED")

    def ingest(self, names, positions, *, stamp):
        sample = Feedback(tuple(names), tuple(positions), stamp)
        values = sample.positions_by_name()
        if not math.isfinite(stamp) or not 0 <= self.clock()-stamp <= self.settings.feedback_max_age:
            raise ValueError("STALE_OR_FUTURE_JOINT_STATE")
        if not set((*self.settings.joint_order, *self.settings.finger_names)) <= values.keys():
            raise ValueError("MISSING_REQUIRED_JOINTS")
        with self.condition:
            if self.sample and stamp <= self.sample.received_at:
                return
            previous = self.sample.positions_by_name() if self.sample else None
            continuous = self.sample is not None and stamp-self.sample.received_at <= self.settings.feedback_max_age
            for nameset, tolerance, attribute in ((self.settings.joint_order, self.settings.arm_still_tolerance, "arm_stationary_since"),
                                                  (self.settings.finger_names, self.settings.finger_still_tolerance, "finger_stationary_since")):
                anchor = self.still_anchors.get(attribute, previous)
                still = continuous and anchor is not None and max(abs(values[name]-anchor[name]) for name in nameset) <= tolerance
                if not still:
                    setattr(self, attribute, None)
                    self.still_anchors.pop(attribute, None)
                elif getattr(self, attribute) is None:
                    setattr(self, attribute, stamp)
                    self.still_anchors[attribute] = previous
            self.sample = sample
            self.condition.notify_all()

    def read_feedback(self):
        with self.condition:
            if self.sample is None or self.clock()-self.sample.received_at > self.settings.feedback_max_age:
                raise ValueError("NO_FRESH_JOINT_STATE")
            return self.sample

    def command_joints(self, target):
        self._enabled()
        if set(target) != set(self.settings.joint_order) or not all(math.isfinite(v) for v in target.values()):
            raise ValueError("INVALID_GROUP_COMMAND")
        self.publish_group(self.settings.arm_group, [float(target[name]) for name in self.settings.joint_order])

    def command_gripper(self, action, command_id):
        self._enabled()
        if action not in ("OPEN", "CLOSE") or not command_id:
            raise ValueError("INVALID_GRIPPER_COMMAND")
        with self.condition:
            self.read_feedback()
            self.gripper_action, self.gripper_id = action, command_id
            self.gripper_started = self.clock()
            self.gripper_finished = False
            self.finger_stationary_since = None
            self.still_anchors.pop("finger_stationary_since", None)
            value = self.settings.open_command if action == "OPEN" else self.settings.close_command
            self.publish_single(self.settings.gripper_joint, value)

    def read_gripper(self):
        with self.condition:
            sample = self.read_feedback()
            positions = sample.positions_by_name()
            left, right = self.settings.finger_names
            gap = abs(positions[left]-positions[right])
            since = self.finger_stationary_since
            stable = since is not None and since >= self.gripper_started and sample.received_at-since >= self.settings.settle_time
            at_goal = gap >= self.settings.open_gap_min if self.gripper_action == "OPEN" else gap <= self.settings.close_gap_max
            if self.gripper_id and not self.gripper_finished and sample.received_at > self.gripper_started and stable and at_goal:
                value = self.settings.open_finish_command if self.gripper_action == "OPEN" else self.settings.close_hold_command
                self.publish_single(self.settings.gripper_joint, value)
                self.gripper_finished = True
            return GripperFeedback(sample.received_at, self.gripper_id, self.gripper_finished)

    def _wait_stopped(self, *, arm, issued, target=None):
        deadline = time.monotonic()+self.settings.stop_timeout
        attribute = "arm_stationary_since" if arm else "finger_stationary_since"
        with self.condition:
            while time.monotonic() < deadline:
                if self.sample is not None:
                    since = getattr(self, attribute)
                    fresh = 0 <= self.clock()-self.sample.received_at <= self.settings.feedback_max_age
                    stable = since is not None and since >= issued and self.sample.received_at-since >= self.settings.settle_time
                    near = True
                    if target is not None:
                        positions = self.sample.positions_by_name()
                        near = all(abs(positions[name]-value) <= self.settings.arm_still_tolerance for name, value in target.items())
                    if fresh and stable and near:
                        return True
                self.condition.wait(timeout=min(.02, max(0, deadline-time.monotonic())))
        return False

    def stop_motion(self):
        self._enabled()
        with self.condition:
            positions = self.read_feedback().positions_by_name()
            target = {name: positions[name] for name in self.settings.joint_order}
            issued = self.clock()
            self.arm_stationary_since = None
            self.still_anchors.pop("arm_stationary_since", None)
            self.command_joints(target)
        return self._wait_stopped(arm=True, issued=issued, target=target)

    def stop_gripper(self):
        self._enabled()
        with self.condition:
            issued = self.clock()
            self.finger_stationary_since = None
            self.still_anchors.pop("finger_stationary_since", None)
            self.publish_single(self.settings.gripper_joint, self.settings.stop_hold_command)
        return self._wait_stopped(arm=False, issued=issued)
