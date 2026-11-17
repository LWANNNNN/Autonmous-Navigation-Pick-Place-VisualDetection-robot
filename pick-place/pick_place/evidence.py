"""Fuse timestamped odometry, finger gaps and visually observed target position."""

import math
import numpy as np

from .geometry import Pose, vector
from .motion import Feedback
from .kinematics import PX100
from .task import Observation


class VisualEvidence:
    def __init__(self, model: PX100, *, base_frame: str, marker_to_grasp, finger_names,
                 loaded_gap, open_gap_min: float, empty_gap_max: float, hold_distance: float,
                 empty_distance: float, place_low, place_high, max_skew: float,
                 linear_stop: float, angular_stop: float, base_settle: float):
        self.model, self.base_frame = model, base_frame
        self.offset = vector(marker_to_grasp, 3)
        self.finger_names = tuple(finger_names)
        self.loaded_gap = vector(loaded_gap, 2)
        self.place_low, self.place_high = vector(place_low, 3), vector(place_high, 3)
        scalars = (open_gap_min, empty_gap_max, hold_distance, empty_distance, max_skew,
                   linear_stop, angular_stop, base_settle)
        if not base_frame or len(self.finger_names) != 2 or len(set(self.finger_names)) != 2 or not all(math.isfinite(v) and v > 0 for v in scalars):
            raise ValueError("INVALID_EVIDENCE_SETTINGS")
        if not 0 < empty_gap_max < self.loaded_gap[0] < self.loaded_gap[1] < open_gap_min or empty_distance <= hold_distance or np.any(self.place_low >= self.place_high):
            raise ValueError("INCONSISTENT_EVIDENCE_THRESHOLDS")
        self.open_gap_min, self.empty_gap_max = open_gap_min, empty_gap_max
        self.hold_distance, self.empty_distance, self.max_skew = hold_distance, empty_distance, max_skew
        self.linear_stop, self.angular_stop, self.base_settle = linear_stop, angular_stop, base_settle
        self.target: Pose | None = None
        self.feedback: Feedback | None = None
        self.base_sample: tuple[float, bool] | None = None
        self.stationary_since: float | None = None

    def update_base(self, *, stamp, linear, angular):
        if not math.isfinite(stamp) or stamp < 0:
            raise ValueError("INVALID_ODOMETRY_TIME")
        linear, angular = vector(linear, 3), vector(angular, 3)
        if self.base_sample and stamp <= self.base_sample[0]:
            return
        stationary = np.linalg.norm(linear) <= self.linear_stop and np.linalg.norm(angular) <= self.angular_stop
        if not stationary or (self.base_sample and stamp-self.base_sample[0] > self.max_skew):
            self.stationary_since = None
        if stationary and self.stationary_since is None:
            self.stationary_since = stamp
        ready = bool(stationary and stamp-self.stationary_since >= self.base_settle)
        self.base_sample = (stamp, ready)

    def observe(self):
        if self.target is None or self.feedback is None or self.base_sample is None:
            raise ValueError("MISSING_EVIDENCE_SOURCE")
        stamps = [self.target.stamp, self.feedback.received_at, self.base_sample[0]]
        stamp = min(stamps)
        # Preserve the oldest source's acquisition time. Never refresh cached evidence.
        if max(stamps)-stamp > self.max_skew or self.target.frame != self.base_frame:
            return Observation(stamp, self.base_sample[1], "UNKNOWN", None)
        positions = self.feedback.positions_by_name()
        if not set(self.finger_names) <= positions.keys():
            return Observation(stamp, self.base_sample[1], "UNKNOWN", None)
        gap = abs(positions[self.finger_names[0]]-positions[self.finger_names[1]])
        from .kinematics import JOINTS
        tcp = self.model.fk({name: positions[name] for name in JOINTS})[:3, 3]
        target = (self.target.matrix @ np.r_[self.offset, 1])[:3]
        distance = float(np.linalg.norm(target-tcp))
        if self.loaded_gap[0] <= gap <= self.loaded_gap[1] and distance <= self.hold_distance:
            holding = "HOLDING"
        elif distance >= self.empty_distance and (gap >= self.open_gap_min or gap <= self.empty_gap_max):
            holding = "EMPTY"
        else:
            holding = "UNKNOWN"
        placed = None
        if holding == "EMPTY":
            placed = bool(np.all(target >= self.place_low) and np.all(target <= self.place_high))
        return Observation(stamp, self.base_sample[1], holding, placed)
