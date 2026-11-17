"""Plan fixed or observed square targets with a four-axis PX100 model."""

from dataclasses import dataclass
import math
import numpy as np

from .geometry import Pose, require_fresh, vector
from .kinematics import PX100, WorkspaceCheck


class PlanningError(ValueError):
    def __init__(self, reason, suggestion=None):
        super().__init__(reason)
        self.suggestion = suggestion


@dataclass
class GraspSettings:
    base_frame: str
    marker_to_grasp: tuple[float, float, float]
    clearance: float
    pitch: float
    object_width: float
    gripper_opening: float
    width_margin: float
    yaw_tolerance: float
    tilt_tolerance: float
    max_target_age: float

    def __post_init__(self):
        vector(self.marker_to_grasp, 3)
        values = (self.clearance, self.pitch, self.object_width, self.gripper_opening,
                  self.width_margin, self.yaw_tolerance, self.tilt_tolerance, self.max_target_age)
        if not self.base_frame or not all(math.isfinite(v) for v in values):
            raise ValueError("INVALID_GRASP_SETTINGS")
        if min(self.clearance, self.object_width, self.gripper_opening, self.max_target_age) <= 0 or self.width_margin < 0:
            raise ValueError("INVALID_GRASP_DIMENSIONS")
        if not 0 <= self.yaw_tolerance <= math.pi/4 or not 0 <= self.tilt_tolerance < math.pi/2:
            raise ValueError("INVALID_ORIENTATION_TOLERANCE")


class GraspPlanner:
    def __init__(self, model: PX100, workspace: WorkspaceCheck, settings: GraspSettings):
        self.model, self.workspace, self.settings = model, workspace, settings

    def target_point(self, pose: Pose, *, now: float):
        settings = self.settings
        require_fresh(pose, now=now, max_age=settings.max_target_age)
        if pose.frame != settings.base_frame:
            raise PlanningError("FRAME_MISMATCH")
        normal = pose.matrix[:3, 2]
        tilt = math.acos(float(np.clip(normal[2], -1, 1)))
        if tilt > settings.tilt_tolerance:
            raise PlanningError("TARGET_TILT_UNSUPPORTED")
        point = (pose.matrix @ np.r_[settings.marker_to_grasp, 1])[:3]
        bearing = math.atan2(point[1], point[0])
        object_yaw = math.atan2(pose.matrix[1, 0], pose.matrix[0, 0])
        delta = (object_yaw-bearing+math.pi/4) % (math.pi/2)-math.pi/4
        projected_width = settings.object_width*(abs(math.cos(delta))+abs(math.sin(delta)))
        if projected_width+settings.width_margin > settings.gripper_opening:
            raise PlanningError("GRIPPER_APERTURE_TOO_SMALL")
        if abs(delta) > settings.yaw_tolerance:
            radius = math.hypot(point[0], point[1])
            desired_bearing = bearing+delta
            shift = point[:2]-radius*np.array([math.cos(desired_bearing), math.sin(desired_bearing)])
            raise PlanningError("BASE_REALIGN_REQUIRED", {"frame": settings.base_frame,
                                "base_translation_xy_m": shift.tolist(), "reobserve_required": True})
        return point

    def plan(self, target: Pose, *, now: float, initial, place_position, carry_position, carry_pitch: float):
        point = self.target_point(target, now=now)
        place = vector(place_position, 3)
        carry = vector(carry_position, 3)
        lift = np.array([0, 0, self.settings.clearance])
        waypoints = (("pregrasp", point+lift, self.settings.pitch), ("grasp", point, self.settings.pitch),
                     ("lift", point+lift, self.settings.pitch), ("carry", carry, carry_pitch),
                     ("preplace", place+lift, self.settings.pitch), ("place", place, self.settings.pitch),
                     ("retreat", place+lift, self.settings.pitch))
        previous = self.model.angles(initial)
        self.workspace.check(self.model, previous)
        poses, metadata = {}, []
        for name, position, pitch in waypoints:
            candidates = self.model.ik(position, pitch, seed=previous)
            failures = []
            for q in candidates:
                try:
                    samples = self.workspace.path(self.model, previous, q)
                except ValueError as exc:
                    failures.append(str(exc))
                    continue
                poses[name] = self.model.named(q)
                metadata.append({"stage": name, "tcp_m": position.tolist(), "pitch_rad": pitch,
                                 "fk_error_m": float(np.linalg.norm(self.model.fk(q)[:3, 3]-position)),
                                 "path_samples": samples})
                previous = q
                break
            else:
                raise PlanningError(f"NO_VALID_PATH:{name}:{','.join(sorted(set(failures)))}")
        # Direct place without prepare_transport is supported by the task API too.
        self.workspace.path(self.model, poses["lift"], poses["preplace"])
        return {"poses": poses, "metadata": metadata, "variant": self.model.variant,
                "target_stamp": target.stamp, "base_frame": self.settings.base_frame,
                "collision_check": "sampled_centerlines_inflated_boxes_not_full_mesh"}
