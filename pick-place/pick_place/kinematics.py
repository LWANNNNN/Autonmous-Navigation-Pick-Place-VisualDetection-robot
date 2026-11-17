"""Analytical PX100 FK/IK from Interbotix's standard/mobile URDF, not measured calibration."""

from dataclasses import dataclass
import itertools
import math
import numpy as np

from .geometry import rigid, rotation_y, rotation_z, vector


JOINTS = ("waist", "shoulder", "elbow", "wrist_angle")
REFERENCE_LIMITS = np.deg2rad([[-180, 180], [-111, 107], [-121, 92], [-100, 123]])
REFERENCE_LIMITS[0] = [-math.pi + 0.00001, math.pi - 0.00001]


@dataclass
class PX100:
    variant: str = "standard"
    tcp_extension: float = 0.0  # Additional distance along ee_gripper_link +X, explicitly calibrated later.

    def __post_init__(self):
        if self.variant not in ("standard", "mobile") or not math.isfinite(self.tcp_extension) or self.tcp_extension < 0:
            raise ValueError("Invalid PX100 model variant or tool extension")
        self.waist_height = 0.05085 if self.variant == "standard" else 0.04293
        self.shoulder_height = self.waist_height + 0.04225
        self.upper_x, self.upper_z = 0.035, 0.100
        self.forearm = 0.100
        self.tool = 0.063 + 0.023 + 0.027575 + self.tcp_extension
        self.limits = REFERENCE_LIMITS.copy()

    @property
    def limits_by_name(self):
        return {name: tuple(bounds) for name, bounds in zip(JOINTS, self.limits)}

    def angles(self, q):
        if isinstance(q, dict):
            if set(q) != set(JOINTS):
                raise ValueError("JOINT_SET_MISMATCH")
            q = [q[name] for name in JOINTS]
        q = vector(q, 4)
        if np.any(q < self.limits[:, 0] - 1e-9) or np.any(q > self.limits[:, 1] + 1e-9):
            raise ValueError("JOINT_LIMIT")
        return q

    def chain(self, q):
        yaw, shoulder, elbow, wrist = self.angles(q)
        rotation = rotation_z(yaw)
        root = np.array([0, 0, self.shoulder_height])
        upper = root + rotation @ rotation_y(shoulder) @ np.array([self.upper_x, 0, self.upper_z])
        forearm = upper + rotation @ rotation_y(shoulder+elbow) @ np.array([self.forearm, 0, 0])
        tool = forearm + rotation @ rotation_y(shoulder+elbow+wrist) @ np.array([self.tool, 0, 0])
        return np.array([root, upper, forearm, tool])

    def fk(self, q):
        q = self.angles(q)
        return rigid(rotation_z(q[0]) @ rotation_y(sum(q[1:])), self.chain(q)[-1])

    def ik(self, position, pitch: float, *, seed=None):
        position = vector(position, 3)
        if not math.isfinite(pitch):
            raise ValueError("Invalid pitch")
        seed = np.zeros(4) if seed is None else self.angles(seed)
        x, y, z = position
        radius = math.hypot(x, y)
        bearing = math.atan2(y, x) if radius > 1e-9 else float(seed[0])
        length = math.hypot(self.upper_x, self.upper_z)
        alpha = math.atan2(self.upper_z, self.upper_x)
        candidates = []
        for yaw, signed_radius in ((bearing, radius), (bearing+math.pi, -radius)):
            wx = signed_radius - self.tool * math.cos(pitch)
            wz = z - self.shoulder_height + self.tool * math.sin(pitch)
            cosine = (wx*wx+wz*wz-length*length-self.forearm*self.forearm)/(2*length*self.forearm)
            if cosine < -1-1e-9 or cosine > 1+1e-9:
                continue
            for beta in (math.acos(np.clip(cosine, -1, 1)), -math.acos(np.clip(cosine, -1, 1))):
                theta = math.atan2(wz, wx) - math.atan2(self.forearm*math.sin(beta), length+self.forearm*math.cos(beta))
                shoulder = alpha-theta
                elbow = -beta-alpha
                wrist = pitch-shoulder-elbow
                raw = (yaw, shoulder, elbow, wrist)
                choices = [[v+2*math.pi*k for k in (-2, -1, 0, 1, 2)
                            if low-1e-9 <= v+2*math.pi*k <= high+1e-9]
                           for v, (low, high) in zip(raw, self.limits)]
                for q in itertools.product(*choices):
                    q = np.asarray(q)
                    fk = self.fk(q)
                    if np.linalg.norm(fk[:3, 3]-position) <= 1e-7 and np.allclose(
                            fk[:3, :3], rotation_z(q[0]) @ rotation_y(pitch), atol=1e-7):
                        if not any(np.linalg.norm(q-old) < 1e-7 for old in candidates):
                            candidates.append(q)
        if not candidates:
            raise ValueError("UNREACHABLE_OR_JOINT_LIMIT")
        return sorted(candidates, key=lambda q: float(np.linalg.norm(q-seed)))

    def named(self, q):
        return dict(zip(JOINTS, map(float, self.angles(q))))


def segment_box_intersection(a, b, low, high):
    start, finish = 0.0, 1.0
    for origin, delta, minimum, maximum in zip(a, b-a, low, high):
        if abs(delta) < 1e-12:
            if origin < minimum or origin > maximum:
                return False
        else:
            t1, t2 = (minimum-origin)/delta, (maximum-origin)/delta
            start, finish = max(start, min(t1, t2)), min(finish, max(t1, t2))
            if start > finish:
                return False
    return True


class WorkspaceCheck:
    """Sampled link centerlines with a radius and inflated boxes, not full mesh collision."""

    def __init__(self, *, floor_z: float, link_radius: float, boxes=(), max_joint_step=0.025):
        if not all(math.isfinite(v) for v in (floor_z, link_radius, max_joint_step)) or link_radius <= 0 or max_joint_step <= 0:
            raise ValueError("Invalid workspace settings")
        self.floor_z, self.radius, self.max_joint_step = floor_z, link_radius, max_joint_step
        self.boxes = []
        for low, high in boxes:
            low, high = vector(low, 3), vector(high, 3)
            if np.any(low >= high):
                raise ValueError("Invalid obstacle box")
            self.boxes.append((low-self.radius, high+self.radius))

    def check(self, model: PX100, q):
        points = model.chain(q)
        if np.min(points[:, 2]) < self.floor_z + self.radius:
            raise ValueError("FLOOR_CLEARANCE")
        for a, b in zip(points[:-1], points[1:]):
            if any(segment_box_intersection(a, b, low, high) for low, high in self.boxes):
                raise ValueError("OBSTACLE_COLLISION")
        # First and third links are non-adjacent: densely sample a conservative distance bound.
        # The lower bound subtracts both sample spacings, so a missed close approach is rejected.
        p = np.linspace(points[0], points[1], 31)
        q = np.linspace(points[2], points[3], 31)
        lower_bound = np.linalg.norm(p[:, None]-q[None, :], axis=2).min()
        lower_bound -= (np.linalg.norm(points[1]-points[0])+np.linalg.norm(points[3]-points[2]))/30
        if lower_bound < 2*self.radius:
            raise ValueError("SELF_CLEARANCE")

    def path(self, model, start, end):
        start, end = model.angles(start), model.angles(end)
        steps = max(1, math.ceil(float(np.max(np.abs(end-start)))/self.max_joint_step))
        for q in np.linspace(start, end, steps+1):
            self.check(model, q)
        return steps+1
