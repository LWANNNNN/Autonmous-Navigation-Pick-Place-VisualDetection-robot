"""Rigid transforms with explicit frame and acquisition-time contracts. SI units."""

from dataclasses import dataclass
import math
import numpy as np


def vector(value, size):
    result = np.asarray(value, dtype=float)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError(f"Expected {size} finite values")
    return result


def se3(value):
    result = np.array(value, dtype=float, copy=True)
    if result.shape != (4, 4) or not np.isfinite(result).all():
        raise ValueError("Invalid transform dimensions or values")
    if not np.allclose(result[3], [0, 0, 0, 1], atol=1e-8):
        raise ValueError("Invalid homogeneous row")
    rotation = result[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6) or not math.isclose(np.linalg.det(rotation), 1, abs_tol=1e-6):
        raise ValueError("Rotation must be proper and orthonormal")
    result.setflags(write=False)
    return result


def rigid(rotation=None, translation=(0, 0, 0)):
    result = np.eye(4)
    result[:3, :3] = np.eye(3) if rotation is None else rotation
    result[:3, 3] = vector(translation, 3)
    return se3(result)


def rotation_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rotation_z(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def quaternion_rotation(xyzw):
    x, y, z, w = vector(xyzw, 4)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if abs(norm - 1) > 1e-3:
        raise ValueError("Quaternion is not normalized")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def inverse(transform):
    matrix = se3(transform)
    return rigid(matrix[:3, :3].T, -matrix[:3, :3].T @ matrix[:3, 3])


@dataclass(frozen=True)
class Pose:
    frame: str
    stamp: float
    matrix: np.ndarray
    source: str = ""

    def __post_init__(self):
        if not self.frame or not math.isfinite(self.stamp) or self.stamp < 0:
            raise ValueError("Pose needs a frame and finite nonnegative acquisition time")
        object.__setattr__(self, "matrix", se3(self.matrix))


@dataclass(frozen=True)
class Transform:
    parent: str
    child: str
    matrix: np.ndarray  # T_parent_child: maps points in child into parent.
    stamp: float | None = None  # None is an explicitly static calibration.

    def __post_init__(self):
        if not self.parent or not self.child or self.parent == self.child:
            raise ValueError("Transform needs two distinct frames")
        if self.stamp is not None and (not math.isfinite(self.stamp) or self.stamp < 0):
            raise ValueError("Invalid transform timestamp")
        object.__setattr__(self, "matrix", se3(self.matrix))

    def apply(self, pose: Pose, *, max_skew: float) -> Pose:
        if not math.isfinite(max_skew) or max_skew < 0:
            raise ValueError("Invalid transform time tolerance")
        if pose.frame != self.child:
            raise ValueError("FRAME_MISMATCH")
        if self.stamp is not None and abs(self.stamp - pose.stamp) > max_skew:
            raise ValueError("TRANSFORM_TIME_MISMATCH")
        return Pose(self.parent, pose.stamp, self.matrix @ pose.matrix, pose.source)


def require_fresh(pose: Pose, *, now: float, max_age: float):
    if not math.isfinite(now) or not math.isfinite(max_age) or max_age <= 0 or not 0 <= now-pose.stamp <= max_age:
        raise ValueError("STALE_OR_FUTURE_TARGET")


def fit_rigid_points(source, destination):
    """Least-squares camera-to-base fit from independent paired 3D measurements.

    Returns residuals, not a claim of calibration validity. Reject collinear data.
    """
    a, b = np.asarray(source, dtype=float), np.asarray(destination, dtype=float)
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 3 or len(a) < 3 or not np.isfinite(a).all() or not np.isfinite(b).all():
        raise ValueError("At least three finite paired 3D points required")
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    if np.linalg.matrix_rank(a-ca, tol=1e-8) < 2 or np.linalg.matrix_rank(b-cb, tol=1e-8) < 2:
        raise ValueError("DEGENERATE_CALIBRATION_POINTS")
    u, _, vt = np.linalg.svd((a-ca).T @ (b-cb))
    correction = np.eye(3)
    correction[2, 2] = np.linalg.det(vt.T @ u.T)
    rotation = vt.T @ correction @ u.T
    translation = cb - rotation @ ca
    residuals = np.linalg.norm((rotation @ a.T).T + translation - b, axis=1)
    return rigid(rotation, translation), residuals
