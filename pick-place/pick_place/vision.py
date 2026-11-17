"""Image-based ArUco pose and registered-depth localization. No camera access on import."""

from dataclasses import dataclass
import math
import cv2
import numpy as np

from .geometry import Pose, rigid, vector


@dataclass
class Camera:
    frame: str
    width: int
    height: int
    matrix: np.ndarray
    distortion: np.ndarray

    def __post_init__(self):
        self.matrix = np.asarray(self.matrix, dtype=float).copy()
        self.distortion = np.asarray(self.distortion, dtype=float).reshape(-1).copy()
        if not self.frame or self.width <= 0 or self.height <= 0 or self.matrix.shape != (3, 3):
            raise ValueError("INVALID_CAMERA")
        if not np.isfinite(self.matrix).all() or not np.isfinite(self.distortion).all() or self.matrix[0, 0] <= 0 or self.matrix[1, 1] <= 0:
            raise ValueError("INVALID_CAMERA_INTRINSICS")
        if not np.allclose(self.matrix[2], [0, 0, 1]) or self.distortion.size not in (0, 4, 5, 8, 12, 14):
            raise ValueError("UNSUPPORTED_CAMERA_MODEL")

    def check_image(self, image):
        if image.shape[:2] != (self.height, self.width) or image.dtype != np.uint8:
            raise ValueError("IMAGE_CALIBRATION_SIZE_MISMATCH")


@dataclass(frozen=True)
class Detection:
    pose: Pose
    marker_id: int
    reprojection_error_px: float
    corners: np.ndarray


def marker_corners(size):
    if not math.isfinite(size) or size <= 0:
        raise ValueError("Measured marker edge length required")
    half = size/2
    return np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=float)


class ArucoLocator:
    def __init__(self, camera: Camera, *, marker_size: float, marker_id: int,
                 dictionary="DICT_5X5_250", max_error_px=1.5, ambiguity_gap_px=0.1):
        if not dictionary.startswith("DICT_") or not hasattr(cv2.aruco, dictionary):
            raise ValueError("INVALID_DICTIONARY")
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        if type(marker_id) is not int or not 0 <= marker_id < len(self.dictionary.bytesList):
            raise ValueError("INVALID_MARKER_ID")
        if not math.isfinite(max_error_px) or max_error_px <= 0 or not math.isfinite(ambiguity_gap_px) or ambiguity_gap_px < 0:
            raise ValueError("Invalid vision thresholds")
        self.camera, self.marker_id = camera, marker_id
        self.object_points = marker_corners(marker_size)
        self.max_error_px, self.ambiguity_gap_px = max_error_px, ambiguity_gap_px
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(self.dictionary, params)

    def detect(self, image, *, stamp: float) -> Detection:
        self.camera.check_image(image)
        if image.ndim not in (2, 3) or (image.ndim == 3 and image.shape[2] != 3):
            raise ValueError("Expected grayscale or BGR image")
        corners, ids, _ = self.detector.detectMarkers(image)
        matches = [] if ids is None else [i for i, value in enumerate(ids.ravel()) if value == self.marker_id]
        if not matches:
            raise ValueError("TARGET_NOT_FOUND")
        if len(matches) != 1:
            raise ValueError("DUPLICATE_TARGET_MARKER")
        pixels = corners[matches[0]].reshape(4, 2).astype(float)
        result = cv2.solvePnPGeneric(self.object_points, pixels, self.camera.matrix,
                                     self.camera.distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        candidates = []
        if result[0]:
            for rvec, tvec in zip(result[1], result[2]):
                # Refine each planar solution against the observed pixels. Near a
                # frontal view IPPE's rotation conversion can be poorly conditioned.
                rvec, tvec = cv2.solvePnPRefineLM(self.object_points, pixels, self.camera.matrix,
                                                self.camera.distortion, rvec.copy(), tvec.copy())
                rotation = cv2.Rodrigues(rvec)[0]
                tvec = tvec.reshape(3)
                if not np.isfinite(rotation).all() or not np.isfinite(tvec).all():
                    continue
                if np.min((rotation @ self.object_points.T).T[:, 2]+tvec[2]) <= 0:
                    continue
                projected = cv2.projectPoints(self.object_points, rvec, tvec, self.camera.matrix, self.camera.distortion)[0].reshape(4, 2)
                error = float(np.sqrt(np.mean(np.sum((projected-pixels)**2, axis=1))))
                candidates.append((error, rotation, tvec))
        candidates.sort(key=lambda value: value[0])
        if not candidates or candidates[0][0] > self.max_error_px:
            raise ValueError("POSE_REPROJECTION_ERROR")
        if len(candidates) > 1:
            rdiff = candidates[0][1].T @ candidates[1][1]
            angle = math.acos(float(np.clip((np.trace(rdiff)-1)/2, -1, 1)))
            if angle > math.radians(5) and candidates[1][0]-candidates[0][0] < self.ambiguity_gap_px:
                raise ValueError("AMBIGUOUS_MARKER_POSE")
        error, rotation, translation = candidates[0]
        return Detection(Pose(self.camera.frame, stamp, rigid(rotation, translation), f"aruco:{self.marker_id}"),
                         self.marker_id, error, pixels)


def depth_point(camera: Camera, depth, pixel, *, depth_scale: float, depth_stamp: float,
                image_stamp: float, max_skew: float, depth_range: tuple[float, float], radius=2):
    """Point-only fallback. Depth MUST already be registered to the camera image."""
    if depth.shape != (camera.height, camera.width) or not math.isfinite(depth_scale) or depth_scale <= 0:
        raise ValueError("DEPTH_REGISTRATION_OR_SCALE")
    if not all(math.isfinite(v) for v in (depth_stamp, image_stamp, max_skew, *depth_range)) or max_skew < 0 or abs(depth_stamp-image_stamp) > max_skew:
        raise ValueError("DEPTH_TIME_MISMATCH")
    if not 0 < depth_range[0] < depth_range[1] or type(radius) is not int or radius < 0:
        raise ValueError("INVALID_DEPTH_RANGE")
    u, v = vector(pixel, 2)
    if not 0 <= u < camera.width or not 0 <= v < camera.height:
        raise ValueError("PIXEL_OUTSIDE_IMAGE")
    x, y = int(round(u)), int(round(v))
    x, y = min(x, camera.width-1), min(y, camera.height-1)
    patch = depth[max(0, y-radius):y+radius+1, max(0, x-radius):x+radius+1].astype(float)*depth_scale
    valid = patch[np.isfinite(patch) & (patch >= depth_range[0]) & (patch <= depth_range[1])]
    if valid.size < max(1, math.ceil(patch.size/2)):
        raise ValueError("INVALID_DEPTH")
    z = float(np.median(valid))
    ray = cv2.undistortPoints(np.array([[[u, v]]], dtype=float), camera.matrix, camera.distortion).reshape(2)
    return np.array([ray[0]*z, ray[1]*z, z])


def render_marker(camera: Camera, marker_pose: Pose, *, marker_size: float, marker_id: int, dictionary="DICT_5X5_250"):
    """Synthetic test image, not training data or a measured scene."""
    if marker_pose.frame != camera.frame:
        raise ValueError("FRAME_MISMATCH")
    points = marker_corners(marker_size)
    rotation, translation = marker_pose.matrix[:3, :3], marker_pose.matrix[:3, 3]
    if np.min((rotation @ points.T).T[:, 2]+translation[2]) <= 0:
        raise ValueError("MARKER_BEHIND_CAMERA")
    pixels = cv2.projectPoints(points, cv2.Rodrigues(rotation)[0], translation, camera.matrix, camera.distortion)[0].reshape(4, 2)
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary)), marker_id, 240)
    warp = cv2.getPerspectiveTransform(np.float32([[0, 0], [239, 0], [239, 239], [0, 239]]), pixels.astype(np.float32))
    # Homography is exact for the zero-distortion synthetic cameras used by tests.
    if np.any(camera.distortion != 0):
        raise ValueError("Synthetic renderer requires zero distortion")
    return cv2.warpPerspective(marker, warp, (camera.width, camera.height), flags=cv2.INTER_NEAREST, borderValue=255)
