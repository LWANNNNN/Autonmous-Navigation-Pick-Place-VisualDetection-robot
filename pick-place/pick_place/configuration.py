"""Configuration checking usable before ROS2 is installed."""

import argparse
import json
import math
from pathlib import Path
import numpy as np

from .kinematics import PX100, JOINTS
from .planning import GraspPlanner, GraspSettings
from .kinematics import WorkspaceCheck
from .interbotix import DriverSettings
from .evidence import VisualEvidence
from .geometry import vector, Pose
from .motion import JointMotion


def missing_fields(config):
    optional = {"fixed_marker_pose"}
    missing = []
    def visit(value, path):
        if isinstance(value, dict):
            for key, item in value.items():
                visit(item, f"{path}.{key}" if path else key)
        elif value is None and path not in optional:
            missing.append(path)
    visit(config, "")
    # Essential roots must be present even when a user has removed a section.
    for key in ("commissioning", "model_variant", "joint_limits", "frames", "topics", "vision",
                "planning", "workspace", "carry_position", "carry_pitch", "place_position", "monitor", "task", "driver", "evidence"):
        if key not in config:
            missing.append(key)
    sections = {
        "frames": ("base", "camera"),
        "topics": ("joints", "group_command", "single_command", "image", "camera_info", "odom",
                   "target", "request", "status", "vision_status"),
        "commissioning": ("hardware_verified", "path_reviewed", "calibration_id", "robot_id"),
        "vision": ("marker_size", "marker_id", "dictionary", "max_error_px", "ambiguity_gap_px"),
    }
    for section, keys in sections.items():
        value = config.get(section, {})
        if not isinstance(value, dict):
            missing.append(section)
        else:
            missing.extend(f"{section}.{key}" for key in keys if key not in value)
    return missing


def components(config, *, execute=False):
    missing = missing_fields(config)
    if missing:
        raise ValueError("UNFILLED_CONFIGURATION: " + ", ".join(missing))
    if config.get("schema_version") != 1:
        raise ValueError("UNSUPPORTED_CONFIGURATION_VERSION")
    for section in ("frames", "topics"):
        if not config[section] or any(not isinstance(v, str) or not v.strip() for v in config[section].values()):
            raise ValueError("INVALID_FRAME_OR_TOPIC")
    vector(config["carry_position"], 3)
    vector(config["place_position"], 3)
    if not math.isfinite(config["carry_pitch"]):
        raise ValueError("INVALID_CARRY_PITCH")
    if config.get("fixed_marker_pose") is not None:
        Pose(config["frames"]["base"], 0, config["fixed_marker_pose"])
    if set(config["task"]) != {"action_timeout", "verification_timeout", "observation_timeout"} or any(
            not math.isfinite(v) or v <= 0 for v in config["task"].values()):
        raise ValueError("INVALID_TASK_TIMEOUTS")
    vision = config["vision"]
    if type(vision["marker_id"]) is not int or vision["marker_id"] < 0 or not math.isfinite(vision["marker_size"]) or vision["marker_size"] <= 0:
        raise ValueError("INVALID_MARKER_CONFIGURATION")
    if (not isinstance(vision["dictionary"], str) or not vision["dictionary"].startswith("DICT_")
            or not math.isfinite(vision["max_error_px"]) or vision["max_error_px"] <= 0
            or not math.isfinite(vision["ambiguity_gap_px"]) or vision["ambiguity_gap_px"] < 0):
        raise ValueError("INVALID_VISION_SETTINGS")
    commissioning = config["commissioning"]
    if execute and (commissioning.get("hardware_verified") is not True or commissioning.get("path_reviewed") is not True
                    or not commissioning.get("calibration_id") or not commissioning.get("robot_id")):
        raise ValueError("HARDWARE_COMMISSIONING_INCOMPLETE")
    model = PX100(config["model_variant"], config.get("tcp_extension", 0.0))
    limits = config["joint_limits"]
    if set(limits) != set(JOINTS):
        raise ValueError("INVALID_CONFIGURED_LIMITS")
    measured = np.asarray([limits[name] for name in JOINTS], dtype=float)
    if measured.shape != (4, 2) or not np.isfinite(measured).all() or np.any(measured[:, 0] >= measured[:, 1]) or np.any(measured[:, 0] < model.limits[:, 0]) or np.any(measured[:, 1] > model.limits[:, 1]):
        raise ValueError("LIMITS_MUST_NOT_EXCEED_REFERENCE_MODEL")
    model.limits = measured
    JointMotion(None, limits=model.limits_by_name, **config["monitor"])
    if set(config["driver"]["joint_order"]) != set(JOINTS):
        raise ValueError("DRIVER_JOINT_SET_MISMATCH")
    planner = GraspPlanner(model, WorkspaceCheck(**config["workspace"]),
                           GraspSettings(base_frame=config["frames"]["base"], **config["planning"]))
    driver_settings = DriverSettings(**config["driver"], commissioned=execute)
    observer = VisualEvidence(model, base_frame=config["frames"]["base"],
                              marker_to_grasp=config["planning"]["marker_to_grasp"],
                              finger_names=config["driver"]["finger_names"], **config["evidence"])
    return model, planner, driver_settings, observer


def measurement_time(source_stamp, *, ros_now, monotonic_now, max_age):
    if not all(math.isfinite(v) for v in (source_stamp, ros_now, monotonic_now, max_age)) or source_stamp <= 0 or max_age <= 0:
        raise ValueError("INVALID_SOURCE_TIME")
    age = ros_now-source_stamp
    if not 0 <= age <= max_age:
        raise ValueError("STALE_OR_FUTURE_SOURCE_TIME")
    return monotonic_now-age


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("--execution-check", action="store_true")
    args = parser.parse_args()
    config = json.loads(args.config.read_text(encoding="utf-8"))
    try:
        components(config, execute=args.execution_check)
    except (ValueError, KeyError, TypeError) as exc:
        print(json.dumps({"ready": False, "reason": str(exc), "missing": missing_fields(config)}, ensure_ascii=False, indent=2))
        return 1
    print(json.dumps({"ready": True, "scope": "configuration only, not physical validation"}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
