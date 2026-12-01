"""配置加载：config/config.yaml + preset 覆盖 + 命令行覆盖。

所有可调参数都集中在 YAML 里，Python 代码不写死任何阈值。
"""

from __future__ import annotations

import copy
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional

try:
    import yaml
except ImportError as exc:  # pragma: no cover - 机器人上一定有 python3-yaml
    raise ImportError(
        "缺少 PyYAML。请安装：sudo apt install python3-yaml 或 python3 -m pip install pyyaml"
    ) from exc


PROJECT_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG_PATH = PROJECT_ROOT / "config" / "config.yaml"


class ConfigError(ValueError):
    """配置错误（启动时直接报出来，不要带着错配置跑）。"""


@dataclass
class ModelConfig:
    path: Path
    device: str = "CPU"
    num_threads: int = 2
    performance_hint: str = "LATENCY"


@dataclass
class CameraConfig:
    topic: str = "/camera/camera/color/image_raw"
    qos: str = "sensor_data"
    frame_timeout_sec: float = 1.0


@dataclass
class DetectionConfig:
    period_sec: float = 0.5
    confidence_threshold: float = 0.50
    nms_iou_threshold: float = 0.45
    max_detections: int = 30
    publish_annotated: bool = False


@dataclass
class DecisionConfig:
    window_size: int = 3
    min_red_frames: int = 1
    min_stop_frames: int = 1
    min_green_frames: int = 2
    any_red_priority: bool = True
    any_stop_priority: bool = True


@dataclass
class TopicConfig:
    state: str = "/traffic_detection/state"
    state_type: str = "int32"
    debug: str = "/traffic_detection/debug"
    image: str = "/traffic_detection/image_annotated"


@dataclass
class LoggingConfig:
    heartbeat_sec: float = 10.0


@dataclass
class AppConfig:
    preset: str
    config_path: Path
    model: ModelConfig
    camera: CameraConfig
    detection: DetectionConfig
    decision: DecisionConfig
    topics: TopicConfig
    logging: LoggingConfig


# ---------------------------------------------------------------------------
# 小工具
# ---------------------------------------------------------------------------


def _as_str(value: Any, key: str, default: str) -> str:
    if value is None:
        return default
    text = str(value).strip()
    if not text:
        raise ConfigError(f"{key} 不能为空")
    return text


def _as_float(value: Any, key: str, default: float) -> float:
    if value is None:
        return default
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{key} 必须是数字，当前是 {value!r}") from exc


def _as_int(value: Any, key: str, default: int) -> int:
    if value is None:
        return default
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise ConfigError(f"{key} 必须是整数，当前是 {value!r}") from exc


def _as_bool(value: Any, key: str, default: bool) -> bool:
    if value is None:
        return default
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ("1", "true", "yes", "on")
    return bool(value)


def _read_yaml(path: Path) -> Dict[str, Any]:
    try:
        with path.open("r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
    except FileNotFoundError as exc:
        raise ConfigError(f"配置文件不存在: {path}") from exc
    except yaml.YAMLError as exc:
        raise ConfigError(f"YAML 解析失败: {path}\n{exc}") from exc

    if data is None:
        raise ConfigError(f"配置文件是空的: {path}")
    if not isinstance(data, dict):
        raise ConfigError(f"配置文件顶层必须是 key: value 映射: {path}")
    return data


def _deep_merge(base: Dict[str, Any], override: Dict[str, Any]) -> Dict[str, Any]:
    result = copy.deepcopy(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _deep_merge(result[key], value)
        else:
            result[key] = copy.deepcopy(value)
    return result


def _section(raw: Dict[str, Any], name: str) -> Dict[str, Any]:
    value = raw.get(name, {})
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise ConfigError(f"{name} 必须是一个映射（缩进的 key: value）")
    return value


# ---------------------------------------------------------------------------
# 加载
# ---------------------------------------------------------------------------


def load_config(config_path: Optional[str] = None, preset: Optional[str] = None) -> AppConfig:
    """读取 YAML，应用 preset，返回强类型配置。

    优先级：命令行 --preset > config.yaml 的 preset > "custom"
    preset 只覆盖 detection / decision 两段；preset: custom 表示完全用 YAML 里的数值。
    """
    if config_path:
        path = Path(os.path.expanduser(str(config_path)))
        if not path.is_absolute():
            path = (Path.cwd() / path).resolve()
    else:
        path = DEFAULT_CONFIG_PATH

    raw = _read_yaml(path)

    selected = str(preset or raw.get("preset") or "custom").strip()
    base_sections = {
        "detection": _section(raw, "detection"),
        "decision": _section(raw, "decision"),
    }

    if selected.lower() == "custom":
        merged_sections = base_sections
    else:
        presets = raw.get("presets") or {}
        if not isinstance(presets, dict):
            raise ConfigError("presets 必须是映射")
        if selected not in presets:
            available = ", ".join(sorted(presets.keys())) or "（无）"
            raise ConfigError(f"未知预设 {selected!r}，可选: {available}, custom")
        preset_data = presets[selected] or {}
        if not isinstance(preset_data, dict):
            raise ConfigError(f"presets.{selected} 必须是映射")
        merged_sections = _deep_merge(base_sections, preset_data)

    model_raw = _section(raw, "model")
    camera_raw = _section(raw, "camera")
    detection_raw = merged_sections.get("detection", {})
    decision_raw = merged_sections.get("decision", {})
    topics_raw = _section(raw, "topics")
    logging_raw = _section(raw, "logging")

    model_path = Path(os.path.expanduser(_as_str(model_raw.get("path"), "model.path", "models/best_openvino_model")))
    if not model_path.is_absolute():
        model_path = (PROJECT_ROOT / model_path).resolve()

    cfg = AppConfig(
        preset=selected,
        config_path=path,
        model=ModelConfig(
            path=model_path,
            device=_as_str(model_raw.get("device"), "model.device", "CPU").upper(),
            num_threads=_as_int(model_raw.get("num_threads"), "model.num_threads", 2),
            performance_hint=_as_str(
                model_raw.get("performance_hint"), "model.performance_hint", "LATENCY"
            ).upper(),
        ),
        camera=CameraConfig(
            topic=_as_str(camera_raw.get("topic"), "camera.topic", "/camera/camera/color/image_raw"),
            qos=_as_str(camera_raw.get("qos"), "camera.qos", "sensor_data").lower(),
            frame_timeout_sec=_as_float(
                camera_raw.get("frame_timeout_sec"), "camera.frame_timeout_sec", 1.0
            ),
        ),
        detection=DetectionConfig(
            period_sec=_as_float(detection_raw.get("period_sec"), "detection.period_sec", 0.5),
            confidence_threshold=_as_float(
                detection_raw.get("confidence_threshold"), "detection.confidence_threshold", 0.5
            ),
            nms_iou_threshold=_as_float(
                detection_raw.get("nms_iou_threshold"), "detection.nms_iou_threshold", 0.45
            ),
            max_detections=_as_int(
                detection_raw.get("max_detections"), "detection.max_detections", 30
            ),
            publish_annotated=_as_bool(
                detection_raw.get("publish_annotated"), "detection.publish_annotated", False
            ),
        ),
        decision=DecisionConfig(
            window_size=_as_int(decision_raw.get("window_size"), "decision.window_size", 3),
            min_red_frames=_as_int(
                decision_raw.get("min_red_frames"), "decision.min_red_frames", 1
            ),
            min_stop_frames=_as_int(
                decision_raw.get("min_stop_frames"), "decision.min_stop_frames", 1
            ),
            min_green_frames=_as_int(
                decision_raw.get("min_green_frames"), "decision.min_green_frames", 2
            ),
            any_red_priority=_as_bool(
                decision_raw.get("any_red_priority"), "decision.any_red_priority", True
            ),
            any_stop_priority=_as_bool(
                decision_raw.get("any_stop_priority"), "decision.any_stop_priority", True
            ),
        ),
        topics=TopicConfig(
            state=_as_str(topics_raw.get("state"), "topics.state", "/traffic_detection/state"),
            state_type=_as_str(topics_raw.get("state_type"), "topics.state_type", "int32").lower(),
            debug=_as_str(topics_raw.get("debug"), "topics.debug", "/traffic_detection/debug"),
            image=_as_str(
                topics_raw.get("image"), "topics.image", "/traffic_detection/image_annotated"
            ),
        ),
        logging=LoggingConfig(
            heartbeat_sec=_as_float(
                logging_raw.get("heartbeat_sec"), "logging.heartbeat_sec", 10.0
            )
        ),
    )
    validate_config(cfg)
    return cfg


def validate_config(cfg: AppConfig) -> None:
    """把明显不合理的参数挡在启动阶段。"""
    if cfg.detection.period_sec <= 0:
        raise ConfigError("detection.period_sec 必须 > 0")
    if not 0.0 < cfg.detection.confidence_threshold <= 1.0:
        raise ConfigError("detection.confidence_threshold 必须在 (0, 1] 内")
    if not 0.0 <= cfg.detection.nms_iou_threshold <= 1.0:
        raise ConfigError("detection.nms_iou_threshold 必须在 [0, 1] 内")
    if cfg.detection.max_detections < 1:
        raise ConfigError("detection.max_detections 必须 >= 1")

    if cfg.decision.window_size < 1:
        raise ConfigError("decision.window_size 必须 >= 1")
    for key in ("min_red_frames", "min_stop_frames", "min_green_frames"):
        value = getattr(cfg.decision, key)
        if value < 1:
            raise ConfigError(f"decision.{key} 必须 >= 1")
        if value > cfg.decision.window_size:
            raise ConfigError(
                f"decision.{key}={value} 大于 window_size={cfg.decision.window_size}，该状态永远不可能成立"
            )

    if cfg.camera.qos not in ("sensor_data", "reliable"):
        raise ConfigError("camera.qos 只能是 sensor_data 或 reliable")
    if cfg.camera.frame_timeout_sec <= 0:
        raise ConfigError("camera.frame_timeout_sec 必须 > 0")

    if cfg.topics.state_type not in ("int32", "int8"):
        raise ConfigError("topics.state_type 只能是 int32 或 int8")
    if cfg.model.performance_hint not in ("LATENCY", "THROUGHPUT", "UNDEFINED"):
        raise ConfigError("model.performance_hint 只能是 LATENCY / THROUGHPUT / UNDEFINED")
    if cfg.logging.heartbeat_sec < 0:
        raise ConfigError("logging.heartbeat_sec 必须 >= 0")


def apply_overrides(
    cfg: AppConfig,
    *,
    image_topic: Optional[str] = None,
    state_topic: Optional[str] = None,
    state_type: Optional[str] = None,
    period_sec: Optional[float] = None,
    confidence_threshold: Optional[float] = None,
    device: Optional[str] = None,
    publish_annotated: Optional[bool] = None,
) -> AppConfig:
    """命令行覆盖（方便现场做 A/B，不必改 YAML）。"""
    if image_topic:
        cfg.camera.topic = str(image_topic)
    if state_topic:
        cfg.topics.state = str(state_topic)
    if state_type:
        cfg.topics.state_type = str(state_type).lower()
    if period_sec is not None:
        cfg.detection.period_sec = float(period_sec)
    if confidence_threshold is not None:
        cfg.detection.confidence_threshold = float(confidence_threshold)
    if device:
        cfg.model.device = str(device).upper()
    if publish_annotated is not None:
        cfg.detection.publish_annotated = bool(publish_annotated)
    validate_config(cfg)
    return cfg


def list_presets(config_path: Optional[str] = None) -> List[str]:
    path = DEFAULT_CONFIG_PATH
    if config_path:
        candidate = Path(os.path.expanduser(str(config_path)))
        path = candidate if candidate.is_absolute() else (Path.cwd() / candidate).resolve()
    raw = _read_yaml(path)
    presets = raw.get("presets") or {}
    if not isinstance(presets, dict):
        raise ConfigError("presets 必须是映射")
    return sorted(presets.keys())


def to_dict(cfg: AppConfig) -> Dict[str, Any]:
    """给 --show-config 用的可序列化视图。"""
    return {
        "preset": cfg.preset,
        "config_path": str(cfg.config_path),
        "model": {
            "path": str(cfg.model.path),
            "device": cfg.model.device,
            "num_threads": cfg.model.num_threads,
            "performance_hint": cfg.model.performance_hint,
        },
        "camera": {
            "topic": cfg.camera.topic,
            "qos": cfg.camera.qos,
            "frame_timeout_sec": cfg.camera.frame_timeout_sec,
        },
        "detection": {
            "period_sec": cfg.detection.period_sec,
            "confidence_threshold": cfg.detection.confidence_threshold,
            "nms_iou_threshold": cfg.detection.nms_iou_threshold,
            "max_detections": cfg.detection.max_detections,
            "publish_annotated": cfg.detection.publish_annotated,
        },
        "decision": {
            "window_size": cfg.decision.window_size,
            "min_red_frames": cfg.decision.min_red_frames,
            "min_stop_frames": cfg.decision.min_stop_frames,
            "min_green_frames": cfg.decision.min_green_frames,
            "any_red_priority": cfg.decision.any_red_priority,
            "any_stop_priority": cfg.decision.any_stop_priority,
        },
        "topics": {
            "state": cfg.topics.state,
            "state_type": cfg.topics.state_type,
            "debug": cfg.topics.debug,
            "image": cfg.topics.image,
        },
        "logging": {"heartbeat_sec": cfg.logging.heartbeat_sec},
    }
