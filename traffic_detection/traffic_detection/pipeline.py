"""把预处理、推理、后处理、单帧决策串起来。

ROS 节点和离线 self-test 共用这一层，避免两套逻辑走偏。
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

try:
    import yaml
except ImportError:  # pragma: no cover
    yaml = None  # type: ignore

from .config import AppConfig
from .decision import raw_code_from_detections
from .engine import OpenVINOEngine
from .postprocess import decode
from .preprocess import preprocess
from .types import Detection, PreprocessMeta

DEFAULT_CLASS_NAMES: Dict[int, str] = {
    0: "red_light",
    1: "green_light",
    2: "stop_sign",
}


@dataclass
class PipelineResult:
    detections: List[Detection]
    raw_code: int
    latency_ms: float
    meta: PreprocessMeta
    frame_shape: Tuple[int, int]  # (h, w)


def load_class_names(model_path: Path) -> Dict[int, str]:
    """优先读模型目录里的 metadata.yaml；读不到就用 3 类默认名。"""
    base = model_path if model_path.is_dir() else model_path.parent
    meta_file = base / "metadata.yaml"
    if yaml is not None and meta_file.exists():
        try:
            data = yaml.safe_load(meta_file.read_text(encoding="utf-8")) or {}
            names = data.get("names") or {}
            parsed = {int(key): str(value) for key, value in names.items()}
            if parsed:
                return parsed
        except Exception:
            pass
    return dict(DEFAULT_CLASS_NAMES)


class DetectionPipeline:
    def __init__(self, cfg: AppConfig) -> None:
        self.cfg = cfg
        self.engine = OpenVINOEngine(
            model_path=cfg.model.path,
            device=cfg.model.device,
            num_threads=cfg.model.num_threads,
            performance_hint=cfg.model.performance_hint,
        )
        self.class_names = load_class_names(cfg.model.path)

    def run(self, frame_bgr: np.ndarray) -> PipelineResult:
        start = time.perf_counter()

        tensor, meta = preprocess(frame_bgr, self.engine.input_size)
        output = self.engine.infer(tensor)
        detections = decode(
            output,
            meta=meta,
            class_names=self.class_names,
            conf_threshold=self.cfg.detection.confidence_threshold,
            iou_threshold=self.cfg.detection.nms_iou_threshold,
            max_detections=self.cfg.detection.max_detections,
        )
        raw_code = raw_code_from_detections(
            detections,
            any_red_priority=self.cfg.decision.any_red_priority,
            any_stop_priority=self.cfg.decision.any_stop_priority,
        )

        latency_ms = (time.perf_counter() - start) * 1000.0
        height, width = frame_bgr.shape[:2]
        return PipelineResult(
            detections=detections,
            raw_code=raw_code,
            latency_ms=latency_ms,
            meta=meta,
            frame_shape=(int(height), int(width)),
        )
