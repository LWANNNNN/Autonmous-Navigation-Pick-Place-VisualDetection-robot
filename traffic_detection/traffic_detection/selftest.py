"""离线自检：不依赖 ROS，验证"模型能加载 + 单张图能推理"。

用法（在 traffic_detection/ 目录下）：
    python3 run.py --self-test --image /path/to/test.jpg
    python3 run.py --self-test --image test.jpg --save /tmp/annotated.jpg

没有 ROS 的笔记本上也可以跑，只要装了 openvino + opencv。
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Optional

import cv2
import numpy as np

from .config import AppConfig
from .draw import annotate
from .pipeline import DetectionPipeline
from .protocol import code_to_text


def run_self_test(
    cfg: AppConfig,
    image_path: Optional[str] = None,
    save_path: Optional[str] = None,
) -> int:
    if image_path:
        path = Path(image_path).expanduser()
        frame = cv2.imread(str(path))
        if frame is None:
            print(f"[FAIL] 读不到图片: {path}")
            return 2
        source = str(path)
    else:
        print("[WARN] 没有给 --image，使用一张灰色空图；只能验证模型加载和推理链路。")
        frame = np.full((480, 640, 3), 127, dtype=np.uint8)
        source = "<blank>"

    try:
        pipeline = DetectionPipeline(cfg)
    except Exception as exc:
        print(f"[FAIL] 模型加载失败: {exc}")
        return 2

    try:
        result = pipeline.run(frame)
    except Exception as exc:
        print(f"[FAIL] 推理失败: {exc}")
        return 2

    payload = {
        "image": source,
        "image_shape": [int(frame.shape[1]), int(frame.shape[0])],
        "model": str(cfg.model.path),
        "model_input": [pipeline.engine.input_w, pipeline.engine.input_h],
        "device": cfg.model.device,
        "class_names": {str(k): v for k, v in pipeline.class_names.items()},
        "preset": cfg.preset,
        "confidence_threshold": cfg.detection.confidence_threshold,
        "latency_ms": round(result.latency_ms, 2),
        "letterbox": {
            "scale": round(result.meta.scale, 6),
            "pad_w": result.meta.pad_w,
            "pad_h": result.meta.pad_h,
        },
        "raw_code": int(result.raw_code),
        "raw_name": code_to_text(result.raw_code),
        "detections": [d.to_dict() for d in result.detections],
    }
    print(json.dumps(payload, ensure_ascii=False, indent=2))

    if save_path:
        out = annotate(frame, result.detections, result.raw_code, result.latency_ms)
        Path(save_path).parent.mkdir(parents=True, exist_ok=True)
        if cv2.imwrite(str(save_path), out):
            print(f"[OK] 已保存标注图: {save_path}")
        else:
            print(f"[WARN] 标注图保存失败: {save_path}")
    return 0
