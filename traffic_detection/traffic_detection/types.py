"""共享数据结构。

这个模块刻意不 import ROS / OpenCV / OpenVINO，
这样后处理、决策逻辑可以脱离机器人环境做单元测试。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple


@dataclass(frozen=True)
class PreprocessMeta:
    """letterbox 预处理的反变换参数。

    original 坐标 = (padded 坐标 - pad) / scale
    """

    scale: float
    pad_w: int
    pad_h: int
    resized_w: int
    resized_h: int
    orig_w: int
    orig_h: int


@dataclass
class Detection:
    """一个检测框（坐标已经还原到原始图像像素）。"""

    class_id: int
    class_name: str
    confidence: float
    x1: float
    y1: float
    x2: float
    y2: float
    code: int  # 0=negative, 1=green, 2=red, 3=stop sign

    @property
    def bbox(self) -> Tuple[float, float, float, float]:
        return (self.x1, self.y1, self.x2, self.y2)

    def to_dict(self) -> dict:
        return {
            "class_id": int(self.class_id),
            "class_name": self.class_name,
            "confidence": round(float(self.confidence), 4),
            "code": int(self.code),
            "bbox": [round(float(v), 1) for v in self.bbox],
        }
