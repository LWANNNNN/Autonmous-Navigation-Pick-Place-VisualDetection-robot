"""在图像上画检测框和当前状态（只用于调试/录制，关闭可省 CPU）。"""

from __future__ import annotations

from typing import Optional, Sequence

import cv2
import numpy as np

from .protocol import CODE_TO_NAME, GREEN, NEGATIVE, RED, STOP_SIGN
from .types import Detection

_COLORS = {
    RED: (0, 0, 255),
    GREEN: (0, 200, 0),
    STOP_SIGN: (255, 0, 0),
    NEGATIVE: (160, 160, 160),
}


def _draw_label(image: np.ndarray, text: str, org: tuple, color: tuple) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.5
    thickness = 1
    (text_w, text_h), baseline = cv2.getTextSize(text, font, scale, thickness)
    x, y = int(org[0]), int(org[1])
    cv2.rectangle(
        image,
        (x, y - text_h - baseline - 4),
        (x + text_w + 4, y),
        color,
        -1,
    )
    cv2.putText(
        image,
        text,
        (x + 2, y - baseline - 2),
        font,
        scale,
        (255, 255, 255),
        thickness,
        cv2.LINE_AA,
    )


def annotate(
    frame_bgr: np.ndarray,
    detections: Sequence[Detection],
    state: int,
    latency_ms: Optional[float] = None,
    raw_code: Optional[int] = None,
) -> np.ndarray:
    image = frame_bgr.copy()
    color = _COLORS.get(int(state), (160, 160, 160))

    for det in detections:
        x1, y1, x2, y2 = (int(round(v)) for v in det.bbox)
        det_color = _COLORS.get(int(det.code), (200, 200, 200))
        cv2.rectangle(image, (x1, y1), (x2, y2), det_color, 2)
        _draw_label(
            image,
            f"{det.class_name} {det.confidence:.2f}",
            (x1, max(y1 - 2, 12)),
            det_color,
        )

    text = f"STATE={int(state)}({CODE_TO_NAME.get(int(state), '?')})"
    if raw_code is not None and int(raw_code) != int(state):
        text += f" raw={int(raw_code)}"
    if latency_ms is not None:
        text += f" {latency_ms:.0f}ms"
    _draw_label(image, text, (8, 24), color)
    return image
