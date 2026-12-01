"""letterbox 预处理：BGR 原图 -> 模型输入张量。"""

from __future__ import annotations

from typing import Tuple

import cv2
import numpy as np

from .types import PreprocessMeta


def letterbox(
    image: np.ndarray,
    new_shape: Tuple[int, int],
    color: Tuple[int, int, int] = (114, 114, 114),
) -> Tuple[np.ndarray, PreprocessMeta]:
    """等比缩放 + 居中灰边填充，和 Ultralytics 的 LetterBox 一致。

    Returns:
        padded: (new_h, new_w, 3) uint8，BGR
        meta:   反变换参数
    """
    if image is None or image.size == 0:
        raise ValueError("输入图像为空")

    orig_h, orig_w = image.shape[:2]
    new_h, new_w = int(new_shape[0]), int(new_shape[1])

    # 等比缩放比例
    scale = min(new_h / orig_h, new_w / orig_w)
    resized_w = max(1, int(round(orig_w * scale)))
    resized_h = max(1, int(round(orig_h * scale)))

    resized = cv2.resize(image, (resized_w, resized_h), interpolation=cv2.INTER_LINEAR)

    pad_w_total = (new_w - resized_w) / 2.0
    pad_h_total = (new_h - resized_h) / 2.0
    # 与 Ultralytics 一致：round(x - 0.1) 决定左侧/上侧 pad
    pad_w = int(round(pad_w_total - 0.1))
    pad_h = int(round(pad_h_total - 0.1))
    pad_w = max(0, pad_w)
    pad_h = max(0, pad_h)

    padded = np.full((new_h, new_w, 3), color, dtype=np.uint8)
    padded[pad_h : pad_h + resized_h, pad_w : pad_w + resized_w] = resized

    meta = PreprocessMeta(
        scale=float(scale),
        pad_w=pad_w,
        pad_h=pad_h,
        resized_w=resized_w,
        resized_h=resized_h,
        orig_w=int(orig_w),
        orig_h=int(orig_h),
    )
    return padded, meta


def to_tensor(padded_bgr: np.ndarray) -> np.ndarray:
    """BGR(HWC, uint8) -> RGB CHW float32 /255，并加 batch 维。"""
    rgb = cv2.cvtColor(padded_bgr, cv2.COLOR_BGR2RGB)
    tensor = rgb.astype(np.float32) / 255.0
    tensor = np.transpose(tensor, (2, 0, 1))[None, ...]
    return np.ascontiguousarray(tensor)


def preprocess(
    image_bgr: np.ndarray,
    input_size: Tuple[int, int],
) -> Tuple[np.ndarray, PreprocessMeta]:
    """一步完成 letterbox + 归一化 + HWC->CHW。"""
    padded, meta = letterbox(image_bgr, input_size)
    return to_tensor(padded), meta
