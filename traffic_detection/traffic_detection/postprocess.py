"""YOLOv8 原始输出 -> 检测框。

模型（models/best_openvino_model/best.xml）的输出是 [1, 7, 8400]：
    前 4 个通道 = cx, cy, w, h（已经是 640x640 输入图的像素单位）
    后 3 个通道 = red_light / green_light / stop_sign 的 sigmoid 概率
    没有内嵌 NMS，所以必须在这里做阈值过滤和 NMS。
"""

from __future__ import annotations

from typing import Dict, List, Sequence

import numpy as np

from .protocol import class_name_to_code
from .types import Detection, PreprocessMeta


def nms(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float = 0.45) -> List[int]:
    """单类别 NMS，返回保留框的局部下标。"""
    if boxes.size == 0:
        return []

    x1 = boxes[:, 0]
    y1 = boxes[:, 1]
    x2 = boxes[:, 2]
    y2 = boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)

    order = scores.argsort()[::-1]
    keep: List[int] = []

    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break

        rest = order[1:]
        xx1 = np.maximum(x1[i], x1[rest])
        yy1 = np.maximum(y1[i], y1[rest])
        xx2 = np.minimum(x2[i], x2[rest])
        yy2 = np.minimum(y2[i], y2[rest])

        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        union = areas[i] + areas[rest] - inter
        # 分母加 eps，避免裁剪后零面积框产生 0/0 = NaN
        iou = inter / np.maximum(union, 1e-9)

        order = rest[iou <= iou_threshold]

    return keep


def decode(
    output: np.ndarray,
    meta: PreprocessMeta,
    class_names: Dict[int, str],
    conf_threshold: float = 0.5,
    iou_threshold: float = 0.45,
    max_detections: int = 30,
) -> List[Detection]:
    """把模型原始输出解码成 Detection 列表。"""
    pred = np.asarray(output, dtype=np.float32)
    if pred.ndim == 3:
        pred = pred[0]
    if pred.ndim != 2:
        raise ValueError(f"无法解析模型输出形状: {pred.shape}")

    # [7, 8400] -> [8400, 7]
    if pred.shape[0] < pred.shape[1]:
        pred = pred.T
    if pred.shape[1] < 5:
        return []

    boxes = pred[:, :4]
    scores = pred[:, 4:]
    if scores.ndim == 1:
        scores = scores[:, None]

    class_ids_all = np.argmax(scores, axis=1)
    conf_all = scores[np.arange(scores.shape[0]), class_ids_all]

    mask = conf_all >= float(conf_threshold)
    if not np.any(mask):
        return []

    boxes = boxes[mask]
    conf = conf_all[mask]
    class_ids = class_ids_all[mask]

    # cx, cy, w, h -> x1, y1, x2, y2（先去 pad，再除以 scale）
    cx = boxes[:, 0]
    cy = boxes[:, 1]
    bw = boxes[:, 2]
    bh = boxes[:, 3]

    x1 = (cx - bw / 2.0 - meta.pad_w) / meta.scale
    y1 = (cy - bh / 2.0 - meta.pad_h) / meta.scale
    x2 = (cx + bw / 2.0 - meta.pad_w) / meta.scale
    y2 = (cy + bh / 2.0 - meta.pad_h) / meta.scale

    # 裁剪到原图边界
    x1 = np.clip(x1, 0.0, float(meta.orig_w))
    y1 = np.clip(y1, 0.0, float(meta.orig_h))
    x2 = np.clip(x2, 0.0, float(meta.orig_w))
    y2 = np.clip(y2, 0.0, float(meta.orig_h))

    # 丢掉裁剪后面积为 0 的框
    valid = (x2 - x1 > 0.0) & (y2 - y1 > 0.0)
    if not np.any(valid):
        return []
    x1, y1, x2, y2 = x1[valid], y1[valid], x2[valid], y2[valid]
    conf, class_ids = conf[valid], class_ids[valid]

    # 按类别分别做 NMS，避免红灯/绿灯框互相抑制
    keep_global: List[int] = []
    boxes_xyxy = np.stack([x1, y1, x2, y2], axis=1)
    for cid in np.unique(class_ids):
        idx = np.flatnonzero(class_ids == cid)
        kept_local = nms(boxes_xyxy[idx], conf[idx], iou_threshold)
        keep_global.extend(idx[kept_local].tolist())

    # 置信度从高到低，最多保留 max_detections 个
    keep_global.sort(key=lambda i: float(conf[i]), reverse=True)
    keep_global = keep_global[: max(0, int(max_detections))]

    detections: List[Detection] = []
    for i in keep_global:
        cid = int(class_ids[i])
        name = class_names.get(cid, str(cid))
        detections.append(
            Detection(
                class_id=cid,
                class_name=name,
                confidence=float(conf[i]),
                x1=float(x1[i]),
                y1=float(y1[i]),
                x2=float(x2[i]),
                y2=float(y2[i]),
                code=class_name_to_code(name),
            )
        )
    return detections


def top_detections(detections: Sequence[Detection], limit: int = 5) -> List[Detection]:
    """调试用：按置信度取前 limit 个。"""
    return sorted(detections, key=lambda d: d.confidence, reverse=True)[:limit]
