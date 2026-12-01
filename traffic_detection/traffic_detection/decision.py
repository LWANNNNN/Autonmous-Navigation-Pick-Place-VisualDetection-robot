"""单帧分类 + 多帧投票。

设计目标：让导航侧拿到稳定的 0/1/2/3，而不是每 0.5 秒跳变的原始结果。

单帧 raw 规则（可通过 config 的 decision.any_r* 开关调整）：
    - 只要有 red_light 超过阈值 -> 2（红灯优先，宁可误停）
    - 否则只要有 stop_sign    -> 3
    - 否则取置信度最高的框
    - 没有框 -> 0

多帧规则：
    在最近 window_size 次检测里数票：
        red  >= min_red_frames    -> 2
        stop >= min_stop_frames   -> 3
        green>= min_green_frames  -> 1
        否则                       -> 0
    红灯/停止牌票数不够时不会被单帧绿色"顶掉"，避免闪一下绿灯就起步。
"""

from __future__ import annotations

from collections import deque
from typing import Deque, List, Sequence

from .protocol import GREEN, NEGATIVE, RED, STOP_SIGN
from .types import Detection


def raw_code_from_detections(
    detections: Sequence[Detection],
    any_red_priority: bool = True,
    any_stop_priority: bool = True,
) -> int:
    """把当前帧的检测框压缩成一个 0/1/2/3。"""
    if not detections:
        return NEGATIVE

    if any_red_priority and any(d.code == RED for d in detections):
        return RED
    if any_stop_priority and any(d.code == STOP_SIGN for d in detections):
        return STOP_SIGN

    best = max(detections, key=lambda d: d.confidence)
    return int(best.code)


class DecisionFilter:
    """滑动窗口投票器。"""

    def __init__(
        self,
        window_size: int = 3,
        min_red_frames: int = 1,
        min_stop_frames: int = 1,
        min_green_frames: int = 2,
    ) -> None:
        self.window_size = max(1, int(window_size))
        self.min_red_frames = max(1, int(min_red_frames))
        self.min_stop_frames = max(1, int(min_stop_frames))
        self.min_green_frames = max(1, int(min_green_frames))
        self._window: Deque[int] = deque(maxlen=self.window_size)

    @property
    def window(self) -> List[int]:
        return list(self._window)

    def reset(self) -> None:
        self._window.clear()

    def update(self, raw_code: int) -> int:
        """追加一帧的 raw 结果，返回滤波后的状态。"""
        code = int(raw_code)
        if code not in (NEGATIVE, GREEN, RED, STOP_SIGN):
            code = NEGATIVE
        self._window.append(code)

        if self._window.count(RED) >= self.min_red_frames:
            return RED
        if self._window.count(STOP_SIGN) >= self.min_stop_frames:
            return STOP_SIGN
        if self._window.count(GREEN) >= self.min_green_frames:
            return GREEN
        return NEGATIVE


def is_stop_state(code: int) -> bool:
    """给导航侧参考：2/3 表示必须停车。"""
    return int(code) in (RED, STOP_SIGN)
