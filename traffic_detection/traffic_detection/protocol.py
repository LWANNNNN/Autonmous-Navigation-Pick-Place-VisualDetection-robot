"""检测结果编码协议。

导航侧只需要认识 4 个整数：

    0 = NEGATIVE  视野里没有红绿灯 / stop sign（不等于"可以走"）
    1 = GREEN     绿灯
    2 = RED       红灯
    3 = STOP_SIGN 停止牌

主话题默认是 std_msgs/Int32: /traffic_detection/state
如果导航同学想要 std_msgs/Int8，把 config.yaml 的 topics.state_type 改成 int8 即可，
代码里不需要动（见 ros_node.py 的 STATE_MSG_TYPES）。
"""

from __future__ import annotations

from typing import Dict

NEGATIVE = 0
GREEN = 1
RED = 2
STOP_SIGN = 3

CODE_TO_NAME: Dict[int, str] = {
    NEGATIVE: "negative",
    GREEN: "green",
    RED: "red",
    STOP_SIGN: "stop_sign",
}

NAME_TO_CODE: Dict[str, int] = {v: k for k, v in CODE_TO_NAME.items()}


def code_to_text(code: int) -> str:
    """把整数编码转成人类可读字符串（日志 / JSON 用）。"""
    return CODE_TO_NAME.get(int(code), "unknown")


def class_name_to_code(name: str) -> int:
    """把模型类别名映射成 0/1/2/3。

    用子串匹配而不是精确匹配，是为了兼容以后换模型时的命名差异，例如：
    red_light / red / traffic_light_red -> 2
    green_light / green / go            -> 1
    stop_sign / stop-sign / stopsign    -> 3
    """
    text = str(name).strip().lower()
    if "red" in text:
        return RED
    if "green" in text:
        return GREEN
    if "stop" in text:
        return STOP_SIGN
    return NEGATIVE
