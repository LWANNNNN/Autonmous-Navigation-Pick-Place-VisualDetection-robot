"""决策/投票单元测试。"""

import unittest

from traffic_detection.decision import DecisionFilter, is_stop_state, raw_code_from_detections
from traffic_detection.protocol import GREEN, NEGATIVE, RED, STOP_SIGN
from traffic_detection.types import Detection


def det(code, confidence=0.9, name="x"):
    return Detection(
        class_id=0,
        class_name=name,
        confidence=confidence,
        x1=0.0,
        y1=0.0,
        x2=10.0,
        y2=10.0,
        code=code,
    )


class TestRawCode(unittest.TestCase):
    def test_empty(self):
        self.assertEqual(raw_code_from_detections([]), NEGATIVE)

    def test_single(self):
        self.assertEqual(raw_code_from_detections([det(GREEN)]), GREEN)
        self.assertEqual(raw_code_from_detections([det(RED)]), RED)
        self.assertEqual(raw_code_from_detections([det(STOP_SIGN)]), STOP_SIGN)

    def test_red_beats_higher_confidence_green(self):
        dets = [det(GREEN, 0.95), det(RED, 0.55)]
        self.assertEqual(raw_code_from_detections(dets, any_red_priority=True), RED)
        # 关掉红灯优先时退回 top-1
        self.assertEqual(raw_code_from_detections(dets, any_red_priority=False), GREEN)

    def test_stop_beats_higher_confidence_green(self):
        dets = [det(GREEN, 0.95), det(STOP_SIGN, 0.55)]
        self.assertEqual(raw_code_from_detections(dets, any_stop_priority=True), STOP_SIGN)

    def test_red_beats_stop(self):
        dets = [det(STOP_SIGN, 0.95), det(RED, 0.55)]
        self.assertEqual(raw_code_from_detections(dets), RED)


class TestDecisionFilter(unittest.TestCase):
    def test_red_needs_one_frame(self):
        f = DecisionFilter(window_size=3, min_red_frames=1, min_stop_frames=1, min_green_frames=2)
        self.assertEqual(f.update(RED), RED)
        self.assertEqual(f.update(NEGATIVE), RED)   # 窗口 [2,0]
        self.assertEqual(f.update(NEGATIVE), RED)   # 窗口 [2,0,0]
        self.assertEqual(f.update(NEGATIVE), NEGATIVE)  # 红帧滑出窗口

    def test_green_needs_two_frames(self):
        f = DecisionFilter(window_size=3, min_red_frames=1, min_stop_frames=1, min_green_frames=2)
        self.assertEqual(f.update(GREEN), NEGATIVE)  # 只有 1 帧绿
        self.assertEqual(f.update(GREEN), GREEN)     # 2 帧绿
        self.assertEqual(f.update(NEGATIVE), GREEN)  # 窗口 [1,1,0]
        self.assertEqual(f.update(NEGATIVE), NEGATIVE)  # 窗口 [1,0,0]

    def test_stop_sign(self):
        f = DecisionFilter(window_size=3, min_red_frames=1, min_stop_frames=1, min_green_frames=2)
        self.assertEqual(f.update(STOP_SIGN), STOP_SIGN)
        self.assertEqual(f.update(STOP_SIGN), STOP_SIGN)
        self.assertEqual(f.update(GREEN), STOP_SIGN)  # stop 仍在窗口里
        self.assertEqual(f.update(GREEN), STOP_SIGN)
        self.assertEqual(f.update(GREEN), GREEN)

    def test_green_blocked_by_red_in_window(self):
        f = DecisionFilter(window_size=3, min_red_frames=1, min_stop_frames=1, min_green_frames=1)
        f.update(RED)
        self.assertEqual(f.update(GREEN), RED)
        self.assertEqual(f.update(GREEN), RED)
        self.assertEqual(f.update(GREEN), GREEN)

    def test_invalid_code_treated_as_negative(self):
        f = DecisionFilter(window_size=2, min_red_frames=1, min_stop_frames=1, min_green_frames=1)
        self.assertEqual(f.update(99), NEGATIVE)
        self.assertEqual(f.window, [NEGATIVE])

    def test_window_is_bounded(self):
        f = DecisionFilter(window_size=3, min_red_frames=1, min_stop_frames=1, min_green_frames=1)
        for _ in range(10):
            f.update(RED)
        self.assertEqual(f.window, [RED, RED, RED])

    def test_is_stop_state(self):
        self.assertTrue(is_stop_state(RED))
        self.assertTrue(is_stop_state(STOP_SIGN))
        self.assertFalse(is_stop_state(GREEN))
        self.assertFalse(is_stop_state(NEGATIVE))


if __name__ == "__main__":
    unittest.main()
