"""后处理单元测试：不依赖 ROS / OpenCV / OpenVINO。

运行：
    cd traffic_detection
    python3 -m unittest discover -s tests -v
"""

import unittest

import numpy as np

from traffic_detection.postprocess import decode
from traffic_detection.protocol import GREEN, NEGATIVE, RED, STOP_SIGN, class_name_to_code
from traffic_detection.types import PreprocessMeta

CLASS_NAMES = {0: "red_light", 1: "green_light", 2: "stop_sign"}


def make_meta(scale=1.0, pad_w=0, pad_h=0, orig_w=640, orig_h=640):
    return PreprocessMeta(
        scale=scale,
        pad_w=pad_w,
        pad_h=pad_h,
        resized_w=int(round(orig_w * scale)),
        resized_h=int(round(orig_h * scale)),
        orig_w=orig_w,
        orig_h=orig_h,
    )


def make_output(num_anchors=10):
    # [1, 4 + 3 classes, N]
    return np.zeros((1, 7, num_anchors), dtype=np.float32)


def set_anchor(output, index, cx, cy, w, h, class_scores):
    output[0, 0, index] = cx
    output[0, 1, index] = cy
    output[0, 2, index] = w
    output[0, 3, index] = h
    for class_id, score in enumerate(class_scores):
        output[0, 4 + class_id, index] = score


class TestDecode(unittest.TestCase):
    def test_basic_decode(self):
        output = make_output()
        set_anchor(output, 0, 320, 320, 100, 50, [0.9, 0.1, 0.0])

        dets = decode(output, make_meta(), CLASS_NAMES, conf_threshold=0.5)

        self.assertEqual(len(dets), 1)
        det = dets[0]
        self.assertEqual(det.class_name, "red_light")
        self.assertEqual(det.code, RED)
        self.assertAlmostEqual(det.confidence, 0.9, places=5)
        self.assertEqual(det.bbox, (270.0, 295.0, 370.0, 345.0))

    def test_letterbox_inverse(self):
        # 1280x720 原图 -> 640x640：scale=0.5，上下各 140 灰边
        output = make_output()
        set_anchor(output, 0, 320, 320, 100, 50, [0.0, 0.8, 0.0])

        dets = decode(
            output,
            make_meta(scale=0.5, pad_w=0, pad_h=140, orig_w=1280, orig_h=720),
            CLASS_NAMES,
            conf_threshold=0.5,
        )

        self.assertEqual(len(dets), 1)
        # cx=640, cy=360, w=200, h=100
        self.assertEqual(dets[0].bbox, (540.0, 310.0, 740.0, 410.0))
        self.assertEqual(dets[0].code, GREEN)

    def test_left_padding_inverse(self):
        # 竖图 -> 左右 pad：pad_w=80, scale=0.5
        output = make_output()
        set_anchor(output, 0, 100, 320, 40, 40, [0.0, 0.0, 0.9])

        dets = decode(
            output,
            make_meta(scale=0.5, pad_w=80, pad_h=0, orig_w=640, orig_h=1280),
            CLASS_NAMES,
            conf_threshold=0.5,
        )

        self.assertEqual(len(dets), 1)
        # x1 = (80 - 80) / 0.5 = 0; x2 = (120 - 80) / 0.5 = 80
        self.assertEqual(dets[0].bbox, (0.0, 600.0, 80.0, 680.0))
        self.assertEqual(dets[0].code, STOP_SIGN)

    def test_confidence_threshold(self):
        output = make_output()
        set_anchor(output, 0, 320, 320, 100, 50, [0.49, 0.0, 0.0])

        dets = decode(output, make_meta(), CLASS_NAMES, conf_threshold=0.5)
        self.assertEqual(dets, [])

    def test_nms_same_class(self):
        output = make_output()
        set_anchor(output, 0, 320, 320, 100, 50, [0.9, 0.0, 0.0])
        set_anchor(output, 1, 322, 322, 100, 50, [0.8, 0.0, 0.0])

        dets = decode(output, make_meta(), CLASS_NAMES, conf_threshold=0.5)
        self.assertEqual(len(dets), 1)
        self.assertAlmostEqual(dets[0].confidence, 0.9, places=5)

    def test_nms_is_per_class(self):
        # 同一位置，一个是红灯一个是绿灯：不应互相抑制
        output = make_output()
        set_anchor(output, 0, 320, 320, 100, 50, [0.9, 0.0, 0.0])
        set_anchor(output, 1, 320, 320, 100, 50, [0.0, 0.8, 0.0])

        dets = decode(output, make_meta(), CLASS_NAMES, conf_threshold=0.5)
        self.assertEqual(len(dets), 2)
        self.assertEqual({d.code for d in dets}, {RED, GREEN})

    def test_clip_to_image(self):
        output = make_output()
        set_anchor(output, 0, 10, 10, 100, 100, [0.9, 0.0, 0.0])

        dets = decode(output, make_meta(), CLASS_NAMES, conf_threshold=0.5)
        self.assertEqual(len(dets), 1)
        self.assertEqual(dets[0].bbox, (0.0, 0.0, 60.0, 60.0))

    def test_empty_scores(self):
        output = make_output()
        dets = decode(output, make_meta(), CLASS_NAMES, conf_threshold=0.5)
        self.assertEqual(dets, [])

    def test_bad_shape_raises(self):
        with self.assertRaises(ValueError):
            decode(np.zeros(7, dtype=np.float32), make_meta(), CLASS_NAMES)

    def test_class_name_mapping(self):
        self.assertEqual(class_name_to_code("red_light"), RED)
        self.assertEqual(class_name_to_code("RED"), RED)
        self.assertEqual(class_name_to_code("green_light"), GREEN)
        self.assertEqual(class_name_to_code("green"), GREEN)
        self.assertEqual(class_name_to_code("stop_sign"), STOP_SIGN)
        self.assertEqual(class_name_to_code("stop-sign"), STOP_SIGN)
        self.assertEqual(class_name_to_code("traffic_light"), NEGATIVE)


if __name__ == "__main__":
    unittest.main()
