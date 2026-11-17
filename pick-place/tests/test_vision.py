import math
import unittest
import numpy as np

from pick_place.geometry import Pose, rigid, rotation_z
from pick_place.vision import Camera, ArucoLocator, depth_point, render_marker


class VisionTests(unittest.TestCase):
    def setUp(self):
        self.camera = Camera("camera_optical", 640, 480, [[800, 0, 320], [0, 800, 240], [0, 0, 1]], np.zeros(5))
        self.locator = ArucoLocator(self.camera, marker_size=.04, marker_id=7)
        self.truth = Pose("camera_optical", 1, rigid(rotation_z(.12) @ np.diag([1, -1, -1]), [.015, -.01, .4]))

    def test_actual_marker_detection_on_rendered_image(self):
        image = render_marker(self.camera, self.truth, marker_size=.04, marker_id=7)
        result = self.locator.detect(image, stamp=1)
        self.assertEqual(result.marker_id, 7)
        np.testing.assert_allclose(result.pose.matrix[:3, 3], self.truth.matrix[:3, 3], atol=.006)
        self.assertLess(result.reprojection_error_px, 1.5)

    def test_missing_marker_and_wrong_image_size(self):
        with self.assertRaisesRegex(ValueError, "TARGET_NOT_FOUND"):
            self.locator.detect(np.full((480, 640), 255, dtype=np.uint8), stamp=1)
        with self.assertRaisesRegex(ValueError, "SIZE"):
            self.locator.detect(np.full((240, 320), 255, dtype=np.uint8), stamp=1)

    def test_depth_units_and_invalid_samples(self):
        depth = np.full((480, 640), 500, dtype=np.uint16)
        point = depth_point(self.camera, depth, [400, 240], depth_scale=.001, depth_stamp=1,
                            image_stamp=1, max_skew=.02, depth_range=(.1, 2))
        np.testing.assert_allclose(point, [.05, 0, .5])
        depth[:] = 0
        with self.assertRaisesRegex(ValueError, "INVALID_DEPTH"):
            depth_point(self.camera, depth, [400, 240], depth_scale=.001, depth_stamp=1,
                        image_stamp=1, max_skew=.02, depth_range=(.1, 2))

    def test_depth_timestamp_mismatch(self):
        with self.assertRaisesRegex(ValueError, "TIME"):
            depth_point(self.camera, np.ones((480, 640)), [320, 240], depth_scale=1,
                        depth_stamp=1, image_stamp=2, max_skew=.02, depth_range=(.1, 2))
