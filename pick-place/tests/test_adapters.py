import copy
import json
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from pick_place.calibration import calibrate
from pick_place.configuration import components, measurement_time
from pick_place.evidence import VisualEvidence
from pick_place.geometry import Pose, rigid
from pick_place.interbotix import DriverSettings, InterbotixBackend
from pick_place.kinematics import PX100, JOINTS
from pick_place.motion import Feedback
from pick_place.offline import build_system
from pick_place.perception_demo import scene
from pick_place.ros_nodes import image_to_bgr, navigation_allowed
from pick_place.task import Observation


def synthetic_config():
    """Test fixture only; never export these invented values to a robot."""
    cfg = json.loads((Path(__file__).resolve().parents[1]/'configs/robot.template.json').read_text())
    cfg['commissioning'].update(calibration_id='SYNTHETIC', robot_id='NO_ROBOT')
    cfg.update(model_variant='standard', joint_limits=PX100().limits_by_name,
               carry_position=[.13, 0, .14], carry_pitch=.8, place_position=[.13, -.03, .06])
    cfg['vision'].update(marker_size=.04, marker_id=7)
    cfg['planning'].update(marker_to_grasp=[0, 0, -.015], clearance=.025, object_width=.03,
                           gripper_opening=.06, width_margin=.004, yaw_tolerance=.26, tilt_tolerance=.17)
    cfg['workspace'].update(floor_z=0, link_radius=.006)
    cfg['monitor'].update(tolerance=.01)
    cfg['driver'].update(open_command=100, close_command=-100, open_finish_command=0,
                         close_hold_command=-30, stop_hold_command=-20, open_gap_min=.05,
                         close_gap_max=.04, arm_still_tolerance=.005, finger_still_tolerance=.001)
    cfg['evidence'].update(loaded_gap=[.02, .04], open_gap_min=.05, empty_gap_max=.01,
                           hold_distance=.015, empty_distance=.04, place_low=[.1, -.05, .04],
                           place_high=[.16, .05, .08], linear_stop=.01, angular_stop=.01)
    return cfg


class DriverTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        self.groups, self.singles = [], []
        settings = dict(synthetic_config()['driver'])
        settings.update(settle_time=.02, stop_timeout=.1)
        self.backend = InterbotixBackend(DriverSettings(**settings, commissioned=True),
            publish_group=lambda name, values: self.groups.append((name, values)),
            publish_single=lambda name, value: self.singles.append((name, value)), clock=lambda: self.now)
        self.sample()

    def sample(self, delta=0, gap=.06, arm=0):
        self.now += delta
        self.backend.ingest([*JOINTS, 'left_finger', 'right_finger'],
                            [arm]*4+[gap/2, -gap/2], stamp=self.now)

    def test_ordered_group_and_commissioning_gate(self):
        self.backend.command_joints(dict(reversed(list(zip(JOINTS, [.1, .2, .3, .4])))))
        self.assertEqual(self.groups, [('arm', [.1, .2, .3, .4])])
        self.backend.settings.commissioned = False
        with self.assertRaisesRegex(RuntimeError, 'NOT_COMMISSIONED'):
            self.backend.command_joints(dict.fromkeys(JOINTS, 0))
        self.assertEqual(len(self.groups), 1)

    def test_stale_future_duplicate_and_missing_feedback(self):
        with self.assertRaises(ValueError):
            self.backend.ingest(JOINTS, [0]*4, stamp=self.now)
        old = self.backend.read_feedback()
        self.sample(gap=.03)
        self.assertEqual(self.backend.read_feedback(), old)
        with self.assertRaisesRegex(ValueError, 'FUTURE'):
            self.backend.ingest(old.names, old.positions, stamp=self.now+1)
        self.now += 1
        with self.assertRaisesRegex(ValueError, 'NO_FRESH'):
            self.backend.read_feedback()

    def test_gripper_needs_new_stationary_feedback_and_sends_hold_once(self):
        self.backend.command_gripper('CLOSE', 'g1')
        self.assertFalse(self.backend.read_gripper().motion_done)
        for _ in range(5):
            self.sample(.02, gap=.03)
        result = self.backend.read_gripper()
        self.assertTrue(result.motion_done)
        self.assertEqual(result.command_id, 'g1')
        self.assertEqual(self.singles[-1], ('gripper', -30))
        count = len(self.singles)
        self.backend.read_gripper()
        self.assertEqual(len(self.singles), count)

    def test_cached_feedback_cannot_confirm_stop(self):
        for _ in range(4):
            self.sample(.02)
        self.assertFalse(self.backend.stop_motion())
        self.assertFalse(self.backend.stop_gripper())

    def test_new_stationary_feedback_confirms_stop(self):
        published = threading.Event()
        self.backend.publish_group = lambda *args: published.set()
        def feed():
            published.wait(1)
            for _ in range(7):
                time.sleep(.005)
                self.sample(.02)
        worker = threading.Thread(target=feed)
        worker.start()
        try:
            self.assertTrue(self.backend.stop_motion())
        finally:
            worker.join(1)
        self.assertFalse(worker.is_alive())

    def test_slow_drift_does_not_accumulate_stationary_time(self):
        for i in range(1, 20):
            self.sample(.01, arm=i*.003)
            since = self.backend.arm_stationary_since
            self.assertTrue(since is None or self.now-since < .02)


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        self.cfg = synthetic_config()
        self.model, _, _, self.observer = components(self.cfg)
        self.q = self.model.ik([.13, 0, .14], .8)[0]
        self.tcp = self.model.fk(self.q)[:3, 3]
        for stamp in np.arange(.6, 1.01, .1):
            self.observer.update_base(stamp=float(stamp), linear=[0]*3, angular=[0]*3)

    def evidence(self, point, gap=.03, stamp=1):
        self.observer.feedback = Feedback((*JOINTS, 'left_finger', 'right_finger'), (*self.q, gap/2, -gap/2), stamp)
        self.observer.target = Pose(self.cfg['frames']['base'], stamp,
                                    rigid(translation=np.asarray(point)-[0, 0, -.015]))
        return self.observer.observe()

    def test_hold_requires_matching_visual_position_and_loaded_gap(self):
        self.assertEqual(self.evidence(self.tcp).holding, 'HOLDING')
        self.assertEqual(self.evidence(self.tcp, gap=.005).holding, 'UNKNOWN')
        self.assertEqual(self.evidence(self.tcp+[.06, 0, 0]).holding, 'UNKNOWN')

    def test_empty_and_in_region_after_retreat(self):
        result = self.evidence([.13, -.03, .06], gap=.06)
        self.assertEqual(result.holding, 'EMPTY')
        self.assertTrue(result.placed)
        self.assertTrue(result.base_stationary)
        self.assertFalse(self.evidence([.3, 0, .06], gap=.06).placed)

    def test_stale_source_is_not_retimestamped(self):
        self.evidence(self.tcp)
        self.observer.target = Pose(self.cfg['frames']['base'], .5, rigid(translation=self.tcp))
        result = self.observer.observe()
        self.assertEqual(result.received_at, .5)
        self.assertEqual(result.holding, 'UNKNOWN')
        self.observer.target = None
        with self.assertRaisesRegex(ValueError, 'MISSING'):
            self.observer.observe()

    def test_odometry_gap_and_motion_reset_dwell(self):
        self.observer.update_base(stamp=1.5, linear=[0]*3, angular=[0]*3)
        self.assertFalse(self.observer.base_sample[1])
        self.observer.update_base(stamp=1.6, linear=[.1, 0, 0], angular=[0]*3)
        self.assertFalse(self.observer.base_sample[1])


class BoundaryTests(unittest.TestCase):
    def test_configuration_preview_and_execution_gate(self):
        cfg = synthetic_config()
        self.assertFalse(components(cfg)[2].commissioned)
        with self.assertRaisesRegex(ValueError, 'COMMISSIONING'):
            components(cfg, execute=True)
        cfg['commissioning'].update(hardware_verified=True, path_reviewed=True)
        self.assertTrue(components(cfg, execute=True)[2].commissioned)
        cfg['joint_limits']['waist'] = [-20, 20]
        with self.assertRaisesRegex(ValueError, 'LIMITS'):
            components(cfg)

    def test_template_and_invalid_monitor_are_rejected(self):
        cfg = json.loads((Path(__file__).resolve().parents[1]/'configs/robot.template.json').read_text())
        with self.assertRaisesRegex(ValueError, 'UNFILLED'):
            components(cfg)
        cfg = synthetic_config()
        cfg['monitor']['tolerance'] = -1
        with self.assertRaises(ValueError):
            components(cfg)
        cfg = synthetic_config()
        del cfg['topics']['request']
        with self.assertRaisesRegex(ValueError, 'topics.request'):
            components(cfg)

    def test_timestamp_preserves_sensor_age(self):
        self.assertAlmostEqual(measurement_time(100, ros_now=100.2, monotonic_now=5, max_age=.3), 4.8)
        for stamp in (0, 99, 101, float('nan')):
            with self.assertRaises(ValueError):
                measurement_time(stamp, ros_now=100.2, monotonic_now=5, max_age=.3)

    def test_rgb_padding_and_mono_decode(self):
        msg = SimpleNamespace(encoding='rgb8', width=1, height=2, step=4, data=bytes([1, 2, 3, 99, 4, 5, 6, 99]))
        np.testing.assert_array_equal(image_to_bgr(msg), [[[3, 2, 1]], [[6, 5, 4]]])
        msg.encoding, msg.step, msg.data = 'mono8', 2, bytes([7, 99, 8, 99])
        np.testing.assert_array_equal(image_to_bgr(msg), [[[7]*3], [[8]*3]])
        msg.data = b''
        with self.assertRaises(ValueError):
            image_to_bgr(msg)

    def test_navigation_permission_expires_and_requires_idle_carry(self):
        task = SimpleNamespace(active=None, mode='TRANSPORT_READY')
        self.assertTrue(navigation_allowed(task, Observation(1, False, 'HOLDING', None), 1.1, .3))
        self.assertFalse(navigation_allowed(task, Observation(1, True, 'HOLDING', None), 2, .3))
        self.assertFalse(navigation_allowed(task, Observation(1, True, 'UNKNOWN', None), 1.1, .3))
        task.active = object()
        self.assertFalse(navigation_allowed(task, Observation(1, True, 'HOLDING', None), 1.1, .3))

    def test_replan_preserves_deduplication_and_rejects_busy(self):
        world, task, _ = build_system()
        original = copy.deepcopy(task.poses)
        task.replace_poses(original)
        task.submit('pick', 'once', now=world.now)
        with self.assertRaises(RuntimeError):
            task.replace_poses(original)
        self.assertIn('once', task.records)

    def test_calibration_holdout_catches_bad_measurement(self):
        source = [[0, 0, 0], [.1, 0, 0], [0, .1, 0], [0, 0, .1]]
        validation = [[.03, .04, .01], [.08, .02, .05], [.05, .06, .07]]
        data = dict(source_points=source, destination_points=(np.array(source)+[.2, .1, .3]).tolist(),
                    validation_source_points=validation, validation_destination_points=(np.array(validation)+[.2, .1, .3]).tolist(),
                    max_validation_error_m=.005, parent_frame='base', child_frame='camera')
        result = calibrate(data)
        self.assertTrue(result['validation_passed'])
        self.assertFalse(result['hardware_verified'])
        data['validation_destination_points'][0][0] += .02
        self.assertFalse(calibrate(data)['validation_passed'])

    def test_real_image_detection_to_complete_scripted_sequence(self):
        result = scene()
        self.assertTrue(result['success'])
        self.assertLess(result['position_error_m'], .006)
        normal = np.asarray(result['target_matrix'])[:3, 2]
        self.assertGreater(normal[2], .99)
