import math
import unittest
import numpy as np

from pick_place.geometry import Pose, Transform, rigid, inverse, rotation_y, rotation_z, fit_rigid_points
from pick_place.kinematics import PX100, WorkspaceCheck
from pick_place.planning import GraspPlanner, GraspSettings, PlanningError


class GeometryTests(unittest.TestCase):
    def test_transform_direction_and_timestamp_preserved(self):
        transform = Transform("base", "camera", rigid(rotation_z(math.pi/2), [1, 2, 3]), 5.0)
        result = transform.apply(Pose("camera", 5.0, rigid(translation=[1, 0, 0])), max_skew=.01)
        np.testing.assert_allclose(result.matrix[:3, 3], [1, 3, 3])
        self.assertEqual(result.stamp, 5.0)
        self.assertEqual(result.frame, "base")

    def test_reject_wrong_frame_time_and_rotation(self):
        transform = Transform("base", "camera", np.eye(4), 1.0)
        with self.assertRaisesRegex(ValueError, "FRAME"):
            transform.apply(Pose("other", 1, np.eye(4)), max_skew=.01)
        with self.assertRaisesRegex(ValueError, "TIME"):
            transform.apply(Pose("camera", 2, np.eye(4)), max_skew=.01)
        invalid = np.diag([-1, 1, 1, 1])
        with self.assertRaises(ValueError):
            Pose("camera", 1, invalid)

    def test_fit_known_extrinsic_and_inverse(self):
        source = np.random.default_rng(8).normal(size=(20, 3))
        expected = rigid(rotation_z(.4) @ rotation_y(.2), [.2, -.3, .6])
        destination = (expected[:3, :3] @ source.T).T + expected[:3, 3]
        fitted, residuals = fit_rigid_points(source, destination)
        np.testing.assert_allclose(fitted, expected, atol=1e-10)
        self.assertLess(residuals.max(), 1e-10)
        np.testing.assert_allclose(inverse(fitted) @ fitted, np.eye(4), atol=1e-10)

    def test_collinear_calibration_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "DEGENERATE"):
            fit_rigid_points([[0, 0, 0], [1, 0, 0], [2, 0, 0]], [[0, 1, 0], [1, 1, 0], [2, 1, 0]])


class KinematicsTests(unittest.TestCase):
    def test_reference_home_matches_manufacturer(self):
        np.testing.assert_allclose(PX100().fk([0, 0, 0, 0])[:3, 3], [.248575, 0, .1931], atol=1e-10)
        np.testing.assert_allclose(PX100("mobile").fk([0, 0, 0, 0])[:3, 3], [.248575, 0, .18518], atol=1e-10)

    def test_forward_matches_independent_urdf_transform_chain(self):
        q = [.3, -.5, .4, .6]
        transform = rigid(translation=[0, 0, .05085]) @ rigid(rotation_z(q[0]))
        for translation, angle in (([0, 0, .04225], q[1]), ([.035, 0, .1], q[2]), ([.1, 0, 0], q[3])):
            transform = transform @ rigid(translation=translation) @ rigid(rotation_y(angle))
        for x in (.063, .023, .027575):
            transform = transform @ rigid(translation=[x, 0, 0])
        np.testing.assert_allclose(PX100().fk(q), transform, atol=1e-10)

    def test_random_fk_ik_roundtrips_both_models(self):
        rng = np.random.default_rng(211)
        for variant in ("standard", "mobile"):
            model = PX100(variant)
            for _ in range(100):
                q = rng.uniform(model.limits[:, 0]+.01, model.limits[:, 1]-.01)
                pose = model.fk(q)
                solution = model.ik(pose[:3, 3], float(sum(q[1:])), seed=q)[0]
                np.testing.assert_allclose(model.fk(solution), pose, atol=1e-7)

    def test_unreachable_target_rejected(self):
        with self.assertRaisesRegex(ValueError, "UNREACHABLE"):
            PX100().ik([2, 0, 0], math.pi/2)

    def test_obstacle_and_floor_rejected(self):
        model = PX100()
        with self.assertRaisesRegex(ValueError, "OBSTACLE"):
            WorkspaceCheck(floor_z=0, link_radius=.006, boxes=[([.18, -.02, .17], [.23, .02, .21])]).check(model, [0, 0, 0, 0])
        with self.assertRaisesRegex(ValueError, "FLOOR"):
            WorkspaceCheck(floor_z=.2, link_radius=.006).check(model, [0, 0, 0, 0])


class PlannerTests(unittest.TestCase):
    def setUp(self):
        self.model = PX100()
        self.planner = GraspPlanner(self.model, WorkspaceCheck(floor_z=0, link_radius=.006),
                                    GraspSettings("arm", (0, 0, -.015), .025, math.pi/2, .03, .06,
                                                  .004, math.radians(15), math.radians(10), .5))
        self.initial = self.model.ik([.13, 0, .14], .8)[0]

    def test_seven_waypoints_and_fk_errors(self):
        plan = self.planner.plan(Pose("arm", 1, rigid(translation=[.14, 0, .075])), now=1.1,
                                 initial=self.initial, place_position=[.13, -.03, .06],
                                 carry_position=[.13, 0, .14], carry_pitch=.8)
        self.assertEqual(len(plan["poses"]), 7)
        self.assertLess(max(item["fk_error_m"] for item in plan["metadata"]), 1e-7)

    def test_yaw_outside_tolerance_requests_reobserve_after_base_shift(self):
        with self.assertRaises(PlanningError) as context:
            self.planner.target_point(Pose("arm", 1, rigid(rotation_z(.6), [.14, 0, .075])), now=1.1)
        self.assertEqual(str(context.exception), "BASE_REALIGN_REQUIRED")
        self.assertTrue(context.exception.suggestion["reobserve_required"])

    def test_stale_or_tilted_target_rejected(self):
        with self.assertRaisesRegex(ValueError, "STALE"):
            self.planner.target_point(Pose("arm", 1, rigid(translation=[.14, 0, .075])), now=2)
        with self.assertRaisesRegex(ValueError, "TILT"):
            self.planner.target_point(Pose("arm", 1, rigid(rotation_y(.5), [.14, 0, .075])), now=1.1)
