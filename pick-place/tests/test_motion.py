import math
import unittest
from unittest.mock import patch

from pick_place.motion import Feedback, JointMotion
from pick_place.simulation import SimulatedBackend


class MotionTests(unittest.TestCase):
    def setUp(self):
        self.backend = SimulatedBackend({"a": 0.0, "b": 0.0}, speed=1.0)
        self.motion = JointMotion(self.backend, limits={"a": (-1.0, 1.0), "b": (-1.0, 1.0)},
                                  tolerance=0.01, feedback_timeout=0.3, settle_time=0.2)
        self.target = {"a": 0.4, "b": -0.2}

    def start(self, timeout=2.0):
        return self.motion.start(self.target, now=self.backend.now, timeout=timeout)

    def tick(self, dt=0.1, **kwargs):
        self.backend.advance(dt)
        return self.motion.poll(now=self.backend.now, **kwargs)

    def test_reordered_feedback_reaches_target(self):
        self.start()
        for _ in range(10):
            result = self.tick()
        self.assertEqual(result.state, "SUCCEEDED")
        self.assertEqual(self.backend.command_count, 1)

    def test_invalid_target_sends_nothing(self):
        for target in ({"a": 2.0, "b": 0.0}, {"a": math.nan, "b": 0.0}, {"a": 0.0}):
            with self.subTest(target=target), self.assertRaises(ValueError):
                self.motion.start(target, now=0.0, timeout=2.0)
        self.assertEqual(self.backend.command_count, 0)

    def test_bad_feedback_rejected_before_command(self):
        for feedback in (Feedback(("a", "a"), (0.0, 0.0), 0.0),
                         Feedback(("a",), (0.0,), 0.0),
                         Feedback(("a", "b"), (0.0, math.nan), 0.0),
                         Feedback(("a", "b"), (0.0, 0.0), -1.0)):
            with self.subTest(feedback=feedback), patch.object(self.backend, "read_feedback", return_value=feedback):
                with self.assertRaises(ValueError):
                    self.start()
        self.assertEqual(self.backend.command_count, 0)

    def test_busy_does_not_replace_active_goal(self):
        self.start()
        with self.assertRaisesRegex(RuntimeError, "BUSY"):
            self.start()
        self.assertEqual(self.backend.target, self.target)
        self.assertEqual(self.backend.command_count, 1)

    def test_stalled_motion_times_out_and_stops(self):
        self.backend.stalled = True
        self.start(timeout=0.5)
        for _ in range(6):
            result = self.tick()
        self.assertEqual(result.reason, "MOTION_TIMEOUT")
        self.assertTrue(result.stop_confirmed)
        self.assertEqual(self.backend.stop_count, 1)

    def test_cancel_stops_without_another_target_command(self):
        self.start()
        result = self.tick(cancel=True)
        self.assertEqual(result.state, "CANCELED")
        self.assertTrue(result.stop_confirmed)
        self.assertEqual(self.backend.command_count, 1)

    def test_unconfirmed_stop_blocks_new_commands(self):
        self.start()
        self.backend.confirm_stop = False
        result = self.tick(cancel=True)
        self.assertEqual(result.state, "FAILED")
        self.assertFalse(result.stop_confirmed)
        with self.assertRaisesRegex(RuntimeError, "STOP_UNCONFIRMED"):
            self.start()
        self.assertEqual(self.backend.command_count, 1)

    def test_stale_feedback_stops(self):
        self.start()
        self.backend.freeze_feedback = True
        result = self.tick(dt=0.4)
        self.assertEqual(result.state, "FAILED")
        self.assertIn("STALE", result.reason)

    def test_old_target_sample_cannot_complete_new_command(self):
        self.target = {"a": 0.0, "b": 0.0}
        self.start()
        self.backend.freeze_feedback = True
        self.assertEqual(self.tick(dt=0.25).state, "RUNNING")

    def test_transient_arrival_is_not_completion(self):
        self.start()
        self.backend.positions = dict(self.target)
        self.assertEqual(self.tick().state, "RUNNING")
        self.backend.positions["a"] = 0.0
        self.assertEqual(self.tick().state, "RUNNING")
        self.assertIsNone(self.motion.settled_since)

    def test_publish_error_requests_stop(self):
        with patch.object(self.backend, "command_joints", side_effect=RuntimeError("driver offline")):
            result = self.start()
        self.assertEqual(result.state, "FAILED")
        self.assertIn("DRIVER_ERROR", result.reason)
        self.assertEqual(self.backend.stop_count, 1)

    def test_clock_reversal_stops(self):
        self.start()
        self.tick()
        self.assertEqual(self.motion.poll(now=0.0).reason, "INVALID_CLOCK")


if __name__ == "__main__":
    unittest.main()
