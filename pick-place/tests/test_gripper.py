import unittest
from unittest.mock import patch

from pick_place.gripper import GripperFeedback
from pick_place.offline import build_system


class GripperTests(unittest.TestCase):
    def setUp(self):
        self.world, task, self.step = build_system()
        self.gripper = task.gripper

    def start(self, action="CLOSE", command_id="test:close"):
        return self.gripper.start(action, command_id, now=self.world.now, timeout=1.0)

    def test_close_completion_does_not_prove_grasp(self):
        self.world.grasp_verdict = "EMPTY"
        self.start()
        self.world.advance(0.25)
        self.assertEqual(self.gripper.poll(now=self.world.now).state, "SUCCEEDED")
        self.assertEqual(self.world.observe().holding, "EMPTY")

    def test_wrong_command_acknowledgment_cannot_complete(self):
        self.start()
        with patch.object(self.world, "read_gripper", return_value=GripperFeedback(0.2, "other", True)):
            self.assertEqual(self.gripper.poll(now=0.2).state, "RUNNING")

    def test_precommand_feedback_cannot_complete(self):
        self.start()
        with patch.object(self.world, "read_gripper", return_value=GripperFeedback(0.0, "test:close", True)):
            self.assertEqual(self.gripper.poll(now=0.1).state, "RUNNING")

    def test_duplicate_id_is_not_resent(self):
        self.start()
        self.world.advance(0.25)
        self.gripper.poll(now=self.world.now)
        with self.assertRaisesRegex(ValueError, "DUPLICATE"):
            self.start()
        self.assertEqual(len(self.world.gripper_commands), 1)

    def test_cancel_preserves_payload_and_does_not_open(self):
        self.world.holding = "HOLDING"
        self.start()
        result = self.gripper.poll(now=0.1, cancel=True)
        self.assertEqual(result.state, "CANCELED")
        self.assertEqual(self.world.holding, "HOLDING")
        self.assertEqual([action for action, _ in self.world.gripper_commands], ["CLOSE"])

    def test_unconfirmed_stop_stays_latched(self):
        self.start()
        self.world.confirm_gripper_stop = False
        self.gripper.poll(now=0.1, cancel=True)
        self.world.confirm_gripper_stop = True
        self.gripper.halt("second attempt")
        with self.assertRaisesRegex(RuntimeError, "STOP_UNCONFIRMED"):
            self.start(command_id="new")

    def test_stale_feedback_halts(self):
        self.start()
        self.world.freeze_gripper = True
        self.world.advance(0.4)
        result = self.gripper.poll(now=self.world.now)
        self.assertEqual(result.state, "FAILED")
        self.assertIn("STALE", result.reason)

    def test_fault_during_command_requests_stop(self):
        with patch.object(self.world, "command_gripper", side_effect=RuntimeError("test failure")):
            result = self.start()
        self.assertEqual(result.state, "FAILED")
        self.assertEqual(self.world.gripper_stop_count, 1)

    def test_busy_does_not_accept_second_action(self):
        self.start()
        with self.assertRaisesRegex(RuntimeError, "BUSY"):
            self.start("OPEN", "another")
        self.assertEqual(len(self.world.gripper_commands), 1)


if __name__ == "__main__":
    unittest.main()
