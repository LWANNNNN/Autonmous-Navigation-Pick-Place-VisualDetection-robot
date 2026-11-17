import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from pick_place.offline import DEFAULT_CONFIG, SCENARIOS, build_system, run_scenario
from pick_place.task import Observation


class TaskTests(unittest.TestCase):
    def setUp(self):
        self.world, self.task, self.step = build_system()

    def run_operation(self, operation, request_id):
        result = self.task.submit(operation, request_id, now=self.world.now)
        for _ in range(1000):
            if result.state != "RUNNING":
                return result
            self.world.advance(self.step)
            result = self.task.poll(now=self.world.now)
        self.fail("Operation did not terminate")

    def reach_stage(self, stage):
        for _ in range(1000):
            self.assertIsNotNone(self.task.active)
            if self.task.active.stage == stage:
                return
            self.world.advance(self.step)
            self.task.poll(now=self.world.now)
        self.fail(f"Did not reach stage {stage}")

    def test_full_sequence_and_terminal_payload(self):
        report = run_scenario("success")
        self.assertTrue(report["expectation_met"])
        self.assertEqual([r["operation"] for r in report["results"]], ["pick", "prepare_transport", "place"])
        self.assertEqual([r["holding"] for r in report["results"]], ["HOLDING", "HOLDING", "EMPTY"])
        self.assertEqual(report["mode"], "READY")
        self.assertEqual(report["arm_command_count"], 7)
        self.assertEqual([a for a, _ in report["gripper_commands"]], ["OPEN", "CLOSE", "OPEN"])
        self.assertEqual([e["stage"] for e in report["events"] if e["state"] == "RUNNING"],
                         ["OPEN", "PREGRASP", "APPROACH", "CLOSE", "LIFT", "VERIFY_GRASP",
                          "CARRY", "VERIFY_HOLD", "PREPLACE", "LOWER", "RELEASE", "RETREAT", "VERIFY_PLACE"])

    def test_all_scripted_faults_match_expectations(self):
        for scenario in SCENARIOS:
            with self.subTest(scenario=scenario):
                report = run_scenario(scenario)
                self.assertTrue(report["expectation_met"])
                if scenario != "success":
                    self.assertEqual(report["mode"], "FAULT")
                    self.assertGreaterEqual(report["arm_stop_count"], 1)
                    self.assertGreaterEqual(report["gripper_stop_count"], 1)

    def test_empty_grasp_never_proceeds_to_carry_or_release(self):
        report = run_scenario("empty_grasp")
        self.assertEqual(len(report["results"]), 1)
        self.assertEqual(report["results"][0]["reason"], "GRASP_FAILED")
        self.assertEqual([a for a, _ in report["gripper_commands"]], ["OPEN", "CLOSE"])
        self.assertNotIn("CARRY", [event["stage"] for event in report["events"]])

    def test_cancel_after_grasp_does_not_release_or_retreat(self):
        report = run_scenario("cancel")
        self.assertEqual(report["results"][-1]["state"], "CANCELED")
        self.assertEqual([a for a, _ in report["gripper_commands"]], ["OPEN", "CLOSE"])
        self.assertNotIn("RETREAT", [event["stage"] for event in report["events"]])

    def test_active_and_finished_duplicates_do_not_repeat_commands(self):
        first = self.task.submit("pick", "pick-1", now=0.0)
        self.assertEqual(self.task.submit("pick", "pick-1", now=0.0), first)
        result = self.run_operation("pick", "pick-1")
        counts = (self.world.arm.command_count, len(self.world.gripper_commands))
        self.assertEqual(self.task.submit("pick", "pick-1", now=self.world.now), result)
        self.assertEqual((self.world.arm.command_count, len(self.world.gripper_commands)), counts)

    def test_busy_and_id_conflict(self):
        self.task.submit("pick", "one", now=0.0)
        with self.assertRaisesRegex(RuntimeError, "BUSY"):
            self.task.submit("pick", "two", now=0.0)
        with self.assertRaisesRegex(ValueError, "REQUEST_ID_CONFLICT"):
            self.task.submit("place", "one", now=0.0)
        self.assertEqual(len(self.world.gripper_commands), 1)

    def test_base_must_be_stationary_before_any_command(self):
        self.world.base_stationary = False
        result = self.task.submit("pick", "one", now=0.0)
        self.assertEqual(result.reason, "BASE_NOT_STATIONARY")
        self.assertEqual(self.world.arm.command_count, 0)
        self.assertEqual(self.world.gripper_commands, [])

    def test_place_without_pick_is_rejected(self):
        result = self.task.submit("place", "one", now=0.0)
        self.assertEqual(result.state, "FAILED")
        self.assertEqual(self.world.gripper_commands, [])

    def test_unknown_grasp_is_not_reported_successful(self):
        report = run_scenario("unknown_grasp")
        self.assertEqual(report["results"][-1]["state"], "UNVERIFIED")
        self.assertEqual(len(report["results"]), 1)

    def test_post_release_unknown_placement_is_not_success(self):
        report = run_scenario("unknown_place")
        self.assertEqual(report["results"][-1]["state"], "UNVERIFIED")
        self.assertEqual(report["results"][-1]["stage"], "VERIFY_PLACE")

    def test_cached_grasp_evidence_cannot_complete_verification(self):
        self.task.submit("pick", "one", now=0.0)
        self.reach_stage("VERIFY_GRASP")
        self.world.freeze_observation = True
        self.world.advance(self.step)
        result = self.task.poll(now=self.world.now)
        self.assertEqual(result.state, "RUNNING")
        self.world.advance(0.4)
        result = self.task.poll(now=self.world.now)
        self.assertEqual(result.state, "UNVERIFIED")
        self.assertEqual(result.holding, "UNKNOWN")

    def test_invalid_observation_stops_both_actuators(self):
        self.task.submit("pick", "one", now=0.0)
        with patch.object(self.world, "observe", return_value=Observation(0.1, "yes", "EMPTY", None)):
            result = self.task.poll(now=0.1)
        self.assertEqual(result.state, "UNVERIFIED")
        self.assertEqual(self.world.arm.stop_count, 1)
        self.assertEqual(self.world.gripper_stop_count, 1)

    def test_failed_task_requires_explicit_recovery(self):
        self.task.submit("pick", "one", now=0.0)
        result = self.task.poll(now=0.0, cancel=True)
        counts = (self.world.arm.command_count, len(self.world.gripper_commands))
        self.assertEqual(result.state, "CANCELED")
        rejected = self.task.submit("pick", "two", now=0.0)
        self.assertEqual(rejected.reason, "RECOVERY_REQUIRED")
        self.assertEqual((self.world.arm.command_count, len(self.world.gripper_commands)), counts)

    def test_low_level_stop_failure_is_not_retried(self):
        self.world.arm.stalled = True
        self.task.submit("pick", "one", now=0.0)
        self.reach_stage("PREGRASP")
        self.world.arm.confirm_stop = False
        result = self.run_operation("pick", "one")
        self.assertEqual(result.state, "FAILED")
        self.assertIn("STOP_UNCONFIRMED", result.reason)
        self.assertEqual(self.world.arm.stop_count, 1)

    def test_lost_payload_prevents_opening_at_place(self):
        self.assertEqual(self.run_operation("pick", "one").state, "SUCCEEDED")
        self.task.submit("place", "two", now=self.world.now)
        self.world.holding = "EMPTY"
        self.world.advance(self.step)
        result = self.task.poll(now=self.world.now)
        self.assertIn("PAYLOAD_LOST", result.reason)
        self.assertEqual([a for a, _ in self.world.gripper_commands], ["OPEN", "CLOSE"])

    def test_invalid_waypoint_rejected_before_any_execution(self):
        config = json.loads(DEFAULT_CONFIG.read_text(encoding="utf-8"))
        config["poses"]["retreat"]["test_joint_a"] = 20.0
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.json"
            path.write_text(json.dumps(config), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "INVALID_WAYPOINT"):
                build_system(path)

    def test_non_simulation_config_is_rejected(self):
        config = json.loads(DEFAULT_CONFIG.read_text(encoding="utf-8"))
        config["simulation_only"] = False
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.json"
            path.write_text(json.dumps(config), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "simulation-only"):
                build_system(path)

    def test_two_complete_cycles_use_new_request_ids(self):
        for cycle in range(2):
            for operation in ("pick", "prepare_transport", "place"):
                result = self.run_operation(operation, f"{cycle}:{operation}")
                self.assertEqual(result.state, "SUCCEEDED")
        self.assertEqual(len(self.world.gripper_commands), 6)
        self.assertEqual(self.task.mode, "READY")


if __name__ == "__main__":
    unittest.main()
