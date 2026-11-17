"""Run scripted pick/place scenarios. No robotics simulator or real-world claims."""

import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path

from .gripper import GripperAction, GripperFeedback
from .motion import JointMotion
from .simulation import SimulatedBackend
from .task import Observation, PickPlaceTask


DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "configs" / "offline_demo.json"
if not DEFAULT_CONFIG.is_file():
    # Wheel/ament installs keep configuration under the installation's share tree.
    DEFAULT_CONFIG = next((parent / "share/rpai_pick_place/configs/offline_demo.json"
                           for parent in Path(__file__).resolve().parents
                           if (parent / "share/rpai_pick_place/configs/offline_demo.json").is_file()), DEFAULT_CONFIG)
SCENARIOS = ("success", "empty_grasp", "unknown_grasp", "place_failure", "unknown_place",
             "arm_timeout", "gripper_timeout", "cancel", "base_moves", "payload_loss", "stop_failure")


class ScriptedWorld:
    """Supplies explicitly invented sensor verdicts to test orchestration, not perception."""

    def __init__(self, arm: SimulatedBackend, *, gripper_duration: float):
        if not math.isfinite(gripper_duration) or gripper_duration <= 0:
            raise ValueError("Positive finite duration required")
        self.arm = arm
        self.gripper_duration = gripper_duration
        self.command_id: str | None = None
        self.pending_action: str | None = None
        self.command_end = 0.0
        self.gripper_done = True
        self.gripper_sample_time = self.observation_time = 0.0
        self.freeze_gripper = self.freeze_observation = False
        self.gripper_stalled = False
        self.confirm_gripper_stop = True
        self.gripper_commands: list[tuple[str, str]] = []
        self.gripper_stop_count = 0
        self.base_stationary: bool | None = True
        self.holding = "EMPTY"
        self.placed: bool | None = None
        self.grasp_verdict = "HOLDING"
        self.place_verdict: bool | None = True

    @property
    def now(self):
        return self.arm.now

    def read_gripper(self):
        return GripperFeedback(self.gripper_sample_time, self.command_id, self.gripper_done)

    def command_gripper(self, action: str, command_id: str):
        self.gripper_commands.append((action, command_id))
        self.command_id = command_id
        self.pending_action = action
        self.command_end = self.now + self.gripper_duration
        self.gripper_done = False

    def stop_gripper(self):
        self.gripper_stop_count += 1
        if self.confirm_gripper_stop:
            self.pending_action = None
        # Preserve holding: stopping never opens the fingers in this test contract.
        return self.confirm_gripper_stop

    def observe(self):
        return Observation(self.observation_time, self.base_stationary, self.holding, self.placed)

    def advance(self, dt: float):
        self.arm.advance(dt)
        if self.pending_action and not self.gripper_stalled and self.now >= self.command_end:
            if self.pending_action == "CLOSE":
                self.holding = self.grasp_verdict
                self.placed = None
            else:
                self.placed = self.place_verdict if self.holding == "HOLDING" else None
                self.holding = "EMPTY"
            self.pending_action = None
            self.gripper_done = True
        if not self.freeze_gripper:
            self.gripper_sample_time = self.now
        if not self.freeze_observation:
            self.observation_time = self.now


def build_system(config_path: Path = DEFAULT_CONFIG):
    config = json.loads(config_path.read_text(encoding="utf-8"))
    if config.get("simulation_only") is not True:
        raise ValueError("Only explicitly simulation-only configurations are accepted")
    step = config["simulation"]["step"]
    if not math.isfinite(step) or step <= 0:
        raise ValueError("Positive finite simulation step required")
    arm_backend = SimulatedBackend(config["initial"], speed=config["simulation"]["joint_speed"])
    world = ScriptedWorld(arm_backend, gripper_duration=config["simulation"]["gripper_duration"])
    arm = JointMotion(arm_backend, limits=config["limits"], **config["monitor"])
    gripper = GripperAction(world, feedback_timeout=config["monitor"]["feedback_timeout"])
    task = PickPlaceTask(arm, gripper, world, poses=config["poses"], **config["task"])
    return world, task, step


def run_scenario(scenario: str, config_path: Path = DEFAULT_CONFIG) -> dict:
    if scenario not in SCENARIOS:
        raise ValueError("Unknown scenario")
    world, task, step = build_system(config_path)
    if scenario in ("empty_grasp", "unknown_grasp"):
        world.grasp_verdict = "EMPTY" if scenario == "empty_grasp" else "UNKNOWN"
    if scenario in ("place_failure", "unknown_place"):
        world.place_verdict = False if scenario == "place_failure" else None
    if scenario == "arm_timeout":
        world.arm.stalled = True
    if scenario == "gripper_timeout":
        world.gripper_stalled = True
    results = []
    for operation in ("pick", "prepare_transport", "place"):
        result = task.submit(operation, f"{scenario}:{operation}", now=world.now)
        for _ in range(10000):
            if result.state != "RUNNING":
                break
            world.advance(step)
            stage = task.active.stage
            cancel = scenario in ("cancel", "stop_failure") and stage == "LIFT"
            if scenario == "stop_failure" and cancel:
                world.arm.confirm_stop = False
            if scenario == "base_moves" and stage == "APPROACH":
                world.base_stationary = False
            if scenario == "payload_loss" and operation == "prepare_transport":
                world.holding = "EMPTY"
            result = task.poll(now=world.now, cancel=cancel)
        else:
            raise RuntimeError("Scenario exceeded its bounded software test loop")
        results.append(asdict(result))
        if result.state != "SUCCEEDED":
            break
    expected = {
        "success": ("SUCCEEDED", ""), "empty_grasp": ("FAILED", "GRASP_FAILED"),
        "unknown_grasp": ("UNVERIFIED", "RESULT_UNVERIFIED"),
        "place_failure": ("FAILED", "PLACE_FAILED"), "unknown_place": ("UNVERIFIED", "RESULT_UNVERIFIED"),
        "arm_timeout": ("FAILED", "MOTION_TIMEOUT"), "gripper_timeout": ("FAILED", "GRIPPER_TIMEOUT"),
        "cancel": ("CANCELED", "USER_CANCELED"), "base_moves": ("FAILED", "BASE_NOT_STATIONARY"),
        "payload_loss": ("FAILED", "PAYLOAD_LOST_OR_UNVERIFIED"),
        "stop_failure": ("FAILED", "STOP_UNCONFIRMED"),
    }[scenario]
    matched = results[-1]["state"] == expected[0] and expected[1] in results[-1]["reason"]
    if scenario == "success":
        matched = matched and len(results) == 3 and task.mode == "READY"
    return {"scenario": scenario, "simulation_only": True, "expectation_met": matched,
            "expected_state": expected[0], "expected_reason_contains": expected[1],
            "mode": task.mode, "results": results, "events": task.events,
            "arm_command_count": world.arm.command_count,
            "gripper_commands": world.gripper_commands,
            "arm_stop_count": world.arm.stop_count, "gripper_stop_count": world.gripper_stop_count}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=(*SCENARIOS, "all"), default="success")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--output", type=Path, help="Write a new JSON report; never overwrite")
    args = parser.parse_args()
    output = None
    if args.output:
        try:
            output = args.output.open("x", encoding="utf-8")
        except OSError as exc:
            parser.error(str(exc))
    try:
        scenarios = SCENARIOS if args.scenario == "all" else (args.scenario,)
        reports = [run_scenario(scenario, args.config) for scenario in scenarios]
        print("SOFTWARE SIMULATION ONLY: scripted evidence; no real grasp or physics validation")
        for report in reports:
            final = report["results"][-1]
            print(f"{report['scenario']}: {final['state']} ({final['reason'] or 'complete'}); expected={report['expectation_met']}")
        if output:
            json.dump({"simulation_only": True, "config": str(args.config.resolve()),
                       "config_sha256": hashlib.sha256(args.config.read_bytes()).hexdigest(),
                       "source_sha256": {path.name: hashlib.sha256(path.read_bytes()).hexdigest()
                                         for path in sorted(Path(__file__).parent.glob("*.py"))},
                       "scenarios": reports}, output, ensure_ascii=False, indent=2)
        return 0 if all(report["expectation_met"] for report in reports) else 1
    finally:
        if output:
            output.close()


if __name__ == "__main__":
    raise SystemExit(main())
