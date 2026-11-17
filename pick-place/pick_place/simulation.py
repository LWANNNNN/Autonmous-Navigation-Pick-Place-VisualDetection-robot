"""Deterministic software stub; no dynamics, collision model, ROS2 or network."""

import math
from typing import Mapping

from .motion import Feedback, JointMotion


class SimulatedBackend:
    def __init__(self, initial: Mapping[str, float], *, speed: float):
        if not initial or not all(math.isfinite(v) for v in initial.values()):
            raise ValueError("Finite initial positions required")
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("Positive finite speed required")
        self.positions = dict(initial)
        self.target = dict(initial)
        self.speed = speed
        self.now = 0.0
        self.sample_time = 0.0
        self.stalled = False
        self.freeze_feedback = False
        self.confirm_stop = True
        self.command_count = 0
        self.stop_count = 0

    def read_feedback(self) -> Feedback:
        # Deliberately reverse names to exercise name-based mapping.
        names = tuple(reversed(self.positions))
        return Feedback(names, tuple(self.positions[name] for name in names), self.sample_time)

    def command_joints(self, target: Mapping[str, float]) -> None:
        self.target = dict(target)
        self.command_count += 1

    def stop_motion(self) -> bool:
        self.stop_count += 1
        if self.confirm_stop:
            self.target = dict(self.positions)
        return self.confirm_stop

    def advance(self, dt: float) -> None:
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Positive finite step required")
        self.now += dt
        if not self.stalled:
            largest = max(abs(target-self.positions[name]) for name, target in self.target.items())
            fraction = min(1.0, self.speed*dt/largest) if largest else 1.0
            for name, target in self.target.items():
                delta = target - self.positions[name]
                self.positions[name] += fraction*delta
        if not self.freeze_feedback:
            self.sample_time = self.now


def main():
    print("SOFTWARE SIMULATION ONLY: synthetic joints; no robot or grasp validation")
    # Arbitrary test values, not PX100 parameters or a physical motion plan.
    backend = SimulatedBackend({"test_joint_a": 0.0, "test_joint_b": 0.0}, speed=1.0)
    motion = JointMotion(backend, limits={"test_joint_a": (-1.0, 1.0), "test_joint_b": (-1.0, 1.0)},
                         tolerance=0.01, feedback_timeout=0.3, settle_time=0.2)
    motion.start({"test_joint_a": 0.4, "test_joint_b": -0.2}, now=0.0, timeout=2.0)
    for _ in range(30):
        backend.advance(0.1)
        outcome = motion.poll(now=backend.now)
        if outcome.state != "RUNNING":
            print(f"Joint movement: {outcome.state}; virtual time={backend.now:.1f}s")
            print("Grasp result: UNVERIFIED (no object or gripper simulation)")
            return 0 if outcome.state == "SUCCEEDED" else 1
    raise RuntimeError("Simulation did not terminate")


if __name__ == "__main__":
    raise SystemExit(main())
