"""Synthetic image -> actual ArUco detection -> PX100 plan -> scripted actuator execution."""

import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import cv2
import numpy as np

from .geometry import Pose, Transform, rigid, inverse, rotation_z
from .vision import Camera, ArucoLocator, render_marker
from .kinematics import PX100, WorkspaceCheck
from .planning import GraspPlanner, GraspSettings
from .simulation import SimulatedBackend
from .offline import ScriptedWorld
from .motion import JointMotion
from .gripper import GripperAction
from .task import PickPlaceTask


def scene(position=(.14, 0, .075), yaw=0.0, *, output=None):
    camera = Camera("camera_optical", 640, 480, [[800, 0, 320], [0, 800, 240], [0, 0, 1]], np.zeros(5))
    extrinsic = Transform("arm", camera.frame, rigid(np.diag([1, -1, -1]), [.15, 0, .55]))
    truth = Pose("arm", 1.0, rigid(rotation_z(yaw), position), "synthetic_ground_truth")
    camera_truth = Pose(camera.frame, truth.stamp, inverse(extrinsic.matrix) @ truth.matrix)
    image = render_marker(camera, camera_truth, marker_size=.04, marker_id=7)
    detection = ArucoLocator(camera, marker_size=.04, marker_id=7).detect(image, stamp=truth.stamp)
    target = extrinsic.apply(detection.pose, max_skew=0)
    model = PX100("standard")
    settings = GraspSettings("arm", (0, 0, -.015), .025, math.pi/2, .03, .06, .004,
                             math.radians(15), math.radians(10), .3)
    planner = GraspPlanner(model, WorkspaceCheck(floor_z=0, link_radius=.006), settings)
    initial = model.ik([.13, 0, .14], .8)[0]
    plan = planner.plan(target, now=1.0, initial=initial, place_position=[.13, -.03, .06],
                        carry_position=[.13, 0, .14], carry_pitch=.8)
    backend = SimulatedBackend(model.named(initial), speed=1.0)
    backend.now = backend.sample_time = 1.0
    world = ScriptedWorld(backend, gripper_duration=.2)
    world.observation_time = world.gripper_sample_time = 1.0
    arm = JointMotion(backend, limits=model.limits_by_name, tolerance=.01, feedback_timeout=.3, settle_time=.15)
    gripper = GripperAction(world, feedback_timeout=.3)
    task = PickPlaceTask(arm, gripper, world, poses=plan["poses"], action_timeout=4,
                         verification_timeout=.5, observation_timeout=.3)
    results = []
    for operation in ("pick", "prepare_transport", "place"):
        result = task.submit(operation, f"image:{operation}", now=world.now)
        for _ in range(1000):
            if result.state != "RUNNING":
                break
            world.advance(.05)
            result = task.poll(now=world.now)
        else:
            raise RuntimeError("Bounded perception-demo loop exhausted")
        results.append(asdict(result))
        if result.state != "SUCCEEDED":
            break
    if output:
        if not cv2.imwrite(str(output / "synthetic_input.png"), image):
            raise IOError("Image output failed")
        overlay = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        cv2.aruco.drawDetectedMarkers(overlay, [detection.corners.astype(np.float32)[None]], np.array([[7]], dtype=np.int32))
        cv2.drawFrameAxes(overlay, camera.matrix, camera.distortion, cv2.Rodrigues(detection.pose.matrix[:3, :3])[0],
                         detection.pose.matrix[:3, 3], .025)
        cv2.putText(overlay, "SYNTHETIC TEST IMAGE - NOT ROBOT DATA", (12, 24), cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 0, 200), 1)
        cv2.imwrite(str(output / "detection_overlay.png"), overlay)
    return {"simulation_only": True, "image_detector": "OpenCV ArUco", "physics_simulation": False,
            "holding_evidence": "scripted", "position_error_m": float(np.linalg.norm(target.matrix[:3, 3]-truth.matrix[:3, 3])),
            "reprojection_error_px": detection.reprojection_error_px, "target_matrix": target.matrix.tolist(),
            "plan": plan, "results": results, "events": task.events,
            "success": len(results) == 3 and all(result["state"] == "SUCCEEDED" for result in results)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True, help="New directory; existing directories are rejected")
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=False)
    result = scene(output=args.output_dir)
    sweep = []
    for x in (.12, .14, .16):
        for y in (-.02, 0, .02):
            for offset in (0, math.radians(35)):
                yaw = math.atan2(y, x)+offset
                try:
                    item = scene((x, y, .075), yaw)
                    sweep.append({"x": x, "y": y, "yaw": yaw, "accepted": item["success"], "error_m": item["position_error_m"]})
                except ValueError as exc:
                    sweep.append({"x": x, "y": y, "yaw": yaw, "accepted": False, "reason": str(exc)})
    result["sweep"] = sweep
    result["source_sha256"] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(Path(__file__).parent.glob("*.py"))}
    result["versions"] = {"numpy": np.__version__, "opencv": cv2.__version__}
    (args.output_dir / "report.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(f"Synthetic end-to-end success={result['success']}; position error={result['position_error_m']:.6f} m")
    print(f"Sweep: {sum(item['accepted'] for item in sweep)}/{len(sweep)} accepted; rejected cases retain reasons")
    print("Gripper/object results remain scripted. Not a physical success rate.")
    return 0 if result["success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
