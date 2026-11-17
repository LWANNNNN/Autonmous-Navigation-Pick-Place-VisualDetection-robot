"""Optional ROS2 Humble entrypoints; no ROS imports or hardware side effects on import."""

from dataclasses import asdict
import json
import time
from pathlib import Path
import numpy as np

from .configuration import components, measurement_time
from .geometry import Pose, Transform, rigid, quaternion_rotation
from .kinematics import JOINTS
from .planning import PlanningError
from .motion import JointMotion
from .gripper import GripperAction
from .task import PickPlaceTask
from .interbotix import InterbotixBackend


def stamp_seconds(stamp):
    return float(stamp.sec)+float(stamp.nanosec)*1e-9


def image_to_bgr(message):
    """Decode supported ROS Image encodings without cv_bridge ABI dependencies."""
    if message.encoding not in ("rgb8", "bgr8", "mono8") or message.width <= 0 or message.height <= 0:
        raise ValueError("UNSUPPORTED_IMAGE_ENCODING_OR_SIZE")
    channels = 1 if message.encoding == "mono8" else 3
    if message.step < message.width*channels or len(message.data) != message.step*message.height:
        raise ValueError("INVALID_IMAGE_STRIDE_OR_DATA")
    pixels = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(message.height, message.step)
    pixels = pixels[:, :message.width*channels].reshape(message.height, message.width, channels)
    if channels == 1:
        return np.repeat(pixels, 3, axis=2)
    return (pixels[..., ::-1] if message.encoding == "rgb8" else pixels).copy()


def navigation_allowed(task, observation, now, max_age):
    return bool(task is not None and task.active is None and task.mode == "TRANSPORT_READY"
                and observation.holding == "HOLDING" and 0 <= now-observation.received_at <= max_age)


def _load(node):
    path = node.declare_parameter("config", "").value
    if not path:
        raise ValueError("Pass --ros-args -p config:=/absolute/path/to/robot.json")
    return json.loads(Path(path).read_text(encoding="utf-8"))


def task_main(args=None):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
    except ImportError as exc:
        raise RuntimeError("ROS2 Humble and Interbotix dependencies must be sourced before running task_node") from exc

    class TaskNode(Node):
        def __init__(self):
            super().__init__("rpai_pick_place")
            self.config = config = _load(self)
            self.execute = self.declare_parameter("execute", False).value
            if type(self.execute) is not bool:
                raise ValueError("execute must be a boolean ROS parameter")
            self.model, self.planner, settings, self.observer = components(config, execute=self.execute)
            self.task = None
            self.latest_target = None
            self.last_target_ros_stamp = float("-inf")
            topics = config["topics"]
            self.status_pub = self.create_publisher(String, topics["status"], 10)
            # Preview mode does not even create command publishers.
            self.group_pub = self.create_publisher(JointGroupCommand, topics["group_command"], 10) if self.execute else None
            self.single_pub = self.create_publisher(JointSingleCommand, topics["single_command"], 10) if self.execute else None
            self.backend = InterbotixBackend(settings, publish_group=self.send_group, publish_single=self.send_single)
            self.arm = JointMotion(self.backend, limits=self.model.limits_by_name, **config["monitor"])
            self.gripper = GripperAction(self.backend, feedback_timeout=config["monitor"]["feedback_timeout"])
            # Sensor callbacks must run while a task callback waits for stop confirmation.
            sensors = ReentrantCallbackGroup()
            self.create_subscription(JointState, topics["joints"], self.joints, qos_profile_sensor_data, callback_group=sensors)
            self.create_subscription(Odometry, topics["odom"], self.odometry, qos_profile_sensor_data)
            self.create_subscription(String, topics["target"], self.target, 10)
            self.create_subscription(String, topics["request"], self.request, 10)
            self.create_timer(.05, self.tick)
            self.publish({"state": "READY_FOR_REQUESTS", "execute": self.execute, "allow_base_motion": False})

        def ros_now(self):
            return self.get_clock().now().nanoseconds/1e9

        def source_time(self, stamp):
            return measurement_time(stamp, ros_now=self.ros_now(), monotonic_now=time.monotonic(),
                                    max_age=self.config["monitor"]["feedback_timeout"])

        def publish(self, data):
            message = String()
            message.data = json.dumps({"allow_base_motion": False, **data}, allow_nan=False)
            self.status_pub.publish(message)

        def send_group(self, group, values):
            if self.group_pub is None:
                raise RuntimeError("PREVIEW_MODE")
            message = JointGroupCommand()
            message.name, message.cmd = group, values
            self.group_pub.publish(message)

        def send_single(self, joint, value):
            if self.single_pub is None:
                raise RuntimeError("PREVIEW_MODE")
            message = JointSingleCommand()
            message.name, message.cmd = joint, float(value)
            self.single_pub.publish(message)

        def joints(self, message):
            try:
                self.backend.ingest(message.name, message.position, stamp=self.source_time(stamp_seconds(message.header.stamp)))
                self.observer.feedback = self.backend.read_feedback()
            except (ValueError, KeyError) as exc:
                self.get_logger().warning(f"Joint feedback rejected: {exc}")

        def odometry(self, message):
            try:
                twist = message.twist.twist
                self.observer.update_base(stamp=self.source_time(stamp_seconds(message.header.stamp)),
                                          linear=[twist.linear.x, twist.linear.y, twist.linear.z],
                                          angular=[twist.angular.x, twist.angular.y, twist.angular.z])
            except ValueError as exc:
                self.get_logger().warning(f"Odometry rejected: {exc}")

        def target(self, message):
            try:
                data = json.loads(message.data)
                stamp = float(data["stamp"])
                mono_stamp = self.source_time(stamp)
                if stamp <= self.last_target_ros_stamp:
                    return
                self.last_target_ros_stamp = stamp
                if data.get("valid") is not True:
                    self.latest_target = self.observer.target = None
                    return
                if data.get("marker_id") != self.config["vision"]["marker_id"]:
                    raise ValueError("UNEXPECTED_MARKER_ID")
                pose = Pose(data["frame"], mono_stamp, data["matrix"], "aruco")
                if pose.frame != self.config["frames"]["base"]:
                    raise ValueError("TARGET_FRAME_MISMATCH")
                self.latest_target = self.observer.target = pose
            except (ValueError, KeyError, TypeError) as exc:
                self.latest_target = self.observer.target = None
                self.get_logger().warning(f"Target rejected: {exc}")

        def request(self, message):
            data = {}
            try:
                if len(message.data) > 16384:
                    raise ValueError("REQUEST_TOO_LARGE")
                data = json.loads(message.data)
                if not isinstance(data, dict):
                    raise ValueError("REQUEST_MUST_BE_OBJECT")
                operation, request_id = data["operation"], data["request_id"]
                if not isinstance(request_id, str) or not request_id.strip():
                    raise ValueError("INVALID_REQUEST_ID")
                now = time.monotonic()
                if operation == "cancel":
                    if not self.task or not self.task.active or request_id != self.task.active.request_id:
                        raise ValueError("NO_MATCHING_ACTIVE_REQUEST")
                    self.publish(asdict(self.task.poll(now=now, cancel=True)))
                    return
                if self.task and request_id in self.task.records:
                    self.publish(asdict(self.task.submit(operation, request_id, now=now)))
                    return
                if self.task and (self.task.active is not None or self.task.mode == "FAULT"):
                    raise ValueError("BUSY_OR_RECOVERY_REQUIRED")
                if operation == "pick":
                    mode = data.get("target_mode", "vision")
                    if mode == "fixed":
                        if self.config.get("fixed_marker_pose") is None:
                            raise ValueError("FIXED_TARGET_NOT_CONFIGURED")
                        target = Pose(self.config["frames"]["base"], now, self.config["fixed_marker_pose"], "fixed_configuration")
                    elif mode == "vision" and self.latest_target is not None:
                        target = self.latest_target
                    else:
                        raise ValueError("NO_VALID_TARGET")
                    positions = self.backend.read_feedback().positions_by_name()
                    plan = self.planner.plan(target, now=now, initial={name: positions[name] for name in JOINTS},
                                             place_position=self.config["place_position"], carry_position=self.config["carry_position"],
                                             carry_pitch=self.config["carry_pitch"])
                    if not self.execute:
                        self.publish({"request_id": request_id, "state": "PREVIEW_ONLY", "plan": plan, "allow_base_motion": False})
                        return
                    if self.task is None:
                        self.task = PickPlaceTask(self.arm, self.gripper, self.observer, poses=plan["poses"], **self.config["task"])
                    else:
                        self.task.replace_poses(plan["poses"])
                if not self.execute or self.task is None:
                    raise ValueError("NO_EXECUTABLE_TASK")
                self.publish(asdict(self.task.submit(operation, request_id, now=now)))
            except Exception as exc:
                self.publish({"request_id": data.get("request_id") if isinstance(data, dict) else None,
                              "state": "REJECTED", "reason": str(exc), "suggestion": getattr(exc, "suggestion", None),
                              "allow_base_motion": False})

        def tick(self):
            now = time.monotonic()
            if self.task and self.task.active:
                result = self.task.poll(now=now)
                self.publish({**asdict(result), "allow_base_motion": False})
            else:
                allowed = False
                try:
                    allowed = navigation_allowed(self.task, self.observer.observe(), now, self.config["task"]["observation_timeout"])
                except (ValueError, KeyError):
                    pass
                self.publish({"state": self.task.mode if self.task else "IDLE", "allow_base_motion": allowed})

        def stop_on_shutdown(self):
            if self.task and self.task.active:
                self.task.poll(now=time.monotonic(), cancel=True)

    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = TaskNode()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        if node:
            # Executor may no longer deliver samples: never claim an unconfirmed stop succeeded.
            node.stop_on_shutdown()
    finally:
        if node and node.task and node.task.active:
            try:
                node.stop_on_shutdown()
            except Exception as exc:
                node.get_logger().error(f"Shutdown stop could not be confirmed: {exc}")
        executor.shutdown()
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def vision_main(args=None):
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.time import Time
        from rclpy.duration import Duration
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image, CameraInfo
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformListener
    except ImportError as exc:
        raise RuntimeError("ROS2 Humble and tf2_ros must be sourced before running vision_node") from exc
    from .vision import Camera, ArucoLocator

    class VisionNode(Node):
        def __init__(self):
            super().__init__("rpai_pick_place_vision")
            self.config = _load(self)
            if self.config["vision"]["marker_size"] is None or self.config["vision"]["marker_id"] is None:
                raise ValueError("Measure marker size and set marker ID before starting vision")
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.locator = None
            self.target_pub = self.create_publisher(String, self.config["topics"]["target"], 10)
            self.status_pub = self.create_publisher(String, self.config["topics"]["vision_status"], 10)
            self.create_subscription(CameraInfo, self.config["topics"]["camera_info"], self.camera_info, qos_profile_sensor_data)
            self.create_subscription(Image, self.config["topics"]["image"], self.image, qos_profile_sensor_data)

        def camera_info(self, message):
            try:
                if message.header.frame_id != self.config["frames"]["camera"] or message.distortion_model not in ("plumb_bob", "rational_polynomial"):
                    raise ValueError("CAMERA_FRAME_OR_DISTORTION_MODEL")
                if (message.binning_x not in (0, 1) or message.binning_y not in (0, 1)
                    or message.roi.x_offset or message.roi.y_offset
                    or message.roi.width not in (0, message.width) or message.roi.height not in (0, message.height)):
                    raise ValueError("CROPPED_CAMERA_INFO_UNSUPPORTED")
                camera = Camera(message.header.frame_id, message.width, message.height, np.array(message.k).reshape(3, 3), np.array(message.d))
                self.locator = ArucoLocator(camera, **self.config["vision"])
            except (ValueError, TypeError) as exc:
                self.locator = None
                self.get_logger().warning(str(exc))

        def image(self, message):
            stamp = stamp_seconds(message.header.stamp)
            result = {"valid": False, "stamp": stamp}
            try:
                if self.locator is None or message.header.frame_id != self.config["frames"]["camera"]:
                    raise ValueError("CAMERA_INFO_NOT_READY_OR_FRAME_MISMATCH")
                now_ros = self.get_clock().now().nanoseconds/1e9
                if not 0 <= now_ros-stamp <= self.config["planning"]["max_target_age"]:
                    raise ValueError("STALE_IMAGE")
                detected = self.locator.detect(image_to_bgr(message), stamp=stamp)
                tf = self.buffer.lookup_transform(self.config["frames"]["base"], detected.pose.frame,
                                                  Time.from_msg(message.header.stamp), timeout=Duration(seconds=.05))
                t, q = tf.transform.translation, tf.transform.rotation
                # TF2 already evaluated the chain at the acquisition time, never at Time(0).
                transform = Transform(self.config["frames"]["base"], detected.pose.frame,
                                      rigid(quaternion_rotation([q.x, q.y, q.z, q.w]), [t.x, t.y, t.z]), stamp)
                pose = transform.apply(detected.pose, max_skew=0)
                result.update(valid=True, frame=pose.frame, matrix=pose.matrix.tolist(), marker_id=detected.marker_id,
                              reprojection_error_px=detected.reprojection_error_px)
            except Exception as exc:
                result["reason"] = str(exc)
            encoded = String()
            encoded.data = json.dumps(result, allow_nan=False)
            self.target_pub.publish(encoded)
            self.status_pub.publish(encoded)

    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        node = VisionNode()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description="ROS2 nodes; task defaults to read-only preview")
    parser.add_argument("node", choices=("task", "vision"))
    options, ros_arguments = parser.parse_known_args()
    (task_main if options.node == "task" else vision_main)(ros_arguments)
