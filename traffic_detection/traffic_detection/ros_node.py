"""ROS 2 节点：定时抓取最新相机帧，推理，发布 0/1/2/3。

线程模型：
    - 图像回调只做 cv_bridge 转换 + 存"最新一帧"，很快返回。
    - 定时器每 period_sec 取走最新帧跑推理；如果这期间来了多帧，旧帧被直接丢掉。
      这样推理慢的时候不会积压，导航拿到的一定是较新的画面。

发布：
    /traffic_detection/state   std_msgs/Int32 (或 Int8)  0/1/2/3
    /traffic_detection/debug   std_msgs/String            JSON，含框/置信度/耗时
    /traffic_detection/image_annotated  sensor_msgs/Image （可选）
"""

from __future__ import annotations

import json
import threading
import time
from typing import Optional, Tuple

import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Int8, Int32, String

from .config import AppConfig
from .decision import DecisionFilter
from .draw import annotate
from .pipeline import DetectionPipeline, PipelineResult
from .protocol import CODE_TO_NAME, NEGATIVE

STATE_MSG_TYPES = {
    "int32": Int32,
    "int8": Int8,
}


class TrafficDetectionNode(Node):
    def __init__(self, cfg: AppConfig) -> None:
        super().__init__("traffic_detection")
        self.cfg = cfg
        self.pipeline = DetectionPipeline(cfg)
        self.decision = DecisionFilter(
            window_size=cfg.decision.window_size,
            min_red_frames=cfg.decision.min_red_frames,
            min_stop_frames=cfg.decision.min_stop_frames,
            min_green_frames=cfg.decision.min_green_frames,
        )
        self.bridge = CvBridge()

        # 最新帧
        self._lock = threading.Lock()
        self._latest: Optional[Tuple[object, object]] = None
        self._last_frame_rx: Optional[object] = None

        # 状态
        self._last_state = NEGATIVE
        self._last_raw = NEGATIVE
        self._last_logged_state: Optional[int] = None
        self._frames = 0
        self._last_heartbeat = time.monotonic()
        self._last_warn = 0.0
        self._last_error = 0.0

        # QoS
        if cfg.camera.qos == "sensor_data":
            image_qos = qos_profile_sensor_data
        else:
            image_qos = QoSProfile(
                depth=10,
                history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE,
            )

        # 订阅
        self.subscription = self.create_subscription(
            Image, cfg.camera.topic, self._on_image, image_qos
        )

        # 发布
        self.state_msg_type = STATE_MSG_TYPES[cfg.topics.state_type]
        self.state_pub = self.create_publisher(self.state_msg_type, cfg.topics.state, 10)
        self.debug_pub = self.create_publisher(String, cfg.topics.debug, 10)
        self.image_pub = None
        if cfg.detection.publish_annotated:
            # 2 Hz 的标注图用 RELIABLE：可靠发布端对 reliable / best_effort 订阅都兼容，
            # RViz 默认是 reliable，这样不用改 RViz 的 QoS。
            self.image_pub = self.create_publisher(
                Image, cfg.topics.image, QoSProfile(depth=1)
            )

        # 定时扫描
        self.timer = self.create_timer(cfg.detection.period_sec, self._on_timer)

        self.get_logger().info("================ Traffic Detection ================")
        self.get_logger().info(f"preset           : {cfg.preset}")
        self.get_logger().info(f"model            : {cfg.model.path}")
        self.get_logger().info(
            f"model input      : {self.pipeline.engine.input_w}x{self.pipeline.engine.input_h}, "
            f"device={cfg.model.device}"
        )
        self.get_logger().info(f"class_names      : {self.pipeline.class_names}")
        self.get_logger().info(f"camera           : {cfg.camera.topic} (qos={cfg.camera.qos})")
        self.get_logger().info(
            f"detect period    : {cfg.detection.period_sec:.2f}s, "
            f"conf={cfg.detection.confidence_threshold:.2f}, "
            f"nms_iou={cfg.detection.nms_iou_threshold:.2f}"
        )
        self.get_logger().info(
            f"decision         : window={cfg.decision.window_size}, "
            f"red>={cfg.decision.min_red_frames}, stop>={cfg.decision.min_stop_frames}, "
            f"green>={cfg.decision.min_green_frames}"
        )
        self.get_logger().info(
            f"state topic      : {cfg.topics.state} "
            f"(std_msgs/{'Int8' if cfg.topics.state_type == 'int8' else 'Int32'})"
        )
        self.get_logger().info("code: 0=negative 1=green 2=red 3=stop_sign")
        self.get_logger().info("====================================================")

    # ------------------------------------------------------------------
    # 相机
    # ------------------------------------------------------------------
    def _on_image(self, msg: Image) -> None:
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self._warn_throttled(f"图像转换失败: {exc}")
            return

        with self._lock:
            self._latest = (frame, msg.header)
        self._last_frame_rx = self.get_clock().now()

    # ------------------------------------------------------------------
    # 定时检测
    # ------------------------------------------------------------------
    def _on_timer(self) -> None:
        now = self.get_clock().now()
        with self._lock:
            item = self._latest
            self._latest = None

        if item is None:
            self._handle_no_new_frame(now)
            return

        frame, header = item
        try:
            result = self.pipeline.run(frame)
        except Exception as exc:
            self._error_throttled(f"推理失败: {exc}")
            self._last_state = NEGATIVE
            self._last_raw = NEGATIVE
            self._publish(NEGATIVE, None, header, now, error=True)
            return

        state = self.decision.update(result.raw_code)
        self._last_state = state
        self._last_raw = result.raw_code
        self._frames += 1

        self._publish(state, result, header, now, frame=frame)

    def _handle_no_new_frame(self, now) -> None:
        if self._last_frame_rx is None:
            self._warn_throttled(f"还没有收到图像，等待 {self.cfg.camera.topic} ...")
            self._last_state = NEGATIVE
            self._publish(NEGATIVE, None, None, now, stale=True)
            return

        age_sec = (now - self._last_frame_rx).nanoseconds / 1e9
        if age_sec > self.cfg.camera.frame_timeout_sec:
            self._warn_throttled(
                f"超过 {self.cfg.camera.frame_timeout_sec:.1f}s 没有新图像，发布 0(negative)"
            )
            self._last_state = NEGATIVE
            self._publish(NEGATIVE, None, None, now, stale=True)
        else:
            # 相机帧率低于检测频率：这一拍没有新帧，保持上一次状态，避免误判
            self._publish(self._last_state, None, None, now, stale=False)

    # ------------------------------------------------------------------
    # 发布
    # ------------------------------------------------------------------
    def _publish(
        self,
        state: int,
        result: Optional[PipelineResult],
        header,
        now,
        stale: bool = False,
        error: bool = False,
        frame=None,
    ) -> None:
        self.state_pub.publish(self.state_msg_type(data=int(state)))

        detections = result.detections if result is not None else []
        payload = {
            "stamp": round(now.nanoseconds / 1e9, 6),
            "state": int(state),
            "state_name": CODE_TO_NAME.get(int(state), "unknown"),
            "raw_code": int(result.raw_code) if result is not None else int(self._last_raw),
            "raw_name": CODE_TO_NAME.get(
                int(result.raw_code) if result is not None else int(self._last_raw), "unknown"
            ),
            "preset": self.cfg.preset,
            "stale": bool(stale),
            "error": bool(error),
            "window": self.decision.window,
            "inference_ms": round(result.latency_ms, 2) if result is not None else None,
            "frame_age_ms": self._frame_age_ms(header, now),
            "detections": [det.to_dict() for det in detections],
        }
        self.debug_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

        if result is not None and self.image_pub is not None and frame is not None:
            annotated = annotate(
                frame_bgr=frame,
                detections=detections,
                state=int(state),
                latency_ms=result.latency_ms,
                raw_code=int(result.raw_code),
            )
            msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
            if header is not None:
                msg.header = header
            self.image_pub.publish(msg)

        if self._last_logged_state != int(state):
            best = max(detections, key=lambda d: d.confidence) if detections else None
            detail = (
                f"{best.class_name} {best.confidence:.2f}" if best is not None else "no detection"
            )
            previous = "init" if self._last_logged_state is None else str(self._last_logged_state)
            self.get_logger().info(
                f"状态 {previous} -> {int(state)} "
                f"({CODE_TO_NAME.get(int(state), '?')}); "
                f"raw={payload['raw_code']}; {detail}"
            )
            self._last_logged_state = int(state)

        self._heartbeat(result)

    @staticmethod
    def _frame_age_ms(header, now) -> Optional[float]:
        if header is None:
            return None
        try:
            if header.stamp.sec == 0 and header.stamp.nanosec == 0:
                return None
            age = (now - Time.from_msg(header.stamp)).nanoseconds / 1e6
        except Exception:
            return None
        # 时钟不同步时会出现荒谬值，直接不报
        if age < -1000.0 or age > 60000.0:
            return None
        return round(float(age), 1)

    def _heartbeat(self, result: Optional[PipelineResult]) -> None:
        interval = self.cfg.logging.heartbeat_sec
        if interval <= 0:
            return
        now = time.monotonic()
        if now - self._last_heartbeat < interval:
            return
        self._last_heartbeat = now
        infer = f"{result.latency_ms:.1f}ms" if result is not None else "n/a"
        self.get_logger().info(
            f"心跳: state={self._last_state} frames={self._frames} last_infer={infer}"
        )

    # ------------------------------------------------------------------
    # 限频日志
    # ------------------------------------------------------------------
    def _warn_throttled(self, text: str) -> None:
        now = time.monotonic()
        if now - self._last_warn >= 5.0:
            self._last_warn = now
            self.get_logger().warning(text)

    def _error_throttled(self, text: str) -> None:
        now = time.monotonic()
        if now - self._last_error >= 5.0:
            self._last_error = now
            self.get_logger().error(text)


def run_node(cfg: AppConfig) -> int:
    rclpy.init()
    node = None
    try:
        node = TrafficDetectionNode(cfg)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
