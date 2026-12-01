#!/usr/bin/env python3
"""订阅检测状态并打印变化。

用法：
    source /opt/ros/$ROS_DISTRO/setup.bash
    python3 examples/subscribe_state.py

如果 config.yaml 里把 topics.state_type 改成了 int8，
把下面的 Int32 改成 Int8 即可。
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32

STATE_NAMES = {
    0: "negative",
    1: "green",
    2: "red",
    3: "stop_sign",
}


class StateListener(Node):
    def __init__(self):
        super().__init__("traffic_state_listener")
        self.last_code = None
        self.subscription = self.create_subscription(
            Int32, "/traffic_detection/state", self.on_state, 10
        )
        self.get_logger().info("等待 /traffic_detection/state ...")

    def on_state(self, msg):
        code = int(msg.data)
        if code != self.last_code:
            self.get_logger().info(
                f"state: {code} ({STATE_NAMES.get(code, 'unknown')})"
            )
            self.last_code = code


def main():
    rclpy.init()
    node = StateListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
