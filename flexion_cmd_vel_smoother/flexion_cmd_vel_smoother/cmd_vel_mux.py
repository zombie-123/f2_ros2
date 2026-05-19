from dataclasses import dataclass
from typing import List

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


@dataclass
class _Source:
    topic: str
    timeout: float
    priority: int
    last_msg: Twist
    last_msg_ns: int


class CmdVelMux(Node):
    def __init__(self) -> None:
        super().__init__("cmd_vel_mux")

        self.declare_parameter("topics", ["cmd_vel_joy", "cmd_vel_nav"])
        self.declare_parameter("timeouts", [0.3, 0.5])
        self.declare_parameter("priorities", [100, 50])
        self.declare_parameter("output_topic", "cmd_vel_raw")
        self.declare_parameter("rate", 50.0)

        topics = list(self.get_parameter("topics").value)
        timeouts = list(self.get_parameter("timeouts").value)
        priorities = list(self.get_parameter("priorities").value)
        self._output_topic = str(self.get_parameter("output_topic").value)
        rate = float(self.get_parameter("rate").value)

        if not topics:
            raise RuntimeError("topics must be non-empty")
        if len(timeouts) != len(topics) or len(priorities) != len(topics):
            raise RuntimeError("topics/timeouts/priorities must have the same length")

        now_ns = self.get_clock().now().nanoseconds
        self._sources: List[_Source] = []
        for i, topic in enumerate(topics):
            self._sources.append(
                _Source(
                    topic=str(topic),
                    timeout=float(timeouts[i]),
                    priority=int(priorities[i]),
                    last_msg=Twist(),
                    last_msg_ns=now_ns,
                )
            )

        self._pub = self.create_publisher(Twist, self._output_topic, 10)
        for idx, source in enumerate(self._sources):
            self.create_subscription(
                Twist,
                source.topic,
                lambda msg, i=idx: self._on_input(i, msg),
                10,
            )

        tick_rate = max(5.0, min(200.0, rate))
        self._timer = self.create_timer(1.0 / tick_rate, self._on_tick)

    def _on_input(self, idx: int, msg: Twist) -> None:
        source = self._sources[idx]
        source.last_msg = msg
        source.last_msg_ns = self.get_clock().now().nanoseconds

    def _on_tick(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        now_s = now_ns / 1e9

        best_idx = None
        best_prio = None
        for i, source in enumerate(self._sources):
            timeout = max(0.0, float(source.timeout))
            last_s = source.last_msg_ns / 1e9
            if timeout > 0.0 and (now_s - last_s) > timeout:
                continue
            if best_prio is None or source.priority > best_prio:
                best_prio = source.priority
                best_idx = i

        out = Twist()
        if best_idx is not None:
            msg = self._sources[best_idx].last_msg
            out.linear.x = float(msg.linear.x)
            out.linear.y = float(msg.linear.y)
            out.linear.z = float(msg.linear.z)
            out.angular.x = float(msg.angular.x)
            out.angular.y = float(msg.angular.y)
            out.angular.z = float(msg.angular.z)
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

