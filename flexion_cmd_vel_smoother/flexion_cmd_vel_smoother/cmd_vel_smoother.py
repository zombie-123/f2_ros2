import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def _step_towards(current: float, target: float, dt: float, accel: float, decel: float) -> float:
    if dt <= 0.0:
        return current
    delta = target - current
    if abs(delta) < 1e-9:
        return target
    limit = accel if delta > 0.0 else decel
    limit = max(0.0, float(limit))
    max_step = limit * dt
    if abs(delta) <= max_step:
        return target
    return current + math.copysign(max_step, delta)


class CmdVelSmoother(Node):
    def __init__(self) -> None:
        super().__init__("cmd_vel_smoother")

        self.declare_parameter("input_topic", "cmd_vel_raw")
        self.declare_parameter("output_topic", "cmd_vel")
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("timeout", 0.5)
        self.declare_parameter("max_accel_linear", 0.08)
        self.declare_parameter("max_decel_linear", 0.12)
        self.declare_parameter("max_accel_angular", 0.4)
        self.declare_parameter("max_decel_angular", 0.6)

        self._input_topic = str(self.get_parameter("input_topic").value)
        self._output_topic = str(self.get_parameter("output_topic").value)
        rate = float(self.get_parameter("rate").value)
        self._timeout = float(self.get_parameter("timeout").value)

        self._max_accel_linear = float(self.get_parameter("max_accel_linear").value)
        self._max_decel_linear = float(self.get_parameter("max_decel_linear").value)
        self._max_accel_angular = float(self.get_parameter("max_accel_angular").value)
        self._max_decel_angular = float(self.get_parameter("max_decel_angular").value)

        self._target = Twist()
        self._current = Twist()

        now_ns = self.get_clock().now().nanoseconds
        self._last_input_ns = now_ns
        self._last_tick_ns = now_ns

        self._pub = self.create_publisher(Twist, self._output_topic, 10)
        self._sub = self.create_subscription(Twist, self._input_topic, self._on_input, 10)

        tick_rate = _clamp(rate, 5.0, 200.0)
        self._timer = self.create_timer(1.0 / tick_rate, self._on_tick)

    def _on_input(self, msg: Twist) -> None:
        self._target = msg
        self._last_input_ns = self.get_clock().now().nanoseconds

    def _on_tick(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        dt = (now_ns - self._last_tick_ns) / 1e9
        self._last_tick_ns = now_ns
        dt = _clamp(dt, 0.0, 0.1)

        since_input = (now_ns - self._last_input_ns) / 1e9
        if self._timeout > 0.0 and since_input > self._timeout:
            self._target = Twist()

        self._current.linear.x = _step_towards(
            self._current.linear.x, self._target.linear.x, dt, self._max_accel_linear, self._max_decel_linear
        )
        self._current.angular.z = _step_towards(
            self._current.angular.z, self._target.angular.z, dt, self._max_accel_angular, self._max_decel_angular
        )

        out = Twist()
        out.linear.x = float(self._current.linear.x)
        out.angular.z = float(self._current.angular.z)
        self._pub.publish(out)


def main() -> None:
    rclpy.init()
    node = CmdVelSmoother()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

