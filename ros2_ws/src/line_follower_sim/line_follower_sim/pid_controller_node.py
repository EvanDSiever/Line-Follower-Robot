"""PID steering controller with adaptive speed and bounded gap recovery."""

from dataclasses import dataclass

import numpy as np
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64


@dataclass
class PidConfig:
    """Tunable parameters for PID line following and recovery."""

    kp: float = 2.0
    ki: float = 0.05
    kd: float = 0.25
    integral_limit: float = 0.6
    derivative_alpha: float = 0.35
    base_speed: float = 0.34
    min_speed: float = 0.12
    speed_error_gain: float = 0.85
    max_angular_speed: float = 2.2
    gap_error_threshold: float = 0.28
    gap_coast_speed: float = 0.25
    gap_coast_time: float = 1.25
    search_angular_speed: float = 0.90
    search_linear_speed: float = 0.04
    search_timeout: float = 4.0
    vision_timeout: float = 0.50


class LineFollowingController:
    """Stateful PID + adaptive speed + line-loss recovery logic (framework-agnostic)."""

    def __init__(self, config: PidConfig) -> None:
        self.config = config
        self._integral = 0.0
        self._prev_error = 0.0
        self._filtered_deriv = 0.0
        self._last_nonzero_sign = 1.0
        self._last_seen_error = 0.0
        self._lost_elapsed = 0.0
        self._has_seen_line = False
        self._was_detected = False

    def reset(self) -> None:
        """Reset integrator and recovery timers."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._filtered_deriv = 0.0
        self._lost_elapsed = 0.0
        self._was_detected = False

    def step(self, detected: bool, error: float, dt: float) -> tuple[float, float, str]:
        """Compute (linear_x, angular_z, mode) for one control tick."""
        dt = float(np.clip(dt, 0.005, 0.15))

        if detected:
            if not self._was_detected:
                # Avoid a derivative spike right when re-acquiring the line after a gap
                self._prev_error = error
                self._filtered_deriv = 0.0
            self._has_seen_line = True
            self._was_detected = True
            self._lost_elapsed = 0.0
            self._last_seen_error = error
            if abs(error) > 0.03:
                self._last_nonzero_sign = 1.0 if error > 0.0 else -1.0

            self._integral = float(
                np.clip(
                    self._integral + error * dt,
                    -self.config.integral_limit,
                    self.config.integral_limit,
                )
            )
            raw_deriv = (error - self._prev_error) / dt
            alpha = float(np.clip(self.config.derivative_alpha, 0.05, 1.0))
            self._filtered_deriv = alpha * raw_deriv + (1.0 - alpha) * self._filtered_deriv
            self._prev_error = error

            # Negative feedback: line left of center (error < 0) -> steer left (+angular_z)
            angular_z = -(
                self.config.kp * error
                + self.config.ki * self._integral
                + self.config.kd * self._filtered_deriv
            )
            angular_z = float(
                np.clip(angular_z, -self.config.max_angular_speed, self.config.max_angular_speed)
            )

            speed_scale = max(0.0, 1.0 - self.config.speed_error_gain * abs(error))
            linear_x = max(self.config.min_speed, self.config.base_speed * speed_scale)
            return float(linear_x), angular_z, 'TRACK'

        # Line is not currently detected
        self._was_detected = False
        if not self._has_seen_line:
            return 0.0, 0.0, 'WAIT_LINE'

        self._lost_elapsed += dt
        # Decay integrator gently during gaps so steering doesn't wind up
        self._integral *= 0.90

        # If entered loss while centered (e.g., broken-line gap), coast straight first
        if (
            abs(self._last_seen_error) < self.config.gap_error_threshold
            and self._lost_elapsed <= self.config.gap_coast_time
        ):
            return float(self.config.gap_coast_speed), 0.0, 'GAP_COAST'

        if self._lost_elapsed <= self.config.gap_coast_time + self.config.search_timeout:
            steer_dir = -1.0 if self._last_nonzero_sign > 0.0 else 1.0
            return (
                float(self.config.search_linear_speed),
                float(steer_dir * self.config.search_angular_speed),
                'SEARCH',
            )

        return 0.0, 0.0, 'STOP_LOST'


class PidControllerNode(Node):
    """ROS 2 node converting /line_error & /line_detected into /cmd_vel Twist commands."""

    def __init__(self) -> None:
        super().__init__('pid_controller_node')
        self._declare_parameters()
        self._config = self._load_config()
        self._controller = LineFollowingController(self._config)
        self.add_on_set_parameters_callback(self._on_parameters_changed)

        self._latest_error = 0.0
        self._latest_detected = False
        self._last_msg_wall_ns: int | None = None
        self._last_tick_ns = self.get_clock().now().nanoseconds
        self._last_mode = 'INIT'

        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Float64, '/line_error', self._error_cb, 10)
        self.create_subscription(Bool, '/line_detected', self._detected_cb, 10)

        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._timer = self.create_timer(1.0 / max(1.0, rate_hz), self._control_tick)
        self.get_logger().info(
            f'pid_controller_node started at {rate_hz:.1f} Hz '
            f'(kp={self._config.kp}, ki={self._config.ki}, kd={self._config.kd}, '
            f'base_speed={self._config.base_speed})'
        )

    def _declare_parameters(self) -> None:
        defaults = PidConfig()
        self.declare_parameter('control_rate_hz', 30.0)
        for field_name, val in defaults.__dict__.items():
            self.declare_parameter(field_name, float(val))

    def _load_config(self) -> PidConfig:
        defaults = PidConfig()
        kwargs = {
            name: float(self.get_parameter(name).value)
            for name in defaults.__dict__.keys()
        }
        return PidConfig(**kwargs)

    def _on_parameters_changed(self, params) -> SetParametersResult:
        for param in params:
            if hasattr(self._config, param.name):
                setattr(self._config, param.name, float(param.value))
        return SetParametersResult(successful=True)

    def _error_cb(self, msg: Float64) -> None:
        self._latest_error = float(msg.data)
        self._last_msg_wall_ns = self.get_clock().now().nanoseconds

    def _detected_cb(self, msg: Bool) -> None:
        self._latest_detected = bool(msg.data)
        self._last_msg_wall_ns = self.get_clock().now().nanoseconds

    def _control_tick(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        dt = (now_ns - self._last_tick_ns) * 1e-9
        if dt <= 0.0:
            return
        self._last_tick_ns = now_ns

        twist = Twist()
        if self._last_msg_wall_ns is None:
            self._cmd_pub.publish(twist)
            return

        msg_age = (now_ns - self._last_msg_wall_ns) * 1e-9
        if msg_age > self._config.vision_timeout:
            self._cmd_pub.publish(twist)
            if self._last_mode != 'STALE_VISION':
                self.get_logger().warn('Vision stream timed out; stopping robot safely.')
                self._last_mode = 'STALE_VISION'
            return

        vx, wz, mode = self._controller.step(self._latest_detected, self._latest_error, dt)
        twist.linear.x = vx
        twist.angular.z = wz
        self._cmd_pub.publish(twist)

        if mode != self._last_mode:
            self.get_logger().info(f'Controller mode -> {mode} (vx={vx:.2f}, wz={wz:.2f})')
            self._last_mode = mode


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PidControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Publish zero velocity on shutdown so Gazebo stops cleanly
        try:
            node._cmd_pub.publish(Twist())
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
