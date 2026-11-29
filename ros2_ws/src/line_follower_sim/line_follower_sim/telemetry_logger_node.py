"""Telemetry CSV logger and matplotlib figure generator for report plots."""

import atexit
import csv
import math
import os
from dataclasses import dataclass

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64

from line_follower_sim.track_generator import build_circuit_strokes


@dataclass
class TelemetrySample:
    """Single synchronized telemetry record."""

    t_sec: float
    x: float
    y: float
    yaw: float
    line_error: float
    line_detected: bool
    cmd_linear_x: float
    cmd_angular_z: float


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract planar yaw angle from quaternion."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def save_telemetry_outputs(samples: list[TelemetrySample], output_dir: str) -> None:
    """Write CSV log and generate trajectory_xy.png and pid_response.png."""
    if len(samples) < 5:
        return

    os.makedirs(output_dir, exist_ok=True)
    csv_path = os.path.join(output_dir, 'telemetry_run.csv')
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow([
            't_sec', 'x_m', 'y_m', 'yaw_rad',
            'line_error', 'line_detected', 'cmd_linear_x', 'cmd_angular_z',
        ])
        for s in samples:
            writer.writerow([
                f'{s.t_sec:.3f}', f'{s.x:.4f}', f'{s.y:.4f}', f'{s.yaw:.4f}',
                f'{s.line_error:.4f}', int(s.line_detected),
                f'{s.cmd_linear_x:.4f}', f'{s.cmd_angular_z:.4f}',
            ])

    t = [s.t_sec for s in samples]
    xs = [s.x for s in samples]
    ys = [s.y for s in samples]
    errs = [s.line_error for s in samples]
    det = [s.line_detected for s in samples]
    vxs = [s.cmd_linear_x for s in samples]
    wzs = [s.cmd_angular_z for s in samples]

    # Plot 1: 2D Gazebo odometry trajectory overlaid on the 5-Zone Circuit centerline
    fig_xy, ax_xy = plt.subplots(figsize=(7.2, 7.2), dpi=160)
    for idx, stroke in enumerate(build_circuit_strokes()):
        sx = [p[0] for p in stroke]
        sy = [p[1] for p in stroke]
        ax_xy.plot(
            sx, sy, color='#202124', linewidth=4.0, alpha=0.35,
            label='Reference Track (5.5 cm)' if idx == 0 else None,
        )
    ax_xy.plot(xs, ys, color='#1a73e8', linewidth=2.0, label='Robot Odometry Path')
    ax_xy.scatter([xs[0]], [ys[0]], color='#137333', s=70, zorder=5, label='Start')
    ax_xy.scatter([xs[-1]], [ys[-1]], color='#d93025', s=70, marker='X', zorder=5, label='End')

    zone_notes = [
        (0.0, -3.58, 'Zone 1: Straightaway'),
        (3.55, -2.65, 'Zone 2: Wide Curve'),
        (2.15, 0.55, 'Zone 3: S-Chicane'),
        (3.65, 3.45, 'Zone 4: 90-deg Turn'),
        (0.39, 3.55, 'Zone 5: 0.22 m Gap'),
    ]
    for zx, zy, label in zone_notes:
        ax_xy.text(zx, zy, label, fontsize=8.5, color='#3c4043', ha='center')

    ax_xy.set_aspect('equal', adjustable='box')
    ax_xy.set_xlim(-3.3, 4.6)
    ax_xy.set_ylim(-4.1, 4.1)
    ax_xy.set_xlabel('World X (m)')
    ax_xy.set_ylabel('World Y (m)')
    ax_xy.set_title('5-Zone Diagnostic Circuit: Reference Track vs Robot Trajectory')
    ax_xy.grid(True, linestyle='--', alpha=0.4)
    ax_xy.legend(loc='center', fontsize=9.0, framealpha=0.92)
    fig_xy.tight_layout()
    fig_xy.savefig(os.path.join(output_dir, 'trajectory_xy.png'))
    plt.close(fig_xy)

    # Plot 2: PID lateral error, adaptive forward speed, and steering response
    fig_pid, axes = plt.subplots(3, 1, figsize=(9.0, 7.0), dpi=160, sharex=True)
    axes[0].plot(t, errs, color='#1a73e8', linewidth=1.3, label='Normalized Line Error')
    axes[0].axhline(0.0, color='#5f6368', linewidth=0.8, linestyle='--')
    for i in range(len(t) - 1):
        if not det[i]:
            axes[0].axvspan(t[i], t[i + 1], color='#fce8e6', alpha=0.85)
    axes[0].set_ylabel('Line Error')
    axes[0].set_ylim(-1.1, 1.1)
    axes[0].set_title('Closed-Loop PID Tracking Response (Shaded Red = Line Gap / Lost)')
    axes[0].grid(True, linestyle='--', alpha=0.4)

    axes[1].plot(t, vxs, color='#137333', linewidth=1.3)
    axes[1].set_ylabel('Linear X (m/s)')
    axes[1].grid(True, linestyle='--', alpha=0.4)

    axes[2].plot(t, wzs, color='#e37400', linewidth=1.3)
    axes[2].set_ylabel('Angular Z (rad/s)')
    axes[2].set_xlabel('Simulation Time (s)')
    axes[2].grid(True, linestyle='--', alpha=0.4)

    fig_pid.tight_layout()
    fig_pid.savefig(os.path.join(output_dir, 'pid_response.png'))
    plt.close(fig_pid)


class TelemetryLoggerNode(Node):
    """Logs synchronized tracking telemetry to CSV and periodically refreshes report plots."""

    def __init__(self) -> None:
        super().__init__('telemetry_logger_node')
        self.declare_parameter('output_dir', '/ros2_ws/output')
        self.declare_parameter('sample_rate_hz', 20.0)
        self.declare_parameter('save_interval_sec', 5.0)

        self._output_dir = str(self.get_parameter('output_dir').value)
        sample_hz = float(self.get_parameter('sample_rate_hz').value)
        save_interval = float(self.get_parameter('save_interval_sec').value)

        self._t0_ns: int | None = None
        self._odom: Odometry | None = None
        self._line_error = 0.0
        self._line_detected = False
        self._cmd_vx = 0.0
        self._cmd_wz = 0.0
        self._samples: list[TelemetrySample] = []

        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.create_subscription(Float64, '/line_error', self._err_cb, 10)
        self.create_subscription(Bool, '/line_detected', self._det_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)

        self.create_timer(1.0 / max(1.0, sample_hz), self._sample_tick)
        self.create_timer(max(1.0, save_interval), self.flush_outputs)
        atexit.register(self.flush_outputs)

        self.get_logger().info(f'telemetry_logger_node writing to {self._output_dir}')

    def _odom_cb(self, msg: Odometry) -> None:
        self._odom = msg

    def _err_cb(self, msg: Float64) -> None:
        self._line_error = float(msg.data)

    def _det_cb(self, msg: Bool) -> None:
        self._line_detected = bool(msg.data)

    def _cmd_cb(self, msg: Twist) -> None:
        self._cmd_vx = float(msg.linear.x)
        self._cmd_wz = float(msg.angular.z)

    def _sample_tick(self) -> None:
        if self._odom is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        if self._t0_ns is None:
            self._t0_ns = now_ns
        t_sec = (now_ns - self._t0_ns) * 1e-9
        pos = self._odom.pose.pose.position
        ori = self._odom.pose.pose.orientation
        yaw = _quat_to_yaw(ori.x, ori.y, ori.z, ori.w)

        self._samples.append(
            TelemetrySample(
                t_sec=t_sec,
                x=float(pos.x),
                y=float(pos.y),
                yaw=yaw,
                line_error=self._line_error,
                line_detected=self._line_detected,
                cmd_linear_x=self._cmd_vx,
                cmd_angular_z=self._cmd_wz,
            )
        )

    def flush_outputs(self) -> None:
        """Persist CSV and PNG figures safely."""
        save_telemetry_outputs(self._samples, self._output_dir)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TelemetryLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.flush_outputs()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
