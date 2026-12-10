#!/usr/bin/env python3
"""Run one headless Gazebo full-lap trial inside Docker and save telemetry CSV + plots."""

from __future__ import annotations

import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool


class LapWatcher(Node):
    """Monitors /odom and /line_detected to stop cleanly right after 1 full lap or loss."""

    def __init__(self) -> None:
        super().__init__("lap_watcher_node", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.t0_ns: int | None = None
        self.sim_t: float = 0.0
        self.cum_dist: float = 0.0
        self.last_xy: tuple[float, float] | None = None
        self.latest_xy: tuple[float, float] = (-1.30, -3.20)
        self.cmd_vx: float = 0.0
        self.cmd_wz: float = 0.0
        self.detected: bool = False
        self.saw_line: bool = False
        self.zero_speed_lost_sec: float = 0.0
        self.last_check_sim_t: float = 0.0
        self.done_reason: str | None = None

        self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.create_subscription(Bool, "/line_detected", self._det_cb, 10)
        self.create_subscription(Twist, "/cmd_vel", self._cmd_cb, 10)

    def _odom_cb(self, msg: Odometry) -> None:
        now_ns = self.get_clock().now().nanoseconds
        if now_ns <= 0:
            return
        if self.t0_ns is None:
            self.t0_ns = now_ns
        self.sim_t = (now_ns - self.t0_ns) * 1e-9
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        self.latest_xy = (x, y)
        if self.last_xy is not None:
            self.cum_dist += math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)

        # Complete 1 counter-clockwise lap returning past start (-1.30, -3.20)
        if self.cum_dist > 19.0 and self.sim_t > 35.0 and y < -2.7 and x >= -1.30:
            self.done_reason = f"LAP_COMPLETE (t={self.sim_t:.2f}s, dist={self.cum_dist:.2f}m)"

        # Check sustained lost-and-stopped state (STOP_LOST)
        dt = max(0.0, self.sim_t - self.last_check_sim_t)
        self.last_check_sim_t = self.sim_t
        if self.saw_line and not self.detected and abs(self.cmd_vx) < 1e-3 and abs(self.cmd_wz) < 1e-3:
            self.zero_speed_lost_sec += dt
            if self.zero_speed_lost_sec > 1.5:
                self.done_reason = f"STOP_LOST (t={self.sim_t:.2f}s, dist={self.cum_dist:.2f}m)"
        else:
            self.zero_speed_lost_sec = 0.0

        if self.sim_t > 125.0:
            self.done_reason = f"SIM_TIMEOUT (t={self.sim_t:.2f}s, dist={self.cum_dist:.2f}m)"

    def _det_cb(self, msg: Bool) -> None:
        self.detected = bool(msg.data)
        if self.detected:
            self.saw_line = True

    def _cmd_cb(self, msg: Twist) -> None:
        self.cmd_vx = float(msg.linear.x)
        self.cmd_wz = float(msg.angular.z)


def main() -> None:
    if len(sys.argv) < 2:
        print("Usage: run_ablation_trial.py <out_dir> [param=val ...]")
        sys.exit(2)

    out_dir = Path(sys.argv[1])
    out_dir.mkdir(parents=True, exist_ok=True)
    overrides = sys.argv[2:]

    params_file = "/ros2_ws/install/line_follower_sim/share/line_follower_sim/config/line_follower_params.yaml"
    if not os.path.exists(params_file):
        params_file = "/ros2_ws/src/line_follower_sim/config/line_follower_params.yaml"

    procs: list[subprocess.Popen] = []
    try:
        p_world = subprocess.Popen(
            ["ros2", "launch", "line_follower_sim", "circuit_world.launch.py", "gui:=false"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )
        procs.append(p_world)

        p_det = subprocess.Popen(
            [
                "ros2", "run", "line_follower_sim", "line_detector",
                "--ros-args", "--params-file", params_file,
                "-p", "use_sim_time:=true",
                "-p", "publish_debug_image:=false",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )
        procs.append(p_det)

        pid_cmd = [
            "ros2", "run", "line_follower_sim", "pid_controller",
            "--ros-args", "--params-file", params_file,
            "-p", "use_sim_time:=true",
        ]
        for ov in overrides:
            pid_cmd.extend(["-p", ov])
        p_pid = subprocess.Popen(
            pid_cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )
        procs.append(p_pid)

        p_tel = subprocess.Popen(
            [
                "ros2", "run", "line_follower_sim", "telemetry_logger",
                "--ros-args", "--params-file", params_file,
                "-p", "use_sim_time:=true",
                "-p", f"output_dir:={out_dir}",
                "-p", "save_interval_sec:=2.0",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            preexec_fn=os.setsid,
        )
        procs.append(p_tel)

        rclpy.init()
        watcher = LapWatcher()
        wall_start = time.monotonic()
        last_print = 0.0
        while rclpy.ok() and watcher.done_reason is None:
            rclpy.spin_once(watcher, timeout_sec=0.1)
            now_w = time.monotonic()
            if now_w - last_print > 15.0:
                print(
                    f"  [t_wall={now_w - wall_start:.1f}s] t_sim={watcher.sim_t:.2f}s dist={watcher.cum_dist:.2f}m pos=({watcher.latest_xy[0]:.2f},{watcher.latest_xy[1]:.2f}) det={watcher.detected}",
                    flush=True,
                )
                last_print = now_w
            if now_w - wall_start > 180.0:
                watcher.done_reason = f"WALL_TIMEOUT (t_sim={watcher.sim_t:.2f}s, dist={watcher.cum_dist:.2f}m)"

        reason = watcher.done_reason or "UNKNOWN"
        print(f"FINISHED {out_dir.name}: {reason}", flush=True)
        watcher.destroy_node()
        rclpy.shutdown()

        # Gracefully flush telemetry node first before killing Gazebo
        os.killpg(os.getpgid(p_tel.pid), signal.SIGINT)
        try:
            p_tel.wait(timeout=8)
        except subprocess.TimeoutExpired:
            pass
    finally:
        for p in reversed(procs):
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGTERM)
            except Exception:
                pass
        time.sleep(1.0)
        for p in reversed(procs):
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGKILL)
            except Exception:
                pass


if __name__ == "__main__":
    main()
