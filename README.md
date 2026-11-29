# ROS 2 Humble Vision-Based Line Follower Simulation

Containerized **ROS 2 Humble** and **Gazebo Classic 11** simulation of a camera-guided differential-drive line follower robot for the **IEL Robotics Final Project**.

![5-Zone Diagnostic Circuit Trajectory](docs/images/trajectory_xy.png)

---

## Features & Architecture

* **Containerized Stack:** Built on `osrf/ros:humble-desktop` with `ros-humble-gazebo-ros-pkgs`, OpenCV, `cv_bridge`, `xacro`, `rviz2`, and `matplotlib`, tested with WSLg X11/Wayland GUI forwarding on WSL2.
* **Custom Robot URDF/Xacro (`urdf/`):** Compact differential-drive chassis (`0.220 × 0.140 × 0.050 m`, `0.180 m` wheel separation, `0.035 m` wheel radius, low-friction rear caster) with an elevated RGB camera mast (`320×240` @ `30 Hz`, `60°` FOV, `31.5°` downward tilt).
* **5-Zone Diagnostic Circuit (`worlds/`, `models/`):** Deterministic `4096 × 4096 px` (`10 m × 10 m`) world with a `5.5 cm` black line (`~24.0 m` loop) engineered so every segment isolates a specific robot capability:
  1. **Zone 1 — Straightaway:** Steady-state tracking accuracy and zero hunting.
  2. **Zone 2 — Wide Curve (`R = 1.60 m`):** Proportional steering (`Kp`) stability.
  3. **Zone 3 — S-Curve Chicane (`R = 0.55 m`):** Yaw reversal damping (`Kd`) without oscillation.
  4. **Zone 4 — Sharp 90° Turn (`R = 0.15 m`):** Controller saturation & adaptive corner speed slowdown.
  5. **Zone 5 — Broken-Line Gap (`0.22 m` break):** Vision loss detection and bounded `GAP_COAST` recovery.
* **Modular ROS 2 Python Nodes (`line_follower_sim/`):**

| Node | Subscribes | Publishes | Purpose |
| :--- | :--- | :--- | :--- |
| `line_detector_node` | `/camera/image_raw` | `/line_error`, `/line_detected`, `/line_detector/debug_image` | Lower ROI (`50%..92%`) Gaussian + binary thresholding, dominant contour centroid, live HUD overlay |
| `pid_controller_node` | `/line_error`, `/line_detected` | `/cmd_vel` | `30 Hz` PID steering with anti-windup, adaptive speed (`0.12..0.34 m/s`), `TRACK → GAP_COAST → SEARCH → STOP_LOST` recovery |
| `telemetry_logger_node` | `/odom`, `/line_error`, `/line_detected`, `/cmd_vel` | *(writes `output/`)* | `20 Hz` CSV trace (`telemetry_run.csv`) and automated plots (`trajectory_xy.png`, `pid_response.png`) |

---

## Verified Full-Lap Telemetry

With default parameters in [line_follower_params.yaml](ros2_ws/src/line_follower_sim/config/line_follower_params.yaml) (`kp=2.0, ki=0.05, kd=0.25, base_speed=0.34, min_speed=0.12`), the robot completes the `~24.0 m` circuit autonomously in **79.5 s**:

* **RMS / Mean |Normalized Error|:** `0.1232` RMS / `0.0831` mean (`1,291` detected active samples)
* **Peak |Normalized Error|:** `0.5188` (Zone 4 90° turn)
* **Linear Velocity (`cmd_vel.linear.x`):** `0.183 m/s` min / `0.316 m/s` mean / `0.340 m/s` max
* **Zone 5 Gap Traversal:** Clean `GAP_COAST` transition (`0.25 m/s`, `wz=0.0`) across the `0.22 m` gap with immediate re-acquisition

![Closed-Loop PID Response](docs/images/pid_response.png)

---

## Quick Start (Docker + WSL2 / Linux)

1. **Clone & build the container image:**
   ```bash
   git clone git@github.com:EvanDSiever/Line-Follower-Robot.git
   cd Line-Follower-Robot
   docker compose build
   ```

2. **Launch the complete simulation (Gazebo + RViz2 + Vision + PID + Telemetry):**
   ```bash
   docker compose run --rm --name line_follower_sim sim ros2 launch line_follower_sim simulation.launch.py
   ```
   Optional launch arguments:
   * `gui:=false` — run Gazebo headless (`gzserver` only)
   * `rviz:=false` — disable RViz2
   * `enable_telemetry:=false` — disable CSV/plot logging

3. **Run automated unit tests inside Docker:**
   ```bash
   docker compose run --rm sim python3 -m pytest -v /ros2_ws/src/line_follower_sim/test
   ```

4. **Dynamic runtime PID tuning (in a second terminal attached to the container):**
   ```bash
   docker exec -it line_follower_sim /entrypoint.sh ros2 param set /pid_controller_node kp 2.2
   ```

---

## Repository Layout & Demo Resources

* **5-Minute Video Playbook:** [docs/DEMO_SCRIPT.md](docs/DEMO_SCRIPT.md)
* **Reference Plots & Debug Captures:** [docs/images/](docs/images/)
* **Container Definition:** [docker/Dockerfile](docker/Dockerfile), [docker-compose.yml](docker-compose.yml)
* **ROS 2 Package:** [ros2_ws/src/line_follower_sim/](ros2_ws/src/line_follower_sim/)
