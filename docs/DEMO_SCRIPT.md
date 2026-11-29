# 5-Minute Demonstration Video Script & Recording Guide

This guide structures a crisp 5-minute walkthrough covering every project requirement: Dockerized ROS 2 Humble execution, vision-based line detection, track engineering rationale, live simulation, and quantitative evaluation.

---

## Pre-Recording Setup (Before Starting OBS / Screen Recorder)

1. Open two terminals inside the repository directory:
   - **Terminal 1 (Simulation Runner):**
     ```bash
     docker compose run --rm --name line_follower_sim sim ros2 launch line_follower_sim simulation.launch.py
     ```
   - **Terminal 2 (Interactive ROS 2 CLI inside the running container, opened once sim starts):**
     ```bash
     docker exec -it line_follower_sim /entrypoint.sh bash
     ```
2. Arrange your screen with **Gazebo** on the left half and **RViz2** (showing `RobotModel`, `Odometry` trail, `/camera/image_raw`, and `/line_detector/debug_image`) on the right half, leaving Terminal 2 accessible at the bottom.

---

## Timestamped Walkthrough (0:00 – 5:00)

### 0:00 – 0:45 | Introduction & Dockerized ROS 2 Humble Setup
* **On Screen:** Show `README.md`, `docker/Dockerfile`, and `docker-compose.yml` briefly, then point at the running Gazebo + RViz2 windows launched via `simulation.launch.py`.
* **Talking Points:**
  * "This is our IEL Robotics Final Project: a vision-based line follower robot running in **ROS 2 Humble** and **Gazebo Classic 11**."
  * "Everything runs inside **Docker** (`osrf/ros:humble-desktop`) with WSLg X11/Wayland GUI forwarding, so there is no native host ROS installation."
  * "Instead of IR/photodiode arrays, the robot uses a forward/downward-angled **320×240 RGB camera** (`31.5°` pitch) mounted on a custom differential-drive URDF."

### 0:45 – 1:45 | ROS 2 Node Graph & 5-Zone Diagnostic Track Rationale
* **Command in Terminal 2:**
  ```bash
  ros2 node list
  ros2 topic list
  rqt_graph &
  ```
* **On Screen:** Show `rqt_graph` (`/camera/image_raw` → `line_detector_node` → `/line_error`, `/line_detected` → `pid_controller_node` → `/cmd_vel` → Gazebo; plus `telemetry_logger_node`), then pan Gazebo top-down over the circuit labels.
* **Talking Points:**
  * Explain the 3 decoupled Python (`rclpy`) nodes: `line_detector_node`, `pid_controller_node`, and `telemetry_logger_node`.
  * Explain why each of the **5 zones** in the `24.0 m` track exists:
    1. **Zone 1 (Straightaway):** tests baseline cruise speed (`0.34 m/s`) and steady-state zero hunting.
    2. **Zone 2 (Wide Smooth Curve, `R=1.60 m`):** tests proportional steering (`Kp=2.0`) under steady curvature.
    3. **Zone 3 (S-Curve Chicane, `R=0.55 m`):** tests curvature reversal and derivative damping (`Kd=0.25`) without oscillation.
    4. **Zone 4 (Sharp 90° Turn, `R=0.15 m`):** tests controller saturation and **adaptive forward slowdown** (`0.34 → 0.12 m/s`) so the robot pivots cleanly without overshooting.
    5. **Zone 5 (`0.22 m` Broken-Line Gap):** tests vision loss detection (`line_detected=False`) and the **bounded `GAP_COAST` recovery** state machine.

### 1:45 – 3:15 | Live Autonomous Lap & OpenCV Vision Overlay
* **On Screen:** Focus closely on **RViz2's `Line Detector Debug` panel** (`/line_detector/debug_image`) alongside **Gazebo** as the robot completes a full ~80 s lap.
* **Talking Points:**
  * Point out the green ROI rectangle (`rows 50%..92%`), detected contour mask, yellow center reference line, red centroid crosshair, and live `err=...` HUD banner.
  * Narrate what happens live as the robot hits **Zone 3** (error flips smoothly `+` to `−`), **Zone 4** (linear speed slows down automatically around the 90° bend), and **Zone 5** (banner flashes red `LINE: LOST` for ~0.8 s while `pid_controller_node` enters `GAP_COAST` straight across the break and re-acquires immediately!).

### 3:15 – 4:15 | Live Parameter Inspection & Dynamic Tuning
* **Commands in Terminal 2:**
  ```bash
  ros2 topic echo /line_error --once
  ros2 param get /pid_controller_node kp
  ros2 param set /pid_controller_node base_speed 0.25
  ros2 param set /pid_controller_node base_speed 0.34
  ```
* **Talking Points:**
  * Show that vision thresholds and PID gains are exposed via `config/line_follower_params.yaml` and dynamically tunable at runtime via `add_on_set_parameters_callback` without restarting Gazebo.

### 4:15 – 5:00 | Quantitative Telemetry Results & Conclusion
* **On Screen:** Open `docs/images/trajectory_xy.png` and `docs/images/pid_response.png` (generated automatically by `telemetry_logger_node` into `output/`).
* **Talking Points:**
  * Highlight the measured full-lap results (`79.5 s` lap, `0.1232` RMS / `0.0831` mean normalized lateral error, `0.5188` peak error at the 90° corner, `0.183 m/s` minimum cornering speed, and clean `GAP_COAST` gap crossing).
  * Wrap up by pointing to the GitHub repository and technical documentation report.
