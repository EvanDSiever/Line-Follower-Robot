# ROS 2 Humble Vision-Based Line Follower Simulation

Containerized ROS 2 Humble and Gazebo Classic 11 simulation of a camera-guided differential-drive line follower robot for the **IEL Robotics Final Project**.

## Architecture Overview

* **Environment:** Docker (`osrf/ros:humble-desktop`) with WSLg X11/Wayland GUI forwarding (`Gazebo` + `RViz2`).
* **Robot (`urdf/`):** Custom compact differential-drive robot with two driven wheels, rear caster, and a forward/downward-angled RGB camera.
* **World (`worlds/`, `models/`):** Five-Zone Diagnostic Circuit (straightaway, wide curve, S-curve chicane, sharp 90° bend, and short broken-line gap) where each feature validates a distinct tracking or recovery behavior.
* **ROS 2 Python Nodes (`line_follower_sim/`):**
  1. `line_detector_node` — OpenCV ROI thresholding, centroid lateral error (`/line_error`), and annotated debug overlay (`/line_detector/debug_image`).
  2. `pid_controller_node` — Live-tunable PID steering, adaptive cornering speed, and bounded gap recovery (`/cmd_vel`).
  3. `telemetry_logger_node` — Toggleable CSV logger and automated report plot generator.

## Quick Start (Docker + WSL2)

1. Clone the repository:
   ```bash
   git clone git@github.com:EvanDSiever/Line-Follower-Robot.git
   cd Line-Follower-Robot
   ```
2. Build the ROS 2 Humble container:
   ```bash
   docker compose build
   ```
3. Verify WSLg GUI forwarding inside the container:
   ```bash
   docker compose run --rm sim bash -c "glxinfo -B | grep -E 'direct rendering|OpenGL' && rviz2"
   ```
4. Launch the simulation (available once Milestones 2–6 are completed):
   ```bash
   docker compose run --rm sim ros2 launch line_follower_sim simulation.launch.py
   ```

## Project Milestones

* **Milestone 1:** Docker + WSLg environment & ROS 2 Humble `line_follower_sim` package scaffold *(current)*
* **Milestone 2:** Custom differential-drive robot URDF/Xacro & Gazebo plugins
* **Milestone 3:** Five-Zone Diagnostic Circuit world & spawn launch
* **Milestone 4:** Vision `line_detector_node` & OpenCV debug feed
* **Milestone 5:** `pid_controller_node` & `telemetry_logger_node`
* **Milestone 6:** RViz2 preset, verification plots, & 5-minute demonstration guide
