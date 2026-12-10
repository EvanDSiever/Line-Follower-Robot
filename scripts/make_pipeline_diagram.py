#!/usr/bin/env python3
"""Generate Figure 1.4: Step-by-step telemetry acquisition and data-processing pipeline."""

from __future__ import annotations

from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch

REPO_ROOT = Path(__file__).resolve().parent.parent
OUT_PNG = REPO_ROOT / "docs" / "images" / "data_acquisition_pipeline.png"


def draw_box(
    ax: plt.Axes,
    x: float,
    y: float,
    w: float,
    h: float,
    title: str,
    body_lines: list[str],
    title_size: float = 10.6,
    body_size: float = 9.3,
) -> None:
    """Draw a clean black-and-white technical block matching Figure 1.1 style."""
    box = FancyBboxPatch(
        (x, y),
        w,
        h,
        boxstyle="square,pad=0",
        linewidth=1.35,
        edgecolor="#111111",
        facecolor="#ffffff",
        zorder=2,
    )
    ax.add_patch(box)

    top_pad = 0.22
    ax.text(
        x + w / 2.0,
        y + h - top_pad,
        title,
        ha="center",
        va="top",
        fontsize=title_size,
        fontweight="bold",
        color="#111111",
        zorder=3,
    )
    if body_lines:
        body_text = "\n".join(body_lines)
        ax.text(
            x + w / 2.0,
            y + (h - top_pad - 0.14) / 2.0,
            body_text,
            ha="center",
            va="center",
            fontsize=body_size,
            color="#111111",
            linespacing=1.34,
            zorder=3,
        )


def draw_arrow(
    ax: plt.Axes,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    label: str = "",
    lx: float | None = None,
    ly: float | None = None,
    ha: str = "center",
    va: str = "center",
    label_size: float = 8.9,
) -> None:
    """Draw a crisp straight arrow with optional non-overlapping label."""
    ax.annotate(
        "",
        xy=(x1, y1),
        xytext=(x0, y0),
        arrowprops=dict(arrowstyle="-|>,head_width=0.28,head_length=0.45", color="#111111", lw=1.3),
        zorder=4,
    )
    if label:
        tx = (x0 + x1) / 2.0 if lx is None else lx
        ty = (y0 + y1) / 2.0 if ly is None else ly
        ax.text(
            tx,
            ty,
            label,
            ha=ha,
            va=va,
            fontsize=label_size,
            color="#111111",
            bbox=dict(boxstyle="square,pad=0.14", facecolor="#ffffff", edgecolor="none"),
            zorder=5,
        )


def draw_ortho_arrow(
    ax: plt.Axes,
    pts: list[tuple[float, float]],
    label: str = "",
    lx: float = 0.0,
    ly: float = 0.0,
    ha: str = "center",
    va: str = "center",
    label_size: float = 8.9,
) -> None:
    """Draw a clean multi-segment orthogonal connector ending in an arrowhead."""
    if len(pts) > 2:
        xs = [p[0] for p in pts[:-1]]
        ys = [p[1] for p in pts[:-1]]
        ax.plot(xs, ys, color="#111111", lw=1.3, solid_capstyle="butt", zorder=4)
    x0, y0 = pts[-2]
    x1, y1 = pts[-1]
    draw_arrow(ax, x0, y0, x1, y1)
    if label:
        ax.text(
            lx,
            ly,
            label,
            ha=ha,
            va=va,
            fontsize=label_size,
            color="#111111",
            bbox=dict(boxstyle="square,pad=0.14", facecolor="#ffffff", edgecolor="none"),
            zorder=5,
        )


def main() -> None:
    """Render the end-to-end telemetry provenance diagram."""
    fig, ax = plt.subplots(figsize=(10.8, 10.6), dpi=220)
    fig.patch.set_facecolor("#ffffff")
    ax.set_facecolor("#ffffff")
    ax.set_xlim(0.0, 10.8)
    ax.set_ylim(0.0, 11.2)
    ax.axis("off")

    ax.text(
        5.0,
        10.92,
        "Telemetry Acquisition and Processing Pipeline",
        ha="center",
        va="center",
        fontsize=13.2,
        fontweight="bold",
        color="#111111",
    )

    # ── STEP 1: Track & Gazebo Simulation ──
    draw_box(
        ax,
        0.35,
        9.15,
        4.15,
        1.32,
        "1A. Deterministic Track Generation",
        [
            "track_generator.py (Python + Pillow)",
            "4096x4096 px board (10x10 m, 5.5 cm black loop)",
            "Saves diagnostic_track.png (Fig. 1.3)",
        ],
    )
    draw_box(
        ax,
        5.20,
        9.15,
        4.30,
        1.32,
        "1B. Gazebo Classic 11 Physics (1000 Hz)",
        [
            "circuit_world.launch.py (ambient 0.85, shadows off)",
            "line_follower_bot spawns (-1.30, -3.20, yaw 0.0)",
            "camera_controller (30 Hz) | diff_drive (50 Hz)",
        ],
    )
    draw_arrow(ax, 4.50, 9.81, 5.20, 9.81)

    # ── STEP 2: Closed-Loop ROS 2 Processing ──
    draw_box(
        ax,
        0.35,
        7.00,
        4.15,
        1.38,
        "2A. Vision Processing (line_detector_node.py)",
        [
            "Subscribes: /camera/image_raw (320x240, 30 Hz)",
            "50%-92% ROI, blur 5x5, threshold <= 95, centroid",
            "Publishes: /line_error [-1,+1], /line_detected",
        ],
    )
    draw_box(
        ax,
        5.20,
        7.00,
        4.30,
        1.38,
        "2B. Control Law (pid_controller_node.py)",
        [
            "Subscribes: /line_error, /line_detected (30 Hz)",
            "PID steering + adaptive v + GAP_COAST / SEARCH",
            "Publishes: /cmd_vel (linear.x, angular.z)",
        ],
    )
    # 1B -> 2A orthogonally (/camera/image_raw)
    draw_ortho_arrow(
        ax,
        [(6.0, 9.15), (6.0, 8.78), (2.42, 8.78), (2.42, 8.38)],
        label="/camera/image_raw (30 Hz)",
        lx=4.20,
        ly=8.78,
    )
    # 2A -> 2B (/line_error, /line_detected)
    draw_arrow(ax, 4.50, 7.69, 5.20, 7.69)
    # 2B -> 1B closed-loop feedback (/cmd_vel)
    draw_arrow(
        ax,
        7.65,
        8.38,
        7.65,
        9.15,
        label="/cmd_vel feedback",
        lx=7.78,
        ly=8.77,
        ha="left",
    )

    # ── STEP 3: Headless Orchestration & Synchronized CSV Logging ──
    draw_box(
        ax,
        0.35,
        4.55,
        9.15,
        1.70,
        "3. Headless Trial Orchestration & Synchronized Logging (Docker + use_sim_time=true)",
        [
            "scripts/run_ablation_trial.py launches 4 isolated runs with line_follower_params.yaml overrides:",
            "baseline (default) | high_speed (0.48 m/s) | no_kd (kd=0.0) | no_adaptive (speed_error_gain=0.0)",
            "LapWatcher monitors /odom distance (> 19.0 m, x >= -1.30) and stops cleanly at LAP_COMPLETE.",
            "telemetry_logger_node.py (20 Hz timer) samples latest /odom, /line_error, /line_detected, /cmd_vel.",
        ],
    )
    # 2A -> Step 3 (/line_error, /line_detected)
    draw_arrow(
        ax,
        2.42,
        7.00,
        2.42,
        6.25,
        label="/line_error, /line_detected",
        lx=2.55,
        ly=6.63,
        ha="left",
    )
    # 2B -> Step 3 (/cmd_vel)
    draw_arrow(
        ax,
        6.80,
        7.00,
        6.80,
        6.25,
        label="/cmd_vel",
        lx=6.93,
        ly=6.63,
        ha="left",
    )
    # 1B -> Step 3 clean outer-right bypass (/odom 50 Hz)
    draw_ortho_arrow(
        ax,
        [(9.50, 9.81), (10.22, 9.81), (10.22, 5.40), (9.50, 5.40)],
        label="/odom\n(50 Hz)",
        lx=10.22,
        ly=7.65,
    )

    # ── STEP 4: CSV Storage ──
    draw_box(
        ax,
        0.85,
        2.85,
        8.15,
        1.02,
        "4. Raw Audited Trial Telemetry Logs (docs/telemetry/<trial>/telemetry_run.csv)",
        [
            "Columns: t_sec, x_m, y_m, yaw_rad, line_error, line_detected, cmd_linear_x, cmd_angular_z",
            "Recorded laps: baseline (1,357 rows), high_speed (1,004), no_kd (1,357), no_adaptive (1,252)",
        ],
    )
    draw_arrow(ax, 4.92, 4.55, 4.92, 3.87, label="20 Hz CSV flush", lx=5.06, ly=4.21, ha="left")

    # ── STEP 5: Final Python Processing & Report Outputs ──
    draw_box(
        ax,
        0.35,
        0.45,
        2.95,
        1.70,
        "5A. Baseline Node Plots",
        [
            "telemetry_logger_node.py",
            "(Matplotlib save helper)",
            "-> trajectory_xy.png (Fig. 1.5)",
            "-> pid_response.png (Fig. 1.6)",
        ],
        body_size=8.9,
    )
    draw_box(
        ax,
        3.50,
        0.45,
        3.05,
        1.70,
        "5B. Quantitative Tables",
        [
            "compute_telemetry_summary.py",
            "(Python CSV audit script)",
            "-> Zone 1-5 RMS, peak |e|,",
            "   min v, max |w| (Tables 8-10)",
        ],
        body_size=8.9,
    )
    draw_box(
        ax,
        6.75,
        0.45,
        2.95,
        1.70,
        "5C. Ablation Comparison",
        [
            "make_ablation_figure.py",
            "(NumPy + Matplotlib, Gemini AI)",
            "-> ablation_comparison.png",
            "   (Fig. 1.7)",
        ],
        body_size=8.9,
    )

    draw_ortho_arrow(ax, [(2.30, 2.85), (2.30, 2.50), (1.825, 2.50), (1.825, 2.15)])
    draw_arrow(ax, 5.025, 2.85, 5.025, 2.15)
    draw_ortho_arrow(ax, [(7.55, 2.85), (7.55, 2.50), (8.225, 2.50), (8.225, 2.15)])

    fig.tight_layout(pad=0.3)
    OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT_PNG, facecolor="#ffffff", bbox_inches="tight", pad_inches=0.14)
    plt.close(fig)
    print(f"Saved {OUT_PNG}")


if __name__ == "__main__":
    main()
