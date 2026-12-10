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
    title_size: float = 12.2,
    body_size: float = 10.6,
    checks: list[tuple[FancyBboxPatch, list]] | None = None,
) -> None:
    """Draw a black-and-white technical block with readable typography and generous padding."""
    box = FancyBboxPatch(
        (x, y),
        w,
        h,
        boxstyle="square,pad=0",
        linewidth=1.5,
        edgecolor="#111111",
        facecolor="#ffffff",
        zorder=2,
    )
    ax.add_patch(box)

    top_pad = 0.13
    t_title = ax.text(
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
    texts = [t_title]
    if body_lines:
        body_text = "\n".join(body_lines)
        t_body = ax.text(
            x + w / 2.0,
            y + (h - top_pad - 0.22) / 2.0,
            body_text,
            ha="center",
            va="center",
            fontsize=body_size,
            color="#111111",
            linespacing=1.34,
            zorder=3,
        )
        texts.append(t_body)
    if checks is not None:
        checks.append((box, texts))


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
    label_size: float = 10.3,
) -> None:
    """Draw a straight technical connector arrow with optional non-overlapping label."""
    ax.annotate(
        "",
        xy=(x1, y1),
        xytext=(x0, y0),
        arrowprops=dict(arrowstyle="-|>,head_width=0.22,head_length=0.36", color="#111111", lw=1.4),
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
    label_size: float = 10.3,
) -> None:
    """Draw a multi-segment orthogonal connector ending in an arrowhead."""
    if len(pts) > 2:
        xs = [p[0] for p in pts[:-1]]
        ys = [p[1] for p in pts[:-1]]
        ax.plot(xs, ys, color="#111111", lw=1.4, solid_capstyle="butt", zorder=4)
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


def assert_text_fits(fig: plt.Figure, ax: plt.Axes, checks: list[tuple[FancyBboxPatch, list]]) -> None:
    """Verify every rendered text block stays well inside its parent box borders."""
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    inv = ax.transData.inverted()
    errors: list[str] = []
    for box, texts in checks:
        bx0, by0 = box.get_x(), box.get_y()
        bx1, by1 = bx0 + box.get_width(), by0 + box.get_height()
        for t in texts:
            bb = t.get_window_extent(renderer=renderer)
            (tx0, ty0), (tx1, ty1) = inv.transform([[bb.x0, bb.y0], [bb.x1, bb.y1]])
            if tx0 < bx0 + 0.06 or tx1 > bx1 - 0.06 or ty0 < by0 + 0.05 or ty1 > by1 - 0.05:
                errors.append(
                    f"{t.get_text()!r}: text=({tx0:.2f}..{tx1:.2f}, {ty0:.2f}..{ty1:.2f}) "
                    f"vs box=({bx0:.2f}..{bx1:.2f}, {by0:.2f}..{by1:.2f})"
                )
    if errors:
        raise RuntimeError("Text overflow(s):\n" + "\n".join(errors))


def main() -> None:
    """Render the end-to-end telemetry provenance diagram at high legibility."""
    # Compact logical canvas (8.52 x 10.6 in) yields large printed fonts inside Letter pages
    fig, ax = plt.subplots(figsize=(8.58, 10.6), dpi=240)
    fig.patch.set_facecolor("#ffffff")
    ax.set_facecolor("#ffffff")
    ax.set_xlim(0.0, 8.58)
    ax.set_ylim(0.0, 10.6)
    ax.axis("off")

    checks: list[tuple[FancyBboxPatch, list]] = []

    ax.text(
        4.26,
        10.35,
        "Telemetry Acquisition and Processing Pipeline",
        ha="center",
        va="center",
        fontsize=14.6,
        fontweight="bold",
        color="#111111",
    )

    # ── STEP 1: Track & Gazebo Simulation ──
    draw_box(
        ax,
        0.12,
        8.45,
        3.48,
        1.52,
        "1A. Track Generation",
        [
            "track_generator.py (Pillow)",
            "4096x4096 px (10x10 m board)",
            "5.5 cm black loop ->",
            "diagnostic_track.png (Fig. 1.3)",
        ],
        checks=checks,
    )
    draw_box(
        ax,
        4.00,
        8.45,
        3.52,
        1.52,
        "1B. Gazebo 11 (1000 Hz)",
        [
            "circuit_world.launch.py",
            "Bot spawn (-1.30, -3.20, yaw 0)",
            "ambient 0.85, shadows off",
            "camera (30 Hz) & diff_drive",
        ],
        checks=checks,
    )
    draw_arrow(ax, 3.60, 9.21, 4.00, 9.21)

    # ── STEP 2: Closed-Loop ROS 2 Processing ──
    draw_box(
        ax,
        0.12,
        6.10,
        3.48,
        1.56,
        "2A. Vision Processing",
        [
            "line_detector_node.py",
            "Sub: /camera/image_raw (30 Hz)",
            "50%-92% ROI, blur 5x5, <= 95",
            "Pub: /line_error, /line_detected",
        ],
        checks=checks,
    )
    draw_box(
        ax,
        4.00,
        6.10,
        3.52,
        1.56,
        "2B. Control Law",
        [
            "pid_controller_node.py",
            "Sub: /line_error, /line_detected",
            "PID steering + adaptive v",
            "Pub: /cmd_vel (v, omega)",
        ],
        checks=checks,
    )
    # 1B -> 2A orthogonally (/camera/image_raw)
    draw_ortho_arrow(
        ax,
        [(4.82, 8.45), (4.82, 8.05), (1.86, 8.05), (1.86, 7.66)],
        label="/camera/image_raw (30 Hz)",
        lx=3.34,
        ly=8.05,
    )
    # 2A -> 2B (/line_error, /line_detected)
    draw_arrow(ax, 3.60, 6.88, 4.00, 6.88)
    # 2B -> 1B closed-loop feedback (/cmd_vel)
    draw_arrow(
        ax,
        5.88,
        7.66,
        5.88,
        8.45,
        label="/cmd_vel feedback",
        lx=6.00,
        ly=8.05,
        ha="left",
    )

    # ── STEP 3: Headless Orchestration & Synchronized CSV Logging ──
    draw_box(
        ax,
        0.12,
        3.78,
        7.40,
        1.78,
        "3. Headless Trials & Logging (Docker, use_sim_time=true)",
        [
            "scripts/run_ablation_trial.py runs 4 isolated param sweeps:",
            "baseline | high_speed (0.48) | no_kd (0.0) | no_adaptive (0.0)",
            "LapWatcher stops at LAP_COMPLETE (dist > 19 m, x >= -1.30)",
            "telemetry_logger_node.py (20 Hz) logs /odom, error, /cmd_vel",
        ],
        checks=checks,
    )
    # 2A -> Step 3
    draw_arrow(
        ax,
        1.86,
        6.10,
        1.86,
        5.56,
        label="/line_error, /line_detected",
        lx=1.98,
        ly=5.83,
        ha="left",
    )
    # 2B -> Step 3
    draw_arrow(
        ax,
        5.62,
        6.10,
        5.62,
        5.56,
        label="/cmd_vel",
        lx=5.74,
        ly=5.83,
        ha="left",
    )
    # 1B -> Step 3 outer-right bypass (/odom 50 Hz)
    draw_ortho_arrow(
        ax,
        [(7.52, 9.21), (8.02, 9.21), (8.02, 4.67), (7.52, 4.67)],
        label="/odom\n(50 Hz)",
        lx=8.02,
        ly=6.88,
    )

    # ── STEP 4: CSV Storage ──
    draw_box(
        ax,
        0.24,
        1.84,
        7.48,
        1.48,
        "4. Raw Audited Trial Telemetry Logs",
        [
            "docs/telemetry/<trial>/telemetry_run.csv",
            "Cols: t_sec, x_m, y_m, yaw_rad, line_error, line_detected,",
            "cmd_linear_x, cmd_angular_z  (20 Hz synchronized CSV)",
            "Laps: baseline 1,357 | high_speed 1,004 | no_kd 1,357 | no_adaptive 1,252",
        ],
        body_size=10.3,
        checks=checks,
    )
    draw_arrow(ax, 3.98, 3.78, 3.98, 3.32, label="20 Hz CSV flush", lx=4.11, ly=3.55, ha="left")

    # ── STEP 5: Final Python Processing & Report Outputs ──
    draw_box(
        ax,
        0.06,
        0.08,
        2.50,
        1.38,
        "5A. Baseline Plots",
        [
            "telemetry_logger_node.py",
            "(Matplotlib helper)",
            "-> trajectory_xy.png (1.5)",
            "-> pid_response.png (1.6)",
        ],
        title_size=11.4,
        body_size=9.8,
        checks=checks,
    )
    draw_box(
        ax,
        2.68,
        0.08,
        3.08,
        1.38,
        "5B. Quantitative Tables",
        [
            "compute_telemetry_summary.py",
            "(Python CSV audit script)",
            "-> Zone 1-5 RMS, peak |e|,",
            "min v, max |w| (Tables 8-10)",
        ],
        title_size=11.4,
        body_size=9.8,
        checks=checks,
    )
    draw_box(
        ax,
        5.88,
        0.08,
        2.64,
        1.38,
        "5C. Ablation Plot",
        [
            "make_ablation_figure.py",
            "(NumPy, Matplotlib, AI)",
            "-> ablation_comparison.png",
            "(Fig. 1.7)",
        ],
        title_size=11.4,
        body_size=9.8,
        checks=checks,
    )

    draw_ortho_arrow(ax, [(1.62, 1.84), (1.62, 1.65), (1.31, 1.65), (1.31, 1.46)])
    draw_arrow(ax, 4.22, 1.84, 4.22, 1.46)
    draw_ortho_arrow(ax, [(6.35, 1.84), (6.35, 1.65), (7.20, 1.65), (7.20, 1.46)])

    assert_text_fits(fig, ax, checks)

    fig.tight_layout(pad=0.18)
    OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT_PNG, facecolor="#ffffff", bbox_inches="tight", pad_inches=0.06)
    plt.close(fig)
    print(f"Saved {OUT_PNG}")


if __name__ == "__main__":
    main()
