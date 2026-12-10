#!/usr/bin/env python3
"""Generate Figure 1.7: Controlled parameter ablation comparison across Gazebo trials."""

from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
TRIALS_DIR = REPO_ROOT / "docs" / "telemetry"
OUT_PNG = REPO_ROOT / "docs" / "images" / "ablation_comparison.png"


def load_trial(name: str) -> dict:
    """Load one telemetry_run.csv file and compute path-indexed tracking metrics."""
    rows = list(csv.DictReader((TRIALS_DIR / name / "telemetry_run.csv").open()))
    t = np.array([float(r["t_sec"]) for r in rows])
    xs = np.array([float(r["x_m"]) for r in rows])
    ys = np.array([float(r["y_m"]) for r in rows])
    errs = np.array([float(r["line_error"]) for r in rows])
    det = np.array([int(r["line_detected"]) for r in rows])
    vxs = np.array([float(r["cmd_linear_x"]) for r in rows])

    ds = np.zeros_like(t)
    if len(xs) > 1:
        ds[1:] = np.cumsum(np.hypot(np.diff(xs), np.diff(ys)))

    first_det = int(np.argmax(det == 1))
    det_act = (np.arange(len(rows)) >= first_det) & (det == 1)

    z3 = det_act & (xs > 2.4) & (ys >= -1.2) & (ys < 2.6)
    z4 = det_act & (xs > 2.4) & (ys >= 2.6)

    return {
        "t": t,
        "s": ds,
        "err": errs,
        "det": det,
        "det_act": det_act,
        "vx": vxs,
        "lap_t": float(t[-1]),
        "rms_all": float(np.sqrt(np.mean(errs[det_act] ** 2))),
        "rms_z3": float(np.sqrt(np.mean(errs[z3] ** 2))),
        "peak_z4": float(np.max(np.abs(errs[z4]))),
    }


def main() -> None:
    """Plot comparative bar chart and Zone 3-4 spatial tracking profiles."""
    specs = [
        ("baseline", "Baseline\n(0.34 m/s, Default)", "#1a73e8", "-", 1.8),
        ("no_kd", "No Derivative\n(kd = 0.0)", "#e37400", "--", 1.6),
        ("no_adaptive", "No Slowdown\n(g_s = 0.0)", "#d93025", "-", 1.8),
        ("high_speed", "High Speed\n(0.48 m/s)", "#137333", "-.", 1.7),
    ]
    data = {k: load_trial(k) for k, *_ in specs}

    fig, (ax_bar, ax_prof) = plt.subplots(1, 2, figsize=(11.2, 4.4), dpi=180)
    fig.patch.set_facecolor("#ffffff")

    labels = ["Overall RMS |e|", "Zone 3 S-Chicane RMS |e|", "Zone 4 Corner Peak |e|"]
    x = np.arange(len(labels))
    width = 0.19

    for idx, (key, disp, color, _, _) in enumerate(specs):
        d = data[key]
        vals = [d["rms_all"], d["rms_z3"], d["peak_z4"]]
        offset = (idx - 1.5) * width
        bars = ax_bar.bar(
            x + offset,
            vals,
            width=width * 0.92,
            color=color,
            alpha=0.88,
            label=f"{disp.replace(chr(10), ' ')} [{d['lap_t']:.1f} s]",
        )
        for b, v in zip(bars, vals):
            ax_bar.text(
                b.get_x() + b.get_width() / 2,
                v + 0.014,
                f"{v:.2f}",
                ha="center",
                va="bottom",
                fontsize=7.3,
                color="#202124",
                fontweight="bold",
            )

    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels(labels, fontsize=8.8)
    ax_bar.set_ylabel("Normalized Tracking Error", fontsize=9.5)
    ax_bar.set_ylim(0, 0.88)
    ax_bar.set_title("Accuracy Degradation Across Parameter Variations", fontsize=10.5, fontweight="bold")
    ax_bar.grid(True, axis="y", linestyle="--", alpha=0.45)
    ax_bar.legend(loc="upper left", fontsize=7.6, framealpha=0.94)

    for key, disp, color, ls, lw in specs:
        d = data[key]
        mask = (d["s"] >= 5.5) & (d["s"] <= 13.5) & d["det_act"]
        short_name = disp.split("\n")[0]
        ax_prof.plot(d["s"][mask], d["err"][mask], color=color, linestyle=ls, linewidth=lw, label=short_name)

    ax_prof.axhline(0.0, color="#5f6368", linewidth=0.8, linestyle="--")
    ax_prof.axvspan(10.6, 12.1, color="#fce8e6", alpha=0.55)
    ax_prof.text(8.1, 0.42, "Zone 3: S-Chicane", ha="center", fontsize=8.4, color="#3c4043", fontweight="bold")
    ax_prof.text(11.35, 0.42, "Zone 4\n90° Turn", ha="center", fontsize=8.2, color="#c5221f", fontweight="bold")
    ax_prof.annotate(
        "No Slowdown peaks\nat e = -0.750",
        xy=(11.15, -0.75),
        xytext=(6.6, -0.72),
        fontsize=8.0,
        color="#d93025",
        fontweight="bold",
        arrowprops=dict(arrowstyle="->", color="#d93025", lw=1.3),
    )

    ax_prof.set_xlim(5.5, 13.5)
    ax_prof.set_ylim(-0.88, 0.56)
    ax_prof.set_xlabel("Traveled Path Distance s (m)", fontsize=9.5)
    ax_prof.set_ylabel("Normalized Error e", fontsize=9.5)
    ax_prof.set_title("Spatial Tracking Profile Through Zone 3 and Zone 4", fontsize=10.5, fontweight="bold")
    ax_prof.grid(True, linestyle="--", alpha=0.45)
    ax_prof.legend(loc="lower right", fontsize=8.0, framealpha=0.94)

    fig.tight_layout(pad=1.3)
    OUT_PNG.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT_PNG, facecolor="#ffffff")
    plt.close(fig)
    print(f"Saved {OUT_PNG}")


if __name__ == "__main__":
    main()
