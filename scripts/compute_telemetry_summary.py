#!/usr/bin/env python3
"""Compute and verify Table 8 and Table 9 metrics directly from docs/telemetry/*.csv."""

from __future__ import annotations

import csv
import math
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
TRIALS_DIR = REPO_ROOT / "docs" / "telemetry"


def summarize_trial(name: str) -> dict:
    """Compute lap, zone, and actuation statistics for a single trial CSV."""
    rows = list(csv.DictReader((TRIALS_DIR / name / "telemetry_run.csv").open()))
    t = [float(r["t_sec"]) for r in rows]
    xs = [float(r["x_m"]) for r in rows]
    ys = [float(r["y_m"]) for r in rows]
    errs = [float(r["line_error"]) for r in rows]
    det = [int(r["line_detected"]) for r in rows]
    vxs = [float(r["cmd_linear_x"]) for r in rows]
    wzs = [float(r["cmd_angular_z"]) for r in rows]

    path_m = sum(math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]) for i in range(1, len(rows)))

    first_det = det.index(1)
    first_move = next(i for i, v in enumerate(vxs) if v > 0.01)
    active_idx = list(range(first_det, len(rows)))
    drive_idx = list(range(first_move, len(rows)))
    det_act_idx = [i for i in active_idx if det[i] == 1]

    def rms(indices: list[int]) -> float:
        return math.sqrt(sum(errs[i] ** 2 for i in indices) / len(indices))

    z1_idx = [i for i in det_act_idx if ys[i] < -2.6 and -1.30 <= xs[i] <= 1.80 and t[i] > 1.0]
    z2_idx = [i for i in det_act_idx if ys[i] < -1.2 and xs[i] > 1.80]
    z3_idx = [i for i in det_act_idx if xs[i] > 2.4 and -1.2 <= ys[i] < 2.6]
    z4_idx = [i for i in det_act_idx if xs[i] > 2.4 and ys[i] >= 2.6]
    gap_idx = [i for i in active_idx if det[i] == 0]

    return {
        "trial": name,
        "rows_total": len(rows),
        "rows_active": len(active_idx),
        "rows_detected": len(det_act_idx),
        "lap_total_s": t[-1],
        "wait_s": t[first_det],
        "lap_active_s": t[-1] - t[first_det],
        "path_m": path_m,
        "end_xy": (xs[-1], ys[-1]),
        "rms_all": rms(det_act_idx),
        "mae_all": sum(abs(errs[i]) for i in det_act_idx) / len(det_act_idx),
        "z1_rms": rms(z1_idx),
        "z2_rms": rms(z2_idx),
        "z3_rms": rms(z3_idx),
        "z3_peak": max(abs(errs[i]) for i in z3_idx),
        "z3_w_min": min(wzs[i] for i in z3_idx),
        "z3_w_max": max(wzs[i] for i in z3_idx),
        "z4_peak": max(abs(errs[i]) for i in z4_idx),
        "min_v": min(vxs[i] for i in drive_idx),
        "min_v_track": min(vxs[i] for i in drive_idx if det[i] == 1 and not (ys[i] > 2.6 and xs[i] < 0.6)),
        "max_abs_w": max(abs(wzs[i]) for i in active_idx),
        "gap_samples": len(gap_idx),
        "gap_t": (t[gap_idx[0]], t[gap_idx[-1]]) if gap_idx else None,
    }


def main() -> None:
    """Print audit summary matching report Tables 8 and 9."""
    for name in ("baseline", "high_speed", "no_kd", "no_adaptive"):
        s = summarize_trial(name)
        print(
            f"{s['trial']:12s} | lap={s['lap_total_s']:.2f}s (act={s['lap_active_s']:.2f}s, wait={s['wait_s']:.2f}s) "
            f"| path={s['path_m']:.2f}m end=({s['end_xy'][0]:.3f}, {s['end_xy'][1]:.3f}) "
            f"| rows={s['rows_total']}/{s['rows_active']}/{s['rows_detected']} "
            f"| RMS={s['rms_all']:.4f} MAE={s['mae_all']:.4f} "
            f"| Z1={s['z1_rms']:.4f} Z2={s['z2_rms']:.4f} Z3={s['z3_rms']:.4f} (pk={s['z3_peak']:.4f}, w=[{s['z3_w_min']:.3f}, {s['z3_w_max']:.3f}]) "
            f"| Z4pk={s['z4_peak']:.4f} min_v={s['min_v']:.3f} (trk={s['min_v_track']:.3f}) max|w|={s['max_abs_w']:.3f} "
            f"| gap={s['gap_samples']} samples {s['gap_t']}"
        )


if __name__ == "__main__":
    main()
