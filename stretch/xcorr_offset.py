"""Stretch ST2: ước lượng τ bằng cross-correlation yaw-rate odom ↔ LiDAR. Xem docs/STRETCH.md."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lib.io import load_log, write_json


def wall_angles_lidar(log, t_start: float, t_end: float) -> tuple[np.ndarray, np.ndarray]:
    """Tính thời điểm trung bình và góc tường (rad, unwrapped) trong {L} cho từng vòng quét."""
    L = log.lidar
    stamps = L["scan_stamp"]
    sel = np.flatnonzero((stamps >= t_start) & (stamps <= t_end))
    t_list, ang_list = [], []
    for s in sel:
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        pts = L["points"][m]
        xy = pts[:, :2]
        d = xy - xy.mean(axis=0)
        _, _, vt = np.linalg.svd(d, full_matrices=False)
        vx, vy = vt[0]
        # Góc đường thẳng tường có chu kỳ pi; robot quay +dyaw thì tường trong {L} quay -dyaw
        ang = float(np.arctan2(vy, vx))
        t_list.append(float(stamps[s] + pts[:, 3].mean()))
        ang_list.append(ang)
    t_arr = np.asarray(t_list, float)
    yaw_lidar = -np.unwrap(np.asarray(ang_list, float), period=np.pi)
    return t_arr, yaw_lidar


def estimate_tau_xcorr(log, pad_s: float = 1.0) -> dict:
    """Ước lượng τ (ms) bằng cách khớp yaw-rate của LiDAR với yaw-rate của odometry."""
    t0, t1 = log.segment("S3")
    t_start = max(float(log.odom["t"][0]) + 0.3, t0 - pad_s)
    t_end = min(float(log.odom["t"][-1]) - 0.3, t1 + pad_s)

    t_lidar, yaw_lidar = wall_angles_lidar(log, t_start, t_end)
    t_mid = 0.5 * (t_lidar[1:] + t_lidar[:-1])
    omega_lidar = np.diff(yaw_lidar) / np.diff(t_lidar)

    t_odom = log.odom["t"]
    yaw_odom = np.unwrap(log.odom["yaw"])
    omega_odom = np.gradient(yaw_odom, t_odom)

    grid_ms = np.arange(-50.0, 250.0 + 1e-9, 0.25)
    mse_curve = []
    for g_ms in grid_ms:
        tau_s = float(g_ms) / 1000.0
        w_ref = np.interp(t_mid - tau_s, t_odom, omega_odom)
        mse_curve.append(float(np.mean((omega_lidar - w_ref) ** 2)))

    best_idx = int(np.argmin(mse_curve))
    tau_xcorr_ms = float(grid_ms[best_idx])

    cp5_path = LAB / "results" / "cp5_time.json"
    tau_cp5_ms = None
    if cp5_path.is_file():
        tau_cp5_ms = float(json.loads(cp5_path.read_text(encoding="utf-8"))["tau_ms"])

    return {
        "segment": "S3_with_padding",
        "window_s": [t_start, t_end],
        "n_scans": int(t_lidar.size),
        "tau_xcorr_ms": tau_xcorr_ms,
        "tau_cp5_ms": tau_cp5_ms,
        "diff_ms": (tau_xcorr_ms - tau_cp5_ms) if tau_cp5_ms is not None else None,
        "min_yaw_rate_rmse_rad_s": float(np.sqrt(mse_curve[best_idx])),
        "grid_ms": grid_ms.tolist(),
        "rmse_rad_s": [float(np.sqrt(v)) for v in mse_curve],
    }


def main() -> None:
    log = load_log(LAB / "data" / "my_log")
    res = estimate_tau_xcorr(log)
    out_summary = {k: v for k, v in res.items() if k not in ("grid_ms", "rmse_rad_s")}
    write_json(LAB / "results" / "stretch_ST2.json", out_summary)

    fig, ax = plt.subplots(figsize=(7, 4))
    ax.plot(res["grid_ms"], res["rmse_rad_s"], label="LiDAR vs odom yaw-rate RMSE")
    ax.axvline(res["tau_xcorr_ms"], color="tab:red", linestyle="--", label=f"tau_xcorr = {res['tau_xcorr_ms']:.2f} ms")
    if res["tau_cp5_ms"] is not None:
        ax.axvline(res["tau_cp5_ms"], color="tab:green", linestyle=":", label=f"tau_cp5 = {res['tau_cp5_ms']:.2f} ms")
    ax.set_xlabel("tau (ms)")
    ax.set_ylabel("Yaw-rate RMSE (rad/s)")
    ax.set_title("ST2: Uoc luong tau bang cross-correlation yaw-rate (S3)")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST2.png", dpi=150)
    plt.close(fig)

    print(json.dumps(out_summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
