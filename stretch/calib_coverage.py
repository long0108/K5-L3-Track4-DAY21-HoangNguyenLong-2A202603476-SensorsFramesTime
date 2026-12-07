"""Stretch ST3: RMS tái chiếu so với sai số f khi bàn cờ phủ ít hoặc phủ đều ảnh. Xem docs/STRETCH.md."""
from __future__ import annotations

import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lib.io import write_json


def rodrigues(rvec: np.ndarray) -> np.ndarray:
    """Chuyển vector quay (3,) sang ma trận xoay 3x3."""
    theta = float(np.linalg.norm(rvec))
    if theta < 1e-12:
        return np.eye(3)
    k = rvec / theta
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)


def make_board_points(nx: int = 8, ny: int = 6, sq: float = 0.06) -> np.ndarray:
    """Tạo lưới điểm 3D trên mặt phẳng bàn cờ (Z = 0)."""
    xs, ys = np.meshgrid((np.arange(nx) - (nx - 1) / 2.0) * sq, (np.arange(ny) - (ny - 1) / 2.0) * sq)
    return np.column_stack([xs.ravel(), ys.ravel(), np.zeros(nx * ny)])


def project_board(obj_pts: np.ndarray, fx: float, fy: float, cx: float, cy: float,
                  rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    R = rodrigues(rvec)
    P_c = obj_pts @ R.T + tvec
    u = fx * (P_c[:, 0] / P_c[:, 2]) + cx
    v = fy * (P_c[:, 1] / P_c[:, 2]) + cy
    return np.column_stack([u, v])


def simulate_views(obj_pts: np.ndarray, K_true: tuple[float, float, float, float],
                   mode: str, rng: np.random.Generator, n_views: int = 10, noise_px: float = 0.3):
    fx, fy, cx, cy = K_true
    views_gt = []
    uv_obs = []
    for _ in range(n_views):
        if mode == "center_only":
            rvec = rng.uniform(-0.12, 0.12, 3)
            tvec = np.array([rng.uniform(-0.12, 0.12), rng.uniform(-0.08, 0.08), rng.uniform(1.8, 2.2)])
        else:
            rvec = np.array([rng.uniform(-0.55, 0.55), rng.uniform(-0.55, 0.55), rng.uniform(-0.4, 0.4)])
            z = rng.uniform(0.9, 1.8)
            tvec = np.array([rng.uniform(-0.45, 0.45) * z, rng.uniform(-0.25, 0.25) * z, z])
        uv = project_board(obj_pts, fx, fy, cx, cy, rvec, tvec)
        uv_noisy = uv + rng.normal(0.0, noise_px, uv.shape)
        views_gt.append((rvec, tvec))
        uv_obs.append(uv_noisy)
    return views_gt, uv_obs


def calibrate_gauss_newton(obj_pts: np.ndarray, uv_obs: list[np.ndarray],
                           init_f: float, cx: float, cy: float, views_init) -> dict:
    """Tối ưu đồng thời (fx, fy) và pose từng góc chụp bằng Gauss-Newton."""
    n_views = len(uv_obs)
    params = np.zeros(2 + 6 * n_views, float)
    params[0], params[1] = init_f, init_f
    for i, (rv, tv) in enumerate(views_init):
        params[2 + 6 * i: 2 + 6 * i + 3] = rv
        params[2 + 6 * i + 3: 2 + 6 * i + 6] = tv

    def residuals(p: np.ndarray) -> np.ndarray:
        fx, fy = p[0], p[1]
        res = []
        for i in range(n_views):
            rv = p[2 + 6 * i: 2 + 6 * i + 3]
            tv = p[2 + 6 * i + 3: 2 + 6 * i + 6]
            pred = project_board(obj_pts, fx, fy, cx, cy, rv, tv)
            res.append((pred - uv_obs[i]).ravel())
        return np.concatenate(res)

    eps = 1e-6
    lam = 1e-3
    r = residuals(params)
    for _ in range(30):
        J = np.zeros((r.size, params.size), float)
        for j in range(params.size):
            dp = np.zeros_like(params)
            dp[j] = eps
            J[:, j] = (residuals(params + dp) - r) / eps
        H = J.T @ J + lam * np.eye(params.size)
        step = -np.linalg.solve(H, J.T @ r)
        r_new = residuals(params + step)
        if np.sum(r_new ** 2) < np.sum(r ** 2):
            params = params + step
            r = r_new
            lam = max(lam * 0.5, 1e-7)
            if np.linalg.norm(step) < 1e-7:
                break
        else:
            lam *= 5.0

    rms = float(np.sqrt(np.mean(r ** 2)))
    return {"fx_est": float(params[0]), "fy_est": float(params[1]), "rms_px": rms}


def main() -> None:
    rng = np.random.default_rng(42)
    fx_true, fy_true, cx, cy = 800.0, 800.0, 640.0, 360.0
    obj_pts = make_board_points()

    results = {"f_true_px": fx_true}
    uv_samples = {}
    for mode in ("center_only", "full_coverage"):
        views_gt, uv_obs = simulate_views(obj_pts, (fx_true, fy_true, cx, cy), mode, rng)
        fit = calibrate_gauss_newton(obj_pts, uv_obs, init_f=740.0, cx=cx, cy=cy, views_init=views_gt)
        f_err = abs(fit["fx_est"] - fx_true)
        results[mode] = {
            "rms_px": fit["rms_px"],
            "fx_est_px": fit["fx_est"],
            "fy_est_px": fit["fy_est"],
            "f_error_px": float(f_err),
            "f_error_pct": float(100.0 * f_err / fx_true),
        }
        uv_samples[mode] = np.vstack(uv_obs)

    write_json(LAB / "results" / "stretch_ST3.json", results)

    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    for ax, (mode, title) in zip(axes, (("center_only", "Chi o giua anh"), ("full_coverage", "Phu deu ca anh"))):
        uv = uv_samples[mode]
        ax.scatter(uv[:, 0], uv[:, 1], s=4, alpha=0.6)
        ax.set_xlim(0, 1280)
        ax.set_ylim(720, 0)
        r = results[mode]
        ax.set_title(f"{title}\nRMS={r['rms_px']:.2f} px, f_err={r['f_error_px']:.1f} px ({r['f_error_pct']:.1f}%)")
        ax.set_xlabel("u (px)")
        ax.set_ylabel("v (px)")
        ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST3.png", dpi=150)
    plt.close(fig)

    print(json.dumps(results, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
