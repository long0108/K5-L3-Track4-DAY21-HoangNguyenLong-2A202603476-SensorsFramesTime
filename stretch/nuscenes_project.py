"""Stretch ST1: chiếu LiDAR nuScenes-mini lên CAM_FRONT, có và không có bù ego-motion. Xem docs/STRETCH.md."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

LAB = Path(__file__).resolve().parents[1]
if str(LAB) not in sys.path:
    sys.path.insert(0, str(LAB))

from lib.io import write_json


def _transform_pts(pts: np.ndarray, translation, rotation, inverse: bool = False) -> np.ndarray:
    """Biến đổi điểm (3, N) bằng translation (3,) và quaternion (w, x, y, z)."""
    from pyquaternion import Quaternion

    R = Quaternion(rotation).rotation_matrix
    t = np.asarray(translation, float).reshape(3, 1)
    if inverse:
        return R.T @ (pts - t)
    return R @ pts + t


def _project_pinhole(K: np.ndarray, pts_C: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Chiếu điểm (3, N) trong {C} lên ảnh, trả về (uv (N, 2), z (N,))."""
    z = pts_C[2, :]
    valid = z > 1e-3
    uv = np.full((pts_C.shape[1], 2), np.nan, float)
    if np.any(valid):
        uv[valid, 0] = K[0, 0] * (pts_C[0, valid] / z[valid]) + K[0, 2]
        uv[valid, 1] = K[1, 1] * (pts_C[1, valid] / z[valid]) + K[1, 2]
    return uv, z


def _sample_speed_mps(nusc, sd: dict) -> float:
    """Ước lượng tốc độ xe (m/s) quanh sample_data từ hai ego_pose kề nhau."""
    if sd["next"]:
        sd2 = nusc.get("sample_data", sd["next"])
        ep1 = nusc.get("ego_pose", sd["ego_pose_token"])
        ep2 = nusc.get("ego_pose", sd2["ego_pose_token"])
    elif sd["prev"]:
        sd1 = nusc.get("sample_data", sd["prev"])
        ep1 = nusc.get("ego_pose", sd1["ego_pose_token"])
        ep2 = nusc.get("ego_pose", sd["ego_pose_token"])
    else:
        return float("nan")
    dt = (ep2["timestamp"] - ep1["timestamp"]) * 1e-6
    if dt <= 0:
        return float("nan")
    dp = np.asarray(ep2["translation"], float)[:2] - np.asarray(ep1["translation"], float)[:2]
    return float(np.linalg.norm(dp) / dt)


def run_nuscenes_st1(dataroot: Path, n_samples: int = 10) -> dict:
    from nuscenes.nuscenes import NuScenes
    from nuscenes.utils.data_classes import LidarPointCloud

    nusc = NuScenes(version="v1.0-mini", dataroot=str(dataroot), verbose=False)
    step = max(1, len(nusc.sample) // n_samples)
    chosen = nusc.sample[::step][:n_samples]

    rows = []
    for smp in chosen:
        lidar_sd = nusc.get("sample_data", smp["data"]["LIDAR_TOP"])
        cam_sd = nusc.get("sample_data", smp["data"]["CAM_FRONT"])

        pc = LidarPointCloud.from_file(str(Path(nusc.dataroot) / lidar_sd["filename"]))
        pts_L = pc.points[:3, :]

        cs_lidar = nusc.get("calibrated_sensor", lidar_sd["calibrated_sensor_token"])
        ep_lidar = nusc.get("ego_pose", lidar_sd["ego_pose_token"])
        cs_cam = nusc.get("calibrated_sensor", cam_sd["calibrated_sensor_token"])
        ep_cam = nusc.get("ego_pose", cam_sd["ego_pose_token"])
        K = np.asarray(cs_cam["camera_intrinsic"], float)
        W, H = int(cam_sd["width"]), int(cam_sd["height"])

        # {L} -> {B} tại lúc LiDAR đo
        pts_B_lidar = _transform_pts(pts_L, cs_lidar["translation"], cs_lidar["rotation"])

        # (a) Không bù ego-motion: coi ego-pose lúc LiDAR đo = lúc camera chụp
        pts_C_a = _transform_pts(pts_B_lidar, cs_cam["translation"], cs_cam["rotation"], inverse=True)

        # (b) Có bù ego-motion (slide 49): {B_lidar} -> {W} -> {B_cam} -> {C}
        pts_W = _transform_pts(pts_B_lidar, ep_lidar["translation"], ep_lidar["rotation"])
        pts_B_cam = _transform_pts(pts_W, ep_cam["translation"], ep_cam["rotation"], inverse=True)
        pts_C_b = _transform_pts(pts_B_cam, cs_cam["translation"], cs_cam["rotation"], inverse=True)

        uv_a, z_a = _project_pinhole(K, pts_C_a)
        uv_b, z_b = _project_pinhole(K, pts_C_b)

        mask = (
            (z_a > 1.0) & (z_b > 1.0)
            & (uv_a[:, 0] >= 0) & (uv_a[:, 0] < W) & (uv_a[:, 1] >= 0) & (uv_a[:, 1] < H)
            & (uv_b[:, 0] >= 0) & (uv_b[:, 0] < W) & (uv_b[:, 1] >= 0) & (uv_b[:, 1] < H)
        )
        diff_px = np.linalg.norm(uv_b[mask] - uv_a[mask], axis=1)
        speed_mps = _sample_speed_mps(nusc, cam_sd)
        dt_ms = (cam_sd["timestamp"] - lidar_sd["timestamp"]) * 1e-3

        rows.append({
            "sample_token": smp["token"],
            "n_points": int(mask.sum()),
            "dt_cam_minus_lidar_ms": float(dt_ms),
            "speed_mps": speed_mps,
            "median_pixel_shift": float(np.median(diff_px)) if diff_px.size else float("nan"),
        })

    return {"version": "v1.0-mini", "n_samples": len(rows), "samples": rows}


def main() -> None:
    parser = argparse.ArgumentParser(description="Stretch ST1: nuScenes-mini LiDAR -> CAM_FRONT")
    parser.add_argument("--dataroot", type=Path, default=LAB / "data" / "nuscenes-mini",
                        help="Thư mục chứa nuScenes v1.0-mini")
    args = parser.parse_args()

    res = run_nuscenes_st1(args.dataroot)
    write_json(LAB / "results" / "stretch_ST1.json", res)

    speeds = [r["speed_mps"] for r in res["samples"]]
    shifts = [r["median_pixel_shift"] for r in res["samples"]]
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.scatter(speeds, shifts, s=50, alpha=0.8)
    ax.set_xlabel("Toc do xe (m/s)")
    ax.set_ylabel("Trung vi do chenh pixel (px)")
    ax.set_title("ST1 (nuScenes-mini): Do chenh pixel giua (a) va (b) theo toc do")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(LAB / "results" / "fig_stretch_ST1.png", dpi=150)
    plt.close(fig)

    print(json.dumps(res, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
