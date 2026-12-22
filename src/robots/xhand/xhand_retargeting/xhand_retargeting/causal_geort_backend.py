"""Pure-PyTorch CausalGeoRT occlusion-robust retargeting backend for XHand (V1/V2 & V3).

Loads self-contained checkpoints trained by CausalHandRetarget (``last.pth`` /
``best.pth`` containing ``hparams``, ``model_state_dict``, and ``hand_config``)
without importing external training repos, SAPIEN, or Open3D. Both PyTorch and
optional ROS 2 pose-observer hooks are imported lazily so static MORLA catalog
discovery never pulls ML or ROS dependencies.

Supports both:
  - V1/V2 (`arch="v1_causal"`): Flat 145-D causal sliding-window Transformer
  - V3 (`arch="v3_spatiotemporal"`): Per-finger structured tokenization +
    Visibility-Biased Spatial Cross-Finger Attention + Banded Relative-Bias Fast
    Causal Transformer (W=8, single-query cached streaming) + Per-Finger
    Visibility-Gated Persistent Memory (VG-GRU) + Auxiliary Pinch-Intent Head
"""

from __future__ import annotations

import atexit
import math
import sys
import threading
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

XHAND_CANONICAL_JOINTS: Tuple[str, ...] = (
    "thumb_bend_joint",
    "thumb_rota_joint1",
    "thumb_rota_joint2",
    "index_bend_joint",
    "index_joint1",
    "index_joint2",
    "mid_joint1",
    "mid_joint2",
    "ring_joint1",
    "ring_joint2",
    "pinky_joint1",
    "pinky_joint2",
)

FINGER_CHAINS: Tuple[Tuple[int, int, int, int], ...] = (
    (1, 2, 3, 4),
    (5, 6, 7, 8),
    (9, 10, 11, 12),
    (13, 14, 15, 16),
    (17, 18, 19, 20),
)
TIP_IDS: Tuple[int, ...] = (4, 8, 12, 16, 20)
MCP_IDS: Tuple[int, ...] = (1, 5, 9, 13, 17)
PIP_IDS: Tuple[int, ...] = (3, 6, 10, 14, 18)


def _quat_rotate_np(q_xyzw: np.ndarray, v: np.ndarray) -> np.ndarray:
    q = np.asarray(q_xyzw, dtype=np.float64)
    q = q / np.maximum(np.linalg.norm(q, axis=-1, keepdims=True), 1e-12)
    qv = q[..., :3]
    qw = q[..., 3:4]
    t = 2.0 * np.cross(qv, v)
    return v + qw * t + np.cross(qv, t)


def _rodrigues_np(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    norm = float(np.linalg.norm(axis))
    if norm < 1e-12 or abs(angle_rad) < 1e-12:
        return np.eye(3, dtype=np.float64)
    a = axis / norm
    kx, ky, kz = float(a[0]), float(a[1]), float(a[2])
    K = np.array([[0.0, -kz, ky], [kz, 0.0, -kx], [-ky, kx, 0.0]], dtype=np.float64)
    return np.eye(3, dtype=np.float64) + np.sin(angle_rad) * K + (1.0 - np.cos(angle_rad)) * (K @ K)


def compute_palm_view_cos_np(
    raw_unity_landmarks: np.ndarray,
    wrist_pose: np.ndarray,
    head_pose: np.ndarray,
    side: str = "right",
) -> float:
    """Compute palm-to-headset viewing cosine c_view in [-1, 1] from Unity wrist-local landmarks + poses."""
    pts = np.asarray(raw_unity_landmarks, dtype=np.float64)
    wp = np.asarray(wrist_pose, dtype=np.float64)
    hp = np.asarray(head_pose, dtype=np.float64)
    if not (np.isfinite(pts).all() and np.isfinite(wp).all() and np.isfinite(hp).all()):
        return 1.0
    uz = pts[9] - pts[0]
    uz = uz / max(float(np.linalg.norm(uz)), 1e-8)
    ut = pts[5] - pts[17]
    ut = ut / max(float(np.linalg.norm(ut)), 1e-8)
    n_local = np.cross(uz, ut) if side.lower() == "right" else np.cross(ut, uz)
    n_local = n_local / max(float(np.linalg.norm(n_local)), 1e-8)
    n_world = _quat_rotate_np(wp[3:7], n_local)
    v_cam = hp[:3] - wp[:3]
    v_cam = v_cam / max(float(np.linalg.norm(v_cam)), 1e-8)
    return float(np.clip(float(np.dot(n_world, v_cam)), -1.0, 1.0))


def compute_sightline_occlusion_detailed_np(
    raw_unity_landmarks: np.ndarray,
    wrist_pose: np.ndarray,
    head_pose: np.ndarray,
    clear_high_mm: float = 18.0,
    clear_low_mm: float = 7.0,
    depth_margin_m: float = 0.015,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute per-finger 3D headset line-of-sight occlusion + thumb-occluder attribution."""
    pts = np.asarray(raw_unity_landmarks, dtype=np.float64)
    wp = np.asarray(wrist_pose, dtype=np.float64)
    hp = np.asarray(head_pose, dtype=np.float64)
    if not (np.isfinite(pts).all() and np.isfinite(wp).all() and np.isfinite(hp).all()):
        return (
            np.zeros(5, dtype=np.float32),
            np.full(5, 999.0, dtype=np.float32),
            np.zeros(5, dtype=np.float32),
        )

    world_pts = wp[:3][None, :] + _quat_rotate_np(wp[3:7][None, :], pts)
    rel = world_pts - hp[:3][None, :]
    depth = np.linalg.norm(rel, axis=-1)
    ray_dir = rel / np.maximum(depth[:, None], 1e-6)

    d_ray_mm = np.full(5, 999.0, dtype=np.float64)
    d_thumb_mm = np.full(5, 999.0, dtype=np.float64)
    for fi in range(5):
        f_ids = list(FINGER_CHAINS[fi][1:])
        pf = rel[f_ids, :]
        df = depth[f_ids]
        min_d = 999.0
        min_d_thumb = 999.0
        for gi in range(5):
            if gi == fi:
                continue
            g_ids = list(FINGER_CHAINS[gi][1:])
            dg = depth[g_ids]
            rg = ray_dir[g_ids, :]
            in_front = dg[None, :] < (df[:, None] - depth_margin_m)
            if not np.any(in_front):
                continue
            proj = pf @ rg.T
            perp_sq = np.maximum((df[:, None] ** 2) - (proj ** 2), 0.0)
            perp_mm = np.sqrt(perp_sq) * 1000.0
            valid = in_front & (proj > 0.0)
            if np.any(valid):
                val_min = float(np.min(perp_mm[valid]))
                if val_min < min_d:
                    min_d = val_min
                if gi == 0 and val_min < min_d_thumb:
                    min_d_thumb = val_min
        d_ray_mm[fi] = min_d
        d_thumb_mm[fi] = min_d_thumb

    denom = max(clear_high_mm - clear_low_mm, 1e-6)
    u_ray = np.clip((clear_high_mm - d_ray_mm) / denom, 0.0, 1.0)
    u_by_thumb = np.clip((clear_high_mm - d_thumb_mm) / denom, 0.0, 1.0)
    u_by_thumb[0] = 0.0

    # V3.7 Palm-Dorsum 3D Self-Occlusion (12-point palm slab vs finger DIP/TIP)
    palm_pts = np.vstack(
        [
            rel[[0, 5, 9, 13, 17], :],
            0.5 * (rel[0:1, :] + rel[[5, 9, 13, 17], :]),
            0.5 * (rel[[5, 9, 13], :] + rel[[9, 13, 17], :]),
        ]
    )
    dp = np.linalg.norm(palm_pts, axis=-1)
    rp = palm_pts / np.maximum(dp[:, None], 1e-6)
    u_palm = np.zeros(5, dtype=np.float64)
    for fi in range(5):
        f_dist_ids = list(FINGER_CHAINS[fi][2:])
        pf = rel[f_dist_ids, :]
        df = depth[f_dist_ids]
        in_front = dp[None, :] < (df[:, None] - 0.014)
        if not np.any(in_front):
            continue
        proj = pf @ rp.T
        perp_sq = np.maximum((df[:, None] ** 2) - (proj ** 2), 0.0)
        perp_mm = np.sqrt(perp_sq) * 1000.0
        valid = in_front & (proj > 0.0)
        if np.any(valid):
            val_min = float(np.min(perp_mm[valid]))
            u_palm[fi] = float(np.clip((28.0 - val_min) / 18.0, 0.0, 1.0))

    u_ray = np.maximum(u_ray, u_palm)
    return u_ray.astype(np.float32), d_ray_mm.astype(np.float32), u_by_thumb.astype(np.float32)


def compute_sightline_occlusion_np(
    raw_unity_landmarks: np.ndarray,
    wrist_pose: np.ndarray,
    head_pose: np.ndarray,
    clear_high_mm: float = 24.0,
    clear_low_mm: float = 8.0,
    depth_margin_m: float = 0.008,
) -> Tuple[np.ndarray, np.ndarray]:
    """Compute per-finger 3D headset line-of-sight inter-finger occlusion prior."""
    u_ray, d_ray_mm, _ = compute_sightline_occlusion_detailed_np(
        raw_unity_landmarks,
        wrist_pose,
        head_pose,
        clear_high_mm=clear_high_mm,
        clear_low_mm=clear_low_mm,
        depth_margin_m=depth_margin_m,
    )
    return u_ray, d_ray_mm


def remap_quest3_thumb_workspace_np(
    kpts_canon: np.ndarray,
    side: str = "right",
    *,
    abd_knee_deg: float = 24.0,
    abd_wall_deg: float = 5.0,
    abd_extra_deg: float = 12.0,
    mcp_knee_deg: float = 42.0,
    mcp_wall_deg: float = 63.86,
    mcp_extra_deg: float = 14.0,
    ip_knee_deg: float = 32.0,
    ip_wall_deg: float = 52.87,
    ip_extra_deg: float = 24.0,
) -> np.ndarray:
    """C^1-smooth, bone-length-preserving Quest 3 thumb workspace recovery remapper (V3 tuned)."""
    pts = np.asarray(kpts_canon, dtype=np.float64).copy()
    y_sign = 1.0 if side.lower() == "right" else -1.0

    v01 = pts[2] - pts[1]
    abd_deg = float(np.degrees(np.arctan2(y_sign * v01[1], v01[2])))
    if abd_deg < abd_knee_deg:
        t = float(np.clip((abd_knee_deg - abd_deg) / max(abd_knee_deg - abd_wall_deg, 1e-3), 0.0, 1.15))
        R_cmc = _rodrigues_np(np.array([y_sign, 0.0, 0.0]), float(np.radians(abd_extra_deg * (t ** 2))))
        p1 = pts[1].copy()
        for j in (2, 3, 4):
            pts[j] = p1 + R_cmc @ (pts[j] - p1)

    v01 = pts[2] - pts[1]
    v12 = pts[3] - pts[2]
    n01, n12 = float(np.linalg.norm(v01)), float(np.linalg.norm(v12))
    if n01 > 1e-6 and n12 > 1e-6:
        u01, u12 = v01 / n01, v12 / n12
        mcp_deg = float(np.degrees(np.arccos(np.clip(float(np.dot(u01, u12)), -1.0, 1.0))))
        if mcp_deg > mcp_knee_deg:
            t = float(np.clip((mcp_deg - mcp_knee_deg) / max(mcp_wall_deg - mcp_knee_deg, 1e-3), 0.0, 1.15))
            R_mcp = _rodrigues_np(np.cross(u01, u12), float(np.radians(mcp_extra_deg * (t ** 2))))
            p2 = pts[2].copy()
            for j in (3, 4):
                pts[j] = p2 + R_mcp @ (pts[j] - p2)

    v12 = pts[3] - pts[2]
    v23 = pts[4] - pts[3]
    n12, n23 = float(np.linalg.norm(v12)), float(np.linalg.norm(v23))
    if n12 > 1e-6 and n23 > 1e-6:
        u12, u23 = v12 / n12, v23 / n23
        ip_deg = float(np.degrees(np.arccos(np.clip(float(np.dot(u12, u23)), -1.0, 1.0))))
        if ip_deg > ip_knee_deg:
            t = float(np.clip((ip_deg - ip_knee_deg) / max(ip_wall_deg - ip_knee_deg, 1e-3), 0.0, 1.15))
            R_ip = _rodrigues_np(np.cross(u12, u23), float(np.radians(ip_extra_deg * (t ** 2))))
            p3 = pts[3].copy()
            pts[4] = p3 + R_ip @ (pts[4] - p3)

    return pts.astype(kpts_canon.dtype, copy=False)


@dataclass
class ReliabilityConfig:
    jump_low_vel_mps: float = 1.8
    jump_high_vel_mps: float = 4.0
    jump_low_step_m: float = 0.038
    jump_high_step_m: float = 0.072
    jump_decay: float = 0.45
    freeze_eps_m: float = 0.00012
    freeze_min_frames: int = 18
    freeze_reentry_step_m: float = 0.030
    freeze_max_u: float = 0.35
    finger_freeze_eps_m: float = 0.00045
    finger_freeze_min_frames: int = 6
    finger_freeze_ramp_frames: int = 10
    sibling_active_step_m: float = 0.0012
    bone_low_rel: float = 0.14
    bone_high_rel: float = 0.38
    view_start_cos: float = -0.05
    view_full_cos: float = -0.80
    view_weight: float = 0.85
    view_safety_weight: float = 0.22
    view_v3_vis_weight: float = 0.45
    ulnar_safety_weights: Tuple[float, float, float, float, float] = (0.20, 0.16, 0.25, 0.34, 0.42)
    ulnar_vis_weights: Tuple[float, float, float, float, float] = (0.42, 0.38, 0.46, 0.52, 0.58)
    flicker_window: int = 16
    flicker_low_deg: float = 20.0
    flicker_high_deg: float = 55.0
    flicker_decay: float = 0.88
    flicker_view_weights: Tuple[float, float, float, float, float] = (0.20, 0.20, 0.85, 1.00, 1.00)
    ray_prior_weight: float = 0.30
    ray_v3_vis_weight: float = 0.82
    phantom_curl_d1_deg: float = 13.0
    phantom_curl_d5_deg: float = 30.0
    phantom_decay: float = 0.72
    ref_ema_alpha: float = 0.02
    default_dt: float = 1.0 / 84.0


class OnlineReliabilityEstimator:
    """Zero-learning front-end per-finger visibility/uncertainty estimator (V2 & V3/V3.7)."""

    def __init__(self, cfg: Optional[ReliabilityConfig] = None) -> None:
        self.cfg = cfg or ReliabilityConfig()
        self.reset()

    def reset(self) -> None:
        self._prev_tips: Optional[np.ndarray] = None
        self._ref_lengths: Optional[np.ndarray] = None
        self._jump_mem: np.ndarray = np.zeros(5, dtype=np.float64)
        self._flicker_mem: np.ndarray = np.zeros(5, dtype=np.float64)
        self._phantom_mem: np.ndarray = np.zeros(5, dtype=np.float64)
        self._curl_hist: list[np.ndarray] = []
        self._freeze_count: int = 0
        self._finger_freeze_counts: np.ndarray = np.zeros(5, dtype=np.int64)
        self.last_u_flicker: np.ndarray = np.zeros(5, dtype=np.float32)
        self.last_rel_feats: np.ndarray = np.zeros((5, 5), dtype=np.float32)
        self.last_rel_feats[:, 0] = 1.0

    @staticmethod
    def _finger_lengths_np(kpts: np.ndarray) -> np.ndarray:
        out = np.empty(5, dtype=np.float64)
        for i, (j0, j1, j2, j3) in enumerate(FINGER_CHAINS):
            out[i] = (
                np.linalg.norm(kpts[j1] - kpts[j0])
                + np.linalg.norm(kpts[j2] - kpts[j1])
                + np.linalg.norm(kpts[j3] - kpts[j2])
            )
        return np.maximum(out, 0.02)

    @staticmethod
    def _finger_curl_deg_np(kpts: np.ndarray) -> np.ndarray:
        out = np.empty(5, dtype=np.float64)
        for i, (j0, _, _, j3) in enumerate(FINGER_CHAINS):
            v = kpts[j3] - kpts[j0]
            nv = max(float(np.linalg.norm(v)), 1e-6)
            out[i] = float(np.degrees(np.arccos(np.clip(v[2] / nv, -1.0, 1.0))))
        return out

    def update_v3(
        self,
        kpts_canon: np.ndarray,
        c_view: float = 1.0,
        *,
        raw_unity: Optional[np.ndarray] = None,
        wrist_pose: Optional[np.ndarray] = None,
        head_pose: Optional[np.ndarray] = None,
        dt: Optional[float] = None,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Return ``(vis_v2, u_net_v2, u_safety, rel_feats_v3 (5,5))``."""
        pts = np.asarray(kpts_canon, dtype=np.float64)
        pts = pts - pts[0:1, :]
        tips = pts[list(TIP_IDS), :]
        lengths = self._finger_lengths_np(pts)
        curl_deg = self._finger_curl_deg_np(pts)
        cfg = self.cfg
        dt_s = float(np.clip(cfg.default_dt if dt is None or dt <= 0.0 else dt, 0.006, 0.035))

        if self._prev_tips is None:
            step = np.zeros(5, dtype=np.float64)
            u_jump = np.zeros(5, dtype=np.float64)
            u_freeze_all = np.zeros(5, dtype=np.float64)
        else:
            step = np.linalg.norm(tips - self._prev_tips, axis=-1)
            vel_mps = step / dt_s
            u_vel = np.clip(
                (vel_mps - cfg.jump_low_vel_mps) / max(cfg.jump_high_vel_mps - cfg.jump_low_vel_mps, 1e-6),
                0.0,
                1.0,
            )
            u_step = np.clip(
                (step - cfg.jump_low_step_m) / max(cfg.jump_high_step_m - cfg.jump_low_step_m, 1e-6),
                0.0,
                1.0,
            )
            u_jump_inst = np.maximum(u_vel, u_step)
            self._jump_mem = np.maximum(u_jump_inst, self._jump_mem * cfg.jump_decay)
            u_jump = self._jump_mem.copy()

            if float(np.max(step)) < cfg.freeze_eps_m:
                self._freeze_count += 1
            else:
                if self._freeze_count >= cfg.freeze_min_frames and float(np.max(step)) > cfg.freeze_reentry_step_m:
                    self._jump_mem = np.maximum(self._jump_mem, np.clip(step / 0.040, 0.45, 1.0))
                    u_jump = self._jump_mem.copy()
                self._freeze_count = 0

            if self._freeze_count >= cfg.freeze_min_frames:
                frac = min((self._freeze_count - cfg.freeze_min_frames + 1) / 20.0, 1.0)
                u_freeze_all = np.full(5, cfg.freeze_max_u * frac, dtype=np.float64)
            else:
                u_freeze_all = np.zeros(5, dtype=np.float64)

        if raw_unity is not None and wrist_pose is not None and head_pose is not None:
            u_ray_raw, _, u_by_thumb_raw = compute_sightline_occlusion_detailed_np(raw_unity, wrist_pose, head_pose)
            u_ray = u_ray_raw.astype(np.float64)
            u_by_thumb = u_by_thumb_raw.astype(np.float64)
        else:
            u_ray = np.zeros(5, dtype=np.float64)
            u_by_thumb = np.zeros(5, dtype=np.float64)

        u_finger_freeze = np.zeros(5, dtype=np.float64)
        if self._prev_tips is not None:
            for fi in range(5):
                other_max = float(np.max(np.delete(step, fi)))
                is_occluded = u_ray[fi] > 0.30
                if is_occluded and (step[fi] < cfg.finger_freeze_eps_m) and (other_max >= cfg.sibling_active_step_m):
                    self._finger_freeze_counts[fi] += 1
                elif not is_occluded:
                    self._finger_freeze_counts[fi] = max(0, self._finger_freeze_counts[fi] - 3)
                elif step[fi] >= cfg.finger_freeze_eps_m * 3.0:
                    self._finger_freeze_counts[fi] = max(0, self._finger_freeze_counts[fi] - 2)
                else:
                    self._finger_freeze_counts[fi] = max(0, self._finger_freeze_counts[fi] - 1)
                cnt = int(self._finger_freeze_counts[fi])
                if cnt >= cfg.finger_freeze_min_frames:
                    frac = min((cnt - cfg.finger_freeze_min_frames + 1) / max(cfg.finger_freeze_ramp_frames, 1), 1.0)
                    u_finger_freeze[fi] = frac

        view_base = float(
            np.clip(
                (cfg.view_start_cos - float(c_view)) / max(cfg.view_start_cos - cfg.view_full_cos, 1e-6),
                0.0,
                1.0,
            )
        )

        if len(self._curl_hist) >= 3:
            hist_w = self._curl_hist[-cfg.flicker_window :] + [curl_deg]
            hist_arr = np.asarray(hist_w, dtype=np.float64)
            path_len = np.abs(np.diff(hist_arr, axis=0)).sum(axis=0)
            net_disp = np.abs(hist_arr[-1] - hist_arr[0])
            excess_deg = np.maximum(0.0, path_len - net_disp)
            u_flk_raw = np.clip(
                (excess_deg - cfg.flicker_low_deg) / max(cfg.flicker_high_deg - cfg.flicker_low_deg, 1e-6),
                0.0,
                1.0,
            )
            occ_ctx = np.clip(
                np.maximum(np.asarray(cfg.flicker_view_weights, dtype=np.float64) * view_base, u_ray),
                0.0,
                1.0,
            )
            u_flk_inst = u_flk_raw * occ_ctx
        else:
            u_flk_inst = np.zeros(5, dtype=np.float64)
        self._flicker_mem = np.maximum(u_flk_inst, self._flicker_mem * cfg.flicker_decay)
        u_flicker = self._flicker_mem.copy()

        u_phantom_inst = np.zeros(5, dtype=np.float64)
        if self._curl_hist:
            d1_curl = curl_deg - self._curl_hist[-1]
            d5_curl = curl_deg - self._curl_hist[max(0, len(self._curl_hist) - 5)]
            d01_m = float(np.linalg.norm(tips[0] - tips[1]))
            d02_m = float(np.linalg.norm(tips[0] - tips[2]))
            pinching = (d01_m < 0.045) or (d02_m < 0.045)
            for fi in (1, 2, 3, 4):
                is_non_pinching = (fi >= 3) or (fi == 2 and d02_m > 0.042)
                occluded = (u_ray[fi] > 0.25) or (pinching and is_non_pinching) or (view_base > 0.35 and fi >= 2)
                if occluded:
                    surge1 = max(0.0, (d1_curl[fi] - cfg.phantom_curl_d1_deg) / 15.0)
                    surge5 = max(0.0, (d5_curl[fi] - cfg.phantom_curl_d5_deg) / 25.0)
                    surge_step = max(0.0, (step[fi] - 0.018) / 0.020) if u_ray[fi] > 0.30 else 0.0
                    surge_up = (
                        max(0.0, (-d1_curl[fi] - 14.0) / 15.0)
                        if (view_base > 0.35 and fi >= 2 and u_flicker[fi] > 0.15)
                        else 0.0
                    )
                    u_phantom_inst[fi] = min(1.0, max(surge1, surge5, surge_step, surge_up))
        self._phantom_mem = np.maximum(u_phantom_inst, self._phantom_mem * cfg.phantom_decay)
        u_phantom = self._phantom_mem.copy()
        self._curl_hist.append(curl_deg.copy())
        max_hist = max(8, cfg.flicker_window + 1)
        if len(self._curl_hist) > max_hist:
            self._curl_hist.pop(0)

        if self._ref_lengths is None:
            self._ref_lengths = lengths.copy()
            u_bone = np.zeros(5, dtype=np.float64)
        else:
            rel_err = np.abs(lengths - self._ref_lengths) / np.maximum(self._ref_lengths, 0.02)
            u_bone = np.clip(
                (rel_err - cfg.bone_low_rel) / max(cfg.bone_high_rel - cfg.bone_low_rel, 1e-6), 0.0, 1.0
            )
            if float(c_view) > 0.25 and float(np.max(u_jump)) < 0.15 and float(np.max(u_bone)) < 0.35:
                self._ref_lengths = (1.0 - cfg.ref_ema_alpha) * self._ref_lengths + cfg.ref_ema_alpha * lengths

        u_prox = pts[list(PIP_IDS), :] - pts[list(MCP_IDS), :]
        u_prox_n = u_prox / np.maximum(np.linalg.norm(u_prox, axis=-1, keepdims=True), 1e-6)
        curl = np.clip(0.5 * (1.0 - u_prox_n[:, 2]), 0.0, 1.0)
        u_view_raw = view_base * (0.45 + 0.55 * curl)
        u_view_v2 = cfg.view_weight * u_view_raw
        u_view_safe = np.asarray(cfg.ulnar_safety_weights, dtype=np.float64) * u_view_raw
        u_view_v3 = np.asarray(cfg.ulnar_vis_weights, dtype=np.float64) * u_view_raw

        u_safety = np.clip(
            np.maximum.reduce([u_jump, 0.95 * u_flicker, u_view_safe, 0.95 * u_phantom, 0.85 * u_bone]),
            0.0,
            1.0,
        ).astype(np.float32)

        u_freeze_combined = np.maximum(u_finger_freeze, u_freeze_all)
        u_instability = np.maximum(u_jump, u_flicker)
        frontal_clean = float(np.clip((float(c_view) - 0.35) / 0.40, 0.0, 1.0))
        corroborated = np.clip(np.maximum(u_freeze_combined, u_instability) / 0.25, 0.0, 1.0)
        palm_ray_keep = 1.0 - 0.65 * frontal_clean * (1.0 - corroborated)
        u_ray_eff = u_ray * palm_ray_keep
        u_by_thumb_eff = u_by_thumb * palm_ray_keep

        u_net_v2 = np.clip(
            np.maximum.reduce(
                [u_instability, u_view_v2, 0.95 * u_phantom, 0.85 * u_bone, cfg.ray_prior_weight * u_ray_eff, u_freeze_all]
            ),
            0.0,
            1.0,
        ).astype(np.float32)
        vis_v2 = (1.0 - u_net_v2).astype(np.float32)

        u_v3 = np.clip(
            np.maximum.reduce(
                [
                    u_safety.astype(np.float64),
                    u_view_v3,
                    cfg.ray_v3_vis_weight * u_ray_eff,
                    0.75 * u_freeze_combined,
                    0.90 * u_flicker,
                ]
            ),
            0.0,
            1.0,
        )
        vis_v3 = (1.0 - u_v3).astype(np.float32)
        rel_feats = np.stack(
            [
                vis_v3,
                np.clip(u_ray_eff, 0.0, 1.0).astype(np.float32),
                np.clip(u_by_thumb_eff, 0.0, 1.0).astype(np.float32),
                np.clip(u_freeze_combined, 0.0, 1.0).astype(np.float32),
                np.clip(u_instability, 0.0, 1.0).astype(np.float32),
            ],
            axis=-1,
        )
        self.last_u_flicker = u_flicker.astype(np.float32)
        self.last_rel_feats = rel_feats
        self._prev_tips = tips.copy()
        return vis_v2, u_net_v2, u_safety, rel_feats

    def update(
        self,
        kpts_canon: np.ndarray,
        c_view: float = 1.0,
        *,
        raw_unity: Optional[np.ndarray] = None,
        wrist_pose: Optional[np.ndarray] = None,
        head_pose: Optional[np.ndarray] = None,
        dt: Optional[float] = None,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Backward-compatible 3-tuple wrapper returning ``(vis_net, u_net, u_safety)``."""
        vis_v2, u_net_v2, u_safety, _ = self.update_v3(
            kpts_canon,
            c_view=c_view,
            raw_unity=raw_unity,
            wrist_pose=wrist_pose,
            head_pose=head_pose,
            dt=dt,
        )
        return vis_v2, u_net_v2, u_safety


@dataclass
class SafetyConfig:
    max_vel_clean: float = 24.0
    max_vel_occluded: float = 2.0
    max_acc_clean: float = 1400.0
    max_acc_occluded: float = 60.0
    anchor_u_thresh: float = 0.65
    anchor_max_damping: float = 0.55
    default_dt: float = 1.0 / 84.0
    use_one_euro: bool = True
    one_euro_min_cutoff: float = 24.0
    one_euro_occ_min_cutoff: float = 3.2
    one_euro_beta: float = 0.35
    one_euro_occ_beta: float = 0.02
    one_euro_d_cutoff: float = 4.0


class PerFingerSafetyProjector:
    """Closed-form per-finger uncertainty-driven velocity/acceleration/anchor safety projector."""

    def __init__(
        self,
        lower: Sequence[float],
        upper: Sequence[float],
        finger_joint_groups: Sequence[Sequence[int]],
        cfg: Optional[SafetyConfig] = None,
    ) -> None:
        self.lower = np.asarray(lower, dtype=np.float64)
        self.upper = np.asarray(upper, dtype=np.float64)
        self.n_dof = int(self.lower.shape[0])
        self.finger_joint_groups = [list(g) for g in finger_joint_groups]
        self.cfg = cfg or SafetyConfig()

        self._joint_to_finger = np.zeros(self.n_dof, dtype=np.int64)
        for f_idx, group in enumerate(self.finger_joint_groups):
            for j in group:
                self._joint_to_finger[int(j)] = f_idx
        self.reset()

    def reset(self) -> None:
        self._q_prev: Optional[np.ndarray] = None
        self._v_prev: Optional[np.ndarray] = None
        self._box_prev: Optional[np.ndarray] = None
        self._euro_dx_prev: Optional[np.ndarray] = None

    def project(
        self,
        q_raw: np.ndarray,
        uncertainty_per_finger: Optional[np.ndarray] = None,
        dt: Optional[float] = None,
    ) -> np.ndarray:
        cfg = self.cfg
        q_des = np.clip(np.asarray(q_raw, dtype=np.float64), self.lower, self.upper)
        dt_s = float(np.clip(cfg.default_dt if dt is None or dt <= 0.0 else dt, 1e-3, 0.05))

        if self._q_prev is None:
            self._q_prev = q_des.copy()
            self._v_prev = np.zeros(self.n_dof, dtype=np.float64)
            self._box_prev = q_des.copy()
            self._euro_dx_prev = np.zeros(self.n_dof, dtype=np.float64)
            return q_des.astype(np.float32)

        if uncertainty_per_finger is None:
            u_f = np.zeros(len(self.finger_joint_groups), dtype=np.float64)
        else:
            u_f = np.clip(np.asarray(uncertainty_per_finger, dtype=np.float64), 0.0, 1.0)

        u_j = u_f[self._joint_to_finger]
        conf_sq = (1.0 - u_j) ** 2

        if cfg.anchor_max_damping > 0.0:
            excess = np.clip((u_j - cfg.anchor_u_thresh) / max(1.0 - cfg.anchor_u_thresh, 1e-6), 0.0, 1.0)
            beta = cfg.anchor_max_damping * excess
            q_target = (1.0 - beta) * q_des + beta * self._q_prev
        else:
            q_target = q_des

        v_max = cfg.max_vel_occluded + (cfg.max_vel_clean - cfg.max_vel_occluded) * conf_sq
        a_max = cfg.max_acc_occluded + (cfg.max_acc_clean - cfg.max_acc_occluded) * conf_sq

        v_req = (q_target - self._q_prev) / dt_s
        v_lo = np.maximum(-v_max, self._v_prev - a_max * dt_s)
        v_hi = np.minimum(v_max, self._v_prev + a_max * dt_s)
        v_safe = np.clip(v_req, v_lo, v_hi)

        q_box = np.clip(self._q_prev + v_safe * dt_s, self.lower, self.upper)
        if cfg.use_one_euro:
            box_prev = self._q_prev if self._box_prev is None else self._box_prev
            dx = (q_box - box_prev) / dt_s
            a_d = 1.0 / (1.0 + 1.0 / (2.0 * np.pi * cfg.one_euro_d_cutoff * dt_s))
            dx_prev = np.zeros(self.n_dof, dtype=np.float64) if self._euro_dx_prev is None else self._euro_dx_prev
            dx_hat = a_d * dx + (1.0 - a_d) * dx_prev
            fc_min_j = cfg.one_euro_occ_min_cutoff + (cfg.one_euro_min_cutoff - cfg.one_euro_occ_min_cutoff) * conf_sq
            beta_j = cfg.one_euro_occ_beta + (cfg.one_euro_beta - cfg.one_euro_occ_beta) * conf_sq
            fc = fc_min_j + beta_j * np.abs(dx_hat)
            a_x = 1.0 / (1.0 + 1.0 / (2.0 * np.pi * fc * dt_s))
            q_safe = np.clip(a_x * q_box + (1.0 - a_x) * self._q_prev, self.lower, self.upper)
            self._box_prev = q_box.copy()
            self._euro_dx_prev = dx_hat
        else:
            q_safe = q_box

        self._v_prev = (q_safe - self._q_prev) / dt_s
        self._q_prev = q_safe.copy()
        return q_safe.astype(np.float32)


def resolve_causal_geort_checkpoint(
    side: str,
    model_dir: Optional[str | Path] = None,
    checkpoint_path: Optional[str | Path] = None,
) -> Path:
    """Resolve CausalGeoRT self-contained ``last.pth`` checkpoint for left or right XHand."""
    side_norm = str(side).strip().lower()
    if side_norm not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")

    if checkpoint_path:
        ckpt = Path(checkpoint_path).expanduser().resolve()
        if not ckpt.is_file():
            raise FileNotFoundError(f"CausalGeoRT checkpoint does not exist: {ckpt}")
        return ckpt

    if model_dir:
        base_dir = Path(model_dir).expanduser().resolve()
        for fname in ("last.pth", "best.pth"):
            cand = base_dir / fname
            if cand.is_file():
                return cand
        raise FileNotFoundError(f"CausalGeoRT checkpoint (last.pth/best.pth) not found in: {base_dir}")

    from morla_core.resource_locator import ResourceLookupError, resolve_plugin_resource

    rel_dir = f"models/causal_geort/xhand_{side_norm}"
    try:
        return resolve_plugin_resource("xhand_retargeting", f"{rel_dir}/last.pth")
    except ResourceLookupError as exc:
        raise FileNotFoundError(
            f"Bundled CausalGeoRT model for XHand side={side_norm!r} is not installed "
            f"(expected xhand_retargeting/{rel_dir}/last.pth); provide causal_geort_model_dir "
            f"or select retarget_backend='dexpilot'."
        ) from exc


def _select_device(torch, device: str):
    spec = str(device or "cpu").strip().lower()
    if spec == "auto":
        return torch.device("cuda" if torch.cuda.is_available() else "cpu")
    if spec == "cpu":
        return torch.device("cpu")
    if spec == "cuda" or spec.startswith("cuda:"):
        if not torch.cuda.is_available():
            raise RuntimeError(
                f"CausalGeoRT requested device={spec!r}, but PyTorch CUDA is unavailable in this environment"
            )
        return torch.device(spec)
    raise ValueError(f"unsupported CausalGeoRT device {device!r}; expected 'cpu', 'cuda', or 'auto'")


def _build_causal_net_v1(torch, nn, hparams: dict):
    """Construct V1/V2 CausalRetargetNet structurally identical to CausalHandRetarget."""

    class _HandFeatureExtractor(nn.Module):
        FEATURE_DIM = 145

        def __init__(self, use_scale_norm: bool, thumb_mcp_id: int, thumb_pip_id: int) -> None:
            super().__init__()
            self.use_scale_norm = bool(use_scale_norm)
            self.thumb_mcp_id = int(thumb_mcp_id)
            self.thumb_pip_id = int(thumb_pip_id)

        def forward(self, kpts_seq, c_view=None, vis=None):
            lead_t = kpts_seq.shape[:-2]
            device, dtype = kpts_seq.device, kpts_seq.dtype
            centered = kpts_seq - kpts_seq[..., 0:1, :]
            palm_w = torch.linalg.norm(centered[..., 5, :] - centered[..., 17, :], dim=-1)
            palm_h = torch.linalg.norm(centered[..., 9, :], dim=-1)
            palm_scale = torch.clamp(0.5 * (palm_w + palm_h), min=0.02)

            lengths = []
            for f_idx, (j0, j1, j2, j3) in enumerate(FINGER_CHAINS):
                if f_idx == 0 and self.thumb_mcp_id == 2:
                    lf = torch.linalg.norm(centered[..., j2, :] - centered[..., j1, :], dim=-1) + torch.linalg.norm(
                        centered[..., j3, :] - centered[..., j2, :], dim=-1
                    )
                else:
                    lf = (
                        torch.linalg.norm(centered[..., j1, :] - centered[..., j0, :], dim=-1)
                        + torch.linalg.norm(centered[..., j2, :] - centered[..., j1, :], dim=-1)
                        + torch.linalg.norm(centered[..., j3, :] - centered[..., j2, :], dim=-1)
                    )
                lengths.append(torch.clamp(lf, min=0.02))
            finger_lengths = torch.stack(lengths, dim=-1)

            mcp = centered[..., [self.thumb_mcp_id, 5, 9, 13, 17], :]
            pip = centered[..., [self.thumb_pip_id, 6, 10, 14, 18], :]
            tip = centered[..., [4, 8, 12, 16, 20], :]

            u_prox = pip - mcp
            u_prox = u_prox / torch.clamp(torch.linalg.norm(u_prox, dim=-1, keepdim=True), min=1e-6)
            u_dist = tip - pip
            u_dist = u_dist / torch.clamp(torch.linalg.norm(u_dist, dim=-1, keepdim=True), min=1e-6)

            pinch_vec_m = tip[..., 0:1, :] - tip[..., 1:5, :]
            pinch_dist_m = torch.linalg.norm(pinch_vec_m, dim=-1)

            if self.use_scale_norm:
                ps = palm_scale.unsqueeze(-1).unsqueeze(-1)
                norm_21 = centered / ps
                tip_mcp = (tip - mcp) / finger_lengths.unsqueeze(-1)
                pinch_vec = pinch_vec_m / ps
                pinch_dist = pinch_dist_m / palm_scale.unsqueeze(-1)
            else:
                norm_21 = centered * 10.0
                tip_mcp = (tip - mcp) * 10.0
                pinch_vec = pinch_vec_m * 10.0
                pinch_dist = pinch_dist_m * 10.0

            vel = torch.zeros_like(tip_mcp)
            if tip_mcp.shape[-3] > 1:
                vel[..., 1:, :, :] = tip_mcp[..., 1:, :, :] - tip_mcp[..., :-1, :, :]

            cv = (
                torch.ones(*lead_t, 1, device=device, dtype=dtype)
                if c_view is None
                else c_view.to(device=device, dtype=dtype).unsqueeze(-1)
            )
            vf = (
                torch.ones(*lead_t, 5, device=device, dtype=dtype)
                if vis is None
                else vis.to(device=device, dtype=dtype)
            )
            return torch.cat(
                [
                    norm_21.reshape(*lead_t, 63),
                    tip_mcp.reshape(*lead_t, 15),
                    u_prox.reshape(*lead_t, 15),
                    u_dist.reshape(*lead_t, 15),
                    pinch_vec.reshape(*lead_t, 12),
                    pinch_dist.reshape(*lead_t, 4),
                    vel.reshape(*lead_t, 15),
                    cv,
                    vf,
                ],
                dim=-1,
            )

    class _ResMLPBlock(nn.Module):
        def __init__(self, d_model: int, d_ff: int, dropout: float) -> None:
            super().__init__()
            self.norm = nn.LayerNorm(d_model)
            self.net = nn.Sequential(
                nn.Linear(d_model, d_ff),
                nn.GELU(),
                nn.Dropout(dropout),
                nn.Linear(d_ff, d_model),
                nn.Dropout(dropout),
            )

        def forward(self, x):
            return x + self.net(self.norm(x))

    class _CausalRetargetNet(nn.Module):
        def __init__(self, hp: dict) -> None:
            super().__init__()
            self.n_dof = int(hp["n_dof"])
            self.window_size = int(hp["window_size"])
            self.temporal = bool(hp.get("temporal", True))
            d_model = int(hp["d_model"])
            nhead = int(hp["nhead"])
            num_layers = int(hp["num_layers"])
            dim_ff = int(hp["dim_feedforward"])
            dropout = float(hp.get("dropout", 0.05))

            self.feature_extractor = _HandFeatureExtractor(
                use_scale_norm=bool(hp.get("use_scale_norm", True)),
                thumb_mcp_id=int(hp.get("thumb_mcp_id", 1)),
                thumb_pip_id=int(hp.get("thumb_pip_id", 3)),
            )
            low_t = torch.tensor(list(hp["lower"]), dtype=torch.float32)
            up_t = torch.tensor(list(hp["upper"]), dtype=torch.float32)
            self.register_buffer("lower", low_t)
            self.register_buffer("upper", up_t)
            self.register_buffer("span", up_t - low_t)

            self.input_proj = nn.Sequential(
                nn.Linear(self.feature_extractor.FEATURE_DIM, d_model),
                nn.LayerNorm(d_model),
                nn.GELU(),
                nn.Linear(d_model, d_model),
                nn.LayerNorm(d_model),
            )
            if self.temporal:
                self.pos_emb = nn.Parameter(torch.zeros(1, self.window_size, d_model))
                enc_layer = nn.TransformerEncoderLayer(
                    d_model=d_model,
                    nhead=nhead,
                    dim_feedforward=dim_ff,
                    dropout=dropout,
                    activation="gelu",
                    batch_first=True,
                    norm_first=True,
                )
                self.encoder = nn.TransformerEncoder(
                    enc_layer, num_layers=num_layers, enable_nested_tensor=False
                )
                self.register_buffer(
                    "causal_mask",
                    torch.triu(torch.ones(self.window_size, self.window_size, dtype=torch.bool), diagonal=1),
                    persistent=False,
                )
            else:
                self.pos_emb = None
                self.encoder = nn.Sequential(
                    *[_ResMLPBlock(d_model, dim_ff, dropout=dropout) for _ in range(num_layers + 1)]
                )
            self.decoder = nn.Sequential(
                nn.LayerNorm(d_model),
                nn.Linear(d_model, d_model),
                nn.GELU(),
                nn.Linear(d_model, self.n_dof),
            )

        def forward(self, kpts_seq, c_view=None, vis=None):
            feats = self.feature_extractor(kpts_seq, c_view=c_view, vis=vis)
            T = feats.shape[1]
            h = self.input_proj(feats)
            if self.temporal:
                h = h + self.pos_emb[:, :T, :]
                h = self.encoder(h, mask=self.causal_mask[:T, :T].to(device=h.device))
            else:
                h = self.encoder(h)
            q_norm = torch.tanh(self.decoder(h))
            return (q_norm * 0.5 + 0.5) * self.span + self.lower

    return _CausalRetargetNet(hparams)


def _build_causal_net_v3(torch, nn, F, hparams: dict):
    """Construct V3 CausalRetargetNetV3 structurally identical to CausalHandRetarget."""

    class _PerFingerFeatureExtractor(nn.Module):
        FINGER_FEAT_DIM = 34
        REL_FEAT_DIM = 5

        def __init__(self, use_scale_norm: bool, thumb_mcp_id: int, thumb_pip_id: int) -> None:
            super().__init__()
            self.use_scale_norm = bool(use_scale_norm)
            self.thumb_mcp_id = int(thumb_mcp_id)
            self.thumb_pip_id = int(thumb_pip_id)
            chain_ids = [idx for chain in FINGER_CHAINS for idx in chain]
            self.register_buffer("_chain_ids", torch.tensor(chain_ids, dtype=torch.long), persistent=False)

        def forward(self, kpts_seq, c_view=None, rel_feats=None, prev_tip_mcp=None):
            B, T = kpts_seq.shape[0], kpts_seq.shape[1]
            device, dtype = kpts_seq.device, kpts_seq.dtype
            centered = kpts_seq - kpts_seq[..., 0:1, :]
            palm_w = torch.linalg.norm(centered[..., 5, :] - centered[..., 17, :], dim=-1)
            palm_h = torch.linalg.norm(centered[..., 9, :], dim=-1)
            palm_scale = torch.clamp(0.5 * (palm_w + palm_h), min=0.02)

            lengths = []
            for f_idx, (j0, j1, j2, j3) in enumerate(FINGER_CHAINS):
                if f_idx == 0 and self.thumb_mcp_id == 2:
                    lf = torch.linalg.norm(centered[..., j2, :] - centered[..., j1, :], dim=-1) + torch.linalg.norm(
                        centered[..., j3, :] - centered[..., j2, :], dim=-1
                    )
                else:
                    lf = (
                        torch.linalg.norm(centered[..., j1, :] - centered[..., j0, :], dim=-1)
                        + torch.linalg.norm(centered[..., j2, :] - centered[..., j1, :], dim=-1)
                        + torch.linalg.norm(centered[..., j3, :] - centered[..., j2, :], dim=-1)
                    )
                lengths.append(torch.clamp(lf, min=0.02))
            finger_lengths = torch.stack(lengths, dim=-1)

            mcp = centered[..., [self.thumb_mcp_id, 5, 9, 13, 17], :]
            pip = centered[..., [self.thumb_pip_id, 6, 10, 14, 18], :]
            tip = centered[..., [4, 8, 12, 16, 20], :]

            u_prox = pip - mcp
            u_prox = u_prox / torch.clamp(torch.linalg.norm(u_prox, dim=-1, keepdim=True), min=1e-6)
            u_dist = tip - pip
            u_dist = u_dist / torch.clamp(torch.linalg.norm(u_dist, dim=-1, keepdim=True), min=1e-6)

            pinch_vec_m = tip[..., 0:1, :] - tip[..., 1:5, :]
            pinch_dist_m = torch.linalg.norm(pinch_vec_m, dim=-1)
            palm_ctr = mcp[..., 1:5, :].mean(dim=-2, keepdim=True)

            if self.use_scale_norm:
                ps = palm_scale.unsqueeze(-1).unsqueeze(-1)
                norm_21 = centered / ps
                tip_mcp = (tip - mcp) / finger_lengths.unsqueeze(-1)
                pinch_vec = pinch_vec_m / ps
                pinch_dist = pinch_dist_m / palm_scale.unsqueeze(-1)
                thumb_rel_vec = (tip[..., 0:1, :] - palm_ctr) / ps
            else:
                norm_21 = centered * 10.0
                tip_mcp = (tip - mcp) * 10.0
                pinch_vec = pinch_vec_m * 10.0
                pinch_dist = pinch_dist_m * 10.0
                thumb_rel_vec = (tip[..., 0:1, :] - palm_ctr) * 10.0

            thumb_min_pd = pinch_dist.min(dim=-1, keepdim=True).values
            chain_pts = norm_21.index_select(-2, self._chain_ids.to(device)).view(B, T, 5, 12)

            vel = torch.zeros_like(tip_mcp)
            if prev_tip_mcp is not None:
                vel[:, 0] = tip_mcp[:, 0] - prev_tip_mcp.to(device=device, dtype=dtype)
            if T > 1:
                vel[:, 1:] = tip_mcp[:, 1:] - tip_mcp[:, :-1]

            rel_vec_5 = torch.cat([thumb_rel_vec, pinch_vec], dim=-2)
            rel_dist_5 = torch.cat([thumb_min_pd, pinch_dist], dim=-1).unsqueeze(-1)
            cv_5 = (
                torch.ones(B, T, 5, 1, device=device, dtype=dtype)
                if c_view is None
                else c_view.to(device=device, dtype=dtype).view(B, T, 1, 1).expand(B, T, 5, 1)
            )
            if rel_feats is None:
                rf = torch.zeros(B, T, 5, 5, device=device, dtype=dtype)
                rf[..., 0] = 1.0
            else:
                rf = rel_feats.to(device=device, dtype=dtype)

            finger_feats = torch.cat(
                [chain_pts, tip_mcp, u_prox, u_dist, vel, rel_vec_5, rel_dist_5, cv_5, rf], dim=-1
            )
            return finger_feats, rf, tip_mcp

    class _SpatialAttn(nn.Module):
        def __init__(self, d_finger: int, nhead: int, dropout: float) -> None:
            super().__init__()
            self.nhead = nhead
            self.d_head = d_finger // nhead
            self.scale = 1.0 / math.sqrt(self.d_head)
            self.norm1 = nn.LayerNorm(d_finger)
            self.qkv = nn.Linear(d_finger, 3 * d_finger)
            self.out_proj = nn.Linear(d_finger, d_finger)
            self.attn_drop = nn.Dropout(dropout)
            self.vis_beta_raw = nn.Parameter(torch.full((nhead,), 0.5))
            self.norm2 = nn.LayerNorm(d_finger)
            self.ffn = nn.Sequential(
                nn.Linear(d_finger, d_finger * 2),
                nn.GELU(),
                nn.Dropout(dropout),
                nn.Linear(d_finger * 2, d_finger),
                nn.Dropout(dropout),
            )

        def forward(self, x, vis_net):
            B, T, F_n, D = x.shape
            N = B * T
            h = self.norm1(x).reshape(N, F_n, D)
            q, k, v = self.qkv(h).reshape(N, F_n, 3, self.nhead, self.d_head).unbind(dim=2)
            q, k, v = q.transpose(1, 2), k.transpose(1, 2), v.transpose(1, 2)
            logits = torch.matmul(q, k.transpose(-2, -1)) * self.scale
            log_vis = torch.log(torch.clamp(vis_net.reshape(N, 1, 1, F_n), min=0.05))
            logits = logits + F.softplus(self.vis_beta_raw).view(1, self.nhead, 1, 1) * log_vis
            attn = self.attn_drop(F.softmax(logits, dim=-1))
            out = torch.matmul(attn, v).transpose(1, 2).reshape(B, T, F_n, D)
            x = x + self.out_proj(out)
            x = x + self.ffn(self.norm2(x))
            return x

    class _BandedTemporalLayer(nn.Module):
        def __init__(self, d_model: int, nhead: int, dim_ff: int, fast_window: int, dropout: float) -> None:
            super().__init__()
            self.nhead = nhead
            self.d_head = d_model // nhead
            self.scale = 1.0 / math.sqrt(self.d_head)
            self.fast_window = int(fast_window)
            self.norm1 = nn.LayerNorm(d_model)
            self.q_proj = nn.Linear(d_model, d_model)
            self.k_proj = nn.Linear(d_model, d_model)
            self.v_proj = nn.Linear(d_model, d_model)
            self.out_proj = nn.Linear(d_model, d_model)
            self.attn_drop = nn.Dropout(dropout)
            self.rel_bias = nn.Parameter(torch.zeros(nhead, self.fast_window))
            self.norm2 = nn.LayerNorm(d_model)
            self.ffn = nn.Sequential(
                nn.Linear(d_model, dim_ff),
                nn.GELU(),
                nn.Dropout(dropout),
                nn.Linear(dim_ff, d_model),
                nn.Dropout(dropout),
            )

        def forward_step(self, x_buf):
            B, L, D = x_buf.shape
            h_buf = self.norm1(x_buf)
            q = self.q_proj(h_buf[:, -1:, :]).view(B, 1, self.nhead, self.d_head).transpose(1, 2)
            k = self.k_proj(h_buf).view(B, L, self.nhead, self.d_head).transpose(1, 2)
            v = self.v_proj(h_buf).view(B, L, self.nhead, self.d_head).transpose(1, 2)
            logits = torch.matmul(q, k.transpose(-2, -1)) * self.scale
            offsets = torch.arange(L - 1, -1, -1, device=x_buf.device)
            logits = logits + self.rel_bias[:, offsets].view(1, self.nhead, 1, L)
            out = torch.matmul(F.softmax(logits, dim=-1), v).transpose(1, 2).reshape(B, 1, D)
            y = x_buf[:, -1:, :] + self.out_proj(out)
            y = y + self.ffn(self.norm2(y))
            return y

    class _VGMemory(nn.Module):
        def __init__(self, d_finger: int, rel_dim: int = 5) -> None:
            super().__init__()
            in_g = 2 * d_finger + rel_dim
            self.reset_gate = nn.Linear(in_g, d_finger)
            self.update_gate = nn.Linear(in_g, d_finger)
            self.cand_proj = nn.Linear(2 * d_finger, d_finger)
            self.fuse_gate = nn.Linear(in_g, d_finger)
            self.out_norm = nn.LayerNorm(d_finger)

        def step(self, hf_t, rel_t, m_prev):
            if m_prev is None:
                m_prev = hf_t
            gate_in = torch.cat([hf_t, m_prev, rel_t], dim=-1)
            r = torch.sigmoid(self.reset_gate(gate_in))
            vis_net = torch.clamp(rel_t[..., 0:1], 0.0, 1.0)
            z = torch.sigmoid(self.update_gate(gate_in)) * (0.10 + 0.90 * vis_net)
            cand = torch.tanh(self.cand_proj(torch.cat([hf_t, r * m_prev], dim=-1)))
            m_t = (1.0 - z) * m_prev + z * cand
            alpha = torch.sigmoid(self.fuse_gate(torch.cat([hf_t, m_t, rel_t], dim=-1)))
            return self.out_norm(hf_t + alpha * m_t), m_t

    class _CausalRetargetNetV3(nn.Module):
        def __init__(self, hp: dict) -> None:
            super().__init__()
            self.n_dof = int(hp["n_dof"])
            self.window_size = int(hp["window_size"])
            self.d_finger = int(hp.get("d_finger", 64))
            d_model = int(hp["d_model"])
            nhead = int(hp["nhead"])
            num_layers = int(hp["num_layers"])
            dim_ff = int(hp["dim_feedforward"])
            dropout = float(hp.get("dropout", 0.05))

            self.feature_extractor = _PerFingerFeatureExtractor(
                use_scale_norm=bool(hp.get("use_scale_norm", True)),
                thumb_mcp_id=int(hp.get("thumb_mcp_id", 1)),
                thumb_pip_id=int(hp.get("thumb_pip_id", 3)),
            )
            low_t = torch.tensor(list(hp["lower"]), dtype=torch.float32)
            up_t = torch.tensor(list(hp["upper"]), dtype=torch.float32)
            self.register_buffer("lower", low_t)
            self.register_buffer("upper", up_t)
            self.register_buffer("span", up_t - low_t)

            self.finger_proj = nn.Sequential(
                nn.Linear(self.feature_extractor.FINGER_FEAT_DIM, self.d_finger),
                nn.LayerNorm(self.d_finger),
                nn.GELU(),
                nn.Linear(self.d_finger, self.d_finger),
                nn.LayerNorm(self.d_finger),
            )
            self.finger_id_emb = nn.Parameter(torch.zeros(1, 1, 5, self.d_finger))
            self.spatial_attn = _SpatialAttn(self.d_finger, nhead, dropout)
            self.to_temporal = nn.Sequential(
                nn.Linear(5 * self.d_finger, d_model),
                nn.LayerNorm(d_model),
                nn.GELU(),
            )
            self.temporal_layers = nn.ModuleList(
                [_BandedTemporalLayer(d_model, nhead, dim_ff, self.window_size, dropout) for _ in range(num_layers)]
            )
            self.from_temporal = nn.Sequential(
                nn.LayerNorm(d_model),
                nn.Linear(d_model, 5 * self.d_finger),
            )
            self.finger_memory = _VGMemory(self.d_finger, rel_dim=5)
            self.pinch_head = nn.Sequential(
                nn.Linear(2 * self.d_finger, self.d_finger),
                nn.GELU(),
                nn.Linear(self.d_finger, 1),
            )
            self.pinch_ctx_proj = nn.Sequential(nn.Linear(4, 32), nn.GELU())
            self.decoder = nn.Sequential(
                nn.LayerNorm(5 * self.d_finger + 32),
                nn.Linear(5 * self.d_finger + 32, d_model),
                nn.GELU(),
                nn.Linear(d_model, self.n_dof),
            )

        def init_stream_state(self) -> dict:
            return {"prev_tip_mcp": None, "layer_bufs": [], "mem_state": None}

        def forward_step(self, kpts_frame, c_view_frame, rel_feats_frame, state):
            if state is None:
                state = self.init_stream_state()
            B = kpts_frame.shape[0]
            f_feats, rf, tip_mcp = self.feature_extractor(
                kpts_frame, c_view=c_view_frame, rel_feats=rel_feats_frame, prev_tip_mcp=state["prev_tip_mcp"]
            )
            hs = self.finger_proj(f_feats) + self.finger_id_emb
            hs = self.spatial_attn(hs, rf[..., 0])

            h_cur = self.to_temporal(hs.reshape(B, 1, 5 * self.d_finger))
            new_bufs = []
            prev_bufs = state["layer_bufs"]
            for l_idx, layer in enumerate(self.temporal_layers):
                if l_idx < len(prev_bufs):
                    buf = torch.cat([prev_bufs[l_idx], h_cur], dim=1)
                    if buf.shape[1] > self.window_size:
                        buf = buf[:, -self.window_size :, :]
                else:
                    buf = h_cur
                new_bufs.append(buf.detach())
                h_cur = layer.forward_step(buf)

            hf = hs + self.from_temporal(h_cur).view(B, 1, 5, self.d_finger)
            h_out_0, m_new = self.finger_memory.step(hf[:, 0], rf[:, 0], state["mem_state"])
            h_out = h_out_0.unsqueeze(1)
            h_thumb = h_out[:, :, 0:1, :].expand(B, 1, 4, self.d_finger)
            pinch_logits = self.pinch_head(torch.cat([h_thumb, h_out[:, :, 1:5, :]], dim=-1)).squeeze(-1)
            pinch_prob = torch.sigmoid(pinch_logits)
            dec_in = torch.cat([h_out.reshape(B, 1, 5 * self.d_finger), self.pinch_ctx_proj(pinch_prob)], dim=-1)
            q_rad = (torch.tanh(self.decoder(dec_in)) * 0.5 + 0.5) * self.span + self.lower
            new_state = {
                "prev_tip_mcp": tip_mcp[:, 0].detach(),
                "layer_bufs": new_bufs,
                "mem_state": m_new.detach(),
            }
            return q_rad, pinch_prob, new_state

    return _CausalRetargetNetV3(hparams)


def _build_causal_net(torch, nn, hparams: dict):
    """Build either V1/V2 or V3 model structurally identical to CausalHandRetarget."""
    arch = str(hparams.get("arch", "v1_causal"))
    if arch == "v3_spatiotemporal":
        import torch.nn.functional as F
        return _build_causal_net_v3(torch, nn, F, hparams)
    return _build_causal_net_v1(torch, nn, hparams)


class _Quest3PoseBridge:
    """Optional lightweight read-only ROS 2 subscriber for /quest3/head_pose and wrist_pose."""

    def __init__(self, side: str, max_age_s: float = 0.5) -> None:
        self.side = str(side).lower()
        self.max_age_s = float(max_age_s)
        self._lock = threading.Lock()
        self._start_lock = threading.Lock()
        self._head_pose: Optional[np.ndarray] = None
        self._head_at: float = 0.0
        self._wrist_pose: Optional[np.ndarray] = None
        self._wrist_at: float = 0.0
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._node = None

    def try_start(self) -> bool:
        if self._node is not None and self._thread is not None and self._thread.is_alive():
            return True
        rclpy = sys.modules.get("rclpy")
        if rclpy is None:
            return False
        with self._start_lock:
            if self._node is not None and self._thread is not None and self._thread.is_alive():
                return True
            try:
                if not rclpy.ok():
                    return False
                from geometry_msgs.msg import PoseStamped
                from rclpy.executors import SingleThreadedExecutor
                from rclpy.node import Node
                from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

                self._stop_evt.clear()
                tag = uuid.uuid4().hex[:8]
                node = Node(f"morla_causal_geort_pose_{self.side}_{tag}")
                qos = QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                )

                def _on_head(msg: PoseStamped) -> None:
                    p = msg.pose.position
                    q = msg.pose.orientation
                    arr = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float64)
                    if np.isfinite(arr).all():
                        with self._lock:
                            self._head_pose = arr
                            self._head_at = time.monotonic()

                def _on_wrist(msg: PoseStamped) -> None:
                    p = msg.pose.position
                    q = msg.pose.orientation
                    arr = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float64)
                    if np.isfinite(arr).all():
                        with self._lock:
                            self._wrist_pose = arr
                            self._wrist_at = time.monotonic()

                node.create_subscription(PoseStamped, "/quest3/head_pose", _on_head, qos)
                node.create_subscription(PoseStamped, f"/quest3/{self.side}_wrist_pose", _on_wrist, qos)
                executor = SingleThreadedExecutor()
                executor.add_node(node)
                self._node = node

                def _spin() -> None:
                    try:
                        while not self._stop_evt.is_set() and rclpy.ok():
                            executor.spin_once(timeout_sec=0.05)
                    except Exception:
                        pass
                    finally:
                        try:
                            executor.remove_node(node)
                            node.destroy_node()
                        except Exception:
                            pass
                        self._node = None

                self._thread = threading.Thread(target=_spin, daemon=True)
                self._thread.start()
                return True
            except Exception:
                self._node = None
                return False

    def snapshot(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        now = time.monotonic()
        with self._lock:
            hp = self._head_pose.copy() if (self._head_pose is not None and now - self._head_at <= self.max_age_s) else None
            wp = self._wrist_pose.copy() if (self._wrist_pose is not None and now - self._wrist_at <= self.max_age_s) else None
        return wp, hp

    def close(self) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=0.3)
        self._thread = None
        self._node = None


_POSE_BRIDGES: Dict[str, _Quest3PoseBridge] = {}
_POSE_BRIDGES_LOCK = threading.Lock()


def _get_pose_bridge(side: str) -> _Quest3PoseBridge:
    key = str(side).strip().lower()
    with _POSE_BRIDGES_LOCK:
        bridge = _POSE_BRIDGES.get(key)
        if bridge is None:
            bridge = _Quest3PoseBridge(key)
            _POSE_BRIDGES[key] = bridge
            atexit.register(bridge.close)
        return bridge


class XHandCausalGeoRTBackend:
    """Pure-PyTorch CausalGeoRT online retargeting backend for XHand (left & right; V1/V2 & V3)."""

    def __init__(
        self,
        side: str = "right",
        *,
        model_dir: Optional[str | Path] = None,
        checkpoint_path: Optional[str | Path] = None,
        device: str = "cpu",
        use_safety: bool = True,
        thumb_remap: bool = True,
        use_sightline: bool = True,
        enable_ros_pose_listener: bool = True,
    ) -> None:
        self.side = str(side).strip().lower()
        if self.side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")

        self.checkpoint_path = resolve_causal_geort_checkpoint(
            self.side, model_dir=model_dir, checkpoint_path=checkpoint_path
        )
        self.use_safety = bool(use_safety)
        self.thumb_remap = bool(thumb_remap)
        self.use_sightline = bool(use_sightline)
        self._enable_ros_pose_listener = bool(enable_ros_pose_listener)

        try:
            import torch
            import torch.nn as nn
        except ImportError as exc:
            raise RuntimeError(
                "PyTorch is required for XHand CausalGeoRT retargeting; install torch or use retarget_backend='dexpilot'"
            ) from exc

        self._torch = torch
        self._device = _select_device(torch, device)
        if self._device.type == "cpu":
            try:
                torch.set_num_threads(1)
            except Exception:
                pass

        payload = torch.load(str(self.checkpoint_path), map_location="cpu", weights_only=False)
        if not isinstance(payload, dict) or "hparams" not in payload or "model_state_dict" not in payload:
            raise ValueError(f"Invalid CausalGeoRT checkpoint format: {self.checkpoint_path}")

        self._hparams = dict(payload["hparams"])
        self.arch: str = str(self._hparams.get("arch", "v1_causal"))
        self.is_v3: bool = self.arch == "v3_spatiotemporal"
        self._hand_config = dict(payload.get("hand_config", {}))
        axis_overrides = self._hand_config.get("joint_axis_sign_overrides") or {}
        self.outputs_hardware_index_bend: bool = (
            abs(float(axis_overrides.get(f"{self.side}_hand_index_bend_joint", 1.0)) + 1.0) < 1e-6
        )
        joint_order = tuple(str(j) for j in self._hand_config.get("joint_order", []))
        if not joint_order:
            prefix = f"{self.side}_hand_"
            joint_order = tuple(prefix + n for n in XHAND_CANONICAL_JOINTS)
        prefix = f"{self.side}_hand_"
        expected = {prefix + n for n in XHAND_CANONICAL_JOINTS}
        missing = sorted(expected - set(joint_order))
        if missing:
            raise ValueError(
                f"CausalGeoRT checkpoint for side={self.side!r} is missing required joints: {missing}"
            )
        self.joint_names: Tuple[str, ...] = joint_order
        self.window_size: int = int(self._hparams["window_size"])

        fingers = self._hand_config.get("fingers") or [
            {"joints": [0, 1, 2]},
            {"joints": [3, 4, 5]},
            {"joints": [6, 7]},
            {"joints": [8, 9]},
            {"joints": [10, 11]},
        ]
        finger_groups = [f["joints"] for f in fingers]

        self._model = _build_causal_net(torch, nn, self._hparams)
        self._model.load_state_dict(payload["model_state_dict"], strict=True)
        self._model.to(self._device)
        self._model.eval()

        self._lower = np.asarray(self._hparams["lower"], dtype=np.float64)
        self._upper = np.asarray(self._hparams["upper"], dtype=np.float64)

        self._reliability = OnlineReliabilityEstimator()
        self._safety = PerFingerSafetyProjector(
            lower=self._lower,
            upper=self._upper,
            finger_joint_groups=finger_groups,
        )
        self._pose_bridge: Optional[_Quest3PoseBridge] = (
            _get_pose_bridge(self.side) if (self.use_sightline and self._enable_ros_pose_listener) else None
        )
        self.last_diagnostics: Dict[str, object] = {}
        self.reset()

    def reset(self) -> None:
        self._reliability.reset()
        self._safety.reset()
        self._initialized = False
        self._stream_state = self._model.init_stream_state() if self.is_v3 else None
        self._buf_kpts = np.zeros((self.window_size, 21, 3), dtype=np.float32)
        self._buf_cview = np.ones((self.window_size,), dtype=np.float32)
        self._buf_vis = np.ones((self.window_size, 5), dtype=np.float32)
        self._last_canonical_pts: Optional[np.ndarray] = None
        self._last_q_out: Optional[np.ndarray] = None
        self._last_q_raw: Optional[np.ndarray] = None
        self._last_u_safety: Optional[np.ndarray] = None
        self._accum_dt: float = 0.0
        self._dedup_skipped: int = 0

    def close(self) -> None:
        self._pose_bridge = None

    def retarget(
        self,
        canonical_landmarks: np.ndarray,
        *,
        raw_unity: Optional[np.ndarray] = None,
        wrist_pose: Optional[np.ndarray] = None,
        head_pose: Optional[np.ndarray] = None,
        c_view: Optional[float] = None,
        dt: Optional[float] = None,
    ) -> np.ndarray:
        """Map one canonical (21, 3) frame -> bounded 12-DoF XHand joint angles (rad)."""
        pts = np.asarray(canonical_landmarks, dtype=np.float32)
        if pts.shape != (21, 3) or not np.isfinite(pts).all():
            raise ValueError(f"CausalGeoRT expects finite (21, 3) canonical landmarks, got {pts.shape}")
        pts = pts - pts[0:1, :]

        dt_in = float(self._safety.cfg.default_dt if dt is None or dt <= 0.0 else min(dt, 0.05))
        self._accum_dt = min(self._accum_dt + dt_in, 0.05)

        if (
            self._last_canonical_pts is not None
            and self._last_q_out is not None
            and float(np.max(np.abs(pts - self._last_canonical_pts))) < 1e-6
        ):
            self._dedup_skipped += 1
            if (
                self.use_safety
                and self._last_q_raw is not None
                and float(np.max(np.abs(self._last_q_out - self._last_q_raw))) > 1e-3
            ):
                u_dec = (
                    np.zeros(5, dtype=np.float32)
                    if self._last_u_safety is None
                    else (self._last_u_safety * 0.70).astype(np.float32)
                )
                self._last_u_safety = u_dec
                self._last_q_out = self._safety.project(
                    self._last_q_raw, uncertainty_per_finger=u_dec, dt=dt_in
                ).astype(np.float64)
                self._accum_dt = 0.0
            if self.last_diagnostics:
                self.last_diagnostics["dedup_skipped"] = self._dedup_skipped
            return self._last_q_out.copy()

        dt_eff = float(self._accum_dt)
        self._accum_dt = 0.0
        self._last_canonical_pts = pts.copy()

        wp, hp = wrist_pose, head_pose
        sightline_active = False
        if self.use_sightline:
            if wp is None and hp is None and raw_unity is not None and self._pose_bridge is not None:
                self._pose_bridge.try_start()
                wp, hp = self._pose_bridge.snapshot()
            if raw_unity is not None and wp is not None and hp is not None:
                sightline_active = True
                if c_view is None:
                    c_view = compute_palm_view_cos_np(raw_unity, wp, hp, side=self.side)
        cv = 1.0 if (c_view is None or not np.isfinite(c_view)) else float(np.clip(c_view, -1.0, 1.0))

        vis_v2, u_net_v2, u_safety, rel_feats = self._reliability.update_v3(
            pts,
            c_view=cv,
            raw_unity=raw_unity if sightline_active else None,
            wrist_pose=wp if sightline_active else None,
            head_pose=hp if sightline_active else None,
            dt=dt_eff,
        )

        pts_in = remap_quest3_thumb_workspace_np(pts, side=self.side) if self.thumb_remap else pts
        torch = self._torch
        pinch_prob_list: Optional[List[float]] = None

        if self.is_v3:
            with torch.inference_mode():
                k_t = torch.from_numpy(pts_in).view(1, 1, 21, 3).to(self._device)
                c_t = torch.tensor([[cv]], device=self._device, dtype=torch.float32)
                r_t = torch.from_numpy(rel_feats).view(1, 1, 5, 5).to(self._device)
                q_step, p_prob, self._stream_state = self._model.forward_step(k_t, c_t, r_t, self._stream_state)
                q_raw = q_step[0, 0].detach().cpu().numpy().astype(np.float64)
                pinch_prob_list = p_prob[0, 0].detach().cpu().numpy().astype(np.float64).tolist()
            vis_diag = rel_feats[:, 0]
            u_diag = 1.0 - vis_diag
        else:
            if not self._initialized:
                self._buf_kpts[:] = pts_in[None, :, :]
                self._buf_cview[:] = cv
                self._buf_vis[:] = vis_v2[None, :]
                self._initialized = True
            else:
                self._buf_kpts[:-1] = self._buf_kpts[1:]
                self._buf_kpts[-1] = pts_in
                self._buf_cview[:-1] = self._buf_cview[1:]
                self._buf_cview[-1] = cv
                self._buf_vis[:-1] = self._buf_vis[1:]
                self._buf_vis[-1] = vis_v2
            with torch.inference_mode():
                k_t = torch.from_numpy(self._buf_kpts).unsqueeze(0).to(self._device)
                c_t = torch.from_numpy(self._buf_cview).unsqueeze(0).to(self._device)
                v_t = torch.from_numpy(self._buf_vis).unsqueeze(0).to(self._device)
                q_seq = self._model(k_t, c_view=c_t, vis=v_t)
                q_raw = q_seq[0, -1].detach().cpu().numpy().astype(np.float64)
            vis_diag = vis_v2
            u_diag = u_net_v2

        if self.use_safety:
            self._last_u_safety = u_safety.copy()
            q_out = self._safety.project(q_raw, uncertainty_per_finger=u_safety, dt=dt_eff).astype(np.float64)
        else:
            self._last_u_safety = None
            q_out = np.clip(q_raw, self._lower, self._upper)

        self._last_q_raw = q_raw.copy()
        self._last_q_out = q_out.copy()
        self.last_diagnostics = {
            "arch": self.arch,
            "c_view": cv,
            "uncertainty": u_diag.tolist(),
            "uncertainty_safety": u_safety.tolist(),
            "visibility": vis_diag.tolist(),
            "u_ray": rel_feats[:, 1].tolist(),
            "u_by_thumb": rel_feats[:, 2].tolist(),
            "u_finger_freeze": rel_feats[:, 3].tolist(),
            "u_flicker": self._reliability.last_u_flicker.tolist(),
            "pinch_prob": pinch_prob_list,
            "sightline_active": sightline_active,
            "use_safety": self.use_safety,
            "thumb_remap": self.thumb_remap,
            "dt_eff": dt_eff,
            "dedup_skipped": self._dedup_skipped,
        }
        return q_out
