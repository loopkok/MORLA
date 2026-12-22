#!/usr/bin/env python3
"""Lightweight read-only Quest 3 raw-landmark Stage 0 / Clean-Train recorder & 3D hand viewer.

Design guarantees:
- Read-only ROS 2 subscriber: never opens TCP/UDP 8000/9000 or interferes with MORLA Web Workstation.
- Auto-inherits ROS_DOMAIN_ID & ROS_LOCALHOST_ONLY from running morla_web_manager if unset.
- Captures raw, pre-EMA 21x3 Unity landmarks + wrist_pose from `/quest3/{side}_teleop_events`
  (deduplicated by `fields.landmarks.sequence`), plus `/quest3/head_pose` (`PoseStamped`) for
  real-time palm-to-headset viewing cosine `c_view = n_palm_world · v_cam`.
- Zero-interference recording path: ROS 2 callbacks do O(1) memory append + atomic latest pointer
  update. All 3D rendering and `c_view` UI feedback run at ~20 Hz on the Web polling thread;
  canonical transform, full `c_view` vectorization, and `.npz` compression happen after Stop.

Usage on robot machine:
  source /opt/ros/humble/setup.bash && source ~/MORLA/install/setup.bash
  /usr/bin/python3 ~/MORLA/tools/quest3_stage0_recorder.py --side right --port 8765
  # Open http://127.0.0.1:8765 alongside MORLA Web http://127.0.0.1:8080
"""
from __future__ import annotations

import argparse
import json
import math
import os
import signal
import sys
import threading
import time
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

import numpy as np

# Guided stage presets: Clean-Train mode vs Stage-0 Eval mode
CLEAN_STAGE_DEFS = [
    {"id": 0, "code": "C0_warmup", "title": "C0 热身与绿灯校准", "duration_s": 15,
     "hint": "调整手部姿态使顶部「掌面视角灯」变绿（c_view ≥ +0.30，掌心正对或微斜向头显），再按 Space 开始录制。"},
    {"id": 1, "code": "C1_open_close", "title": "C1 五指极限伸直 ↔ 完整握拳", "duration_s": 90,
     "hint": "全程保持绿灯！五指彻底伸直展开→缓慢握紧成拳（慢速 10 次 + 中速 10 次 + 半握停留），重点保证无名指/小指完全伸直。"},
    {"id": 2, "code": "C2_single_finger", "title": "C2 单指独立弯曲与解耦", "duration_s": 90,
     "hint": "全程保持绿灯！依次单独弯曲并伸直：拇指、食指、中指、无名指、小指（每指 8–10 次），再做常见双指/三指组合。"},
    {"id": 3, "code": "C3_thumb_sweep", "title": "C3 拇指全工作空间扫掠", "duration_s": 90,
     "hint": "全程保持绿灯！大幅外展、内收、对掌、拇指指尖依次触碰食/中/无名/小指根部与指尖、在掌前慢速画大圈。"},
    {"id": 4, "code": "C4_pinch_sweep", "title": "C4 多指精细捏合连续扫描 ★", "duration_s": 120,
     "hint": "全程保持绿灯！拇食捏合、拇中捏合、三指捏、侧捏，从 0mm 紧贴到 100mm 张开缓慢往返（每组 15 次），覆盖完整捏合过渡。"},
    {"id": 5, "code": "C5_index_abduct", "title": "C5 食指侧摆与五指外展", "duration_s": 60,
     "hint": "全程保持绿灯！伸直手掌大幅张开五指再并拢，并单独做食指左右侧摆（专门覆盖 XHand index_bend_joint）。"},
    {"id": 6, "code": "C6_air_lab_mimic", "title": "C6 空手模拟移液器与试管姿态", "duration_s": 90,
     "hint": "全程保持绿灯、不拿实物遮挡！空手摆出「握移液器+拇指反复按压活塞」和「拇食/三指捏试管轻转」动作。"},
]

EVAL_STAGE_DEFS = [
    {"id": 0, "code": "FREE", "title": "自由热身 / 核对方向", "duration_s": 15,
     "hint": "自然张手、握拳、食指左右摆动，核对 3D 骨架与仿真手方向是否一致。"},
    {"id": 1, "code": "G1_open_close", "title": "G1 基础开合与单指弯曲", "duration_s": 25,
     "hint": "慢速张掌→握拳 5 次，再快速张合 5 次，最后五指依次单独弯曲。"},
    {"id": 2, "code": "G2_pinch", "title": "G2 精细捏合（核心精度）", "duration_s": 25,
     "hint": "拇指-食指指尖轻捏 5 次、拇指-中指捏合 5 次、三指对捏 5 次（保持清晰张合）。"},
    {"id": 3, "code": "G3_lab_tool", "title": "G3 实验室工具持握", "duration_s": 30,
     "hint": "实握移液器反复按压顶部按钮；再捏持试管做竖直摆放与轻转。"},
    {"id": 4, "code": "G4_self_occlusion", "title": "G4 真实自遮挡工况 ★", "duration_s": 30,
     "hint": "掌心侧转 90°、手背完全朝向 Quest 3、食中指交叉遮挡、握持工具遮挡内侧指尖。"},
    {"id": 5, "code": "G5_static_jitter", "title": "G5 悬空静止微颤", "duration_s": 15,
     "hint": "保持「半捏合（间距约 1–2 cm）」悬空静止 15 秒，尽量不动。"},
    {"id": 6, "code": "G6_reentry", "title": "G6 出界丢追踪与重入", "duration_s": 25,
     "hint": "将右手移出头显视野 2 秒，再以不同手势迅速伸回视野，重复 5 次。"},
    {"id": 7, "code": "G7_palm_vs_back", "title": "G7 掌心正对 vs 手背正对捏合对照 ★", "duration_s": 30,
     "hint": "先绿灯（掌心正对）做 5 次拇食捏合，再翻转到红灯（手背正对）做同样 5 次拇食捏合，直接量化视角误差。"},
]

PINCH_SWEEP_STAGE_DEFS = [
    {"id": 0, "code": "P0_warmup", "title": "P0 绿灯热身校准", "duration_s": 10,
     "hint": "全程保持顶部亮绿灯（掌心正对或微斜向头显 c_view ≥ +0.30），准备按 Space 开始录制。"},
    {"id": 1, "code": "P1_index_pinch_move", "title": "P1 食指捏合点·上下前后平移 ★", "duration_s": 45,
     "hint": "绿灯！拇指与食指捏紧后保持指尖接触，缓慢将捏合点做：前伸↔近掌回缩、上抬↔下压、掌前画圈；其余三指自然放松随动即可。"},
    {"id": 2, "code": "P2_mid_pinch_move", "title": "P2 中指捏合点·上下前后平移 ★", "duration_s": 45,
     "hint": "绿灯！拇指与中指捏紧，保持指尖贴紧缓慢前伸↔回缩、上抬↔下压；相邻手指自然微弯完全正常，无需刻意绷直。"},
    {"id": 3, "code": "P3_ring_pinch_move", "title": "P3 无名指捏合点·上下前后平移 ★", "duration_s": 45,
     "hint": "绿灯！拇指与无名指捏紧，在可达范围内做前伸↔回缩与上下微移；中指/小指自然跟弯完全没问题。"},
    {"id": 4, "code": "P4_pinky_pinch_move", "title": "P4 小指捏合点·上下前后平移 ★", "duration_s": 45,
     "hint": "绿灯！拇指与小指捏紧，缓慢前伸↔回缩、上下微移；无名指自然联动弯曲完全正常。"},
    {"id": 5, "code": "P5_tripod_pinch_move", "title": "P5 三指捏合(拇+食+中)·上下前后平移", "duration_s": 45,
     "hint": "绿灯！拇指+食指+中指三指对捏，做前伸↔回缩、上抬↔下压与轻微捻转动作。"},
    {"id": 6, "code": "P6_pinch_multi_depth", "title": "P6 远/中/近三深度起捏与松放", "duration_s": 50,
     "hint": "绿灯！食/中/无名/小指依次在「远伸位、中间位、贴掌近位」做 张开→捏紧→松开（各 3–5 次），兼顾不同初始位起捏。"},
]

PAIRED_FLIP_STAGE_DEFS = [
    {"id": 0, "code": "F0_warmup", "title": "F0 翻腕自标定热身", "duration_s": 10,
     "hint": "试翻一次手腕：确认正手变绿灯（c_view≥+0.55）、翻手背变红灯（c_view≤-0.30）。注意：每次翻腕期间手指锁死不动！换捏合点位置时按 H 开新定格点。"},
    {"id": 1, "code": "F01_open_hand", "title": "F01 [对照] 五指全张开·翻腕", "duration_s": 25,
     "hint": "负样本必录！五指自然完全张开锁死：正手绿灯停1秒 → 慢翻手背红灯停2秒 → 翻回正手停1秒（共2–3轮）。"},
    {"id": 2, "code": "F02_relaxed_half", "title": "F02 [对照] 自然放松半张·翻腕", "duration_s": 25,
     "hint": "负样本必录！五指自然放松微曲（不捏合），锁死不动做正手→手背→正手翻腕 2 轮。"},
    {"id": 3, "code": "F03_half_fist", "title": "F03 [对照] 半握拳50%·翻腕", "duration_s": 25,
     "hint": "负样本必录！五指弯曲约50%（不捏合），锁死不动做正手→手背→正手翻腕 2 轮。"},
    {"id": 4, "code": "F04_full_fist", "title": "F04 [对照] 完整握拳(含拇指)·翻腕", "duration_s": 25,
     "hint": "负样本必录！五指自然握紧成拳、拇指轻压在食中指外侧，锁死做正手→手背→正手翻腕 2–3 轮。"},
    {"id": 5, "code": "F05_index_pinch", "title": "F05 食指捏合·多捏合点定格翻腕 ★", "duration_s": 45,
     "hint": "分3–4个捏合点位置（前伸/中间/回缩/上抬）：①正手摆好位置锁死→翻手背2秒→翻回正手；②按 H 换下个捏合位置再锁死翻腕！"},
    {"id": 6, "code": "F06_mid_pinch", "title": "F06 中指捏合·多捏合点定格翻腕 ★★", "duration_s": 50,
     "hint": "核心重点！分3–4个捏合点位置（前伸/中间/近掌回缩/上抬）：每换位置按一次 H，单次翻腕内手指绝对锁死不动！其余手指自然放松稳住即可。"},
    {"id": 7, "code": "F07_ring_pinch", "title": "F07 无名指捏合·多捏合点定格翻腕 ★★", "duration_s": 45,
     "hint": "核心重点！分2–3个捏合点位置（前伸/中间/回缩）：每换位置按一次 H，翻腕期间手指锁死不动（其余手指自然微弯稳住，别强行绷直抖动）。"},
    {"id": 8, "code": "F08_pinky_pinch", "title": "F08 小指捏合·多捏合点定格翻腕 ★★", "duration_s": 45,
     "hint": "核心重点！分2–3个捏合点位置（前伸/回缩）：每换位置按一次 H，翻腕期间锁死不动，翻回正手检查「翻回一致 <10mm」。"},
    {"id": 9, "code": "F09_tripod_pinch", "title": "F09 三指捏(拇+食+中)·多位置翻腕", "duration_s": 35,
     "hint": "分前伸位/回缩位2个定格点（中间按 H 切换），每个位置锁死做正手→手背→正手翻腕。"},
    {"id": 10, "code": "F10_index_curl_only", "title": "F10 [对照] 仅食指弯曲其余伸直·翻腕", "duration_s": 25,
     "hint": "防后排指误弯对照！仅食指弯曲、中/无名/小指伸直，锁死做正手→手背→正手翻腕 2 轮。"},
    {"id": 11, "code": "F11_index_abduct", "title": "F11 [对照] 五指张开+食指外展·翻腕", "duration_s": 25,
     "hint": "五指伸直且食指大幅向外撇开，锁死做正手→手背→正手翻腕 2 轮。"},
    {"id": 12, "code": "F12_thumb_deep_fold", "title": "F12 [对照] 拇指深内收贴掌·翻腕", "duration_s": 25,
     "hint": "其余四指微张，拇指尽量往掌心/小指根深折贴掌，锁死做正手→手背→正手翻腕 2 轮。"},
]

STAGE_MODES = {
    "clean": CLEAN_STAGE_DEFS,
    "pinch_sweep": PINCH_SWEEP_STAGE_DEFS,
    "paired_flip": PAIRED_FLIP_STAGE_DEFS,
    "eval": EVAL_STAGE_DEFS,
}

HOLD_PALM_THRESH = 0.55
HOLD_BACK_THRESH = -0.30

DEFAULT_GAP_MS = 50.0
DEFAULT_FREEZE_MM = 0.15
DEFAULT_SPIKE_MM = 25.0
CVIEW_GREEN_THRESH = 0.30
CVIEW_RED_THRESH = -0.30


def _quat_rotate_vec(q_xyzw: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate 3D vector(s) v by quaternion(s) q=[qx,qy,qz,qw] (works for 1D or batched 2D)."""
    q = np.asarray(q_xyzw, dtype=np.float64)
    v = np.asarray(v, dtype=np.float64)
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    q = q / np.maximum(norm, 1e-12)
    qv = q[..., :3]
    qw = q[..., 3:4]
    t = 2.0 * np.cross(qv, v)
    return v + qw * t + np.cross(qv, t)


def compute_palm_view_cos(
    raw_unity: np.ndarray,
    wrist_pose: np.ndarray,
    head_pose: np.ndarray,
    side: str = "right",
) -> tuple[float, float] | tuple[np.ndarray, np.ndarray]:
    """Compute c_view = n_palm_world · normalize(p_head - p_wrist) in [-1, 1] and angle in degrees.

    Supports single-frame ((21,3), (7,), (7,)) or batched ((N,21,3), (N,7), (N,7)).
    Empirically verified on Quest 3 raw Unity data:
    - Right hand wrist-local raw_unity: u_z = mid_mcp - wrist (~+Z), u_thumb = idx_mcp - pnk_mcp (~-X),
      n_palm_local = normalize(cross(u_z, u_thumb)) (~-Y, pointing out of palm).
    - Left hand mirrored in X: n_palm_local = normalize(cross(u_thumb, u_z)) (~-Y, out of palm).
    - +1.0 = palm dead-on facing headset (0 deg), 0.0 = edge-on (90 deg), -1.0 = back of hand facing headset (180 deg).
    """
    raw = np.asarray(raw_unity, dtype=np.float64)
    w = np.asarray(wrist_pose, dtype=np.float64)
    h = np.asarray(head_pose, dtype=np.float64)
    single = raw.ndim == 2
    if single:
        if (not np.isfinite(raw).all()) or (not np.isfinite(w).all()) or (not np.isfinite(h[:3]).all()):
            return float("nan"), float("nan")
        raw = raw[None, ...]
        w = w[None, ...]
        h = h[None, ...]

    valid = (
        np.isfinite(raw).all(axis=(-2, -1))
        & np.isfinite(w).all(axis=-1)
        & np.isfinite(h[:, :3]).all(axis=-1)
    )
    out_cos = np.full(raw.shape[0], np.nan, dtype=np.float64)
    out_deg = np.full(raw.shape[0], np.nan, dtype=np.float64)
    if np.any(valid):
        rv = raw[valid]
        wv = w[valid]
        hv = h[valid]
        uz = rv[:, 9] - rv[:, 0]
        uz = uz / np.maximum(np.linalg.norm(uz, axis=-1, keepdims=True), 1e-8)
        ut = rv[:, 5] - rv[:, 17]
        ut = ut / np.maximum(np.linalg.norm(ut, axis=-1, keepdims=True), 1e-8)
        n_loc = np.cross(uz, ut) if side == "right" else np.cross(ut, uz)
        n_loc = n_loc / np.maximum(np.linalg.norm(n_loc, axis=-1, keepdims=True), 1e-8)
        n_world = _quat_rotate_vec(wv[:, 3:7], n_loc)
        n_world = n_world / np.maximum(np.linalg.norm(n_world, axis=-1, keepdims=True), 1e-8)
        v_cam = hv[:, :3] - wv[:, :3]
        v_cam_norm = np.linalg.norm(v_cam, axis=-1, keepdims=True)
        v_cam = v_cam / np.maximum(v_cam_norm, 1e-8)
        c_val = np.clip(np.sum(n_world * v_cam, axis=-1), -1.0, 1.0)
        deg = np.degrees(np.arccos(c_val))
        out_cos[valid] = c_val
        out_deg[valid] = deg

    if single:
        return float(out_cos[0]), float(out_deg[0])
    return out_cos, out_deg


def _canonical_xhand_geort(raw_unity: np.ndarray, side: str) -> np.ndarray:
    """Convert raw Unity (21,3) landmarks to GeoRT canonical hand frame (1.0x unstretched)."""
    try:
        from xhand_retargeting.preprocess import preprocess_xhand_geort_landmarks
        return preprocess_xhand_geort_landmarks(raw_unity, side)
    except Exception:
        pts = np.asarray(raw_unity, dtype=np.float64).copy()
        pts[:, 0] *= -1.0
        pts = pts - pts[0:1, :]
        v_mid = pts[9] - pts[0]
        v_idx = pts[5] - pts[0]
        v_pnk = pts[17] - pts[0]
        z_axis = v_mid / max(float(np.linalg.norm(v_mid)), 1e-8)
        palm_vec = (v_idx - v_pnk) if side == "right" else (v_pnk - v_idx)
        x_axis = np.cross(palm_vec, z_axis)
        x_axis /= max(float(np.linalg.norm(x_axis)), 1e-8)
        y_axis = np.cross(z_axis, x_axis)
        y_axis /= max(float(np.linalg.norm(y_axis)), 1e-8)
        if side == "left":
            y_axis = -y_axis
            x_axis = np.cross(y_axis, z_axis)
        rot = np.stack([x_axis, y_axis, z_axis], axis=1)
        return pts @ rot


def analyze_recording(
    data: dict[str, Any],
    gap_ms: float = DEFAULT_GAP_MS,
    freeze_mm: float = DEFAULT_FREEZE_MM,
    spike_mm: float = DEFAULT_SPIKE_MM,
) -> dict[str, Any]:
    """Compute Stage 0 / Clean-Train occlusion, gap, freeze, spike, pinch, scale & c_view stats."""
    raw = np.asarray(data["raw_unity_landmarks"], dtype=np.float64)
    n = int(raw.shape[0])
    if n == 0:
        return {"frames": 0, "duration_s": 0.0}

    mono_ns = np.asarray(data["recv_mono_ns"], dtype=np.int64)
    dt_ms = np.zeros(n, dtype=np.float64)
    if n > 1:
        dt_ms[1:] = np.diff(mono_ns) * 1e-6

    step_mm = np.zeros(n, dtype=np.float64)
    if n > 1:
        disp = np.linalg.norm(np.diff(raw, axis=0), axis=-1) * 1000.0
        step_mm[1:] = np.max(disp, axis=-1)

    pinch_mm = np.linalg.norm(raw[:, 4, :] - raw[:, 8, :], axis=-1) * 1000.0
    palm_w_mm = np.linalg.norm(raw[:, 5, :] - raw[:, 17, :], axis=-1) * 1000.0
    mid_len_mm = np.linalg.norm(raw[:, 12, :] - raw[:, 0, :], axis=-1) * 1000.0

    seq = np.asarray(data.get("quest_sequence", np.full(n, -1)), dtype=np.int64)
    valid_seq = seq >= 0
    seq_skips = 0
    if np.count_nonzero(valid_seq) > 1:
        diffs = np.diff(seq[valid_seq])
        seq_skips = int(np.sum(np.maximum(0, diffs - 1)))

    duration_s = float((mono_ns[-1] - mono_ns[0]) * 1e-9) if n > 1 else 0.0
    fps = float((n - 1) / duration_s) if duration_s > 1e-6 else 0.0

    dt_valid = dt_ms[1:] if n > 1 else np.array([0.0])
    step_valid = step_mm[1:] if n > 1 else np.array([0.0])
    gaps = dt_valid > gap_ms
    freezes = step_valid < freeze_mm
    spikes = step_valid > spike_mm

    # Palm viewing angle c_view statistics (if recorded)
    c_view_stats: dict[str, Any] = {"available": False}
    cv = data.get("palm_view_cos")
    if cv is not None:
        cv_arr = np.asarray(cv, dtype=np.float64)
        vf = np.isfinite(cv_arr)
        if np.any(vf):
            cv_ok = cv_arr[vf]
            green = cv_ok >= CVIEW_GREEN_THRESH
            red = cv_ok <= CVIEW_RED_THRESH
            yellow = (~green) & (~red)
            c_view_stats = {
                "available": True,
                "valid_pct": round(100.0 * float(np.mean(vf)), 1),
                "median": round(float(np.median(cv_ok)), 3),
                "p10": round(float(np.percentile(cv_ok, 10)), 3),
                "p90": round(float(np.percentile(cv_ok, 90)), 3),
                "green_palm_pct": round(100.0 * float(np.mean(green)), 1),
                "yellow_side_pct": round(100.0 * float(np.mean(yellow)), 1),
                "red_back_pct": round(100.0 * float(np.mean(red)), 1),
            }
            # Compare jump spikes when palm-facing (green) vs back-facing (red)
            if n > 1:
                g_step = step_valid[vf[1:] & (cv_arr[1:] >= CVIEW_GREEN_THRESH)]
                r_step = step_valid[vf[1:] & (cv_arr[1:] <= CVIEW_RED_THRESH)]
                if g_step.size:
                    c_view_stats["green_spike_count"] = int(np.sum(g_step > spike_mm))
                    c_view_stats["green_step_p99_mm"] = round(float(np.percentile(g_step, 99)), 2)
                if r_step.size:
                    c_view_stats["red_spike_count"] = int(np.sum(r_step > spike_mm))
                    c_view_stats["red_step_p99_mm"] = round(float(np.percentile(r_step, 99)), 2)

    stage_ids = np.asarray(data.get("stage_ids", np.zeros(n, dtype=np.int32)), dtype=np.int32)
    stage_names = [str(s) for s in data.get("stage_names", [d["code"] for d in EVAL_STAGE_DEFS])]
    per_stage = []
    for sid in sorted(set(int(x) for x in stage_ids)):
        mask = stage_ids == sid
        cnt = int(np.count_nonzero(mask))
        if cnt < 2:
            continue
        inner = mask[1:] & mask[:-1]
        s_dt = dt_ms[1:][inner]
        s_step = step_mm[1:][inner]
        s_dur = float(np.sum(s_dt) / 1000.0) if s_dt.size else 0.0
        name = stage_names[sid] if 0 <= sid < len(stage_names) else f"stage_{sid}"
        row: dict[str, Any] = {
            "stage_id": sid,
            "stage": name,
            "frames": cnt,
            "duration_s": round(s_dur, 2),
            "fps": round(cnt / max(s_dur, 1e-6), 1),
            "dt_p50_ms": round(float(np.percentile(s_dt, 50)), 2) if s_dt.size else 0.0,
            "dt_max_ms": round(float(np.max(s_dt)), 2) if s_dt.size else 0.0,
            "gap_count": int(np.sum(s_dt > gap_ms)),
            "freeze_ratio_pct": round(100.0 * float(np.mean(s_step < freeze_mm)), 2) if s_step.size else 0.0,
            "spike_count": int(np.sum(s_step > spike_mm)),
            "max_step_mm": round(float(np.max(s_step)), 2) if s_step.size else 0.0,
            "pinch_min_mm": round(float(np.min(pinch_mm[mask])), 1),
            "pinch_max_mm": round(float(np.max(pinch_mm[mask])), 1),
        }
        if cv is not None:
            scv = np.asarray(cv, dtype=np.float64)[mask]
            svf = np.isfinite(scv)
            if np.any(svf):
                row["c_view_med"] = round(float(np.median(scv[svf])), 2)
                row["green_pct"] = round(100.0 * float(np.mean(scv[svf] >= CVIEW_GREEN_THRESH)), 1)
        per_stage.append(row)

    paired_holds: dict[str, Any] = {"available": False}
    if "hold_ids" in data and cv is not None and "geort_canonical_landmarks" in data:
        hids = np.asarray(data["hold_ids"], dtype=np.int32)
        cv_arr = np.asarray(cv, dtype=np.float64)
        k_can = np.asarray(data["geort_canonical_landmarks"], dtype=np.float64)
        valid_holds = 0
        hold_details = []
        for hid in sorted(set(int(x) for x in hids)):
            hm = hids == hid
            sid_h = int(np.bincount(stage_ids[hm]).argmax()) if np.any(hm) else 0
            sname_h = stage_names[sid_h] if 0 <= sid_h < len(stage_names) else f"stage_{sid_h}"
            if sname_h.startswith("F0_") or sname_h.endswith("warmup"):
                continue
            p_idx = np.where(hm & np.isfinite(cv_arr) & (cv_arr >= HOLD_PALM_THRESH))[0]
            b_idx = np.where(hm & np.isfinite(cv_arr) & (cv_arr <= HOLD_BACK_THRESH))[0]
            drift_mm = None
            if p_idx.size >= 20 and b_idx.size >= 15:
                first_b = int(b_idx[0])
                last_b = int(b_idx[-1])
                p_before = p_idx[p_idx < first_b]
                p_after = p_idx[p_idx > last_b]
                if p_before.size >= 8 and p_after.size >= 8:
                    ref_a = np.median(k_can[p_before][:, [4, 8, 12, 16, 20]], axis=0)
                    ref_b = np.median(k_can[p_after][:, [4, 8, 12, 16, 20]], axis=0)
                    drift_mm = round(float(np.max(np.linalg.norm(ref_a - ref_b, axis=-1)) * 1000.0), 1)
            ok = bool(p_idx.size >= 25 and b_idx.size >= 40 and (drift_mm is None or drift_mm <= 12.0))
            if ok:
                valid_holds += 1
            hold_details.append({
                "hold_id": hid,
                "stage": sname_h,
                "palm_frames": int(p_idx.size),
                "back_frames": int(b_idx.size),
                "return_drift_mm": drift_mm,
                "valid": ok,
            })
        if hold_details:
            paired_holds = {
                "available": True,
                "total_holds": len(hold_details),
                "valid_holds": valid_holds,
                "holds": hold_details,
            }

    return {
        "frames": n,
        "duration_s": round(duration_s, 2),
        "avg_fps": round(fps, 1),
        "dt_p50_ms": round(float(np.percentile(dt_valid, 50)), 2),
        "dt_p95_ms": round(float(np.percentile(dt_valid, 95)), 2),
        "dt_p99_ms": round(float(np.percentile(dt_valid, 99)), 2),
        "dt_max_ms": round(float(np.max(dt_valid)), 2),
        "gap_count": int(np.sum(gaps)),
        "freeze_count": int(np.sum(freezes)),
        "freeze_ratio_pct": round(100.0 * float(np.mean(freezes)), 2),
        "spike_count": int(np.sum(spikes)),
        "max_step_mm": round(float(np.max(step_valid)), 2),
        "seq_skips": seq_skips,
        "palm_width_mean_mm": round(float(np.mean(palm_w_mm)), 1),
        "palm_width_std_mm": round(float(np.std(palm_w_mm)), 2),
        "mid_finger_reach_max_mm": round(float(np.max(mid_len_mm)), 1),
        "pinch_min_mm": round(float(np.min(pinch_mm)), 1),
        "pinch_max_mm": round(float(np.max(pinch_mm)), 1),
        "event_markers_count": int(len(data.get("event_markers", []))),
        "palm_view": c_view_stats,
        "paired_holds": paired_holds,
        "per_stage": per_stage,
    }


def compare_backends_offline(npz_path: Path, side: str = "right") -> dict[str, Any]:
    """Replay recorded Quest 3 landmarks through MORLA DexPilot and GeoRT for apples-to-apples comparison."""
    from morla_core.composition import compile_system
    from morla_xhand_hand.retargeting import XHandRetargetController

    loaded = np.load(npz_path, allow_pickle=False)
    raw = np.asarray(loaded["raw_unity_landmarks"], dtype=np.float64)
    mono_ns = np.asarray(loaded["recv_mono_ns"], dtype=np.int64)
    n = raw.shape[0]
    if n < 3:
        return {"error": "Need at least 3 frames"}

    dt_s = np.maximum(np.diff(mono_ns) * 1e-9, 1e-3)
    results = {}
    for backend in ("dexpilot", "geort"):
        inst = compile_system({
            "assembly_version": 1,
            "assembly_id": f"bench_{backend}",
            "revision": 1,
            "instances": {
                "hand": {
                    "plugin": "morla.xhand.hand",
                    "parameters": {
                        "side": side,
                        "retarget_backend": backend,
                        "geort_device": "cpu",
                        "index_bend_sign": -1.0 if side == "right" else 1.0,
                        "enable_thumb_fix": backend == "dexpilot",
                    },
                }
            },
        })["instances"][0]
        ctrl = XHandRetargetController(inst)
        for w in range(min(5, n)):
            ctrl(raw[w], [0.0] * 12, 0.012, {})
        ctrl.reset()

        limits = np.array([[j["lower"], j["upper"]] for j in inst["joints"]], dtype=np.float64)
        qs = np.zeros((n, 12), dtype=np.float64)
        times_ms = np.zeros(n, dtype=np.float64)
        prev = [0.0] * 12
        for i in range(n):
            t0 = time.perf_counter()
            out = ctrl(raw[i], prev, float(dt_s[min(i, n - 2)]), {})
            times_ms[i] = (time.perf_counter() - t0) * 1000.0
            qs[i] = np.asarray(out, dtype=np.float64)
            prev = list(out)
        dq = np.diff(qs, axis=0) / dt_s[:, None]
        ddq = np.diff(dq, axis=0) / np.maximum(dt_s[1:, None], 1e-3)
        at_limit = np.any((qs <= limits[:, 0] + 1e-3) | (qs >= limits[:, 1] - 1e-3), axis=1)
        results[backend] = {
            "latency_mean_ms": round(float(np.mean(times_ms)), 3),
            "latency_p99_ms": round(float(np.percentile(times_ms, 99)), 3),
            "latency_max_ms": round(float(np.max(times_ms)), 3),
            "hz_equivalent": round(1000.0 / max(float(np.mean(times_ms)), 1e-6), 1),
            "max_step_rad": round(float(np.max(np.abs(np.diff(qs, axis=0)))), 4),
            "vel_rms_rad_s": round(float(np.sqrt(np.mean(dq ** 2))), 3),
            "acc_rms_rad_s2": round(float(np.sqrt(np.mean(ddq ** 2))), 2),
            "limit_saturation_pct": round(100.0 * float(np.mean(at_limit)), 2),
        }
    return results


class Stage0RecorderCore:
    """Thread-safe recorder core. ROS callbacks do O(1) append + atomic snapshot update."""

    def __init__(self, side: str, output_dir: Path, default_mode: str = "clean") -> None:
        self.side = side
        self.output_dir = output_dir
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self._rec_lock = threading.Lock()
        self._recording = False
        self._mode = default_mode if default_mode in STAGE_MODES else "clean"
        self._stage_id = 0
        self._hold_id = 0
        self._rec_start_mono_ns = 0
        self._buf_raw: list[np.ndarray] = []
        self._buf_wrist: list[np.ndarray] = []
        self._buf_head: list[np.ndarray] = []
        self._buf_mono: list[int] = []
        self._buf_wall: list[int] = []
        self._buf_sent: list[int] = []
        self._buf_seq: list[int] = []
        self._buf_stage: list[int] = []
        self._buf_hold: list[int] = []
        self._buf_markers: list[int] = []
        self._buf_source = ""
        self._rec_green_frames = 0
        self._rec_cview_frames = 0
        self._hold_palm_frames = 0
        self._hold_side_frames = 0
        self._hold_back_frames = 0
        self._hold_anchor_samples: list[np.ndarray] = []
        self._hold_anchor_tips: np.ndarray | None = None
        self._hold_return_drift_mm: float | None = None

        # Atomic head pose cache (updated by /quest3/head_pose callback)
        self._latest_head_pose: np.ndarray | None = None
        self._latest_head_mono_ns: int = 0
        self._latest_head_frame_id: str = ""

        # Deduplication & rolling stats (solely mutated by hand ingest callback)
        self._last_teleop_lm_seq: int = -1
        self._last_teleop_epoch: str = ""
        self._last_teleop_mono_ns: int = 0
        self._last_frame_mono_ns: int = 0
        self._last_raw: np.ndarray | None = None
        self._fps_ring: list[int] = []
        self._live_gaps = 0
        self._live_freezes = 0
        self._live_spikes = 0
        self._total_rx = 0

        self.latest_ui: dict[str, Any] = {
            "connected": False,
            "source": "waiting",
            "side": side,
            "raw_unity": None,
            "wrist_pose": None,
            "head_pose": None,
            "head_connected": False,
            "fps": 0.0,
            "dt_ms": 0.0,
            "step_mm": 0.0,
            "pinch_mm": 0.0,
            "palm_w_mm": 0.0,
            "alert": "WAITING",
            "gaps": 0,
            "freezes": 0,
            "spikes": 0,
            "rx_total": 0,
            "last_rx_mono_ns": 0,
        }
        self.last_saved: dict[str, Any] | None = None

    def on_head_pose_msg(self, msg: Any) -> None:
        """Read-only /quest3/head_pose callback: O(1) atomic cache update."""
        p = msg.pose.position
        q = msg.pose.orientation
        arr = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w], dtype=np.float64)
        if not np.isfinite(arr).all():
            return
        self._latest_head_pose = arr
        self._latest_head_mono_ns = time.monotonic_ns()
        self._latest_head_frame_id = str(getattr(msg.header, "frame_id", ""))

    def ingest_raw_landmarks(
        self,
        raw_unity: np.ndarray,
        *,
        source: str,
        recv_mono_ns: int,
        recv_wall_ns: int,
        quest_sent_ns: int = -1,
        quest_seq: int = -1,
        wrist_pose: np.ndarray | None = None,
    ) -> None:
        """Hot path called directly by ROS 2 subscription callback. Keep ultra-lightweight!"""
        self._total_rx += 1
        dt_ms = (recv_mono_ns - self._last_frame_mono_ns) * 1e-6 if self._last_frame_mono_ns else 0.0
        self._last_frame_mono_ns = recv_mono_ns

        step_mm = 0.0
        if self._last_raw is not None:
            step_mm = float(np.max(np.linalg.norm(raw_unity - self._last_raw, axis=-1))) * 1000.0
        self._last_raw = raw_unity

        if dt_ms > DEFAULT_GAP_MS:
            self._live_gaps += 1
        if self._total_rx > 1 and step_mm < DEFAULT_FREEZE_MM:
            self._live_freezes += 1
        if step_mm > DEFAULT_SPIKE_MM:
            self._live_spikes += 1

        self._fps_ring.append(recv_mono_ns)
        if len(self._fps_ring) > 30:
            self._fps_ring.pop(0)
        fps = 0.0
        if len(self._fps_ring) >= 2:
            span = (self._fps_ring[-1] - self._fps_ring[0]) * 1e-9
            if span > 1e-6:
                fps = (len(self._fps_ring) - 1) / span

        # Snapshot current head_pose (fresh if < 1.0s)
        head_snap = self._latest_head_pose
        head_fresh = (
            head_snap is not None
            and (recv_mono_ns - self._latest_head_mono_ns) < 1_000_000_000
        )
        head_to_store = head_snap if head_fresh else np.full(7, np.nan, dtype=np.float64)
        wrist_to_store = (
            wrist_pose if wrist_pose is not None else np.full(7, np.nan, dtype=np.float64)
        )

        # Fast append when recording (O(1), no canonical transform or disk IO!)
        if self._recording:
            with self._rec_lock:
                if self._recording:
                    self._buf_raw.append(raw_unity)
                    self._buf_wrist.append(wrist_to_store)
                    self._buf_head.append(head_to_store)
                    self._buf_mono.append(recv_mono_ns)
                    self._buf_wall.append(recv_wall_ns)
                    self._buf_sent.append(quest_sent_ns)
                    self._buf_seq.append(quest_seq)
                    self._buf_stage.append(self._stage_id)
                    self._buf_hold.append(self._hold_id)
                    if not self._buf_source:
                        self._buf_source = source
                    # Ultra-fast (~5 us) green-frame & per-hold coverage tally when wrist & head are live
                    if head_fresh and wrist_pose is not None:
                        c_val, _ = compute_palm_view_cos(raw_unity, wrist_pose, head_snap, self.side)
                        if math.isfinite(c_val):
                            self._rec_cview_frames += 1
                            if c_val >= CVIEW_GREEN_THRESH:
                                self._rec_green_frames += 1
                            if c_val >= HOLD_PALM_THRESH:
                                self._hold_palm_frames += 1
                                if len(self._hold_anchor_samples) < 25:
                                    # Store wrist-relative fingertip offsets (translation-free)
                                    self._hold_anchor_samples.append(raw_unity[[4, 8, 12, 16, 20]] - raw_unity[0:1])
                                    if len(self._hold_anchor_samples) == 25:
                                        self._hold_anchor_tips = np.median(np.stack(self._hold_anchor_samples, axis=0), axis=0)
                                elif self._hold_back_frames >= 20 and self._hold_anchor_tips is not None:
                                    cur_tips = raw_unity[[4, 8, 12, 16, 20]] - raw_unity[0:1]
                                    self._hold_return_drift_mm = round(
                                        float(np.max(np.linalg.norm(cur_tips - self._hold_anchor_tips, axis=-1)) * 1000.0),
                                        1,
                                    )
                            elif c_val <= HOLD_BACK_THRESH:
                                self._hold_back_frames += 1
                            else:
                                self._hold_side_frames += 1

        pinch_mm = float(np.linalg.norm(raw_unity[4] - raw_unity[8])) * 1000.0
        palm_w_mm = float(np.linalg.norm(raw_unity[5] - raw_unity[17])) * 1000.0
        alert = "OK"
        if dt_ms > DEFAULT_GAP_MS:
            alert = f"GAP {dt_ms:.0f}ms"
        elif step_mm > DEFAULT_SPIKE_MM:
            alert = f"SPIKE {step_mm:.1f}mm"
        elif self._total_rx > 1 and step_mm < DEFAULT_FREEZE_MM:
            alert = "FREEZE"

        self.latest_ui = {
            "connected": True,
            "source": source,
            "side": self.side,
            "raw_unity": raw_unity,
            "wrist_pose": wrist_pose,
            "head_pose": head_snap if head_fresh else None,
            "head_connected": head_fresh,
            "fps": round(fps, 1),
            "dt_ms": round(dt_ms, 2),
            "step_mm": round(step_mm, 2),
            "pinch_mm": round(pinch_mm, 1),
            "palm_w_mm": round(palm_w_mm, 1),
            "alert": alert,
            "gaps": self._live_gaps,
            "freezes": self._live_freezes,
            "spikes": self._live_spikes,
            "rx_total": self._total_rx,
            "last_rx_mono_ns": recv_mono_ns,
        }

    def on_teleop_event_json(self, payload_str: str) -> None:
        recv_mono_ns = time.monotonic_ns()
        recv_wall_ns = time.time_ns()
        try:
            row = json.loads(payload_str)
        except Exception:
            return
        fields = row.get("fields")
        if not isinstance(fields, dict) or "landmarks" not in fields:
            return
        lm_obj = fields["landmarks"]
        seq = int(lm_obj.get("sequence", -1))
        epoch = str(row.get("epoch", ""))
        if epoch == self._last_teleop_epoch and seq >= 0 and seq == self._last_teleop_lm_seq:
            return
        self._last_teleop_epoch = epoch
        self._last_teleop_lm_seq = seq
        self._last_teleop_mono_ns = recv_mono_ns

        pts = np.asarray(lm_obj["values"], dtype=np.float64)
        if pts.shape != (21, 3) or not np.isfinite(pts).all():
            return
        wrist = None
        pose_obj = fields.get("pose")
        if isinstance(pose_obj, dict) and "values" in pose_obj:
            w = np.asarray(pose_obj["values"], dtype=np.float64)
            if w.shape == (7,) and np.isfinite(w).all():
                wrist = w
        self.ingest_raw_landmarks(
            pts,
            source=f"/quest3/{self.side}_teleop_events (raw pre-EMA)",
            recv_mono_ns=recv_mono_ns,
            recv_wall_ns=recv_wall_ns,
            quest_sent_ns=int(lm_obj.get("sent_ns", -1)),
            quest_seq=seq,
            wrist_pose=wrist,
        )

    def on_pose_array(self, msg: Any) -> None:
        recv_mono_ns = time.monotonic_ns()
        if self._last_teleop_mono_ns and (recv_mono_ns - self._last_teleop_mono_ns) < 500_000_000:
            return
        recv_wall_ns = time.time_ns()
        if len(msg.poses) != 21:
            return
        pts = np.array(
            [[p.position.x, p.position.y, p.position.z] for p in msg.poses],
            dtype=np.float64,
        )
        if not np.isfinite(pts).all():
            return
        sent_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        self.ingest_raw_landmarks(
            pts,
            source=f"/hand_landmarks/{self.side} (PoseArray fallback)",
            recv_mono_ns=recv_mono_ns,
            recv_wall_ns=recv_wall_ns,
            quest_sent_ns=sent_ns,
            quest_seq=-1,
        )

    @property
    def active_stages(self) -> list[dict[str, Any]]:
        return STAGE_MODES[self._mode]

    def set_mode(self, mode: str) -> dict[str, Any]:
        if mode not in STAGE_MODES:
            return {"ok": False, "reason": f"unknown mode {mode!r}"}
        with self._rec_lock:
            if self._recording:
                return {"ok": False, "reason": "stop recording before switching mode"}
            self._mode = mode
            self._stage_id = 0
        return {"ok": True, "mode": self._mode, "stage_id": self._stage_id}

    def _reset_hold_counters_locked(self) -> None:
        self._hold_palm_frames = 0
        self._hold_side_frames = 0
        self._hold_back_frames = 0
        self._hold_anchor_samples = []
        self._hold_anchor_tips = None
        self._hold_return_drift_mm = None

    def new_hold(self) -> dict[str, Any]:
        """Start a new discrete constant-pose hold anchor (e.g. after shifting pinch position)."""
        with self._rec_lock:
            self._hold_id += 1
            self._reset_hold_counters_locked()
            return {"ok": True, "hold_id": self._hold_id, "stage_id": self._stage_id}

    def set_stage(self, stage_id: int) -> dict[str, Any]:
        stages = self.active_stages
        stage_id = max(0, min(len(stages) - 1, int(stage_id)))
        with self._rec_lock:
            changed = stage_id != self._stage_id
            self._stage_id = stage_id
            if changed:
                self._hold_id += 1
                self._reset_hold_counters_locked()
        return {"stage_id": self._stage_id, "hold_id": self._hold_id, "stage": stages[self._stage_id]}

    def add_marker(self) -> dict[str, Any]:
        with self._rec_lock:
            if not self._recording:
                return {"ok": False, "reason": "not recording"}
            idx = max(0, len(self._buf_raw) - 1)
            self._buf_markers.append(idx)
            return {"ok": True, "marker_frame": idx, "markers_count": len(self._buf_markers)}

    def start_recording(self, stage_id: int | None = None) -> dict[str, Any]:
        with self._rec_lock:
            if self._recording:
                return {"ok": False, "reason": "already recording"}
            if stage_id is not None:
                stages = self.active_stages
                self._stage_id = max(0, min(len(stages) - 1, int(stage_id)))
            self._buf_raw = []
            self._buf_wrist = []
            self._buf_head = []
            self._buf_mono = []
            self._buf_wall = []
            self._buf_sent = []
            self._buf_seq = []
            self._buf_stage = []
            self._buf_hold = []
            self._buf_markers = []
            self._buf_source = ""
            self._hold_id = 0
            self._reset_hold_counters_locked()
            self._rec_green_frames = 0
            self._rec_cview_frames = 0
            self._rec_start_mono_ns = time.monotonic_ns()
            self._live_gaps = 0
            self._live_freezes = 0
            self._live_spikes = 0
            self._recording = True
        return {"ok": True, "recording": True, "mode": self._mode, "stage_id": self._stage_id}

    def stop_and_save(self, tag: str = "") -> dict[str, Any]:
        with self._rec_lock:
            if not self._recording:
                return {"ok": False, "reason": "not recording"}
            self._recording = False
            mode = self._mode
            stages = list(self.active_stages)
            raw_list = self._buf_raw
            wrist_list = self._buf_wrist
            head_list = self._buf_head
            mono_list = self._buf_mono
            wall_list = self._buf_wall
            sent_list = self._buf_sent
            seq_list = self._buf_seq
            stage_list = self._buf_stage
            hold_list = self._buf_hold
            markers = list(self._buf_markers)
            source = self._buf_source or "unknown"
            self._buf_raw = []
            self._buf_wrist = []
            self._buf_head = []
            self._buf_mono = []
            self._buf_wall = []
            self._buf_sent = []
            self._buf_seq = []
            self._buf_stage = []
            self._buf_hold = []
            self._buf_markers = []

        if not raw_list:
            return {"ok": False, "reason": "no frames captured"}

        raw_arr = np.stack(raw_list, axis=0)
        wrist_arr = np.stack(wrist_list, axis=0)
        head_arr = np.stack(head_list, axis=0)
        mono_arr = np.asarray(mono_list, dtype=np.int64)
        wall_arr = np.asarray(wall_list, dtype=np.int64)
        sent_arr = np.asarray(sent_list, dtype=np.int64)
        seq_arr = np.asarray(seq_list, dtype=np.int64)
        stage_arr = np.asarray(stage_list, dtype=np.int32)
        hold_arr = np.asarray(hold_list, dtype=np.int32)
        dt_ms = np.zeros(raw_arr.shape[0], dtype=np.float64)
        if raw_arr.shape[0] > 1:
            dt_ms[1:] = np.diff(mono_arr) * 1e-6

        # Offline post-stop calculations
        canon_arr = np.stack([_canonical_xhand_geort(f, self.side) for f in raw_arr], axis=0)
        c_view_arr, view_deg_arr = compute_palm_view_cos(raw_arr, wrist_arr, head_arr, self.side)
        stage_names = np.asarray([d["code"] for d in stages])

        data_dict = {
            "raw_unity_landmarks": raw_arr,
            "geort_canonical_landmarks": canon_arr,
            "wrist_pose": wrist_arr,
            "head_pose": head_arr,
            "palm_view_cos": c_view_arr,
            "palm_view_deg": view_deg_arr,
            "recv_mono_ns": mono_arr,
            "recv_wall_ns": wall_arr,
            "quest_sent_ns": sent_arr,
            "quest_sequence": seq_arr,
            "dt_ms": dt_ms,
            "stage_ids": stage_arr,
            "hold_ids": hold_arr,
            "stage_names": stage_names,
            "event_markers": np.asarray(markers, dtype=np.int64),
            "source_topic": np.asarray(source),
            "record_mode": np.asarray(mode),
            "side": np.asarray(self.side),
        }
        summary = analyze_recording(data_dict)

        unique_stages = sorted(set(int(x) for x in stage_arr))
        if tag:
            slug = "".join(c if c.isalnum() or c in "_-" else "_" for c in tag)[:40]
        elif len(unique_stages) == 1:
            slug = stages[unique_stages[0]]["code"]
        else:
            slug = f"{mode}_{len(unique_stages)}stages"
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_path = self.output_dir / f"quest3_{self.side}_{ts}_{slug}.npz"
        meta = {
            "created_at": datetime.now().isoformat(),
            "side": self.side,
            "mode": mode,
            "source_topic": source,
            "summary": summary,
        }
        data_dict["meta_json"] = np.asarray(json.dumps(meta, ensure_ascii=False))
        np.savez_compressed(out_path, **data_dict)

        res = {
            "ok": True,
            "path": str(out_path),
            "filename": out_path.name,
            "summary": summary,
        }
        self.last_saved = res
        print(f"\n[SAVED] {out_path}")
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return res

    def get_live_payload(self) -> dict[str, Any]:
        """Called by Web UI thread (~20 Hz). Computes display canonical coords & c_view."""
        snap = self.latest_ui
        now_mono = time.monotonic_ns()
        stale = (not snap["connected"]) or ((now_mono - snap["last_rx_mono_ns"]) > 500_000_000)

        pts_canon = None
        c_view: float | None = None
        view_deg: float | None = None
        view_zone = "unknown"
        view_label = "等待 /quest3/head_pose"

        raw_u = snap.get("raw_unity")
        if raw_u is not None:
            pts_canon = np.round(_canonical_xhand_geort(raw_u, self.side), 5).tolist()
            w_p = snap.get("wrist_pose")
            h_p = snap.get("head_pose")
            if w_p is not None and h_p is not None:
                cv, dg = compute_palm_view_cos(raw_u, w_p, h_p, self.side)
                if math.isfinite(cv):
                    c_view = round(cv, 3)
                    view_deg = round(dg, 1)
                    if cv >= CVIEW_GREEN_THRESH:
                        view_zone = "green"
                        view_label = "掌心正对 · 高可信（适合纯净训练）"
                    elif cv <= CVIEW_RED_THRESH:
                        view_zone = "red"
                        view_label = "手背朝向头显 · 物理自遮挡"
                    else:
                        view_zone = "yellow"
                        view_label = "侧掌视角 · 请微转掌心朝向头显"
            elif w_p is not None:
                view_label = "缺少 /quest3/head_pose（请确认头显发送头部数据）"

        rec_frames = len(self._buf_raw) if self._recording else 0
        rec_dur = (now_mono - self._rec_start_mono_ns) * 1e-9 if self._recording else 0.0
        rec_green_pct = (
            round(100.0 * self._rec_green_frames / self._rec_cview_frames, 1)
            if self._recording and self._rec_cview_frames > 0
            else None
        )
        return {
            "connected": bool(snap["connected"] and not stale),
            "stale": stale,
            "head_connected": bool(snap.get("head_connected", False) and not stale),
            "source": snap["source"],
            "side": self.side,
            "mode": self._mode,
            "recording": self._recording,
            "rec_frames": rec_frames,
            "rec_duration_s": round(rec_dur, 1),
            "rec_green_pct": rec_green_pct,
            "markers_count": len(self._buf_markers) if self._recording else 0,
            "stage_id": self._stage_id,
            "hold_id": self._hold_id,
            "hold_stats": {
                "hold_id": self._hold_id,
                "palm_frames": self._hold_palm_frames,
                "side_frames": self._hold_side_frames,
                "back_frames": self._hold_back_frames,
                "anchor_ready": self._hold_anchor_tips is not None,
                "return_drift_mm": self._hold_return_drift_mm,
            },
            "stages": self.active_stages,
            "fps": 0.0 if stale else snap["fps"],
            "dt_ms": snap["dt_ms"],
            "step_mm": snap["step_mm"],
            "pinch_mm": snap["pinch_mm"],
            "palm_w_mm": snap["palm_w_mm"],
            "c_view": c_view,
            "view_deg": view_deg,
            "view_zone": "unknown" if stale else view_zone,
            "view_label": "等待 Quest 3 数据流…" if stale else view_label,
            "alert": "STALE / NO STREAM" if stale else snap["alert"],
            "gaps": snap["gaps"],
            "freezes": snap["freezes"],
            "spikes": snap["spikes"],
            "rx_total": snap["rx_total"],
            "points": pts_canon,
            "last_saved": self.last_saved,
        }


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width,initial-scale=1" />
<title>MORLA Quest 3 · 掌面视角绿灯与高质量手部录制</title>
<style>
  :root { --bg:#0b1020; --card:#131b31; --line:#233154; --text:#e8eefc; --muted:#8fa3c7;
          --accent:#38bdf8; --ok:#22c55e; --warn:#f59e0b; --err:#ef4444; }
  * { box-sizing:border-box; }
  body { margin:0; font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;
         background:var(--bg); color:var(--text); display:flex; flex-direction:column; height:100vh; }
  header { display:flex; align-items:center; justify-content:space-between; padding:10px 18px;
           border-bottom:1px solid var(--line); background:#0f162a; gap:10px; flex-wrap:wrap; }
  header h1 { font-size:16px; margin:0; font-weight:600; }
  .pill { padding:4px 10px; border-radius:999px; font-size:12px; font-weight:600; background:#1e293b; }
  .pill.ok { background:#14532d; color:#86efac; }
  .pill.warn { background:#78350f; color:#fde68a; }
  .pill.err { background:#7f1d1d; color:#fecaca; }
  .pill.rec { background:#991b1b; color:#fff; animation:pulse 1s infinite; }
  @keyframes pulse { 0%,100%{opacity:1} 50%{opacity:.55} }

  /* Big Passthrough-readable Palm View Traffic Light Banner */
  .view-banner { display:flex; align-items:center; justify-content:space-between; padding:10px 18px;
                 border-bottom:2px solid var(--line); transition:background .15s,border-color .15s;
                 background:#131b31; gap:16px; }
  .view-banner.green  { background:linear-gradient(90deg, rgba(20,83,45,.92), rgba(15,23,42,.95)); border-bottom-color:#22c55e; }
  .view-banner.yellow { background:linear-gradient(90deg, rgba(120,53,15,.92), rgba(15,23,42,.95)); border-bottom-color:#f59e0b; }
  .view-banner.red    { background:linear-gradient(90deg, rgba(127,29,29,.95), rgba(15,23,42,.95)); border-bottom-color:#ef4444; }
  .lamp-wrap { display:flex; align-items:center; gap:12px; }
  .lamp { width:22px; height:22px; border-radius:50%; background:#475569; box-shadow:0 0 0 3px rgba(255,255,255,.1); }
  .view-banner.green  .lamp { background:#22c55e; box-shadow:0 0 18px #22c55e; }
  .view-banner.yellow .lamp { background:#f59e0b; box-shadow:0 0 16px #f59e0b; }
  .view-banner.red    .lamp { background:#ef4444; box-shadow:0 0 18px #ef4444; }
  .view-title { font-size:17px; font-weight:700; letter-spacing:.2px; }
  .view-sub { font-size:12px; color:#cbd5e1; margin-top:2px; font-variant-numeric:tabular-nums; }
  .gauge-box { min-width:260px; max-width:340px; flex:0 0 300px; }
  .gauge-track { position:relative; height:12px; border-radius:999px;
                 background:linear-gradient(90deg,#ef4444 0%,#ef4444 35%,#f59e0b 35%,#f59e0b 65%,#22c55e 65%,#22c55e 100%);
                 border:1px solid rgba(255,255,255,.25); }
  .gauge-thumb { position:absolute; top:-4px; width:6px; height:20px; border-radius:3px; background:#fff;
                 box-shadow:0 0 8px rgba(0,0,0,.9); transform:translateX(-50%); left:50%; }
  .gauge-labels { display:flex; justify-content:space-between; font-size:11px; color:#cbd5e1; margin-top:4px; }

  main { flex:1; display:grid; grid-template-columns:1.25fr 1fr; gap:12px; padding:12px; min-height:0; }
  .panel { background:var(--card); border:1px solid var(--line); border-radius:10px;
           display:flex; flex-direction:column; min-height:0; overflow:hidden; }
  .panel-hd { padding:9px 14px; border-bottom:1px solid var(--line); display:flex;
              justify-content:space-between; align-items:center; font-size:13px; color:var(--muted); gap:8px; }
  #canvasWrap { flex:1; position:relative; min-height:330px; }
  canvas { width:100%; height:100%; display:block; cursor:grab; }
  canvas:active { cursor:grabbing; }
  .overlay-hint { position:absolute; left:12px; bottom:10px; font-size:12px; color:var(--muted);
                  background:rgba(11,16,32,.78); padding:6px 10px; border-radius:6px; pointer-events:none; }
  .metrics { display:grid; grid-template-columns:repeat(4,1fr); gap:8px; padding:10px 12px;
             border-top:1px solid var(--line); background:#0f162a; }
  .m { background:#16203a; border-radius:8px; padding:7px 10px; }
  .m .k { font-size:11px; color:var(--muted); }
  .m .v { font-size:17px; font-weight:700; margin-top:2px; font-variant-numeric:tabular-nums; }
  .right { display:flex; flex-direction:column; gap:10px; padding:12px; overflow:auto; }
  .mode-tabs { display:grid; grid-template-columns:1fr 1fr; gap:6px; }
  .mode-btn { padding:8px 10px; border-radius:8px; border:1px solid var(--line); background:#0f162a;
              color:var(--muted); font-size:12px; font-weight:600; cursor:pointer; }
  .mode-btn.active { border-color:var(--accent); background:#172554; color:#fff; }
  .prompt-box { background:#182442; border:1px solid #2c4375; border-radius:10px; padding:12px 14px; }
  .prompt-title { font-size:16px; font-weight:700; color:#7dd3fc; display:flex; justify-content:space-between; }
  .prompt-text { margin-top:6px; font-size:14px; line-height:1.55; color:#f1f5f9; }
  .controls { display:flex; gap:8px; flex-wrap:wrap; }
  button { border:none; border-radius:8px; padding:10px 14px; font-size:13px; font-weight:600;
           cursor:pointer; color:#fff; background:#2563eb; transition:filter .12s; }
  button:hover { filter:brightness(1.12); }
  button.rec { background:#dc2626; }
  button.stop { background:#059669; }
  button.sec { background:#334155; }
  .stages { display:grid; grid-template-columns:1fr; gap:5px; }
  .st { padding:7px 10px; border-radius:8px; border:1px solid var(--line); background:#0f162a;
        cursor:pointer; display:flex; justify-content:space-between; align-items:center; font-size:13px; }
  .st.active { border-color:var(--accent); background:#172554; }
  .st .sub { font-size:11px; color:var(--muted); }
  .report { background:#0f162a; border:1px solid var(--line); border-radius:8px; padding:10px 12px;
            font-size:12px; line-height:1.5; white-space:pre-wrap; font-family:ui-monospace,monospace; }
  .legend { display:flex; gap:10px; font-size:11px; flex-wrap:wrap; }
  .dot { display:inline-block; width:8px; height:8px; border-radius:50%; margin-right:4px; }
</style>
</head>
<body>
<header>
  <h1>MORLA Quest 3 · 掌面视角监测 &amp; 原始关键点录制</h1>
  <div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap">
    <span id="sourceBadge" class="pill">等待手部流…</span>
    <span id="headBadge" class="pill warn">head_pose 等待</span>
    <span id="alertBadge" class="pill warn">WAITING</span>
    <span id="recBadge" class="pill" style="display:none">REC 0.0s</span>
  </div>
</header>

<div id="viewBanner" class="view-banner">
  <div class="lamp-wrap">
    <div class="lamp"></div>
    <div>
      <div class="view-title" id="viewLabel">等待 Quest 3 手部与头显位姿…</div>
      <div class="view-sub" id="viewSub">c_view = -- | 掌面夹角 = --° | 绿灯阈值 c_view ≥ +0.30（≤ 72°）</div>
    </div>
  </div>
  <div class="gauge-box">
    <div class="gauge-track"><div id="gaugeThumb" class="gauge-thumb"></div></div>
    <div class="gauge-labels"><span>-1.0 手背遮挡</span><span>0 侧掌</span><span>+1.0 掌心正对</span></div>
  </div>
</div>

<main>
  <section class="panel">
    <div class="panel-hd">
      <span>3D 手部骨架（GeoRT Canonical：红 +X 掌法向 · 绿 +Y 拇指 · 蓝 +Z 中指）</span>
      <div class="legend">
        <span><i class="dot" style="background:#f59e0b"></i>拇指</span>
        <span><i class="dot" style="background:#38bdf8"></i>食指</span>
        <span><i class="dot" style="background:#22c55e"></i>中指</span>
        <span><i class="dot" style="background:#a78bfa"></i>无名指</span>
        <span><i class="dot" style="background:#fb7185"></i>小指</span>
      </div>
    </div>
    <div id="canvasWrap">
      <canvas id="handCanvas"></canvas>
      <div class="overlay-hint">左键拖拽旋转 · 滚轮缩放 · 快捷键：Space 启停录制 · 0~7 切换动作 · N 下一阶段 · M 异常打标</div>
    </div>
    <div class="metrics">
      <div class="m"><div class="k">实时频率 (FPS)</div><div class="v" id="mFps">0.0</div></div>
      <div class="m"><div class="k">帧间隔 dt (ms)</div><div class="v" id="mDt">0.0</div></div>
      <div class="m"><div class="k">拇食捏合距 (mm)</div><div class="v" id="mPinch">0.0</div></div>
      <div class="m"><div class="k">帧间最大跳变 (mm)</div><div class="v" id="mStep">0.0</div></div>
      <div class="m"><div class="k">掌面朝向 c_view</div><div class="v" id="mCview">--</div></div>
      <div class="m"><div class="k">断包 >50ms</div><div class="v" id="mGaps">0</div></div>
      <div class="m"><div class="k">冻结 <0.15mm</div><div class="v" id="mFreezes">0</div></div>
      <div class="m"><div class="k">跳变 >25mm</div><div class="v" id="mSpikes">0</div></div>
    </div>
  </section>

  <section class="panel">
    <div class="panel-hd">
      <span>录制配方与一键启停（纯只读监听，不干扰 MORLA 遥操）</span>
      <span id="rxTotal" style="font-variant-numeric:tabular-nums">RX: 0</span>
    </div>
    <div class="right">
      <div class="mode-tabs">
        <button id="modeClean" class="mode-btn" onclick="switchMode('clean')">纯净训练集 (C0–C6 · 全程绿灯)</button>
        <button id="modePinchSweep" class="mode-btn" onclick="switchMode('pinch_sweep')">正手捏合平移 (P0–P6 · 绿灯)</button>
        <button id="modePairedFlip" class="mode-btn" onclick="switchMode('paired_flip')">翻腕自标定配对 (F0–F12 · 正↔背)</button>
        <button id="modeEval" class="mode-btn" onclick="switchMode('eval')">Stage 0 评测 (G0–G7 · 遮挡对照)</button>
      </div>

      <div id="holdHud" style="display:none;background:#0f1d36;border:1px solid #1d4ed8;border-radius:10px;padding:8px 12px;font-size:12px;">
        <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:4px;">
          <strong style="color:#93c5fd">当前定格锚点 Hold #<span id="hId">0</span></strong>
          <span id="hDrift" style="font-weight:700;color:#cbd5e1">请先在正手绿灯定格 1 秒</span>
        </div>
        <div style="display:flex;gap:12px;font-variant-numeric:tabular-nums;color:#e2e8f0">
          <span>🟢 正手(≥+0.55): <b id="hPalm">0</b>/40</span>
          <span>🟡 侧手: <b id="hSide">0</b></span>
          <span>🔴 手背(≤-0.30): <b id="hBack">0</b>/70</span>
        </div>
      </div>

      <div class="prompt-box">
        <div class="prompt-title">
          <span id="curStageTitle">C0 热身与绿灯校准</span>
          <span id="curStageDur" style="font-size:13px;color:#fde68a">建议 15s</span>
        </div>
        <div class="prompt-text" id="curStageHint">等待连接…</div>
      </div>

      <div class="controls">
        <button id="btnRec" class="rec" onclick="toggleRecord()">开始录制 (Space)</button>
        <button class="sec" id="btnNewHold" onclick="newHold()" style="border-color:#2563eb;color:#93c5fd">新定格点/换位置 (H)</button>
        <button class="sec" onclick="nextStage()">下一阶段 (N)</button>
        <button class="sec" onclick="addMarker()">异常打标 (M)</button>
        <button class="sec" onclick="resetView()">重置视角</button>
      </div>

      <div class="stages" id="stageList"></div>

      <div>
        <div style="font-size:12px;color:var(--muted);margin-bottom:6px">最近保存的 .npz 与质量分析（含绿灯掌心占比）：</div>
        <div class="report" id="reportBox">尚未保存录制文件。建议在「纯净训练集配方」下保持顶部亮绿灯（c_view ≥ +0.30）录制 C1–C6，停止后自动落盘 .npz。</div>
      </div>
    </div>
  </section>
</main>
<script>
const EDGES = [
  [0,1,'#f59e0b'],[1,2,'#f59e0b'],[2,3,'#f59e0b'],[3,4,'#f59e0b'],
  [0,5,'#38bdf8'],[5,6,'#38bdf8'],[6,7,'#38bdf8'],[7,8,'#38bdf8'],
  [0,9,'#22c55e'],[9,10,'#22c55e'],[10,11,'#22c55e'],[11,12,'#22c55e'],
  [0,13,'#a78bfa'],[13,14,'#a78bfa'],[14,15,'#a78bfa'],[15,16,'#a78bfa'],
  [0,17,'#fb7185'],[17,18,'#fb7185'],[18,19,'#fb7185'],[19,20,'#fb7185'],
  [5,9,'#64748b'],[9,13,'#64748b'],[13,17,'#64748b']
];
const TIPS = new Set([4,8,12,16,20]);
let yaw = 0.55, pitch = 0.32, zoom = 2.6, dragging = false, lx = 0, ly = 0;
let state = null, lastModeRendered = null;

const canvas = document.getElementById('handCanvas');
const ctx = canvas.getContext('2d');
function resize() {
  const r = canvas.parentElement.getBoundingClientRect();
  canvas.width = Math.max(300, Math.floor(r.width * devicePixelRatio));
  canvas.height = Math.max(300, Math.floor(r.height * devicePixelRatio));
}
window.addEventListener('resize', resize); resize();
canvas.addEventListener('mousedown', e => { dragging = true; lx = e.clientX; ly = e.clientY; });
window.addEventListener('mouseup', () => dragging = false);
window.addEventListener('mousemove', e => {
  if (!dragging) return;
  yaw += (e.clientX - lx) * 0.01; pitch = Math.max(-1.4, Math.min(1.4, pitch + (e.clientY - ly) * 0.01));
  lx = e.clientX; ly = e.clientY;
});
canvas.addEventListener('wheel', e => { e.preventDefault(); zoom = Math.max(1.0, Math.min(6.0, zoom * (e.deltaY > 0 ? 0.92 : 1.08))); });
function resetView() { yaw = 0.55; pitch = 0.32; zoom = 2.6; }

function project(p) {
  const cx = p[0], cy = p[1], cz = p[2] - 0.075;
  const x1 = cx * Math.cos(yaw) - cy * Math.sin(yaw);
  const y1 = cx * Math.sin(yaw) + cy * Math.cos(yaw);
  const z2 = cz * Math.cos(pitch) - x1 * Math.sin(pitch);
  const x2 = cz * Math.sin(pitch) + x1 * Math.cos(pitch);
  const w = canvas.width, h = canvas.height;
  const scale = Math.min(w, h) * zoom;
  const persp = 1.0 / (1.0 - x2 * 1.4);
  return [w * 0.5 + y1 * scale * persp, h * 0.55 - z2 * scale * persp, x2];
}

function draw() {
  const w = canvas.width, h = canvas.height;
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = '#0b1020'; ctx.fillRect(0, 0, w, h);

  const o = project([0,0,0]);
  const axes = [[[0.06,0,0],'#ef4444','+X 掌法向'],[[0,0.06,0],'#22c55e','+Y 拇指'],[[0,0,0.08],'#38bdf8','+Z 中指']];
  ctx.lineWidth = 2 * devicePixelRatio;
  ctx.font = `${11*devicePixelRatio}px sans-serif`;
  for (const [end, col, lbl] of axes) {
    const e = project(end);
    ctx.strokeStyle = col; ctx.beginPath(); ctx.moveTo(o[0], o[1]); ctx.lineTo(e[0], e[1]); ctx.stroke();
    ctx.fillStyle = col; ctx.fillText(lbl, e[0] + 4, e[1]);
  }

  const pts = state && state.points;
  if (!pts) {
    ctx.fillStyle = '#8fa3c7'; ctx.font = `${15*devicePixelRatio}px sans-serif`; ctx.textAlign = 'center';
    ctx.fillText('等待 Quest 3 右手关键点流（请先在 MORLA Web 启动会话并佩戴头显）', w/2, h/2);
    ctx.textAlign = 'left';
    requestAnimationFrame(draw); return;
  }

  const pr = pts.map(project);
  ctx.lineCap = 'round';
  for (const [a, b, col] of EDGES) {
    ctx.strokeStyle = col; ctx.lineWidth = 3.5 * devicePixelRatio;
    ctx.beginPath(); ctx.moveTo(pr[a][0], pr[a][1]); ctx.lineTo(pr[b][0], pr[b][1]); ctx.stroke();
  }
  ctx.save();
  ctx.setLineDash([6*devicePixelRatio, 5*devicePixelRatio]);
  ctx.strokeStyle = (state.pinch_mm < 25) ? '#22c55e' : '#facc15';
  ctx.lineWidth = 2.2 * devicePixelRatio;
  ctx.beginPath(); ctx.moveTo(pr[4][0], pr[4][1]); ctx.lineTo(pr[8][0], pr[8][1]); ctx.stroke();
  ctx.restore();
  const mx = (pr[4][0]+pr[8][0])/2, my = (pr[4][1]+pr[8][1])/2;
  ctx.fillStyle = '#fde68a'; ctx.font = `bold ${12*devicePixelRatio}px monospace`;
  ctx.fillText(`${state.pinch_mm.toFixed(1)}mm`, mx + 6, my - 4);

  for (let i = 0; i < pr.length; i++) {
    ctx.beginPath();
    ctx.arc(pr[i][0], pr[i][1], (TIPS.has(i) ? 5.5 : 3.5) * devicePixelRatio, 0, Math.PI * 2);
    ctx.fillStyle = i === 0 ? '#ffffff' : (TIPS.has(i) ? '#fef08a' : '#e2e8f0');
    ctx.fill();
  }
  requestAnimationFrame(draw);
}
requestAnimationFrame(draw);

async function post(url, body = {}) {
  const r = await fetch(url, { method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body) });
  return await r.json();
}
async function toggleRecord() {
  if (!state) return;
  if (state.recording) {
    const res = await post('/api/stop');
    if (res.ok) renderReport(res);
  } else {
    await post('/api/start', { stage_id: state.stage_id });
  }
  poll();
}
async function switchMode(m) {
  if (state && state.recording) return;
  await post('/api/mode', { mode: m });
  poll();
}
async function selectStage(id) { await post('/api/stage', { stage_id: id }); poll(); }
async function nextStage() { if (!state) return; await selectStage((state.stage_id + 1) % state.stages.length); }
async function newHold() { await post('/api/new_hold'); poll(); }
async function addMarker() { await post('/api/marker'); poll(); }

function renderReport(saved) {
  if (!saved || !saved.summary) return;
  const s = saved.summary;
  let txt = `文件: ${saved.filename}\n路径: ${saved.path}\n`;
  txt += `总帧数: ${s.frames} | 时长: ${s.duration_s}s | 均频: ${s.avg_fps} Hz\n`;
  if (s.palm_view && s.palm_view.available) {
    const pv = s.palm_view;
    txt += `掌面视角 c_view: 中位=${pv.median} | 绿灯掌心=${pv.green_palm_pct}% | 黄灯侧掌=${pv.yellow_side_pct}% | 红灯手背=${pv.red_back_pct}%\n`;
  }
  txt += `异常统计: 断包(>50ms)=${s.gap_count} | 冻结=${s.freeze_ratio_pct}% | 跳变(>25mm)=${s.spike_count} (max=${s.max_step_mm}mm)\n`;
  txt += `尺度与捏合: 掌宽=${s.palm_width_mean_mm}mm | 捏合=${s.pinch_min_mm}~${s.pinch_max_mm}mm | 标记=${s.event_markers_count}\n`;
  if (s.paired_holds && s.paired_holds.available) {
    const ph = s.paired_holds;
    txt += `翻腕自标定锚点: 有效=${ph.valid_holds}/${ph.total_holds} 个定格点 (正手≥25帧 & 手背≥40帧 & 翻回漂移≤12mm)\n`;
  }
  if (s.per_stage && s.per_stage.length) {
    txt += `\n--- 分阶段明细 ---\n`;
    for (const p of s.per_stage) {
      const gp = (p.green_pct !== undefined) ? ` | 绿灯=${p.green_pct}% (c=${p.c_view_med})` : '';
      txt += `${p.stage}: ${p.frames}帧 (${p.duration_s}s) | spike=${p.spike_count} (max=${p.max_step_mm}mm)${gp}\n`;
    }
  }
  document.getElementById('reportBox').textContent = txt;
}

async function poll() {
  try {
    const r = await fetch('/api/live');
    state = await r.json();

    document.getElementById('sourceBadge').textContent = state.source;
    document.getElementById('sourceBadge').className = 'pill ' + (state.connected ? 'ok' : 'warn');
    const hb = document.getElementById('headBadge');
    hb.textContent = state.head_connected ? 'head_pose OK' : 'head_pose 缺失';
    hb.className = 'pill ' + (state.head_connected ? 'ok' : 'warn');

    const ab = document.getElementById('alertBadge');
    ab.textContent = state.alert;
    ab.className = 'pill ' + (state.alert === 'OK' ? 'ok' : (state.alert.startsWith('SPIKE') || state.alert.startsWith('GAP') ? 'err' : 'warn'));

    // Palm-view traffic light banner
    const vb = document.getElementById('viewBanner');
    vb.className = 'view-banner ' + (state.view_zone === 'unknown' ? '' : state.view_zone);
    document.getElementById('viewLabel').textContent = state.view_label;
    const cvStr = (state.c_view !== null) ? (state.c_view >= 0 ? '+' : '') + state.c_view.toFixed(2) : '--';
    const degStr = (state.view_deg !== null) ? state.view_deg.toFixed(0) : '--';
    const gpStr = (state.rec_green_pct !== null) ? ` | 本次录制绿灯占比 = ${state.rec_green_pct.toFixed(1)}%` : '';
    document.getElementById('viewSub').textContent = `c_view = ${cvStr} | 掌面-头显夹角 = ${degStr}° | 绿灯阈值 ≥ +0.30${gpStr}`;
    const thumb = document.getElementById('gaugeThumb');
    thumb.style.left = ((state.c_view !== null ? (state.c_view + 1) * 50 : 50)) + '%';

    const rb = document.getElementById('recBadge');
    const btn = document.getElementById('btnRec');
    if (state.recording) {
      rb.style.display = 'inline-block';
      rb.className = 'pill rec';
      const gTag = (state.rec_green_pct !== null) ? ` · 绿灯 ${state.rec_green_pct.toFixed(0)}%` : '';
      rb.textContent = `● REC ${state.rec_duration_s.toFixed(1)}s (${state.rec_frames}帧${gTag})`;
      btn.className = 'stop'; btn.textContent = '停止并保存 .npz (Space)';
    } else {
      rb.style.display = 'none';
      btn.className = 'rec'; btn.textContent = '开始录制 (Space)';
    }

    document.getElementById('mFps').textContent = state.fps.toFixed(1);
    document.getElementById('mDt').textContent = state.dt_ms.toFixed(1);
    document.getElementById('mPinch').textContent = state.pinch_mm.toFixed(1);
    document.getElementById('mStep').textContent = state.step_mm.toFixed(2);
    const mc = document.getElementById('mCview');
    mc.textContent = cvStr;
    mc.style.color = state.view_zone === 'green' ? '#4ade80' : (state.view_zone === 'red' ? '#f87171' : (state.view_zone === 'yellow' ? '#fbbf24' : '#e8eefc'));
    document.getElementById('mGaps').textContent = state.gaps;
    document.getElementById('mFreezes').textContent = state.freezes;
    document.getElementById('mSpikes').textContent = state.spikes;
    document.getElementById('rxTotal').textContent = `RX: ${state.rx_total}`;

    document.getElementById('modeClean').className = 'mode-btn' + (state.mode === 'clean' ? ' active' : '');
    document.getElementById('modePinchSweep').className = 'mode-btn' + (state.mode === 'pinch_sweep' ? ' active' : '');
    document.getElementById('modePairedFlip').className = 'mode-btn' + (state.mode === 'paired_flip' ? ' active' : '');
    document.getElementById('modeEval').className = 'mode-btn' + (state.mode === 'eval' ? ' active' : '');
    document.getElementById('modeClean').disabled = state.recording;
    document.getElementById('modePinchSweep').disabled = state.recording;
    document.getElementById('modePairedFlip').disabled = state.recording;
    document.getElementById('modeEval').disabled = state.recording;

    const hh = document.getElementById('holdHud');
    if (state.mode === 'paired_flip' && state.hold_stats) {
      hh.style.display = 'block';
      const hs = state.hold_stats;
      document.getElementById('hId').textContent = hs.hold_id;
      document.getElementById('hPalm').textContent = hs.palm_frames;
      document.getElementById('hSide').textContent = hs.side_frames;
      document.getElementById('hBack').textContent = hs.back_frames;
      const hd = document.getElementById('hDrift');
      if (hs.return_drift_mm !== null && hs.return_drift_mm !== undefined) {
        const ok = hs.return_drift_mm <= 10.0;
        hd.textContent = ok ? `翻回一致: ${hs.return_drift_mm}mm ✓ 锁姿很好` : `翻回漂移: ${hs.return_drift_mm}mm ⚠ 建议按H重翻`;
        hd.style.color = ok ? '#4ade80' : '#fbbf24';
      } else if (hs.back_frames >= 70) {
        hd.textContent = '手背达标 ✓ 请慢翻回正手核验';
        hd.style.color = '#4ade80';
      } else if (hs.anchor_ready) {
        hd.textContent = '正手锚点已锁 ✓ 请保持手指不动慢翻手背';
        hd.style.color = '#38bdf8';
      } else {
        hd.textContent = '先在正手绿灯(≥+0.55)定格 1 秒锁住锚点';
        hd.style.color = '#cbd5e1';
      }
    } else {
      hh.style.display = 'none';
    }

    const cur = state.stages[state.stage_id] || state.stages[0];
    document.getElementById('curStageTitle').textContent = cur.title;
    document.getElementById('curStageDur').textContent = `建议 ${cur.duration_s}s`;
    document.getElementById('curStageHint').textContent = cur.hint;

    if (lastModeRendered !== state.mode) {
      lastModeRendered = state.mode;
      const box = document.getElementById('stageList');
      box.innerHTML = state.stages.map(s =>
        `<div class="st" id="st_${s.id}" onclick="selectStage(${s.id})">
          <div><strong>[${s.id}] ${s.title}</strong><div class="sub">${s.code}</div></div>
          <span class="sub">${s.duration_s}s</span>
        </div>`).join('');
    }
    for (const s of state.stages) {
      const el = document.getElementById('st_' + s.id);
      if (el) el.className = 'st' + (s.id === state.stage_id ? ' active' : '');
    }
    if (state.last_saved) renderReport(state.last_saved);
  } catch (e) {}
}
setInterval(poll, 50); poll();

window.addEventListener('keydown', e => {
  if (e.target.tagName === 'INPUT') return;
  if (e.code === 'Space') { e.preventDefault(); toggleRecord(); }
  else if (e.key === 'h' || e.key === 'H') newHold();
  else if (e.key === 'n' || e.key === 'N') nextStage();
  else if (e.key === 'm' || e.key === 'M') addMarker();
  else if (e.key >= '0' && e.key <= '9') selectStage(parseInt(e.key, 10));
});
</script>
</body>
</html>
"""


def make_http_handler(core: Stage0RecorderCore):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:
            return

        def _send_json(self, obj: Any, status: int = 200) -> None:
            raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self) -> None:
            path = urlparse(self.path).path
            if path in ("/", "/index.html"):
                body = HTML_PAGE.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/api/live":
                self._send_json(core.get_live_payload())
            else:
                self._send_json({"error": "not found"}, 404)

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            length = int(self.headers.get("Content-Length", "0") or "0")
            body = json.loads(self.rfile.read(length).decode("utf-8")) if length > 0 else {}
            if path == "/api/start":
                self._send_json(core.start_recording(body.get("stage_id")))
            elif path == "/api/stop":
                self._send_json(core.stop_and_save(str(body.get("tag", ""))))
            elif path == "/api/mode":
                self._send_json(core.set_mode(str(body.get("mode", "clean"))))
            elif path == "/api/stage":
                self._send_json(core.set_stage(int(body.get("stage_id", 0))))
            elif path == "/api/new_hold":
                self._send_json(core.new_hold())
            elif path == "/api/marker":
                self._send_json(core.add_marker())
            else:
                self._send_json({"error": "not found"}, 404)

    return Handler


def _demo_feeder(core: Stage0RecorderCore, stop_evt: threading.Event) -> None:
    """Synthetic animated right-hand + wrist/head rotation cycling green -> yellow -> red."""
    base = np.array([
        [0.000, 0.000, 0.000],
        [-0.028, -0.025, 0.025], [-0.045, -0.045, 0.055], [-0.055, -0.055, 0.080], [-0.062, -0.065, 0.102],
        [-0.028, -0.005, 0.095], [-0.028, -0.012, 0.130], [-0.028, -0.018, 0.155], [-0.026, -0.024, 0.178],
        [0.000, 0.000, 0.096], [0.000, -0.006, 0.136], [0.000, -0.012, 0.165], [0.000, -0.018, 0.190],
        [0.018, -0.005, 0.088], [0.020, -0.011, 0.125], [0.021, -0.017, 0.150], [0.022, -0.022, 0.172],
        [0.036, -0.010, 0.078], [0.040, -0.016, 0.108], [0.042, -0.021, 0.128], [0.044, -0.026, 0.146],
    ], dtype=np.float64)
    seq = 0
    while not stop_evt.is_set():
        t = time.monotonic()
        phase = 0.5 * (1.0 - math.cos(t * 2.5))
        pts = base.copy()
        for tip_chain in ([2, 3, 4], [6, 7, 8], [10, 11, 12], [14, 15, 16], [18, 19, 20]):
            for k, idx in enumerate(tip_chain, start=1):
                pts[idx, 1] -= 0.016 * k * phase
                pts[idx, 2] -= 0.012 * k * phase
        # Rotate wrist around X axis so palm swings smoothly between facing head (+1) and away (-1)
        ang = t * 0.7
        wrist_pose = np.array([0.1, 0.3, 0.45, math.sin(ang / 2), 0.0, 0.0, math.cos(ang / 2)], dtype=np.float64)
        core._latest_head_pose = np.array([0.0, 0.55, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        core._latest_head_mono_ns = time.monotonic_ns()
        now_m, now_w = time.monotonic_ns(), time.time_ns()
        seq += 1
        core.ingest_raw_landmarks(
            pts, source="demo_synthetic", recv_mono_ns=now_m, recv_wall_ns=now_w,
            quest_sent_ns=now_w, quest_seq=seq, wrist_pose=wrist_pose,
        )
        time.sleep(1.0 / 60.0)


def _auto_inherit_morla_ros_env() -> None:
    """If ROS_DOMAIN_ID is unset, inherit ROS_DOMAIN_ID & ROS_LOCALHOST_ONLY from running morla_web_manager."""
    if os.environ.get("ROS_DOMAIN_ID"):
        return
    proc_root = Path("/proc")
    if not proc_root.exists():
        return
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            cmdline = (entry / "cmdline").read_bytes().decode("utf-8", errors="ignore")
            if "morla_web_manager" not in cmdline and "quest3_udp_mocap" not in cmdline:
                continue
            env_raw = (entry / "environ").read_bytes().decode("utf-8", errors="ignore").split("\0")
            env_map = dict(item.split("=", 1) for item in env_raw if "=" in item)
            if "ROS_DOMAIN_ID" in env_map:
                os.environ["ROS_DOMAIN_ID"] = env_map["ROS_DOMAIN_ID"]
                if "ROS_LOCALHOST_ONLY" in env_map:
                    os.environ["ROS_LOCALHOST_ONLY"] = env_map["ROS_LOCALHOST_ONLY"]
                print(
                    f"[Stage 0 Recorder] Auto-matched MORLA ROS env: "
                    f"ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']} "
                    f"ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY', 'unset')}"
                )
                return
        except Exception:
            continue


def _ensure_ros_env() -> None:
    """Re-exec under ROS 2 Humble + MORLA setup.bash if LD_LIBRARY_PATH lacks /opt/ros/humble/lib."""
    if os.environ.get("_STAGE0_ROS_BOOTSTRAPPED") == "1":
        return
    ld = os.environ.get("LD_LIBRARY_PATH", "")
    if "/opt/ros/humble/lib" in ld:
        return
    if not Path("/opt/ros/humble/setup.bash").exists():
        return
    import shlex

    env = os.environ.copy()
    env["_STAGE0_ROS_BOOTSTRAPPED"] = "1"
    morla_setup = Path(__file__).resolve().parents[1] / "install" / "setup.bash"
    parts = ["source /opt/ros/humble/setup.bash"]
    if morla_setup.exists():
        parts.append(f"source {shlex.quote(str(morla_setup))}")
    py_cmd = " ".join(shlex.quote(a) for a in [sys.executable, *sys.argv])
    parts.append(f"exec {py_cmd}")
    os.execvpe("/bin/bash", ["/bin/bash", "-c", " && ".join(parts)], env)


def run_live(args: argparse.Namespace) -> None:
    if not args.demo:
        _ensure_ros_env()
        _auto_inherit_morla_ros_env()
    core = Stage0RecorderCore(side=args.side, output_dir=Path(args.output_dir), default_mode=args.mode)
    server = ThreadingHTTPServer((args.host, args.port), make_http_handler(core))
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    print(f"[Stage 0 Recorder] Live 3D Hand UI: http://{args.host}:{args.port} (default mode={args.mode})")
    print(f"[Stage 0 Recorder] Output dir:     {Path(args.output_dir).resolve()}")

    stop_evt = threading.Event()
    if args.demo:
        print("[Stage 0 Recorder] Running in --demo synthetic mode (no ROS 2).")
        feeder = threading.Thread(target=_demo_feeder, args=(core, stop_evt), daemon=True)
        feeder.start()
        try:
            while not stop_evt.is_set():
                time.sleep(0.2)
        except KeyboardInterrupt:
            pass
        finally:
            stop_evt.set()
            server.shutdown()
        return

    import rclpy
    from geometry_msgs.msg import PoseArray, PoseStamped
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from std_msgs.msg import String

    rclpy.init()
    node = Node(f"morla_quest3_stage0_recorder_{args.side}")
    event_topic = f"/quest3/{args.side}_teleop_events"
    pose_topic = f"/hand_landmarks/{args.side}"
    head_topic = "/quest3/head_pose"

    rec_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=32,
    )
    head_qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    node.create_subscription(String, event_topic, lambda m: core.on_teleop_event_json(m.data), rec_qos)
    node.create_subscription(PoseArray, pose_topic, core.on_pose_array, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, head_topic, core.on_head_pose_msg, head_qos)
    print(f"[Stage 0 Recorder] Subscribed (read-only): {event_topic} | {head_topic} | {pose_topic} (fallback)")
    print("[Stage 0 Recorder] Press Ctrl+C to exit (active recording auto-saves cleanly).")

    def _sigint(_sig: int, _frame: Any) -> None:
        stop_evt.set()

    signal.signal(signal.SIGINT, _sigint)
    signal.signal(signal.SIGTERM, _sigint)
    try:
        while rclpy.ok() and not stop_evt.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if core._recording:
            print("\n[Stage 0 Recorder] Auto-saving active recording before exit...")
            core.stop_and_save(tag="autosave")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        server.shutdown()


def run_analyze(args: argparse.Namespace) -> None:
    path = Path(args.analyze)
    loaded = np.load(path, allow_pickle=False)
    data = {k: loaded[k] for k in loaded.files}
    summary = analyze_recording(data)
    print("=== Quest 3 Recording Analysis ===")
    print(f"File:   {path}")
    print(f"Side:   {data.get('side', 'right')}  |  Mode: {data.get('record_mode', 'eval')}  |  Source: {data.get('source_topic', 'unknown')}")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    if args.compare_backends:
        side = str(data.get("side", args.side))
        print("\n=== Offline Apples-to-Apples Replay: DexPilot vs GeoRT ===")
        cmp_res = compare_backends_offline(path, side=side)
        print(json.dumps(cmp_res, ensure_ascii=False, indent=2))


def main() -> None:
    parser = argparse.ArgumentParser(description="MORLA Quest 3 raw hand recorder, c_view lamp & 3D viewer")
    parser.add_argument("--side", choices=["left", "right"], default="right")
    parser.add_argument("--mode", choices=["clean", "pinch_sweep", "paired_flip", "eval"], default="clean",
                        help="Default guided stage preset: clean (C0-C6), pinch_sweep (P0-P6), paired_flip (F0-F12), or eval (G0-G7)")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--output-dir", default="/home/loopkok/MORLA/data/stage0_quest3")
    parser.add_argument("--demo", action="store_true", help="Run with synthetic animated hand (no ROS)")
    parser.add_argument("--analyze", type=str, default="", help="Analyze an existing .npz recording")
    parser.add_argument("--compare-backends", action="store_true",
                        help="With --analyze, replay frames through MORLA DexPilot & GeoRT")
    args = parser.parse_args()
    if args.analyze:
        run_analyze(args)
    else:
        run_live(args)


if __name__ == "__main__":
    main()
