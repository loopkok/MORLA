#!/usr/bin/env python3
"""Chapter 3 XHand Desktop-Fixture Real-Robot Paired Replay & Evaluation Suite.

Turnkey CLI for collecting and analyzing ALL Chapter 3 thesis Table 3.3 (paired
open-loop real-hardware replay) and Table 3.4 (closed-loop T1-T6 real-object
manipulation) metrics on the MORLA XHand workstation.

Subcommands:
  prepare-segments : Slice standardized R1-R5 clips (incl. R3 backhand pinch & R5 pinky dynamic)
  replay           : Run paired open-loop replay (real hardware, MuJoCo sim, or --dry-run)
  record-live      : Read-only closed-loop T1-T6 trial logger alongside live MORLA Web 8080
  analyze          : Generate Table 3.3 / 3.3b / 3.4 (Markdown + LaTeX), JSON & 300-DPI figures
  status           : Show clips, checkpoints, completed replay matrix & T1-T6 trial counts
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import shlex
import signal
import socket
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

# Ensure sibling module import works regardless of CWD
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

from xhand_ch3_metrics import (  # noqa: E402
    HAND_JOINT_NAMES,
    METHOD_DISPLAY_NAMES,
    METHOD_ORDER,
    RIGHT_LIMITS_LOWER,
    RIGHT_LIMITS_UPPER,
    TASK_NAMES,
    XHandURDFFK,
    aggregate_replay_by_method,
    evaluate_closed_loop_csv,
    evaluate_replay_npz,
    generate_figures,
    render_table_3_3_latex,
    render_table_3_3_markdown,
    render_table_3_3b_backhand_latex,
    render_table_3_4_latex,
    render_table_3_4_markdown,
)

DEFAULT_MORLA_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_EVAL_ROOT = DEFAULT_MORLA_ROOT / "data" / "ch3_real_eval"
DEFAULT_STAGE0_DIR = DEFAULT_MORLA_ROOT / "data" / "stage0_quest3"
DEFAULT_CKPT_DIR = DEFAULT_MORLA_ROOT / "data" / "ch3_eval_checkpoints"

NEUTRAL_OPEN_POSE = np.array(
    [0.15, 0.0, 0.10, 0.0, 0.10, 0.10, 0.10, 0.10, 0.10, 0.10, 0.10, 0.10],
    dtype=np.float64,
)

TASK_DESCRIPTIONS = {
    "T1": "细小物件精准捏取与放回 (M4螺母/小积木/笔帽, 食指+拇指捏合)",
    "T2": "中指/无名指偏置轻捏 (含轻微拇指视线自遮挡)",
    "T3": "圆柱/瓶盖深度包络握持 (测大拇指深度内收+五指包络)",
    "T4": "食指独立外展拨动/分拣小块 (测食指外展侧摆)",
    "T5": "手背/侧向遮挡递物抓持10s (核心自遮挡压力闭环测试)",
    "T6": "连续复合灵巧操作 (捏起->递转->换指->松放)",
}

ALL_CORE_METHODS = ("dexpilot", "geort", "causal_v1", "causal_v3", "causal_v37", "causal_v4")
ALL_ABLATION_METHODS = (
    "causal_v3",
    "causal_v35",
    "causal_v36",
    "causal_v37",
    "causal_v4_nosafety",
    "causal_v4_nosightline",
    "causal_v4_noremap",
    "causal_v4",
)
ALL_FULL_METHODS = (
    "dexpilot",
    "geort",
    "causal_v1",
    "causal_v2",
    "causal_v3",
    "causal_v35",
    "causal_v36",
    "causal_v37",
    "causal_v4_nosafety",
    "causal_v4_nosightline",
    "causal_v4_noremap",
    "causal_v4",
)
ALL_BATCH_METHODS = ALL_CORE_METHODS

# Map historical method names to their staged checkpoint filenames in ckpt_dir
_HISTORICAL_CKPT_PREFIX = {
    "causal_v1": "v1",
    "causal_v2": "v2",
    "causal_v3": "v3",
    "causal_v3_noremap": "v3",
    "causal_v35": "v35",
    "causal_v36": "v36",
    "causal_v37": "v37",
    "causal_v37_nosafety": "v37",
    "causal_v37_nosightline": "v37",
    "causal_v37_noremap": "v37",
    "causal_v4_ablation_a": "v4_ablation_a",
    "causal_v4_ablation_b": "v4_ablation_b",
}


# ---------------------------------------------------------------------------
# ROS 2 + MORLA Environment Auto-Bootstrap (Proven pattern from stage0 recorder)
# ---------------------------------------------------------------------------

def _detect_morla_ros_env() -> Dict[str, str]:
    """Inherit ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY from running morla_web_manager."""
    found: Dict[str, str] = {}
    proc = Path("/proc")
    if not proc.exists():
        return found
    for entry in proc.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            cmdline = (entry / "cmdline").read_bytes().decode("utf-8", errors="ignore")
            if "morla_web_manager" not in cmdline and "xhand_adapter" not in cmdline:
                continue
            raw_env = (entry / "environ").read_bytes().split(b"\x00")
            for item in raw_env:
                if b"=" not in item:
                    continue
                k, v = item.decode("utf-8", errors="ignore").split("=", 1)
                if k in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY") and k not in found:
                    found[k] = v
            if found:
                break
        except OSError:
            continue
    return found


def _maybe_reexec_with_ros_env(need_ros: bool) -> None:
    if not need_ros:
        return
    if os.environ.get("_XHAND_CH3_ENV_BOOTSTRAPPED") == "1":
        return
    ld_path = os.environ.get("LD_LIBRARY_PATH", "")
    py_path = os.environ.get("PYTHONPATH", "")
    has_ros = "/opt/ros/humble/lib" in ld_path
    has_morla = "xhand_retargeting" in py_path or str(DEFAULT_MORLA_ROOT / "install") in py_path
    if has_ros and has_morla:
        return
    ros_setup = Path("/opt/ros/humble/setup.bash")
    morla_setup = DEFAULT_MORLA_ROOT / "install" / "setup.bash"
    if not ros_setup.exists() or not morla_setup.exists():
        return
    env = os.environ.copy()
    env["_XHAND_CH3_ENV_BOOTSTRAPPED"] = "1"
    py_bin = "/usr/bin/python3" if Path("/usr/bin/python3").exists() else sys.executable
    cmd = (
        f"source {shlex.quote(str(ros_setup))} && "
        f"source {shlex.quote(str(morla_setup))} && "
        f"exec {shlex.quote(py_bin)} {shlex.join(sys.argv)}"
    )
    os.execve("/bin/bash", ["/bin/bash", "-c", cmd], env)


def _apply_ros_domain(domain_id: Optional[int]) -> None:
    if domain_id is not None:
        os.environ["ROS_DOMAIN_ID"] = str(int(domain_id))
        print(f"[CH3 Eval] Using explicit ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']}")
        return
    if "ROS_DOMAIN_ID" in os.environ:
        print(
            f"[CH3 Eval] Using env ROS_DOMAIN_ID={os.environ['ROS_DOMAIN_ID']} "
            f"ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY', '0')}"
        )
        return
    detected = _detect_morla_ros_env()
    if detected:
        for k, v in detected.items():
            os.environ.setdefault(k, v)
        print(
            f"[CH3 Eval] Auto-matched MORLA ROS env: "
            f"ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')} "
            f"ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY', '0')}"
        )


# ---------------------------------------------------------------------------
# Subcommand 1: prepare-segments
# ---------------------------------------------------------------------------

def _cosine_bridge(a: np.ndarray, b: np.ndarray, n_steps: int) -> np.ndarray:
    """Smooth cosine interpolation strictly between endpoint frames a and b."""
    t = np.linspace(0.0, 1.0, n_steps + 2, dtype=np.float64)[1:-1]
    w = 0.5 * (1.0 - np.cos(math.pi * t))
    shape = (-1,) + (1,) * a.ndim
    return (1.0 - w.reshape(shape)) * a[None, ...] + w.reshape(shape) * b[None, ...]


def _extract_subwindow(
    data: Any,
    stage_idx: int,
    max_frames: int,
    trim_edge: int = 80,
) -> np.ndarray:
    sids = np.asarray(data["stage_ids"], dtype=np.int32)
    idx = np.where(sids == stage_idx)[0]
    if idx.size == 0:
        return np.array([], dtype=np.int64)
    # Trim stage-button edge artifacts slightly
    if idx.size > 2 * trim_edge + 200:
        idx = idx[trim_edge:-trim_edge]
    if idx.size <= max_frames:
        return idx
    # Take centered representative active window
    start = (idx.size - max_frames) // 2
    return idx[start : start + max_frames]


def _extract_backhand_subwindow(
    data: Any,
    stage_idx: int,
    max_frames: int,
    trim_edge: int = 30,
) -> np.ndarray:
    """Select a contiguous window inside stage_idx that captures palm->backhand entry + peak backhand coverage."""
    sids = np.asarray(data["stage_ids"], dtype=np.int32)
    idx = np.where(sids == stage_idx)[0]
    if idx.size == 0:
        return np.array([], dtype=np.int64)
    if idx.size > 2 * trim_edge + 200:
        idx = idx[trim_edge:-trim_edge]
    if idx.size <= max_frames:
        return idx
    if "palm_view_cos" not in data.files:
        start = (idx.size - max_frames) // 2
        return idx[start : start + max_frames]
    cv = np.asarray(data["palm_view_cos"][idx], dtype=np.float64)
    best_s = 0
    best_score = -1.0
    stride = 40
    for s in range(0, idx.size - max_frames + 1, stride):
        sub_cv = cv[s : s + max_frames]
        bk = int(np.sum(sub_cv < -0.25))
        pm = int(np.sum(sub_cv > 0.25))
        # Favor rich backhand coverage while preserving a short palm lead-in (~180 frames) for flip transition
        score = float(bk) + 0.35 * float(min(pm, 180))
        if score > best_score:
            best_score = score
            best_s = s
    return idx[best_s : best_s + max_frames]


def _save_clip_from_slices(
    src_data: Any,
    slices: List[Tuple[str, np.ndarray]],
    out_path: Path,
    clip_name: str,
    bridge_frames: int = 65,
) -> Dict[str, Any]:
    raw_list: List[np.ndarray] = []
    can_list: List[np.ndarray] = []
    wp_list: List[np.ndarray] = []
    hp_list: List[np.ndarray] = []
    cv_list: List[np.ndarray] = []
    dt_list: List[np.ndarray] = []
    sid_list: List[np.ndarray] = []
    bridge_list: List[np.ndarray] = []
    stage_names: List[str] = []

    has_hp = "head_pose" in src_data.files
    has_wp = "wrist_pose" in src_data.files
    has_cv = "palm_view_cos" in src_data.files

    for s_idx, (sname, idx) in enumerate(slices):
        if idx.size == 0:
            continue
        stage_names.append(sname)
        raw_seg = np.asarray(src_data["raw_unity_landmarks"][idx], dtype=np.float64)
        can_seg = np.asarray(src_data["geort_canonical_landmarks"][idx], dtype=np.float64)
        wp_seg = (
            np.asarray(src_data["wrist_pose"][idx], dtype=np.float64)
            if has_wp
            else np.full((idx.size, 7), np.nan, dtype=np.float64)
        )
        hp_seg = (
            np.asarray(src_data["head_pose"][idx], dtype=np.float64)
            if has_hp
            else np.full((idx.size, 7), np.nan, dtype=np.float64)
        )
        cv_seg = (
            np.asarray(src_data["palm_view_cos"][idx], dtype=np.float64)
            if has_cv
            else np.full((idx.size,), np.nan, dtype=np.float64)
        )
        dt_seg = np.asarray(src_data["dt_ms"][idx], dtype=np.float64).copy()
        if dt_seg.size > 0:
            dt_seg[0] = float(np.median(dt_seg))

        if raw_list and bridge_frames > 0:
            raw_list.append(_cosine_bridge(raw_list[-1][-1], raw_seg[0], bridge_frames))
            can_list.append(_cosine_bridge(can_list[-1][-1], can_seg[0], bridge_frames))
            wp_list.append(_cosine_bridge(wp_list[-1][-1], wp_seg[0], bridge_frames))
            hp_list.append(_cosine_bridge(hp_list[-1][-1], hp_seg[0], bridge_frames))
            cv_list.append(_cosine_bridge(cv_list[-1][-1:], cv_seg[0:1], bridge_frames).reshape(-1))
            med_dt = float(np.median(dt_seg)) if dt_seg.size else 11.3
            dt_list.append(np.full((bridge_frames,), med_dt, dtype=np.float64))
            sid_list.append(np.full((bridge_frames,), -1, dtype=np.int32))
            bridge_list.append(np.ones((bridge_frames,), dtype=bool))

        raw_list.append(raw_seg)
        can_list.append(can_seg)
        wp_list.append(wp_seg)
        hp_list.append(hp_seg)
        cv_list.append(cv_seg)
        dt_list.append(dt_seg)
        sid_list.append(np.full((idx.size,), s_idx, dtype=np.int32))
        bridge_list.append(np.zeros((idx.size,), dtype=bool))

    raw_all = np.concatenate(raw_list, axis=0)
    can_all = np.concatenate(can_list, axis=0)
    wp_all = np.concatenate(wp_list, axis=0)
    hp_all = np.concatenate(hp_list, axis=0)
    cv_all = np.concatenate(cv_list, axis=0)
    dt_all = np.concatenate(dt_list, axis=0)
    sid_all = np.concatenate(sid_list, axis=0)
    br_all = np.concatenate(bridge_list, axis=0)

    dur_s = float(np.sum(np.clip(dt_all, 4.0, 100.0)) * 1e-3)
    bk_frames = int(np.sum((~br_all) & np.isfinite(cv_all) & (cv_all < -0.25)))
    meta = {
        "clip_name": clip_name,
        "side": str(src_data["side"].item()) if "side" in src_data.files else "right",
        "n_frames": int(raw_all.shape[0]),
        "n_valid_frames": int(np.sum(~br_all)),
        "backhand_frames": bk_frames,
        "duration_s": round(dur_s, 2),
        "stage_names": stage_names,
        "has_head_pose": bool(has_hp and np.isfinite(hp_all).any()),
        "has_palm_view_cos": bool(has_cv and np.isfinite(cv_all).any()),
        "created_at": datetime.now().isoformat(timespec="seconds"),
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        str(out_path),
        raw_unity_landmarks=raw_all,
        geort_canonical_landmarks=can_all,
        wrist_pose=wp_all,
        head_pose=hp_all,
        palm_view_cos=cv_all,
        dt_ms=dt_all,
        stage_ids=sid_all,
        stage_names=np.asarray(stage_names),
        is_bridge=br_all,
        side=np.asarray(meta["side"]),
        meta_json=np.asarray(json.dumps(meta, ensure_ascii=False)),
    )
    return meta


def cmd_prepare_segments(args: argparse.Namespace) -> int:
    eval_root = Path(args.eval_root).expanduser()
    clips_dir = eval_root / "clips"
    clean_path = Path(args.clean_npz).expanduser()
    paired_path = Path(args.paired_npz).expanduser()
    stress_path = Path(args.stress_npz).expanduser()
    dynamic_path = Path(args.dynamic_npz).expanduser()

    created: List[Dict[str, Any]] = []
    if clean_path.exists():
        d_clean = np.load(str(clean_path), allow_pickle=True)
        snames = [str(s) for s in d_clean["stage_names"]]
        idx_map = {nm: i for i, nm in enumerate(snames)}

        # R1_clean_dexterity (~45s): C1 (9s) + C2 (12s) + C3 (15s) + C5 (8s)
        r1_slices = [
            ("C1_open_close", _extract_subwindow(d_clean, idx_map.get("C1_open_close", 1), 800)),
            ("C2_single_finger", _extract_subwindow(d_clean, idx_map.get("C2_single_finger", 2), 1050)),
            ("C3_thumb_sweep", _extract_subwindow(d_clean, idx_map.get("C3_thumb_sweep", 3), 1350)),
            ("C5_index_abduct", _extract_subwindow(d_clean, idx_map.get("C5_index_abduct", 5), 750)),
        ]
        m1 = _save_clip_from_slices(
            d_clean, r1_slices, clips_dir / "R1_clean_dexterity.npz", "R1_clean_dexterity"
        )
        created.append(m1)

        # R2_four_finger_pinch (~45s continuous window of C4_pinch_sweep covering all 4 fingers)
        c4_idx = np.where(np.asarray(d_clean["stage_ids"], dtype=np.int32) == idx_map.get("C4_pinch_sweep", 4))[0]
        if c4_idx.size > 4000:
            # Find sub-window of 4000 frames (~45s) that maximizes balanced coverage of all 4 finger pinches
            kpts_c4 = np.asarray(d_clean["geort_canonical_landmarks"][c4_idx], dtype=np.float64)
            hp = np.linalg.norm(kpts_c4[:, [8, 12, 16, 20], :] - kpts_c4[:, 4:5, :], axis=-1) * 1000.0
            best_s = 0
            best_score = -1.0
            win = 4000
            for s in range(0, c4_idx.size - win + 1, 200):
                sub = hp[s : s + win]
                counts = [int(np.sum((sub[:, f] < 32.0) & (np.argmin(sub, axis=1) == f))) for f in range(4)]
                score = float(min(counts)) + 0.05 * float(sum(counts))
                if score > best_score:
                    best_score = score
                    best_s = s
            c4_sel = c4_idx[best_s : best_s + win]
        else:
            c4_sel = c4_idx
        m2 = _save_clip_from_slices(
            d_clean, [("C4_pinch_sweep", c4_sel)], clips_dir / "R2_four_finger_pinch.npz", "R2_four_finger_pinch", bridge_frames=0
        )
        created.append(m2)
    else:
        print(f"[WARN] Clean recording not found: {clean_path}")

    if paired_path.exists():
        d_paired = np.load(str(paired_path), allow_pickle=True)
        snames = [str(s) for s in d_paired["stage_names"]]
        idx_map = {nm: i for i, nm in enumerate(snames)}
        # R3_backhand_pinch (~46s): palm->backhand open hand + all 4 backhand pinches with full head/wrist pose
        r3_slices = [
            ("F01_open_hand", _extract_backhand_subwindow(d_paired, idx_map.get("F01_open_hand", 1), 450, trim_edge=10)),
            ("F05_index_pinch", _extract_backhand_subwindow(d_paired, idx_map.get("F05_index_pinch", 5), 850, trim_edge=30)),
            ("F06_mid_pinch", _extract_backhand_subwindow(d_paired, idx_map.get("F06_mid_pinch", 6), 850, trim_edge=30)),
            ("F07_ring_pinch", _extract_backhand_subwindow(d_paired, idx_map.get("F07_ring_pinch", 7), 850, trim_edge=30)),
            ("F08_pinky_pinch", _extract_backhand_subwindow(d_paired, idx_map.get("F08_pinky_pinch", 8), 850, trim_edge=20)),
        ]
        m3 = _save_clip_from_slices(
            d_paired,
            r3_slices,
            clips_dir / "R3_backhand_pinch.npz",
            "R3_backhand_pinch",
        )
        created.append(m3)
    else:
        print(f"[WARN] Paired flip recording not found (skipping R3): {paired_path}")

    if stress_path.exists():
        d_stress = np.load(str(stress_path), allow_pickle=True)
        snames = [str(s) for s in d_stress["stage_names"]]
        idx_map = {nm: i for i, nm in enumerate(snames)}
        # R4_palm_back_reentry_stress (~46s): G4_self_occlusion + G5_static_jitter + G6_reentry
        r4_slices = [
            ("G4_self_occlusion", _extract_subwindow(d_stress, idx_map.get("G4_self_occlusion", 4), 1500, trim_edge=40)),
            ("G5_static_jitter", _extract_subwindow(d_stress, idx_map.get("G5_static_jitter", 5), 1100, trim_edge=40)),
            ("G6_reentry", _extract_subwindow(d_stress, idx_map.get("G6_reentry", 6), 1500, trim_edge=40)),
        ]
        m4 = _save_clip_from_slices(
            d_stress,
            r4_slices,
            clips_dir / "R4_palm_back_reentry_stress.npz",
            "R4_palm_back_reentry_stress",
        )
        created.append(m4)
    else:
        print(f"[WARN] Stress recording not found: {stress_path}")

    if dynamic_path.exists():
        d_dyn = np.load(str(dynamic_path), allow_pickle=True)
        n_dyn = int(d_dyn["raw_unity_landmarks"].shape[0])
        markers = [int(x) for x in d_dyn["event_markers"]] if "event_markers" in d_dyn.files else []
        if markers and (n_dyn - markers[0]) >= 500:
            r5_idx = np.arange(markers[0], n_dyn, dtype=np.int64)
        else:
            # Fallback: use the tail backhand segment (~25s)
            r5_idx = np.arange(max(0, n_dyn - 2100), n_dyn, dtype=np.int64)
        m5 = _save_clip_from_slices(
            d_dyn,
            [("G5_backhand_pinky_static", r5_idx)],
            clips_dir / "R5_backhand_pinky_dynamic.npz",
            "R5_backhand_pinky_dynamic",
            bridge_frames=0,
        )
        created.append(m5)
    else:
        print(f"[WARN] Backhand dynamic recording not found (skipping R5): {dynamic_path}")

    print(f"[prepare-segments] Generated {len(created)} standardized clips in {clips_dir}:")
    for m in created:
        print(
            f"  - {m['clip_name']}.npz: {m['n_frames']} frames "
            f"(valid={m['n_valid_frames']}, backhand={m.get('backhand_frames', 0)}, "
            f"dur={m['duration_s']}s, stages={m['stage_names']})"
        )
    return 0


# ---------------------------------------------------------------------------
# Unified MORLA Retargeting Method Runner (100% Parity with MORLA Web 8080)
# ---------------------------------------------------------------------------

class MORLAMethodRunner:
    """Runs DexPilot, GeoRT, or CausalGeoRT (V1/V2/V3/V3.5/V3.6/V3.7 + online ablations) identically to MORLA Web 8080."""

    def __init__(
        self,
        method: str,
        side: str = "right",
        checkpoint: Optional[str] = None,
        ckpt_dir: Path = DEFAULT_CKPT_DIR,
        use_safety: Optional[bool] = None,
        use_sightline: Optional[bool] = None,
        thumb_remap: Optional[bool] = None,
    ) -> None:
        self.method = method.strip().lower()
        self.side = side.strip().lower()
        if self.side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")

        import torch
        torch.set_num_threads(1)

        from xhand_retargeting.preprocess import (
            preprocess_xhand_geort_landmarks,
            preprocess_xhand_landmarks,
        )
        self._pre_geort = preprocess_xhand_geort_landmarks
        self._pre_dexpilot = preprocess_xhand_landmarks

        self.lower = RIGHT_LIMITS_LOWER.copy()
        self.upper = RIGHT_LIMITS_UPPER.copy()
        if self.side == "left":
            # Left index_bend_joint hardware limit is mirrored [-0.2967, +0.0873]
            self.lower[3] = -0.29670597
            self.upper[3] = 0.08726646
        self.index_bend_sign = -1.0 if self.side == "right" else 1.0
        self.checkpoint_used = ""
        self.backend_kind = ""
        self.outputs_hardware_index_bend = False
        self.default_thumb_fix = False
        self.use_safety = True
        self.use_sightline = True
        self.thumb_remap = True
        self.retargeter: Any = None
        self._prefix = f"{self.side}_hand_"

        if self.method == "dexpilot":
            import yaml
            from dex_retargeting.retargeting_config import RetargetingConfig
            from morla_core.resource_locator import resolve_package_resource, resolve_plugin_resource

            cfg_path = resolve_package_resource("xhand_retargeting", f"config/xhand_{self.side}_dexpilot.yml")
            cfg = yaml.safe_load(cfg_path.read_text())["retargeting"]
            cfg["urdf_path"] = str(resolve_plugin_resource("xhand_description", f"urdf/xhand/xhand_{self.side}.urdf"))
            self.retargeter = RetargetingConfig.from_dict(cfg).build()
            self.backend_kind = "dexpilot"
            self.default_thumb_fix = True
            self.checkpoint_used = str(cfg_path)
        elif self.method == "geort":
            from xhand_retargeting.geort_backend import XHandGeoRTBackend

            self.retargeter = XHandGeoRTBackend(side=self.side, device="cpu")
            self.backend_kind = "geort"
            self.checkpoint_used = str(getattr(self.retargeter, "model_path", "geort_default"))
        elif self.method.startswith("causal") or checkpoint is not None:
            from xhand_retargeting.causal_geort_backend import XHandCausalGeoRTBackend

            ckpt_path: Optional[Path] = Path(checkpoint).expanduser() if checkpoint else None
            use_safety_eff = True
            use_sightline_eff = True
            thumb_remap_eff = True

            if ckpt_path is None:
                if self.method in _HISTORICAL_CKPT_PREFIX:
                    prefix_tag = _HISTORICAL_CKPT_PREFIX[self.method]
                    ckpt_path = ckpt_dir / f"{prefix_tag}_{self.side}.pth"
                    if self.method.endswith("_nosafety"):
                        use_safety_eff = False
                    elif self.method.endswith("_nosightline"):
                        use_sightline_eff = False
                    elif self.method.endswith("_noremap"):
                        thumb_remap_eff = False
                elif self.method in ("causal_v4", "causal_geort"):
                    ckpt_path = None  # MORLA default installed V4-Full checkpoint
                elif self.method == "causal_v4_nosafety":
                    ckpt_path = None
                    use_safety_eff = False
                elif self.method == "causal_v4_nosightline":
                    ckpt_path = None
                    use_sightline_eff = False
                elif self.method == "causal_v4_noremap":
                    ckpt_path = None
                    thumb_remap_eff = False
                else:
                    raise ValueError(f"Unknown method: {self.method!r}")

            if use_safety is not None:
                use_safety_eff = bool(use_safety)
            if use_sightline is not None:
                use_sightline_eff = bool(use_sightline)
            if thumb_remap is not None:
                thumb_remap_eff = bool(thumb_remap)

            if ckpt_path is not None and not ckpt_path.exists():
                raise FileNotFoundError(f"Checkpoint not found for {self.method}: {ckpt_path}")

            self.use_safety = use_safety_eff
            self.use_sightline = use_sightline_eff
            self.thumb_remap = thumb_remap_eff

            self.retargeter = XHandCausalGeoRTBackend(
                side=self.side,
                checkpoint_path=ckpt_path,
                device="cpu",
                use_safety=self.use_safety,
                thumb_remap=self.thumb_remap,
                use_sightline=self.use_sightline,
                enable_ros_pose_listener=False,
            )
            self.backend_kind = "causal_geort"
            self.outputs_hardware_index_bend = bool(
                getattr(self.retargeter, "outputs_hardware_index_bend", False)
            )
            self.checkpoint_used = str(self.retargeter.checkpoint_path)
        else:
            raise ValueError(
                f"Unsupported method {self.method!r}. Expected one of: "
                "dexpilot, geort, causal_v1, causal_v2, causal_v3, causal_v35, causal_v36, "
                "causal_v37, causal_v4, causal_v4_nosafety, causal_v4_nosightline, causal_v4_noremap"
            )

    def reset(self) -> None:
        if hasattr(self.retargeter, "reset"):
            self.retargeter.reset()

    def step(
        self,
        raw_unity: np.ndarray,
        *,
        wrist_pose: Optional[np.ndarray] = None,
        head_pose: Optional[np.ndarray] = None,
        c_view: Optional[float] = None,
        dt: float = 0.0113,
    ) -> Tuple[np.ndarray, np.ndarray, float, Dict[str, Any]]:
        """Run one retargeting step -> (q_hw_12, kpts_canon_21x3, infer_ms, diag)."""
        t0 = time.perf_counter()
        raw = np.asarray(raw_unity, dtype=np.float64)
        kpts_canon = self._pre_geort(raw, self.side)

        if self.backend_kind == "dexpilot":
            pts = self._pre_dexpilot(raw, self.side, "legacy_xhand_pinky")
            opt = self.retargeter.optimizer
            indices = opt.target_link_human_indices
            refs = pts[indices, :] if opt.retargeting_type == "POSITION" else pts[indices[1, :], :] - pts[indices[0, :], :]
            raw_out = np.asarray(self.retargeter.retarget(refs), dtype=np.float64)
            pts_for_thumb_fix = pts
            diag: Dict[str, Any] = {}
        elif self.backend_kind == "geort":
            raw_out = np.asarray(self.retargeter.retarget(kpts_canon), dtype=np.float64)
            pts_for_thumb_fix = kpts_canon
            diag = {}
        else:
            if self.use_sightline:
                wp_in = wrist_pose if (wrist_pose is not None and np.all(np.isfinite(wrist_pose))) else None
                hp_in = head_pose if (head_pose is not None and np.all(np.isfinite(head_pose))) else None
                cv_in = float(c_view) if (c_view is not None and math.isfinite(float(c_view))) else None
            else:
                # True sightline ablation: hide 3D headset/wrist pose AND palm_view_cos completely
                wp_in = None
                hp_in = None
                cv_in = None
            raw_out = np.asarray(
                self.retargeter.retarget(
                    kpts_canon,
                    raw_unity=raw if self.use_sightline else None,
                    wrist_pose=wp_in,
                    head_pose=hp_in,
                    c_view=cv_in,
                    dt=dt,
                ),
                dtype=np.float64,
            )
            pts_for_thumb_fix = kpts_canon
            diag = dict(getattr(self.retargeter, "last_diagnostics", {}) or {})

        names = list(map(str, self.retargeter.joint_names))
        lookup = dict(zip(names, raw_out))
        q = np.array([float(lookup[self._prefix + nm]) for nm in HAND_JOINT_NAMES], dtype=np.float64)
        if not self.outputs_hardware_index_bend:
            q[3] *= self.index_bend_sign
        if self.default_thumb_fix:
            mcp, ip, tip = pts_for_thumb_fix[2], pts_for_thumb_fix[3], pts_for_thumb_fix[4]
            denom = max(float(np.linalg.norm(ip - mcp) + np.linalg.norm(tip - ip)), 0.001)
            straightness = float(np.linalg.norm(tip - mcp)) / denom
            if straightness > 0.85:
                q[2] *= 1.0 - (straightness - 0.85) / 0.15 * 0.3
        q = np.clip(q, self.lower, self.upper)
        infer_ms = (time.perf_counter() - t0) * 1000.0
        return q, np.asarray(kpts_canon, dtype=np.float64), infer_ms, diag


# ---------------------------------------------------------------------------
# ROS 2 Hardware Telemetry Subscriber & Playback Lease Publisher
# ---------------------------------------------------------------------------

def _reorder_joint_state(names: Sequence[str], values: Sequence[float], side: str) -> Optional[np.ndarray]:
    prefix = f"{side}_hand_"
    clean = [str(n)[len(prefix):] if str(n).startswith(prefix) else str(n) for n in names]
    if len(clean) != len(values):
        return None
    lookup = dict(zip(clean, values))
    if any(nm not in lookup for nm in HAND_JOINT_NAMES):
        return None
    return np.array([float(lookup[nm]) for nm in HAND_JOINT_NAMES], dtype=np.float64)


class XHandRosBridge:
    """Thread-safe ROS 2 bridge for XHand telemetry capture (+ optional playback publishing)."""

    def __init__(
        self,
        side: str = "right",
        hand_id: int = 0,
        enable_publish: bool = False,
        use_lease: bool = True,
        subscribe_quest: bool = False,
        subscribe_commands: bool = False,
        native_state_topic: Optional[str] = None,
    ) -> None:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String

        self._rclpy = rclpy
        self._JointState = JointState
        self._String = String
        self.side = side
        self.hand_id = int(hand_id)
        self.enable_publish = bool(enable_publish)
        self.use_lease = bool(use_lease)

        if not rclpy.ok():
            rclpy.init()
        ts_tag = int(time.time() * 1000) % 100000
        self.node = Node(f"xhand_ch3_eval_{side}_{ts_tag}")
        self._lock = threading.Lock()

        # Latest measured state
        self.q_meas: Optional[np.ndarray] = None
        self.effort_ma: Optional[np.ndarray] = None
        self.temperature: Optional[np.ndarray] = None
        self.error_code: Optional[np.ndarray] = None
        self.tactile_force: Optional[np.ndarray] = None
        self.state_mono_ns: int = 0
        self.native_state_count: int = 0
        self.std_state_count: int = 0

        # High-rate hardware stream buffer (active only when recording_hw=True)
        self.recording_hw: bool = False
        self.hw_mono_ns: List[int] = []
        self.hw_stamp_ns: List[int] = []
        self.hw_q_meas: List[np.ndarray] = []
        self.hw_effort_ma: List[np.ndarray] = []
        self.hw_tactile_force: List[np.ndarray] = []

        # Live Quest / command capture (for record-live)
        self.latest_cmd: Optional[np.ndarray] = None
        self.latest_cmd_mono_ns: int = 0
        self.cmd_count: int = 0
        self.latest_head_pose: Optional[np.ndarray] = None
        self.latest_wrist_pose: Optional[np.ndarray] = None
        self.latest_raw_unity: Optional[np.ndarray] = None
        self.quest_count: int = 0
        self.live_recording: bool = False
        self.live_frames: List[Dict[str, Any]] = []

        best_effort_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        # Standard JointState feedback (works in both MuJoCo sim & real adapter)
        self.node.create_subscription(
            JointState, f"/{side}_hand/joint_states", self._on_std_state, 10
        )
        # Native XHandStateArray feedback (real motor current mA, temperature, tactile force!).
        # Supports BOTH legacy `/{side}_hand/driver/xhand_state` AND MORLA session-prefixed
        # `/morla_sessions/<sid>/<did>/{side}_hand/native/state` via live ROS graph discovery!
        self._best_effort_qos = best_effort_qos
        self._has_native_type = False
        self._native_msg_type = None
        self._native_subs: Dict[str, Any] = {}
        self.native_topics_subscribed: List[str] = []
        self.active_native_topic: str = ""
        self._cmd_subs: Dict[str, Any] = {}
        self._extra_cmd_pubs: Dict[str, Any] = {}
        self.active_cmd_topic: str = f"/{side}_hand/joint_commands"
        if subscribe_commands:
            self._subscribe_cmd_topic(f"/{side}_hand/joint_commands")
        try:
            from xhand_control_interfaces.msg import XHandStateArray

            self._has_native_type = True
            self._native_msg_type = XHandStateArray
            initial_topics = [f"/{side}_hand/driver/xhand_state"]
            if native_state_topic:
                initial_topics.insert(0, str(native_state_topic).strip())
            for tname in initial_topics:
                self._subscribe_native_topic(tname)
            self._discover_native_topics()
            self._discovery_timer = self.node.create_timer(1.0, self._discover_native_topics)
        except ImportError:
            self._discovery_timer = None

        if subscribe_quest:
            self.node.create_subscription(
                String, f"/quest3/{side}_teleop_events", self._on_teleop_event, 10
            )
            self.node.create_subscription(
                PoseStamped, "/quest3/head_pose", self._on_head_pose, best_effort_qos
            )
            self.node.create_subscription(
                PoseStamped, f"/quest3/{side}_wrist_pose", self._on_wrist_pose, best_effort_qos
            )

        self._cmd_pub = None
        self._lease_pub = None
        self._lease_epoch = f"ch3_replay_{int(time.time())}"
        self._lease_seq = 0
        self._lease_active = False
        if self.enable_publish:
            self._cmd_pub = self.node.create_publisher(JointState, f"/{side}_hand/joint_commands", 1)
            self._discover_session_command_topics()
            if self.use_lease:
                lease_qos = QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
                self._lease_pub = self.node.create_publisher(String, "/policy_inference/state", lease_qos)

        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._stop_ev = threading.Event()
        self._spin_thread = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin_thread.start()

    def _spin_loop(self) -> None:
        while not self._stop_ev.is_set() and self._rclpy.ok():
            try:
                self._executor.spin_once(timeout_sec=0.01)
            except Exception:
                time.sleep(0.01)

    def _on_std_state(self, msg: Any) -> None:
        q = _reorder_joint_state(msg.name, msg.position, self.side)
        if q is None:
            return
        now_ns = time.monotonic_ns()
        stamp_ns = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
        with self._lock:
            self.std_state_count += 1
            # Prefer native state for high-rate recording if native stream is active
            if self.native_state_count == 0:
                self.q_meas = q
                self.state_mono_ns = now_ns
                if self.recording_hw:
                    self.hw_mono_ns.append(now_ns)
                    self.hw_stamp_ns.append(stamp_ns)
                    self.hw_q_meas.append(q.copy())
                    self.hw_effort_ma.append(np.full((12,), np.nan, dtype=np.float64))
                    self.hw_tactile_force.append(np.full((5, 3), np.nan, dtype=np.float64))

    def _subscribe_native_topic(self, topic_name: str) -> None:
        if not self._has_native_type or not topic_name or topic_name in self._native_subs:
            return
        sub = self.node.create_subscription(
            self._native_msg_type,
            topic_name,
            lambda msg, tn=topic_name: self._on_native_state(msg, tn),
            self._best_effort_qos,
        )
        self._native_subs[topic_name] = sub
        self.native_topics_subscribed.append(topic_name)

    def _subscribe_cmd_topic(self, topic_name: str) -> None:
        if not topic_name or topic_name in self._cmd_subs:
            return
        self._cmd_subs[topic_name] = self.node.create_subscription(
            self._JointState, topic_name, self._on_cmd, 10
        )

    def _discover_session_command_topics(self) -> None:
        """Auto-discover MORLA session-prefixed `*/{side}_hand/command` JointState topics."""
        try:
            topics = self.node.get_topic_names_and_types()
        except Exception:
            return
        suffix = f"/{self.side}_hand/command"
        for tname, ttypes in topics:
            if not tname.endswith(suffix):
                continue
            if not any("JointState" in tt for tt in ttypes):
                continue
            if self._cmd_subs and tname not in self._cmd_subs:
                self._subscribe_cmd_topic(tname)
                print(f"[CH3 Eval] Auto-discovered session command topic (sub): {tname}")
            if self.enable_publish and tname not in self._extra_cmd_pubs:
                self._extra_cmd_pubs[tname] = self.node.create_publisher(self._JointState, tname, 1)
                self.active_cmd_topic = tname
                print(f"[CH3 Eval] Auto-discovered session command topic (pub): {tname}")

    def _discover_native_topics(self) -> None:
        """Auto-discover session-namespaced XHandStateArray topics (e.g. /morla_sessions/.../{side}_hand/native/state)."""
        self._discover_session_command_topics()
        if not self._has_native_type:
            return
        try:
            topics = self.node.get_topic_names_and_types()
        except Exception:
            return
        side_token = f"/{self.side}_hand/"
        for tname, ttypes in topics:
            if tname in self._native_subs:
                continue
            if any("XHandStateArray" in tt for tt in ttypes) and (side_token in tname or tname.endswith("/native/state")):
                self._subscribe_native_topic(tname)
                print(f"[CH3 Eval] Auto-discovered native XHand state topic: {tname}")

    def _on_native_state(self, msg: Any, topic_name: str = "") -> None:
        ids = [int(v) for v in msg.hand_id]
        if self.hand_id in ids:
            idx = ids.index(self.hand_id)
        elif len(msg.hand_states) == 1:
            idx = 0
        else:
            return
        hs = msg.hand_states[idx]
        q = _reorder_joint_state(hs.name, hs.position, self.side)
        if q is None:
            return
        eff = _reorder_joint_state(hs.name, hs.effort, self.side) if len(hs.effort) == len(hs.name) else np.full((12,), np.nan)
        temp = _reorder_joint_state(hs.name, hs.temperature, self.side) if len(hs.temperature) == len(hs.name) else np.full((12,), np.nan)
        err = _reorder_joint_state(hs.name, hs.error_code, self.side) if len(hs.error_code) == len(hs.name) else np.zeros((12,))

        tac = np.full((5, 3), np.nan, dtype=np.float64)
        if idx < len(msg.sensor_states):
            fs_list = msg.sensor_states[idx].finger_sensor_states
            for fi in range(min(5, len(fs_list))):
                cf = fs_list[fi].calc_force
                tac[fi, 0] = float(cf.x)
                tac[fi, 1] = float(cf.y)
                tac[fi, 2] = float(cf.z)

        now_ns = time.monotonic_ns()
        stamp_ns = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
        with self._lock:
            self.native_state_count += 1
            if topic_name:
                self.active_native_topic = topic_name
            self.q_meas = q
            self.effort_ma = eff
            self.temperature = temp
            self.error_code = err
            self.tactile_force = tac
            self.state_mono_ns = now_ns
            if self.recording_hw:
                self.hw_mono_ns.append(now_ns)
                self.hw_stamp_ns.append(stamp_ns)
                self.hw_q_meas.append(q.copy())
                self.hw_effort_ma.append(eff.copy() if eff is not None else np.full((12,), np.nan))
                self.hw_tactile_force.append(tac.copy())

    def _on_cmd(self, msg: Any) -> None:
        q = _reorder_joint_state(msg.name, msg.position, self.side)
        if q is None:
            return
        now_ns = time.monotonic_ns()
        with self._lock:
            self.latest_cmd = q
            self.latest_cmd_mono_ns = now_ns
            self.cmd_count += 1
            if self.live_recording:
                self.live_frames.append(
                    {
                        "mono_ns": now_ns,
                        "q_cmd": q.copy(),
                        "q_meas": self.q_meas.copy() if self.q_meas is not None else np.full((12,), np.nan),
                        "effort_ma": self.effort_ma.copy() if self.effort_ma is not None else np.full((12,), np.nan),
                        "tactile_force": self.tactile_force.copy() if self.tactile_force is not None else np.full((5, 3), np.nan),
                        "raw_unity": self.latest_raw_unity.copy() if self.latest_raw_unity is not None else np.full((21, 3), np.nan),
                        "wrist_pose": self.latest_wrist_pose.copy() if self.latest_wrist_pose is not None else np.full((7,), np.nan),
                        "head_pose": self.latest_head_pose.copy() if self.latest_head_pose is not None else np.full((7,), np.nan),
                        "state_mono_ns": self.state_mono_ns,
                    }
                )

    def _on_teleop_event(self, msg: Any) -> None:
        try:
            payload = json.loads(msg.data)
            fields = payload.get("fields", payload)
            lm = fields.get("landmarks", {}).get("values") if isinstance(fields, dict) else None
            pose = fields.get("pose", {}).get("values") if isinstance(fields, dict) else None
            with self._lock:
                self.quest_count += 1
                if lm is not None:
                    arr = np.asarray(lm, dtype=np.float64).reshape(21, 3)
                    if np.isfinite(arr).all():
                        self.latest_raw_unity = arr
                if pose is not None and len(pose) == 7:
                    parr = np.asarray(pose, dtype=np.float64)
                    if np.isfinite(parr).all():
                        self.latest_wrist_pose = parr
        except Exception:
            pass

    def _on_head_pose(self, msg: Any) -> None:
        p = msg.pose.position
        o = msg.pose.orientation
        arr = np.array([p.x, p.y, p.z, o.x, o.y, o.z, o.w], dtype=np.float64)
        if np.isfinite(arr).all():
            with self._lock:
                self.latest_head_pose = arr

    def _on_wrist_pose(self, msg: Any) -> None:
        p = msg.pose.position
        o = msg.pose.orientation
        arr = np.array([p.x, p.y, p.z, o.x, o.y, o.z, o.w], dtype=np.float64)
        if np.isfinite(arr).all():
            with self._lock:
                self.latest_wrist_pose = arr

    def wait_for_state(self, timeout_s: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                if self.q_meas is not None:
                    return True
            time.sleep(0.02)
        return False

    def snapshot_state(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray], int]:
        with self._lock:
            return (
                None if self.q_meas is None else self.q_meas.copy(),
                None if self.effort_ma is None else self.effort_ma.copy(),
                None if self.temperature is None else self.temperature.copy(),
                None if self.error_code is None else self.error_code.copy(),
                None if self.tactile_force is None else self.tactile_force.copy(),
                int(self.state_mono_ns),
            )

    def start_hw_recording(self) -> None:
        with self._lock:
            self.hw_mono_ns.clear()
            self.hw_stamp_ns.clear()
            self.hw_q_meas.clear()
            self.hw_effort_ma.clear()
            self.hw_tactile_force.clear()
            self.recording_hw = True

    def stop_hw_recording(self) -> Dict[str, np.ndarray]:
        with self._lock:
            self.recording_hw = False
            n = len(self.hw_mono_ns)
            if n == 0:
                return {
                    "hw_mono_ns": np.zeros((0,), dtype=np.int64),
                    "hw_stamp_ns": np.zeros((0,), dtype=np.int64),
                    "hw_q_meas": np.zeros((0, 12), dtype=np.float64),
                    "hw_effort_ma": np.zeros((0, 12), dtype=np.float64),
                    "hw_tactile_force": np.zeros((0, 5, 3), dtype=np.float64),
                }
            return {
                "hw_mono_ns": np.asarray(self.hw_mono_ns, dtype=np.int64),
                "hw_stamp_ns": np.asarray(self.hw_stamp_ns, dtype=np.int64),
                "hw_q_meas": np.stack(self.hw_q_meas, axis=0),
                "hw_effort_ma": np.stack(self.hw_effort_ma, axis=0),
                "hw_tactile_force": np.stack(self.hw_tactile_force, axis=0),
            }

    def publish_lease(self, activity: Optional[str]) -> None:
        if self._lease_pub is None:
            return
        self._lease_seq += 1
        payload = {
            "activity": activity,
            "epoch": self._lease_epoch,
            "sequence": self._lease_seq,
            "sent_at": time.time(),
            "takeover_pending": False,
            "policy_start_pending": False,
        }
        if activity == "playback" and not self._lease_active:
            payload["transition_id"] = f"{self._lease_epoch}_{self._lease_seq}"
            self._lease_active = True
        if activity is None:
            self._lease_active = False
        self._lease_pub.publish(self._String(data=json.dumps(payload, separators=(",", ":"))))

    def publish_command(self, q_12: np.ndarray) -> int:
        now_ns = time.monotonic_ns()
        if self._cmd_pub is None and not self._extra_cmd_pubs:
            return now_ns
        msg = self._JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = list(HAND_JOINT_NAMES)
        msg.position = [float(v) for v in q_12]
        if self._extra_cmd_pubs:
            for pub in self._extra_cmd_pubs.values():
                pub.publish(msg)
        elif self._cmd_pub is not None:
            self._cmd_pub.publish(msg)
        return now_ns

    def close(self) -> None:
        try:
            if self._lease_pub is not None:
                self.publish_lease(None)
                time.sleep(0.05)
        except Exception:
            pass
        self._stop_ev.set()
        self._spin_thread.join(timeout=1.0)
        try:
            self._executor.remove_node(self.node)
            self.node.destroy_node()
        except Exception:
            pass


# ---------------------------------------------------------------------------
# Subcommand 2: replay (Paired Open-Loop Real / Sim / Dry-Run)
# ---------------------------------------------------------------------------

def _ramp_publish(
    bridge: XHandRosBridge,
    q_from: np.ndarray,
    q_to: np.ndarray,
    duration_s: float,
    hz: float = 60.0,
    stop_flag: Optional[Dict[str, bool]] = None,
) -> None:
    if duration_s <= 0.0:
        bridge.publish_command(q_to)
        return
    steps = max(2, int(round(duration_s * hz)))
    dt = duration_s / steps
    last_lease = time.monotonic()
    for i in range(1, steps + 1):
        if stop_flag and stop_flag.get("stop"):
            break
        w = 0.5 * (1.0 - math.cos(math.pi * i / steps))
        q = (1.0 - w) * q_from + w * q_to
        if time.monotonic() - last_lease > 0.35:
            bridge.publish_lease("playback")
            last_lease = time.monotonic()
        bridge.publish_command(q)
        time.sleep(dt)


def _run_single_replay(
    clip_path: Path,
    method: str,
    args: argparse.Namespace,
) -> Path:
    data = np.load(str(clip_path), allow_pickle=True)
    meta_in = json.loads(str(data["meta_json"].item())) if "meta_json" in data.files else {}
    clip_name = str(meta_in.get("clip_name", clip_path.stem))
    side = args.side or str(meta_in.get("side", "right"))

    raw_all = np.asarray(data["raw_unity_landmarks"], dtype=np.float64)
    n_total = raw_all.shape[0]
    if args.max_frames and args.max_frames > 0:
        n = min(n_total, int(args.max_frames))
    else:
        n = n_total

    wp_all = (
        np.asarray(data["wrist_pose"][:n], dtype=np.float64)
        if "wrist_pose" in data.files
        else np.full((n, 7), np.nan)
    )
    hp_all = (
        np.asarray(data["head_pose"][:n], dtype=np.float64)
        if "head_pose" in data.files
        else np.full((n, 7), np.nan)
    )
    cv_all = (
        np.asarray(data["palm_view_cos"][:n], dtype=np.float64)
        if "palm_view_cos" in data.files
        else np.full((n,), np.nan)
    )
    dt_ms_all = (
        np.asarray(data["dt_ms"][:n], dtype=np.float64)
        if "dt_ms" in data.files
        else np.full((n,), 11.3)
    )
    stage_ids = (
        np.asarray(data["stage_ids"][:n], dtype=np.int32)
        if "stage_ids" in data.files
        else np.zeros((n,), dtype=np.int32)
    )
    stage_names = (
        np.asarray(data["stage_names"])
        if "stage_names" in data.files
        else np.asarray(["clip"])
    )
    is_bridge = (
        np.asarray(data["is_bridge"][:n], dtype=bool)
        if "is_bridge" in data.files
        else np.zeros((n,), dtype=bool)
    )

    label = args.label or method
    print(f"\n[replay] Loading method={label} (side={side}) for clip={clip_name} ({n} frames)...")
    runner = MORLAMethodRunner(
        method=method,
        side=side,
        checkpoint=args.checkpoint,
        ckpt_dir=Path(args.ckpt_dir).expanduser(),
        use_safety=False if getattr(args, "no_safety", False) else None,
        use_sightline=False if getattr(args, "no_sightline", False) else None,
        thumb_remap=False if getattr(args, "no_thumb_remap", False) else None,
    )
    print(
        f"[replay] Backend={runner.backend_kind}, ckpt={runner.checkpoint_used}, "
        f"hw_idx={runner.outputs_hardware_index_bend}, safety={runner.use_safety}, "
        f"sightline={runner.use_sightline}, remap={runner.thumb_remap}"
    )

    # Warm up 3 steps (JIT/cache warm-up) then reset state cleanly
    for wi in range(min(3, n)):
        runner.step(raw_all[wi], wrist_pose=wp_all[wi], head_pose=hp_all[wi], c_view=cv_all[wi], dt=0.0113)
    runner.reset()

    # Pre-allocate logs
    kpts_canon_log = np.zeros((n, 21, 3), dtype=np.float64)
    q_cmd_log = np.zeros((n, 12), dtype=np.float64)
    infer_ms_log = np.zeros((n,), dtype=np.float64)
    cmd_mono_ns_log = np.zeros((n,), dtype=np.int64)
    q_meas_log = np.full((n, 12), np.nan, dtype=np.float64)
    effort_log = np.full((n, 12), np.nan, dtype=np.float64)
    temp_log = np.full((n, 12), np.nan, dtype=np.float64)
    err_log = np.full((n, 12), np.nan, dtype=np.float64)
    tac_log = np.full((n, 5, 3), np.nan, dtype=np.float64)
    state_mono_ns_log = np.zeros((n,), dtype=np.int64)

    u_ray_log = np.full((n, 5), np.nan, dtype=np.float64)
    u_thumb_log = np.full((n, 5), np.nan, dtype=np.float64)
    u_freeze_log = np.full((n, 5), np.nan, dtype=np.float64)
    u_flicker_log = np.full((n, 5), np.nan, dtype=np.float64)
    vis_log = np.full((n, 5), np.nan, dtype=np.float64)
    pinch_prob_log = np.full((n, 4), np.nan, dtype=np.float64)

    bridge: Optional[XHandRosBridge] = None
    hw_stream: Dict[str, np.ndarray] = {
        "hw_mono_ns": np.zeros((0,), dtype=np.int64),
        "hw_stamp_ns": np.zeros((0,), dtype=np.int64),
        "hw_q_meas": np.zeros((0, 12), dtype=np.float64),
        "hw_effort_ma": np.zeros((0, 12), dtype=np.float64),
        "hw_tactile_force": np.zeros((0, 5, 3), dtype=np.float64),
    }

    stop_flag = {"stop": False}
    prev_sigint = signal.getsignal(signal.SIGINT)

    def _on_sigint(signum: int, frame: Any) -> None:
        print("\n[replay] Ctrl+C detected — halting replay and ramping to safe neutral pose...")
        stop_flag["stop"] = True

    signal.signal(signal.SIGINT, _on_sigint)
    run_mode = "dry_run" if args.dry_run else "real"
    executed = 0
    overcurrent_warns = 0

    try:
        if not args.dry_run:
            bridge = XHandRosBridge(
                side=side,
                hand_id=args.hand_id,
                enable_publish=True,
                use_lease=not args.no_lease,
                native_state_topic=args.native_state_topic,
            )
            print(f"[replay] Waiting up to {args.wait_state_s:.1f}s for live XHand state feedback...")
            if not bridge.wait_for_state(timeout_s=args.wait_state_s):
                raise RuntimeError(
                    f"No feedback received on /{side}_hand/joint_states or /{side}_hand/driver/xhand_state! "
                    "Please start the XHand workcell in http://127.0.0.1:8080 first (leave teleop paused)."
                )
            # Wait briefly (up to 0.35s) for native XHandStateArray discovery if only std_state arrived first
            if bridge.native_state_count == 0:
                t_nat = time.monotonic() + 0.35
                while time.monotonic() < t_nat and bridge.native_state_count == 0:
                    bridge._discover_native_topics()
                    time.sleep(0.03)
            run_mode = "real" if bridge.native_state_count > 0 else "sim"
            print(
                f"[replay] Connected! Feedback mode={run_mode} "
                f"(native={bridge.native_state_count} [{bridge.active_native_topic or 'none'}], std={bridge.std_state_count})"
            )

            # Peek frame 0 command without advancing filter state, then reset cleanly
            q0_peek, _, _, _ = runner.step(
                raw_all[0], wrist_pose=wp_all[0], head_pose=hp_all[0], c_view=cv_all[0], dt=0.0113
            )
            runner.reset()

            q_cur, _, _, _, _, _ = bridge.snapshot_state()
            assert q_cur is not None
            bridge.publish_lease("playback")
            time.sleep(0.15)
            print(f"[replay] Smooth cosine ramp-in ({args.ramp_s:.1f}s) from current pose -> frame 0...")
            _ramp_publish(bridge, q_cur, q0_peek, duration_s=args.ramp_s, stop_flag=stop_flag)
            bridge.start_hw_recording()

        t_next = time.monotonic()
        last_lease_t = time.monotonic()
        last_log_t = time.monotonic()
        last_q_sent: Optional[np.ndarray] = None
        speed = max(0.1, float(args.speed))

        for i in range(n):
            if stop_flag["stop"]:
                break
            dt_s = float(np.clip(dt_ms_all[i], 5.0, 100.0)) * 1e-3 / speed
            q_cmd, k_can, inf_ms, diag = runner.step(
                raw_all[i],
                wrist_pose=wp_all[i],
                head_pose=hp_all[i],
                c_view=cv_all[i],
                dt=float(np.clip(dt_ms_all[i], 5.0, 100.0)) * 1e-3,
            )

            # Optional safety slew-rate cap (0 = disabled, default uncapped to faithfully measure method)
            if args.max_speed_rad_s > 0.0 and last_q_sent is not None:
                max_step = float(args.max_speed_rad_s) * dt_s
                q_cmd = last_q_sent + np.clip(q_cmd - last_q_sent, -max_step, max_step)
                q_cmd = np.clip(q_cmd, runner.lower, runner.upper)
            last_q_sent = q_cmd

            if bridge is not None:
                now_m = time.monotonic()
                if now_m - last_lease_t > 0.35:
                    bridge.publish_lease("playback")
                    last_lease_t = now_m
                cmd_ns = bridge.publish_command(q_cmd)
                qm, ef, tp, er, tc, st_ns = bridge.snapshot_state()
                if qm is not None:
                    q_meas_log[i] = qm
                if ef is not None:
                    effort_log[i] = ef
                    if float(np.nanmax(np.abs(ef))) > 420.0:
                        overcurrent_warns += 1
                if tp is not None:
                    temp_log[i] = tp
                if er is not None:
                    err_log[i] = er
                if tc is not None:
                    tac_log[i] = tc
                state_mono_ns_log[i] = st_ns
            else:
                cmd_ns = time.monotonic_ns()

            kpts_canon_log[i] = k_can
            q_cmd_log[i] = q_cmd
            infer_ms_log[i] = inf_ms
            cmd_mono_ns_log[i] = cmd_ns

            if diag:
                if diag.get("u_ray") is not None:
                    u_ray_log[i] = np.asarray(diag["u_ray"], dtype=np.float64)
                if diag.get("u_by_thumb") is not None:
                    u_thumb_log[i] = np.asarray(diag["u_by_thumb"], dtype=np.float64)
                if diag.get("u_finger_freeze") is not None:
                    u_freeze_log[i] = np.asarray(diag["u_finger_freeze"], dtype=np.float64)
                if diag.get("u_flicker") is not None:
                    u_flicker_log[i] = np.asarray(diag["u_flicker"], dtype=np.float64)
                if diag.get("visibility") is not None:
                    vis_log[i] = np.asarray(diag["visibility"], dtype=np.float64)
                if diag.get("pinch_prob") is not None:
                    pinch_prob_log[i] = np.asarray(diag["pinch_prob"], dtype=np.float64)

            executed = i + 1

            # Real-time pacing when talking to hardware/sim (dry-run runs at full CPU speed unless --realtime)
            if (not args.dry_run) or args.realtime:
                t_next += dt_s
                rem = t_next - time.monotonic()
                if rem > 0.0:
                    time.sleep(rem)
                elif rem < -0.1:
                    t_next = time.monotonic()

            if time.monotonic() - last_log_t > 5.0:
                last_log_t = time.monotonic()
                pct = 100.0 * executed / n
                eff_s = (
                    f", peak|I|={float(np.nanmax(np.abs(effort_log[:executed]))):.0f}mA"
                    if np.isfinite(effort_log[:executed]).any()
                    else ""
                )
                print(
                    f"  [{label}] {executed}/{n} ({pct:.0f}%) "
                    f"infer={float(np.mean(infer_ms_log[:executed])):.2f}ms{eff_s}"
                )

        if bridge is not None:
            hw_stream = bridge.stop_hw_recording()
            q_end = last_q_sent if last_q_sent is not None else NEUTRAL_OPEN_POSE
            print(f"[replay] Smooth ramp-out ({args.ramp_out_s:.1f}s) -> safe open pose...")
            _ramp_publish(bridge, q_end, NEUTRAL_OPEN_POSE, duration_s=args.ramp_out_s)
            time.sleep(0.15)
    finally:
        signal.signal(signal.SIGINT, prev_sigint)
        if bridge is not None:
            bridge.close()

    # Trim to actually executed frames
    m_exec = max(1, executed)
    if bridge is not None and bridge.native_state_count > 0:
        run_mode = "real"
    eval_root = Path(args.eval_root).expanduser()
    out_dir = eval_root / ("replay_dryrun" if args.dry_run else "replay")
    out_dir.mkdir(parents=True, exist_ok=True)
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = out_dir / f"{clip_name}__{label}__{ts}.npz"

    meta_out = {
        "mode": run_mode,
        "side": side,
        "method": label,
        "backend": runner.backend_kind,
        "checkpoint": runner.checkpoint_used,
        "use_safety": bool(runner.use_safety),
        "use_sightline": bool(runner.use_sightline),
        "thumb_remap": bool(runner.thumb_remap),
        "clip_name": clip_name,
        "clip_path": str(clip_path),
        "joint_names": list(HAND_JOINT_NAMES),
        "n_frames": int(m_exec),
        "speed": float(args.speed),
        "hardware_feedback_present": bool(np.isfinite(q_meas_log[:m_exec]).any()),
        "native_effort_present": bool(np.isfinite(effort_log[:m_exec]).any()),
        "tactile_present": bool(np.isfinite(tac_log[:m_exec]).any()),
        "overcurrent_warns": int(overcurrent_warns),
        "timestamp": ts,
        "hostname": socket.gethostname(),
        "cpu_threads": 1,
    }
    np.savez_compressed(
        str(out_path),
        raw_unity_landmarks=raw_all[:m_exec],
        kpts_canon=kpts_canon_log[:m_exec],
        wrist_pose=wp_all[:m_exec],
        head_pose=hp_all[:m_exec],
        palm_view_cos=cv_all[:m_exec],
        dt_ms=dt_ms_all[:m_exec],
        stage_ids=stage_ids[:m_exec],
        stage_names=stage_names,
        is_bridge=is_bridge[:m_exec],
        q_cmd=q_cmd_log[:m_exec],
        infer_ms=infer_ms_log[:m_exec],
        cmd_mono_ns=cmd_mono_ns_log[:m_exec],
        q_meas=q_meas_log[:m_exec],
        effort_ma=effort_log[:m_exec],
        temperature=temp_log[:m_exec],
        error_code=err_log[:m_exec],
        tactile_force=tac_log[:m_exec],
        state_mono_ns=state_mono_ns_log[:m_exec],
        u_ray=u_ray_log[:m_exec],
        u_by_thumb=u_thumb_log[:m_exec],
        u_finger_freeze=u_freeze_log[:m_exec],
        u_flicker=u_flicker_log[:m_exec],
        vis=vis_log[:m_exec],
        pinch_prob=pinch_prob_log[:m_exec],
        hw_mono_ns=hw_stream["hw_mono_ns"],
        hw_stamp_ns=hw_stream["hw_stamp_ns"],
        hw_q_meas=hw_stream["hw_q_meas"],
        hw_effort_ma=hw_stream["hw_effort_ma"],
        hw_tactile_force=hw_stream["hw_tactile_force"],
        meta_json=np.asarray(json.dumps(meta_out, ensure_ascii=False)),
    )

    # Instant post-run metric preview
    summary = evaluate_replay_npz(out_path)
    print(f"[replay] Saved: {out_path}")
    print(
        f"  Summary [{label} | {summary['eval_source']}]: "
        f"infer={summary['infer_mean_ms']:.2f}ms (p95={summary['infer_p95_ms']:.2f}ms) | "
        f"DFDI={summary['dfdi_p95_deg']:.1f}deg | "
        f"Pinch I/M/R/P={summary['pinch_index_med_mm']:.1f}/{summary['pinch_middle_med_mm']:.1f}/"
        f"{summary['pinch_ring_med_mm']:.1f}/{summary['pinch_pinky_med_mm']:.1f}mm | "
        f"ThumbR2={summary['thumb_rota2_p95_deg']:.1f}deg | IdxAbd={summary['index_abd_range_deg']:.1f}deg | "
        f"Whip(>0.35r)={summary['whip_count_035']} | "
        f"TrackRMSE={summary['track_rmse_deg']:.2f}deg | "
        f"PeakI={summary['effort_peak_ma']:.0f}mA | Lag={summary['human_to_xhand_lag_ms']:.1f}ms"
    )
    if math.isfinite(summary.get("bk_pinch_index_med_mm", float("nan"))) or math.isfinite(summary.get("bk_straight_index_leak_pct", float("nan"))):
        print(
            f"  Backhand [{label}]: Pinch I/M/R/P="
            f"{summary['bk_pinch_index_med_mm']:.1f}/{summary['bk_pinch_middle_med_mm']:.1f}/"
            f"{summary['bk_pinch_ring_med_mm']:.1f}/{summary['bk_pinch_pinky_med_mm']:.1f}mm | "
            f"StraightIdxLeak={summary['bk_straight_index_leak_pct']:.2f}%"
        )
    if math.isfinite(summary.get("r5_pinky_max_deg", float("nan"))):
        print(
            f"  R5 Anti-Chatter [{label}]: ActiveIdx ROM/Max={summary['r5_index_rom_deg']:.1f}/{summary['r5_index_max_deg']:.1f}deg | "
            f"Ring p95-5/Max={summary['r5_ring_p95_5_deg']:.1f}/{summary['r5_ring_max_deg']:.1f}deg (>20°={summary['r5_ring_gt20_pct']:.2f}%) | "
            f"Pinky p95-5/Max={summary['r5_pinky_p95_5_deg']:.1f}/{summary['r5_pinky_max_deg']:.1f}deg (>10°={summary['r5_pinky_gt10_pct']:.2f}%, {summary['r5_pinky_dps']:.1f}°/s)"
        )
    return out_path


def _resolve_clip_paths(input_arg: str, eval_root: Path) -> List[Path]:
    raw_spec = str(input_arg).strip()
    clips_dir = eval_root / "clips"
    if raw_spec.lower() == "all":
        found = sorted(clips_dir.glob("*.npz"))
        if not found:
            raise FileNotFoundError(f"No standardized clips found in {clips_dir}; run prepare-segments first.")
        return found
    paths: List[Path] = []
    for tok in [t.strip() for t in raw_spec.split(",") if t.strip()]:
        p = Path(tok).expanduser()
        if not p.exists():
            cand = clips_dir / (p.name if p.name.endswith(".npz") else f"{p.name}.npz")
            if cand.exists():
                p = cand
            else:
                raise FileNotFoundError(f"Input clip not found: {tok}")
        paths.append(p)
    return paths


def _resolve_methods(method_arg: str, ckpt_dir: Path, side: str) -> List[str]:
    spec = method_arg.strip().lower()
    is_preset = spec in ("all", "all_core", "all_ablation", "all_full")
    if spec in ("all", "all_core"):
        methods = list(ALL_CORE_METHODS)
    elif spec == "all_ablation":
        methods = list(ALL_ABLATION_METHODS)
    elif spec == "all_full":
        methods = list(ALL_FULL_METHODS)
    else:
        methods = [m.strip().lower() for m in spec.split(",") if m.strip()]

    if not is_preset:
        return methods

    filtered: List[str] = []
    for m in methods:
        if m in _HISTORICAL_CKPT_PREFIX:
            tag = _HISTORICAL_CKPT_PREFIX[m]
            ckpt = ckpt_dir / f"{tag}_{side}.pth"
            if not ckpt.exists():
                print(f"[SKIP] {m}: staged checkpoint missing ({ckpt})")
                continue
        filtered.append(m)
    return filtered


def cmd_replay(args: argparse.Namespace) -> int:
    eval_root = Path(args.eval_root).expanduser()
    clip_paths = _resolve_clip_paths(args.input, eval_root)

    if not args.dry_run:
        _apply_ros_domain(args.ros_domain_id)

    ckpt_dir = Path(args.ckpt_dir).expanduser()
    side = args.side or "right"
    methods = _resolve_methods(args.method, ckpt_dir, side)

    run_idx = 0
    for clip_path in clip_paths:
        for m in methods:
            if run_idx > 0 and not args.dry_run and not args.yes:
                ans = input(
                    f"\n>>> Ready for next run [{m}] on {clip_path.name}? Press Enter to run (or 'q' to stop): "
                ).strip().lower()
                if ans == "q":
                    return 0
            _run_single_replay(clip_path, m, args)
            run_idx += 1
    return 0


# ---------------------------------------------------------------------------
# Subcommand 3: record-live (Read-Only Closed-Loop T1-T6 Trial Logger)
# ---------------------------------------------------------------------------

CSV_FIELDS = (
    "trial_id",
    "timestamp",
    "task",
    "method",
    "side",
    "outcome",
    "success",
    "dropped",
    "duration_s",
    "regrasps",
    "track_rmse_deg",
    "mean_effort_ma",
    "peak_effort_ma",
    "overload_360ma_pct",
    "max_tactile_n",
    "q_jerk_rms",
    "n_frames",
    "npz_path",
    "note",
)


def _save_live_trial(
    frames: List[Dict[str, Any]],
    hw_stream: Dict[str, np.ndarray],
    task: str,
    method: str,
    side: str,
    outcome: str,
    regrasps: int,
    note: str,
    eval_root: Path,
) -> Dict[str, Any]:
    out_dir = eval_root / "closed_loop"
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = eval_root / "closed_loop_trials.csv"

    # Determine trial number
    existing_n = 0
    if csv_path.exists():
        with csv_path.open("r", encoding="utf-8", newline="") as f:
            existing_n = sum(1 for _ in csv.DictReader(f))
    trial_num = existing_n + 1
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    trial_id = f"{task}_{method}_T{trial_num:03d}_{ts}"
    npz_path = out_dir / f"{trial_id}.npz"

    n = len(frames)
    if n > 0:
        mono_ns = np.array([fr["mono_ns"] for fr in frames], dtype=np.int64)
        q_cmd = np.stack([fr["q_cmd"] for fr in frames], axis=0)
        q_meas = np.stack([fr["q_meas"] for fr in frames], axis=0)
        eff = np.stack([fr["effort_ma"] for fr in frames], axis=0)
        tac = np.stack([fr["tactile_force"] for fr in frames], axis=0)
        raw_u = np.stack([fr["raw_unity"] for fr in frames], axis=0)
        wp = np.stack([fr["wrist_pose"] for fr in frames], axis=0)
        hp = np.stack([fr["head_pose"] for fr in frames], axis=0)
        st_ns = np.array([fr["state_mono_ns"] for fr in frames], dtype=np.int64)
        dur_s = float((mono_ns[-1] - mono_ns[0]) * 1e-9) if n > 1 else 0.0
    else:
        mono_ns = np.zeros((0,), dtype=np.int64)
        q_cmd = np.zeros((0, 12), dtype=np.float64)
        q_meas = np.zeros((0, 12), dtype=np.float64)
        eff = np.zeros((0, 12), dtype=np.float64)
        tac = np.zeros((0, 5, 3), dtype=np.float64)
        raw_u = np.zeros((0, 21, 3), dtype=np.float64)
        wp = np.zeros((0, 7), dtype=np.float64)
        hp = np.zeros((0, 7), dtype=np.float64)
        st_ns = np.zeros((0,), dtype=np.int64)
        dur_s = 0.0

    # Quick hardware stats for CSV
    track_rmse = float("nan")
    if n > 0 and np.isfinite(q_meas).any():
        valid_m = np.all(np.isfinite(q_meas), axis=1)
        if np.any(valid_m):
            err = q_cmd[valid_m] - q_meas[valid_m]
            track_rmse = float(np.rad2deg(np.sqrt(np.mean(err * err))))

    eff_src = hw_stream["hw_effort_ma"] if hw_stream["hw_effort_ma"].size > 0 and np.isfinite(hw_stream["hw_effort_ma"]).any() else eff
    mean_eff = peak_eff = over_pct = float("nan")
    if eff_src.size > 0 and np.isfinite(eff_src).any():
        ea = np.abs(eff_src[np.all(np.isfinite(eff_src), axis=1)])
        if ea.shape[0] > 0:
            mean_eff = float(np.mean(ea))
            peak_eff = float(np.max(ea))
            over_pct = float(np.mean(np.max(ea, axis=1) > 360.0) * 100.0)

    max_tac = float("nan")
    tac_src = hw_stream["hw_tactile_force"] if hw_stream["hw_tactile_force"].size > 0 and np.isfinite(hw_stream["hw_tactile_force"]).any() else tac
    if tac_src.size > 0 and np.isfinite(tac_src).any():
        fn = np.linalg.norm(np.nan_to_num(tac_src, nan=0.0), axis=-1)
        if float(np.max(fn)) > 1e-6:
            max_tac = float(np.max(fn))

    q_jerk = float("nan")
    if hw_stream["hw_mono_ns"].size > 20:
        from xhand_ch3_metrics import compute_kinematic_derivatives

        t_hw = (hw_stream["hw_mono_ns"].astype(np.float64) - float(hw_stream["hw_mono_ns"][0])) * 1e-9
        q_jerk = compute_kinematic_derivatives(t_hw, hw_stream["hw_q_meas"])["jerk_rms_rad_s3"]

    meta = {
        "mode": "closed_loop_live",
        "trial_id": trial_id,
        "task": task,
        "method": method,
        "side": side,
        "outcome": outcome,
        "regrasps": int(regrasps),
        "note": note,
        "duration_s": dur_s,
        "n_frames": int(n),
        "timestamp": ts,
    }
    np.savez_compressed(
        str(npz_path),
        cmd_mono_ns=mono_ns,
        q_cmd=q_cmd,
        q_meas=q_meas,
        effort_ma=eff,
        tactile_force=tac,
        raw_unity_landmarks=raw_u,
        wrist_pose=wp,
        head_pose=hp,
        state_mono_ns=st_ns,
        hw_mono_ns=hw_stream["hw_mono_ns"],
        hw_stamp_ns=hw_stream["hw_stamp_ns"],
        hw_q_meas=hw_stream["hw_q_meas"],
        hw_effort_ma=hw_stream["hw_effort_ma"],
        hw_tactile_force=hw_stream["hw_tactile_force"],
        meta_json=np.asarray(json.dumps(meta, ensure_ascii=False)),
    )

    row = {
        "trial_id": trial_id,
        "timestamp": ts,
        "task": task,
        "method": method,
        "side": side,
        "outcome": outcome,
        "success": 1 if outcome == "success" else 0,
        "dropped": 1 if outcome == "drop" else 0,
        "duration_s": f"{dur_s:.2f}",
        "regrasps": int(regrasps),
        "track_rmse_deg": f"{track_rmse:.2f}" if math.isfinite(track_rmse) else "",
        "mean_effort_ma": f"{mean_eff:.1f}" if math.isfinite(mean_eff) else "",
        "peak_effort_ma": f"{peak_eff:.0f}" if math.isfinite(peak_eff) else "",
        "overload_360ma_pct": f"{over_pct:.2f}" if math.isfinite(over_pct) else "",
        "max_tactile_n": f"{max_tac:.2f}" if math.isfinite(max_tac) else "",
        "q_jerk_rms": f"{q_jerk:.1f}" if math.isfinite(q_jerk) else "",
        "n_frames": int(n),
        "npz_path": str(npz_path),
        "note": note,
    }
    write_header = not csv_path.exists()
    with csv_path.open("a", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(CSV_FIELDS))
        if write_header:
            writer.writeheader()
        writer.writerow(row)
    return row


def cmd_record_live(args: argparse.Namespace) -> int:
    _apply_ros_domain(args.ros_domain_id)
    side = args.side
    method = args.method.strip().lower()
    task = args.task.strip().upper()
    eval_root = Path(args.eval_root).expanduser()

    bridge = XHandRosBridge(
        side=side,
        hand_id=args.hand_id,
        enable_publish=False,
        subscribe_quest=True,
        subscribe_commands=True,
        native_state_topic=args.native_state_topic,
    )
    print(f"[record-live] Read-only closed-loop logger started (side={side}, method={method}, task={task})")
    if task in TASK_DESCRIPTIONS:
        print(f"  Task guide: {TASK_DESCRIPTIONS[task]}")
    time.sleep(0.6)
    print(
        f"  Live topic check: quest_msgs={bridge.quest_count}, cmd_msgs={bridge.cmd_count}, "
        f"native_state={bridge.native_state_count} ({bridge.active_native_topic or 'none'}), "
        f"std_state={bridge.std_state_count}"
    )

    try:
        if args.non_interactive:
            dur = max(0.5, float(args.duration_s))
            print(f"[record-live] Non-interactive capture for {dur:.1f}s...")
            with bridge._lock:
                bridge.live_frames.clear()
                bridge.live_recording = True
            bridge.start_hw_recording()
            time.sleep(dur)
            with bridge._lock:
                bridge.live_recording = False
                frames = list(bridge.live_frames)
            hw_stream = bridge.stop_hw_recording()
            row = _save_live_trial(
                frames, hw_stream, task, method, side, args.outcome, args.regrasps, args.note, eval_root
            )
            print(f"[record-live] Logged trial {row['trial_id']}: frames={row['n_frames']}, dur={row['duration_s']}s")
            return 0

        trial_idx = 0
        while True:
            trial_idx += 1
            cmd_in = input(
                f"\n[Trial #{trial_idx} | {task} | {method}] Press Enter to START recording "
                f"(or 't' to switch task, 'm' to switch method, 'q' to quit): "
            ).strip().lower()
            if cmd_in == "q":
                break
            if cmd_in == "t":
                new_t = input(f"  Enter task ({', '.join(TASK_DESCRIPTIONS.keys())}): ").strip().upper()
                if new_t:
                    task = new_t
                    if task in TASK_DESCRIPTIONS:
                        print(f"  Task guide: {TASK_DESCRIPTIONS[task]}")
                trial_idx -= 1
                continue
            if cmd_in == "m":
                new_m = input("  Enter method (dexpilot / geort / causal_v3 / causal_v37 / causal_v4): ").strip().lower()
                if new_m:
                    method = new_m
                trial_idx -= 1
                continue

            with bridge._lock:
                bridge.live_frames.clear()
                bridge.live_recording = True
            bridge.start_hw_recording()
            t0 = time.monotonic()
            input("  >>> RECORDING... Press Enter to STOP trial <<<")
            elapsed = time.monotonic() - t0
            with bridge._lock:
                bridge.live_recording = False
                frames = list(bridge.live_frames)
            hw_stream = bridge.stop_hw_recording()

            print(f"  Captured {len(frames)} cmd frames & {len(hw_stream['hw_mono_ns'])} hw states in {elapsed:.1f}s.")
            out_code = input("  Outcome [s=success / f=fail / d=drop / x=discard]: ").strip().lower()
            if out_code == "x":
                print("  Discarded.")
                trial_idx -= 1
                continue
            outcome = {"s": "success", "f": "fail", "d": "drop"}.get(out_code, "fail")
            rg_str = input("  Re-grasps count [Enter=0]: ").strip()
            regrasps = int(rg_str) if rg_str.isdigit() else 0
            note = input("  Optional short note [Enter=none]: ").strip()

            row = _save_live_trial(
                frames, hw_stream, task, method, side, outcome, regrasps, note, eval_root
            )
            print(
                f"  [SAVED] {row['trial_id']} | outcome={outcome} | dur={row['duration_s']}s | "
                f"trackRMSE={row['track_rmse_deg'] or 'N/A'}deg | peakI={row['peak_effort_ma'] or 'N/A'}mA"
            )
    finally:
        bridge.close()
    return 0


# ---------------------------------------------------------------------------
# Subcommand 4: analyze
# ---------------------------------------------------------------------------

def cmd_analyze(args: argparse.Namespace) -> int:
    eval_root = Path(args.eval_root).expanduser()
    replay_dir = Path(args.replay_dir).expanduser() if args.replay_dir else (eval_root / "replay")
    if not replay_dir.exists() or not list(replay_dir.glob("*.npz")):
        dry_dir = eval_root / "replay_dryrun"
        if not args.replay_dir and dry_dir.exists() and list(dry_dir.glob("*.npz")):
            print(f"[analyze] No real replay files in {replay_dir}; using dry-run folder {dry_dir}.")
            replay_dir = dry_dir

    out_dir = Path(args.out_dir).expanduser() if args.out_dir else (eval_root / "reports")
    out_dir.mkdir(parents=True, exist_ok=True)

    npz_files = sorted(replay_dir.glob("*.npz")) if replay_dir.exists() else []
    # Deduplicate to latest timestamp per (clip_name, method) unless --include-all-runs
    selected_files: List[Path] = []
    if args.include_all_runs:
        selected_files = npz_files
    else:
        latest_map: Dict[Tuple[str, str], Path] = {}
        for p in npz_files:
            try:
                d = np.load(str(p), allow_pickle=True)
                meta = json.loads(str(d["meta_json"].item())) if "meta_json" in d.files else {}
                key = (str(meta.get("clip_name", p.stem)), str(meta.get("method", "unknown")))
                latest_map[key] = p
            except Exception as exc:
                print(f"[WARN] Skipping unreadable file {p.name}: {exc}")
        selected_files = [latest_map[k] for k in sorted(latest_map.keys())]

    fk = XHandURDFFK(side=args.side)
    per_clip: List[Dict[str, Any]] = []
    for p in selected_files:
        rec = evaluate_replay_npz(p, fk=fk)
        per_clip.append(rec)

    summary = aggregate_replay_by_method(per_clip)
    csv_path = eval_root / "closed_loop_trials.csv"
    cl_summary = evaluate_closed_loop_csv(csv_path)

    # Write Markdown + LaTeX tables + JSON
    md_33 = render_table_3_3_markdown(summary, per_clip)
    tex_33 = render_table_3_3_latex(summary)
    (out_dir / "table_3_3_real_replay.md").write_text(md_33, encoding="utf-8")
    (out_dir / "table_3_3_real_replay.tex").write_text(tex_33, encoding="utf-8")

    has_bk_or_r5 = any(
        math.isfinite(r.get("bk_pinch_index_med_mm", float("nan")))
        or math.isfinite(r.get("r5_pinky_max_deg", float("nan")))
        for r in summary
    )
    if has_bk_or_r5:
        tex_33b = render_table_3_3b_backhand_latex(summary)
        (out_dir / "table_3_3b_backhand_ablation.tex").write_text(tex_33b, encoding="utf-8")

    md_34 = render_table_3_4_markdown(cl_summary)
    (out_dir / "table_3_4_closed_loop.md").write_text(md_34, encoding="utf-8")
    if cl_summary["by_method"]:
        tex_34 = render_table_3_4_latex(cl_summary)
        (out_dir / "table_3_4_closed_loop.tex").write_text(tex_34, encoding="utf-8")

    payload = {
        "generated_at": datetime.now().isoformat(timespec="seconds"),
        "replay_dir": str(replay_dir),
        "table_3_3_summary": summary,
        "table_3_3_per_clip": per_clip,
        "table_3_4_closed_loop": cl_summary,
    }
    (out_dir / "summary_metrics.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    figs: List[str] = []
    if not args.no_plots and (selected_files or cl_summary["by_method"]):
        figs = generate_figures(selected_files, summary, cl_summary, out_dir, side=args.side)

    print(f"\n[analyze] Reports written to: {out_dir}")
    print(f"  - table_3_3_real_replay.md / .tex ({len(per_clip)} clip-runs, {len(summary)} methods)")
    if has_bk_or_r5:
        print("  - table_3_3b_backhand_ablation.tex (R3 backhand pinch + R5 anti-chatter)")
    print(f"  - table_3_4_closed_loop.md ({len(cl_summary['rows'])} closed-loop trials)")
    print(f"  - summary_metrics.json")
    print(f"  - {len(figs)} publication figures (300-DPI PNG + PDF)")
    print("\n" + md_33)
    return 0


# ---------------------------------------------------------------------------
# Subcommand 5: status
# ---------------------------------------------------------------------------

def cmd_status(args: argparse.Namespace) -> int:
    eval_root = Path(args.eval_root).expanduser()
    clips_dir = eval_root / "clips"
    ckpt_dir = Path(args.ckpt_dir).expanduser()
    replay_dir = eval_root / "replay"
    dry_dir = eval_root / "replay_dryrun"
    csv_path = eval_root / "closed_loop_trials.csv"

    print("=== Chapter 3 Real-Robot Evaluation Status ===")
    print(f"Root: {eval_root}")
    clips = sorted(clips_dir.glob("*.npz")) if clips_dir.exists() else []
    print(f"\n1. Standardized Replay Clips ({len(clips)}):")
    for c in clips:
        d = np.load(str(c), allow_pickle=True)
        meta = json.loads(str(d["meta_json"].item())) if "meta_json" in d.files else {}
        print(f"   - {c.name} ({meta.get('n_frames', '?')} frames, {meta.get('duration_s', '?')}s)")

    print(f"\n2. Staged Historical Checkpoints ({ckpt_dir}):")
    if ckpt_dir.exists():
        for p in sorted(ckpt_dir.glob("*.pth")):
            print(f"   - {p.name} ({p.stat().st_size / 1e6:.2f} MB)")
    else:
        print("   (none staged)")

    def _show_matrix(title: str, folder: Path) -> None:
        files = sorted(folder.glob("*.npz")) if folder.exists() else []
        print(f"\n{title} ({len(files)} files in {folder}):")
        if not files:
            print("   (empty)")
            return
        mat: Dict[str, set] = {}
        for p in files:
            try:
                d = np.load(str(p), allow_pickle=True)
                meta = json.loads(str(d["meta_json"].item())) if "meta_json" in d.files else {}
                mat.setdefault(str(meta.get("clip_name", "?")), set()).add(str(meta.get("method", "?")))
            except Exception:
                pass
        all_seen = set().union(*mat.values()) if mat else set()
        cols = [m for m in METHOD_ORDER if (m in ALL_CORE_METHODS or m in all_seen)]
        cols += sorted(m for m in all_seen if m not in cols)
        for cname, ms in sorted(mat.items()):
            marks = "  ".join(f"[{'x' if m in ms else ' '}] {m}" for m in cols)
            print(f"   {cname:30s} : {marks}")

    _show_matrix("3. Real/Sim Hardware Replay Matrix", replay_dir)
    _show_matrix("4. Offline Dry-Run Replay Matrix", dry_dir)

    cl = evaluate_closed_loop_csv(csv_path)
    print(f"\n5. Closed-Loop T1-T6 Trials ({len(cl['rows'])} logged in {csv_path.name}):")
    for row in cl["by_method"]:
        tstr = "  ".join(
            f"{t}:{row['per_task'][t]['n_success']}/{row['per_task'][t]['n_trials']}"
            if row["per_task"].get(t)
            else f"{t}:0"
            for t in sorted(TASK_NAMES.keys())
        )
        print(f"   {row['method']:12s} : {tstr}  (Overall {row['success_rate_pct']:.1f}%)")
    return 0


# ---------------------------------------------------------------------------
# Argument Parser
# ---------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Chapter 3 XHand Real-Robot Paired Replay & Closed-Loop Evaluation Suite"
    )
    p.add_argument("--eval-root", default=str(DEFAULT_EVAL_ROOT), help="Root data directory for Chapter 3 eval")
    sub = p.add_subparsers(dest="subcommand", required=True)

    # prepare-segments
    sp = sub.add_parser("prepare-segments", help="Build standardized R1-R5 replay clips from Quest 3 recordings")
    sp.add_argument(
        "--clean-npz",
        default=str(DEFAULT_STAGE0_DIR / "quest3_right_20261217_212413_clean_7stages.npz"),
    )
    sp.add_argument(
        "--paired-npz",
        default=str(DEFAULT_STAGE0_DIR / "quest3_right_20261221_174026_paired_flip_13stages.npz"),
    )
    sp.add_argument(
        "--stress-npz",
        default=str(DEFAULT_STAGE0_DIR / "quest3_right_20261217_170743_multi_6stages.npz"),
    )
    sp.add_argument(
        "--dynamic-npz",
        default=str(DEFAULT_STAGE0_DIR / "quest3_right_20261221_230102_F0_warmup.npz"),
    )

    # replay
    rp = sub.add_parser("replay", help="Run paired open-loop replay (real hardware, sim, or --dry-run)")
    rp.add_argument(
        "--input",
        required=True,
        help="Path, short clip name, comma-separated names, or 'all' (e.g. R3_backhand_pinch or all)",
    )
    rp.add_argument(
        "--method",
        default="causal_v4",
        help=(
            "Method or preset: dexpilot | geort | causal_v1 | causal_v2 | causal_v3 | "
            "causal_v35 | causal_v36 | causal_v37 | causal_v4 | causal_v4_nosafety | "
            "causal_v4_nosightline | causal_v4_noremap | all | all_ablation | all_full"
        ),
    )
    rp.add_argument("--checkpoint", default=None, help="Optional custom CausalGeoRT .pth checkpoint path")
    rp.add_argument("--label", default=None, help="Optional custom output label")
    rp.add_argument("--no-safety", action="store_true", help="Disable PerFingerSafetyProjector (online ablation)")
    rp.add_argument("--no-sightline", action="store_true", help="Disable 3D headset/palm-view sightline frontend (online ablation)")
    rp.add_argument("--no-thumb-remap", action="store_true", help="Disable C1 Quest 3 thumb workspace remapper (online ablation)")
    rp.add_argument("--side", default="right", choices=("right", "left"))
    rp.add_argument("--hand-id", type=int, default=0)
    rp.add_argument("--ckpt-dir", default=str(DEFAULT_CKPT_DIR))
    rp.add_argument("--dry-run", action="store_true", help="Offline robot-CPU benchmark (publishes NO ROS commands)")
    rp.add_argument("--realtime", action="store_true", help="Pace dry-run at real-time speed")
    rp.add_argument("--no-lease", action="store_true", help="Skip /policy_inference/state playback lease")
    rp.add_argument("--speed", type=float, default=1.0, help="Playback speed multiplier (default 1.0)")
    rp.add_argument("--ramp-s", type=float, default=1.5, help="Smooth cosine ramp-in seconds (default 1.5)")
    rp.add_argument("--ramp-out-s", type=float, default=1.0, help="Smooth ramp-out to neutral seconds (default 1.0)")
    rp.add_argument("--wait-state-s", type=float, default=5.0, help="Seconds to wait for XHand state feedback")
    rp.add_argument("--max-speed-rad-s", type=float, default=0.0, help="Optional safety slew limit (0=uncapped)")
    rp.add_argument("--max-frames", type=int, default=0, help="Optional frame limit for quick smoke tests")
    rp.add_argument("--native-state-topic", default=None, help="Optional explicit XHandStateArray topic override")
    rp.add_argument("--ros-domain-id", type=int, default=None, help="Override ROS_DOMAIN_ID")
    rp.add_argument("--yes", action="store_true", help="Do not pause between methods in --method all")

    # record-live
    rl = sub.add_parser("record-live", help="Read-only closed-loop T1-T6 trial logger alongside Web 8080")
    rl.add_argument("--method", required=True, help="Active method in Web 8080 (e.g. dexpilot, geort, causal_v3, causal_v37, causal_v4)")
    rl.add_argument("--task", default="T1", help="Task ID: T1..T6")
    rl.add_argument("--side", default="right", choices=("right", "left"))
    rl.add_argument("--hand-id", type=int, default=0)
    rl.add_argument("--native-state-topic", default=None, help="Optional explicit XHandStateArray topic override")
    rl.add_argument("--ros-domain-id", type=int, default=None)
    rl.add_argument("--non-interactive", action="store_true", help="Record fixed duration without interactive prompts")
    rl.add_argument("--duration-s", type=float, default=10.0, help="Duration for --non-interactive")
    rl.add_argument("--outcome", default="success", choices=("success", "fail", "drop"))
    rl.add_argument("--regrasps", type=int, default=0)
    rl.add_argument("--note", default="")

    # analyze
    ap = sub.add_parser("analyze", help="Compute Table 3.3 / 3.4 (MD + LaTeX), JSON & 300-DPI figures")
    ap.add_argument("--replay-dir", default=None, help="Override replay .npz directory (defaults to eval-root/replay)")
    ap.add_argument("--out-dir", default=None, help="Output report directory (defaults to eval-root/reports)")
    ap.add_argument("--side", default="right", choices=("right", "left"))
    ap.add_argument("--include-all-runs", action="store_true", help="Include older duplicate runs per (clip, method)")
    ap.add_argument("--no-plots", action="store_true", help="Skip generating matplotlib PNG/PDF figures")

    # status
    st = sub.add_parser("status", help="Show clips, checkpoints, completed runs & T1-T6 counts")
    st.add_argument("--ckpt-dir", default=str(DEFAULT_CKPT_DIR))

    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    # Detect whether this subcommand needs ROS / MORLA install PYTHONPATH before full parsing
    raw_argv = list(sys.argv[1:] if argv is None else argv)
    need_ros = any(tok in ("replay", "record-live") for tok in raw_argv)
    if argv is None:
        _maybe_reexec_with_ros_env(need_ros)

    parser = build_parser()
    args = parser.parse_args(argv)
    if args.subcommand == "prepare-segments":
        return cmd_prepare_segments(args)
    if args.subcommand == "replay":
        return cmd_replay(args)
    if args.subcommand == "record-live":
        return cmd_record_live(args)
    if args.subcommand == "analyze":
        return cmd_analyze(args)
    if args.subcommand == "status":
        return cmd_status(args)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
