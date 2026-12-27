#!/usr/bin/env python3
"""Chapter 3 XHand Real-Robot Paired Replay & Closed-Loop Evaluation Metrics + Plotter.

Pure-NumPy analytical URDF FK (zero PyTorch/SAPIEN dependency), 40-pair capsule
self-collision audit, real-hardware motor effort / tracking / jerk / mechanical-lag
analysis, Markdown & Booktabs LaTeX Table 3.3 / Table 3.4 export, and 300-DPI
publication figures.
"""
from __future__ import annotations

import csv
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np

HAND_JOINT_NAMES: Tuple[str, ...] = (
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

RIGHT_LIMITS_LOWER = np.array(
    [0.0, -1.04719755, 0.0, -0.08726646, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    dtype=np.float64,
)
RIGHT_LIMITS_UPPER = np.array(
    [
        1.57079633,
        1.57079633,
        1.57079633,
        0.29670597,
        1.91986218,
        1.91986218,
        1.91986218,
        1.91986218,
        1.91986218,
        1.91986218,
        1.91986218,
        1.91986218,
    ],
    dtype=np.float64,
)

# Canonical 21-keypoint fingertip indices (GeoRT / MediaPipe order):
# 0: wrist, 4: thumb_tip, 8: index_tip, 12: middle_tip, 16: ring_tip, 20: pinky_tip
HUMAN_TIP_INDICES = (4, 8, 12, 16, 20)
HUMAN_MCP_INDICES = (2, 5, 9, 13, 17)
HUMAN_PIP_INDICES = (3, 6, 10, 14, 18)

METHOD_DISPLAY_NAMES = {
    "dexpilot": "DexPilot",
    "geort": "GeoRT",
    "causal_v1": "CausalHand V1",
    "causal_v2": "CausalHand V2",
    "causal_v3": "CausalHand V3",
    "causal_v35": "CausalHand V3.5",
    "causal_v36": "CausalHand V3.6",
    "causal_v3_noremap": "CausalHand V3 (w/o Remap)",
    "causal_v37_nosafety": "V3.7 w/o Safety",
    "causal_v37_nosightline": "V3.7 w/o Sightline",
    "causal_v37_noremap": "V3.7 w/o Remap",
    "causal_v37": "CausalHand V3.7",
    "causal_v4_ablation_a": "V4-A (Action KD)",
    "causal_v4_ablation_b": "V4-B (+Mem/Feat KD)",
    "causal_v4_nosafety": "V4 w/o Safety",
    "causal_v4_nosightline": "V4 w/o Sightline",
    "causal_v4_noremap": "V4 w/o Remap",
    "causal_v4": "CausalHand V4 (Ours)",
    "causal_geort": "CausalHand V4 (Ours)",
}

METHOD_ORDER = (
    "dexpilot",
    "geort",
    "causal_v1",
    "causal_v2",
    "causal_v3",
    "causal_v35",
    "causal_v36",
    "causal_v3_noremap",
    "causal_v37_nosafety",
    "causal_v37_nosightline",
    "causal_v37_noremap",
    "causal_v37",
    "causal_v4_ablation_a",
    "causal_v4_ablation_b",
    "causal_v4_nosafety",
    "causal_v4_nosightline",
    "causal_v4_noremap",
    "causal_v4",
    "causal_geort",
)

METHOD_COLORS = {
    "dexpilot": "#2563EB",
    "geort": "#D97706",
    "causal_v1": "#7C3AED",
    "causal_v2": "#0D9488",
    "causal_v3": "#EA580C",
    "causal_v35": "#6366F1",
    "causal_v36": "#0891B2",
    "causal_v3_noremap": "#EC4899",
    "causal_v37_nosafety": "#F59E0B",
    "causal_v37_nosightline": "#9333EA",
    "causal_v37_noremap": "#EC4899",
    "causal_v37": "#059669",
    "causal_v4_ablation_a": "#84CC16",
    "causal_v4_ablation_b": "#14B8A6",
    "causal_v4_nosafety": "#F59E0B",
    "causal_v4_nosightline": "#9333EA",
    "causal_v4_noremap": "#EC4899",
    "causal_v4": "#DC2626",
    "causal_geort": "#DC2626",
}

TASK_NAMES = {
    "T1": "T1_precision_pinch",
    "T2": "T2_middle_ring_pinch",
    "T3": "T3_deep_thumb_envelope",
    "T4": "T4_index_abduct_poke",
    "T5": "T5_occluded_backhand_grasp",
    "T6": "T6_continuous_dexterous",
}


# ---------------------------------------------------------------------------
# Pure-NumPy Analytical XHand URDF Forward Kinematics + Capsule Self-Collision
# ---------------------------------------------------------------------------

def _rpy_to_mat(r: float, p: float, y: float) -> np.ndarray:
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _axis_angle_batch(axis: np.ndarray, theta: np.ndarray) -> np.ndarray:
    """Rodrigues rotation matrices (N, 3, 3) for unit axis (3,) and angles (N,)."""
    n = theta.shape[0]
    ax = np.asarray(axis, dtype=np.float64)
    norm = float(np.linalg.norm(ax))
    if norm < 1e-12:
        return np.broadcast_to(np.eye(3, dtype=np.float64), (n, 3, 3)).copy()
    kx, ky, kz = ax / norm
    c = np.cos(theta)
    s = np.sin(theta)
    omc = 1.0 - c
    R = np.empty((n, 3, 3), dtype=np.float64)
    R[:, 0, 0] = c + kx * kx * omc
    R[:, 0, 1] = kx * ky * omc - kz * s
    R[:, 0, 2] = kx * kz * omc + ky * s
    R[:, 1, 0] = ky * kx * omc + kz * s
    R[:, 1, 1] = c + ky * ky * omc
    R[:, 1, 2] = ky * kz * omc - kx * s
    R[:, 2, 0] = kz * kx * omc - ky * s
    R[:, 2, 1] = kz * ky * omc + kx * s
    R[:, 2, 2] = c + kz * kz * omc
    return R


# Fallback URDF kinematics matching MORLA xhand_right.urdf (used if URDF path unavailable).
_FALLBACK_RIGHT_JOINTS: List[Dict[str, Any]] = [
    {"name": "right_hand_fixed_joint", "type": "fixed", "parent": "base_link", "child": "right_hand_link", "xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 3.1415926, -1.57079], "axis": [0.0, 0.0, 0.0]},
    {"name": "right_hand_thumb_bend_joint", "type": "revolute", "parent": "right_hand_link", "child": "right_hand_thumb_bend_link", "xyz": [0.0228, 0.0095, -0.0305], "rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0]},
    {"name": "right_hand_thumb_rota_joint1", "type": "revolute", "parent": "right_hand_thumb_bend_link", "child": "right_hand_thumb_rota_link1", "xyz": [0.028599, 0.0083177, 0.00178], "rpy": [0.2618, 0.0, 0.0407], "axis": [0.0, 1.0, 0.0]},
    {"name": "right_hand_thumb_rota_joint2", "type": "revolute", "parent": "right_hand_thumb_rota_link1", "child": "right_hand_thumb_rota_link2", "xyz": [0.0553, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0], "axis": [0.0, 1.0, 0.0]},
    {"name": "right_hand_thumb_rota_joint3", "type": "fixed", "parent": "right_hand_thumb_rota_link2", "child": "right_hand_thumb_rota_tip", "xyz": [0.0504024546888781, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 0.0]},
    {"name": "right_hand_index_bend_joint", "type": "revolute", "parent": "right_hand_link", "child": "right_hand_index_bend_link", "xyz": [0.0265, 0.0065, -0.0899], "rpy": [0.0, 0.0, 0.0], "axis": [0.0, 1.0, 0.0]},
    {"name": "right_hand_index_joint1", "type": "revolute", "parent": "right_hand_index_bend_link", "child": "right_hand_index_rota_link1", "xyz": [0.0, 0.0, -0.0178], "rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0]},
    {"name": "right_hand_index_joint2", "type": "revolute", "parent": "right_hand_index_rota_link1", "child": "right_hand_index_rota_link2", "xyz": [0.0, 0.0, -0.0558], "rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0]},
    {"name": "right_hand_index_rota_joint3", "type": "fixed", "parent": "right_hand_index_rota_link2", "child": "right_hand_index_rota_tip", "xyz": [0.0, 0.0, -0.0424999999999993], "rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 0.0]},
    {"name": "right_hand_mid_joint1", "type": "revolute", "parent": "right_hand_link", "child": "right_hand_mid_link1", "xyz": [0.004, 0.0065, -0.1082], "rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0]},
    {"name": "right_hand_mid_joint2", "type": "revolute", "parent": "right_hand_mid_link1", "child": "right_hand_mid_link2", "xyz": [0.0, 0.0, -0.0558], "rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0]},
    {"name": "right_hand_mid_joint3", "type": "fixed", "parent": "right_hand_mid_link2", "child": "right_hand_mid_tip", "xyz": [0.0, 0.0, -0.042107], "rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 0.0]},
    {"name": "right_hand_ring_joint1", "type": "revolute", "parent": "right_hand_link", "child": "right_hand_ring_link1", "xyz": [-0.016, 0.0065, -0.1052], "rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0]},
    {"name": "right_hand_ring_joint2", "type": "revolute", "parent": "right_hand_ring_link1", "child": "right_hand_ring_link2", "xyz": [0.0, 0.0, -0.0558], "rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0]},
    {"name": "right_hand_ring_joint3", "type": "fixed", "parent": "right_hand_ring_link2", "child": "right_hand_ring_tip", "xyz": [0.0, 0.0, -0.0424999999999994], "rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 0.0]},
    {"name": "right_hand_pinky_joint1", "type": "revolute", "parent": "right_hand_link", "child": "right_hand_pinky_link1", "xyz": [-0.036, 0.0065, -0.1022], "rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0]},
    {"name": "right_hand_pinky_joint2", "type": "revolute", "parent": "right_hand_pinky_link1", "child": "right_hand_pinky_link2", "xyz": [0.0, 0.0, -0.0558], "rpy": [0.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0]},
    {"name": "right_hand_pinky_joint3", "type": "fixed", "parent": "right_hand_pinky_link2", "child": "right_hand_pinky_tip", "xyz": [0.0, 0.0, -0.0425], "rpy": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 0.0]},
]


class XHandURDFFK:
    """Vectorized pure-NumPy analytical forward kinematics parsed from XHand URDF."""

    def __init__(self, side: str = "right", urdf_path: Optional[str | Path] = None) -> None:
        self.side = str(side).strip().lower()
        self.prefix = f"{self.side}_hand_"
        self.joints: List[Dict[str, Any]] = []
        resolved = self._resolve_urdf(urdf_path)
        if resolved is not None and resolved.exists():
            self.joints = self._parse_urdf(resolved)
            self.urdf_path = str(resolved)
        else:
            if self.side != "right":
                raise FileNotFoundError(f"XHand URDF not found for side={self.side!r}")
            self.joints = list(_FALLBACK_RIGHT_JOINTS)
            self.urdf_path = "<builtin_right_urdf_fallback>"

        # Topological order from root
        children = {j["child"] for j in self.joints}
        parents = {j["parent"] for j in self.joints}
        roots = sorted(parents - children)
        self.root_link = roots[0] if roots else "base_link"

        ordered: List[Dict[str, Any]] = []
        known = {self.root_link}
        remaining = list(self.joints)
        while remaining:
            progressed = False
            next_rem = []
            for j in remaining:
                if j["parent"] in known:
                    ordered.append(j)
                    known.add(j["child"])
                    progressed = True
                else:
                    next_rem.append(j)
            if not progressed:
                ordered.extend(next_rem)
                break
            remaining = next_rem
        self.joints = ordered

        # Precompute fixed origin matrices and map canonical 12 joint indices.
        # Hardware sign convention: on physical right XHand, +index_bend_joint
        # abducts outward (+X in right_hand_link), opposite to raw URDF +Y axis.
        axis_overrides = (
            {"right_hand_index_bend_joint": -1.0} if self.side == "right" else {}
        )
        self._joint_idx: Dict[str, int] = {
            f"{self.prefix}{nm}": i for i, nm in enumerate(HAND_JOINT_NAMES)
        }
        for j in self.joints:
            j["t_fixed"] = np.asarray(j["xyz"], dtype=np.float64)
            j["R_fixed"] = _rpy_to_mat(*j["rpy"])
            sign = float(axis_overrides.get(j["name"], 1.0))
            j["axis_np"] = np.asarray(j["axis"], dtype=np.float64) * sign
            j["q_idx"] = self._joint_idx.get(j["name"], -1)

        p = self.prefix
        self.tip_links = (
            f"{p}thumb_rota_tip",
            f"{p}index_rota_tip",
            f"{p}mid_tip",
            f"{p}ring_tip",
            f"{p}pinky_tip",
        )
        # 10 finger phalanx segments (2 per finger: proximal, distal)
        self.capsule_segments: Tuple[Tuple[int, str, str], ...] = (
            (0, f"{p}thumb_rota_link1", f"{p}thumb_rota_link2"),
            (0, f"{p}thumb_rota_link2", f"{p}thumb_rota_tip"),
            (1, f"{p}index_rota_link1", f"{p}index_rota_link2"),
            (1, f"{p}index_rota_link2", f"{p}index_rota_tip"),
            (2, f"{p}mid_link1", f"{p}mid_link2"),
            (2, f"{p}mid_link2", f"{p}mid_tip"),
            (3, f"{p}ring_link1", f"{p}ring_link2"),
            (3, f"{p}ring_link2", f"{p}ring_tip"),
            (4, f"{p}pinky_link1", f"{p}pinky_link2"),
            (4, f"{p}pinky_link2", f"{p}pinky_tip"),
        )

    def _resolve_urdf(self, urdf_path: Optional[str | Path]) -> Optional[Path]:
        if urdf_path is not None:
            p = Path(urdf_path).expanduser()
            if p.exists():
                return p
        candidates = [
            Path.home() / "MORLA" / "src" / "robots" / "xhand" / "xhand_description" / "urdf" / "xhand" / f"xhand_{self.side}.urdf",
            Path(__file__).resolve().parent.parent / "src" / "robots" / "xhand" / "xhand_description" / "urdf" / "xhand" / f"xhand_{self.side}.urdf",
        ]
        for c in candidates:
            if c.exists():
                return c
        return None

    @staticmethod
    def _parse_urdf(path: Path) -> List[Dict[str, Any]]:
        tree = ET.parse(str(path))
        root = tree.getroot()
        out: List[Dict[str, Any]] = []
        for elem in root.findall("joint"):
            jname = elem.attrib["name"]
            jtype = elem.attrib.get("type", "fixed")
            parent_el = elem.find("parent")
            child_el = elem.find("child")
            if parent_el is None or child_el is None:
                continue
            origin_el = elem.find("origin")
            xyz = [0.0, 0.0, 0.0]
            rpy = [0.0, 0.0, 0.0]
            if origin_el is not None:
                if "xyz" in origin_el.attrib:
                    xyz = [float(v) for v in origin_el.attrib["xyz"].split()]
                if "rpy" in origin_el.attrib:
                    rpy = [float(v) for v in origin_el.attrib["rpy"].split()]
            axis_el = elem.find("axis")
            axis = [0.0, 0.0, 0.0]
            if axis_el is not None and "xyz" in axis_el.attrib:
                axis = [float(v) for v in axis_el.attrib["xyz"].split()]
            out.append(
                {
                    "name": jname,
                    "type": jtype,
                    "parent": parent_el.attrib["link"],
                    "child": child_el.attrib["link"],
                    "xyz": xyz,
                    "rpy": rpy,
                    "axis": axis,
                }
            )
        return out

    def forward(self, q: np.ndarray) -> Dict[str, np.ndarray]:
        """Compute link origin positions (N, 3) for all URDF links given q (N, 12)."""
        q_arr = np.asarray(q, dtype=np.float64)
        if q_arr.ndim == 1:
            q_arr = q_arr[None, :]
        n = q_arr.shape[0]
        pos: Dict[str, np.ndarray] = {self.root_link: np.zeros((n, 3), dtype=np.float64)}
        rot: Dict[str, np.ndarray] = {
            self.root_link: np.broadcast_to(np.eye(3, dtype=np.float64), (n, 3, 3)).copy()
        }
        for j in self.joints:
            p_link = j["parent"]
            c_link = j["child"]
            if p_link not in pos:
                continue
            R_p = rot[p_link]
            t_p = pos[p_link]
            t_c = t_p + np.einsum("nij,j->ni", R_p, j["t_fixed"])
            R_fixed_p = np.einsum("nij,jk->nik", R_p, j["R_fixed"])
            q_idx = j["q_idx"]
            if j["type"] in ("revolute", "continuous") and q_idx >= 0:
                R_q = _axis_angle_batch(j["axis_np"], q_arr[:, q_idx])
                R_c = np.einsum("nij,njk->nik", R_fixed_p, R_q)
            else:
                R_c = R_fixed_p
            pos[c_link] = t_c
            rot[c_link] = R_c
        return pos

    def fingertips(self, q: np.ndarray) -> np.ndarray:
        """Return 5 fingertip positions (N, 5, 3) in base_link frame (meters)."""
        pos = self.forward(q)
        return np.stack([pos[link] for link in self.tip_links], axis=1)

    def pinch_distances_mm(self, q: np.ndarray) -> np.ndarray:
        """Return thumb-to-[index, mid, ring, pinky] tip distances (N, 4) in mm."""
        tips = self.fingertips(q)
        diff = tips[:, 1:, :] - tips[:, 0:1, :]
        return np.linalg.norm(diff, axis=-1) * 1000.0

    def self_collision_mask(
        self,
        q: np.ndarray,
        capsule_radius_m: float = 0.0075,
        skip_thumb_pairs: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """Return boolean (N,) where any non-adjacent finger capsule pair penetrates.

        Each of the 5 fingers has 2 capsules (proximal + distal) -> 40 inter-finger
        capsule pairs. If ``skip_thumb_pairs`` (N,) bool is provided, thumb-to-other
        pairs are skipped on those frames (e.g. intentional pinch frames).
        """
        pos = self.forward(q)
        n = np.asarray(q).shape[0] if np.asarray(q).ndim == 2 else 1
        collided = np.zeros((n,), dtype=bool)
        thresh = 2.0 * float(capsule_radius_m)

        segs = [(f, pos[a], pos[b]) for (f, a, b) in self.capsule_segments]
        for i in range(len(segs)):
            fi, p1, q1 = segs[i]
            for j in range(i + 1, len(segs)):
                fj, p2, q2 = segs[j]
                if fi == fj:
                    continue
                d = _segment_distance_batch(p1, q1, p2, q2)
                hit = d < thresh
                if skip_thumb_pairs is not None and (fi == 0 or fj == 0):
                    hit = hit & (~skip_thumb_pairs)
                collided |= hit
        return collided


def _segment_distance_batch(
    p1: np.ndarray, q1: np.ndarray, p2: np.ndarray, q2: np.ndarray
) -> np.ndarray:
    """Exact vectorized minimum Euclidean distance between segments [p1,q1] and [p2,q2]."""
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = np.sum(d1 * d1, axis=-1)
    e = np.sum(d2 * d2, axis=-1)
    f = np.sum(d2 * r, axis=-1)
    c = np.sum(d1 * r, axis=-1)
    b = np.sum(d1 * d2, axis=-1)
    denom = a * e - b * b

    s = np.where(denom > 1e-12, np.clip((b * f - c * e) / np.maximum(denom, 1e-12), 0.0, 1.0), 0.0)
    t = (b * s + f) / np.maximum(e, 1e-12)
    t_clamped = np.clip(t, 0.0, 1.0)
    s_re = np.clip((b * t_clamped - c) / np.maximum(a, 1e-12), 0.0, 1.0)
    s_final = np.where((t < 0.0) | (t > 1.0), s_re, s)
    t_final = np.clip((b * s_final + f) / np.maximum(e, 1e-12), 0.0, 1.0)

    c1 = p1 + d1 * s_final[:, None]
    c2 = p2 + d2 * t_final[:, None]
    return np.linalg.norm(c1 - c2, axis=-1)


# ---------------------------------------------------------------------------
# Human Hand Helpers (from Canonical 21x3 Landmarks)
# ---------------------------------------------------------------------------

def human_pinch_distances_mm(kpts: np.ndarray) -> np.ndarray:
    """Thumb tip (4) to [index(8), mid(12), ring(16), pinky(20)] distances (N, 4) in mm."""
    k = np.asarray(kpts, dtype=np.float64)
    tips = k[:, [8, 12, 16, 20], :]
    thumb = k[:, 4:5, :]
    return np.linalg.norm(tips - thumb, axis=-1) * 1000.0


def human_finger_curl_signal(kpts: np.ndarray) -> np.ndarray:
    """Scalar [0..1]-like human 4-finger curl proxy for cross-correlation lag estimation."""
    k = np.asarray(kpts, dtype=np.float64)
    curls = []
    for mcp, pip, tip in zip((5, 9, 13, 17), (6, 10, 14, 18), (8, 12, 16, 20)):
        v1 = k[:, pip] - k[:, mcp]
        v2 = k[:, tip] - k[:, pip]
        n1 = np.maximum(np.linalg.norm(v1, axis=-1), 1e-6)
        n2 = np.maximum(np.linalg.norm(v2, axis=-1), 1e-6)
        cos_a = np.clip(np.sum(v1 * v2, axis=-1) / (n1 * n2), -1.0, 1.0)
        curls.append(np.arccos(cos_a))
    return np.mean(np.stack(curls, axis=-1), axis=-1)


# ---------------------------------------------------------------------------
# Signal Processing: Uniform Resampling, Derivatives, Cross-Correlation Lag
# ---------------------------------------------------------------------------

def _resample_uniform(t_s: np.ndarray, y: np.ndarray, fs_hz: float = 50.0) -> Tuple[np.ndarray, np.ndarray]:
    """Linearly resample strictly increasing timestamp series to uniform grid."""
    t = np.asarray(t_s, dtype=np.float64)
    val = np.asarray(y, dtype=np.float64)
    keep = np.concatenate(([True], np.diff(t) > 1e-6))
    t = t[keep]
    val = val[keep]
    if t.shape[0] < 5 or (t[-1] - t[0]) < 0.2:
        return t, val
    t_grid = np.arange(t[0], t[-1], 1.0 / fs_hz)
    if val.ndim == 1:
        return t_grid, np.interp(t_grid, t, val)
    out = np.empty((t_grid.shape[0], val.shape[1]), dtype=np.float64)
    for c in range(val.shape[1]):
        out[:, c] = np.interp(t_grid, t, val[:, c])
    return t_grid, out


def compute_kinematic_derivatives(
    t_s: np.ndarray, q: np.ndarray, fs_hz: float = 50.0
) -> Dict[str, float]:
    """Compute RMS velocity, acceleration, and jerk on uniform 50 Hz resampled q."""
    tg, qg = _resample_uniform(t_s, q, fs_hz=fs_hz)
    if tg.shape[0] < 8:
        return {"vel_rms_rad_s": float("nan"), "acc_rms_rad_s2": float("nan"), "jerk_rms_rad_s3": float("nan")}
    # Light 5-tap Savitzky-Golay/binomial smoothing before 2nd/3rd diff to avoid encoder quantization amplification
    kernel = np.array([1.0, 4.0, 6.0, 4.0, 1.0], dtype=np.float64) / 16.0
    qs = np.empty_like(qg)
    for c in range(qg.shape[1]):
        qs[:, c] = np.convolve(np.pad(qg[:, c], (2, 2), mode="edge"), kernel, mode="valid")
    dt = 1.0 / fs_hz
    vel = np.gradient(qs, dt, axis=0)
    acc = np.gradient(vel, dt, axis=0)
    jerk = np.gradient(acc, dt, axis=0)
    # Trim boundary artifacts
    vel = vel[2:-2]
    acc = acc[3:-3]
    jerk = jerk[4:-4]
    return {
        "vel_rms_rad_s": float(np.sqrt(np.mean(vel * vel))),
        "acc_rms_rad_s2": float(np.sqrt(np.mean(acc * acc))),
        "jerk_rms_rad_s3": float(np.sqrt(np.mean(jerk * jerk))),
    }


def estimate_xcorr_lag_ms(
    t_s: np.ndarray,
    ref_sig: np.ndarray,
    resp_sig: np.ndarray,
    fs_hz: float = 100.0,
    max_lag_ms: float = 300.0,
) -> float:
    """Estimate physical lag (resp behind ref) in ms via normalized cross-correlation."""
    tg, r1 = _resample_uniform(t_s, ref_sig, fs_hz=fs_hz)
    _, r2 = _resample_uniform(t_s, resp_sig, fs_hz=fs_hz)
    n = min(r1.shape[0], r2.shape[0])
    if n < 30:
        return float("nan")
    a = r1[:n] - float(np.mean(r1[:n]))
    b = r2[:n] - float(np.mean(r2[:n]))
    sa = float(np.std(a))
    sb = float(np.std(b))
    if sa < 1e-6 or sb < 1e-6:
        return float("nan")
    a /= sa
    b /= sb
    max_k = int(round(max_lag_ms * fs_hz / 1000.0))
    min_k = -int(round(50.0 * fs_hz / 1000.0))
    best_k = 0
    best_corr = -1e9
    for k in range(min_k, max_k + 1):
        if k >= 0:
            c = float(np.mean(a[: n - k] * b[k:]))
        else:
            c = float(np.mean(a[-k:] * b[: n + k]))
        if c > best_corr:
            best_corr = c
            best_k = k
    return float(best_k * 1000.0 / fs_hz)


# ---------------------------------------------------------------------------
# Core Replay .npz Evaluator (Chapter 3 Table 3.3)
# ---------------------------------------------------------------------------

def evaluate_replay_npz(npz_path: str | Path, fk: Optional[XHandURDFFK] = None) -> Dict[str, Any]:
    """Compute all Chapter 3 metrics from one synchronized replay .npz file."""
    path = Path(npz_path)
    data = np.load(str(path), allow_pickle=True)
    meta = json.loads(str(data["meta_json"].item())) if "meta_json" in data.files else {}
    side = str(meta.get("side", "right"))
    method = str(meta.get("method", path.stem))
    clip_name = str(meta.get("clip_name", "unknown"))
    run_mode = str(meta.get("mode", "unknown"))

    if fk is None:
        fk = XHandURDFFK(side=side)

    q_cmd = np.asarray(data["q_cmd"], dtype=np.float64)
    n = q_cmd.shape[0]
    is_bridge = (
        np.asarray(data["is_bridge"], dtype=bool)
        if "is_bridge" in data.files
        else np.zeros((n,), dtype=bool)
    )
    valid = ~is_bridge

    q_meas = (
        np.asarray(data["q_meas"], dtype=np.float64)
        if "q_meas" in data.files
        else np.full_like(q_cmd, np.nan)
    )
    has_meas = bool(np.isfinite(q_meas[valid]).mean() > 0.8) if np.any(valid) else False
    q_eval = q_meas.copy() if has_meas else q_cmd.copy()
    # Fill isolated NaNs if any at start of hardware run
    if has_meas and not np.isfinite(q_eval).all():
        bad = ~np.isfinite(q_eval)
        q_eval[bad] = q_cmd[bad]

    eval_source = "encoder" if has_meas else "cmd_dry_run"
    if has_meas and run_mode == "real":
        eval_source = "real_encoder"
    elif has_meas and run_mode == "sim":
        eval_source = "sim_encoder"

    # Timestamps
    if "cmd_mono_ns" in data.files and np.all(data["cmd_mono_ns"] > 0):
        t_s = (np.asarray(data["cmd_mono_ns"], dtype=np.float64) - float(data["cmd_mono_ns"][0])) * 1e-9
    else:
        dt_ms_arr = np.asarray(data["dt_ms"], dtype=np.float64) if "dt_ms" in data.files else np.full((n,), 11.3)
        t_s = np.cumsum(np.clip(dt_ms_arr, 1.0, 200.0)) * 1e-3
        t_s -= t_s[0]
    dt_ms = np.asarray(data["dt_ms"], dtype=np.float64) if "dt_ms" in data.files else np.diff(t_s, prepend=t_s[0]) * 1e3

    kpts = (
        np.asarray(data["kpts_canon"], dtype=np.float64)
        if "kpts_canon" in data.files
        else np.asarray(data["geort_canonical_landmarks"], dtype=np.float64)
    )
    h_pinch_mm = human_pinch_distances_mm(kpts)  # (N, 4)
    r_pinch_mm = fk.pinch_distances_mm(q_eval)   # (N, 4)

    # ---------------- Dimension A: Kinematic Fidelity & Structure ----------------
    human_min_pinch = np.min(h_pinch_mm, axis=1)

    # 1. DFDI: Distal-First Distortion Index across 4 non-thumb fingers on NON-PINCH frames
    #    (active thumb-to-finger precision pinching naturally bends j2 > j1 for tip opposition).
    #    j1 indices = (4, 6, 8, 10), j2 indices = (5, 7, 9, 11)
    dfdi_mask = valid & (human_min_pinch > 35.0)
    if np.sum(dfdi_mask) < 20:
        dfdi_mask = valid
    j1_all = q_eval[dfdi_mask][:, [4, 6, 8, 10]]
    j2_all = q_eval[dfdi_mask][:, [5, 7, 9, 11]]
    low_j1_mask = j1_all < 0.25
    dfdi_p95_deg = (
        float(np.rad2deg(np.percentile(j2_all[low_j1_mask], 95)))
        if np.any(low_j1_mask)
        else float("nan")
    )
    active_curl_mask = (j1_all > 0.15) | (j2_all > 0.25)
    dfdi_ratio_med = (
        float(np.median(j2_all[active_curl_mask] / np.maximum(j1_all[active_curl_mask], 0.10)))
        if np.any(active_curl_mask)
        else float("nan")
    )

    # Detect R5 dynamic rear-finger anti-chatter clip early (not a pinch-hold benchmark)
    stage_ids = np.asarray(data["stage_ids"], dtype=np.int32) if "stage_ids" in data.files else np.zeros((n,), dtype=np.int32)
    stage_names = [str(s) for s in data["stage_names"]] if "stage_names" in data.files else []
    is_r5_clip = ("r5" in clip_name.lower()) or ("pinky_dynamic" in clip_name.lower()) or any(
        "pinky_static" in sname.lower() for sname in stage_names
    )

    # 2. Four-finger pinch closure (on frames where human finger is actively pinching thumb < 30 mm)
    #    Skipped on R5 (rapid thumb-index dynamic curl clip, not a pinch-hold benchmark).
    pinch_med_mm: Dict[str, float] = {}
    pinch_p10_mm: Dict[str, float] = {}
    pinch_counts: Dict[str, int] = {}
    for fi, fname in enumerate(("index", "middle", "ring", "pinky")):
        if is_r5_clip:
            pinch_counts[fname] = 0
            pinch_med_mm[fname] = float("nan")
            pinch_p10_mm[fname] = float("nan")
            continue
        # Active pinch for finger fi: human tip distance < 30 mm AND closest among the 4 fingers
        is_closest = np.argmin(h_pinch_mm, axis=1) == fi
        pmask = valid & (h_pinch_mm[:, fi] < 30.0) & is_closest
        pinch_counts[fname] = int(np.sum(pmask))
        if np.sum(pmask) >= 5:
            pinch_med_mm[fname] = float(np.median(r_pinch_mm[pmask, fi]))
            pinch_p10_mm[fname] = float(np.percentile(r_pinch_mm[pmask, fi], 10))
        else:
            pinch_med_mm[fname] = float("nan")
            pinch_p10_mm[fname] = float("nan")

    # 3. Thumb & Index Effective Active Range (deg)
    qv = q_eval[valid]
    thumb_bend_p95_deg = float(np.rad2deg(np.percentile(qv[:, 0], 95)))
    thumb_rota1_p95_deg = float(np.rad2deg(np.percentile(qv[:, 1], 95)))
    thumb_rota2_p95_deg = float(np.rad2deg(np.percentile(qv[:, 2], 95)))
    thumb_rota2_p99_deg = float(np.rad2deg(np.percentile(qv[:, 2], 99)))
    index_abd_min_deg = float(np.rad2deg(np.percentile(qv[:, 3], 2)))
    index_abd_max_deg = float(np.rad2deg(np.percentile(qv[:, 3], 98)))
    index_abd_range_deg = float(index_abd_max_deg - index_abd_min_deg)

    # 4. Non-pinch capsule self-collision rate (%) matching V3 audit (min_pinch > 55 mm, 14 mm clearance)
    is_pinch_frame = human_min_pinch <= 55.0
    coll_all = fk.self_collision_mask(q_eval, capsule_radius_m=0.0070, skip_thumb_pairs=is_pinch_frame)
    non_pinch_valid = valid & (~is_pinch_frame)
    self_coll_pct = (
        float(np.mean(coll_all[non_pinch_valid]) * 100.0)
        if np.any(non_pinch_valid)
        else float(np.mean(coll_all[valid]) * 100.0)
    )

    # ---------------- Dimension B: Occlusion & Smoothness ----------------
    # Exclude transitions across bridge boundaries from frame-to-frame diff
    step_valid = valid[1:] & valid[:-1]
    dq_abs = np.abs(np.diff(q_eval, axis=0))
    dq_max_frame = np.max(dq_abs, axis=1)
    dq_l2_frame = np.linalg.norm(dq_abs, axis=1)

    max_dq_rad = float(np.max(dq_max_frame[step_valid])) if np.any(step_valid) else float("nan")
    p99_dq_rad = float(np.percentile(dq_max_frame[step_valid], 99)) if np.any(step_valid) else float("nan")
    whip_count_035 = int(np.sum(dq_max_frame[step_valid] > 0.35))
    whip_count_050 = int(np.sum(dq_max_frame[step_valid] > 0.50))
    whip_per_1k = float(whip_count_035 * 1000.0 / max(int(np.sum(step_valid)), 1))

    # Method-invariant occlusion / palm-back / reentry mask (strictly from shared clip inputs)
    c_view = (
        np.asarray(data["palm_view_cos"], dtype=np.float64)
        if "palm_view_cos" in data.files
        else np.full((n,), np.nan)
    )

    occ_frame = np.zeros((n,), dtype=bool)
    if np.isfinite(c_view).any():
        occ_frame |= (c_view < -0.1)
    for si, sname in enumerate(stage_names):
        if any(tok in sname.lower() for tok in ("occ", "reentry", "back")):
            occ_frame |= (stage_ids == si)

    occ_step = step_valid & (occ_frame[1:] | occ_frame[:-1])
    occ_max_dq_rad = float(np.max(dq_max_frame[occ_step])) if np.any(occ_step) else float("nan")
    occ_p99_dq_rad = float(np.percentile(dq_max_frame[occ_step], 99)) if np.any(occ_step) else float("nan")

    reentry_step = step_valid & (dt_ms[1:] > 30.0)
    reentry_max_dq_rad = float(np.max(dq_max_frame[reentry_step])) if np.any(reentry_step) else float("nan")

    # ---------------- Dimension E: Backhand Occlusion Pinch & Straight-Index Leakage (R3) ----------------
    bk_pinch_med_mm: Dict[str, float] = {
        "index": float("nan"),
        "middle": float("nan"),
        "ring": float("nan"),
        "pinky": float("nan"),
    }
    bk_straight_index_leak_pct = float("nan")
    bk_valid = valid & np.isfinite(c_view) & (c_view < -0.25)
    bk_frame_count = int(np.sum(bk_valid))
    if bk_frame_count >= 20:
        if not is_r5_clip:
            stage_tokens = {
                "index": ("index_pinch",),
                "middle": ("mid_pinch", "middle_pinch"),
                "ring": ("ring_pinch",),
                "pinky": ("pinky_pinch",),
            }
            for fi, fname in enumerate(("index", "middle", "ring", "pinky")):
                smask = np.zeros((n,), dtype=bool)
                for si, sname in enumerate(stage_names):
                    sl = sname.lower()
                    if any(tok in sl for tok in stage_tokens[fname]):
                        smask |= (stage_ids == si)
                if np.sum(bk_valid & smask) >= 10:
                    # Stage-labeled backhand pinch: tolerate Quest 3 backhand +25 mm inflation
                    pmask = bk_valid & smask & (h_pinch_mm[:, fi] < 55.0)
                    if np.sum(pmask) < 10:
                        pmask = bk_valid & smask
                else:
                    is_closest_bk = np.argmin(h_pinch_mm, axis=1) == fi
                    pmask = bk_valid & (h_pinch_mm[:, fi] < 45.0) & is_closest_bk
                if np.sum(pmask) >= 5:
                    bk_pinch_med_mm[fname] = float(np.median(r_pinch_mm[pmask, fi]))

        # Straight-index false-pinch leakage under backhand view (human index clearly open > 65 mm, robot index < 25 mm)
        straight_idx_mask = bk_valid & (h_pinch_mm[:, 0] > 65.0)
        if np.sum(straight_idx_mask) >= 15:
            bk_straight_index_leak_pct = float(np.mean(r_pinch_mm[straight_idx_mask, 0] < 25.0) * 100.0)

    # ---------------- Dimension F: Backhand Stationary Rear-Finger Anti-Chatter (R5) ----------------
    r5_index_rom_deg = float("nan")
    r5_index_max_deg = float("nan")
    r5_mid_p95_5_deg = float("nan")
    r5_mid_max_deg = float("nan")
    r5_ring_p95_5_deg = float("nan")
    r5_ring_max_deg = float("nan")
    r5_ring_gt20_pct = float("nan")
    r5_pinky_p95_5_deg = float("nan")
    r5_pinky_max_deg = float("nan")
    r5_pinky_gt10_pct = float("nan")
    r5_pinky_dps = float("nan")
    if is_r5_clip:
        r5_mask = bk_valid if bk_frame_count >= 20 else valid
        if np.sum(r5_mask) >= 20:
            idx_deg = np.rad2deg(q_eval[r5_mask, 4])
            mid_deg = np.rad2deg(q_eval[r5_mask, 6])
            ring_deg = np.rad2deg(q_eval[r5_mask, 8])
            pinky_deg = np.rad2deg(q_eval[r5_mask, 10])
            r5_index_rom_deg = float(np.percentile(idx_deg, 95) - np.percentile(idx_deg, 5))
            r5_index_max_deg = float(np.max(idx_deg))
            r5_mid_p95_5_deg = float(np.percentile(mid_deg, 95) - np.percentile(mid_deg, 5))
            r5_mid_max_deg = float(np.max(mid_deg))
            r5_ring_p95_5_deg = float(np.percentile(ring_deg, 95) - np.percentile(ring_deg, 5))
            r5_ring_max_deg = float(np.max(ring_deg))
            r5_ring_gt20_pct = float(np.mean(ring_deg > 20.0) * 100.0)
            r5_pinky_p95_5_deg = float(np.percentile(pinky_deg, 95) - np.percentile(pinky_deg, 5))
            r5_pinky_max_deg = float(np.max(pinky_deg))
            r5_pinky_gt10_pct = float(np.mean(pinky_deg > 10.0) * 100.0)
            dt_r5 = np.clip(dt_ms[r5_mask][1:], 4.0, 100.0) * 1e-3
            r5_pinky_dps = float(np.mean(np.abs(np.diff(pinky_deg)) / dt_r5))

    # Static jitter (on G5_static_jitter stage OR stationary human frames where ||Δkpts|| < 0.8 mm)
    static_mask = np.zeros((n,), dtype=bool)
    for si, sname in enumerate(stage_names):
        if "static" in sname.lower() or "jitter" in sname.lower():
            static_mask |= (stage_ids == si)
    if not np.any(static_mask):
        dk_mm = np.linalg.norm(np.diff(kpts, axis=0, prepend=kpts[0:1]), axis=-1).mean(axis=1) * 1000.0
        static_mask = valid & (dk_mm < 0.8)
    else:
        static_mask &= valid
    if np.sum(static_mask) >= 15:
        # High-frequency jitter std = std of detrended diff / sqrt(2)
        q_st = q_eval[static_mask]
        static_jitter_deg = float(np.rad2deg(np.mean(np.std(np.diff(q_st, axis=0), axis=0) / math.sqrt(2.0))))
    else:
        static_jitter_deg = float("nan")

    # ---------------- Dimension C: Real Hardware Execution & Stress ----------------
    if has_meas:
        err_rad = np.abs(q_cmd[valid] - q_meas[valid])
        track_rmse_deg = float(np.rad2deg(np.sqrt(np.mean(err_rad * err_rad))))
        track_p95_deg = float(np.rad2deg(np.percentile(err_rad, 95)))
    else:
        track_rmse_deg = float("nan")
        track_p95_deg = float("nan")

    # Use high-rate hardware stream for derivatives if available, else command/eval stream
    if (
        has_meas
        and "hw_mono_ns" in data.files
        and "hw_q_meas" in data.files
        and len(data["hw_mono_ns"]) > 30
    ):
        t_hw = (np.asarray(data["hw_mono_ns"], dtype=np.float64) - float(data["hw_mono_ns"][0])) * 1e-9
        q_hw = np.asarray(data["hw_q_meas"], dtype=np.float64)
        derivs = compute_kinematic_derivatives(t_hw, q_hw, fs_hz=50.0)
    else:
        derivs = compute_kinematic_derivatives(t_s, q_eval, fs_hz=50.0)

    # Real motor current (mA) from native XHandStateArray
    effort_src = None
    if "hw_effort_ma" in data.files and np.asarray(data["hw_effort_ma"]).size > 0:
        cand = np.asarray(data["hw_effort_ma"], dtype=np.float64)
        if np.isfinite(cand).any():
            effort_src = cand
    if effort_src is None and "effort_ma" in data.files:
        cand = np.asarray(data["effort_ma"], dtype=np.float64)[valid]
        if np.isfinite(cand).any():
            effort_src = cand

    if effort_src is not None:
        ef_abs = np.abs(effort_src[np.all(np.isfinite(effort_src), axis=1)])
        if ef_abs.shape[0] > 0:
            effort_mean_ma = float(np.mean(ef_abs))
            effort_p95_ma = float(np.percentile(ef_abs, 95))
            effort_peak_ma = float(np.max(ef_abs))
            overload_360ma_pct = float(np.mean(np.max(ef_abs, axis=1) > 360.0) * 100.0)
        else:
            effort_mean_ma = effort_p95_ma = effort_peak_ma = overload_360ma_pct = float("nan")
    else:
        effort_mean_ma = effort_p95_ma = effort_peak_ma = overload_360ma_pct = float("nan")

    # Fingertip tactile force (if active)
    tactile_peak_n = float("nan")
    for tkey in ("hw_tactile_force", "tactile_force"):
        if tkey in data.files:
            tf = np.asarray(data[tkey], dtype=np.float64)
            if tf.size > 0 and np.isfinite(tf).any():
                fnorm = np.linalg.norm(np.nan_to_num(tf, nan=0.0), axis=-1)
                if float(np.max(fnorm)) > 1e-6:
                    tactile_peak_n = float(np.max(fnorm))
                    break

    # ---------------- Dimension D: Real-Time Latency & Mechanical Phase Lag ----------------
    infer_ms = (
        np.asarray(data["infer_ms"], dtype=np.float64)[valid]
        if "infer_ms" in data.files
        else np.array([], dtype=np.float64)
    )
    infer_ms = infer_ms[np.isfinite(infer_ms)]
    infer_mean_ms = float(np.mean(infer_ms)) if infer_ms.size else float("nan")
    infer_p95_ms = float(np.percentile(infer_ms, 95)) if infer_ms.size else float("nan")
    infer_p99_ms = float(np.percentile(infer_ms, 99)) if infer_ms.size else float("nan")

    human_curl = human_finger_curl_signal(kpts)
    xhand_curl_eval = np.mean(q_eval[:, [4, 5, 6, 7, 8, 9, 10, 11]], axis=1)
    xhand_curl_cmd = np.mean(q_cmd[:, [4, 5, 6, 7, 8, 9, 10, 11]], axis=1)
    human_to_xhand_lag_ms = estimate_xcorr_lag_ms(t_s, human_curl, xhand_curl_eval)
    cmd_to_state_lag_ms = (
        estimate_xcorr_lag_ms(t_s, xhand_curl_cmd, xhand_curl_eval)
        if has_meas
        else float("nan")
    )

    return {
        "file": str(path),
        "clip_name": clip_name,
        "method": method,
        "method_display": METHOD_DISPLAY_NAMES.get(method, method),
        "mode": run_mode,
        "eval_source": eval_source,
        "side": side,
        "n_frames": int(n),
        "n_valid_frames": int(np.sum(valid)),
        "duration_s": float(t_s[-1] - t_s[0]) if n > 1 else 0.0,
        # Dim A
        "dfdi_p95_deg": dfdi_p95_deg,
        "dfdi_ratio_med": dfdi_ratio_med,
        "pinch_index_med_mm": pinch_med_mm["index"],
        "pinch_middle_med_mm": pinch_med_mm["middle"],
        "pinch_ring_med_mm": pinch_med_mm["ring"],
        "pinch_pinky_med_mm": pinch_med_mm["pinky"],
        "pinch_index_p10_mm": pinch_p10_mm["index"],
        "pinch_middle_p10_mm": pinch_p10_mm["middle"],
        "pinch_ring_p10_mm": pinch_p10_mm["ring"],
        "pinch_pinky_p10_mm": pinch_p10_mm["pinky"],
        "pinch_counts": pinch_counts,
        "thumb_bend_p95_deg": thumb_bend_p95_deg,
        "thumb_rota1_p95_deg": thumb_rota1_p95_deg,
        "thumb_rota2_p95_deg": thumb_rota2_p95_deg,
        "thumb_rota2_p99_deg": thumb_rota2_p99_deg,
        "index_abd_min_deg": index_abd_min_deg,
        "index_abd_max_deg": index_abd_max_deg,
        "index_abd_range_deg": index_abd_range_deg,
        "self_coll_pct": self_coll_pct,
        # Dim B
        "max_dq_rad": max_dq_rad,
        "p99_dq_rad": p99_dq_rad,
        "occ_max_dq_rad": occ_max_dq_rad,
        "occ_p99_dq_rad": occ_p99_dq_rad,
        "reentry_max_dq_rad": reentry_max_dq_rad,
        "whip_count_035": whip_count_035,
        "whip_count_050": whip_count_050,
        "whip_per_1k": whip_per_1k,
        "static_jitter_deg": static_jitter_deg,
        # Dim C
        "track_rmse_deg": track_rmse_deg,
        "track_p95_deg": track_p95_deg,
        "vel_rms_rad_s": derivs["vel_rms_rad_s"],
        "acc_rms_rad_s2": derivs["acc_rms_rad_s2"],
        "jerk_rms_rad_s3": derivs["jerk_rms_rad_s3"],
        "effort_mean_ma": effort_mean_ma,
        "effort_p95_ma": effort_p95_ma,
        "effort_peak_ma": effort_peak_ma,
        "overload_360ma_pct": overload_360ma_pct,
        "tactile_peak_n": tactile_peak_n,
        # Dim D
        "infer_mean_ms": infer_mean_ms,
        "infer_p95_ms": infer_p95_ms,
        "infer_p99_ms": infer_p99_ms,
        "human_to_xhand_lag_ms": human_to_xhand_lag_ms,
        "cmd_to_state_lag_ms": cmd_to_state_lag_ms,
        # Dim E: Backhand occlusion pinch & leakage (R3)
        "bk_frame_count": bk_frame_count,
        "bk_pinch_index_med_mm": bk_pinch_med_mm["index"],
        "bk_pinch_middle_med_mm": bk_pinch_med_mm["middle"],
        "bk_pinch_ring_med_mm": bk_pinch_med_mm["ring"],
        "bk_pinch_pinky_med_mm": bk_pinch_med_mm["pinky"],
        "bk_straight_index_leak_pct": bk_straight_index_leak_pct,
        # Dim F: Backhand stationary rear-finger anti-chatter (R5)
        "r5_index_rom_deg": r5_index_rom_deg,
        "r5_index_max_deg": r5_index_max_deg,
        "r5_mid_p95_5_deg": r5_mid_p95_5_deg,
        "r5_mid_max_deg": r5_mid_max_deg,
        "r5_ring_p95_5_deg": r5_ring_p95_5_deg,
        "r5_ring_max_deg": r5_ring_max_deg,
        "r5_ring_gt20_pct": r5_ring_gt20_pct,
        "r5_pinky_p95_5_deg": r5_pinky_p95_5_deg,
        "r5_pinky_max_deg": r5_pinky_max_deg,
        "r5_pinky_gt10_pct": r5_pinky_gt10_pct,
        "r5_pinky_dps": r5_pinky_dps,
    }


def _agg_mean(vals: Sequence[float]) -> float:
    arr = np.asarray(vals, dtype=np.float64)
    arr = arr[np.isfinite(arr)]
    return float(np.mean(arr)) if arr.size else float("nan")


def _agg_max(vals: Sequence[float]) -> float:
    arr = np.asarray(vals, dtype=np.float64)
    arr = arr[np.isfinite(arr)]
    return float(np.max(arr)) if arr.size else float("nan")


def aggregate_replay_by_method(records: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
    """Aggregate per-clip metrics into one summary row per method for Table 3.3."""
    by_method: Dict[str, List[Dict[str, Any]]] = {}
    for rec in records:
        by_method.setdefault(rec["method"], []).append(rec)

    ordered_methods = [m for m in METHOD_ORDER if m in by_method]
    ordered_methods += sorted(m for m in by_method if m not in ordered_methods)

    summary: List[Dict[str, Any]] = []
    for m in ordered_methods:
        rows = by_method[m]
        summary.append(
            {
                "method": m,
                "method_display": METHOD_DISPLAY_NAMES.get(m, m),
                "n_clips": len(rows),
                "clips": sorted({r["clip_name"] for r in rows}),
                "eval_sources": sorted({r["eval_source"] for r in rows}),
                "infer_mean_ms": _agg_mean([r["infer_mean_ms"] for r in rows]),
                "infer_p95_ms": _agg_mean([r["infer_p95_ms"] for r in rows]),
                "human_to_xhand_lag_ms": _agg_mean([r["human_to_xhand_lag_ms"] for r in rows]),
                "dfdi_p95_deg": _agg_mean([r["dfdi_p95_deg"] for r in rows]),
                "pinch_index_med_mm": _agg_mean([r["pinch_index_med_mm"] for r in rows]),
                "pinch_middle_med_mm": _agg_mean([r["pinch_middle_med_mm"] for r in rows]),
                "pinch_ring_med_mm": _agg_mean([r["pinch_ring_med_mm"] for r in rows]),
                "pinch_pinky_med_mm": _agg_mean([r["pinch_pinky_med_mm"] for r in rows]),
                "thumb_rota2_p95_deg": _agg_max([r["thumb_rota2_p95_deg"] for r in rows]),
                "index_abd_range_deg": _agg_max([r["index_abd_range_deg"] for r in rows]),
                "self_coll_pct": _agg_mean([r["self_coll_pct"] for r in rows]),
                "occ_max_dq_rad": _agg_max([r["occ_max_dq_rad"] for r in rows]),
                "max_dq_rad": _agg_max([r["max_dq_rad"] for r in rows]),
                "whip_count_035": int(sum(r["whip_count_035"] for r in rows)),
                "whip_per_1k": _agg_mean([r["whip_per_1k"] for r in rows]),
                "static_jitter_deg": _agg_mean([r["static_jitter_deg"] for r in rows]),
                "track_rmse_deg": _agg_mean([r["track_rmse_deg"] for r in rows]),
                "acc_rms_rad_s2": _agg_mean([r["acc_rms_rad_s2"] for r in rows]),
                "jerk_rms_rad_s3": _agg_mean([r["jerk_rms_rad_s3"] for r in rows]),
                "effort_mean_ma": _agg_mean([r["effort_mean_ma"] for r in rows]),
                "effort_p95_ma": _agg_mean([r["effort_p95_ma"] for r in rows]),
                "effort_peak_ma": _agg_max([r["effort_peak_ma"] for r in rows]),
                "overload_360ma_pct": _agg_mean([r["overload_360ma_pct"] for r in rows]),
                # Dim E: Backhand occlusion pinch & straight-index leakage (R3)
                "bk_pinch_index_med_mm": _agg_mean([r.get("bk_pinch_index_med_mm", float("nan")) for r in rows]),
                "bk_pinch_middle_med_mm": _agg_mean([r.get("bk_pinch_middle_med_mm", float("nan")) for r in rows]),
                "bk_pinch_ring_med_mm": _agg_mean([r.get("bk_pinch_ring_med_mm", float("nan")) for r in rows]),
                "bk_pinch_pinky_med_mm": _agg_mean([r.get("bk_pinch_pinky_med_mm", float("nan")) for r in rows]),
                "bk_straight_index_leak_pct": _agg_mean([r.get("bk_straight_index_leak_pct", float("nan")) for r in rows]),
                # Dim F: Backhand stationary rear-finger stability (R5)
                "r5_index_rom_deg": _agg_mean([r.get("r5_index_rom_deg", float("nan")) for r in rows]),
                "r5_index_max_deg": _agg_max([r.get("r5_index_max_deg", float("nan")) for r in rows]),
                "r5_mid_p95_5_deg": _agg_mean([r.get("r5_mid_p95_5_deg", float("nan")) for r in rows]),
                "r5_mid_max_deg": _agg_max([r.get("r5_mid_max_deg", float("nan")) for r in rows]),
                "r5_ring_p95_5_deg": _agg_mean([r.get("r5_ring_p95_5_deg", float("nan")) for r in rows]),
                "r5_ring_max_deg": _agg_max([r.get("r5_ring_max_deg", float("nan")) for r in rows]),
                "r5_ring_gt20_pct": _agg_mean([r.get("r5_ring_gt20_pct", float("nan")) for r in rows]),
                "r5_pinky_p95_5_deg": _agg_mean([r.get("r5_pinky_p95_5_deg", float("nan")) for r in rows]),
                "r5_pinky_max_deg": _agg_max([r.get("r5_pinky_max_deg", float("nan")) for r in rows]),
                "r5_pinky_gt10_pct": _agg_mean([r.get("r5_pinky_gt10_pct", float("nan")) for r in rows]),
                "r5_pinky_dps": _agg_mean([r.get("r5_pinky_dps", float("nan")) for r in rows]),
            }
        )
    return summary


# ---------------------------------------------------------------------------
# Closed-Loop Table 3.4 Evaluator (from closed_loop_trials.csv)
# ---------------------------------------------------------------------------

def evaluate_closed_loop_csv(csv_path: str | Path) -> Dict[str, Any]:
    path = Path(csv_path)
    if not path.exists():
        return {"rows": [], "by_method_task": {}, "by_method": []}
    rows: List[Dict[str, Any]] = []
    with path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            if str(row.get("outcome", "")).strip().lower() == "void":
                continue
            rows.append(row)

    by_mt: Dict[Tuple[str, str], List[Dict[str, Any]]] = {}
    methods_seen = set()
    tasks_seen = set()
    for r in rows:
        m = str(r["method"]).strip()
        t = str(r["task"]).strip()
        methods_seen.add(m)
        tasks_seen.add(t)
        by_mt.setdefault((m, t), []).append(r)

    ordered_methods = [m for m in METHOD_ORDER if m in methods_seen]
    ordered_methods += sorted(m for m in methods_seen if m not in ordered_methods)
    ordered_tasks = sorted(tasks_seen)

    def _fval(r: Dict[str, Any], key: str) -> float:
        try:
            v = float(r.get(key, "nan"))
            return v
        except (TypeError, ValueError):
            return float("nan")

    def _summarize(sub: List[Dict[str, Any]]) -> Dict[str, Any]:
        n = len(sub)
        succ = sum(1 for r in sub if str(r.get("success", "0")).strip() in ("1", "true", "True"))
        drop = sum(1 for r in sub if str(r.get("dropped", "0")).strip() in ("1", "true", "True"))
        durs = [_fval(r, "duration_s") for r in sub if str(r.get("success", "0")).strip() in ("1", "true", "True")]
        durs = [d for d in durs if math.isfinite(d)]
        regrasps = [_fval(r, "regrasps") for r in sub]
        regrasps = [x for x in regrasps if math.isfinite(x)]
        effs = [_fval(r, "peak_effort_ma") for r in sub]
        effs = [x for x in effs if math.isfinite(x)]
        return {
            "n_trials": n,
            "n_success": succ,
            "success_rate_pct": float(succ * 100.0 / max(n, 1)),
            "drop_rate_pct": float(drop * 100.0 / max(n, 1)),
            "med_time_s": float(np.median(durs)) if durs else float("nan"),
            "mean_regrasps": float(np.mean(regrasps)) if regrasps else float("nan"),
            "mean_peak_effort_ma": float(np.mean(effs)) if effs else float("nan"),
        }

    by_method_task = {}
    for (m, t), sub in by_mt.items():
        by_method_task[f"{m}::{t}"] = _summarize(sub)

    by_method = []
    for m in ordered_methods:
        sub = [r for r in rows if str(r["method"]).strip() == m]
        item = _summarize(sub)
        item["method"] = m
        item["method_display"] = METHOD_DISPLAY_NAMES.get(m, m)
        item["per_task"] = {t: by_method_task.get(f"{m}::{t}") for t in ordered_tasks}
        by_method.append(item)

    return {
        "rows": rows,
        "methods": ordered_methods,
        "tasks": ordered_tasks,
        "by_method_task": by_method_task,
        "by_method": by_method,
    }


# ---------------------------------------------------------------------------
# Markdown & Booktabs LaTeX Table Generators
# ---------------------------------------------------------------------------

def _fmt(val: float, digits: int = 1, dash: str = "—") -> str:
    if val is None or not isinstance(val, (int, float, np.floating)):
        return dash
    if not math.isfinite(float(val)):
        return dash
    return f"{float(val):.{digits}f}"


def render_table_3_3_markdown(summary: List[Dict[str, Any]], per_clip: List[Dict[str, Any]]) -> str:
    lines: List[str] = []
    lines.append("# 第三章 表 3.3：同源真机开环回放全指标对比（XHand 桌面支架）")
    lines.append("")
    lines.append("## 1. 跨轨迹综合汇总表（可直接用于论文表 3.3）")
    lines.append("")
    header = (
        "| 方法 | 数据源 | 推理延迟 mean/p95 (ms) | 机械滞后 τ_lag (ms) | DFDI p95 (°) | "
        "四指捏合 I/M/R/P (mm) | 拇指内收 p95 (°) | 食指侧摆 (°) | 自碰撞 (%) | "
        "甩指(>0.35r) | 跟踪 RMSE (°) | 编码器 Jerk (rad/s³) | 电机电流 mean/peak (mA) | 过流>360mA (%) |"
    )
    sep = "|" + "---|" * 14
    lines.append(header)
    lines.append(sep)
    for r in summary:
        pinch_str = (
            f"{_fmt(r['pinch_index_med_mm'], 1)} / {_fmt(r['pinch_middle_med_mm'], 1)} / "
            f"{_fmt(r['pinch_ring_med_mm'], 1)} / {_fmt(r['pinch_pinky_med_mm'], 1)}"
        )
        lat_str = f"{_fmt(r['infer_mean_ms'], 2)} / {_fmt(r['infer_p95_ms'], 2)}"
        eff_str = f"{_fmt(r['effort_mean_ma'], 1)} / {_fmt(r['effort_peak_ma'], 0)}"
        src_str = ",".join(r["eval_sources"])
        lines.append(
            f"| **{r['method_display']}** | `{src_str}` | {lat_str} | {_fmt(r['human_to_xhand_lag_ms'], 1)} | "
            f"{_fmt(r['dfdi_p95_deg'], 1)} | {pinch_str} | {_fmt(r['thumb_rota2_p95_deg'], 1)} | "
            f"{_fmt(r['index_abd_range_deg'], 1)} | {_fmt(r['self_coll_pct'], 2)} | "
            f"{r['whip_count_035']} ({_fmt(r['whip_per_1k'], 1)}/1k) | {_fmt(r['track_rmse_deg'], 2)} | "
            f"{_fmt(r['jerk_rms_rad_s3'], 1)} | {eff_str} | {_fmt(r['overload_360ma_pct'], 2)} |"
        )

    has_bk_or_r5 = any(
        math.isfinite(r.get("bk_pinch_index_med_mm", float("nan")))
        or math.isfinite(r.get("bk_pinch_middle_med_mm", float("nan")))
        or math.isfinite(r.get("bk_straight_index_leak_pct", float("nan")))
        or math.isfinite(r.get("r5_pinky_max_deg", float("nan")))
        for r in summary
    )
    if has_bk_or_r5:
        lines.append("")
        lines.append("## 1b. 背手自遮挡与后排小指抗寄生抖动专项对比表（R3 & R5，可直接用于表 3.3b / 消融分析）")
        lines.append("")
        lines.append(
            "| 方法 | 背手捏合 I/M/R/P (mm) ↓ | 直食指误捏 (%) ↓ | R5 主动食指 ROM/Max (°) ↑ | "
            "R5 静止无名指 p95-p5/Max (°) ↓ | R5 无名指>20° (%) ↓ | R5 静止小指 p95-p5/Max (°) ↓ | "
            "R5 小指>10° (%) ↓ | R5 小指抖动 (°/s) ↓ |"
        )
        lines.append("|" + "---|" * 9)
        for r in summary:
            bk_p = (
                f"{_fmt(r.get('bk_pinch_index_med_mm', float('nan')), 1)} / "
                f"{_fmt(r.get('bk_pinch_middle_med_mm', float('nan')), 1)} / "
                f"{_fmt(r.get('bk_pinch_ring_med_mm', float('nan')), 1)} / "
                f"{_fmt(r.get('bk_pinch_pinky_med_mm', float('nan')), 1)}"
            )
            idx_s = f"{_fmt(r.get('r5_index_rom_deg', float('nan')), 1)} / {_fmt(r.get('r5_index_max_deg', float('nan')), 1)}"
            ring_s = f"{_fmt(r.get('r5_ring_p95_5_deg', float('nan')), 1)} / {_fmt(r.get('r5_ring_max_deg', float('nan')), 1)}"
            pinky_s = f"{_fmt(r.get('r5_pinky_p95_5_deg', float('nan')), 1)} / {_fmt(r.get('r5_pinky_max_deg', float('nan')), 1)}"
            lines.append(
                f"| **{r['method_display']}** | {bk_p} | {_fmt(r.get('bk_straight_index_leak_pct', float('nan')), 2)} | "
                f"{idx_s} | {ring_s} | {_fmt(r.get('r5_ring_gt20_pct', float('nan')), 2)} | "
                f"{pinky_s} | {_fmt(r.get('r5_pinky_gt10_pct', float('nan')), 2)} | "
                f"{_fmt(r.get('r5_pinky_dps', float('nan')), 1)} |"
            )

    lines.append("")
    lines.append("## 2. 分轨迹明细（Per-Clip Breakdown）")
    lines.append("")
    lines.append(
        "| 轨迹 | 方法 | 帧数 | 推理 mean (ms) | DFDI p95 (°) | 捏合 I/M/R/P (mm) | "
        "遮挡区 Max|Δq| (rad) | 静态抖动 (°) | 跟踪 RMSE (°) | 电流 peak (mA) | 机械滞后 (ms) |"
    )
    lines.append("|" + "---|" * 11)
    for r in sorted(per_clip, key=lambda x: (x["clip_name"], METHOD_ORDER.index(x["method"]) if x["method"] in METHOD_ORDER else 99)):
        pinch_str = (
            f"{_fmt(r['pinch_index_med_mm'], 1)}/{_fmt(r['pinch_middle_med_mm'], 1)}/"
            f"{_fmt(r['pinch_ring_med_mm'], 1)}/{_fmt(r['pinch_pinky_med_mm'], 1)}"
        )
        lines.append(
            f"| `{r['clip_name']}` | {r['method_display']} | {r['n_valid_frames']} | "
            f"{_fmt(r['infer_mean_ms'], 2)} | {_fmt(r['dfdi_p95_deg'], 1)} | {pinch_str} | "
            f"{_fmt(r['occ_max_dq_rad'], 3)} | {_fmt(r['static_jitter_deg'], 2)} | "
            f"{_fmt(r['track_rmse_deg'], 2)} | {_fmt(r['effort_peak_ma'], 0)} | "
            f"{_fmt(r['human_to_xhand_lag_ms'], 1)} |"
        )
    lines.append("")
    return "\n".join(lines)


def render_table_3_3_latex(summary: List[Dict[str, Any]]) -> str:
    lines = [
        "% Auto-generated Booktabs LaTeX Table 3.3 (Chapter 3 Paired Real-Hardware Replay)",
        r"\begin{table*}[t]",
        r"\centering",
        r"\caption{Quantitative comparison of retargeting methods under paired open-loop real XHand replay.}",
        r"\label{tab:ch3_real_replay}",
        r"\resizebox{\textwidth}{!}{%",
        r"\begin{tabular}{lcccccccccc}",
        r"\toprule",
        r"Method & Infer (ms) $\downarrow$ & Lag $\tau$ (ms) $\downarrow$ & DFDI ($^\circ$) $\downarrow$ & Pinch I/M/R/P (mm) $\downarrow$ & Thumb R2 ($^\circ$) $\uparrow$ & Index Abd ($^\circ$) $\uparrow$ & Whip (/1k) $\downarrow$ & Track RMSE ($^\circ$) $\downarrow$ & Jerk (rad/s$^3$) $\downarrow$ & Current mean/peak (mA) $\downarrow$ \\",
        r"\midrule",
    ]
    has_v4 = any(r["method"] in ("causal_v4", "causal_geort") for r in summary)
    has_v37 = any(r["method"] == "causal_v37" for r in summary)
    for r in summary:
        pinch_s = (
            f"{_fmt(r['pinch_index_med_mm'], 1, '--')}/{_fmt(r['pinch_middle_med_mm'], 1, '--')}/"
            f"{_fmt(r['pinch_ring_med_mm'], 1, '--')}/{_fmt(r['pinch_pinky_med_mm'], 1, '--')}"
        )
        eff_s = f"{_fmt(r['effort_mean_ma'], 1, '--')}/{_fmt(r['effort_peak_ma'], 0, '--')}"
        name_tex = r["method_display"].replace("_", r"\_")
        if (
            (has_v4 and r["method"] in ("causal_v4", "causal_geort"))
            or (not has_v4 and has_v37 and r["method"] == "causal_v37")
            or (not has_v4 and not has_v37 and r["method"] == "causal_v3")
        ):
            name_tex = r"\textbf{" + name_tex + "}"
        lines.append(
            f"{name_tex} & {_fmt(r['infer_mean_ms'], 2, '--')} & {_fmt(r['human_to_xhand_lag_ms'], 1, '--')} & "
            f"{_fmt(r['dfdi_p95_deg'], 1, '--')} & {pinch_s} & {_fmt(r['thumb_rota2_p95_deg'], 1, '--')} & "
            f"{_fmt(r['index_abd_range_deg'], 1, '--')} & {_fmt(r['whip_per_1k'], 1, '--')} & "
            f"{_fmt(r['track_rmse_deg'], 2, '--')} & {_fmt(r['jerk_rms_rad_s3'], 1, '--')} & {eff_s} \\\\"
        )
    lines.extend(
        [
            r"\bottomrule",
            r"\end{tabular}%",
            r"}",
            r"\end{table*}",
            "",
        ]
    )
    return "\n".join(lines)


def render_table_3_3b_backhand_latex(summary: List[Dict[str, Any]]) -> str:
    """Booktabs LaTeX table for R3 Backhand Occlusion Pinch & R5 Stationary Rear-Finger Stability."""
    lines = [
        "% Auto-generated Booktabs LaTeX Table 3.3b (Backhand Occlusion & Rear-Finger Anti-Chatter)",
        r"\begin{table*}[t]",
        r"\centering",
        r"\caption{Backhand self-occlusion pinch closure (R3, $c_{\mathrm{view}}<-0.25$) and stationary rear-finger anti-chatter stability during dynamic thumb-index motion (R5).}",
        r"\label{tab:ch3_backhand_ablation}",
        r"\resizebox{\textwidth}{!}{%",
        r"\begin{tabular}{lcccccccc}",
        r"\toprule",
        r"Method & Backhand Pinch I/M/R/P (mm) $\downarrow$ & Straight-Idx Leak (\%) $\downarrow$ & R5 Idx ROM/Max ($^\circ$) $\uparrow$ & R5 Ring p95--5/Max ($^\circ$) $\downarrow$ & R5 Ring $>20^\circ$ (\%) $\downarrow$ & R5 Pinky p95--5/Max ($^\circ$) $\downarrow$ & R5 Pinky $>10^\circ$ (\%) $\downarrow$ & R5 Pinky Vel ($^\circ$/s) $\downarrow$ \\",
        r"\midrule",
    ]
    has_v4 = any(r["method"] in ("causal_v4", "causal_geort") for r in summary)
    has_v37 = any(r["method"] == "causal_v37" for r in summary)
    for r in summary:
        bk_p = (
            f"{_fmt(r.get('bk_pinch_index_med_mm', float('nan')), 1, '--')}/"
            f"{_fmt(r.get('bk_pinch_middle_med_mm', float('nan')), 1, '--')}/"
            f"{_fmt(r.get('bk_pinch_ring_med_mm', float('nan')), 1, '--')}/"
            f"{_fmt(r.get('bk_pinch_pinky_med_mm', float('nan')), 1, '--')}"
        )
        idx_s = f"{_fmt(r.get('r5_index_rom_deg', float('nan')), 1, '--')}/{_fmt(r.get('r5_index_max_deg', float('nan')), 1, '--')}"
        ring_s = f"{_fmt(r.get('r5_ring_p95_5_deg', float('nan')), 1, '--')}/{_fmt(r.get('r5_ring_max_deg', float('nan')), 1, '--')}"
        pinky_s = f"{_fmt(r.get('r5_pinky_p95_5_deg', float('nan')), 1, '--')}/{_fmt(r.get('r5_pinky_max_deg', float('nan')), 1, '--')}"
        nm = r["method_display"].replace("_", r"\_")
        if (
            (has_v4 and r["method"] in ("causal_v4", "causal_geort"))
            or (not has_v4 and has_v37 and r["method"] == "causal_v37")
            or (not has_v4 and not has_v37 and r["method"] == "causal_v3")
        ):
            nm = r"\textbf{" + nm + "}"
        lines.append(
            f"{nm} & {bk_p} & {_fmt(r.get('bk_straight_index_leak_pct', float('nan')), 2, '--')} & "
            f"{idx_s} & {ring_s} & {_fmt(r.get('r5_ring_gt20_pct', float('nan')), 2, '--')} & "
            f"{pinky_s} & {_fmt(r.get('r5_pinky_gt10_pct', float('nan')), 2, '--')} & "
            f"{_fmt(r.get('r5_pinky_dps', float('nan')), 1, '--')} \\\\"
        )
    lines.extend(
        [
            r"\bottomrule",
            r"\end{tabular}%",
            r"}",
            r"\end{table*}",
            "",
        ]
    )
    return "\n".join(lines)


def render_table_3_4_markdown(cl: Dict[str, Any]) -> str:
    lines = ["# 第三章 表 3.4：XHand 真机桌面支架闭环任务对比（T1–T6）", ""]
    if not cl["by_method"]:
        lines.append("_暂无闭环任务记录（使用 `record-live` 采集 T1–T6 试次后自动生成）。_")
        return "\n".join(lines)
    tasks = cl["tasks"]
    header = "| 方法 | " + " | ".join(f"{t} 成功率" for t in tasks) + " | 综合成功率 | 掉落率 | 中位耗时 (s) | 平均重抓 | 平均峰值电流 (mA) |"
    sep = "|" + "---|" * (len(tasks) + 6)
    lines.append(header)
    lines.append(sep)
    for row in cl["by_method"]:
        cells = []
        for t in tasks:
            sub = row["per_task"].get(t)
            if sub and sub["n_trials"] > 0:
                cells.append(f"{sub['n_success']}/{sub['n_trials']} ({sub['success_rate_pct']:.0f}%)")
            else:
                cells.append("—")
        lines.append(
            f"| **{row['method_display']}** | "
            + " | ".join(cells)
            + f" | **{row['success_rate_pct']:.1f}%** ({row['n_success']}/{row['n_trials']}) | "
            f"{row['drop_rate_pct']:.1f}% | {_fmt(row['med_time_s'], 1)} | "
            f"{_fmt(row['mean_regrasps'], 2)} | {_fmt(row['mean_peak_effort_ma'], 0)} |"
        )
    lines.append("")
    return "\n".join(lines)


def render_table_3_4_latex(cl: Dict[str, Any]) -> str:
    tasks = cl["tasks"]
    cols = "l" + "c" * (len(tasks) + 4)
    lines = [
        "% Auto-generated Booktabs LaTeX Table 3.4 (Chapter 3 Closed-Loop Real Manipulation)",
        r"\begin{table*}[t]",
        r"\centering",
        r"\caption{Closed-loop real-object manipulation success rates and efficiency on standalone XHand desktop fixture.}",
        r"\label{tab:ch3_closed_loop}",
        r"\begin{tabular}{" + cols + "}",
        r"\toprule",
        "Method & "
        + " & ".join(t.replace("_", r"\_") for t in tasks)
        + r" & Overall (\%) $\uparrow$ & Drop (\%) $\downarrow$ & Med. Time (s) $\downarrow$ & Regrasps $\downarrow$ \\",
        r"\midrule",
    ]
    has_v4_cl = any(row["method"] in ("causal_v4", "causal_geort") for row in cl["by_method"])
    has_v37_cl = any(row["method"] == "causal_v37" for row in cl["by_method"])
    for row in cl["by_method"]:
        cells = []
        for t in tasks:
            sub = row["per_task"].get(t)
            if sub and sub["n_trials"] > 0:
                cells.append(f"{sub['success_rate_pct']:.0f}\\%")
            else:
                cells.append("--")
        nm = row["method_display"].replace("_", r"\_")
        if (
            (has_v4_cl and row["method"] in ("causal_v4", "causal_geort"))
            or (not has_v4_cl and has_v37_cl and row["method"] == "causal_v37")
            or (not has_v4_cl and not has_v37_cl and row["method"] == "causal_v3")
        ):
            nm = r"\textbf{" + nm + "}"
        lines.append(
            f"{nm} & "
            + " & ".join(cells)
            + f" & {row['success_rate_pct']:.1f} & {row['drop_rate_pct']:.1f} & "
            f"{_fmt(row['med_time_s'], 1, '--')} & {_fmt(row['mean_regrasps'], 2, '--')} \\\\"
        )
    lines.extend([r"\bottomrule", r"\end{tabular}", r"\end{table*}", ""])
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# 300-DPI Publication Figures (Matplotlib Agg Backend)
# ---------------------------------------------------------------------------

def generate_figures(
    replay_files: List[Path],
    summary: List[Dict[str, Any]],
    closed_loop: Dict[str, Any],
    out_dir: Path,
    side: str = "right",
) -> List[str]:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams.update(
        {
            "font.family": "DejaVu Sans",
            "font.size": 9.5,
            "axes.titlesize": 10.5,
            "axes.labelsize": 9.5,
            "axes.spines.top": False,
            "axes.spines.right": False,
            "axes.grid": True,
            "grid.alpha": 0.25,
            "legend.frameon": False,
            "figure.dpi": 300,
        }
    )

    saved: List[str] = []
    out_dir.mkdir(parents=True, exist_ok=True)
    fk = XHandURDFFK(side=side)

    # ---- Figure 3.3a: Paired Time-Series Overlay per Clip ----
    by_clip: Dict[str, Dict[str, Path]] = {}
    for p in replay_files:
        d = np.load(str(p), allow_pickle=True)
        meta = json.loads(str(d["meta_json"].item())) if "meta_json" in d.files else {}
        cname = str(meta.get("clip_name", "clip"))
        meth = str(meta.get("method", p.stem))
        # Keep latest file per (clip, method)
        by_clip.setdefault(cname, {})[meth] = p

    for cname, mpaths in sorted(by_clip.items()):
        ordered = [m for m in METHOD_ORDER if m in mpaths] + sorted(
            m for m in mpaths if m not in METHOD_ORDER
        )
        if not ordered:
            continue
        fig, axes = plt.subplots(4, 1, figsize=(10.5, 8.6), sharex=True)
        fig.suptitle(f"Paired XHand Replay Time-Series Comparison: {cname}", fontsize=12, fontweight="bold")

        # Reference curve (first method) for visibility & human pinch
        ref_d = np.load(str(mpaths[ordered[0]]), allow_pickle=True)
        n_ref = ref_d["q_cmd"].shape[0]
        dt_ref = np.asarray(ref_d["dt_ms"], dtype=np.float64) if "dt_ms" in ref_d.files else np.full((n_ref,), 11.3)
        t_ref = np.cumsum(np.clip(dt_ref, 1.0, 200.0)) * 1e-3
        t_ref -= t_ref[0]

        kpts_ref = np.asarray(ref_d["kpts_canon"], dtype=np.float64)
        hp_min = np.min(human_pinch_distances_mm(kpts_ref), axis=1)
        c_view = (
            np.asarray(ref_d["palm_view_cos"], dtype=np.float64)
            if "palm_view_cos" in ref_d.files
            else np.full((n_ref,), np.nan)
        )
        # Panel 1: Human pinch proximity + palm visibility
        ax0 = axes[0]
        ax0.plot(t_ref, hp_min, color="#111827", lw=1.2, label="Human min thumb-finger dist (mm)")
        ax0.axhline(30.0, color="#6B7280", ls="--", lw=0.8, label="Pinch threshold (30 mm)")
        ax0.set_ylabel("Human Dist (mm)")
        ax0.set_ylim(0, max(120.0, float(np.nanpercentile(hp_min, 98)) * 1.1))
        if np.isfinite(c_view).any():
            occ_m = c_view < -0.1
            for ax in axes:
                ax.fill_between(
                    t_ref, 0, 1, where=occ_m, color="#FEE2E2", alpha=0.45,
                    transform=ax.get_xaxis_transform(), label="_nolegend_",
                )
            ax0_r = ax0.twinx()
            ax0_r.plot(t_ref, c_view, color="#059669", lw=0.9, alpha=0.75, label="Palm view cos (c_view)")
            ax0_r.set_ylabel("c_view", color="#059669")
            ax0_r.set_ylim(-1.1, 1.1)
            ax0_r.spines["top"].set_visible(False)
        ax0.legend(loc="upper right", fontsize=8)

        is_r5_plot = ("r5" in cname.lower()) or ("pinky_dynamic" in cname.lower())
        any_effort = False
        for m in ordered:
            d = np.load(str(mpaths[m]), allow_pickle=True)
            q_cmd = np.asarray(d["q_cmd"], dtype=np.float64)
            q_meas = np.asarray(d["q_meas"], dtype=np.float64) if "q_meas" in d.files else np.full_like(q_cmd, np.nan)
            has_m = bool(np.isfinite(q_meas).mean() > 0.8)
            q_use = np.where(np.isfinite(q_meas), q_meas, q_cmd) if has_m else q_cmd
            dt_m = np.asarray(d["dt_ms"], dtype=np.float64) if "dt_ms" in d.files else np.full((q_cmd.shape[0],), 11.3)
            t_m = np.cumsum(np.clip(dt_m, 1.0, 200.0)) * 1e-3
            t_m -= t_m[0]

            col = METHOD_COLORS.get(m, "#374151")
            lbl = METHOD_DISPLAY_NAMES.get(m, m)
            lw = 1.65 if m in ("causal_v4", "causal_geort") else (1.35 if m == "causal_v37" else 1.15)

            if is_r5_plot:
                # Panel 2: Stationary Ring MCP (deg); Panel 3: Stationary Pinky MCP (deg)
                axes[1].plot(t_m, np.rad2deg(q_use[:, 8]), color=col, lw=lw, label=lbl)
                axes[2].plot(t_m, np.rad2deg(q_use[:, 10]), color=col, lw=lw, label=lbl)
            else:
                # Panel 2: Thumb Rota2 (deep inward fold) in deg
                axes[1].plot(t_m, np.rad2deg(q_use[:, 2]), color=col, lw=lw, label=lbl)
                # Panel 3: Min 4-finger robot FK pinch distance (mm)
                rp = np.min(fk.pinch_distances_mm(q_use), axis=1)
                axes[2].plot(t_m, rp, color=col, lw=lw, label=lbl)

            # Panel 4: Max motor current (mA) OR max per-frame |Δq| if dry-run
            eff = np.asarray(d["effort_ma"], dtype=np.float64) if "effort_ma" in d.files else np.full_like(q_cmd, np.nan)
            if np.isfinite(eff).any():
                any_effort = True
                emax = np.nanmax(np.abs(eff), axis=1)
                axes[3].plot(t_m, emax, color=col, lw=1.1, label=lbl)
            else:
                dq = np.max(np.abs(np.diff(q_use, axis=0, prepend=q_use[0:1])), axis=1)
                axes[3].plot(t_m, dq, color=col, lw=1.1, label=lbl)

        if is_r5_plot:
            axes[1].set_ylabel("Stationary Ring MCP (deg)")
            axes[1].axhline(20.0, color="#DC2626", ls=":", lw=0.9, label="Chatter threshold (20°)")
            axes[2].set_ylabel("Stationary Pinky MCP (deg)")
            axes[2].axhline(10.0, color="#DC2626", ls=":", lw=0.9, label="Chatter threshold (10°)")
        else:
            axes[1].set_ylabel("Thumb Rota2 (deg)")
            axes[2].set_ylabel("XHand Min Pinch (mm)")
            axes[2].axhline(20.0, color="#6B7280", ls=":", lw=0.8)
        axes[1].legend(loc="upper right", ncol=min(len(ordered), 4), fontsize=7.5)
        if any_effort:
            axes[3].set_ylabel("Peak Motor Current (mA)")
            axes[3].axhline(360.0, color="#DC2626", ls="--", lw=0.9, label="90% cap (360 mA)")
            axes[3].axhline(400.0, color="#991B1B", ls=":", lw=0.9, label="Limit (400 mA)")
        else:
            axes[3].set_ylabel("Max |dq| / frame (rad)")
            axes[3].axhline(0.35, color="#DC2626", ls="--", lw=0.9, label="Whip threshold (0.35 rad)")
        axes[3].set_xlabel("Time (s)")
        axes[3].legend(loc="upper right", ncol=3, fontsize=8)

        fig.tight_layout(rect=(0, 0, 1, 0.96))
        for ext in ("png", "pdf"):
            out_p = out_dir / f"fig_3_3a_timeseries_{cname}.{ext}"
            fig.savefig(str(out_p), dpi=300)
            saved.append(str(out_p))
        plt.close(fig)

    # ---- Figure 3.3b: Kinematics Bar Chart (4-Finger Pinch + DFDI + Active ROM) ----
    if summary:
        fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(12.2, 4.0))
        methods = [r["method"] for r in summary]
        labels = [r["method_display"] for r in summary]
        colors = [METHOD_COLORS.get(m, "#4B5563") for m in methods]
        x = np.arange(len(methods))

        # Panel 1: 4-finger pinch closure (mm)
        w = 0.18
        fingers = [("Index", "pinch_index_med_mm"), ("Middle", "pinch_middle_med_mm"), ("Ring", "pinch_ring_med_mm"), ("Pinky", "pinch_pinky_med_mm")]
        fcols = ["#1D4ED8", "#059669", "#D97706", "#DC2626"]
        for fi, (fn, fk_key) in enumerate(fingers):
            vals = [r[fk_key] if math.isfinite(r[fk_key]) else 0.0 for r in summary]
            ax1.bar(x + (fi - 1.5) * w, vals, width=w, label=fn, color=fcols[fi], alpha=0.88)
        ax1.set_xticks(x)
        ax1.set_xticklabels(labels, rotation=18, ha="right", fontsize=8)
        ax1.set_ylabel("Median Pinch Distance (mm) ↓")
        ax1.set_title("4-Finger Pinch Closure")
        ax1.legend(fontsize=8, ncol=2)

        # Panel 2: DFDI p95 (deg)
        dfdi_vals = [r["dfdi_p95_deg"] if math.isfinite(r["dfdi_p95_deg"]) else 0.0 for r in summary]
        bars2 = ax2.bar(x, dfdi_vals, color=colors, width=0.55, alpha=0.9)
        for b, v in zip(bars2, dfdi_vals):
            ax2.text(b.get_x() + b.get_width() / 2.0, v + 0.8, f"{v:.1f}°", ha="center", va="bottom", fontsize=8)
        ax2.set_xticks(x)
        ax2.set_xticklabels(labels, rotation=18, ha="right", fontsize=8)
        ax2.set_ylabel("DFDI p95 (deg) ↓")
        ax2.set_title("Distal-First Distortion Index")

        # Panel 3: Thumb Rota2 p95 & Index Abduction Range (deg)
        tr2 = [r["thumb_rota2_p95_deg"] if math.isfinite(r["thumb_rota2_p95_deg"]) else 0.0 for r in summary]
        iabd = [r["index_abd_range_deg"] if math.isfinite(r["index_abd_range_deg"]) else 0.0 for r in summary]
        ax3.bar(x - 0.18, tr2, width=0.35, color="#DC2626", alpha=0.85, label="Thumb Rota2 p95 (°)")
        ax3.bar(x + 0.18, iabd, width=0.35, color="#2563EB", alpha=0.85, label="Index Abduct ROM (°)")
        ax3.set_xticks(x)
        ax3.set_xticklabels(labels, rotation=18, ha="right", fontsize=8)
        ax3.set_ylabel("Effective Range (deg) ↑")
        ax3.set_title("Thumb Inward Fold & Index Abduction")
        ax3.legend(fontsize=8)

        fig.tight_layout()
        for ext in ("png", "pdf"):
            out_p = out_dir / f"fig_3_3b_kinematics_pinch_dfdi.{ext}"
            fig.savefig(str(out_p), dpi=300)
            saved.append(str(out_p))
        plt.close(fig)

        # ---- Figure 3.3c: Latency, Mechanical Lag, Jerk & Motor Current ----
        fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(12.2, 4.0))
        inf_m = [r["infer_mean_ms"] if math.isfinite(r["infer_mean_ms"]) else 0.0 for r in summary]
        inf_p95 = [r["infer_p95_ms"] if math.isfinite(r["infer_p95_ms"]) else 0.0 for r in summary]
        ax1.bar(x - 0.18, inf_m, width=0.35, color="#2563EB", alpha=0.9, label="Mean (ms)")
        ax1.bar(x + 0.18, inf_p95, width=0.35, color="#93C5FD", alpha=0.95, label="P95 (ms)")
        ax1.axhline(11.1, color="#DC2626", ls="--", lw=0.9, label="90 Hz budget (11.1 ms)")
        ax1.set_xticks(x)
        ax1.set_xticklabels(labels, rotation=18, ha="right", fontsize=8)
        ax1.set_ylabel("Compute Latency (ms) ↓")
        ax1.set_title("Robot CPU Streaming Latency")
        ax1.legend(fontsize=7.5)

        jerk_v = [r["jerk_rms_rad_s3"] if math.isfinite(r["jerk_rms_rad_s3"]) else 0.0 for r in summary]
        bars_j = ax2.bar(x, jerk_v, color=colors, width=0.55, alpha=0.9)
        for b, v in zip(bars_j, jerk_v):
            ax2.text(b.get_x() + b.get_width() / 2.0, v + max(jerk_v + [1.0]) * 0.02, f"{v:.0f}", ha="center", va="bottom", fontsize=8)
        ax2.set_xticks(x)
        ax2.set_xticklabels(labels, rotation=18, ha="right", fontsize=8)
        ax2.set_ylabel("RMS Angular Jerk (rad/s³) ↓")
        ax2.set_title("Trajectory Smoothness (50 Hz)")

        has_eff = any(math.isfinite(r["effort_mean_ma"]) for r in summary)
        if has_eff:
            em = [r["effort_mean_ma"] if math.isfinite(r["effort_mean_ma"]) else 0.0 for r in summary]
            ep = [r["effort_p95_ma"] if math.isfinite(r["effort_p95_ma"]) else 0.0 for r in summary]
            ax3.bar(x - 0.18, em, width=0.35, color="#0D9488", alpha=0.9, label="Mean |I| (mA)")
            ax3.bar(x + 0.18, ep, width=0.35, color="#F59E0B", alpha=0.9, label="P95 |I| (mA)")
            ax3.axhline(360.0, color="#DC2626", ls="--", lw=0.9, label="90% Cap (360 mA)")
            ax3.set_ylabel("Motor Current (mA) ↓")
            ax3.set_title("Real Actuator Current Stress")
            ax3.legend(fontsize=7.5)
        else:
            whip_v = [r["whip_per_1k"] if math.isfinite(r["whip_per_1k"]) else 0.0 for r in summary]
            ax3.bar(x, whip_v, color=colors, width=0.55, alpha=0.9)
            ax3.set_ylabel("Whip Jumps >0.35 rad (/1k) ↓")
            ax3.set_title("Jump / Whip Rate")
        ax3.set_xticks(x)
        ax3.set_xticklabels(labels, rotation=18, ha="right", fontsize=8)

        fig.tight_layout()
        for ext in ("png", "pdf"):
            out_p = out_dir / f"fig_3_3c_hardware_latency_stress.{ext}"
            fig.savefig(str(out_p), dpi=300)
            saved.append(str(out_p))
        plt.close(fig)

        # ---- Figure 3.3d: V3.7 Backhand Occlusion Pinch & Stationary Rear-Finger Anti-Chatter ----
        has_bk_fig = any(
            math.isfinite(r.get("bk_pinch_index_med_mm", float("nan")))
            or math.isfinite(r.get("r5_pinky_max_deg", float("nan")))
            for r in summary
        )
        if has_bk_fig:
            fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(13.2, 4.2))
            # Panel 1: Backhand 4-finger pinch closure (R3, c_view < -0.25)
            w = 0.18
            bk_fingers = [
                ("Index", "bk_pinch_index_med_mm"),
                ("Middle", "bk_pinch_middle_med_mm"),
                ("Ring", "bk_pinch_ring_med_mm"),
                ("Pinky", "bk_pinch_pinky_med_mm"),
            ]
            fcols = ["#1D4ED8", "#059669", "#D97706", "#DC2626"]
            for fi, (fn, bk_k) in enumerate(bk_fingers):
                vals = [r.get(bk_k, float("nan")) if math.isfinite(r.get(bk_k, float("nan"))) else 0.0 for r in summary]
                ax1.bar(x + (fi - 1.5) * w, vals, width=w, label=fn, color=fcols[fi], alpha=0.88)
            ax1.axhline(22.0, color="#6B7280", ls="--", lw=0.9, label="Closure target (22 mm)")
            ax1.set_xticks(x)
            ax1.set_xticklabels(labels, rotation=24, ha="right", fontsize=7.5)
            ax1.set_ylabel("Backhand Median Pinch (mm) ↓")
            ax1.set_title("R3 Backhand 4-Finger Pinch (c_view < -0.25)")
            ax1.legend(fontsize=7.2, ncol=2)

            # Panel 2: Straight-Index False-Pinch Leakage (R3)
            leak_v = [
                r.get("bk_straight_index_leak_pct", float("nan"))
                if math.isfinite(r.get("bk_straight_index_leak_pct", float("nan")))
                else 0.0
                for r in summary
            ]
            bars_lk = ax2.bar(x, leak_v, color=colors, width=0.55, alpha=0.9)
            for b, v in zip(bars_lk, leak_v):
                ax2.text(b.get_x() + b.get_width() / 2.0, v + max(leak_v + [1.0]) * 0.02, f"{v:.1f}%", ha="center", va="bottom", fontsize=7.5)
            ax2.set_xticks(x)
            ax2.set_xticklabels(labels, rotation=24, ha="right", fontsize=7.5)
            ax2.set_ylabel("False-Pinch Leakage (%) ↓")
            ax2.set_title("R3 Straight-Index False Pinch (Backhand)")

            # Panel 3: R5 Stationary Ring/Pinky Peak Chatter vs Active Index Max
            r5_ring_m = [r.get("r5_ring_max_deg", float("nan")) if math.isfinite(r.get("r5_ring_max_deg", float("nan"))) else 0.0 for r in summary]
            r5_pinky_m = [r.get("r5_pinky_max_deg", float("nan")) if math.isfinite(r.get("r5_pinky_max_deg", float("nan"))) else 0.0 for r in summary]
            r5_pinky_s = [r.get("r5_pinky_p95_5_deg", float("nan")) if math.isfinite(r.get("r5_pinky_p95_5_deg", float("nan"))) else 0.0 for r in summary]
            w3 = 0.25
            ax3.bar(x - w3, r5_ring_m, width=w3, color="#F59E0B", alpha=0.9, label="Ring Max (°) ↓")
            ax3.bar(x, r5_pinky_m, width=w3, color="#DC2626", alpha=0.9, label="Pinky Max (°) ↓")
            ax3.bar(x + w3, r5_pinky_s, width=w3, color="#7C3AED", alpha=0.88, label="Pinky p95-p5 (°) ↓")
            ax3.axhline(20.0, color="#B45309", ls=":", lw=0.8, label="Ring 20° ref")
            ax3.axhline(10.0, color="#991B1B", ls="--", lw=0.8, label="Pinky 10° ref")
            ax3.set_xticks(x)
            ax3.set_xticklabels(labels, rotation=24, ha="right", fontsize=7.5)
            ax3.set_ylabel("Stationary MCP Excursion (deg) ↓")
            ax3.set_title("R5 Stationary Ring/Pinky Anti-Chatter")
            ax3.legend(fontsize=7.2, ncol=2)

            fig.tight_layout()
            for ext in ("png", "pdf"):
                out_p = out_dir / f"fig_3_3d_backhand_v37_ablation.{ext}"
                fig.savefig(str(out_p), dpi=300)
                saved.append(str(out_p))
            plt.close(fig)

    # ---- Figure 3.4: Closed-Loop T1-T6 Success Rates ----
    if closed_loop.get("by_method"):
        tasks = closed_loop["tasks"]
        bms = closed_loop["by_method"]
        fig, ax = plt.subplots(figsize=(9.5, 4.2))
        xt = np.arange(len(tasks) + 1)
        w = 0.72 / max(len(bms), 1)
        for mi, row in enumerate(bms):
            vals = []
            for t in tasks:
                sub = row["per_task"].get(t)
                vals.append(sub["success_rate_pct"] if sub and sub["n_trials"] > 0 else 0.0)
            vals.append(row["success_rate_pct"])
            col = METHOD_COLORS.get(row["method"], "#4B5563")
            offset = (mi - (len(bms) - 1) / 2.0) * w
            ax.bar(xt + offset, vals, width=w * 0.92, color=col, label=row["method_display"], alpha=0.9)
        ax.set_xticks(xt)
        ax.set_xticklabels(tasks + ["Overall"], rotation=15, ha="right")
        ax.set_ylim(0, 110)
        ax.set_ylabel("Success Rate (%) ↑")
        ax.set_title("Closed-Loop Real-Object Manipulation Success Rate (XHand Desktop Fixture)")
        ax.legend(ncol=min(len(bms), 4))
        fig.tight_layout()
        for ext in ("png", "pdf"):
            out_p = out_dir / f"fig_3_4_closed_loop_tasks.{ext}"
            fig.savefig(str(out_p), dpi=300)
            saved.append(str(out_p))
        plt.close(fig)

    return saved
