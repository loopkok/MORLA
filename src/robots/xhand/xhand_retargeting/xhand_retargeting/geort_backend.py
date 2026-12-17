"""Pure-PyTorch GeoRT neural IK retargeting backend for XHand.

Loads checkpoints exported by facebookresearch/GeoRT (``config.json`` +
``last.pth`` / ``epoch_*.pth``) without importing SAPIEN, Open3D, or the
external GeoRT training repository. PyTorch is imported lazily when the backend
is constructed so static catalog discovery never imports ML dependencies.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Iterable, Optional, Tuple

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


def parse_geort_config(config: dict, side: Optional[str] = None) -> dict:
    """Validate and parse a GeoRT exported ``config.json`` dictionary."""
    if not isinstance(config, dict):
        raise ValueError("GeoRT config must be a JSON object")

    joint_order = config.get("joint_order")
    if not isinstance(joint_order, list) or not joint_order or not all(
        isinstance(name, str) and name for name in joint_order
    ):
        raise ValueError("GeoRT config must define a non-empty joint_order list")
    if len(set(joint_order)) != len(joint_order):
        raise ValueError("GeoRT config joint_order contains duplicate joint names")

    if side is not None:
        side_norm = str(side).strip().lower()
        if side_norm not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")
        prefix = f"{side_norm}_hand_"
        expected = {prefix + name for name in XHAND_CANONICAL_JOINTS}
        missing = sorted(expected - set(joint_order))
        if missing:
            raise ValueError(
                f"GeoRT config for side={side_norm!r} is missing required joints: {missing}"
            )

    joint_limits = config.get("joint")
    if not isinstance(joint_limits, dict):
        raise ValueError("GeoRT config must define joint.lower and joint.upper limits")
    lower = np.asarray(joint_limits.get("lower", []), dtype=np.float64)
    upper = np.asarray(joint_limits.get("upper", []), dtype=np.float64)
    n_dof = len(joint_order)
    if lower.shape != (n_dof,) or upper.shape != (n_dof,):
        raise ValueError(
            f"GeoRT joint limits must match joint_order length ({n_dof}), "
            f"got lower={lower.shape}, upper={upper.shape}"
        )
    if not np.isfinite(lower).all() or not np.isfinite(upper).all():
        raise ValueError("GeoRT joint limits must be finite")
    if np.any(lower >= upper):
        raise ValueError("GeoRT joint lower limits must be strictly less than upper limits")

    fingertips = config.get("fingertip_link")
    if not isinstance(fingertips, list) or not fingertips:
        raise ValueError("GeoRT config must define a non-empty fingertip_link list")

    keypoint_joints = []
    human_ids = []
    covered_indices = []
    for entry in fingertips:
        if not isinstance(entry, dict):
            raise ValueError("each GeoRT fingertip_link entry must be an object")
        human_id = entry.get("human_hand_id")
        if type(human_id) is not int or not (0 <= human_id < 21):
            raise ValueError(f"invalid GeoRT human_hand_id: {human_id!r}")
        finger_joints = entry.get("joint")
        if not isinstance(finger_joints, list) or not finger_joints:
            raise ValueError("each GeoRT fingertip_link entry must list driving joints")
        indices = []
        for joint_name in finger_joints:
            if joint_name not in joint_order:
                raise ValueError(f"fingertip joint {joint_name!r} not in joint_order")
            indices.append(joint_order.index(joint_name))
        keypoint_joints.append(indices)
        human_ids.append(human_id)
        covered_indices.extend(indices)

    if len(covered_indices) != n_dof or set(covered_indices) != set(range(n_dof)):
        raise ValueError(
            "GeoRT fingertip_link joints must form a disjoint partition of joint_order"
        )

    return {
        "joint_order": tuple(joint_order),
        "keypoint_joints": keypoint_joints,
        "human_ids": tuple(human_ids),
        "lower": lower,
        "upper": upper,
    }


def resolve_geort_artifacts(
    side: str,
    model_dir: Optional[str | Path] = None,
    checkpoint_path: Optional[str | Path] = None,
    config_path: Optional[str | Path] = None,
    epoch: Optional[int] = None,
) -> Tuple[Path, Path]:
    """Resolve GeoRT ``(checkpoint_path, config_path)`` for the requested side."""
    side_norm = str(side).strip().lower()
    if side_norm not in ("left", "right"):
        raise ValueError("side must be 'left' or 'right'")

    ckpt_filename = (
        f"epoch_{int(epoch)}.pth" if epoch is not None and int(epoch) > 0 else "last.pth"
    )

    if checkpoint_path or config_path or model_dir:
        base_dir = Path(model_dir).expanduser().resolve() if model_dir else None
        ckpt = (
            Path(checkpoint_path).expanduser().resolve()
            if checkpoint_path
            else (base_dir / ckpt_filename if base_dir is not None else None)
        )
        cfg = (
            Path(config_path).expanduser().resolve()
            if config_path
            else (
                base_dir / "config.json"
                if base_dir is not None
                else (ckpt.parent / "config.json" if ckpt is not None else None)
            )
        )
        if ckpt is None or not ckpt.is_file():
            raise FileNotFoundError(f"GeoRT checkpoint does not exist: {ckpt}")
        if cfg is None or not cfg.is_file():
            raise FileNotFoundError(f"GeoRT config.json does not exist: {cfg}")
        return ckpt, cfg

    from morla_core.resource_locator import ResourceLookupError, resolve_plugin_resource

    rel_dir = f"models/geort/xhand_{side_norm}"
    try:
        ckpt = resolve_plugin_resource("xhand_retargeting", f"{rel_dir}/{ckpt_filename}")
        cfg = resolve_plugin_resource("xhand_retargeting", f"{rel_dir}/config.json")
    except ResourceLookupError as exc:
        raise FileNotFoundError(
            f"Bundled GeoRT model for XHand side={side_norm!r} is not installed "
            f"(expected xhand_retargeting/{rel_dir}); provide geort_model_dir or "
            f"select retarget_backend='dexpilot'."
        ) from exc
    return ckpt, cfg


def _build_ik_model(torch, nn, keypoint_joints: Iterable[Iterable[int]], hidden: int = 128):
    """Construct an IKModel structurally identical to upstream GeoRT's IKModel."""

    def _finger_net(n_joint: int):
        return nn.Sequential(
            nn.Linear(3, hidden),
            nn.LeakyReLU(),
            nn.BatchNorm1d(hidden),
            nn.Linear(hidden, hidden),
            nn.LeakyReLU(),
            nn.BatchNorm1d(hidden),
            nn.Linear(hidden, n_joint),
            nn.Tanh(),
        )

    class _GeoRTIKModel(nn.Module):
        def __init__(self, kp_joints):
            super().__init__()
            self.keypoint_joints = [list(j) for j in kp_joints]
            self.n_total_joint = sum(len(j) for j in self.keypoint_joints)
            self.nets = nn.ModuleList([_finger_net(len(j)) for j in self.keypoint_joints])

        def forward(self, x):
            batch_size = x.size(0)
            out = torch.zeros((batch_size, self.n_total_joint), dtype=x.dtype, device=x.device)
            for i, net in enumerate(self.nets):
                out[:, self.keypoint_joints[i]] = net(x[:, i])
            return out

    return _GeoRTIKModel(keypoint_joints)


def _select_device(torch, device: str):
    spec = str(device or "cpu").strip().lower()
    if spec == "auto":
        return torch.device("cuda" if torch.cuda.is_available() else "cpu")
    if spec == "cpu":
        return torch.device("cpu")
    if spec == "cuda" or spec.startswith("cuda:"):
        if not torch.cuda.is_available():
            raise RuntimeError(
                f"GeoRT requested device={spec!r}, but PyTorch CUDA is unavailable in this environment"
            )
        return torch.device(spec)
    raise ValueError(f"unsupported GeoRT device {device!r}; expected 'cpu', 'cuda', or 'auto'")


class XHandGeoRTBackend:
    """Pure-PyTorch inference wrapper for GeoRT XHand checkpoints."""

    def __init__(
        self,
        side: str = "right",
        *,
        model_dir: Optional[str | Path] = None,
        checkpoint_path: Optional[str | Path] = None,
        config_path: Optional[str | Path] = None,
        device: str = "cpu",
        epoch: Optional[int] = None,
    ):
        self.side = str(side).strip().lower()
        if self.side not in ("left", "right"):
            raise ValueError("side must be 'left' or 'right'")

        ckpt_path, cfg_path = resolve_geort_artifacts(
            self.side,
            model_dir=model_dir,
            checkpoint_path=checkpoint_path,
            config_path=config_path,
            epoch=epoch,
        )
        config = json.loads(cfg_path.read_text(encoding="utf-8"))
        parsed = parse_geort_config(config, side=self.side)

        try:
            import torch
            import torch.nn as nn
        except ImportError as exc:
            raise RuntimeError("GeoRT backend requires PyTorch (torch)") from exc

        self._torch = torch
        self._torch_device = _select_device(torch, device)
        self.device = str(self._torch_device)
        self.checkpoint_path = ckpt_path
        self.config_path = cfg_path
        self.joint_names: Tuple[str, ...] = parsed["joint_order"]
        self.human_ids: Tuple[int, ...] = parsed["human_ids"]
        self.lower_limits: np.ndarray = parsed["lower"]
        self.upper_limits: np.ndarray = parsed["upper"]
        self._span: np.ndarray = self.upper_limits - self.lower_limits

        self._model = _build_ik_model(torch, nn, parsed["keypoint_joints"]).to(self._torch_device)
        try:
            state_dict = torch.load(
                str(ckpt_path), map_location=self._torch_device, weights_only=True
            )
        except TypeError:
            state_dict = torch.load(str(ckpt_path), map_location=self._torch_device)
        self._model.load_state_dict(state_dict)
        self._model.eval()

    def reset(self) -> None:
        """GeoRT inference is stateless across frames."""
        return None

    def retarget(self, canonical_landmarks: np.ndarray) -> np.ndarray:
        """Map canonical 21x3 hand landmarks (meters) to 12 URDF joint radians."""
        points = np.asarray(canonical_landmarks, dtype=np.float64)
        if points.shape == (63,):
            points = points.reshape(21, 3)
        if points.shape != (21, 3) or not np.isfinite(points).all():
            raise ValueError(
                f"GeoRT expects finite (21, 3) canonical landmarks, got shape={points.shape}"
            )
        keypoints = np.ascontiguousarray(points[list(self.human_ids), :3], dtype=np.float32)
        torch = self._torch
        with torch.inference_mode():
            inp = torch.from_numpy(keypoints).unsqueeze(0).to(self._torch_device)
            joint_norm = self._model(inp).squeeze(0).detach().cpu().numpy().astype(np.float64)
        joint_raw = (joint_norm * 0.5 + 0.5) * self._span + self.lower_limits
        if joint_raw.shape != (len(self.joint_names),) or not np.isfinite(joint_raw).all():
            raise ValueError("GeoRT model produced invalid joint values")
        return joint_raw
