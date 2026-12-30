"""Read-only DexPilot and URDF fingertip FK for MORLA's XHand and GaiaHand 20.

All q vectors use the corresponding MORLA command order, in radians. Positions
are in metres. No device backend, ROS graph or robot driver is started here.
"""

from __future__ import annotations

import json
from importlib.util import find_spec
from pathlib import Path

import numpy as np


_ROBOTS = Path(__file__).resolve().parents[2] / "src" / "robots"


class HandModel:
    """One independently stateful mapping for one (hand family, side)."""

    def __init__(self, family: str, side: str):
        if family not in ("X", "G") or side not in ("left", "right"):
            raise ValueError("Expected family X or G and side left or right")

        import yaml

        # macOS may hide the cmeel.pth file under .venv. Python then skips
        # Pinocchio's wheel prefix even though the package is installed.
        if find_spec("pinocchio") is None and find_spec("cmeel_pth") is not None:
            import cmeel_pth  # noqa: F401
        from dex_retargeting.retargeting_config import RetargetingConfig

        self.family, self.side = family, side
        # The URDF roots have +X flexion, +Z distal and +Y towards the
        # thumb of a right hand. In raw Unity wrist axes the same directions
        # are -Y, +Z and -X (tools/quest3_stage0_recorder.py). The reflection
        # accounts for handedness. Origins coincide by assumption, not by
        # calibration. Do not fit the transform to individual frames.
        self.root_to_wrist = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        self.offset_m = np.zeros(3)
        if family == "X":
            from morla_xhand_hand.retargeting import XHandRetargetController as Controller

            package = _ROBOTS / "xhand"
            plugin = "morla.xhand.hand"
            manifest = package / "morla_xhand_hand/config/descriptors.json"
            config = package / f"xhand_retargeting/config/xhand_{side}_dexpilot.yml"
            urdf = package / f"xhand_description/urdf/xhand/xhand_{side}.urdf"
            prefix = f"{side}_hand_"
        else:
            from morla_gaiahand_driver.retargeting import GaiaHandRetargetController as Controller

            package = _ROBOTS / "stellarobot"
            plugin = "morla.stellarobot.gaiahand20"
            manifest = package / "morla_gaiahand_driver/config/descriptors.json"
            config = package / f"morla_gaiahand_driver/config/gaiahand20_{side}_dexpilot.yml"
            urdf = package / f"gaiahand_description/urdf/gaiahand20_{side}.urdf"
            prefix = f"{side}_"

        # Resolve the repository's exact assets without depending on a sourced
        # ROS installation or an older version of the package in an overlay.
        self.assets = {"manifest": manifest, "retargeting": config, "urdf": urdf}
        desc = next(d for d in json.loads(manifest.read_text()) if d["plugin_id"] == plugin)
        instance = {
            "parameters": {**desc["defaults"], "side": side, "retarget_backend": "dexpilot"},
            "joints": desc["joint_variants"][side],
        }
        cfg = yaml.safe_load(config.read_text())["retargeting"]
        cfg["urdf_path"] = str(urdf)
        self._engine = RetargetingConfig.from_dict(cfg).build()
        self._controller = Controller(instance, retargeter=self._engine)
        self.names = list(self._controller.names)
        self._robot = self._engine.optimizer.robot
        self._adaptor = self._engine.optimizer.adaptor
        self._indices = [self._robot.get_joint_index(prefix + name) for name in self.names]
        self._tips = [self._robot.get_link_index(name) for name in cfg["finger_tip_link_names"]]
        if len(self._tips) != 5 or self._robot.dof != (12 if family == "X" else 20):
            raise ValueError(f"Unexpected {family} {side} kinematic model")
        if family == "G" and (len(self.names) != 16 or self._adaptor is None):
            raise ValueError("GaiaHand 20 requires 16 active joints and four coupled joints")
        self._sign = np.ones(len(self.names))
        if family == "X" and side == "right":
            # Invert the hardware sign conversion in XHandRetargetController,
            # matching the FK convention of tools/xhand_ch3_metrics.py.
            self._sign[self.names.index("index_bend_joint")] = -1.0

    def reset(self):
        """Reset solver, low-pass filter and DexPilot pinch hysteresis."""
        self._engine.reset()
        if self._engine.filter is not None:
            self._engine.filter.reset()
        self._engine.optimizer.projected.fill(False)

    def retarget(self, landmarks):
        """Map raw wrist-local Unity (21, 3) landmarks to active MORLA commands."""
        # The two DexPilot controllers do not use measured state or dt.
        return np.asarray(self._controller(landmarks, [], 0.0, {}), dtype=float)

    def fingertips(self, q):
        """Return (5,3) URDF tip positions in thumb-to-little order."""
        q = np.asarray(q, dtype=float)
        if q.shape != self._sign.shape or not np.isfinite(q).all():
            raise ValueError(f"Expected {len(self.names)} finite active joint values")
        # Use the same Pinocchio model already loaded by DexPilot. Recompute
        # after filtering, hardware-sign conversion, clipping and thumb fix.
        full = np.zeros(self._robot.dof)
        full[self._indices] = self._sign * q
        if self._adaptor is not None:
            full = self._adaptor.forward_qpos(full)
        self._robot.compute_forward_kinematics(full)
        return np.stack([self._robot.get_link_pose(tip)[:3, 3] for tip in self._tips])
